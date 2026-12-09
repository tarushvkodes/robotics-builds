#!/usr/bin/env python3
"""Integrity gate for the whole repository, run by CI on every push and PR.

  schema  each builds/*/bom.csv (and bom_*.csv) has the exact 13-column header,
          numbers that parse, a known status and a whole-day lead time
  price   line_usd == round(qty * unit_usd, 2) to the cent; nothing negative
  trap    STS3215, SCS0009, DM-H6215 and MG996R lines carry a trap_warning
  build   each catalog build has a BOM, a guide and a tool
  refs    shared_with tokens and carry-over sources name real builds
  link    relative Markdown links and #anchors resolve, repo-wide
  html    HTML pages load nothing from the network; their references resolve
  leak    no text file contains a local filesystem path
  sync    the README build matrix and the dashboard data match the BOMs

Strict by default: every catalog build must be present. --allow-empty-builds is
for partial checkouts and unit tests; missing catalog builds, and links into
absent builds/<name>/ or study/ directories, are then skipped instead of failing.

    python3 tools/validate_repo.py
    python3 tools/validate_repo.py --allow-empty-builds --json

Exit status: 0 with no errors (warnings are allowed), 1 otherwise.
"""

from __future__ import annotations

import argparse
import bisect
import html
import json
import os
import re
import sys
from collections import Counter
from collections.abc import Iterator, Sequence
from dataclasses import dataclass, field, replace
from decimal import Decimal
from pathlib import Path
from urllib.parse import unquote

if __package__:
    from . import bom_schema as bs
    from . import order_planner as op
    from . import sync_docs
else:
    import bom_schema as bs
    import order_planner as op
    import sync_docs

CHECKS: dict[str, str] = {
    "schema": "BOM header, fields, numbers, status and lead times",
    "price": "line_usd = qty x unit_usd to the cent, nothing negative",
    "trap": "high-risk parts carry a trap_warning",
    "build": "each catalog build has a BOM, guide and tool",
    "refs": "shared_with and carry-over sources name real builds",
    "link": "relative Markdown links and anchors resolve",
    "html": "HTML pages are self-contained and their references resolve",
    "leak": "no local filesystem paths in text files",
    "sync": "README matrix and dashboard data match the BOMs",
}
ROW_CHECKS = frozenset({"schema", "price"})

# Built by concatenation so that this file does not trip its own scan.
LEAK_NEEDLES: tuple[str, ...] = (
    "C:" + "\\" + "Users" + "\\",
    "C:" + "/" + "Users" + "/",
    "/" + "Users" + "/",
    "/" + "home" + "/",
    "/" + "var" + "/" + "folders" + "/",
)
FILE_URL = "file" + ":" + "///"
MAX_LEAKS_PER_FILE = 20

WEB_URL_RE = re.compile(r"""https?://[^\s)\]>'"`]+""", re.IGNORECASE)
SCHEME_RE = re.compile(r"^[a-zA-Z][a-zA-Z0-9+.-]*:")
NETWORK_SCHEME_RE = re.compile(r"^(?:https?|ftp|wss?):", re.IGNORECASE)
MARKDOWN_SUFFIXES = frozenset({".md", ".markdown"})
HTML_SUFFIXES = frozenset({".html", ".htm"})
ANCHOR_SUFFIXES = MARKDOWN_SUFFIXES | HTML_SUFFIXES
IGNORED_REFS = frozenset({"none", "na", "n/a", "-", "all", "any"})

FENCE_RE = re.compile(r"^ {0,3}(`{3,}|~{3,})(.*)$")
ATX_RE = re.compile(r"^ {0,3}#{1,6}(?:[ \t]+(.*?))?(?:[ \t]+#+)?[ \t]*$")
SETEXT_RE = re.compile(r"^ {0,3}(?:=+|-+)[ \t]*$")
BLOCK_START_RE = re.compile(r"^ {0,3}(?:[-+*][ \t]|\d{1,9}[.)][ \t]|#|>|\||`{3}|~{3}|<)")
CODE_SPAN_RE = re.compile(r"(?<!`)(`+)(?!`)(.+?)(?<!`)\1(?!`)")
REF_DEF_RE = re.compile(r"^ {0,3}\[([^\]]+)\]:[ \t]*(<[^>]*>|\S+)")
REF_USE_RE = re.compile(r"!?\[([^\]]*)\]\[([^\]]*)\](?!\()")
MD_HTML_REF_RE = re.compile(r"""\b(?:href|src)\s*=\s*(?:"([^"]*)"|'([^']*)')""", re.IGNORECASE)
MD_ID_RE = re.compile(r"""\b(?:id|name)\s*=\s*(?:"([^"]*)"|'([^']*)')""", re.IGNORECASE)
COMMENT_RE = re.compile(r"<!--.*?-->", re.DOTALL)

TAG_RE = re.compile(
    r"<([a-zA-Z][a-zA-Z0-9:-]*)"
    r"((?:\s+[^\s\"'=<>/`]+(?:\s*=\s*(?:\"[^\"]*\"|'[^']*'|[^\s\"'=<>`]+))?)*)\s*/?>"
)
ATTR_RE = re.compile(r"([^\s\"'=<>/`]+)(?:\s*=\s*(\"[^\"]*\"|'[^']*'|[^\s\"'=<>`]+))?")
RAW_TEXT_RE = re.compile(r"<(script|style)\b([^>]*)>(.*?)</\1\s*>", re.IGNORECASE | re.DOTALL)
TYPE_ATTR_RE = re.compile(r"""\btype\s*=\s*["']?([^"'\s>]+)""", re.IGNORECASE)
ID_ATTR_RE = re.compile(r"""\bid\s*=\s*["']?([^"'\s>]+)""", re.IGNORECASE)
URL_REF_RE = re.compile(r"^\s*url\(\s*['\"]?#([^'\")\s]+)['\"]?\s*\)\s*$", re.IGNORECASE)
CSS_URL_RE = re.compile(r"""url\(\s*(?:"([^"]*)"|'([^']*)'|([^)\s]*))\s*\)""", re.IGNORECASE)
CSS_IMPORT_RE = re.compile(r"@import\b", re.IGNORECASE)
NETWORK_CALL_RE = re.compile(
    r"\b(?:fetch|XMLHttpRequest|WebSocket|EventSource|importScripts|sendBeacon)\s*\("
    r"|\bimport\s*\("
)
REF_ATTRS = ("src", "href", "data", "poster", "xlink:href", "action", "formaction", "background")
IDREF_ATTRS = (
    "for",
    "list",
    "form",
    "headers",
    "aria-controls",
    "aria-labelledby",
    "aria-describedby",
    "aria-owns",
    "aria-activedescendant",
)
JSON_PATH_KEYS = frozenset({"guide", "tool", "doc"})


def _blank(match: re.Match[str]) -> str:
    """Replace a match with spaces, keeping newlines so line numbers survive."""
    return re.sub(r"[^\n]", " ", match.group(0))


def _line_index(text: str) -> list[int]:
    return [0] + [m.end() for m in re.finditer("\n", text)]


def _line_at(starts: list[int], offset: int) -> int:
    return bisect.bisect_right(starts, offset)


def leak_in(line: str) -> str | None:
    """The local-path needle found in ``line``, ignoring http(s) URLs, else None."""
    if FILE_URL in line:
        return FILE_URL
    bare = WEB_URL_RE.sub(" ", line)
    for needle in LEAK_NEEDLES:
        if needle in bare:
            return needle
    return None


def _snippet(line: str, needle: str, width: int = 70) -> str:
    at = max(line.find(needle), 0)
    start = max(at - 20, 0)
    text = line[start : start + width].strip()
    return ("..." if start else "") + text + ("..." if start + width < len(line) else "")


def markdown_lines(text: str) -> list[str]:
    """Lines with fenced code and HTML comments blanked; numbering is unchanged."""
    out: list[str] = []
    fence: tuple[str, int] | None = None
    for line in text.splitlines():
        if fence is not None:
            char, size = fence
            body = line.strip()
            indent = len(line) - len(line.lstrip(" "))
            if indent <= 3 and len(body) >= size and set(body) == {char}:
                fence = None
            out.append("")
            continue
        match = FENCE_RE.match(line)
        if match and not (match.group(1)[0] == "`" and "`" in match.group(2)):
            fence = (match.group(1)[0], len(match.group(1)))
            out.append("")
            continue
        out.append(line)
    return COMMENT_RE.sub(_blank, "\n".join(out)).split("\n")


def inline_targets(line: str) -> Iterator[str]:
    """Destinations of inline links and images, [text](dest) and ![alt](<dest>)."""
    start = 0
    while (index := line.find("](", start)) >= 0:
        position = index + 2
        while position < len(line) and line[position] in " \t":
            position += 1
        if line.startswith("<", position):
            end = line.find(">", position)
            if end < 0:
                start = position + 1
                continue
            yield line[position + 1 : end]
            start = end + 1
            continue
        begin, depth = position, 0
        while position < len(line):
            char = line[position]
            if char == "\\":
                position += 2
                continue
            if char in " \t":
                break
            if char == "(":
                depth += 1
            elif char == ")":
                if depth == 0:
                    break
                depth -= 1
            position += 1
        if position > begin:
            yield line[begin:position]
        start = max(position, index + 2)


def github_slug(heading: str) -> str:
    """The anchor GitHub generates for a Markdown heading."""
    text = re.sub(r"!\[[^\]]*\]\([^)]*\)", "", heading)
    text = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", text)
    text = re.sub(r"\[([^\]]*)\]\[[^\]]*\]", r"\1", text)
    text = re.sub(r"<[^>]+>", "", text)
    text = text.replace("`", "")
    text = re.sub(r"(?<!\w)[*_~]+|[*_~]+(?!\w)", "", text)
    text = re.sub(r"[^\w\- ]", "", text.strip().lower())
    return text.replace(" ", "-")


def markdown_anchors(text: str) -> set[str]:
    anchors: set[str] = set()
    seen: Counter[str] = Counter()

    def add(heading: str) -> None:
        slug = github_slug(heading)
        if not slug:
            return
        count = seen[slug]
        seen[slug] += 1
        anchors.add(slug if count == 0 else f"{slug}-{count}")

    previous = ""
    for line in markdown_lines(text):
        atx = ATX_RE.match(line)
        if atx:
            add(atx.group(1) or "")
        elif (
            SETEXT_RE.match(line)
            and previous.strip()
            and not BLOCK_START_RE.match(previous)
            and not SETEXT_RE.match(previous)
        ):
            add(previous.strip())
        for match in MD_ID_RE.finditer(line):
            anchors.add((match.group(1) or match.group(2) or "").lower())
        previous = line
    return anchors


@dataclass
class Tag:
    name: str
    attrs: dict[str, str]
    line: int


def parse_tags(markup: str) -> list[Tag]:
    starts = _line_index(markup)
    tags = []
    for match in TAG_RE.finditer(markup):
        attrs: dict[str, str] = {}
        for attr in ATTR_RE.finditer(match.group(2)):
            value = attr.group(2) or ""
            if value[:1] in ("'", '"'):
                value = value[1:-1]
            attrs.setdefault(attr.group(1).lower(), html.unescape(value))
        tags.append(Tag(match.group(1).lower(), attrs, _line_at(starts, match.start())))
    return tags


def split_html(text: str) -> tuple[str, list[tuple[str, str, str, int]]]:
    """Markup with comments and <script>/<style> bodies blanked, plus those bodies
    as (element, opening-tag attributes, body, first line)."""
    text = COMMENT_RE.sub(_blank, text)
    starts = _line_index(text)
    blocks: list[tuple[str, str, str, int]] = []

    def keep(match: re.Match[str]) -> str:
        body = match.group(3)
        blocks.append(
            (match.group(1).lower(), match.group(2), body, _line_at(starts, match.start(3)))
        )
        head = text[match.start() : match.start(3)]
        tail = text[match.end(3) : match.end()]
        return head + re.sub(r"[^\n]", " ", body) + tail

    return RAW_TEXT_RE.sub(keep, text), blocks


def html_ids(text: str) -> set[str]:
    markup, _ = split_html(text)
    ids: set[str] = set()
    for tag in parse_tags(markup):
        if tag.attrs.get("id"):
            ids.add(tag.attrs["id"])
        if tag.name == "a" and tag.attrs.get("name"):
            ids.add(tag.attrs["name"])
    return ids


def json_paths(value: object, key: str | None = None) -> Iterator[str]:
    """String values stored under path keys (guide, tool, doc) anywhere in ``value``."""
    if isinstance(value, dict):
        for child_key, child in value.items():
            yield from json_paths(child, child_key)
    elif isinstance(value, list):
        for child in value:
            yield from json_paths(child, key)
    elif isinstance(value, str) and value and key in JSON_PATH_KEYS:
        yield value


@dataclass
class Report:
    root: Path
    allow_empty: bool
    builds: list[bs.Build]
    plan: op.Plan | None
    issues: list[bs.Issue]
    stats: Counter[str] = field(default_factory=Counter)
    skipped: dict[str, str] = field(default_factory=dict)
    strict: bool = False

    @property
    def errors(self) -> list[bs.Issue]:
        return [issue for issue in self.issues if issue.level == "error"]

    @property
    def warnings(self) -> list[bs.Issue]:
        return [issue for issue in self.issues if issue.level == "warning"]

    @property
    def ok(self) -> bool:
        if self.strict:
            return not self.errors and not self.warnings
        return not self.errors

    @property
    def mode(self) -> str:
        if self.allow_empty:
            return "allow-empty-builds"
        return "strict" if self.strict else "full"

    def status(self, check: str) -> str:
        levels = {issue.level for issue in self.issues if issue.check == check}
        if "error" in levels:
            return "FAIL"
        if check in self.skipped:
            return "skip"
        return "warn" if "warning" in levels else "ok"

    def detail(self, check: str) -> str:
        s = self.stats
        if check in self.skipped:
            return self.skipped[check]
        parts = {
            "schema": f"{s['bom_files']} BOM file(s), {s['bom_rows']} row(s)",
            "price": f"{s['bom_rows']} row(s)",
            "trap": f"{s['high_risk_rows']} high-risk row(s)",
            "build": f"{len(self.builds)} build(s)"
            + (f", {s['builds_absent']} catalog build(s) absent" if s["builds_absent"] else ""),
            "refs": f"{s['carryover_rows']} carry-over row(s)",
            "link": f"{s['links']} link(s) in {s['markdown_files']} Markdown file(s)"
            + (f", {s['links_skipped']} into absent directories skipped" if s["links_skipped"] else ""),
            "html": f"{s['html_files']} page(s), {s['html_refs']} reference(s)",
            "leak": f"{s['text_files']} text file(s)",
            "sync": f"{sync_docs.README}, {sync_docs.DASHBOARD}",
        }
        count = Counter(issue.level for issue in self.issues if issue.check == check)
        found = ", ".join(f"{n} {level}(s)" for level, n in sorted(count.items()))
        return parts[check] + (f"; {found}" if found else "")

    def _standalone(self, build: bs.Build) -> Decimal:
        return self.plan.standalone(build.slug) if self.plan is not None else build.total

    def cost_rows(self) -> list[dict[str, object]]:
        return [
            {
                "build": build.slug,
                "tier": bs.TIERS.get(build.tier, build.tier),
                "lines": len(build.rows),
                "reused": len(build.carryovers),
                "max_lead_days": build.max_lead,
                "long_lead_usd": str(bs.to_money(build.long_lead_total)),
                "bom_usd": str(bs.to_money(build.total)),
                "standalone_usd": str(bs.to_money(self._standalone(build))),
                "status": build.status_summary() if build.has_bom else "no bom.csv",
            }
            for build in self.builds
        ]

    def totals(self) -> dict[str, str] | None:
        plan = self.plan
        if plan is None or not self.builds:
            return None
        return {
            "listed_usd": str(bs.to_money(plan.listed)),
            "standalone_usd": str(bs.to_money(plan.standalone_total)),
            "cash_out_usd": str(bs.to_money(plan.cash_out)),
            "savings_usd": str(bs.to_money(plan.savings)),
        }

    def cost_table(self) -> list[str]:
        plan = self.plan
        if plan is None or not self.builds:
            return ["No builds found under builds/."]
        rows = [
            (
                b.slug,
                bs.TIERS.get(b.tier, b.tier),
                str(len(b.rows)),
                str(len(b.carryovers)),
                f"{b.max_lead} d",
                bs.money(b.long_lead_total),
                bs.money(b.total),
                bs.money(self._standalone(b)),
                b.status_summary() if b.has_bom else "no bom.csv",
            )
            for b in self.builds
        ]
        rows.append(
            (
                "All builds",
                "",
                str(sum(len(b.rows) for b in self.builds)),
                str(sum(len(b.carryovers) for b in self.builds)),
                f"{max(b.max_lead for b in self.builds)} d",
                bs.money(sum((b.long_lead_total for b in self.builds), bs.ZERO)),
                bs.money(plan.listed),
                bs.money(plan.standalone_total),
                "",
            )
        )
        headers = (
            "Build",
            "Tier",
            "Lines",
            "Reused",
            "Max lead",
            "14+ day USD",
            "BOM USD",
            "Standalone USD",
            "Status",
        )
        out = [f"Consolidated BOM cost, {len(self.builds)} build(s)"]
        out.extend(bs.format_table(headers, rows, {2, 3, 4, 5, 6, 7}))
        out.append(
            f"  Ordered together {bs.usd(plan.cash_out)}; each build bought alone "
            f"{bs.usd(plan.standalone_total)}; sharing saves {bs.usd(plan.savings)}."
        )
        if any(issue.check in ROW_CHECKS and issue.level == "error" for issue in self.issues):
            out.append("  Fix the BOM errors first; rows that did not parse are left out of these totals.")
        return out

    def render(self) -> str:
        out = self.cost_table()
        out.append("")
        out.append("Checks")
        for check, description in CHECKS.items():
            out.append(f"  {self.status(check):<4}  {check:<6}  {description} ({self.detail(check)})")
        if self.issues:
            out.append("")
            out.append(f"Findings ({len(self.issues)})")
            out.extend(f"  {issue}" for issue in self.issues)
        out.append("")
        verdict = "PASS" if self.ok else "FAIL"
        out.append(
            f"{verdict}: {len(self.errors)} error(s), {len(self.warnings)} warning(s) ({self.mode})"
        )
        return "\n".join(out)

    def as_dict(self) -> dict[str, object]:
        return {
            "ok": self.ok,
            "mode": self.mode,
            "errors": len(self.errors),
            "warnings": len(self.warnings),
            "builds": self.cost_rows(),
            "totals": self.totals(),
            "checks": {
                check: {"status": self.status(check), "detail": self.detail(check)}
                for check in CHECKS
            },
            "issues": [issue.as_dict() for issue in self.issues],
        }


class Validator:
    def __init__(self, root: Path, allow_empty: bool, *, strict: bool = False) -> None:
        self.root = root
        self.allow_empty = allow_empty
        self.strict = strict
        self.issues: list[bs.Issue] = []
        self.stats: Counter[str] = Counter()
        self.skipped: dict[str, str] = {}
        self._anchors: dict[Path, set[str]] = {}

    def rel(self, path: Path) -> str:
        return bs.relpath(path, self.root)

    def error(self, check: str, path: str, line: int | None, message: str) -> None:
        self.issues.append(bs.Issue("error", check, path, line, message))

    def warn(self, check: str, path: str, line: int | None, message: str) -> None:
        self.issues.append(bs.Issue("warning", check, path, line, message))

    def run(self) -> Report:
        builds, load_issues = bs.load_builds(self.root)
        for issue in load_issues:
            if issue.check == "build" and self.allow_empty:
                issue = replace(issue, level="warning")
            self.issues.append(issue)
        self.stats["bom_files"] = sum(
            1 for b in builds for path in b.directory.glob("bom*.csv") if path.is_file()
        )
        all_rows = [
            row
            for b in builds
            for row in (b.rows + [r for _, extra_rows in b.extra_boms for r in extra_rows])
        ]
        self.stats["bom_rows"] = len(all_rows)
        self.stats["high_risk_rows"] = sum(1 for row in all_rows if row.high_risk)
        self.stats["carryover_rows"] = sum(1 for row in all_rows if row.is_carryover)

        plan = op.build_plan(builds, today=op.DEFAULT_DEADLINE) if builds else None
        self.check_builds(builds)
        self.check_refs(builds, plan)
        files = bs.repo_files(self.root)
        for path in files:
            suffix = path.suffix.lower()
            if suffix in MARKDOWN_SUFFIXES:
                self.check_markdown(path)
            elif suffix in HTML_SUFFIXES:
                self.check_html(path)
        self.check_leaks(files)
        bom_blocked = any(i.level == "error" for i in load_issues)
        self.check_sync(builds, blocked=bom_blocked)
        self.check_doc_totals(builds, blocked=bom_blocked)

        order = {name: index for index, name in enumerate(CHECKS)}
        self.issues.sort(
            key=lambda i: (i.level != "error", order.get(i.check, 99), i.path, i.line or 0)
        )
        return Report(
            self.root,
            self.allow_empty,
            builds,
            plan,
            self.issues,
            self.stats,
            self.skipped,
            strict=self.strict,
        )

    # builds and references ------------------------------------------------------------

    def check_builds(self, builds: Sequence[bs.Build]) -> None:
        present = {b.slug for b in builds}
        if not builds and not self.allow_empty:
            self.error(
                "build",
                "builds",
                None,
                "no builds found; pass --allow-empty-builds for a partial checkout",
            )
            return
        for info in bs.CATALOG:
            if info.slug not in present:
                if self.allow_empty:
                    self.stats["builds_absent"] += 1
                else:
                    self.error(
                        "build", f"builds/{info.slug}", None, f"catalog build {info.name} is missing"
                    )
                continue
            for rel in (info.guide, info.tool):
                if not (self.root / rel).is_file():
                    self.error(
                        "build",
                        rel,
                        None,
                        f"{info.name}: file named in the build catalog (tools/bom_schema.py) "
                        "does not exist",
                    )
        for build in builds:
            if build.info is None:
                self.warn(
                    "build",
                    self.rel(build.directory),
                    None,
                    "not in the build catalog (tools/bom_schema.py CATALOG); the README and "
                    "dashboard list it without a guide or tool link",
                )

    def check_refs(self, builds: Sequence[bs.Build], plan: op.Plan | None) -> None:
        loaded = {b.slug for b in builds}
        by_slug = {b.slug: b for b in builds}
        known = loaded | set(bs.CATALOG_BY_SLUG)

        def _check_row_refs(build: bs.Build, row: bs.BomRow, *, check_extra_carry: bool) -> None:
            for token in row.shared_with:
                if token in bs.PORTFOLIO_IDS or token in IGNORED_REFS:
                    continue
                resolved = bs.resolve_ref(token, known)
                if resolved is None:
                    self.warn(
                        "refs",
                        row.source,
                        row.line,
                        f"{row.id}: shared_with names {token!r}, which is neither a build "
                        f"nor a portfolio project ({', '.join(sorted(bs.PORTFOLIO_IDS))})",
                    )
                elif resolved == build.slug:
                    self.error(
                        "refs",
                        row.source,
                        row.line,
                        f"{row.id}: shared_with references its own build {build.slug!r}",
                    )
            if not row.is_carryover:
                return
            token = row.carry_source
            if not token:
                self.error(
                    "refs",
                    row.source,
                    row.line,
                    f"{row.id}: carry-over row names no source; use status "
                    "reused_from_<build> or fill shared_with",
                )
                return
            source = bs.resolve_ref(token, known)
            if source is None:
                self.error(
                    "refs",
                    row.source,
                    row.line,
                    f"{row.id}: carry-over source {token!r} is not a build in this repository",
                )
            elif source == build.slug:
                self.error(
                    "refs", row.source, row.line, f"{row.id}: a build cannot reuse its own part"
                )
            elif source not in loaded:
                if self.allow_empty:
                    self.stats["refs_skipped"] += 1
                else:
                    self.error(
                        "refs",
                        row.source,
                        row.line,
                        f"{row.id}: carry-over source build {source} is not in builds/",
                    )
            elif check_extra_carry:
                method, match, _value = op.match_carryover(row, by_slug[source])
                if method == "no match":
                    self.warn(
                        "refs",
                        row.source,
                        row.line,
                        f"{row.id}: no line in {source}/bom.csv matches this carry-over "
                        "(by part number, URL, category or name); standalone cost counts it as $0",
                    )
                elif method != "whole build" and match is not None:
                    carry_pn = op._part_key(row.part_number)
                    match_pn = op._part_key(match.part_number)
                    if carry_pn and match_pn and carry_pn != match_pn:
                        self.error(
                            "refs",
                            row.source,
                            row.line,
                            f"{row.id}: carry-over part_number {row.part_number!r} "
                            f"does not match {source} {match.id} ({match.part_number!r})",
                        )

        for build in builds:
            for row in build.rows:
                _check_row_refs(build, row, check_extra_carry=False)
            for _extra_path, extra_rows in build.extra_boms:
                for row in extra_rows:
                    _check_row_refs(build, row, check_extra_carry=True)
        if plan is None:
            return
        for carry in plan.carryovers:
            if carry.source is not None and carry.method == "no match":
                self.warn(
                    "refs",
                    carry.row.source,
                    carry.row.line,
                    f"{carry.row.id}: no line in {carry.source}/bom.csv matches this carry-over "
                    "(by part number, URL, category or name); standalone cost counts it as $0",
                )
            elif (
                carry.source is not None
                and carry.method != "whole build"
                and carry.match is not None
            ):
                carry_pn = op._part_key(carry.row.part_number)
                match_pn = op._part_key(carry.match.part_number)
                if carry_pn and match_pn and carry_pn != match_pn:
                    self.error(
                        "refs",
                        carry.row.source,
                        carry.row.line,
                        f"{carry.row.id}: carry-over part_number {carry.row.part_number!r} "
                        f"does not match {carry.source} {carry.match.id} "
                        f"({carry.match.part_number!r})",
                    )
        # Unit-price & lead-time consistency across primary BOMs (including intra-BOM multi-row SKUs)
        primary_units: dict[str, list[tuple[str, str, str, Decimal, str, int]]] = {}
        for build in builds:
            for row in build.purchases:
                primary_units.setdefault(op.cart_key(row), []).append(
                    (row.source, row.build, row.id, row.unit_usd, row.vendor, row.lead)
                )
        for line in plan.cart:
            if len(line.distinct_units) > 1:
                listed = ", ".join(
                    f"${bs.money(unit)} in {slug} ({row_id})"
                    for slug, row_id, unit in line.unit_entries
                )
                first_slug = line.unit_entries[0][0]
                self.error(
                    "price",
                    f"builds/{first_slug}/bom.csv",
                    None,
                    f"cross-BOM unit_usd conflict on {line.key}: {listed}",
                )
            if len(line.distinct_leads) > 1:
                listed = ", ".join(
                    f"{lead} d via {vendor} ({slug} {row_id})"
                    for slug, row_id, vendor, lead in line.lead_entries
                )
                first_slug = line.lead_entries[0][0]
                self.warn(
                    "refs",
                    f"builds/{first_slug}/bom.csv",
                    None,
                    f"lead-time conflict on {line.key}: {listed}",
                )
        # Unit-price & lead-time consistency for extra BOMs (e.g. builds/amazinghand/bom_pair.csv)
        extra_units: dict[str, list[tuple[str, int, str, str, Decimal, str, int]]] = {}
        for build in builds:
            for _extra_path, extra_rows in build.extra_boms:
                for row in extra_rows:
                    if row.is_carryover:
                        continue
                    key = op.cart_key(row)
                    extra_units.setdefault(key, []).append(
                        (row.source, row.line, row.build, row.id, row.unit_usd, row.vendor, row.lead)
                    )
        for key, entries in extra_units.items():
            combined: list[tuple[str, int | None, str, str, Decimal, str, int]] = [
                (src, None, bslug, rid, u, vend, ld)
                for src, bslug, rid, u, vend, ld in primary_units.get(key, ())
            ] + entries
            if len({u for _, _, _, _, u, _, _ in combined}) > 1:
                listed = ", ".join(
                    f"${bs.money(u)} in {src} ({rid})" for src, _, _, rid, u, _, _ in combined
                )
                first_src, first_line = entries[0][0], entries[0][1]
                self.error(
                    "price",
                    first_src,
                    first_line,
                    f"unit_usd conflict on {key} involving secondary BOM: {listed}",
                )
            if len({ld for _, _, _, _, _, _, ld in combined}) > 1:
                listed = ", ".join(
                    f"{ld} d via {vend} in {src} ({rid})"
                    for src, _, _, rid, _, vend, ld in combined
                )
                first_src, first_line = entries[0][0], entries[0][1]
                self.warn(
                    "refs",
                    first_src,
                    first_line,
                    f"lead-time conflict on {key} involving secondary BOM: {listed}",
                )

    # links ------------------------------------------------------------------------------

    def _absent_scope(self, rel_parts: tuple[str, ...]) -> bool:
        """True when a missing target sits in a builds/<name>/ or study/ tree that is
        absent from this partial checkout."""
        if not rel_parts:
            return False
        if rel_parts[0] == "builds":
            scope = self.root / "builds" / rel_parts[1] if len(rel_parts) > 1 else self.root / "builds"
            return not scope.exists()
        return rel_parts[0] == "study" and not (self.root / "study").exists()

    def anchors(self, path: Path) -> set[str]:
        if path not in self._anchors:
            text = bs.read_text(path) or ""
            if path.suffix.lower() in HTML_SUFFIXES:
                found = html_ids(text)
            else:
                found = markdown_anchors(text)
            self._anchors[path] = {anchor.lower() for anchor in found}
        return self._anchors[path]

    def check_target(
        self,
        source: Path,
        raw: str,
        line: int,
        check: str,
        *,
        page: bool = False,
        from_root: bool = False,
    ) -> None:
        """Resolve one relative reference; ``page`` marks references in HTML pages."""
        rel = self.rel(source)
        target = raw.strip()
        if not target or target.startswith("//") or SCHEME_RE.match(target):
            return
        path_part, _, fragment = target.partition("#")
        path_part = unquote(path_part.split("?", 1)[0])
        if page and path_part.startswith("/"):
            self.error(
                check,
                rel,
                line,
                f"{raw!r} is root-relative; it breaks when the page is opened from disk",
            )
            return
        if not path_part:
            resolved = source
        elif from_root or path_part.startswith("/"):
            resolved = self.root / path_part.lstrip("/")
        else:
            resolved = source.parent / path_part
        resolved = Path(os.path.normpath(resolved))
        try:
            parts = resolved.relative_to(self.root).parts
        except ValueError:
            self.error(check, rel, line, f"{raw!r} points outside the repository")
            return
        if not resolved.exists():
            if self.allow_empty and self._absent_scope(parts):
                self.stats["links_skipped"] += 1
                return
            self.error(check, rel, line, f"broken link {raw!r}: {self.rel(resolved)} does not exist")
            return
        if (
            fragment
            and resolved.is_file()
            and resolved.suffix.lower() in ANCHOR_SUFFIXES
            and unquote(fragment).lower() not in self.anchors(resolved)
        ):
            self.error(
                check,
                rel,
                line,
                f"broken anchor {raw!r}: no heading or id #{fragment} in {self.rel(resolved)}",
            )

    def check_markdown(self, path: Path) -> None:
        text = bs.read_text(path)
        if text is None:
            return
        self.stats["markdown_files"] += 1
        lines = markdown_lines(text)
        defined_refs: set[str] = set()
        for line in lines:
            definition = REF_DEF_RE.match(line)
            if definition:
                label = " ".join(definition.group(1).strip().split()).casefold()
                if label:
                    defined_refs.add(label)
        rel = self.rel(path)
        for number, line in enumerate(lines, 1):
            if not line.strip():
                continue
            targets: list[str] = []
            definition = REF_DEF_RE.match(line)
            if definition:
                targets.append(definition.group(2).strip("<>"))
            visible = CODE_SPAN_RE.sub(" ", line)
            targets.extend(inline_targets(visible))
            targets.extend(m.group(1) or m.group(2) or "" for m in MD_HTML_REF_RE.finditer(visible))
            for target in targets:
                self.stats["links"] += 1
                self.check_target(path, target, number, "link")
            if definition is None:
                no_inline = re.sub(r"!?\[[^\]]*\]\([^)]*\)", " ", visible)
                for ref_match in REF_USE_RE.finditer(no_inline):
                    raw_label = ref_match.group(2) or ref_match.group(1)
                    norm_label = " ".join(raw_label.strip().split()).casefold()
                    if norm_label and norm_label not in defined_refs:
                        self.stats["links"] += 1
                        self.error(
                            "link",
                            rel,
                            number,
                            f"undefined Markdown reference link {raw_label!r}",
                        )

    # html -------------------------------------------------------------------------------

    def check_html(self, path: Path) -> None:
        text = bs.read_text(path)
        if text is None:
            return
        rel = self.rel(path)
        self.stats["html_files"] += 1
        markup, blocks = split_html(text)
        tags = parse_tags(markup)
        ids = Counter(tag.attrs["id"] for tag in tags if tag.attrs.get("id"))
        for ident, count in sorted(ids.items()):
            if count > 1:
                self.error("html", rel, None, f"duplicate id {ident!r} on {count} elements")
        known = set(ids) | {t.attrs["name"] for t in tags if t.name == "a" and t.attrs.get("name")}

        for tag in tags:
            for attr in REF_ATTRS:
                value = tag.attrs.get(attr, "").strip()
                if not value:
                    continue
                self.stats["html_refs"] += 1
                if value.startswith("//") or NETWORK_SCHEME_RE.match(value):
                    if not (tag.name == "a" and attr == "href"):
                        self.error(
                            "html",
                            rel,
                            tag.line,
                            f"<{tag.name} {attr}> loads {value!r} from the network; "
                            "the page must stay self-contained",
                        )
                    continue
                self.check_target(path, value, tag.line, "html", page=True)
            for attr in IDREF_ATTRS:
                for token in tag.attrs.get(attr, "").split():
                    if token not in known:
                        self.error(
                            "html",
                            rel,
                            tag.line,
                            f'<{tag.name} {attr}="{token}"> names an id that does not exist',
                        )
            for attr, value in tag.attrs.items():
                ref = URL_REF_RE.match(value)
                if ref and ref.group(1) not in known:
                    self.error(
                        "html", rel, tag.line, f"<{tag.name} {attr}> references missing #{ref.group(1)}"
                    )
            if tag.attrs.get("style"):
                self._check_css(path, tag.attrs["style"], tag.line)

        for element, attrs, body, line in blocks:
            if element == "style":
                self._check_css(path, body, line)
                continue
            kind_match = TYPE_ATTR_RE.search(attrs)
            kind = kind_match.group(1).lower() if kind_match else ""
            if "json" in kind:
                ident = ID_ATTR_RE.search(attrs)
                name = f"#{ident.group(1)}" if ident else "JSON"
                try:
                    data = json.loads(body)
                except json.JSONDecodeError as exc:
                    self.error(
                        "html", rel, line + exc.lineno - 1, f"{name} block is not valid JSON: {exc.msg}"
                    )
                    continue
                for value in json_paths(data):
                    self.stats["html_refs"] += 1
                    if value.startswith("//") or SCHEME_RE.match(value):
                        continue
                    self.check_target(path, value, line, "html", from_root=True)
                if ident and ident.group(1) == "portfolio-data" and isinstance(data, dict):
                    portfolio_doc = self.root / "study" / "TOTAL_KINEMATICS_PORTFOLIO.md"
                    if portfolio_doc.is_file():
                        doc_text = bs.read_text(portfolio_doc) or ""
                        row_map: dict[str, tuple[str, Decimal | None]] = {}
                        for doc_line in doc_text.splitlines():
                            rm = re.match(
                                r"^\|\s*\*\*([A-Za-z0-9_-]+)\*\*[^|]*\|([^|]*)\|([^|]*)\|",
                                doc_line,
                            )
                            if rm:
                                slug_key = rm.group(1).lower()
                                cell = rm.group(3)
                                cm = re.search(
                                    r"`\$([0-9,]+(?:\.\d{2})?)`\s*(?:parts|BOM)\b",
                                    cell,
                                    flags=re.IGNORECASE,
                                )
                                parsed_cost = (
                                    bs._decimal(cm.group(1).replace(",", "")) if cm else None
                                )
                                row_map[slug_key] = (doc_line, parsed_cost)
                        for design in data.get("designs", ()):
                            if not isinstance(design, dict):
                                continue
                            design_slug = design.get("slug")
                            if not isinstance(design_slug, str):
                                continue
                            row_entry = row_map.get(design_slug.lower())
                            if row_entry is None:
                                self.error(
                                    "html",
                                    rel,
                                    line,
                                    f"#portfolio-data lists {design_slug!r}, which has no snapshot "
                                    "table row in study/TOTAL_KINEMATICS_PORTFOLIO.md",
                                )
                                continue
                            doc_row_line, doc_primary_cost = row_entry
                            cost_raw = design.get("cost_usd")
                            if isinstance(cost_raw, str):
                                cost_dec = bs._decimal(cost_raw)
                                if cost_dec is not None and (
                                    doc_primary_cost is None
                                    or bs.to_money(cost_dec) != bs.to_money(doc_primary_cost)
                                ):
                                    expected_txt = (
                                        bs.usd(doc_primary_cost)
                                        if doc_primary_cost is not None
                                        else "none"
                                    )
                                    self.error(
                                        "html",
                                        rel,
                                        line,
                                        f"#portfolio-data cost {bs.usd(cost_dec)} for "
                                        f"{design_slug!r} does not match {expected_txt} on "
                                        "its row in study/TOTAL_KINEMATICS_PORTFOLIO.md",
                                    )
                            for comp in design.get("compare", ()):
                                if not isinstance(comp, dict):
                                    continue
                                comp_raw = comp.get("usd")
                                if isinstance(comp_raw, str):
                                    comp_dec = bs._decimal(comp_raw)
                                    if comp_dec is not None:
                                        full_fmt = bs.usd(comp_dec)
                                        whole_fmt = (
                                            f"${int(comp_dec):,}"
                                            if comp_dec == comp_dec.to_integral_value()
                                            else full_fmt
                                        )
                                        if full_fmt not in doc_row_line and whole_fmt not in doc_row_line:
                                            self.error(
                                                "html",
                                                rel,
                                                line,
                                                f"#portfolio-data compare figure {full_fmt} for "
                                                f"{design_slug!r} does not appear on its row in "
                                                "study/TOTAL_KINEMATICS_PORTFOLIO.md",
                                            )
            elif kind in ("", "module", "text/javascript", "application/javascript"):
                starts = _line_index(body)
                for match in NETWORK_CALL_RE.finditer(body):
                    self.error(
                        "html",
                        rel,
                        line + _line_at(starts, match.start()) - 1,
                        f"script calls {match.group(0).strip()!r}; the page must work offline",
                    )

    def _check_css(self, path: Path, css: str, line: int) -> None:
        rel = self.rel(path)
        if CSS_IMPORT_RE.search(css):
            self.error("html", rel, line, "CSS @import pulls in another stylesheet; inline it")
        for match in CSS_URL_RE.finditer(css):
            value = (match.group(1) or match.group(2) or match.group(3) or "").strip()
            if not value or value.startswith(("#", "data:")):
                continue
            self.stats["html_refs"] += 1
            if value.startswith("//") or NETWORK_SCHEME_RE.match(value):
                self.error("html", rel, line, f"CSS url({value}) loads from the network")
            else:
                self.check_target(path, value, line, "html", page=True)

    # leaks and generated docs -----------------------------------------------------------

    def check_leaks(self, files: Sequence[Path]) -> None:
        for path in files:
            text = bs.read_text(path)
            if text is None:
                continue
            self.stats["text_files"] += 1
            rel = self.rel(path)
            hits = 0
            for number, line in enumerate(text.splitlines(), 1):
                needle = leak_in(line)
                if needle is None:
                    continue
                hits += 1
                if hits <= MAX_LEAKS_PER_FILE:
                    self.error(
                        "leak",
                        rel,
                        number,
                        f"local path {needle!r} in {_snippet(line, needle)!r}; "
                        "use a repo-relative path or ~",
                    )
            if hits > MAX_LEAKS_PER_FILE:
                self.error(
                    "leak", rel, None, f"{hits - MAX_LEAKS_PER_FILE} more line(s) with local paths"
                )

    def check_sync(self, builds: Sequence[bs.Build], *, blocked: bool) -> None:
        present = {b.slug for b in builds}
        missing = [info.slug for info in bs.CATALOG if info.slug not in present]
        if missing:
            self.skipped["sync"] = (
                f"skipped until every catalog build is present ({', '.join(missing)} absent)"
            )
            return
        if blocked:
            self.skipped["sync"] = "skipped while a build has BOM errors or no bom.csv"
            return
        for rel, problem in (
            (sync_docs.README, sync_docs.readme_problem(self.root, builds)),
            (sync_docs.DASHBOARD, sync_docs.dashboard_problem(self.root, builds)),
        ):
            if problem:
                self.error("sync", rel, None, problem)

    def check_doc_totals(self, builds: Sequence[bs.Build], *, blocked: bool) -> None:
        """Verify hand-written BOM cost totals in build guides and portfolio docs match CSV totals."""
        if blocked or not builds:
            return
        by_slug = {b.slug: b for b in builds}
        pair_total: Decimal | None = None
        if "amazinghand" in by_slug:
            for extra_path, extra_rows in by_slug["amazinghand"].extra_boms:
                if extra_path.name == "bom_pair.csv":
                    pair_total = sum((r.line_usd for r in extra_rows), bs.ZERO)
                    break

        def _check_amount(
            rel: str,
            text: str,
            pattern: str,
            expected: Decimal,
            label: str,
            *,
            require_if_contains: str | None = None,
        ) -> None:
            m = re.search(pattern, text, flags=re.MULTILINE)
            if m is None:
                if require_if_contains and require_if_contains in text:
                    self.error(
                        "sync",
                        rel,
                        None,
                        f"missing expected {label} cost figure ({bs.usd(expected)})",
                    )
                return
            found = bs._decimal(m.group(1).replace(",", ""))
            line_no = text.count("\n", 0, m.start()) + 1
            if found is None or bs.to_money(found) != bs.to_money(expected):
                self.error(
                    "sync",
                    rel,
                    line_no,
                    f"{label} states ${m.group(1)}, but BOM totals {bs.usd(expected)}",
                )

        guide_checks: list[tuple[str, str, str, Decimal, str, str | None]] = []
        if "so-101" in by_slug:
            guide_checks.append(
                (
                    "builds/so-101/SO101-BUILD.md",
                    r"^\|\s*\*\*Honest all-in US-retail self-source total\*\*[^|]*\|[^|]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                    "SO-101 all-in BOM total",
                    by_slug["so-101"].total,
                    "Honest all-in US-retail self-source total",
                    None,
                )
            )
        if "stringman" in by_slug:
            guide_checks.append(
                (
                    "builds/stringman/STRINGMAN-BUILD.md",
                    r"^\|\s*\*\*Total\*\*\s*\|\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                    "Stringman BOM total",
                    by_slug["stringman"].total,
                    "| **Total** |",
                    None,
                )
            )
        if "amazinghand" in by_slug:
            guide_checks.append(
                (
                    "builds/amazinghand/AMAZINGHAND-BOM.md",
                    r"^\|\s*\*\*TOTAL \(1-Hand Whole-Spool Checkout\)\*\*[^|]*\|[^|]*\|[^|]*\|[^|]*\|[^|]*\|[^|]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                    "AmazingHand 1-hand BOM total",
                    by_slug["amazinghand"].total,
                    "TOTAL (1-Hand Whole-Spool Checkout)",
                    None,
                )
            )
            if pair_total is not None:
                guide_checks.append(
                    (
                        "builds/amazinghand/AMAZINGHAND-BOM.md",
                        r"^\|\s*\*\*Pair Whole-Spool Checkout \(`bom_pair\.csv`\)\*\*\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                        "AmazingHand pair BOM total",
                        pair_total,
                        "Pair Whole-Spool Checkout (`bom_pair.csv`)",
                        None,
                    )
                )
        if "xlerobot" in by_slug:
            guide_checks.append(
                (
                    "builds/xlerobot/XLEROBOT-BUILD.md",
                    r"Phase-2 XLeRobot incremental BOM [^\n]+?:\*\*\s*\*\*`\$([0-9,]+\.\d{2})`\*\*",
                    "XLeRobot incremental BOM total",
                    by_slug["xlerobot"].total,
                    "Phase-2 XLeRobot incremental BOM",
                    None,
                )
            )
            if "so-101" in by_slug:
                guide_checks.append(
                    (
                        "builds/xlerobot/XLEROBOT-BUILD.md",
                        r"Reconciled US-retail combined cash-out [^\n]+?:\*\*\s*\*\*`\$([0-9,]+\.\d{2})`\*\*",
                        "XLeRobot + SO-101 combined total",
                        by_slug["so-101"].total + by_slug["xlerobot"].total,
                        "Reconciled US-retail combined cash-out",
                        None,
                    )
                )
        if "rocky-desk" in by_slug:
            guide_checks.append(
                (
                    "builds/rocky-desk/ROCKY-BUILD.md",
                    r"^\|\s*\*\*Total\*\*\s*\|[^|]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                    "Rocky BOM total",
                    by_slug["rocky-desk"].total,
                    "| **Total** |",
                    None,
                )
            )
        if "hexapods" in by_slug:
            guide_checks.append(
                (
                    "builds/hexapods/HEXAPOD-GUIDE.md",
                    r"^\*\*BOM total \(estimate, not ordered\):\s*\$([0-9,]+\.\d{2})\*\*",
                    "Hexapods BOM total",
                    by_slug["hexapods"].total,
                    "**BOM total (estimate, not ordered):",
                    None,
                )
            )

        for rel, pattern, label, expected, marker, _ in guide_checks:
            doc_path = self.root / rel
            if not doc_path.is_file():
                continue
            text = bs.read_text(doc_path)
            if text is None:
                continue
            _check_amount(rel, text, pattern, expected, label, require_if_contains=marker)

        portfolio_rel = "study/TOTAL_KINEMATICS_PORTFOLIO.md"
        portfolio_path = self.root / portfolio_rel
        if portfolio_path.is_file():
            ptext = bs.read_text(portfolio_path)
            if ptext is not None:
                if "so-101" in by_slug:
                    _check_amount(
                        portfolio_rel,
                        ptext,
                        r"^\|\s*\*\*1\.\s*SO-101\*\*[^|\n]*\|[^|\n]*\|[^|\n]*\*\*All-in `\$([0-9,]+\.\d{2})`\*\*",
                        by_slug["so-101"].total,
                        "Portfolio SO-101 all-in total",
                        require_if_contains="**1. SO-101**",
                    )
                if "stringman" in by_slug:
                    _check_amount(
                        portfolio_rel,
                        ptext,
                        r"^\|\s*\*\*2\.\s*Stringman\*\*[^|\n]*\|[^|\n]*\|[^|\n]*\*\*`\$([0-9,]+\.\d{2})` repo BOM\*\*",
                        by_slug["stringman"].total,
                        "Portfolio Stringman repo BOM total",
                        require_if_contains="**2. Stringman**",
                    )
                if "amazinghand" in by_slug:
                    _check_amount(
                        portfolio_rel,
                        ptext,
                        r"^\|\s*\*\*3\.\s*AmazingHand\*\*[^|\n]*\|[^|\n]*\|[^|\n]*DIY single whole-spool:\s*`\$([0-9,]+\.\d{2})`",
                        by_slug["amazinghand"].total,
                        "Portfolio AmazingHand single whole-spool total",
                        require_if_contains="**3. AmazingHand**",
                    )
                    if pair_total is not None:
                        _check_amount(
                            portfolio_rel,
                            ptext,
                            r"^\|\s*\*\*3\.\s*AmazingHand\*\*[^|\n]*\|[^|\n]*\|[^|\n]*Pair whole-spool:\s*\*\*`\$([0-9,]+\.\d{2})`\*\*",
                            pair_total,
                            "Portfolio AmazingHand pair whole-spool total",
                            require_if_contains="**3. AmazingHand**",
                        )
                if "xlerobot" in by_slug:
                    _check_amount(
                        portfolio_rel,
                        ptext,
                        r"^\|\s*\*\*B1\b[^|\n]*\|[^|\n]*\|[^|\n]*\*\*`XLeRobot`\*\* \(`\$([0-9,]+\.\d{2})` repo BOM",
                        by_slug["xlerobot"].total,
                        "Portfolio XLeRobot repo BOM total",
                        require_if_contains="**`XLeRobot`** (`$",
                    )


def validate(root: Path, *, allow_empty_builds: bool = False, strict: bool = False) -> Report:
    """Run every check against the repository at ``root``."""
    return Validator(Path(root).resolve(), allow_empty_builds, strict=strict).run()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Validate BOMs, links, HTML pages, local-path leaks and generated docs."
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="repository root (default: the checkout this script lives in)",
    )
    parser.add_argument(
        "--allow-empty-builds",
        action="store_true",
        help="partial checkout: skip missing catalog builds and links into absent "
        "builds/<name>/ or study/ directories instead of failing",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help="strict mode: require all catalog builds and exit 1 on any warning as well as errors",
    )
    parser.add_argument("--json", action="store_true", help="print the report as JSON")
    args = parser.parse_args(argv)
    if args.strict and args.allow_empty_builds:
        parser.error("--strict cannot be combined with --allow-empty-builds")
    if not args.root.is_dir():
        parser.error(f"--root does not exist or is not a directory: {args.root}")
    report = validate(args.root, allow_empty_builds=args.allow_empty_builds, strict=args.strict)
    print(
        json.dumps(report.as_dict(), indent=2, allow_nan=False) if args.json else report.render()
    )
    return 0 if report.ok else 1


if __name__ == "__main__":
    sys.exit(main())
