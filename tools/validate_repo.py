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
  sync    the README, dashboard, and guide/portfolio figures match the BOMs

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
import hashlib
import html
import importlib.util
import json
import os
import re
import sys
import unicodedata
from collections import Counter
from collections.abc import Iterator, Sequence
from dataclasses import dataclass, field, replace
from decimal import ROUND_HALF_UP, Decimal
from pathlib import Path
from typing import Any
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
    "sync": "README, dashboard, and guide/portfolio figures match the BOMs",
}
ROW_CHECKS = frozenset({"schema", "price"})
_STRINGMAN_UPSTREAM_BENCHMARK = Decimal("634.05")
_VERIFY_SERVOS_CACHE: dict[tuple[Path, bytes], Any] = {}


def _load_verify_servos(vs_path: Path) -> Any:
    """Load builds/so-101/tools/verify_servos.py from the target root (never cached across roots or edits)."""
    resolved = vs_path.resolve()
    digest = hashlib.sha256(resolved.read_bytes()).digest()
    cache_key = (resolved, digest)
    cached = _VERIFY_SERVOS_CACHE.get(cache_key)
    if cached is not None:
        return cached
    mod_name = f"_rb_validate_verify_servos_{abs(hash(cache_key))}"
    spec = importlib.util.spec_from_file_location(mod_name, resolved)
    if spec is None or spec.loader is None:
        raise ImportError(f"cannot create module spec for {resolved}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    try:
        spec.loader.exec_module(mod)
    finally:
        sys.modules.pop(mod_name, None)
    _VERIFY_SERVOS_CACHE[cache_key] = mod
    return mod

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
TYPE_ATTR_RE = re.compile(
    r"""(?<![A-Za-z0-9_:-])type\s*=\s*(?:"([^"]*)"|'([^']*)'|([^\s"'=<>`]+))""",
    re.IGNORECASE,
)
ID_ATTR_RE = re.compile(r"""\bid\s*=\s*["']?([^"'\s>]+)""", re.IGNORECASE)
URL_REF_RE = re.compile(r"^\s*url\(\s*['\"]?#([^'\")\s]+)['\"]?\s*\)\s*$", re.IGNORECASE)
CSS_URL_RE = re.compile(r"""url\(\s*(?:"([^"]*)"|'([^']*)'|([^)\s]*))\s*\)""", re.IGNORECASE)
CSS_IMPORT_RE = re.compile(r"@import\b", re.IGNORECASE)
NETWORK_CALL_RE = re.compile(
    r"\b(?:fetch|XMLHttpRequest|WebSocket|EventSource|importScripts|sendBeacon)\s*\("
    r"|\bimport\s*\("
)
# WHATWG HTML & MIME Sniffing § 4.3 executable JavaScript MIME type essences (+ empty & module).
JS_SCRIPT_TYPES = frozenset(
    {
        "",
        "module",
        "application/ecmascript",
        "application/javascript",
        "application/x-ecmascript",
        "application/x-javascript",
        "text/ecmascript",
        "text/javascript",
        "text/javascript1.0",
        "text/javascript1.1",
        "text/javascript1.2",
        "text/javascript1.3",
        "text/javascript1.4",
        "text/javascript1.5",
        "text/jscript",
        "text/livescript",
        "text/x-ecmascript",
        "text/x-javascript",
    }
)
REF_ATTRS = ("src", "href", "data", "poster", "xlink:href", "action", "formaction", "background")
SRCSET_ATTRS = ("srcset", "imagesrcset")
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


def _normalize_anchor(text: str) -> str:
    """Canonicalize an anchor or id for NFC/NFD- and GFM-exact lowercase matching."""
    return unicodedata.normalize("NFC", unicodedata.normalize("NFC", text).lower())


def _strip_md_emphasis_outside_code(text: str) -> str:
    """Strip Markdown emphasis markers outside inline code spans, keeping literal code tokens."""
    parts: list[str] = []
    cursor = 0
    for match in CODE_SPAN_RE.finditer(text):
        outside = text[cursor : match.start()].replace("`", "")
        parts.append(re.sub(r"(?<!\w)[*_~]+|[*_~]+(?!\w)", "", outside))
        parts.append(match.group(2))
        cursor = match.end()
    tail = text[cursor:].replace("`", "")
    parts.append(re.sub(r"(?<!\w)[*_~]+|[*_~]+(?!\w)", "", tail))
    return "".join(parts)


def github_slug(heading: str) -> str:
    """The anchor GitHub generates for a Markdown heading."""
    text = re.sub(r"!\[[^\]]*\]\([^)]*\)", "", heading)
    text = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", text)
    text = re.sub(r"\[([^\]]*)\]\[[^\]]*\]", r"\1", text)
    text = re.sub(r"<[^>]+>", "", text)
    text = _strip_md_emphasis_outside_code(text)
    folded = _normalize_anchor(text.strip())
    cleaned = "".join(
        ch
        for ch in folded
        if ch in "- " or ch.isalnum() or unicodedata.category(ch) in {"Mn", "Mc", "Pc"}
    )
    return cleaned.replace(" ", "-")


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
            anchors.add(_normalize_anchor(match.group(1) or match.group(2) or ""))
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


_SRCSET_DATA_NONB64_SEP_RE = re.compile(
    r",(?=(?:(?:https?|ftp|wss?|data|blob):|//|/|\.\.?/|[A-Za-z0-9_.-]+/[A-Za-z0-9_./-]+(?=$|[?#,\s])|[A-Za-z0-9_-]+\.[A-Za-z][A-Za-z0-9]{0,7}(?=$|[?#,\s])))",
    re.IGNORECASE,
)


def _split_srcset_token(token: str) -> list[str]:
    """Split a non-whitespace srcset URL token, preserving data: payloads while splitting unspaced candidates."""
    out: list[str] = []
    rem = token
    while rem:
        if rem.lower().startswith("data:"):
            comma = rem.find(",")
            if comma == -1:
                out.append(rem)
                break
            header = rem[:comma]
            payload = rem[comma + 1 :]
            if not payload:
                out.append(header)
                break
            if ";base64" in header.lower():
                sep = payload.find(",")
                if sep == -1:
                    out.append(rem)
                    break
                out.append(f"{header},{payload[:sep]}")
                rem = payload[sep + 1 :].lstrip(",")
            else:
                sep_m = _SRCSET_DATA_NONB64_SEP_RE.search(payload)
                if sep_m is None:
                    out.append(rem)
                    break
                out.append(f"{header},{payload[: sep_m.start()]}")
                rem = payload[sep_m.start() + 1 :].lstrip(",")
        else:
            sep = rem.find(",")
            if sep == -1:
                out.append(rem)
                break
            head = rem[:sep]
            if head:
                out.append(head)
            rem = rem[sep + 1 :].lstrip(",")
    return out


def _parse_srcset_urls(raw: str) -> list[str]:
    """Extract candidate URLs from an HTML srcset / imagesrcset attribute per WHATWG tokenization."""
    urls: list[str] = []
    pos = 0
    n = len(raw)
    while pos < n:
        while pos < n and raw[pos] in " \t\r\n\f,":
            pos += 1
        if pos >= n:
            break
        tok_end = pos
        while tok_end < n and raw[tok_end] not in " \t\r\n\f":
            tok_end += 1
        token = raw[pos:tok_end]
        had_trailing_comma = token.endswith(",")
        stripped = token.rstrip(",")
        if stripped:
            urls.extend(_split_srcset_token(stripped))
        pos = tok_end
        if had_trailing_comma:
            continue
        in_parens = False
        while pos < n:
            ch = raw[pos]
            if in_parens:
                if ch == ")":
                    in_parens = False
            elif ch == "(":
                in_parens = True
            elif ch == ",":
                pos += 1
                break
            pos += 1
    return urls


_EQ_SPACE_PCT_RE = re.compile(r"\s*%")
_EQ_PERCENT_WORD_RE = re.compile(r"(?<![A-Za-z])per\s*cent\b", re.IGNORECASE)
_EQ_THREE_QUARTERS_OF_RE = re.compile(
    r"(?<![A-Za-z0-9/.-])(?:three[-\s]+quarters?|3\s*/\s*4)\s+of\b",
    re.IGNORECASE,
)
_EQ_TWO_QUARTERS_OF_RE = re.compile(
    r"(?<![A-Za-z0-9/.-])(?:two[-\s]+quarters?|2\s*/\s*4)\s+of\b",
    re.IGNORECASE,
)
_EQ_HALF_OF_RE = re.compile(
    r"(?<![A-Za-z0-9/.-])(?:(?:(?:one|a)[-\s]+)?half|1\s*/\s*2)\s+of\b",
    re.IGNORECASE,
)
_EQ_QUARTER_OF_RE = re.compile(
    r"(?<![A-Za-z0-9/.-])(?:(?:(?:one|a)[-\s]+)?quarters?|1\s*/\s*4)\s+of\b",
    re.IGNORECASE,
)


def _canonicalize_equation_line(line: str) -> str:
    """Normalize Unicode/NFKC, '%', 'per cent', 'half of', and 'quarter(s) of' before doc/equation scanning."""
    canon = bs.normalize_unicode_text(unicodedata.normalize("NFKC", line))
    if "$" not in canon:
        return canon
    canon = _EQ_SPACE_PCT_RE.sub("%", canon)
    canon = _EQ_PERCENT_WORD_RE.sub("%", canon)
    canon = _EQ_SPACE_PCT_RE.sub("%", canon)
    canon = _EQ_THREE_QUARTERS_OF_RE.sub("75% of", canon)
    canon = _EQ_TWO_QUARTERS_OF_RE.sub("50% of", canon)
    canon = _EQ_HALF_OF_RE.sub("50% of", canon)
    canon = _EQ_QUARTER_OF_RE.sub("25% of", canon)
    return canon


class Validator:
    def __init__(self, root: Path, allow_empty: bool, *, strict: bool = False) -> None:
        if not isinstance(allow_empty, bool):
            raise TypeError(f"allow_empty_builds must be a bool, got {allow_empty!r}")
        if not isinstance(strict, bool):
            raise TypeError(f"strict must be a bool, got {strict!r}")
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
        self.check_so101_bom(load_issues)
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

    def check_so101_bom(self, load_issues: Sequence[bs.Issue]) -> None:
        """Run SO-101 electrical/variant/PD/SKU/USB-C hardware-trap validation fail-closed."""
        so101_bom = self.root / "builds/so-101/bom.csv"
        so101_tool = self.root / "builds/so-101/tools/verify_servos.py"
        if not so101_bom.is_file():
            return
        if any(i.level == "error" and i.path == "builds/so-101/bom.csv" for i in load_issues):
            return
        if not so101_tool.is_file():
            self.error(
                "build",
                "builds/so-101/tools/verify_servos.py",
                None,
                "missing SO-101 validator tool; cannot run SO-101 hardware-trap checks",
            )
            return
        try:
            vs_mod = _load_verify_servos(so101_tool)
        except Exception as exc:  # noqa: BLE001
            self.error(
                "build",
                "builds/so-101/tools/verify_servos.py",
                None,
                f"failed to load SO-101 validator: {exc}",
            )
            return
        validate_fn = getattr(vs_mod, "validate_bom_csv", None)
        if not callable(validate_fn):
            self.error(
                "build",
                "builds/so-101/tools/verify_servos.py",
                None,
                "SO-101 validator is missing callable validate_bom_csv()",
            )
            return
        try:
            rep = validate_fn(so101_bom)
        except Exception as exc:  # noqa: BLE001
            self.error(
                "build",
                "builds/so-101/tools/verify_servos.py",
                None,
                f"SO-101 validator raised while checking bom.csv: {exc}",
            )
            return
        for issue in rep.issues:
            if issue.severity != "ERROR":
                continue
            row_m = re.search(r"bom\.row\[(\d+)\]", issue.location)
            line_no = int(row_m.group(1)) if row_m is not None else None
            self.error(
                "trap",
                "builds/so-101/bom.csv",
                line_no,
                f"[{issue.code}] {issue.message}",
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
            self._anchors[path] = {_normalize_anchor(anchor) for anchor in found}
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
            and _normalize_anchor(unquote(fragment)) not in self.anchors(resolved)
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
            for attr in SRCSET_ATTRS:
                raw_srcset = tag.attrs.get(attr, "").strip()
                if not raw_srcset:
                    continue
                for candidate in _parse_srcset_urls(raw_srcset):
                    self.stats["html_refs"] += 1
                    if candidate.startswith("//") or NETWORK_SCHEME_RE.match(candidate):
                        self.error(
                            "html",
                            rel,
                            tag.line,
                            f"<{tag.name} {attr}> loads {candidate!r} from the network; "
                            "the page must stay self-contained",
                        )
                        continue
                    self.check_target(path, candidate, tag.line, "html", page=True)
            if tag.name == "meta" and tag.attrs.get("http-equiv", "").strip().lower() == "refresh":
                content = tag.attrs.get("content", "")
                ref_m = re.search(
                    r"(?:^|[;\s])url\s*=\s*(?:\"([^\"]*)\"|'([^']*)'|([^\s;]+))",
                    content,
                    flags=re.IGNORECASE,
                )
                if ref_m is not None:
                    refresh_url = (ref_m.group(1) or ref_m.group(2) or ref_m.group(3) or "").strip()
                    if refresh_url:
                        self.stats["html_refs"] += 1
                        if refresh_url.startswith("//") or NETWORK_SCHEME_RE.match(refresh_url):
                            self.error(
                                "html",
                                rel,
                                tag.line,
                                f'<meta http-equiv="refresh"> redirects to {refresh_url!r} on the '
                                "network; the page must stay self-contained",
                            )
                        else:
                            self.check_target(path, refresh_url, tag.line, "html", page=True)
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
            raw_kind = (
                next((g for g in kind_match.groups() if g is not None), "")
                if kind_match
                else ""
            )
            kind = html.unescape(raw_kind).split(";", 1)[0].strip().lower()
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
                    readme_path = self.root / "README.md"
                    if readme_path.is_file():
                        readme_text = bs.read_text(readme_path) or ""
                        if "## Total Kinematics designs" in readme_text:
                            tk_section = readme_text.split("## Total Kinematics designs", 1)[1]
                            tk_start_line = readme_text[: readme_text.index("## Total Kinematics designs")].count("\n") + 1
                            readme_rows: dict[str, tuple[int, str, str]] = {}
                            for off, rline in enumerate(tk_section.splitlines()):
                                if off > 0 and rline.startswith("## "):
                                    break
                                rrm = re.match(
                                    r"^\|\s*([A-Za-z0-9_-]+)\s*\|([^|]*)\|([^|]*)\|([^|]*)\|",
                                    rline,
                                )
                                if rrm and rrm.group(1).lower() not in {"design", "---"}:
                                    readme_rows[rrm.group(1).lower()] = (
                                        tk_start_line + off,
                                        rrm.group(3),
                                        rrm.group(4),
                                    )
                            for design in data.get("designs", ()):
                                if not isinstance(design, dict):
                                    continue
                                design_slug = design.get("slug")
                                if not isinstance(design_slug, str):
                                    continue
                                r_entry = readme_rows.get(design_slug.lower())
                                if r_entry is None:
                                    self.error(
                                        "sync",
                                        "README.md",
                                        tk_start_line,
                                        f"#portfolio-data lists {design_slug!r}, which has no row in "
                                        "README.md Total Kinematics designs table",
                                    )
                                    continue
                                r_line_no, bom_cell, limit_cell = r_entry
                                expected_amts: set[Decimal] = set()
                                cost_raw = design.get("cost_usd")
                                cost_dec = bs._decimal(cost_raw) if isinstance(cost_raw, str) else None
                                if cost_dec is not None:
                                    expected_amts.add(bs.to_money(cost_dec))
                                    full_cost = bs.usd(cost_dec)
                                    whole_cost = (
                                        f"${int(cost_dec):,}"
                                        if cost_dec == cost_dec.to_integral_value()
                                        else full_cost
                                    )
                                    if full_cost not in bom_cell and whole_cost not in bom_cell:
                                        self.error(
                                            "sync",
                                            "README.md",
                                            r_line_no,
                                            f"README Total Kinematics row for {design_slug!r} does "
                                            f"not match #portfolio-data cost {full_cost}",
                                        )
                                combined_cells = f"{bom_cell} | {limit_cell}"
                                for comp in design.get("compare", ()):
                                    if not isinstance(comp, dict):
                                        continue
                                    comp_raw = comp.get("usd")
                                    comp_dec = (
                                        bs._decimal(comp_raw) if isinstance(comp_raw, str) else None
                                    )
                                    if comp_dec is None:
                                        continue
                                    expected_amts.add(bs.to_money(comp_dec))
                                    full_comp = bs.usd(comp_dec)
                                    whole_comp = (
                                        f"${int(comp_dec):,}"
                                        if comp_dec == comp_dec.to_integral_value()
                                        else full_comp
                                    )
                                    if (
                                        full_comp not in combined_cells
                                        and whole_comp not in combined_cells
                                    ):
                                        self.error(
                                            "sync",
                                            "README.md",
                                            r_line_no,
                                            f"README Total Kinematics row for {design_slug!r} does "
                                            f"not match #portfolio-data compare figure {full_comp}",
                                        )
                                    if comp.get("limit") is True and cost_dec is not None and cost_dec > comp_dec:
                                        over_delta = bs.to_money(cost_dec - comp_dec)
                                        expected_amts.add(over_delta)
                                        if "over" in limit_cell.lower() and bs.usd(over_delta) not in limit_cell:
                                            self.error(
                                                "sync",
                                                "README.md",
                                                r_line_no,
                                                f"README Total Kinematics row for {design_slug!r} "
                                                f"over-budget delta does not match {bs.usd(over_delta)}",
                                            )
                                for usd_m in re.finditer(r"\$([0-9,]+(?:\.\d{2})?)", combined_cells):
                                    parsed = bs._decimal(usd_m.group(1).replace(",", ""))
                                    if parsed is None or bs.to_money(parsed) not in expected_amts:
                                        self.error(
                                            "sync",
                                            "README.md",
                                            r_line_no,
                                            f"README Total Kinematics row for {design_slug!r} has "
                                            f"unreconciled figure ${usd_m.group(1)} vs #portfolio-data",
                                        )
            elif kind in JS_SCRIPT_TYPES:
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

        def _row_by_id(build: bs.Build, row_id: str) -> bs.BomRow | None:
            for row in build.rows:
                if row.id == row_id:
                    return row
            return None

        pair_rows: list[bs.BomRow] = []
        pair_total: Decimal | None = None
        if "amazinghand" in by_slug:
            for extra_path, extra_rows in by_slug["amazinghand"].extra_boms:
                if extra_path.name == "bom_pair.csv":
                    pair_rows = list(extra_rows)
                    pair_total = sum((r.line_usd for r in pair_rows), bs.ZERO)
                    break

        so101 = by_slug.get("so-101")
        stringman = by_slug.get("stringman")
        amazinghand = by_slug.get("amazinghand")
        xlerobot = by_slug.get("xlerobot")
        rocky = by_slug.get("rocky-desk")
        hexapods = by_slug.get("hexapods")

        ws_unit = (
            row.unit_usd
            if so101 is not None and (row := _row_by_id(so101, "SO101-ELC-01")) is not None
            else None
        )
        psu_unit = (
            row.unit_usd
            if so101 is not None and (row := _row_by_id(so101, "SO101-PWR-01")) is not None
            else None
        )
        so101_fil_unit = (
            row.unit_usd
            if so101 is not None and (row := _row_by_id(so101, "SO101-FIL-01")) is not None
            else None
        )
        so101_cat_sums: dict[str, Decimal] = {}
        if so101 is not None:
            for row in so101.rows:
                so101_cat_sums[row.category] = so101_cat_sums.get(row.category, bs.ZERO) + row.line_usd
        so101_official_ref = (
            next(
                (
                    d
                    for lbl, raw in so101.info.compare
                    if "official" in lbl.lower() and (d := bs.parse_decimal(raw)) is not None
                ),
                Decimal("229.88"),
            )
            if so101 is not None and so101.info is not None
            else Decimal("229.88")
        )
        so101_wowrobo_ref = (
            next(
                (
                    d
                    for lbl, raw in so101.info.compare
                    if "wowrobo" in lbl.lower() and (d := bs.parse_decimal(raw)) is not None
                ),
                Decimal("259.00"),
            )
            if so101 is not None and so101.info is not None
            else Decimal("259.00")
        )
        so101_vs_wowrobo_delta = (
            so101.total - so101_wowrobo_ref if so101 is not None else None
        )
        so101_official_us = (
            so101.total
            - sum((r.line_usd for r in so101.rows if r.id in {"SO101-FIL-01", "SO101-VIS-01"}), bs.ZERO)
            if so101 is not None
            else None
        )
        sm_wave0 = (
            sum((r.line_usd for r in stringman.rows if r.lead >= 7), bs.ZERO)
            if stringman is not None
            else None
        )
        sm_wave1 = (
            sum((r.line_usd for r in stringman.rows if 0 < r.lead < 7), bs.ZERO)
            if stringman is not None
            else None
        )
        sm_rem = (
            sum(
                (r.line_usd for r in stringman.rows if r.id in {f"SM-{n:02d}" for n in range(9, 15)}),
                bs.ZERO,
            )
            if stringman is not None
            else None
        )
        sm_pis = (
            sum((r.line_usd for r in stringman.rows if r.id in {"SM-03", "SM-04"}), bs.ZERO)
            if stringman is not None
            else None
        )
        sm_assembled_ref = (
            next(
                (
                    d
                    for lbl, raw in stringman.info.compare
                    if "assembled" in lbl.lower() and (d := bs.parse_decimal(raw)) is not None
                ),
                Decimal("965.00"),
            )
            if stringman is not None and stringman.info is not None
            else Decimal("965.00")
        )
        sm_diy_ref = (
            next(
                (
                    d
                    for lbl, raw in stringman.info.compare
                    if "diy" in lbl.lower() and (d := bs.parse_decimal(raw)) is not None
                ),
                Decimal("655.00"),
            )
            if stringman is not None and stringman.info is not None
            else Decimal("655.00")
        )
        sm_upstream_ref = _STRINGMAN_UPSTREAM_BENCHMARK
        sm_motors_row = _row_by_id(stringman, "SM-01") if stringman is not None else None
        sm_pcbs_row = _row_by_id(stringman, "SM-02") if stringman is not None else None
        sm_cams_row = _row_by_id(stringman, "SM-05") if stringman is not None else None
        sm_servo_row = _row_by_id(stringman, "SM-06") if stringman is not None else None
        sm_psus_row = _row_by_id(stringman, "SM-07") if stringman is not None else None
        sm_sd_row = _row_by_id(stringman, "SM-08") if stringman is not None else None
        sm_servo_unit = sm_servo_row.unit_usd if sm_servo_row is not None else None
        sm_servo_line = sm_servo_row.line_usd if sm_servo_row is not None else None
        sm_servo_ali_ref: Decimal | None = None
        if sm_servo_row is not None:
            ali_m = re.search(
                r"vs\s+\$([0-9,]+\.\d{2})\s*/\s*\d+-day\s+upstream\s+AliExpress\s+quote",
                sm_servo_row.trap_warning,
            )
            if ali_m is not None:
                sm_servo_ali_ref = bs.parse_decimal(ali_m.group(1).replace(",", ""))
        sm_petg_unit = (
            row.unit_usd
            if stringman is not None and (row := _row_by_id(stringman, "SM-13")) is not None
            else None
        )
        sm_vs_assembled_delta = (
            sm_assembled_ref - stringman.total if stringman is not None else None
        )
        ah_addon_1psu = (
            ws_unit + psu_unit if ws_unit is not None and psu_unit is not None else None
        )
        ah_addon_2psu = (
            ws_unit + (2 * psu_unit) if ws_unit is not None and psu_unit is not None else None
        )
        ah_2psu_only = (2 * psu_unit) if psu_unit is not None else None
        ah_1h_standalone = (
            amazinghand.total + ah_addon_1psu
            if amazinghand is not None and ah_addon_1psu is not None
            else None
        )
        ah_pair_3rd_board = (
            pair_total + ws_unit
            if pair_total is not None and ws_unit is not None
            else None
        )
        ah_pair_1psu = (
            pair_total + ah_addon_1psu
            if pair_total is not None and ah_addon_1psu is not None
            else None
        )
        ah_pair_2psu = (
            pair_total + ah_addon_2psu
            if pair_total is not None and ah_addon_2psu is not None
            else None
        )
        ah_fil: Decimal | None = None
        ah_prorated_pla: Decimal | None = None
        ah_prorated_tpe: Decimal | None = None
        ah_prorated_1h: Decimal | None = None
        ah_prorated_pair: Decimal | None = None
        ah_parts_1h: Decimal | None = None
        ah_parts_pair: Decimal | None = None
        ah_rods_pins_bushings: Decimal | None = None
        ah_cables_wrist: Decimal | None = None
        ah_shared_hw_savings: Decimal | None = None
        ah_pair_cables_wrist: Decimal | None = None
        ah_seeed_ref = (
            next(
                (
                    d
                    for lbl, raw in amazinghand.info.compare
                    if "seeed" in lbl.lower() and (d := bs.parse_decimal(raw)) is not None
                ),
                Decimal("99.00"),
            )
            if amazinghand is not None and amazinghand.info is not None
            else Decimal("99.00")
        )
        ah_servos_usd: Decimal | None = None
        ah_servo_unit: Decimal | None = None
        if amazinghand is not None:
            ah_servo_row = _row_by_id(amazinghand, "ah-servo-scs0009")
            ah_servo_unit = ah_servo_row.unit_usd if ah_servo_row is not None else None
            ah_servos_usd = (
                ah_servo_row.line_usd
                if ah_servo_row is not None
                else sum((r.line_usd for r in amazinghand.rows if r.category == "actuators"), bs.ZERO)
            )
            ah_fil = sum((r.line_usd for r in amazinghand.rows if r.category == "filament"), bs.ZERO)
            ah_pla_row = _row_by_id(amazinghand, "ah-filament-pla")
            ah_tpe_row = _row_by_id(amazinghand, "ah-filament-tpe")
            ah_prorated_pla = (
                bs.to_money(ah_pla_row.line_usd * Decimal("0.18"))
                if ah_pla_row is not None
                else Decimal("2.70")
            )
            ah_prorated_tpe = (
                bs.to_money(ah_tpe_row.line_usd * Decimal("0.07"))
                if ah_tpe_row is not None
                else Decimal("1.96")
            )
            ah_prorated_1h = bs.to_money(ah_prorated_pla + ah_prorated_tpe)
            ah_prorated_pair = bs.to_money(2 * ah_prorated_1h)
            ah_parts_1h = bs.to_money(amazinghand.total - ah_fil + ah_prorated_1h)
            if pair_total is not None:
                ah_parts_pair = bs.to_money(pair_total - ah_fil + ah_prorated_pair)
            ah_rods_pins_bushings = bs.to_money(
                sum(
                    (
                        r.line_usd
                        for r in amazinghand.rows
                        if r.id
                        in {
                            "ah-rod-m2-threaded",
                            "ah-pins-d2x10",
                            "ah-pins-d2x16",
                            "ah-bushing-igus-gfm0608",
                        }
                    ),
                    bs.ZERO,
                )
            )
            ah_cables_wrist = bs.to_money(
                sum(
                    (
                        r.line_usd
                        for r in amazinghand.rows
                        if r.id in {"ah-bus-cables-3pin", "ah-wrist-mount-hw"}
                    ),
                    bs.ZERO,
                )
            )
            ah_shared_hw_savings = bs.to_money(
                sum(
                    (
                        r.line_usd
                        for r in amazinghand.rows
                        if r.id
                        in {
                            "ah-rod-m2-threaded",
                            "ah-pins-d2x10",
                            "ah-pins-d2x16",
                            "ah-fasteners-m2-m3",
                        }
                    ),
                    bs.ZERO,
                )
            )
            if pair_rows:
                ah_pair_cables_wrist = bs.to_money(
                    sum(
                        (
                            r.line_usd
                            for r in pair_rows
                            if r.id in {"ah-bus-cables-3pin", "ah-wrist-mount-hw"}
                        ),
                        bs.ZERO,
                    )
                )
        xle_upstream_ref = (
            next(
                (
                    d
                    for lbl, raw in xlerobot.info.compare
                    if "upstream" in lbl.lower() and (d := bs.parse_decimal(raw)) is not None
                ),
                Decimal("660.00"),
            )
            if xlerobot is not None and xlerobot.info is not None
            else Decimal("660.00")
        )
        xle_laptop_skip = (
            sum((r.line_usd for r in xlerobot.rows if r.id in {"XLE-06", "XLE-10B"}), bs.ZERO)
            if xlerobot is not None
            else None
        )
        xle_laptop_total = (
            xlerobot.total - xle_laptop_skip
            if xlerobot is not None and xle_laptop_skip is not None and xle_laptop_skip > bs.ZERO
            else None
        )
        xle_combined = (
            so101.total + xlerobot.total
            if so101 is not None and xlerobot is not None
            else None
        )
        xle_laptop_combined = (
            so101.total + xle_laptop_total
            if so101 is not None and xle_laptop_total is not None
            else None
        )
        rocky_pla = (
            sum(
                (r.line_usd for r in rocky.rows if r.id == "ROCKY-11" or r.category == "filament"),
                bs.ZERO,
            )
            if rocky is not None
            else None
        )
        rocky_no_pla = (
            rocky.total - rocky_pla
            if rocky is not None and rocky_pla is not None and rocky_pla > bs.ZERO
            else None
        )

        rocky_subsystems: dict[str, Decimal] = {}
        if rocky is not None:
            for label_key, row_ids in (
                ("Compute", {"ROCKY-01"}),
                ("Face Display", {"ROCKY-02"}),
                ("Audio In / Out", {"ROCKY-03", "ROCKY-04", "ROCKY-05"}),
                ("Pan / Tilt Neck", {"ROCKY-06", "ROCKY-08"}),
                ("Vision", {"ROCKY-07"}),
                ("Power & Proto", {"ROCKY-09", "ROCKY-10"}),
                ("Printed Shell", {"ROCKY-11"}),
            ):
                subtotal = sum((r.line_usd for r in rocky.rows if r.id in row_ids), bs.ZERO)
                if subtotal > bs.ZERO:
                    rocky_subsystems[label_key] = bs.to_money(subtotal)
        hex_cat_sums: dict[str, Decimal] = {}
        if hexapods is not None:
            for row in hexapods.rows:
                hex_cat_sums[row.category] = hex_cat_sums.get(row.category, bs.ZERO) + row.line_usd

        # Each anchor specifies (rel_path, regex, expected_per_capture_group, label, min_matches).
        # Every capture group in EVERY match (not just the first match) is checked unconditionally.
        anchors: list[tuple[str, str, tuple[Decimal, ...], str, int]] = []
        pct_anchors: list[tuple[str, str, tuple[Decimal, ...], bool, str, int]] = []
        registered_cost_docs: list[str] = []

        def _register_doc(rel: str) -> None:
            if rel not in registered_cost_docs:
                registered_cost_docs.append(rel)

        if so101 is not None:
            rel = "builds/so-101/SO101-BUILD.md"
            _register_doc(rel)
            anchors.extend(
                (
                    (
                        rel,
                        r"\(over the \$([0-9,]+(?:\.\d{2})?) WowRobo kit\)",
                        (so101_wowrobo_ref,),
                        "SO-101 status header WowRobo kit benchmark",
                        1,
                    ),
                    (
                        rel,
                        r"^\|\s*\*\*Official SO-101 pair BOM \(Alibaba baseline\)\*\*[^|\n]*\|[^|\n]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                        (so101_official_ref,),
                        "SO-101 official Alibaba BOM benchmark",
                        1,
                    ),
                    (
                        rel,
                        r"Not in official \$([0-9,]+\.\d{2}) BOM",
                        (so101_official_ref,),
                        "SO-101 filament/camera official BOM note",
                        2,
                    ),
                    (
                        rel,
                        r"^\|\s*\*\*Honest all-in US-retail self-source total\*\*[^|\n]*\|[^|\n]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                        (so101.total,),
                        "SO-101 all-in BOM total",
                        1,
                    ),
                    (
                        rel,
                        r"^###\s+Self-Source\s*\(\$([0-9,]+\.\d{2})\s+US Retail[^\n]*vs WowRobo Unassembled Pair Kit\s*\(\$([0-9,]+(?:\.\d{2})?)\)",
                        (so101.total, so101_wowrobo_ref),
                        "SO-101 self-source heading total & WowRobo benchmark",
                        1,
                    ),
                    (
                        rel,
                        r"\*\*WowRobo \$([0-9,]+(?:\.\d{2})?) kit\*\*",
                        (so101_wowrobo_ref,),
                        "SO-101 WowRobo kit bullet benchmark",
                        1,
                    ),
                )
            )
            if ws_unit is not None and psu_unit is not None and ah_addon_1psu is not None:
                anchors.append(
                    (
                        rel,
                        r"3rd\s+`WS-25514`\s+board\s+`\+\$([0-9,]+\.\d{2})`\s*\+\s*dedicated\s+`5 V / 5 A`\s+`PSU-5V-5A-5521`\s+`\+\$([0-9,]+\.\d{2})`\s*=\s*`\+\$([0-9,]+\.\d{2})`",
                        (ws_unit, psu_unit, ah_addon_1psu),
                        "SO-101 AmazingHand simultaneous add-on breakdown",
                        1,
                    )
                )
            if so101_official_us is not None:
                anchors.append(
                    (
                        rel,
                        r"^\|\s*\*\*US retail repriced official parts\*\*[^|\n]*\|[^|\n]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                        (so101_official_us,),
                        "SO-101 US-retail official parts subtotal",
                        1,
                    )
                )
            if all(
                cat in so101_cat_sums
                for cat in ("actuators", "electronics", "power", "wiring", "hardware", "tools")
            ):
                anchors.append(
                    (
                        rel,
                        r"`actuators`\s*\(\$([0-9,]+\.\d{2})\)\s*\+\s*`electronics`\s*\(\$([0-9,]+\.\d{2})\)\s*\+\s*`power`\s*\(\$([0-9,]+\.\d{2})\)\s*\+\s*`wiring`\s*\(\$([0-9,]+\.\d{2})\)\s*\+\s*`hardware`\s*\(\$([0-9,]+\.\d{2})\)\s*\+\s*`tools`\s*\(\$([0-9,]+\.\d{2})\)",
                        (
                            so101_cat_sums["actuators"],
                            so101_cat_sums["electronics"],
                            so101_cat_sums["power"],
                            so101_cat_sums["wiring"],
                            so101_cat_sums["hardware"],
                            so101_cat_sums["tools"],
                        ),
                        "SO-101 US-retail category subtotals",
                        1,
                    )
                )
            if "filament" in so101_cat_sums:
                anchors.append(
                    (
                        rel,
                        r"^\|\s*\*\*3D printing filament\*\*[^|\n]*\|[^|\n]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                        (so101_cat_sums["filament"],),
                        "SO-101 filament BOM line",
                        1,
                    )
                )
            if "vision" in so101_cat_sums:
                anchors.append(
                    (
                        rel,
                        r"^\|\s*\*\*Vision camera\*\*[^|\n]*\|[^|\n]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                        (so101_cat_sums["vision"],),
                        "SO-101 vision camera BOM line",
                        1,
                    )
                )
            if so101_fil_unit is not None:
                printing_rel = "builds/so-101/PRINTING.md"
                _register_doc(printing_rel)
                anchors.append(
                    (
                        printing_rel,
                        r"Buy 2× 1 kg PLA\+ spools up front \(\+\$([0-9,]+(?:\.\d{2})?)\)",
                        (so101_fil_unit,),
                        "SO-101 PRINTING.md spare PLA+ spool cost",
                        1,
                    )
                )
            if xlerobot is not None:
                anchors.append(
                    (
                        rel,
                        r"XLeRobot \(Phase 2\):[^`\n]*`\$([0-9,]+\.\d{2})`\s+realistic US-retail incremental",
                        (xlerobot.total,),
                        "SO-101 cross-ref XLeRobot incremental total",
                        1,
                    )
                )
            if xle_laptop_total is not None:
                anchors.append(
                    (
                        rel,
                        r"XLeRobot \(Phase 2\):[^\n]*or\s+`\$([0-9,]+\.\d{2})`\s+laptop-on-shelf",
                        (xle_laptop_total,),
                        "SO-101 cross-ref XLeRobot laptop-on-shelf total",
                        1,
                    )
                )

        if stringman is not None:
            rel = "builds/stringman/STRINGMAN-BUILD.md"
            _register_doc(rel)
            anchors.extend(
                (
                    (
                        rel,
                        r"^\|\s*\*\*Total\*\*\s*\|\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                        (stringman.total,),
                        "Stringman BOM table total",
                        1,
                    ),
                    (
                        rel,
                        r"totalling\s+\$([0-9,]+\.\d{2})\b",
                        (stringman.total,),
                        "Stringman intro BOM total",
                        1,
                    ),
                    (
                        rel,
                        r"\$([0-9,]+\.\d{2})\s+repo BOM\b",
                        (stringman.total,),
                        "Stringman repo BOM reference",
                        3,
                    ),
                    (
                        rel,
                        r"unified cross-BOM `STS3215-C001` `\$([0-9,]+\.\d{2})` pricing vs `\$([0-9,]+\.\d{2})` upstream Neufangled BOM benchmark",
                        (sm_servo_unit, sm_upstream_ref),
                        "Stringman intro unified STS3215-C001 unit price & upstream Neufangled benchmark",
                        1,
                    )
                    if sm_servo_unit is not None
                    else (
                        rel,
                        r"vs\s+`\$([0-9,]+\.\d{2})`\s+upstream Neufangled BOM benchmark",
                        (sm_upstream_ref,),
                        "Stringman intro upstream Neufangled benchmark",
                        1,
                    ),
                    (
                        rel,
                        r"^\|\s*DIY hardware kit\s*\|\s*\$([0-9,]+(?:\.\d{2})?)\s*\|",
                        (sm_diy_ref,),
                        "Stringman route table DIY hardware kit benchmark",
                        1,
                    ),
                    (
                        rel,
                        r"\$([0-9,]+\.\d{2})\s+repo BOM\s*\(\$([0-9,]+\.\d{2})\s+upstream listed prices\)",
                        (stringman.total, sm_upstream_ref),
                        "Stringman route table repo BOM & upstream listed benchmark",
                        1,
                    ),
                )
            )
            if sm_vs_assembled_delta is not None and sm_vs_assembled_delta > bs.ZERO:
                anchors.append(
                    (
                        rel,
                        r"^\|\s*Assembled unit\s*\|\s*\$([0-9,]+(?:\.\d{2})?)\b[^\n]*Rejected:\s*\$([0-9,]+\.\d{2})\s+more than self-sourcing at repo BOM prices\s*\(\$([0-9,]+\.\d{2})\s+vs\s+\$([0-9,]+\.\d{2})\s+upstream\)",
                        (
                            sm_assembled_ref,
                            sm_vs_assembled_delta,
                            sm_assembled_ref - sm_upstream_ref,
                            sm_upstream_ref,
                        ),
                        "Stringman assembled benchmark, savings delta & upstream reference",
                        1,
                    )
                )
            if sm_servo_unit is not None and sm_servo_line is not None:
                if sm_servo_ali_ref is not None:
                    anchors.append(
                        (
                            rel,
                            r"^\|\s*STS3215-C001 gripper servos[^\n]*unified\s+\$([0-9,]+\.\d{2})\s+vs\s+\$([0-9,]+\.\d{2})\s+AliExpress ref\)\s*\|\s*SM-06\s*\|\s*\$([0-9,]+\.\d{2})\s*\|",
                            (sm_servo_unit, sm_servo_ali_ref, sm_servo_line),
                            "Stringman BOM table SM-06 unified unit price, AliExpress ref & line total",
                            1,
                        )
                    )
                else:
                    sm_doc_text = bs.read_text(self.root / rel) or ""
                    ali_doc_m = re.search(
                        r"^\|\s*STS3215-C001 gripper servos[^\n]*AliExpress ref[^\n]*\|\s*SM-06\s*\|",
                        sm_doc_text,
                        flags=re.MULTILINE,
                    )
                    if ali_doc_m is not None:
                        ali_line = sm_doc_text.count("\n", 0, ali_doc_m.start()) + 1
                        self.error(
                            "sync",
                            rel,
                            ali_line,
                            "SM-06 AliExpress ref in doc cannot be reconciled because "
                            "builds/stringman/bom.csv SM-06 trap_warning omits a parseable "
                            "upstream AliExpress quote",
                        )
                    else:
                        anchors.append(
                            (
                                rel,
                                r"^\|\s*STS3215-C001 gripper servos[^\n]*unified\s+\$([0-9,]+\.\d{2})[^\n]*\|\s*SM-06\s*\|\s*\$([0-9,]+\.\d{2})\s*\|",
                                (sm_servo_unit, sm_servo_line),
                                "Stringman BOM table SM-06 unified unit price & line total",
                                1,
                            )
                        )
            for sm_id, sm_row, sm_lbl in (
                ("SM-01", sm_motors_row, "Stringman BOM table SM-01 motors row"),
                ("SM-02", sm_pcbs_row, "Stringman BOM table SM-02 PCBs/wires row"),
                ("SM-05", sm_cams_row, "Stringman BOM table SM-05 cameras row"),
                ("SM-07", sm_psus_row, "Stringman BOM table SM-07 24 V supplies row"),
                ("SM-08", sm_sd_row, "Stringman BOM table SM-08 microSD row"),
                ("SM-15", _row_by_id(stringman, "SM-15"), "Stringman BOM table SM-15 carry-over row"),
            ):
                if sm_row is not None:
                    anchors.append(
                        (
                            rel,
                            rf"\|\s*{sm_id}\s*\|\s*\$([0-9,]+\.\d{{2}})\s*\|",
                            (sm_row.line_usd,),
                            sm_lbl,
                            1,
                        )
                    )
            if sm_pis is not None and sm_pis > bs.ZERO:
                anchors.append(
                    (
                        rel,
                        r"\|\s*SM-03,\s*SM-04\s*\|\s*\$([0-9,]+\.\d{2})\s*\|",
                        (sm_pis,),
                        "Stringman Pi boards subtotal",
                        1,
                    )
                )
            if sm_rem is not None and sm_rem > bs.ZERO:
                anchors.extend(
                    (
                        (
                            rel,
                            r"\|\s*SM-09 to SM-14\s*\|\s*\$([0-9,]+\.\d{2})\s*\|",
                            (sm_rem,),
                            "Stringman SM-09..SM-14 remainder table row",
                            1,
                        ),
                        (
                            rel,
                            r"The\s+\$([0-9,]+\.\d{2})\s+remainder total is fixed by the BOM",
                            (sm_rem,),
                            "Stringman SM-09..SM-14 remainder note",
                            1,
                        ),
                        (
                            rel,
                            r"replace the\s+\$([0-9,]+\.\d{2})\s+allocation",
                            (sm_rem,),
                            "Stringman SM-09..SM-14 remainder checklist",
                            1,
                        ),
                    )
                )
            sched_rel = "builds/stringman/ORDER_SCHEDULE.md"
            _register_doc(sched_rel)
            anchors.extend(
                (
                    (
                        sched_rel,
                        r"totals\s+\*\*\$([0-9,]+\.\d{2})\*\*",
                        (stringman.total,),
                        "Stringman order schedule intro total",
                        1,
                    ),
                    (
                        sched_rel,
                        r"upstream Neufangled listed benchmark is `\$([0-9,]+\.\d{2})`",
                        (sm_upstream_ref,),
                        "Stringman order schedule upstream Neufangled benchmark",
                        1,
                    ),
                    (
                        sched_rel,
                        r"^\|\s*\*\*Total at BOM listed prices\*\*\s*\|[^|\n]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                        (stringman.total,),
                        "Stringman order schedule summary total",
                        1,
                    ),
                )
            )
            if sm_servo_unit is not None and sm_petg_unit is not None:
                anchors.append(
                    (
                        sched_rel,
                        r"unified `\$([0-9,]+\.\d{2})` `STS3215-C001` and `\$([0-9,]+\.\d{2})` `PETG-1KG` pricing",
                        (sm_servo_unit, sm_petg_unit),
                        "Stringman order schedule unified servo & PETG pricing",
                        1,
                    )
                )
            if sm_wave0 is not None and sm_wave0 > bs.ZERO:
                anchors.extend(
                    (
                        (
                            sched_rel,
                            r"Wave 0 subtotal:\s*\*\*\$([0-9,]+\.\d{2})\*\*",
                            (sm_wave0,),
                            "Stringman Wave 0 subtotal",
                            1,
                        ),
                        (
                            sched_rel,
                            r"^\|\s*Wave 0\s*\|[^|\n]*\|\s*\$([0-9,]+\.\d{2})\s*\|",
                            (sm_wave0,),
                            "Stringman Totals table Wave 0 subtotal",
                            1,
                        ),
                    )
                )
            if sm_wave1 is not None and sm_wave1 > bs.ZERO:
                anchors.extend(
                    (
                        (
                            sched_rel,
                            r"Wave 1 subtotal:\s*\*\*\$([0-9,]+\.\d{2})\*\*",
                            (sm_wave1,),
                            "Stringman Wave 1 subtotal",
                            1,
                        ),
                        (
                            sched_rel,
                            r"^\|\s*Wave 1\s*\|[^|\n]*\|\s*\$([0-9,]+\.\d{2})\s*\|",
                            (sm_wave1,),
                            "Stringman Totals table Wave 1 subtotal",
                            1,
                        ),
                    )
                )
            if sm_rem is not None and sm_rem > bs.ZERO:
                anchors.append(
                    (
                        sched_rel,
                        r"The split of the\s+\$([0-9,]+\.\d{2})\s+remainder across SM-09 to SM-14",
                        (sm_rem,),
                        "Stringman order schedule remainder note",
                        1,
                    )
                )
            for sm_row in stringman.rows:
                if sm_row.id == "SM-15":
                    anchors.append(
                        (
                            sched_rel,
                            r"^\|\s*Carry-over\s*\|\s*SM-15\s*\|\s*\$([0-9,]+\.\d{2})\s*\|",
                            (sm_row.line_usd,),
                            "Stringman order schedule SM-15 carry-over row",
                            1,
                        )
                    )
                elif re.fullmatch(r"SM-\d{2}", sm_row.id):
                    anchors.append(
                        (
                            sched_rel,
                            rf"^\|\s*{re.escape(sm_row.id)}\s*\|[^|\n]*\|[^|\n]*\|\s*\$([0-9,]+\.\d{{2}})\s*\|",
                            (sm_row.line_usd,),
                            f"Stringman order schedule {sm_row.id} line total",
                            1,
                        )
                    )

        if amazinghand is not None:
            bom_rel = "builds/amazinghand/AMAZINGHAND-BOM.md"
            guide_rel = "builds/amazinghand/BUILD_GUIDE.md"
            _register_doc(bom_rel)
            _register_doc(guide_rel)
            anchors.extend(
                (
                    (
                        bom_rel,
                        r"^\|\s*\*\*TOTAL \(1-Hand Whole-Spool Checkout\)\*\*[^|\n]*\|[^|\n]*\|[^|\n]*\|[^|\n]*\|[^|\n]*\|[^|\n]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                        (amazinghand.total,),
                        "AmazingHand 1-hand BOM total",
                        1,
                    ),
                    (
                        bom_rel,
                        r"\*\*1-Hand Self-Sourced \(Whole-Spool Checkout\)\*\*\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*",
                        (amazinghand.total,),
                        "AmazingHand summary 1-hand total",
                        1,
                    ),
                    (
                        bom_rel,
                        r"One-Hand Self-Sourced BOM — Exact\s+`\$([0-9,]+\.\d{2})`",
                        (amazinghand.total,),
                        "AmazingHand section 3 heading total",
                        1,
                    ),
                    (
                        bom_rel,
                        r"of\s+`\$([0-9,]+\.\d{2})`\s+checkout",
                        (amazinghand.total,),
                        "AmazingHand bucket checkout reference",
                        1,
                    ),
                    (
                        bom_rel,
                        r"Not Included in\s+`\$([0-9,]+\.\d{2})`\s+Base",
                        (amazinghand.total,),
                        "AmazingHand add-on base reference",
                        1,
                    ),
                    (
                        bom_rel,
                        r"^\|\s*\*\*Cost \(USD\)\*\*\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s+checkout",
                        (amazinghand.total,),
                        "AmazingHand comparison table 1-hand total",
                        1,
                    ),
                    (
                        bom_rel,
                        r"^\|\s*\*\*Alternative Benchmark\*\*\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s+Seeed Studio",
                        (ah_seeed_ref,),
                        "AmazingHand summary table Seeed kit benchmark",
                        1,
                    ),
                    (
                        bom_rel,
                        r"vs\.\s+Seeed\s+`?\$([0-9,]+(?:\.\d{2})?)`?\s+Complete Kit",
                        (ah_seeed_ref,),
                        "AmazingHand section 5 Seeed kit heading benchmark",
                        1,
                    ),
                    (
                        bom_rel,
                        r"`\$([0-9,]+(?:\.\d{2})?)`\s+kit is right-hand",
                        (ah_seeed_ref,),
                        "AmazingHand comparison table Seeed kit right-hand note",
                        1,
                    ),
                    (
                        bom_rel,
                        r"Seeed's\s+\*\*\$([0-9,]+(?:\.\d{2})?)\s+complete kit undercuts self-sourcing\s*\(\$([0-9,]+\.\d{2})\s+whole-spool\s*/\s*\$([0-9,]+\.\d{2})\s+parts basis\)\s+by\s+\$([0-9,]+\.\d{2})\s+checkout\s*\(\$([0-9,]+\.\d{2})\s+parts basis\)\*\*",
                        (
                            ah_seeed_ref,
                            amazinghand.total,
                            ah_parts_1h,
                            bs.to_money(amazinghand.total - ah_seeed_ref),
                            bs.to_money(ah_parts_1h - ah_seeed_ref),
                        ),
                        "AmazingHand takeaway Seeed kit benchmark, self-source totals & checkout/parts deltas",
                        1,
                    )
                    if ah_parts_1h is not None
                    else (
                        bom_rel,
                        r"Seeed's\s+\*\*\$([0-9,]+(?:\.\d{2})?)\s+complete kit\b",
                        (ah_seeed_ref,),
                        "AmazingHand takeaway Seeed kit benchmark",
                        1,
                    ),
                    (
                        bom_rel,
                        r"`\$([0-9,]+(?:\.\d{2})?)`\s+Seeed(?:\s+right-hand)?\s+kit\b",
                        (ah_seeed_ref,),
                        "AmazingHand prose Seeed kit benchmark",
                        2,
                    ),
                )
            )
            _register_doc("ROADMAP.md")
            anchors.extend(
                (
                    (
                        sync_docs.README,
                        r"\[AMAZINGHAND-BOM\.md\]\(builds/amazinghand/AMAZINGHAND-BOM\.md\):\s*sourcing and the \$([0-9,]+(?:\.\d{2})?) kit comparison",
                        (ah_seeed_ref,),
                        "README guides table AmazingHand Seeed kit benchmark",
                        1,
                    ),
                    (
                        "ROADMAP.md",
                        r"the\s+\$([0-9,]+(?:\.\d{2})?)\s+Seeed(?:\s+right-hand)?\s+kit\b",
                        (ah_seeed_ref,),
                        "ROADMAP AmazingHand Seeed kit benchmark",
                        2,
                    ),
                )
            )
            if (
                ah_servos_usd is not None
                and ah_servos_usd > bs.ZERO
                and amazinghand.total > bs.ZERO
                and ah_parts_1h is not None
                and ah_parts_1h > bs.ZERO
            ):
                ah_servo_checkout_pct = (
                    (ah_servos_usd * Decimal(100)) / amazinghand.total
                ).quantize(Decimal("0.1"), rounding=ROUND_HALF_UP)
                ah_servo_parts_pct = (
                    (ah_servos_usd * Decimal(100)) / ah_parts_1h
                ).quantize(Decimal("0.1"), rounding=ROUND_HALF_UP)
                pct_anchors.append(
                    (
                        bom_rel,
                        (
                            r"\*\*Servos:\*\*\s*`\$[0-9,]+\.\d{2}`\s*"
                            r"\(`(\d+\.\d)%`\s+of\s+`\$[0-9,]+\.\d{2}`\s+checkout;\s*"
                            r"`(\d+\.\d)%`\s+of\s+`\$[0-9,]+\.\d{2}`\s+parts basis\)"
                        ),
                        (ah_servo_checkout_pct, ah_servo_parts_pct),
                        False,
                        "AmazingHand servo share percentages (checkout & parts basis)",
                        1,
                    )
                )
            if pair_total is not None:
                anchors.extend(
                    (
                        (
                            bom_rel,
                            r"^\|\s*\*\*Pair Whole-Spool Checkout \(`bom_pair\.csv`\)\*\*\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                            (pair_total,),
                            "AmazingHand pair BOM table total",
                            1,
                        ),
                        (
                            bom_rel,
                            r"\*\*Pair Self-Sourced \(Whole-Spool Checkout\)\*\*\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*",
                            (pair_total,),
                            "AmazingHand summary pair total",
                            1,
                        ),
                        (
                            bom_rel,
                            r"Pair Self-Sourced BOM \(`\$([0-9,]+\.\d{2})`\s+Whole-Spool Checkout",
                            (pair_total,),
                            "AmazingHand section 4 heading pair total",
                            1,
                        ),
                        (
                            bom_rel,
                            r"^\|\s*\*\*Cost \(USD\)\*\*[^|\n]*\|[^|\n]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s+checkout",
                            (pair_total,),
                            "AmazingHand comparison table pair total",
                            1,
                        ),
                    )
                )
            if ah_rods_pins_bushings is not None and ah_rods_pins_bushings > bs.ZERO:
                anchors.append(
                    (
                        bom_rel,
                        r"\*\*Threaded rod \+ pivot pins \+ igus bushings:\*\*[^=\n]*=\s*\$([0-9,]+\.\d{2})`",
                        (ah_rods_pins_bushings,),
                        "AmazingHand threaded rod + pins + bushings subtotal",
                        1,
                    )
                )
            if ah_cables_wrist is not None and ah_cables_wrist > bs.ZERO:
                anchors.append(
                    (
                        bom_rel,
                        r"\*\*Bus cables & SO-ARM wrist hardware:\*\*[^=\n]*=\s*\$([0-9,]+\.\d{2})`",
                        (ah_cables_wrist,),
                        "AmazingHand bus cables & wrist hardware subtotal",
                        1,
                    )
                )
            if ah_fil is not None and ah_fil > bs.ZERO:
                anchors.append(
                    (
                        bom_rel,
                        r"\*\*Whole-spool filament checkout[^:\n]*:\*\*[^=\n]*=\s*\$([0-9,]+\.\d{2})`",
                        (ah_fil,),
                        "AmazingHand whole-spool filament subtotal",
                        1,
                    )
                )
            if ah_shared_hw_savings is not None and ah_fil is not None:
                anchors.append(
                    (
                        bom_rel,
                        r"saving\s+`\$([0-9,]+\.\d{2})`\)[^\n]*saving\s+`\$([0-9,]+\.\d{2})`",
                        (ah_shared_hw_savings, ah_fil),
                        "AmazingHand pair amortized hardware & filament savings",
                        1,
                    )
                )
            if ah_shared_hw_savings is not None and ah_pair_cables_wrist is not None:
                anchors.append(
                    (
                        bom_rel,
                        r"shared rods/pins/fasteners \(`\$([0-9,]+\.\d{2})`\),\s*2× cables/wrist hw \(`\$([0-9,]+\.\d{2})`\)",
                        (ah_shared_hw_savings, ah_pair_cables_wrist),
                        "AmazingHand pair table hardware & cables breakdown",
                        1,
                    )
                )
            if ah_1h_standalone is not None and ah_addon_1psu is not None:
                anchors.extend(
                    (
                        (
                            bom_rel,
                            r"\(`\+\$([0-9,]+\.\d{2})`\s+standalone\s*=\s*`\$([0-9,]+\.\d{2})`\)",
                            (ah_addon_1psu, ah_1h_standalone),
                            "AmazingHand 1-hand standalone carry-over delta & total",
                            1,
                        ),
                        (
                            guide_rel,
                            r"dedicated 3rd WS-25514 board \+ dedicated 5 V / 5 A PSU,\s*\+\$([0-9,]+\.\d{2})\)",
                            (ah_addon_1psu,),
                            "AmazingHand BUILD_GUIDE CLI example add-on delta",
                            1,
                        ),
                    )
                )
            if ah_pair_3rd_board is not None:
                anchors.extend(
                    (
                        (
                            bom_rel,
                            r"\*\*Pair with 3rd Driver Board \(Sequential PSU\)\*\*\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*",
                            (ah_pair_3rd_board,),
                            "AmazingHand summary pair + 3rd board total",
                            1,
                        ),
                        (
                            bom_rel,
                            r"^\|\s*\*\*Pair Cash-Out \(with 3rd driver board, sequential 5 V PSU\)\*\*\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                            (ah_pair_3rd_board,),
                            "AmazingHand pair + 3rd board table total",
                            1,
                        ),
                        (
                            bom_rel,
                            r"\(`\$([0-9,]+\.\d{2})`\s+w/\s+3rd board",
                            (ah_pair_3rd_board,),
                            "AmazingHand comparison pair + 3rd board total",
                            1,
                        ),
                    )
                )
            if (
                ws_unit is not None
                and psu_unit is not None
                and ah_2psu_only is not None
                and ah_addon_1psu is not None
                and ah_addon_2psu is not None
                and ah_1h_standalone is not None
                and ah_pair_1psu is not None
                and ah_pair_2psu is not None
            ):
                anchors.extend(
                    (
                        (
                            bom_rel,
                            r"^\|\s*3rd Waveshare Serial Bus Servo Driver Board \(`WS-25514`\)\s*\|\s*\$([0-9,]+\.\d{2})\s*\|",
                            (ws_unit,),
                            "AmazingHand optional table 3rd WS-25514 price",
                            1,
                        ),
                        (
                            bom_rel,
                            r"^\|\s*Dedicated 5 V / 5 A DC Power Adapter \(`PSU-5V-5A-5521`\)\s*\|\s*\$([0-9,]+\.\d{2})\s+ea\s*\|[^\n]*\*\*1× \(`\$([0-9,]+\.\d{2})`\)\*\*[^\n]*\*\*2× \(`\$([0-9,]+\.\d{2})`,",
                            (psu_unit, psu_unit, ah_2psu_only),
                            "AmazingHand optional table PSU unit / 1x / 2x prices",
                            1,
                        ),
                        (
                            bom_rel,
                            r"add a 4th `WS-25514` at `\$([0-9,]+\.\d{2})`",
                            (ws_unit,),
                            "AmazingHand split-rail 4th WS-25514 price",
                            1,
                        ),
                        (
                            bom_rel,
                            r"^\|\s*Add optional 3rd Waveshare driver board \(`WS-25514`\)\s*\|\s*`\+\$([0-9,]+\.\d{2})`\s*\|",
                            (ws_unit,),
                            "AmazingHand pair table 3rd WS-25514 add-on price",
                            1,
                        ),
                        (
                            bom_rel,
                            r"^\|\s*\*\*Driver Board & PSU\*\*\s*\|[^|\n]*`\+\$([0-9,]+\.\d{2})`\s+opt\. 3rd board;\s*`\+\$([0-9,]+\.\d{2})`\s+ded\. 5 V PSU\)\s*\|[^|\n]*`\+\$([0-9,]+\.\d{2})`\s+opt\. 3rd board;\s*`\+\$([0-9,]+\.\d{2})`\s+for 2× ded\. 5 V/5 A PSUs,\s*or\s*`\+\$([0-9,]+\.\d{2})`\s+1-PSU bench-verified\)",
                            (ws_unit, psu_unit, ws_unit, ah_2psu_only, psu_unit),
                            "AmazingHand comparison table Driver Board & PSU add-on deltas",
                            1,
                        ),
                        (
                            bom_rel,
                            r"1 per hand — `\+\$([0-9,]+\.\d{2})`\s*=\s*\*\*\$([0-9,]+\.\d{2})\*\*,\s*or\s*`\+\$([0-9,]+\.\d{2})`\s*=\s*\*\*\$([0-9,]+\.\d{2})\*\*",
                            (ah_addon_2psu, ah_pair_2psu, ah_addon_1psu, ah_pair_1psu),
                            "AmazingHand summary pair 2-PSU & 1-PSU deltas/totals",
                            1,
                        ),
                        (
                            bom_rel,
                            r"\*\*`\+\$([0-9,]+\.\d{2})`\s+total\*\*\s*->\s*\*\*`\$([0-9,]+\.\d{2})`\*\*\s+for 1 hand[^\n]*\*\*`\+\$([0-9,]+\.\d{2})`\s+total\*\*\s*->\s*\*\*`\$([0-9,]+\.\d{2})`\*\*\s+recommended baseline",
                            (ah_addon_1psu, ah_1h_standalone, ah_addon_2psu, ah_pair_2psu),
                            "AmazingHand dual-bus add-on 1-hand & pair 2-PSU deltas/totals",
                            1,
                        ),
                        (
                            bom_rel,
                            r"not in\s+`\$([0-9,]+\.\d{2})`\s+PSU\+board tally",
                            (ah_pair_2psu,),
                            "AmazingHand split-rail bench-stock tally reference",
                            1,
                        ),
                        (
                            bom_rel,
                            r"before power-on;\s*`\+\$([0-9,]+\.\d{2})`\s*->\s*`\$([0-9,]+\.\d{2})`\)",
                            (ah_addon_2psu, ah_pair_2psu),
                            "AmazingHand split-rail note 2-PSU delta & total",
                            1,
                        ),
                        (
                            bom_rel,
                            r"single `5 V / 5 A` brick \(`\+\$([0-9,]+\.\d{2})`\s*->\s*`\$([0-9,]+\.\d{2})`\)",
                            (ah_addon_1psu, ah_pair_1psu),
                            "AmazingHand split-rail note 1-PSU downgrade delta & total",
                            1,
                        ),
                        (
                            bom_rel,
                            r"`\+\$([0-9,]+\.\d{2})`\s*\+\s*2×\s*`5 V / 5 A`\s*`PSU-5V-5A-5521`\s*`\+\$([0-9,]+\.\d{2})`\s*=\s*`\+\$([0-9,]+\.\d{2})`\)\*\*\s*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*[^\n]*single-PSU downgrade \(`\+\$([0-9,]+\.\d{2})`\):\s*\*\*`\$([0-9,]+\.\d{2})`\*\*",
                            (
                                ws_unit,
                                ah_2psu_only,
                                ah_addon_2psu,
                                ah_pair_2psu,
                                ah_addon_1psu,
                                ah_pair_1psu,
                            ),
                            "AmazingHand pair table simultaneous 2-PSU & 1-PSU breakdown",
                            1,
                        ),
                        (
                            bom_rel,
                            r"`\$([0-9,]+\.\d{2})`\s+pair simultaneous w/ 2 PSUs,\s*or\s*`\$([0-9,]+\.\d{2})`\s+1-PSU bench-verified",
                            (ah_pair_2psu, ah_pair_1psu),
                            "AmazingHand comparison table pair 2-PSU & 1-PSU totals",
                            1,
                        ),
                        (
                            guide_rel,
                            r"Teleop / ACT;\s*`\+\$([0-9,]+\.\d{2})`\s+for 1 hand,\s*`\+\$([0-9,]+\.\d{2})`\s+baseline for a pair",
                            (ah_addon_1psu, ah_addon_2psu),
                            "AmazingHand BUILD_GUIDE Option B heading deltas",
                            1,
                        ),
                        (
                            guide_rel,
                            r"`WS-25514`,\s*`\$([0-9,]+\.\d{2})`\)[^\n]*`PSU-5V-5A-5521`,\s*`\$([0-9,]+\.\d{2})`\)[^\n]*=\s*`\+\$([0-9,]+\.\d{2})`\*\*[^\n]*bringing 1-hand checkout to\s+\*\*`\$([0-9,]+\.\d{2})`\*\*",
                            (ws_unit, psu_unit, ah_addon_1psu, ah_1h_standalone),
                            "AmazingHand BUILD_GUIDE Option B 1-hand breakdown & total",
                            1,
                        ),
                        (
                            guide_rel,
                            r"common `GND`,\s*`\+\$([0-9,]+\.\d{2})`\s*->\s*`\$([0-9,]+\.\d{2})`\)\*\*",
                            (ah_addon_2psu, ah_pair_2psu),
                            "AmazingHand BUILD_GUIDE Option B pair 2-PSU delta & total",
                            1,
                        ),
                        (
                            guide_rel,
                            r"One dedicated `5 V / 5 A` \(`PSU-5V-5A-5521`,\s*`\$([0-9,]+\.\d{2})`\)",
                            (psu_unit,),
                            "AmazingHand BUILD_GUIDE 1-hand PSU unit price",
                            1,
                        ),
                        (
                            guide_rel,
                            r"never paralleled,\s*`\+\$([0-9,]+\.\d{2})`\s*->\s*`\$([0-9,]+\.\d{2})`\)",
                            (ah_addon_2psu, ah_pair_2psu),
                            "AmazingHand BUILD_GUIDE current table pair 2-PSU delta & total",
                            1,
                        ),
                        (
                            guide_rel,
                            r"\(`\$([0-9,]+\.\d{2})`\s+baseline\)",
                            (ah_pair_2psu,),
                            "AmazingHand BUILD_GUIDE derating note pair 2-PSU baseline",
                            1,
                        ),
                        (
                            guide_rel,
                            r"(?:brick at\s+\*\*`|brick at\s+`|brick\s+\(`)\$([0-9,]+\.\d{2})`",
                            (ah_pair_1psu,),
                            "AmazingHand BUILD_GUIDE pair 1-PSU downgrade total",
                            3,
                        ),
                    )
                )

        if xlerobot is not None:
            rel = "builds/xlerobot/XLEROBOT-BUILD.md"
            _register_doc(rel)
            anchors.extend(
                (
                    (
                        rel,
                        r"\*\*`~\$([0-9,]+(?:\.\d{2})?)`\*\*\s*\(`Vector-Wangel/XLeRobot`\s+headline\s+\"starts from \$([0-9,]+(?:\.\d{2})?)\"\)",
                        (xle_upstream_ref, xle_upstream_ref),
                        "XLeRobot upstream Alibaba headline benchmark",
                        1,
                    ),
                    (
                        rel,
                        r"Phase-2 XLeRobot incremental BOM [^\n]+?:\*\*\s*\*\*`\$([0-9,]+\.\d{2})`\*\*",
                        (xlerobot.total,),
                        "XLeRobot intro incremental BOM total",
                        1,
                    ),
                    (
                        rel,
                        r"^\|\s*\|\s*\|\s*\*\*Phase-2 Incremental Subtotal \(with Pi 5 kit\)\*\*[^|\n]*\|[^|\n]*\|[^|\n]*\|\s*\*\*`\$([0-9,]+\.\d{2})`\*\*\s*\|",
                        (xlerobot.total,),
                        "XLeRobot table incremental subtotal",
                        1,
                    ),
                )
            )
            if xle_laptop_total is not None:
                anchors.extend(
                    (
                        (
                            rel,
                            r"^\|\s*\|\s*\|\s*\*\*Phase-2 Incremental Subtotal \(Laptop-on-Shelf[^\n]*\*\*[^|\n]*\|[^|\n]*\|[^|\n]*\|\s*\*\*`\$([0-9,]+\.\d{2})`\*\*\s*\|",
                            (xle_laptop_total,),
                            "XLeRobot table laptop-on-shelf subtotal",
                            1,
                        ),
                        (
                            rel,
                            r"`\$([0-9,]+\.\d{2})`\s+(?:in Laptop-on-Shelf mode skipping|incremental\s*/)",
                            (xle_laptop_total,),
                            "XLeRobot laptop-on-shelf incremental reference",
                            2,
                        ),
                    )
                )
            if xle_laptop_skip is not None and xle_laptop_skip > bs.ZERO:
                anchors.extend(
                    (
                        (
                            rel,
                            r"\(saves\s+\$([0-9,]+\.\d{2}):\s*skips XLE-06 & 10B\)",
                            (xle_laptop_skip,),
                            "XLeRobot diagram laptop-on-shelf savings",
                            1,
                        ),
                        (
                            rel,
                            r"`-\$([0-9,]+\.\d{2})`\s*\|",
                            (xle_laptop_skip,),
                            "XLeRobot cost-cut table laptop-on-shelf savings",
                            1,
                        ),
                        (
                            rel,
                            r"\(`\+\$([0-9,]+\.\d{2})`:\s*`XLE-06`\s*\+\s*`XLE-10B`\)",
                            (xle_laptop_skip,),
                            "XLeRobot checklist Pi 5 + Buck #2 subtotal",
                            1,
                        ),
                    )
                )
            if so101 is not None and xle_combined is not None:
                anchors.extend(
                    (
                        (
                            rel,
                            r"official SO-101\s+`\$([0-9,]+\.\d{2})`",
                            (so101_official_ref,),
                            "XLeRobot upstream Alibaba SO-101 official benchmark",
                            1,
                        ),
                        (
                            rel,
                            r"the\s+`\$([0-9,]+\.\d{2})`\s+official SO-101 Alibaba BOM",
                            (so101_official_ref,),
                            "XLeRobot carry-over SO-101 official benchmark note",
                            1,
                        ),
                        (
                            rel,
                            r"Phase-1 SO-101 US-retail all-in carry-over[^\n]*:\*\*\s*\*\*`\$([0-9,]+\.\d{2})`\*\*",
                            (so101.total,),
                            "XLeRobot Phase-1 SO-101 carry-over total",
                            1,
                        ),
                        (
                            rel,
                            r"Phase-1\s+`\$([0-9,]+\.\d{2})`\s*\+\s*Phase-2\s+`\$([0-9,]+\.\d{2})`",
                            (so101.total, xlerobot.total),
                            "XLeRobot Phase-1 + Phase-2 addends",
                            2,
                        ),
                        (
                            rel,
                            r"Reconciled US-retail combined cash-out [^\n]+?:\*\*\s*\*\*`\$([0-9,]+\.\d{2})`\*\*",
                            (xle_combined,),
                            "XLeRobot intro combined total",
                            1,
                        ),
                        (
                            rel,
                            r"^\|\s*\|\s*\|\s*\*\*Reconciled US-Retail Combined Total \(Phase-1[^\n]*\*\*[^|\n]*\|[^|\n]*\|[^|\n]*\|\s*\*\*`\$([0-9,]+\.\d{2})`\*\*\s*\|",
                            (xle_combined,),
                            "XLeRobot table combined total",
                            1,
                        ),
                    )
                )
            if so101 is not None and xle_laptop_total is not None and xle_laptop_combined is not None:
                anchors.extend(
                    (
                        (
                            rel,
                            r"\(\*\*`\$([0-9,]+\.\d{2})`\*\*\s+in Laptop-on-Shelf mode\)",
                            (xle_laptop_combined,),
                            "XLeRobot intro laptop-on-shelf combined total",
                            1,
                        ),
                        (
                            rel,
                            r"^\|\s*\|\s*\|\s*\*\*Reconciled US-Retail Combined Total \(Laptop-on-Shelf:\s*`\$([0-9,]+\.\d{2})`\s*\+\s*`\$([0-9,]+\.\d{2})`\)\*\*[^|\n]*\|[^|\n]*\|[^|\n]*\|\s*\*\*`\$([0-9,]+\.\d{2})`\*\*\s*\|",
                            (so101.total, xle_laptop_total, xle_laptop_combined),
                            "XLeRobot table laptop-on-shelf combined total",
                            1,
                        ),
                        (
                            rel,
                            r"/\s*`\$([0-9,]+\.\d{2})`\s+combined\)",
                            (xle_laptop_combined,),
                            "XLeRobot cost-cut laptop-on-shelf combined total",
                            1,
                        ),
                    )
                )

        if rocky is not None:
            rel = "builds/rocky-desk/ROCKY-BUILD.md"
            _register_doc(rel)
            anchors.append(
                (
                    rel,
                    r"^\|\s*\*\*Total\*\*\s*\|[^|\n]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|",
                    (rocky.total,),
                    "Rocky BOM table total",
                    1,
                )
            )
            for sub_label, sub_total in rocky_subsystems.items():
                anchors.append(
                    (
                        rel,
                        rf"^\|\s*{re.escape(sub_label)}\s*\|[^|\n]*\|\s*\$([0-9,]+\.\d{{2}})\s*\|",
                        (sub_total,),
                        f"Rocky cost table '{sub_label}' subsystem subtotal",
                        1,
                    )
                )
            if rocky_no_pla is not None:
                anchors.extend(
                    (
                        (
                            rel,
                            r"lowest-cost\s*\(\$([0-9,]+\.\d{2})\s+whole-spool standalone\s*/\s*\$([0-9,]+\.\d{2})\s+hardware-only",
                            (rocky.total, rocky_no_pla),
                            "Rocky intro standalone/hardware-only totals",
                            1,
                        ),
                        (
                            rel,
                            r"Hardware-only parts total\s+\*\*\$([0-9,]+\.\d{2})\*\*",
                            (rocky_no_pla,),
                            "Rocky shared-spool hardware-only total",
                            1,
                        ),
                    )
                )
            if so101 is not None:
                anchors.append(
                    (
                        rel,
                        r"`SO-101`\s+arms\s+`\$([0-9,]+\.\d{2})`",
                        (so101.total,),
                        "Rocky cross-ref SO-101 total",
                        1,
                    )
                )
            if amazinghand is not None:
                anchors.append(
                    (
                        rel,
                        r"`AmazingHand`\s+`\$([0-9,]+\.\d{2})`\s+whole-spool\s*/\s*`\$([0-9,]+(?:\.\d{2})?)`\s+Seeed kit",
                        (amazinghand.total, ah_seeed_ref),
                        "Rocky cross-ref AmazingHand & Seeed kit totals",
                        1,
                    )
                )
            if stringman is not None:
                anchors.append(
                    (
                        rel,
                        r"`Stringman`\s+`\$([0-9,]+\.\d{2})`",
                        (stringman.total,),
                        "Rocky cross-ref Stringman total",
                        1,
                    )
                )

        if hexapods is not None:
            rel = "builds/hexapods/HEXAPOD-GUIDE.md"
            _register_doc(rel)
            anchors.extend(
                (
                    (
                        rel,
                        r"^\*\*BOM total \(estimate, not ordered\):\s*\$([0-9,]+\.\d{2})\*\*",
                        (hexapods.total,),
                        "Hexapods BOM total",
                        1,
                    ),
                    (
                        rel,
                        r"lines,\s*\$([0-9,]+\.\d{2})\s+estimated",
                        (hexapods.total,),
                        "Hexapods overview BOM total",
                        1,
                    ),
                )
            )

            for cat_name, cat_total in sorted(hex_cat_sums.items()):
                anchors.append(
                    (
                        rel,
                        rf"^\|\s*{re.escape(cat_name)}\s*\|\s*\d+\s*\|\s*\$([0-9,]+\.\d{{2}})\s*\|",
                        (cat_total,),
                        f"Hexapods '{cat_name}' category BOM subtotal",
                        1,
                    )
                )

        if so101 is not None:
            roadmap_rel = "ROADMAP.md"
            _register_doc(roadmap_rel)
            if so101_vs_wowrobo_delta is not None:
                anchors.append(
                    (
                        roadmap_rel,
                        (
                            r"WowRobo's\s+\$([0-9,]+(?:\.\d{2})?)\s+unassembled kit\.\s+"
                            r"Self-sourcing costs\s+\$([0-9,]+\.\d{2})\s+more at US-retail BOM prices\s*"
                            r"\(\$([0-9,]+\.\d{2})\s+vs\s+\$([0-9,]+(?:\.\d{2})?),\s*[+-]\d+\.\d%\)"
                        ),
                        (so101_wowrobo_ref, so101_vs_wowrobo_delta, so101.total, so101_wowrobo_ref),
                        "ROADMAP SO-101 WowRobo benchmark, delta & US-retail BOM total",
                        1,
                    )
                )
                if so101_wowrobo_ref > bs.ZERO:
                    expected_wowrobo_pct = (
                        (so101_vs_wowrobo_delta * Decimal(100)) / so101_wowrobo_ref
                    ).quantize(Decimal("0.1"), rounding=ROUND_HALF_UP)
                    pct_anchors.append(
                        (
                            roadmap_rel,
                            (
                                r"WowRobo's\s+\$[0-9,]+(?:\.\d{2})?\s+unassembled kit\.\s+"
                                r"Self-sourcing costs\s+\$[0-9,]+\.\d{2}\s+more at US-retail BOM prices\s*"
                                r"\(\$[0-9,]+\.\d{2}\s+vs\s+\$[0-9,]+(?:\.\d{2})?,\s*([+-]\d+\.\d)%\)"
                            ),
                            (expected_wowrobo_pct,),
                            True,
                            "ROADMAP SO-101 WowRobo delta percentage",
                            1,
                        )
                    )
            else:
                anchors.append(
                    (
                        roadmap_rel,
                        (
                            r"WowRobo's\s+\$([0-9,]+(?:\.\d{2})?)\s+unassembled kit[^\n]*"
                            r"at US-retail BOM prices\s*\(\$([0-9,]+\.\d{2})\s+vs\s+\$([0-9,]+(?:\.\d{2})?)"
                        ),
                        (so101_wowrobo_ref, so101.total, so101_wowrobo_ref),
                        "ROADMAP SO-101 US-retail BOM total & WowRobo benchmark",
                        1,
                    )
                )
            arch_rel = "study/ARCHITECTURES_AND_LIGHTWEIGHTING.md"
            _register_doc(arch_rel)
            anchors.extend(
                (
                    (
                        arch_rel,
                        r"vs\s+`\$([0-9,]+\.\d{2})`\s+US-retail all-in\s*\(`\$([0-9,]+\.\d{2})`\s+official Alibaba\)[^\n]*on\s+`SO-101`\s*\(`\$([0-9,]+\.\d{2})`\s+all-in\)",
                        (so101.total, so101_official_ref, so101.total),
                        "Architectures study SO-101 all-in & official Alibaba totals",
                        1,
                    ),
                    (
                        arch_rel,
                        r"an all-in\s+`SO-101`\s+pair\s*\(`\$([0-9,]+\.\d{2})`\s+US retail\s*/\s*`\$([0-9,]+\.\d{2})`\s+Alibaba\)",
                        (so101.total, so101_official_ref),
                        "Architectures study SO-101 pair & official Alibaba totals",
                        1,
                    ),
                )
            )
        _register_doc(sync_docs.README)

        portfolio_rel = "study/TOTAL_KINEMATICS_PORTFOLIO.md"
        _register_doc(portfolio_rel)
        playbook_rel = "study/SIM_FIRST_PLAYBOOK.md"
        _register_doc(playbook_rel)
        if so101 is not None:
            anchors.append(
                (
                    portfolio_rel,
                    r'SO101\["SO-101 Pair \(\$([0-9,]+\.\d{2})\s+US retail\s*/\s*\$([0-9,]+\.\d{2})\s+Alibaba',
                    (so101.total, so101_official_ref),
                    "Portfolio mermaid SO-101 total & official Alibaba benchmark",
                    1,
                )
            )
            if so101_official_us is not None:
                anchors.append(
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*1\.\s*SO-101\*\*[^|\n]*\|[^|\n]*vs\s+`\$([0-9,]+(?:\.\d{2})?)`\s+WowRobo kit[^|\n]*\|[^|\n]*Official BOM\s+`\$([0-9,]+\.\d{2})`[^|\n]*US retail official parts\s+`\$([0-9,]+\.\d{2})`[^|\n]*\*\*All-in `\$([0-9,]+\.\d{2})`\*\*",
                        (so101_wowrobo_ref, so101_official_ref, so101_official_us, so101.total),
                        "Portfolio SO-101 WowRobo, official BOM, US-retail & all-in totals",
                        1,
                    )
                )
            else:
                anchors.append(
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*1\.\s*SO-101\*\*[^|\n]*\|[^|\n]*vs\s+`\$([0-9,]+(?:\.\d{2})?)`\s+WowRobo kit[^|\n]*\|[^|\n]*Official BOM\s+`\$([0-9,]+\.\d{2})`[^|\n]*\*\*All-in `\$([0-9,]+\.\d{2})`\*\*",
                        (so101_wowrobo_ref, so101_official_ref, so101.total),
                        "Portfolio SO-101 WowRobo, official BOM & all-in totals",
                        1,
                    )
                )
        if stringman is not None:
            anchors.extend(
                (
                    (
                        portfolio_rel,
                        r'SM\["Stringman Arpeggio \(\$([0-9,]+\.\d{2})\s+BOM',
                        (stringman.total,),
                        "Portfolio mermaid Stringman total",
                        1,
                    ),
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*B3\b[^\n]*on a\s+`\$([0-9,]+\.\d{2})`\s+ceiling rig",
                        (stringman.total,),
                        "Portfolio B3 Stringman total",
                        1,
                    ),
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*2\.\s*Stringman\*\*[^|\n]*\|[^|\n]*\|[^|\n]*\*\*`\$([0-9,]+\.\d{2})`\s+repo BOM\*\*\s*\(`\$([0-9,]+\.\d{2})`\s+upstream Neufangled benchmark[^|\n]*vs\s+`\$([0-9,]+(?:\.\d{2})?)`\s+assembled\s*/\s*`\$([0-9,]+(?:\.\d{2})?)`\s+out-of-stock DIY kit",
                        (stringman.total, sm_upstream_ref, sm_assembled_ref, sm_diy_ref),
                        "Portfolio Stringman repo BOM, upstream, assembled & DIY kit benchmarks",
                        1,
                    ),
                )
            )
            if (
                sm_motors_row is not None
                and sm_pcbs_row is not None
                and sm_cams_row is not None
                and sm_pis is not None
                and sm_servo_row is not None
                and sm_psus_row is not None
                and sm_sd_row is not None
            ):
                anchors.append(
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*2\.\s*Stringman\*\*[^|\n]*\|[^|\n]*\*\*`\$([0-9,]+(?:\.\d{2})?)`\s+custom PCBs & twisted power-line wires set\*\*[^|\n]*\|[^|\n]*`4× DM-H6215`\s+`\$([0-9,]+(?:\.\d{2})?)`\s+via BOM Foxtech\s+`\$([0-9,]+(?:\.\d{2})?)`\s+link[^|\n]*cameras\s+`\$([0-9,]+(?:\.\d{2})?)`;\s*Pis\s+`\$([0-9,]+(?:\.\d{2})?)`;\s*gripper\s+`STS3215-C001`\s+`\$([0-9,]+(?:\.\d{2})?)`\s+unified Seeed[^|\n]*PSUs\s+`\$([0-9,]+(?:\.\d{2})?)`;\s*microSD\s+`\$([0-9,]+(?:\.\d{2})?)`;\s*custom PCBs\+wires\s+`\$([0-9,]+(?:\.\d{2})?)`\)",
                        (
                            sm_pcbs_row.line_usd,
                            sm_motors_row.line_usd,
                            sm_motors_row.unit_usd,
                            sm_cams_row.line_usd,
                            sm_pis,
                            sm_servo_row.line_usd,
                            sm_psus_row.line_usd,
                            sm_sd_row.line_usd,
                            sm_pcbs_row.line_usd,
                        ),
                        "Portfolio Stringman BOM line-item breakdown",
                        1,
                    )
                )
        if amazinghand is not None:
            anchors.extend(
                (
                    (
                        portfolio_rel,
                        r'AH\["AmazingHand \(\$([0-9,]+\.\d{2})\s+DIY\s*/\s*\$([0-9,]+(?:\.\d{2})?)\s+Seeed',
                        (amazinghand.total, ah_seeed_ref),
                        "Portfolio mermaid AmazingHand DIY & Seeed totals",
                        1,
                    ),
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*B2\b[^\n]*at\s+`\$([0-9,]+(?:\.\d{2})?)`\s*\(Seeed kit\)\s+or\s+`\$([0-9,]+\.\d{2})`\s+whole-spool\s*\(`\$([0-9,]+\.\d{2})`\s+parts basis\)",
                        (ah_seeed_ref, amazinghand.total, ah_parts_1h),
                        "Portfolio B2 AmazingHand Seeed kit, whole-spool & parts-basis totals",
                        1,
                    )
                    if ah_parts_1h is not None
                    else (
                        portfolio_rel,
                        r"^\|\s*\*\*B2\b[^\n]*at\s+`\$([0-9,]+(?:\.\d{2})?)`\s*\(Seeed kit\)\s+or\s+`\$([0-9,]+\.\d{2})`\s+whole-spool",
                        (ah_seeed_ref, amazinghand.total),
                        "Portfolio B2 AmazingHand Seeed kit & whole-spool totals",
                        1,
                    ),
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*3\.\s*AmazingHand\*\*[^|\n]*\|[^|\n]*\|[^|\n]*DIY single whole-spool:\s*`\$([0-9,]+\.\d{2})`\*\*\s*\(`\$([0-9,]+\.\d{2})`\s+parts basis",
                        (amazinghand.total, ah_parts_1h),
                        "Portfolio AmazingHand single whole-spool & parts-basis totals",
                        1,
                    )
                    if ah_parts_1h is not None
                    else (
                        portfolio_rel,
                        r"^\|\s*\*\*3\.\s*AmazingHand\*\*[^|\n]*\|[^|\n]*\|[^|\n]*DIY single whole-spool:\s*`\$([0-9,]+\.\d{2})`\*\*",
                        (amazinghand.total,),
                        "Portfolio AmazingHand single whole-spool total",
                        1,
                    ),
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*3\.\s*AmazingHand\*\*[^|\n]*\|[^|\n]*\|[^|\n]*\*\*Seeed right-hand kit:\s*`\$([0-9,]+(?:\.\d{2})?)`\*\*",
                        (ah_seeed_ref,),
                        "Portfolio AmazingHand Seeed right-hand kit benchmark",
                        1,
                    ),
                )
            )
            if ah_servos_usd is not None and ah_servo_unit is not None:
                anchors.append(
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*3\.\s*AmazingHand\*\*[^|\n]*\|[^|\n]*\|[^|\n]*`\$([0-9,]+(?:\.\d{2})?)`\s+for\s+`8× SCS0009`\s+@\s+`\$([0-9,]+(?:\.\d{2})?)`\s+Seeed",
                        (ah_servos_usd, ah_servo_unit),
                        "Portfolio AmazingHand SCS0009 servo subtotal & unit price",
                        1,
                    )
                )
            if (
                pair_total is not None
                and ah_pair_3rd_board is not None
                and ah_pair_2psu is not None
                and ah_pair_1psu is not None
            ):
                anchors.append(
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*3\.\s*AmazingHand\*\*[^|\n]*\|[^|\n]*\|[^|\n]*Pair whole-spool:\s*\*\*`\$([0-9,]+\.\d{2})`\*\*\s*\(`\$([0-9,]+\.\d{2})`\s+with optional 3rd[^|\n]*`\$([0-9,]+\.\d{2})`\s+full simultaneous baseline[^|\n]*or\s+`\$([0-9,]+\.\d{2})`\s+1-PSU",
                        (pair_total, ah_pair_3rd_board, ah_pair_2psu, ah_pair_1psu),
                        "Portfolio AmazingHand pair whole-spool & add-on totals",
                        1,
                    )
                )
        if xlerobot is not None:
            if xle_laptop_total is not None:
                anchors.extend(
                    (
                        (
                            portfolio_rel,
                            r'XLE\["XLeRobot Phase 2 \(\$([0-9,]+\.\d{2})\s+repo BOM\s*/\s*\$([0-9,]+\.\d{2})\s+laptop-on-shelf',
                            (xlerobot.total, xle_laptop_total),
                            "Portfolio mermaid XLeRobot totals",
                            1,
                        ),
                        (
                            portfolio_rel,
                            r"^\|\s*\*\*B1\b[^|\n]*\|[^|\n]*\|[^|\n]*\*\*`XLeRobot`\*\* \(`\$([0-9,]+\.\d{2})`\s+repo BOM\s*/\s*`\$([0-9,]+\.\d{2})`\s+laptop-on-shelf",
                            (xlerobot.total, xle_laptop_total),
                            "Portfolio B1 XLeRobot totals",
                            1,
                        ),
                    )
                )
            else:
                anchors.append(
                    (
                        portfolio_rel,
                        r"^\|\s*\*\*B1\b[^|\n]*\|[^|\n]*\|[^|\n]*\*\*`XLeRobot`\*\* \(`\$([0-9,]+\.\d{2})`\s+repo BOM",
                        (xlerobot.total,),
                        "Portfolio B1 XLeRobot total",
                        1,
                    )
                )

        # Read each registered cost doc once. Minimal unit-test fixture repos create 1-line
        # "# Build Name" stub guides with zero "$" figures; skip cost-total checks only when
        # NONE of the registered docs carry any "$" cost prose. In any real checkout (where
        # cost docs exist), EVERY registered doc must be present, readable, and pass EVERY
        # anchor unconditionally (no label-based self-disabling).
        raw_texts: dict[str, str | None] = {}
        for rel in registered_cost_docs:
            doc_path = self.root / rel
            raw_texts[rel] = bs.read_text(doc_path) if doc_path.is_file() else None
        if not any(
            rel != sync_docs.README and text is not None and "$" in text
            for rel, text in raw_texts.items()
        ):
            return

        catalog_guides = {info.guide for info in bs.CATALOG}
        doc_texts: dict[str, str] = {}
        for rel in registered_cost_docs:
            doc_path = self.root / rel
            if not doc_path.is_file():
                # In --allow-empty-builds partial checkouts, top-level / study docs (ROADMAP.md,
                # README.md, study/*) and non-CATALOG secondary guides (e.g. PRINTING.md,
                # ORDER_SCHEDULE.md, AMAZINGHAND-BOM.md) may be intentionally absent.
                if self.allow_empty and (
                    not rel.startswith("builds/") or rel not in catalog_guides
                ):
                    continue
                self.error("sync", rel, None, "missing expected cost documentation file")
                continue
            text = raw_texts[rel]
            if text is None:
                self.error("sync", rel, None, "cannot read cost documentation file as UTF-8")
                continue
            doc_texts[rel] = text

        for rel, pattern, expected_tuple, label, min_matches in anchors:
            text = doc_texts.get(rel)
            if text is None:
                continue
            matches = list(re.finditer(pattern, text, flags=re.MULTILINE))
            if len(matches) < min_matches:
                exp_str = ", ".join(bs.usd(e) for e in expected_tuple)
                self.error(
                    "sync",
                    rel,
                    None,
                    f"missing expected {label} cost figure ({exp_str}; "
                    f"found {len(matches)}, expected >= {min_matches})",
                )
                continue
            for match in matches:
                line_no = text.count("\n", 0, match.start()) + 1
                for idx, expected in enumerate(expected_tuple, start=1):
                    raw_amt = match.group(idx)
                    found = bs.parse_decimal(raw_amt.replace(",", ""))
                    if found is None or bs.to_money(found) != bs.to_money(expected):
                        self.error(
                            "sync",
                            rel,
                            line_no,
                            f"{label} states ${raw_amt}, but BOM totals {bs.usd(expected)}",
                        )

        for rel, pattern, expected_pct_tuple, require_sign, label, min_matches in pct_anchors:
            text = doc_texts.get(rel)
            if text is None:
                continue
            matches = list(re.finditer(pattern, text, flags=re.MULTILINE))
            if len(matches) < min_matches:
                exp_str = ", ".join(
                    f"{p:+.1f}%" if require_sign else f"{p:.1f}%" for p in expected_pct_tuple
                )
                self.error(
                    "sync",
                    rel,
                    None,
                    f"missing expected {label} ({exp_str}; "
                    f"found {len(matches)}, expected >= {min_matches})",
                )
                continue
            for match in matches:
                line_no = text.count("\n", 0, match.start()) + 1
                for idx, expected_pct in enumerate(expected_pct_tuple, start=1):
                    raw_pct = match.group(idx)
                    found_pct = bs.parse_decimal(raw_pct)
                    sign_ok = True
                    if require_sign:
                        expected_sign = "+" if expected_pct >= bs.ZERO else "-"
                        sign_ok = raw_pct.startswith(expected_sign)
                    if found_pct is None or found_pct != expected_pct or not sign_ok:
                        fmt_exp = f"{expected_pct:+.1f}%" if require_sign else f"{expected_pct:.1f}%"
                        self.error(
                            "sync",
                            rel,
                            line_no,
                            f"{label} states {raw_pct}%, but BOM implies {fmt_exp}",
                        )

        # Validate live cost figures embedded in BOM CSV `item` and `trap_warning` prose
        # (propagated into docs/dashboard.html #bom-data.traps by sync_docs.py).
        def _check_csv_prose_anchor(
            rel_csv: str,
            row: bs.BomRow,
            field_text: str,
            pattern: str,
            expected_tuple: tuple[Decimal, ...],
            label: str,
        ) -> None:
            if "$" not in field_text:
                return
            match = re.search(pattern, field_text)
            if match is None:
                exp_str = ", ".join(bs.usd(e) for e in expected_tuple)
                self.error(
                    "sync",
                    rel_csv,
                    row.line,
                    f"missing expected {label} cost figure ({exp_str}) in BOM row {row.id}",
                )
                return
            for idx, expected in enumerate(expected_tuple, start=1):
                raw_amt = match.group(idx)
                found = bs.parse_decimal(raw_amt.replace(",", ""))
                if found is None or bs.to_money(found) != bs.to_money(expected):
                    self.error(
                        "sync",
                        rel_csv,
                        row.line,
                        f"{label} in BOM row {row.id} states ${raw_amt}, but BOM totals {bs.usd(expected)}",
                    )

        if amazinghand is not None:
            for row in amazinghand.rows:
                if row.id in {"ah-filament-pla", "ah-filament-tpe"}:
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"spool checkout \(\$([0-9,]+\.\d{2});",
                        (row.line_usd,),
                        "AmazingHand filament checkout note",
                    )
                elif (
                    row.id == "ah-driver-waveshare-carryover"
                    and ws_unit is not None
                    and psu_unit is not None
                    and ah_addon_1psu is not None
                ):
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"3rd WS-25514 board \(\+\$([0-9,]+\.\d{2})\) \+ dedicated 5V/5A PSU-5V-5A-5521 \(\+\$([0-9,]+\.\d{2})\) = \+\$([0-9,]+\.\d{2})",
                        (ws_unit, psu_unit, ah_addon_1psu),
                        "AmazingHand driver carry-over add-on note",
                    )
                elif (
                    row.id == "ah-psu-5v-carryover"
                    and ws_unit is not None
                    and psu_unit is not None
                    and ah_addon_1psu is not None
                ):
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"dedicated 5V/5A PSU \(\+\$([0-9,]+\.\d{2})\) with the 3rd WS-25514 board \(\+\$([0-9,]+\.\d{2}), \+\$([0-9,]+\.\d{2}) total\)",
                        (psu_unit, ws_unit, ah_addon_1psu),
                        "AmazingHand PSU carry-over add-on note",
                    )
            if pair_rows:
                for row in pair_rows:
                    if row.id in {"ah-filament-pla", "ah-filament-tpe"}:
                        _check_csv_prose_anchor(
                            row.source,
                            row,
                            row.trap_warning,
                            r"spool checkout \(\$([0-9,]+\.\d{2});",
                            (row.line_usd,),
                            "AmazingHand pair filament checkout note",
                        )
                    elif (
                        row.id == "ah-driver-waveshare-carryover"
                        and ws_unit is not None
                        and ah_2psu_only is not None
                        and ah_addon_2psu is not None
                        and ah_pair_2psu is not None
                        and ah_addon_1psu is not None
                        and ah_pair_1psu is not None
                    ):
                        _check_csv_prose_anchor(
                            row.source,
                            row,
                            row.trap_warning,
                            r"3rd WS-25514 board \(\+\$([0-9,]+\.\d{2})\) \+ 2x 5V/5A PSU-5V-5A-5521 \(\+\$([0-9,]+\.\d{2}),[^)]*\) = \+\$([0-9,]+\.\d{2}) \(\$([0-9,]+\.\d{2}) pair; single-brick \+\$([0-9,]+\.\d{2}) / \$([0-9,]+\.\d{2})",
                            (ws_unit, ah_2psu_only, ah_addon_2psu, ah_pair_2psu, ah_addon_1psu, ah_pair_1psu),
                            "AmazingHand pair driver carry-over add-on note",
                        )
                    elif (
                        row.id == "ah-psu-5v-carryover"
                        and ah_addon_2psu is not None
                        and ah_pair_2psu is not None
                        and ah_pair_1psu is not None
                    ):
                        _check_csv_prose_anchor(
                            row.source,
                            row,
                            row.trap_warning,
                            r"\+\$([0-9,]+\.\d{2}) -> \$([0-9,]+\.\d{2}) w/ 3rd board\)[^\n]*single 5A brick at \$([0-9,]+\.\d{2})",
                            (ah_addon_2psu, ah_pair_2psu, ah_pair_1psu),
                            "AmazingHand pair PSU carry-over add-on note",
                        )
        if so101 is not None:
            for row in so101.rows:
                if row.id in {"SO101-FIL-01", "SO101-VIS-01"}:
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"Not in official \$([0-9,]+\.\d{2}) BOM",
                        (so101_official_ref,),
                        "SO-101 official Alibaba BOM benchmark note",
                    )
        if xlerobot is not None:
            for row in xlerobot.rows:
                if row.id == "XLE-00" and so101 is not None:
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.item,
                        r"\$([0-9,]+\.\d{2}) official Alibaba base excl\. cam/filament, "
                        r"\$([0-9,]+\.\d{2}) US-retail Phase-1 all-in",
                        (so101_official_ref, so101.total),
                        "XLeRobot carry-over SO-101 official & US-retail item note",
                    )
                elif row.id == "XLE-06":
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"Optional \(-\$([0-9,]+\.\d{2})\)",
                        (row.line_usd,),
                        "XLeRobot Pi 5 optional savings note",
                    )
                elif row.id == "XLE-08":
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"2x XLE-08 \+\$([0-9,]+\.\d{2})",
                        (row.unit_usd,),
                        "XLeRobot 2nd wrist camera unit cost note",
                    )
                elif row.id == "XLE-10B" and xle_laptop_skip is not None:
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"Optional \(-\$([0-9,]+\.\d{2}),[^)]*-\$([0-9,]+\.\d{2}) total savings\)",
                        (row.line_usd, xle_laptop_skip),
                        "XLeRobot Buck #2 laptop-on-shelf savings note",
                    )
        if rocky is not None and rocky_no_pla is not None:
            for row in rocky.rows:
                if row.id == "ROCKY-11":
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"spool checkout \(\$([0-9,]+\.\d{2});[^)]*or \$([0-9,]+\.\d{2}) hardware-only",
                        (row.line_usd, rocky_no_pla),
                        "Rocky PLA+ hardware-only note",
                    )
        if stringman is not None:
            for row in stringman.rows:
                if row.id == "SM-01":
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"\$([0-9,]+(?:\.\d{2})?) each = \$([0-9,]+(?:\.\d{2})?)",
                        (row.unit_usd, row.line_usd),
                        "Stringman SM-01 unit/line cost note",
                    )
                elif row.id == "SM-06":
                    _check_csv_prose_anchor(
                        row.source,
                        row,
                        row.trap_warning,
                        r"Seeed Studio \$([0-9,]+\.\d{2})/unit",
                        (row.unit_usd,),
                        "Stringman SM-06 unit cost note",
                    )

        # Layer 2 safety net: across ALL registered cost docs whose build dependencies are present,
        # verify every exact "$NNN.NN" inside bold spans (**...**), every exact "$NNN.NN" on lines
        # referencing PSU-5V-5A-5521 / WS-25514, and every exact or whole-dollar "$NNN(.NN)" on
        # total/subtotal/all-in/cash-out/checkout lines belongs to THAT DOC'S live scoped set of
        # BOM-derived amounts, row prices, category/wave/subsystem subtotals, or reference prices.
        def _own_build_amounts(build: bs.Build | None) -> set[Decimal]:
            if build is None:
                return set()
            vals: set[Decimal] = {bs.ZERO, bs.to_money(build.total)}
            cat_sums: dict[str, Decimal] = {}
            for row in build.rows:
                vals.add(bs.to_money(row.unit_usd))
                vals.add(bs.to_money(row.line_usd))
                cat_sums[row.category] = cat_sums.get(row.category, bs.ZERO) + row.line_usd
            for subtotal in cat_sums.values():
                vals.add(bs.to_money(subtotal))
            for _, extra_rows in build.extra_boms:
                vals.add(bs.to_money(sum((r.line_usd for r in extra_rows), bs.ZERO)))
                for row in extra_rows:
                    vals.add(bs.to_money(row.unit_usd))
                    vals.add(bs.to_money(row.line_usd))
            if build.info:
                for _, cmp_raw in build.info.compare:
                    cmp_dec = bs.parse_decimal(cmp_raw)
                    if cmp_dec is not None:
                        vals.add(bs.to_money(cmp_dec))
            return vals

        def _add_non_none(target_set: set[Decimal], *values: Decimal | None) -> None:
            for val in values:
                if val is not None:
                    target_set.add(bs.to_money(val))

        so101_allowed = _own_build_amounts(so101)
        _add_non_none(
            so101_allowed,
            ws_unit,
            psu_unit,
            so101_fil_unit,
            so101_official_us,
            so101_vs_wowrobo_delta,
            ah_addon_1psu,
            xlerobot.total if xlerobot is not None else None,
            xle_laptop_total,
        )

        sm_allowed = _own_build_amounts(stringman)
        _add_non_none(
            sm_allowed,
            sm_wave0,
            sm_wave1,
            sm_rem,
            sm_pis,
            sm_vs_assembled_delta,
        )
        if stringman is not None:
            sm_allowed.add(bs.to_money(sm_upstream_ref))  # documented upstream Neufangled benchmark
            if sm_servo_ali_ref is not None:
                sm_allowed.add(bs.to_money(sm_servo_ali_ref))

        ah_allowed = _own_build_amounts(amazinghand)
        _add_non_none(
            ah_allowed,
            pair_total,
            ws_unit,
            psu_unit,
            ah_addon_1psu,
            ah_addon_2psu,
            ah_2psu_only,
            ah_1h_standalone,
            ah_pair_3rd_board,
            ah_pair_1psu,
            ah_pair_2psu,
            ah_fil,
            ah_prorated_pla,
            ah_prorated_tpe,
            ah_prorated_1h,
            ah_prorated_pair,
            ah_parts_1h,
            ah_parts_pair,
            ah_rods_pins_bushings,
            ah_cables_wrist,
            ah_shared_hw_savings,
            ah_pair_cables_wrist,
        )
        if amazinghand is not None:
            ah_allowed.add(bs.to_money(amazinghand.total - ah_seeed_ref))
            if ah_parts_1h is not None:
                ah_allowed.add(bs.to_money(ah_parts_1h - ah_seeed_ref))

        so101_vis_unit = (
            row.unit_usd
            if so101 is not None and (row := _row_by_id(so101, "SO101-VIS-01")) is not None
            else None
        )
        xle_allowed = _own_build_amounts(xlerobot)
        _add_non_none(
            xle_allowed,
            so101.total if so101 is not None else None,
            so101_fil_unit,
            so101_vis_unit,
            xle_laptop_skip,
            xle_laptop_total,
            xle_combined,
            xle_laptop_combined,
        )
        if so101 is not None and so101.info is not None:
            for _, cmp_raw in so101.info.compare:
                cmp_dec = bs.parse_decimal(cmp_raw)
                if cmp_dec is not None:
                    xle_allowed.add(bs.to_money(cmp_dec))

        rocky_allowed = _own_build_amounts(rocky)
        _add_non_none(
            rocky_allowed,
            rocky_pla,
            rocky_no_pla,
            *rocky_subsystems.values(),
            so101.total if so101 is not None else None,
            amazinghand.total if amazinghand is not None else None,
            ah_seeed_ref if amazinghand is not None else None,
            stringman.total if stringman is not None else None,
        )
        if rocky is not None and rocky_pla is not None:
            rocky_allowed.add(bs.to_money(rocky_pla * Decimal("0.20")))  # ~200g PLA+ prorated share

        hex_allowed = _own_build_amounts(hexapods)
        _add_non_none(hex_allowed, *hex_cat_sums.values())

        global_allowed: set[Decimal] = {bs.ZERO}
        for scoped in (so101_allowed, sm_allowed, ah_allowed, xle_allowed, rocky_allowed, hex_allowed):
            global_allowed.update(scoped)
        priced_builds = sync_docs.priced(builds)
        if priced_builds:
            plan = op.build_plan(priced_builds, today=op.DEFAULT_DEADLINE)
            global_allowed.update(
                {
                    bs.to_money(plan.cash_out),
                    bs.to_money(plan.listed),
                    bs.to_money(plan.standalone_total),
                    bs.to_money(plan.savings),
                }
            )
            for b in plan.builds:
                global_allowed.add(bs.to_money(plan.standalone(b.slug)))
        for build in builds:
            global_allowed.update(_own_build_amounts(build))

        # Dynamically include Total Kinematics external portfolio design figures from dashboard.html
        # #portfolio-data so README.md / ROADMAP.md / study/* Layer-2 scans stay synced without drift.
        dash_path = self.root / sync_docs.DASHBOARD
        dash_text = bs.read_text(dash_path) if dash_path.is_file() else None
        if dash_text:
            pf_match = re.search(
                r'<script[^>]*\bid=["\']?portfolio-data["\']?[^>]*>(.*?)</script>',
                dash_text,
                flags=re.IGNORECASE | re.DOTALL,
            )
            if pf_match:
                try:
                    pf_data = json.loads(pf_match.group(1))
                except json.JSONDecodeError:
                    pf_data = None
                if isinstance(pf_data, dict):
                    for design in pf_data.get("designs", ()):
                        if not isinstance(design, dict):
                            continue
                        cost_dec = (
                            bs.parse_decimal(design["cost_usd"])
                            if isinstance(design.get("cost_usd"), str)
                            else None
                        )
                        if cost_dec is not None:
                            global_allowed.add(bs.to_money(cost_dec))
                        for comp in design.get("compare", ()):
                            if isinstance(comp, dict) and isinstance(comp.get("usd"), str):
                                comp_dec = bs.parse_decimal(comp["usd"])
                                if comp_dec is not None:
                                    global_allowed.add(bs.to_money(comp_dec))
                                    if cost_dec is not None and cost_dec > comp_dec:
                                        global_allowed.add(bs.to_money(cost_dec - comp_dec))
        # Documented external vendor quotes in study/TOTAL_KINEMATICS_PORTFOLIO.md (MAD motors, etc.)
        global_allowed.update(
            {
                Decimal("208.17"),  # hand1 estimated lines
                Decimal("2425.53"),  # dog1 replacement BOM incl. Pi 4
            }
        )

        # Cross-anchor PCBWay Future Innovators quotes across TOTAL_KINEMATICS_PORTFOLIO.md (:93, :116)
        # and ROADMAP.md (:58): CNC + sheet-metal quotes must sum to the anchored total and all three
        # occurrences of (CNC, sheet-metal, credit cap) must agree verbatim.
        pcbway_records: list[tuple[str, int, tuple[Decimal, Decimal, Decimal]]] = []
        pf_doc_text = doc_texts.get(portfolio_rel)
        if pf_doc_text is not None:
            p93_m = re.search(
                r"^\|\s*\*\*PCBWay\b[^\n]*CNC quote\s*\(\*\*`\$([0-9,]+(?:\.\d{2})?)`\*\*\)\s*"
                r"and sheet-metal quote\s*\(\*\*`\$([0-9,]+(?:\.\d{2})?)`\*\*\),\s*"
                r"\*\*up to `\$([0-9,]+(?:\.\d{2})?)` in account credit\*\*[^\n]*"
                r"`\$([0-9,]+(?:\.\d{2})?)`\s+credit cap[^\n]*"
                r"`50%`\s+of\s+`?\$([0-9,]+(?:\.\d{2})?)`?\s*=\s*`?\$([0-9,]+(?:\.\d{2})?)`?",
                pf_doc_text,
                flags=re.MULTILINE,
            )
            if p93_m is None:
                self.error(
                    "sync",
                    portfolio_rel,
                    None,
                    "missing expected PCBWay Future Innovators CNC/sheet-metal/credit quote anchor",
                )
            else:
                p93_line = pf_doc_text.count("\n", 0, p93_m.start()) + 1
                p93_vals = [bs.parse_decimal(p93_m.group(i).replace(",", "")) for i in range(1, 7)]
                if all(v is not None for v in p93_vals):
                    cnc_93, sheet_93, cap_93, cap_note_93, sum_93, half_93 = (
                        bs.to_money(v) for v in p93_vals if v is not None
                    )
                    pcbway_records.append((portfolio_rel, p93_line, (cnc_93, sheet_93, cap_93)))
                    if cap_note_93 != cap_93:
                        self.error(
                            "sync",
                            portfolio_rel,
                            p93_line,
                            f"PCBWay credit cap note states ${cap_note_93:.0f}, expected ${cap_93:.0f}",
                        )
                    if cnc_93 + sheet_93 != sum_93:
                        self.error(
                            "sync",
                            portfolio_rel,
                            p93_line,
                            f"PCBWay quotes (${cnc_93:.0f} CNC + ${sheet_93:.0f} sheet metal = "
                            f"${cnc_93 + sheet_93:.0f}) do not sum to stated ${sum_93:.0f}",
                        )
                    else:
                        expected_half = bs.to_money(sum_93 / Decimal(2))
                        global_allowed.update({cnc_93, sheet_93, cap_93, sum_93, expected_half})
                        if half_93 != expected_half:
                            self.error(
                                "sync",
                                portfolio_rel,
                                p93_line,
                                f"PCBWay 50% discount states ${half_93:.0f}, expected "
                                f"${expected_half:.0f}",
                            )
            p116_m = re.search(
                r"PCBWay Future Innovators\*\*\s+credit\s*\(`50%`\s+off\s+"
                r"`\$([0-9,]+(?:\.\d{2})?)`\s+CNC\s*/\s*`\$([0-9,]+(?:\.\d{2})?)`\s+sheet metal,\s*"
                r"up to\s+`\$([0-9,]+(?:\.\d{2})?)`\s+credit\)",
                pf_doc_text,
                flags=re.MULTILINE,
            )
            if p116_m is None:
                self.error(
                    "sync",
                    portfolio_rel,
                    None,
                    "missing expected PCBWay Future Innovators execution-gate quote anchor",
                )
            else:
                p116_line = pf_doc_text.count("\n", 0, p116_m.start()) + 1
                p116_vals = [bs.parse_decimal(p116_m.group(i).replace(",", "")) for i in range(1, 4)]
                if all(v is not None for v in p116_vals):
                    pcbway_records.append(
                        (
                            portfolio_rel,
                            p116_line,
                            tuple(bs.to_money(v) for v in p116_vals if v is not None),  # type: ignore[arg-type]
                        )
                    )
        rm_doc_text = doc_texts.get("ROADMAP.md")
        if rm_doc_text is not None:
            rm_m = re.search(
                r"^\|\s*PCBWay,\s*Future Innovators Program\s*\|[^\n]*"
                r"CNC work\s*\(\$([0-9,]+(?:\.\d{2})?)\s+quote\)\s+and sheet-metal work\s*"
                r"\(\$([0-9,]+(?:\.\d{2})?)\s+quote\),\s*plus up to\s*\$([0-9,]+(?:\.\d{2})?)\s+in account credit",
                rm_doc_text,
                flags=re.MULTILINE,
            )
            if rm_m is None:
                self.error(
                    "sync",
                    "ROADMAP.md",
                    None,
                    "missing expected PCBWay Future Innovators quote anchor",
                )
            else:
                rm_line = rm_doc_text.count("\n", 0, rm_m.start()) + 1
                rm_vals = [bs.parse_decimal(rm_m.group(i).replace(",", "")) for i in range(1, 4)]
                if all(v is not None for v in rm_vals):
                    pcbway_records.append(
                        (
                            "ROADMAP.md",
                            rm_line,
                            tuple(bs.to_money(v) for v in rm_vals if v is not None),  # type: ignore[arg-type]
                        )
                    )
        if len(pcbway_records) >= 2:
            triple_counts = Counter(rec[2] for rec in pcbway_records)
            if len(triple_counts) > 1:
                consensus, top_count = triple_counts.most_common(1)[0]
                for rec_rel, rec_line, rec_triple in pcbway_records:
                    if top_count > 1 and rec_triple == consensus:
                        continue
                    self.error(
                        "sync",
                        rec_rel,
                        rec_line,
                        f"PCBWay quote tuple {tuple(str(v) for v in rec_triple)} drifts from "
                        f"cross-document consensus {tuple(str(v) for v in consensus)}",
                    )

        # Cross-anchor MAD Components motor quote + arithmetic (unit * qty * (1 - disc%) = net)
        # across TOTAL_KINEMATICS_PORTFOLIO.md (:16, :67, :81, :94, :116) and ROADMAP.md (:59).
        mad_records: list[tuple[str, int, tuple[Decimal, int, Decimal, Decimal]]] = []
        if pf_doc_text is not None:
            mad_pf_m = re.search(
                r"^\|\s*\*\*MAD Components\*\*\s*\|\s*`dog1`\s*\(`(\d+)`\s+leg motors\)\s*\|"
                r"\s*\*\*`\$([0-9,]+(?:\.\d{2})?)\s*[×x]\s*(\d+)`\*\*\s*\(`\$([0-9,]+(?:\.\d{2})?)`\s+list\)"
                r"\s+with\s+\*\*(\d+(?:\.\d+)?)%\s+university discount\*\*\s*=\s*"
                r"\*\*`\$([0-9,]+\.\d{2})`\s+shipped to Purdue\*\*",
                pf_doc_text,
                flags=re.MULTILINE,
            )
            if mad_pf_m is None:
                self.error(
                    "sync",
                    portfolio_rel,
                    None,
                    "missing expected MAD Components motor quote anchor",
                )
            else:
                mad_pf_line = pf_doc_text.count("\n", 0, mad_pf_m.start()) + 1
                mad_qty_col = int(mad_pf_m.group(1))
                mad_unit = bs.parse_decimal(mad_pf_m.group(2).replace(",", ""))
                mad_qty = int(mad_pf_m.group(3))
                mad_list = bs.parse_decimal(mad_pf_m.group(4).replace(",", ""))
                mad_disc = bs.parse_decimal(mad_pf_m.group(5))
                mad_net = bs.parse_decimal(mad_pf_m.group(6).replace(",", ""))
                if (
                    mad_unit is not None
                    and mad_list is not None
                    and mad_disc is not None
                    and mad_net is not None
                ):
                    u_m, l_m, n_m = bs.to_money(mad_unit), bs.to_money(mad_list), bs.to_money(mad_net)
                    if mad_qty_col != mad_qty:
                        self.error(
                            "sync",
                            portfolio_rel,
                            mad_pf_line,
                            f"MAD Components motor count ({mad_qty_col}) conflicts with formula qty ({mad_qty})",
                        )
                    expected_list = bs.to_money(u_m * Decimal(mad_qty))
                    if l_m != expected_list:
                        self.error(
                            "sync",
                            portfolio_rel,
                            mad_pf_line,
                            f"MAD Components list total states ${l_m:.2f}, but ${u_m:.2f} x {mad_qty} = ${expected_list:.2f}",
                        )
                    expected_net = bs.to_money(
                        expected_list * (Decimal(100) - mad_disc) / Decimal(100)
                    )
                    if n_m != expected_net:
                        self.error(
                            "sync",
                            portfolio_rel,
                            mad_pf_line,
                            f"MAD Components discounted total states ${n_m:.2f}, but "
                            f"${expected_list:.2f} x (100% - {mad_disc}%) = ${expected_net:.2f}",
                        )
                    mad_records.append((portfolio_rel, mad_pf_line, (u_m, mad_qty, mad_disc, n_m)))
                    global_allowed.update({u_m, expected_list, expected_net})
        if rm_doc_text is not None:
            mad_rm_m = re.search(
                r"^\|\s*MAD Components\s*\|[^\n]*motors are\s*\$([0-9,]+(?:\.\d{2})?)\s+each,[^\n]*"
                r"against the\s+(\d+)\s+dog1 needs,\s+and\s*\$([0-9,]+\.\d{2})\s+shipped to Purdue\s+"
                r"with the\s+(\d+(?:\.\d+)?)%\s+university discount",
                rm_doc_text,
                flags=re.MULTILINE,
            )
            if mad_rm_m is None:
                self.error(
                    "sync",
                    "ROADMAP.md",
                    None,
                    "missing expected MAD Components motor quote anchor",
                )
            else:
                mad_rm_line = rm_doc_text.count("\n", 0, mad_rm_m.start()) + 1
                rm_unit = bs.parse_decimal(mad_rm_m.group(1).replace(",", ""))
                rm_qty = int(mad_rm_m.group(2))
                rm_net = bs.parse_decimal(mad_rm_m.group(3).replace(",", ""))
                rm_disc = bs.parse_decimal(mad_rm_m.group(4))
                if rm_unit is not None and rm_net is not None and rm_disc is not None:
                    ru_m, rn_m = bs.to_money(rm_unit), bs.to_money(rm_net)
                    rm_expected_net = bs.to_money(
                        ru_m * Decimal(rm_qty) * (Decimal(100) - rm_disc) / Decimal(100)
                    )
                    if rn_m != rm_expected_net:
                        self.error(
                            "sync",
                            "ROADMAP.md",
                            mad_rm_line,
                            f"ROADMAP MAD Components total states ${rn_m:.2f}, but "
                            f"${ru_m:.2f} x {rm_qty} x (100% - {rm_disc}%) = ${rm_expected_net:.2f}",
                        )
                    mad_records.append(("ROADMAP.md", mad_rm_line, (ru_m, rm_qty, rm_disc, rn_m)))
                    global_allowed.add(rm_expected_net)
        if len(mad_records) >= 2:
            mad_counts = Counter(rec[2] for rec in mad_records)
            mad_consensus, mad_top = mad_counts.most_common(1)[0]
            if len(mad_counts) > 1:
                for rec_rel, rec_line, rec_tuple in mad_records:
                    if mad_top > 1 and rec_tuple == mad_consensus:
                        continue
                    self.error(
                        "sync",
                        rec_rel,
                        rec_line,
                        f"MAD Components quote tuple {tuple(str(v) for v in rec_tuple)} drifts "
                        f"from cross-document consensus {tuple(str(v) for v in mad_consensus)}",
                    )
            expected_mad_net = mad_consensus[3]
            mad_mention_re = re.compile(
                r"(?:MAD\s+`?\$([0-9,]+\.\d{2})`?\s+motor|"
                r"(?:\*\*)?`?\$([0-9,]+\.\d{2})`?(?:\*\*)?\s+"
                r"(?:for\s+(?:the\s+)?\d+\s+)?(?:MAD\b|`dog1`\s+motor))"
            )
            for scan_rel in (portfolio_rel, playbook_rel):
                scan_text = doc_texts.get(scan_rel)
                if scan_text is None:
                    continue
                for m_line_no, m_line in enumerate(scan_text.splitlines(), start=1):
                    canon_m_line = bs.normalize_unicode_text(unicodedata.normalize("NFKC", m_line))
                    for mm in mad_mention_re.finditer(canon_m_line):
                        raw_m = mm.group(1) or mm.group(2)
                        parsed_m = bs.parse_decimal(raw_m.replace(",", ""))
                        if parsed_m is None or bs.to_money(parsed_m) != expected_mad_net:
                            self.error(
                                "sync",
                                scan_rel,
                                m_line_no,
                                f"MAD Components motor figure ${raw_m} drifts from consensus "
                                f"{bs.usd(expected_mad_net)}",
                            )

        all_catalog_slugs = frozenset(info.slug for info in bs.CATALOG)
        doc_scope_map: dict[str, tuple[frozenset[str], set[Decimal]]] = {
            "builds/so-101/SO101-BUILD.md": (frozenset({"so-101", "xlerobot"}), so101_allowed),
            "builds/so-101/PRINTING.md": (frozenset({"so-101"}), so101_allowed),
            "builds/stringman/STRINGMAN-BUILD.md": (frozenset({"stringman"}), sm_allowed),
            "builds/stringman/ORDER_SCHEDULE.md": (frozenset({"stringman"}), sm_allowed),
            "builds/amazinghand/AMAZINGHAND-BOM.md": (
                frozenset({"amazinghand", "so-101"}),
                ah_allowed,
            ),
            "builds/amazinghand/BUILD_GUIDE.md": (
                frozenset({"amazinghand", "so-101"}),
                ah_allowed,
            ),
            "builds/xlerobot/XLEROBOT-BUILD.md": (frozenset({"xlerobot", "so-101"}), xle_allowed),
            "builds/rocky-desk/ROCKY-BUILD.md": (
                frozenset({"rocky-desk", "so-101", "amazinghand", "stringman"}),
                rocky_allowed,
            ),
            "builds/hexapods/HEXAPOD-GUIDE.md": (frozenset({"hexapods"}), hex_allowed),
        }

        bold_span_re = re.compile(r"\*\*([^*\n]+?)\*\*")
        total_line_re = re.compile(
            r"\b(?:totals?(?!\s+kinematics\b)|totall?ing|subtotals?|all-in|cash-out|checkout)\b",
            re.IGNORECASE,
        )
        compare_ref_line_re = re.compile(
            r"\b(?:WowRobo|Neufangled\s+(?:listed|BOM)\s+benchmark|"
            r"official(?:\s+SO-101)?(?:\s+pair)?(?:\s+Alibaba)?\s+(?:\$[0-9,]+\.\d{2}\s+)?BOM(?!\s+link\b)|"
            r"official\s+SO-101\s+`?\$|"
            r"Seeed(?:\s+Studio)?(?:\s+`?\$[0-9,]+(?:\.\d{2})?`?)?(?:\s+complete)?(?:\s+right-hand)?\s+kit|"
            r"kit\s+comparison)\b"
            r"|`?\$[0-9,]+(?:\.\d{2})?`?\s+kit\b",
            re.IGNORECASE,
        )
        key_part_line_re = re.compile(r"\b(?:PSU-5V-5A-5521|WS-25514)\b")
        exact_usd_re = re.compile(
            r"(?<![~≈])(?<!~\*\*)(?<!≈\*\*)(?<!~`)(?<!≈`)\$([0-9,]+\.\d{2})(?!\s*/\s*(?:mo(?:nth)?|1M|min|hr|k)\b)",
            re.IGNORECASE,
        )
        whole_usd_re = re.compile(
            r"(?<![~≈\$–—-])(?<!~\*\*)(?<!≈\*\*)(?<!~`)(?<!≈`)(?<![0-9])\$([0-9,]+)(?![0-9,.]|\s*(?:[–—-]\s*\$|/(?:mo(?:nth)?|1M|min|hr|k)\b|[kM]\b))",
            re.IGNORECASE,
        )

        pct_of_usd_span_re = re.compile(
            r"(?<![0-9~≈*`])(?:\*\*|`){0,2}\$([0-9,]+(?:\.\d{2})?)(?:`|\*\*){0,2}\s*\(([^)\n]+)\)"
        )
        pct_of_clause_re = re.compile(
            r"(?<![A-Za-z0-9-])(?:\*\*|`){0,2}(\d+(?:\.\d+)?)%(?:`|\*\*){0,2}\s+of\s+"
            r"(?:(?:the|our|its|a|an|full|total|whole|entire)\s+){0,3}"
            r"(?:\*\*|`){0,2}\$([0-9,]+(?:\.\d{2})?)(?:`|\*\*){0,2}(?!\s*=)",
            re.IGNORECASE,
        )
        pct_of_eq_re = re.compile(
            r"(?<![A-Za-z0-9-])(?:\*\*|`){0,2}(\d+(?:\.\d+)?)%(?:`|\*\*){0,2}\s+of\s+"
            r"(?:(?:the|our|its|a|an|full|total|whole|entire)\s+){0,3}"
            r"(?:\*\*|`){0,2}\$([0-9,]+(?:\.\d{2})?)(?:`|\*\*){0,2}\s*=\s*"
            r"(?:\*\*|`){0,2}\$([0-9,]+(?:\.\d{2})?)(?:`|\*\*){0,2}",
            re.IGNORECASE,
        )

        eq_or_of_usd_re = re.compile(
            r"(?:^|\s)=(?:\s|$)|\bof\s+(?:\*\*|`){0,2}\$",
            re.IGNORECASE,
        )
        approx_span_re = re.compile(
            r"(?:[~≈]\s*(?:\*\*|`){0,2}|(?:\*\*|`){1,2}\s*[~≈]\s*)\$[0-9,]+(?:\.\d{2})?(?:`|\*\*){0,2}(?:\s*\([^)\n]*\))?"
        )
        cli_flag_eq_re = re.compile(r"--[A-Za-z0-9_-]+=\S+")

        present_slugs = frozenset(by_slug)
        for rel in sorted(doc_texts):
            req_slugs, allowed_for_doc = doc_scope_map.get(rel, (all_catalog_slugs, global_allowed))
            if self.allow_empty and not req_slugs.issubset(present_slugs):
                continue
            text = doc_texts[rel]
            for line_no, line in enumerate(text.splitlines(), start=1):
                canon_line = _canonicalize_equation_line(line)
                suspects: list[str] = []
                for span_m in pct_of_usd_span_re.finditer(canon_line):
                    num_raw = span_m.group(1)
                    num_dec = bs.parse_decimal(num_raw.replace(",", ""))
                    if num_dec is None or num_dec <= bs.ZERO:
                        continue
                    for pct_m in pct_of_clause_re.finditer(span_m.group(2)):
                        raw_pct = pct_m.group(1)
                        den_raw = pct_m.group(2)
                        pct_dec = bs.parse_decimal(raw_pct)
                        den_dec = bs.parse_decimal(den_raw.replace(",", ""))
                        if pct_dec is None or den_dec is None or den_dec <= bs.ZERO:
                            continue
                        for amt_tok in (num_raw, den_raw):
                            if amt_tok not in suspects:
                                suspects.append(amt_tok)
                        decimals = len(raw_pct.split(".", 1)[1]) if "." in raw_pct else 0
                        quant = Decimal(1).scaleb(-decimals)
                        implied = ((num_dec * Decimal(100)) / den_dec).quantize(
                            quant, rounding=ROUND_HALF_UP
                        )
                        if pct_dec != implied:
                            self.error(
                                "sync",
                                rel,
                                line_no,
                                f"derived share states {raw_pct}% of ${den_raw} for "
                                f"${num_raw}, but arithmetic implies {implied}%",
                            )
                for eq_m in pct_of_eq_re.finditer(canon_line):
                    raw_pct = eq_m.group(1)
                    den_raw = eq_m.group(2)
                    res_raw = eq_m.group(3)
                    pct_dec = bs.parse_decimal(raw_pct)
                    den_dec = bs.parse_decimal(den_raw.replace(",", ""))
                    res_dec = bs.parse_decimal(res_raw.replace(",", ""))
                    if (
                        pct_dec is None
                        or den_dec is None
                        or res_dec is None
                        or den_dec <= bs.ZERO
                    ):
                        continue
                    for amt_tok in (den_raw, res_raw):
                        if amt_tok not in suspects:
                            suspects.append(amt_tok)
                    decimals = len(res_raw.split(".", 1)[1]) if "." in res_raw else 0
                    quant = Decimal(1).scaleb(-decimals)
                    expected_res = ((pct_dec * den_dec) / Decimal(100)).quantize(
                        quant, rounding=ROUND_HALF_UP
                    )
                    if res_dec != expected_res:
                        self.error(
                            "sync",
                            rel,
                            line_no,
                            f"derived equation states {raw_pct}% of ${den_raw} = ${res_raw}, "
                            f"but arithmetic implies ${expected_res}",
                        )
                eq_probe_line = approx_span_re.sub(
                    " ", cli_flag_eq_re.sub(" ", WEB_URL_RE.sub(" ", canon_line))
                )
                if eq_or_of_usd_re.search(eq_probe_line):
                    for m in exact_usd_re.finditer(eq_probe_line):
                        if m.group(1) not in suspects:
                            suspects.append(m.group(1))
                    for m in whole_usd_re.finditer(eq_probe_line):
                        if m.group(1) not in suspects:
                            suspects.append(m.group(1))
                for span_m in bold_span_re.finditer(canon_line):
                    for m in exact_usd_re.finditer(span_m.group(1)):
                        if m.group(1) not in suspects:
                            suspects.append(m.group(1))
                if total_line_re.search(canon_line) or compare_ref_line_re.search(canon_line):
                    for m in exact_usd_re.finditer(canon_line):
                        if m.group(1) not in suspects:
                            suspects.append(m.group(1))
                    for m in whole_usd_re.finditer(canon_line):
                        if m.group(1) not in suspects:
                            suspects.append(m.group(1))
                elif key_part_line_re.search(canon_line):
                    for m in exact_usd_re.finditer(canon_line):
                        if m.group(1) not in suspects:
                            suspects.append(m.group(1))
                for raw_amt in suspects:
                    amt = bs.parse_decimal(raw_amt.replace(",", ""))
                    if amt is None or bs.to_money(amt) not in allowed_for_doc:
                        self.error(
                            "sync",
                            rel,
                            line_no,
                            f"unreconciled cost figure ${raw_amt} does not match any BOM total or line item",
                        )


def validate(root: Path, *, allow_empty_builds: bool = False, strict: bool = False) -> Report:
    """Run every check against the repository at ``root``."""
    if not isinstance(allow_empty_builds, bool):
        raise TypeError(f"allow_empty_builds must be a bool, got {allow_empty_builds!r}")
    if not isinstance(strict, bool):
        raise TypeError(f"strict must be a bool, got {strict!r}")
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
