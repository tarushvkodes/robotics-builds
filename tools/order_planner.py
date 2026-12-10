#!/usr/bin/env python3
"""Master shopping cart and lead-time sequencer across every builds/*/bom.csv.

Purchase lines are grouped into order waves for the Virginia winter break
(parts in hand by Dec 17, build window through Jan 11):

  wave 1  lead time of 14+ days (AliExpress, Foxtech): order first
  wave 2  US retail, Amazon, Seeed US, Neufangled PCBs (short lead)
  wave 3  zero-lead local pickup, plus carry-overs another selected build already buys

The same part bought by several builds becomes one cart line. Carry-over rows
(status reused_from_<build>) are priced against the build they come from, so each
build's standalone cost can be compared with the deduplicated cash-out.

    python3 tools/order_planner.py --deadline 2026-12-17
    python3 tools/order_planner.py --builds so-101 amazinghand --json
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from collections import Counter
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field, replace
from datetime import date, timedelta
from decimal import Decimal
from itertools import combinations
from pathlib import Path

if __package__:
    from . import bom_schema as bs
else:
    import bom_schema as bs

DEFAULT_DEADLINE = date(2026, 12, 17)
DEFAULT_WINDOW_END = date(2027, 1, 11)

WAVE_TITLES: dict[int, str] = {
    1: "Long lead, 14+ days: order first",
    2: "US retail and short lead",
    3: "Local pickup and carry-overs",
}

SERVO_RE = re.compile(
    r"\b(STS3215|ST3215|SCS0009|DM[\s-]?H6215|MG996R?)(?:[\s_-]*(C\d{3})(?![A-Za-z0-9]))?",
    re.IGNORECASE,
)
_SERVO_VARIANT_RE = re.compile(r"(?<![A-Za-z0-9])(C\d{3})(?![A-Za-z0-9])", re.IGNORECASE)
_SEEED_SKU_TO_VARIANT: dict[str, str] = {
    "101090141": "C044",
    "101090142": "C046",
}
_SEEED_SKU_RE = re.compile(r"(?<!\d)(101090141|101090142)(?!\d)")
_BENIGN_NO_RE = re.compile(
    r"\b(?:"
    r"(?:model|part|item|cat(?:alog)?\.?|ref(?:erence)?\.?|sku|serial|order|batch|lot|"
    r"art(?:icle)?\.?|stock|mfg|mfr|prod(?:uct)?)\s+no\.?\s*[:#]?"
    r"|no(?:\.\s*[:#]?|[:#])"
    r"|no[-\s]+load\b"
    r")",
    re.IGNORECASE,
)
_NEGATED_CLAUSE_RE = re.compile(
    r"\b(?:not|no|never|do\s+not(?:\s+buy)?|don'?t(?:\s+buy)?|avoid|without|w/o)\b"
    r"(?:[^,;()\[\].]|(?<=\d)\.(?=\d))*",
    re.IGNORECASE,
)
_NON_SERVO_ACCESSORY_PN_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:HORNS?|ARMS?|BRK|BRACKETS?|GEARS?|GEARSETS?|CAB|CABLES?|WIRES?|"
    r"HARNESS(?:ES)?|CONN|CONNECTORS?|SCREWS?|BOLTS?|NUTS?|MOUNTS?|CASES?|SHELLS?|HOUSINGS?|"
    r"CLAMPS?|TOOLS?|TESTERS?|DRV|DRIVERS?|BOARDS?|PWR|PSU|ADP|ADAPTERS?|HUBS?|SPLITTERS?|"
    r"EXT|EXTENSIONS?|BAGS?|WHEELS?)(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_NON_SERVO_ACCESSORY_TOKEN_RE = re.compile(
    r"\b(?:horns?|brackets?|cables?|wires?|harnesses?|connectors?|screws?|bolts?|nuts?|"
    r"mounts?|clamps?|testers?|driver\s+boards?|adapters?|splitters?|extensions?|"
    r"spare\s+gears?|gear\s+sets?|cases?|shells?|housings?|wheel\s+hubs?|servo\s+hubs?|"
    r"power\s+suppl(?:y|ies)|psu)\b",
    re.IGNORECASE,
)
_SERVO_PN_SPEC_TAIL_RE = re.compile(
    r"^(?:[\s_/-]*(?:C\d{3}|\d{1,2}(?:[.,]\d+)?\s*V(?:DC)?|1\s*[:/]\s*[1-9]\d{1,3}|[1-9]\d{1,3}\s*[:/]\s*1))*$",
    re.IGNORECASE,
)
_PARENS_INNER_RE = re.compile(r"\([^()]*\)")
FAMILY_NAMES = {
    "STS3215": "STS3215",
    "ST3215": "STS3215",
    "SCS0009": "SCS0009",
    "DMH6215": "DM-H6215",
    "MG996": "MG996R",
    "MG996R": "MG996R",
}
VOLT_RE = re.compile(
    r"(?<![\d.,])(?:(?<=[A-Za-z0-9]-)|(?<!-))(\d{1,2}(?:[.,]\d+)?)\s*V(?:DC|AC|OLTS?)?\b",
    re.IGNORECASE,
)
VOLTAGE_SPLIT_FAMILIES = frozenset({"STS3215", "SCS0009"})
ACTUATOR_RE = re.compile(r"actuat|servo|motor", re.IGNORECASE)
GRAMS_RE = re.compile(r"~?\s*(\d+(?:\.\d+)?)(?:\s*[-–]\s*(\d+(?:\.\d+)?))?\s*g\b", re.IGNORECASE)
PURCHASED_STATUSES = frozenset({"ordered", "shipped", "received"})
# Product URLs that identify a listing rather than a single product.
GENERIC_URL_RE = re.compile(r"/s\?|[?&]q=|[?&]k=|search|/w/wholesale|github\.com", re.IGNORECASE)
STOPWORDS = frozenset(
    {
        "a",
        "an",
        "and",
        "the",
        "of",
        "for",
        "with",
        "from",
        "per",
        "to",
        "in",
        "on",
        "or",
        "mm",
        "reused",
        "carry",
        "over",
        "carryover",
        "optional",
    }
)


def wave_for(lead: int) -> int:
    if lead >= bs.LONG_LEAD_DAYS:
        return 1
    return 3 if lead == 0 else 2


def _strip_negated_clauses(text: str) -> str:
    """Remove negated clauses while preserving benign 'Model No:'/'Part No.'/'no-load' tokens."""
    return _NEGATED_CLAUSE_RE.sub(" ", _BENIGN_NO_RE.sub(" ", text))


def _extract_servo_variant(text: str, *, family: str) -> str | None:
    clean = _strip_negated_clauses(text)
    codes = {m.group(1).upper() for m in _SERVO_VARIANT_RE.finditer(clean)}
    if family == "STS3215":
        codes.update(_SEEED_SKU_TO_VARIANT[m.group(1)] for m in _SEEED_SKU_RE.finditer(clean))
    if not codes:
        return None
    if len(codes) == 1:
        return next(iter(codes))
    return "+".join(sorted(codes))


def _strip_parentheticals(text: str) -> str:
    """Iteratively remove balanced parenthetical groups including nested ones."""
    cleaned = text
    while "(" in cleaned and ")" in cleaned:
        next_cleaned = _PARENS_INNER_RE.sub(" ", cleaned)
        if next_cleaned == cleaned:
            break
        cleaned = next_cleaned
    return cleaned


def _format_voltage(raw: str) -> str:
    """Canonicalize decimal voltage strings ('7.40', '7,4' -> '7.4'; '12.00' -> '12')."""
    dec = Decimal(raw.replace(",", ".")).normalize()
    txt = f"{dec:f}"
    if "." in txt:
        txt = txt.rstrip("0").rstrip(".")
    return txt


def cart_key(row: bs.BomRow) -> str:
    """Identity used to merge the same part across builds.

    Servo families are keyed by variant code, so the 7.4 V STS3215-C001 lines of
    two builds merge while a 12 V C047 never does. Other parts use the part number
    without parentheticals, then the item name.
    """
    norm_pn = bs.normalize_unicode_text(row.part_number)
    norm_item = bs.normalize_unicode_text(row.item)
    norm_cat = bs.normalize_unicode_text(row.category)
    stripped_pn = norm_pn.strip()
    is_actuator_cat = bool(ACTUATOR_RE.search(norm_cat))
    is_accessory = bool(
        _NON_SERVO_ACCESSORY_PN_RE.search(stripped_pn)
        or _NON_SERVO_ACCESSORY_TOKEN_RE.search(norm_item)
    )
    match: re.Match[str] | None = None
    if not is_accessory:
        if is_actuator_cat:
            match = SERVO_RE.search(norm_pn) or SERVO_RE.search(norm_item)
        else:
            pn_core = " ".join(_strip_parentheticals(stripped_pn).split())
            cand = SERVO_RE.match(pn_core)
            if cand is not None and _SERVO_PN_SPEC_TAIL_RE.fullmatch(pn_core[cand.end() :]):
                match = cand
    if match is not None:
        family = FAMILY_NAMES[bs.compact(match.group(1))]
        variant = match.group(2).upper() if match.group(2) else None
        if variant is None:
            variant = _extract_servo_variant(norm_pn, family=family)
        if variant is None:
            variant = _extract_servo_variant(norm_item, family=family)
        if variant:
            return f"{family}-{variant}"
        if family in VOLTAGE_SPLIT_FAMILIES:
            clean_meta = _strip_negated_clauses(f"{norm_pn} {norm_item}")
            volts = sorted(
                {_format_voltage(m.group(1)) for m in VOLT_RE.finditer(clean_meta)},
                key=Decimal,
            )
            ratios = sorted(set(bs.extract_gear_ratios(clean_meta)))
            suffix = ""
            if volts:
                suffix += "@" + "+".join(f"{v}V" for v in volts)
            if ratios:
                suffix += "@" + "+".join(ratios)
            if suffix:
                return f"{family}{suffix}"
        return family
    part = _part_key(norm_pn)
    return part if part else "ITEM:" + bs.compact(norm_item)


def primary_vendor(vendor: str) -> str:
    """'Seeed Studio / Waveshare' -> 'Seeed Studio'; 'US Retail (eSUN / Hatchbox)' -> 'US Retail'."""
    norm = bs.normalize_unicode_text(vendor)
    cleaned = " ".join(_strip_parentheticals(norm).split())
    if cleaned.lower().startswith("see builds/"):
        return cleaned
    first = cleaned.split("/")[0].strip()
    return first or "Unspecified vendor"


def format_qty(qty: Decimal) -> str:
    return f"{qty.normalize():f}"


def _part_key(part: str) -> str:
    norm = bs.normalize_unicode_text(part)
    return bs.compact(_strip_parentheticals(norm))


def _url_key(url: str) -> str:
    return url.strip().rstrip("/").lower()


def _tokens(text: str, drop: Iterable[str] = ()) -> set[str]:
    dropped = set(drop)
    return {
        token
        for token in re.findall(r"[a-z0-9]+", bs.normalize_unicode_text(text).lower())
        if token not in STOPWORDS and token not in dropped and not token.isdigit()
    }


@dataclass(frozen=True)
class CarryOver:
    """A reused_from_<build> row, priced against the line it reuses."""

    build: str
    row: bs.BomRow
    source: str | None
    method: str
    match: bs.BomRow | None
    value: Decimal
    covered: bool

    def describe(self) -> str:
        if self.source is None:
            return f"unknown source {self.row.carry_source or '(none)'}"
        if self.method == "whole build":
            return f"whole {self.source} build"
        if self.match is None:
            return f"{self.source}: no matching line"
        return f"{self.source} {self.match.id} ({self.method})"


def match_carryover(row: bs.BomRow, source: bs.Build) -> tuple[str, bs.BomRow | None, Decimal]:
    """Find the line of ``source`` that a carry-over row reuses.

    Tried in order: unique part number, unique product URL, the whole source build
    (the row names the source, e.g. 'SO-101 dual-arm pair'), unique category, and a
    unique best item-name overlap. Returns (method, matched row, value).
    """
    pool = source.purchases

    def unique(hits: list[bs.BomRow]) -> bs.BomRow | None:
        return hits[0] if len(hits) == 1 else None

    def priced(method: str, hit: bs.BomRow) -> tuple[str, bs.BomRow, Decimal]:
        return method, hit, bs.to_money(hit.unit_usd * row.qty)

    key = _part_key(row.part_number)
    if key:
        hit = unique([r for r in pool if _part_key(r.part_number) == key])
        if hit:
            return priced("same part number", hit)
    url = _url_key(row.url)
    if url:
        hit = unique([r for r in pool if _url_key(r.url) == url])
        if hit:
            return priced("same URL", hit)
    prefix = bs.compact(source.slug)
    if prefix and (
        bs.compact(row.part_number).startswith(prefix) or bs.compact(row.item).startswith(prefix)
    ):
        return "whole build", None, bs.to_money(source.total * row.qty)
    category = row.category.strip().lower()
    if category:
        hit = unique([r for r in pool if r.category.strip().lower() == category])
        if hit:
            return priced("same category", hit)
    drop = _tokens(f"{source.name} {source.slug.replace('-', ' ')}")
    mine = _tokens(row.item, drop)
    scored: list[tuple[float, bs.BomRow]] = []
    for candidate in pool:
        theirs = _tokens(candidate.item, drop)
        shared = mine & theirs
        if len(shared) >= 2 and len(shared) / len(mine | theirs) >= 0.25:
            scored.append((len(shared) / len(mine | theirs), candidate))
    scored.sort(key=lambda pair: pair[0], reverse=True)
    if scored and (len(scored) == 1 or scored[0][0] > scored[1][0]):
        return priced("similar name", scored[0][1])
    return "no match", None, bs.ZERO


@dataclass
class CartLine:
    """One checkout line: a part summed across every selected build that buys it."""

    key: str
    kind: str  # "buy": a BOM purchase line; "carry": a carry-over whose source is not selected
    item: str
    part_number: str
    category: str
    url: str
    lead: int
    qty: Decimal
    total: Decimal
    vendors: list[str] = field(default_factory=list)
    sources: list[tuple[str, str]] = field(default_factory=list)
    units: dict[str, Decimal] = field(default_factory=dict)
    unit_entries: list[tuple[str, str, Decimal]] = field(default_factory=list)
    lead_entries: list[tuple[str, str, str, int]] = field(default_factory=list)
    vendor_entries: list[tuple[str, int, Decimal]] = field(default_factory=list)
    statuses: list[tuple[str, str, str]] = field(default_factory=list)
    prorated_sources: list[tuple[str, str]] = field(default_factory=list)
    planned_grams: list[tuple[str, str, float | None]] = field(default_factory=list)
    prorated: bool = False
    high_risk: tuple[str, ...] = ()

    @property
    def wave(self) -> int:
        return wave_for(self.lead)

    @property
    def builds(self) -> list[str]:
        seen: list[str] = []
        for slug, _row_id in self.sources:
            if slug not in seen:
                seen.append(slug)
        return seen

    @property
    def vendor(self) -> str:
        return primary_vendor(self.vendors[0]) if self.vendors else "Unspecified vendor"

    @property
    def distinct_units(self) -> list[Decimal]:
        return sorted({unit for _, _, unit in self.unit_entries})

    @property
    def distinct_leads(self) -> list[int]:
        return sorted({lead for _, _, _, lead in self.lead_entries})

    @property
    def status_summary(self) -> str:
        counts = Counter(status for _, _, status in self.statuses)
        if not counts:
            return "not ordered"
        if set(counts) == {"not_ordered"}:
            return "not ordered"
        if len(counts) == 1:
            only = next(iter(counts))
            return bs.STATUS_LABELS.get(only, only)
        parts = [
            f"{counts[st]} {label}" for st, label in bs.STATUS_LABELS.items() if counts[st]
        ]
        for st, count in counts.items():
            if st not in bs.STATUS_LABELS:
                parts.append(f"{count} {st}")
        return ", ".join(parts)

    def add(self, row: bs.BomRow) -> None:
        self.qty += row.qty
        self.total += row.line_usd
        self.lead = max(self.lead, row.lead)
        if row.vendor and row.vendor not in self.vendors:
            self.vendors.append(row.vendor)
        self.sources.append((row.build, row.id))
        self.units.setdefault(row.build, row.unit_usd)
        self.unit_entries.append((row.build, row.id, row.unit_usd))
        pv = primary_vendor(row.vendor)
        self.lead_entries.append((row.build, row.id, pv, row.lead))
        self.vendor_entries.append((pv, row.lead, row.line_usd))
        self.statuses.append((row.build, row.id, row.status))
        if _is_prorated(row):
            self.prorated = True
            self.prorated_sources.append((row.build, row.id))
        self.planned_grams.append((row.build, row.id, _planned_max_grams(row)))
        self.high_risk = tuple(dict.fromkeys(self.high_risk + row.high_risk))


def _is_prorated(row: bs.BomRow) -> bool:
    return row.qty != row.qty.to_integral_value() or "PRORATED" in row.part_number.upper()


def _planned_max_grams(row: bs.BomRow) -> float | None:
    """Extract the planned mass upper bound (grams) from filament item/warning notes."""
    match = GRAMS_RE.search(row.item) or GRAMS_RE.search(row.trap_warning)
    if match is None:
        return None
    high = match.group(2) or match.group(1)
    return float(high)


def _start_line(key: str, row: bs.BomRow) -> CartLine:
    line = CartLine(
        key=key,
        kind="buy",
        item=row.item,
        part_number=row.part_number,
        category=row.category,
        url=row.url,
        lead=row.lead,
        qty=Decimal(0),
        total=bs.ZERO,
    )
    line.add(row)
    return line


@dataclass
class Plan:
    today: date
    deadline: date
    window_end: date
    builds: list[bs.Build]
    carryovers: list[CarryOver]
    cart: list[CartLine]
    notes: list[str]
    remaining_only: bool = False
    already_ordered: Decimal = bs.ZERO

    def order_by(self, lead: int) -> date:
        try:
            return self.deadline - timedelta(days=lead)
        except OverflowError as exc:
            raise ValueError(
                f"order-by date out of range for --deadline {self.deadline.isoformat()} "
                f"with {lead}-day lead time"
            ) from exc

    def eta(self, lead: int) -> date:
        try:
            return self.today + timedelta(days=lead)
        except OverflowError as exc:
            raise ValueError(
                f"ETA date out of range for --today {self.today.isoformat()} "
                f"with {lead}-day lead time"
            ) from exc

    def arrival(self, lead: int) -> str:
        eta = self.eta(lead)
        if eta <= self.deadline:
            return "on time"
        if eta <= self.window_end:
            return "late, in break"
        return "misses break"

    def standalone(self, slug: str) -> Decimal:
        build = next(b for b in self.builds if b.slug == slug)
        return build.total + self.carryover_value(slug)

    def carryover_value(self, slug: str) -> Decimal:
        return sum((c.value for c in self.carryovers if c.build == slug), bs.ZERO)

    @property
    def listed(self) -> Decimal:
        return sum((b.total for b in self.builds), bs.ZERO)

    @property
    def standalone_total(self) -> Decimal:
        return sum((self.standalone(b.slug) for b in self.builds), bs.ZERO)

    @property
    def cash_out(self) -> Decimal:
        return sum((line.total for line in self.cart), bs.ZERO)

    @property
    def savings(self) -> Decimal:
        return self.standalone_total - self.already_ordered - self.cash_out

    def wave_lines(self, wave: int) -> list[CartLine]:
        return [line for line in self.cart if line.wave == wave]

    def reused(self) -> list[CarryOver]:
        return [c for c in self.carryovers if c.covered]

    def critical(self) -> CartLine | None:
        return max(self.cart, key=lambda line: (line.lead, line.total), default=None)

    def vendor_groups(self) -> list[tuple[str, int, Decimal, int]]:
        totals: dict[str, Decimal] = {}
        leads: dict[str, int] = {}
        counts: dict[str, int] = {}
        for line in self.cart:
            if line.vendor_entries:
                seen_for_line: set[str] = set()
                for vendor, lead, subtotal in line.vendor_entries:
                    totals[vendor] = totals.get(vendor, bs.ZERO) + subtotal
                    leads[vendor] = max(leads.get(vendor, 0), lead)
                    if vendor not in seen_for_line:
                        counts[vendor] = counts.get(vendor, 0) + 1
                        seen_for_line.add(vendor)
            else:
                vendor = line.vendor
                totals[vendor] = totals.get(vendor, bs.ZERO) + line.total
                leads[vendor] = max(leads.get(vendor, 0), line.lead)
                counts[vendor] = counts.get(vendor, 0) + 1
        rows = [(vendor, counts[vendor], totals[vendor], leads[vendor]) for vendor in totals]
        rows.sort(key=lambda r: (-r[3], -r[2], r[0]))
        return rows


def build_plan(
    builds: Sequence[bs.Build],
    *,
    selected: Iterable[str] | None = None,
    today: date,
    deadline: date = DEFAULT_DEADLINE,
    window_end: date = DEFAULT_WINDOW_END,
    remaining_only: bool = False,
) -> Plan:
    """Plan the orders for ``selected`` builds (default: all), pricing carry-overs
    against any build in ``builds``."""
    by_slug = {b.slug: b for b in builds}
    selected_list = None if selected is None else list(selected)
    wanted = None if selected_list is None else set(selected_list)
    chosen = [b for b in builds if wanted is None or b.slug in wanted]
    chosen.sort(key=lambda b: (b.sequence, b.slug))
    chosen_slugs = {b.slug for b in chosen}

    carry: list[CarryOver] = []
    for build in chosen:
        for row in build.carryovers:
            token = row.carry_source
            source = bs.resolve_ref(token, by_slug) if token else None
            if source is None or source == build.slug:
                carry.append(CarryOver(build.slug, row, None, "unknown source", None, bs.ZERO, False))
                continue
            method, hit, value = match_carryover(row, by_slug[source])
            carry.append(
                CarryOver(build.slug, row, source, method, hit, value, source in chosen_slugs)
            )
    # A whole source build bought for one dependent also covers the other
    # carry-overs taken from that source.
    pulled = {c.source for c in carry if not c.covered and c.method == "whole build" and c.value}
    carry = [
        replace(c, covered=True) if not c.covered and c.source in pulled and c.method != "whole build"
        else c
        for c in carry
    ]

    cart: dict[tuple[str, str], CartLine] = {}
    for build in chosen:
        for row in build.purchases:
            if remaining_only and row.status in PURCHASED_STATUSES:
                continue
            key = cart_key(row)
            line = cart.get(("buy", key))
            if line is None:
                cart[("buy", key)] = _start_line(key, row)
            else:
                line.add(row)
    for c in carry:
        if c.covered or not c.value or c.source is None:
            continue
        if remaining_only and c.match is not None and c.match.status in PURCHASED_STATUSES:
            continue
        if c.match is None:
            source = by_slug[c.source]
            if remaining_only:
                remaining_rows = [
                    r for r in source.purchases if r.status not in PURCHASED_STATUSES
                ]
                if not remaining_rows:
                    continue
                carry_value = bs.to_money(
                    sum((r.line_usd for r in remaining_rows), bs.ZERO) * c.row.qty
                )
                lead = max(r.lead for r in remaining_rows)
                if len(remaining_rows) < len(source.purchases):
                    item = f"{source.name}, remaining ({len(remaining_rows)}/{len(source.purchases)} rows)"
                    status = bs.summarize_statuses(remaining_rows)
                else:
                    item = f"{source.name}, whole build"
                    status = source.status_summary()
            else:
                carry_value = c.value
                lead = source.max_lead
                item = f"{source.name}, whole build"
                status = source.status_summary()
            key = f"build:{source.slug}"
            vendor, url, part, category = f"see builds/{source.slug}/bom.csv", "", "", "build"
        else:
            hit = c.match
            carry_value = c.value
            key, item, lead = cart_key(hit), hit.item, hit.lead
            vendor, url, part, category = hit.vendor, hit.url, hit.part_number, hit.category
            status = hit.status
        line = cart.get(("carry", key))
        if line is None:
            cart[("carry", key)] = CartLine(
                key=key,
                kind="carry",
                item=item,
                part_number=part,
                category=category,
                url=url,
                lead=lead,
                qty=c.row.qty,
                total=carry_value,
                vendors=[vendor],
                sources=[(c.build, c.row.id)],
                statuses=[(c.build, c.row.id, status)],
                high_risk=c.match.high_risk if c.match else (),
            )
        else:
            # Carry-overs are reused in turn, so one physical set serves every dependent.
            line.qty = max(line.qty, c.row.qty)
            line.total = max(line.total, carry_value)
            line.sources.append((c.build, c.row.id))
            line.statuses.append((c.build, c.row.id, status))

    lines = sorted(
        cart.values(),
        key=lambda line: (
            line.wave,
            -line.lead,
            line.vendor.lower(),
            min(by_slug[s].sequence for s in line.builds),
            line.key,
        ),
    )
    already_ordered = bs.ZERO
    if remaining_only:
        full_plan = build_plan(
            builds,
            selected=selected_list,
            today=today,
            deadline=deadline,
            window_end=window_end,
            remaining_only=False,
        )
        rem_cash_out = sum((line.total for line in lines), bs.ZERO)
        already_ordered = max(bs.ZERO, full_plan.cash_out - rem_cash_out)
    plan = Plan(
        today,
        deadline,
        window_end,
        chosen,
        carry,
        lines,
        [],
        remaining_only=remaining_only,
        already_ordered=already_ordered,
    )
    plan.notes = _notes(plan)
    return plan


def _notes(plan: Plan) -> list[str]:
    notes: list[str] = []
    for line in plan.cart:
        if len(line.distinct_units) > 1:
            listed = ", ".join(
                f"{bs.money(unit)} in {slug} ({row_id})"
                for slug, row_id, unit in line.unit_entries
            )
            notes.append(
                f"Price conflict on {line.key}: {listed}. Confirm the real price before checkout."
            )
        if len(line.distinct_leads) > 1:
            listed = ", ".join(
                f"{lead} d via {vendor} ({slug} {row_id})"
                for slug, row_id, vendor, lead in line.lead_entries
            )
            notes.append(
                f"Lead-time conflict on {line.key}: {listed}. "
                f"Planner uses the longest lead ({line.lead} d)."
            )
    by_url: dict[str, list[CartLine]] = {}
    for line in plan.cart:
        if line.kind == "buy" and line.url and not GENERIC_URL_RE.search(line.url):
            by_url.setdefault(_url_key(line.url), []).append(line)
    for group in by_url.values():
        # Lines that one BOM lists against the same page (often a project's BOM index)
        # are that build's own choice; flag only builds that may buy one part twice.
        if any(set(a.builds).isdisjoint(b.builds) for a, b in combinations(group, 2)):
            keys = bs.join_names([f"{line.key} ({', '.join(line.builds)})" for line in group])
            covers = "both" if len(group) == 2 else "all of them"
            notes.append(
                f"Same product page for {keys}, kept as separate lines: "
                f"check whether one order covers {covers}."
            )
    prorated = [
        f"{slug} {row_id}"
        for line in plan.cart
        for slug, row_id in line.prorated_sources
    ]
    if prorated:
        notes.append(
            "Prorated lines are a share of a spool or pack, not a checkout quantity: "
            + ", ".join(prorated)
            + "."
        )
    for line in plan.cart:
        if (
            line.kind == "buy"
            and "1KG" in line.key
            and len(line.builds) >= 2
            and line.qty == line.qty.to_integral_value()
            and line.qty >= 2
            and line.planned_grams
            and all(grams is not None for _, _, grams in line.planned_grams)
        ):
            total_g = sum(grams for _, _, grams in line.planned_grams if grams is not None)
            needed_spools = max(1, math.ceil(total_g / 1000.0))
            listed_spools = int(line.qty)
            if needed_spools < listed_spools and len(line.distinct_units) == 1:
                saved_spools = listed_spools - needed_spools
                saved_usd = bs.to_money(line.distinct_units[0] * saved_spools)
                notes.append(
                    f"Spool pooling note on {line.key}: {listed_spools}x 1 kg spools listed "
                    f"across {bs.join_names(line.builds)} ({bs.usd(line.total)}) for "
                    f"~{round(total_g):,} g planned max; pooling into {needed_spools} "
                    f"spool(s) would save {saved_spools} spool(s) ({bs.usd(saved_usd)}) while "
                    "keeping whole-spool checkout."
                )
    for c in plan.carryovers:
        if c.source is None:
            notes.append(
                f"{c.build} {c.row.id}: carry-over source {c.row.carry_source or '(none)'} "
                "is not a build in this repository; it is left at $0."
            )
        elif not c.value and c.method == "no match":
            notes.append(
                f"{c.build} {c.row.id}: no line in {c.source} matches this carry-over; "
                "its standalone cost leaves it at $0."
            )
    by_source: dict[str, list[CarryOver]] = {}
    for c in plan.carryovers:
        if c.source is not None:
            by_source.setdefault(c.source, []).append(c)
    for source, items in sorted(by_source.items()):
        whole_consumers = sorted({c.build for c in items if c.method == "whole build"})
        part_consumers = sorted(
            {c.build for c in items if c.method != "whole build" and c.build not in whole_consumers}
        )
        if whole_consumers and part_consumers:
            w_verb = "reuses" if len(whole_consumers) == 1 else "reuse"
            p_verb = "reuses" if len(part_consumers) == 1 else "reuse"
            notes.append(
                f"Carry-over contention on {source}: {bs.join_names(whole_consumers)} {w_verb} "
                f"the whole build while {bs.join_names(part_consumers)} {p_verb} individual "
                "parts; zero-cost carry-over assumes sequential reuse, not simultaneous operation."
            )
    missing = [line for line in plan.cart if plan.arrival(line.lead) == "misses break"]
    if missing:
        notes.append(
            f"{len(missing)} line(s) arrive after {plan.window_end:%b %d} even if ordered today."
        )
    return notes


def _clip(text: str, width: int) -> str:
    return text if len(text) <= width else text[: width - 3].rstrip() + "..."


def render_plan(plan: Plan) -> str:
    """Terminal order plan."""
    if not plan.builds:
        return "No builds found under builds/. Nothing to plan."
    out = [
        f"Order plan for {len(plan.builds)} build(s): {', '.join(b.slug for b in plan.builds)}",
        (
            f"Parts in hand by {plan.deadline:%a %Y-%m-%d}; "
            f"break ends {plan.window_end:%a %Y-%m-%d}; today {plan.today:%a %Y-%m-%d}"
        ),
    ]
    critical = plan.critical()
    if critical is not None:
        out.append(
            f"Critical path: {_clip(critical.item, 60)} ({critical.lead} days), "
            f"order by {plan.order_by(critical.lead):%a %Y-%m-%d}"
        )
    for wave in (1, 2, 3):
        lines = plan.wave_lines(wave)
        reused = plan.reused() if wave == 3 else []
        if not lines and not reused:
            continue
        subtotal = sum((line.total for line in lines), bs.ZERO)
        out.append("")
        head = f"Wave {wave}: {WAVE_TITLES[wave]}  ({len(lines)} line(s), {bs.usd(subtotal)})"
        if lines:
            head += f", latest order date {plan.order_by(max(x.lead for x in lines)):%a %Y-%m-%d}"
        out.append(head)
        rows = [
            (
                f"{plan.order_by(line.lead):%Y-%m-%d}",
                f"{plan.eta(line.lead):%Y-%m-%d}",
                plan.arrival(line.lead),
                f"{line.lead} d",
                format_qty(line.qty),
                _clip(line.key, 22),
                _clip(line.item, 40),
                _clip(line.vendor, 18),
                ",".join(line.builds) + (" (carry)" if line.kind == "carry" else ""),
                _clip(line.status_summary, 18),
                bs.money(line.total),
            )
            for line in lines
        ]
        if rows:
            out.extend(
                bs.format_table(
                    (
                        "Order by",
                        "If ordered today",
                        "Arrival",
                        "Lead",
                        "Qty",
                        "Key",
                        "Item",
                        "Vendor",
                        "Builds",
                        "Status",
                        "USD",
                    ),
                    rows,
                    {3, 4, 10},
                )
            )
        if reused:
            out.append("  Reused from another selected build (no purchase):")
            for c in reused:
                out.append(
                    f"    {c.build} {c.row.id}: {c.describe()}, worth {bs.usd(c.value)} standalone"
                )
    out.append("")
    out.append("Checkout by vendor")
    out.extend(
        bs.format_table(
            ("Vendor", "Lines", "Longest lead", "Subtotal"),
            [
                (_clip(vendor, 30), str(count), f"{lead} d", bs.money(total))
                for vendor, count, total, lead in plan.vendor_groups()
            ],
            {1, 2, 3},
        )
    )
    out.append("")
    out.append("Totals")
    out.extend(
        bs.format_table(
            ("Build", "Listed BOM", "Carry-over value", "Standalone"),
            [
                (
                    b.slug,
                    bs.money(b.total),
                    bs.money(plan.carryover_value(b.slug)),
                    bs.money(plan.standalone(b.slug)),
                )
                for b in plan.builds
            ],
            {1, 2, 3},
        )
    )
    out.append(f"  Standalone, each build bought alone:  {bs.usd(plan.standalone_total)}")
    if plan.remaining_only:
        out.append(f"  Already ordered / shipped / received: {bs.usd(plan.already_ordered)}")
    out.append(f"  Cash-out for this plan, deduplicated: {bs.usd(plan.cash_out)}")
    out.append(f"  Saved by sharing carry-over parts:    {bs.usd(plan.savings)}")
    if plan.notes:
        out.append("")
        out.append("Notes")
        out.extend(f"  - {note}" for note in plan.notes)
    return "\n".join(out)


def _line_dict(plan: Plan, line: CartLine, *, dated: bool) -> dict[str, object]:
    data: dict[str, object] = {
        "key": line.key,
        "kind": line.kind,
        "item": line.item,
        "part_number": line.part_number,
        "wave": line.wave,
        "lead_days": line.lead,
        "qty": format_qty(line.qty),
        "usd": str(bs.to_money(line.total)),
        "vendor": line.vendor,
        "builds": line.builds,
        "status": line.status_summary,
        "sources": [{"build": slug, "id": row_id} for slug, row_id in line.sources],
        "order_by": plan.order_by(line.lead).isoformat(),
    }
    if dated:
        data["eta_if_ordered_today"] = plan.eta(line.lead).isoformat()
        data["arrival"] = plan.arrival(line.lead)
    return data


def _carry_dict(c: CarryOver) -> dict[str, object]:
    return {
        "build": c.build,
        "id": c.row.id,
        "item": c.row.item,
        "source": c.source,
        "method": c.method,
        "matched_id": c.match.id if c.match else None,
        "value_usd": str(bs.to_money(c.value)),
        "covered": c.covered,
    }


def _wave_summaries(plan: Plan) -> list[dict[str, object]]:
    waves = []
    for wave in (1, 2, 3):
        lines = plan.wave_lines(wave)
        lead = max((line.lead for line in lines), default=0)
        vendors = sorted(
            {
                primary_vendor(v)
                for line in lines
                for v in (line.vendors or ["Unspecified vendor"])
            },
            key=str.casefold,
        )
        waves.append(
            {
                "wave": wave,
                "title": WAVE_TITLES[wave],
                "lines": len(lines),
                "usd": str(bs.to_money(sum((line.total for line in lines), bs.ZERO))),
                "max_lead_days": lead,
                "order_by": plan.order_by(lead).isoformat() if lines else None,
                "vendors": vendors,
                "reused": len(plan.reused()) if wave == 3 else 0,
            }
        )
    return waves


def _totals(plan: Plan) -> dict[str, str]:
    totals = {
        "listed_usd": str(bs.to_money(plan.listed)),
        "standalone_usd": str(bs.to_money(plan.standalone_total)),
        "cash_out_usd": str(bs.to_money(plan.cash_out)),
        "savings_usd": str(bs.to_money(plan.savings)),
    }
    if plan.remaining_only:
        totals["already_ordered_usd"] = str(bs.to_money(plan.already_ordered))
    return totals


def plan_json(plan: Plan) -> dict[str, object]:
    """Structured plan for --json."""
    return {
        "schema": 1,
        "today": plan.today.isoformat(),
        "deadline": plan.deadline.isoformat(),
        "window_end": plan.window_end.isoformat(),
        "builds": [
            {
                "slug": b.slug,
                "name": b.name,
                "listed_usd": str(bs.to_money(b.total)),
                "carryover_usd": str(bs.to_money(plan.carryover_value(b.slug))),
                "standalone_usd": str(bs.to_money(plan.standalone(b.slug))),
                "purchase_lines": len(b.purchases),
                "carryover_lines": len(b.carryovers),
                "max_lead_days": b.max_lead,
            }
            for b in plan.builds
        ],
        "waves": [
            {**summary, "items": [_line_dict(plan, x, dated=True) for x in plan.wave_lines(w)]}
            for w, summary in zip((1, 2, 3), _wave_summaries(plan))
        ],
        "carryovers": [_carry_dict(c) for c in plan.carryovers],
        "vendors": [
            {
                "vendor": vendor,
                "lines": count,
                "usd": str(bs.to_money(total)),
                "max_lead_days": lead,
            }
            for vendor, count, total, lead in plan.vendor_groups()
        ],
        "totals": _totals(plan),
        "notes": plan.notes,
    }


def dashboard_payload(
    builds: Sequence[bs.Build],
    *,
    deadline: date = DEFAULT_DEADLINE,
    window_end: date = DEFAULT_WINDOW_END,
) -> dict[str, object]:
    """Date-independent data for docs/dashboard.html; the page computes 'today' itself."""
    plan = build_plan(builds, today=deadline, deadline=deadline, window_end=window_end)
    entries = []
    for b in plan.builds:
        info = b.info
        depends = sorted({c.source for c in plan.carryovers if c.build == b.slug and c.source})
        entries.append(
            {
                "slug": b.slug,
                "name": b.name,
                "short": b.short_name,
                "tier": b.tier,
                "sequence": b.sequence,
                "guide": info.guide if info else f"builds/{b.slug}/",
                "tool": info.tool if info else "",
                "run": info.run if info else "",
                "key_trap": info.key_trap if info else "",
                "role": info.role if info else "",
                "status": b.status_summary(),
                "listed_usd": str(bs.to_money(b.total)),
                "carryover_usd": str(bs.to_money(plan.carryover_value(b.slug))),
                "standalone_usd": str(bs.to_money(plan.standalone(b.slug))),
                "lines": len(b.rows),
                "purchase_lines": len(b.purchases),
                "carryover_lines": len(b.carryovers),
                "max_lead_days": b.max_lead,
                "long_lead_usd": str(bs.to_money(b.long_lead_total)),
                "compare": [{"label": label, "usd": usd} for label, usd in info.compare]
                if info
                else [],
                "depends_on": depends,
            }
        )
    traps = [
        {
            "build": row.build,
            "id": row.id,
            "item": row.item,
            "part_number": row.part_number,
            "high_risk": list(row.high_risk),
            "warning": row.trap_warning,
        }
        for b in plan.builds
        for row in b.rows
        if row.trap_warning
    ]
    return {
        "schema": 1,
        "deadline": deadline.isoformat(),
        "window_end": window_end.isoformat(),
        "builds": entries,
        "waves": _wave_summaries(plan),
        "totals": _totals(plan),
        "traps": traps,
    }


def _parse_date(text: str) -> date:
    try:
        return date.fromisoformat(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"{text!r} is not a YYYY-MM-DD date") from exc


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Group every build's BOM into order waves and a deduplicated cart."
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="repository root (default: the checkout this script lives in)",
    )
    parser.add_argument(
        "--deadline",
        type=_parse_date,
        default=DEFAULT_DEADLINE,
        help="date parts must be in hand (default: 2026-12-17)",
    )
    parser.add_argument(
        "--window-end",
        type=_parse_date,
        default=DEFAULT_WINDOW_END,
        help="last day of the build window (default: 2027-01-11)",
    )
    parser.add_argument(
        "--today", type=_parse_date, default=None, help="planning date (default: today)"
    )
    parser.add_argument(
        "--builds", nargs="+", metavar="BUILD", help="only these builds (default: all)"
    )
    parser.add_argument("--json", action="store_true", help="print the plan as JSON")
    parser.add_argument(
        "--remaining",
        action="store_true",
        help="exclude rows already marked ordered, shipped, or received from checkout waves",
    )
    parser.add_argument(
        "--allow-partial",
        action="store_true",
        help="exit 0 even when BOM parse errors cause rows to be omitted from the plan",
    )
    args = parser.parse_args(argv)

    if args.window_end < args.deadline:
        print(
            f"error: --window-end ({args.window_end.isoformat()}) cannot be earlier than "
            f"--deadline ({args.deadline.isoformat()})",
            file=sys.stderr,
        )
        return 2

    root = args.root.resolve()
    if not root.is_dir() or not (root / "builds").is_dir():
        print(
            f"error: --root {str(args.root)!r} must be a directory containing builds/",
            file=sys.stderr,
        )
        return 2
    builds, issues = bs.load_builds(root)
    selected = None
    if args.builds:
        selected = []
        for token in args.builds:
            slug = bs.resolve_ref(token, [b.slug for b in builds])
            if slug is None:
                known = ", ".join(b.slug for b in builds) or "none"
                print(f"error: unknown build {token!r} (known: {known})", file=sys.stderr)
                return 2
            selected.append(slug)
    try:
        plan = build_plan(
            builds,
            selected=selected,
            today=args.today or date.today(),
            deadline=args.deadline,
            window_end=args.window_end,
            remaining_only=args.remaining,
        )
        errors = [issue for issue in issues if issue.level == "error"]
        if args.json:
            data = plan_json(plan)
            data["bom_errors"] = [str(issue) for issue in errors]
            print(json.dumps(data, indent=2, allow_nan=False))
        else:
            print(render_plan(plan))
            if errors:
                print(
                    f"\n{len(errors)} BOM problem(s) found (python3 tools/validate_repo.py lists "
                    "them); rows that failed to parse are left out.",
                    file=sys.stderr,
                )
    except (OverflowError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    return 1 if (errors and not args.allow_partial) else 0


if __name__ == "__main__":
    sys.exit(main())
