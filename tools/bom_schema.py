"""Shared BOM schema, parser, build catalog, and file helpers.

Stdlib only (Python 3.11+). validate_repo.py, order_planner.py, and sync_docs.py
all read BOMs through this module, so the schema is defined in exactly one place.
Money is Decimal end to end, so every total is exact to the cent.
"""

from __future__ import annotations

import csv
import io
import os
import re
import subprocess
import unicodedata
from collections import Counter
from collections.abc import Callable, Iterable, Sequence
from dataclasses import asdict, dataclass, field
from decimal import ROUND_HALF_EVEN, ROUND_HALF_UP, Decimal, InvalidOperation
from pathlib import Path
from urllib.parse import unquote

BOM_COLUMNS: tuple[str, ...] = (
    "id",
    "category",
    "item",
    "part_number",
    "qty",
    "unit_usd",
    "line_usd",
    "vendor",
    "url",
    "lead_time_days",
    "status",
    "shared_with",
    "trap_warning",
)

CENT = Decimal("0.01")
ZERO = Decimal("0.00")
LONG_LEAD_DAYS = 14

PURCHASE_STATUSES: tuple[str, ...] = ("not_ordered", "on_hold", "ordered", "shipped", "received")
STATUS_LABELS = {
    "received": "received",
    "shipped": "shipped",
    "ordered": "ordered",
    "on_hold": "on hold",
    "not_ordered": "not ordered",
}
CARRY_STATUS_RE = re.compile(r"^reused(?:_from_(?P<source>[a-z0-9][a-z0-9_-]*))?$")
MONEY_RE = re.compile(r"^\d+\.\d{2}$")
URL_RE = re.compile(r"^https?://[^\s\"'<>]+$")
MAX_BOM_URL_CHARS = 2048
LEAD_RE = re.compile(r"^(\d+)(?:\s*-\s*(\d+))?$")

_UNICODE_CONFUSABLE_TRANS = str.maketrans(
    {
        # Non-Pd lookalike dashes (all Pd dash punctuation is also mapped to '-')
        "\u2212": "-",  # MINUS SIGN
        "\u2796": "-",  # HEAVY MINUS SIGN
        "\u02d7": "-",  # MODIFIER LETTER MINUS SIGN
        "\u2043": "-",  # HYPHEN BULLET
        "\u2500": "-",  # BOX DRAWINGS LIGHT HORIZONTAL
        "\u2501": "-",  # BOX DRAWINGS HEAVY HORIZONTAL
        "\u23af": "-",  # HORIZONTAL LINE EXTENSION
        "\u30fc": "-",  # KATAKANA-HIRAGANA PROLONGED SOUND MARK
        # Fraction / division slashes, ratio colons, tilde lookalikes, and Braille blank
        "\u2044": "/",  # FRACTION SLASH
        "\u2215": "/",  # DIVISION SLASH
        "\u29f8": "/",  # BIG SOLIDUS
        "\u2236": ":",  # RATIO
        "\u02d0": ":",  # MODIFIER LETTER TRIANGULAR COLON
        "\u02dc": "~",  # SMALL TILDE
        "\u2053": "~",  # SWUNG DASH
        "\u223c": "~",  # TILDE OPERATOR
        "\u223d": "~",  # REVERSED TILDE
        "\u2800": " ",  # BRAILLE PATTERN BLANK
        # Non-Cf Default_Ignorable Hangul fillers
        "\u115f": "",  # HANGUL CHOSEONG FILLER
        "\u1160": "",  # HANGUL JUNGSEONG FILLER
        "\u3164": "",  # HANGUL FILLER
        "\uffa0": "",  # HALFWIDTH HANGUL FILLER
        # Cyrillic Latin-lookalike homoglyphs (strictly case-closed)
        "\u0410": "A",
        "\u0430": "a",
        "\u0412": "B",
        "\u0432": "b",
        "\u1c80": "b",
        "\u0421": "C",
        "\u0441": "c",
        "\u1c83": "c",
        "\u0500": "D",
        "\u0501": "d",
        "\u0415": "E",
        "\u0435": "e",
        "\u041d": "H",
        "\u043d": "h",
        "\u04ba": "H",
        "\u04bb": "h",
        "\u0406": "I",
        "\u0456": "i",
        "\u0408": "J",
        "\u0458": "j",
        "\u041a": "K",
        "\u043a": "k",
        "\u041c": "M",
        "\u043c": "m",
        "\u041e": "O",
        "\u043e": "o",
        "\u1c82": "o",
        "\u0420": "P",
        "\u0440": "p",
        "\u051a": "Q",
        "\u051b": "q",
        "\u0405": "S",
        "\u0455": "s",
        "\u0422": "T",
        "\u0442": "t",
        "\u1c84": "t",
        "\u1c85": "t",
        "\u0474": "V",
        "\u0475": "v",
        "\u051c": "W",
        "\u051d": "w",
        "\u0425": "X",
        "\u0445": "x",
        "\u04ae": "Y",
        "\u04af": "y",
        "\u0423": "Y",
        "\u0443": "y",
        # Greek Latin-lookalike homoglyphs (UTS #39 visual skeletons; bicameral pairs
        # Ν/ν -> N/v, Υ/υ -> Y/u, Σ/ς -> unmapped/c diverge visually by case)
        "\u0391": "A",
        "\u03b1": "a",
        "\u0392": "B",
        "\u03b2": "b",
        "\u03f9": "C",
        "\u03f2": "c",
        "\u03c2": "c",
        "\u0395": "E",
        "\u03b5": "e",
        "\u0397": "H",
        "\u03b7": "h",
        "\u0399": "I",
        "\u03b9": "i",
        "\u039a": "K",
        "\u03ba": "k",
        "\u039c": "M",
        "\u03bc": "m",
        "\u03fa": "M",
        "\u03fb": "m",
        "\u039d": "N",
        "\u03bd": "v",
        "\u039f": "O",
        "\u03bf": "o",
        "\u03a1": "P",
        "\u03c1": "p",
        "\u03a4": "T",
        "\u03c4": "t",
        "\u03a5": "Y",
        "\u03c5": "u",
        "\u03a7": "X",
        "\u03c7": "x",
        "\u0396": "Z",
        "\u03b6": "z",
        # Armenian Latin-lookalike homoglyphs (strictly case-closed)
        "\u0555": "O",
        "\u0585": "o",
        # Latin sharp S (case-closed with casefold/upper -> SS/ss)
        "\u00df": "ss",
        "\u1e9e": "SS",
        # Latin extensions, Coptic, math lookalikes, and small capitals (strictly case-closed)
        "\u0131": "i",
        "\ua7ac": "G",
        "\u0261": "g",
        "\ua75e": "V",
        "\ua75f": "v",
        "\u2228": "V",
        "\u2ca4": "C",
        "\u2ca5": "c",
        "\u1d00": "A",
        "\u0299": "B",
        "\u1d04": "C",
        "\u1d05": "D",
        "\u1d07": "E",
        "\ua730": "F",
        "\u0262": "G",
        "\u029c": "H",
        "\u026a": "I",
        "\ua7ae": "I",
        "\u1d0a": "J",
        "\u1d0b": "K",
        "\u029f": "L",
        "\u1d0d": "M",
        "\u0274": "N",
        "\u1d0f": "O",
        "\u1d18": "P",
        "\ua7af": "Q",
        "\u0280": "R",
        "\u01a6": "R",
        "\ua731": "S",
        "\u1d1b": "T",
        "\u1d1c": "U",
        "\u1d20": "V",
        "\u1d21": "W",
        "\u028f": "Y",
        "\u1d22": "Z",
        # Cherokee Latin-lookalike homoglyphs (strictly case-closed)
        "\u13aa": "A",
        "\uab7a": "a",
        "\u13f4": "B",
        "\u13fc": "b",
        "\u13df": "C",
        "\uabaf": "c",
        "\u13a0": "D",
        "\uab70": "d",
        "\u13ac": "E",
        "\uab7c": "e",
        "\u13bd": "G",
        "\uab8d": "g",
        "\u13c0": "G",
        "\uab90": "g",
        "\u13ee": "G",
        "\uabbe": "g",
        "\u13bb": "H",
        "\uab8b": "h",
        "\u13ab": "J",
        "\uab7b": "j",
        "\u13e6": "K",
        "\uabb6": "k",
        "\u13de": "L",
        "\uabae": "l",
        "\u13b7": "M",
        "\uab87": "m",
        "\u13e2": "P",
        "\uabb2": "p",
        "\u13a1": "R",
        "\uab71": "r",
        "\u13d2": "R",
        "\uaba2": "r",
        "\u13d5": "S",
        "\uaba5": "s",
        "\u13da": "S",
        "\uabaa": "s",
        "\u13a2": "T",
        "\uab72": "t",
        "\u13d9": "V",
        "\uaba9": "v",
        "\u13b3": "W",
        "\uab83": "w",
        "\u13d4": "W",
        "\uaba4": "w",
        "\u13a9": "Y",
        "\uab79": "y",
        "\u13c3": "Z",
        "\uab93": "z",
        # Lisu Latin-lookalike homoglyphs (uncased Lo)
        "\ua4ee": "A",
        "\ua4d0": "B",
        "\ua4da": "C",
        "\ua4d3": "D",
        "\ua4f0": "E",
        "\ua4dd": "F",
        "\ua4d6": "G",
        "\ua4e7": "H",
        "\ua4f2": "I",
        "\ua4d9": "J",
        "\ua4d7": "K",
        "\ua4e1": "L",
        "\ua4df": "M",
        "\ua4e0": "N",
        "\ua4f3": "O",
        "\ua4d1": "P",
        "\ua4e3": "R",
        "\ua4e2": "S",
        "\ua4d4": "T",
        "\ua4f4": "U",
        "\ua4e6": "V",
        "\ua4ea": "W",
        "\ua4eb": "X",
        "\ua4ec": "Y",
        "\ua4dc": "Z",
    }
)

# Parts with a documented ordering trap. Keys are matched against the item and
# part number with everything except letters and digits removed, so "DM-H6215",
# "DM H6215" and "dmh6215" all hit. ST3215 is Waveshare's name for the STS3215.
HIGH_RISK_PARTS: dict[str, str] = {
    "STS3215": "STS3215",
    "ST3215": "STS3215",
    "SCS0009": "SCS0009",
    "DMH6215": "DM-H6215",
    "MG996": "MG996R",
}

# Total Kinematics projects that a BOM may name in shared_with. They have no
# builds/ directory because they are designed in their own repositories.
PORTFOLIO_IDS = frozenset({"tk1", "hand1", "glove1", "dog1"})

TIERS: dict[str, str] = {
    "committed": "Committed",
    "tk": "Total Kinematics",
    "next": "Next tier",
    "study": "Study",
}

SKIP_DIRS = frozenset(
    {
        ".git",
        ".venv",
        "venv",
        "node_modules",
        "__pycache__",
        ".pytest_cache",
        ".ruff_cache",
        ".mypy_cache",
        "dist",
        "build",
        "out",
    }
)


@dataclass(frozen=True)
class BuildInfo:
    """Curated facts about a build that a BOM cannot carry."""

    slug: str
    name: str
    short: str
    tier: str
    sequence: int
    guide: str
    tool: str
    run: str
    key_trap: str
    role: str
    compare: tuple[tuple[str, str], ...] = ()


CATALOG: tuple[BuildInfo, ...] = (
    BuildInfo(
        slug="so-101",
        name="SO-101 leader + follower arms",
        short="SO-101",
        tier="committed",
        sequence=1,
        guide="builds/so-101/SO101-BUILD.md",
        tool="builds/so-101/tools/verify_servos.py",
        run="python3 builds/so-101/tools/verify_servos.py --checklist",
        key_trap="STS3215 variants: 7x C001, 2x C044, 3x C046, all 7.4 V; never the 12 V C047",
        role="LeRobot teleop and ACT training rig; the hand, the cart and TK1 all plug into it",
        compare=(("Official BOM", "229.88"), ("WowRobo kit", "259.00")),
    ),
    BuildInfo(
        slug="stringman",
        name="Stringman cable robot",
        short="Stringman",
        tier="committed",
        sequence=2,
        guide="builds/stringman/STRINGMAN-BUILD.md",
        tool="builds/stringman/tools/room_calculator.py",
        run=(
            "python3 builds/stringman/tools/room_calculator.py "
            "--length 4.27 --width 3.66 --height 2.44 --report"
        ),
        key_trap="Buy the 4x DM-H6215 through the BOM's Foxtech link (~$61, not ~$91 each); "
        "anchors need wall studs",
        role="Room-scale LeRobot and MCP robot; the Virginia winter-break build",
        compare=(("DIY kit (out of stock)", "655.00"), ("Assembled", "965.00")),
    ),
    BuildInfo(
        slug="amazinghand",
        name="AmazingHand",
        short="AmazingHand",
        tier="committed",
        sequence=3,
        guide="builds/amazinghand/BUILD_GUIDE.md",
        tool="builds/amazinghand/tools/so101_hand_bridge.py",
        run="python3 builds/amazinghand/tools/so101_hand_bridge.py --demo",
        key_trap="SCS0009 single-axis C001 only (not C013); 5 V class, never a 12 V rail; "
        "unique IDs per hand",
        role="8-DOF hand for the SO-101 wrist; reuses the arm's driver board and 5 V supply",
        compare=(("Seeed right-hand kit", "99.00"),),
    ),
    BuildInfo(
        slug="xlerobot",
        name="XLeRobot mobile manipulator",
        short="XLeRobot",
        tier="next",
        sequence=4,
        guide="builds/xlerobot/XLEROBOT-BUILD.md",
        tool="builds/xlerobot/tools/omni_kinematics.py",
        run="python3 builds/xlerobot/tools/omni_kinematics.py --demo",
        key_trap="12 V LiFePO4 feeds a 30 A+ master disconnect, 15 A servo fuse + 40 A DC E-stop "
        "contactor + two locked 7.4 V bucks, and a 5 A logic fuse + dedicated 5 V bucks for Pi 5 "
        "and USB hub; never raw pack voltage to a servo board or 5 V/12 V hub",
        role="Phase two of the SO-101 pair: both arms on an IKEA RASKOG cart with omni wheels",
        compare=(("Upstream headline", "660.00"),),
    ),
    BuildInfo(
        slug="rocky-desk",
        name="Rocky desk companion",
        short="Rocky desk",
        tier="next",
        sequence=5,
        guide="builds/rocky-desk/ROCKY-BUILD.md",
        tool="builds/rocky-desk/host/rocky_brain.py",
        run="python3 builds/rocky-desk/host/rocky_brain.py --demo",
        key_trap="ESP32-S3 N16R8: GPIO35-37 belong to the PSRAM; the INMP441 mic is 3.3 V only",
        role="ESP32 face, voice and camera; the cheapest and fastest build on the list",
    ),
    BuildInfo(
        slug="hexapods",
        name="Hexapods",
        short="Hexapods",
        tier="next",
        sequence=6,
        guide="builds/hexapods/HEXAPOD-GUIDE.md",
        tool="builds/hexapods/tools/hexapod_sim.py",
        run="python3 builds/hexapods/tools/hexapod_sim.py --gait tripod --preflight",
        key_trap="18x MG996R can stall-draw about 45 A: one 10 A 6 V UBEC per side, "
        "never straight off the 2S pack",
        role="18-DOF MG996R walker, simulated in hexapod_sim.py before any servo is bought",
    ),
)
CATALOG_BY_SLUG: dict[str, BuildInfo] = {info.slug: info for info in CATALOG}


@dataclass(frozen=True)
class Issue:
    """One validation finding. ``level`` is "error" or "warning"."""

    level: str
    check: str
    path: str
    line: int | None
    message: str

    def __str__(self) -> str:
        where = f"{self.path}:{self.line}" if self.line else self.path
        return f"{where}: {self.level} [{self.check}] {self.message}"

    def as_dict(self) -> dict[str, object]:
        return asdict(self)


@dataclass(frozen=True)
class BomRow:
    build: str
    source: str
    line: int
    id: str
    category: str
    item: str
    part_number: str
    qty: Decimal
    unit_usd: Decimal
    line_usd: Decimal
    vendor: str
    url: str
    lead_time_days: int | None
    status: str
    shared_with: tuple[str, ...]
    trap_warning: str

    @property
    def is_carryover(self) -> bool:
        return CARRY_STATUS_RE.match(self.status) is not None

    @property
    def carry_source(self) -> str | None:
        """Build this carry-over row is reused from: reused_from_<x>, else shared_with."""
        match = CARRY_STATUS_RE.match(self.status)
        if match is None:
            return None
        return match.group("source") or (self.shared_with[0] if self.shared_with else None)

    @property
    def high_risk(self) -> tuple[str, ...]:
        return high_risk_labels(self.item, self.part_number)

    @property
    def lead(self) -> int:
        return self.lead_time_days or 0


@dataclass
class Build:
    slug: str
    directory: Path
    info: BuildInfo | None = None
    rows: list[BomRow] = field(default_factory=list)
    extra_boms: list[tuple[Path, list[BomRow]]] = field(default_factory=list)
    has_bom: bool = False

    @property
    def name(self) -> str:
        return self.info.name if self.info else self.slug

    @property
    def short_name(self) -> str:
        return self.info.short if self.info else self.slug

    @property
    def tier(self) -> str:
        return self.info.tier if self.info else "next"

    @property
    def sequence(self) -> int:
        return self.info.sequence if self.info else 99

    @property
    def purchases(self) -> list[BomRow]:
        return [row for row in self.rows if not row.is_carryover]

    @property
    def carryovers(self) -> list[BomRow]:
        return [row for row in self.rows if row.is_carryover]

    @property
    def total(self) -> Decimal:
        return sum((row.line_usd for row in self.rows), ZERO)

    @property
    def max_lead(self) -> int:
        return max((row.lead for row in self.purchases), default=0)

    @property
    def long_lead_total(self) -> Decimal:
        return sum(
            (row.line_usd for row in self.purchases if row.lead >= LONG_LEAD_DAYS), ZERO
        )

    def status_summary(self) -> str:
        return summarize_statuses(self.purchases)


def summarize_statuses(rows: Sequence[BomRow]) -> str:
    """Summarize BOM row statuses consistently across full or filtered row sets."""
    counts = Counter(row.status for row in rows)
    if not counts:
        return "no purchase lines"
    if set(counts) == {"not_ordered"}:
        return "not yet ordered"
    parts = [f"{counts[status]} {label}" for status, label in STATUS_LABELS.items() if counts[status]]
    for status, count in counts.items():
        if status not in STATUS_LABELS:
            parts.append(f"{count} {status}")
    return ", ".join(parts)


_ASCII_CTRL_STRIP_TRANS = str.maketrans(
    "",
    "",
    "".join(chr(c) for c in range(0x20) if chr(c) not in "\t\n\r") + "\x7f",
)

GEAR_RATIO_RE = re.compile(
    r"(?<!\d/)(?<![.\d])(?:"
    r"1(?:\.0+)?\s*[:/]\s*([1-9]\d{1,3}(?:\.\d+)?)"
    r"|([1-9]\d{1,3}(?:\.\d+)?)\s*:\s*1(?:\.0+)?"
    r"|((?:345|191|147)(?:\.0+)?)\s*/\s*1(?:\.0+)?"
    r")(?![.\d])(?!/\d)"
    r"|\bgear\s+ratio\s*[:=]?\s*([1-9]\d{1,3}(?:\.\d+)?)(?:\s*[:/]\s*1(?:\.0+)?)?(?![A-Za-z.\d])(?![:/]\d)"
    r"|\b(?:gear|ratio)\s*[:=]?\s*([1-9]\d{1,3}(?:\.\d+)?)\s*/\s*1(?:\.0+)?(?![.\d])(?!/\d)",
    re.IGNORECASE,
)


def format_ratio_denom(raw_denom: str) -> str:
    """Normalize integer/decimal ratio denominators (e.g. '345.0' -> '345', '345.50' -> '345.5')."""
    if "." in raw_denom:
        whole, frac = raw_denom.split(".", 1)
        frac_clean = frac.rstrip("0")
        return f"{int(whole)}.{frac_clean}" if frac_clean else str(int(whole))
    return str(int(raw_denom))


def extract_gear_ratios(text: str) -> list[str]:
    """Return normalized '1/NNN' gear ratios present in text."""
    ratios: list[str] = []
    for groups in GEAR_RATIO_RE.findall(text):
        denom = next((g for g in groups if g), "")
        if denom:
            ratios.append(f"1/{format_ratio_denom(denom)}")
    return ratios


def normalize_unicode_text(text: str) -> str:
    """Canonicalize Unicode text: strip non-ws Cc/Cf/Cn/Mn/Mc/Me, NFKD, map Pd/Zs/confusables."""
    if text.isascii():
        return text.translate(_ASCII_CTRL_STRIP_TRANS)
    folded = unicodedata.normalize("NFKD", text.translate(_UNICODE_CONFUSABLE_TRANS))
    out: list[str] = []
    for ch in folded:
        cat = unicodedata.category(ch)
        if cat in {"Cf", "Cn", "Mn", "Mc", "Me"} or (cat == "Cc" and ch not in "\t\n\r"):
            continue
        if cat == "Pd":
            out.append("-")
        elif cat == "Zs":
            out.append(" ")
        else:
            out.append(ch)
    return "".join(out).translate(_UNICODE_CONFUSABLE_TRANS)


def has_excessive_url_encoding(url: str, max_passes: int = 8) -> bool:
    """Return True iff iterative percent-decoding fails to stabilize within max_passes."""
    if "%" not in url:
        return False
    current = url
    for _ in range(max_passes):
        decoded = unquote(current)
        if decoded == current:
            return False
        current = decoded
    return unquote(current) != current


def compact(text: str) -> str:
    """Uppercase canonical ASCII letters and digits only: 'DM-H6215 motor' -> 'DMH6215MOTOR'."""
    return re.sub(r"[^A-Z0-9]", "", normalize_unicode_text(text).casefold().upper())


def slug_key(text: str) -> str:
    return re.sub(r"[^a-z0-9]", "", normalize_unicode_text(text).casefold())


def high_risk_labels(*texts: str) -> tuple[str, ...]:
    haystack = compact(" ".join(texts))
    labels: list[str] = []
    for needle, label in HIGH_RISK_PARTS.items():
        if needle in haystack and label not in labels:
            labels.append(label)
    return tuple(labels)


def split_refs(raw: str) -> tuple[str, ...]:
    return tuple(token for token in re.split(r"[;,\s]+", raw.strip().lower()) if token)


def resolve_ref(token: str, slugs: Iterable[str]) -> str | None:
    """Map a build reference or unambiguous prefix ('so101', 'rocky') to a slug."""
    key = slug_key(token)
    if not key:
        return None
    keyed = {slug_key(slug): slug for slug in slugs}
    if key in keyed:
        return keyed[key]
    if len(key) < 4:
        return None
    hits = {slug for k, slug in keyed.items() if k.startswith(key)}
    return hits.pop() if len(hits) == 1 else None


def to_money(value: Decimal) -> Decimal:
    return value.quantize(CENT, rounding=ROUND_HALF_UP)


def money(value: Decimal) -> str:
    """'1234.5' -> '1,234.50' (no currency sign, for aligned tables)."""
    return f"{to_money(value):,.2f}"


def usd(value: Decimal) -> str:
    return f"${money(value)}"


def join_names(items: Sequence[str]) -> str:
    """'a', 'a and b', 'a, b and c'."""
    if len(items) <= 1:
        return "".join(items)
    return ", ".join(items[:-1]) + " and " + items[-1]


def format_table(
    headers: Sequence[str], rows: Sequence[Sequence[str]], right: Iterable[int] = ()
) -> list[str]:
    """Plain aligned text table; ``right`` holds the indexes of right-aligned columns."""
    aligned = set(right)
    widths = [len(h) for h in headers]
    for row in rows:
        widths = [max(width, len(cell)) for width, cell in zip(widths, row)]

    def fmt(cells: Sequence[str]) -> str:
        parts = [
            cell.rjust(widths[i]) if i in aligned else cell.ljust(widths[i])
            for i, cell in enumerate(cells)
        ]
        return "  " + "  ".join(parts).rstrip()

    return [fmt(headers), *(fmt(row) for row in rows)]


def relpath(path: Path, root: Path) -> str:
    try:
        return path.relative_to(root).as_posix()
    except ValueError:
        return path.as_posix()


def parse_decimal(raw: str) -> Decimal | None:
    """Parse a finite Decimal string, returning None on invalid or non-finite input."""
    try:
        value = Decimal(raw)
    except InvalidOperation:
        return None
    return value if value.is_finite() else None


_decimal = parse_decimal


def _header_problem(cells: list[str]) -> str:
    missing = [name for name in BOM_COLUMNS if name not in cells]
    extra = [name for name in cells if name not in BOM_COLUMNS]
    details = []
    if missing:
        details.append("missing " + ", ".join(missing))
    if extra:
        details.append("unexpected " + ", ".join(extra or ["(blank)"]))
    if not details:
        details.append("columns out of order")
    return f"header must be exactly {','.join(BOM_COLUMNS)} ({'; '.join(details)})"


def parse_bom(path: Path, root: Path, build: str) -> tuple[list[BomRow], list[Issue]]:
    """Parse one BOM file. Returns the rows that parsed and every problem found."""
    rel = relpath(path, root)
    issues: list[Issue] = []
    try:
        text = path.read_text(encoding="utf-8-sig")
    except (OSError, UnicodeDecodeError) as exc:
        return [], [Issue("error", "schema", rel, None, f"cannot read as UTF-8 text: {exc}")]

    rows: list[BomRow] = []
    seen: dict[str, int] = {}
    header_seen = False
    reader = csv.reader(io.StringIO(text, newline=""), strict=True)
    try:
        for record in reader:
            line = reader.line_num
            cells = [cell.strip() for cell in record]
            if not any(cells):
                continue
            if not header_seen:
                header_seen = True
                if tuple(cells) != BOM_COLUMNS:
                    issues.append(Issue("error", "schema", rel, line, _header_problem(cells)))
                    return [], issues
                continue
            if len(cells) != len(BOM_COLUMNS):
                issues.append(
                    Issue(
                        "error",
                        "schema",
                        rel,
                        line,
                        f"expected {len(BOM_COLUMNS)} fields, found {len(cells)}",
                    )
                )
                continue

            def report(message: str, check: str = "schema", line: int = line) -> None:
                issues.append(Issue("error", check, rel, line, message))

            row = _parse_row(dict(zip(BOM_COLUMNS, cells)), build, rel, line, report)
            if row is None:
                continue
            if row.id in seen:
                report(f"{row.id}: duplicate id (first used on line {seen[row.id]})")
            else:
                seen[row.id] = line
            rows.append(row)
    except csv.Error as exc:
        issues.append(Issue("error", "schema", rel, reader.line_num, f"malformed CSV: {exc}"))
    if not header_seen:
        issues.append(
            Issue("error", "schema", rel, None, "file is empty; expected the BOM header")
        )
    return rows, issues


def _parse_row(
    data: dict[str, str], build: str, rel: str, line: int, report: Callable[..., None]
) -> BomRow | None:
    """Check one data row. ``report(message, check)`` records each problem."""
    row_id = data["id"] or f"line {line}"
    usable = True
    if not data["id"]:
        report("empty id")
        usable = False
    if not data["item"]:
        report(f"{row_id}: empty item")

    numbers: dict[str, Decimal] = {}
    for column in ("qty", "unit_usd", "line_usd"):
        raw = data[column]
        value = _decimal(raw) if raw else None
        if value is None:
            report(f"{row_id}: {column} {raw!r} is not a number")
            usable = False
        elif value < 0:
            report(f"{row_id}: negative {column} {raw}", "price")
            usable = False
        elif column == "qty" and value <= 0:
            report(f"{row_id}: qty must be positive, got {raw}", "schema")
            usable = False
        else:
            numbers[column] = value
    if "line_usd" in numbers and not MONEY_RE.match(data["line_usd"]):
        report(f"{row_id}: line_usd {data['line_usd']!r} must have exactly two decimals")
    if len(numbers) == 3:
        product = numbers["qty"] * numbers["unit_usd"]
        allowed = {
            product.quantize(CENT, rounding=ROUND_HALF_UP),
            product.quantize(CENT, rounding=ROUND_HALF_EVEN),
        }
        if numbers["line_usd"] not in allowed:
            report(
                f"{row_id}: line_usd {data['line_usd']} != qty {data['qty']} x unit_usd "
                f"{data['unit_usd']} = {to_money(product)}",
                "price",
            )

    status = data["status"]
    carryover = CARRY_STATUS_RE.match(status) is not None
    if not carryover and status not in PURCHASE_STATUSES:
        report(
            f"{row_id}: status {status!r} must be one of {', '.join(PURCHASE_STATUSES)} "
            "or reused_from_<build>"
        )
    if carryover and numbers.get("unit_usd", ZERO) != 0:
        report(
            f"{row_id}: carry-over rows must have unit_usd 0.00; the source build pays for it",
            "price",
        )

    lead: int | None = None
    raw_lead = data["lead_time_days"]
    if raw_lead:
        match = LEAD_RE.match(raw_lead)
        if match is None:
            report(f"{row_id}: lead_time_days {raw_lead!r} must be whole days, e.g. 10 or 7-14")
        else:
            low, high = int(match.group(1)), int(match.group(2) or match.group(1))
            if high < low:
                report(f"{row_id}: lead_time_days range {raw_lead!r} is reversed")
            lead = max(low, high)
    elif not carryover:
        report(f"{row_id}: lead_time_days is empty")

    url = data["url"]
    if url:
        if len(url) > MAX_BOM_URL_CHARS:
            report(f"{row_id}: url length ({len(url)}) exceeds maximum {MAX_BOM_URL_CHARS} chars")
        elif not URL_RE.match(url):
            report(f"{row_id}: url {url!r} is not an http(s) URL")
        elif has_excessive_url_encoding(url):
            report(f"{row_id}: url has excessive nested percent-encoding (>8 passes)")

    risky = high_risk_labels(data["item"], data["part_number"])
    if risky and not data["trap_warning"]:
        report(
            f"{row_id}: {', '.join(risky)} is a known high-risk part; "
            "trap_warning must say what to avoid",
            "trap",
        )

    if not usable:
        return None
    return BomRow(
        build=build,
        source=rel,
        line=line,
        id=data["id"],
        category=data["category"],
        item=data["item"],
        part_number=data["part_number"],
        qty=numbers["qty"],
        unit_usd=numbers["unit_usd"],
        line_usd=numbers["line_usd"],
        vendor=data["vendor"],
        url=url,
        lead_time_days=lead,
        status=status,
        shared_with=split_refs(data["shared_with"]),
        trap_warning=data["trap_warning"],
    )


def build_dirs(root: Path) -> list[Path]:
    base = root / "builds"
    if not base.is_dir():
        return []
    return sorted(
        path for path in base.iterdir() if path.is_dir() and not path.name.startswith((".", "_"))
    )


def load_builds(root: Path) -> tuple[list[Build], list[Issue]]:
    """Parse builds/*/bom.csv (totals) and validate any extra builds/*/bom?*.csv files."""
    builds: list[Build] = []
    issues: list[Issue] = []
    for directory in build_dirs(root):
        build = Build(
            slug=directory.name, directory=directory, info=CATALOG_BY_SLUG.get(directory.name)
        )
        bom = directory / "bom.csv"
        if bom.is_file():
            build.has_bom = True
            build.rows, problems = parse_bom(bom, root, build.slug)
            issues.extend(problems)
        else:
            issues.append(
                Issue("error", "build", relpath(directory, root), None, "build has no bom.csv")
            )
        for extra in sorted(directory.glob("bom?*.csv")):
            extra_rows, extra_problems = parse_bom(extra, root, build.slug)
            issues.extend(extra_problems)
            build.extra_boms.append((extra, extra_rows))
        builds.append(build)
    builds.sort(key=lambda b: (b.sequence, b.slug))
    return builds, issues


def repo_files(root: Path) -> list[Path]:
    """Tracked plus untracked-but-not-ignored files; a filtered walk outside git."""
    if (root / ".git").exists():
        try:
            proc = subprocess.run(
                [
                    "git",
                    "-C",
                    str(root),
                    "ls-files",
                    "-z",
                    "--cached",
                    "--others",
                    "--exclude-standard",
                ],
                capture_output=True,
                check=True,
                timeout=60,
            )
        except (OSError, subprocess.SubprocessError):
            pass
        else:
            names = proc.stdout.decode("utf-8", "surrogateescape").split("\0")
            return sorted({root / name for name in names if name and (root / name).is_file()})
    found: list[Path] = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(
            name for name in dirnames if name not in SKIP_DIRS and not name.endswith(".egg-info")
        )
        found.extend(Path(dirpath) / name for name in filenames if name != ".DS_Store")
    return sorted(found)


def read_text(path: Path, limit: int = 4_000_000) -> str | None:
    """File contents as text, or None for binary, oversized, or unreadable files."""
    try:
        data = path.read_bytes()
    except OSError:
        return None
    if len(data) > limit or b"\0" in data[:8192]:
        return None
    return data.decode("utf-8", errors="replace")
