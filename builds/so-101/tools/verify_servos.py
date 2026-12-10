#!/usr/bin/env python3
"""SO-101 servo variant validator, hardware-trap guardrail, and commissioning checklist CLI.

Pure Python 3.11+ standard library (zero external runtime dependencies).

Canonical SO-101 (April 2025) 12-servo specification (upstream lerobot docs/source/so101.mdx,
all 7.4 V nominal, 5 V PSU rail):
  - 7x STS3215-C001 (1/345) — follower J1-J6 + leader J2 (shoulder_lift)
  - 2x STS3215-C044 (1/191) — leader J1 (shoulder_pan) + J3 (elbow_flex) (Seeed SKU 101090141)
  - 3x STS3215-C046 (1/147) — leader J4-J6 (Seeed SKU 101090142)

Manifest JSON formats supported by `validate_manifest`:
  1. Joint-assigned manifest:
     {
       "revision": "SO-101",
       "driver_boards": 2,
       "power_supplies_5v": 2,
       "psu_voltage_v": 5.0,
       "usb_camera": true,
       "servos": [
         {"arm": "follower", "joint_idx": 1, "servo_id": 1, "variant": "C001", "voltage_v": 7.4}
       ]
     }
  2. Cart / bin-count manifest:
     {
       "revision": "SO-101",
       "driver_boards": 2,
       "power_supplies_5v": 2,
       "psu_voltage_v": 5.0,
       "usb_camera": true,
       "counts": {"C001": 7, "C044": 2, "C046": 3}
     }
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
import unicodedata
from collections import Counter
from collections.abc import Callable
from dataclasses import asdict, dataclass
from fractions import Fraction
from pathlib import Path
from typing import Any, Literal
from urllib.parse import unquote, urlsplit


def _load_canonical_bom_helpers() -> tuple[
    Callable[[str], str],
    Callable[[str, int], bool],
    re.Pattern[str],
    Callable[[str], str],
    Callable[[str], list[str]],
]:
    """Import single-source Unicode, URL-encoding, and gear-ratio helpers from tools/bom_schema.py."""
    for mod_name in ("bom_schema", "tools.bom_schema"):
        existing = sys.modules.get(mod_name)
        if existing is not None and hasattr(existing, "normalize_unicode_text"):
            return (
                existing.normalize_unicode_text,
                existing.has_excessive_url_encoding,
                existing.GEAR_RATIO_RE,
                existing.format_ratio_denom,
                existing.extract_gear_ratios,
            )
    try:
        import bom_schema as _bs  # type: ignore[import-not-found]

        return (
            _bs.normalize_unicode_text,
            _bs.has_excessive_url_encoding,
            _bs.GEAR_RATIO_RE,
            _bs.format_ratio_denom,
            _bs.extract_gear_ratios,
        )
    except ImportError:
        tools_dir = Path(__file__).resolve().parents[3] / "tools"
        if (tools_dir / "bom_schema.py").is_file():
            tools_str = str(tools_dir)
            if tools_str not in sys.path:
                sys.path.insert(0, tools_str)
            import bom_schema as _bs  # type: ignore[import-not-found]

            return (
                _bs.normalize_unicode_text,
                _bs.has_excessive_url_encoding,
                _bs.GEAR_RATIO_RE,
                _bs.format_ratio_denom,
                _bs.extract_gear_ratios,
            )
        raise


(
    _normalize_unicode_text,
    _has_excessive_url_encoding,
    _GEAR_RATIO_RE,
    _format_ratio_denom,
    _bs_extract_gear_ratios,
) = _load_canonical_bom_helpers()

ArmName = Literal["follower", "leader"]
VariantCode = Literal["C001", "C044", "C046"]
Severity = Literal["ERROR", "WARNING"]

EXPECTED_BOM_HEADERS: tuple[str, ...] = (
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

_DEC_NUM = (
    r"(?:(?<!\d[.,·])(?:(?<![\d.])|(?<=\.\.))(?:[1-9]\d{0,2}(?:,\d{3})+|\d+(?:[.,·]\d+)?)"
    r"|(?<![\d.,·])\.\d+|(?<![A-Za-z0-9.,·\)\]])[,·]\d+)(?![.,·]\d)"
)
_ELECTRICAL_V_PREFIXES: tuple[str, ...] = (
    "OUTPUTDC",
    "INPUTDC",
    "VOLTAGE",
    "ADAPTER",
    "CHARGER",
    "CONVERTER",
    "REGULATOR",
    "BATTERY",
    "SUPPLY",
    "LAPTOP",
    "BARREL",
    "OUTPUT",
    "POWER",
    "BRICK",
    "MOTOR",
    "SERVO",
    "BOOST",
    "INPUT",
    "ACDC",
    "SMPS",
    "BUCK",
    "WALL",
    "VOUT",
    "RAIL",
    "VOLT",
    "MAX",
    "PSU",
    "PWR",
    "USB",
    "VIN",
    "VCC",
    "VDD",
    "AUX",
    "BUS",
    "OUT",
    "BAT",
    "POE",
    "DC",
    "AC",
    "US",
    "PD",
    "QC",
    "IN",
)
_ELECTRICAL_V_PREFIX_LOOKBEHIND = "|".join(
    rf"(?<![A-Z]{pfx})(?<={pfx})" for pfx in _ELECTRICAL_V_PREFIXES
)
_V_LEAD_GUARD = (
    rf"(?:(?<![A-Z])|(?<=\d[x×])|(?<=\d [x×])|(?<![A-Z][PVX×])(?<=[PVX×])|"
    rf"{_ELECTRICAL_V_PREFIX_LOOKBEHIND})"
)
# High-hazard 12 V / 24 V rails fail closed on ALL single-letter and multi-letter glued
# prefixes; explicit non-voltage SKUs/standards (ADC12V, M12V, A12V, L12VX1, UL-94V-0,
# CH340V, ESP32V3, REV2V) are stripped upfront by _strip_non_electrical_tokens().
_V_END_GUARD = (
    r"(?:(?![A-Z0-9])"
    r"|(?=[x×]\s*(?:[.,·]?\d))"
    r"|(?=\d+(?:[.,·]\d+)?\s*(?:mA|A|W)(?:(?![A-Z])|(?=PSU|DC|AC|PD|QC)))"
    r"|(?=552[15](?!\d))"
    r"|(?=C[0O]\d{3}))"
)
_V_SPEC = (
    rf"(?:(?:DC|AC)\s*)?(?:(?<![A-Za-z0-9.,·-]){_DEC_NUM}\s*[-–~]\s*)?"
    rf"{_V_LEAD_GUARD}{_DEC_NUM}\s*-?\s*"
    rf"V(?:DC|AC(?!\s*[-/]\s*DC\b)|OUT|OLTS?(?:\s+(?:DC|AC(?!\s*[-/]\s*DC\b)))?|\s+(?:DC|AC(?!\s*[-/]\s*DC\b)))?"
    rf"{_V_END_GUARD}"
)
_NEG_V_SPEC = (
    rf"(?:{_V_SPEC}"
    rf"|(?<![A-Za-z0-9])[A-Z×]{{1,6}}(?:12|24)(?:[.,·]0+)?\s*-?\s*"
    rf"V(?:DC|AC(?!\s*[-/]\s*DC\b)|OUT|OLTS?)?{_V_END_GUARD})"
)
_AMP_SPEC = rf"{_DEC_NUM}\s*-?\s*(?:mA|A)(?:MP(?:S|ERES?)?)?(?![A-Z])"
_AMP_RANGE_SPEC = (
    rf"(?:{_AMP_SPEC}(?:(?:\s*[-–/~]\s*|\s+to\s+){_AMP_SPEC})?"
    rf"|{_DEC_NUM}(?:\s*[-–/~]\s*|\s+to\s+){_AMP_SPEC})"
)
_WATT_SPEC = rf"{_DEC_NUM}\s*-?\s*(?:mW|kW|W)(?:ATTS?)?(?![A-Z])"
_POWER_ATOM = rf"(?:{_AMP_SPEC}|{_WATT_SPEC})"
_POWER_QUAL = r"(?:(?:rated(?:\s+at)?|output|at(?:\s+max\.?)?|up\s+to|max\.?)\s+)"
_POWER_SEP = (
    rf"(?:\s*(?:DC[\s/-]+|@\s*|[-–—−~/x×*:_]\s*(?:{_POWER_QUAL})?|"
    rf"\b{_POWER_QUAL})|\s+)"
)
_POWER_UNIT = (
    rf"(?:{_POWER_ATOM}|\(\s*(?:{_POWER_QUAL})?{_POWER_ATOM}"
    rf"(?:\s*[,/]\s*(?:{_POWER_QUAL})?{_POWER_ATOM})?(?:\s+(?:max\.?|rated|output))?\s*\))"
)
_PAIRED_POWER_TAIL = (
    rf"(?:{_POWER_SEP}{_POWER_UNIT}"
    rf"|\s*\(\s*(?:{_POWER_QUAL})?{_POWER_ATOM}(?:\s*[,/]\s*(?:{_POWER_QUAL})?{_POWER_ATOM})?"
    rf"(?:\s+(?:max\.?|rated|output))?\s*\))"
    rf"(?:{_POWER_SEP}{_POWER_UNIT})?"
)
_NEG_MODEL_REF = (
    r"(?:\s+(?:version|model|edition|unit|variant|option|adapter|psu|brick|supply))?"
    r"(?:\s*[,;]\s*(?:which|that(?:\s+one)?)\s+is\b)?"
)
_POS_RAIL_DESC = (
    r"(?:OUTPUTS?|OUT|RAILS?|SUPPL(?:Y|IES)|PSUS?|ADAPTERS?|BRICKS?|POWER|VERSIONS?|MODELS?|EDITIONS?|"
    r"BUCKS?|BOOSTS?|CHARGERS?|REGULATORS?|CONVERTERS?|SMPS|STEP[-\s]*(?:DOWN|UP)|"
    r"SERVOS?|DRIVERS?|BOARDS?|TRIGGERS?|DECOYS?|MODULES?|INVERTERS?|BATTER(?:Y|IES)|BANKS?|"
    r"BARRELS?|JACKS?|PLUGS?|PORTS?|CHANNELS?|LINES?|MULTI[-\s]*RAIL|DUAL[-\s]*RAIL|AUXILIARY|SWITCHING|"
    r"SELECTABLE|SWITCHABLE|ADJUSTABLE)\b"
)
_NOT_POS_RAIL = rf"(?!(?:(?:,\s*|;\s*|\s+)[a-z0-9./×-]+){{0,2}}(?:,\s*|;\s*|\s+){_POS_RAIL_DESC})"
_OR_POS_RAIL_DESC = (
    r"(?:OUTPUTS?|OUT|RAILS?|BUCKS?|BOOSTS?|CHARGERS?|REGULATORS?|CONVERTERS?|SMPS|STEP[-\s]*(?:DOWN|UP)|"
    r"SERVOS?|DRIVERS?|BOARDS?|TRIGGERS?|DECOYS?|MODULES?|INVERTERS?|BATTER(?:Y|IES)|BANKS?|"
    r"BARRELS?|JACKS?|PLUGS?|PORTS?|CHANNELS?|LINES?|MULTI[-\s]*RAIL|DUAL[-\s]*RAIL|AUXILIARY|SWITCHING|"
    r"SELECTABLE|SWITCHABLE|ADJUSTABLE)\b"
)
_OR_NOT_POS_RAIL = (
    rf"(?!(?:(?:,\s*|;\s*|\s+)[a-z0-9./×-]+){{0,2}}(?:,\s*|;\s*|\s+){_OR_POS_RAIL_DESC})"
)
_BARE_CONT_V = (
    rf"{_NEG_V_SPEC}(?!{_POWER_SEP}{_POWER_ATOM})"
    rf"(?!\s*\(\s*(?:{_POWER_QUAL})?{_POWER_ATOM})"
    rf"{_NOT_POS_RAIL}"
)
_NEG_PREFIX = (
    r"\b(?:(?:DO\s+)?NOT(?:\s+(?:USE|BUY))?|NEVER(?:\s+(?:USE|BUY))?|"
    r"NO|NON|NEITHER|EXCLUDE|EXCLUDING)\s+(?:(?:A|AN|THE|ANY|FOR)\s+)?"
)
_NEG_PREFIX_ALLOW_AND = (
    r"\b(?:(?:DO\s+)?NOT(?:\s+(?:USE|BUY))?|NEVER(?:\s+(?:USE|BUY))?|"
    r"NEITHER|EXCLUDE|EXCLUDING)\s+(?:(?:A|AN|THE|ANY|FOR)\s+)?"
)
_SHARED_POWER_TAIL = (
    rf"(?:{_POWER_SEP}{_POWER_UNIT}"
    rf"|\s*\(\s*(?:{_POWER_QUAL})?{_POWER_ATOM}(?:\s*[,/]\s*(?:{_POWER_QUAL})?{_POWER_ATOM})?\s*\))"
)
_NEG_PREFIX_TRIGGER_RE = re.compile(
    r"\b(?:DO\s+NOT|NOT|NEVER|NO|NON|NEITHER|EXCLUDE|EXCLUDING)\b",
    re.IGNORECASE,
)
_NEGATED_VOLT_RE = re.compile(
    # Branch 1a: explicit NOT/NEVER/NEITHER/EXCLUDE paired voltage with closed-bracketed
    # slash/AND continuations like "(NOT 12V 5A / 24V 5A)" or "(NOT 12V 2A and 24V 3A)",
    # never crossing past ')' or into positive rails (Dual-Rail, Multi-Rail, barrel, charger).
    rf"{_NEG_PREFIX_ALLOW_AND}{_NEG_V_SPEC}{_NEG_MODEL_REF}{_PAIRED_POWER_TAIL}"
    rf"(?:"
    rf"(?:\s*/\s*{_NEG_V_SPEC}{_PAIRED_POWER_TAIL})+(?=\s*[)\];])"
    rf"|(?:\s*,\s*{_NEG_V_SPEC}(?:{_PAIRED_POWER_TAIL})?{_NOT_POS_RAIL})*"
    rf"(?:\s*,?\s+\bAND\b\s+{_NEG_V_SPEC}(?:{_PAIRED_POWER_TAIL})?{_NOT_POS_RAIL})+(?=\s*[)\];])"
    rf")"
    # Branch 1b: negated voltage with paired current/wattage (+ optional AC qualifier, OR/NOR, or closed-bracket comma list).
    rf"|{_NEG_PREFIX}{_NEG_V_SPEC}{_NEG_MODEL_REF}{_PAIRED_POWER_TAIL}(?:\s+AC(?!\s*(?:[-/]\s*DC\b|[- ]?to[- ]?DC\b))\b{_NOT_POS_RAIL})?"
    rf"(?:"
    rf"(?:\s*,\s*{_NEG_V_SPEC}(?:{_PAIRED_POWER_TAIL})?{_NOT_POS_RAIL})*"
    rf"(?:\s*,?\s+\b(?:OR|NOR)\b\s+{_NEG_V_SPEC}(?:{_PAIRED_POWER_TAIL})?{_OR_NOT_POS_RAIL})+"
    rf"|(?:\s*,\s*{_NEG_V_SPEC}(?:{_PAIRED_POWER_TAIL})?{_NOT_POS_RAIL})+(?=\s*[)\];])"
    rf")?"
    # Branch 2: tight slash-joined voltage list (e.g. "NOT 12V/24V" or "NOT 12V/24V 5A adapter")
    # without spaces around '/', stripping any paired amps without backtracking on trailing nouns.
    rf"|{_NEG_PREFIX}{_NEG_V_SPEC}(?:/{_NEG_V_SPEC})+(?:{_SHARED_POWER_TAIL})?"
    # Branch 3a: explicit NOT/NEVER/NEITHER/EXCLUDE bare AND list (excludes bare "no 3.3V and 12V"
    # and any positive-rail descriptor within 0..2 modifier words).
    rf"|{_NEG_PREFIX_ALLOW_AND}{_NEG_V_SPEC}"
    rf"(?:\s*,\s*{_BARE_CONT_V})*(?:\s*,?\s+\bAND\b\s+{_BARE_CONT_V})+"
    # Branch 3b: bare negated voltage with optional OR/NOR (stripping paired amps cleanly)
    # or closed-bracket bare comma/slash continuations (never unbracketed spaced '/' contrasts).
    rf"|{_NEG_PREFIX}{_NEG_V_SPEC}"
    rf"(?:"
    rf"(?:\s*,\s*{_BARE_CONT_V})*(?:\s*,?\s+\b(?:OR|NOR)\b\s+{_NEG_V_SPEC}(?:{_PAIRED_POWER_TAIL})?{_OR_NOT_POS_RAIL})+"
    rf"|(?:\s*,\s*{_BARE_CONT_V})+(?=\s*[)\];])"
    rf"|(?:\s*/\s*{_BARE_CONT_V})+(?=\s*[)\];])"
    rf")?",
    re.IGNORECASE,
)
_SUFFIX_NEG_KEYWORD_RE = re.compile(
    r"\b(?:(?:IS\s+|ARE\s+)?NOT\s+(?:SUPPORTED|RECOMMENDED|COMPATIBLE|ALLOWED|INCLUDED|USED)|"
    r"UNSUPPORTED|EXCLUDED)\b",
    re.IGNORECASE,
)
_SUFFIX_NEG_VOLT_TAIL_RE = re.compile(
    rf"(?<![.\d]){_NEG_V_SPEC}(?:(?:/|\s+(?:OR|AND)\s+){_NEG_V_SPEC}){{0,6}}(?:{_PAIRED_POWER_TAIL})?\s+$",
    re.IGNORECASE,
)
_RATIO_ITEM = (
    r"(?:1(?:\.0+)?\s*[:/]\s*\d{2,4}(?:\.\d+)?|\d{2,4}(?:\.\d+)?\s*[:/]\s*1(?:\.0+)?)(?![.\d])(?!/\d)"
)
_NEGATED_RATIO_RE = re.compile(
    rf"{_NEG_PREFIX}(?:(?:GEAR(?:\s+RATIO)?|RATIO)\s*[:=]?\s*)?{_RATIO_ITEM}"
    rf"(?:"
    rf"(?:\s*,\s*{_RATIO_ITEM})*(?:\s*,?\s+\b(?:OR|NOR|AND)\b\s+{_RATIO_ITEM})+"
    rf"|(?:\s*,\s*{_RATIO_ITEM})+(?=\s*(?:$|[)\];]))"
    rf")?",
    re.IGNORECASE,
)
_AC_MAINS_TRAILING_AC = (
    rf"(?:\s*[,/;]?\s*(?:AC|~)(?![A-Za-z0-9])"
    rf"(?=\s*(?:$|[,;)\]|/]|in(?:put)?\b|max\.?\b|up\s+to\b|{_DEC_NUM}\s*-?\s*(?:mA|A)(?![A-Z]))))?"
)
_AC_MAINS_AMP_TAIL = (
    rf"(?:(?:\s*[,/;]\s*|\s+)(?:\(\s*)?(?:(?:47|50)\s*[-–~/]\s*(?:60|63)\s*Hz{_AC_MAINS_TRAILING_AC}(?:\s*\))?(?:\s*[,/;]\s*|\s+)?)?"
    rf"(?:\(\s*)?(?:(?:max\.?|up\s+to)\s+)?{_AMP_RANGE_SPEC}(?:\s+(?:max\.?|ac|input))*(?:\s*\))?"
    rf"|(?:\s*[,/;]\s*|\s+)(?:\(\s*)?(?:47|50)\s*[-–~/]\s*(?:60|63)\s*Hz{_AC_MAINS_TRAILING_AC}(?:\s*\))?)?"
)
_IEC_FUSE_SPEC = (
    r"(?:(?<![A-Za-z0-9])[TF]\d+(?:[.,·]\d+)?\s*A(?![A-Z])"
    r"\s*[/,\s]\s*(?:125|250)\s*-?\s*V(?:AC)?(?![A-Z])(?:\s+fuse\b)?"
    r"|(?<!\d[.,·])(?<![\d.])(?:125|250)\s*-?\s*V(?:AC)?(?![A-Z])"
    r"\s*[/,\s]\s*[TF]\d+(?:[.,·]\d+)?\s*A(?![A-Z])(?:\s+fuse\b)?"
    r"|(?<!\d[.,·])(?<![\d.])(?:125|250)\s*-?\s*V(?:AC)?(?![A-Z])\s+fuse\b"
    r"|\bfuse\s*[:=#-]?\s*(?:125|250)\s*-?\s*V(?:AC)?(?![A-Z]))"
)
_AC_MAINS_VOLT_RE = re.compile(
    rf"(?:(?:\bAC\s*)?(?<!\d[.,·])(?<![\d.])(?:85|90|100|110|115|120|200|210|220|230)\s*(?:V(?:AC|OLTS?)?)?\s*[-–~/]\s*"
    rf"(?:220|230|240|250|264|265)\s*-?\s*V(?:AC|OLTS?)?(?:\s*(?:AC|~))?(?![A-Z])"
    rf"(?!\s*DC\b(?!\s*{_DEC_NUM}\s*-?\s*V(?:DC|OUT|OLTS?)?{_V_END_GUARD}))"
    rf"|\bAC\s*(?:85|90|100|110|115|120|200|210|220|230|240|250|264|265)\s*-?\s*V(?:AC|OLTS?)?(?:\s*~)?(?![A-Z])"
    rf"|(?<!\d[.,·])(?<![\d.])(?:85|90|100|110|115|120|200|210|220|230|240|250|264|265)\s*-?\s*V(?:AC|\s*AC|\s*~)(?![A-Z])"
    rf"|(?:^|(?<=[(,;\[\]|]\s)|(?<=[(,;\[\]|]))AC\s+(?:47|50)\s*[-–~/]\s*(?:60|63)\s*Hz(?:\s*\))?"
    rf"(?![\s_-]*transformer\b)(?:\s*[,/;]\s*|\s+)\(\s*(?:(?:max\.?|up\s+to)\s+)?{_AMP_RANGE_SPEC}(?:\s+(?:max\.?|ac|input))*\s*\)"
    rf"|(?:(?<=\binput\s)AC\s+)?\b(?:47|50)\s*[-–~/]\s*(?:60|63)\s*Hz)"
    rf"(?:\s*\))?"
    rf"{_AC_MAINS_AMP_TAIL}"
    rf"|{_IEC_FUSE_SPEC}",
    re.IGNORECASE,
)
_AC_MAINS_FREQ_WITH_DC_RE = re.compile(
    rf"(?<![A-Za-z0-9])AC\s+(?:(?:47|50)\s*[-–~/]\s*(?:60|63)|50|60)\s*Hz"
    rf"(?:\s*\))?(?![\s_-]*transformer\b){_AC_MAINS_AMP_TAIL}",
    re.IGNORECASE,
)
_PSU_NOUN_AHEAD = (
    r"(?:dc\s+|ac\s*/?\s*dc\s+|switching\s+|wall\s+|barrel[-\s]+|plug-in\s+)*"
    r"(?:power\s+)?(?:suppl(?:y|ies)|psu|adapter|brick|charger|smps|converter|regulator)\b"
)
_TRAILING_AMP_AHEAD = (
    rf"\s*[:=#-]?\s*(?:(?:at|for|to)\s+)?(?:(?:max\.?|up\s+to)\s+)?"
    rf"(?:[tf]\s*-?\s*)?{_DEC_NUM}\s*-?\s*(?:mA|A)(?![A-Z])"
)
_VOLT_END_RE = re.compile(
    rf"{_V_SPEC}\s*[\)\]]?(?:\s*[/,;@:=x×*\-–—−~]\s*|\s+)$",
    re.IGNORECASE,
)
_ACCESSORY_PREP_END_RE = re.compile(
    r"(?:"
    r"(?:\b(?:with|incl(?:uding|udes?)?|plus|and)\b|\bw[/.]|[+&])"
    r"\s*(?:(?:a|an|the)\s+)?"
    r")$",
    re.IGNORECASE,
)
_ACCESSORY_CLAUSE_PUNCT_END_RE = re.compile(r"[,;/:\-–—]\s*(?:(?:a|an|the)\s+)?$", re.IGNORECASE)
_ACCESSORY_OPEN_BRACKET_END_RE = re.compile(r"[\(\[]\s*(?:(?:a|an|the)\s+)?$", re.IGNORECASE)
_EARLIER_PSU_NOUN_RE = re.compile(
    r"\b(?:power\s+suppl(?:y|ies)|switching\s+(?:power\s+)?suppl(?:y|ies)|"
    r"power\s+adapter|wall\s+adapter|dc\s+adapter|wall\s+wart|power\s+brick|"
    r"charger|smps|converter|regulator|(?<!-)psu(?!-))\b",
    re.IGNORECASE,
)
_SHORT_TERM_QUAL = (
    r"(?:max\.?\s+)?(?:peak|pk\.?|surge|inrush|burst|transient|momentary|"
    r"short[-\s]?term|intermittent|pulsed?|inst(?:antaneous)?|stall)"
    r"(?:\s+(?:surge|current|load|rating|output))?s?"
    r"|ocp|over[-\s]?current(?:\s+(?:protection|limit|trip))?|trip(?:\s+point)?"
)
_CONNECTOR_NOUN = (
    r"(?:dc\s+)?(?:barrel(?:[-\s]+(?:jack|plug|connector|cable|cord))?|"
    r"cable|cord|wire|jack|plug(?!-in\b)|connector|lead|harness)s?"
)
_BARREL_DIM_PREFIX = r"\d+(?:[.,·]\d+)?\s*[x×]\s*\d+(?:[.,·]\d+)?\s*(?:mm\s+)?"
_PART_COMPONENT_NOUN = (
    r"(?:(?:rocker|toggle|power|inline|in-line|on[/\s-]?off|slide|push|dip|rotary|master)\s+)?switch(?:es)?"
    r"|(?:(?:screw|barrier|spring|pluggable|phoenix|wago|pcb)\s+)?terminal(?:\s+blocks?|s)?"
    r"|(?:(?:solid[-\s]?state|ssr|spst|spdt|dpdt|automotive|dc|power)\s+)?relays?"
    r"|(?:(?:power|n-?channel|p-?channel)\s+)?(?:mosfets?|fets?|igbts?|transistors?)"
    r"|(?:(?:schottky|flyback|tvs|zener|rectifier|power|protection)\s+)?(?:diodes?|rectifiers?)"
    r"|(?:(?:charger|charging|regulator|buck|boost|driver|controller|protection|bms|pmic|switching|pwm)\s+)?(?:ics?|chips?)"
    r"|(?:(?:li-?ion|li-?po|lifepo4|lead[-\s]?acid|nimh|rechargeable|backup|internal)\s+)?(?:batter(?:y|ies)(?!\s+chargers?\b)|cells?)"
    r"|(?:(?:power|inline|panel|chassis|pcb)\s+)?(?:sockets?|receptacles?|headers?|busbars?|traces?|contacts?|pins?)"
    r"|breakers?|circuit\s+breakers?"
)
_NON_OUTPUT_AMP_SUFFIX_RE = re.compile(
    rf"{_AMP_RANGE_SPEC}(?:"
    rf"(?:\s*[-/]\s*|\s+)(?:"
    rf"{_SHORT_TERM_QUAL}"
    rf"|protection(?!\s+(?:circuit|{_PSU_NOUN_AHEAD}))"
    rf"|(?:max\.?\s+)?(?:(?:ac|dc)\s+)?input(?:\s+current)?(?!{_TRAILING_AMP_AHEAD})"
    rf"|(?:(?:[tf]-?)?fuse(?:\s+holder)?|breaker)s?(?!{_TRAILING_AMP_AHEAD})"
    rf"|rated\b(?:\s*[-/]\s*|\s+)(?:{_BARREL_DIM_PREFIX})?(?:{_CONNECTOR_NOUN}|{_PART_COMPONENT_NOUN})(?!{_TRAILING_AMP_AHEAD})"
    rf"|(?:(?:\d+\s*-?\s*)?awg\s+)(?:wire|cable|cord|lead)s?"
    rf"|{_CONNECTOR_NOUN}\s+rating\b(?!{_TRAILING_AMP_AHEAD})"
    rf"|{_PART_COMPONENT_NOUN}(?!{_TRAILING_AMP_AHEAD}|\s+{_PSU_NOUN_AHEAD})"
    rf"|(?P<conn>(?:rated\s+)?(?:{_BARREL_DIM_PREFIX})?{_CONNECTOR_NOUN})"
    rf"(?!\s+(?:rated(?:\s+(?:at|for))?|rating)\b|{_TRAILING_AMP_AHEAD}|\s+{_PSU_NOUN_AHEAD})"
    rf")\b"
    rf"|\s+for\s+{_DEC_NUM}\s*(?:ms|msec|s|sec(?:ond)?s?|min(?:ute)?s?)\b"
    rf"|\s*(?:@|\bat\b)\s*{_DEC_NUM}\s*%(?:\s*duty(?:\s+cycle)?)?"
    rf"|\s+{_DEC_NUM}\s*%\s*duty(?:\s+cycle)?\b"
    rf"|\s*[-/]\s*(?:[tf]-?)?fused\b"
    rf"|\s+(?:[tf]-?)?fused\b(?!\s+(?:at|for|to)\b|\s+{_PSU_NOUN_AHEAD})"
    rf"|\s*[\(\[]\s*(?:"
    rf"{_SHORT_TERM_QUAL}|protection"
    rf"|(?:max\.?\s+)?(?:(?:ac|dc)\s+)?input(?:\s+current)?"
    rf"|(?:[tf]-?)?fused?s?|breaker"
    rf"|(?:for\s+)?{_DEC_NUM}\s*(?:ms|msec|s|sec(?:ond)?s?|min(?:ute)?s?|%\s*duty(?:\s+cycle)?)"
    rf"|(?:rated\s+)?(?:{_BARREL_DIM_PREFIX})?(?:{_CONNECTOR_NOUN}|{_PART_COMPONENT_NOUN})(?:\s+(?:rated|rating))?"
    rf")\s*[\)\]]"
    rf")",
    re.IGNORECASE,
)
_NON_OUTPUT_AMP_PREFIX_CORE = (
    rf"\b(?:"
    rf"rev(?:ision)?\.?|model|ver(?:sion)?\.?|type|class|series|grade|part"
    rf")\s*[:=#-]?\s*{_AMP_SPEC}(?!\s*[-–/~]\s*\d)"
    rf"|\b(?:"
    rf"{_SHORT_TERM_QUAL}|protection\s+trip"
    rf"|(?:ac\s+)?input(?:\s+(?:current|rating))?"
    rf")\s*[:=#-]?\s*(?:(?:at|for|to)\s+)?(?:(?:max\.?|up\s+to)\s+)?{_AMP_RANGE_SPEC}"
    rf"|\b(?:(?:[tf]-?)?fuse(?:\s+(?:holder|rating))?|fused(?:\s+(?:at|for|to))?|breaker(?:\s+(?:holder|rating))?)"
    rf"\s*[:=#-]?\s*(?:(?:max\.?|up\s+to)\s+)?(?:[tf]\s*-?\s*)?{_AMP_RANGE_SPEC}"
    rf"|(?<![A-Za-z0-9])[tf]\d+(?:[.,·]\d+)?a(?![a-z])"
    rf"|\b\d+\s*-?\s*awg(?:\s+(?:wire|cable|cord|lead)s?)?"
    rf"(?:\s*[,;:=#-]\s*|\s+)(?:(?:max\.?|up\s+to)\s+)?{_AMP_RANGE_SPEC}(?:\s+rated\b)?"
    rf"|\b(?:{_CONNECTOR_NOUN}|{_PART_COMPONENT_NOUN})"
    rf"(?:\s*,\s*|\s+(?:rated(?:\s+(?:at|for))?|rating)\s*[:=#-]?\s*|\s*[:=#-]\s*|\s+)"
    rf"(?:(?:max\.?|up\s+to)\s+)?{_AMP_RANGE_SPEC}(?:\s+rated\b)?(?!\s+{_PSU_NOUN_AHEAD})"
)
_SHARED_CURRENT_QUAL = r"(?:shared|combined|total|aggregate)"
_NON_OUTPUT_AMP_PREFIX_PER_PORT_RE = re.compile(
    rf"(?:{_NON_OUTPUT_AMP_PREFIX_CORE}|\b{_SHARED_CURRENT_QUAL}\s*[:=#-]?\s*(?:(?:up\s+to|max\.?)\s+)?{_AMP_RANGE_SPEC})",
    re.IGNORECASE,
)
_NON_OUTPUT_AMP_PREFIX_RE = re.compile(_NON_OUTPUT_AMP_PREFIX_CORE, re.IGNORECASE)
_NEGATED_AMP_RE = re.compile(
    rf"\b(?:(?:do\s+)?not|never|no|non|without|w/o)\s+(?:(?:a|an|the|any)\s+)?{_AMP_RANGE_SPEC}",
    re.IGNORECASE,
)
_USB_PORT_TOKEN = (
    r"\b(?:usb(?:[-\s]?(?:type[-\s]?)?[abc]|c|[234](?:\.\d+)?)?|type[-\s]?[abc])\b"
)
_MULTIPORT_COUNT_WORDS = (
    r"(?:dual|double|twin|triple|quad|two|three|four|five|six|seven|eight|nine|ten|twelve)"
)
_SHARED_MULTIPORT_RE = re.compile(
    rf"(?:"
    rf"\bmulti[-\s]?(?:ports?|outputs?|channels?|rails?|ways?|usb)\b"
    rf"|\b(?:{_MULTIPORT_COUNT_WORDS}|[2-9]|[1-9]\d+)\s*-?\s*(?:ports?|outputs?|channels?|rails?|ways?)\b"
    rf"|\b(?:{_MULTIPORT_COUNT_WORDS}|(?:[2-9]|[1-9]\d+)\s*x?)\s*-?\s*"
    rf"(?:usb(?:[-\s]?(?:type[-\s]?)?[abc]|c|[234](?:\.\d+)?)?|type[-\s]?[abc])\b"
    rf"|(?:(?:\d+\s*x\s*)?{_USB_PORT_TOKEN})\s*(?:[+&/,]|\band\b)\s*(?:\d+\s*x\s*)?{_USB_PORT_TOKEN}"
    rf"|\b(?:usb(?:[-\s]?(?:[234](?:\.\d+)?|type[-\s]?[abc]|c))?\s+hub|charging\s+station|power\s+hub)\b"
    rf"|\b(?:shared|combined|aggregate)(?!\s+with\b)(?:\s+(?:output|current|power|load|rail|bus|ports?|channels?|max\.?|rating))?\b"
    rf")",
    re.IGNORECASE,
)
_PER_PORT_UNIT = r"(?:ports?|outputs?|channels?|rails?|ways?)"
_PER_PORT_BEFORE_RE = re.compile(
    rf"(?:(?:up\s+to|max\.?)\s+)?(?P<amp>{_AMP_RANGE_SPEC})"
    rf"(?:\s+(?:max\.?|continuous|output|rated))?\s+(?:per|each|on\s+each)\s+{_PER_PORT_UNIT}\b",
    re.IGNORECASE,
)
_PER_PORT_AFTER_RE = re.compile(
    rf"\b(?:per|each)\s+{_PER_PORT_UNIT}\s*[:=@-]?\s*(?:(?:up\s+to|max\.?)\s+)?(?P<amp>{_AMP_RANGE_SPEC})",
    re.IGNORECASE,
)
_PER_PORT_TRAILING_NON_OUTPUT_RE = re.compile(
    rf"^(?:"
    rf"(?:\s*[,;:/-]\s*|\s+)(?:{_SHORT_TERM_QUAL}|{_SHARED_CURRENT_QUAL}|only|protection|"
    rf"(?:max\.?\s+)?(?:(?:ac|dc)\s+)?input(?:\s+current)?|(?:[tf]-?)?fused?s?|breaker)\b"
    rf"|\s+for\s+{_DEC_NUM}\s*(?:ms|msec|s|sec(?:ond)?s?|min(?:ute)?s?)\b"
    rf"|\s*(?:@|\bat\b)\s*{_DEC_NUM}\s*%(?:\s*duty(?:\s+cycle)?)?"
    rf"|\s+{_DEC_NUM}\s*%\s*duty(?:\s+cycle)?\b"
    rf"|\s*[\(\[]\s*(?:{_SHORT_TERM_QUAL}|{_SHARED_CURRENT_QUAL}|only|protection|"
    rf"(?:max\.?\s+)?(?:(?:ac|dc)\s+)?input(?:\s+current)?|(?:[tf]-?)?fused?s?|breaker|"
    rf"(?:for\s+)?{_DEC_NUM}\s*(?:ms|msec|s|sec(?:ond)?s?|min(?:ute)?s?|%\s*duty(?:\s+cycle)?))\s*[\)\]]"
    rf")",
    re.IGNORECASE,
)
# Unified front-end electrical normalizer (URLs, SKUs, items, manifests):
# 1. Normalizes Unicode dashes/minus to ASCII '-'.
# 2. Protects protocol/interface version & count tokens (usb-3-1, usb-3-2, usb-2-0, gen-2-2,
#    pd-3-1, qc-3-0, 2-in-1) before decimal folding so usb-3-1-5v / 2-in-1-5v parse cleanly as 5 V.
# 3. Folds tight 1-2 digit hyphen/underscore electrical decimals (19-5V -> 19.5V, 12_5V -> 12.5V,
#    DC12-5V -> DC12.5V, 5-0V -> 5.0V, 6-8-4V -> 6-8.4V, 12-7-4V -> 12-7.4V, DC0-5A -> DC0.5A,
#    1_5A -> 1.5A) while leaving 4-5 digit SKU/barrel/year prefixes (5521-5V, 25514-5V, 2025-5V) untouched.
_UNICODE_DASH_TRANS = str.maketrans(
    {
        "\u2212": "-",  # MINUS SIGN
        "\u2010": "-",  # HYPHEN
        "\u2011": "-",  # NON-BREAKING HYPHEN
        "\u2012": "-",  # FIGURE DASH
        "\u2013": "-",  # EN DASH
        "\u2014": "-",  # EM DASH
        "\u2015": "-",  # HORIZONTAL BAR
    }
)
_MICRO_AMP_RE = re.compile(
    r"(?<=\d)\s*[\u00b5\u03bc]\s*A(?:MP(?:S|ERES?)?)?(?![A-Za-z])",
    re.IGNORECASE,
)
_BENIGN_NON_ASCII_ADJACENT: frozenset[str] = frozenset(
    "×·°±Ω≈≥≤÷€£¥′″→←↔⇒⟶⇄‘’“”™®©"
)
_PROTOCOL_VER_OR_COUNT_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:"
    r"(?P<proto>usb|gen|pd|qc)[-_\s]?(?P<maj>[1234])[-._](?P<min>[012])"
    r"|(?P<cnt1>\d{1,2})[-_\s]?in[-_\s]?(?P<cnt2>\d{1,2})"
    r")(?![A-Za-z0-9])(?:[-_]+(?=\d))?",
    re.IGNORECASE,
)
_HYPHEN_DEC_VOLT_RE = re.compile(
    r"(?<![A-Za-z0-9.,·])(?P<pfx>[A-Za-z]+)?"
    r"(?P<a>[1-9]\d|[1-9]|(?<!\d[-_])0)(?P<sep>[-_])(?P<b>\d)[-_]?"
    r"(?P<unit>V(?:DC|AC(?!\s*[-/]\s*DC\b)|OUT|OLTS?)?)"
    rf"{_V_END_GUARD}",
    re.IGNORECASE,
)
_W_LEAD_GUARD = (
    r"(?:(?<![A-Za-z0-9.,·])"
    r"|(?<=\d[x×VA])"
    r"|(?<=\dmA)"
    r"|(?<![A-Z]DC)(?<=DC)"
    r"|(?<![A-Z]AC)(?<=AC)"
    r"|(?<![A-Z]PD)(?<=PD)"
    r"|(?<![A-Z]QC)(?<=QC)"
    r"|(?<![A-Z]PSU)(?<=PSU)"
    r"|(?<![A-Z]OUT)(?<=OUT)"
    r"|(?<![A-Z]MAX)(?<=MAX))"
)
_W_END_GUARD = (
    r"(?:(?![A-Z0-9])"
    r"|(?=\d+(?:[.,·]\d+)?\s*(?:V|m?A)(?:(?![A-Z])|(?=PSU|DC|AC|PD|QC)))"
    r"|(?=(?:DC|AC|PSU|PD|QC|MAX|OUT)(?![A-Z]))"
    r"|(?=552[15](?!\d)))"
)
_HYPHEN_DEC_AMP_RE = re.compile(
    r"(?<![A-Za-z0-9.,·])(?P<pfx>[A-Za-z]+)?"
    r"(?P<a>[1-9]\d?|(?<!\d[-_])0)(?P<sep>[-_])(?P<b>\d)[-_]?"
    r"(?P<unit>(?:mA|A)(?:MP(?:S|ERES?)?)?)(?![A-Z])",
    re.IGNORECASE,
)
_HYPHEN_DEC_WATT_RE = re.compile(
    rf"(?<![A-Za-z0-9.,·])"
    rf"(?P<a>[1-9]\d{{0,3}}|(?<!\d[-_])0)(?P<sep>[-_])(?P<b>\d{{1,3}})[-_]?"
    rf"(?P<unit>(?:mW|kW|W)(?:ATTS?)?){_W_END_GUARD}",
    re.IGNORECASE,
)
_UNDERSCORE_RANGE_ELEC_RE = re.compile(
    r"(?<![A-Za-z0-9.,·])(?P<pfx>[A-Za-z]+)?"
    r"(?P<lo>(?:[1-9]\d{0,2}|(?<!\d[-_])0)(?:[.,·]\d+)?)_"
    r"(?P<hi>(?:[1-9]\d{0,2}|0)(?:[.,·]\d+)?)[-_]?"
    rf"(?P<unit>V(?:DC|AC(?!\s*[-/]\s*DC\b)|OUT|OLTS?)?{_V_END_GUARD}|(?:mA|A)(?:MP(?:S|ERES?)?)?(?![A-Z]))",
    re.IGNORECASE,
)
_GLUED_RANGE_ELEC_RE = re.compile(
    r"(?<![A-Za-z0-9.,·])(?P<pfx>[A-Za-z]+)"
    r"(?P<lo>(?:[1-9]\d?|0)(?:[.,·]\d+)?)(?P<sep>\s*[-–~/_]\s*)"
    r"(?P<hi>(?:\d{1,3}(?:[.,·]\d+)?|\.\d+))[-_]?"
    rf"(?P<unit>V(?:DC|AC(?!\s*[-/]\s*DC\b)|OUT|OLTS?)?{_V_END_GUARD}|(?:mA|A)(?:MP(?:S|ERES?)?)?(?![A-Z]))",
    re.IGNORECASE,
)
# Universal shared-unit electrical list separator: any non-alphanumeric separator run
# (including `;` and `:`, excluding bracket/currency/count markers `()[]{}.$%#@×`, keeping `..`/`...` ranges)
# or explicit list connective (`to|or|and|and/or|or/and|plus|thru|through|und|vs|o|ou`) before a unit-bearing token.
_ELEC_LIST_TAIL_RE = re.compile(
    rf"(?P<num>{_DEC_NUM})"
    r"(?P<sep>"
    r"(?:\s*,\s*(?:or|and|and/or|or/and)\s+"
    r"|-?\s+(?:to|or|and|and/or|or/and|plus|thru|through|und|vs\.?|o|ou)\s+"
    r"|\s*(?:[^\w\s\(\)\[\]\{\}\.\$%#@×]+|\.{2,})\s*)"
    r")$",
    re.IGNORECASE,
)
_ELEC_LIST_COUNT_PREFIX_RE = re.compile(
    r"\b(?:qty|quantity|pack\s+of|set\s+of|lot\s+of|box\s+of)\s*[:=#-]?\s*$",
    re.IGNORECASE,
)
_ELEC_LIST_ID_PREFIX_RE = re.compile(
    r"(?:\b(?:model|rev(?:ision)?\.?|ver(?:sion)?\.?|type|class|series|grade|part|item|"
    r"no\.?|num(?:ber)?|id)\s*[:=#-]?\s*|\$\s*)$",
    re.IGNORECASE,
)
_ELEC_LIST_HEADER_SEP_RE = re.compile(r"^(?:\s+[-–—]\s+|\s*[:;]\s*|\s*,\s*)$")
_STANDARD_RAIL_VOLTS: tuple[float, ...] = (3.3, 5.0, 6.0, 7.4, 9.0, 12.0, 15.0, 20.0, 24.0, 48.0)
_TWELVE_V_RE = re.compile(
    rf"(?<!\d[.,·])(?:(?<![\d.])|(?<=[A-Za-z]0))12(?:[.,·]0+)?\s*-?\s*V(?:DC|AC|OUT|OLTS?)?{_V_END_GUARD}",
    re.IGNORECASE,
)
_VOLT_RE = re.compile(
    rf"{_V_LEAD_GUARD}({_DEC_NUM})\s*-?\s*V(?:DC|AC|OUT|OLTS?)?{_V_END_GUARD}"
    rf"|(?<!\d[.,·])(?:(?<![\d.])|(?<=[A-Za-z]0))((?:12|24)(?:[.,·]0+)?)\s*-?\s*V(?:DC|AC|OUT|OLTS?)?{_V_END_GUARD}",
    re.IGNORECASE,
)
# Structural AC-output detector: neutralize ONLY unambiguous AC-input / AC-to-DC constructs
# unconditionally; neutralize form-factor AC phrases (AC plug/wall charger/power supply/adapter/
# outlet/cord) ONLY when explicit DC output is declared and never for plug-in/transformer wording;
# then flag ANY remaining standalone AC / alternating-current / glued 5VAC5A / 5V 5A AC / '~' token.
_AC_OPT_POWER = rf"(?:\s*[-/,_x×]?\s*(?:{_AMP_SPEC}|{_WATT_SPEC}|\(\s*(?:{_AMP_SPEC}|{_WATT_SPEC})\s*\))){{0,2}}"
_AC_REQ_POWER = rf"(?:\s*[-/,_x×]?\s*(?:{_AMP_SPEC}|{_WATT_SPEC}|\(\s*(?:{_AMP_SPEC}|{_WATT_SPEC})\s*\))){{1,2}}"
_AC_BENIGN_ALWAYS_RE = re.compile(
    r"(?:"
    r"(?<![A-Za-z0-9])AC(?:\s*[-/_]\s*|\s*[-_ ]?to[-_ ]?\s*)DC(?![A-Za-z0-9])"
    r"|(?<![A-Za-z0-9])(?:AC|alternating[\s_-]+current)[\s_-]+(?:in(?:put)?|mains|inlet)(?![A-Za-z0-9])"
    r"|(?<![A-Za-z0-9])(?:input|mains)[\s_-]*[:=]?[\s_-]*(?:AC|alternating[\s_-]+current)(?![A-Za-z0-9])"
    r")",
    re.IGNORECASE,
)
_AC_BENIGN_WITH_DC_RE = re.compile(
    r"(?<![A-Za-z0-9])AC[\s_-]+"
    r"(?:wall[\s_-]+)?(?:power[\s_-]+)?(?:adapter|charger|supply|plug|outlet|cord)"
    r"(?![A-Za-z0-9])(?![\s_-]+in\b)(?![\s_-]+transformer\b)",
    re.IGNORECASE,
)
_DC_CONN_NOUN_GUARD = (
    r"(?!\s*[-_]?\s*(?:jacks?|plugs?|barrels?|connectors?|tips?|sockets?|ports?|coax\w*|cables?|cords?|leads?)\b)"
)
_DC_NOT_DUAL_AC_GUARD = (
    r"(?!\s*(?:/|&|-|_|->|=>|→)\s*AC\b|\s*[-_ ]?to[-_ ]?\s*AC\b|\s+(?:and|or)\s+AC\b)"
)
_EXPLICIT_DC_OUTPUT_RE = re.compile(
    rf"(?:"
    rf"{_V_LEAD_GUARD}{_DEC_NUM}\s*-?\s*V(?:OLTS?)?"
    rf"(?:\s*DC\b{_DC_NOT_DUAL_AC_GUARD}{_DC_CONN_NOUN_GUARD}|{_AC_OPT_POWER}\s+DC\b{_DC_NOT_DUAL_AC_GUARD}{_DC_CONN_NOUN_GUARD})"
    rf"|\bDC\s*{_DEC_NUM}\s*-?\s*V(?:OLTS?)?{_V_END_GUARD}{_DC_CONN_NOUN_GUARD}"
    rf"|\b(?:DC\s+(?:output|out|power\s+supply|supply|psu|adapter|brick|charger)|output\s*[:=]?\s*DC\b{_DC_NOT_DUAL_AC_GUARD}{_DC_CONN_NOUN_GUARD})\b"
    rf")",
    re.IGNORECASE,
)
_AC_DUAL_DC_AC_RE = re.compile(
    r"(?<![A-Za-z0-9])DC(?:\s*(?:/|&|-|_|->|=>|→)\s*|\s*[-_ ]?to[-_ ]?\s*|\s+(?:and|or)\s+)AC(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_DC_CLAUSE_SPLIT_RE = re.compile(r"[,;()\[\]?!]|(?<!\d)\.|\.(?!\d)")
_DC_NEG_SUBCLAUSE_SPLIT_RE = re.compile(
    r"[,;()\[\]?!]|(?<!\d)\.|\.(?!\d)|\s+[-–—/]\s+|\||\s+\band\b\s+",
    re.IGNORECASE,
)
_DC_ACCESSORY_AFTER_RE = re.compile(
    r"^(?:\s*[-_]\s*dc\b"
    r"|\s*[-_]?\s*(?:power\s+)?(?:jacks?|plugs?|barrels?|connectors?|tips?|sockets?|ports?|"
    r"coax\w*|cables?|cords?|leads?|extensions?|splitters?|pigtails?|converters?|regulators?|"
    r"bucks?|boosts?|fans?|motors?|loads?|leds?|strips?|pumps?|switches?|fuses?|meters?)\b)",
    re.IGNORECASE,
)
_DIRECT_VOLT_BEFORE_DC_RE = re.compile(
    rf"{_V_SPEC}(?:{_AC_OPT_POWER})?[\s-]*$",
    re.IGNORECASE,
)
_DC_NEG_BEFORE_RE = re.compile(
    r"(?:"
    r"\bnon[-\s]+dc\b"
    r"|\b(?:not|no|never|without|w/o|cannot|can'?t|couldn'?t|doesn'?t|does\s+not|"
    r"don'?t|do\s+not|won'?t|will\s+not|isn'?t|is\s+not|aren'?t|are\s+not|"
    r"lacks?|lacking|missing|excludes?|excluding|neither|zero|unable\s+to|fails?\s+to)\b"
    r"(?![-\s]+(?:ac\b|pd\b|trigger\b|decoy\b))[^,;()\[\]/]*?\bdc\b"
    r")",
    re.IGNORECASE,
)
_DC_NEG_POSTFIX_PATTERN = (
    r"\bDC(?:\s+(?:output|out|rail|power(?:\s+supply)?|supply|psu|voltage))?"
    r"\s*(?:(?:is|are)\s+)?(?:[:=]\s*)?"
    r"(?:not\s+(?:supported|available|present|provided|supplied|enabled|applicable|output|active|working|dc|included|offered)\b"
    r"|none\b|no\b(?!\s+(?:pd|usb|trigger|decoy|cable|cord|jack|plug|barrel|extension|splitter|converter|fan|adapter|load)\b)"
    r"|n/?a\b|unsupported\b|disabled\b|absent\b|missing\b|omitted\b|unavailable\b|false\b|off\b|0\b)"
)
_DC_NEG_POSTFIX_RE = re.compile(_DC_NEG_POSTFIX_PATTERN, re.IGNORECASE)
_NEGATED_DC_OUTPUT_RE = re.compile(
    rf"(?:"
    rf"\b(?:(?:is|are)\s+)?(?:not|no|non|without|w/o|never|zero|lacks?|missing|excludes?|excluding|neither)"
    rf"[-\s]+(?:(?:a|an|any|the)\s+)?(?:(?:fixed|regulated|stabilized|filtered|rectified)\s+)?"
    rf"(?:{_DEC_NUM}\s*-?\s*V(?:OLTS?)?(?:{_AC_OPT_POWER})?\s+)?DC\b[^,;()\[\]]*"
    rf"|{_DC_NEG_POSTFIX_PATTERN}"
    rf")",
    re.IGNORECASE,
)
_AC_GLUED_VOLT_RE = re.compile(
    rf"(?:"
    rf"{_V_LEAD_GUARD}{_DEC_NUM}\s*-?\s*V(?:OLTS?)?(?:\s*AC(?!\s*[-/]\s*DC\b){_V_END_GUARD}|{_AC_OPT_POWER}\s*~(?!\s*{_DEC_NUM}\s*-?\s*V))"
    rf"|(?<!\bDC\s){_V_LEAD_GUARD}{_DEC_NUM}\s*-?\s*V(?:OLTS?)?{_AC_REQ_POWER}\s+AC(?!\s*[-/]\s*DC\b){_V_END_GUARD}"
    rf"|(?<![A-Za-z0-9~≈])(?<![0-9Vv]\s)~\s*{_DEC_NUM}\s*-?\s*V(?:OLTS?)?{_V_END_GUARD}"
    rf")",
    re.IGNORECASE,
)
_AC_STANDALONE_TOKEN_RE = re.compile(
    rf"(?:"
    rf"(?<![A-Za-z0-9])(?:AC|alternating[\s_-]+current)(?![A-Za-z0-9])"
    rf"|(?<![A-Za-z0-9])AC[\s_-]*{_DEC_NUM}\s*-?\s*V(?:OLTS?)?(?!\s*DC\b){_V_END_GUARD}"
    rf")",
    re.IGNORECASE,
)
_AMP_RE = re.compile(
    rf"({_DEC_NUM})\s*-?\s*(mA|A)(?:MP(?:S|ERES?)?)?(?![A-Z])",
    re.IGNORECASE,
)
_WATT_RE = re.compile(
    rf"{_W_LEAD_GUARD}({_DEC_NUM})\s*-?\s*(mW|kW|W)(?:ATTS?)?{_W_END_GUARD}",
    re.IGNORECASE,
)
_NEGATED_WATT_RE = re.compile(
    rf"\b(?:not|no|never|without|w/o)\s+(?:(?:a|an|the|any)\s+)?{_DEC_NUM}\s*-?\s*(?:mW|kW|W)(?:ATTS?)?{_W_END_GUARD}",
    re.IGNORECASE,
)
_STANDBY_WORD = r"(?:no[-\s]*load|standby|idle|quiescent|off[-\s]*mode)"
_STANDBY_NOUN = r"(?:power|consumption|draw|usage|loss|dissipation)"
_STANDBY_WATT_RE = re.compile(
    rf"(?:"
    rf"\b{_STANDBY_WORD}(?:\s+{_STANDBY_NOUN}){{0,2}}"
    rf"(?:\s*[:=])?\s*(?:(?:<=?|<|≤|under|below|max\.?)\s*)?"
    rf"{_DEC_NUM}\s*-?\s*(?:mW|kW|W)(?:ATTS?)?{_W_END_GUARD}"
    rf"|{_W_LEAD_GUARD}{_DEC_NUM}\s*-?\s*(?:mW|kW|W)(?:ATTS?)?\s+{_STANDBY_WORD}(?:\s+{_STANDBY_NOUN}){{0,2}}\b"
    rf")",
    re.IGNORECASE,
)
_C_CODE_RE = re.compile(r"(?:(?<![A-Z0-9])|STS?3215[-_ ]?)(C\d{3})(?![A-Z0-9])")
_SERVO_CONTENT_RE = re.compile(
    r"\b(?:STS?3215|SCS0009|101090141|101090142)\b",
    re.IGNORECASE,
)
_PSU_CONTENT_RE = re.compile(
    r"\b(?:PSU|POWER\s+SUPPL(?:Y|IES)|SWITCHING\s+(?:POWER\s+)?SUPPL(?:Y|IES)|POWER\s+BRICK|"
    r"(?:AC\s*/?\s*DC|DC)\s+BRICK|POWER\s+ADAPTER|WALL\s+ADAPTER|WALL\s+WART|DC\s+ADAPTER|"
    r"AC\s*/?\s*DC\s+ADAPTER|PHONE\s+CHARGER|BATTERY\s+CHARGER|CHARGER|BARREL\s+SUPPLY|"
    r"POWER[\s-]*BANK|WALL\s+PLUG|(?:AC|DC|USB(?:-?C)?|GAN|PD)\s+PLUG|GAN(?:\d+\w*)?|"
    r"PD\s+TRIGGER|TRIGGER\s+(?:CABLE|MODULE|BOARD|ADAPTER|PIGTAIL)|DECOY|"
    r"(?:PD|POWER\s+DELIVERY)\s+MODULE|"
    r"DC[-\s]*DC|BUCK|BOOST|STEP[-\s]*DOWN|STEP[-\s]*UP|"
    r"(?:VOLTAGE|POWER|BUCK|BOOST|DC)\s+(?:CONVERTER|REGULATOR)|"
    r"SMPS|LRS-\d+|SUPPLY)\b",
    re.IGNORECASE,
)
_DRIVER_BOARD_PART_RE = re.compile(r"\bWS[-\s]?25514\b", re.IGNORECASE)
_DRIVER_BOARD_NAME_PHRASE_RE = re.compile(
    r"\b(?:serial\s+)?(?:bus\s+servo|servo\s+bus|bus|uart)\s+adapter(?:\s*\([a-z]\))?\b",
    re.IGNORECASE,
)
_DRIVER_REV_USB_STRIP_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:usb[\s_-]*(?:type[\s_-]*)?[abc]|type[\s_-]*c)(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_DRIVER_BOARD_REV_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:(?:bus[\s_-]+servo|servo[\s_-]+bus)[\s_-]+adapter|(?:servo[\s_-]+)?driver[\s_-]+board)"
    r"(?:"
    r"(?:[\s_,:/-]+(?:rev(?:ision)?\.?|ver(?:sion)?\.?|type|model|edition|v\.?))?[\s_,:/-]*\(\s*"
    r"(?:(?:rev(?:ision)?\.?|ver(?:sion)?\.?|type|model|edition|v\.?)[\s_:#/-]+)?([a-z])\s*\)"
    r"|[\s_,:/-]+(?:rev(?:ision)?\.?|ver(?:sion)?\.?|type|model|edition)[\s_:#/-]*([a-z])(?![A-Za-z0-9])"
    r"|[\s_,:/-]+(?!v[\s_-]*\()([a-z])(?![A-Za-z0-9])"
    r")"
    r"|(?<![A-Za-z0-9])(?:WS[-_\s]?)?25514(?:"
    r"[-_\s,:/]*\(\s*(?:(?:rev(?:ision)?\.?|ver(?:sion)?\.?|type|model|edition|v\.?)[\s_:#/-]+)?([a-z])\s*\)"
    r"|[-_\s,:/]+(?:rev(?:ision)?\.?|ver(?:sion)?\.?|type|model|edition)[\s_:#/-]*([a-z])(?![A-Za-z0-9])"
    r"|[-_:/]+(?!v[\s_-]*\()([a-z])(?![A-Za-z0-9])"
    r"|([a-z])(?![A-Za-z0-9])"
    r")"
    r"|(?<![A-Za-z0-9])(?:rev(?:ision)?\.?|ver(?:sion)?\.?|model|type|edition)[\s_:#/-]+([a-z])(?![A-Za-z0-9])"
    r"|(?<![A-Za-z0-9])([a-z])[\s_-]+(?:rev(?:ision)?|ver(?:sion)?|model|edition)(?![A-Za-z0-9])"
    r"|\(\s*([a-z])\s*\)",
    re.IGNORECASE,
)
_INCOMPATIBLE_DRIVER_BOARD_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:"
    r"pca9685[a-z0-9]*"
    r"|(?:\d+ch)?pwm(?:\d+)?"
    r"|esp32(?:[scph]\d[a-z0-9]*)?"
    r"|stm32(?:[a-z]\d[a-z0-9]*)?"
    r"|arduino|pico|rp2(?:040|350)|raspberry[\s_-]+pi"
    r")(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_DRIVER_PSU_KIT_RE = re.compile(
    rf"\b(?:PSU|KIT|BUNDLE|COMBO|CHARGER|BRICK|WALL\s+ADAPTER|WALL\s+WART|POWER\s+ADAPTER|"
    rf"DC\s+ADAPTER|AC\s*/?\s*DC|SMPS|LRS-\d+|POWER[\s-]*BANK|BARREL\s+SUPPLY|"
    rf"PD\s+TRIGGER|DECOY|BUCK|BOOST)\b"
    rf"|{_V_LEAD_GUARD}{_DEC_NUM}\s*-?\s*V(?:DC)?\s+ADAPTER\b"
    rf"|\bADAPTER\s+INCLUDED\b"
    rf"|(?:\+|&|\b(?:WITH|INCL(?:UDING|UDES?)?|PLUS|BUNDLE(?:D)?)\b|\bW/(?=\s|\w))[^,;()]{{0,40}}"
    rf"\b(?:POWER\s+SUPPL(?:Y|IES)|SUPPL(?:Y|IES)|PSU|POWER\s+ADAPTER|WALL\s+ADAPTER|ADAPTER|CHARGER|BRICK)\b",
    re.IGNORECASE,
)
_DRIVER_REMAINDER_PSU_RE = re.compile(
    r"\b(?:POWER\s+SUPPL(?:Y|IES)|SUPPL(?:Y|IES)|PSU|ADAPTERS?|CHARGERS?|BRICKS?|"
    r"WALL\s+WARTS?|SMPS|LRS-\d+|POWER[\s-]*BANKS?|PD\s+TRIGGERS?|DECOYS?|BUCKS?|BOOSTS?|"
    r"KITS?|BUNDLES?|COMBOS?|AC\s*/?\s*DC)\b",
    re.IGNORECASE,
)
_PSU_EXTRA_ADAPTER_RE = re.compile(
    rf"{_V_LEAD_GUARD}{_DEC_NUM}\s*-?\s*V(?:DC)?\s+ADAPTER\b"
    rf"|\bADAPTER\s+INCLUDED\b"
    rf"|(?:\+|&|\b(?:WITH|INCL(?:UDING|UDES?)?|PLUS)\b|\bW/(?=\s|\w))\s*"
    rf"(?:{_V_LEAD_GUARD}{_DEC_NUM}\s*-?\s*V(?:DC)?\s+)?(?:POWER\s+|WALL\s+|DC\s+)?ADAPTER\b",
    re.IGNORECASE,
)
_DRIVER_INTEGRATED_SUPPLY_PHRASE_RE = re.compile(
    r"\bintegrat(?:es?|ing|ed)\s+(?:servo\s+)?power\s+supply(?:\s+and\s+control\s+circuit)?\b",
    re.IGNORECASE,
)
_USB_ENDPOINT_TOKEN = (
    r"(?:usb(?:[-\s]?(?:type[-\s]?)?[abc]|[-\s]?micro|[-\s]?mini|\s*[234](?:\.\d+)?)?|"
    r"type[-\s]?[abc]|micro[-\s]?usb|mini[-\s]?usb|thunderbolt(?:\s*[345])?|tb[345])"
)
_USB_ENDPOINT_CONNECTOR_RE = re.compile(
    r"(?:\bto\b|\binto\b|↔|<->|->|=>|→|⟶|⇒|⇄|←)",
    re.IGNORECASE,
)
_USB_UP_TO_RATING_RE = re.compile(
    rf"^{_DEC_NUM}\s*-?\s*(?:v(?:olts?)?|w(?:atts?)?|a(?:mps?)?|gbps|mbps|m|cm|mm|ft|in)\b",
    re.IGNORECASE,
)
_USB_ENDPOINT_FULL_START_RE = re.compile(rf"^{_USB_ENDPOINT_TOKEN}\b", re.IGNORECASE)
_USB_ENDPOINT_LHS_USB_RE = re.compile(
    rf"{_USB_ENDPOINT_TOKEN}(?:\s+(?:male|female|connector|port))?\s*[-]*$",
    re.IGNORECASE,
)
_USB_TERMINAL_WORD_RE = re.compile(r"\b(?:connectors?|ports?|male|female)\b", re.IGNORECASE)
_USB_ENDPOINT_PREFIX_RE = re.compile(
    rf"(?:{_USB_ENDPOINT_TOKEN}|(?:to|↔|<->|->|=>|→|⟶|⇒|⇄|/)\s*[ac]|(?:to|↔|<->|->|=>|→|⟶|⇒|⇄|/)-?[ac])\s+$",
    re.IGNORECASE,
)
_USB_CONNECTOR_PREFIX_RE = re.compile(
    rf"(?:{_USB_ENDPOINT_TOKEN}|(?:to|↔|<->|->|=>|→|⟶|⇒|⇄|/)\s*[ac]|(?:to|↔|<->|->|=>|→|⟶|⇒|⇄|/)-?[ac])"
    r"(?:\s+(?:male|female))?\s+$"
    r"|\b(?:gold|nickel|tin)[-\s]+plated\s+$",
    re.IGNORECASE,
)
_USB_GEN_LANE_RE = re.compile(
    r"(?<![A-Za-z0-9])gen[\s_-]*\d[\s_-]*[x×][\s_-]*\d(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_USB_EXPLICIT_BARREL_PATTERN = (
    r"(?<![0-9.,·])(?<!\d-)5[.,·_-]5(?:\s*mm)?(?:[\s_-]*[x×*/][\s_-]*|[\s_-]+)2[.,·_-][15](?:\s*mm)?(?![0-9])"
    r"|(?<![0-9.,·])(?<!\d-)2[.,·_-][15](?:\s*mm)?(?:[\s_-]*[x×*/][\s_-]*|[\s_-]+)5[.,·_-]5(?:\s*mm)?(?![0-9])"
    r"|(?<![0-9])(?:dc[\s_-]*)?(?:55\d\d|4017|35135|2155|2555)(?![0-9])"
    r"|(?<![A-Za-z0-9])dc[\s_-]*(?:5[.,·_-]5|4[.,·_-][058]|3[.,·_-]5|2[.,·_-][15])(?:\s*mm)?(?![0-9])"
)
_USB_EXPLICIT_BARREL_RE = re.compile(rf"(?:{_USB_EXPLICIT_BARREL_PATTERN})", re.IGNORECASE)
_USB_BARREL_OR_DIM_RE = re.compile(
    rf"(?:{_USB_EXPLICIT_BARREL_PATTERN}"
    r"|(?<![0-9.,·])\d+(?:[.,·]\d+)?(?:\s*mm)?[\s_-]*[x×*][\s_-]*\d+(?:[.,·_-]\d+)?(?![0-9]|[.,·_-]\d)(?:\s*mm(?![A-Za-z0-9]))?(?!\s*(?:m|cm|ft|in|pack|pcs?|gbps|mbps|w|v|a)(?![A-Za-z0-9]))"
    r"|(?<![0-9.,·])\d+[.,·]\d+(?:\s*mm)?\s*/\s*\d+(?:[.,·]\d+)?(?:\s*mm(?![A-Za-z0-9]))?"
    r"|\b(?:dc|ac)\b"
    r")",
    re.IGNORECASE,
)
_USB_MM_LEN_RE = re.compile(rf"({_DEC_NUM})\s*-?\s*mm\b", re.IGNORECASE)
_USB_CM_LEN_RE = re.compile(rf"({_DEC_NUM})\s*-?\s*cm\b", re.IGNORECASE)
_USB_M_LEN_RE = re.compile(rf"({_DEC_NUM})\s*-?\s*m(?:eters?|etres?)?\b", re.IGNORECASE)
_USB_IN_LEN_RE = re.compile(
    rf"({_DEC_NUM})\s*-?\s*(?:in|inch(?:es)?)\b",
    re.IGNORECASE,
)
_USB_FT_LEN_RE = re.compile(rf"({_DEC_NUM})\s*-?\s*(?:ft|feet|foot)\b", re.IGNORECASE)
_USB_BOM_QTY_NOTE_RE = re.compile(
    r"\b\d+\s+per\s+(?:(?:controller|driver)\s+boards?|arms?)\b",
    re.IGNORECASE,
)
_USB_STRUCTURED_SPEC_RE = re.compile(
    rf"(?:"
    rf"\b(?:usb|type)[-\s]?[abc]\s*[234](?:\.[012])?(?:\s*gen\s*[12](?:\s*[x×]\s*[12])?)?\b"
    rf"|\busb\s*[234](?:\.[012])?(?:\s*gen\s*[12](?:\s*[x×]\s*[12])?)?\b"
    rf"|\bthunderbolt\s*[345]\b"
    rf"|\btb[345]\b"
    rf"|\bgen\s*[12](?:\s*[x×]\s*[12])?\b"
    rf"|\be[-\s]?marker(?:\s+chip)?\b"
    rf"|\bpower\s+delivery\b"
    rf"|\b(?:usb|type)[-\s]?[abc]\b"
    rf"|\b(?:micro|mini)[-\s]?usb\b"
    rf"|\b90\s*(?:°(?![A-Za-z0-9])|-?\s*deg(?:ree)?s?\b)"
    rf"|\b\d+\s*-?\s*(?:pack|pcs?|pk)\b"
    rf"|{_DEC_NUM}\s*-?\s*(?:v(?:olts?)?|w(?:atts?)?|a(?:mps?|mperes?)?|[mg]bps|m(?:eters?|etres?)?|cm|mm|ft|feet|foot|in|inch(?:es)?)\b"
    rf")",
    re.IGNORECASE,
)
_USB_SHORTHAND_PAIR_RE = re.compile(
    r"\b(?:usb|type)[-\s]?[ac](?:\s+(?:male|female|connectors?))?"
    r"(?:\s*(?:to|↔|<->|->|=>|→|⟶|⇒|⇄|/)\s*|-to-)[ac]\b",
    re.IGNORECASE,
)
_PASSIVE_USBC_ALLOWED_NON_ASCII: frozenset[str] = frozenset(
    {
        "\u00d7",  # MULTIPLICATION SIGN
        "\u00b7",  # MIDDLE DOT
        "\u00b0",  # DEGREE SIGN
        "\u2192",  # RIGHTWARDS ARROW
        "\u27f6",  # LONG RIGHTWARDS ARROW
        "\u21d2",  # RIGHTWARDS DOUBLE ARROW
        "\u2194",  # LEFT RIGHT ARROW
        "\u21c4",  # RIGHTWARDS ARROW OVER LEFTWARDS ARROW
        "\u2190",  # LEFTWARDS ARROW
        "\u2018",  # LEFT SINGLE QUOTATION MARK
        "\u2019",  # RIGHT SINGLE QUOTATION MARK
        "\u201c",  # LEFT DOUBLE QUOTATION MARK
        "\u201d",  # RIGHT DOUBLE QUOTATION MARK
        "\u2032",  # PRIME
        "\u2033",  # DOUBLE PRIME
    }
)
_PASSIVE_USBC_ALLOWED_WORDS: frozenset[str] = frozenset(
    {
        "usb",
        "usbc",
        "usba",
        "usbb",
        "usb2",
        "usb3",
        "usb4",
        "type",
        "micro",
        "mini",
        "thunderbolt",
        "male",
        "female",
        "connector",
        "connectors",
        "data",
        "sync",
        "transfer",
        "charging",
        "charge",
        "fast",
        "quick",
        "pd",
        "epr",
        "pps",
        "emarker",
        "marker",
        "passive",
        "certified",
        "compliant",
        "if",
        "superspeed",
        "high",
        "full",
        "speed",
        "rate",
        "rating",
        "rated",
        "max",
        "up",
        "supports",
        "support",
        "capable",
        "compatible",
        "cable",
        "cables",
        "cord",
        "cords",
        "braided",
        "nylon",
        "silicone",
        "tpe",
        "pvc",
        "shielded",
        "double",
        "flexible",
        "soft",
        "ultra",
        "short",
        "long",
        "heavy",
        "duty",
        "durable",
        "flat",
        "straight",
        "right",
        "angle",
        "angled",
        "deg",
        "degree",
        "degrees",
        "strain",
        "relief",
        "aluminum",
        "aluminium",
        "alloy",
        "shell",
        "gold",
        "plated",
        "black",
        "white",
        "gray",
        "grey",
        "silver",
        "red",
        "blue",
        "green",
        "orange",
        "pack",
        "pcs",
        "pc",
        "qty",
        "set",
        "pair",
        "spare",
        "extra",
        "replacement",
        "to",
        "and",
        "or",
        "with",
        "for",
        "of",
        "on",
        "in",
        "anker",
        "ugreen",
        "baseus",
        "belkin",
        "monoprice",
        "startech",
        "plugable",
        "satechi",
        "jsaux",
        "iniu",
        "spigen",
        "nomad",
        "amazon",
        "basics",
        "apple",
        "samsung",
        "google",
        "cablematters",
    }
)
_PASSIVE_USBC_SHORTHAND_MODIFIERS: frozenset[str] = frozenset(
    {
        "data",
        "cable",
        "cables",
        "cord",
        "cords",
        "pd",
        "epr",
        "pps",
        "braided",
        "nylon",
        "silicone",
        "tpe",
        "pvc",
        "shielded",
        "double",
        "flexible",
        "soft",
        "ultra",
        "short",
        "long",
        "heavy",
        "durable",
        "flat",
        "straight",
        "right",
        "angle",
        "angled",
        "fast",
        "quick",
        "charging",
        "charge",
        "sync",
        "transfer",
        "passive",
        "certified",
        "superspeed",
        "high",
        "full",
        "black",
        "white",
        "gray",
        "grey",
        "silver",
        "red",
        "blue",
        "green",
        "orange",
        "usb",
        "usb2",
        "usb3",
        "usb4",
    }
)
# Single shared USB-C PD trigger & passive-USB-C hazard vocabulary used across PSU rows,
# wiring rows, non-wiring rows, part_number, and URL validation (zero drift between guards).
_USB_PD_TRIGGER_HAZARD_PATTERN = (
    r"(?:"
    r"(?<![A-Za-z])(?:"
    r"zy12pd\w*|ch22[14]\w*|husb\d+\w*|ip27\d+\w*|stusb\d*\w*|fusb\d*\w*|"
    r"ap337\d+\w*|cypd\d+\w*|tps(?:659|257)\d+\w*|wt66\d+\w*|ldr60\d+\w*|sw23\d+\w*|sc20\d+\w*|"
    r"(?:pd|qc|pps)trig(?:ger)?\w*|(?:pd|qc|pps)decoy\w*"
    r")(?![A-Za-z0-9])"
    r"|(?<![A-Za-z0-9])(?:"
    r"trig|(?:pd|qc|pps)?triggers?|"
    r"(?:pd|qc|pps|fast[\s_-]*charge|power[\s_-]*delivery)[\s_-]*(?:sinks?|negotiators?|emulators?|modules?|boards?|adapters?)|"
    r"decoy\w*|spoof\w*|emulators?|negotiators?"
    r")(?![A-Za-z0-9])"
    r")"
)
_USB_PD_TRIGGER_HAZARD_RE = re.compile(_USB_PD_TRIGGER_HAZARD_PATTERN, re.IGNORECASE)
_PSU_USBC_OR_FASTCHARGE_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:"
    r"usb[\s_-]*(?:type[\s_-]*)?c|type[\s_-]*c|usbc|usb4|thunderbolt[\s_-]*[345]|tb[345]|"
    r"(?:usb[\s_-]*)?pd(?:[\s_-]*\d+(?:\.\d+)?)?|"
    r"power[\s_-]+delivery|"
    r"qc(?:[\s_-]*\d+(?:\.\d+)?)?|"
    r"quick[\s_-]+charge(?:[\s_-]*\d+(?:\.\d+)?)?|"
    r"pps(?:[\s_-]*\d+(?:\.\d+)?)?"
    r")(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_TRIGGER_CLAUSE_SPLIT_RE = re.compile(r"([()\[\];,?!]|(?<!\d)\.|\.(?!\d))")
# Strict fail-closed whole-clause allowlist for benign PD-trigger disclaimers ONLY:
# every other clause mentioning a trigger/decoy stays intact and fails closed with WRONG_PSU_VOLTAGE.
_TRIG_DISCLAIMER_NOUN = (
    r"(?:(?:usb[-\s]?c|type[-\s]?c|pd|qc|pps|fast[-\s]?charge|power[-\s]+delivery)[-\s]+){0,2}"
    r"(?:triggers?|decoys?|spoofers?|negotiators?|emulators?)"
)
_TRIG_DISCLAIMER_PROTO_OR_NOUN = (
    rf"(?:{_TRIG_DISCLAIMER_NOUN}"
    r"|(?:usb[-\s]?c|type[-\s]?c|pd|qc|pps|power[-\s]+delivery)(?:[-\s]+(?:charger|psu|power[-\s]+supply|adapter))?)"
)
_TRIG_DISCLAIMER_SUFFIX = (
    r"(?:[-\s]+(?:needed|required|design|board|chip|ic|module|circuit|included|used|present|"
    r"fixed(?:[-\s]+\d+(?:\.\d+)?[-\s]*v)?(?:[-\s]+dc)?(?:[-\s]+(?:supply|output))?|"
    r"dc(?:[-\s]+(?:supply|output))?))?"
)
_TRIG_PSU_HEADER_TOK = (
    r"(?:\d+(?:\.\d+)?[-\s]*(?:v(?:dc)?|a|w|mm)|5521|5\.5[x×]2\.[15](?:mm)?|"
    r"fixed|regulated|dedicated|switching|wall|barrel|center|positive|plug|jack|"
    r"dc|psu|power|supply|adapter|brick|charger|unit|board)"
)
_BENIGN_TRIGGER_CLAUSE_RE = re.compile(
    rf"^(?:/|[-\s])*(?:{_TRIG_PSU_HEADER_TOK}[-\s]+)*"
    rf"(?:"
    rf"(?:no|without|w/o|zero|non)[-\s]+(?:(?:a|an|any|the)[-\s]+)?"
    rf"{_TRIG_DISCLAIMER_PROTO_OR_NOUN}(?:[-\s]+or[-\s]+{_TRIG_DISCLAIMER_PROTO_OR_NOUN})?{_TRIG_DISCLAIMER_SUFFIX}"
    rf"|not\s+(?:a|an)\s+{_TRIG_DISCLAIMER_PROTO_OR_NOUN}{_TRIG_DISCLAIMER_SUFFIX}"
    rf"|(?:(?:a|an|any|the)\s+)?{_TRIG_DISCLAIMER_NOUN}(?:[-\s]+or[-\s]+{_TRIG_DISCLAIMER_NOUN})?"
    rf"(?:\s+(?:is|are))?\s+not\s+(?:needed|required|used|included|present)"
    rf"|{_TRIG_DISCLAIMER_PROTO_OR_NOUN}[-\s]+free"
    rf"|(?:(?:this\s+)?(?:psu|supply|adapter|unit|brick|charger|board|it)\s+)?"
    rf"do(?:es)?(?:n'?t|\s+not)\s+(?:need|require|use|include|have|contain)\s+"
    rf"(?:(?:a|an|any|the)\s+)?{_TRIG_DISCLAIMER_PROTO_OR_NOUN}(?:[-\s]+or[-\s]+{_TRIG_DISCLAIMER_PROTO_OR_NOUN})?"
    rf"(?:[-\s]+(?:board|chip|ic|module|circuit))?"
    rf"|(?:(?:this\s+)?(?:psu|supply|adapter|unit|brick|charger|board|it)\s+)?"
    rf"works?\s+(?:without|w/o)\s+(?:(?:a|an|any|the)\s+)?{_TRIG_DISCLAIMER_PROTO_OR_NOUN}"
    rf"(?:[-\s]+or[-\s]+{_TRIG_DISCLAIMER_PROTO_OR_NOUN})?"
    rf"(?:[-\s]+(?:board|chip|ic|module|circuit))?"
    rf")(?:[-\s]+{_TRIG_PSU_HEADER_TOK})*[-\s]*$",
    re.IGNORECASE,
)
_USB_GENERIC_TOKEN_RE = re.compile(
    r"(?<![A-Za-z0-9])usb(?:\s*[234](?:\.\d+)?|\s*pd)?(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_PASSIVE_USBC_SHARED_HAZARD_PATTERN = (
    r"(?:"
    rf"{_USB_PD_TRIGGER_HAZARD_PATTERN}|"
    r"(?<![A-Za-z0-9])(?:"
    r"uart|serial|ttl|usb2serial|rs[\s_-]*(?:485|232)|db9|"
    r"ftdi|ft232\w*|ch34\d\w*|cp210\d\w*|pl2303\w*|"
    r"xt(?:30|60|90)\w*|ec[235]|mr30\w*|mr60\w*|deans|tamiya|"
    r"jst\w*|dupont|molex|xlr|rj45|poe|"
    r"(?:dc)?barrels?|alligators?|bananas?|spades?|ring[\s_-]*terminals?|pigtails?|"
    r"screw[\s_-]*terminals?|phoenix|wago|breakouts?|"
    r"bare[\s_-]*(?:wire|lead)s?|open[\s_-]*ends?|"
    r"to[\s_-]+dc|"
    r"sinks?|"
    r"no[\s_-]*data|charg(?:ing|e)[\s_-]*only|power[\s_-]*only|"
    r"laptop[\s_-]*adapters?|gan[\s_-]*chargers?|wall[\s_-]*(?:chargers?|adapters?|warts?)|"
    r"power[\s_-]*(?:suppl(?:y|ies)|adapters?|bricks?|banks?)|"
    r"bucks?|boosts?|smps|step[\s_-]*(?:down|up)|converters?|regulators?"
    r")(?![A-Za-z0-9])"
    r")"
)
_PASSIVE_USBC_SHARED_HAZARD_RE = re.compile(_PASSIVE_USBC_SHARED_HAZARD_PATTERN, re.IGNORECASE)
_PASSIVE_USBC_PN_EXTRA_PATTERN = (
    r"(?:"
    r"(?<![a-z])(?:pd|chips?|ics?|mcus?|pcbs?|boards?|modules?|adapters?|dongles?|"
    r"jacks?|plugs?|tips?|screws?|terminals?|solder|rings?|lugs?|pdn)(?![a-z])"
    r"|(?<![a-z0-9])(?:pd[-_.]?\d+v?|qc\d|pps\d|(?:9|12|15|24)v)(?![a-z0-9])"
    r")"
)
_PASSIVE_USBC_PN_FORBIDDEN_RE = re.compile(
    rf"(?:{_PASSIVE_USBC_SHARED_HAZARD_PATTERN}|{_PASSIVE_USBC_PN_EXTRA_PATTERN})",
    re.IGNORECASE,
)
_USBC_ROW_NAME_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:usb[\s_-]*(?:type[\s_-]*)?c|type[\s_-]*c|usbc|usb4|thunderbolt[\s_-]*[345]|tb[345])(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_USBC_CABLE_NOUN_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:cables?|cords?|leads?|pigtails?|harnesses?|wires?)(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_NON_CABLE_AFTER_NOUN_RE = re.compile(
    r"^[\s_-]+(?:testers?|clips?|ties?|straps?|sleeves?|holders?|anchors?|mounts?|"
    r"management|organi[sz]ers?|combs?|trays?|channels?|guides?|locks?|protectors?|guards?)(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_USBC_SINK_TOKEN_RE = re.compile(r"(?<![A-Za-z0-9])sinks?(?![A-Za-z0-9])", re.IGNORECASE)
_NEGATED_DATA_RE = re.compile(
    r"(?:"
    r"(?:^|[\s(,;:/-])(?:w/o|without|no|not|non|zero|lacks?|missing|excludes?|excluding)"
    r"(?:[-\s]+(?:a|an|any|for|usb(?:[-\s]?(?:type[-\s]?)?[abc])?|type[-\s]?[abc]|"
    r"\d+(?:\.\d+)?|high[-\s]?speed|super[-\s]?speed|full|fast|standard|sync|transfer|capable)){0,4}"
    r"[-\s]+data\b"
    r"|\b(?:does\s+not|doesn'?t|do\s+not|don'?t|cannot|can'?t|won'?t|will\s+not|"
    r"unable\s+to|fails?\s+to)\s+"
    r"(?:support|carry|transfer|pass|transmit|sync|have|include|provide|handle|allow|enable)"
    r"\b[^,;()]{0,40}\bdata\b"
    r"|\bdata\b(?:\s+(?:transfer|sync|lines?|pins?|wires?|channel|capability|support|"
    r"communication|signal(?:s|ing)?)){0,2}\s*(?:(?:is|are)\s+)?"
    r"(?:not\s+(?:supported|included|available|connected|wired|present|capable|enabled|functional)|"
    r"none|no\b|n/?a\b|disabled|blocked|disconnected|unconnected|omitted|absent|missing|"
    r"stripped|removed|unsupported|[:=]\s*(?:none|no|false|off|0|n/?a|disabled|unsupported)\b)"
    r"|\bdata[-\s]?(?:free|less|disabled|blocked|stripped|omitted)\b"
    r"|\bnon[-\s]?data\b"
    r"|\b(?:(?:charg(?:ing|e)|power)[-\s]+only|only[-\s]+(?:for\s+)?(?:charg(?:ing|e)|power)|"
    r"power[-\s]+(?:cable|cord|lead)s?)\b"
    r")",
    re.IGNORECASE,
)
_PASSIVE_USBC_VOLTS_V: tuple[float, ...] = (5.0, 20.0, 48.0)
_SERVO_NON_ACTUATOR_EXCLUDE_RE = re.compile(
    r"\b(?:cables?|wires?|harness(?:es)?|extensions?|hubs?|splitters?|cords?|"
    r"drivers?|adapters?|controllers?|screwdrivers?|screws?|horns?|brackets?|"
    r"clamps?|testers?|webcams?|cameras?|mounts?|mounting\s+kits?|"
    r"pan[/\s-]tilt(?!\s+(?:bus\s+)?servos?\b)|"
    r"gimbals?|spare\s+gears?|gear\s+sets?|replacement\s+(?:cases?|shells?|housings?|gears?)|"
    r"servo\s+(?:cases?|shells?|housings?|gears?))\b",
    re.IGNORECASE,
)
_SERVO_NON_ACTUATOR_PN_RE = re.compile(
    r"^(?:HORN|BRK|BRACKET|GEAR|CAB|CABLE|WIRE|CAM|LOGI|ARDU|MOUNT|CASE|SHELL|CLAMP|TOOL|PWR|PSU|ADP|WW)[-_]",
    re.IGNORECASE,
)
_SERVO_HEAD_SPLIT_RE = re.compile(
    r"(?:(?:\(|\[|,|;|\+|&|\||:)"
    r"|\s+[-–—/]\s+"
    r"|\s+(?:for|compatible\s+with|fits?|with|and|incl(?:uding|udes?)?|plus)\b"
    r"|\s+w/(?=\s|\w))",
    re.IGNORECASE,
)
_QTY_WORD = r"(?:\d+|one|two|three|four|five|six|seven|eight|nine|ten|eleven|twelve)"
_SERVO_COMPAT_CLAUSE_RE = re.compile(
    r"(?:\(\s*|\[\s*|\b)"
    r"(?:for|compatible\s+with|fits?)\b"
    r"(?:(?![,/+&;|:\(\)\[\]]|\s+[-–—]\s+|"
    r"\b(?:with|incl(?:uding|udes?|uded)?|plus|kit|bundle|combo|starter\s+set|pack|"
    r"\d+\s*-?\s*pack|"
    r"\d+\s*(?:x|pcs?|pieces?|servos?|units?|sts?3215|scs0009)|x\s*\d+)\b|"
    r"\band\b(?=\s+(?:(?:sts?3215|scs0009)[-_ ]?)?c\d{3}\b|"
    r"\s+\d+\s*(?:x|pcs?|pieces?|servos?|units?|sts?3215|scs0009)\b)|"
    r"\bw/|\bw\.).){0,120}"
    r"(?:\s*[\)\]])?",
    re.IGNORECASE,
)
_COMPAT_FOLLOWED_BY_BUNDLE_RE = re.compile(
    rf"^\s*(?:"
    rf"x\s*\d+\b"
    rf"|(?:[\(\[]\s*)?(?:\d+\s*x\b|\d+\s*(?:x\s*)?(?:pcs?|pieces?|servos?|units?)\b|pack\s+of\s+\d+\b|\d+\s*-?\s*pack\b)"
    rf"|[\(\[]\s*(?:(?:with|incl(?:uding|udes?)?)\s+(?:{_QTY_WORD}\s*(?:x\s*)?)?servos?|servos?\s+included)\b"
    rf"|[,;]?\s*(?:[+&/]|w[/.]|\b(?:with|incl(?:uding|udes?)?|plus)\b)\s*(?:{_QTY_WORD}\s*(?:x\s*)?)?(?:(?:pcs?|pieces?|units?)\s+)?servos?\b"
    rf"|[,;]?\s*(?:{_QTY_WORD}\s*(?:pcs?|pieces?|units?)\s+)servos?\b"
    rf"|[,;]?\s*\b(?:kit|bundle|combo|starter\s+set|pack\s+of\s+\d+|servos?\s+included)\b"
    rf")",
    re.IGNORECASE,
)
_BUNDLED_GENERIC_SERVO_RE = re.compile(
    rf"(?:"
    rf"(?:[+&]|w[/.]|\b(?:with|incl(?:uding|udes?)?|plus|bundle(?:d)?(?:\s+with)?))\s*(?:{_QTY_WORD}\s*(?:x\s*)?)?(?:(?:pcs?|pieces?|units?)\s+)?servos?\b"
    rf"|\bservos?\s+included\b"
    rf"|(?<!for\s)\b(?:{_QTY_WORD}\s*x\s*|x\s*\d+\s+|{_QTY_WORD}\s+(?:(?:pcs?|pieces?|units?)\s+)?)servos?\b"
    rf")(?!\s+(?:gimbal|pan|tilt|horn|mount|bracket|cable|wire|harness|driver|adapter|board|"
    rf"controller|case|shell|housing|gear|screw|tester|extension|hub|splitter|power|supply)s?\b)",
    re.IGNORECASE,
)
_ACTUATOR_VARIANT_SKU_RE = re.compile(r"\b(?:101090141|101090142)\b", re.IGNORECASE)

_MAX_MANIFEST_BYTES = 10_000_000
_MAX_BOM_FIELD_CHARS = 512
_MAX_BOM_URL_CHARS = 2048
_MAX_JSON_DEPTH = 64
_MAX_SANE_COUNT = 1_000
REQUIRED_SERVO_VOLTAGE_V = 7.4
REQUIRED_PSU_MIN_AMPS = 5.0
_DRIVER_BOARD_PARTS = frozenset({"WS-25514", "WS25514"})
_DRIVER_BOARD_PHRASES = (
    "driver board",
    "servo driver",
    "bus driver",
    "bus servo adapter",
    "bus adapter",
    "uart",
)
_DRIVER_BOARD_EXCLUDE = ("cable", "wire", "harness", "extension", "hub", "splitter", "cord")
_PSU_BARE_VOLT_EXCLUDE = ("cable", "wire", "cord", "webcam", "camera")
_PSU_PASSIVE_ACCESSORY_EXCLUDE = (
    "splitter",
    "y-cable",
    "y-cord",
    "extension cord",
    "extension cable",
    "power cable",
    "power cord",
    "barrel cable",
    "power lead",
    "dc cable",
    "dc cord",
    "pigtail",
    "wire harness",
    "wiring harness",
    "fuse",
    "inline switch",
    "multimeter",
)


def _reject_json_constant(token: str) -> Any:
    """Reject non-standard JSON tokens (NaN, Infinity, -Infinity) at parse time."""
    raise ValueError(f"Non-standard JSON constant {token!r} is not allowed in manifests.")


def _check_json_depth_and_size(
    raw_text: str,
    *,
    max_depth: int = _MAX_JSON_DEPTH,
    max_bytes: int = _MAX_MANIFEST_BYTES,
) -> None:
    """Enforce deterministic JSON size and nesting depth limits independent of Python version."""
    encoded_len = len(raw_text.encode("utf-8"))
    if encoded_len > max_bytes:
        raise ValueError(
            f"Manifest size ({encoded_len} bytes) exceeds maximum allowed ({max_bytes} bytes)."
        )
    depth = 0
    in_string = False
    escaped = False
    for ch in raw_text:
        if in_string:
            if escaped:
                escaped = False
            elif ch == "\\":
                escaped = True
            elif ch == '"':
                in_string = False
            continue
        if ch == '"':
            in_string = True
        elif ch in "{[":
            depth += 1
            if depth > max_depth:
                raise ValueError(
                    f"JSON nesting depth exceeds maximum allowed ({max_depth})."
                )
        elif ch in "}]" and depth > 0:
            depth -= 1


def _finite_float_arg(raw: str) -> float:
    try:
        val = float(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid float value: {raw!r}") from exc
    if not math.isfinite(val):
        raise argparse.ArgumentTypeError(f"value must be finite (got {raw!r})")
    return val


def _check_finite_json_tree(value: Any, path: str = "$") -> None:
    """Reject any overflowed non-finite float (e.g. 1e400 -> inf) anywhere in parsed JSON."""
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError(
                f"Non-finite number {_safe_int_repr(value)} at {path} is not allowed in manifests."
            )
    elif isinstance(value, dict):
        for k, v in value.items():
            _check_finite_json_tree(v, f"{path}.{k}")
    elif isinstance(value, list):
        for idx, item in enumerate(value):
            _check_finite_json_tree(item, f"{path}[{idx}]")


def _safe_repr(
    value: object,
    *,
    max_chars: int = 200,
    _budget: list[int] | None = None,
    _seen: set[int] | None = None,
) -> str:
    """Format values safely with bounded output and without tripping Python's int->str limit."""
    if _budget is None:
        _budget = [32]
    if _seen is None:
        _seen = set()
    if type(value) is str and max_chars > 0 and len(value) > max_chars:
        head = repr(value[:max_chars])[:max_chars]
        return f"{head}...(+{len(value) - max_chars} chars)"
    if type(value) is bytes and max_chars > 0 and len(value) > max_chars:
        head = repr(value[:max_chars])[:max_chars]
        return f"{head}...(+{len(value) - max_chars} bytes)"
    if isinstance(value, int) and not isinstance(value, bool):
        try:
            bits = int.bit_length(value)
            if bits > 1024:
                digits = int(bits * 0.30103) + 1
                out = f"<int (~{digits} digits)>"
            else:
                out = repr(value)
        except Exception:  # noqa: BLE001
            out = f"<{type(value).__name__}>"
    elif isinstance(value, Fraction):
        try:
            out = (
                f"Fraction({_safe_repr(value.numerator, max_chars=max_chars, _budget=_budget, _seen=_seen)}, "
                f"{_safe_repr(value.denominator, max_chars=max_chars, _budget=_budget, _seen=_seen)})"
            )
        except Exception:  # noqa: BLE001
            out = f"<{type(value).__name__}>"
    elif isinstance(value, (tuple, list, set, frozenset, dict)):
        obj_id = id(value)
        if obj_id in _seen or _budget[0] <= 0:
            out = f"<{type(value).__name__}(...)>"
        else:
            _budget[0] -= 1
            _seen.add(obj_id)
            try:
                if isinstance(value, dict):
                    pairs: list[str] = []
                    for k, v in value.items():
                        if _budget[0] <= 0:
                            pairs.append("...")
                            break
                        _budget[0] -= 1
                        pairs.append(
                            f"{_safe_repr(k, max_chars=max_chars, _budget=_budget, _seen=_seen)}: "
                            f"{_safe_repr(v, max_chars=max_chars, _budget=_budget, _seen=_seen)}"
                        )
                    out = "{" + ", ".join(pairs) + "}"
                else:
                    items: list[str] = []
                    for v in value:
                        if _budget[0] <= 0:
                            items.append("...")
                            break
                        _budget[0] -= 1
                        items.append(
                            _safe_repr(v, max_chars=max_chars, _budget=_budget, _seen=_seen)
                        )
                    if isinstance(value, tuple):
                        inner = ", ".join(items)
                        out = (
                            f"({inner},)"
                            if len(items) == 1 and items != ["..."]
                            else f"({inner})"
                        )
                    elif isinstance(value, list):
                        out = "[" + ", ".join(items) + "]"
                    elif isinstance(value, set):
                        out = "set()" if not items else "{" + ", ".join(items) + "}"
                    else:
                        out = (
                            "frozenset()"
                            if not items
                            else "frozenset({" + ", ".join(items) + "})"
                        )
            except Exception:  # noqa: BLE001
                out = f"<{type(value).__name__}>"
            finally:
                _seen.discard(obj_id)
    else:
        try:
            out = repr(value)
        except Exception:  # noqa: BLE001
            out = f"<{type(value).__name__}>"
    if max_chars > 0 and len(out) > max_chars:
        return f"{out[:max_chars]}...(+{len(out) - max_chars} chars)"
    return out


_safe_int_repr = _safe_repr


def _safe_str(value: Any) -> str:
    """Stringify arbitrary values without hitting Python's 4300-digit int-to-str limit."""
    if isinstance(value, str):
        try:
            return str.__str__(value)
        except Exception:  # noqa: BLE001
            return _safe_int_repr(value)
    return _safe_int_repr(value)


def _sanitize_summary_value(
    value: Any, *, _depth: int = 0, _seen: set[int] | None = None
) -> Any:
    """Ensure manifest summary fields never leak NaN/Inf or huge ints into strict RFC-8259 JSON."""
    if _seen is None:
        _seen = set()
    if isinstance(value, float):
        try:
            fval = float.__float__(value)
            return repr(fval) if not math.isfinite(fval) else fval
        except Exception:  # noqa: BLE001
            return _safe_int_repr(value)
    if isinstance(value, int) and not isinstance(value, bool):
        try:
            if int.bit_length(value) > 64:
                return _safe_int_repr(value)
            return int.__index__(value)
        except Exception:  # noqa: BLE001
            return _safe_int_repr(value)
    if isinstance(value, (dict, list)):
        obj_id = id(value)
        if obj_id in _seen or _depth >= _MAX_JSON_DEPTH:
            return _safe_int_repr(value)
        _seen.add(obj_id)
        try:
            if isinstance(value, dict):
                return {
                    _safe_str(k): _sanitize_summary_value(v, _depth=_depth + 1, _seen=_seen)
                    for k, v in value.items()
                }
            return [_sanitize_summary_value(v, _depth=_depth + 1, _seen=_seen) for v in value]
        except Exception:  # noqa: BLE001
            return _safe_int_repr(value)
        finally:
            _seen.discard(obj_id)
    if isinstance(value, (tuple, set, frozenset, Fraction)):
        return _safe_int_repr(value)
    return value


@dataclass(frozen=True)
class JointSpec:
    """Canonical SO-101 joint specification for one leader or follower actuator."""

    arm: ArmName
    joint_idx: int
    joint_name: str
    servo_id: int
    required_variant: VariantCode
    part_number: str
    gear_ratio: str
    nominal_voltage_v: float
    seeed_sku: str | None
    role: str

    @property
    def wire_label(self) -> str:
        """Compact cable & servo housing label for bench assembly."""
        arm_prefix = "F" if self.arm == "follower" else "L"
        short_names = {
            "shoulder_pan": "PAN",
            "shoulder_lift": "LIFT",
            "elbow_flex": "ELB",
            "wrist_flex": "WFLX",
            "wrist_roll": "WROL",
            "gripper": "GRIP",
        }
        return (
            f"{arm_prefix}-ID{self.servo_id}-{short_names[self.joint_name]}-{self.required_variant}"
        )


VARIANT_SPECS: dict[str, dict[str, Any]] = {
    "C001": {
        "part_number": "STS3215-C001",
        "gear_ratio": "1/345",
        "nominal_voltage_v": 7.4,
        "seeed_sku": None,
        "role": "High-torque reduction (follower J1-J6 + leader J2 shoulder_lift)",
    },
    "C044": {
        "part_number": "STS3215-C044",
        "gear_ratio": "1/191",
        "nominal_voltage_v": 7.4,
        "seeed_sku": "101090141",
        "role": "Mid-reduction backdrivable leader shoulder_pan/elbow_flex (J1 + J3)",
    },
    "C046": {
        "part_number": "STS3215-C046",
        "gear_ratio": "1/147",
        "nominal_voltage_v": 7.4,
        "seeed_sku": "101090142",
        "role": "Low-resistance backdrivable leader wrist/gripper (J4-J6)",
    },
}

FORBIDDEN_VARIANTS: dict[str, str] = {
    "C047": (
        "12 V STS3215-C047 lookalike is incompatible with the 7.4 V / 5 V-supplied SO-101 build "
        "and risks downstream 6 V-class AmazingHand SCS0009 reuse."
    ),
    "C013": (
        "C013 is a dual-axis SCS0009 micro-servo variant, not a 7.4 V STS3215 SO-101 arm actuator."
    ),
}

REQUIRED_VARIANT_COUNTS: dict[str, int] = {
    "C001": 7,
    "C044": 2,
    "C046": 3,
}

CANONICAL_JOINTS: tuple[JointSpec, ...] = (
    JointSpec(
        arm="follower",
        joint_idx=1,
        joint_name="shoulder_pan",
        servo_id=1,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="High-torque base rotation for payload stability",
    ),
    JointSpec(
        arm="follower",
        joint_idx=2,
        joint_name="shoulder_lift",
        servo_id=2,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="Peak gravity-holding torque on primary shoulder pitch",
    ),
    JointSpec(
        arm="follower",
        joint_idx=3,
        joint_name="elbow_flex",
        servo_id=3,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="High-torque forearm extension and lift",
    ),
    JointSpec(
        arm="follower",
        joint_idx=4,
        joint_name="wrist_flex",
        servo_id=4,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="Stiff wrist pitch under end-effector payload",
    ),
    JointSpec(
        arm="follower",
        joint_idx=5,
        joint_name="wrist_roll",
        servo_id=5,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="High-torque wrist rotation for manipulation tasks",
    ),
    JointSpec(
        arm="follower",
        joint_idx=6,
        joint_name="gripper",
        servo_id=6,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="High clamping torque for reliable object grasping",
    ),
    JointSpec(
        arm="leader",
        joint_idx=1,
        joint_name="shoulder_pan",
        servo_id=1,
        required_variant="C044",
        part_number="STS3215-C044",
        gear_ratio="1/191",
        nominal_voltage_v=7.4,
        seeed_sku="101090141",
        role="Mid-reduction backdrivable base yaw (upstream so101.mdx)",
    ),
    JointSpec(
        arm="leader",
        joint_idx=2,
        joint_name="shoulder_lift",
        servo_id=2,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="High reduction so leader holds its own weight against gravity",
    ),
    JointSpec(
        arm="leader",
        joint_idx=3,
        joint_name="elbow_flex",
        servo_id=3,
        required_variant="C044",
        part_number="STS3215-C044",
        gear_ratio="1/191",
        nominal_voltage_v=7.4,
        seeed_sku="101090141",
        role="Mid-reduction backdrivable elbow for smooth human guidance",
    ),
    JointSpec(
        arm="leader",
        joint_idx=4,
        joint_name="wrist_flex",
        servo_id=4,
        required_variant="C046",
        part_number="STS3215-C046",
        gear_ratio="1/147",
        nominal_voltage_v=7.4,
        seeed_sku="101090142",
        role="Light-touch backdrivable wrist pitch",
    ),
    JointSpec(
        arm="leader",
        joint_idx=5,
        joint_name="wrist_roll",
        servo_id=5,
        required_variant="C046",
        part_number="STS3215-C046",
        gear_ratio="1/147",
        nominal_voltage_v=7.4,
        seeed_sku="101090142",
        role="Effortless wrist roll during fine manipulation demos",
    ),
    JointSpec(
        arm="leader",
        joint_idx=6,
        joint_name="gripper",
        servo_id=6,
        required_variant="C046",
        part_number="STS3215-C046",
        gear_ratio="1/147",
        nominal_voltage_v=7.4,
        seeed_sku="101090142",
        role="Low-friction finger trigger for responsive gripper teleop",
    ),
)

CANONICAL_BY_SLOT: dict[tuple[str, int], JointSpec] = {
    (spec.arm, spec.joint_idx): spec for spec in CANONICAL_JOINTS
}

_SEEED_SKU_TO_VARIANT: dict[str, str] = {
    "101090141": "C044",
    "101090142": "C046",
}


@dataclass(frozen=True)
class ValidationIssue:
    """Single validation error or warning raised against a manifest or BOM."""

    severity: Severity
    code: str
    location: str
    message: str


@dataclass
class ValidationReport:
    """Structured result from SO-101 hardware validation."""

    ok: bool
    issues: list[ValidationIssue]
    summary: dict[str, Any]

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "error_count": sum(1 for i in self.issues if i.severity == "ERROR"),
            "warning_count": sum(1 for i in self.issues if i.severity == "WARNING"),
            "issues": [asdict(i) for i in self.issues],
            "summary": self.summary,
        }


def _collapse_ws(text: str) -> str:
    """Collapse runs of whitespace to single spaces in linear C-speed time (zero regex ReDoS)."""
    return " ".join(text.split())


_AC_MAINS_TRIGGER_RE = re.compile(
    r"(?:85|90|100|110|115|120|125|200|210|220|230|240|250|264|265|hz)",
    re.IGNORECASE,
)


def _strip_negated_voltages(text: str) -> str:
    """Remove negated voltage warnings like 'NOT 12V' or 'NEVER 12 V' in strictly linear time."""
    clean = _normalize_electrical_text(_collapse_ws(text))
    neg_hit = _NEG_PREFIX_TRIGGER_RE.search(clean)
    if neg_hit is not None:
        start = neg_hit.start()
        clean = clean[:start] + _NEGATED_VOLT_RE.sub("", clean[start:])
    if _SUFFIX_NEG_KEYWORD_RE.search(clean):
        parts: list[str] = []
        cursor = 0
        for m in _SUFFIX_NEG_KEYWORD_RE.finditer(clean):
            win_start = max(cursor, m.start() - 160)
            window = clean[win_start : m.start()]
            tail_m = _SUFFIX_NEG_VOLT_TAIL_RE.search(window)
            if tail_m is not None:
                parts.append(clean[cursor : win_start + tail_m.start()])
                cursor = m.end()
        parts.append(clean[cursor:])
        clean = "".join(parts)
    return clean


def _find_negated_dc_output(text: str) -> str | None:
    """Return offending negated-DC output declaration (excluding benign non-5 V or accessory negations)."""
    norm = _normalize_electrical_text(_collapse_ws(text))
    if "dc" not in norm.lower():
        return None
    for clause in _DC_NEG_SUBCLAUSE_SPLIT_RE.split(norm):
        if "dc" not in clause.lower():
            continue
        for match in _DC_NEG_BEFORE_RE.finditer(clause):
            frag = match.group(0)
            after_dc = clause[match.end() :]
            if _DC_ACCESSORY_AFTER_RE.match(after_dc) is not None:
                continue
            dc_m = re.search(r"\bdc\b", frag, re.IGNORECASE)
            before_dc = frag[: dc_m.start()] if dc_m is not None else ""
            if before_dc and _DIRECT_VOLT_BEFORE_DC_RE.search(before_dc) is not None:
                before_volts = _extract_volts(before_dc, allow_ambiguous_12v_sku=False)
                if before_volts and all(not math.isclose(v, 5.0, abs_tol=0.25) for v in before_volts):
                    continue
            return frag
        for match in _DC_NEG_POSTFIX_RE.finditer(clause):
            before_ctx = clause[: match.start()]
            if before_ctx and _DIRECT_VOLT_BEFORE_DC_RE.search(before_ctx) is not None:
                before_volts = _extract_volts(before_ctx, allow_ambiguous_12v_sku=False)
                if before_volts and all(not math.isclose(v, 5.0, abs_tol=0.25) for v in before_volts):
                    continue
            return match.group(0)
    return None


def _has_explicit_dc_output(text: str) -> bool:
    """Return True iff text declares positive (non-negated) DC output in any clause."""
    if "dc" not in text.lower():
        return False
    for clause in _DC_CLAUSE_SPLIT_RE.split(text):
        if "dc" not in clause.lower():
            continue
        cleaned = _DC_NEG_BEFORE_RE.sub(" ", _NEGATED_DC_OUTPUT_RE.sub(" ", clause))
        if _EXPLICIT_DC_OUTPUT_RE.search(cleaned) is not None:
            return True
    return False


def _strip_ac_mains_voltages(text: str) -> str:
    """Remove universal AC mains input specs (e.g. 'AC 100-240V', '120V AC') before DC voltage checks."""
    clean = _normalize_unicode_text(_collapse_ws(text))
    if not _AC_MAINS_TRIGGER_RE.search(clean):
        return clean
    if _has_explicit_dc_output(clean):
        clean = _AC_MAINS_FREQ_WITH_DC_RE.sub("", clean)
    return _AC_MAINS_VOLT_RE.sub("", clean)


def _strip_negated_ratios(text: str) -> str:
    """Remove negated gear-ratio warnings like 'NOT 1/345' or 'NOT 345:1' before scanning."""
    clean = _normalize_unicode_text(_collapse_ws(text))
    if not _NEG_PREFIX_TRIGGER_RE.search(clean):
        return clean
    return _NEGATED_RATIO_RE.sub("", clean)


def _strip_negated_pd_triggers(text: str) -> str:
    """Invert PD-trigger stripping: strip ONLY strict whole-clause benign disclaimers.

    Every other clause mentioning a trigger/decoy stays intact and fails closed.
    """
    if not (_USB_PD_TRIGGER_HAZARD_RE.search(text) or _PSU_USBC_OR_FASTCHARGE_RE.search(text)):
        return text
    parts = _TRIGGER_CLAUSE_SPLIT_RE.split(text)
    out: list[str] = []
    for idx in range(0, len(parts), 2):
        clause = parts[idx]
        delim = parts[idx + 1] if idx + 1 < len(parts) else ""
        if delim != "?" and _BENIGN_TRIGGER_CLAUSE_RE.fullmatch(clause.strip()) is not None:
            out.append(" ")
        else:
            out.append(clause)
        if delim:
            out.append(delim)
    return "".join(out)


def _extract_gear_ratios(text: str) -> list[str]:
    """Return normalized '1/NNN' gear ratios present in non-negated text."""
    return _bs_extract_gear_ratios(_strip_negated_ratios(text))


def _parse_has_camera(raw: Any) -> bool:
    """Strictly interpret usb_camera: only True or positive integer counts as present."""
    return (raw is True) or (isinstance(raw, int) and not isinstance(raw, bool) and raw >= 1)


_URL_TOKEN_RE = re.compile(r"https?://\S+", re.IGNORECASE)
_AMAZON_HOST_RE = re.compile(
    r"^(?:[a-z0-9-]+\.)*(?:"
    r"amazon\.(?:com|co\.(?:uk|jp|za)|de|fr|it|es|ca|com\.(?:au|br|mx|tr|be)|nl|se|pl|sg|ae|sa|in|eg)"
    r"|amzn\.(?:to|com|eu|asia)"
    r")$",
    re.IGNORECASE,
)
_WAVESHARE_HOST_RE = re.compile(
    r"^(?:[a-z0-9-]+\.)*waveshare\.(?:com|net)$",
    re.IGNORECASE,
)
_AMAZON_ASIN_PATH_RE = re.compile(
    r"(/(?:dp|gp/product|gp/aw/d|exec/obidos/asin|d)/)([Bb]0[A-Za-z0-9]{8})(?=/|$)",
    re.IGNORECASE,
)
_FORBIDDEN_C047_RE = re.compile(r"C[0O]47(?!\d)")
_FORBIDDEN_OTHER_C_CODES = tuple(sorted(c for c in FORBIDDEN_VARIANTS if c != "C047"))
_FORBIDDEN_OTHER_C_CODE_RE = re.compile(
    r"(?:(?<![A-Z0-9])|(?<=\d))("
    + "|".join(re.escape(code).replace("0", "[0O]") for code in _FORBIDDEN_OTHER_C_CODES)
    + r")(?![A-Z0-9])"
)


_UL_FLAMMABILITY_RE = re.compile(
    r"\bUL\s*-?\s*94\s*-?\s*(?:V\s*-?\s*[012]|5V[AB])\b",
    re.IGNORECASE,
)
_UNCONDITIONAL_NON_VOLTAGE_SKU_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:ADC5V|L5VX\d+|CH340V|ESP32V\d+|STM32V\d+|MP4V|OV5640V|REV[23]V)(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_AMBIGUOUS_12V_24V_SKU_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:ADC(?:12|24)V|L12VX\d+|[AM]12V)(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_POWER_OR_ELEC_CONTEXT_RE = re.compile(
    r"(?:"
    r"\b(?:psu|power|suppl(?:y|ies)|adapter|brick|charger|smps|regulator|converter|"
    r"buck|boost|rail|output|volt(?:s|age)?|servo|sts?3215|scs0009|c001|c044|c046|c047|"
    r"driver|ws[-_\s]?25514|board|dc|ac)\b"
    r"|(?<![A-Za-z0-9])\d+(?:[.,·]\d+)?\s*-?\s*(?:m?a(?:mp(?:s|eres?)?)?|w(?:atts?)?|m?ah)\b"
    r")",
    re.IGNORECASE,
)
_WAVESHARE_SKU_RE = re.compile(r"(?<![A-Za-z])WS[-_\s]?(\d{5})(?![0-9])", re.IGNORECASE)
_WAVESHARE_CTX_SKU_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:waveshare|sku|model|part[\s_-]*(?:no\.?|num(?:ber)?)?)[\s_:#-]*(\d{5})(?![0-9])",
    re.IGNORECASE,
)
_WAVESHARE_URL_5DIGIT_SKU_RE = re.compile(
    r"(?:^|/|[-_])(?:m/|p/|product/|item/)?(\d{5})(?=\.html?\b|[-_/]|$)",
    re.IGNORECASE,
)
_SEEED_SKU_BOUNDED_RE = re.compile(
    r"(?<![0-9])(" + "|".join(re.escape(sku) for sku in sorted(_SEEED_SKU_TO_VARIANT)) + r")(?![0-9])"
)
_ACTUATOR_7V4_RANGE_RE = re.compile(
    r"(?<![A-Za-z0-9.,·])6(?:[.,·]0+)?\s*(?:V(?:DC|OLTS?)?)?\s*[-–~]\s*8[.,·][0-5]\s*-?\s*V(?:DC|OLTS?)?(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_URL_TRACKING_QUERY_KEYS: frozenset[str] = frozenset(
    {"ref", "ref_", "tag", "th", "psc", "qid", "sr", "sprefix", "crid"}
)
_URL_TRACKING_QUERY_PREFIXES: tuple[str, ...] = ("pd_rd_", "pf_rd_")
_URL_PATH_REF_RE = re.compile(r"/ref=([^/?#]*)", re.IGNORECASE)
_BENIGN_TRACKING_VAL_RE = re.compile(r"^[A-Za-z0-9._+-]{1,80}$")


_SAFE_VOLT_BANDS: tuple[tuple[float, float], ...] = (
    (5.0, 0.25),
    (3.3, 0.15),
    (7.4, 0.15),
    (20.0, 0.25),
    (48.0, 0.25),
)


def _find_suspicious_non_ascii(text: str) -> str | None:
    """Fail-closed defense in depth: detect control/unassigned chars or residual non-ASCII letters/symbols."""
    if not text:
        return None
    for ch in text:
        cat = unicodedata.category(ch)
        if cat == "Cc" and ch not in "\t\n\r":
            return f"control char {ch!r} (U+{ord(ch):04X})"
        if cat == "Cn":
            return f"unassigned char {ch!r} (U+{ord(ch):04X})"
    if text.isascii():
        return None
    norm = _normalize_unicode_text(_collapse_ws(text))
    if norm.isascii():
        return None
    for tok in re.split(r"[\s,;()\[\]/]+", norm):
        if not tok or tok.isascii():
            continue
        has_digit = any(ch.isascii() and ch.isdigit() for ch in tok)
        has_ascii_alpha = any(ch.isascii() and ch.isalpha() for ch in tok)
        if not has_digit and not has_ascii_alpha:
            continue
        for ch in tok:
            if ord(ch) > 0x7F and ch not in _BENIGN_NON_ASCII_ADJACENT:
                cat = unicodedata.category(ch)
                if has_digit and cat and cat[0] in {"L", "S", "N"}:
                    return f"{ch!r} (U+{ord(ch):04X}) in {tok!r}"
                if has_ascii_alpha and cat and cat[0] == "L":
                    return f"{ch!r} (U+{ord(ch):04X}) in mixed-script {tok!r}"
    for idx, ch in enumerate(norm):
        if ord(ch) > 0x7F and ch not in _BENIGN_NON_ASCII_ADJACENT:
            cat = unicodedata.category(ch)
            if (
                cat
                and cat[0] in {"L", "S", "N"}
                and idx >= 2
                and norm[idx - 1] == " "
                and norm[idx - 2].isdigit()
                and (idx + 1 == len(norm) or norm[idx + 1] in " ,;()[]/")
            ):
                return f"{ch!r} (U+{ord(ch):04X}) after digit"
    return None


def _find_suspicious_url_chars(url: str) -> str | None:
    """Check percent-decoded URL text for control, unassigned, or mixed-script non-ASCII chars."""
    if not url:
        return None
    return _find_suspicious_non_ascii(_unquote_url(url))


def _protect_protocol_tokens(match: re.Match[str]) -> str:
    trailing_sep = " " if match.group(0).endswith(("-", "_")) else ""
    proto = match.group("proto")
    if proto is not None:
        return f"{proto}{match.group('maj')}.{match.group('min')}{trailing_sep}"
    return f"{match.group('cnt1')}in{match.group('cnt2')}{trailing_sep}"


def _normalize_electrical_text(text: str) -> str:
    """Single front-end electrical normalizer: protect uA, NFKD/confusables, protocol tokens, fail-closed decimal/range."""
    clean = _MICRO_AMP_RE.sub(" uA", text)
    clean = _normalize_unicode_text(clean)
    clean = _PROTOCOL_VER_OR_COUNT_RE.sub(_protect_protocol_tokens, clean)

    def _sep_pfx(pfx: str, *, keep_fuse_glued: bool = False) -> str:
        if not pfx:
            return ""
        low = pfx.lower()
        if keep_fuse_glued and low in {"f", "t"}:
            return pfx
        if low in {"dc", "ac"}:
            return f"{pfx} "
        return f"{pfx}|"

    def _fold_volt(match: re.Match[str]) -> str:
        pfx = match.group("pfx") or ""
        a_str, sep, b_str, unit = (
            match.group("a"),
            match.group("sep"),
            match.group("b"),
            match.group("unit"),
        )
        pfx_out = _sep_pfx(pfx)
        a_val = int(a_str)
        b_val = int(b_str)
        if b_val == 0 or a_val == 0 or a_val == b_val or (a_val == 7 and b_val == 4):
            return f"{pfx_out}{a_str}.{b_str}{unit}"
        if sep == "_" and a_val > b_val and a_val < 10:
            return f"{pfx_out}{a_str}.{b_str}{unit}"
        dec_val = float(f"{a_str}.{b_str}")
        if a_val == 12 or any(
            math.isclose(dec_val, target, abs_tol=tol) for target, tol in _SAFE_VOLT_BANDS
        ):
            return f"{pfx_out}{a_str}-{b_str}{unit}"
        return f"{pfx_out}{a_str}.{b_str}{unit}"

    def _fold_amp(match: re.Match[str]) -> str:
        pfx = match.group("pfx") or ""
        a_str, b_str, unit = match.group("a"), match.group("b"), match.group("unit")
        pfx_out = _sep_pfx(pfx, keep_fuse_glued=True)
        a_val = int(a_str)
        b_val = int(b_str)
        if b_val == 0 or a_val == 0 or unit.lower().startswith("ma") or a_val < REQUIRED_PSU_MIN_AMPS:
            return f"{pfx_out}{a_str}.{b_str}{unit}"
        return f"{pfx_out}{a_str}-{b_str}{unit}"

    def _fold_underscore_range(match: re.Match[str]) -> str:
        pfx = match.group("pfx") or ""
        pfx_out = _sep_pfx(pfx)
        return f"{pfx_out}{match.group('lo')}-{match.group('hi')}{match.group('unit')}"

    def _split_glued_range(match: re.Match[str]) -> str:
        pfx_out = _sep_pfx(match.group("pfx"))
        return (
            f"{pfx_out}{match.group('lo')}"
            f"{match.group('sep')}{match.group('hi')}{match.group('unit')}"
        )

    def _fold_watt(match: re.Match[str]) -> str:
        a_str, sep, b_str, unit = (
            match.group("a"),
            match.group("sep"),
            match.group("b"),
            match.group("unit"),
        )
        a_val = int(a_str)
        b_val = int(b_str)
        if a_val == 0 or (len(b_str) == 1 and (b_val == 0 or a_val >= b_val)):
            return f"{a_str}.{b_str}{unit}"
        return f"{a_str}{sep}{b_str}{unit}"

    clean = _HYPHEN_DEC_VOLT_RE.sub(_fold_volt, clean)
    clean = _HYPHEN_DEC_AMP_RE.sub(_fold_amp, clean)
    clean = _HYPHEN_DEC_WATT_RE.sub(_fold_watt, clean)
    clean = _UNDERSCORE_RANGE_ELEC_RE.sub(_fold_underscore_range, clean)
    return _GLUED_RANGE_ELEC_RE.sub(_split_glued_range, clean)


def _strip_non_electrical_tokens(text: str, *, allow_ambiguous_12v_sku: bool = True) -> str:
    """Strip inline URLs, UL94 ratings, and non-voltage SKUs (preserving 12 V/24 V and bare B0... SKUs)."""
    clean = _URL_TOKEN_RE.sub(" ", text)
    clean = _UL_FLAMMABILITY_RE.sub(" ", clean)
    clean = _UNCONDITIONAL_NON_VOLTAGE_SKU_RE.sub(" ", clean)
    clean = _normalize_electrical_text(clean)
    if (
        allow_ambiguous_12v_sku
        and _AMBIGUOUS_12V_24V_SKU_RE.search(clean)
        and not _POWER_OR_ELEC_CONTEXT_RE.search(clean)
    ):
        candidate = _AMBIGUOUS_12V_24V_SKU_RE.sub(" ", clean)
        if not _VOLT_RE.search(candidate):
            return candidate
    return clean


def _has_12v_rating(clean_text: str) -> bool:
    """Return True iff already-normalized text carries an explicit or range-endpoint 12 V rating."""
    if _TWELVE_V_RE.search(clean_text):
        return True
    return any(
        math.isclose(v, 12.0, abs_tol=1e-9)
        for v in _extract_volts(clean_text, allow_ambiguous_12v_sku=False)
    )


def _find_barrel_or_dim_hazard(text: str) -> str | None:
    """Single barrel-dimension / connector-size / bare-DC/AC detector (exempting Gen NxM)."""
    masked = _USB_GEN_LANE_RE.sub(" ", text)
    match = _USB_BARREL_OR_DIM_RE.search(masked)
    return match.group(0) if match is not None else None


def _find_passive_usbc_url_hazard(url_or_text: str) -> str | None:
    """Unified active-power/barrel/trigger/serial/non-data hazard check for passive USB-C URLs."""
    if not url_or_text or not url_or_text.strip():
        return None
    decoded_raw = _decode_url_for_scan(url_or_text)
    if (barrel_hit := _find_barrel_or_dim_hazard(decoded_raw)) is not None:
        return barrel_hit
    scan_text = _normalize_electrical_text(decoded_raw).replace("_", " ")
    if (barrel_hit := _find_barrel_or_dim_hazard(scan_text)) is not None:
        return barrel_hit
    if (match := _PASSIVE_USBC_SHARED_HAZARD_RE.search(scan_text)) is not None:
        return match.group(0)
    spaced = re.sub(r"[-/_]+", " ", scan_text)
    for pat in (_PSU_CONTENT_RE, _NEGATED_DATA_RE):
        if (match := pat.search(spaced)) is not None:
            return match.group(0)
    return None


def _unquote_url(url: str) -> str:
    """Iteratively percent-decode a URL up to 8 passes until reaching a fixed point."""
    current = url
    for _ in range(8):
        decoded = unquote(current)
        if decoded == current:
            break
        current = decoded
    return current


_AMAZON_AFFILIATE_TAG_RE = re.compile(r"^[A-Za-z0-9_]{1,24}-(?:20|21)$")
_TRACKING_AC_HAZARD_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:ac[\s_-]+(?:only|out(?:put)?|power|supply|adapter|charger|volt(?:s|age)?)|"
    r"alternating[\s_-]+current)(?![A-Za-z0-9])",
    re.IGNORECASE,
)


def _extract_url_host(url: str) -> str:
    """Extract lowercase hostname from schemed or schemeless URL."""
    stripped = url.strip()
    if not stripped:
        return ""
    parts = urlsplit(stripped)
    netloc = parts.netloc
    if not netloc and not parts.scheme:
        first_seg = stripped.split("/", 1)[0].split("?", 1)[0].split("#", 1)[0]
        if "." in first_seg and not first_seg.startswith("."):
            netloc = first_seg
    if not netloc:
        return ""
    hostport = netloc.rpartition("@")[2]
    if hostport.startswith("["):
        return ""
    return hostport.split(":", 1)[0].rstrip(".").lower()


def _is_amazon_host(host: str) -> bool:
    return bool(host and _AMAZON_HOST_RE.fullmatch(host))


def _is_waveshare_host(url: str) -> bool:
    return bool(url and _WAVESHARE_HOST_RE.fullmatch(_extract_url_host(url)))


def _is_benign_tracking_value(raw_val: str, *, key_low: str = "") -> bool:
    """Return True iff raw_val is a strict opaque tracking token with zero nested URLs or hazards."""
    if not raw_val:
        return True
    if any(bad in raw_val for bad in ("%", ";", "/", "://")):
        return False
    if _BENIGN_TRACKING_VAL_RE.fullmatch(raw_val) is None:
        return False
    spaced = _normalize_unicode_text(raw_val.replace("_", " ").replace("+", " "))
    spaced_upper = spaced.upper()
    if (
        _find_forbidden_variants(spaced)
        or _C_CODE_RE.search(spaced_upper)
        or _SEEED_SKU_BOUNDED_RE.search(spaced)
        or _WAVESHARE_SKU_RE.search(spaced)
        or _USB_PD_TRIGGER_HAZARD_RE.search(spaced)
        or _PASSIVE_USBC_SHARED_HAZARD_RE.search(spaced)
        or _NEGATED_DATA_RE.search(spaced)
        or _TRACKING_AC_HAZARD_RE.search(spaced)
        or _USB_EXPLICIT_BARREL_RE.search(spaced)
        or _USBC_ROW_NAME_RE.search(spaced)
    ):
        return False
    if key_low == "tag" and _AMAZON_AFFILIATE_TAG_RE.fullmatch(raw_val) is not None:
        return True
    return not (_VOLT_RE.search(spaced) or _AMP_RE.search(spaced))


def _strip_url_tracking_params(query: str) -> str:
    """Split query on both '&' and ';', dropping tracking params ONLY when their value is strictly benign."""
    if not query:
        return ""
    kept: list[str] = []
    for seg in re.split(r"[&;]", query):
        if not seg:
            continue
        key, sep, raw_val = seg.partition("=")
        key_low = _unquote_url(key).strip().lower()
        if (
            key_low in _URL_TRACKING_QUERY_KEYS
            or key_low.startswith(_URL_TRACKING_QUERY_PREFIXES)
        ) and _is_benign_tracking_value(raw_val, key_low=key_low):
            continue
        kept.append(f"{key}={raw_val}" if sep else key)
    return "&".join(kept)


def _label_has_domain_hazard(label: str) -> bool:
    """Return True iff a registrable domain label carries an unambiguous electrical/SKU/wiring hazard."""
    norm = _normalize_unicode_text(label.replace("_", " ").replace("-", " "))
    elec = _normalize_electrical_text(norm)
    return bool(
        _find_forbidden_variants(norm)
        or _C_CODE_RE.search(norm.upper())
        or _SEEED_SKU_BOUNDED_RE.search(norm)
        or _WAVESHARE_SKU_RE.search(norm)
        or _USB_PD_TRIGGER_HAZARD_RE.search(norm)
        or _TRACKING_AC_HAZARD_RE.search(norm)
        or _NEGATED_DATA_RE.search(norm)
        or _VOLT_RE.search(elec)
    )


def _extract_netloc_scan_labels(netloc: str) -> str:
    """Extract userinfo, subdomains, and hazard-bearing registrable labels from a URL netloc."""
    if not netloc:
        return ""
    userinfo, has_at, hostport = netloc.rpartition("@")
    parts_out: list[str] = []
    if has_at and userinfo:
        parts_out.append(userinfo)
    host = hostport
    if host.startswith("["):
        host = ""
    elif ":" in host:
        host = host.split(":", 1)[0]
    labels = [lbl for lbl in host.split(".") if lbl]
    if len(labels) > 2:
        subdomains = [lbl for lbl in labels[:-2] if lbl.lower() != "www"]
        if subdomains:
            parts_out.append(" ".join(subdomains))
    if len(labels) >= 2:
        reg_label = labels[-2]
        if reg_label.lower() not in {"www", "co", "com", "org", "net", "edu", "gov"} and _label_has_domain_hazard(reg_label):
            parts_out.append(reg_label)
    return " ".join(parts_out)


def _decode_url_for_scan(url: str) -> str:
    """Strip benign tracking params, mask verified Amazon product ASIN segments, and decode for scanning."""
    if not url:
        return ""
    stripped = url.strip()
    parts = urlsplit(stripped)
    if not parts.netloc and not parts.scheme:
        first_seg = stripped.split("/", 1)[0].split("?", 1)[0].split("#", 1)[0]
        if "." in first_seg and not first_seg.startswith("."):
            parts = urlsplit(f"https://{stripped}")
    if parts.netloc or not parts.scheme or parts.scheme.lower() in {"http", "https"}:
        netloc_labels = _extract_netloc_scan_labels(parts.netloc)
        host = parts.netloc.rpartition("@")[2].split(":", 1)[0].rstrip(".").lower()
        clean_path = _URL_PATH_REF_RE.sub(
            lambda m: "" if _is_benign_tracking_value(m.group(1)) else m.group(0),
            parts.path,
        )
        if _is_amazon_host(host):
            clean_path = _AMAZON_ASIN_PATH_RE.sub(r"\1 ", clean_path)
        clean_query = _strip_url_tracking_params(parts.query)
        raw_body = " ".join(p for p in (netloc_labels, clean_path, clean_query, parts.fragment) if p)
    else:
        raw_body = stripped
    decoded = _normalize_unicode_text(_unquote_url(raw_body).replace("+", " "))
    return decoded.upper()


def _normalize_url_for_scan(url: str) -> str:
    """Strip tracking params, decode path/query/fragment, mask verified Amazon ASINs, and normalize electrical tokens."""
    no_asins = _decode_url_for_scan(url)
    if not no_asins:
        return ""
    normalized = _normalize_electrical_text(no_asins)
    return normalized.replace("_", " ")


def _extract_seeed_sku_variants(text: str) -> set[str]:
    """Extract Seeed servo variants using strict non-digit SKU boundaries."""
    return {_SEEED_SKU_TO_VARIANT[sku] for sku in _SEEED_SKU_BOUNDED_RE.findall(text)}


def _find_forbidden_variants(text: str) -> set[str]:
    """Detect forbidden variant codes (C047/CO47 fail-closed; C013/CO13 anchored, never masking bare B0... SKUs)."""
    canonical = _normalize_unicode_text(text).upper()
    no_urls = _URL_TOKEN_RE.sub(" ", canonical)
    found: set[str] = set()
    if _FORBIDDEN_C047_RE.search(no_urls):
        found.add("C047")
    if _FORBIDDEN_OTHER_C_CODES:
        found.update(code.replace("O", "0") for code in _FORBIDDEN_OTHER_C_CODE_RE.findall(no_urls))
    return found


def _find_forbidden_variants_in_url(url: str) -> set[str]:
    """Scan a percent-decoded BOM url column for forbidden C047/C013 slugs (masking verified Amazon ASIN paths only)."""
    if not url:
        return set()
    no_asins = _normalize_url_for_scan(url)
    found: set[str] = set()
    if _FORBIDDEN_C047_RE.search(no_asins):
        found.add("C047")
    if _FORBIDDEN_OTHER_C_CODES:
        found.update(code.replace("O", "0") for code in _FORBIDDEN_OTHER_C_CODE_RE.findall(no_asins))
    return found


def normalize_variant(raw: str | None) -> str:
    """Normalize a servo variant/part string into a canonical C-code or trap sentinel.

    Forbidden 12 V / C047 markers ALWAYS take precedence over Seeed SKUs and C-codes,
    multi-variant listings return 'AMBIGUOUS_MULTI_VARIANT', and SKU vs C-code
    mismatches return 'SKU_VARIANT_CONFLICT'.
    """
    if raw is None:
        return "UNSPECIFIED"
    text = _normalize_unicode_text(_safe_str(raw)).strip().upper()
    if not text:
        return "UNSPECIFIED"

    text_no_neg = _strip_non_electrical_tokens(
        _strip_negated_voltages(text),
        allow_ambiguous_12v_sku=False,
    )
    forbidden_found = _find_forbidden_variants(text)
    if "C047" in forbidden_found or _has_12v_rating(text_no_neg):
        return "C047"

    codes = set(_C_CODE_RE.findall(text)) | forbidden_found
    sku_variants = _extract_seeed_sku_variants(text)

    for forbidden in FORBIDDEN_VARIANTS:
        if forbidden in codes:
            return forbidden

    if codes and sku_variants and codes != sku_variants:
        return "SKU_VARIANT_CONFLICT"
    if len(codes) > 1 or len(sku_variants) > 1:
        return "AMBIGUOUS_MULTI_VARIANT"

    if sku_variants:
        return next(iter(sku_variants))
    if codes:
        return next(iter(codes))

    if text in {"STS3215", "ST3215", "UNKNOWN", "UNSPECIFIED", "GENERIC", "ANY", "AMAZON"}:
        return "UNSPECIFIED"

    return text


def normalize_gear_ratio(raw: str | None) -> str | None:
    """Normalize gear ratio notation (e.g., '1:191', '1/191', '191:1', '191/1', '1:191.0') to '1/NNN'."""
    if raw is None:
        return None
    text = _normalize_unicode_text(_safe_str(raw)).strip()
    if not text:
        return None
    m = _GEAR_RATIO_RE.fullmatch(text)
    if m is not None:
        denom = next((g for g in m.groups() if g), "")
        return f"1/{_format_ratio_denom(denom)}"
    return text.replace(":", "/").replace(" ", "") or None


def _add_issue(
    issues: list[ValidationIssue],
    severity: Severity,
    code: str,
    location: str,
    message: str,
) -> None:
    issues.append(ValidationIssue(severity=severity, code=code, location=location, message=message))


def _check_variant_traps(
    issues: list[ValidationIssue],
    raw_variant: str | None,
    location: str,
) -> str:
    """Check universal variant traps (C047 12V, SKU conflicts, ambiguous listings, unknown codes)."""
    variant = normalize_variant(raw_variant)
    raw_display = _safe_str(raw_variant)

    if variant == "C047":
        _add_issue(
            issues,
            "ERROR",
            "FORBIDDEN_12V_C047",
            location,
            f"Rejected 12 V / C047 servo ('{raw_display}'): {FORBIDDEN_VARIANTS['C047']}",
        )
        return "C047"

    if variant == "SKU_VARIANT_CONFLICT":
        _add_issue(
            issues,
            "ERROR",
            "SKU_VARIANT_CONFLICT",
            location,
            (
                f"Conflicting Seeed SKU and C-code in ('{raw_display}'): "
                "Seeed 101090141=C044 and 101090142=C046; resolve mismatch before ordering."
            ),
        )
        return variant

    if variant == "AMBIGUOUS_MULTI_VARIANT":
        _add_issue(
            issues,
            "ERROR",
            "UNSPECIFIED_VARIANT_TRAP",
            location,
            (
                f"Ambiguous multi-variant listing ('{raw_display}'): "
                "specify exactly one confirmed variant (C001, C044, or C046) per line/joint."
            ),
        )
        return variant

    if variant in FORBIDDEN_VARIANTS:
        _add_issue(
            issues,
            "ERROR",
            "FORBIDDEN_VARIANT",
            location,
            f"Rejected forbidden variant '{variant}': {FORBIDDEN_VARIANTS[variant]}",
        )
        return variant

    if variant == "UNSPECIFIED":
        _add_issue(
            issues,
            "ERROR",
            "UNSPECIFIED_VARIANT_TRAP",
            location,
            (
                f"Unspecified servo variant ('{raw_display}'): vague listings that omit "
                "C001/C044/C046 often ship C001-only or 12 V C047. Confirm exact variant code."
            ),
        )
        return variant

    if variant not in VARIANT_SPECS:
        _add_issue(
            issues,
            "ERROR",
            "UNKNOWN_VARIANT",
            location,
            f"Unknown STS3215 variant '{variant}'. Expected one of: C001, C044, C046.",
        )
        return variant

    # Validate any voltage or gear-ratio token embedded directly in the variant string
    raw_upper = _normalize_unicode_text(_safe_str(raw_variant or "")).upper()
    raw_no_neg = _strip_negated_voltages(raw_upper)
    volts_in_text = _extract_volts(raw_no_neg, allow_ambiguous_12v_sku=False)
    ac_in_text = _find_ac_output(raw_upper)
    if ac_in_text is not None or any(
        not math.isclose(v, REQUIRED_SERVO_VOLTAGE_V, abs_tol=0.15) for v in volts_in_text
    ):
        bad_rating = repr(ac_in_text) if ac_in_text is not None else f"{volts_in_text} V"
        _add_issue(
            issues,
            "ERROR",
            "WRONG_VOLTAGE",
            location,
            (
                f"Variant string '{raw_display}' specifies non-7.4 V DC rating {bad_rating}; "
                "SO-101 requires 7.4 V nominal STS3215 servos."
            ),
        )

    expected_ratio = VARIANT_SPECS[variant]["gear_ratio"]
    ratios_in_text = _extract_gear_ratios(raw_upper)
    if any(r != expected_ratio for r in ratios_in_text):
        _add_issue(
            issues,
            "ERROR",
            "GEAR_RATIO_MISMATCH",
            location,
            (
                f"Variant string '{raw_display}' states gear ratio {ratios_in_text}, "
                f"contradicting {variant} ({expected_ratio})."
            ),
        )

    return variant


def _check_system_peripherals(
    manifest: dict[str, Any],
    issues: list[ValidationIssue],
    *,
    skip_psu_voltage_check: bool = False,
) -> None:
    """Validate revision, Waveshare driver boards, 5 V power supplies, and USB camera."""
    if not isinstance(skip_psu_voltage_check, bool):
        raise TypeError(
            f"skip_psu_voltage_check must be a bool, got {_safe_int_repr(skip_psu_voltage_check)}."
        )
    raw_revision = manifest.get("revision", "SO-101")
    if not isinstance(raw_revision, str):
        _add_issue(
            issues,
            "ERROR",
            "INVALID_REVISION",
            "revision",
            f"Revision must be a string (expected 'SO-101'); got {_safe_int_repr(raw_revision)}.",
        )
        revision = ""
    else:
        revision = raw_revision.strip().upper()
    if "SO-100" in revision or "SO100" in revision:
        _add_issue(
            issues,
            "ERROR",
            "DEPRECATED_SO100",
            "revision",
            "SO-100 is deprecated (worse tolerances). Target SO-101 (April 2025) only.",
        )

    driver_boards = manifest.get("driver_boards", 0)
    if (
        not isinstance(driver_boards, int)
        or isinstance(driver_boards, bool)
        or not (2 <= driver_boards <= _MAX_SANE_COUNT)
    ):
        _add_issue(
            issues,
            "ERROR",
            "MISSING_DRIVER_BOARD",
            "driver_boards",
            (
                f"Expected 2..{_MAX_SANE_COUNT} Waveshare serial bus servo driver boards (1 per arm); "
                f"found {_safe_int_repr(driver_boards)}."
            ),
        )

    power_supplies = manifest.get("power_supplies_5v", 0)
    if (
        not isinstance(power_supplies, int)
        or isinstance(power_supplies, bool)
        or not (2 <= power_supplies <= _MAX_SANE_COUNT)
    ):
        _add_issue(
            issues,
            "ERROR",
            "MISSING_POWER_SUPPLY",
            "power_supplies_5v",
            (
                f"Expected 2..{_MAX_SANE_COUNT}x 5 V DC power supplies (1 per arm); "
                f"found {_safe_int_repr(power_supplies)}."
            ),
        )

    if not skip_psu_voltage_check:
        if "psu_voltage_v" not in manifest or manifest["psu_voltage_v"] is None:
            _add_issue(
                issues,
                "ERROR",
                "MISSING_PSU_VOLTAGE",
                "psu_voltage_v",
                (
                    "Missing required 'psu_voltage_v'; explicitly confirm 5.0 V DC supplies "
                    "(never assume 5 V without verification)."
                ),
            )
        else:
            psu_voltage = manifest["psu_voltage_v"]
            if isinstance(psu_voltage, bool):
                psu_v = -1.0
            else:
                try:
                    psu_v = float(psu_voltage)
                except (TypeError, ValueError, OverflowError):
                    psu_v = -1.0
            if not (math.isfinite(psu_v) and math.isclose(psu_v, 5.0, abs_tol=0.25)):
                _add_issue(
                    issues,
                    "ERROR",
                    "WRONG_PSU_VOLTAGE",
                    "psu_voltage_v",
                    (
                        f"Power supply rail is {_safe_int_repr(psu_voltage)} V; SO-101 requires 5 V (never 12 V) "
                        "to protect 7.4 V STS3215 servos and downstream 6 V-class AmazingHand reuse."
                    ),
                )

    if not _parse_has_camera(manifest.get("usb_camera", False)):
        _add_issue(
            issues,
            "ERROR",
            "MISSING_CAMERA",
            "usb_camera",
            (
                "Missing USB camera: vision input is mandatory in practice to train "
                "ACT policies instead of blind trajectory replay."
            ),
        )

    if "usb_data_cables" in manifest:
        usb_cables = manifest["usb_data_cables"]
        req_cables = (
            max(2, driver_boards)
            if isinstance(driver_boards, int)
            and not isinstance(driver_boards, bool)
            and driver_boards <= _MAX_SANE_COUNT
            else 2
        )
        if (
            not isinstance(usb_cables, int)
            or isinstance(usb_cables, bool)
            or not (req_cables <= usb_cables <= _MAX_SANE_COUNT)
        ):
            _add_issue(
                issues,
                "ERROR",
                "MISSING_USB_DATA_CABLE",
                "usb_data_cables",
                (
                    f"Expected {req_cables}..{_MAX_SANE_COUNT} passive data-capable USB-C cables "
                    f"(>= 1 per driver board, >= 2 for the SO-101 pair); "
                    f"found {_safe_int_repr(usb_cables)}."
                ),
            )


def _validate_joint_entries(
    servos: list[dict[str, Any]],
    issues: list[ValidationIssue],
) -> Counter[str]:
    """Validate per-joint servo entries against CANONICAL_JOINTS and bus ID rules."""
    observed_counts: Counter[str] = Counter()
    seen_slots: set[tuple[str, int]] = set()
    seen_ids_by_arm: dict[str, dict[int, int]] = {"follower": {}, "leader": {}}

    for idx, entry in enumerate(servos):
        loc = f"servos[{idx}]"
        if not isinstance(entry, dict):
            _add_issue(issues, "ERROR", "INVALID_ENTRY", loc, "Servo entry must be a JSON object.")
            continue

        raw_arm = entry.get("arm", "")
        arm = raw_arm.strip().lower() if isinstance(raw_arm, str) else ""
        joint_idx = entry.get("joint_idx")
        if (
            arm not in {"follower", "leader"}
            or not isinstance(joint_idx, int)
            or isinstance(joint_idx, bool)
            or not (1 <= joint_idx <= 6)
        ):
            _add_issue(
                issues,
                "ERROR",
                "INVALID_ARM_OR_JOINT",
                loc,
                (
                    f"Invalid arm/joint_idx ({_safe_int_repr(raw_arm)}, {_safe_int_repr(joint_idx)}); "
                    "expected arm in follower|leader and joint_idx 1..6."
                ),
            )
            _check_variant_traps(issues, entry.get("variant"), loc)
            continue

        slot = (arm, joint_idx)
        spec = CANONICAL_BY_SLOT[slot]
        slot_loc = f"{arm}.J{joint_idx} ({spec.joint_name})"

        # Validate optional joint_name when present so swapped J1/J2 labels cannot pass silently
        if "joint_name" in entry:
            raw_joint_name = entry["joint_name"]
            if not isinstance(raw_joint_name, str) or raw_joint_name.strip().lower() != spec.joint_name:
                _add_issue(
                    issues,
                    "ERROR",
                    "JOINT_NAME_MISMATCH",
                    slot_loc,
                    (
                        f"Joint name mismatch at {slot_loc}: got {_safe_int_repr(raw_joint_name)}, "
                        f"expected canonical {spec.joint_name!r}."
                    ),
                )

        if slot in seen_slots:
            _add_issue(
                issues,
                "ERROR",
                "DUPLICATE_JOINT_SLOT",
                slot_loc,
                f"Duplicate assignment for {slot_loc}.",
            )
        seen_slots.add(slot)

        # Servo bus ID uniqueness and mapping check (1..6 per arm bus)
        servo_id = entry.get("servo_id")
        if not isinstance(servo_id, int) or isinstance(servo_id, bool) or not (1 <= servo_id <= 6):
            _add_issue(
                issues,
                "ERROR",
                "INVALID_SERVO_ID",
                slot_loc,
                f"Invalid servo_id {_safe_int_repr(servo_id)}; each arm bus must assign integer IDs 1..6.",
            )
        else:
            if servo_id in seen_ids_by_arm[arm]:
                prev_joint = seen_ids_by_arm[arm][servo_id]
                _add_issue(
                    issues,
                    "ERROR",
                    "DUPLICATE_SERVO_ID",
                    slot_loc,
                    (
                        f"Bus collision on {arm} arm: servo_id={_safe_int_repr(servo_id)} already used by "
                        f"{arm}.J{prev_joint}. Program servos 1-at-a-time (factory default is ID 1)."
                    ),
                )
            else:
                seen_ids_by_arm[arm][servo_id] = joint_idx

            if servo_id != spec.servo_id:
                _add_issue(
                    issues,
                    "ERROR",
                    "SERVO_ID_JOINT_MISMATCH",
                    slot_loc,
                    f"Expected bus servo_id={spec.servo_id} for {slot_loc}; got {_safe_int_repr(servo_id)}.",
                )

        # Variant traps + joint variant match
        variant = _check_variant_traps(issues, entry.get("variant"), slot_loc)
        observed_counts[variant] += 1

        if variant in VARIANT_SPECS and variant != spec.required_variant:
            actual_ratio = VARIANT_SPECS[variant]["gear_ratio"]
            _add_issue(
                issues,
                "ERROR",
                "WRONG_JOINT_VARIANT",
                slot_loc,
                (
                    f"Wrong variant at {slot_loc}: got {variant} ({actual_ratio}), "
                    f"expected {spec.required_variant} ({spec.gear_ratio})."
                ),
            )

        # Explicit gear ratio check if provided
        if "gear_ratio" in entry and entry["gear_ratio"] is not None:
            norm_ratio = normalize_gear_ratio(entry["gear_ratio"])
            if norm_ratio != spec.gear_ratio:
                _add_issue(
                    issues,
                    "ERROR",
                    "WRONG_GEAR_RATIO",
                    slot_loc,
                    (
                        f"Gear ratio mismatch at {slot_loc}: got {norm_ratio!r}, "
                        f"expected {spec.gear_ratio!r} ({spec.required_variant})."
                    ),
                )

        # Voltage check (must be explicitly declared as 7.4 V nominal; reject 12 V class and omitted/null)
        if "voltage_v" not in entry or entry["voltage_v"] is None:
            _add_issue(
                issues,
                "ERROR",
                "MISSING_SERVO_VOLTAGE",
                slot_loc,
                (
                    f"Missing servo nominal voltage (voltage_v) at {slot_loc}; "
                    "must explicitly declare 7.4 V (never assume voltage)."
                ),
            )
        else:
            raw_volts = entry["voltage_v"]
            if isinstance(raw_volts, bool):
                volts = -1.0
            else:
                try:
                    volts = float(raw_volts)
                except (TypeError, ValueError, OverflowError):
                    volts = -1.0
            if math.isfinite(volts) and math.isclose(volts, 12.0, abs_tol=0.5):
                _add_issue(
                    issues,
                    "ERROR",
                    "FORBIDDEN_12V_C047",
                    slot_loc,
                    f"12 V servo voltage ({volts} V) detected at {slot_loc}; must be 7.4 V nominal.",
                )
            elif not (
                math.isfinite(volts) and math.isclose(volts, spec.nominal_voltage_v, abs_tol=0.15)
            ):
                _add_issue(
                    issues,
                    "ERROR",
                    "WRONG_VOLTAGE",
                    slot_loc,
                    f"Servo nominal voltage is {_safe_int_repr(raw_volts)} V at {slot_loc}; must be 7.4 V.",
                )

    for spec in CANONICAL_JOINTS:
        if (spec.arm, spec.joint_idx) not in seen_slots:
            _add_issue(
                issues,
                "ERROR",
                "MISSING_JOINT_SLOT",
                f"{spec.arm}.J{spec.joint_idx} ({spec.joint_name})",
                (
                    f"Missing required joint {spec.arm}.J{spec.joint_idx} ({spec.joint_name}): "
                    f"needs {spec.part_number} ({spec.gear_ratio}, 7.4 V)."
                ),
            )

    return observed_counts


def _validate_counts(
    counts: dict[str, Any],
    issues: list[ValidationIssue],
) -> Counter[str]:
    """Validate purchase-cart / bin variant counts against 7x C001, 2x C044, 3x C046."""
    normalized: Counter[str] = Counter()
    for raw_key, raw_qty in counts.items():
        safe_key = _safe_int_repr(raw_key)
        loc = f"counts[{safe_key}]"
        if (
            not isinstance(raw_qty, int)
            or isinstance(raw_qty, bool)
            or raw_qty < 0
            or raw_qty > _MAX_SANE_COUNT
        ):
            _add_issue(
                issues,
                "ERROR",
                "INVALID_COUNT",
                loc,
                (
                    f"Count for {safe_key} must be an integer in 0..{_MAX_SANE_COUNT}; "
                    f"got {_safe_int_repr(raw_qty)}."
                ),
            )
            continue
        if raw_qty == 0:
            continue
        variant = _check_variant_traps(issues, raw_key, loc)
        normalized[variant] += raw_qty

    for variant, req_qty in REQUIRED_VARIANT_COUNTS.items():
        actual_qty = normalized.get(variant, 0)
        if actual_qty != req_qty:
            _add_issue(
                issues,
                "ERROR",
                "WRONG_VARIANT_COUNT",
                f"counts.{variant}",
                (
                    f"Expected exactly {req_qty}x STS3215-{variant} "
                    f"({VARIANT_SPECS[variant]['gear_ratio']}); found {actual_qty}."
                ),
            )

    return normalized


def validate_manifest(
    manifest: dict[str, Any],
    *,
    mode: str | None = None,
    skip_psu_voltage_check: bool = False,
) -> ValidationReport:
    """Validate an SO-101 inventory/assembly manifest against every hardware trap."""
    if not isinstance(skip_psu_voltage_check, bool):
        raise TypeError(
            f"skip_psu_voltage_check must be a bool, got {_safe_int_repr(skip_psu_voltage_check)}."
        )
    if not isinstance(manifest, dict):
        return ValidationReport(
            ok=False,
            issues=[
                ValidationIssue(
                    severity="ERROR",
                    code="INVALID_MANIFEST",
                    location="root",
                    message="Manifest must be a JSON object.",
                )
            ],
            summary={"mode": mode or "manifest"},
        )

    issues: list[ValidationIssue] = []
    _check_system_peripherals(manifest, issues, skip_psu_voltage_check=skip_psu_voltage_check)

    has_servos = "servos" in manifest and manifest["servos"] is not None
    has_counts = "counts" in manifest and manifest["counts"] is not None
    effective_mode = mode or ("manifest" if has_servos else "counts")

    if not has_servos and not has_counts:
        _add_issue(
            issues,
            "ERROR",
            "MISSING_SERVOS",
            "root",
            "Manifest must provide either 'servos' (12 joint assignments) or 'counts' (variant totals).",
        )
        observed_counts: Counter[str] = Counter()
    else:
        observed_counts = Counter()
        if has_servos:
            if not isinstance(manifest["servos"], list):
                _add_issue(
                    issues,
                    "ERROR",
                    "INVALID_SERVOS_LIST",
                    "servos",
                    "'servos' must be a list of joint assignment objects.",
                )
            else:
                observed_counts = _validate_joint_entries(manifest["servos"], issues)

        if has_counts:
            if not isinstance(manifest["counts"], dict):
                _add_issue(
                    issues,
                    "ERROR",
                    "INVALID_COUNTS_MAP",
                    "counts",
                    "'counts' must be a mapping of variant -> quantity.",
                )
            else:
                count_totals = _validate_counts(manifest["counts"], issues)
                if not has_servos:
                    observed_counts = count_totals
                elif count_totals != observed_counts:
                    _add_issue(
                        issues,
                        "ERROR",
                        "COUNTS_SERVOS_MISMATCH",
                        "counts",
                        f"'counts' ({dict(count_totals)}) does not match 'servos' totals ({dict(observed_counts)}).",
                    )

    ok = not any(issue.severity == "ERROR" for issue in issues)
    summary = {
        "mode": effective_mode,
        "revision": _sanitize_summary_value(manifest.get("revision", "SO-101")),
        "required_counts": dict(REQUIRED_VARIANT_COUNTS),
        "observed_counts": dict(observed_counts),
        "total_servos_observed": sum(observed_counts.values()),
        "driver_boards": _sanitize_summary_value(manifest.get("driver_boards", 0)),
        "power_supplies_5v": _sanitize_summary_value(manifest.get("power_supplies_5v", 0)),
        "usb_camera": _parse_has_camera(manifest.get("usb_camera", False)),
    }
    if "usb_data_cables" in manifest:
        summary["usb_data_cables"] = _sanitize_summary_value(manifest["usb_data_cables"])
    return ValidationReport(ok=ok, issues=issues, summary=summary)


_KNOWN_FEETECH_C_CODES: frozenset[str] = frozenset(VARIANT_SPECS) | frozenset(FORBIDDEN_VARIANTS)


def _parse_decimal_number(raw_num: str, *, allow_thousands: bool = False) -> float:
    """Parse US/EU decimal numbers (supporting ',', '·', and optional mA thousands groups)."""
    if (
        allow_thousands or raw_num.count(",") >= 2
    ) and re.fullmatch(r"[1-9]\d{0,2}(?:,\d{3})+", raw_num):
        return float(raw_num.replace(",", ""))
    return float(raw_num.replace(",", ".").replace("·", "."))


def _extract_preceding_list_numbers(
    clean: str,
    match_start: int,
    *,
    max_int_digits: int,
    allow_thousands: bool = False,
    is_voltage: bool = False,
) -> list[str]:
    """Walk backwards from a unit-bearing rating to collect all bare numbers in a shared-unit list."""
    members: list[str] = []
    cursor = match_start
    for _ in range(16):
        prefix = clean[:cursor]
        tail_m = _ELEC_LIST_TAIL_RE.search(prefix)
        if tail_m is None:
            break
        num_raw = tail_m.group("num")
        sep_raw = tail_m.group("sep")
        num_start = tail_m.start("num")
        lead = clean[:num_start]
        # Reject numbers glued directly to letters/digits/units (e.g. '5V', '1080p', '2x', '5.5x2.1mm').
        if lead and (lead[-1].isalnum() or lead[-1] in ".,·"):
            break
        if _ELEC_LIST_COUNT_PREFIX_RE.search(lead):
            break
        if _ELEC_LIST_ID_PREFIX_RE.search(lead) and _ELEC_LIST_HEADER_SEP_RE.match(sep_raw) is not None:
            is_currency = lead.rstrip().endswith("$")
            num_val = _parse_decimal_number(num_raw, allow_thousands=allow_thousands)
            is_std_rail = is_voltage and any(
                math.isclose(num_val, rail, abs_tol=0.05) for rail in _STANDARD_RAIL_VOLTS
            )
            if is_currency or not is_std_rail:
                break
        int_part = num_raw.split(".", 1)[0].split(",", 1)[0].split("·", 1)[0]
        if allow_thousands and re.fullmatch(r"[1-9]\d{0,2}(?:,\d{3})+", num_raw):
            pass
        elif len(int_part) > max_int_digits or (len(int_part) > 1 and int_part.startswith("0")):
            break
        members.append(num_raw)
        cursor = num_start
    members.reverse()
    return members


def _extract_volts(text: str, *, allow_ambiguous_12v_sku: bool = True) -> list[float]:
    """Extract voltage ratings in volts (propagating trailing V across arbitrary shared-unit lists)."""
    clean = _strip_non_electrical_tokens(
        _collapse_ws(text),
        allow_ambiguous_12v_sku=allow_ambiguous_12v_sku,
    )
    out: list[float] = []
    for match in _VOLT_RE.finditer(clean):
        val_raw = match.group(1) or match.group(2)
        for prev_raw in _extract_preceding_list_numbers(
            clean, match.start(), max_int_digits=3, is_voltage=True
        ):
            out.append(_parse_decimal_number(prev_raw))
        out.append(_parse_decimal_number(val_raw))
    return out


def _find_ac_output(text: str) -> str | None:
    """Return the offending AC-output token; evaluate explicit DC output BEFORE negated-voltage stripping."""
    pre_neg = _strip_non_electrical_tokens(_strip_ac_mains_voltages(_collapse_ws(text)))
    low_pre = pre_neg.lower()
    if "ac" not in low_pre and "~" not in pre_neg and "alternating" not in low_pre:
        return None
    has_dc = _has_explicit_dc_output(pre_neg)
    clean = _strip_negated_voltages(pre_neg)
    neutralized = _AC_BENIGN_ALWAYS_RE.sub(" ", clean)
    low_neut = neutralized.lower()
    if "ac" not in low_neut and "~" not in neutralized and "alternating" not in low_neut:
        return None
    if (dual_hit := _AC_DUAL_DC_AC_RE.search(neutralized)) is not None:
        return dual_hit.group(0)
    if (glued_hit := _AC_GLUED_VOLT_RE.search(neutralized)) is not None:
        return glued_hit.group(0)
    if has_dc:
        neutralized = _AC_BENIGN_WITH_DC_RE.sub(" ", neutralized)
    match = _AC_STANDALONE_TOKEN_RE.search(neutralized)
    return match.group(0) if match is not None else None


def _extract_output_watts(text: str) -> list[float]:
    """Extract rated output wattage in watts (propagating shared-unit lists like '10/25W')."""
    clean = _STANDBY_WATT_RE.sub(
        " {} ",
        _NEGATED_WATT_RE.sub(" {} ", _normalize_electrical_text(_collapse_ws(text))),
    )
    out: list[float] = []
    for match in _WATT_RE.finditer(clean):
        val_raw = match.group(1)
        unit_low = match.group(2).lower()
        is_mw = unit_low == "mw"
        is_kw = unit_low == "kw"
        for prev_raw in _extract_preceding_list_numbers(
            clean,
            match.start(),
            max_int_digits=6 if is_mw else 4,
            allow_thousands=is_mw,
        ):
            prev_val = _parse_decimal_number(prev_raw, allow_thousands=is_mw)
            out.append(prev_val / 1000.0 if is_mw else (prev_val * 1000.0 if is_kw else prev_val))
        val = _parse_decimal_number(val_raw, allow_thousands=is_mw)
        out.append(val / 1000.0 if is_mw else (val * 1000.0 if is_kw else val))
    return out


def _extract_amps(text: str) -> list[float]:
    """Extract current ratings in amperes (propagating trailing mA/A across arbitrary shared-unit lists)."""
    clean = _normalize_electrical_text(_collapse_ws(text))
    out: list[float] = []
    for match in _AMP_RE.finditer(clean):
        val_raw = match.group(1)
        is_ma = match.group(2).lower() == "ma"
        for prev_raw in _extract_preceding_list_numbers(
            clean,
            match.start(),
            max_int_digits=5 if is_ma else 2,
            allow_thousands=is_ma,
        ):
            prev_val = _parse_decimal_number(prev_raw, allow_thousands=is_ma)
            out.append(prev_val / 1000.0 if is_ma else prev_val)
        val = _parse_decimal_number(val_raw, allow_thousands=is_ma)
        out.append(val / 1000.0 if is_ma else val)
    return out


def _strip_non_output_amp_suffix(text: str) -> str:
    """Strip non-output suffix amps while preserving voltage-paired supply descriptors."""

    def _repl(match: re.Match[str]) -> str:
        if match.group("conn") is not None:
            before = text[: match.start()]
            v_match = _VOLT_END_RE.search(before)
            if v_match is not None:
                lead = before[: v_match.start()]
                v_text = v_match.group(0)
                has_earlier_psu = bool(
                    _extract_volts(lead) and _EARLIER_PSU_NOUN_RE.search(lead)
                )
                in_open_bracket = bool(
                    _ACCESSORY_OPEN_BRACKET_END_RE.search(lead)
                    and ")" not in v_text
                    and "]" not in v_text
                )
                if (
                    not _ACCESSORY_PREP_END_RE.search(lead)
                    and not _ACCESSORY_CLAUSE_PUNCT_END_RE.search(lead)
                    and not in_open_bracket
                    and not has_earlier_psu
                ):
                    return match.group(0)
        return " {} "

    return _NON_OUTPUT_AMP_SUFFIX_RE.sub(_repl, text)


def _match_per_port_amps(stripped: str) -> list[float]:
    amps: list[float] = []
    for pattern in (_PER_PORT_BEFORE_RE, _PER_PORT_AFTER_RE):
        for match in pattern.finditer(stripped):
            if _PER_PORT_TRAILING_NON_OUTPUT_RE.match(stripped[match.end() :]):
                continue
            for val in _extract_amps(match.group("amp")):
                if val not in amps:
                    amps.append(val)
    return amps


def _extract_per_port_amps(text: str) -> list[float]:
    """Extract continuous current ratings explicitly tied to a single/per-port qualifier."""
    prefix_first = _match_per_port_amps(
        _strip_non_output_amp_suffix(_NON_OUTPUT_AMP_PREFIX_PER_PORT_RE.sub(" {} ", text))
    )
    suffix_first = _match_per_port_amps(
        _NON_OUTPUT_AMP_PREFIX_PER_PORT_RE.sub(" {} ", _strip_non_output_amp_suffix(text))
    )
    if not prefix_first or not suffix_first:
        return []
    if prefix_first == suffix_first:
        return prefix_first
    return prefix_first + [a for a in suffix_first if a not in prefix_first]


def _extract_regular_output_amps(clean: str) -> list[float]:
    """Extract non-multiport output currents using both prefix-first and suffix-first stripping."""
    prefix_first = _extract_amps(
        _strip_non_output_amp_suffix(_NON_OUTPUT_AMP_PREFIX_RE.sub(" {} ", clean))
    )
    suffix_first = _extract_amps(
        _NON_OUTPUT_AMP_PREFIX_RE.sub(" {} ", _strip_non_output_amp_suffix(clean))
    )
    if not prefix_first or not suffix_first:
        return []
    if prefix_first == suffix_first:
        return prefix_first
    return prefix_first + [a for a in suffix_first if a not in prefix_first]


def _extract_output_amps(text: str) -> list[float]:
    """Extract continuous DC output current ratings in amperes, stripping non-output qualifiers."""
    clean = _NEGATED_AMP_RE.sub(" {} ", _normalize_electrical_text(_collapse_ws(text)))
    if not _AMP_RE.search(clean):
        return []
    # Multi-port / multi-output / dual-rail supplies (e.g. "Dual USB 5V 6A Power Supply", "GaN 3-Port
    # Charger 5V 6A", "USB-A + USB-C 5V 6A", "Dual-Rail 5V 6A") quote aggregate shared current
    # across ports rather than a guaranteed single 5 V / >=5 A continuous servo rail.
    # Require explicit simultaneous per-port ratings AND intersect any lower continuous/derated
    # current caveats appearing elsewhere in the description.
    if _SHARED_MULTIPORT_RE.search(clean):
        per_port = _extract_per_port_amps(clean)
        if not per_port:
            return []
        regular = _extract_regular_output_amps(clean)
        combined = list(per_port)
        for amp in regular:
            if amp not in combined:
                combined.append(amp)
        return combined
    # Evaluate BOTH qualifier-before-number first ("4A Peak 6A" -> 4A) AND number-before-qualifier
    # first ("6A peak 4A continuous" -> 4A), using non-bridging " | " separators so stripping an
    # adjacent non-output clause never glues a continuous amp onto a trailing qualifier.
    return _extract_regular_output_amps(clean)


def _strip_pure_compat_clauses(text: str) -> str:
    """Strip pure servo-compatibility clauses unless immediately followed by a bundle/quantity cue."""

    def _repl(match: re.Match[str]) -> str:
        if _COMPAT_FOLLOWED_BY_BUNDLE_RE.match(text[match.end() :]):
            return match.group(0)
        return " "

    return _SERVO_COMPAT_CLAUSE_RE.sub(_repl, text)


def _has_servo_token(text: str, *, allow_any_c_code: bool = False) -> bool:
    """Return True iff text contains an explicit Feetech/SO-101 servo model, SKU, or variant token."""
    if not text:
        return False
    norm_text = _normalize_unicode_text(text)
    upper = norm_text.upper()
    c_codes = set(_C_CODE_RE.findall(upper)) | _find_forbidden_variants(upper)
    if (
        (c_codes & _KNOWN_FEETECH_C_CODES)
        or _ACTUATOR_VARIANT_SKU_RE.search(norm_text)
        or _SERVO_CONTENT_RE.search(norm_text)
    ):
        return True
    return bool(
        c_codes and (allow_any_c_code or re.search(r"\b(?:FEETECH|STS\d*|SCS\d*)\b", upper))
    )


def _pn_has_servo_token(part_number: str, *, allow_any_c_code: bool = False) -> bool:
    """Scan part_number (including bundled SKU segments joined by +/&/;/|//) for servo tokens."""
    clean_pn = _collapse_ws(part_number)
    if not clean_pn:
        return False
    for seg in re.split(r"[+&;|/]", clean_pn):
        seg_clean = seg.strip()
        if not seg_clean or _SERVO_NON_ACTUATOR_PN_RE.search(seg_clean):
            continue
        if _has_servo_token(seg_clean, allow_any_c_code=allow_any_c_code):
            return True
    return False


def _has_bundled_servo_content(item: str, part_number: str) -> bool:
    """Return True iff item or part_number names a servo outside pure compatibility clauses."""
    clean_item = _normalize_unicode_text(_collapse_ws(item))
    clean_pn = _normalize_unicode_text(_collapse_ws(part_number))
    item_no_compat = _strip_pure_compat_clauses(clean_item)
    is_bus_servo_board = bool(
        _DRIVER_BOARD_PART_RE.search(f"{clean_pn} {clean_item}")
        or _DRIVER_BOARD_NAME_PHRASE_RE.search(clean_item)
    )
    if _has_servo_token(item_no_compat, allow_any_c_code=is_bus_servo_board) or (
        _BUNDLED_GENERIC_SERVO_RE.search(item_no_compat) is not None
    ):
        return True
    return _pn_has_servo_token(clean_pn, allow_any_c_code=is_bus_servo_board)


def _is_driver_board_row(item: str, part_number: str) -> bool:
    """Match Waveshare WS-25514 or explicit UART servo driver boards without counting cables/PSUs/kits."""
    clean_item = _normalize_unicode_text(_collapse_ws(item))
    clean_pn = _normalize_unicode_text(_collapse_ws(part_number))
    combined = f"{clean_pn} {clean_item}".strip()
    low = combined.lower()
    if any(excl in low for excl in _DRIVER_BOARD_EXCLUDE):
        return False
    pn_upper = clean_pn.upper()
    is_ws_part = bool(
        pn_upper in _DRIVER_BOARD_PARTS
        or any(code in pn_upper for code in _DRIVER_BOARD_PARTS)
        or _DRIVER_BOARD_PART_RE.search(combined)
    )
    if not is_ws_part and not (
        ("servo" in low or "bus" in low) and any(kw in low for kw in _DRIVER_BOARD_PHRASES)
    ):
        return False
    clean_volts = _strip_ac_mains_voltages(_strip_negated_voltages(combined))
    volts = _extract_volts(clean_volts, allow_ambiguous_12v_sku=False)
    amps = _extract_output_amps(clean_volts)
    has_non_logic_v = (
        _find_ac_output(combined) is not None
        or any(
            not (math.isclose(v, 5.0, abs_tol=0.25) or math.isclose(v, 3.3, abs_tol=0.15))
            for v in volts
        )
    )
    has_psu_amps = any(a >= 3.0 for a in amps)
    # Never treat a servo, servo+controller kit, forbidden C047/C013 row, or PSU as a driver board,
    # while allowing pure compatibility text ("for STS3215 Servos", "(compatible with STS3215)").
    has_forbidden_variant = bool(_find_forbidden_variants(combined))
    if (
        has_forbidden_variant
        or _has_bundled_servo_content(clean_item, clean_pn)
        or has_non_logic_v
        or has_psu_amps
    ):
        return False
    has_explicit_va = bool(volts and amps)
    # Strip only Waveshare's own board-name ("Bus Servo Adapter (A)") and onboard-circuit phrase
    # ("Integrates Servo Power Supply And Control Circuit") before checking for bundled supplies/adapters.
    stripped_for_bundle = _DRIVER_INTEGRATED_SUPPLY_PHRASE_RE.sub("", combined)
    stripped_for_bundle = _DRIVER_BOARD_NAME_PHRASE_RE.sub("", stripped_for_bundle)
    if is_ws_part:
        return not (
            has_explicit_va
            or _DRIVER_PSU_KIT_RE.search(combined)
            or _PSU_CONTENT_RE.search(stripped_for_bundle)
            or _DRIVER_REMAINDER_PSU_RE.search(stripped_for_bundle)
        )
    return not (
        _PSU_CONTENT_RE.search(combined)
        or _DRIVER_PSU_KIT_RE.search(combined)
        or _DRIVER_REMAINDER_PSU_RE.search(stripped_for_bundle)
    )


def _is_servo_row(item: str, part_number: str) -> bool:
    """Detect actuator/servo rows by structural content analysis regardless of BOM category."""
    clean_item = _normalize_unicode_text(_collapse_ws(item))
    clean_pn = _normalize_unicode_text(_collapse_ws(part_number))
    if _is_driver_board_row(clean_item, clean_pn):
        return False
    is_bus_servo_board = bool(
        _DRIVER_BOARD_PART_RE.search(f"{clean_pn} {clean_item}")
        or _DRIVER_BOARD_NAME_PHRASE_RE.search(clean_item)
    )
    item_no_compat = _strip_pure_compat_clauses(clean_item)
    head_item = _SERVO_HEAD_SPLIT_RE.split(item_no_compat, maxsplit=1)[0].strip()
    head_acc_matches = list(_SERVO_NON_ACTUATOR_EXCLUDE_RE.finditer(head_item))
    if head_acc_matches:
        # An accessory-headed listing (e.g. "STS3215 25T Metal Servo Horn", "Waveshare Bus Servo
        # Adapter (A) for STS3215 Servos") is NOT a servo row UNLESS a non-compatibility servo
        # token or bundled-servo clause appears AFTER the accessory head noun (regardless of
        # delimiter: x 6, Kit:, |, +, ;, -, /, w., (), [], and) OR inside a bundled part_number.
        head_start = item_no_compat.find(head_item)
        tail_offset = max(head_start, 0) + head_acc_matches[-1].end()
        tail_after_acc = item_no_compat[tail_offset:]
        if _has_servo_token(tail_after_acc, allow_any_c_code=is_bus_servo_board) or (
            _BUNDLED_GENERIC_SERVO_RE.search(tail_after_acc) is not None
        ):
            return True
        return _pn_has_servo_token(clean_pn, allow_any_c_code=is_bus_servo_board)

    # Primary subject in `item` is not an accessory: explicit servo token or "servo" wins cleanly.
    if _has_servo_token(head_item, allow_any_c_code=is_bus_servo_board) or re.search(
        r"\bservos?\b", head_item, re.IGNORECASE
    ):
        return True
    if _has_servo_token(item_no_compat, allow_any_c_code=is_bus_servo_board) or (
        _BUNDLED_GENERIC_SERVO_RE.search(item_no_compat) is not None
    ):
        return True

    # Fall back to `part_number` (skipping non-actuator accessory prefixes like HORN-/BRK-/CAB-).
    if _pn_has_servo_token(clean_pn, allow_any_c_code=is_bus_servo_board):
        return True
    if not _SERVO_NON_ACTUATOR_PN_RE.search(clean_pn.upper()):
        return bool(re.search(r"\bservos?\b", clean_pn, re.IGNORECASE))
    return False


def _check_usbc_endpoints(raw_text: str) -> bool:
    """Verify every endpoint connector and terminal qualifier in a cable description names a USB endpoint."""
    low = raw_text.lower()
    for match in _USB_ENDPOINT_CONNECTOR_RE.finditer(low):
        conn = match.group(0).lower()
        lhs_low = low[: match.start()]
        rhs_raw = raw_text[match.end() :].lstrip(" -")
        rhs_low = low[match.end() :].lstrip(" -")
        # Exempt "up to <rating>" (e.g. "up to 100W", "up to 20V"), never "up to <non-USB>".
        if conn == "to" and re.search(r"\bup\s+$", lhs_low) and _USB_UP_TO_RATING_RE.search(rhs_low):
            continue
        if conn == "into":
            return False
        if _USB_ENDPOINT_FULL_START_RE.search(rhs_low):
            continue
        # Shorthand endpoint "A" or "C" ONLY directly after a USB LHS (e.g. "USB-C to A Male",
        # "USB-C Male to C Male", "Type-C to C Male", "USB-C to C Right Angle 20V"). Never English "to a <noun>".
        m_short = re.match(r"^([ac])\b(.*)$", rhs_low)
        if m_short and _USB_ENDPOINT_LHS_USB_RE.search(lhs_low):
            ep_char_orig = rhs_raw[0] if rhs_raw else ""
            after_short = m_short.group(2)
            # Explicit gender/connector qualifier ("to a male", "to c female", "to A connector")
            if re.match(r"^\s+(?:male|female|connectors?)\b", after_short):
                continue
            # End-of-token / punctuation / cable spec / allowlisted cable modifier:
            # allow 'c' or uppercase 'A' (never lowercase article 'a <word>').
            if ep_char_orig != "a" or not after_short or after_short[0] in ",;)":
                if re.match(
                    rf"^(?:\s*$|\s*[,;)]|\s+{_DEC_NUM}(?:\s*(?:v|w|a|m|cm|mm|ft|gbps|mbps)\b)?)",
                    after_short,
                ):
                    continue
                m_word = re.match(r"^\s+([a-z0-9]+)\b", after_short)
                if m_word and m_word.group(1) in _PASSIVE_USBC_SHORTHAND_MODIFIERS:
                    continue
        return False

    for match in _USB_TERMINAL_WORD_RE.finditer(low):
        lhs = low[: match.start()]
        word = match.group(0)
        prefix_re = (
            _USB_CONNECTOR_PREFIX_RE
            if word.startswith(("connector", "port"))
            else _USB_ENDPOINT_PREFIX_RE
        )
        if not prefix_re.search(lhs):
            return False
    return True


def _diagnose_passive_usb_data_cable(item: str, part_number: str) -> str | None:
    """Return None iff (item, part_number) is a valid passive USB-C data cable, else the offending token."""
    item = _collapse_ws(item).translate(_UNICODE_DASH_TRANS)
    part_number = _collapse_ws(part_number).translate(_UNICODE_DASH_TRANS)
    combined = f"{part_number} {item}".strip()
    # Immediately fail closed on ANY non-ASCII letters, ideographs, or non-allowlisted symbols
    # (blocks CJK/Katakana/diacritic PD triggers while allowing benign typography like –—×·°→).
    for ch in combined:
        if ord(ch) > 0x7F and ch not in _PASSIVE_USBC_ALLOWED_NON_ASCII:
            return f"non-ASCII character {ch!r}"
    if (neg_hit := _NEGATED_DATA_RE.search(combined)) is not None:
        return neg_hit.group(0)
    if (psu_hit := _PSU_CONTENT_RE.search(combined)) is not None:
        return psu_hit.group(0)
    if (barrel_hit := _find_barrel_or_dim_hazard(combined)) is not None:
        return barrel_hit
    if (shared_hit := _PASSIVE_USBC_SHARED_HAZARD_RE.search(item)) is not None:
        return shared_hit.group(0)
    if part_number and (pn_hit := _PASSIVE_USBC_PN_FORBIDDEN_RE.search(part_number)) is not None:
        return pn_hit.group(0)
    item_low = item.lower()
    has_usbc = bool(
        re.search(
            r"\b(?:usb[-\s]?(?:type[-\s]?)?c|type[-\s]?c|usb4|thunderbolt\s*[345]|tb[345])\b",
            item_low,
        )
    )
    has_cable = bool(re.search(r"\b(?:cables?|cords?)\b", item_low))
    has_data = bool(re.search(r"\bdata\b", item_low))
    if not (has_usbc and has_cable and has_data):
        return "missing explicit USB-C data-capable cable specification"
    # Enforce minimum physical cable length bounds across ALL metric and imperial units
    # (>= 50 mm, >= 5 cm, >= 0.05 m, >= 4 in, >= 0.16 ft) to reject barrel/jack dimensions.
    for mm_raw in _USB_MM_LEN_RE.findall(combined):
        if _parse_decimal_number(mm_raw) < 50.0:
            return f"{mm_raw}mm (< 50 mm minimum cable length)"
    for cm_raw in _USB_CM_LEN_RE.findall(combined):
        if _parse_decimal_number(cm_raw) < 5.0:
            return f"{cm_raw}cm (< 5 cm minimum cable length)"
    for m_raw in _USB_M_LEN_RE.findall(combined):
        if _parse_decimal_number(m_raw) < 0.05:
            return f"{m_raw}m (< 0.05 m minimum cable length)"
    for in_raw in _USB_IN_LEN_RE.findall(combined):
        if _parse_decimal_number(in_raw) < 4.0:
            return f"{in_raw}in (< 4 in minimum cable length)"
    for ft_raw in _USB_FT_LEN_RE.findall(combined):
        if _parse_decimal_number(ft_raw) < 0.16:
            return f"{ft_raw}ft (< 0.16 ft minimum cable length)"
    if not _check_usbc_endpoints(item):
        return "non-USB cable endpoint"
    if part_number and not _check_usbc_endpoints(part_number):
        return f"non-USB part_number endpoint ({part_number})"
    # Only standard passive USB-C E-Marker cable voltages (5 V, 20 V, 48 V EPR) are tolerated.
    clean_volts = _strip_ac_mains_voltages(_strip_negated_voltages(combined))
    volts = _extract_volts(clean_volts, allow_ambiguous_12v_sku=False)
    bad_volts = [
        v
        for v in volts
        if not any(math.isclose(v, allowed, abs_tol=0.25) for allowed in _PASSIVE_USBC_VOLTS_V)
    ]
    if bad_volts:
        return f"disallowed voltage {bad_volts} V"
    # Positive whole-text token allowlist: EVERY remaining word in `item` MUST belong to the closed
    # USB-cable vocabulary (so any unrecognized connector/hardware/active-serial word fails closed).
    item_rem = _USB_BOM_QTY_NOTE_RE.sub(" ", item)
    item_rem = _USB_SHORTHAND_PAIR_RE.sub(" ", item_rem)
    item_rem = _USB_STRUCTURED_SPEC_RE.sub(" ", item_rem)
    for tok in re.findall(r"[a-z0-9]+", item_rem.lower()):
        if tok not in _PASSIVE_USBC_ALLOWED_WORDS:
            return tok
    if part_number:
        if not re.fullmatch(r"[A-Za-z0-9._/-]+", part_number.strip()):
            return part_number
        pn_clean = _strip_ac_mains_voltages(_strip_negated_voltages(part_number))
        item_clean = _strip_ac_mains_voltages(_strip_negated_voltages(item))
        pn_hi_volts = [v for v in _extract_volts(pn_clean, allow_ambiguous_12v_sku=False) if v > 5.25]
        if pn_hi_volts:
            item_volts = _extract_volts(item_clean, allow_ambiguous_12v_sku=False)
            if not all(
                any(math.isclose(pv, iv, abs_tol=0.25) for iv in item_volts)
                for pv in pn_hi_volts
            ):
                return f"{part_number} (voltage not matched in item)"
    return None


def _is_passive_usb_data_cable(item: str, part_number: str) -> bool:
    """TRUE fail-closed Unicode-safe whole-text token allowlist for pure passive USB-C data cables."""
    return _diagnose_passive_usb_data_cable(item, part_number) is None


def _is_usbc_wiring_row(item: str, part_number: str, norm_url: str) -> bool:
    """Return True iff a row names USB-C / Type-C / USB4 / Thunderbolt in Unicode-normalized item, PN, or URL."""
    return bool(
        _USBC_ROW_NAME_RE.search(_normalize_unicode_text(item))
        or _USBC_ROW_NAME_RE.search(_normalize_unicode_text(part_number))
        or (norm_url and _USBC_ROW_NAME_RE.search(norm_url))
    )


def _has_head_usbc_cable_noun(item: str, part_number: str, norm_url: str) -> bool:
    """Return True iff a non-wiring row names an actual cable (exempting post-noun cable accessories)."""
    norm_item = _normalize_unicode_text(item)
    item_head = re.split(r"[\(\[]", norm_item, maxsplit=1)[0]
    for match in _USBC_CABLE_NOUN_RE.finditer(item_head):
        if _NON_CABLE_AFTER_NOUN_RE.match(item_head[match.end() :]) is None:
            return True
    norm_pn = _normalize_unicode_text(part_number)
    if norm_pn:
        for match in _USBC_CABLE_NOUN_RE.finditer(norm_pn):
            if _NON_CABLE_AFTER_NOUN_RE.match(norm_pn[match.end() :]) is None:
                return True
    if norm_url:
        for match in _USBC_CABLE_NOUN_RE.finditer(norm_url):
            if _NON_CABLE_AFTER_NOUN_RE.match(norm_url[match.end() :]) is None:
                return True
    return False


def _is_usbc_non_wiring_cable_or_hazard(
    item: str, part_number: str, raw_url: str, norm_url: str
) -> bool:
    """Detect USB-C cables, cords, leads, PD triggers, barrel leads, or non-data hazards in ANY BOM category."""
    norm_comb = _normalize_unicode_text(f"{part_number} {item}".strip())
    if _has_head_usbc_cable_noun(item, part_number, norm_url):
        return True
    if _PASSIVE_USBC_SHARED_HAZARD_RE.search(norm_comb) or (
        norm_url and _PASSIVE_USBC_SHARED_HAZARD_RE.search(norm_url)
    ):
        return True
    if _NEGATED_DATA_RE.search(norm_comb) or (
        norm_url and _NEGATED_DATA_RE.search(re.sub(r"[-/_]+", " ", norm_url))
    ):
        return True
    if _USB_EXPLICIT_BARREL_RE.search(norm_comb):
        return True
    decoded_url = _decode_url_for_scan(raw_url) if raw_url else ""
    return bool(decoded_url and _USB_EXPLICIT_BARREL_RE.search(decoded_url))


def _find_psu_pd_trigger_hazard(
    item: str,
    part_number: str,
    raw_url: str,
    norm_url: str,
    *,
    check_usbc_cable_noun: bool = True,
    reject_usbc_pd_supply: bool = False,
) -> str | None:
    """Detect active USB-C PD triggers, decoys, spoofers, un-negotiated USB-C/PD/QC/PPS supplies, or barrel/cable hazards."""
    norm_comb = _strip_negated_pd_triggers(
        _normalize_unicode_text(f"{part_number} {item}".strip())
    )
    url_no_neg = _strip_negated_pd_triggers(norm_url) if norm_url else ""
    decoded_url = _decode_url_for_scan(raw_url) if raw_url else ""
    decoded_url_no_neg = _strip_negated_pd_triggers(decoded_url) if decoded_url else ""

    if (hit := _USB_PD_TRIGGER_HAZARD_RE.search(norm_comb)) is not None:
        return hit.group(0)
    if url_no_neg and (url_hit := _USB_PD_TRIGGER_HAZARD_RE.search(url_no_neg)) is not None:
        return url_hit.group(0)

    if reject_usbc_pd_supply:
        if (proto_hit := _PSU_USBC_OR_FASTCHARGE_RE.search(norm_comb)) is not None:
            return proto_hit.group(0)
        if url_no_neg and (url_proto := _PSU_USBC_OR_FASTCHARGE_RE.search(url_no_neg)) is not None:
            return url_proto.group(0)

    has_usbc = bool(
        _USBC_ROW_NAME_RE.search(norm_comb)
        or (url_no_neg and _USBC_ROW_NAME_RE.search(url_no_neg))
    )
    if has_usbc:
        if check_usbc_cable_noun:
            if (cable_hit := _USBC_CABLE_NOUN_RE.search(norm_comb)) is not None:
                return cable_hit.group(0)
            if url_no_neg and (url_cable := _USBC_CABLE_NOUN_RE.search(url_no_neg)) is not None:
                return url_cable.group(0)
        if (sink_hit := _USBC_SINK_TOKEN_RE.search(norm_comb)) is not None:
            return sink_hit.group(0)
        if url_no_neg and (url_sink := _USBC_SINK_TOKEN_RE.search(url_no_neg)) is not None:
            return url_sink.group(0)

    has_any_usb = has_usbc or bool(
        _USB_GENERIC_TOKEN_RE.search(norm_comb)
        or (decoded_url_no_neg and _USB_GENERIC_TOKEN_RE.search(decoded_url_no_neg))
    )
    if has_any_usb:
        if (barrel_hit := _USB_EXPLICIT_BARREL_RE.search(norm_comb)) is not None:
            return barrel_hit.group(0)
        if (
            decoded_url_no_neg
            and (url_barrel := _USB_EXPLICIT_BARREL_RE.search(decoded_url_no_neg)) is not None
        ):
            return url_barrel.group(0)
    return None


def _is_passive_wiring_accessory(item: str, part_number: str) -> bool:
    """Detect passive cables/splitters/cords/fuses that are not active AC/DC power supplies."""
    combined = f"{part_number} {item}".strip()
    if _PSU_CONTENT_RE.search(_normalize_unicode_text(combined)):
        return False
    if _is_passive_usb_data_cable(item, part_number):
        return True
    low = _normalize_unicode_text(combined).lower()
    return any(excl in low for excl in _PSU_PASSIVE_ACCESSORY_EXCLUDE)


def _is_psu_row(item: str, part_number: str) -> bool:
    """Detect power-supply/brick rows by content regardless of BOM category."""
    if _is_driver_board_row(item, part_number) or _is_servo_row(item, part_number):
        return False
    combined = f"{part_number} {item}".strip()
    norm_combined = _normalize_unicode_text(combined)
    if _PSU_CONTENT_RE.search(norm_combined) or _PSU_EXTRA_ADAPTER_RE.search(norm_combined):
        return True
    if _is_passive_wiring_accessory(item, part_number):
        return False
    clean = _strip_non_electrical_tokens(
        _strip_ac_mains_voltages(_strip_negated_voltages(norm_combined))
    )
    if _VOLT_RE.search(clean) and _extract_amps(clean):
        return True
    low = norm_combined.lower()
    return bool(
        _VOLT_RE.search(clean) and not any(excl in low for excl in _PSU_BARE_VOLT_EXCLUDE)
    )


def _check_forbidden_variants_on_row(
    issues: list[ValidationIssue],
    combined_upper: str,
    row_id: str,
    category: str,
    row_loc: str,
    *,
    url: str = "",
) -> bool:
    """Flag any forbidden C047/C013 variant code uniformly across BOM rows and URLs."""
    forbidden_found = _find_forbidden_variants(combined_upper) | _find_forbidden_variants_in_url(url)
    if "C047" in forbidden_found:
        _add_issue(
            issues,
            "ERROR",
            "FORBIDDEN_12V_C047",
            row_loc,
            f"Forbidden 12 V C047 token found on row {row_id!r} ({category!r}).",
        )
    for forbidden_code in sorted(forbidden_found):
        if forbidden_code != "C047":
            _add_issue(
                issues,
                "ERROR",
                "FORBIDDEN_VARIANT",
                row_loc,
                f"Forbidden variant '{forbidden_code}' found on row {row_id!r} ({category!r}).",
            )
    return bool(forbidden_found)


def _extract_driver_board_identity(
    drv_text: str,
    clean_pn: str,
    raw_url: str,
    norm_drv_url: str,
) -> tuple[set[str], set[str]]:
    """Collect every revision letter and Waveshare SKU for positive-identity validation."""
    revs: set[str] = set()
    skus: set[str] = set()
    for src in (drv_text, norm_drv_url):
        if not src:
            continue
        rev_src = _DRIVER_REV_USB_STRIP_RE.sub(" ", src)
        for m in _DRIVER_BOARD_REV_RE.finditer(rev_src):
            rev = next((g for g in m.groups() if g is not None), None)
            if rev is not None:
                revs.add(rev.upper())
        skus.update(_WAVESHARE_SKU_RE.findall(src))

    has_ws_ctx = bool(
        "waveshare" in drv_text.lower()
        or _is_waveshare_host(raw_url)
        or _DRIVER_BOARD_NAME_PHRASE_RE.search(drv_text)
        or _DRIVER_BOARD_PART_RE.search(drv_text)
    )
    if has_ws_ctx:
        pn_stripped = clean_pn.strip()
        if re.fullmatch(r"\d{5}", pn_stripped):
            skus.add(pn_stripped)
        skus.update(_WAVESHARE_CTX_SKU_RE.findall(drv_text))
        if norm_drv_url and _is_waveshare_host(raw_url):
            skus.update(_WAVESHARE_URL_5DIGIT_SKU_RE.findall(norm_drv_url))
    return revs, skus


def validate_bom_csv(bom_path: Path) -> ValidationReport:
    """Validate an SO-101 bom.csv file for schema, servo variants, quantities, and peripherals."""
    counts: Counter[str] = Counter()
    variant_row_locs: dict[str, list[str]] = {}
    bom_issues: list[ValidationIssue] = []
    driver_boards = 0
    power_supplies_5v = 0
    usb_data_cables = 0
    seen_valid_5v_psu = False
    seen_bad_psu = False
    usb_camera = False

    with bom_path.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            raise ValueError("Empty BOM CSV: missing header row.")
        if tuple(reader.fieldnames) != EXPECTED_BOM_HEADERS:
            missing = [col for col in EXPECTED_BOM_HEADERS if col not in reader.fieldnames]
            unexpected = [col for col in reader.fieldnames if col not in EXPECTED_BOM_HEADERS]
            return ValidationReport(
                ok=False,
                issues=[
                    ValidationIssue(
                        severity="ERROR",
                        code="INVALID_BOM_HEADER",
                        location="header",
                        message=(
                            f"BOM CSV header does not match canonical 13-column schema "
                            f"(missing={missing}, unexpected={unexpected})."
                        ),
                    )
                ],
                summary={"mode": "bom", "revision": "SO-101"},
            )

        for row_num, row in enumerate(reader, start=2):
            if None in row or any(v is None for v in row.values()):
                _add_issue(
                    bom_issues,
                    "ERROR",
                    "INVALID_BOM_ROW",
                    f"bom.row[{row_num}]",
                    f"Row {row_num} does not have exactly {len(EXPECTED_BOM_HEADERS)} CSV columns.",
                )
                continue

            row_id = (row.get("id") or f"row_{row_num}").strip()
            row_loc = f"bom.row[{row_num}] ({row_id})"
            category = (row.get("category") or "").strip().lower()
            item = (row.get("item") or "").strip()
            part_number = (row.get("part_number") or "").strip()
            url = (row.get("url") or "").strip()
            raw_qty = (row.get("qty") or "").strip()

            if (
                len(item) > _MAX_BOM_FIELD_CHARS
                or len(part_number) > _MAX_BOM_FIELD_CHARS
                or len(url) > _MAX_BOM_URL_CHARS
            ):
                _add_issue(
                    bom_issues,
                    "ERROR",
                    "FIELD_TOO_LONG",
                    row_loc,
                    (
                        f"BOM row {row_id!r} exceeds maximum field length "
                        f"(item={len(item)}/{_MAX_BOM_FIELD_CHARS}, "
                        f"part_number={len(part_number)}/{_MAX_BOM_FIELD_CHARS}, "
                        f"url={len(url)}/{_MAX_BOM_URL_CHARS} chars)."
                    ),
                )
                continue
            if url and _has_excessive_url_encoding(url):
                _add_issue(
                    bom_issues,
                    "ERROR",
                    "EXCESSIVE_URL_ENCODING",
                    row_loc,
                    (
                        f"BOM row {row_id!r} URL failed to stabilize after 8 percent-decoding passes; "
                        "deeply nested percent-encoding is rejected fail-closed."
                    ),
                )
                continue

            if not re.fullmatch(r"[+-]?\d+(?:\.\d+)?", raw_qty):
                raise ValueError(f"Non-numeric or non-finite qty {raw_qty!r} at {row_loc}.")
            if not re.fullmatch(r"[1-9]\d*", raw_qty):
                _add_issue(
                    bom_issues,
                    "ERROR",
                    "INVALID_COUNT",
                    row_loc,
                    f"BOM qty must be a positive integer (no decimals, zero, or negative netting); got {raw_qty!r}.",
                )
                continue
            if len(raw_qty) > 6:
                _add_issue(
                    bom_issues,
                    "ERROR",
                    "INVALID_COUNT",
                    row_loc,
                    f"BOM qty must be in 1..{_MAX_SANE_COUNT}; got <int ({len(raw_qty)} digits)>.",
                )
                continue
            qty = int(raw_qty)
            if qty > _MAX_SANE_COUNT:
                _add_issue(
                    bom_issues,
                    "ERROR",
                    "INVALID_COUNT",
                    row_loc,
                    f"BOM qty must be in 1..{_MAX_SANE_COUNT}; got {qty}.",
                )
                continue

            if _is_driver_board_row(item, part_number):
                drv_text = _normalize_unicode_text(f"{part_number} {item}".strip())
                drv_clean_pn = _normalize_unicode_text(_collapse_ws(part_number))
                if (
                    non_ascii_hit := _find_suspicious_non_ascii(f"{part_number} {item}")
                    or _find_suspicious_url_chars(url)
                ) is not None:
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "SKU_VARIANT_CONFLICT",
                        row_loc,
                        (
                            f"Driver board row {row_id!r} contains suspicious non-ASCII character "
                            f"{non_ascii_hit} adjacent to a SKU/numeric token."
                        ),
                    )
                _check_forbidden_variants_on_row(
                    bom_issues,
                    f"{part_number} {item}".strip(),
                    row_id,
                    category,
                    row_loc,
                    url=url,
                )
                norm_drv_url = _normalize_url_for_scan(url)
                drv_pd_comb = _strip_negated_pd_triggers(drv_text)
                drv_pd_hit = _USB_PD_TRIGGER_HAZARD_RE.search(drv_pd_comb) or (
                    _USB_PD_TRIGGER_HAZARD_RE.search(_strip_negated_pd_triggers(norm_drv_url))
                    if norm_drv_url
                    else None
                )
                if drv_pd_hit is not None:
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "WRONG_PSU_VOLTAGE",
                        row_loc,
                        (
                            f"Driver board row {row_id!r} contains active USB PD trigger/sink token "
                            f"{drv_pd_hit.group(0)!r}; SO-101 requires fixed 5 V DC supplies."
                        ),
                    )
                drv_revs, drv_skus = _extract_driver_board_identity(
                    drv_text, drv_clean_pn, url, norm_drv_url
                )
                bad_ws_skus = sorted(drv_skus - {"25514"})
                if bad_ws_skus:
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "SKU_VARIANT_CONFLICT",
                        row_loc,
                        (
                            f"Driver board row {row_id!r} references conflicting Waveshare "
                            f"SKU WS-{bad_ws_skus[0]}; expected WS-25514."
                        ),
                    )
                bad_drv_revs = sorted(drv_revs - {"A"})
                if bad_drv_revs:
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "SKU_VARIANT_CONFLICT",
                        row_loc,
                        (
                            f"Driver board row {row_id!r} references conflicting Bus Servo Adapter "
                            f"revision ({bad_drv_revs[0]}); expected Bus Servo Adapter (A) / WS-25514."
                        ),
                    )
                drv_low = drv_text.lower()
                has_positive_drv_id = bool(
                    "25514" in drv_skus
                    or (
                        "A" in drv_revs
                        and (
                            "waveshare" in drv_low
                            or "bus servo adapter" in drv_low
                            or "servo bus adapter" in drv_low
                            or _is_waveshare_host(url)
                        )
                    )
                )
                incompat_drv_hit = _INCOMPATIBLE_DRIVER_BOARD_RE.search(drv_text) or (
                    _INCOMPATIBLE_DRIVER_BOARD_RE.search(norm_drv_url) if norm_drv_url else None
                )
                if incompat_drv_hit is not None or not has_positive_drv_id:
                    reason = (
                        f"incompatible controller/PWM board token {incompat_drv_hit.group(0)!r}"
                        if incompat_drv_hit is not None
                        else "missing positive Waveshare WS-25514 / Bus Servo Adapter (A) identity"
                    )
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "SKU_VARIANT_CONFLICT",
                        row_loc,
                        (
                            f"Driver board row {row_id!r} rejected ({reason}); "
                            "SO-101 requires Waveshare Bus Servo Adapter (A) / WS-25514."
                        ),
                    )
                else:
                    driver_boards += qty
                if norm_drv_url:
                    clean_drv_url = _strip_ac_mains_voltages(_strip_negated_voltages(norm_drv_url))
                    drv_url_volts = _extract_volts(clean_drv_url, allow_ambiguous_12v_sku=False)
                    drv_url_ac = _find_ac_output(norm_drv_url)
                    drv_url_bad_v = [
                        v
                        for v in drv_url_volts
                        if not (math.isclose(v, 5.0, abs_tol=0.25) or math.isclose(v, 3.3, abs_tol=0.15))
                    ]
                    if drv_url_bad_v:
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_PSU_VOLTAGE",
                            row_loc,
                            (
                                f"Driver board row {row_id!r} URL specifies non-5 V rating "
                                f"{drv_url_volts} V; SO-101 requires 5 V DC."
                            ),
                        )
                    elif drv_url_ac is not None:
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_PSU_VOLTAGE",
                            row_loc,
                            (
                                f"Driver board row {row_id!r} URL specifies AC rating {drv_url_ac!r}; "
                                "SO-101 requires 5 V DC."
                            ),
                        )
                if category != "electronics":
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "MISCATEGORIZED_ROW",
                        row_loc,
                        (
                            f"Driver board row {row_id!r} is filed under category {category!r}; "
                            "expected 'electronics'."
                        ),
                    )
            elif category == "actuators" or _is_servo_row(item, part_number):
                if category != "actuators":
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "MISCATEGORIZED_ROW",
                        row_loc,
                        (
                            f"Servo row {row_id!r} is filed under category {category!r}; "
                            "expected 'actuators'."
                        ),
                    )
                combined = f"{part_number} {item}".strip()
                if (
                    non_ascii_hit := _find_suspicious_non_ascii(combined)
                    or _find_suspicious_url_chars(url)
                ) is not None:
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "WRONG_SERVO_VOLTAGE",
                        row_loc,
                        (
                            f"Actuator row {row_id!r} contains suspicious non-ASCII character "
                            f"{non_ascii_hit} adjacent to a SKU/numeric token."
                        ),
                    )
                variant = normalize_variant(combined)
                counts[variant] += qty
                variant_row_locs.setdefault(variant, []).append(row_loc)
                url_forbidden = _find_forbidden_variants_in_url(url)
                if "C047" in url_forbidden and variant != "C047":
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "FORBIDDEN_12V_C047",
                        row_loc,
                        f"Forbidden 12 V C047 token found in URL on row {row_id!r} ({category!r}).",
                    )
                for forbidden_code in sorted(url_forbidden):
                    if forbidden_code != "C047" and variant != forbidden_code:
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "FORBIDDEN_VARIANT",
                            row_loc,
                            f"Forbidden variant '{forbidden_code}' found in URL on row {row_id!r} ({category!r}).",
                        )
                norm_act_url = _normalize_url_for_scan(url)
                if norm_act_url:
                    clean_act_url = _strip_non_electrical_tokens(
                        _strip_ac_mains_voltages(_strip_negated_voltages(norm_act_url)),
                        allow_ambiguous_12v_sku=False,
                    )
                    if _has_12v_rating(clean_act_url):
                        if "C047" not in url_forbidden and variant != "C047":
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "FORBIDDEN_12V_C047",
                                row_loc,
                                f"Forbidden 12 V token found in URL on actuator row {row_id!r}; "
                                "SO-101 requires 7.4 V nominal STS3215 servos (never 12 V C047).",
                            )
                    else:
                        act_url_for_volts = _ACTUATOR_7V4_RANGE_RE.sub(" 7.4V ", clean_act_url)
                        act_url_volts = _extract_volts(act_url_for_volts, allow_ambiguous_12v_sku=False)
                        act_url_ac = _find_ac_output(norm_act_url)
                        if act_url_ac is not None:
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "WRONG_SERVO_VOLTAGE",
                                row_loc,
                                (
                                    f"Actuator row {row_id!r} URL specifies AC rating {act_url_ac!r}; "
                                    "SO-101 requires 7.4 V nominal DC STS3215 servos."
                                ),
                            )
                        elif any(
                            not math.isclose(v, REQUIRED_SERVO_VOLTAGE_V, abs_tol=0.15)
                            for v in act_url_volts
                        ):
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "WRONG_SERVO_VOLTAGE",
                                row_loc,
                                (
                                    f"Actuator row {row_id!r} URL specifies non-7.4 V rating "
                                    f"{act_url_volts} V; SO-101 requires 7.4 V nominal STS3215 servos."
                                ),
                            )
                    if variant in VARIANT_SPECS:
                        url_codes = set(_C_CODE_RE.findall(norm_act_url)) & set(VARIANT_SPECS)
                        url_sku_variants = _extract_seeed_sku_variants(norm_act_url)
                        url_variants = url_codes | url_sku_variants
                        conflicting = sorted(v_code for v_code in url_variants if v_code != variant)
                        if conflicting:
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "SKU_VARIANT_CONFLICT",
                                row_loc,
                                (
                                    f"Actuator row {row_id!r} URL references variant/SKU "
                                    f"{conflicting}, contradicting row variant '{variant}'."
                                ),
                            )
                if variant != "C047":
                    clean_act = _strip_negated_voltages(combined)
                    act_volts = _extract_volts(clean_act, allow_ambiguous_12v_sku=False)
                    act_ac_output = _find_ac_output(combined)
                    if act_ac_output is not None:
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_SERVO_VOLTAGE",
                            row_loc,
                            (
                                f"Actuator row {row_id!r} specifies AC rating {act_ac_output!r}; "
                                "SO-101 requires 7.4 V nominal DC STS3215 servos."
                            ),
                        )
                    elif not act_volts:
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "MISSING_SERVO_VOLTAGE",
                            row_loc,
                            f"Actuator row {row_id!r} omits explicit voltage rating; must state 7.4 V.",
                        )
                    elif any(
                        not math.isclose(v, REQUIRED_SERVO_VOLTAGE_V, abs_tol=0.15)
                        for v in act_volts
                    ):
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_SERVO_VOLTAGE",
                            row_loc,
                            (
                                f"Actuator row {row_id!r} specifies non-7.4 V rating {act_volts} V; "
                                "SO-101 requires 7.4 V nominal STS3215 servos."
                            ),
                        )
                if variant in VARIANT_SPECS:
                    expected_ratio = VARIANT_SPECS[variant]["gear_ratio"]
                    ratios_found = _extract_gear_ratios(combined)
                    if any(r != expected_ratio for r in ratios_found):
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "GEAR_RATIO_MISMATCH",
                            row_loc,
                            (
                                f"Actuator row {row_id!r} states gear ratio {ratios_found}, "
                                f"contradicting {variant} ({expected_ratio})."
                            ),
                        )
            elif category == "power" or _is_psu_row(item, part_number):
                norm_pwr_meta = _normalize_unicode_text(f"{part_number} {item}".strip())
                is_passive_power_acc = category == "power" and (
                    _is_passive_wiring_accessory(item, part_number)
                    or (
                        _PSU_CONTENT_RE.search(norm_pwr_meta) is None
                        and _PSU_EXTRA_ADAPTER_RE.search(norm_pwr_meta) is None
                        and any(excl in norm_pwr_meta.lower() for excl in _PSU_BARE_VOLT_EXCLUDE)
                    )
                )
                if category != "power":
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "MISCATEGORIZED_ROW",
                        row_loc,
                        (
                            f"Power supply row {row_id!r} is filed under category {category!r}; "
                            "expected 'power'."
                        ),
                    )
                combined_power = (
                    f"[{part_number}] {item}" if part_number and item else (part_number or item)
                )
                row_bad = _check_forbidden_variants_on_row(
                    bom_issues,
                    combined_power,
                    row_id,
                    category,
                    row_loc,
                    url=url,
                )
                if (
                    non_ascii_hit := _find_suspicious_non_ascii(combined_power)
                    or _find_suspicious_url_chars(url)
                ) is not None:
                    row_bad = True
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "WRONG_PSU_VOLTAGE",
                        row_loc,
                        (
                            f"Power row {row_id!r} contains suspicious non-ASCII character "
                            f"{non_ascii_hit} adjacent to an electrical/numeric token."
                        ),
                    )
                clean_power = _strip_ac_mains_voltages(_strip_negated_voltages(combined_power))
                volts_found = _extract_volts(clean_power, allow_ambiguous_12v_sku=False)
                ac_output_hit = _find_ac_output(combined_power)
                non_5v_found = [v for v in volts_found if not math.isclose(v, 5.0, abs_tol=0.25)]
                amps_found = _extract_output_amps(clean_power)
                watts_found = _extract_output_watts(clean_power)
                norm_pwr_url = _normalize_url_for_scan(url)
                url_non_5v: list[float] = []
                url_ac_hit: str | None = None
                url_watts: list[float] = []
                if norm_pwr_url:
                    clean_pwr_url = _strip_ac_mains_voltages(_strip_negated_voltages(norm_pwr_url))
                    url_volts = _extract_volts(clean_pwr_url, allow_ambiguous_12v_sku=False)
                    url_non_5v = [v for v in url_volts if not math.isclose(v, 5.0, abs_tol=0.25)]
                    url_ac_hit = _find_ac_output(norm_pwr_url)
                    url_watts = _extract_output_watts(clean_pwr_url)
                if is_passive_power_acc:
                    pd_trigger_hit = _find_psu_pd_trigger_hazard(item, part_number, url, norm_pwr_url)
                    if non_5v_found or url_non_5v:
                        row_bad = True
                        bad_list = volts_found if non_5v_found else url_non_5v
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_PSU_VOLTAGE",
                            row_loc,
                            (
                                f"Power accessory row {row_id!r} specifies non-5 V rating {bad_list} V; "
                                "SO-101 requires 5 V DC (never 12 V or 24 V)."
                            ),
                        )
                    elif ac_output_hit is not None or url_ac_hit is not None:
                        row_bad = True
                        bad_ac = ac_output_hit if ac_output_hit is not None else url_ac_hit
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_PSU_VOLTAGE",
                            row_loc,
                            (
                                f"Power accessory row {row_id!r} specifies AC output {bad_ac!r}; "
                                "SO-101 requires 5 V DC (never AC or 12 V / 24 V)."
                            ),
                        )
                    elif pd_trigger_hit is not None:
                        row_bad = True
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_PSU_VOLTAGE",
                            row_loc,
                            (
                                f"Power accessory row {row_id!r} contains active USB-C PD trigger/cable token "
                                f"{pd_trigger_hit!r}; SO-101 requires dedicated fixed 5 V DC supplies."
                            ),
                        )
                    if row_bad:
                        seen_bad_psu = True
                    continue
                pd_trigger_hit = _find_psu_pd_trigger_hazard(
                    item, part_number, url, norm_pwr_url, reject_usbc_pd_supply=True
                )
                neg_dc_hit = _find_negated_dc_output(combined_power) or (
                    _find_negated_dc_output(norm_pwr_url) if norm_pwr_url else None
                )
                if non_5v_found or url_non_5v:
                    row_bad = True
                    bad_list = volts_found if non_5v_found else url_non_5v
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "WRONG_PSU_VOLTAGE",
                        row_loc,
                        (
                            f"Power supply row {row_id!r} specifies non-5 V rating {bad_list} V; "
                            "SO-101 requires 5 V DC (never 12 V or 24 V)."
                        ),
                    )
                elif ac_output_hit is not None or url_ac_hit is not None:
                    row_bad = True
                    bad_ac = ac_output_hit if ac_output_hit is not None else url_ac_hit
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "WRONG_PSU_VOLTAGE",
                        row_loc,
                        (
                            f"Power supply row {row_id!r} specifies AC output {bad_ac!r}; "
                            "SO-101 requires 5 V DC (never AC or 12 V / 24 V)."
                        ),
                    )
                elif neg_dc_hit is not None:
                    row_bad = True
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "WRONG_PSU_VOLTAGE",
                        row_loc,
                        (
                            f"Power supply row {row_id!r} negates DC output ({neg_dc_hit!r}); "
                            "SO-101 requires fixed 5 V DC output."
                        ),
                    )
                elif not volts_found:
                    row_bad = True
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "MISSING_PSU_VOLTAGE",
                        row_loc,
                        f"Power supply row {row_id!r} omits explicit voltage rating; must state 5 V.",
                    )
                if pd_trigger_hit is not None:
                    row_bad = True
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "WRONG_PSU_VOLTAGE",
                        row_loc,
                        (
                            f"Power supply row {row_id!r} contains active USB-C PD trigger/cable token "
                            f"{pd_trigger_hit!r}; SO-101 requires fixed 5 V / 5 A DC supplies (never PD triggers)."
                        ),
                    )
                if not amps_found:
                    row_bad = True
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "MISSING_PSU_CURRENT",
                        row_loc,
                        f"Power supply row {row_id!r} omits explicit current rating; must be >= {REQUIRED_PSU_MIN_AMPS:g} A.",
                    )
                elif min(amps_found) < REQUIRED_PSU_MIN_AMPS:
                    row_bad = True
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "INSUFFICIENT_PSU_CURRENT",
                        row_loc,
                        (
                            f"Power supply row {row_id!r} is rated {min(amps_found):g} A; "
                            f"SO-101 arms require >= {REQUIRED_PSU_MIN_AMPS:g} A per 5 V supply."
                        ),
                    )
                all_watts = watts_found + url_watts
                if all_watts:
                    psu_ref_v = max(volts_found) if (volts_found and not non_5v_found) else 5.0
                    min_watts = min(all_watts)
                    watt_amps = min_watts / psu_ref_v
                    if watt_amps < REQUIRED_PSU_MIN_AMPS - 1e-9:
                        row_bad = True
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "INSUFFICIENT_PSU_CURRENT",
                            row_loc,
                            (
                                f"Power supply row {row_id!r} wattage rating {min_watts:g} W at "
                                f"{psu_ref_v:g} V delivers only {watt_amps:.2f} A "
                                f"(< {REQUIRED_PSU_MIN_AMPS:g} A required)."
                            ),
                        )
                if row_bad:
                    seen_bad_psu = True
                else:
                    power_supplies_5v += qty
                    seen_valid_5v_psu = True
            else:
                if category == "vision" and qty >= 1:
                    usb_camera = True
                # Universal guardrail: catch stray forbidden C-codes or non-5V/non-logic ratings
                # even on wiring/accessory rows that do not trigger servo or PSU classification.
                combined_other = f"{part_number} {item}".strip()
                if (
                    non_ascii_hit := _find_suspicious_non_ascii(combined_other)
                    or _find_suspicious_url_chars(url)
                ) is not None:
                    _add_issue(
                        bom_issues,
                        "ERROR",
                        "WRONG_PSU_VOLTAGE",
                        row_loc,
                        (
                            f"Row {row_id!r} ({category!r}) contains suspicious non-ASCII character "
                            f"{non_ascii_hit} adjacent to a SKU/numeric token."
                        ),
                    )
                _check_forbidden_variants_on_row(
                    bom_issues,
                    combined_other,
                    row_id,
                    category,
                    row_loc,
                    url=url,
                )
                norm_other_url = _normalize_url_for_scan(url)
                is_usbc_named = _is_usbc_wiring_row(item, part_number, norm_other_url)
                is_usbc_check = is_usbc_named and (
                    category == "wiring"
                    or _is_usbc_non_wiring_cable_or_hazard(item, part_number, url, norm_other_url)
                )
                clean_other = _strip_ac_mains_voltages(_strip_negated_voltages(combined_other))
                item_other_volts = _extract_volts(
                    clean_other, allow_ambiguous_12v_sku=not is_usbc_check
                )
                item_other_ac = _find_ac_output(combined_other)
                url_other_volts: list[float] = []
                url_other_ac: str | None = None
                url_usb_active_hazard: str | None = None
                if norm_other_url:
                    clean_other_url = _strip_ac_mains_voltages(_strip_negated_voltages(norm_other_url))
                    url_other_volts = _extract_volts(
                        clean_other_url, allow_ambiguous_12v_sku=not is_usbc_check
                    )
                    url_other_ac = _find_ac_output(norm_other_url)
                    if is_usbc_check:
                        url_usb_active_hazard = _find_passive_usbc_url_hazard(url)
                if is_usbc_check:
                    # Unified inverted passive-USB-C validator across ALL BOM categories: EVERY
                    # USB-C wiring row or non-wiring USB-C cable/trigger/barrel row is validated
                    # monotonically across item + part_number + URL. Only verified passive cables
                    # filed under category == "wiring" count toward MISSING_USB_DATA_CABLE.
                    passive_reason = _diagnose_passive_usb_data_cable(item, part_number)
                    if passive_reason is None:
                        usb_url_bad_volts = [
                            v
                            for v in url_other_volts
                            if not any(
                                math.isclose(v, allowed, abs_tol=0.25)
                                for allowed in _PASSIVE_USBC_VOLTS_V
                            )
                        ]
                        row_usb_ok = True
                        if usb_url_bad_volts:
                            row_usb_ok = False
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "WRONG_PSU_VOLTAGE",
                                row_loc,
                                (
                                    f"Disallowed voltage rating {url_other_volts} V found in URL on USB-C cable "
                                    f"row {row_id!r} ({category!r}); passive USB-C data cables must not link "
                                    "12 V / 24 V or PD-trigger hardware."
                                ),
                            )
                        elif url_other_ac is not None or item_other_ac is not None:
                            row_usb_ok = False
                            bad_ac = url_other_ac if url_other_ac is not None else item_other_ac
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "WRONG_PSU_VOLTAGE",
                                row_loc,
                                (
                                    f"AC output rating {bad_ac!r} found on USB-C cable row {row_id!r} "
                                    f"({category!r}); SO-101 wiring rows must not introduce AC rails."
                                ),
                            )
                        elif url_usb_active_hazard is not None:
                            row_usb_ok = False
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "WRONG_PSU_VOLTAGE",
                                row_loc,
                                (
                                    f"Active power/trigger token {url_usb_active_hazard!r} found in URL "
                                    f"on USB-C data cable row {row_id!r}; must link a passive USB-C data cable."
                                ),
                            )
                        if category != "wiring":
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "MISCATEGORIZED_ROW",
                                row_loc,
                                (
                                    f"USB-C data cable row {row_id!r} is filed under category "
                                    f"{category!r}; expected 'wiring'."
                                ),
                            )
                        elif row_usb_ok:
                            usb_data_cables += qty
                    else:
                        other_volts = item_other_volts + url_other_volts
                        other_ac_output = item_other_ac if item_other_ac is not None else url_other_ac
                        other_bad_volts = [
                            v
                            for v in other_volts
                            if not (
                                math.isclose(v, 5.0, abs_tol=0.25) or math.isclose(v, 3.3, abs_tol=0.15)
                            )
                        ]
                        if other_bad_volts:
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "WRONG_PSU_VOLTAGE",
                                row_loc,
                                (
                                    f"Non-5 V voltage rating {other_volts} V found on row {row_id!r} "
                                    f"({category!r}); SO-101 power/accessory rows must not introduce 12 V / 24 V rails."
                                ),
                            )
                        elif other_ac_output is not None:
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "WRONG_PSU_VOLTAGE",
                                row_loc,
                                (
                                    f"AC output rating {other_ac_output!r} found on row {row_id!r} "
                                    f"({category!r}); SO-101 power/accessory rows must not introduce AC rails."
                                ),
                            )
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "NON_DATA_USB_CABLE",
                            row_loc,
                            (
                                f"USB-C row {row_id!r} ({category!r}) is not a verified passive data-capable "
                                f"USB-C cable (offending token: {passive_reason!r}); SO-101 requires "
                                "passive data-capable USB-C cables (never charge-only, barrel, serial, "
                                "or active PD trigger/sink leads)."
                            ),
                        )
                        if url_usb_active_hazard is not None:
                            _add_issue(
                                bom_issues,
                                "ERROR",
                                "WRONG_PSU_VOLTAGE",
                                row_loc,
                                (
                                    f"Active power/trigger token {url_usb_active_hazard!r} found in URL "
                                    f"on USB-C row {row_id!r}; must link a passive USB-C data cable."
                                ),
                            )
                else:
                    other_volts = item_other_volts + url_other_volts
                    other_ac_output = item_other_ac if item_other_ac is not None else url_other_ac
                    other_pd_hazard = _find_psu_pd_trigger_hazard(
                        item, part_number, url, norm_other_url, check_usbc_cable_noun=False
                    )
                    other_bad_volts = [
                        v
                        for v in other_volts
                        if not (math.isclose(v, 5.0, abs_tol=0.25) or math.isclose(v, 3.3, abs_tol=0.15))
                    ]
                    if other_bad_volts:
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_PSU_VOLTAGE",
                            row_loc,
                            (
                                f"Non-5 V voltage rating {other_volts} V found on row {row_id!r} "
                                f"({category!r}); SO-101 power/accessory rows must not introduce 12 V / 24 V rails."
                            ),
                        )
                    elif other_ac_output is not None:
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_PSU_VOLTAGE",
                            row_loc,
                            (
                                f"AC output rating {other_ac_output!r} found on row {row_id!r} "
                                f"({category!r}); SO-101 power/accessory rows must not introduce AC rails."
                            ),
                        )
                    elif other_pd_hazard is not None:
                        _add_issue(
                            bom_issues,
                            "ERROR",
                            "WRONG_PSU_VOLTAGE",
                            row_loc,
                            (
                                f"Active USB PD trigger/sink or USB-to-barrel hazard token "
                                f"{other_pd_hazard!r} found on row {row_id!r} ({category!r}); "
                                "SO-101 requires dedicated fixed 5 V DC supplies and passive USB-C data cables."
                            ),
                        )

    manifest: dict[str, Any] = {
        "revision": "SO-101",
        "counts": dict(counts),
        "driver_boards": driver_boards,
        "power_supplies_5v": power_supplies_5v,
        "usb_data_cables": usb_data_cables,
        "usb_camera": usb_camera,
    }
    if seen_valid_5v_psu:
        manifest["psu_voltage_v"] = 5.0

    report = validate_manifest(
        manifest,
        mode="bom",
        skip_psu_voltage_check=seen_bad_psu,
    )
    mapped_manifest_issues: list[ValidationIssue] = []
    for issue in report.issues:
        loc_m = re.fullmatch(r"counts\['(.+)'\]", issue.location)
        if loc_m is not None and loc_m.group(1) in variant_row_locs:
            for row_loc in variant_row_locs[loc_m.group(1)]:
                mapped_manifest_issues.append(
                    ValidationIssue(
                        severity=issue.severity,
                        code=issue.code,
                        location=row_loc,
                        message=issue.message,
                    )
                )
        else:
            mapped_manifest_issues.append(issue)
    all_issues = bom_issues + mapped_manifest_issues
    report.issues = all_issues
    report.ok = not any(i.severity == "ERROR" for i in all_issues)
    return report


def build_sample_manifest() -> dict[str, Any]:
    """Return a complete, valid canonical SO-101 manifest."""
    return {
        "revision": "SO-101",
        "driver_boards": 2,
        "power_supplies_5v": 2,
        "psu_voltage_v": 5.0,
        "usb_data_cables": 2,
        "usb_camera": True,
        "counts": dict(REQUIRED_VARIANT_COUNTS),
        "servos": [
            {
                "arm": spec.arm,
                "joint_idx": spec.joint_idx,
                "joint_name": spec.joint_name,
                "servo_id": spec.servo_id,
                "variant": spec.required_variant,
                "gear_ratio": spec.gear_ratio,
                "voltage_v": spec.nominal_voltage_v,
            }
            for spec in CANONICAL_JOINTS
        ],
    }


def format_checklist() -> str:
    """Generate a printable 1-motor-at-a-time commissioning & wire-label checklist."""
    lines: list[str] = [
        "==============================================================================",
        "SO-101 (April 2025) — 1-MOTOR-AT-A-TIME COMMISSIONING & WIRE-LABEL CHECKLIST",
        "==============================================================================",
        "",
        "PRE-FLIGHT HARD GATES (STOP IF ANY ITEM FAILS):",
        "  [ ] 3D Print Gate: STL/Gauges/ 24.700 mm zero-clearance pocket fits STS3215 cleanly",
        "  [ ] Voltage Gate : All 12 servos are 7.4 V (ZERO 12 V C047 servos in parts bin)",
        "  [ ] Variant Gate : 7x C001 (1/345) | 2x C044 (1/191, SKU 101090141) | 3x C046 (1/147, SKU 101090142)",
        "  [ ] Leader J1/J2 : J1 shoulder_pan = C044 (1/191) | J2 shoulder_lift = C001 (1/345) [upstream so101.mdx]",
        "  [ ] Power Gate   : Both PSUs verified 5 V / 5 A barrel (NEVER 12 V)",
        "  [ ] Board Gate   : Both Waveshare Bus Servo Adapter (A) jumpers set to USB mode",
        "  [ ] Cable Gate   : Both USB-C cables verified data-capable (/dev/tty.usbmodem* visible)",
        "",
        "CRITICAL BUS RULE:",
        "  All factory-fresh STS3215 servos ship at ID = 1.",
        "  Connect ONLY ONE servo at a time to the Waveshare board during lerobot-setup-motors.",
        "  Apply the wire/housing label immediately before unplugging and moving to the next motor.",
        "",
    ]

    for arm in ("follower", "leader"):
        arm_title = (
            "FOLLOWER ARM (`so101_follower`)"
            if arm == "follower"
            else "LEADER ARM (`so101_leader`)"
        )
        cmd_flag = (
            "--robot.type=so101_follower --robot.port=<PORT>"
            if arm == "follower"
            else "--teleop.type=so101_leader --teleop.port=<PORT>"
        )
        lines.append(f"--- {arm_title} ---")
        lines.append(f"Command: lerobot-setup-motors {cmd_flag}")
        lines.append(
            "Order  : Gripper (ID 6) -> Shoulder Pan (ID 1), matching lerobot-setup-motors prompts"
        )
        lines.append("")
        arm_specs = [s for s in CANONICAL_JOINTS if s.arm == arm]
        for step, spec in enumerate(reversed(arm_specs), start=1):
            sku_note = f" [Seeed {spec.seeed_sku}]" if spec.seeed_sku else ""
            lines.append(
                f"  [ ] Step {step}: ID {spec.servo_id} | {spec.joint_name:<13} | "
                f"{spec.part_number} ({spec.gear_ratio}, {spec.nominal_voltage_v:.1f} V){sku_note}"
            )
            lines.append(f"          Wire/Body Label: {spec.wire_label:<18} | Role: {spec.role}")
        lines.append("")

    lines.extend(
        [
            "POST-ID CHECKS:",
            "  [ ] Clamp both bases rigidly to desk (2x C-clamps per arm)",
            "  [ ] Daisy-chain 3-pin bus cables with slack across full joint travel",
            "  [ ] Run lerobot-calibrate on leader, then follower",
            "  [ ] Run lerobot-teleoperate smoke test (verify smooth mirroring, zero cable snag)",
            "  [ ] Mount 1080p USB UVC webcam and verify index with lerobot-find-cameras opencv",
        ]
    )
    return "\n".join(lines)


def _parse_counts_arg(raw: str) -> dict[str, int]:
    """Parse CLI counts string such as 'C001=7,C044=2,C046=3' and reject duplicate or alias keys."""
    parsed: dict[str, int] = {}
    seen_canonical: dict[str, str] = {}
    for token in raw.split(","):
        token = token.strip()
        if not token:
            continue
        if "=" not in token:
            raise ValueError(f"Expected VARIANT=QTY token, got {token!r}")
        key, val = token.split("=", 1)
        clean_key = key.strip()
        if not clean_key:
            raise ValueError(f"Empty variant key in token {token!r}")
        norm = normalize_variant(clean_key)
        canonical = (
            norm if (norm in VARIANT_SPECS or norm in FORBIDDEN_VARIANTS) else clean_key.upper()
        )
        if canonical in seen_canonical:
            raise ValueError(
                f"Duplicate variant key {clean_key!r} (same variant '{canonical}' as "
                f"{seen_canonical[canonical]!r}) in --counts."
            )
        seen_canonical[canonical] = clean_key
        parsed[clean_key] = int(val.strip())
    return parsed


def _print_safe(text: str) -> None:
    """Print text to stdout without crashing on lone Unicode surrogates from crafted JSON."""
    enc = getattr(sys.stdout, "encoding", None) or "utf-8"
    safe = text.encode(enc, errors="backslashreplace").decode(enc, errors="replace")
    print(safe)


def _format_report_text(report: ValidationReport) -> str:
    status = "PASS" if report.ok else "FAIL"
    mode = report.summary.get("mode", "manifest")
    observed_servos = report.summary.get("total_servos_observed", 0)
    observed_counts = report.summary.get("observed_counts", {})
    lines = [
        f"SO-101 Hardware Verification ({mode}): {status}",
        f"  Observed servos : {observed_servos} {observed_counts}",
        f"  Driver boards   : {report.summary.get('driver_boards', 0)}",
        f"  5V power bricks : {report.summary.get('power_supplies_5v', 0)}",
        f"  USB camera      : {report.summary.get('usb_camera', False)}",
    ]
    if report.issues:
        lines.append("Issues:")
        for issue in report.issues:
            lines.append(f"  [{issue.severity}] {issue.code} @ {issue.location}: {issue.message}")
    elif mode == "manifest":
        lines.append("  All 12 servo variants, voltages, bus IDs, and peripherals verified clean.")
    elif mode == "bom":
        lines.append(
            "  All BOM servo variant counts, servo/PSU voltages, PSU current, and peripheral rows "
            "verified clean (per-joint bus IDs checked via --manifest)."
        )
    else:
        lines.append(
            "  All declared variant counts, explicit PSU voltage, and peripheral counts verified "
            "clean (per-joint bus IDs checked via --manifest)."
        )
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Validate SO-101 12-servo manifests/BOMs against hardware traps and generate checklists."
    )
    input_group = parser.add_mutually_exclusive_group()
    input_group.add_argument(
        "--manifest",
        type=Path,
        help="Path to a JSON manifest describing SO-101 servos and peripherals.",
    )
    input_group.add_argument(
        "--bom",
        type=Path,
        help="Path to a builds/so-101/bom.csv file to validate servo variants and peripherals.",
    )
    input_group.add_argument(
        "--counts",
        type=str,
        help="Inline variant counts, e.g. 'C001=7,C044=2,C046=3'.",
    )
    input_group.add_argument(
        "--sample-manifest",
        action="store_true",
        help="Print a valid canonical SO-101 JSON manifest to stdout.",
    )
    parser.add_argument(
        "--driver-boards",
        type=int,
        default=None,
        help="Driver board count when using --counts (default: 2).",
    )
    parser.add_argument(
        "--power-supplies",
        type=int,
        default=None,
        help="5 V power supply count when using --counts (default: 2).",
    )
    parser.add_argument(
        "--psu-voltage",
        type=_finite_float_arg,
        default=None,
        help="Explicit power supply voltage in Volts when using --counts (required: 5.0; never assumed).",
    )
    parser.add_argument(
        "--camera",
        action="store_true",
        help="Confirm USB camera is included when using --counts.",
    )
    parser.add_argument(
        "--checklist",
        action="store_true",
        help="Print the 1-motor-at-a-time commissioning & wire-label checklist.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Emit machine-readable JSON summary (canonical spec, checklist, and/or validation report).",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    counts_only_used = any(
        (
            args.driver_boards is not None,
            args.power_supplies is not None,
            args.psu_voltage is not None,
            args.camera,
        )
    )
    if counts_only_used and args.counts is None:
        parser.error(
            "--driver-boards, --power-supplies, --psu-voltage, and --camera are only valid with --counts."
        )

    if args.sample_manifest:
        print(json.dumps(build_sample_manifest(), indent=2, allow_nan=False))
        return 0

    report: ValidationReport | None = None
    if args.manifest is not None:
        try:
            st = args.manifest.stat()
            if st.st_size > _MAX_MANIFEST_BYTES:
                raise ValueError(
                    f"Manifest size ({st.st_size} bytes) exceeds maximum allowed ({_MAX_MANIFEST_BYTES} bytes)."
                )
            with args.manifest.open("rb") as fh:
                raw_bytes = fh.read(_MAX_MANIFEST_BYTES + 1)
            if len(raw_bytes) > _MAX_MANIFEST_BYTES:
                raise ValueError(
                    f"Manifest size exceeds maximum allowed ({_MAX_MANIFEST_BYTES} bytes)."
                )
            raw_text = raw_bytes.decode("utf-8")
            _check_json_depth_and_size(raw_text)
            data = json.loads(raw_text, parse_constant=_reject_json_constant)
            _check_finite_json_tree(data)
        except (OSError, ValueError, UnicodeDecodeError, RecursionError, OverflowError) as exc:
            print(f"Error reading manifest {args.manifest}: {exc}", file=sys.stderr)
            return 2
        report = validate_manifest(data, mode="manifest")
    elif args.bom is not None:
        try:
            report = validate_bom_csv(args.bom)
        except (
            OSError,
            ValueError,
            UnicodeDecodeError,
            csv.Error,
            RecursionError,
            OverflowError,
        ) as exc:
            print(f"Error reading BOM {args.bom}: {exc}", file=sys.stderr)
            return 2
    elif args.counts is not None:
        try:
            parsed_counts = _parse_counts_arg(args.counts)
        except ValueError as exc:
            print(f"Invalid --counts value: {exc}", file=sys.stderr)
            return 2
        report = validate_manifest(
            {
                "revision": "SO-101",
                "counts": parsed_counts,
                "driver_boards": 2 if args.driver_boards is None else args.driver_boards,
                "power_supplies_5v": 2 if args.power_supplies is None else args.power_supplies,
                "psu_voltage_v": args.psu_voltage,
                "usb_camera": args.camera,
            },
            mode="counts",
        )

    if args.json:
        payload: dict[str, Any] = {
            "revision": "SO-101 (April 2025)",
            "required_variant_counts": dict(REQUIRED_VARIANT_COUNTS),
            "forbidden_variants": dict(FORBIDDEN_VARIANTS),
            "canonical_joints": [
                {**asdict(spec), "wire_label": spec.wire_label} for spec in CANONICAL_JOINTS
            ],
        }
        if args.checklist:
            payload["checklist"] = format_checklist()
        if report is not None:
            payload["validation"] = report.to_dict()
        try:
            print(json.dumps(payload, indent=2, allow_nan=False))
        except ValueError as exc:
            print(f"Error serializing JSON report: {exc}", file=sys.stderr)
            return 2
        return 0 if (report is None or report.ok) else 1

    if args.checklist:
        _print_safe(format_checklist())
        if report is not None:
            print()
            _print_safe(_format_report_text(report))
        return 0 if (report is None or report.ok) else 1

    if report is not None:
        _print_safe(_format_report_text(report))
        return 0 if report.ok else 1

    # Default output: concise spec summary + usage hint
    print("SO-101 (April 2025) Canonical 12-Servo Spec (All 7.4 V nominal, 5 V PSU rail):")
    for variant, qty in REQUIRED_VARIANT_COUNTS.items():
        info = VARIANT_SPECS[variant]
        sku = f" [Seeed SKU {info['seeed_sku']}]" if info["seeed_sku"] else ""
        print(f"  - {qty}x {info['part_number']} ({info['gear_ratio']}){sku}: {info['role']}")
    print("Run with --checklist, --json, --manifest <file>, --bom <bom.csv>, or --counts ...")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
