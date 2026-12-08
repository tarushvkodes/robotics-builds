#!/usr/bin/env python3
"""Host-side voice intent router, expressive head simulator, and cost model for Rocky.

Zero external runtime dependencies (Python 3.11+ stdlib only).
Serializes `rocky.head.v1` JSON frames to stdout (wire schema targeted for a planned
Day 3 ESP32-S3 transport/sketch wrapping `firmware/rocky_eyes.h`) and models monthly
operating costs for Casey G's ~$2.25/month cloud voice loop versus a $0.00/month
fully local Whisper + Gemma + XTTS stack.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import unicodedata
from dataclasses import asdict, dataclass
from enum import Enum
from fractions import Fraction
from typing import Any

PAN_MIN_DEG = -60.0
PAN_MAX_DEG = 60.0
TILT_MIN_DEG = -25.0
TILT_MAX_DEG = 35.0

DEFAULT_LOOK_PAN_DEG = 45.0
DEFAULT_LOOK_UP_DEG = 25.0
DEFAULT_LOOK_DOWN_DEG = -20.0
SLEEP_TILT_DEG = -20.0

FRAME_SCHEMA = "rocky.head.v1"

_MAX_COST_RATE_USD = 1_000_000.0
_MAX_INTERACTIONS_PER_DAY = 1_000_000.0
_MAX_DAYS_PER_MONTH = 366
_MAX_AVG_AUDIO_SEC = 86_400.0
_MAX_TOKEN_OR_CHAR_COUNT = 10_000_000


class EyeState(str, Enum):
    """Mirror of `rocky::EyeState` in `firmware/rocky_eyes.h`."""

    IDLE = "IDLE"
    LISTENING = "LISTENING"
    THINKING = "THINKING"
    SPEAKING = "SPEAKING"
    SLEEPING = "SLEEPING"
    CURIOUS = "CURIOUS"


class Intent(str, Enum):
    """Supported Rocky voice intents plus safe unknown fallback."""

    LOOK_LEFT = "look_left"
    LOOK_RIGHT = "look_right"
    LOOK_UP = "look_up"
    LOOK_DOWN = "look_down"
    CENTER = "center"
    SLEEP = "go_to_sleep"
    WAKE = "wake_up"
    UNKNOWN = "unknown"


@dataclass(frozen=True)
class ParsedIntent:
    """Normalized voice intent and optional parsed angle magnitude."""

    intent: Intent
    raw_text: str
    normalized_text: str
    requested_angle_deg: float | None = None
    confidence: float = 1.0


@dataclass(frozen=True)
class HeadFrame:
    """Crisp JSON-serializable command frame emitted to the ESP32-S3 head."""

    schema: str
    intent: str
    state: str
    pan_deg: float
    tilt_deg: float
    pupil_x: float
    pupil_y: float
    eyelid_openness: float
    blink: bool
    spoken_reply: str
    sleeping_gated: bool = False

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-ready dictionary matching the `rocky.head.v1` schema."""
        return asdict(self)

    def to_esp32_json(self, *, indent: int | None = None) -> str:
        """Serialize frame as compact or pretty RFC-8259 JSON for serial/WebSocket transport."""
        return json.dumps(self.to_dict(), indent=indent, sort_keys=False, allow_nan=False)


def _safe_repr(
    value: object, *, _budget: list[int] | None = None, _seen: set[int] | None = None
) -> str:
    """Format values safely without tripping Python's 4300-digit int->str limit."""
    if _budget is None:
        _budget = [32]
    if _seen is None:
        _seen = set()
    if isinstance(value, int) and not isinstance(value, bool):
        try:
            bits = int.bit_length(value)
            if bits > 1024:
                digits = int(bits * 0.30103) + 1
                return f"<int (~{digits} digits)>"
        except Exception:  # noqa: BLE001
            return f"<{type(value).__name__}>"
    if isinstance(value, Fraction):
        try:
            return (
                f"Fraction({_safe_repr(value.numerator, _budget=_budget, _seen=_seen)}, "
                f"{_safe_repr(value.denominator, _budget=_budget, _seen=_seen)})"
            )
        except Exception:  # noqa: BLE001
            return f"<{type(value).__name__}>"
    if isinstance(value, (tuple, list, set, frozenset, dict)):
        obj_id = id(value)
        if obj_id in _seen or _budget[0] <= 0:
            return f"<{type(value).__name__}(...)>"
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
                        f"{_safe_repr(k, _budget=_budget, _seen=_seen)}: "
                        f"{_safe_repr(v, _budget=_budget, _seen=_seen)}"
                    )
                return "{" + ", ".join(pairs) + "}"
            items: list[str] = []
            for v in value:
                if _budget[0] <= 0:
                    items.append("...")
                    break
                _budget[0] -= 1
                items.append(_safe_repr(v, _budget=_budget, _seen=_seen))
            if isinstance(value, tuple):
                inner = ", ".join(items)
                return f"({inner},)" if len(items) == 1 and items != ["..."] else f"({inner})"
            if isinstance(value, list):
                return "[" + ", ".join(items) + "]"
            if isinstance(value, set):
                return "set()" if not items else "{" + ", ".join(items) + "}"
            return "frozenset()" if not items else "frozenset({" + ", ".join(items) + "})"
        except Exception:  # noqa: BLE001
            return f"<{type(value).__name__}>"
        finally:
            _seen.discard(obj_id)
    try:
        return repr(value)
    except Exception:  # noqa: BLE001
        return f"<{type(value).__name__}>"


def _require_finite_number(name: str, value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be a finite real number (got {_safe_repr(value)})")
    try:
        fval = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} is out of float range (got {_safe_repr(value)})") from exc
    if not math.isfinite(fval):
        raise ValueError(f"{name} must be a finite real number (got {_safe_repr(value)})")
    return fval


def _require_int_value(name: str, value: object) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{name} must be an integer (got {_safe_repr(value)})")
    return value


@dataclass(frozen=True)
class CostProfile:
    """Parametric pricing model for a voice-enabled desk companion."""

    name: str
    mode: str  # "cloud" or "local"
    stt_usd_per_min: float
    llm_input_usd_per_1m: float
    llm_output_usd_per_1m: float
    tts_usd_per_1m_chars: float
    notes: str

    def __post_init__(self) -> None:
        if self.mode not in ("cloud", "local"):
            raise ValueError(
                f"CostProfile.mode must be 'cloud' or 'local' (got {_safe_repr(self.mode)})"
            )
        for field_name, val in (
            ("stt_usd_per_min", self.stt_usd_per_min),
            ("llm_input_usd_per_1m", self.llm_input_usd_per_1m),
            ("llm_output_usd_per_1m", self.llm_output_usd_per_1m),
            ("tts_usd_per_1m_chars", self.tts_usd_per_1m_chars),
        ):
            rate = _require_finite_number(field_name, val)
            if rate < 0.0 or rate > _MAX_COST_RATE_USD:
                raise ValueError(
                    f"CostProfile.{field_name} must be in [0, {_MAX_COST_RATE_USD:.0f}] "
                    f"(got {_safe_repr(val)})"
                )


CLOUD_DEFAULT_PROFILE = CostProfile(
    name="Casey-style Cloud Voice Loop (Whisper/4o-mini STT + compact LLM + cloud TTS)",
    mode="cloud",
    stt_usd_per_min=0.006,
    llm_input_usd_per_1m=0.15,
    llm_output_usd_per_1m=0.60,
    tts_usd_per_1m_chars=15.00,
    notes="TTS dominates (~71%); STT ~24%; compact LLM + sparse camera snaps <5%.",
)

LOCAL_DEFAULT_PROFILE = CostProfile(
    name="Fully Local Stack (Whisper + Gemma + XTTS on Mac / RTX 3060 12 GB)",
    mode="local",
    stt_usd_per_min=0.0,
    llm_input_usd_per_1m=0.0,
    llm_output_usd_per_1m=0.0,
    tts_usd_per_1m_chars=0.0,
    notes="$0.00/mo API cost; requires local GPU or Apple Silicon host (~12 GB unified/VRAM).",
)


@dataclass(frozen=True)
class MonthlyCostEstimate:
    """Itemized monthly operating cost breakdown (USD)."""

    profile_name: str
    mode: str
    interactions_per_day: float
    days_per_month: int
    monthly_interactions: float
    stt_usd: float
    llm_usd: float
    vision_usd: float
    tts_usd: float
    total_usd: float
    notes: str

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _non_negative_finite_float_arg(raw: str) -> float:
    try:
        val = float(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid float value: {raw!r}") from exc
    if not math.isfinite(val):
        raise argparse.ArgumentTypeError(f"value must be finite (got {raw!r})")
    if val < 0.0:
        raise argparse.ArgumentTypeError(f"value must be non-negative (got {raw!r})")
    if val > _MAX_INTERACTIONS_PER_DAY:
        raise argparse.ArgumentTypeError(
            f"value must be <= {_MAX_INTERACTIONS_PER_DAY:.0f} (got {raw!r})"
        )
    return val


def _normalize_zero(val: float) -> float:
    return 0.0 if val == 0.0 else val


def clamp_pan(pan_deg: float) -> float:
    """Clamp pan angle strictly to [-60, +60] degrees; NaN/non-numeric falls back to 0.0."""
    if isinstance(pan_deg, bool) or not isinstance(pan_deg, (int, float)):
        return 0.0
    try:
        val = float(pan_deg)
    except OverflowError:
        return PAN_MAX_DEG if pan_deg > 0 else PAN_MIN_DEG
    if math.isnan(val):
        return 0.0
    if math.isinf(val):
        return PAN_MAX_DEG if val > 0.0 else PAN_MIN_DEG
    return _normalize_zero(max(PAN_MIN_DEG, min(PAN_MAX_DEG, val)))


def clamp_tilt(tilt_deg: float) -> float:
    """Clamp tilt angle strictly to [-25, +35] degrees; NaN/non-numeric falls back to 0.0."""
    if isinstance(tilt_deg, bool) or not isinstance(tilt_deg, (int, float)):
        return 0.0
    try:
        val = float(tilt_deg)
    except OverflowError:
        return TILT_MAX_DEG if tilt_deg > 0 else TILT_MIN_DEG
    if math.isnan(val):
        return 0.0
    if math.isinf(val):
        return TILT_MAX_DEG if val > 0.0 else TILT_MIN_DEG
    return _normalize_zero(max(TILT_MIN_DEG, min(TILT_MAX_DEG, val)))


_IDIOMATIC_RIGHT_RE = re.compile(
    r"(?:,\s*(?:all\s+)?right\s*\??(?=\s|$|[.!?])|\ball\s+right\b|"
    r"(?<![-\u2010-\u2015\u2212])\bright\s+(?:now|away|here|there)\b)",
    re.IGNORECASE,
)
_CLAUSE_BREAK_DASHES: frozenset[str] = frozenset(
    {
        "\u2013",  # EN DASH
        "\u2014",  # EM DASH
        "\u2015",  # HORIZONTAL BAR
    }
)
_EXTRA_HYPHEN_CHARS: frozenset[str] = frozenset(
    {
        "\u2212",  # MINUS SIGN
        "\u00ad",  # SOFT HYPHEN
        "\u2043",  # HYPHEN BULLET
        "\u30fc",  # KATAKANA-HIRAGANA PROLONGED SOUND MARK
    }
)
_CLAUSE_DASH_LEAD_RE = re.compile(
    r"(?:^|[\s,;:.!?])(?:rocky|hey|hi|ok|okay|yo|hello|please|now|well|"
    r"sorry|wait|actually|alright|all\s+right)$",
    re.IGNORECASE,
)
_CLAUSE_DASH_TRAIL_RE = re.compile(
    r"^(?:please|now|right\s+(?:now|away)|rocky)\b",
    re.IGNORECASE,
)
_LEADING_INTERJECTION_PAUSE_RE = re.compile(
    r"^(?:wait|sorry|actually|um|uh|all\s+right|alright)\s*[,;:\u2013\u2014\u2015]\s*"
    r"(?=(?:up|down|left|right|wake|power|look|turn|tilt|glance|pan|face|check|center|sleep|go\s+to\s+sleep)\b)",
    re.IGNORECASE,
)
_SPATIAL_HYPHEN_ALLOWLIST: frozenset[str] = frozenset(
    {
        "up-left",
        "up-right",
        "down-left",
        "down-right",
        "left-up",
        "right-up",
        "left-down",
        "right-down",
    }
)
_NON_DIR_COMMAND_HYPHEN_ALLOWLIST: frozenset[str] = frozenset(
    {
        "wake-up",
        "power-down",
    }
)
_DIR_COMMAND_HYPHEN_ALLOWLIST: frozenset[str] = frozenset(
    {
        "look-up",
        "look-down",
        "look-left",
        "look-right",
        "tilt-up",
        "tilt-down",
        "glance-up",
        "glance-down",
        "glance-left",
        "glance-right",
        "point-up",
        "point-down",
        "turn-left",
        "turn-right",
        "pan-left",
        "pan-right",
        "face-left",
        "face-right",
        "check-left",
        "check-right",
    }
)
_HYPHEN_DIR_COMPOUND_RE = re.compile(
    r"\b(?:[a-z0-9]+(?:-[a-z0-9]+)*-(?:up|down|left|right)s?|"
    r"(?:up|down|left|right)-[a-z0-9]+(?:-[a-z0-9]+)*)\b",
    re.IGNORECASE,
)
_SPATIAL_MODIFIER_RE = re.compile(
    r"\b(?:(?P<hand>left|right)-hand(?P<hand_side>-side)?|"
    r"(?:top|upper|bottom|lower|far|hard|extreme)-(?P<pos>left|right)(?:-hand)?(?P<pos_side>-side)?|"
    r"(?P<approx>left|right)-(?:most|ish))\b",
    re.IGNORECASE,
)
_COMMAND_PREFIX_BODY = (
    r"[\s,;:.!?]*(?:(?:(?:hey|hi|ok|okay|yo|hello|well|sorry|wait|actually|alright|all\s+right|um|uh)\s*,?\s+)?"
    r"(?:rocky\s*,?\s+)?)?"
    r"(?:(?:please|now|just|then|first|(?:it(?:'s|\s+is)\s+)?time\s+to|"
    r"(?:ready|need|want|going|about)\s+to|can\s+you|could\s+you|"
    r"would\s+you|will\s+you|go\s+ahead\s+and)\s*,?\s+)*"
)
_TEMPORAL_LEAD = (
    r"(?:(?:in|after)\s+(?:a|an|\d+(?:\.\d+)?)\s+"
    r"(?:seconds?|secs?|minutes?|mins?|moments?|bit)\s*,?\s+)?"
)
_DIR_VERB_PREFIX_RE = re.compile(
    rf"^(?:{_COMMAND_PREFIX_BODY}{_TEMPORAL_LEAD}{_COMMAND_PREFIX_BODY}|"
    rf"\d+(?:\.\d+)?\s+{_COMMAND_PREFIX_BODY})$",
    re.IGNORECASE,
)
_SPATIAL_PREFIX_RE = re.compile(
    rf"^{_COMMAND_PREFIX_BODY}"
    r"(?:look|turn|glance|pan|face|tilt|point)\b"
    r"(?:\s+(?:over|back|slightly|a\s+bit|a\s+little|straight))*"
    r"(?:\s+(?:to|toward|towards|at))?"
    r"(?:\s+(?:the|your))?\s*$",
    re.IGNORECASE,
)
_COMMAND_PREFIX_RE = re.compile(
    rf"^{_COMMAND_PREFIX_BODY}$",
    re.IGNORECASE,
)
_POLITE_TAIL = (
    r"(?:[\s,;:-]*(?:please|now|right\s+(?:now|away)|rocky|thanks|thank\s+you)\b)*"
)
_NUM_DEG_TOKEN = r"-?\d+(?:,\d{3})*(?:[.,]\d+)?(?:\s*(?:(?:deg|degs|degree|degrees)\b|°))?"
_NON_DIR_COMMAND_SUFFIX_RE = re.compile(
    rf"^{_POLITE_TAIL}[\s!?.]*$",
    re.IGNORECASE,
)
_DIR_COMMAND_SUFFIX_RE = re.compile(
    rf"^(?:\s+(?:by\s+)?{_NUM_DEG_TOKEN}(?![:\d]))?{_POLITE_TAIL}[\s!?.]*$",
    re.IGNORECASE,
)
_SPATIAL_SUFFIX_RE = re.compile(
    rf"^(?:"
    rf"(?:\s+(?:by\s+)?{_NUM_DEG_TOKEN}(?![:\d]))?{_POLITE_TAIL}[\s!?.]*$"
    rf"|{_POLITE_TAIL}\s+(?:and|then)\s+(?:hold|stay|pause|wait|stop|freeze|keep|thank(?:s|\s+you)|blink|smile)\b[\s!?.]*$"
    rf"|\s+(?:at|toward|towards|to)\s+(?:the|my|your)\s+(?:desk|floor|ceiling|sky|corner|window|door|monitor|screen|wall|shelf)\b[\s!?.]*$"
    rf"|\s+(?:corner|side|monitor|screen|window|door|wall|shelf|desk)\b{_POLITE_TAIL}[\s!?.]*$"
    rf")",
    re.IGNORECASE,
)


def _normalize_unicode_dashes(text: str) -> str:
    """Normalize Unicode dash/hyphen characters, treating vocative/spaced/clause em/en dashes as spaces."""
    out: list[str] = []
    n = len(text)
    for idx, ch in enumerate(text):
        is_dash = ch in _EXTRA_HYPHEN_CHARS or unicodedata.category(ch) == "Pd"
        if not is_dash:
            out.append(ch)
            continue
        if ch in _CLAUSE_BREAK_DASHES:
            prev_ch = text[idx - 1] if idx > 0 else ""
            next_ch = text[idx + 1] if idx + 1 < n else ""
            prefix = "".join(out)
            rest = text[idx + 1 :]
            if (
                prev_ch.isspace()
                or next_ch.isspace()
                or _CLAUSE_DASH_LEAD_RE.search(prefix) is not None
                or _CLAUSE_DASH_TRAIL_RE.search(rest) is not None
            ):
                out.append(" ")
                continue
        out.append("-")
    return "".join(out)


def _resolve_spatial_modifiers(text: str) -> str:
    """Resolve hyphenated spatial handedness/position modifiers in command position to bare directions."""

    def _replace(match: re.Match[str]) -> str:
        prefix = text[: match.start()]
        suffix = text[match.end() :]
        if _SPATIAL_PREFIX_RE.search(prefix) and _SPATIAL_SUFFIX_RE.search(suffix):
            direction = match.group("hand") or match.group("pos") or match.group("approx")
            if not direction:
                return match.group(0)
            if match.group("hand_side") or match.group("pos_side"):
                return f"{direction} side"
            return direction
        return match.group(0)

    return _SPATIAL_MODIFIER_RE.sub(_replace, text)


def _neutralize_hyphen_up_down(text: str) -> str:
    """Collapse hyphenated direction compounds unless allowlisted as spatial diagonals or imperative commands."""

    def _replace(match: re.Match[str]) -> str:
        token = match.group(0)
        prefix = text[: match.start()]
        suffix = text[match.end() :]
        if (
            token in _SPATIAL_HYPHEN_ALLOWLIST
            and _SPATIAL_PREFIX_RE.search(prefix)
            and _SPATIAL_SUFFIX_RE.search(suffix)
        ):
            return token
        if (
            token in _NON_DIR_COMMAND_HYPHEN_ALLOWLIST
            and _COMMAND_PREFIX_RE.search(prefix)
            and _NON_DIR_COMMAND_SUFFIX_RE.search(suffix)
        ):
            return token
        if (
            token in _DIR_COMMAND_HYPHEN_ALLOWLIST
            and _COMMAND_PREFIX_RE.search(prefix)
            and _DIR_COMMAND_SUFFIX_RE.search(suffix)
        ):
            return token
        return token.replace("-", "")

    return _HYPHEN_DIR_COMPOUND_RE.sub(_replace, text)


def _normalize_text(text: str) -> str:
    lowered = text.strip().lower()
    # Normalize curly/grave apostrophes before dash/compound checks so possessives like "rocky's" stay intact.
    for apos in ("\u2018", "\u2019", "\u02bc", "`"):
        lowered = lowered.replace(apos, "'")
    # Strip explicit leading discourse interjection + clause-pause punctuation ("sorry—wake-up",
    # "wait—up", "all right, look-right") while leaving unpunctuated phrases like "wait up" intact.
    lowered = _LEADING_INTERJECTION_PAUSE_RE.sub("", lowered)
    # Normalize Unicode dashes/hyphens: vocative/spaced/clause em/en dashes act as clause separators,
    # while intra-word Unicode dashes map to '-' so compound collapsing sees one uniform form.
    lowered = _normalize_unicode_dashes(lowered)
    # Resolve command-position spatial modifiers ("left-hand", "top-left", "far-left", "hard-right",
    # "left-most", "left-ish") before collapsing non-command direction compounds.
    lowered = _resolve_spatial_modifiers(lowered)
    # Collapse hyphenated direction/up/down compounds into single tokens except allowlisted spatial
    # diagonals and hyphenated commands in imperative command position, so modified noun phrases
    # ("morning wake-up call", "system power-down menu", "DNS look-up", "left-over pizza", "1-up")
    # are collapsed and cannot spuriously trigger WAKE/SLEEP/LOOK_* intents.
    lowered = _neutralize_hyphen_up_down(lowered)
    # Strip thousands separators (e.g. 1,000 or 1,000,000) before normalizing decimal commas (e.g. 30,5).
    lowered = re.sub(r"(?<=\d),(?=\d{3}(?!\d))", "", lowered)
    lowered = re.sub(r"(?<=\d),(?=\d{1,2}(?!\d))", ".", lowered)
    # Preserve Unicode degree symbol (°) as explicit "deg" token before stripping punctuation.
    lowered = re.sub(r"(?<=\d)\s*°", " deg ", lowered)
    lowered = re.sub(r"(?<!\d)\.|\.(?!\d)", " ", lowered)
    lowered = re.sub(r"([a-z])'([a-z])", r"\1'\2", lowered)
    cleaned = re.sub(r"(?<!\w)-(\d)", r" -\1", lowered)
    cleaned = re.sub(r"[^a-z0-9.'\-\s]+", " ", cleaned)
    # Remove hyphens that are not unary minus signs attached to digits.
    cleaned = re.sub(r"-(?!\d)", " ", cleaned)
    return re.sub(r"\s+", " ", cleaned).strip()


_NEGATION_RE = re.compile(
    r"\b(?:don'?t|doesn'?t|didn'?t|shouldn'?t|won'?t|wouldn'?t|couldn'?t|can'?t|"
    r"do\s+not|does\s+not|did\s+not|should\s+not|will\s+not|would\s+not|could\s+not|"
    r"never|stop|cannot|no\s+longer)\b",
    re.IGNORECASE,
)
_NON_SPATIAL_PHRASAL_RE = re.compile(
    r"\b(?:look\s+up\s+(?:the|a|an|my|this|that|some|what|how|why|who|where|tables?)\b"
    r"|wake\s+up\s+(?:calls?|alarms?|routines?)\b"
    r"|power\s+down\s+(?:menus?|manuals?|modes?|sequences?)\b"
    r"|what(?:'s|\s+is)\s+left\b"
    r"|(?:nothing|anything|something|time|days?|minutes?)\s+left\b)",
    re.IGNORECASE,
)
_ANGLE_WITH_UNIT_RE = re.compile(
    r"(?<![\w.])(-?\d+(?:\.\d+)?)(?!\.\d)\s*(?:deg|degs|degree|degrees)\b",
    re.IGNORECASE,
)
_ANGLE_AFTER_DIR_RE = re.compile(
    r"\b(?:left(?:wards?)?|right(?:wards?)?|up(?:wards?)?|down(?:wards?)?)\s+"
    r"(?:by\s+)?(?<![\w.])(-?\d+(?:\.\d+)?)(?!\.\d)"
    r"(?!\s*(?:times?|minutes?|mins?|seconds?|secs?|hours?|hrs?|days?|"
    r"monitors?|screens?|feet|ft|inches?|in|cm|mm|m)\b)\b",
    re.IGNORECASE,
)


def _extract_angle_deg(normalized: str) -> float | None:
    match = _ANGLE_WITH_UNIT_RE.search(normalized) or _ANGLE_AFTER_DIR_RE.search(normalized)
    if not match:
        return None
    token = match.group(1)
    if token.startswith("-"):
        return None
    try:
        value = float(token)
    except ValueError:
        return None
    if math.isinf(value) and value > 0.0:
        return 180.0
    if not math.isfinite(value) or value < 0.0:
        return None
    return value


_NON_DIR_PREFIX = (
    r"(?:please\s+)?"
    r"(?:(?:(?:hey|hi|ok|okay|yo|hello)\s+)?rocky\s+)?"
    r"(?:(?:please|now|just|then|(?:it'?s|it\s+is)\s+time\s+to|time\s+to|"
    r"can\s+you|could\s+you|would\s+you|will\s+you|go\s+ahead\s+and)\s+)*"
)
_NON_DIR_SUFFIX = (
    r"(?:\s+(?:please|now|right\s+(?:now|away)|rocky|thanks|thank\s+you))*"
)
_NON_DIR_JOIN = r"(?:\s+(?:rocky|please))*\s+(?:and\s+)?"
_WAKE_CLAUSE = (
    r"(?:wake\s+up|wakeup|wake|good\s+morning|rise\s+and\s+shine|"
    r"open\s+(?:your\s+)?eyes|get\s+up)"
)
_SLEEP_CLAUSE = (
    r"(?:go\s+to\s+sleep|sleep(?:\s+mode)?|good\s*night|take\s+a\s+nap|"
    r"nap\s+time|shut\s+(?:your\s+)?eyes|power\s+down|bed\s*time)"
)
_CENTER_CLAUSE = (
    r"(?:center(?:\s+(?:head|yourself|up))?|recenter|"
    r"look\s+(?:straight(?:\s+(?:ahead|forward))?|forward|ahead|at\s+me)|"
    r"face\s+(?:forward|front|me|straight)|reset\s+(?:head|pose|gaze)|"
    r"straight\s+ahead)"
)

# Ordered non-directional intent patterns: strictly anchored to command boundaries so
# ambient/conversational speech never wakes a sleeping Rocky or toggles sleep/center.
_NON_DIRECTIONAL_PATTERNS: tuple[tuple[Intent, tuple[str, ...]], ...] = (
    (
        Intent.WAKE,
        (
            rf"^{_NON_DIR_PREFIX}wake\s+up{_NON_DIR_SUFFIX}$",
            rf"^{_NON_DIR_PREFIX}{_WAKE_CLAUSE}(?:{_NON_DIR_JOIN}{_WAKE_CLAUSE})*{_NON_DIR_SUFFIX}$",
        ),
    ),
    (
        Intent.SLEEP,
        (
            rf"^{_NON_DIR_PREFIX}go\s+to\s+sleep{_NON_DIR_SUFFIX}$",
            rf"^{_NON_DIR_PREFIX}{_SLEEP_CLAUSE}(?:{_NON_DIR_JOIN}{_SLEEP_CLAUSE})*{_NON_DIR_SUFFIX}$",
        ),
    ),
    (
        Intent.CENTER,
        (
            rf"^{_NON_DIR_PREFIX}center(?:\s+(?:head|yourself|up))?{_NON_DIR_SUFFIX}$",
            rf"^{_NON_DIR_PREFIX}{_CENTER_CLAUSE}(?:{_NON_DIR_JOIN}{_CENTER_CLAUSE})*{_NON_DIR_SUFFIX}$",
        ),
    ),
)

_MOTION_VERB_RE = re.compile(r"\b(look|turn|glance|pan|face|tilt|point|check)\b")
_PAN_VERBS = frozenset({"look", "turn", "glance", "pan", "face", "check"})
_TILT_VERBS = frozenset({"look", "tilt", "glance", "point", "face"})
_DIRECTION_TOKEN_RE = re.compile(
    r"\b(?P<left>left(?:wards?)?)\b|\b(?P<right>right(?:wards?)?)\b|"
    r"\b(?P<up>up(?:wards?)?|ceiling|sky)\b|\b(?P<down>down(?:wards?)?|desk|floor)\b"
)
_PRE_TOKEN_CONTRAST_RE = re.compile(
    r"\b(?:but\s+not|not|leave)\s+(?:(?:over\s+)?to\s+|towards?\s+|at\s+)?(?:the\s+|your\s+)?$"
)
_NEGATED_CONTRAST_CLAUSE_RE = re.compile(
    r"\b(?:but\s+not|not|leave)\s+"
    r"(?:(?:(?:over\s+)?to\s+|towards?\s+|at\s+)?(?:the\s+|your\s+)?)?"
    r"(?:"
    r"(?:left(?:wards?)?|right(?:wards?)?|up(?:wards?)?|down(?:wards?)?|ceiling|sky|desk|floor)"
    r"(?:\s+(?:by\s+)?-?\d+(?:\.\d+)?(?:\s*(?:deg|degs|degree|degrees)\b)?)?"
    r"|(?:by\s+)?-?\d+(?:\.\d+)?(?:\s*(?:deg|degs|degree|degrees)\b)?"
    r"(?:\s+(?:left(?:wards?)?|right(?:wards?)?|up(?:wards?)?|down(?:wards?)?))?"
    r")\b",
    re.IGNORECASE,
)
_PRE_DIR_WINDOW_RE = re.compile(
    r"^(?:"
    r"(?:over|back|slightly|a\s+bit|a\s+little|straight|directly|just|now|please|"
    r"further|far|more|hard|all\s+the\s+way|way|"
    r"to|toward|towards|at|on|in|the|your|my|our|"
    r"look|turn|glance|pan|face|tilt|point|check|"
    r"by|-?\d+(?:\.\d+)*\s*(?:deg|degs|degree|degrees)|nan\s*(?:deg|degs|degree|degrees))"
    r"(?:\s+|$))*$",
    re.IGNORECASE,
)
_POST_DIR_ANGLE = (
    r"(?:by\s+)?(?:-?\d+(?:\.\d+)*|nan)"
    r"(?:\s*(?:deg|degs|degree|degrees|times?))?"
)
_POST_DIR_TARGET = (
    r"(?:hand\s+side|side|corner|monitor|monitors|screen|screens|window|door|wall|shelf|desk|floor|ceiling|sky)"
)
_POST_DIR_PREP_TARGET = (
    r"(?:at|toward|towards|to)\s+(?:the|my|your|our)\s+"
    r"(?:\d+\s+)?(?:(?:left|right|upper|lower|top|bottom)\s+)?"
    rf"{_POST_DIR_TARGET}"
)
_POST_DIR_HOLD = (
    r"(?:and|then)\s+(?:hold|stay|pause|wait|stop|freeze|keep|"
    r"thank(?:s|\s+you)|blink|smile|"
    r"leave\s+(?:the\s+|your\s+)?(?:left|right|up|down)\s+alone)"
)
_POST_DIR_WINDOW_RE = re.compile(
    r"^(?:"
    r"(?:\s+(?:left(?:wards?)?|right(?:wards?)?|up(?:wards?)?|down(?:wards?)?))?"
    rf"(?:\s+{_POST_DIR_TARGET})?"
    rf"(?:\s+{_POST_DIR_ANGLE})?"
    rf"(?:\s+{_POST_DIR_PREP_TARGET})?"
    rf"{_NON_DIR_SUFFIX}"
    rf"(?:\s+{_POST_DIR_HOLD})?"
    rf"{_NON_DIR_SUFFIX}"
    r")$",
    re.IGNORECASE,
)
_SELF_CORRECTION_RE = re.compile(
    r"^(?P<lead>.*?\b(?P<verb>look|turn|glance|pan|face|tilt|point|check)\b.*?)"
    r"(?:[,;:\u2013\u2014\u2015]\s*|\s+-\s+|\s+(?=no\b|i\s+mean\b))"
    r"\b(?:no\s*,?\s*wait|no|wait|i\s+mean|actually)\b\s*[,;:\u2013\u2014\u2015-]*\s*"
    r"(?P<tail>.+)$",
    re.IGNORECASE,
)
_DISCOURSE_VERB_COMMA_RE = re.compile(
    rf"^{_COMMAND_PREFIX_BODY}"
    r"(?:look|turn|glance|pan|face|tilt|point|check)\s*,\s*(?=\S)"
    r"(?!(?:over|back|straight|slightly|to|toward|towards|at|not|by|\d+|"
    r"left(?:wards?)?|right(?:wards?)?|up(?:wards?)?|down(?:wards?)?|ceiling|sky|desk|floor)\b)",
    re.IGNORECASE,
)
_PRE_ANGLE_DEG_OPT = r"(?:-?\d+(?:\.\d+)?\s*(?:deg|degs|degree|degrees)\s+)?"
_POST_ANGLE_OPT = r"(?:\s+(?:by\s+)?-?\d+(?:\.\d+)?(?:\s*(?:deg|degs|degree|degrees))?)?"
_BARE_DIRECTION_PATTERNS: tuple[tuple[Intent, tuple[str, ...]], ...] = (
    (
        Intent.LOOK_LEFT,
        (
            rf"^{_NON_DIR_PREFIX}{_PRE_ANGLE_DEG_OPT}left(?:wards?|\s+side)?{_POST_ANGLE_OPT}{_NON_DIR_SUFFIX}$",
        ),
    ),
    (
        Intent.LOOK_RIGHT,
        (
            rf"^{_NON_DIR_PREFIX}{_PRE_ANGLE_DEG_OPT}right(?:wards?|\s+side)?{_POST_ANGLE_OPT}{_NON_DIR_SUFFIX}$",
        ),
    ),
    (
        Intent.LOOK_UP,
        (
            rf"^{_NON_DIR_PREFIX}{_PRE_ANGLE_DEG_OPT}up(?:wards?)?{_POST_ANGLE_OPT}{_NON_DIR_SUFFIX}$",
        ),
    ),
    (
        Intent.LOOK_DOWN,
        (
            rf"^{_NON_DIR_PREFIX}{_PRE_ANGLE_DEG_OPT}down(?:wards?)?{_POST_ANGLE_OPT}{_NON_DIR_SUFFIX}$",
        ),
    ),
)


def _resolve_directional_intent(dir_norm: str) -> tuple[Intent, float] | None:
    """Resolve look/turn/tilt direction inside a bounded command window, ignoring contrasts."""
    verb_match = _MOTION_VERB_RE.search(dir_norm)
    if verb_match is not None:
        pre_verb = dir_norm[: verb_match.start()]
        if re.search(r"\bnot\s+$", pre_verb) or not _DIR_VERB_PREFIX_RE.search(pre_verb):
            return None
        verb = verb_match.group(1)
        after = dir_norm[verb_match.end() :]
        for tok in _DIRECTION_TOKEN_RE.finditer(after):
            prefix = after[: tok.start()]
            if _PRE_TOKEN_CONTRAST_RE.search(prefix):
                continue
            clean_prefix = re.sub(
                r"\s+", " ", _NEGATED_CONTRAST_CLAUSE_RE.sub(" ", prefix)
            ).strip()
            if clean_prefix and not _PRE_DIR_WINDOW_RE.match(clean_prefix):
                continue
            if tok.group(0) == "floor" and re.search(
                r"\b(?:\w*\d+(?:st|nd|rd|th)|first|second|third|fourth|fifth|"
                r"sixth|seventh|eighth|ninth|tenth|ground|top|upper|lower|next|"
                r"main|dance|shop|factory|trading|ocean|sea)\s+$",
                prefix,
            ):
                continue
            after_tok = after[tok.end() :]
            raw_after = after_tok.strip()
            clean_after = re.sub(
                r"\s+", " ", _NEGATED_CONTRAST_CLAUSE_RE.sub(" ", after_tok)
            ).strip()
            raw_ok = _POST_DIR_WINDOW_RE.match(f" {raw_after}" if raw_after else "") is not None
            clean_ok = (
                _POST_DIR_WINDOW_RE.match(f" {clean_after}" if clean_after else "") is not None
            )
            if not (raw_ok or clean_ok):
                continue
            if tok.lastgroup == "left" and verb in _PAN_VERBS:
                return Intent.LOOK_LEFT, 1.0
            if tok.lastgroup == "right" and verb in _PAN_VERBS:
                return Intent.LOOK_RIGHT, 1.0
            if tok.lastgroup == "up" and verb in _TILT_VERBS:
                return Intent.LOOK_UP, 1.0
            if tok.lastgroup == "down" and verb in _TILT_VERBS:
                return Intent.LOOK_DOWN, 1.0

    for intent, patterns in _BARE_DIRECTION_PATTERNS:
        for pattern in patterns:
            m = re.search(pattern, dir_norm)
            if m and not _PRE_TOKEN_CONTRAST_RE.search(dir_norm[: m.start()]):
                return intent, 0.85
    return None


def parse_voice_intent(transcript: str) -> ParsedIntent:
    """Parse a voice transcript into a canonical Rocky `Intent` with fuzzy matching."""
    raw = transcript or ""
    normalized = _normalize_text(raw)
    if not normalized:
        return ParsedIntent(
            intent=Intent.UNKNOWN,
            raw_text=raw,
            normalized_text="",
            requested_angle_deg=None,
            confidence=0.0,
        )

    if _NEGATION_RE.search(normalized) or _NON_SPATIAL_PHRASAL_RE.search(normalized):
        return ParsedIntent(
            intent=Intent.UNKNOWN,
            raw_text=raw,
            normalized_text=normalized,
            requested_angle_deg=None,
            confidence=0.0,
        )

    angle_deg = _extract_angle_deg(normalized)
    for intent, patterns in _NON_DIRECTIONAL_PATTERNS:
        for idx, pattern in enumerate(patterns):
            if re.search(pattern, normalized):
                confidence = 1.0 if idx == 0 else 0.85
                return ParsedIntent(
                    intent=intent,
                    raw_text=raw,
                    normalized_text=normalized,
                    requested_angle_deg=angle_deg,
                    confidence=confidence,
                )

    # Strip leading discourse interjection + pause punctuation ("wait—up", "sorry—wake-up")
    # BEFORE normalizing clause-break dashes, then resolve mid-utterance self-corrections
    # ("look left — no, right", "look left, no wait, right") BEFORE stripping idiomatic
    # "right now"/"right away"/tag ", right?" so self-corrections to "right" are preserved.
    _lead_strip = " ,;:.-" + "".join(_CLAUSE_BREAK_DASHES) + "".join(_EXTRA_HYPHEN_CHARS)
    pre_dashed = _LEADING_INTERJECTION_PAUSE_RE.sub("", raw.strip().lower())
    dashed_raw = _normalize_unicode_dashes(pre_dashed)
    corr_match = _SELF_CORRECTION_RE.match(dashed_raw)
    if corr_match is not None:
        tail_raw = corr_match.group("tail").strip()
        tail_clean = _IDIOMATIC_RIGHT_RE.sub(" ", tail_raw).lstrip(_lead_strip)
        tail_norm = _normalize_text(tail_clean)
        if _MOTION_VERB_RE.match(tail_norm):
            dir_norm = tail_norm
        else:
            dir_norm = f"{corr_match.group('verb').lower()} {tail_norm}".strip()
        resolved = _resolve_directional_intent(dir_norm)
        if resolved is None:
            return ParsedIntent(
                intent=Intent.UNKNOWN,
                raw_text=raw,
                normalized_text=normalized,
                requested_angle_deg=None,
                confidence=0.0,
            )
    else:
        dir_raw = _IDIOMATIC_RIGHT_RE.sub(" ", dashed_raw).lstrip(_lead_strip)
        # Treat a discourse comma immediately after a bare verb ("look, I left my keys...") as non-command.
        if _DISCOURSE_VERB_COMMA_RE.search(dir_raw):
            return ParsedIntent(
                intent=Intent.UNKNOWN,
                raw_text=raw,
                normalized_text=normalized,
                requested_angle_deg=None,
                confidence=0.0,
            )
        dir_norm = _normalize_text(dir_raw)
        resolved = _resolve_directional_intent(dir_norm)
    if resolved is not None:
        intent, confidence = resolved
        angle_source = _NEGATED_CONTRAST_CLAUSE_RE.sub(" ", dir_norm)
        dir_angle_deg = _extract_angle_deg(angle_source)
        return ParsedIntent(
            intent=intent,
            raw_text=raw,
            normalized_text=normalized,
            requested_angle_deg=dir_angle_deg,
            confidence=confidence,
        )

    return ParsedIntent(
        intent=Intent.UNKNOWN,
        raw_text=raw,
        normalized_text=normalized,
        requested_angle_deg=None,
        confidence=0.0,
    )


class RockyBrain:
    """Stateful voice-command router and expressive head simulator for Rocky."""

    def __init__(self, *, allow_wake_on_command: bool = False) -> None:
        if not isinstance(allow_wake_on_command, bool):
            raise TypeError(
                f"allow_wake_on_command must be a bool (got {_safe_repr(allow_wake_on_command)})"
            )
        self.allow_wake_on_command = allow_wake_on_command
        self.state: EyeState = EyeState.IDLE
        self.pan_deg: float = 0.0
        self.tilt_deg: float = 0.0
        self.pupil_x: float = 0.0
        self.pupil_y: float = 0.0
        self.eyelid_openness: float = 1.0

    def _pupil_from_pose(self, pan_deg: float, tilt_deg: float) -> tuple[float, float]:
        px = max(-1.0, min(1.0, pan_deg / PAN_MAX_DEG))
        tilt_span = TILT_MAX_DEG if tilt_deg >= 0.0 else abs(TILT_MIN_DEG)
        py = max(-1.0, min(1.0, tilt_deg / tilt_span))
        return _normalize_zero(round(px, 3)), _normalize_zero(round(py, 3))

    def on_wake_word(self) -> HeadFrame:
        """Transition into attentive `LISTENING` state when wake word is heard."""
        if self.state == EyeState.SLEEPING:
            self.eyelid_openness = 0.0
            return self._build_frame(
                Intent.UNKNOWN,
                spoken_reply="Still asleep — say 'wake up' to wake me.",
                blink=False,
                sleeping_gated=True,
            )
        self.state = EyeState.LISTENING
        self.eyelid_openness = 1.0
        return self._build_frame(Intent.UNKNOWN, spoken_reply="Listening.", blink=False)

    def on_thinking(self) -> HeadFrame:
        """Transition into `THINKING` state while STT/LLM runs (gated while SLEEPING)."""
        if self.state == EyeState.SLEEPING:
            self.eyelid_openness = 0.0
            return self._build_frame(
                Intent.UNKNOWN,
                spoken_reply="",
                blink=False,
                sleeping_gated=True,
            )
        self.state = EyeState.THINKING
        self.eyelid_openness = 0.78
        return self._build_frame(Intent.UNKNOWN, spoken_reply="Thinking...", blink=False)

    def _build_frame(
        self,
        intent: Intent,
        *,
        spoken_reply: str,
        blink: bool = False,
        sleeping_gated: bool = False,
    ) -> HeadFrame:
        return HeadFrame(
            schema=FRAME_SCHEMA,
            intent=intent.value,
            state=self.state.value,
            pan_deg=_normalize_zero(round(clamp_pan(self.pan_deg), 2)),
            tilt_deg=_normalize_zero(round(clamp_tilt(self.tilt_deg), 2)),
            pupil_x=_normalize_zero(round(max(-1.0, min(1.0, self.pupil_x)), 3)),
            pupil_y=_normalize_zero(round(max(-1.0, min(1.0, self.pupil_y)), 3)),
            eyelid_openness=_normalize_zero(round(max(0.0, min(1.0, self.eyelid_openness)), 3)),
            blink=blink,
            spoken_reply=spoken_reply,
            sleeping_gated=sleeping_gated,
        )

    def handle_command(self, transcript: str) -> HeadFrame:
        """Route a voice command, update Rocky's pose/eyes, and return an ESP32 frame."""
        parsed = parse_voice_intent(transcript)
        intent = parsed.intent

        # Sleep gating: keep servos still and eyelids closed until explicitly woken up
        # (and never wake on empty/unrecognized speech even when allow_wake_on_command=True).
        if (
            self.state == EyeState.SLEEPING
            and intent not in (Intent.WAKE, Intent.SLEEP)
            and (not self.allow_wake_on_command or intent == Intent.UNKNOWN)
        ):
            return self._build_frame(
                intent,
                spoken_reply="Zzz... I am asleep. Say 'wake up' first.",
                blink=False,
                sleeping_gated=True,
            )

        if intent == Intent.WAKE:
            self.state = EyeState.IDLE
            self.pan_deg = 0.0
            self.tilt_deg = 0.0
            self.pupil_x, self.pupil_y = 0.0, 0.0
            self.eyelid_openness = 1.0
            return self._build_frame(intent, spoken_reply="Good morning! I'm awake.", blink=True)

        if intent == Intent.SLEEP:
            self.state = EyeState.SLEEPING
            self.pan_deg = 0.0
            self.tilt_deg = clamp_tilt(SLEEP_TILT_DEG)
            self.pupil_x, self.pupil_y = 0.0, -0.2
            self.eyelid_openness = 0.0
            return self._build_frame(intent, spoken_reply="Going to sleep. Goodnight.", blink=False)

        if intent == Intent.LOOK_LEFT:
            mag = (
                DEFAULT_LOOK_PAN_DEG
                if parsed.requested_angle_deg is None
                else parsed.requested_angle_deg
            )
            self.pan_deg = clamp_pan(-abs(mag))
            self.tilt_deg = 0.0
            self.state = EyeState.CURIOUS
            self.pupil_x, self.pupil_y = self._pupil_from_pose(self.pan_deg, self.tilt_deg)
            self.eyelid_openness = 1.0
            return self._build_frame(
                intent,
                spoken_reply=f"Looking left ({self.pan_deg:+.0f} deg).",
            )

        if intent == Intent.LOOK_RIGHT:
            mag = (
                DEFAULT_LOOK_PAN_DEG
                if parsed.requested_angle_deg is None
                else parsed.requested_angle_deg
            )
            self.pan_deg = clamp_pan(abs(mag))
            self.tilt_deg = 0.0
            self.state = EyeState.CURIOUS
            self.pupil_x, self.pupil_y = self._pupil_from_pose(self.pan_deg, self.tilt_deg)
            self.eyelid_openness = 1.0
            return self._build_frame(
                intent,
                spoken_reply=f"Looking right ({self.pan_deg:+.0f} deg).",
            )

        if intent == Intent.LOOK_UP:
            mag = (
                DEFAULT_LOOK_UP_DEG
                if parsed.requested_angle_deg is None
                else parsed.requested_angle_deg
            )
            self.pan_deg = 0.0
            self.tilt_deg = clamp_tilt(abs(mag))
            self.state = EyeState.CURIOUS
            self.pupil_x, self.pupil_y = self._pupil_from_pose(self.pan_deg, self.tilt_deg)
            self.eyelid_openness = 1.0
            return self._build_frame(
                intent,
                spoken_reply=f"Looking up ({self.tilt_deg:+.0f} deg).",
            )

        if intent == Intent.LOOK_DOWN:
            mag = (
                abs(DEFAULT_LOOK_DOWN_DEG)
                if parsed.requested_angle_deg is None
                else parsed.requested_angle_deg
            )
            self.pan_deg = 0.0
            self.tilt_deg = clamp_tilt(-abs(mag))
            self.state = EyeState.CURIOUS
            self.pupil_x, self.pupil_y = self._pupil_from_pose(self.pan_deg, self.tilt_deg)
            self.eyelid_openness = 0.85
            return self._build_frame(
                intent,
                spoken_reply=f"Looking down ({self.tilt_deg:+.0f} deg).",
            )

        if intent == Intent.CENTER:
            self.pan_deg = 0.0
            self.tilt_deg = 0.0
            self.state = EyeState.IDLE
            self.pupil_x, self.pupil_y = 0.0, 0.0
            self.eyelid_openness = 1.0
            return self._build_frame(intent, spoken_reply="Centered and ready.")

        # Safe fallback for unknown / unparsed speech: hold current pose, do not actuate.
        self.state = EyeState.THINKING
        self.eyelid_openness = 0.78
        return self._build_frame(
            Intent.UNKNOWN,
            spoken_reply=(
                "I did not catch a head command. Try: look left, look right, "
                "look up, look down, center, go to sleep, or wake up."
            ),
            blink=False,
        )


def render_ascii_face(frame: HeadFrame) -> str:
    """Render a compact ASCII eye-screen & telemetry preview for a `HeadFrame`."""
    if frame.state == EyeState.SLEEPING.value or frame.eyelid_openness <= 0.05:
        eye = " ___ "
        brow = "     "
    elif frame.state == EyeState.THINKING.value:
        eye = " ~o~ "
        brow = " \\ / "
    elif frame.state == EyeState.LISTENING.value:
        eye = " (O) "
        brow = " / \\ "
    elif frame.state == EyeState.SPEAKING.value:
        eye = " ^o^ "
        brow = "  -  "
    else:
        if frame.pupil_x <= -0.35:
            eye = " o   "
        elif frame.pupil_x >= 0.35:
            eye = "   o "
        elif frame.pupil_y >= 0.35:
            eye = "  ^  "
        elif frame.pupil_y <= -0.35:
            eye = "  v  "
        else:
            eye = "  o  "
        brow = " / \\ " if frame.state == EyeState.CURIOUS.value else "     "

    pose_row = (
        f"| [{eye}] [{eye}] |  pan={frame.pan_deg:+.1f} deg  tilt={frame.tilt_deg:+.1f} deg"
        f"  lids={frame.eyelid_openness:.2f}"
    )
    lines = [
        "+-----------------+",
        f"|  {brow}   {brow}  |  state={frame.state} intent={frame.intent}",
        pose_row,
        f"+-----------------+  reply: {frame.spoken_reply}",
    ]
    return "\n".join(lines)


def estimate_monthly_cost(
    interactions_per_day: float = 30.0,
    *,
    days_per_month: int = 30,
    avg_user_audio_sec: float = 6.0,
    avg_input_tokens: int = 400,
    avg_output_tokens: int = 80,
    vision_fraction: float = 0.10,
    vision_tokens_per_frame: int = 800,
    avg_reply_chars: int = 120,
    profile: CostProfile = CLOUD_DEFAULT_PROFILE,
) -> MonthlyCostEstimate:
    """Estimate monthly operating API spend (USD) for Rocky's voice+vision loop.

    Default cloud parameters (30 interactions/day x 30 days = 900 turns/month,
    6 s STT audio, 400 in / 80 out tokens, 10% camera snaps, 120-char TTS reply)
    reproduce Casey G's ~$2.25/month cloud benchmark (~$2.27/mo with vision,
    ~$2.26/mo audio-only), while `LOCAL_DEFAULT_PROFILE` (Whisper+Gemma+XTTS)
    evaluates to $0.00/month API spend.
    """
    interactions = _require_finite_number("interactions_per_day", interactions_per_day)
    days = _require_int_value("days_per_month", days_per_month)
    audio_sec = _require_finite_number("avg_user_audio_sec", avg_user_audio_sec)
    in_tok = _require_int_value("avg_input_tokens", avg_input_tokens)
    out_tok = _require_int_value("avg_output_tokens", avg_output_tokens)
    vis_frac = _require_finite_number("vision_fraction", vision_fraction)
    vis_tok = _require_int_value("vision_tokens_per_frame", vision_tokens_per_frame)
    reply_chars = _require_int_value("avg_reply_chars", avg_reply_chars)

    if not isinstance(profile, CostProfile):
        raise TypeError(f"profile must be a CostProfile (got {_safe_repr(profile)})")
    if interactions < 0.0 or interactions > _MAX_INTERACTIONS_PER_DAY:
        raise ValueError(
            f"interactions_per_day must be in [0, {_MAX_INTERACTIONS_PER_DAY:.0f}]"
        )
    if days <= 0 or days > _MAX_DAYS_PER_MONTH:
        raise ValueError(f"days_per_month must be in [1, {_MAX_DAYS_PER_MONTH}]")
    if audio_sec < 0.0 or audio_sec > _MAX_AVG_AUDIO_SEC:
        raise ValueError(f"avg_user_audio_sec must be in [0, {_MAX_AVG_AUDIO_SEC:.0f}]")
    if (
        in_tok < 0
        or out_tok < 0
        or reply_chars < 0
        or in_tok > _MAX_TOKEN_OR_CHAR_COUNT
        or out_tok > _MAX_TOKEN_OR_CHAR_COUNT
        or reply_chars > _MAX_TOKEN_OR_CHAR_COUNT
    ):
        raise ValueError(
            f"token and character counts must be in [0, {_MAX_TOKEN_OR_CHAR_COUNT}]"
        )
    if not (0.0 <= vis_frac <= 1.0):
        raise ValueError("vision_fraction must be between 0.0 and 1.0")
    if vis_tok < 0 or vis_tok > _MAX_TOKEN_OR_CHAR_COUNT:
        raise ValueError(
            f"vision_tokens_per_frame must be in [0, {_MAX_TOKEN_OR_CHAR_COUNT}]"
        )

    monthly_interactions = interactions * float(days)
    stt_minutes = monthly_interactions * (audio_sec / 60.0)
    stt_usd = stt_minutes * profile.stt_usd_per_min

    llm_in_usd = (monthly_interactions * in_tok / 1_000_000.0) * (
        profile.llm_input_usd_per_1m
    )
    llm_out_usd = (monthly_interactions * out_tok / 1_000_000.0) * (
        profile.llm_output_usd_per_1m
    )
    llm_usd = llm_in_usd + llm_out_usd

    vision_tokens = monthly_interactions * vis_frac * vis_tok
    vision_usd = (vision_tokens / 1_000_000.0) * profile.llm_input_usd_per_1m

    tts_usd = (monthly_interactions * reply_chars / 1_000_000.0) * (
        profile.tts_usd_per_1m_chars
    )

    total_usd = stt_usd + llm_usd + vision_usd + tts_usd
    for label, amount in (
        ("monthly_interactions", monthly_interactions),
        ("stt_usd", stt_usd),
        ("llm_usd", llm_usd),
        ("vision_usd", vision_usd),
        ("tts_usd", tts_usd),
        ("total_usd", total_usd),
    ):
        if not math.isfinite(amount):
            raise ValueError(f"Cost calculation overflowed: {label} is non-finite")
    return MonthlyCostEstimate(
        profile_name=profile.name,
        mode=profile.mode,
        interactions_per_day=interactions,
        days_per_month=days,
        monthly_interactions=monthly_interactions,
        stt_usd=round(stt_usd, 4),
        llm_usd=round(llm_usd, 4),
        vision_usd=round(vision_usd, 4),
        tts_usd=round(tts_usd, 4),
        total_usd=round(total_usd, 4),
        notes=profile.notes,
    )


def compare_cloud_vs_local(
    interactions_per_day: float = 30.0,
    **kwargs: Any,
) -> dict[str, MonthlyCostEstimate]:
    """Compare cloud voice-loop cost against $0.00/mo local Whisper+Gemma+XTTS."""
    cloud = estimate_monthly_cost(
        interactions_per_day,
        profile=CLOUD_DEFAULT_PROFILE,
        **kwargs,
    )
    local = estimate_monthly_cost(
        interactions_per_day,
        profile=LOCAL_DEFAULT_PROFILE,
        **kwargs,
    )
    return {"cloud": cloud, "local": local}


def _format_cost_report(comparison: dict[str, MonthlyCostEstimate]) -> str:
    cloud = comparison["cloud"]
    local = comparison["local"]
    header = (
        f"Rocky Monthly Operating Cost ({cloud.interactions_per_day:.0f} turns/day, "
        f"{cloud.monthly_interactions:.0f} turns/month):"
    )
    cloud_line = (
        f"  Cloud API stack : ${cloud.total_usd:.2f}/mo "
        f"(STT ${cloud.stt_usd:.2f} | LLM ${cloud.llm_usd:.2f} | "
        f"Vision ${cloud.vision_usd:.2f} | TTS ${cloud.tts_usd:.2f})"
    )
    lines = [
        header,
        cloud_line,
        f"  Local stack     : ${local.total_usd:.2f}/mo (Whisper + Gemma + XTTS; $0 API)",
        f"  Cloud note      : {cloud.notes}",
        f"  Local note      : {local.notes}",
    ]
    return "\n".join(lines)


def _run_demo(*, as_json: bool = False) -> list[HeadFrame]:
    brain = RockyBrain()
    script = [
        "look left",
        "look right",
        "look up",
        "look down",
        "center",
        "go to sleep",
        "look left",
        "wake up",
        "make me espresso",
    ]
    frames: list[HeadFrame] = []
    for line in script:
        frame = brain.handle_command(line)
        frames.append(frame)
        if not as_json:
            print(f">>> {line}")
            print(render_ascii_face(frame))
            print(f"    JSON: {frame.to_esp32_json()}")
    if as_json:
        print(json.dumps([f.to_dict() for f in frames], indent=2, allow_nan=False))
    return frames


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Rocky desk companion voice-intent router & monthly cost calculator.",
    )
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument(
        "--command",
        type=str,
        help="Route a single voice command and print the ESP32 JSON frame.",
    )
    parser.add_argument(
        "--ascii",
        action="store_true",
        help="Include an ASCII eye-screen preview alongside JSON output.",
    )
    mode_group.add_argument(
        "--demo",
        action="store_true",
        help="Run a scripted tour of all documented voice commands + sleep gating + fallback.",
    )
    mode_group.add_argument(
        "--cost",
        action="store_true",
        help="Print cloud (~$2.25/mo) vs local ($0/mo Whisper+Gemma+XTTS) cost comparison.",
    )
    parser.add_argument(
        "--interactions-per-day",
        type=_non_negative_finite_float_arg,
        default=None,
        help="Average daily voice interactions for --cost (default: 30).",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        dest="json_only",
        help="Emit machine-readable JSON output.",
    )
    args = parser.parse_args(argv)

    if args.ascii and args.command is None:
        parser.error("--ascii is only valid with --command.")
    if args.ascii and args.json_only:
        parser.error("--ascii cannot be combined with --json.")
    if args.interactions_per_day is not None and not args.cost:
        parser.error("--interactions-per-day is only valid with --cost.")
    if args.json_only and not (args.cost or args.demo or args.command is not None):
        parser.error("--json requires one of --command, --demo, or --cost.")

    if args.cost:
        try:
            interactions = 30.0 if args.interactions_per_day is None else args.interactions_per_day
            comparison = compare_cloud_vs_local(interactions)
            if args.json_only:
                payload = {k: v.to_dict() for k, v in comparison.items()}
                rendered = json.dumps(payload, indent=2, allow_nan=False)
            else:
                rendered = _format_cost_report(comparison)
        except ValueError as exc:
            parser.error(str(exc))
        print(rendered)
        return 0

    if args.demo:
        _run_demo(as_json=args.json_only)
        return 0

    if args.command is not None:
        brain = RockyBrain()
        frame = brain.handle_command(args.command)
        if args.ascii and not args.json_only:
            print(render_ascii_face(frame))
        print(frame.to_esp32_json())
        return 0

    parser.print_help()
    return 0


if __name__ == "__main__":
    sys.exit(main())
