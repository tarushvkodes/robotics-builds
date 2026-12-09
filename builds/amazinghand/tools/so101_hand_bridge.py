#!/usr/bin/env python3
"""SO-101 <-> Pollen Robotics AmazingHand (SCS0009) kinematics & protocol bridge.

Stdlib-only Python 3.11+ library and CLI that bridges normalized LeRobot SO-101
gripper commands (or full 8-DOF finger targets) to Feetech SCS0009 serial-bus
micro servos while enforcing every AmazingHand hardware safety guardrail:

1. Servo variant guard: single-axis SCS0009-C001 only (rejects dual-axis C013).
2. Rail voltage guard: 6 V-class servo (4.0-7.4 V, rated 5.0 V; rejects 12 V rail).
3. Dual-hand & SO-101 bus ID collision guard (right: 1..8, left: 9..16; rejects
   overlapping IDs on the same bus, including SO-101 STS IDs 1..6 if shared).
4. Analytical 2-servo differential-linkage finger kinematics with exact inverse
   round-trip (< 1e-9 deg) and mechanical joint clamping.
5. Big-endian Feetech SCS UART packet encoding (distinct from SO-101 little-endian
   STS packets) with a SimulatedSCSBus adapter for hardware-free pre-flight testing.

Status note: Simulation and pre-flight engineering layer only — no physical
AmazingHand servos have been ordered or bench-tested yet.
"""

from __future__ import annotations

import argparse
import copy
import csv
import json
import math
import re
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from decimal import ROUND_HALF_UP, Decimal
from fractions import Fraction
from pathlib import Path
from types import MappingProxyType
from typing import Any, Literal, Protocol

HandSide = Literal["right", "left"]
FingerName = Literal["index", "middle", "ring", "thumb"]
ProtocolType = Literal["SCS", "STS"]
GripperScale = Literal["percent", "unit"]

FINGER_NAMES: tuple[FingerName, ...] = ("index", "middle", "ring", "thumb")

# Hardware constants for Feetech SCS0009 micro serial-bus servo
SCS0009_MODEL = "SCS0009"
SCS0009_ALLOWED_VARIANT = "C001"
SCS0009_FORBIDDEN_VARIANTS: frozenset[str] = frozenset({"C013"})
SCS0009_MIN_VOLTAGE_V = 4.0
SCS0009_NOMINAL_VOLTAGE_V = 5.0
SCS0009_MAX_VOLTAGE_V = 7.4
SCS0009_MIN_TICK = 0
SCS0009_MAX_TICK = 1023
SCS0009_CENTER_TICK = 512
SCS0009_TRAVEL_DEG = 300.0
SCS0009_HALF_TRAVEL_DEG = SCS0009_TRAVEL_DEG / 2.0
SCS_BROADCAST_ID = 0xFE
SCS_MAX_SERVO_ID = 253

# Feetech SCS protocol constants (big-endian 16-bit registers; distinct from STS little-endian)
SCS_HEADER = b"\xff\xff"
SCS_INST_WRITE = 0x03
SCS_REG_GOAL_POSITION = 0x2A

# Canonical non-colliding IDs
DEFAULT_RIGHT_START_ID = 1  # IDs 1..8
DEFAULT_LEFT_START_ID = 9  # IDs 9..16
DEFAULT_SO101_STS_IDS: tuple[int, ...] = (1, 2, 3, 4, 5, 6)
SERVOS_PER_FINGER = 2
SERVOS_PER_HAND = len(FINGER_NAMES) * SERVOS_PER_FINGER  # 8

_SCS0009_PREFIX_RE = re.compile(r"^SCS0009[-_\s]*")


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


def _safe_label(value: object) -> str:
    """Safely extract plain built-in str text even from raising str subclasses."""
    if isinstance(value, str):
        try:
            return str.__str__(value)
        except Exception:  # noqa: BLE001
            return _safe_repr(value)
    return _safe_repr(value)


def _require_bus_name(name: str, value: object) -> str:
    """Validate and normalize a serial bus name to a non-empty stripped plain str."""
    if not isinstance(value, str):
        raise TypeError(f"{name} must be a non-empty string, got {_safe_repr(value)}.")
    try:
        plain = str.__str__(value).strip()
    except Exception as exc:
        raise TypeError(f"{name} must be a non-empty string, got {_safe_repr(value)}.") from exc
    if not plain:
        raise ValueError(f"{name} must be a non-empty string, got {_safe_repr(value)}.")
    return plain


class _FrozenMapping(Mapping[Any, Any]):
    """Immutable, picklable, deepcopy-compatible mapping backed by MappingProxyType."""

    __slots__ = ("_data",)

    def __init__(self, items: Any = (), /, **kwargs: Any) -> None:
        if hasattr(self, "_data"):
            raise AttributeError("_FrozenMapping is immutable")
        object.__setattr__(self, "_data", MappingProxyType(dict(items, **kwargs)))

    def __getitem__(self, key: Any) -> Any:
        return self._data[key]

    def __iter__(self) -> Any:
        return iter(self._data)

    def __len__(self) -> int:
        return len(self._data)

    def __contains__(self, key: object) -> bool:
        return key in self._data

    def __eq__(self, other: object) -> bool:
        if isinstance(other, _FrozenMapping):
            return self._data == other._data
        if isinstance(other, Mapping):
            return dict(self._data) == dict(other)
        return NotImplemented

    def __hash__(self) -> int:
        return hash(frozenset(self._data.items()))

    def __repr__(self) -> str:
        return f"_FrozenMapping({dict(self._data)!r})"

    def __setattr__(self, name: str, value: Any) -> None:
        raise AttributeError("_FrozenMapping is immutable")

    def __delattr__(self, name: str) -> None:
        raise AttributeError("_FrozenMapping is immutable")

    def __reduce_ex__(self, protocol: Any) -> tuple[Any, ...]:
        return (_FrozenMapping, (tuple(self._data.items()),))

    def __reduce__(self) -> tuple[Any, ...]:
        return (_FrozenMapping, (tuple(self._data.items()),))

    def __copy__(self) -> _FrozenMapping:
        return _FrozenMapping(self._data)

    def __deepcopy__(self, memo: dict[int, Any]) -> _FrozenMapping:
        dup = _FrozenMapping(
            (copy.deepcopy(k, memo), copy.deepcopy(v, memo)) for k, v in self._data.items()
        )
        memo[id(self)] = dup
        return dup


class _BusRegistryView(Mapping[str, Any]):
    """Read-only, explicitly unhashable view over mutable SCSBusAdapter instances."""

    __slots__ = ("_data",)
    __hash__ = None  # type: ignore[assignment]

    def __init__(self, buses: Mapping[str, Any]) -> None:
        if hasattr(self, "_data"):
            raise AttributeError("_BusRegistryView is immutable")
        object.__setattr__(self, "_data", MappingProxyType(dict(buses)))

    def __getitem__(self, key: str) -> Any:
        return self._data[key]

    def __iter__(self) -> Any:
        return iter(self._data)

    def __len__(self) -> int:
        return len(self._data)

    def __contains__(self, key: object) -> bool:
        return key in self._data

    def __eq__(self, other: object) -> bool:
        if isinstance(other, _BusRegistryView):
            return self._data == other._data
        if isinstance(other, Mapping):
            return dict(self._data) == dict(other)
        return NotImplemented

    def __repr__(self) -> str:
        return f"_BusRegistryView({dict(self._data)!r})"

    def __setattr__(self, name: str, value: Any) -> None:
        raise AttributeError("_BusRegistryView is immutable")

    def __delattr__(self, name: str) -> None:
        raise AttributeError("_BusRegistryView is immutable")

    def __copy__(self) -> _BusRegistryView:
        return _BusRegistryView(self._data)

    def __reduce_ex__(self, protocol: Any) -> tuple[Any, ...]:
        return (_BusRegistryView, (dict(self._data),))

    def __reduce__(self) -> tuple[Any, ...]:
        return (_BusRegistryView, (dict(self._data),))


def _require_finite_float(
    name: str,
    value: object,
    *,
    error_cls: type[ValueError] = ValueError,
) -> float:
    """Validate that ``value`` is a finite real float (rejecting bool, NaN, +/-Inf, Mock, and overflow)."""
    if isinstance(value, bool):
        raise error_cls(f"{name} must be a finite real number, got {_safe_repr(value)}.")
    if isinstance(value, float):
        try:
            fval = float.__float__(value)
        except TypeError as exc:
            raise error_cls(
                f"{name} must be a finite real number, got {_safe_repr(value)}."
            ) from exc
    elif isinstance(value, int):
        try:
            fval = float(int.__index__(value))
        except TypeError as exc:
            raise error_cls(
                f"{name} must be a finite real number, got {_safe_repr(value)}."
            ) from exc
        except OverflowError as exc:
            raise error_cls(f"{name} overflows IEEE-754 float: {_safe_repr(value)}.") from exc
    else:
        raise error_cls(f"{name} must be a finite real number, got {_safe_repr(value)}.")
    if not math.isfinite(fval):
        raise error_cls(f"{name} must be a finite real number, got {_safe_repr(value)}.")
    return fval


def _require_int(name: str, value: object) -> int:
    """Validate that ``value`` is an integer and return a plain Python int (rejecting bool and spoofed ints)."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{name} must be an integer, got {_safe_repr(value)}.")
    try:
        ival = int.__index__(value)
    except TypeError as exc:
        raise TypeError(f"{name} must be an integer, got {_safe_repr(value)}.") from exc
    return ival


def _require_hand_side(hand_side: object) -> HandSide:
    """Validate that ``hand_side`` is strictly lowercase 'right' or 'left' and return a plain str."""
    raw: str | None = None
    if isinstance(hand_side, str):
        try:
            raw = str.__str__(hand_side)
        except Exception:  # noqa: BLE001
            raw = None
    if raw == "right":
        return "right"
    if raw == "left":
        return "left"
    raise ValueError(f"Invalid hand side {_safe_repr(hand_side)}; expected 'right' or 'left'.")


def _format_voltage_precise(v: float) -> str:
    """Format voltage cleanly without rounding out-of-range values onto [4.0, 7.4] or emitting '-0.00'."""
    if v == 0.0:
        return "0.00"
    formatted_2 = f"{v:.2f}"
    rounded = float(formatted_2)
    out_of_range = v < SCS0009_MIN_VOLTAGE_V or v > SCS0009_MAX_VOLTAGE_V
    formatted_in_range = SCS0009_MIN_VOLTAGE_V <= rounded <= SCS0009_MAX_VOLTAGE_V
    if out_of_range and formatted_in_range:
        return repr(v)
    if v < 10.0 and rounded >= 10.0:
        return repr(v)
    if formatted_2 != "-0.00" and rounded != 0.0:
        if abs(rounded - v) <= 1e-12:
            return formatted_2
        if abs(rounded - v) <= 1e-6 and not formatted_in_range and abs(v) >= 0.01:
            return formatted_2
    return repr(v)


def _finite_float_arg(raw: str) -> float:
    """Argparse type validator enforcing finite real floating-point inputs."""
    try:
        val = float(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid float value: {raw!r}") from exc
    if not math.isfinite(val):
        raise argparse.ArgumentTypeError(f"value must be finite (got {raw!r})")
    return val


class HardwareSafetyError(ValueError):
    """Base exception for AmazingHand hardware/electrical safety violations."""


class ServoVariantError(HardwareSafetyError):
    """Raised when an incompatible SCS0009 variant (such as dual-axis C013) is configured."""


class RailVoltageError(HardwareSafetyError):
    """Raised when supply rail voltage is outside the SCS0009 4.0-7.4 V safe window."""


class BusCollisionError(HardwareSafetyError):
    """Raised when two servos on the same serial bus share an ID."""


@dataclass(frozen=True)
class DifferentialKinematicsParams:
    """Analytical parallel-linkage kinematics parameters for one AmazingHand finger.

    In Pollen Robotics' AmazingHand palm, two SCS0009 micro servos sit symmetrically
    behind each finger and drive M2 L19 ball-joint pushrods to the finger gimbal:
      - Opposite mirrored horn rotations move both pushrods together -> flexion/extension.
      - Same-sense horn rotations push one rod while pulling the other -> abduction/adduction.
    """

    k_flex: float = 1.0
    k_abd: float = 1.0
    flex_min_deg: float = -15.0
    flex_max_deg: float = 95.0
    abd_min_deg: float = -25.0
    abd_max_deg: float = 25.0
    servo_min_deg: float = -105.0
    servo_max_deg: float = 105.0

    def __post_init__(self) -> None:
        k_flex = _require_finite_float("k_flex", self.k_flex)
        k_abd = _require_finite_float("k_abd", self.k_abd)
        flex_min = _require_finite_float("flex_min_deg", self.flex_min_deg)
        flex_max = _require_finite_float("flex_max_deg", self.flex_max_deg)
        abd_min = _require_finite_float("abd_min_deg", self.abd_min_deg)
        abd_max = _require_finite_float("abd_max_deg", self.abd_max_deg)
        servo_min = _require_finite_float("servo_min_deg", self.servo_min_deg)
        servo_max = _require_finite_float("servo_max_deg", self.servo_max_deg)
        object.__setattr__(self, "k_flex", k_flex)
        object.__setattr__(self, "k_abd", k_abd)
        object.__setattr__(self, "flex_min_deg", flex_min)
        object.__setattr__(self, "flex_max_deg", flex_max)
        object.__setattr__(self, "abd_min_deg", abd_min)
        object.__setattr__(self, "abd_max_deg", abd_max)
        object.__setattr__(self, "servo_min_deg", servo_min)
        object.__setattr__(self, "servo_max_deg", servo_max)
        if k_flex <= 0.0 or k_abd <= 0.0:
            raise ValueError("Kinematics transmission gains k_flex and k_abd must be positive.")
        if flex_min >= flex_max:
            raise ValueError("flex_min_deg must be strictly less than flex_max_deg.")
        if abd_min >= abd_max:
            raise ValueError("abd_min_deg must be strictly less than abd_max_deg.")
        if servo_min >= servo_max:
            raise ValueError("servo_min_deg must be strictly less than servo_max_deg.")
        if servo_min < -SCS0009_HALF_TRAVEL_DEG or servo_max > SCS0009_HALF_TRAVEL_DEG:
            raise ValueError(
                f"servo_min_deg/servo_max_deg ({servo_min}, {servo_max}) must stay within the "
                f"SCS0009 +/-{SCS0009_HALF_TRAVEL_DEG:g} deg (0..1023 tick) window."
            )
        if not _feasible_uv_polygon(self, 1.0) or not _feasible_uv_polygon(self, -1.0):
            raise ValueError(
                f"Servo window ({servo_min}, {servo_max}) has no feasible pose inside finger "
                f"limits flex=[{flex_min}, {flex_max}], abd=[{abd_min}, {abd_max}]."
            )


def _clip_polygon_axis_exact(
    poly: list[tuple[Fraction, Fraction]],
    axis: int,
    bound: Fraction,
    *,
    keep_ge: bool,
) -> list[tuple[Fraction, Fraction]]:
    """Exact zero-tolerance axis-aligned half-plane clip in Fraction arithmetic."""
    if not poly:
        return []
    out: list[tuple[Fraction, Fraction]] = []
    n = len(poly)
    for i in range(n):
        p1 = poly[i]
        p2 = poly[(i + 1) % n]
        v1 = p1[axis]
        v2 = p2[axis]
        in1 = (v1 >= bound) if keep_ge else (v1 <= bound)
        in2 = (v2 >= bound) if keep_ge else (v2 <= bound)
        if in1 and in2:
            out.append(p2)
        elif in1 != in2:
            t = (bound - v1) / (v2 - v1)
            other = 1 - axis
            o_val = p1[other] + t * (p2[other] - p1[other])
            inter = (bound, o_val) if axis == 0 else (o_val, bound)
            out.append(inter)
            if in2:
                out.append(p2)
    dedup: list[tuple[Fraction, Fraction]] = []
    for pt in out:
        if not dedup or pt != dedup[-1]:
            dedup.append(pt)
    if len(dedup) > 1 and dedup[0] == dedup[-1]:
        dedup.pop()
    return dedup


def _feasible_uv_polygon_exact(
    p: DifferentialKinematicsParams, lateral_sign: float
) -> list[tuple[Fraction, Fraction]]:
    """Exact Fraction vertices of the feasible (u = k_flex*flex, v = k_abd*signed_abd) polygon."""
    s_min = Fraction(p.servo_min_deg)
    s_max = Fraction(p.servo_max_deg)
    mid = (s_min + s_max) / 2
    half = (s_max - s_min) / 2
    poly: list[tuple[Fraction, Fraction]] = [
        (Fraction(0), s_min),
        (half, mid),
        (Fraction(0), s_max),
        (-half, mid),
    ]

    kf = Fraction(p.k_flex)
    ka = Fraction(p.k_abd)
    u_min = kf * Fraction(p.flex_min_deg)
    u_max = kf * Fraction(p.flex_max_deg)
    if lateral_sign > 0.0:
        v_min = ka * Fraction(p.abd_min_deg)
        v_max = ka * Fraction(p.abd_max_deg)
    else:
        v_min = -ka * Fraction(p.abd_max_deg)
        v_max = -ka * Fraction(p.abd_min_deg)

    if u_min > half or u_max < -half or v_min > s_max or v_max < s_min:
        return []
    if u_min > -half:
        poly = _clip_polygon_axis_exact(poly, 0, u_min, keep_ge=True)
    if u_max < half:
        poly = _clip_polygon_axis_exact(poly, 0, u_max, keep_ge=False)
    if v_min > s_min:
        poly = _clip_polygon_axis_exact(poly, 1, v_min, keep_ge=True)
    if v_max < s_max:
        poly = _clip_polygon_axis_exact(poly, 1, v_max, keep_ge=False)
    if not poly:
        return []
    sign_f = Fraction(1 if lateral_sign > 0.0 else -1)
    for u, v in poly:
        try:
            uf, vf = float(u), float(v)
            jf = float(u / kf)
            ja = float(sign_f * v / ka)
        except OverflowError:
            return []
        if not (math.isfinite(uf) and math.isfinite(vf) and math.isfinite(jf) and math.isfinite(ja)):
            return []
    return poly


def _feasible_uv_polygon(
    p: DifferentialKinematicsParams, lateral_sign: float
) -> list[tuple[float, float]]:
    """Vertices of the feasible (u = k_flex*flex, v = k_abd*signed_abd) convex polygon."""
    return [(float(u), float(v)) for u, v in _feasible_uv_polygon_exact(p, lateral_sign)]


def _project_pose_exact(
    flex_deg: float,
    abd_deg: float,
    p: DifferentialKinematicsParams,
    lateral_sign: float,
) -> tuple[Fraction, Fraction]:
    """Exact Euclidean projection onto the feasible joint polygon in Fraction arithmetic."""
    uv_exact = _feasible_uv_polygon_exact(p, lateral_sign)
    if not uv_exact:
        raise ValueError("Feasible finger pose polygon is empty.")
    kf = Fraction(p.k_flex)
    ka = Fraction(p.k_abd)
    sign_f = Fraction(1 if lateral_sign > 0.0 else -1)
    joint_poly = [(u / kf, sign_f * v / ka) for u, v in uv_exact]
    if len(joint_poly) == 1:
        return joint_poly[0]

    qx = Fraction(flex_deg)
    qy = Fraction(abd_deg)
    best_pt = joint_poly[0]
    best_d2 = (best_pt[0] - qx) ** 2 + (best_pt[1] - qy) ** 2
    n = len(joint_poly)
    for i in range(n):
        x1, y1 = joint_poly[i]
        x2, y2 = joint_poly[(i + 1) % n]
        d2_v = (x1 - qx) ** 2 + (y1 - qy) ** 2
        if d2_v < best_d2:
            best_d2 = d2_v
            best_pt = (x1, y1)
        dx = x2 - x1
        dy = y2 - y1
        edge_d2 = dx * dx + dy * dy
        if edge_d2 == 0:
            continue
        t = ((qx - x1) * dx + (qy - y1) * dy) / edge_d2
        if 0 < t < 1:
            cx = x1 + t * dx
            cy = y1 + t * dy
            d2_e = (cx - qx) ** 2 + (cy - qy) ** 2
            if d2_e < best_d2:
                best_d2 = d2_e
                best_pt = (cx, cy)
    return best_pt


@dataclass(frozen=True)
class FingerPose:
    """2-DOF finger pose in degrees (flexion positive = closing, abduction positive = outward)."""

    flex_deg: float
    abd_deg: float = 0.0

    def __post_init__(self) -> None:
        object.__setattr__(self, "flex_deg", _require_finite_float("flex_deg", self.flex_deg))
        object.__setattr__(self, "abd_deg", _require_finite_float("abd_deg", self.abd_deg))


@dataclass(frozen=True)
class ServoPairAngles:
    """Coupled differential servo horn angles (degrees from neutral center) for one finger."""

    servo_a_deg: float
    servo_b_deg: float
    clamped: bool = False

    def __post_init__(self) -> None:
        object.__setattr__(self, "servo_a_deg", _require_finite_float("servo_a_deg", self.servo_a_deg))
        object.__setattr__(self, "servo_b_deg", _require_finite_float("servo_b_deg", self.servo_b_deg))
        if not isinstance(self.clamped, bool):
            raise TypeError(f"clamped must be a bool, got {_safe_repr(self.clamped)}.")


@dataclass(frozen=True)
class HandConfig:
    """Configuration for a single 8-DOF AmazingHand instance."""

    side: HandSide = "right"
    bus_name: str = "scs_hand_bus"
    start_id: int | None = None
    supply_voltage_v: float = SCS0009_NOMINAL_VOLTAGE_V
    servo_variant: str = SCS0009_ALLOWED_VARIANT

    def __post_init__(self) -> None:
        object.__setattr__(self, "side", _require_hand_side(self.side))
        object.__setattr__(self, "bus_name", _require_bus_name("bus_name", self.bus_name))
        if self.start_id is not None:
            object.__setattr__(self, "start_id", _require_int("start_id", self.start_id))
        object.__setattr__(
            self,
            "supply_voltage_v",
            _require_finite_float("supply_voltage_v", self.supply_voltage_v, error_cls=RailVoltageError),
        )
        if not isinstance(self.servo_variant, str):
            raise ServoVariantError(
                f"SCS0009 variant must be a string, got {_safe_repr(self.servo_variant)}."
            )
        object.__setattr__(self, "servo_variant", _safe_label(self.servo_variant))

    def resolved_start_id(self) -> int:
        if self.start_id is not None:
            return _require_int("start_id", self.start_id)
        return DEFAULT_RIGHT_START_ID if self.side == "right" else DEFAULT_LEFT_START_ID


@dataclass(frozen=True)
class BusValidationReport:
    """Result of validating one or two AmazingHands and optional SO-101 bus sharing."""

    valid: bool
    allocations: Mapping[str, Mapping[FingerName, tuple[int, int]]]
    servo_count: int
    warnings: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.valid, bool):
            raise TypeError(f"valid must be a bool, got {_safe_repr(self.valid)}.")
        if not isinstance(self.allocations, Mapping):
            raise TypeError(
                f"allocations must be a Mapping, got {_safe_repr(self.allocations)}."
            )
        normalized_allocs: dict[str, _FrozenMapping[FingerName, tuple[int, int]]] = {}
        for side, fmap in self.allocations.items():
            if not isinstance(side, str):
                raise TypeError(f"allocations key must be a str, got {_safe_repr(side)}.")
            if not isinstance(fmap, Mapping):
                raise TypeError(
                    f"allocations[{_safe_repr(side)}] must be a Mapping, got {_safe_repr(fmap)}."
                )
            clean_fmap: dict[FingerName, tuple[int, int]] = {}
            for finger, pair in fmap.items():
                if not isinstance(finger, str):
                    raise TypeError(
                        f"allocations[{_safe_repr(side)}] finger key must be a str, got {_safe_repr(finger)}."
                    )
                if isinstance(
                    pair, (str, bytes, bytearray, memoryview, range, Mapping, set, frozenset)
                ) or not isinstance(pair, Sequence):
                    raise TypeError(
                        f"allocations[{_safe_repr(side)}][{_safe_repr(finger)}] must be a 2-int sequence, "
                        f"got {_safe_repr(pair)}."
                    )
                if len(pair) != 2:
                    raise ValueError(
                        f"allocations[{_safe_repr(side)}][{_safe_repr(finger)}] must have 2 servo IDs, "
                        f"got {len(pair)}."
                    )
                clean_fmap[str.__str__(finger)] = (  # type: ignore[index]
                    _require_int(f"allocations[{side!r}][{finger!r}][0]", pair[0]),
                    _require_int(f"allocations[{side!r}][{finger!r}][1]", pair[1]),
                )
            normalized_allocs[str.__str__(side)] = _FrozenMapping(clean_fmap)
        object.__setattr__(self, "allocations", _FrozenMapping(normalized_allocs))
        sc = _require_int("servo_count", self.servo_count)
        if sc < 0:
            raise ValueError(f"servo_count must be >= 0, got {_safe_int_str(sc)}.")
        object.__setattr__(self, "servo_count", sc)
        if isinstance(self.warnings, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            self.warnings, Sequence
        ):
            raise TypeError(
                f"warnings must be a sequence of strings, got {_safe_repr(self.warnings)}."
            )
        frozen_warnings: list[str] = []
        for idx, item in enumerate(self.warnings):
            if not isinstance(item, str):
                raise TypeError(
                    f"warnings[{idx}] must be a str, got {_safe_repr(item)}."
                )
            frozen_warnings.append(str.__str__(item))
        object.__setattr__(self, "warnings", tuple(frozen_warnings))

    def to_dict(self) -> dict[str, Any]:
        """Return a plain, JSON-serializable dictionary representation of this report."""
        return {
            "valid": self.valid,
            "allocations": {
                side: {finger: list(pair) for finger, pair in fmap.items()}
                for side, fmap in self.allocations.items()
            },
            "servo_count": self.servo_count,
            "warnings": list(self.warnings),
        }


@dataclass(frozen=True)
class BridgeCommandResult:
    """Encoded output from commanding an AmazingHand through the bridge."""

    hand_side: HandSide
    finger_poses: Mapping[FingerName, FingerPose]
    servo_angles_deg: Mapping[int, float]
    servo_ticks: Mapping[int, int]
    packets: Mapping[int, bytes]
    any_clamped: bool

    def __post_init__(self) -> None:
        valid_side = _require_hand_side(self.hand_side)
        object.__setattr__(self, "hand_side", valid_side)
        if not isinstance(self.any_clamped, bool):
            raise TypeError(f"any_clamped must be a bool, got {_safe_repr(self.any_clamped)}.")
        if not isinstance(self.finger_poses, Mapping):
            raise TypeError(
                f"finger_poses must be a Mapping, got {_safe_repr(self.finger_poses)}."
            )
        clean_poses: dict[FingerName, FingerPose] = {}
        for finger, pose in self.finger_poses.items():
            if not isinstance(finger, str):
                raise TypeError(f"finger_poses key must be a str, got {_safe_repr(finger)}.")
            if not isinstance(pose, FingerPose):
                raise TypeError(
                    f"finger_poses[{_safe_repr(finger)}] must be a FingerPose, got {_safe_repr(pose)}."
                )
            clean_poses[str.__str__(finger)] = pose  # type: ignore[index]
        object.__setattr__(self, "finger_poses", _FrozenMapping(clean_poses))

        if not isinstance(self.servo_angles_deg, Mapping):
            raise TypeError(
                f"servo_angles_deg must be a Mapping, got {_safe_repr(self.servo_angles_deg)}."
            )
        clean_angles: dict[int, float] = {}
        for sid, deg in self.servo_angles_deg.items():
            clean_angles[_require_int("servo_angles_deg key", sid)] = _require_finite_float(
                f"servo_angles_deg[{sid!r}]", deg
            )
        object.__setattr__(self, "servo_angles_deg", _FrozenMapping(clean_angles))

        if not isinstance(self.servo_ticks, Mapping):
            raise TypeError(f"servo_ticks must be a Mapping, got {_safe_repr(self.servo_ticks)}.")
        clean_ticks: dict[int, int] = {}
        for sid, tick in self.servo_ticks.items():
            clean_ticks[_require_int("servo_ticks key", sid)] = _require_int(
                f"servo_ticks[{sid!r}]", tick
            )
        object.__setattr__(self, "servo_ticks", _FrozenMapping(clean_ticks))

        if not isinstance(self.packets, Mapping):
            raise TypeError(f"packets must be a Mapping, got {_safe_repr(self.packets)}.")
        clean_packets: dict[int, bytes] = {}
        for sid, pkt in self.packets.items():
            if not isinstance(pkt, bytes):
                raise TypeError(
                    f"packets[{_safe_repr(sid)}] must be immutable bytes, got {_safe_repr(pkt)}."
                )
            clean_packets[_require_int("packets key", sid)] = bytes(pkt)
        object.__setattr__(self, "packets", _FrozenMapping(clean_packets))

    def to_dict(self) -> dict[str, Any]:
        """Return a plain, JSON-serializable dictionary representation of this command result."""
        return {
            "hand_side": self.hand_side,
            "finger_poses": {
                finger: {"flex_deg": pose.flex_deg, "abd_deg": pose.abd_deg}
                for finger, pose in self.finger_poses.items()
            },
            "servo_angles_deg": dict(self.servo_angles_deg),
            "servo_ticks": dict(self.servo_ticks),
            "packets": {sid: pkt.hex(" ") for sid, pkt in self.packets.items()},
            "any_clamped": self.any_clamped,
        }


# Soft-grip preset poses tailored for flexible Filaflex 82A / eSUN TPE 83A finger shells
PRESET_POSES: Mapping[str, Mapping[FingerName, FingerPose]] = _FrozenMapping(
    {
        "open": _FrozenMapping(
            {
                "index": FingerPose(flex_deg=0.0, abd_deg=8.0),
                "middle": FingerPose(flex_deg=0.0, abd_deg=0.0),
                "ring": FingerPose(flex_deg=0.0, abd_deg=-8.0),
                "thumb": FingerPose(flex_deg=5.0, abd_deg=15.0),
            }
        ),
        "pinch": _FrozenMapping(
            {
                "index": FingerPose(flex_deg=58.0, abd_deg=-10.0),
                "middle": FingerPose(flex_deg=18.0, abd_deg=4.0),
                "ring": FingerPose(flex_deg=22.0, abd_deg=6.0),
                "thumb": FingerPose(flex_deg=52.0, abd_deg=-16.0),
            }
        ),
        "power_grasp": _FrozenMapping(
            {
                "index": FingerPose(flex_deg=78.0, abd_deg=-3.0),
                "middle": FingerPose(flex_deg=82.0, abd_deg=0.0),
                "ring": FingerPose(flex_deg=84.0, abd_deg=3.0),
                "thumb": FingerPose(flex_deg=66.0, abd_deg=-14.0),
            }
        ),
        "point": _FrozenMapping(
            {
                "index": FingerPose(flex_deg=0.0, abd_deg=0.0),
                "middle": FingerPose(flex_deg=82.0, abd_deg=0.0),
                "ring": FingerPose(flex_deg=85.0, abd_deg=4.0),
                "thumb": FingerPose(flex_deg=60.0, abd_deg=-12.0),
            }
        ),
    }
)


def validate_servo_variant(variant: str) -> str:
    """Enforce Trap #1: single-axis SCS0009-C001 only; reject dual-axis C013.

    Accepts either bare variant codes (``C001``) or canonical BOM part numbers
    (``SCS0009-C001``) while rejecting dual-axis ``C013`` / ``SCS0009-C013``.
    """
    if not isinstance(variant, str):
        raise ServoVariantError(f"SCS0009 variant must be a string, got {_safe_repr(variant)}.")
    try:
        raw_upper = str.__str__(variant).strip().upper()
    except Exception as exc:
        raise ServoVariantError(
            f"SCS0009 variant must be a string, got {_safe_repr(variant)}."
        ) from exc
    normalized = _SCS0009_PREFIX_RE.sub("", raw_upper)
    if normalized in SCS0009_FORBIDDEN_VARIANTS:
        raise ServoVariantError(
            f"Forbidden SCS0009 variant '{normalized}' (dual-axis). "
            f"AmazingHand requires single-axis '{SCS0009_ALLOWED_VARIANT}' only."
        )
    if normalized != SCS0009_ALLOWED_VARIANT:
        raise ServoVariantError(
            f"Unsupported SCS0009 variant {_safe_repr(raw_upper)}. "
            f"Expected single-axis '{SCS0009_ALLOWED_VARIANT}' (or 'SCS0009-{SCS0009_ALLOWED_VARIANT}')."
        )
    return normalized


def validate_supply_voltage(voltage_v: float) -> float:
    """Enforce Trap #2: 6 V-class servo (4.0-7.4 V, rated 5.0 V) — NEVER 12 V rail."""
    v = _require_finite_float("supply_voltage_v", voltage_v, error_cls=RailVoltageError)
    if v >= 10.0:
        raise RailVoltageError(
            f"FATAL RAIL VOLTAGE ({v:.2f} V): SCS0009 is a 6 V-class servo "
            f"({SCS0009_MIN_VOLTAGE_V:.1f}-{SCS0009_MAX_VOLTAGE_V:.1f} V, rated "
            f"{SCS0009_NOMINAL_VOLTAGE_V:.1f} V). NEVER connect a 12 V rail!"
        )
    if v < SCS0009_MIN_VOLTAGE_V or v > SCS0009_MAX_VOLTAGE_V:
        raise RailVoltageError(
            f"Supply voltage {_format_voltage_precise(v)} V is outside safe SCS0009 range "
            f"[{SCS0009_MIN_VOLTAGE_V:.1f} V, {SCS0009_MAX_VOLTAGE_V:.1f} V]."
        )
    return v


def _safe_int_str(value: int) -> str:
    """Format arbitrary-size ints safely without hitting Python's 4300-digit int-to-str limit."""
    try:
        bits = int.bit_length(value)
        if bits > 64:
            return f"<int({bits} bits)>"
        return str(value)
    except Exception:  # noqa: BLE001
        return f"<{type(value).__name__}>"


def allocate_hand_ids(
    side: HandSide,
    start_id: int | None = None,
) -> dict[FingerName, tuple[int, int]]:
    """Allocate 8 contiguous SCS0009 IDs (4 fingers x 2 coupled servos) for one hand.

    Defaults:
      - right hand: IDs 1..8  (index: 1-2, middle: 3-4, ring: 5-6, thumb: 7-8)
      - left hand:  IDs 9..16 (index: 9-10, middle: 11-12, ring: 13-14, thumb: 15-16)
    """
    valid_side = _require_hand_side(side)
    base = (
        _require_int("start_id", start_id)
        if start_id is not None
        else (DEFAULT_RIGHT_START_ID if valid_side == "right" else DEFAULT_LEFT_START_ID)
    )
    end_id = base + SERVOS_PER_HAND - 1
    if base < 1 or end_id > SCS_MAX_SERVO_ID:
        raise ValueError(
            f"Hand ID range {_safe_int_str(base)}..{_safe_int_str(end_id)} is outside valid "
            f"Feetech bus IDs 1..{SCS_MAX_SERVO_ID}."
        )
    allocation: dict[FingerName, tuple[int, int]] = {}
    for idx, finger in enumerate(FINGER_NAMES):
        servo_a = base + (2 * idx)
        servo_b = servo_a + 1
        allocation[finger] = (servo_a, servo_b)
    return allocation


_MAX_REMEDIATION_COST_USD = Decimal(1000000)
_MIN_NONZERO_COST_USD = Decimal("0.01")


def _parse_finite_cost(raw: str, *, allow_zero: bool = False) -> Decimal | None:
    """Parse and quantize a finite bounded Decimal cost cell to $0.01 (ROUND_HALF_UP)."""
    val = Decimal(raw)
    if not val.is_finite() or val > _MAX_REMEDIATION_COST_USD:
        return None
    if allow_zero:
        if val < 0:
            return None
        if val == 0:
            return Decimal("0.00")
        quantized = val.quantize(_MIN_NONZERO_COST_USD, rounding=ROUND_HALF_UP)
        return quantized if quantized >= _MIN_NONZERO_COST_USD else None
    if val <= 0:
        return None
    quantized = val.quantize(_MIN_NONZERO_COST_USD, rounding=ROUND_HALF_UP)
    return quantized if quantized >= _MIN_NONZERO_COST_USD else None


def _load_bom_remediation_costs() -> tuple[Decimal, Decimal, Decimal] | None:
    """Derive live WS-25514 unit, PSU-5V-5A-5521 unit, and pair BOM total from sibling CSVs."""
    try:
        builds_dir = Path(__file__).resolve().parents[2]
        so101_bom = builds_dir / "so-101" / "bom.csv"
        pair_bom = builds_dir / "amazinghand" / "bom_pair.csv"
        if not (so101_bom.is_file() and pair_bom.is_file()):
            return None
        ws_unit: Decimal | None = None
        psu_unit: Decimal | None = None
        seen_so101_ids: set[str] = set()
        with so101_bom.open("r", encoding="utf-8-sig", newline="") as handle:
            reader = csv.DictReader(handle)
            if (
                reader.fieldnames is None
                or len(reader.fieldnames) != len(set(reader.fieldnames))
                or not {"id", "unit_usd"}.issubset(reader.fieldnames)
            ):
                return None
            for row in reader:
                if None in row or any(v is None for v in row.values()):
                    return None
                rid = row["id"].strip()
                if not rid or rid in seen_so101_ids:
                    return None
                seen_so101_ids.add(rid)
                raw_unit = row["unit_usd"].strip()
                if rid == "SO101-ELC-01":
                    ws_unit = _parse_finite_cost(raw_unit)
                    if ws_unit is None:
                        return None
                elif rid == "SO101-PWR-01":
                    psu_unit = _parse_finite_cost(raw_unit)
                    if psu_unit is None:
                        return None
        if ws_unit is None or psu_unit is None:
            return None
        pair_total = Decimal("0.00")
        seen_pair_ids: set[str] = set()
        with pair_bom.open("r", encoding="utf-8-sig", newline="") as handle:
            reader = csv.DictReader(handle)
            if (
                reader.fieldnames is None
                or len(reader.fieldnames) != len(set(reader.fieldnames))
                or not {"id", "line_usd"}.issubset(reader.fieldnames)
            ):
                return None
            for row in reader:
                if None in row or any(v is None for v in row.values()):
                    return None
                rid = row["id"].strip()
                if not rid or rid in seen_pair_ids:
                    return None
                seen_pair_ids.add(rid)
                line_val = _parse_finite_cost(row["line_usd"].strip(), allow_zero=True)
                if line_val is None:
                    return None
                pair_total += line_val
        if not (
            pair_total.is_finite()
            and pair_total <= _MAX_REMEDIATION_COST_USD
            and pair_total >= _MIN_NONZERO_COST_USD
        ):
            return None
        return ws_unit, psu_unit, pair_total
    except (OSError, ValueError, ArithmeticError, csv.Error, IndexError, KeyError):
        return None


def _format_psu_remediation(*, dual_hand: bool) -> str:
    """Build hardware-accurate PSU/driver remediation guidance with live BOM costs when available."""
    costs = _load_bom_remediation_costs()
    if dual_hand:
        if costs is not None:
            try:
                ws_u, psu_u, pair_tot = costs
                two_psu = psu_u * 2
                addon_2 = ws_u + two_psu
                addon_1 = ws_u + psu_u
                pair_2 = pair_tot + addon_2
                pair_1 = pair_tot + addon_1
                if all(
                    v.is_finite() and v > 0
                    for v in (ws_u, psu_u, pair_tot, two_psu, addon_2, addon_1, pair_2, pair_1)
                ):
                    return (
                        f"dedicated 3rd Waveshare driver board (${ws_u:.2f}, WS-25514) + "
                        f"2x dedicated 5 V / 5 A PSUs (${two_psu:.2f}, 2x PSU-5V-5A-5521, one per hand on separate "
                        "split V+ rails with shared common GND — never tied together in parallel / no back-feed; "
                        f"+${addon_2:.2f} total -> ${pair_2:.2f} baseline for 16x SCS0009 ~6.4 A rated draw; "
                        "or a single regulated 5 V / 10 A+ rail with bench-verified board input current; "
                        f"downgrade to 1x PSU-5V-5A-5521 at +${addon_1:.2f} / ${pair_1:.2f} only if inline bench ammeter "
                        "testing confirms < 4.0 A)"
                    )
            except (ValueError, ArithmeticError):
                pass
        return (
            "dedicated 3rd Waveshare driver board (WS-25514) + "
            "2x dedicated 5 V / 5 A PSUs (2x PSU-5V-5A-5521, one per hand on separate "
            "split V+ rails with shared common GND — never tied together in parallel / no back-feed; "
            "baseline for 16x SCS0009 ~6.4 A rated draw; "
            "or a single regulated 5 V / 10 A+ rail with bench-verified board input current; "
            "downgrade to 1x PSU-5V-5A-5521 only if inline bench ammeter testing confirms < 4.0 A)"
        )
    if costs is not None:
        try:
            ws_u, psu_u, _ = costs
            addon_1 = ws_u + psu_u
            if all(v.is_finite() and v > 0 for v in (ws_u, psu_u, addon_1)):
                return (
                    f"dedicated 3rd Waveshare driver board (${ws_u:.2f}, WS-25514) + "
                    f"dedicated 5 V / 5 A PSU (${psu_u:.2f}, PSU-5V-5A-5521; +${addon_1:.2f} total)"
                )
        except (ValueError, ArithmeticError):
            pass
    return (
        "dedicated 3rd Waveshare driver board (WS-25514) + "
        "dedicated 5 V / 5 A PSU (PSU-5V-5A-5521)"
    )


def validate_bus_topology(
    hands: Sequence[HandConfig],
    *,
    arm_bus_name: str = "sts_arm_bus",
    arm_sts_ids: Sequence[int] = DEFAULT_SO101_STS_IDS,
    shared_physical_bus: bool = False,
    allow_mixed_protocol: bool = False,
) -> BusValidationReport:
    """Enforce Traps #1, #2, and #3 across single-hand, dual-hand, and SO-101 setups."""
    if not isinstance(shared_physical_bus, bool):
        raise TypeError(
            f"shared_physical_bus must be a bool, got {_safe_repr(shared_physical_bus)}."
        )
    if not isinstance(allow_mixed_protocol, bool):
        raise TypeError(
            f"allow_mixed_protocol must be a bool, got {_safe_repr(allow_mixed_protocol)}."
        )
    if isinstance(hands, (str, bytes, bytearray, memoryview, range)) or not isinstance(
        hands, Sequence
    ):
        raise TypeError(f"hands must be a sequence of HandConfig, got {_safe_repr(hands)}.")
    if isinstance(arm_sts_ids, (str, bytes, bytearray, memoryview, range)) or not isinstance(
        arm_sts_ids, Sequence
    ):
        raise TypeError(
            f"arm_sts_ids must be a sequence of integer IDs, got {_safe_repr(arm_sts_ids)}."
        )
    if not hands:
        raise ValueError("At least one HandConfig is required.")
    validated_arm_ids: list[int] = []
    seen_arm_ids: set[int] = set()
    for sid in arm_sts_ids:
        arm_id = _require_int("arm_sts_id", sid)
        if not (0 <= arm_id <= SCS_MAX_SERVO_ID):
            raise ValueError(
                f"arm_sts_id {_safe_int_str(arm_id)} is outside valid Feetech bus ID range 0..{SCS_MAX_SERVO_ID}."
            )
        if arm_id in seen_arm_ids:
            raise ValueError(f"Duplicate arm_sts_id {_safe_int_str(arm_id)} in arm_sts_ids.")
        seen_arm_ids.add(arm_id)
        validated_arm_ids.append(arm_id)

    safe_arm_bus = _require_bus_name("arm_bus_name", arm_bus_name)
    hand_list = list(hands)
    hands_sharing_arm_bus = sum(
        1
        for h in hand_list
        if shared_physical_bus or (_require_bus_name("hand.bus_name", h.bus_name) == safe_arm_bus)
    )
    psu_remediation = _format_psu_remediation(dual_hand=hands_sharing_arm_bus > 1)

    warnings: list[str] = []
    warned_buses: set[str] = set()
    allocations: dict[str, dict[FingerName, tuple[int, int]]] = {}
    seen_sides: set[str] = set()
    bus_id_owners: dict[str, dict[int, str]] = {}
    total_servos = 0

    for hand in hand_list:
        if hand.side in seen_sides:
            raise ValueError(f"Duplicate hand side '{hand.side}' in topology.")
        seen_sides.add(hand.side)

        validate_servo_variant(hand.servo_variant)
        validate_supply_voltage(hand.supply_voltage_v)

        hand_alloc = allocate_hand_ids(hand.side, hand.resolved_start_id())
        allocations[hand.side] = hand_alloc
        safe_hand_bus = _require_bus_name("hand.bus_name", hand.bus_name)
        effective_bus = safe_arm_bus if shared_physical_bus else safe_hand_bus
        shares_arm_bus = shared_physical_bus or (safe_hand_bus == safe_arm_bus)
        owners = bus_id_owners.setdefault(effective_bus, {})

        for finger, (id_a, id_b) in hand_alloc.items():
            for channel, servo_id in (("a", id_a), ("b", id_b)):
                label = f"{hand.side}:{finger}:{channel}"
                if servo_id in owners:
                    hint = (
                        f"Avoid overlapping hand IDs and SO-101 arm IDs {sorted(validated_arm_ids)} "
                        f"on shared bus '{effective_bus}' (e.g. right=7..14 and left=15..22, "
                        "or use a dedicated Waveshare driver board for AmazingHand)."
                        if shares_arm_bus
                        else "Use right=1..8 and left=9..16 for dual hands on one dedicated hand bus."
                    )
                    raise BusCollisionError(
                        f"Servo ID collision on bus '{effective_bus}': ID {_safe_int_str(servo_id)} "
                        f"claimed by both '{owners[servo_id]}' and '{label}'. {hint}"
                    )
                owners[servo_id] = label
                total_servos += 1

        if shares_arm_bus:
            hand_ids = {sid for pair in hand_alloc.values() for sid in pair}
            overlap = sorted(hand_ids.intersection(validated_arm_ids))
            if overlap:
                raise BusCollisionError(
                    f"Bus ID collision between AmazingHand ({hand.side}) SCS0009 IDs and "
                    f"SO-101 STS3215 IDs on shared bus '{effective_bus}': colliding IDs {_safe_repr(overlap)}. "
                    f"Use a {psu_remediation} for simultaneous "
                    "2-arm + AmazingHand operation: rustypot SCS and LeRobot STS cannot share "
                    "an active half-duplex UART bus."
                )
            if not allow_mixed_protocol:
                raise BusCollisionError(
                    f"Mixed-protocol bus error on '{effective_bus}': AmazingHand uses Feetech SCS "
                    "(big-endian, rustypot) while SO-101 uses Feetech STS (little-endian, LeRobot) "
                    f"and cannot share an active half-duplex UART bus. Use a {psu_remediation}, "
                    "or pass allow_mixed_protocol=True / "
                    "--allow-mixed-protocol only for sequential bench testing."
                )
            if effective_bus not in warned_buses:
                warned_buses.add(effective_bus)
                warnings.append(
                    f"Mixed-protocol warning on bus '{effective_bus}': AmazingHand uses Feetech SCS "
                    "(big-endian, rustypot) while SO-101 uses Feetech STS (little-endian, LeRobot). "
                    "Acknowledged for sequential bench testing only; simultaneous 2-arm + hand "
                    f"control requires a {psu_remediation}."
                )

    for eff_bus, owners in bus_id_owners.items():
        if len(owners) > 8 and eff_bus not in warned_buses:
            rated_a = len(owners) * 0.4
            warnings.append(
                f"Power budget warning on bus '{eff_bus}': {len(owners)}x SCS0009 servos "
                f"(~{rated_a:.1f} A rated draw) exceed a single 5 V / 5 A PSU (PSU-5V-5A-5521, "
                "4.0 A 80% continuous budget). Use 2x dedicated 5 V / 5 A PSUs (one per hand "
                "on separate split V+ rails with shared common GND — never tied in parallel / "
                "no back-feed) or a regulated 5 V / 10 A+ rail with bench-verified board input current."
            )

    return BusValidationReport(
        valid=True,
        allocations=allocations,
        servo_count=total_servos,
        warnings=tuple(warnings),
    )


def _clamp(value: float, low: float, high: float) -> tuple[float, bool]:
    val = _require_finite_float("value", value)
    lo = _require_finite_float("low", low)
    hi = _require_finite_float("high", high)
    if lo > hi:
        raise ValueError(f"Clamp bounds invalid: low ({lo}) > high ({hi}).")
    if val < lo:
        return lo, True
    if val > hi:
        return hi, True
    return val, False


def _require_kinematics_params(
    params: DifferentialKinematicsParams | None,
) -> DifferentialKinematicsParams:
    if params is None:
        return DifferentialKinematicsParams()
    if not isinstance(params, DifferentialKinematicsParams):
        raise TypeError(
            f"params must be a DifferentialKinematicsParams or None, got {_safe_repr(params)}."
        )
    return params


def clamp_finger_pose(
    pose: FingerPose,
    params: DifferentialKinematicsParams | None = None,
) -> tuple[FingerPose, bool]:
    """Clamp a 2-DOF finger pose to safe mechanical parallel-linkage limits."""
    if not isinstance(pose, FingerPose):
        raise TypeError(f"pose must be a FingerPose, got {_safe_repr(pose)}.")
    p = _require_kinematics_params(params)
    flex, c_flex = _clamp(pose.flex_deg, p.flex_min_deg, p.flex_max_deg)
    abd, c_abd = _clamp(pose.abd_deg, p.abd_min_deg, p.abd_max_deg)
    return FingerPose(flex_deg=flex, abd_deg=abd), (c_flex or c_abd)


def finger_to_servos(
    flex_deg: float,
    abd_deg: float,
    *,
    hand_side: HandSide = "right",
    params: DifferentialKinematicsParams | None = None,
    clamp: bool = True,
) -> ServoPairAngles:
    """Inverse kinematics: (flex_deg, abd_deg) -> coupled (servo_a_deg, servo_b_deg).

    Right/left palm symmetry:
      - Fingers are mechanically identical left and right; only the palm mirrors.
      - lateral_sign = +1.0 for right hand, -1.0 for mirrored left palm so positive
        abd_deg consistently represents anatomical outward splay on both hands.
    """
    if not isinstance(clamp, bool):
        raise TypeError(f"clamp must be a bool, got {_safe_repr(clamp)}.")
    valid_side = _require_hand_side(hand_side)
    p = _require_kinematics_params(params)
    orig_flex = _require_finite_float("flex_deg", flex_deg)
    orig_abd = _require_finite_float("abd_deg", abd_deg)
    flex_deg, abd_deg = orig_flex, orig_abd
    clamped = False
    if clamp:
        clamped_pose, pose_clamped = clamp_finger_pose(FingerPose(orig_flex, orig_abd), p)
        flex_deg, abd_deg = clamped_pose.flex_deg, clamped_pose.abd_deg
        clamped = clamped or pose_clamped

    lateral_sign = 1.0 if valid_side == "right" else -1.0
    signed_abd = lateral_sign * abd_deg

    servo_a = (p.k_flex * flex_deg) + (p.k_abd * signed_abd)
    servo_b = -(p.k_flex * flex_deg) + (p.k_abd * signed_abd)
    if not clamp and not (math.isfinite(servo_a) and math.isfinite(servo_b)):
        raise ValueError(
            f"Differential kinematics overflowed to non-finite servo angles for "
            f"flex_deg={_safe_repr(flex_deg)}, abd_deg={_safe_repr(abd_deg)}."
        )

    if clamp:
        if not (math.isfinite(servo_a) and math.isfinite(servo_b)):
            c_a = c_b = True
            a_c = b_c = 0.0
        else:
            a_c, c_a = _clamp(servo_a, p.servo_min_deg, p.servo_max_deg)
            b_c, c_b = _clamp(servo_b, p.servo_min_deg, p.servo_max_deg)
        if c_a or c_b:
            clamped = True
            # Project the original unclamped query directly onto the exact clipped feasible
            # polygon so out-of-box queries that also violate the servo diamond do not suffer
            # pre-clamping Euclidean distortion.
            proj_fx, proj_fy = _project_pose_exact(orig_flex, orig_abd, p, lateral_sign)
            kf = Fraction(p.k_flex)
            ka = Fraction(p.k_abd)
            sign_f = Fraction(1 if lateral_sign > 0.0 else -1)
            u_proj = kf * proj_fx
            v_proj = ka * sign_f * proj_fy
            servo_a, _ = _clamp(
                float(u_proj + v_proj),
                p.servo_min_deg,
                p.servo_max_deg,
            )
            servo_b, _ = _clamp(
                float(-u_proj + v_proj),
                p.servo_min_deg,
                p.servo_max_deg,
            )
        else:
            servo_a, servo_b = a_c, b_c

    servo_a = 0.0 if servo_a == 0.0 else servo_a
    servo_b = 0.0 if servo_b == 0.0 else servo_b
    return ServoPairAngles(servo_a_deg=servo_a, servo_b_deg=servo_b, clamped=clamped)


def servos_to_finger(
    servo_a_deg: float,
    servo_b_deg: float,
    *,
    hand_side: HandSide = "right",
    params: DifferentialKinematicsParams | None = None,
) -> FingerPose:
    """Forward kinematics: coupled (servo_a_deg, servo_b_deg) -> (flex_deg, abd_deg).

    Exact analytical inverse of finger_to_servos within the unclamped workspace
    (round-trip error < 1e-12 deg).
    """
    valid_side = _require_hand_side(hand_side)
    p = _require_kinematics_params(params)
    servo_a_deg = _require_finite_float("servo_a_deg", servo_a_deg)
    servo_b_deg = _require_finite_float("servo_b_deg", servo_b_deg)
    lateral_sign = 1.0 if valid_side == "right" else -1.0
    flex_deg = (servo_a_deg - servo_b_deg) / (2.0 * p.k_flex)
    signed_abd = (servo_a_deg + servo_b_deg) / (2.0 * p.k_abd)
    abd_deg = lateral_sign * signed_abd
    return FingerPose(flex_deg=flex_deg, abd_deg=abd_deg)


def _validate_center_tick(center_tick: int) -> int:
    center = _require_int("center_tick", center_tick)
    if center < SCS0009_MIN_TICK or center > SCS0009_MAX_TICK:
        raise ValueError(
            f"center_tick {_safe_int_str(center)} out of 10-bit range [{SCS0009_MIN_TICK}, {SCS0009_MAX_TICK}]."
        )
    return center


def deg_to_scs_ticks_with_clamp(
    angle_deg: float, *, center_tick: int = SCS0009_CENTER_TICK
) -> tuple[int, bool]:
    """Convert neutral-referenced angle (deg) to 10-bit SCS0009 ticks (0..1023) plus saturation flag."""
    angle = _require_finite_float("angle_deg", angle_deg)
    center = _validate_center_tick(center_tick)
    ticks_per_deg = SCS0009_MAX_TICK / SCS0009_TRAVEL_DEG
    raw_f = center + (angle * ticks_per_deg)
    if not math.isfinite(raw_f) or raw_f > SCS0009_MAX_TICK + 1.0:
        return (SCS0009_MAX_TICK, True) if angle > 0.0 else (SCS0009_MIN_TICK, True)
    if raw_f < SCS0009_MIN_TICK - 1.0:
        return SCS0009_MIN_TICK, True
    raw = round(raw_f)
    clamped = max(SCS0009_MIN_TICK, min(SCS0009_MAX_TICK, raw))
    return clamped, (clamped != raw)


def deg_to_scs_ticks(angle_deg: float, *, center_tick: int = SCS0009_CENTER_TICK) -> int:
    """Convert neutral-referenced angle (deg) to clamped 10-bit SCS0009 position ticks (0..1023)."""
    ticks, _ = deg_to_scs_ticks_with_clamp(angle_deg, center_tick=center_tick)
    return ticks


def scs_ticks_to_deg(ticks: int, *, center_tick: int = SCS0009_CENTER_TICK) -> float:
    """Convert 10-bit SCS0009 position ticks (0..1023) to neutral-referenced angle (deg)."""
    tick_val = _require_int("ticks", ticks)
    center = _validate_center_tick(center_tick)
    if tick_val < SCS0009_MIN_TICK or tick_val > SCS0009_MAX_TICK:
        raise ValueError(
            f"SCS0009 ticks {_safe_int_str(tick_val)} out of 10-bit range [{SCS0009_MIN_TICK}, {SCS0009_MAX_TICK}]."
        )
    deg_per_tick = SCS0009_TRAVEL_DEG / SCS0009_MAX_TICK
    return (tick_val - center) * deg_per_tick


def compute_scs_checksum(body: bytes) -> int:
    """Compute Feetech SCS/STS packet checksum: bitwise NOT of low byte of sum(body)."""
    return (~sum(body)) & 0xFF


def _require_scs_servo_id(servo_id: int, *, allow_broadcast: bool = False) -> int:
    """Validate an SCS0009 servo ID (1..253; optionally 0xFE broadcast for writes only)."""
    sid = _require_int("servo_id", servo_id)
    if 1 <= sid <= SCS_MAX_SERVO_ID or (allow_broadcast and sid == SCS_BROADCAST_ID):
        return sid
    raise ValueError(f"Invalid SCS servo ID {_safe_int_str(sid)}.")


def encode_scs_write_goal_position(
    servo_id: int,
    position_ticks: int,
    *,
    time_ms: int = 0,
    speed: int = 0,
) -> bytes:
    """Encode a Feetech SCS protocol WRITE frame to register 0x2A (Goal Position).

    SCS protocol uses BIG-ENDIAN 16-bit fields (POS_H, POS_L, TIME_H, TIME_L, SPD_H, SPD_L),
    unlike SO-101 STS3215 servos which use LITTLE-ENDIAN 16-bit fields.
    """
    servo_id = _require_scs_servo_id(servo_id, allow_broadcast=True)
    position_ticks = _require_int("position_ticks", position_ticks)
    time_ms = _require_int("time_ms", time_ms)
    speed = _require_int("speed", speed)
    if not (SCS0009_MIN_TICK <= position_ticks <= SCS0009_MAX_TICK):
        raise ValueError(f"SCS0009 position_ticks {_safe_int_str(position_ticks)} out of 0..1023.")
    if not (0 <= time_ms <= 0xFFFF):
        raise ValueError(f"time_ms {_safe_int_str(time_ms)} out of uint16 range.")
    if not (0 <= speed <= 0xFFFF):
        raise ValueError(f"speed {_safe_int_str(speed)} out of uint16 range.")

    payload = bytes(
        [
            SCS_REG_GOAL_POSITION,
            (position_ticks >> 8) & 0xFF,  # Big-endian high byte (SCS protocol)
            position_ticks & 0xFF,  # Big-endian low byte
            (time_ms >> 8) & 0xFF,
            time_ms & 0xFF,
            (speed >> 8) & 0xFF,
            speed & 0xFF,
        ]
    )
    length = len(payload) + 2  # instruction + payload + checksum
    body = bytes([servo_id, length, SCS_INST_WRITE]) + payload
    checksum = compute_scs_checksum(body)
    return SCS_HEADER + body + bytes([checksum])


class SCSBusAdapter(Protocol):
    """Protocol adapter interface decoupling bridge logic from rustypot/serial hardware."""

    supply_voltage_v: float

    def write_goal_positions(
        self,
        targets: Mapping[int, int],
        *,
        time_ms: int = 0,
        speed: int = 0,
    ) -> dict[int, bytes]: ...

    def read_present_positions(self, servo_ids: Sequence[int]) -> dict[int, int]: ...


@dataclass
class SimulatedSCSBus:
    """In-memory Feetech SCS0009 bus simulator for safe offline verification.

    Generates genuine big-endian SCS0009 UART packets and tracks simulated servo states
    without requiring physical servos, driver boards, or rustypot installed.
    """

    supply_voltage_v: float = SCS0009_NOMINAL_VOLTAGE_V
    port: str = "sim://scs0"
    positions: dict[int, int] = field(default_factory=dict)
    packet_log: list[tuple[int, bytes]] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.supply_voltage_v = validate_supply_voltage(self.supply_voltage_v)
        if isinstance(self.port, str):
            self.port = _safe_label(self.port)

    def write_goal_positions(
        self,
        targets: Mapping[int, int],
        *,
        time_ms: int = 0,
        speed: int = 0,
    ) -> dict[int, bytes]:
        self.supply_voltage_v = validate_supply_voltage(self.supply_voltage_v)
        if not isinstance(targets, Mapping):
            raise TypeError(f"targets must be a Mapping[int, int], got {_safe_repr(targets)}.")
        validated_targets = [
            (_require_scs_servo_id(servo_id, allow_broadcast=False), ticks)
            for servo_id, ticks in targets.items()
        ]
        validated_targets.sort(key=lambda pair: pair[0])
        pending: list[tuple[int, int, bytes]] = []
        for servo_id, ticks in validated_targets:
            frame = encode_scs_write_goal_position(
                servo_id,
                ticks,
                time_ms=time_ms,
                speed=speed,
            )
            pending.append((servo_id, ticks, frame))
        frames: dict[int, bytes] = {}
        for servo_id, ticks, frame in pending:
            self.positions[servo_id] = ticks
            self.packet_log.append((servo_id, frame))
            frames[servo_id] = frame
        return frames

    def read_present_positions(self, servo_ids: Sequence[int]) -> dict[int, int]:
        self.supply_voltage_v = validate_supply_voltage(self.supply_voltage_v)
        if isinstance(servo_ids, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            servo_ids, Sequence
        ):
            raise TypeError(
                f"servo_ids must be a sequence of integer IDs, got {_safe_repr(servo_ids)}."
            )
        validated_ids = [_require_scs_servo_id(sid, allow_broadcast=False) for sid in servo_ids]
        return {sid: self.positions.get(sid, SCS0009_CENTER_TICK) for sid in validated_ids}


class SO101HandBridge:
    """Coordinator translating SO-101 LeRobot commands or 8-DOF targets into SCS0009 frames."""

    def __init__(
        self,
        hands: Sequence[HandConfig],
        bus: SCSBusAdapter | Mapping[str, SCSBusAdapter],
        *,
        kinematics: DifferentialKinematicsParams | None = None,
        arm_bus_name: str = "sts_arm_bus",
        arm_sts_ids: Sequence[int] = DEFAULT_SO101_STS_IDS,
        shared_physical_bus: bool = False,
        allow_mixed_protocol: bool = False,
    ) -> None:
        if not isinstance(shared_physical_bus, bool):
            raise TypeError(
                f"shared_physical_bus must be a bool, got {_safe_repr(shared_physical_bus)}."
            )
        if not isinstance(allow_mixed_protocol, bool):
            raise TypeError(
                f"allow_mixed_protocol must be a bool, got {_safe_repr(allow_mixed_protocol)}."
            )
        if isinstance(hands, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            hands, Sequence
        ):
            raise TypeError(f"hands must be a sequence of HandConfig, got {_safe_repr(hands)}.")
        if isinstance(arm_sts_ids, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            arm_sts_ids, Sequence
        ):
            raise TypeError(
                f"arm_sts_ids must be a sequence of integer IDs, got {_safe_repr(arm_sts_ids)}."
            )
        if kinematics is not None and not isinstance(kinematics, DifferentialKinematicsParams):
            raise TypeError(
                f"kinematics must be a DifferentialKinematicsParams or None, got {_safe_repr(kinematics)}."
            )
        hand_list = list(hands)
        single_bus_v: float | None = None
        normalized_buses: dict[str, SCSBusAdapter] | None = None
        if isinstance(bus, Mapping):
            normalized_buses = {}
            for raw_bus_name, adapter in bus.items():
                key = _require_bus_name("bus key", raw_bus_name)
                if key in normalized_buses:
                    raise ValueError(
                        f"Duplicate bus name {key!r} in bus adapter mapping after whitespace stripping."
                    )
                validate_supply_voltage(adapter.supply_voltage_v)
                normalized_buses[key] = adapter
        else:
            single_bus_v = validate_supply_voltage(bus.supply_voltage_v)

        self._report = validate_bus_topology(
            hand_list,
            arm_bus_name=arm_bus_name,
            arm_sts_ids=arm_sts_ids,
            shared_physical_bus=shared_physical_bus,
            allow_mixed_protocol=allow_mixed_protocol,
        )
        safe_arm_bus = _require_bus_name("arm_bus_name", arm_bus_name)
        hand_effective_buses = {
            h.side: (safe_arm_bus if shared_physical_bus else _require_bus_name("hand.bus_name", h.bus_name))
            for h in hand_list
        }
        distinct_buses = sorted(set(hand_effective_buses.values()))

        bound_buses: dict[str, SCSBusAdapter] = {}
        hand_buses: dict[HandSide, SCSBusAdapter] = {}
        if normalized_buses is not None:
            adapter_bus_owner: dict[int, str] = {}
            adapter_id_owners: dict[int, dict[int, str]] = {}
            for hand in hand_list:
                eff_bus = hand_effective_buses[hand.side]
                if eff_bus not in normalized_buses:
                    raise ValueError(
                        f"Missing SCSBusAdapter for bus {eff_bus!r} (required by {hand.side!r} hand)."
                    )
                adapter = normalized_buses[eff_bus]
                adapter_key = id(adapter)
                prev_bus = adapter_bus_owner.get(adapter_key)
                if prev_bus is not None and prev_bus != eff_bus:
                    raise BusCollisionError(
                        f"Cannot bind the same SCSBusAdapter instance to multiple distinct buses "
                        f"({prev_bus!r} and {eff_bus!r}); pass one adapter per physical UART bus "
                        "or assign both hands to the same bus_name with non-overlapping IDs."
                    )
                adapter_bus_owner[adapter_key] = eff_bus
                bus_v = validate_supply_voltage(adapter.supply_voltage_v)
                hand_v = validate_supply_voltage(hand.supply_voltage_v)
                if not math.isclose(hand_v, bus_v, abs_tol=1e-6):
                    raise RailVoltageError(
                        f"Supply voltage mismatch for '{hand.side}' hand: HandConfig specifies "
                        f"{_format_voltage_precise(hand_v)} V, but attached bus {eff_bus!r} "
                        f"supplies {_format_voltage_precise(bus_v)} V."
                    )
                id_owners = adapter_id_owners.setdefault(adapter_key, {})
                for finger, (id_a, id_b) in self.report.allocations[hand.side].items():
                    for ch, sid in (("a", id_a), ("b", id_b)):
                        lbl = f"{hand.side}:{finger}:{ch}"
                        if sid in id_owners:
                            raise BusCollisionError(
                                f"Servo ID collision on SCSBusAdapter for bus {eff_bus!r}: "
                                f"ID {_safe_int_str(sid)} claimed by both '{id_owners[sid]}' and '{lbl}'."
                            )
                        id_owners[sid] = lbl
                bound_buses[eff_bus] = adapter
                hand_buses[hand.side] = adapter
        else:
            assert single_bus_v is not None
            if len(distinct_buses) > 1:
                raise BusCollisionError(
                    f"Cannot bind a single SCSBusAdapter to multiple distinct buses "
                    f"{distinct_buses!r}; pass a Mapping[str, SCSBusAdapter] keyed by bus_name "
                    "(one adapter per physical UART bus) or place all hands on the same bus_name "
                    "with non-overlapping IDs."
                )
            for hand in hand_list:
                hand_v = validate_supply_voltage(hand.supply_voltage_v)
                if not math.isclose(hand_v, single_bus_v, abs_tol=1e-6):
                    raise RailVoltageError(
                        f"Supply voltage mismatch for '{hand.side}' hand: HandConfig specifies "
                        f"{_format_voltage_precise(hand_v)} V, but attached bus "
                        f"supplies {_format_voltage_precise(single_bus_v)} V."
                    )
                eff_bus = hand_effective_buses[hand.side]
                bound_buses[eff_bus] = bus
                hand_buses[hand.side] = bus

        self._hands: Mapping[HandSide, HandConfig] = _FrozenMapping({h.side: h for h in hand_list})
        self._buses: Mapping[str, SCSBusAdapter] = _BusRegistryView(bound_buses)
        self._hand_buses: dict[HandSide, SCSBusAdapter] = hand_buses
        self._bus: SCSBusAdapter | None = (
            next(iter(bound_buses.values())) if len(bound_buses) == 1 else None
        )
        self._kinematics: DifferentialKinematicsParams = (
            kinematics if kinematics is not None else DifferentialKinematicsParams()
        )

    @property
    def report(self) -> BusValidationReport:
        """Read-only validated bus topology report."""
        return self._report

    @property
    def bus(self) -> SCSBusAdapter | None:
        """Read-only single attached SCSBusAdapter, or None when multiple buses are bound."""
        return self._bus

    @property
    def kinematics(self) -> DifferentialKinematicsParams:
        """Read-only validated differential kinematics parameters."""
        return self._kinematics

    @property
    def hands(self) -> Mapping[HandSide, HandConfig]:
        """Immutable read-only view of validated HandConfig registrations."""
        return self._hands

    @property
    def buses(self) -> Mapping[str, SCSBusAdapter]:
        """Immutable read-only view of bound SCSBusAdapter instances."""
        return self._buses

    def _require_hand(self, hand_side: HandSide) -> dict[FingerName, tuple[int, int]]:
        if not isinstance(hand_side, str) or hand_side not in self.report.allocations:
            raise KeyError(
                f"Hand {_safe_repr(hand_side)} is not registered on this bridge "
                f"(configured: {sorted(self.report.allocations)})."
            )
        return self.report.allocations[hand_side]

    def _validated_hand_bus(self, hand_side: HandSide) -> SCSBusAdapter:
        """Re-validate adapter, hand config, variant, ID allocation, and rail voltage at every bus I/O."""
        adapter = self._hand_buses[hand_side]
        hand = self._hands[hand_side]
        if not isinstance(hand, HandConfig):
            raise TypeError(
                f"Registered hand for '{hand_side}' must be a HandConfig, got {_safe_repr(hand)}."
            )
        if hand.side != hand_side:
            raise ValueError(
                f"Registered hand side mismatch: expected '{hand_side}', got {hand.side!r}."
            )
        validate_servo_variant(hand.servo_variant)
        expected_alloc = allocate_hand_ids(hand.side, hand.resolved_start_id())
        if expected_alloc != dict(self.report.allocations[hand_side]):
            raise BusCollisionError(
                f"Registered hand ID allocation drift for '{hand_side}': "
                f"HandConfig maps to {expected_alloc}, report allocated {dict(self.report.allocations[hand_side])}."
            )
        bus_v = validate_supply_voltage(adapter.supply_voltage_v)
        hand_v = validate_supply_voltage(hand.supply_voltage_v)
        if not math.isclose(hand_v, bus_v, abs_tol=1e-6):
            raise RailVoltageError(
                f"Supply voltage mismatch for '{hand_side}' hand: HandConfig specifies "
                f"{_format_voltage_precise(hand_v)} V, but attached bus "
                f"supplies {_format_voltage_precise(bus_v)} V."
            )
        return adapter

    def command_finger_targets(
        self,
        targets: Mapping[FingerName, FingerPose],
        *,
        hand_side: HandSide = "right",
        time_ms: int = 150,
        speed: int = 0,
    ) -> BridgeCommandResult:
        """Send 8-DOF finger poses (flex_deg, abd_deg) to an AmazingHand safely clamped."""
        alloc = self._require_hand(hand_side)
        missing = [f for f in FINGER_NAMES if f not in targets]
        if missing:
            raise ValueError(f"Missing finger targets: {missing}")

        clamped_poses: dict[FingerName, FingerPose] = {}
        servo_angles: dict[int, float] = {}
        servo_ticks: dict[int, int] = {}
        any_clamped = False

        for finger in FINGER_NAMES:
            target = targets[finger]
            if not isinstance(target, FingerPose):
                raise TypeError(
                    f"Target for '{finger}' must be a FingerPose, got {_safe_repr(target)}."
                )
            pair = finger_to_servos(
                target.flex_deg,
                target.abd_deg,
                hand_side=hand_side,
                params=self.kinematics,
                clamp=True,
            )
            tick_a, sat_a = deg_to_scs_ticks_with_clamp(pair.servo_a_deg)
            tick_b, sat_b = deg_to_scs_ticks_with_clamp(pair.servo_b_deg)
            any_clamped = any_clamped or pair.clamped or sat_a or sat_b

            sent_a = scs_ticks_to_deg(tick_a) if sat_a else pair.servo_a_deg
            sent_b = scs_ticks_to_deg(tick_b) if sat_b else pair.servo_b_deg
            clamped_poses[finger] = servos_to_finger(
                sent_a,
                sent_b,
                hand_side=hand_side,
                params=self.kinematics,
            )

            id_a, id_b = alloc[finger]
            servo_angles[id_a] = sent_a
            servo_angles[id_b] = sent_b
            servo_ticks[id_a] = tick_a
            servo_ticks[id_b] = tick_b

        adapter = self._validated_hand_bus(hand_side)
        packets = adapter.write_goal_positions(
            servo_ticks, time_ms=time_ms, speed=speed
        )
        return BridgeCommandResult(
            hand_side=hand_side,
            finger_poses=clamped_poses,
            servo_angles_deg=servo_angles,
            servo_ticks=servo_ticks,
            packets=packets,
            any_clamped=any_clamped,
        )

    def command_preset(
        self,
        preset_name: str,
        *,
        hand_side: HandSide = "right",
        time_ms: int = 200,
    ) -> BridgeCommandResult:
        """Apply a named soft-grip preset ('open', 'pinch', 'power_grasp', 'point')."""
        if not isinstance(preset_name, str) or preset_name not in PRESET_POSES:
            raise ValueError(
                f"Unknown preset {_safe_repr(preset_name)}. Available presets: {sorted(PRESET_POSES)}."
            )
        return self.command_finger_targets(
            PRESET_POSES[preset_name],
            hand_side=hand_side,
            time_ms=time_ms,
        )

    def command_lerobot_gripper(
        self,
        closure_value: float,
        *,
        scale: GripperScale = "percent",
        grip_preset: Literal["power_grasp", "pinch"] = "power_grasp",
        hand_side: HandSide = "right",
        time_ms: int = 120,
    ) -> BridgeCommandResult:
        """Translate a LeRobot SO-101 gripper scalar to 8-DOF SCS0009 frames.

        scale="percent" (default, matching LeRobot MotorNormMode.RANGE_0_100):
          0.0 = open hand; 100.0 = full target grip ('power_grasp' or 'pinch').
        scale="unit":
          0.0 = open hand; 1.0 = full target grip.
        Out-of-range inputs are safely clamped and reflected in ``any_clamped=True``.
        """
        if scale not in ("percent", "unit"):
            raise ValueError(f"scale must be 'percent' or 'unit', got {_safe_repr(scale)}.")
        if grip_preset not in ("power_grasp", "pinch"):
            raise ValueError(
                f"grip_preset must be 'power_grasp' or 'pinch', got {_safe_repr(grip_preset)}."
            )
        raw_val = _require_finite_float("closure_value", closure_value)
        unit_closure = (raw_val / 100.0) if scale == "percent" else raw_val
        alpha, closure_clamped = _clamp(unit_closure, 0.0, 1.0)
        open_pose = PRESET_POSES["open"]
        closed_pose = PRESET_POSES[grip_preset]

        interpolated: dict[FingerName, FingerPose] = {}
        for finger in FINGER_NAMES:
            p0 = open_pose[finger]
            p1 = closed_pose[finger]
            interpolated[finger] = FingerPose(
                flex_deg=p0.flex_deg + alpha * (p1.flex_deg - p0.flex_deg),
                abd_deg=p0.abd_deg + alpha * (p1.abd_deg - p0.abd_deg),
            )
        res = self.command_finger_targets(interpolated, hand_side=hand_side, time_ms=time_ms)
        if closure_clamped and not res.any_clamped:
            return BridgeCommandResult(
                hand_side=res.hand_side,
                finger_poses=res.finger_poses,
                servo_angles_deg=res.servo_angles_deg,
                servo_ticks=res.servo_ticks,
                packets=res.packets,
                any_clamped=True,
            )
        return res

    def read_hand_state(self, *, hand_side: HandSide = "right") -> dict[FingerName, FingerPose]:
        """Read current servo ticks from the bus and reconstruct 2-DOF finger poses via FK."""
        alloc = self._require_hand(hand_side)
        servo_ids = [sid for pair in alloc.values() for sid in pair]
        adapter = self._validated_hand_bus(hand_side)
        present = adapter.read_present_positions(servo_ids)
        poses: dict[FingerName, FingerPose] = {}
        for finger, (id_a, id_b) in alloc.items():
            deg_a = scs_ticks_to_deg(present[id_a])
            deg_b = scs_ticks_to_deg(present[id_b])
            poses[finger] = servos_to_finger(
                deg_a,
                deg_b,
                hand_side=hand_side,
                params=self.kinematics,
            )
        return poses


def _build_hand_configs(
    hands_mode: Literal["right", "left", "both"],
    *,
    voltage_v: float,
    variant: str,
    right_start_id: int,
    left_start_id: int,
    bus_name: str,
) -> list[HandConfig]:
    configs: list[HandConfig] = []
    if hands_mode in ("right", "both"):
        configs.append(
            HandConfig(
                side="right",
                bus_name=bus_name,
                start_id=right_start_id,
                supply_voltage_v=voltage_v,
                servo_variant=variant,
            )
        )
    if hands_mode in ("left", "both"):
        configs.append(
            HandConfig(
                side="left",
                bus_name=bus_name,
                start_id=left_start_id,
                supply_voltage_v=voltage_v,
                servo_variant=variant,
            )
        )
    return configs


def _run_demo(*, as_json: bool) -> dict[str, object]:
    hands = [
        HandConfig(side="right", bus_name="scs_hand_bus", start_id=DEFAULT_RIGHT_START_ID),
        HandConfig(side="left", bus_name="scs_hand_bus", start_id=DEFAULT_LEFT_START_ID),
    ]
    bus = SimulatedSCSBus(supply_voltage_v=SCS0009_NOMINAL_VOLTAGE_V)
    bridge = SO101HandBridge(hands, bus)

    preset_summary: dict[str, dict[str, object]] = {}
    for preset in ("open", "pinch", "power_grasp", "point"):
        res = bridge.command_preset(preset, hand_side="right")
        readback = bridge.read_hand_state(hand_side="right")
        preset_summary[preset] = {
            "servo_ticks": dict(res.servo_ticks),
            "sample_packet_hex": res.packets[1].hex(" "),
            "index_readback_deg": {
                "flex": round(readback["index"].flex_deg, 2),
                "abd": round(readback["index"].abd_deg, 2),
            },
        }

    lerobot_sweep: dict[str, dict[int, int]] = {}
    for pct in (0.0, 50.0, 100.0):
        res = bridge.command_lerobot_gripper(
            pct, scale="percent", grip_preset="power_grasp", hand_side="right"
        )
        lerobot_sweep[f"{pct:.0f}%"] = dict(res.servo_ticks)

    # Verify analytical differential kinematics round-trip accuracy
    max_err = 0.0
    for flex in (-10.0, 0.0, 35.5, 78.25):
        for abd in (-20.0, 0.0, 12.75):
            pair = finger_to_servos(flex, abd, hand_side="right", clamp=False)
            recovered = servos_to_finger(pair.servo_a_deg, pair.servo_b_deg, hand_side="right")
            max_err = max(max_err, abs(recovered.flex_deg - flex), abs(recovered.abd_deg - abd))

    output: dict[str, object] = {
        "status": "ok",
        "mode": "simulated_pre_flight_demo",
        "supply_voltage_v": bus.supply_voltage_v,
        "servo_variant": SCS0009_ALLOWED_VARIANT,
        "allocations": {side: dict(fmap) for side, fmap in bridge.report.allocations.items()},
        "presets": preset_summary,
        "lerobot_gripper_sweep": lerobot_sweep,
        "max_kinematics_roundtrip_error_deg": max_err,
    }

    if as_json:
        print(json.dumps(output, indent=2, allow_nan=False))
    else:
        print("AmazingHand <-> SO-101 Bridge Pre-Flight Demo (SimulatedSCSBus)")
        print(
            f"  Rail: {bus.supply_voltage_v:.1f} V | Variant: {SCS0009_ALLOWED_VARIANT} | "
            f"Total servos: {bridge.report.servo_count} (R:1..8, L:9..16)"
        )
        for preset, info in preset_summary.items():
            print(
                f"  Preset [{preset:11s}] ticks={info['servo_ticks']} "
                f"ID1_frame=[{info['sample_packet_hex']}]"
            )
        print("  LeRobot RANGE_0_100 gripper sweep (0% -> 50% -> 100%):")
        for scalar_key, ticks in lerobot_sweep.items():
            print(f"    closure={scalar_key}: {ticks}")
        print(f"  Kinematics max round-trip error: {max_err:.3e} deg")
    return output


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Pollen Robotics AmazingHand (SCS0009) kinematics, bus safety validator, "
            "and SO-101 LeRobot protocol bridge."
        )
    )
    action_group = parser.add_mutually_exclusive_group()
    action_group.add_argument(
        "--demo",
        action="store_true",
        help="Run simulated dual-hand pre-flight demo (presets, LeRobot sweep, SCS frames).",
    )
    action_group.add_argument(
        "--validate-bus",
        action="store_true",
        help="Validate servo variant, rail voltage, and dual-hand / SO-101 ID topology.",
    )
    action_group.add_argument(
        "--preset",
        choices=tuple(sorted(PRESET_POSES)),
        help="Run a simulated preset on the selected hand(s) and print SCS frames.",
    )
    action_group.add_argument(
        "--lerobot-gripper",
        type=_finite_float_arg,
        help="Translate a LeRobot gripper scalar (default 0..100 percent) to SCS0009 ticks.",
    )
    parser.add_argument(
        "--gripper-scale",
        choices=("percent", "unit"),
        default=None,
        help="Scale for --lerobot-gripper: 'percent' (0..100, LeRobot RANGE_0_100 default) or 'unit' (0..1).",
    )
    parser.add_argument(
        "--hands",
        choices=("right", "left", "both"),
        default=None,
        help="Which hand(s) to configure (default: 'both' for --validate-bus, 'right' for --preset/--lerobot-gripper).",
    )
    parser.add_argument(
        "--voltage",
        type=_finite_float_arg,
        default=None,
        help="Supply rail voltage in Volts (default: 5.0; valid: 4.0-7.4 V; NEVER 12.0 V).",
    )
    parser.add_argument(
        "--variant",
        default=None,
        help="SCS0009 hardware variant (default: C001; rejects dual-axis C013).",
    )
    parser.add_argument(
        "--right-start-id",
        type=int,
        default=None,
        help="Starting Feetech bus ID for right hand (default: 1 -> IDs 1..8).",
    )
    parser.add_argument(
        "--left-start-id",
        type=int,
        default=None,
        help="Starting Feetech bus ID for left hand (default: 9 -> IDs 9..16).",
    )
    parser.add_argument(
        "--shared-with-so101",
        action="store_true",
        help="Assume AmazingHand shares the physical serial bus with SO-101 STS3215 IDs 1..6.",
    )
    parser.add_argument(
        "--allow-mixed-protocol",
        action="store_true",
        help=(
            "Explicitly acknowledge mixed SCS/STS sequential bench use with --shared-with-so101 "
            "(not safe for simultaneous active arm+hand control)."
        ),
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Emit machine-readable JSON output.",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    has_action = any(
        (args.demo, args.validate_bus, args.preset is not None, args.lerobot_gripper is not None)
    )
    has_options = any(
        (
            args.hands is not None,
            args.voltage is not None,
            args.variant is not None,
            args.right_start_id is not None,
            args.left_start_id is not None,
            args.shared_with_so101,
            args.allow_mixed_protocol,
            args.gripper_scale is not None,
            args.json,
        )
    )

    if args.gripper_scale is not None and args.lerobot_gripper is None:
        parser.error("--gripper-scale is only valid with --lerobot-gripper.")

    if args.allow_mixed_protocol and not args.shared_with_so101:
        parser.error("--allow-mixed-protocol requires --shared-with-so101.")

    if args.demo and (
        args.hands is not None
        or args.voltage is not None
        or args.variant is not None
        or args.right_start_id is not None
        or args.left_start_id is not None
        or args.shared_with_so101
        or args.allow_mixed_protocol
        or args.gripper_scale is not None
    ):
        parser.error(
            "--demo runs the fixed safe pre-flight defaults (5.0 V, C001, both hands) and "
            "cannot be combined with --voltage/--variant/--hands/--shared-with-so101."
        )

    if not has_action:
        try:
            if args.voltage is not None:
                validate_supply_voltage(args.voltage)
            if args.variant is not None:
                validate_servo_variant(args.variant)
        except HardwareSafetyError as exc:
            print(f"HARDWARE SAFETY BLOCK: {exc}", file=sys.stderr)
            return 2
        if has_options:
            parser.error(
                "an action (--demo, --validate-bus, --preset, or --lerobot-gripper) "
                "is required when option flags are supplied."
            )
        parser.print_help()
        return 0

    voltage = SCS0009_NOMINAL_VOLTAGE_V if args.voltage is None else args.voltage
    variant = SCS0009_ALLOWED_VARIANT if args.variant is None else args.variant
    right_start_id = DEFAULT_RIGHT_START_ID if args.right_start_id is None else args.right_start_id
    left_start_id = DEFAULT_LEFT_START_ID if args.left_start_id is None else args.left_start_id

    try:
        if args.demo:
            _run_demo(as_json=args.json)
            return 0

        if args.validate_bus:
            hands_mode: Literal["right", "left", "both"] = args.hands or "both"
            if hands_mode == "right" and args.left_start_id is not None:
                parser.error(
                    "--left-start-id cannot be used when --hands right is selected "
                    "(pass --hands left or --hands both)."
                )
            if hands_mode == "left" and args.right_start_id is not None:
                parser.error(
                    "--right-start-id cannot be used when --hands left is selected "
                    "(pass --hands right or --hands both)."
                )
            bus_name = "sts_arm_bus" if args.shared_with_so101 else "scs_hand_bus"
            hands = _build_hand_configs(
                hands_mode,
                voltage_v=voltage,
                variant=variant,
                right_start_id=right_start_id,
                left_start_id=left_start_id,
                bus_name=bus_name,
            )
            report = validate_bus_topology(
                hands,
                shared_physical_bus=args.shared_with_so101,
                allow_mixed_protocol=args.allow_mixed_protocol,
            )
            payload: dict[str, object] = {
                "valid": report.valid,
                "servo_count": report.servo_count,
                "allocations": {side: dict(fmap) for side, fmap in report.allocations.items()},
                "warnings": list(report.warnings),
            }
            if args.json:
                print(json.dumps(payload, indent=2, allow_nan=False))
            else:
                print(f"VALID bus topology ({report.servo_count} SCS0009 servos):")
                for side, fmap in report.allocations.items():
                    print(f"  {side}: {dict(fmap)}")
                for warning in report.warnings:
                    print(f"  WARNING: {warning}")
            return 0

        # Simulated execution for --preset or --lerobot-gripper: always enforce full bus validation
        hands_mode = args.hands or "right"
        if hands_mode == "right" and args.left_start_id is not None:
            parser.error(
                "--left-start-id cannot be used when only the right hand is selected "
                "(pass --hands left or --hands both)."
            )
        if hands_mode == "left" and args.right_start_id is not None:
            parser.error(
                "--right-start-id cannot be used when only the left hand is selected "
                "(pass --hands right or --hands both)."
            )
        bus_name = "sts_arm_bus" if args.shared_with_so101 else "scs_hand_bus"
        hands = _build_hand_configs(
            hands_mode,
            voltage_v=voltage,
            variant=variant,
            right_start_id=right_start_id,
            left_start_id=left_start_id,
            bus_name=bus_name,
        )
        bus = SimulatedSCSBus(supply_voltage_v=voltage)
        bridge = SO101HandBridge(
            hands,
            bus,
            shared_physical_bus=args.shared_with_so101,
            allow_mixed_protocol=args.allow_mixed_protocol,
        )
        scale: GripperScale = args.gripper_scale or "percent"

        results: list[BridgeCommandResult] = []
        for h in hands:
            if args.preset is not None:
                results.append(bridge.command_preset(args.preset, hand_side=h.side))
            else:
                results.append(
                    bridge.command_lerobot_gripper(
                        args.lerobot_gripper,
                        scale=scale,
                        hand_side=h.side,
                    )
                )

        if len(results) == 1:
            res = results[0]
            payload = {
                "hand_side": res.hand_side,
                "servo_angles_deg": {
                    str(k): round(v, 3) for k, v in res.servo_angles_deg.items()
                },
                "servo_ticks": {str(k): v for k, v in res.servo_ticks.items()},
                "packets_hex": {str(k): v.hex(" ") for k, v in res.packets.items()},
                "any_clamped": res.any_clamped,
                "warnings": list(bridge.report.warnings),
            }
        else:
            payload = {
                "hands": {
                    r.hand_side: {
                        "servo_angles_deg": {
                            str(k): round(v, 3) for k, v in r.servo_angles_deg.items()
                        },
                        "servo_ticks": {str(k): v for k, v in r.servo_ticks.items()},
                        "packets_hex": {str(k): v.hex(" ") for k, v in r.packets.items()},
                        "any_clamped": r.any_clamped,
                    }
                    for r in results
                },
                "any_clamped": any(r.any_clamped for r in results),
                "warnings": list(bridge.report.warnings),
            }
        if args.json:
            print(json.dumps(payload, indent=2, allow_nan=False))
        else:
            for r in results:
                print(f"Commanded {r.hand_side} hand (clamped={r.any_clamped}):")
                for sid in sorted(r.servo_ticks):
                    print(
                        f"  ID {sid:2d}: {r.servo_angles_deg[sid]:+7.2f} deg -> "
                        f"tick {r.servo_ticks[sid]:4d} | [{r.packets[sid].hex(' ')}]"
                    )
            for warning in bridge.report.warnings:
                print(f"WARNING: {warning}")
        return 0
    except HardwareSafetyError as exc:
        print(f"HARDWARE SAFETY BLOCK: {exc}", file=sys.stderr)
        return 2
    except (ValueError, TypeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
