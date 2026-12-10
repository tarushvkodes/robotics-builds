"""18-DOF hexapod engineering simulator and BenchTwin-style electrical pre-flight checker.

Stdlib-only (Python 3.11+). Models the sim-first BenchTwin-class hexapod described in
``builds/hexapods/HEXAPOD-GUIDE.md``: a 240 x 160 mm body plate, six identical 3-DOF legs
(coxa yaw, femur pitch, tibia pitch) and 18 MG996R hobby servos on two PCA9685 boards.

Frames and conventions
----------------------
* Body frame: origin at the body-plate center in the coxa-joint plane, +x forward,
  +y left, +z up. Lengths in millimeters, angles in radians unless a name says ``deg``.
* Leg frame: origin on the coxa yaw axis, +x along the leg's mount direction.
* ``coxa`` is yaw about +z, ``femur`` is the femur pitch above horizontal and ``tibia``
  is the tibia angle relative to the femur. The standard hexapod posture (knee up,
  tibia down) has ``tibia < 0``; inverse kinematics always returns that branch.

What it computes
----------------
1. Closed-form forward/inverse kinematics per leg with joint limits, reachability
   checks and singularity guards (analytic Jacobian, det J = -rho * femur * tibia * sin(tibia)).
2. Tripod, wave and ripple foot trajectories over the normalized gait phase phi in [0, 1).
   Contact schedules use exact rational arithmetic, so phase boundaries never flicker.
3. The static stability margin at every phase step: the signed distance from the CoM
   projection to the convex support polygon of the grounded feet (positive = inside).
4. A static servo-load estimate: vertical load share per grounded foot, then the femur
   and tibia holding torque against the MG996R datasheet stall torque.
5. A BenchTwin-style electrical pre-flight of the power and logic wiring plan.

Limits (read before trusting a number)
--------------------------------------
Kinematics and statics only: no dynamics, slip, servo compliance or backlash. Servo
currents are MG996R spec-sheet figures or labeled assumptions, never measurements.
Nothing in this build has been purchased, printed, powered or measured yet.

CLI examples::

    python hexapod_sim.py --gait tripod
    python hexapod_sim.py --gait all --preflight
    python hexapod_sim.py --preflight --design naive
    python hexapod_sim.py --gait ripple --svg ripple.svg
    python hexapod_sim.py --ik LF 200 160 -90
"""

from __future__ import annotations

import argparse
import copy
import itertools
import json
import math
import numbers
import operator
import stat
import sys
import xml.etree.ElementTree as ET
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass, field, fields
from decimal import Decimal
from fractions import Fraction
from pathlib import Path
from types import MappingProxyType
from typing import Any, NamedTuple

# --------------------------------------------------------------------------------------
# Reference design (see HEXAPOD-GUIDE.md, track 1)
# --------------------------------------------------------------------------------------

G_MPS2 = 9.80665
KGF_CM_TO_NM = G_MPS2 / 100.0

BODY_LENGTH_MM = 240.0  # along +x (forward)
BODY_WIDTH_MM = 160.0  # along y
COXA_MM = 50.0
FEMUR_MM = 85.0
TIBIA_MM = 125.0
STANCE_HEIGHT_MM = 90.0  # coxa-joint plane above the ground
NEUTRAL_RADIUS_MM = 110.0  # coxa axis -> foot, horizontal, at neutral stance
BODY_MASS_KG = 2.0  # mass budget estimate (guide, "Mass budget")
DEFAULT_STRIDE_MM = 60.0
DEFAULT_LIFT_MM = 30.0
DEFAULT_STEPS = 120
MAX_STEPS = 10_000
SWING_CHECK_SUBDIVISIONS = 20

LEG_ORDER: tuple[str, ...] = ("LF", "LM", "LR", "RF", "RM", "RR")
JOINTS: tuple[str, ...] = ("coxa", "femur", "tibia")

MIN_COXA_RADIUS_MM = 10.0  # foot this close to the coxa yaw axis: coxa angle ill-defined
KNEE_SINGULARITY_MARGIN_DEG = 8.0  # knee this close to straight/folded: det J ~ 0
ANGLE_TOL_RAD = 1e-9
REACH_TOL_MM = 1e-9
TORQUE_WARN_FRACTION = 0.5  # rule of thumb: sustained hobby-servo load <= 50% of stall
TORQUE_FAIL_FRACTION = 0.9  # >= 90% of nominal stall leaves no dynamic or clone-variance margin
LOGIC_MIN_V = 4.5  # ATmega328P / Arduino Uno 5V pin & PCA9685 VCC operating window
LOGIC_MAX_V = 5.5
MAX_BATTERY_CELLS = 16
MAX_DESIGN_BYTES = 10 * 1024 * 1024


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


def _plain_str(value: object) -> str:
    """Safely extract plain built-in str text even from raising str subclasses."""
    if isinstance(value, str):
        try:
            return str.__str__(value)
        except Exception:  # noqa: BLE001
            return _safe_repr(value)
    return _safe_repr(value)


def _require_finite(name: str, value: Any) -> float:
    if isinstance(value, bool) or type(value).__name__ == "bool_":
        raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}")
    if isinstance(value, float):
        try:
            out = float.__float__(value)
        except TypeError as exc:
            raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}") from exc
    elif isinstance(value, int):
        try:
            out = float(int.__index__(value))
        except TypeError as exc:
            raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}") from exc
        except OverflowError as exc:
            raise ValueError(f"{name} overflows IEEE-754 float: {_safe_repr(value)}") from exc
    elif isinstance(value, numbers.Integral):
        try:
            ival = operator.index(value)
        except TypeError as exc:
            raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}") from exc
        if type(ival) is not int:
            raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}")
        try:
            out = float(ival)
        except OverflowError as exc:
            raise ValueError(f"{name} overflows IEEE-754 float: {_safe_repr(value)}") from exc
    elif isinstance(value, numbers.Rational):
        try:
            num = operator.index(value.numerator)
            den = operator.index(value.denominator)
        except (AttributeError, TypeError) as exc:
            raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}") from exc
        if type(num) is not int or type(den) is not int or den == 0:
            raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}")
        try:
            out = float(Fraction(num, den))
        except OverflowError as exc:
            raise ValueError(f"{name} overflows IEEE-754 float: {_safe_repr(value)}") from exc
    elif isinstance(value, numbers.Real):
        try:
            out = float(value)
        except (TypeError, ValueError) as exc:
            raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}") from exc
        except OverflowError as exc:
            raise ValueError(f"{name} overflows IEEE-754 float: {_safe_repr(value)}") from exc
        if type(out) is not float:
            raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}")
    else:
        raise TypeError(f"{name} must be a finite number, got {_safe_repr(value)}")
    if not math.isfinite(out):
        raise ValueError(f"{name} must be finite, got {_safe_repr(value)}")
    return out


def _require_positive(name: str, value: Any) -> float:
    out = _require_finite(name, value)
    if out <= 0.0:
        raise ValueError(f"{name} must be > 0, got {_safe_repr(value)}")
    return out


def _require_non_negative(name: str, value: Any) -> float:
    out = _require_finite(name, value)
    if out < 0.0:
        raise ValueError(f"{name} must be >= 0, got {_safe_repr(value)}")
    return out


def _require_fraction(name: str, value: Any) -> float:
    out = _require_finite(name, value)
    if not (0.0 < out <= 1.0):
        raise ValueError(f"{name} must be in (0, 1], got {_safe_repr(value)}")
    return out


def _require_int_min(name: str, value: Any, minimum: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{name} must be an integer >= {minimum}, got {_safe_repr(value)}")
    try:
        ival = int.__index__(value)
    except TypeError as exc:
        raise TypeError(f"{name} must be an integer >= {minimum}, got {_safe_repr(value)}") from exc
    if ival < minimum:
        raise ValueError(f"{name} must be >= {minimum}, got {_safe_repr(value)}")
    return ival


def _require_int_range(name: str, value: Any, minimum: int, maximum: int) -> int:
    val = _require_int_min(name, value, minimum)
    if val > maximum:
        raise ValueError(f"{name} must be in [{minimum}, {maximum}], got {_safe_repr(value)}")
    return val


def _reject_json_constant(token: str) -> Any:
    raise ValueError(f"invalid design JSON: non-standard constant {token!r} is not allowed")


def _check_finite_json_tree(value: Any, path: str = "$") -> None:
    """Reject any overflowed float (inf/-inf/nan) or oversized int anywhere in a decoded JSON tree."""
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError(
                f"invalid design JSON: non-finite number at {path}: {_safe_repr(value)}"
            )
    elif isinstance(value, int) and not isinstance(value, bool):
        try:
            out = float(value)
        except OverflowError as exc:
            raise ValueError(
                f"invalid design JSON: integer overflows float at {path}: {_safe_repr(value)}"
            ) from exc
        if not math.isfinite(out):
            raise ValueError(f"invalid design JSON: non-finite integer at {path}")
    elif isinstance(value, dict):
        for k, v in value.items():
            _check_finite_json_tree(v, f"{path}.{k}")
    elif isinstance(value, list):
        for idx, item in enumerate(value):
            _check_finite_json_tree(item, f"{path}[{idx}]")


def _finite_float_arg(raw: str) -> float:
    try:
        val = float(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid float value: {raw!r}") from exc
    if not math.isfinite(val):
        raise argparse.ArgumentTypeError(f"value must be finite, got {raw!r}")
    return val


def _positive_float_arg(raw: str) -> float:
    val = _finite_float_arg(raw)
    if val <= 0.0:
        raise argparse.ArgumentTypeError(f"value must be > 0, got {raw!r}")
    return val


def _non_negative_float_arg(raw: str) -> float:
    val = _finite_float_arg(raw)
    if val < 0.0:
        raise argparse.ArgumentTypeError(f"value must be >= 0, got {raw!r}")
    return val


def _positive_int_arg(raw: str) -> int:
    try:
        val = int(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid integer value: {raw!r}") from exc
    if val < 1:
        raise argparse.ArgumentTypeError(f"value must be >= 1, got {raw!r}")
    return val


def _steps_arg(raw: str) -> int:
    val = _positive_int_arg(raw)
    if val > MAX_STEPS:
        raise argparse.ArgumentTypeError(
            f"steps must be in [1, {MAX_STEPS}], got {_safe_repr(val)}"
        )
    return val


class Vec3(NamedTuple):
    x: float
    y: float
    z: float


class JointAngles(NamedTuple):
    """Joint angles in radians (see module docstring for the sign conventions)."""

    coxa: float
    femur: float
    tibia: float

    def degrees(self) -> tuple[float, float, float]:
        clean = _clean_joint_angles(self)
        return (math.degrees(clean.coxa), math.degrees(clean.femur), math.degrees(clean.tibia))

    @classmethod
    def from_degrees(cls, coxa: float, femur: float, tibia: float) -> JointAngles:
        c = _require_finite("coxa", coxa)
        f = _require_finite("femur", femur)
        t = _require_finite("tibia", tibia)
        return cls(math.radians(c), math.radians(f), math.radians(t))


class KinematicsError(ValueError):
    """A foot target or joint configuration the leg cannot (or must not) take."""


class UnreachableError(KinematicsError):
    """Target outside the leg's reach envelope or outside its joint limits."""


class SingularityError(KinematicsError):
    """Target at or too close to a kinematic singularity (det J ~ 0)."""


@dataclass(frozen=True)
class JointLimits:
    """Mechanical joint limits in degrees (servo travel minus bracket interference)."""

    coxa_deg: tuple[float, float] = (-45.0, 45.0)
    femur_deg: tuple[float, float] = (-60.0, 90.0)
    tibia_deg: tuple[float, float] = (-150.0, -20.0)

    def __post_init__(self) -> None:
        for field_name in ("coxa_deg", "femur_deg", "tibia_deg"):
            pair = getattr(self, field_name)
            if not isinstance(pair, (tuple, list)) or len(pair) != 2:
                raise ValueError(f"{field_name} must be a 2-tuple of finite numbers")
            lo = _require_finite(f"{field_name}[0]", pair[0])
            hi = _require_finite(f"{field_name}[1]", pair[1])
            if lo >= hi:
                raise ValueError(f"{field_name} lower bound {lo} must be < upper bound {hi}")
            object.__setattr__(self, field_name, (lo, hi))

    def bounds(self) -> dict[str, tuple[float, float]]:
        """Limits per joint in radians."""
        return {
            "coxa": (math.radians(self.coxa_deg[0]), math.radians(self.coxa_deg[1])),
            "femur": (math.radians(self.femur_deg[0]), math.radians(self.femur_deg[1])),
            "tibia": (math.radians(self.tibia_deg[0]), math.radians(self.tibia_deg[1])),
        }


@dataclass(frozen=True)
class Leg:
    """One 3-DOF leg: coxa pivot position/yaw on the body plate plus segment lengths."""

    name: str
    mount_x: float
    mount_y: float
    mount_yaw_deg: float
    coxa: float = COXA_MM
    femur: float = FEMUR_MM
    tibia: float = TIBIA_MM
    limits: JointLimits = field(default_factory=JointLimits)

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not _plain_str(self.name).strip():
            raise ValueError(f"leg.name must be a non-empty string, got {_safe_repr(self.name)}")
        object.__setattr__(self, "name", _plain_str(self.name))
        object.__setattr__(self, "mount_x", _require_finite("mount_x", self.mount_x))
        object.__setattr__(self, "mount_y", _require_finite("mount_y", self.mount_y))
        object.__setattr__(
            self, "mount_yaw_deg", _require_finite("mount_yaw_deg", self.mount_yaw_deg)
        )
        object.__setattr__(self, "coxa", _require_non_negative("coxa", self.coxa))
        object.__setattr__(self, "femur", _require_positive("femur", self.femur))
        object.__setattr__(self, "tibia", _require_positive("tibia", self.tibia))
        if not isinstance(self.limits, JointLimits):
            raise TypeError(f"leg.limits must be a JointLimits, got {_safe_repr(self.limits)}")

    @property
    def yaw(self) -> float:
        return _deg_to_rad(self.mount_yaw_deg)

    @property
    def max_reach(self) -> float:
        """Femur pivot to foot, fully extended (a singular configuration)."""
        return self.femur + self.tibia

    @property
    def min_reach(self) -> float:
        """Femur pivot to foot, fully folded (a singular configuration)."""
        return abs(self.femur - self.tibia)


@dataclass(frozen=True)
class Hexapod:
    """Body geometry, legs, stance and mass properties."""

    legs: tuple[Leg, ...]
    body_length: float = BODY_LENGTH_MM
    body_width: float = BODY_WIDTH_MM
    stance_height: float = STANCE_HEIGHT_MM
    neutral_radius: float = NEUTRAL_RADIUS_MM
    mass_kg: float = BODY_MASS_KG
    com_offset: tuple[float, float] = (0.0, 0.0)

    def __post_init__(self) -> None:
        if isinstance(self.legs, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            self.legs, Sequence
        ):
            raise TypeError(f"legs must be a sequence of Leg instances, got {_safe_repr(self.legs)}")
        legs_tuple = tuple(self.legs)
        if not legs_tuple:
            raise ValueError("legs must be a non-empty sequence of Leg instances")
        if not all(isinstance(lg, Leg) for lg in legs_tuple):
            raise TypeError("all entries in legs must be Leg instances")
        seen_names: set[str] = set()
        for lg in legs_tuple:
            if lg.name in seen_names:
                raise ValueError(f"duplicate leg name {lg.name!r} in Hexapod.legs")
            seen_names.add(lg.name)
        object.__setattr__(self, "legs", legs_tuple)
        object.__setattr__(self, "body_length", _require_positive("body_length", self.body_length))
        object.__setattr__(self, "body_width", _require_positive("body_width", self.body_width))
        object.__setattr__(
            self, "stance_height", _require_positive("stance_height", self.stance_height)
        )
        object.__setattr__(
            self, "neutral_radius", _require_positive("neutral_radius", self.neutral_radius)
        )
        object.__setattr__(self, "mass_kg", _require_positive("mass_kg", self.mass_kg))
        if not isinstance(self.com_offset, (tuple, list)) or len(self.com_offset) != 2:
            raise ValueError("com_offset must be a 2-tuple of finite numbers")
        cx = _require_finite("com_offset[0]", self.com_offset[0])
        cy = _require_finite("com_offset[1]", self.com_offset[1])
        object.__setattr__(self, "com_offset", (cx, cy))

    def leg(self, name: str) -> Leg:
        for leg in self.legs:
            if leg.name == name:
                return leg
        raise KeyError(name)

    def neutral_foot(self, leg: Leg) -> Vec3:
        """Neutral foot position: ``neutral_radius`` out along the mount direction."""
        return Vec3(
            leg.mount_x + self.neutral_radius * math.cos(leg.yaw),
            leg.mount_y + self.neutral_radius * math.sin(leg.yaw),
            -self.stance_height,
        )

    @property
    def weight_n(self) -> float:
        return self.mass_kg * G_MPS2


def default_hexapod(
    *,
    body_length: float = BODY_LENGTH_MM,
    body_width: float = BODY_WIDTH_MM,
    coxa: float = COXA_MM,
    femur: float = FEMUR_MM,
    tibia: float = TIBIA_MM,
    limits: JointLimits | None = None,
    stance_height: float = STANCE_HEIGHT_MM,
    neutral_radius: float = NEUTRAL_RADIUS_MM,
    mass_kg: float = BODY_MASS_KG,
    com_offset: tuple[float, float] = (0.0, 0.0),
) -> Hexapod:
    """The reference chassis: coxa pivots at the plate corners and mid-sides.

    Corner legs point 45 degrees outward, middle legs point straight out.
    """
    half_l, half_w = body_length / 2.0, body_width / 2.0
    mounts = {
        "LF": (half_l, half_w, 45.0),
        "LM": (0.0, half_w, 90.0),
        "LR": (-half_l, half_w, 135.0),
        "RF": (half_l, -half_w, -45.0),
        "RM": (0.0, -half_w, -90.0),
        "RR": (-half_l, -half_w, -135.0),
    }
    lim = limits or JointLimits()
    legs = tuple(
        Leg(name, mx, my, yaw, coxa, femur, tibia, lim)
        for name, (mx, my, yaw) in mounts.items()
    )
    if not isinstance(com_offset, (tuple, list)) or len(com_offset) != 2:
        raise ValueError("com_offset must be a 2-tuple of finite numbers")
    cx = _require_finite("com_offset[0]", com_offset[0])
    cy = _require_finite("com_offset[1]", com_offset[1])
    return Hexapod(
        legs=legs,
        body_length=body_length,
        body_width=body_width,
        stance_height=stance_height,
        neutral_radius=neutral_radius,
        mass_kg=mass_kg,
        com_offset=(cx, cy),
    )


# --------------------------------------------------------------------------------------
# Kinematics
# --------------------------------------------------------------------------------------


def _clean_joint_angles(angles: JointAngles) -> JointAngles:
    """Validate and coerce JointAngles fields to finite IEEE-754 floats with safe repr."""
    return JointAngles(
        _require_finite("angles.coxa", angles.coxa),
        _require_finite("angles.femur", angles.femur),
        _require_finite("angles.tibia", angles.tibia),
    )


def wrap_angle(angle: float) -> float:
    """Wrap to (-pi, pi]."""
    val = _require_finite("angle", angle)
    wrapped = math.fmod(val + math.pi, 2.0 * math.pi)
    if wrapped <= 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


def _clean_point3(name: str, point: Sequence[float]) -> tuple[float, float, float]:
    pt_type = type(point)
    if pt_type is tuple or pt_type is Vec3 or pt_type is list:
        if len(point) != 3:
            raise ValueError(f"{name} must have 3 coordinates, got {len(point)}")
        a, b, c = point[0], point[1], point[2]
        if (
            type(a) is float
            and type(b) is float
            and type(c) is float
            and math.isfinite(a)
            and math.isfinite(b)
            and math.isfinite(c)
        ):
            return a, b, c
        return (
            _require_finite(f"{name}[0]", a),
            _require_finite(f"{name}[1]", b),
            _require_finite(f"{name}[2]", c),
        )
    if isinstance(point, (str, bytes, bytearray, memoryview, range)) or not isinstance(
        point, Sequence
    ):
        raise TypeError(f"{name} must be a 3-coordinate sequence, got {_safe_repr(point)}")
    if len(point) != 3:
        raise ValueError(f"{name} must have 3 coordinates, got {len(point)}")
    return (
        _require_finite(f"{name}[0]", point[0]),
        _require_finite(f"{name}[1]", point[1]),
        _require_finite(f"{name}[2]", point[2]),
    )


def body_to_leg(leg: Leg, point: Sequence[float]) -> Vec3:
    px, py, pz = _clean_point3("point", point)
    dx, dy = px - leg.mount_x, py - leg.mount_y
    c, s = math.cos(leg.yaw), math.sin(leg.yaw)
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    if not (math.isfinite(lx) and math.isfinite(ly)):
        raise ValueError(f"body_to_leg result overflows IEEE-754 float for {_safe_repr(point)}")
    return Vec3(lx, ly, pz)


def leg_to_body(leg: Leg, point: Sequence[float]) -> Vec3:
    x, y, z = _clean_point3("point", point)
    c, s = math.cos(leg.yaw), math.sin(leg.yaw)
    bx, by = leg.mount_x + c * x - s * y, leg.mount_y + s * x + c * y
    if not (math.isfinite(bx) and math.isfinite(by)):
        raise ValueError(f"leg_to_body result overflows IEEE-754 float for {_safe_repr(point)}")
    return Vec3(bx, by, z)


def _planar(leg: Leg, angles: JointAngles) -> tuple[float, float]:
    """(rho, z): foot distance from the coxa axis (horizontal) and foot height."""
    a2 = angles.femur
    a23 = angles.femur + angles.tibia
    rho = leg.coxa + leg.femur * math.cos(a2) + leg.tibia * math.cos(a23)
    z = leg.femur * math.sin(a2) + leg.tibia * math.sin(a23)
    return rho, z


def forward_kinematics(leg: Leg, angles: JointAngles) -> Vec3:
    """Foot position in the body frame."""
    clean = _clean_joint_angles(angles)
    rho, z = _planar(leg, clean)
    return leg_to_body(leg, (rho * math.cos(clean.coxa), rho * math.sin(clean.coxa), z))


def joint_positions(leg: Leg, angles: JointAngles) -> tuple[Vec3, Vec3, Vec3, Vec3]:
    """Coxa pivot, femur pivot, knee and foot in the body frame."""
    clean = _clean_joint_angles(angles)
    c1, s1 = math.cos(clean.coxa), math.sin(clean.coxa)
    r_knee = leg.coxa + leg.femur * math.cos(clean.femur)
    z_knee = leg.femur * math.sin(clean.femur)
    rho, z = _planar(leg, clean)
    planar = ((0.0, 0.0), (leg.coxa, 0.0), (r_knee, z_knee), (rho, z))
    p0, p1, p2, p3 = (leg_to_body(leg, (r * c1, r * s1, h)) for r, h in planar)
    return p0, p1, p2, p3


def _format_bound_deg(bound_deg: float) -> str:
    """Format a joint limit bound to 1 decimal when exact, or minimal higher precision otherwise."""
    if abs(round(bound_deg, 1) - bound_deg) < 1e-9:
        return f"{bound_deg:.1f}"
    for prec in (2, 3, 4, 5, 6, 8):
        if abs(round(bound_deg, prec) - bound_deg) < 1e-9:
            return f"{bound_deg:.{prec}f}"
    return f"{bound_deg:.6f}".rstrip("0").rstrip(".")


def _format_violation_pair_deg(
    val_deg: float, bound_deg: float, *, below: bool
) -> tuple[str, str]:
    """Format (value, violated_bound) so printed numbers strictly preserve the violation inequality."""
    bound_str = _format_bound_deg(bound_deg)
    for prec in (2, 4, 6, 8, 9):
        val_str = f"{val_deg:.{prec}f}"
        b_str = (
            bound_str
            if prec == 2 or abs(float(bound_str) - bound_deg) < 1e-12
            else f"{bound_deg:.{prec}f}"
        )
        fv, fb = float(val_str), float(b_str)
        if (below and fv < fb) or ((not below) and fv > fb):
            return val_str, b_str
    return f"{val_deg:.9f}", f"{bound_deg:.9f}"


def joint_limit_violations(leg: Leg, angles: JointAngles) -> list[str]:
    clean = _clean_joint_angles(angles)
    out = []
    for joint, (lo, hi) in leg.limits.bounds().items():
        value = getattr(clean, joint)
        if value < lo - ANGLE_TOL_RAD or value > hi + ANGLE_TOL_RAD:
            lo_deg, hi_deg = math.degrees(lo), math.degrees(hi)
            if value < lo:
                val_str, lo_str = _format_violation_pair_deg(
                    math.degrees(value), lo_deg, below=True
                )
                hi_str = _format_bound_deg(hi_deg)
            else:
                val_str, hi_str = _format_violation_pair_deg(
                    math.degrees(value), hi_deg, below=False
                )
                lo_str = _format_bound_deg(lo_deg)
            out.append(f"{joint} {val_str} deg outside [{lo_str}, {hi_str}] deg")
    return out


def joint_limit_margin_deg(leg: Leg, angles: JointAngles) -> tuple[float, str]:
    """Smallest distance (deg) from any joint to its nearest limit, and that joint."""
    clean = _clean_joint_angles(angles)
    best = (math.inf, "")
    for joint, (lo, hi) in leg.limits.bounds().items():
        value = getattr(clean, joint)
        margin = math.degrees(min(value - lo, hi - value))
        if margin < best[0]:
            best = (margin, joint)
    return best


def configuration_issues(leg: Leg, angles: JointAngles) -> list[str]:
    """Everything that makes a joint configuration unusable (empty list = usable).

    A usable configuration is exactly one that :func:`inverse_kinematics` can return.
    """
    clean = _clean_joint_angles(angles)
    issues = joint_limit_violations(leg, clean)
    rho, _ = _planar(leg, clean)
    if rho < MIN_COXA_RADIUS_MM:
        issues.append(f"foot {rho:.2f} mm from the coxa axis (coxa singular or behind the hip)")
    if abs(math.sin(clean.tibia)) < math.sin(math.radians(KNEE_SINGULARITY_MARGIN_DEG)):
        issues.append(f"knee within {KNEE_SINGULARITY_MARGIN_DEG} deg of straight/folded")
    if clean.tibia > 0.0:
        issues.append("tibia > 0 is the knee-down branch; inverse kinematics returns knee-up")
    return issues


def _to_float_or_inf(value: Any, *, name: str = "value") -> float:
    if isinstance(value, bool) or type(value).__name__ == "bool_":
        raise TypeError(f"{name} must be a number, got {_safe_repr(value)}")
    if isinstance(value, float):
        try:
            return float.__float__(value)
        except TypeError as exc:
            raise TypeError(f"{name} must be a number, got {_safe_repr(value)}") from exc
    if isinstance(value, int):
        try:
            ival = int.__index__(value)
        except TypeError as exc:
            raise TypeError(f"{name} must be a number, got {_safe_repr(value)}") from exc
        try:
            return float(ival)
        except OverflowError:
            return math.inf if ival > 0 else -math.inf
    if isinstance(value, numbers.Integral):
        try:
            ival = operator.index(value)
        except TypeError as exc:
            raise TypeError(f"{name} must be a number, got {_safe_repr(value)}") from exc
        if type(ival) is not int:
            raise TypeError(f"{name} must be a number, got {_safe_repr(value)}")
        try:
            return float(ival)
        except OverflowError:
            return math.inf if ival > 0 else -math.inf
    if isinstance(value, numbers.Rational):
        try:
            num = operator.index(value.numerator)
            den = operator.index(value.denominator)
        except (AttributeError, TypeError) as exc:
            raise TypeError(f"{name} must be a number, got {_safe_repr(value)}") from exc
        if type(num) is not int or type(den) is not int or den == 0:
            raise TypeError(f"{name} must be a number, got {_safe_repr(value)}")
        try:
            return float(Fraction(num, den))
        except OverflowError:
            return math.inf if (num > 0) == (den > 0) else -math.inf
    if isinstance(value, numbers.Real):
        try:
            fval = float(value)
        except (TypeError, ValueError) as exc:
            raise TypeError(f"{name} must be a number, got {_safe_repr(value)}") from exc
        except OverflowError:
            try:
                is_neg = bool(value < 0)
            except Exception:  # noqa: BLE001
                is_neg = False
            return -math.inf if is_neg else math.inf
        if type(fval) is not float:
            raise TypeError(f"{name} must be a number, got {_safe_repr(value)}")
        return fval
    raise TypeError(f"{name} must be a number, got {_safe_repr(value)}")


def inverse_kinematics(leg: Leg, target: Sequence[float]) -> JointAngles:
    """Closed-form IK (knee-up branch) for a body-frame foot target.

    Raises :class:`UnreachableError` for targets beyond reach or outside joint limits and
    :class:`SingularityError` for targets on the coxa axis or with the knee (nearly)
    straight or folded.
    """
    if isinstance(target, (str, bytes, bytearray, memoryview, range)) or not isinstance(
        target, Sequence
    ):
        raise TypeError(
            f"{leg.name}: target must be a 3-coordinate sequence, got {_safe_repr(target)}"
        )
    if len(target) != 3:
        raise ValueError(f"{leg.name}: target must have 3 coordinates, got {len(target)}")
    coords: list[float] = []
    for v in target:
        if isinstance(v, bool) or type(v).__name__ == "bool_" or not isinstance(v, numbers.Real):
            raise TypeError(f"{leg.name}: target coordinates must be numbers, got {_safe_repr(v)}")
        coords.append(_to_float_or_inf(v, name=f"{leg.name}: target coordinates"))
    tx, ty, tz = coords
    if not all(math.isfinite(v) for v in (tx, ty, tz)):
        raise UnreachableError(f"{leg.name}: non-finite target {_safe_repr(tuple(target))}")
    try:
        lx, ly, lz = body_to_leg(leg, (tx, ty, tz))
    except ValueError as exc:
        raise UnreachableError(f"{leg.name}: target overflows body_to_leg transform") from exc
    rho = math.hypot(lx, ly)
    if rho < MIN_COXA_RADIUS_MM:
        raise SingularityError(
            f"{leg.name}: foot {rho:.3f} mm from the coxa axis "
            f"(< {MIN_COXA_RADIUS_MM:g} mm), coxa angle undefined"
        )
    coxa = math.atan2(ly, lx)
    r = rho - leg.coxa
    reach = math.hypot(r, lz)
    if reach > leg.max_reach + REACH_TOL_MM:
        raise UnreachableError(
            f"{leg.name}: target {reach:.2f} mm from the femur pivot, "
            f"beyond max reach {leg.max_reach:.2f} mm"
        )
    if reach < leg.min_reach - REACH_TOL_MM:
        raise UnreachableError(
            f"{leg.name}: target {reach:.2f} mm from the femur pivot, "
            f"inside min reach {leg.min_reach:.2f} mm"
        )
    cos_knee = (reach * reach - leg.femur**2 - leg.tibia**2) / (2.0 * leg.femur * leg.tibia)
    tibia = -math.acos(max(-1.0, min(1.0, cos_knee)))
    if abs(math.sin(tibia)) < math.sin(math.radians(KNEE_SINGULARITY_MARGIN_DEG)):
        raise SingularityError(
            f"{leg.name}: knee at {math.degrees(tibia):.2f} deg is within "
            f"{KNEE_SINGULARITY_MARGIN_DEG:g} deg of straight/folded (det J ~ 0)"
        )
    femur = wrap_angle(
        math.atan2(lz, r)
        - math.atan2(leg.tibia * math.sin(tibia), leg.femur + leg.tibia * math.cos(tibia))
    )
    angles = JointAngles(coxa, femur, tibia)
    violations = joint_limit_violations(leg, angles)
    if violations:
        raise UnreachableError(f"{leg.name}: joint limits violated: {'; '.join(violations)}")
    return angles


def is_reachable(leg: Leg, target: Sequence[float]) -> bool:
    try:
        inverse_kinematics(leg, target)
    except KinematicsError:
        return False
    return True


Matrix3 = tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]


def jacobian(leg: Leg, angles: JointAngles) -> Matrix3:
    """Analytic body-frame Jacobian d(foot xyz)/d(coxa, femur, tibia), mm/rad."""
    clean = _clean_joint_angles(angles)
    c1, s1 = math.cos(clean.coxa), math.sin(clean.coxa)
    a23 = clean.femur + clean.tibia
    rho, z = _planar(leg, clean)
    drho2, drho3 = -z, -leg.tibia * math.sin(a23)
    dz2, dz3 = rho - leg.coxa, leg.tibia * math.cos(a23)
    leg_rows = (
        (-rho * s1, drho2 * c1, drho3 * c1),
        (rho * c1, drho2 * s1, drho3 * s1),
        (0.0, dz2, dz3),
    )
    cy, sy = math.cos(leg.yaw), math.sin(leg.yaw)
    row_x = tuple(cy * leg_rows[0][k] - sy * leg_rows[1][k] for k in range(3))
    row_y = tuple(sy * leg_rows[0][k] + cy * leg_rows[1][k] for k in range(3))
    return (row_x, row_y, leg_rows[2])  # type: ignore[return-value]


def det3(m: Sequence[Sequence[float]]) -> float:
    if isinstance(m, (str, bytes, bytearray, memoryview, range)) or not isinstance(m, Sequence):
        raise TypeError(f"m must be a 3x3 numeric matrix, got {_safe_repr(m)}")
    if len(m) != 3:
        raise ValueError(f"m must have 3 rows, got {len(m)}")
    rows: list[tuple[float, float, float]] = []
    for r_idx, row in enumerate(m):
        if isinstance(row, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            row, Sequence
        ):
            raise TypeError(f"m[{r_idx}] must be a 3-element row, got {_safe_repr(row)}")
        if len(row) != 3:
            raise ValueError(f"m[{r_idx}] must have 3 elements, got {len(row)}")
        rows.append(
            (
                _require_finite(f"m[{r_idx}][0]", row[0]),
                _require_finite(f"m[{r_idx}][1]", row[1]),
                _require_finite(f"m[{r_idx}][2]", row[2]),
            )
        )
    a, b, c = rows
    val = (
        a[0] * (b[1] * c[2] - b[2] * c[1])
        - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0])
    )
    if not math.isfinite(val):
        raise ValueError("det3 overflows IEEE-754 float")
    return val


def jacobian_determinant(leg: Leg, angles: JointAngles) -> float:
    """Closed form: det J = -rho * femur * tibia * sin(tibia). Zero <=> singular."""
    clean = _clean_joint_angles(angles)
    rho, _ = _planar(leg, clean)
    return -rho * leg.femur * leg.tibia * math.sin(clean.tibia)


def _radial_interval(
    leg: Leg, coxa: float, z: float, step_mm: float
) -> tuple[float, float] | None:
    """Largest contiguous reachable rho interval along a coxa direction at height z."""

    def ok(rho: float) -> bool:
        return is_reachable(leg, leg_to_body(leg, (rho * math.cos(coxa), rho * math.sin(coxa), z)))

    rho_max = leg.coxa + leg.max_reach + step_mm
    count = int(rho_max / step_mm) + 1
    samples = [MIN_COXA_RADIUS_MM + i * step_mm for i in range(count)]
    flags = [ok(rho) for rho in samples]
    best: tuple[int, int] | None = None
    start = None
    for i, flag in enumerate([*flags, False]):
        if flag and start is None:
            start = i
        elif not flag and start is not None:
            if best is None or (i - 1 - start) > (best[1] - best[0]):
                best = (start, i - 1)
            start = None
    if best is None:
        return None

    def refine(good: float, bad: float) -> float:
        for _ in range(30):
            mid = 0.5 * (good + bad)
            if ok(mid):
                good = mid
            else:
                bad = mid
        return good

    i0, i1 = best
    r_in = samples[i0] if i0 == 0 else refine(samples[i0], samples[i0 - 1])
    r_out = samples[i1] if i1 == len(samples) - 1 else refine(samples[i1], samples[i1 + 1])
    return r_in, r_out


def ground_workspace(
    leg: Leg, z: float, *, coxa_samples: int = 37, step_mm: float = 1.0
) -> list[tuple[float, float]]:
    """Closed outline (body-frame x, y) of foot positions the leg can reach at height z.

    Each boundary point is found with the real IK (joint limits + singularity guards).
    """
    _require_finite("z", z)
    _require_int_min("coxa_samples", coxa_samples, 2)
    _require_positive("step_mm", step_mm)
    lo, hi = leg.limits.bounds()["coxa"]
    outer: list[tuple[float, float]] = []
    inner: list[tuple[float, float]] = []
    for i in range(coxa_samples):
        coxa = lo + (hi - lo) * i / (coxa_samples - 1)
        interval = _radial_interval(leg, coxa, z, step_mm)
        if interval is None:
            continue
        for rho, bucket in ((interval[1], outer), (interval[0], inner)):
            p = leg_to_body(leg, (rho * math.cos(coxa), rho * math.sin(coxa), z))
            bucket.append((p.x, p.y))
    return outer + inner[::-1]


# --------------------------------------------------------------------------------------
# Gaits
# --------------------------------------------------------------------------------------


def _require_gait_fraction(name: str, value: Any) -> Fraction:
    if isinstance(value, bool) or type(value).__name__ == "bool_":
        raise TypeError(f"{name} must be a finite number or Fraction, got {_safe_repr(value)}")
    if isinstance(value, Fraction):
        return Fraction(value.numerator, value.denominator)
    if isinstance(value, int):
        try:
            return Fraction(int.__index__(value))
        except TypeError as exc:
            raise TypeError(
                f"{name} must be a finite number or Fraction, got {_safe_repr(value)}"
            ) from exc
    if isinstance(value, numbers.Integral):
        try:
            ival = operator.index(value)
        except TypeError as exc:
            raise TypeError(
                f"{name} must be a finite number or Fraction, got {_safe_repr(value)}"
            ) from exc
        if type(ival) is not int:
            raise TypeError(f"{name} must be a finite number or Fraction, got {_safe_repr(value)}")
        return Fraction(ival)
    if isinstance(value, numbers.Rational):
        try:
            num = operator.index(value.numerator)
            den = operator.index(value.denominator)
        except (AttributeError, TypeError) as exc:
            raise TypeError(
                f"{name} must be a finite number or Fraction, got {_safe_repr(value)}"
            ) from exc
        if type(num) is not int or type(den) is not int or den == 0:
            raise TypeError(f"{name} must be a finite number or Fraction, got {_safe_repr(value)}")
        return Fraction(num, den)
    if isinstance(value, float):
        try:
            fval = float.__float__(value)
        except TypeError as exc:
            raise TypeError(
                f"{name} must be a finite number or Fraction, got {_safe_repr(value)}"
            ) from exc
    elif isinstance(value, numbers.Real):
        try:
            fval = float(value)
        except (TypeError, ValueError) as exc:
            raise TypeError(
                f"{name} must be a finite number or Fraction, got {_safe_repr(value)}"
            ) from exc
        except OverflowError as exc:
            raise ValueError(f"{name} overflows IEEE-754 float: {_safe_repr(value)}") from exc
        if type(fval) is not float:
            raise TypeError(f"{name} must be a finite number or Fraction, got {_safe_repr(value)}")
    else:
        raise TypeError(f"{name} must be a finite number or Fraction, got {_safe_repr(value)}")
    if not math.isfinite(fval):
        raise ValueError(f"{name} must be finite, got {_safe_repr(value)}")
    # Recover exact small-denominator rationals (e.g. 2/3, 1/3, 0.7, 0.3) ONLY when
    # their float64 rounding is bit-for-bit identical to fval; otherwise keep exact Fraction(fval).
    cand = Fraction(fval).limit_denominator(1_000_000_000)
    return cand if float(cand) == fval else Fraction(fval)


class _FrozenMapping(Mapping[Any, Any]):
    """Immutable, picklable, deepcopy-compatible mapping backed by MappingProxyType.

    Note: ``dataclasses.asdict()`` preserves ``_FrozenMapping`` instances (rather than downgrading
    them to mutable ``dict``s); use ``.to_dict()`` or ``dict(mapping)`` for plain JSON output.
    """

    __slots__ = ("_data",)

    def __init__(self, items: Mapping[Any, Any] | None = None, /) -> None:
        if hasattr(self, "_data"):
            raise AttributeError("_FrozenMapping is immutable")
        if items is None:
            data: dict[Any, Any] = {}
        elif isinstance(items, Mapping):
            data = dict(items)
        else:
            raise TypeError(f"_FrozenMapping requires a Mapping, got {_safe_repr(items)}")
        object.__setattr__(self, "_data", MappingProxyType(data))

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
        return (_FrozenMapping, (dict(self._data),))

    def __reduce__(self) -> tuple[Any, ...]:
        return (_FrozenMapping, (dict(self._data),))

    def __deepcopy__(self, memo: dict[int, Any]) -> _FrozenMapping:
        return _FrozenMapping(
            {copy.deepcopy(k, memo): copy.deepcopy(v, memo) for k, v in self._data.items()}
        )


@dataclass(frozen=True)
class Gait:
    """Periodic gait: duty factor beta and the phase at which each leg lifts off.

    Each leg swings for ``1 - beta`` of the cycle starting at ``swing_start[leg]`` and
    is grounded for the remaining ``beta``.
    """

    name: str
    duty_factor: Fraction
    swing_start: Mapping[str, Fraction]
    summary: str

    def __post_init__(self) -> None:
        clean_name = _plain_str(self.name) if isinstance(self.name, str) else ""
        if not isinstance(self.name, str) or not clean_name.strip():
            raise ValueError(f"gait.name must be a non-empty string, got {_safe_repr(self.name)}")
        if not isinstance(self.summary, str):
            raise TypeError(f"gait.summary must be a string, got {_safe_repr(self.summary)}")
        clean_summary = _plain_str(self.summary)
        beta = _require_gait_fraction("gait.duty_factor", self.duty_factor)
        if not (0 < beta < 1):
            raise ValueError(
                f"gait.duty_factor must satisfy 0 < duty_factor < 1, got {_safe_repr(self.duty_factor)}"
            )
        if not isinstance(self.swing_start, Mapping):
            raise TypeError(
                f"gait.swing_start must be a mapping of leg names to phases, got {_safe_repr(self.swing_start)}"
            )
        expected_legs = set(LEG_ORDER)
        normalized_items: dict[str, Any] = {}
        extra_keys: list[str] = []
        for raw_key, raw_phase in self.swing_start.items():
            if not isinstance(raw_key, str):
                extra_keys.append(_safe_repr(raw_key))
                continue
            plain_key = _plain_str(raw_key)
            if plain_key not in expected_legs:
                extra_keys.append(plain_key)
                continue
            if plain_key in normalized_items:
                raise ValueError(f"gait.swing_start has duplicate entries for leg {plain_key!r}")
            normalized_items[plain_key] = raw_phase
        missing = sorted(expected_legs - set(normalized_items))
        if missing or extra_keys:
            raise ValueError(
                f"gait.swing_start must define all 6 legs {list(LEG_ORDER)} "
                f"(missing={missing}, unexpected={sorted(extra_keys)})"
            )
        clean_starts: dict[str, Fraction] = {}
        for leg_name in LEG_ORDER:
            start_phase = normalized_items[leg_name]
            p = _require_gait_fraction(f"gait.swing_start[{leg_name!r}]", start_phase)
            if not (0 <= p < 1):
                raise ValueError(
                    f"gait.swing_start[{leg_name!r}] must be in [0, 1), "
                    f"got {_safe_repr(start_phase)}"
                )
            clean_starts[leg_name] = p
        object.__setattr__(self, "name", clean_name)
        object.__setattr__(self, "summary", clean_summary)
        object.__setattr__(self, "duty_factor", beta)
        object.__setattr__(self, "swing_start", _FrozenMapping(clean_starts))

    def to_dict(self) -> dict[str, Any]:
        """Return a plain, JSON-serializable dictionary representation of this gait."""
        return {
            "name": self.name,
            "duty_factor": float(self.duty_factor),
            "swing_start": {k: float(v) for k, v in self.swing_start.items()},
            "summary": self.summary,
        }

    @property
    def swing_fraction(self) -> Fraction:
        return 1 - self.duty_factor


F = Fraction
GAITS: Mapping[str, Gait] = MappingProxyType(
    {
        "tripod": Gait(
            "tripod",
            F(1, 2),
            {"LF": F(0), "RM": F(0), "LR": F(0), "RF": F(1, 2), "LM": F(1, 2), "RR": F(1, 2)},
            "two alternating tripods, 3 feet down: fastest, smallest margin",
        ),
        "wave": Gait(
            "wave",
            F(5, 6),
            {"LR": F(0), "LM": F(1, 6), "LF": F(2, 6), "RR": F(3, 6), "RM": F(4, 6), "RF": F(5, 6)},
            "one leg swings at a time, back to front, 5 feet down: slowest, largest margin",
        ),
        "ripple": Gait(
            "ripple",
            F(2, 3),
            {"LR": F(0), "LM": F(1, 3), "LF": F(2, 3), "RR": F(1, 2), "RM": F(5, 6), "RF": F(1, 6)},
            "one leg per side swings, back to front; sides half a cycle apart, 4 feet down",
        ),
    }
)


def _resolve_gait(gait: Gait | str) -> Gait:
    """Resolve a gait name or validate a Gait instance consistently across APIs."""
    if isinstance(gait, str):
        try:
            gait_key = str.__str__(gait)
        except Exception:  # noqa: BLE001
            gait_key = None
        if gait_key is None or gait_key not in GAITS:
            raise ValueError(f"Unknown gait {_safe_repr(gait)}; expected one of {sorted(GAITS)}")
        return GAITS[gait_key]
    if isinstance(gait, Gait):
        return gait
    raise TypeError(f"gait must be a gait name (str) or Gait, got {_safe_repr(gait)}")


class FootTarget(NamedTuple):
    position: Vec3
    in_contact: bool
    progress: float  # progress through the current stance or swing, in [0, 1)


def _as_phase(phase: float | Fraction) -> Fraction:
    return _require_gait_fraction("phase", phase) % 1


def leg_phase(gait: Gait, leg: str, phase: float | Fraction) -> tuple[bool, Fraction]:
    """(in_contact, progress) of one leg at gait phase phi (wrapped into [0, 1))."""
    since_lift = (_as_phase(phase) - gait.swing_start[leg]) % 1
    swing = gait.swing_fraction
    if since_lift < swing:
        return False, since_lift / swing
    return True, (since_lift - swing) / gait.duty_factor


def _leg_target_for_progress(
    hexapod: Hexapod,
    leg: Leg,
    *,
    in_contact: bool,
    p: float,
    stride_mm: float,
    lift_mm: float,
    ux: float,
    uy: float,
    neutral: Vec3 | None = None,
) -> Vec3:
    """Single source of truth for stance linear-slide and swing cycloid + raised-cosine trajectory."""
    if in_contact:
        along = stride_mm / 2.0 - stride_mm * p
        rise = 0.0
    else:
        along = -stride_mm / 2.0 + stride_mm * (
            p - math.sin(2.0 * math.pi * p) / (2.0 * math.pi)
        )
        rise = lift_mm * (1.0 - math.cos(2.0 * math.pi * p)) / 2.0
    n = hexapod.neutral_foot(leg) if neutral is None else neutral
    return Vec3(n.x + along * ux, n.y + along * uy, n.z + rise)


def _deg_to_rad(deg: float) -> float:
    """Convert degrees to radians after exact modulo-360 reduction (sign-preserving on (-360, 360))."""
    rem = math.fmod(deg, 360.0)
    return math.radians(0.0 if rem == 0.0 else rem)


def foot_targets(
    hexapod: Hexapod,
    gait: Gait,
    phase: float | Fraction,
    *,
    stride_mm: float = DEFAULT_STRIDE_MM,
    lift_mm: float = DEFAULT_LIFT_MM,
    heading_deg: float = 0.0,
) -> dict[str, FootTarget]:
    """Body-frame foot targets at phase phi for straight-line walking along ``heading_deg``.

    Stance: the foot slides backwards at constant speed from +stride/2 to -stride/2
    (the body moves forward over it). Swing: a cycloid along the stride (zero speed at
    lift-off and touch-down) with a raised-cosine lift of ``lift_mm``.
    """
    stride = _require_non_negative("stride_mm", stride_mm)
    lift = _require_non_negative("lift_mm", lift_mm)
    heading = _require_finite("heading_deg", heading_deg)
    heading_rad = _deg_to_rad(heading)
    ux, uy = math.cos(heading_rad), math.sin(heading_rad)
    out: dict[str, FootTarget] = {}
    for leg in hexapod.legs:
        contact, progress = leg_phase(gait, leg.name, phase)
        p = float(progress)
        pos = _leg_target_for_progress(
            hexapod,
            leg,
            in_contact=contact,
            p=p,
            stride_mm=stride,
            lift_mm=lift,
            ux=ux,
            uy=uy,
        )
        out[leg.name] = FootTarget(pos, contact, p)
    return out


# --------------------------------------------------------------------------------------
# Support polygon, static stability margin and static servo load
# --------------------------------------------------------------------------------------


def _is_coord_pair(obj: Any, *, exact_len: bool) -> bool:
    """Return True iff obj is an ordered 2-element (or >=2) coordinate sequence or 1-D array."""
    if isinstance(obj, (str, bytes, bytearray, memoryview, range, Mapping, set, frozenset)):
        return False
    is_seq = isinstance(obj, Sequence)
    is_1d_array = hasattr(obj, "__array__") and getattr(obj, "ndim", None) == 1
    if not (is_seq or is_1d_array):
        return False
    try:
        n = len(obj)
    except TypeError:
        return False
    return n == 2 if exact_len else n >= 2


def convex_hull_exact(points: Iterable[Sequence[float]]) -> list[tuple[Fraction, Fraction]]:
    """Exact Fraction Andrew's monotone chain preserving >53-bit integer and Rational coordinates."""
    fpts: list[tuple[Fraction, Fraction]] = []
    for idx, p in enumerate(points):
        if not _is_coord_pair(p, exact_len=False):
            raise TypeError(f"points[{idx}] must be a 2-coordinate sequence, got {_safe_repr(p)}")
        x, fx = _to_coord_with_exact(p[0], name=f"points[{idx}][0]")
        y, fy = _to_coord_with_exact(p[1], name=f"points[{idx}][1]")
        if not math.isfinite(x):
            raise ValueError(f"points[{idx}][0] must be finite, got {_safe_repr(p[0])}")
        if not math.isfinite(y):
            raise ValueError(f"points[{idx}][1] must be finite, got {_safe_repr(p[1])}")
        fpts.append((fx if fx is not None else Fraction(x), fy if fy is not None else Fraction(y)))
    return _convex_hull_exact(fpts)


def convex_hull(points: Iterable[Sequence[float]]) -> list[tuple[float, float]]:
    """Andrew's monotone chain: counter-clockwise float hull, duplicates & collinear points removed."""
    validated: list[tuple[float, float]] = []
    exact_pts: list[tuple[Fraction | None, Fraction | None]] = []
    needs_exact = False
    for idx, p in enumerate(points):
        if not _is_coord_pair(p, exact_len=False):
            raise TypeError(f"points[{idx}] must be a 2-coordinate sequence, got {_safe_repr(p)}")
        x, fx = _to_coord_with_exact(p[0], name=f"points[{idx}][0]")
        y, fy = _to_coord_with_exact(p[1], name=f"points[{idx}][1]")
        if not math.isfinite(x):
            raise ValueError(f"points[{idx}][0] must be finite, got {_safe_repr(p[0])}")
        if not math.isfinite(y):
            raise ValueError(f"points[{idx}][1] must be finite, got {_safe_repr(p[1])}")
        validated.append((x, y))
        exact_pts.append((fx, fy))
        if fx is not None or fy is not None:
            needs_exact = True
    if needs_exact:
        fpts = [
            (fx if fx is not None else Fraction(px), fy if fy is not None else Fraction(py))
            for (px, py), (fx, fy) in zip(validated, exact_pts)
        ]
        # Round exact vertices to float and then run the deduplicating/collinearity pass below so
        # the returned float hull never contains duplicate or float-collinear interior vertices.
        validated = [(float(fx), float(fy)) for fx, fy in _convex_hull_exact(fpts)]
    pts = sorted(set(validated))
    if len(pts) <= 2:
        return pts

    # Overflow-free midpoint shift + bit-exact power-of-2 scaling via frexp/ldexp when coordinates
    # approach IEEE-754 extremes so cross products never overflow to inf - inf = nan.
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    max_abs = max(abs(x_min), abs(x_max), abs(y_min), abs(y_max))
    cx = 0.5 * x_min + 0.5 * x_max
    cy = 0.5 * y_min + 0.5 * y_max
    span = max(max(abs(x - cx), abs(y - cy)) for x, y in pts)
    if span == 0.0:
        return [pts[0]]
    use_exact = max_abs > 1e100 or span < 1e-100
    fpts = [(Fraction(x), Fraction(y)) for x, y in pts] if use_exact else None

    def cross_sign(oi: int, ai: int, bi: int) -> int:
        if fpts is not None:
            ox, oy = fpts[oi]
            ax, ay = fpts[ai]
            bx, by = fpts[bi]
            exact = (ax - ox) * (by - oy) - (ay - oy) * (bx - ox)
            return 1 if exact > 0 else (-1 if exact < 0 else 0)
        ox, oy = pts[oi]
        ax, ay = pts[ai]
        bx, by = pts[bi]
        t1 = (ax - ox) * (by - oy)
        t2 = (ay - oy) * (bx - ox)
        val = t1 - t2
        if not math.isfinite(val) or abs(val) <= 1e-11 * (abs(t1) + abs(t2)):
            exact = (Fraction(ax) - Fraction(ox)) * (Fraction(by) - Fraction(oy)) - (
                Fraction(ay) - Fraction(oy)
            ) * (Fraction(bx) - Fraction(ox))
            return 1 if exact > 0 else (-1 if exact < 0 else 0)
        return 1 if val > 0.0 else (-1 if val < 0.0 else 0)

    lower: list[int] = []
    for idx in range(len(pts)):
        while len(lower) >= 2 and cross_sign(lower[-2], lower[-1], idx) <= 0:
            lower.pop()
        lower.append(idx)
    upper: list[int] = []
    for idx in range(len(pts) - 1, -1, -1):
        while len(upper) >= 2 and cross_sign(upper[-2], upper[-1], idx) <= 0:
            upper.pop()
        upper.append(idx)
    return [pts[i] for i in lower[:-1] + upper[:-1]]


def _exact_fraction_signed_dist(fcross: Fraction, len_sq: Fraction) -> float:
    """Convert sign(fcross) * sqrt(fcross^2 / len_sq) to float without overflow or sign flip."""
    if fcross == 0:
        return 0.0
    ratio_sq = (fcross * fcross) / len_sq
    num, den = ratio_sq.numerator, ratio_sq.denominator
    shift = (num.bit_length() - den.bit_length()) // 2
    if shift > 0:
        scaled_sq = Fraction(num, den << (2 * shift))
    elif shift < 0:
        scaled_sq = Fraction(num << (-2 * shift), den)
    else:
        scaled_sq = ratio_sq
    root = math.sqrt(float(scaled_sq))
    try:
        mag = math.ldexp(root, shift)
    except OverflowError:
        mag = math.inf
    if mag == 0.0:
        mag = math.nextafter(0.0, 1.0)
    return mag if fcross > 0 else -mag


def _convex_hull_exact(points: Sequence[tuple[Fraction, Fraction]]) -> list[tuple[Fraction, Fraction]]:
    """Exact Fraction Andrew's monotone chain preserving >53-bit integer coordinates."""
    pts = sorted(set(points))
    if len(pts) <= 2:
        return pts

    def _cross(o: tuple[Fraction, Fraction], a: tuple[Fraction, Fraction], b: tuple[Fraction, Fraction]) -> Fraction:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[tuple[Fraction, Fraction]] = []
    for p in pts:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[tuple[Fraction, Fraction]] = []
    for p in reversed(pts):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _to_coord_with_exact(value: Any, *, name: str) -> tuple[float, Fraction | None]:
    """Convert coordinate (int, float, Rational, or Real) to float (or +/-inf) plus exact Fraction when needed."""
    fval = _to_float_or_inf(value, name=name)
    if isinstance(value, int) and not isinstance(value, bool):
        ival = int.__index__(value)
        if math.isfinite(fval) and abs(ival) > (1 << 53):
            return fval, Fraction(ival)
    elif isinstance(value, numbers.Integral) and not isinstance(value, bool):
        ival = operator.index(value)
        if math.isfinite(fval) and abs(ival) > (1 << 53):
            return fval, Fraction(ival)
    elif (
        isinstance(value, numbers.Rational)
        and not isinstance(value, bool)
        and math.isfinite(fval)
    ):
        return fval, Fraction(operator.index(value.numerator), operator.index(value.denominator))
    return fval, None


def stability_margin(
    points: Iterable[Sequence[float]], com: Sequence[float] = (0.0, 0.0)
) -> float:
    """Static stability margin (mm) of a CoM projection over a set of grounded feet.

    Accepts ``int``, ``float``, :class:`numbers.Rational` (such as :class:`fractions.Fraction`),
    and :class:`numbers.Real` (including NumPy numeric scalars and 1-D coordinate rows). Positive:
    the CoM is strictly inside the convex support polygon and the value is the exact distance to
    its nearest edge. Zero or negative: on or outside an edge. Fewer than three non-collinear feet
    give ``-inf`` (no support area). Any coordinate that is non-finite or overflows IEEE-754
    ``float`` returns ``nan`` (fail-closed; never treated as positive).
    """
    if not _is_coord_pair(com, exact_len=True):
        raise TypeError(
            f"com must be a 2-tuple of real numbers (int, float, or Rational), got {_safe_repr(com)}"
        )
    try:
        cx, fcx_in = _to_coord_with_exact(com[0], name="com[0]")
        cy, fcy_in = _to_coord_with_exact(com[1], name="com[1]")
    except TypeError as exc:
        raise TypeError(
            f"com must be a 2-tuple of real numbers (int, float, or Rational), got {_safe_repr(com)}"
        ) from exc
    pts: list[tuple[float, float]] = []
    exact_pts: list[tuple[Fraction | None, Fraction | None]] = []
    needs_exact = fcx_in is not None or fcy_in is not None
    for idx, p in enumerate(points):
        if not _is_coord_pair(p, exact_len=False):
            raise TypeError(f"points[{idx}] must contain numeric coordinates, got {_safe_repr(p)}")
        try:
            px, fpx = _to_coord_with_exact(p[0], name=f"points[{idx}][0]")
            py, fpy = _to_coord_with_exact(p[1], name=f"points[{idx}][1]")
        except TypeError as exc:
            raise TypeError(
                f"points[{idx}] must contain numeric coordinates, got {_safe_repr(p)}"
            ) from exc
        pts.append((px, py))
        exact_pts.append((fpx, fpy))
        if fpx is not None or fpy is not None:
            needs_exact = True
    if not (math.isfinite(cx) and math.isfinite(cy)):
        return math.nan
    if any(not (math.isfinite(x) and math.isfinite(y)) for x, y in pts):
        return math.nan
    if needs_exact:
        fcx_exact = fcx_in if fcx_in is not None else Fraction(cx)
        fcy_exact = fcy_in if fcy_in is not None else Fraction(cy)
        fpts = [
            (fx if fx is not None else Fraction(px), fy if fy is not None else Fraction(py))
            for (px, py), (fx, fy) in zip(pts, exact_pts)
        ]
        fhull = _convex_hull_exact(fpts)
        if len(fhull) < 3:
            return -math.inf
        best_exact = math.inf
        n_fhull = len(fhull)
        for i, (fax, fay) in enumerate(fhull):
            fbx, fby = fhull[(i + 1) % n_fhull]
            fex, fey = fbx - fax, fby - fay
            len_sq = fex * fex + fey * fey
            if len_sq == 0:
                return math.nan
            fcross = fex * (fcy_exact - fay) - fey * (fcx_exact - fax)
            dist = _exact_fraction_signed_dist(fcross, len_sq)
            if math.isnan(dist):
                return math.nan
            best_exact = min(best_exact, dist)
        return best_exact
    try:
        hull = convex_hull(pts)
    except ValueError:
        return math.nan
    if len(hull) < 3:
        return -math.inf
    best = math.inf
    n_hull = len(hull)
    fcx: Fraction | None = None
    fcy: Fraction | None = None
    for i, (ax, ay) in enumerate(hull):
        bx, by = hull[(i + 1) % n_hull]
        # Shift relative to p1 = (ax, ay) FIRST (never scaling before subtracting) and
        # divide last; fall back to exact Fraction arithmetic on boundary, near-zero,
        # underflow, or extreme-scale edges so exact on-edge CoMs are 0.0 and far hulls never NaN.
        ex = bx - ax
        ey = by - ay
        dcx = cx - ax
        dcy = cy - ay
        length = math.hypot(ex, ey) if (math.isfinite(ex) and math.isfinite(ey)) else math.nan
        p1 = ex * dcy if (math.isfinite(ex) and math.isfinite(dcy)) else math.nan
        p2 = ey * dcx if (math.isfinite(ey) and math.isfinite(dcx)) else math.nan
        cross = p1 - p2
        fast_ok = (
            math.isfinite(length)
            and length > 1e-150
            and math.isfinite(p1)
            and math.isfinite(p2)
            and math.isfinite(cross)
            and (p1 == 0.0 or abs(p1) > 1e-150)
            and (p2 == 0.0 or abs(p2) > 1e-150)
            and abs(cross) > 1e-11 * (abs(p1) + abs(p2))
        )
        if fast_ok:
            dist = cross / length
        else:
            if fcx is None or fcy is None:
                fcx, fcy = Fraction(cx), Fraction(cy)
            fax, fay = Fraction(ax), Fraction(ay)
            fbx, fby = Fraction(bx), Fraction(by)
            fex, fey = fbx - fax, fby - fay
            len_sq = fex * fex + fey * fey
            if len_sq == 0:
                return math.nan
            fcross = fex * (fcy - fay) - fey * (fcx - fax)
            dist = _exact_fraction_signed_dist(fcross, len_sq)
        if math.isnan(dist):
            return math.nan
        best = min(best, dist)
    return best


def _solve3(m: Sequence[Sequence[float]], b: Sequence[float]) -> tuple[float, float, float]:
    rows: list[list[float]] = []
    rhs: list[float] = []
    for row, bi in zip(m, b):
        rscale = max(abs(row[0]), abs(row[1]), abs(row[2]))
        if not math.isfinite(rscale) or rscale == 0.0:
            raise ValueError("singular 3x3 system (collinear support feet)")
        rows.append([row[0] / rscale, row[1] / rscale, row[2] / rscale])
        rhs.append(bi / rscale)
    cscales = [max(abs(rows[0][c]), abs(rows[1][c]), abs(rows[2][c])) for c in range(3)]
    if any(not math.isfinite(cs) or cs == 0.0 for cs in cscales):
        raise ValueError("singular 3x3 system (collinear support feet)")
    eq = [[rows[r][c] / cscales[c] for c in range(3)] for r in range(3)]
    det = det3(eq)
    if not math.isfinite(det) or abs(det) <= 1e-12:
        raise ValueError("singular 3x3 system (collinear support feet)")
    out: list[float] = []
    for col in range(3):
        mc = [[rhs[r] if c == col else eq[r][c] for c in range(3)] for r in range(3)]
        val = (det3(mc) / det) / cscales[col]
        if not math.isfinite(val):
            raise ValueError("singular 3x3 system (collinear support feet)")
        out.append(val)
    return out[0], out[1], out[2]


def _equilibrate_load_coords(
    xs: Sequence[float], ys: Sequence[float]
) -> tuple[list[float], list[float], list[float], list[float], float, float, float, float]:
    """Scale and rotate shifted foot coordinates into their centered principal-axis frame.

    Returns (ux, uy, ps, qs, mp, mq, ep, eq) where (ux, uy) are uniformly scaled into [-1, 1],
    (ps, qs) are orthogonally rotated along principal covariance axes, (mp, mq) are their means,
    and (ep, eq) are their RMS spreads. Raises ValueError if the support feet are collinear.
    """
    n = len(xs)
    if n < 3:
        raise ValueError("singular 3x3 system (collinear support feet)")
    scale = max((max(abs(x), abs(y)) for x, y in zip(xs, ys)), default=0.0)
    if not math.isfinite(scale) or scale == 0.0:
        raise ValueError("singular 3x3 system (collinear support feet)")
    ux = [x / scale for x in xs]
    uy = [y / scale for y in ys]
    mx = sum(ux) / n
    my = sum(uy) / n
    du = [x - mx for x in ux]
    dv = [y - my for y in uy]
    cuu = sum(d * d for d in du)
    cvv = sum(d * d for d in dv)
    cuv = sum(a * b for a, b in zip(du, dv))
    theta = 0.5 * math.atan2(2.0 * cuv, cuu - cvv)
    ct, st = math.cos(theta), math.sin(theta)
    ps = [x * ct + y * st for x, y in zip(ux, uy)]
    qs = [-x * st + y * ct for x, y in zip(ux, uy)]
    mp = sum(ps) / n
    mq = sum(qs) / n
    ep = math.sqrt(sum((p - mp) ** 2 for p in ps) / n)
    eq = math.sqrt(sum((q - mq) ** 2 for q in qs) / n)
    e_max = max(ep, eq)
    e_min = min(ep, eq)
    if not math.isfinite(e_max) or e_max == 0.0 or e_min <= 1e-11 * e_max:
        raise ValueError("singular 3x3 system (collinear support feet)")
    return ux, uy, ps, qs, mp, mq, ep, eq


def _unconstrained_load_share(
    xs: Sequence[float], ys: Sequence[float], weight_n: float
) -> list[float]:
    _, _, ps, qs, mp, mq, ep, eq = _equilibrate_load_coords(xs, ys)
    n = float(len(ps))
    hp = [(p - mp) / ep for p in ps]
    hq = [(q - mq) / eq for q in qs]
    a11 = sum(v * v for v in hp)
    a22 = sum(v * v for v in hq)
    a12 = sum(a * b for a, b in zip(hp, hq))
    det = a11 * a22 - a12 * a12
    if not math.isfinite(det) or abs(det) <= 1e-12 * a11 * a22:
        raise ValueError("singular 3x3 system (collinear support feet)")
    b1 = -mp / ep
    b2 = -mq / eq
    alpha = (a22 * b1 - a12 * b2) / det
    beta = (-a12 * b1 + a11 * b2) / det
    inv_n = 1.0 / n
    loads = [weight_n * (inv_n + alpha * p + beta * q) for p, q in zip(hp, hq)]
    if not all(math.isfinite(f) for f in loads):
        raise ValueError("singular 3x3 system (collinear support feet)")
    return loads


def _solve_load_share_qp_dual_newton(
    ux: Sequence[float],
    uy: Sequence[float],
    weight_n: float,
    moment_tol_u: float,
) -> tuple[list[float] | None, bool]:
    """Exact minimum-norm QP solver for min 1/2 ||F||^2 s.t. sum(F)=W, sum(ux*F)=sum(uy*F)=0, F>=0.

    Works in centered principal-axis equilibrated coordinates so narrow stances (including
    outside-hull CoMs) and extreme coordinate scales remain O(1) conditioned. Returns
    (loads, certified_infeasible): by weak duality, Phi(lambda) >= -0.5 for every feasible instance,
    so dropping below -0.5 - 1e-6 certifies CoM is strictly outside the hull.
    """
    n = len(ux)
    _, _, ps, qs, mp, mq, ep, eq = _equilibrate_load_coords(ux, uy)
    hp = [(p - mp) / ep for p in ps]
    hq = [(q - mq) / eq for q in qs]
    b1 = -mp / ep
    b2 = -mq / eq

    def _phi_and_grad(l0: float, l1: float, l2: float) -> tuple[float, tuple[float, float, float]]:
        val = -l0 - b1 * l1 - b2 * l2
        g0 = -1.0
        g1 = -b1
        g2 = -b2
        for x, y in zip(hp, hq):
            f = l0 + l1 * x + l2 * y
            if f > 0.0:
                val += 0.5 * f * f
                g0 += f
                g1 += f * x
                g2 += f * y
        return val, (g0, g1, g2)

    a11 = sum(x * x for x in hp)
    a22 = sum(y * y for y in hq)
    a12 = sum(x * y for x, y in zip(hp, hq))
    det = a11 * a22 - a12 * a12
    l0 = 1.0 / float(n)
    l1 = (a22 * b1 - a12 * b2) / det
    l2 = (-a12 * b1 + a11 * b2) / det
    l_bound = 1e12 * (1.0 + abs(b1) + abs(b2))

    for _ in range(250):
        val, (g0, g1, g2) = _phi_and_grad(l0, l1, l2)
        if val < -0.5 - 1e-6:
            return None, True
        gnorm = math.sqrt(g0 * g0 + g1 * g1 + g2 * g2)
        if gnorm <= 1e-13:
            break
        s00 = s01 = s02 = s11 = s12 = s22 = 0.0
        for x, y in zip(hp, hq):
            if l0 + l1 * x + l2 * y > 0.0:
                s00 += 1.0
                s01 += x
                s02 += y
                s11 += x * x
                s12 += x * y
                s22 += y * y
        step: tuple[float, float, float, float] | None = None
        for mu in (0.0, 1e-12, 1e-9, 1e-6, 1e-3, 1.0):
            try:
                d0, d1, d2 = _solve3(
                    ((s00 + mu, s01, s02), (s01, s11 + mu, s12), (s02, s12, s22 + mu)),
                    (-g0, -g1, -g2),
                )
            except ValueError:
                continue
            dnorm = math.sqrt(d0 * d0 + d1 * d1 + d2 * d2)
            slope = g0 * d0 + g1 * d1 + g2 * d2
            if math.isfinite(slope) and dnorm > 0.0 and slope < -1e-18 * gnorm * dnorm:
                step = (d0, d1, d2, slope)
                break
        if step is None:
            d0, d1, d2 = -g0, -g1, -g2
            slope = -(gnorm * gnorm)
        else:
            d0, d1, d2, slope = step
        alpha = 1.0
        accepted = False
        for _ in range(60):
            nl0, nl1, nl2 = l0 + alpha * d0, l1 + alpha * d1, l2 + alpha * d2
            nval, _ = _phi_and_grad(nl0, nl1, nl2)
            if math.isfinite(nval) and nval <= val + 1e-4 * alpha * slope:
                l0, l1, l2 = nl0, nl1, nl2
                accepted = True
                break
            alpha *= 0.5
        if not accepted or (abs(l0) + abs(l1) + abs(l2) > l_bound):
            break

    # Polish on the converged active set when it spans 2-D; otherwise evaluate dual primal directly.
    active = [i for i, (x, y) in enumerate(zip(hp, hq)) if l0 + l1 * x + l2 * y > 0.0]
    tol = 1e-9 * weight_n
    if len(active) >= 3:
        try:
            sub_f = _unconstrained_load_share([ux[i] for i in active], [uy[i] for i in active], weight_n)
        except ValueError:
            sub_f = None
        if sub_f is not None and min(sub_f) >= -tol:
            clamped = [max(f, 0.0) for f in sub_f]
            sf = sum(clamped)
            mx = sum(ux[i] * f for i, f in zip(active, clamped))
            my = sum(uy[i] * f for i, f in zip(active, clamped))
            if abs(sf - weight_n) <= 1e-6 * weight_n and abs(mx) <= moment_tol_u and abs(my) <= moment_tol_u:
                loads = [0.0] * n
                for i, f in zip(active, clamped):
                    loads[i] = f
                return loads, False

    loads = [max(0.0, l0 + l1 * x + l2 * y) * weight_n for x, y in zip(hp, hq)]
    sf = sum(loads)
    mx = sum(x * f for x, f in zip(ux, loads))
    my = sum(y * f for y, f in zip(uy, loads))
    if abs(sf - weight_n) <= 1e-6 * weight_n and abs(mx) <= moment_tol_u and abs(my) <= moment_tol_u:
        return loads, False
    return None, False


def _solve_1d_edge_min_norm(
    indices: Sequence[int],
    coords: Sequence[float],
    weight_n: float,
    count: int,
) -> list[float] | None:
    """Exact minimum-norm non-negative load split along a collinear boundary edge through CoM (s=0)."""
    m = len(indices)
    if m == 0:
        return None
    max_s = max(abs(s) for s in coords)
    if max_s == 0.0:
        loads = [0.0] * count
        each = weight_n / m
        for i in indices:
            loads[i] = each
        return loads
    ts = [s / max_s for s in coords]
    # 2-variable dual: min 1/2 sum max(0, g0 + g1 * s_i)^2 - g0
    a00 = float(m)
    a01 = sum(ts)
    a11 = sum(s * s for s in ts)
    det = a00 * a11 - a01 * a01
    if abs(det) <= 1e-18:
        return None
    g0 = a11 / det
    g1 = -a01 / det
    for _ in range(100):
        val = -g0
        r0 = -1.0
        r1 = 0.0
        h00 = h01 = h11 = 0.0
        for s in ts:
            f = g0 + g1 * s
            if f > 0.0:
                val += 0.5 * f * f
                r0 += f
                r1 += f * s
                h00 += 1.0
                h01 += s
                h11 += s * s
        if val < -0.5 - 1e-6:
            return None
        rnorm = math.hypot(r0, r1)
        if rnorm <= 1e-13:
            break
        step_found = False
        d0 = d1 = slope = 0.0
        for mu in (0.0, 1e-12, 1e-8, 1e-4, 1.0):
            det_h = (h00 + mu) * (h11 + mu) - h01 * h01
            if abs(det_h) <= 1e-18:
                continue
            cand0 = (-(h11 + mu) * r0 + h01 * r1) / det_h
            cand1 = (h01 * r0 - (h00 + mu) * r1) / det_h
            sl = r0 * cand0 + r1 * cand1
            if math.isfinite(sl) and sl < -1e-18 * rnorm * math.hypot(cand0, cand1):
                d0, d1, slope = cand0, cand1, sl
                step_found = True
                break
        if not step_found:
            d0, d1 = -r0, -r1
            slope = -(rnorm * rnorm)
        alpha = 1.0
        moved = False
        for _ in range(50):
            ng0, ng1 = g0 + alpha * d0, g1 + alpha * d1
            nval = -ng0 + 0.5 * sum(max(0.0, ng0 + ng1 * s) ** 2 for s in ts)
            if math.isfinite(nval) and nval <= val + 1e-4 * alpha * slope:
                g0, g1 = ng0, ng1
                moved = True
                break
            alpha *= 0.5
        if not moved:
            break
    f_vals = [max(0.0, g0 + g1 * s) * weight_n for s in ts]
    if abs(sum(f_vals) - weight_n) <= 1e-6 * weight_n and abs(sum(s * f for s, f in zip(ts, f_vals))) <= 1e-6 * weight_n:
        loads = [0.0] * count
        for i, f in zip(indices, f_vals):
            loads[i] = f
        return loads
    return None


def _boundary_load_share(
    ux: Sequence[float],
    uy: Sequence[float],
    weight_n: float,
    boundary_tol_u: float,
) -> list[float] | None:
    """Exact minimum-norm boundary-face fallback in unit-scaled coordinates (CoM on vertex or edge)."""
    count = len(ux)
    best_norm_sq = math.inf
    best_loads: list[float] | None = None
    moment_tol_u = boundary_tol_u * weight_n
    # Vertex fallback (handles single or coincident feet directly at the CoM).
    at_com = [i for i in range(count) if math.hypot(ux[i], uy[i]) <= boundary_tol_u]
    if at_com:
        loads = [0.0] * count
        each = weight_n / len(at_com)
        for i in at_com:
            loads[i] = each
        best_norm_sq = len(at_com) * each * each
        best_loads = loads
    # Edge fallback: check 2-foot segments AND any collinear multi-foot boundary edge passing through CoM.
    seen_lines: set[tuple[int, ...]] = set()
    for i, j in itertools.combinations(range(count), 2):
        dx, dy = ux[j] - ux[i], uy[j] - uy[i]
        d = math.hypot(dx, dy)
        if d <= 1e-9:
            continue
        ux_dir, uy_dir = dx / d, dy / d
        # Perpendicular signed distance from CoM (0, 0) to line(i, j) in unit-scaled coords.
        perp = abs(ux[i] * uy_dir - uy[i] * ux_dir)
        if perp > boundary_tol_u:
            continue
        # Parameter t along segment from i to j where CoM projects.
        t = -(ux[i] * dx + uy[i] * dy) / (d * d)
        if not (-1e-9 <= t <= 1.0 + 1e-9):
            continue
        # Collect all feet lying on this same line through CoM.
        on_line = tuple(
            k for k in range(count) if abs(ux[k] * uy_dir - uy[k] * ux_dir) <= boundary_tol_u
        )
        if on_line in seen_lines:
            continue
        seen_lines.add(on_line)
        if len(on_line) > 2:
            coords = [ux[k] * ux_dir + uy[k] * uy_dir for k in on_line]
            cand = _solve_1d_edge_min_norm(on_line, coords, weight_n, count)
            if cand is not None:
                mx = sum(x * f for x, f in zip(ux, cand))
                my = sum(y * f for y, f in zip(uy, cand))
                if abs(mx) <= moment_tol_u and abs(my) <= moment_tol_u:
                    norm_sq = sum(f * f for f in cand)
                    if norm_sq < best_norm_sq:
                        best_norm_sq = norm_sq
                        best_loads = cand
            continue
        t_c = max(0.0, min(1.0, t))
        fi, fj = (1.0 - t_c) * weight_n, t_c * weight_n
        mx = fi * ux[i] + fj * ux[j]
        my = fi * uy[i] + fj * uy[j]
        if abs(mx) <= moment_tol_u and abs(my) <= moment_tol_u:
            norm_sq = fi * fi + fj * fj
            if norm_sq < best_norm_sq:
                best_norm_sq = norm_sq
                loads = [0.0] * count
                loads[i] = fi
                loads[j] = fj
                best_loads = loads
    return best_loads


def vertical_load_share(
    feet_xy: Sequence[Sequence[float]], com_xy: Sequence[float], weight_n: float
) -> list[float]:
    """Vertical ground reaction per grounded foot (N) for a statically held body.

    Solves sum(F) = W, zero moment about the CoM, and unilateral contact F_i >= 0
    (feet can push down on the ground but cannot pull with suction). Exact for three
    feet; for four or more feet (statically indeterminate) it returns the unique
    minimum-norm non-negative solution, an estimate since the true split depends on
    leg compliance. Raises ValueError if feet are collinear or if no non-negative
    static equilibrium exists (CoM outside the convex support polygon).
    """
    if isinstance(
        feet_xy, (str, bytes, bytearray, memoryview, range, Mapping, set, frozenset)
    ) or not isinstance(feet_xy, Sequence):
        raise TypeError(f"feet_xy must be a sequence of 2-D foot coordinates, got {_safe_repr(feet_xy)}")
    if len(feet_xy) < 3:
        raise ValueError("need at least three grounded feet")
    w = _require_positive("weight_n", weight_n)
    if not _is_coord_pair(com_xy, exact_len=True):
        raise TypeError(
            f"com_xy must be a 2-element sequence of finite coordinates, got {_safe_repr(com_xy)}"
        )
    cx = _require_finite("com_xy[0]", com_xy[0])
    cy = _require_finite("com_xy[1]", com_xy[1])
    xs: list[float] = []
    ys: list[float] = []
    for idx, p in enumerate(feet_xy):
        if not _is_coord_pair(p, exact_len=True):
            raise TypeError(
                f"feet_xy[{idx}] must be a 2-element sequence of finite coordinates, got {_safe_repr(p)}"
            )
        px = _require_finite(f"feet_xy[{idx}][0]", p[0])
        py = _require_finite(f"feet_xy[{idx}][1]", p[1])
        xs.append(px - cx)
        ys.append(py - cy)

    tol = 1e-9 * w
    f_all = _unconstrained_load_share(xs, ys, w)
    if min(f_all) >= -tol:
        return [max(f, 0.0) for f in f_all]

    # Unconstrained min-norm asked at least one foot to pull downward (F_i < 0).
    # For unilateral contact (F_i >= 0), solve the strictly convex minimum-norm QP in normalized coords.
    scale = max(max(abs(x), abs(y)) for x, y in zip(xs, ys))
    ux = [x / scale for x in xs]
    uy = [y / scale for y in ys]
    qp_moment_tol_u = 1e-8 * w
    boundary_tol_u = 1e-9

    best_loads: list[float] | None = None
    certified_infeasible = False
    if len(xs) > 3:
        best_loads, certified_infeasible = _solve_load_share_qp_dual_newton(
            ux, uy, w, qp_moment_tol_u
        )
    if (
        best_loads is None
        and not certified_infeasible
        and stability_margin(list(zip(ux, uy)), (0.0, 0.0)) >= -boundary_tol_u
    ):
        best_loads = _boundary_load_share(ux, uy, w, boundary_tol_u)

    if best_loads is None:
        raise ValueError("no non-negative static equilibrium (CoM outside support polygon)")
    return best_loads


def static_joint_torques(leg: Leg, angles: JointAngles, vertical_force_n: float) -> tuple[float, float]:
    """(femur, tibia) holding torque in N*m from a non-negative vertical ground reaction.

    The femur and knee axes are horizontal, so the lever arm is the horizontal distance
    from each axis to the foot. A vertical force exerts no torque about the coxa axis.
    Negative normal forces (unphysical ground suction) raise ValueError.
    """
    force_val = _require_finite("vertical_force_n", vertical_force_n)
    if force_val < -1e-9:
        raise ValueError(
            f"vertical_force_n must be >= 0 (unilateral ground contact); got {_safe_repr(vertical_force_n)}"
        )
    clean = _clean_joint_angles(angles)
    force = max(0.0, force_val)
    rho, _ = _planar(leg, clean)
    femur_arm_mm = abs(rho - leg.coxa)
    tibia_arm_mm = abs(leg.tibia * math.cos(clean.femur + clean.tibia))
    tau_femur = force * femur_arm_mm / 1000.0
    tau_tibia = force * tibia_arm_mm / 1000.0
    if not (math.isfinite(tau_femur) and math.isfinite(tau_tibia)):
        raise ValueError(
            f"static_joint_torques overflowed to non-finite torque for "
            f"vertical_force_n={_safe_repr(vertical_force_n)}"
        )
    return tau_femur, tau_tibia


# --------------------------------------------------------------------------------------
# Servo model (MG996R)
# --------------------------------------------------------------------------------------


@dataclass(frozen=True)
class ServoModel:
    """Per-servo figures at ``nominal_v``. Spec-sheet values unless marked ASSUMPTION.

    Published MG996R sheets list 4.8-7.2 V operation, ~10 mA idle, 500-900 mA running
    current and 2.5 A stall at 6 V, and 11 kgf*cm stall torque at 6 V. Clones vary.
    """

    name: str = "MG996R"
    nominal_v: float = 6.0
    min_v: float = 4.8
    max_v: float = 7.2
    idle_a: float = 0.010
    hold_a: float = 0.25  # ASSUMPTION: loaded hold while standing; measure it
    run_avg_a: float = 0.70  # midpoint of the 0.5-0.9 A running range at 6 V
    run_peak_a: float = 0.90  # top of the running range at 6 V
    stall_a: float = 2.50
    stall_torque_kgf_cm: float = 11.0

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not _plain_str(self.name).strip():
            raise ValueError("servo.name must be a non-empty string")
        object.__setattr__(self, "name", _plain_str(self.name))
        nominal_v = _require_positive("servo.nominal_v", self.nominal_v)
        min_v = _require_positive("servo.min_v", self.min_v)
        max_v = _require_positive("servo.max_v", self.max_v)
        if not (min_v <= nominal_v <= max_v) or min_v >= max_v:
            raise ValueError(
                f"servo voltage bounds must satisfy min_v ({_safe_repr(self.min_v)}) <= nominal_v "
                f"({_safe_repr(self.nominal_v)}) <= max_v ({_safe_repr(self.max_v)}) with min_v < max_v"
            )
        idle_a = _require_non_negative("servo.idle_a", self.idle_a)
        hold_a = _require_non_negative("servo.hold_a", self.hold_a)
        run_avg_a = _require_non_negative("servo.run_avg_a", self.run_avg_a)
        run_peak_a = _require_non_negative("servo.run_peak_a", self.run_peak_a)
        stall_a = _require_positive("servo.stall_a", self.stall_a)
        if not (idle_a <= hold_a <= run_avg_a <= run_peak_a <= stall_a):
            raise ValueError(
                "servo currents must be non-decreasing: idle_a <= hold_a <= run_avg_a <= "
                f"run_peak_a <= stall_a (got {_safe_repr(self.idle_a)}, {_safe_repr(self.hold_a)}, "
                f"{_safe_repr(self.run_avg_a)}, {_safe_repr(self.run_peak_a)}, {_safe_repr(self.stall_a)})"
            )
        stall_torque = _require_positive("servo.stall_torque_kgf_cm", self.stall_torque_kgf_cm)
        object.__setattr__(self, "nominal_v", nominal_v)
        object.__setattr__(self, "min_v", min_v)
        object.__setattr__(self, "max_v", max_v)
        object.__setattr__(self, "idle_a", idle_a)
        object.__setattr__(self, "hold_a", hold_a)
        object.__setattr__(self, "run_avg_a", run_avg_a)
        object.__setattr__(self, "run_peak_a", run_peak_a)
        object.__setattr__(self, "stall_a", stall_a)
        object.__setattr__(self, "stall_torque_kgf_cm", stall_torque)

    @property
    def stall_torque_nm(self) -> float:
        return self.stall_torque_kgf_cm * KGF_CM_TO_NM


MG996R = ServoModel()


# --------------------------------------------------------------------------------------
# Gait simulation
# --------------------------------------------------------------------------------------


@dataclass(frozen=True)
class PhaseSample:
    phase: float
    contacts: tuple[str, ...]
    feet: Mapping[str, Vec3]
    angles: Mapping[str, JointAngles]
    hull: tuple[tuple[float, float], ...]
    margin_mm: float
    loads_n: Mapping[str, float]
    femur_torque_nm: Mapping[str, float]
    tibia_torque_nm: Mapping[str, float]
    left_limit: bool = False

    def __post_init__(self) -> None:
        object.__setattr__(self, "phase", _require_finite("phase", self.phase))
        if isinstance(
            self.contacts, (str, bytes, bytearray, memoryview, range, Mapping, set, frozenset)
        ) or not isinstance(self.contacts, Sequence):
            raise TypeError(f"contacts must be a sequence of leg names, got {_safe_repr(self.contacts)}")
        clean_contacts: list[str] = []
        for idx, c in enumerate(self.contacts):
            if not isinstance(c, str):
                raise TypeError(f"contacts[{idx}] must be a str, got {_safe_repr(c)}")
            clean_contacts.append(_plain_str(c))
        object.__setattr__(self, "contacts", tuple(clean_contacts))
        if not isinstance(self.feet, Mapping):
            raise TypeError(f"feet must be a Mapping, got {_safe_repr(self.feet)}")
        clean_feet: dict[str, Vec3] = {}
        for k, v in self.feet.items():
            if not isinstance(k, str):
                raise TypeError(f"feet key must be a str, got {_safe_repr(k)}")
            if not isinstance(v, Vec3):
                raise TypeError(f"feet[{_safe_repr(k)}] must be a Vec3, got {_safe_repr(v)}")
            clean_feet[_plain_str(k)] = Vec3(
                _require_finite(f"feet[{k!r}].x", v.x),
                _require_finite(f"feet[{k!r}].y", v.y),
                _require_finite(f"feet[{k!r}].z", v.z),
            )
        object.__setattr__(self, "feet", _FrozenMapping(clean_feet))
        if not isinstance(self.angles, Mapping):
            raise TypeError(f"angles must be a Mapping, got {_safe_repr(self.angles)}")
        clean_angles: dict[str, JointAngles] = {}
        for k, v in self.angles.items():
            if not isinstance(k, str):
                raise TypeError(f"angles key must be a str, got {_safe_repr(k)}")
            if not isinstance(v, JointAngles):
                raise TypeError(f"angles[{_safe_repr(k)}] must be a JointAngles, got {_safe_repr(v)}")
            clean_angles[_plain_str(k)] = _clean_joint_angles(v)
        object.__setattr__(self, "angles", _FrozenMapping(clean_angles))
        if isinstance(
            self.hull, (str, bytes, bytearray, memoryview, range, Mapping, set, frozenset)
        ) or not isinstance(self.hull, Sequence):
            raise TypeError(f"hull must be a sequence of 2-D points, got {_safe_repr(self.hull)}")
        clean_hull: list[tuple[float, float]] = []
        for idx, pt in enumerate(self.hull):
            if not _is_coord_pair(pt, exact_len=True):
                raise TypeError(f"hull[{idx}] must be a 2-element finite point, got {_safe_repr(pt)}")
            clean_hull.append(
                (_require_finite(f"hull[{idx}][0]", pt[0]), _require_finite(f"hull[{idx}][1]", pt[1]))
            )
        object.__setattr__(self, "hull", tuple(clean_hull))
        if isinstance(self.margin_mm, bool):
            raise TypeError(f"margin_mm must be a float (finite or -inf), got {_safe_repr(self.margin_mm)}")
        if isinstance(self.margin_mm, float) and math.isinf(self.margin_mm) and self.margin_mm < 0.0:
            object.__setattr__(self, "margin_mm", float.__float__(self.margin_mm))
        else:
            object.__setattr__(self, "margin_mm", _require_finite("margin_mm", self.margin_mm))
        for attr in ("loads_n", "femur_torque_nm", "tibia_torque_nm"):
            val = getattr(self, attr)
            if not isinstance(val, Mapping):
                raise TypeError(f"{attr} must be a Mapping, got {_safe_repr(val)}")
            clean_map: dict[str, float] = {}
            for k, fv in val.items():
                if not isinstance(k, str):
                    raise TypeError(f"{attr} key must be a str, got {_safe_repr(k)}")
                clean_map[_plain_str(k)] = _require_finite(f"{attr}[{k!r}]", fv)
            object.__setattr__(self, attr, _FrozenMapping(clean_map))
        if not isinstance(self.left_limit, bool):
            raise TypeError(f"left_limit must be a bool, got {_safe_repr(self.left_limit)}")

    def to_dict(self) -> dict[str, Any]:
        """Return a plain, JSON-serializable dictionary representation of this phase sample."""
        return {
            "phase": self.phase,
            "contacts": list(self.contacts),
            "feet": {k: v._asdict() for k, v in self.feet.items()},
            "angles": {k: v._asdict() for k, v in self.angles.items()},
            "hull": [list(pt) for pt in self.hull],
            "margin_mm": _finite_or_none(self.margin_mm),
            "loads_n": dict(self.loads_n),
            "femur_torque_nm": dict(self.femur_torque_nm),
            "tibia_torque_nm": dict(self.tibia_torque_nm),
            "left_limit": self.left_limit,
        }


def _finite_or_none(value: float) -> float | None:
    try:
        fv = float(value)
    except OverflowError:
        return None
    return fv if math.isfinite(fv) else None


@dataclass(frozen=True)
class GaitReport:
    gait: str
    duty_factor: float
    steps: int
    stride_mm: float
    lift_mm: float
    heading_deg: float
    com_xy: tuple[float, float]
    stall_torque_nm: float
    samples: tuple[PhaseSample, ...]
    failures: tuple[str, ...]
    targets_solved: int
    max_roundtrip_error_mm: float
    min_joint_margin_deg: float
    min_joint_margin_where: str
    boundary_samples: tuple[PhaseSample, ...] = ()
    targets_total: int | None = None
    extremum_angles: tuple[JointAngles, ...] = ()
    torque_peaks: tuple[tuple[str, float, str, float], ...] = ()

    @property
    def total_targets(self) -> int:
        if self.targets_total is not None:
            return self.targets_total
        return self.steps * len(LEG_ORDER)

    @property
    def all_samples(self) -> tuple[PhaseSample, ...]:
        return self.samples + self.boundary_samples

    @property
    def margins(self) -> list[float]:
        return [s.margin_mm for s in self.samples]

    @property
    def min_sample(self) -> PhaseSample:
        """Lowest-margin sample across sampled phases and exact contact-event limits.

        Near-ties within 1e-9 mm resolve to the earliest phase, so reports do not
        depend on last-bit floating-point differences between platforms.
        """
        pool = self.all_samples
        lowest = self.min_margin_mm
        if math.isnan(lowest):
            return next(s for s in pool if math.isnan(s.margin_mm))
        candidates = [s for s in pool if s.margin_mm <= lowest + 1e-9]
        return min(candidates, key=lambda s: s.phase)

    @property
    def min_margin_mm(self) -> float:
        margins = [s.margin_mm for s in self.all_samples]
        if any(math.isnan(m) for m in margins):
            return math.nan
        return min(margins)

    @property
    def mean_margin_mm(self) -> float:
        return sum(self.margins) / len(self.samples)

    @property
    def has_torque_samples(self) -> bool:
        return bool(self.torque_peaks) or any(
            s.femur_torque_nm or s.tibia_torque_nm for s in self.all_samples
        )

    def peak_torque(self, joint: str) -> tuple[float, str, float]:
        """(peak N*m, where, fraction of stall torque) for ``femur`` or ``tibia``."""
        if joint not in ("femur", "tibia"):
            raise ValueError("joint must be 'femur' or 'tibia'")
        candidates: list[tuple[float, str, float]] = []
        for s in self.all_samples:
            table = s.femur_torque_nm if joint == "femur" else s.tibia_torque_nm
            for leg, tau in table.items():
                if not math.isfinite(tau) or not math.isfinite(self.stall_torque_nm):
                    return (math.nan, f"{leg} at phi={s.phase:.3f}", math.nan)
                candidates.append((s.phase, leg, tau))
        for pk_joint, pk_phase, pk_leg, pk_tau in self.torque_peaks:
            if pk_joint != joint:
                continue
            if not math.isfinite(pk_tau) or not math.isfinite(self.stall_torque_nm):
                return (math.nan, f"{pk_leg} at phi={pk_phase:.3f}", math.nan)
            candidates.append((pk_phase, pk_leg, pk_tau))
        if not candidates:
            return (0.0, "-", 0.0)
        max_tau = max(tau for _, _, tau in candidates)
        if max_tau <= 1e-12:
            return (0.0, "-", 0.0)
        near_max = [(ph, lg) for ph, lg, tau in candidates if tau >= max_tau - 1e-12]
        best_phase, best_leg = min(near_max)
        return (max_tau, f"{best_leg} at phi={best_phase:.3f}", max_tau / self.stall_torque_nm)

    def torque_status(self) -> str:
        if not self.has_torque_samples:
            return "n/a"
        f_frac = self.peak_torque("femur")[2]
        t_frac = self.peak_torque("tibia")[2]
        if not (math.isfinite(f_frac) and math.isfinite(t_frac)):
            return "FAIL"
        worst = max(f_frac, t_frac)
        if worst >= TORQUE_FAIL_FRACTION:
            return "FAIL"
        if worst >= TORQUE_WARN_FRACTION:
            return "WARN"
        return "PASS"

    def joint_ranges_deg(self) -> dict[str, tuple[float, float]]:
        lo = dict.fromkeys(JOINTS, math.inf)
        hi = dict.fromkeys(JOINTS, -math.inf)
        for s in self.all_samples:
            for a in s.angles.values():
                for joint, value in zip(JOINTS, a.degrees()):
                    lo[joint] = min(lo[joint], value)
                    hi[joint] = max(hi[joint], value)
        for a in self.extremum_angles:
            for joint, value in zip(JOINTS, a.degrees()):
                lo[joint] = min(lo[joint], value)
                hi[joint] = max(hi[joint], value)
        return {joint: (lo[joint], hi[joint]) for joint in JOINTS}

    def stability_ok(self, required_margin_mm: float = 0.0) -> bool:
        req = _to_float_or_inf(required_margin_mm, name="required_margin_mm")
        return (
            math.isfinite(self.min_margin_mm)
            and math.isfinite(req)
            and not self.failures
            and self.min_margin_mm > max(0.0, req)
        )

    def passed(self, required_margin_mm: float = 0.0) -> bool:
        return self.stability_ok(required_margin_mm) and self.torque_status() not in ("FAIL", "n/a")

    def to_dict(self, required_margin_mm: float = 0.0) -> dict[str, Any]:
        req = _to_float_or_inf(required_margin_mm, name="required_margin_mm")
        eff_req = max(0.0, req) if math.isfinite(req) else req
        best = self.min_sample
        femur = self.peak_torque("femur")
        tibia = self.peak_torque("tibia")
        ranges_dict: dict[str, list[float] | None] = {}
        for k, (lo_v, hi_v) in self.joint_ranges_deg().items():
            ranges_dict[k] = [lo_v, hi_v] if (math.isfinite(lo_v) and math.isfinite(hi_v)) else None
        return {
            "gait": self.gait,
            "duty_factor": self.duty_factor,
            "steps": self.steps,
            "stride_mm": _finite_or_none(self.stride_mm),
            "lift_mm": _finite_or_none(self.lift_mm),
            "heading_deg": _finite_or_none(self.heading_deg),
            "com_xy_mm": [_finite_or_none(self.com_xy[0]), _finite_or_none(self.com_xy[1])],
            "targets_solved": self.targets_solved,
            "targets_total": self.total_targets,
            "failures": list(self.failures),
            "max_roundtrip_error_mm": _finite_or_none(self.max_roundtrip_error_mm),
            "min_joint_margin_deg": _finite_or_none(self.min_joint_margin_deg),
            "min_joint_margin_where": self.min_joint_margin_where,
            "joint_ranges_deg": ranges_dict,
            "min_margin_mm": _finite_or_none(self.min_margin_mm),
            "min_margin_phase": best.phase,
            "min_margin_contacts": list(best.contacts),
            "mean_margin_mm": _finite_or_none(self.mean_margin_mm),
            "required_margin_mm": _finite_or_none(eff_req),
            "stability_ok": self.stability_ok(req),
            "peak_femur_torque_nm": _finite_or_none(femur[0]),
            "peak_femur_torque_where": femur[1],
            "peak_femur_stall_fraction": _finite_or_none(femur[2]),
            "peak_tibia_torque_nm": _finite_or_none(tibia[0]),
            "peak_tibia_torque_where": tibia[1],
            "peak_tibia_stall_fraction": _finite_or_none(tibia[2]),
            "torque_status": self.torque_status(),
            "passed": self.passed(req),
            "samples": [
                {
                    "phase": s.phase,
                    "contacts": list(s.contacts),
                    "margin_mm": _finite_or_none(s.margin_mm),
                }
                for s in self.samples
            ],
        }


def _foot_targets_left_limit(
    hexapod: Hexapod,
    gait: Gait,
    event_phi: Fraction,
    *,
    stride_mm: float,
    lift_mm: float,
    heading_deg: float,
) -> dict[str, FootTarget]:
    """Exact analytical zero-epsilon left-limit foot targets and contacts as phi -> event_phi^-."""
    heading_rad = _deg_to_rad(heading_deg)
    ux, uy = math.cos(heading_rad), math.sin(heading_rad)
    swing = gait.swing_fraction
    out: dict[str, FootTarget] = {}
    for leg in hexapod.legs:
        since_lift = (event_phi - gait.swing_start[leg.name]) % 1
        if since_lift == 0:
            contact_before = True
            p_lim = 1.0
        elif since_lift <= swing:
            contact_before = False
            p_lim = float(since_lift / swing)
        else:
            contact_before = True
            p_lim = float((since_lift - swing) / gait.duty_factor)
        pos = _leg_target_for_progress(
            hexapod,
            leg,
            in_contact=contact_before,
            p=p_lim,
            stride_mm=stride_mm,
            lift_mm=lift_mm,
            ux=ux,
            uy=uy,
        )
        out[leg.name] = FootTarget(pos, contact_before, p_lim)
    return out


def _evaluate_phase_sample(
    hexapod: Hexapod,
    phase_val: float,
    targets: dict[str, FootTarget],
    com: tuple[float, float],
    *,
    left_limit: bool = False,
) -> tuple[PhaseSample, list[str], int, float, tuple[float, str]]:
    angles: dict[str, JointAngles] = {}
    failures: list[str] = []
    solved = 0
    max_err = 0.0
    joint_margin = (math.inf, "")
    for leg in hexapod.legs:
        target = targets[leg.name].position
        try:
            sol = inverse_kinematics(leg, target)
        except KinematicsError as exc:
            failures.append(f"phi={phase_val:.4f}: {exc}")
            continue
        solved += 1
        angles[leg.name] = sol
        max_err = max(max_err, math.dist(forward_kinematics(leg, sol), target))
        margin, joint = joint_limit_margin_deg(leg, sol)
        if margin < joint_margin[0]:
            joint_margin = (margin, f"{leg.name} {joint}")
    contacts = tuple(leg.name for leg in hexapod.legs if targets[leg.name].in_contact)
    feet_xy = [(targets[n].position.x, targets[n].position.y) for n in contacts]
    hull = tuple(convex_hull(feet_xy))
    margin = stability_margin(feet_xy, com)
    loads: dict[str, float] = {}
    femur_tau: dict[str, float] = {}
    tibia_tau: dict[str, float] = {}
    if len(hull) >= 3 and margin > 0.0:
        for name, force in zip(contacts, vertical_load_share(feet_xy, com, hexapod.weight_n)):
            loads[name] = force
            if name in angles:
                femur_tau[name], tibia_tau[name] = static_joint_torques(
                    hexapod.leg(name), angles[name], force
                )
    sample = PhaseSample(
        phase=phase_val,
        contacts=contacts,
        feet={name: t.position for name, t in targets.items()},
        angles=angles,
        hull=hull,
        margin_mm=margin,
        loads_n=loads,
        femur_torque_nm=femur_tau,
        tibia_torque_nm=tibia_tau,
        left_limit=left_limit,
    )
    return sample, failures, solved, max_err, joint_margin


_GOLDEN_INVPHI = (math.sqrt(5.0) - 1.0) / 2.0
_GOLDEN_INVPHI2 = (3.0 - math.sqrt(5.0)) / 2.0


def _golden_min_with_value(
    fn: Any, lo: float, hi: float, iters: int = 45
) -> tuple[float, float]:
    """Bracketed golden-section minimization returning the best (x, fn(x)) observed."""
    a, b = lo, hi
    h = b - a
    mid0 = 0.5 * (a + b)
    if h <= 1e-12:
        return mid0, fn(mid0)
    c = a + _GOLDEN_INVPHI2 * h
    d = a + _GOLDEN_INVPHI * h
    fc = fn(c)
    fd = fn(d)
    best_x, best_f = (c, fc) if fc <= fd else (d, fd)
    for _ in range(iters):
        if fc < fd:
            b, d, fd = d, c, fc
            h = _GOLDEN_INVPHI * h
            c = a + _GOLDEN_INVPHI2 * h
            fc = fn(c)
            if fc < best_f:
                best_x, best_f = c, fc
        else:
            a, c, fc = c, d, fd
            h = _GOLDEN_INVPHI * h
            d = a + _GOLDEN_INVPHI * h
            fd = fn(d)
            if fd < best_f:
                best_x, best_f = d, fd
    mid = 0.5 * (a + b)
    fmid = fn(mid)
    if fmid < best_f:
        best_x, best_f = mid, fmid
    return best_x, best_f


def _golden_min(fn: Any, lo: float, hi: float, iters: int = 45) -> float:
    """Bracketed golden-section minimization on a smooth 1D interval [lo, hi]."""
    return _golden_min_with_value(fn, lo, hi, iters=iters)[0]


def _clip_u_to_convex_hull(
    hull: Sequence[tuple[float, float]],
    p0: tuple[float, float],
    d: tuple[float, float],
) -> tuple[float, float] | None:
    """Analytically clip u in [0, 1] to the strict interior of CCW convex polygon `hull`.

    Returns a closed interior subinterval `[dom_lo, dom_hi]` where
    `stability_margin(hull, p0 + u * d) > 0.0` at both endpoints (and therefore everywhere
    in between by convexity), or `None` if no strictly stable `u` exists in `[0, 1]`.
    """
    n_edges = len(hull)
    if n_edges < 3:
        return None
    u_lo = 0.0
    u_hi = 1.0
    lo_strict = False
    hi_strict = False
    px, py = p0
    dx, dy = d
    max_coord = max(
        abs(px),
        abs(py),
        abs(dx),
        abs(dy),
        *(max(abs(x), abs(y)) for x, y in hull),
    )
    if not math.isfinite(max_coord) or max_coord <= 0.0:
        return None
    _, exp = math.frexp(max_coord)
    px_s, py_s = math.ldexp(px, -exp), math.ldexp(py, -exp)
    dx_s, dy_s = math.ldexp(dx, -exp), math.ldexp(dy, -exp)
    for i in range(n_edges):
        ax, ay = hull[i]
        bx, by = hull[(i + 1) % n_edges]
        ax_s, ay_s = math.ldexp(ax, -exp), math.ldexp(ay, -exp)
        bx_s, by_s = math.ldexp(bx, -exp), math.ldexp(by, -exp)
        ex, ey = bx_s - ax_s, by_s - ay_s
        length = math.hypot(ex, ey)
        if not math.isfinite(length) or length <= 0.0:
            return None
        ux, uy = ex / length, ey / length
        alpha = ux * (py_s - ay_s) - uy * (px_s - ax_s)
        beta = ux * dy_s - uy * dx_s
        if not (math.isfinite(alpha) and math.isfinite(beta)):
            return None
        if abs(beta) <= 1e-15:
            if alpha <= 0.0:
                return None
        else:
            u_root = -alpha / beta
            if not math.isfinite(u_root):
                return None
            if beta > 0.0:
                if u_root > u_lo:
                    u_lo = u_root
                    lo_strict = True
                elif u_root == u_lo:
                    lo_strict = True
            else:
                if u_root < u_hi:
                    u_hi = u_root
                    hi_strict = True
                elif u_root == u_hi:
                    hi_strict = True
    if u_lo > u_hi or (u_lo == u_hi and (lo_strict or hi_strict)):
        return None
    span = u_hi - u_lo
    if span <= 0.0:
        pt = (px + u_lo * dx, py + u_lo * dy)
        return (u_lo, u_hi) if stability_margin(hull, pt) > 0.0 else None

    def _nudge_inward(u_edge: float, direction: float) -> float | None:
        eps = max(1e-13, 1e-12 * span)
        while eps < 0.5 * span:
            cand = u_edge + direction * eps
            if stability_margin(hull, (px + cand * dx, py + cand * dy)) > 0.0:
                return cand
            eps *= 4.0
        mid = 0.5 * (u_lo + u_hi)
        if stability_margin(hull, (px + mid * dx, py + mid * dy)) > 0.0:
            return mid
        return None

    dom_lo = _nudge_inward(u_lo, 1.0) if lo_strict else u_lo
    dom_hi = _nudge_inward(u_hi, -1.0) if hi_strict else u_hi
    if dom_lo is None or dom_hi is None or dom_lo > dom_hi:
        return None
    if not lo_strict and not (stability_margin(hull, (px + dom_lo * dx, py + dom_lo * dy)) > 0.0):
        dom_lo = _nudge_inward(u_lo, 1.0)
        if dom_lo is None or dom_lo > dom_hi:
            return None
    if not hi_strict and not (stability_margin(hull, (px + dom_hi * dx, py + dom_hi * dy)) > 0.0):
        dom_hi = _nudge_inward(u_hi, -1.0)
        if dom_hi is None or dom_lo > dom_hi:
            return None
    return dom_lo, dom_hi


def _leg_smooth_metrics(leg: Leg, target: Vec3) -> tuple[float, float, float, float, float]:
    """Return smooth (rho, reach, coxa, femur, tibia) metrics even slightly past joint/reach bounds."""
    lx, ly, lz = body_to_leg(leg, target)
    rho = math.hypot(lx, ly)
    coxa = math.atan2(ly, lx)
    r = rho - leg.coxa
    reach = math.hypot(r, lz)
    cos_knee = (reach * reach - leg.femur**2 - leg.tibia**2) / (2.0 * leg.femur * leg.tibia)
    tibia = -math.acos(max(-1.0, min(1.0, cos_knee)))
    femur = wrap_angle(
        math.atan2(lz, r)
        - math.atan2(leg.tibia * math.sin(tibia), leg.femur + leg.tibia * math.cos(tibia))
    )
    return rho, reach, coxa, femur, tibia


def _refine_leg_cycle_extrema(
    hexapod: Hexapod,
    gait: Gait,
    leg: Leg,
    *,
    stride_mm: float,
    lift_mm: float,
    heading_deg: float,
) -> list[tuple[float, Vec3]]:
    """Find exact continuous swing/stance extrema (rho, reach/tibia, coxa, femur) for one leg."""
    heading_rad = _deg_to_rad(heading_deg)
    ux, uy = math.cos(heading_rad), math.sin(heading_rad)
    extrema: list[tuple[float, Vec3]] = []
    lift_phi = float(gait.swing_start[leg.name])
    swing_frac = float(gait.swing_fraction)
    duty_frac = float(gait.duty_factor)

    for in_contact, n_sub in ((False, SWING_CHECK_SUBDIVISIONS), (True, 8)):
        ps = [q / n_sub for q in range(n_sub + 1)]
        grid_m = [
            _leg_smooth_metrics(
                leg,
                _leg_target_for_progress(
                    hexapod,
                    leg,
                    in_contact=in_contact,
                    p=p,
                    stride_mm=stride_mm,
                    lift_mm=lift_mm,
                    ux=ux,
                    uy=uy,
                ),
            )
            for p in ps
        ]
        cand_ps: list[float] = []
        # Metric index and sign (+1 to minimize, -1 to maximize).
        # Because tibia is strictly monotonic in reach, min/max reach also captures
        # exact tibia joint-limit and knee-singularity extrema.
        objectives = (
            (0, 1.0),   # min rho (coxa singularity)
            (1, 1.0),   # min reach / min tibia
            (1, -1.0),  # max reach / max tibia
            (2, 1.0),   # min coxa
            (2, -1.0),  # max coxa
            (3, 1.0),   # min femur
            (3, -1.0),  # max femur
        )
        for m_idx, sign in objectives:
            vals = [sign * row[m_idx] for row in grid_m]
            intervals: list[tuple[float, float]] = []
            for q in range(1, n_sub):
                if vals[q] <= vals[q - 1] and vals[q] <= vals[q + 1]:
                    intervals.append((ps[q - 1], ps[q + 1]))
            if vals[0] <= vals[1]:
                intervals.append((ps[0], ps[1]))
            if vals[n_sub] <= vals[n_sub - 1]:
                intervals.append((ps[n_sub - 1], ps[n_sub]))
            if not intervals:
                q_best = min(range(n_sub + 1), key=vals.__getitem__)
                intervals.append((ps[max(0, q_best - 1)], ps[min(n_sub, q_best + 1)]))
            for lo_p, hi_p in intervals:
                def _obj(p_val: float, idx: int = m_idx, sgn: float = sign, ic: bool = in_contact) -> float:
                    t = _leg_target_for_progress(
                        hexapod,
                        leg,
                        in_contact=ic,
                        p=p_val,
                        stride_mm=stride_mm,
                        lift_mm=lift_mm,
                        ux=ux,
                        uy=uy,
                    )
                    return sgn * _leg_smooth_metrics(leg, t)[idx]

                p_star = _golden_min(_obj, lo_p, hi_p)
                if not any(abs(p_star - prev) < 1e-9 for prev in cand_ps):
                    cand_ps.append(p_star)

        for p_star in cand_ps:
            if in_contact:
                phi_star = (lift_phi + swing_frac + p_star * duty_frac) % 1.0
            else:
                phi_star = (lift_phi + p_star * swing_frac) % 1.0
            target_star = _leg_target_for_progress(
                hexapod,
                leg,
                in_contact=in_contact,
                p=p_star,
                stride_mm=stride_mm,
                lift_mm=lift_mm,
                ux=ux,
                uy=uy,
            )
            extrema.append((phi_star, target_star))
    return extrema


def _fast_load_share_shifted(
    bx: Sequence[float],
    by: Sequence[float],
    base_feet_xy: Sequence[tuple[float, float]],
    shifted_com: tuple[float, float],
    weight_n: float,
) -> list[float] | None:
    """Fast path for vertical_load_share on already-validated rigidly translated feet."""
    scx, scy = shifted_com
    xs = [x - scx for x in bx]
    ys = [y - scy for y in by]
    try:
        f_all = _unconstrained_load_share(xs, ys, weight_n)
    except ValueError:
        f_all = None
    if f_all is not None and min(f_all) >= -1e-9 * weight_n:
        return [max(f, 0.0) for f in f_all]
    try:
        return vertical_load_share(base_feet_xy, shifted_com, weight_n)
    except ValueError:
        return None


def _fast_leg_torques_at_pt(leg: Leg, pt: Vec3, force_n: float) -> tuple[float, float] | None:
    """Fast IK + static_joint_torques for a single finite body-frame point (None if unreachable/singular)."""
    dx, dy = pt.x - leg.mount_x, pt.y - leg.mount_y
    c_yaw, s_yaw = math.cos(leg.yaw), math.sin(leg.yaw)
    lx = c_yaw * dx + s_yaw * dy
    ly = -s_yaw * dx + c_yaw * dy
    lz = pt.z
    rho = math.hypot(lx, ly)
    if rho < MIN_COXA_RADIUS_MM:
        return None
    coxa = math.atan2(ly, lx)
    r = rho - leg.coxa
    reach = math.hypot(r, lz)
    if reach > leg.max_reach + REACH_TOL_MM or reach < leg.min_reach - REACH_TOL_MM:
        return None
    cos_knee = (reach * reach - leg.femur**2 - leg.tibia**2) / (2.0 * leg.femur * leg.tibia)
    tibia = -math.acos(max(-1.0, min(1.0, cos_knee)))
    if abs(math.sin(tibia)) < math.sin(math.radians(KNEE_SINGULARITY_MARGIN_DEG)):
        return None
    femur = wrap_angle(
        math.atan2(lz, r)
        - math.atan2(leg.tibia * math.sin(tibia), leg.femur + leg.tibia * math.cos(tibia))
    )
    bounds = leg.limits.bounds()
    lo_c, hi_c = bounds["coxa"]
    lo_f, hi_f = bounds["femur"]
    lo_t, hi_t = bounds["tibia"]
    if (
        coxa < lo_c - ANGLE_TOL_RAD
        or coxa > hi_c + ANGLE_TOL_RAD
        or femur < lo_f - ANGLE_TOL_RAD
        or femur > hi_f + ANGLE_TOL_RAD
        or tibia < lo_t - ANGLE_TOL_RAD
        or tibia > hi_t + ANGLE_TOL_RAD
    ):
        return None
    femur_arm_mm = abs(rho - leg.coxa)
    tibia_arm_mm = abs(leg.tibia * math.cos(femur + tibia))
    return force_n * femur_arm_mm / 1000.0, force_n * tibia_arm_mm / 1000.0


def _refine_cycle_peak_torques(
    hexapod: Hexapod,
    gait: Gait,
    event_phases: Sequence[Fraction],
    *,
    stride_mm: float,
    heading_deg: float,
    com: tuple[float, float],
) -> list[tuple[str, float, str, float]]:
    """Refine continuous femur/tibia peak static torques over each smooth stance interval."""
    heading_rad = _deg_to_rad(heading_deg)
    ux, uy = math.cos(heading_rad), math.sin(heading_rad)
    ev = list(event_phases) if event_phases else [Fraction(0)]
    intervals: list[tuple[Fraction, Fraction]] = []
    for idx in range(len(ev) - 1):
        if ev[idx + 1] > ev[idx]:
            intervals.append((ev[idx], ev[idx + 1]))
    wrap_end = ev[0] + 1
    if wrap_end > ev[-1]:
        intervals.append((ev[-1], wrap_end))

    leg_by_name = {leg.name: leg for leg in hexapod.legs}
    neutrals = {leg.name: hexapod.neutral_foot(leg) for leg in hexapod.legs}
    weight_n = hexapod.weight_n
    n_sub = 8

    # Pass 1: clip each rigidly translating contact interval analytically to the strict interior
    # of its convex support polygon so stability boundaries never create discontinuous cliffs or
    # miss narrow stable subwindows between coarse grid points.
    interval_data: list[tuple[Any, ...]] = []
    global_grid_max = [0.0, 0.0]

    for a_frac, b_frac in intervals:
        mid_phi = ((a_frac + b_frac) / 2) % 1
        contacts = tuple(
            leg.name for leg in hexapod.legs if leg_phase(gait, leg.name, mid_phi)[0]
        )
        if len(contacts) < 3:
            continue
        a_f = float(a_frac)
        span_f = float(b_frac - a_frac)
        try:
            dp = float((b_frac - a_frac) / gait.duty_factor)
        except OverflowError:
            continue
        if not math.isfinite(dp):
            continue
        dx_span = -stride_mm * dp * ux
        dy_span = -stride_mm * dp * uy
        base_pts: dict[str, Vec3] = {}
        for name in contacts:
            since_lift = (a_frac - gait.swing_start[name]) % 1
            p0 = float((since_lift - gait.swing_fraction) / gait.duty_factor)
            base_pts[name] = _leg_target_for_progress(
                hexapod,
                leg_by_name[name],
                in_contact=True,
                p=p0,
                stride_mm=stride_mm,
                lift_mm=0.0,
                ux=ux,
                uy=uy,
                neutral=neutrals[name],
            )
        base_feet_xy = [(base_pts[nm].x, base_pts[nm].y) for nm in contacts]
        bx = [p[0] for p in base_feet_xy]
        by = [p[1] for p in base_feet_xy]
        base_hull = convex_hull(base_feet_xy)
        if len(base_hull) < 3:
            continue
        clipped = _clip_u_to_convex_hull(base_hull, com, (-dx_span, -dy_span))
        if clipped is None:
            continue
        dom_lo, dom_hi = clipped
        dom_span = dom_hi - dom_lo
        if dom_span <= 1e-14:
            us = [dom_lo]
        else:
            us = [dom_lo + dom_span * q / n_sub for q in range(n_sub + 1)]

        grid: list[tuple[dict[str, float], dict[str, float]] | None] = []
        for u in us:
            shifted_com = (com[0] - u * dx_span, com[1] - u * dy_span)
            forces = _fast_load_share_shifted(bx, by, base_feet_xy, shifted_com, weight_n)
            if forces is None:
                grid.append(None)
                continue
            fem: dict[str, float] = {}
            tib: dict[str, float] = {}
            for nm, force in zip(contacts, forces):
                bp = base_pts[nm]
                pt = Vec3(bp.x + u * dx_span, bp.y + u * dy_span, bp.z)
                res = _fast_leg_torques_at_pt(leg_by_name[nm], pt, force)
                if res is None:
                    continue
                ft, tt = res
                fem[nm] = ft
                tib[nm] = tt
                if math.isfinite(ft) and ft > global_grid_max[0]:
                    global_grid_max[0] = ft
                if math.isfinite(tt) and tt > global_grid_max[1]:
                    global_grid_max[1] = tt
            grid.append((fem, tib))
        if any(row is not None for row in grid):
            interval_data.append(
                (
                    a_f,
                    span_f,
                    contacts,
                    base_pts,
                    base_feet_xy,
                    bx,
                    by,
                    base_hull,
                    dx_span,
                    dy_span,
                    us,
                    grid,
                )
            )

    # Pass 2: golden-section refine candidate (interval, leg, joint) curves on the clipped stable domain.
    peaks: list[tuple[str, float, str, float]] = []
    for (
        a_f,
        span_f,
        contacts,
        base_pts,
        base_feet_xy,
        bx,
        by,
        base_hull,
        dx_span,
        dy_span,
        us,
        grid,
    ) in interval_data:
        contact_idx = {nm: i for i, nm in enumerate(contacts)}
        n_pts = len(us)
        last_idx = n_pts - 1
        # Cache exact valid-to-invalid IK boundaries per leg once (shared by femur and tibia).
        leg_edges: dict[str, tuple[dict[int, float], dict[int, float]]] = {}
        for nm in contacts:
            ok_flags = [row is not None and nm in row[0] for row in grid]
            if all(ok_flags) or not any(ok_flags):
                leg_edges[nm] = ({}, {})
                continue
            leg_obj_e = leg_by_name[nm]
            bp_e = base_pts[nm]

            def _pt_reachable(
                u_val: float,
                *,
                _leg: Leg = leg_obj_e,
                _bp: Vec3 = bp_e,
                _dx: float = dx_span,
                _dy: float = dy_span,
            ) -> bool:
                pt = Vec3(_bp.x + u_val * _dx, _bp.y + u_val * _dy, _bp.z)
                return _fast_leg_torques_at_pt(_leg, pt, 1.0) is not None

            e_right: dict[int, float] = {}
            e_left: dict[int, float] = {}
            for q in range(last_idx):
                if ok_flags[q] and not ok_flags[q + 1]:
                    good_u, bad_u = us[q], us[q + 1]
                    for _ in range(36):
                        m_u = 0.5 * (good_u + bad_u)
                        if _pt_reachable(m_u):
                            good_u = m_u
                        else:
                            bad_u = m_u
                    e_right[q] = good_u
                elif not ok_flags[q] and ok_flags[q + 1]:
                    bad_u, good_u = us[q], us[q + 1]
                    for _ in range(36):
                        m_u = 0.5 * (bad_u + good_u)
                        if _pt_reachable(m_u):
                            good_u = m_u
                        else:
                            bad_u = m_u
                    e_left[q + 1] = good_u
            leg_edges[nm] = (e_left, e_right)

        for joint_idx, joint_name in ((0, "femur"), (1, "tibia")):
            cutoff = 0.60 * global_grid_max[joint_idx]
            for nm in contacts:
                vals = [
                    -(row[joint_idx][nm])
                    if (row is not None and nm in row[joint_idx])
                    else 1.0
                    for row in grid
                ]
                q_min = min(range(n_pts), key=vals.__getitem__)
                best_neg = vals[q_min]
                if best_neg > 0.0:
                    continue
                best_u = us[q_min]
                edge_left, edge_right = leg_edges[nm]
                has_ik_cutoff = bool(edge_left or edge_right)
                if n_pts == 1 or (not has_ik_cutoff and -best_neg < cutoff):
                    peaks.append((joint_name, (a_f + best_u * span_f) % 1.0, nm, -best_neg))
                    continue

                leg_obj = leg_by_name[nm]
                bp_nm = base_pts[nm]
                idx_nm = contact_idx[nm]

                def _neg_tau(
                    u_val: float,
                    *,
                    _leg: Leg = leg_obj,
                    _bp: Vec3 = bp_nm,
                    _idx: int = idx_nm,
                    _jidx: int = joint_idx,
                    _bx: list[float] = bx,
                    _by: list[float] = by,
                    _bf: list[tuple[float, float]] = base_feet_xy,
                    _bh: list[tuple[float, float]] = base_hull,
                    _dx: float = dx_span,
                    _dy: float = dy_span,
                ) -> float:
                    s_com = (com[0] - u_val * _dx, com[1] - u_val * _dy)
                    forces = _fast_load_share_shifted(_bx, _by, _bf, s_com, weight_n)
                    if forces is None:
                        return 1.0
                    pt = Vec3(_bp.x + u_val * _dx, _bp.y + u_val * _dy, _bp.z)
                    res = _fast_leg_torques_at_pt(_leg, pt, forces[_idx])
                    if res is None:
                        return 1.0
                    val = res[_jidx]
                    return -val if math.isfinite(val) else 1.0

                sub_brackets: list[tuple[float, float]] = []
                covered_left: set[int] = set()
                covered_right: set[int] = set()
                for q in range(1, last_idx):
                    if vals[q] <= 0.0 and vals[q] <= vals[q - 1] and vals[q] <= vals[q + 1]:
                        lo_b = edge_left.get(q, us[q - 1])
                        hi_b = edge_right.get(q, us[q + 1])
                        if q in edge_left:
                            covered_left.add(q)
                        if q in edge_right:
                            covered_right.add(q)
                        sub_brackets.append((lo_b, hi_b))
                if vals[0] <= 0.0 and vals[0] <= vals[1]:
                    hi0 = edge_right.get(0, us[1])
                    h0 = hi0 - us[0]
                    if h0 > 1e-12 and (
                        _neg_tau(hi0) < vals[0]
                        or _neg_tau(us[0] + 1e-4 * h0) < vals[0]
                        or _neg_tau(us[0] + _GOLDEN_INVPHI2 * h0) < vals[0]
                    ):
                        if 0 in edge_right:
                            covered_right.add(0)
                        sub_brackets.append((us[0], hi0))
                if vals[last_idx] <= 0.0 and vals[last_idx] <= vals[last_idx - 1]:
                    lo1 = edge_left.get(last_idx, us[last_idx - 1])
                    h1 = us[last_idx] - lo1
                    if h1 > 1e-12 and (
                        _neg_tau(lo1) < vals[last_idx]
                        or _neg_tau(us[last_idx] - 1e-4 * h1) < vals[last_idx]
                        or _neg_tau(us[last_idx] - _GOLDEN_INVPHI2 * h1) < vals[last_idx]
                    ):
                        if last_idx in edge_left:
                            covered_left.add(last_idx)
                        sub_brackets.append((lo1, us[last_idx]))

                # Also inspect any IK-cutoff boundary adjacent to a non-minimum coarse node
                # (e.g. a post-kink spike right before IK reachability cuts off).
                for q, good_u in edge_right.items():
                    if q not in covered_right:
                        sub_brackets.append((us[q], good_u))
                for q, good_u in edge_left.items():
                    if q not in covered_left:
                        sub_brackets.append((good_u, us[q]))

                for lo_u, hi_u in sub_brackets:
                    for ep in (lo_u, hi_u):
                        vep = _neg_tau(ep)
                        if vep < best_neg:
                            best_neg = vep
                            best_u = ep
                    u_star, v_star = _golden_min_with_value(_neg_tau, lo_u, hi_u, iters=38)
                    if v_star < best_neg:
                        best_neg = v_star
                        best_u = u_star
                if best_neg <= 0.0:
                    peaks.append((joint_name, (a_f + best_u * span_f) % 1.0, nm, -best_neg))
    return peaks


def simulate_gait(
    hexapod: Hexapod,
    gait: Gait | str,
    *,
    steps: int = DEFAULT_STEPS,
    stride_mm: float = DEFAULT_STRIDE_MM,
    lift_mm: float = DEFAULT_LIFT_MM,
    heading_deg: float = 0.0,
    servo: ServoModel = MG996R,
) -> GaitReport:
    """Run one gait cycle at ``steps`` evenly spaced phases plus exact contact-event limits."""
    _require_int_range("steps", steps, 1, MAX_STEPS)
    _require_non_negative("stride_mm", stride_mm)
    _require_positive("lift_mm", lift_mm)
    _require_finite("heading_deg", heading_deg)
    g = _resolve_gait(gait)
    missing_legs = [leg.name for leg in hexapod.legs if leg.name not in g.swing_start]
    if missing_legs:
        raise ValueError(
            f"Gait {_plain_str(g.name)!r} is missing swing_start entries for legs {missing_legs}"
        )
    com = hexapod.com_offset
    samples: list[PhaseSample] = []
    boundary_samples: list[PhaseSample] = []
    failures: list[str] = []
    solved = 0
    targets_total = steps * len(hexapod.legs)
    max_err = 0.0
    joint_margin = (math.inf, "")
    grid_phases: set[Fraction] = set()
    for k in range(steps):
        phi = Fraction(k, steps)
        grid_phases.add(phi)
        targets = foot_targets(
            hexapod, g, phi, stride_mm=stride_mm, lift_mm=lift_mm, heading_deg=heading_deg
        )
        sample, step_fail, step_solved, step_err, step_jm = _evaluate_phase_sample(
            hexapod, float(phi), targets, com
        )
        samples.append(sample)
        failures.extend(step_fail)
        solved += step_solved
        max_err = max(max_err, step_err)
        if step_jm[0] < joint_margin[0]:
            joint_margin = step_jm

    # Exact contact-event boundaries (right limit at phi_b and left limit as phi -> phi_b^-),
    # because between events the support polygon translates rigidly so the minimum stability
    # margin always lies at an interval endpoint regardless of --steps.  Event-phase IK
    # failures, round-trip errors, and joint-limit margins are accumulated too so coarse
    # --steps cannot hide unreachable touchdown/liftoff poses.
    event_phases = sorted(
        {g.swing_start[leg.name] % 1 for leg in hexapod.legs}
        | {(g.swing_start[leg.name] + g.swing_fraction) % 1 for leg in hexapod.legs}
    )
    for event_phi in event_phases:
        on_grid = event_phi in grid_phases
        right_targets = foot_targets(
            hexapod, g, event_phi, stride_mm=stride_mm, lift_mm=lift_mm, heading_deg=heading_deg
        )
        r_sample, r_fail, r_solved, r_err, r_jm = _evaluate_phase_sample(
            hexapod, float(event_phi), right_targets, com
        )
        boundary_samples.append(r_sample)
        max_err = max(max_err, r_err)
        if r_jm[0] < joint_margin[0]:
            joint_margin = r_jm
        if not on_grid:
            failures.extend(r_fail)
            solved += r_solved
            targets_total += len(hexapod.legs)

        left_targets = _foot_targets_left_limit(
            hexapod, g, event_phi, stride_mm=stride_mm, lift_mm=lift_mm, heading_deg=heading_deg
        )
        left_phase = float(event_phi) if event_phi > 0 else 1.0
        l_sample, l_fail, _, l_err, l_jm = _evaluate_phase_sample(
            hexapod, left_phase, left_targets, com, left_limit=True
        )
        boundary_samples.append(l_sample)
        max_err = max(max_err, l_err)
        if l_jm[0] < joint_margin[0]:
            joint_margin = l_jm
        # Continuous gaits have identical foot positions at event_phi^- and event_phi^+;
        # record any left-limit-only failure (e.g. from a discontinuous custom gait) without
        # double-counting failures already captured at event_phi^+.
        if l_fail:
            r_failed_legs = {leg.name for leg in hexapod.legs if leg.name not in r_sample.angles}
            for msg in l_fail:
                if not any(f": {leg_name}:" in msg for leg_name in r_failed_legs):
                    failures.append(msg)

    # Interior swing (including apex p=0.5) and mid-stance grid checkpoints, followed by
    # continuous golden-section extremum refinement per leg and per smooth stance interval
    # so reachability/torque verdicts (and, on passing gaits, joint-limit margins, joint
    # ranges, and peak static torques) are invariant to --steps.
    event_set = set(event_phases)
    interior_phases: set[Fraction] = set()
    for leg in hexapod.legs:
        lift_phi = g.swing_start[leg.name]
        for q in range(1, SWING_CHECK_SUBDIVISIONS):
            interior_phases.add((lift_phi + Fraction(q, SWING_CHECK_SUBDIVISIONS) * g.swing_fraction) % 1)
        interior_phases.add((lift_phi + g.swing_fraction + g.duty_factor / 2) % 1)
    for chk_phi in sorted(interior_phases - event_set - grid_phases):
        chk_targets = foot_targets(
            hexapod, g, chk_phi, stride_mm=stride_mm, lift_mm=lift_mm, heading_deg=heading_deg
        )
        c_sample, c_fail, c_solved, c_err, c_jm = _evaluate_phase_sample(
            hexapod, float(chk_phi), chk_targets, com
        )
        boundary_samples.append(c_sample)
        failures.extend(c_fail)
        solved += c_solved
        targets_total += len(hexapod.legs)
        max_err = max(max_err, c_err)
        if c_jm[0] < joint_margin[0]:
            joint_margin = c_jm

    extremum_angles: list[JointAngles] = []
    for leg in hexapod.legs:
        leg_already_failed = any(f": {leg.name}:" in msg for msg in failures)
        for phi_star, target_star in _refine_leg_cycle_extrema(
            hexapod,
            g,
            leg,
            stride_mm=stride_mm,
            lift_mm=lift_mm,
            heading_deg=heading_deg,
        ):
            try:
                sol = inverse_kinematics(leg, target_star)
            except KinematicsError as exc:
                if not leg_already_failed:
                    failures.append(f"phi={phi_star:.4f}: {exc}")
                    targets_total += 1
                    leg_already_failed = True
                continue
            extremum_angles.append(sol)
            max_err = max(max_err, math.dist(forward_kinematics(leg, sol), target_star))
            margin, joint = joint_limit_margin_deg(leg, sol)
            if margin < joint_margin[0]:
                joint_margin = (margin, f"{leg.name} {joint}")

    torque_peaks = _refine_cycle_peak_torques(
        hexapod,
        g,
        event_phases,
        stride_mm=stride_mm,
        heading_deg=heading_deg,
        com=com,
    )

    return GaitReport(
        gait=g.name,
        duty_factor=float(g.duty_factor),
        steps=steps,
        stride_mm=stride_mm,
        lift_mm=lift_mm,
        heading_deg=heading_deg,
        com_xy=(float(com[0]), float(com[1])),
        stall_torque_nm=servo.stall_torque_nm,
        samples=tuple(samples),
        failures=tuple(failures),
        targets_solved=solved,
        max_roundtrip_error_mm=max_err,
        min_joint_margin_deg=joint_margin[0],
        min_joint_margin_where=joint_margin[1],
        boundary_samples=tuple(boundary_samples),
        targets_total=targets_total,
        extremum_angles=tuple(extremum_angles),
        torque_peaks=tuple(torque_peaks),
    )


def format_gait_report(
    hexapod: Hexapod, report: GaitReport, *, required_margin_mm: float = 0.0
) -> str:
    req = _to_float_or_inf(required_margin_mm, name="required_margin_mm")
    leg0 = hexapod.legs[0]
    best = report.min_sample
    ranges = report.joint_ranges_deg()
    femur = report.peak_torque("femur")
    tibia = report.peak_torque("tibia")
    total = report.total_targets
    stable = "PASS" if report.stability_ok(req) else "FAIL"
    if not math.isfinite(req):
        req_clause = f"invalid required margin ({req:g} mm, non-finite) -> FAIL"
    else:
        eff_req = max(0.0, req)
        req_clause = f"required > {eff_req:g} mm -> {stable}"
    lines = [
        (
            f"Gait {report.gait}: duty factor {report.duty_factor:.3f}, "
            f"{report.steps} phase steps over phi in [0, 1)"
        ),
        (
            f"  Geometry: body {hexapod.body_length:g} x {hexapod.body_width:g} mm, "
            f"coxa/femur/tibia {leg0.coxa:g}/{leg0.femur:g}/{leg0.tibia:g} mm, "
            f"stance height {hexapod.stance_height:g} mm, "
            f"neutral foot radius {hexapod.neutral_radius:g} mm"
        ),
        (
            f"  Motion: stride {report.stride_mm:g} mm, lift {report.lift_mm:g} mm, "
            f"heading {report.heading_deg:g} deg; mass {hexapod.mass_kg:g} kg, "
            f"CoM offset ({report.com_xy[0]:g}, {report.com_xy[1]:g}) mm"
        ),
        (
            f"  Kinematics: {report.targets_solved}/{total} foot targets solved, "
            f"FK/IK round-trip max error {report.max_roundtrip_error_mm:.1e} mm, "
            f"closest joint-limit approach {report.min_joint_margin_deg:.1f} deg "
            f"({report.min_joint_margin_where or '-'})"
        ),
        "  Joint ranges used (deg): "
        + ", ".join(
            f"{j} [{ranges[j][0]:.1f}, {ranges[j][1]:.1f}]"
            if (math.isfinite(ranges[j][0]) and math.isfinite(ranges[j][1]))
            else f"{j} [n/a]"
            for j in JOINTS
        ),
        (
            f"  Stability: min margin {best.margin_mm:.1f} mm at phi={best.phase:.3f} "
            f"(grounded {', '.join(best.contacts)}), mean {report.mean_margin_mm:.1f} mm, "
            f"{req_clause}"
        ),
        (
            "  Static servo load: torque n/a (no statically stable sample)"
            if report.torque_status() == "n/a"
            else (
                f"  Static servo load: peak femur {femur[0]:.2f} N*m ({femur[2]:.0%} of stall, "
                f"{femur[1]}), peak tibia {tibia[0]:.2f} N*m ({tibia[2]:.0%}, {tibia[1]}); "
                f"warn at {TORQUE_WARN_FRACTION:.0%} -> {report.torque_status()}"
            )
        ),
    ]
    for failure in report.failures[:5]:
        lines.append(f"  IK failure: {failure}")
    if len(report.failures) > 5:
        lines.append(f"  ... {len(report.failures) - 5} more IK failures")
    return "\n".join(lines)


# --------------------------------------------------------------------------------------
# Electrical pre-flight (BenchTwin-style)
# --------------------------------------------------------------------------------------

COPPER_RESISTIVITY_OHM_M = 1.724e-8  # annealed copper at 20 C (100% IACS)
# Conservative chassis-wiring ampacity in amps by AWG (the widely used PowerStream table).
CHASSIS_AMPACITY_A: dict[int, float] = {
    6: 101.0,
    8: 73.0,
    10: 55.0,
    12: 41.0,
    14: 32.0,
    16: 22.0,
    18: 16.0,
    20: 11.0,
    22: 7.0,
    24: 3.5,
    26: 2.2,
    28: 1.4,
    30: 0.86,
}
WIRE_DROP_WARN_FRACTION = 0.03  # continuous-load drop above 3% of the rail: warn
WIRE_DROP_FAIL_FRACTION = 0.10  # burst drop above 10% of the rail: fail
RAIL_CONTINUOUS_WARN_FRACTION = 0.8
FUSE_HEADROOM = 1.25


def _require_awg(awg: int) -> int:
    if isinstance(awg, bool) or not isinstance(awg, int):
        raise TypeError(f"awg must be an integer in [0, 60], got {_safe_repr(awg)}")
    try:
        ival = int.__index__(awg)
    except TypeError as exc:
        raise TypeError(f"awg must be an integer in [0, 60], got {_safe_repr(awg)}") from exc
    if not (0 <= ival <= 60):
        raise ValueError(f"awg must be in [0, 60], got {_safe_repr(awg)}")
    return ival


def awg_diameter_mm(awg: int) -> float:
    gauge = _require_awg(awg)
    return 0.127 * 92.0 ** ((36 - gauge) / 39.0)


def awg_resistance_ohm_per_m(awg: int) -> float:
    """Solid-copper resistance per meter at 20 C from the AWG definition."""
    d_m = awg_diameter_mm(awg) / 1000.0
    return COPPER_RESISTIVITY_OHM_M / (math.pi * d_m * d_m / 4.0)


def chassis_ampacity_a(awg: int) -> float:
    ival: int | None = None
    if isinstance(awg, int) and not isinstance(awg, bool):
        try:
            ival = int.__index__(awg)
        except TypeError:
            ival = None
    if ival is None or ival not in CHASSIS_AMPACITY_A:
        raise ValueError(f"no ampacity entry for AWG {_safe_repr(awg)}; use an even gauge 6-30")
    return CHASSIS_AMPACITY_A[ival]


@dataclass(frozen=True)
class Rail:
    """One regulated supply rail and the harness from its regulator to its loads."""

    name: str
    source: str
    voltage_v: float
    continuous_a: float
    burst_a: float
    legs: tuple[str, ...] = ()
    wire_awg: int = 14
    wire_one_way_m: float = 0.30
    feeds_logic: bool = False
    logic_load_a: float = 0.0
    max_input_v: float | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not _plain_str(self.name).strip():
            raise ValueError("rail.name must be a non-empty string")
        if not isinstance(self.source, str):
            raise TypeError("rail.source must be a string")
        rail_label = _plain_str(self.name)
        object.__setattr__(self, "name", rail_label)
        object.__setattr__(self, "source", _plain_str(self.source))
        voltage_v = _require_positive(f"rail[{rail_label}].voltage_v", self.voltage_v)
        continuous_a = _require_positive(f"rail[{rail_label}].continuous_a", self.continuous_a)
        burst_a = _require_positive(f"rail[{rail_label}].burst_a", self.burst_a)
        if burst_a < continuous_a:
            raise ValueError(
                f"rail[{rail_label}].burst_a ({_safe_repr(self.burst_a)}) must be >= "
                f"continuous_a ({_safe_repr(self.continuous_a)})"
            )
        wire_awg = _require_int_min(f"rail[{rail_label}].wire_awg", self.wire_awg, 1)
        chassis_ampacity_a(wire_awg)
        wire_one_way_m = _require_non_negative(
            f"rail[{rail_label}].wire_one_way_m", self.wire_one_way_m
        )
        if not isinstance(self.feeds_logic, bool):
            raise TypeError(f"rail[{rail_label}].feeds_logic must be a bool")
        logic_load_a = _require_non_negative(f"rail[{rail_label}].logic_load_a", self.logic_load_a)
        max_in: float | None = None
        if self.max_input_v is not None:
            max_in = _require_positive(f"rail[{rail_label}].max_input_v", self.max_input_v)
            if max_in <= voltage_v:
                raise ValueError(
                    f"rail[{rail_label}].max_input_v ({_safe_repr(self.max_input_v)}) must be > voltage_v ({_safe_repr(self.voltage_v)})"
                )
        if not isinstance(self.legs, tuple) or not all(isinstance(lg, str) for lg in self.legs):
            raise ValueError(f"rail[{rail_label}].legs must be a tuple of leg names")
        object.__setattr__(self, "voltage_v", voltage_v)
        object.__setattr__(self, "continuous_a", continuous_a)
        object.__setattr__(self, "burst_a", burst_a)
        object.__setattr__(self, "legs", tuple(_plain_str(lg) for lg in self.legs))
        object.__setattr__(self, "wire_awg", wire_awg)
        object.__setattr__(self, "wire_one_way_m", wire_one_way_m)
        object.__setattr__(self, "logic_load_a", logic_load_a)
        object.__setattr__(self, "max_input_v", max_in)

    @property
    def servo_count(self) -> int:
        return 3 * len(self.legs)


@dataclass(frozen=True)
class Battery:
    cells: int = 2
    capacity_mah: float = 5000.0
    c_rating: float = 50.0
    c_derate: float = 0.5  # label C-ratings are optimistic: plan on half
    nominal_cell_v: float = 3.7
    full_cell_v: float = 4.2
    loaded_cutoff_cell_v: float = 3.5
    usable_fraction: float = 0.8

    def __post_init__(self) -> None:
        cells = _require_int_range("battery.cells", self.cells, 1, MAX_BATTERY_CELLS)
        capacity_mah = _require_positive("battery.capacity_mah", self.capacity_mah)
        c_rating = _require_positive("battery.c_rating", self.c_rating)
        c_derate = _require_fraction("battery.c_derate", self.c_derate)
        nominal_cell_v = _require_positive("battery.nominal_cell_v", self.nominal_cell_v)
        full_cell_v = _require_positive("battery.full_cell_v", self.full_cell_v)
        loaded_cutoff_cell_v = _require_positive(
            "battery.loaded_cutoff_cell_v", self.loaded_cutoff_cell_v
        )
        if not (loaded_cutoff_cell_v < nominal_cell_v < full_cell_v):
            raise ValueError(
                "battery cell voltages must satisfy loaded_cutoff_cell_v "
                f"({_safe_repr(self.loaded_cutoff_cell_v)}) < nominal_cell_v "
                f"({_safe_repr(self.nominal_cell_v)}) < full_cell_v ({_safe_repr(self.full_cell_v)})"
            )
        usable_fraction = _require_fraction("battery.usable_fraction", self.usable_fraction)
        object.__setattr__(self, "cells", cells)
        object.__setattr__(self, "capacity_mah", capacity_mah)
        object.__setattr__(self, "c_rating", c_rating)
        object.__setattr__(self, "c_derate", c_derate)
        object.__setattr__(self, "nominal_cell_v", nominal_cell_v)
        object.__setattr__(self, "full_cell_v", full_cell_v)
        object.__setattr__(self, "loaded_cutoff_cell_v", loaded_cutoff_cell_v)
        object.__setattr__(self, "usable_fraction", usable_fraction)

    @property
    def nominal_v(self) -> float:
        return float(Decimal(self.cells) * Decimal(str(self.nominal_cell_v)))

    @property
    def full_v(self) -> float:
        return float(Decimal(self.cells) * Decimal(str(self.full_cell_v)))

    @property
    def cutoff_v(self) -> float:
        return float(Decimal(self.cells) * Decimal(str(self.loaded_cutoff_cell_v)))

    @property
    def max_current_a(self) -> float:
        return self.capacity_mah / 1000.0 * self.c_rating * self.c_derate


@dataclass(frozen=True)
class GpioLoad:
    """A load on a microcontroller pin: give ``current_a`` or a series resistor."""

    pin: str
    description: str
    supply_v: float = 5.0
    forward_v: float = 0.0
    series_ohm: float | None = None
    current_a: float | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.pin, str) or not _plain_str(self.pin).strip():
            raise ValueError("gpio.pin must be a non-empty string")
        if not isinstance(self.description, str):
            raise TypeError("gpio.description must be a string")
        pin_label = _plain_str(self.pin)
        object.__setattr__(self, "pin", pin_label)
        object.__setattr__(self, "description", _plain_str(self.description))
        supply_v = _require_non_negative(f"gpio[{pin_label}].supply_v", self.supply_v)
        forward_v = _require_non_negative(f"gpio[{pin_label}].forward_v", self.forward_v)
        current_a = (
            _require_non_negative(f"gpio[{pin_label}].current_a", self.current_a)
            if self.current_a is not None
            else None
        )
        series_ohm = (
            _require_positive(f"gpio[{pin_label}].series_ohm", self.series_ohm)
            if self.series_ohm is not None
            else None
        )
        if current_a is None and series_ohm is None:
            raise ValueError(f"{pin_label}: give current_a or a positive series_ohm")
        object.__setattr__(self, "supply_v", supply_v)
        object.__setattr__(self, "forward_v", forward_v)
        object.__setattr__(self, "current_a", current_a)
        object.__setattr__(self, "series_ohm", series_ohm)

    def current(self) -> float:
        if self.current_a is not None:
            return self.current_a
        if not self.series_ohm or self.series_ohm <= 0:
            try:
                pin_label = str.__str__(self.pin)
            except Exception:  # noqa: BLE001
                pin_label = _safe_repr(self.pin)
            raise ValueError(f"{pin_label}: give current_a or a positive series_ohm")
        return max(0.0, self.supply_v - self.forward_v) / self.series_ohm


@dataclass(frozen=True)
class Mcu:
    """Pin limits; ATmega328P values from its datasheet / Arduino Uno R3 tech specs."""

    name: str = "ATmega328P (Arduino Uno R3 / Nano)"
    pin_recommended_a: float = 0.020
    pin_abs_max_a: float = 0.040
    package_max_a: float = 0.200

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not _plain_str(self.name).strip():
            raise ValueError("mcu.name must be a non-empty string")
        object.__setattr__(self, "name", _plain_str(self.name))
        pin_rec = _require_positive("mcu.pin_recommended_a", self.pin_recommended_a)
        pin_abs = _require_positive("mcu.pin_abs_max_a", self.pin_abs_max_a)
        pkg_max = _require_positive("mcu.package_max_a", self.package_max_a)
        if not (pin_rec <= pin_abs <= pkg_max):
            raise ValueError(
                "mcu limits must satisfy pin_recommended_a <= pin_abs_max_a <= package_max_a "
                f"(got {_safe_repr(self.pin_recommended_a)}, {_safe_repr(self.pin_abs_max_a)}, "
                f"{_safe_repr(self.package_max_a)})"
            )
        object.__setattr__(self, "pin_recommended_a", pin_rec)
        object.__setattr__(self, "pin_abs_max_a", pin_abs)
        object.__setattr__(self, "package_max_a", pkg_max)


@dataclass(frozen=True)
class PowerDesign:
    name: str
    rails: tuple[Rail, ...]
    battery: Battery = field(default_factory=Battery)
    gpio: tuple[GpioLoad, ...] = ()
    mcu: Mcu = field(default_factory=Mcu)
    servo: ServoModel = field(default_factory=ServoModel)
    regulator_efficiency: float = 0.90
    regulator_dropout_v: float = 0.6
    main_feed_awg: int = 12
    main_feed_one_way_m: float = 0.25
    main_fuse_a: float | None = 30.0
    startup_group_servos: int = 3

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not _plain_str(self.name).strip():
            raise ValueError("design.name must be a non-empty string")
        object.__setattr__(self, "name", _plain_str(self.name))
        if isinstance(self.rails, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            self.rails, Sequence
        ):
            raise TypeError(f"design.rails must be a sequence of Rail, got {_safe_repr(self.rails)}")
        rails_tuple = tuple(self.rails)
        if not all(isinstance(r, Rail) for r in rails_tuple):
            raise TypeError("all entries in design.rails must be Rail instances")
        if isinstance(self.gpio, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            self.gpio, Sequence
        ):
            raise TypeError(
                f"design.gpio must be a sequence of GpioLoad, got {_safe_repr(self.gpio)}"
            )
        gpio_tuple = tuple(self.gpio)
        if not all(isinstance(g, GpioLoad) for g in gpio_tuple):
            raise TypeError("all entries in design.gpio must be GpioLoad instances")
        if not isinstance(self.battery, Battery):
            raise TypeError(f"design.battery must be a Battery, got {_safe_repr(self.battery)}")
        if not isinstance(self.mcu, Mcu):
            raise TypeError(f"design.mcu must be an Mcu, got {_safe_repr(self.mcu)}")
        if not isinstance(self.servo, ServoModel):
            raise TypeError(f"design.servo must be a ServoModel, got {_safe_repr(self.servo)}")
        seen_rails: dict[str, str] = {}
        for rail in rails_tuple:
            norm = rail.name.strip().casefold()
            if norm == "battery":
                raise ValueError("rail.name cannot be 'battery' (reserved for pack budget keys)")
            if norm in seen_rails:
                raise ValueError(
                    f"duplicate rail name {_safe_repr(rail.name)} (conflicts with {_safe_repr(seen_rails[norm])})"
                )
            seen_rails[norm] = rail.name
        reg_eff = _require_fraction("regulator_efficiency", self.regulator_efficiency)
        reg_drop = _require_non_negative("regulator_dropout_v", self.regulator_dropout_v)
        main_awg = _require_int_min("main_feed_awg", self.main_feed_awg, 1)
        chassis_ampacity_a(main_awg)
        main_len = _require_non_negative("main_feed_one_way_m", self.main_feed_one_way_m)
        main_fuse = (
            _require_positive("main_fuse_a", self.main_fuse_a)
            if self.main_fuse_a is not None
            else None
        )
        startup_grp = _require_int_min("startup_group_servos", self.startup_group_servos, 1)
        object.__setattr__(self, "rails", rails_tuple)
        object.__setattr__(self, "gpio", gpio_tuple)
        object.__setattr__(self, "regulator_efficiency", reg_eff)
        object.__setattr__(self, "regulator_dropout_v", reg_drop)
        object.__setattr__(self, "main_feed_awg", main_awg)
        object.__setattr__(self, "main_feed_one_way_m", main_len)
        object.__setattr__(self, "main_fuse_a", main_fuse)
        object.__setattr__(self, "startup_group_servos", startup_grp)


@dataclass(frozen=True)
class Finding:
    check: str
    subject: str
    severity: str  # PASS | WARN | FAIL
    message: str
    value: float | None = None
    limit: float | None = None
    unit: str = ""


BUDGET_COLUMNS: tuple[str, ...] = (
    "idle", "standing", "continuous", "burst", "startup", "all_stall"
)


@dataclass(frozen=True)
class PreflightReport:
    design: str
    gaits: tuple[str, ...]
    findings: tuple[Finding, ...]
    budget: Mapping[str, float]

    def __post_init__(self) -> None:
        if not isinstance(self.design, str):
            raise TypeError(f"design must be a str, got {_safe_repr(self.design)}")
        object.__setattr__(self, "design", _plain_str(self.design))
        if isinstance(
            self.gaits, (str, bytes, bytearray, memoryview, range, Mapping, set, frozenset)
        ) or not isinstance(self.gaits, Sequence):
            raise TypeError(f"gaits must be a sequence of gait names, got {_safe_repr(self.gaits)}")
        clean_gaits: list[str] = []
        for idx, g in enumerate(self.gaits):
            if not isinstance(g, str):
                raise TypeError(f"gaits[{idx}] must be a str, got {_safe_repr(g)}")
            clean_gaits.append(_plain_str(g))
        object.__setattr__(self, "gaits", tuple(clean_gaits))
        if isinstance(
            self.findings, (str, bytes, bytearray, memoryview, range, Mapping, set, frozenset)
        ) or not isinstance(self.findings, Sequence):
            raise TypeError(
                f"findings must be a sequence of Finding objects, got {_safe_repr(self.findings)}"
            )
        clean_findings: list[Finding] = []
        for idx, f in enumerate(self.findings):
            if not isinstance(f, Finding):
                raise TypeError(f"findings[{idx}] must be a Finding, got {_safe_repr(f)}")
            clean_findings.append(f)
        object.__setattr__(self, "findings", tuple(clean_findings))
        if not isinstance(self.budget, _FrozenMapping):
            object.__setattr__(self, "budget", _FrozenMapping(self.budget))

    def count(self, severity: str) -> int:
        return sum(1 for f in self.findings if f.severity == severity)

    @property
    def failed(self) -> bool:
        return self.count("FAIL") > 0

    def by_check(self, check: str) -> list[Finding]:
        return [f for f in self.findings if f.check == check]

    def budget_rows(self) -> list[tuple[str, tuple[float, ...]]]:
        """(subject, currents in A for each of BUDGET_COLUMNS): every rail, then the pack."""
        subjects = [k[: -len(".continuous_a")] for k in self.budget if k.endswith(".continuous_a")]
        return [
            (s, tuple(self.budget.get(f"{s}.{col}_a", math.nan) for col in BUDGET_COLUMNS))
            for s in subjects
        ]

    def to_dict(self) -> dict[str, Any]:
        clean_findings = []
        for f in self.findings:
            row = asdict(f)
            if isinstance(row["value"], float):
                row["value"] = _finite_or_none(row["value"])
            if isinstance(row["limit"], float):
                row["limit"] = _finite_or_none(row["limit"])
            clean_findings.append(row)
        return {
            "design": self.design,
            "gaits": list(self.gaits),
            "counts": {s: self.count(s) for s in ("FAIL", "WARN", "PASS")},
            "failed": self.failed,
            "budget": {k: _finite_or_none(v) for k, v in self.budget.items()},
            "findings": clean_findings,
        }


def recommended_design() -> PowerDesign:
    """Split power: one 6 V UBEC + one PCA9685 per side, logic on its own 5 V supply."""
    return PowerDesign(
        name="recommended",
        rails=(
            Rail("servo_left", "6 V UBEC #1 (>=10 A cont / >=20 A burst)", 6.0, 10.0, 20.0,
                 ("LF", "LM", "LR"), 14, 0.30, max_input_v=12.6),
            Rail("servo_right", "6 V UBEC #2 (>=10 A cont / >=20 A burst)", 6.0, 10.0, 20.0,
                 ("RF", "RM", "RR"), 14, 0.30, max_input_v=12.6),
            Rail("logic_5v", "5 V 3 A UBEC (Arduino + PCA9685 VCC)", 5.0, 3.0, 3.0,
                 (), 22, 0.20, feeds_logic=True, logic_load_a=0.15, max_input_v=12.6),
        ),
        battery=Battery(cells=2, capacity_mah=5000.0, c_rating=50.0),
        gpio=(
            GpioLoad("D13", "status LED, 1 kOhm series", 5.0, 2.0, 1000.0),
            GpioLoad("D8", "buzzer NPN transistor base, 1 kOhm", 5.0, 0.7, 1000.0),
        ),
        main_feed_awg=12,
        main_feed_one_way_m=0.25,
        main_fuse_a=30.0,
        startup_group_servos=3,
    )


def naive_design() -> PowerDesign:
    """The classic first attempt BenchTwin-style pre-flight exists to catch."""
    return PowerDesign(
        name="naive",
        rails=(
            Rail("servo_all", "single 6 V 3 A UBEC", 6.0, 3.0, 5.0, LEG_ORDER, 22, 0.50,
                 feeds_logic=True, logic_load_a=0.10, max_input_v=12.6),
        ),
        battery=Battery(cells=2, capacity_mah=2200.0, c_rating=25.0),
        gpio=(GpioLoad("D13", "high-power red LED straight off the pin, 10 Ohm", 5.0, 2.0, 10.0),),
        main_feed_awg=18,
        main_feed_one_way_m=0.30,
        main_fuse_a=None,
        startup_group_servos=18,
    )


DESIGNS = {"recommended": recommended_design, "naive": naive_design}


def design_to_dict(design: PowerDesign) -> dict[str, Any]:
    raw = asdict(design)
    raw["rails"] = [{**r, "legs": list(r["legs"])} for r in raw["rails"]]
    raw["gpio"] = list(raw["gpio"])
    return raw


def design_from_dict(data: Mapping[str, Any]) -> PowerDesign:
    """Build a :class:`PowerDesign` from JSON-style data (see ``--dump-design``)."""
    try:
        if not isinstance(data, Mapping):
            raise TypeError(f"top-level JSON must be an object, got {type(data).__name__}")
        allowed = {f.name for f in fields(PowerDesign)}
        unknown = set(data) - allowed
        if unknown:
            bad_keys = sorted(_safe_repr(k) for k in unknown)
            raise ValueError(f"invalid design: unknown keys {bad_keys}")
        if (
            "rails" not in data
            or isinstance(data["rails"], (str, bytes, bytearray, memoryview, range))
            or not isinstance(data["rails"], Sequence)
        ):
            raise TypeError("'rails' must be a list of rail objects")
        rails_list: list[Rail] = []
        for idx, raw_rail in enumerate(data["rails"]):
            if not isinstance(raw_rail, Mapping):
                raise TypeError(f"rails[{idx}] must be an object")
            raw_legs = raw_rail.get("legs", ())
            if isinstance(
                raw_legs, (str, bytes, bytearray, memoryview, range)
            ) or not isinstance(raw_legs, Sequence):
                raise TypeError(f"rails[{idx}].legs must be a list of leg names")
            rails_list.append(Rail(**{**dict(raw_rail), "legs": tuple(raw_legs)}))
        rails = tuple(rails_list)
        raw_battery = data.get("battery", {})
        if not isinstance(raw_battery, Mapping):
            raise TypeError("'battery' must be an object")
        raw_gpio = data.get("gpio", ())
        if isinstance(raw_gpio, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            raw_gpio, Sequence
        ):
            raise TypeError("'gpio' must be a list of GPIO load objects")
        gpio_list: list[GpioLoad] = []
        for idx, raw_load in enumerate(raw_gpio):
            if not isinstance(raw_load, Mapping):
                raise TypeError(f"gpio[{idx}] must be an object")
            gpio_list.append(GpioLoad(**raw_load))
        raw_mcu = data.get("mcu")
        if raw_mcu is not None and not isinstance(raw_mcu, Mapping):
            raise TypeError("'mcu' must be an object")
        raw_servo = data.get("servo")
        if raw_servo is not None and not isinstance(raw_servo, Mapping):
            raise TypeError("'servo' must be an object")
        scalars = {
            k: data[k]
            for k in (
                "regulator_efficiency",
                "regulator_dropout_v",
                "main_feed_awg",
                "main_feed_one_way_m",
                "main_fuse_a",
                "startup_group_servos",
            )
            if k in data
        }
        raw_name = data.get("name", "custom")
        if not isinstance(raw_name, str) or not raw_name.strip():
            raise TypeError("'name' must be a non-empty string")
        return PowerDesign(
            name=raw_name,
            rails=rails,
            battery=Battery(**raw_battery),
            gpio=tuple(gpio_list),
            mcu=Mcu(**raw_mcu) if raw_mcu is not None else Mcu(),
            servo=ServoModel(**raw_servo) if raw_servo is not None else ServoModel(),
            **scalars,
        )
    except (KeyError, TypeError) as exc:
        raise ValueError(f"invalid design: {exc}") from exc


def _start_events(gait: Gait) -> list[frozenset[str]]:
    """Groups of legs that lift off at the same instant (their servos start together)."""
    events: dict[Fraction, set[str]] = {}
    for leg, start in gait.swing_start.items():
        events.setdefault(Fraction(start), set()).add(leg)
    return [frozenset(events[key]) for key in sorted(events)]


def preflight(design: PowerDesign, gaits: Sequence[Gait | str] | None = None) -> PreflightReport:
    """Check a power/logic wiring plan the way BenchTwin flags a bad circuit.

    Per servo rail: voltage window, idle and standing (holding) current, continuous
    walking load (``run_avg`` per servo), walking burst (servos that start a move together
    briefly draw near-stall current; the rest run at ``run_peak``), staggered start-up
    surge, all-stall fault, harness voltage drop and ampacity. Then battery C-rating,
    regulator headroom, runtime, main feed and fuse, and microcontroller pin/package
    current. Bursts use the worst case over ``gaits``.
    """
    if gaits is None:
        gait_objs = list(GAITS.values())
    else:
        if isinstance(gaits, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            gaits, Iterable
        ):
            raise TypeError(
                f"gaits must be a sequence of gait names or Gait instances, got {_safe_repr(gaits)}"
            )
        gait_seq = list(gaits)
        if not gait_seq:
            raise ValueError("gaits must not be empty")
        gait_objs = [_resolve_gait(g) for g in gait_seq]
    servo = design.servo
    bat = design.battery
    findings: list[Finding] = []
    budget: dict[str, float] = {}

    def add(check: str, subject: str, severity: str, message: str,
            value: float | None = None, limit: float | None = None, unit: str = "") -> None:
        findings.append(Finding(check, subject, severity, message, value, limit, unit))

    # Every leg on exactly one rail (two regulators on one servo bus back-feed each other).
    counts = dict.fromkeys(LEG_ORDER, 0)
    unknown: list[str] = []
    for rail in design.rails:
        for leg in rail.legs:
            if leg in counts:
                counts[leg] += 1
            else:
                unknown.append(f"{rail.name}:{leg}")
    missing = [n for n, c in counts.items() if c == 0]
    doubled = [n for n, c in counts.items() if c > 1]
    if unknown or missing or doubled:
        add("power.coverage", "servo rails", "FAIL",
            f"unpowered legs {missing or '-'}, legs on two rails {doubled or '-'}, "
            f"unknown legs {unknown or '-'}")
    else:
        add("power.coverage", "servo rails", "PASS",
            f"all {len(LEG_ORDER)} legs ({3 * len(LEG_ORDER)} servos) on exactly one rail")

    if not any(r.feeds_logic for r in design.rails):
        add("logic.rail", "logic supply", "FAIL",
            "no rail feeds logic (feeds_logic=True): controller and PCA9685 VCC are unpowered")

    events = [ev for g in gait_objs for ev in _start_events(g)]

    def rail_burst(rail: Rail, starting: frozenset[str]) -> float:
        n = rail.servo_count
        n_start = 3 * len(set(rail.legs) & starting)
        return n_start * servo.stall_a + (n - n_start) * servo.run_peak_a + rail.logic_load_a

    bursts_by_event = [[rail_burst(r, ev) for r in design.rails] for ev in events]
    per_rail: list[dict[str, float]] = []

    for idx, rail in enumerate(design.rails):
        n = rail.servo_count
        idle = n * servo.idle_a + rail.logic_load_a
        standing = n * servo.hold_a + rail.logic_load_a
        cont = n * servo.run_avg_a + rail.logic_load_a
        burst = max((ev[idx] for ev in bursts_by_event), default=cont)
        group = max(1, min(design.startup_group_servos, n)) if n else 0
        startup = group * servo.stall_a + (n - group) * servo.hold_a + rail.logic_load_a
        all_stall = n * servo.stall_a + rail.logic_load_a
        row = {
            "idle": idle,
            "standing": standing,
            "continuous": cont,
            "burst": burst,
            "startup": startup,
            "all_stall": all_stall,
        }
        per_rail.append(row)
        for col in BUDGET_COLUMNS:
            budget[f"{rail.name}.{col}_a"] = row[col]

        if n:
            ok_v = servo.min_v <= rail.voltage_v <= servo.max_v
            if rail.voltage_v > servo.max_v:
                note_v = " (a 2S LiPo is 8.4 V full: regulate it, never wire direct)"
            elif rail.voltage_v < servo.min_v:
                note_v = " (below minimum servo voltage: erratic torque and brownouts)"
            else:
                note_v = ""
            add("rail.voltage", rail.name, "PASS" if ok_v else "FAIL",
                f"{rail.voltage_v:.2f} V {'within' if ok_v else 'OUTSIDE'} {servo.name} "
                f"{servo.min_v:g}-{servo.max_v:g} V window{note_v}",
                rail.voltage_v, servo.max_v if rail.voltage_v >= servo.min_v else servo.min_v, "V")

        if rail.feeds_logic:
            ok_lv = LOGIC_MIN_V <= rail.voltage_v <= LOGIC_MAX_V
            add("logic.voltage", rail.name, "PASS" if ok_lv else "FAIL",
                f"{rail.voltage_v:.2f} V {'within' if ok_lv else 'OUTSIDE'} "
                f"{LOGIC_MIN_V:g}-{LOGIC_MAX_V:g} V logic window (Uno 5V pin / PCA9685 VCC)"
                + ("" if ok_lv else ": over/under-voltage damages or resets MCU/PCA9685"),
                rail.voltage_v, LOGIC_MAX_V if rail.voltage_v >= LOGIC_MIN_V else LOGIC_MIN_V, "V")

        if rail.max_input_v is not None:
            exact_full_v = Decimal(bat.cells) * Decimal(str(bat.full_cell_v))
            exact_max_in = Decimal(str(rail.max_input_v))
            ok_in = exact_full_v <= exact_max_in
            rail_source = _plain_str(rail.source)
            add("rail.input_voltage", _plain_str(rail.name), "PASS" if ok_in else "FAIL",
                f"full pack {bat.full_v:.2f} V {'within' if ok_in else 'EXCEEDS'} "
                f"{rail.max_input_v:g} V max regulator input ({rail_source})",
                bat.full_v, rail.max_input_v, "V")

        if n:
            sev = "FAIL" if standing > rail.continuous_a else "PASS"
            add("rail.standing", _plain_str(rail.name), sev,
                f"idle {idle:.2f} A (powered, unloaded), standing {standing:.2f} A (holding the "
                f"body; {servo.hold_a:g} A/servo is an ASSUMPTION) vs {rail.continuous_a:.2f} A "
                "continuous" + (": it cannot even stand" if sev == "FAIL" else ""),
                standing, rail.continuous_a, "A")

        ratio = cont / rail.continuous_a if rail.continuous_a > 0 else math.inf
        sev = "FAIL" if ratio > 1.0 else "WARN" if ratio > RAIL_CONTINUOUS_WARN_FRACTION else "PASS"
        add("rail.continuous", _plain_str(rail.name), sev,
            f"walking load {cont:.2f} A vs {rail.continuous_a:.2f} A continuous "
            f"({ratio:.0%}) from {_plain_str(rail.source)}", cont, rail.continuous_a, "A")

        if n:
            sev = "FAIL" if burst > rail.burst_a else "PASS"
            add("rail.burst", rail.name, sev,
                f"walking burst {burst:.2f} A (servos lifting together at near-stall) vs "
                f"{rail.burst_a:.2f} A burst rating"
                + (": brownout -> servo jitter and resets" if sev == "FAIL" else ""),
                burst, rail.burst_a, "A")
            sev = "FAIL" if startup > rail.burst_a else "PASS"
            add("rail.startup", rail.name, sev,
                f"power-up surge {startup:.2f} A attaching {group} servo(s) at a time vs "
                f"{rail.burst_a:.2f} A burst"
                + (": stagger servo attach in firmware" if sev == "FAIL" else ""),
                startup, rail.burst_a, "A")
            sev = "WARN" if all_stall > rail.burst_a else "PASS"
            add("rail.all_stall", rail.name, sev,
                f"fault case, all {n} servos stalled: {all_stall:.2f} A vs {rail.burst_a:.2f} A "
                "burst (jammed legs/power-on slam; needs fuse + stall watchdog)",
                all_stall, rail.burst_a, "A")

        r_loop = 2.0 * rail.wire_one_way_m * awg_resistance_ohm_per_m(rail.wire_awg)
        peak_wire_a = max(burst, startup)
        drop_burst, drop_startup, drop_cont = burst * r_loop, startup * r_loop, cont * r_loop
        drop_peak = peak_wire_a * r_loop
        v_at_load = rail.voltage_v - drop_peak
        servo_brown = bool(n) and v_at_load < servo.min_v
        logic_brown = rail.feeds_logic and v_at_load < LOGIC_MIN_V
        brown = servo_brown or logic_brown
        if brown or drop_peak > WIRE_DROP_FAIL_FRACTION * rail.voltage_v:
            sev = "FAIL"
        elif drop_cont > WIRE_DROP_WARN_FRACTION * rail.voltage_v:
            sev = "WARN"
        else:
            sev = "PASS"
        if logic_brown and servo_brown:
            brown_note = f" (brownout: below {LOGIC_MIN_V:g} V logic / {servo.min_v:g} V servo min)"
        elif logic_brown:
            brown_note = f" (brownout: below {LOGIC_MIN_V:g} V logic min)"
        elif servo_brown:
            brown_note = f" (brownout: below {servo.min_v:g} V servo min)"
        else:
            brown_note = ""
        add("wire.drop", rail.name, sev,
            f"{rail.wire_awg} AWG x {rail.wire_one_way_m:g} m (loop {r_loop * 1000:.1f} mOhm): "
            f"{drop_burst:.3f} V at burst ({drop_burst / rail.voltage_v:.1%}), "
            f"{drop_startup:.3f} V at startup ({drop_startup / rail.voltage_v:.1%}), "
            f"{drop_cont:.3f} V continuous; {v_at_load:.2f} V at the load{brown_note}",
            drop_peak, WIRE_DROP_FAIL_FRACTION * rail.voltage_v, "V")

        amp = chassis_ampacity_a(rail.wire_awg)
        sev = "FAIL" if cont > amp else "WARN" if peak_wire_a > amp else "PASS"
        add("wire.ampacity", rail.name, sev,
            f"{rail.wire_awg} AWG chassis rating {amp:g} A vs {cont:.2f} A continuous / "
            f"{burst:.2f} A burst / {startup:.2f} A startup", cont, amp, "A")

        if rail.feeds_logic and n:
            add("logic.isolation", rail.name, "WARN",
                "microcontroller shares a servo rail: servo surges can brown it out and reset "
                "it mid-step; feed logic from its own regulator and share ground only")

    # Battery side: regulator input current at nominal pack voltage and efficiency.
    eff_v = design.regulator_efficiency * design.battery.nominal_v
    for col in BUDGET_COLUMNS:
        if col == "burst":
            power = max(
                (sum(r.voltage_v * ev[i] for i, r in enumerate(design.rails)) for ev in bursts_by_event),
                default=sum(r.voltage_v * per_rail[i]["continuous"] for i, r in enumerate(design.rails)),
            )
        else:
            power = sum(r.voltage_v * per_rail[i][col] for i, r in enumerate(design.rails))
        budget[f"battery.{col}_a"] = power / eff_v
    i_cont = budget["battery.continuous_a"]
    i_burst = budget["battery.burst_a"]
    i_startup = budget["battery.startup_a"]
    peak = max(i_burst, i_startup)
    add("battery.c_rating", f"{bat.cells}S {bat.capacity_mah:g} mAh {bat.c_rating:g}C",
        "FAIL" if peak > bat.max_current_a else "PASS",
        f"peak draw {peak:.1f} A vs {bat.max_current_a:.1f} A "
        f"({bat.c_rating:g}C derated x{bat.c_derate:g})", peak, bat.max_current_a, "A")

    full_dec = Decimal(bat.cells) * Decimal(str(bat.full_cell_v))
    nom_dec = Decimal(bat.cells) * Decimal(str(bat.nominal_cell_v))
    cutoff_dec = Decimal(bat.cells) * Decimal(str(bat.loaded_cutoff_cell_v))
    need_dec = Decimal(0)
    if design.rails:
        max_rail_v = max(r.voltage_v for r in design.rails)
        need_dec = Decimal(str(max_rail_v)) + Decimal(str(design.regulator_dropout_v))
        need = float(need_dec)
        if full_dec < need_dec:
            add("battery.headroom", f"{bat.cells}S pack", "FAIL",
                f"full pack {bat.full_v:.2f} V < {need:.2f} V needed "
                f"(rail + {design.regulator_dropout_v:g} V regulator dropout): "
                "pack cannot regulate rail even fully charged",
                bat.full_v, need, "V")
        elif nom_dec < need_dec:
            add("battery.headroom", f"{bat.cells}S pack", "FAIL",
                f"nominal pack {bat.nominal_v:.2f} V < {need:.2f} V needed "
                f"(rail + {design.regulator_dropout_v:g} V regulator dropout): "
                "regulator is already in dropout at nominal state of charge",
                bat.nominal_v, need, "V")
        else:
            ok = cutoff_dec >= need_dec
            add("battery.headroom", f"{bat.cells}S pack", "PASS" if ok else "WARN",
                f"loaded cutoff {bat.cutoff_v:.2f} V vs {need:.2f} V needed "
                f"(rail + {design.regulator_dropout_v:g} V regulator dropout)"
                + ("" if ok else ": rails sag below setpoint near empty"),
                bat.cutoff_v, need, "V")

    runtime_min = (bat.capacity_mah / 1000.0 * bat.usable_fraction / i_cont * 60.0
                   if i_cont > 0 else math.inf)
    budget["battery.runtime_min"] = runtime_min
    add("battery.runtime", f"{bat.cells}S pack", "PASS",
        f"~{runtime_min:.0f} min walking at {i_cont:.1f} A "
        f"({bat.usable_fraction:.0%} of {bat.capacity_mah:g} mAh; estimate, not measured)",
        runtime_min, None, "min")

    amp_main = chassis_ampacity_a(design.main_feed_awg)
    sev = "FAIL" if i_cont > amp_main else "WARN" if peak > amp_main else "PASS"
    add("main.ampacity", f"{design.main_feed_awg} AWG main feed", sev,
        f"chassis rating {amp_main:g} A vs {i_cont:.1f} A continuous / {peak:.1f} A peak",
        i_cont, amp_main, "A")
    r_main = 2.0 * design.main_feed_one_way_m * awg_resistance_ohm_per_m(design.main_feed_awg)
    drop_main_cont = i_cont * r_main
    drop_main_peak = peak * r_main
    need_v = float(need_dec) if design.rails else 0.0
    drop_peak_dec = Decimal(str(drop_main_peak))
    v_reg_nom_dec = nom_dec - drop_peak_dec
    v_reg_cutoff_dec = cutoff_dec - drop_peak_dec
    v_reg_nom = float(v_reg_nom_dec)
    v_reg_cutoff = float(v_reg_cutoff_dec)
    reg_brown_nom = bool(design.rails) and (v_reg_nom_dec < need_dec)
    reg_sag_cutoff = bool(design.rails) and (cutoff_dec >= need_dec) and (v_reg_cutoff_dec < need_dec)
    if reg_brown_nom or drop_main_peak > WIRE_DROP_FAIL_FRACTION * bat.nominal_v:
        sev = "FAIL"
    elif reg_sag_cutoff or drop_main_cont > WIRE_DROP_WARN_FRACTION * bat.nominal_v:
        sev = "WARN"
    else:
        sev = "PASS"
    if reg_brown_nom:
        main_note = f" (brownout: below {need_v:.2f} V regulator min at nominal pack)"
    elif reg_sag_cutoff:
        main_note = f" (regulator sags below {need_v:.2f} V min near cutoff)"
    else:
        main_note = ""
    add("main.drop", f"{design.main_feed_awg} AWG main feed", sev,
        f"{design.main_feed_awg} AWG x {design.main_feed_one_way_m:g} m (loop {r_main * 1000:.1f} mOhm): "
        f"{drop_main_peak:.3f} V at peak ({drop_main_peak / bat.nominal_v:.1%}), "
        f"{drop_main_cont:.3f} V continuous ({drop_main_cont / bat.nominal_v:.1%}); "
        f"{v_reg_nom:.2f} V at regulator input ({v_reg_cutoff:.2f} V at cutoff){main_note}",
        drop_main_peak, WIRE_DROP_FAIL_FRACTION * bat.nominal_v, "V")

    fuse = design.main_fuse_a
    if fuse is None:
        add("main.fuse", "main fuse", "WARN",
            "no main fuse: a pinched harness or stalled leg pair can cook wiring or the pack")
    elif fuse < FUSE_HEADROOM * i_cont:
        add("main.fuse", "main fuse", "FAIL",
            f"{fuse:g} A fuse < {FUSE_HEADROOM:g} x {i_cont:.1f} A continuous: nuisance trips",
            fuse, FUSE_HEADROOM * i_cont, "A")
    elif fuse > amp_main:
        add("main.fuse", "main fuse", "FAIL",
            f"{fuse:g} A fuse above the {amp_main:g} A main-feed rating: wire not protected",
            fuse, amp_main, "A")
    else:
        add("main.fuse", "main fuse", "PASS",
            f"{fuse:g} A: above {FUSE_HEADROOM:g} x continuous ({FUSE_HEADROOM * i_cont:.1f} A), "
            f"below the {amp_main:g} A feed rating", fuse, amp_main, "A")

    # Microcontroller pins.
    mcu = design.mcu
    total = 0.0
    for load in design.gpio:
        current = load.current()
        total += current
        if current > mcu.pin_abs_max_a:
            sev, note = "FAIL", f" and the {mcu.pin_abs_max_a * 1000:g} mA ABSOLUTE MAX"
        elif current > mcu.pin_recommended_a:
            sev, note = "FAIL", ""
        else:
            sev, note = "PASS", ""
        add("gpio.pin", f"{load.pin} ({load.description})", sev,
            f"{current * 1000:.1f} mA vs {mcu.pin_recommended_a * 1000:g} mA recommended{note} "
            f"on {mcu.name}"
            + ("; drive it through a transistor/MOSFET" if sev == "FAIL" else ""),
            current, mcu.pin_recommended_a, "A")
    budget["gpio.total_a"] = total
    add("gpio.total", mcu.name, "FAIL" if total > mcu.package_max_a else "PASS",
        f"{total * 1000:.1f} mA total pin current vs {mcu.package_max_a * 1000:g} mA package limit",
        total, mcu.package_max_a, "A")

    return PreflightReport(
        design=_plain_str(design.name),
        gaits=tuple(_plain_str(g.name) for g in gait_objs),
        findings=tuple(findings),
        budget=budget,
    )


def format_preflight(report: PreflightReport) -> str:
    width = max(len(f.check) for f in report.findings)
    design_label = _plain_str(report.design)
    gait_labels = ", ".join(_plain_str(g) for g in report.gaits)
    lines = [
        (
            f"BenchTwin-style electrical pre-flight: design '{design_label}' "
            f"(18x MG996R; burst case over gait(s): {gait_labels})"
        ),
        "  Currents are MG996R spec-sheet figures or labeled assumptions, not measurements.",
    ]
    for f in report.findings:
        lines.append(f"  {f.severity:<4}  {f.check:<{width}}  {f.subject}: {f.message}")
    rows = report.budget_rows()
    name_w = max(len("current budget (A)"), *(len(s) for s, _ in rows))
    heads = ("idle", "standing", "walking", "burst", "start-up", "all-stall")
    lines.append("  " + "current budget (A)".ljust(name_w) + "".join(f"{h:>10}" for h in heads))
    for subject, values in rows:
        lines.append("  " + subject.ljust(name_w) + "".join(f"{v:>10.2f}" for v in values))
    lines.append(
        f"  Result: {report.count('FAIL')} FAIL, {report.count('WARN')} WARN, "
        f"{report.count('PASS')} PASS"
    )
    return "\n".join(lines)


# --------------------------------------------------------------------------------------
# SVG: top-down support polygons, leg workspaces and margin-vs-phase chart
# --------------------------------------------------------------------------------------

SVG_NS = "http://www.w3.org/2000/svg"
_INK = "#1f2933"
_MUTED = "#52606d"
_GRID = "#cbd2d9"
_WORKSPACE = "#e4ecf5"
_WORKSPACE_EDGE = "#9aa5b1"
_SNAPSHOT = "#9fb3c8"
_LEG = "#334e68"
_OK = "#2f855a"
_BAD = "#c53030"
_FONT = "Helvetica, Arial, sans-serif"


def _num(value: float) -> str:
    text = f"{value:.2f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def _nice_ticks(lo: float, hi: float, target: int = 4) -> list[float]:
    """Axis ticks covering [lo, hi] in 1/2/2.5/5 x 10^k steps."""
    if not hi > lo:
        hi = lo + 1.0
    raw = (hi - lo) / target
    mag = 10.0 ** math.floor(math.log10(raw))
    step = next(m * mag for m in (1.0, 2.0, 2.5, 5.0, 10.0) if m * mag >= raw)
    first = math.floor(lo / step + 1e-9)
    last = math.ceil(hi / step - 1e-9)
    return [k * step for k in range(first, last + 1)]


def _el(parent: ET.Element, tag: str, text: str | None = None, **attrs: Any) -> ET.Element:
    clean = {
        key.rstrip("_").replace("_", "-"): value if isinstance(value, str) else _num(value)
        for key, value in attrs.items()
    }
    node = ET.SubElement(parent, tag, clean)
    if text is not None:
        node.text = text
    return node


def _worst_per_contact_state(report: GaitReport) -> list[PhaseSample]:
    """Lowest-margin sample of every distinct set of grounded feet, in phase order."""
    worst: dict[tuple[str, ...], PhaseSample] = {}
    for s in report.all_samples:
        current = worst.get(s.contacts)
        if (
            current is None
            or s.margin_mm < current.margin_mm - 1e-12
            or (abs(s.margin_mm - current.margin_mm) <= 1e-12 and s.phase < current.phase)
        ):
            worst[s.contacts] = s
    return sorted(worst.values(), key=lambda s: s.phase)


def _stance_runs(report: GaitReport, leg: str) -> list[tuple[float, float]]:
    """Contiguous stance intervals [start, end) of one leg over the sampled cycle."""
    step = 1.0 / report.steps
    runs: list[tuple[float, float]] = []
    start: float | None = None
    for s in report.samples:
        grounded = leg in s.contacts
        if grounded and start is None:
            start = s.phase
        elif not grounded and start is not None:
            runs.append((start, s.phase))
            start = None
    if start is not None:
        runs.append((start, report.samples[-1].phase + step))
    return runs


def render_svg(hexapod: Hexapod, report: GaitReport, required_margin_mm: float = 0.0) -> str:
    """Top-down SVG (front up), margin-vs-phase chart and footfall diagram.

    Plan view: each leg's reachable ground area (real IK with joint limits and singularity
    guards), the stance strokes, the support polygon at the minimum-margin phase (filled),
    the worst polygon of every other contact state (outlines), the CoM with its margin
    circle and walking direction, and the legs posed at the minimum-margin phase.
    Deterministic output (no timestamps), so committed copies can be checked for drift.
    """
    req = _to_float_or_inf(required_margin_mm, name="required_margin_mm")
    z_ground = -hexapod.stance_height
    workspaces = {leg.name: ground_workspace(leg, z_ground) for leg in hexapod.legs}
    best = report.min_sample
    ok = report.passed(req)
    state = _OK if ok else _BAD
    half_l, half_w = hexapod.body_length / 2.0, hexapod.body_width / 2.0
    body = [(half_l, half_w), (half_l, -half_w), (-half_l, -half_w), (-half_l, half_w)]

    pts: list[tuple[float, float]] = list(body)
    for poly in workspaces.values():
        pts.extend(poly)
    for s in report.all_samples:
        pts.extend((p.x, p.y) for p in s.feet.values())
    pad = 16.0
    u_min = min(-p[1] for p in pts) - pad
    u_max = max(-p[1] for p in pts) + pad
    v_min = min(-p[0] for p in pts) - pad
    v_max = max(-p[0] for p in pts) + pad
    width, side, top = 820.0, 20.0, 92.0
    u_span = u_max - u_min
    v_span = v_max - v_min
    if not (math.isfinite(u_span) and u_span > 0.0 and math.isfinite(v_span) and v_span > 0.0):
        raise ValueError("gait geometry coordinates exceed finite SVG bounds")
    scale = (width - 2.0 * side) / u_span
    if not (math.isfinite(scale) and scale > 0.0):
        raise ValueError("gait geometry scale exceeds finite SVG bounds")
    plan_bottom = top + (v_max - v_min) * scale
    legend_y = plan_bottom + 22.0
    chart_top = legend_y + 3 * 16.0 + 34.0
    chart_h = 130.0
    feet_top = chart_top + chart_h + 64.0
    row_h = 14.0
    height = feet_top + row_h * len(hexapod.legs) + 44.0

    def px(x: float, y: float) -> tuple[float, float]:
        return side + (-y - u_min) * scale, top + (-x - v_min) * scale

    def points(seq: Iterable[Sequence[float]]) -> str:
        out = []
        for p in seq:
            sx, sy = px(p[0], p[1])
            out.append(f"{_num(sx)},{_num(sy)}")
        return " ".join(out)

    leg0 = hexapod.legs[0]
    root = ET.Element(
        "svg",
        {
            "xmlns": SVG_NS,
            "width": _num(width),
            "height": _num(height),
            "viewBox": f"0 0 {_num(width)} {_num(height)}",
            "font-family": _FONT,
        },
    )
    _el(root, "title", f"Hexapod {report.gait} gait: support polygons, leg workspaces, margin")
    _el(root, "rect", x=0, y=0, width=width, height=height, fill="#ffffff")
    _el(root, "text", f"Hexapod {report.gait} gait: support polygons and leg workspaces "
        "(top view, front up)", x=side, y=26, font_size=16, font_weight="bold", fill=_INK)
    _el(root, "text",
        f"Body {hexapod.body_length:g} x {hexapod.body_width:g} mm; coxa/femur/tibia "
        f"{leg0.coxa:g}/{leg0.femur:g}/{leg0.tibia:g} mm; stance height "
        f"{hexapod.stance_height:g} mm; stride {report.stride_mm:g} mm; duty factor "
        f"{report.duty_factor:.3f}; {report.steps} phase steps",
        x=side, y=48, font_size=12, fill=_MUTED)
    if ok:
        verdict = "CoM strictly inside the support polygon at every step"
    else:
        reasons: list[str] = []
        if report.failures:
            first_fail = report.failures[0]
            phi_part = first_fail.split(":", 1)[0] if first_fail.startswith("phi=") else "cycle"
            reasons.append(f"IK fails at {phi_part} ({len(report.failures)} target failure(s))")
        unstable_com = not math.isfinite(report.min_margin_mm) or report.min_margin_mm <= 0.0
        if unstable_com:
            reasons.append("CoM leaves the support polygon: not statically stable")
        if not math.isfinite(req):
            reasons.append(f"required stability margin ({req:g} mm) is not finite")
        elif not unstable_com and req > 0.0 and report.min_margin_mm <= req:
            margin_str = (
                f"{report.min_margin_mm:g}"
                if round(report.min_margin_mm, 1) == round(req, 1)
                else f"{report.min_margin_mm:.1f}"
            )
            reasons.append(f"margin {margin_str} mm does not exceed required {req:g} mm")
        if report.torque_status() == "FAIL":
            femur_frac = report.peak_torque("femur")[2]
            tibia_frac = report.peak_torque("tibia")[2]
            worst_pct = max(femur_frac, tibia_frac) * 100.0
            reasons.append(f"servo torque over limit ({worst_pct:.0f}% stall)")
        verdict = "; ".join(reasons) if reasons else "gait check failed"
    _el(root, "text",
        f"Minimum static stability margin {best.margin_mm:.1f} mm at phi = {best.phase:.3f} "
        f"(grounded {', '.join(best.contacts)}); {verdict}",
        x=side, y=70, font_size=12, fill=state)

    plan = _el(root, "g", id="plan")
    for name, poly in workspaces.items():
        if len(poly) >= 3:
            _el(plan, "polygon", points=points(poly), fill=_WORKSPACE, id=f"workspace-{name}")
    for poly in workspaces.values():
        if len(poly) >= 3:
            _el(plan, "polygon", points=points(poly), fill="none", stroke=_WORKSPACE_EDGE,
                stroke_width=0.8, stroke_dasharray="4 3")
    heading_rad = _deg_to_rad(report.heading_deg)
    hx, hy = math.cos(heading_rad), math.sin(heading_rad)
    for leg in hexapod.legs:
        n = hexapod.neutral_foot(leg)
        a = (n.x + hx * report.stride_mm / 2.0, n.y + hy * report.stride_mm / 2.0)
        b = (n.x - hx * report.stride_mm / 2.0, n.y - hy * report.stride_mm / 2.0)
        (ax, ay), (bx, by) = px(*a), px(*b)
        _el(plan, "line", x1=ax, y1=ay, x2=bx, y2=by, stroke=_SNAPSHOT, stroke_width=6,
            stroke_linecap="round")
    for s in _worst_per_contact_state(report):
        if len(s.hull) >= 3 and s.contacts != best.contacts:
            _el(plan, "polygon", points=points(s.hull), fill="none", stroke=_SNAPSHOT,
                stroke_width=1.2)
    _el(plan, "polygon", points=points(body), fill="#f5f7fa", fill_opacity="0.9", stroke=_INK,
        stroke_width=1.5, id="body")
    fx, fy = px(half_l, 0.0)
    _el(plan, "text", "front", x=fx, y=fy + 16, font_size=11, fill=_MUTED, text_anchor="middle")
    if len(best.hull) >= 3:
        _el(plan, "polygon", points=points(best.hull), fill=state, fill_opacity="0.14",
            stroke=state, stroke_width=2, id="support-min")
    for leg in hexapod.legs:
        if leg.name in best.angles:
            chain = joint_positions(leg, best.angles[leg.name])
            _el(plan, "polyline", points=points((p.x, p.y) for p in chain), fill="none",
                stroke=_LEG, stroke_width=2.5, stroke_linejoin="round")
        foot = best.feet[leg.name]
        cx, cy = px(foot.x, foot.y)
        grounded = leg.name in best.contacts
        _el(plan, "circle", cx=cx, cy=cy, r=5, fill=state if grounded else "#ffffff",
            stroke=state if grounded else _LEG, stroke_width=1.5)
        mx, my = px(leg.mount_x, leg.mount_y)
        _el(plan, "circle", cx=mx, cy=my, r=3, fill=_LEG)
        reach = hexapod.neutral_radius + 0.55 * (leg.coxa + leg.max_reach - hexapod.neutral_radius)
        lx, ly = px(leg.mount_x + reach * math.cos(leg.yaw), leg.mount_y + reach * math.sin(leg.yaw))
        _el(plan, "text", leg.name, x=lx, y=ly + 4, font_size=12, font_weight="bold",
            fill=_MUTED, text_anchor="middle")
    comx, comy = px(*report.com_xy)
    if math.isfinite(best.margin_mm) and best.margin_mm > 0:
        _el(plan, "circle", cx=comx, cy=comy, r=best.margin_mm * scale, fill="none",
            stroke=state, stroke_width=1.2, stroke_dasharray="5 4")
    _el(plan, "path", d=f"M{_num(comx - 6)},{_num(comy)} h12 M{_num(comx)},{_num(comy - 6)} v12",
        stroke=_INK, stroke_width=1.5)
    _el(plan, "text", "CoM", x=comx + 8, y=comy + 15, font_size=11, fill=_INK)
    (sx0, sy0) = px(report.com_xy[0] + 12.0 * hx, report.com_xy[1] + 12.0 * hy)
    (sx1, sy1) = px(report.com_xy[0] + 48.0 * hx, report.com_xy[1] + 48.0 * hy)
    length = math.hypot(sx1 - sx0, sy1 - sy0)
    if not (math.isfinite(length) and length > 1e-9):
        raise ValueError("gait geometry scale collapsed below representable SVG resolution")
    dx, dy = (sx1 - sx0) / length, (sy1 - sy0) / length
    _el(plan, "line", x1=sx0, y1=sy0, x2=sx1 - 8 * dx, y2=sy1 - 8 * dy, stroke=_INK,
        stroke_width=1.5)
    head = [(sx1, sy1), (sx1 - 9 * dx - 4.5 * dy, sy1 - 9 * dy + 4.5 * dx),
            (sx1 - 9 * dx + 4.5 * dy, sy1 - 9 * dy - 4.5 * dx)]
    _el(plan, "polygon", points=" ".join(f"{_num(x)},{_num(y)}" for x, y in head), fill=_INK)
    _el(plan, "text", "walk", x=sx1 + 8, y=sy1 + 4, font_size=11, fill=_INK)

    legend = (
        (
            "Shaded areas: ground positions each foot can reach (real IK, joint limits, "
            "singularity guards). Gray bars: stance strokes."
        ),
        (
            "Filled polygon: support polygon at the minimum-margin phase. Outlines: worst "
            "support polygon of each other contact state."
        ),
        (
            "Dashed circle: minimum static margin around the CoM. Legs posed at that phase; "
            "filled feet grounded, hollow feet swinging."
        ),
    )
    for i, line in enumerate(legend):
        _el(root, "text", line, x=side, y=legend_y + 16 * i, font_size=11, fill=_MUTED)

    chart = _el(root, "g", id="margin-chart")
    x0, x1 = side + 46.0, width - side
    y0, y1 = chart_top, chart_top + chart_h
    finite = [s.margin_mm for s in report.all_samples if math.isfinite(s.margin_mm)]
    ticks = _nice_ticks(min(0.0, min(finite, default=0.0)), max(0.0, max(finite, default=1.0)))
    lo, hi = ticks[0], ticks[-1]

    def cpx(phase: float, margin: float) -> tuple[float, float]:
        m = margin if math.isfinite(margin) else lo
        return x0 + (x1 - x0) * phase, y1 - (y1 - y0) * (m - lo) / (hi - lo)

    _el(chart, "text", "Static stability margin vs gait phase phi (mm)", x=side, y=y0 - 12,
        font_size=12, font_weight="bold", fill=_INK)
    _el(chart, "rect", x=x0, y=y0, width=x1 - x0, height=y1 - y0, fill="none", stroke=_GRID)
    for tick in ticks:
        _, ty = cpx(0.0, tick)
        _el(chart, "line", x1=x0, y1=ty, x2=x1, y2=ty, stroke=_GRID, stroke_width=0.8)
        _el(chart, "text", f"{tick:g}", x=x0 - 6, y=ty + 4, font_size=10, fill=_MUTED,
            text_anchor="end")
    for tick in (0.0, 0.25, 0.5, 0.75, 1.0):
        tx, _ = cpx(tick, lo)
        _el(chart, "text", f"{tick:g}", x=tx, y=y1 + 16, font_size=10, fill=_MUTED,
            text_anchor="middle")
    if lo < 0.0 <= hi:
        _, zy = cpx(0.0, 0.0)
        _el(chart, "line", x1=x0, y1=zy, x2=x1, y2=zy, stroke=_BAD, stroke_width=1)
    ordered_samples = sorted(
        report.all_samples,
        key=lambda s: (s.phase, 0 if s.left_limit else 1),
    )
    series: list[tuple[float, float]] = []
    for s in ordered_samples:
        if (
            series
            and math.isclose(series[-1][0], s.phase, abs_tol=1e-12)
            and (
                (math.isnan(series[-1][1]) and math.isnan(s.margin_mm))
                or math.isclose(series[-1][1], s.margin_mm, abs_tol=1e-12)
            )
        ):
            continue
        series.append((s.phase, s.margin_mm))
    if not series or series[-1][0] < 1.0 - 1e-12:
        series.append((1.0, report.samples[0].margin_mm))
    _el(chart, "polyline",
        points=" ".join(f"{_num(cpx(p, m)[0])},{_num(cpx(p, m)[1])}" for p, m in series),
        fill="none", stroke=state, stroke_width=2, stroke_linejoin="round")
    bx, by = cpx(best.phase, best.margin_mm)
    _el(chart, "circle", cx=bx, cy=by, r=4, fill=state)
    label_y = by + 15 if by + 15 < y1 - 3 else by - 7  # below the minimum: no curve there
    if bx > x1 - 90.0:
        _el(chart, "text", f"min {best.margin_mm:.1f} mm", x=bx - 7, y=label_y, font_size=10,
            fill=state, text_anchor="end")
    else:
        _el(chart, "text", f"min {best.margin_mm:.1f} mm", x=bx + 7, y=label_y, font_size=10,
            fill=state)
    _el(chart, "text", "phase phi", x=(x0 + x1) / 2.0, y=y1 + 30, font_size=10, fill=_MUTED,
        text_anchor="middle")

    feet = _el(root, "g", id="footfall")
    _el(feet, "text", "Footfall diagram (bars: foot grounded)", x=side, y=feet_top - 12,
        font_size=12, font_weight="bold", fill=_INK)
    for row, leg in enumerate(hexapod.legs):
        ry = feet_top + row * row_h
        _el(feet, "text", leg.name, x=x0 - 6, y=ry + row_h - 3, font_size=10, fill=_MUTED,
            text_anchor="end")
        _el(feet, "rect", x=x0, y=ry + 1, width=x1 - x0, height=row_h - 2, fill="#f0f4f8")
        for start, end in _stance_runs(report, leg.name):
            sx_, _ = cpx(start, lo)
            ex_, _ = cpx(end, lo)
            _el(feet, "rect", x=sx_, y=ry + 1, width=ex_ - sx_, height=row_h - 2, fill=_LEG)
    bottom = feet_top + row_h * len(hexapod.legs)
    _el(feet, "line", x1=bx, y1=feet_top - 3, x2=bx, y2=bottom + 3, stroke=state,
        stroke_width=1.2, stroke_dasharray="3 3")
    for tick in (0.0, 0.25, 0.5, 0.75, 1.0):
        tx, _ = cpx(tick, lo)
        _el(feet, "text", f"{tick:g}", x=tx, y=bottom + 16, font_size=10, fill=_MUTED,
            text_anchor="middle")

    ET.indent(root, space=" ")
    return '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


# --------------------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="hexapod_sim.py",
        description="18-DOF hexapod kinematics/gait/stability simulator and BenchTwin-style "
        "electrical pre-flight (stdlib only).",
    )
    p.add_argument("--gait", choices=[*GAITS, "all"],
                   help="simulate a gait cycle (default: tripod when nothing else is asked)")
    p.add_argument("--steps", type=_steps_arg, default=DEFAULT_STEPS,
                   help=f"phase steps per cycle (1..{MAX_STEPS})")
    p.add_argument("--stride", type=_non_negative_float_arg, default=DEFAULT_STRIDE_MM,
                   help="stride length, mm (>= 0)")
    p.add_argument("--lift", type=_positive_float_arg, default=DEFAULT_LIFT_MM,
                   help="swing foot lift, mm (> 0)")
    p.add_argument("--heading", type=_finite_float_arg, default=0.0,
                   help="walking direction, deg (0 = fwd)")
    p.add_argument("--mass", type=_positive_float_arg, default=BODY_MASS_KG,
                   help="robot mass, kg (> 0)")
    p.add_argument("--com", type=_finite_float_arg, nargs=2, metavar=("X", "Y"),
                   default=(0.0, 0.0), help="CoM offset from the plate center, mm")
    p.add_argument("--min-margin", type=_non_negative_float_arg, default=0.0,
                   help="required stability margin, mm (>= 0, strictly greater than)")
    p.add_argument("--preflight", action="store_true", help="run the electrical pre-flight")
    p.add_argument("--design", choices=sorted(DESIGNS), default="recommended",
                   help="built-in power design for --preflight / --dump-design")
    p.add_argument("--design-file", type=Path, help="JSON power design (see --dump-design)")
    p.add_argument("--dump-design", action="store_true", help="print the design as JSON")
    p.add_argument("--svg", type=Path, help="write a top-down gait SVG (per gait with --gait all)")
    p.add_argument("--ik", nargs=4, metavar=("LEG", "X", "Y", "Z"),
                   help="solve one foot target (body frame, mm) and exit")
    p.add_argument("--json", action="store_true", help="machine-readable output")
    return p


def _check_json_depth(raw_text: str, max_depth: int = 64) -> None:
    """Iterative pre-scan rejecting excessive JSON nesting before json.loads (Python 3.11-3.14)."""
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
                raise ValueError(f"invalid design JSON: nesting depth exceeds {max_depth}")
        elif ch in "}]" and depth > 0:
            depth -= 1


def _read_bounded_bytes(path: Path, max_bytes: int) -> bytes:
    """Read at most ``max_bytes`` from regular files, pipes, FIFOs, or /dev/stdin."""
    st = path.stat()
    if stat.S_ISREG(st.st_mode) and st.st_size > max_bytes:
        raise ValueError(
            f"invalid design JSON: file size {st.st_size} exceeds {max_bytes} bytes"
        )
    chunks: list[bytes] = []
    total = 0
    with path.open("rb") as handle:
        while total <= max_bytes:
            chunk = handle.read(min(65536, max_bytes + 1 - total))
            if not chunk:
                break
            chunks.append(chunk)
            total += len(chunk)
    if total > max_bytes:
        raise ValueError(f"invalid design JSON: input exceeds {max_bytes} bytes")
    return b"".join(chunks)


def _load_design(args: argparse.Namespace) -> PowerDesign:
    if args.design_file:
        raw_bytes = _read_bounded_bytes(args.design_file, MAX_DESIGN_BYTES)
        text = raw_bytes.decode("utf-8")
        _check_json_depth(text)
        try:
            raw = json.loads(text, parse_constant=_reject_json_constant)
        except RecursionError as exc:
            raise ValueError("invalid design JSON: nesting depth exceeded") from exc
        _check_finite_json_tree(raw)
        return design_from_dict(raw)
    return DESIGNS[args.design]()


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        hexapod = default_hexapod(mass_kg=args.mass, com_offset=tuple(args.com))
    except ValueError as exc:
        parser.error(str(exc))

    if args.ik:
        name = args.ik[0].upper()
        if name not in LEG_ORDER:
            parser.error(f"--ik LEG must be one of {', '.join(LEG_ORDER)}")
        coords: list[float] = []
        for axis, raw_val in zip(("X", "Y", "Z"), args.ik[1:]):
            try:
                val = float(raw_val)
            except ValueError:
                parser.error(f"--ik {axis} must be a finite number, got {raw_val!r}")
            if not math.isfinite(val):
                parser.error(f"--ik {axis} must be finite, got {raw_val!r}")
            coords.append(val)
        target = (coords[0], coords[1], coords[2])
        try:
            sol = inverse_kinematics(hexapod.leg(name), target)
        except KinematicsError as exc:
            print(f"REJECTED ({type(exc).__name__}): {exc}")
            return 1
        c, f, t = sol.degrees()
        det = jacobian_determinant(hexapod.leg(name), sol)
        print(f"{name} -> coxa {c:.3f} deg, femur {f:.3f} deg, tibia {t:.3f} deg "
              f"(det J {det:.0f} mm^3/rad^3)")
        return 0

    try:
        design = _load_design(args) if (args.preflight or args.dump_design) else None
    except (OSError, UnicodeDecodeError, ValueError, ArithmeticError) as exc:
        parser.error(str(exc))
    if args.dump_design and design is not None:
        try:
            print(json.dumps(design_to_dict(design), indent=2, allow_nan=False))
        except ValueError as exc:
            print(f"error serializing design JSON: {exc}", file=sys.stderr)
            return 2
        return 0

    gait_names: list[str] = []
    if args.gait == "all":
        gait_names = list(GAITS)
    elif args.gait:
        gait_names = [args.gait]
    elif not args.preflight or args.svg:
        gait_names = ["tripod"]

    exit_code = 0
    payload: dict[str, Any] = {}
    reports = []
    for name in gait_names:
        try:
            report = simulate_gait(hexapod, name, steps=args.steps, stride_mm=args.stride,
                                   lift_mm=args.lift, heading_deg=args.heading)
        except (ValueError, ArithmeticError) as exc:
            parser.error(str(exc))
        reports.append(report)
        if not report.passed(args.min_margin):
            exit_code = 1
        if args.svg:
            out = args.svg
            try:
                if len(gait_names) > 1:
                    if not args.svg.name or args.svg.is_dir():
                        raise ValueError(f"cannot derive per-gait SVG filename from {args.svg}")
                    out = args.svg.with_name(f"{args.svg.stem}-{name}{args.svg.suffix or '.svg'}")
                out.parent.mkdir(parents=True, exist_ok=True)
                out.write_text(
                    render_svg(hexapod, report, required_margin_mm=args.min_margin),
                    encoding="utf-8",
                )
            except (OSError, ValueError, ArithmeticError) as exc:
                print(f"error writing SVG {out}: {exc}", file=sys.stderr)
                return 2
            if not args.json:
                print(f"wrote {out}")
    if reports:
        payload["gaits"] = {r.gait: r.to_dict(args.min_margin) for r in reports}

    pre = None
    if args.preflight and design is not None:
        try:
            pre = preflight(design, gait_names or None)
        except (ValueError, ArithmeticError) as exc:
            parser.error(str(exc))
        payload["preflight"] = pre.to_dict()
        if pre.failed:
            exit_code = 1

    if args.json:
        try:
            print(json.dumps(payload, indent=2, allow_nan=False))
        except ValueError as exc:
            print(f"error serializing JSON output: {exc}", file=sys.stderr)
            return 2
    else:
        blocks = [format_gait_report(hexapod, r, required_margin_mm=args.min_margin)
                  for r in reports]
        if pre is not None:
            blocks.append(format_preflight(pre))
        print("\n\n".join(blocks))
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
