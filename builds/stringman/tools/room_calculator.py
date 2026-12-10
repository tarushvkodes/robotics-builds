"""Stringman (Neufangled Arpeggio) room calculator.

Stdlib-only engineering tool for the four-line suspended cable robot: where the
anchors and eyelets go, how long to cut the lines, what tension every line
carries anywhere in the room, where the 28 N tension brake makes a hub position
unreachable, how much the gripper can lift near the floor, a printable install
report, and an SVG plan/section drawing.

Frame: origin on the floor in corner A, x along the room length, y along the
width, z up. Motorized anchors sit in opposite corners A (0, 0) and C (L, W);
passive eyelets sit in corners B (L, 0) and D (0, W). Each anchor runs one line
straight to the hub and routes its second line along the shorter wall through
the neighboring eyelet, so exactly one line leaves each corner toward the hub.

Statics: the hub carries W = (gripper + payload) * g. With unit vectors u_i from
the hub toward each line exit, equilibrium is A @ T = [0, 0, W] with
A = [u_A u_B u_C u_D] (3 x 4). For a hub inside the room and strictly below the
anchor plane A has rank 3, so every solution is T(alpha) = T_p + alpha * n,
where T_p is the minimum-norm solution and n the unit nullspace vector (signed
3 x 3 minors). The window T_min <= T_i <= T_limit is an exact interval
[alpha_lo, alpha_hi]. T* minimizes max_i T_i over the taut set T_i >= T_min; the
peak is convex and piecewise linear in alpha, so its minimum sits on an interval
end or on a pairwise breakpoint, and the solver checks every one of them.

Model limits: massless inextensible lines, frictionless eyelets, a point hub,
static loads. Eyelet friction raises the motor-side tension of the two routed
lines by the capstan factor exp(mu * wrap angle), and acceleration and swing add
dynamic load, so static tensions are a lower bound on what the motors feel.

Usage:
    python builds/stringman/tools/room_calculator.py --length 4.27 --width 3.66 \
        --height 2.44 --fan-blade-z 2.20 --report --svg room.svg
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from fractions import Fraction
from pathlib import Path
from xml.sax.saxutils import escape

G = 9.80665  # standard gravity, m/s^2

ANCHOR_DROP_M = 0.13
GRIPPER_ROD_M = 0.50
GRIPPER_MASS_KG = 0.638
TENSION_LIMIT_N = 28.0
MIN_TENSION_N = 1.5
PUBLISHED_FLOOR_PAYLOAD_KG = 2.2
PUBLISHED_SPEED_M_S = 0.4
DIAGONAL_RANGE_M = (3.0, 10.0)
CEILING_RANGE_M = (2.3, 4.0)
ROOM_SIDE_BOUNDS_M = (1.0, 20.0)
ROOM_HEIGHT_BOUNDS_M = (1.5, 6.0)
MAX_GRIPPER_ROD_M = 3.0
MAX_GRIPPER_MASS_KG = 20.0
MAX_PAYLOAD_KG = 100.0
MAX_TENSION_LIMIT_N = 500.0
MAX_SPOOL_RESERVE_M = 50.0
MAX_TIE_OFF_M = 10.0
CUT_INCREMENT_BOUNDS_M = (0.001, 5.0)
RESIDUAL_TOLERANCE_N = 1e-9
PULL_INTERVAL_TOL = 1e-12
MIN_WORKSPACE_HEIGHT_M = 0.05
MIN_NULLSPACE_SCALE = 1e-9
MIN_GRAM_PIVOT_REL = 1e-12
SUPPLY_V = 24.0
AWG30_OHM_PER_M = 0.3386  # annealed copper at 20 C
POWER_LINE_CONDUCTORS = 2  # supply and return, out and back
MAX_POWER_CONDUCTORS = 64
MAX_GRID_COUNT = 500
POWER_LOADS_W = (5.0, 10.0, 15.0)

STATUS_OK = "ok"
STATUS_OVER_LIMIT = "over_limit"
STATUS_SLACK = "slack"
STATUS_UNREACHABLE = "unreachable"
CORNERS = ("A", "B", "C", "D")

Vec3 = tuple[float, float, float]
Quad = tuple[float, float, float, float]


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


def _as_finite_float(value: object) -> float | None:
    """Return a plain finite Python float for real int/float values, or None otherwise."""
    if isinstance(value, bool):
        return None
    if isinstance(value, float):
        try:
            fval = float.__float__(value)
        except TypeError:
            return None
        return fval if math.isfinite(fval) else None
    if isinstance(value, int):
        try:
            fval = float(int.__index__(value))
        except (TypeError, OverflowError):
            return None
        return fval if math.isfinite(fval) else None
    return None


def _require_int_in_range(name: str, value: object, lo: int, hi: int) -> int:
    """Validate and coerce an integer into a plain Python int within [lo, hi]."""
    ival: int | None = None
    if isinstance(value, int) and not isinstance(value, bool):
        try:
            ival = int.__index__(value)
        except TypeError:
            ival = None
    if ival is None or not (lo <= ival <= hi):
        raise ValueError(f"{name} must be an integer in [{lo}, {hi}], got {_safe_repr(value)}")
    return ival


def _floor_mm(value_m: float) -> float:
    """Round a metre height inward downward to 1 mm (0.001 m)."""
    return math.floor(value_m * 1000.0 + 1e-9) / 1000.0


def _ceil_mm(value_m: float) -> float:
    """Round a metre height inward upward to 1 mm (0.001 m)."""
    return math.ceil(value_m * 1000.0 - 1e-9) / 1000.0


# --------------------------------------------------------------------------- inputs


@dataclass(frozen=True)
class RoomSpec:
    """Measured room plus robot parameters. Lengths in metres, masses in kg, forces in N."""

    length_m: float
    width_m: float
    height_m: float
    anchor_drop_m: float = ANCHOR_DROP_M
    ceiling_fan_blade_z_m: float | None = None
    gripper_rod_m: float = GRIPPER_ROD_M
    gripper_mass_kg: float = GRIPPER_MASS_KG
    payload_kg: float = 0.0
    tension_limit_n: float = TENSION_LIMIT_N
    min_tension_n: float = MIN_TENSION_N
    spool_reserve_m: float = 1.0
    tie_off_m: float = 0.30
    cut_increment_m: float = 0.10

    def __post_init__(self) -> None:
        positive = (
            "length_m",
            "width_m",
            "height_m",
            "gripper_rod_m",
            "gripper_mass_kg",
            "tension_limit_n",
            "cut_increment_m",
        )
        for name in positive:
            value = getattr(self, name)
            fval = _as_finite_float(value)
            if fval is None or not (fval > 0.0):
                raise ValueError(f"{name} must be a positive number, got {_safe_repr(value)}")
            object.__setattr__(self, name, fval)
        for name in (
            "anchor_drop_m",
            "payload_kg",
            "min_tension_n",
            "spool_reserve_m",
            "tie_off_m",
        ):
            value = getattr(self, name)
            fval = _as_finite_float(value)
            if fval is None or not (fval >= 0.0):
                raise ValueError(f"{name} must be zero or positive, got {_safe_repr(value)}")
            object.__setattr__(self, name, fval)
        if self.min_tension_n >= self.tension_limit_n:
            raise ValueError("min_tension_n must be below tension_limit_n")
        if not (ROOM_SIDE_BOUNDS_M[0] <= self.length_m <= ROOM_SIDE_BOUNDS_M[1]):
            raise ValueError(
                f"length_m must be between {ROOM_SIDE_BOUNDS_M[0]:g} and {ROOM_SIDE_BOUNDS_M[1]:g} m, "
                f"got {_safe_repr(self.length_m)}"
            )
        if not (ROOM_SIDE_BOUNDS_M[0] <= self.width_m <= ROOM_SIDE_BOUNDS_M[1]):
            raise ValueError(
                f"width_m must be between {ROOM_SIDE_BOUNDS_M[0]:g} and {ROOM_SIDE_BOUNDS_M[1]:g} m, "
                f"got {_safe_repr(self.width_m)}"
            )
        if not (ROOM_HEIGHT_BOUNDS_M[0] <= self.height_m <= ROOM_HEIGHT_BOUNDS_M[1]):
            raise ValueError(
                f"height_m must be between {ROOM_HEIGHT_BOUNDS_M[0]:g} and "
                f"{ROOM_HEIGHT_BOUNDS_M[1]:g} m, got {_safe_repr(self.height_m)}"
            )
        if self.gripper_rod_m > MAX_GRIPPER_ROD_M:
            raise ValueError(
                f"gripper_rod_m must be <= {MAX_GRIPPER_ROD_M:g} m, got {_safe_repr(self.gripper_rod_m)}"
            )
        if self.gripper_mass_kg > MAX_GRIPPER_MASS_KG:
            raise ValueError(
                f"gripper_mass_kg must be <= {MAX_GRIPPER_MASS_KG:g} kg, got {_safe_repr(self.gripper_mass_kg)}"
            )
        if self.payload_kg > MAX_PAYLOAD_KG:
            raise ValueError(
                f"payload_kg must be <= {MAX_PAYLOAD_KG:g} kg, got {_safe_repr(self.payload_kg)}"
            )
        if self.tension_limit_n > MAX_TENSION_LIMIT_N:
            raise ValueError(
                f"tension_limit_n must be <= {MAX_TENSION_LIMIT_N:g} N, got {_safe_repr(self.tension_limit_n)}"
            )
        if self.spool_reserve_m > MAX_SPOOL_RESERVE_M:
            raise ValueError(
                f"spool_reserve_m must be <= {MAX_SPOOL_RESERVE_M:g} m, got {_safe_repr(self.spool_reserve_m)}"
            )
        if self.tie_off_m > MAX_TIE_OFF_M:
            raise ValueError(f"tie_off_m must be <= {MAX_TIE_OFF_M:g} m, got {_safe_repr(self.tie_off_m)}")
        if not (CUT_INCREMENT_BOUNDS_M[0] <= self.cut_increment_m <= CUT_INCREMENT_BOUNDS_M[1]):
            raise ValueError(
                f"cut_increment_m must be between {CUT_INCREMENT_BOUNDS_M[0]:g} and "
                f"{CUT_INCREMENT_BOUNDS_M[1]:g} m, got {_safe_repr(self.cut_increment_m)}"
            )
        if self.anchor_drop_m >= self.height_m:
            raise ValueError("anchor_drop_m must be smaller than the ceiling height")
        blade = self.ceiling_fan_blade_z_m
        if blade is not None:
            blade_f = _as_finite_float(blade)
            if blade_f is None or not (0.0 < blade_f <= self.height_m):
                raise ValueError(
                    "ceiling_fan_blade_z_m must be above the floor and at or below the ceiling"
                )
            object.__setattr__(self, "ceiling_fan_blade_z_m", blade_f)
        if self.anchor_z_m - self.gripper_rod_m < MIN_WORKSPACE_HEIGHT_M - 1e-9:
            raise ValueError(
                f"anchor height {self.anchor_z_m:.2f} m leaves less than "
                f"{MIN_WORKSPACE_HEIGHT_M:g} m clearance above the "
                f"{self.gripper_rod_m:.2f} m gripper rod"
            )

    @property
    def nominal_anchor_z_m(self) -> float:
        """Line exit height from the ceiling rule alone (default 13 cm below the ceiling)."""
        return self.height_m - self.anchor_drop_m

    @property
    def anchor_z_m(self) -> float:
        """Line exit height actually used: never above the ceiling fan blades."""
        z = self.nominal_anchor_z_m
        if self.ceiling_fan_blade_z_m is not None:
            z = min(z, self.ceiling_fan_blade_z_m)
        return z

    @property
    def fan_lowers_anchors(self) -> bool:
        blade = self.ceiling_fan_blade_z_m
        return blade is not None and blade < self.nominal_anchor_z_m

    @property
    def diagonal_m(self) -> float:
        return math.hypot(self.length_m, self.width_m)

    @property
    def floor_reach_z_m(self) -> float:
        """Hub height when the gripper tip touches the floor."""
        return self.gripper_rod_m

    @property
    def weight_n(self) -> float:
        return (self.gripper_mass_kg + self.payload_kg) * G


def site_warnings(spec: RoomSpec) -> tuple[str, ...]:
    """Non-fatal problems with the room or the requested load."""
    warnings: list[str] = []
    lo, hi = DIAGONAL_RANGE_M
    if not lo <= spec.diagonal_m <= hi:
        warnings.append(
            f"Room diagonal {spec.diagonal_m:.2f} m is outside the published {lo:g}-{hi:g} m range."
        )
    lo, hi = CEILING_RANGE_M
    if not lo <= spec.height_m <= hi:
        warnings.append(
            f"Ceiling {spec.height_m:.2f} m is outside the published {lo:g}-{hi:g} m range."
        )
    if spec.fan_lowers_anchors:
        warnings.append(
            f"Ceiling fan blades at {spec.ceiling_fan_blade_z_m:.2f} m: anchors and eyelets lowered "
            f"from {spec.nominal_anchor_z_m:.2f} m to {spec.anchor_z_m:.2f} m so every line stays "
            "at or below blade height."
        )
    if spec.anchor_z_m - spec.floor_reach_z_m < 1.0:
        warnings.append(
            f"Only {spec.anchor_z_m - spec.floor_reach_z_m:.2f} m between floor reach and the "
            "anchor plane; expect a thin workspace."
        )
    if spec.payload_kg > PUBLISHED_FLOOR_PAYLOAD_KG:
        warnings.append(
            f"Payload {spec.payload_kg:.2f} kg is above the published "
            f"{PUBLISHED_FLOOR_PAYLOAD_KG:g} kg near-floor rating."
        )
    if spec.tension_limit_n > TENSION_LIMIT_N:
        warnings.append(
            f"Tension limit {spec.tension_limit_n:g} N is above the Arpeggio {TENSION_LIMIT_N:g} N brake."
        )
    return tuple(warnings)


# --------------------------------------------------------------------------- geometry


@dataclass(frozen=True)
class Mount:
    label: str
    role: str
    x_m: float
    y_m: float
    z_m: float
    below_ceiling_m: float

    @property
    def xyz(self) -> Vec3:
        return (self.x_m, self.y_m, self.z_m)


@dataclass(frozen=True)
class LinePlan:
    name: str
    exit_label: str
    spool_label: str
    wall_run_m: float
    max_working_m: float
    cut_length_m: float

    @property
    def routed(self) -> bool:
        return self.wall_run_m > 0.0


def corner_xy(spec: RoomSpec, label: str) -> tuple[float, float]:
    corners = {
        "A": (0.0, 0.0),
        "B": (spec.length_m, 0.0),
        "C": (spec.length_m, spec.width_m),
        "D": (0.0, spec.width_m),
    }
    return corners[label]


def mounts(spec: RoomSpec) -> tuple[Mount, ...]:
    """Anchors in opposite corners A and C, eyelets in B and D, all at the anchor height."""
    z = spec.anchor_z_m
    below = spec.height_m - z
    roles = {"A": "anchor", "B": "eyelet", "C": "anchor", "D": "eyelet"}
    return tuple(Mount(lbl, roles[lbl], *corner_xy(spec, lbl), z, below) for lbl in CORNERS)


def line_exits(spec: RoomSpec) -> tuple[Vec3, Vec3, Vec3, Vec3]:
    """Point where each line leaves its corner toward the hub, in corner order A, B, C, D."""
    z = spec.anchor_z_m
    a, b, c, d = (corner_xy(spec, lbl) for lbl in CORNERS)
    return ((a[0], a[1], z), (b[0], b[1], z), (c[0], c[1], z), (d[0], d[1], z))


def routing(spec: RoomSpec) -> tuple[tuple[str, str, float], ...]:
    """(exit corner, spool anchor, wall run) per line. Routed lines follow the shorter walls."""
    if spec.width_m <= spec.length_m:
        run = spec.width_m
        return (("A", "A", 0.0), ("B", "C", run), ("C", "C", 0.0), ("D", "A", run))
    run = spec.length_m
    return (("A", "A", 0.0), ("B", "A", run), ("C", "C", 0.0), ("D", "C", run))


def max_working_length_m(spec: RoomSpec, wall_run_m: float) -> float:
    """Spool-to-hub length with the hub at floor reach over the far corner (worst case)."""
    if not isinstance(spec, RoomSpec):
        raise TypeError(f"spec must be a RoomSpec instance, got {_safe_repr(spec)}")
    run_f = _as_finite_float(wall_run_m)
    if run_f is None or run_f < 0.0:
        raise ValueError(f"wall_run_m must be finite and >= 0, got {_safe_repr(wall_run_m)}")
    drop = spec.anchor_z_m - spec.floor_reach_z_m
    return run_f + math.sqrt(spec.diagonal_m**2 + drop**2)


def cut_length_m(spec: RoomSpec, working_m: float) -> float:
    """Working length + dead wraps left on the spool + knots, rounded up to the cut increment."""
    if not isinstance(spec, RoomSpec):
        raise TypeError(f"spec must be a RoomSpec instance, got {_safe_repr(spec)}")
    work_f = _as_finite_float(working_m)
    if work_f is None or work_f < 0.0:
        raise ValueError(f"working_m must be finite and >= 0, got {_safe_repr(working_m)}")
    raw = work_f + spec.spool_reserve_m + spec.tie_off_m
    steps = math.ceil(raw / spec.cut_increment_m - 1e-9)
    return round(steps * spec.cut_increment_m, 6)


def line_plans(spec: RoomSpec) -> tuple[LinePlan, ...]:
    plans = []
    for exit_label, spool, run in routing(spec):
        name = f"{spool}-direct" if run == 0.0 else f"{spool}-via-{exit_label}"
        working = max_working_length_m(spec, run)
        plans.append(LinePlan(name, exit_label, spool, run, working, cut_length_m(spec, working)))
    return tuple(plans)


# --------------------------------------------------------------------------- linear algebra


def _sub(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return sum(x * y for x, y in zip(a, b))


def _require_vec3(name: str, value: object) -> Vec3:
    """Validate an ordered 3-element sequence of finite coordinates (rejecting buffers/range/str/set)."""
    if isinstance(value, (str, bytes, bytearray, memoryview, range)) or not isinstance(
        value, Sequence
    ):
        raise TypeError(f"{name} must be an ordered 3-element sequence, got {_safe_repr(value)}")
    if len(value) != 3:
        raise ValueError(f"{name} must be 3 finite coordinates, got {_safe_repr(value)}")
    vals = [_as_finite_float(c) for c in value]
    if any(v is None for v in vals):
        raise ValueError(f"{name} must be 3 finite coordinates, got {_safe_repr(value)}")
    return (vals[0], vals[1], vals[2])  # type: ignore[return-value]


def _require_exits(exits: object) -> tuple[Vec3, Vec3, Vec3, Vec3]:
    """Validate an ordered 4-element sequence of 3-D line exit coordinates."""
    if isinstance(exits, (str, bytes, bytearray, memoryview, range)) or not isinstance(
        exits, Sequence
    ):
        raise TypeError(f"exits must be an ordered 4-element sequence, got {_safe_repr(exits)}")
    if len(exits) != 4:
        raise ValueError("a Stringman hub hangs from exactly four lines")
    return tuple(_require_vec3(f"exits[{idx}]", pt) for idx, pt in enumerate(exits))  # type: ignore[return-value]


def _norm(v: Sequence[float]) -> float:
    return math.hypot(*v)


def _cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _det3(c0: Sequence[float], c1: Sequence[float], c2: Sequence[float]) -> float:
    """Determinant of the 3 x 3 matrix with columns c0, c1, c2."""
    return _dot(c0, _cross(c1, c2))


def columns_times(columns: Sequence[Sequence[float]], weights: Sequence[float]) -> Vec3:
    """A @ w for A given as a list of 3-vector columns."""
    return (
        sum(w * c[0] for w, c in zip(weights, columns)),
        sum(w * c[1] for w, c in zip(weights, columns)),
        sum(w * c[2] for w, c in zip(weights, columns)),
    )


def _solve3(matrix: Sequence[Sequence[float]], rhs: Sequence[float]) -> list[float]:
    """Gaussian elimination with partial pivoting for a 3 x 3 system."""
    a = [
        [float(matrix[r][0]), float(matrix[r][1]), float(matrix[r][2]), float(rhs[r])]
        for r in range(3)
    ]
    max_abs = max(abs(a[r][c]) for r in range(3) for c in range(3))
    if not math.isfinite(max_abs) or max_abs == 0.0:
        raise ValueError("singular 3 x 3 system: line directions do not span 3-D")
    pivot_tol = MIN_GRAM_PIVOT_REL * max_abs
    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(a[r][col]))
        if not math.isfinite(a[pivot][col]) or abs(a[pivot][col]) <= pivot_tol:
            raise ValueError("singular 3 x 3 system: line directions do not span 3-D")
        a[col], a[pivot] = a[pivot], a[col]
        for r in range(col + 1, 3):
            factor = a[r][col] / a[col][col]
            for k in range(col, 4):
                a[r][k] -= factor * a[col][k]
    x = [0.0, 0.0, 0.0]
    for r in (2, 1, 0):
        x[r] = (a[r][3] - sum(a[r][k] * x[k] for k in range(r + 1, 3))) / a[r][r]
        if not math.isfinite(x[r]):
            raise ValueError("singular 3 x 3 system: non-finite solution")
    return x


def line_directions(hub: Sequence[float], exits: Sequence[Sequence[float]]) -> tuple[Vec3, ...]:
    """Unit vectors from the hub toward each line exit: the columns of A."""
    hub_clean = _require_vec3("hub", hub)
    exits_clean = _require_exits(exits)
    columns = []
    for exit_point in exits_clean:
        d = _sub(exit_point, hub_clean)
        length = _norm(d)
        if length == 0.0 or d[2] <= 0.0:
            raise ValueError("the hub must sit strictly below every line exit")
        columns.append((d[0] / length, d[1] / length, d[2] / length))
    return tuple(columns)


def nullspace_vector(columns: Sequence[Sequence[float]]) -> Quad:
    """Unit n with A @ n = 0 from signed 3 x 3 minors; sign fixed so n[0] > 0."""
    a0, a1, a2, a3 = columns
    raw = (_det3(a1, a2, a3), -_det3(a0, a2, a3), _det3(a0, a1, a3), -_det3(a0, a1, a2))
    scale = _norm(raw)
    if not math.isfinite(scale) or scale < MIN_NULLSPACE_SCALE:
        raise ValueError("degenerate geometry: line directions do not span 3-D")
    if raw[0] < 0.0:
        scale = -scale
    return (raw[0] / scale, raw[1] / scale, raw[2] / scale, raw[3] / scale)


def _check_gram_conditioning(gram: Sequence[Sequence[float]]) -> None:
    """Reject ill-conditioned 3 x 3 symmetric PSD Gram matrices via diagonal-pivoted LDL^T."""
    a = [[float(gram[r][c]) for c in range(3)] for r in range(3)]
    max_diag = max(a[0][0], a[1][1], a[2][2])
    if not math.isfinite(max_diag) or max_diag <= 0.0:
        raise ValueError("singular 3 x 3 system: line directions do not span 3-D")
    piv_tol = MIN_GRAM_PIVOT_REL * max_diag
    for k in range(3):
        pivot = max(range(k, 3), key=lambda r: a[r][r])
        if pivot != k:
            a[k], a[pivot] = a[pivot], a[k]
            for r in range(3):
                a[r][k], a[r][pivot] = a[r][pivot], a[r][k]
        diag = a[k][k]
        if not math.isfinite(diag) or diag <= piv_tol:
            raise ValueError("singular 3 x 3 system: line directions do not span 3-D")
        for r in range(k + 1, 3):
            factor = a[r][k] / diag
            for c in range(k + 1, 3):
                a[r][c] -= factor * a[k][c]


def min_norm_solution(columns: Sequence[Sequence[float]], rhs: Sequence[float]) -> Quad:
    """T_p = A^T (A A^T)^-1 rhs with symmetric Gram conditioning and one step of iterative refinement."""
    gram = [[sum(c[r] * c[k] for c in columns) for k in range(3)] for r in range(3)]
    _check_gram_conditioning(gram)
    y = _solve3(gram, rhs)
    t = [_dot(c, y) for c in columns]
    correction = _solve3(gram, _sub(rhs, columns_times(columns, t)))
    return tuple(ti + _dot(c, correction) for ti, c in zip(t, columns))  # type: ignore[return-value]


def alpha_interval(
    particular: Sequence[float],
    nullspace: Sequence[float],
    min_tension_n: float,
    tension_limit_n: float = math.inf,
) -> tuple[float, float]:
    """Exact [alpha_lo, alpha_hi] with min <= T_p + alpha * n <= limit. Empty when lo > hi."""
    force_scale = max(
        abs(min_tension_n),
        max((abs(t) for t in particular), default=0.0),
    )
    lower_tol = 1e-11 * force_scale
    upper_tol = (
        1e-11 * max(force_scale, abs(tension_limit_n))
        if math.isfinite(tension_limit_n)
        else lower_tol
    )
    lo, hi = -math.inf, math.inf
    for t, n in zip(particular, nullspace):
        if n > 0.0:
            lo = max(lo, (min_tension_n - t) / n)
            hi = min(hi, (tension_limit_n - t) / n)
        elif n < 0.0:
            hi = min(hi, (min_tension_n - t) / n)
            lo = max(lo, (tension_limit_n - t) / n)
        elif not (min_tension_n - lower_tol <= t <= tension_limit_n + upper_tol):
            return (math.inf, -math.inf)
    return (lo, hi)


def minimax_alpha(
    particular: Sequence[float],
    nullspace: Sequence[float],
    lo: float = -math.inf,
    hi: float = math.inf,
) -> float:
    """alpha in [lo, hi] minimizing max_i (T_p,i + alpha * n_i).

    The peak is convex piecewise linear in alpha, so its minimum over an interval
    lies on an interval end or on a breakpoint where two tension lines cross.
    """

    def peak(alpha: float) -> float:
        return max(t + alpha * n for t, n in zip(particular, nullspace))

    candidates = [a for a in (lo, hi) if math.isfinite(a)]
    count = len(particular)
    for i in range(count):
        for j in range(i + 1, count):
            slope_gap = nullspace[i] - nullspace[j]
            if slope_gap != 0.0:
                alpha = (particular[j] - particular[i]) / slope_gap
                if lo <= alpha <= hi:
                    candidates.append(alpha)
    if not candidates:
        raise ValueError("no finite breakpoint: the peak tension is unbounded below")
    return min(candidates, key=peak)


# --------------------------------------------------------------------------- statics


@dataclass(frozen=True)
class StaticsSolution:
    hub: Vec3
    weight_n: float
    directions: tuple[Vec3, ...]
    particular_n: Quad
    nullspace: Quad
    alpha_lo: float
    alpha_hi: float
    alpha_star: float
    tensions_n: Quad
    residual_n: float
    status: str

    @property
    def peak_tension_n(self) -> float:
        return max(self.tensions_n)

    @property
    def feasible(self) -> bool:
        return self.status == STATUS_OK


def solve_statics(
    hub: Sequence[float],
    exits: Sequence[Sequence[float]],
    weight_n: float,
    min_tension_n: float = MIN_TENSION_N,
    tension_limit_n: float = TENSION_LIMIT_N,
) -> StaticsSolution:
    """Exact four-line equilibrium A @ T = [0, 0, W] with the min-max tension distribution.

    status is "ok" when some distribution keeps every line in [min, limit],
    "slack" when no taut distribution stays within [min, limit] but some
    non-negative distribution stays at or below the brake limit (lines pull,
    never push), "over_limit" when every non-negative distribution exceeds the
    brake limit, and "unreachable" when no non-negative distribution exists
    (at least one line would have to push, e.g. outside the exit footprint).
    T* is the min-max solution over the taut set when status is "ok", over the
    non-negative set when non-negative solutions exist, and over all real alpha
    only when even the non-negative set is empty.
    """
    weight_f = _as_finite_float(weight_n)
    if weight_f is None or not (weight_f > 0.0):
        raise ValueError(f"weight_n must be finite and > 0, got {_safe_repr(weight_n)}")
    min_t_f = _as_finite_float(min_tension_n)
    if min_t_f is None or not (min_t_f >= 0.0):
        raise ValueError(f"min_tension_n must be finite and >= 0, got {_safe_repr(min_tension_n)}")
    limit_t_f = _as_finite_float(tension_limit_n)
    if limit_t_f is None or not (limit_t_f > min_t_f):
        raise ValueError(
            f"tension_limit_n must be finite and > min_tension_n, got {_safe_repr(tension_limit_n)}"
        )
    hub_clean = _require_vec3("hub", hub)
    exits_clean = _require_exits(exits)
    columns = line_directions(hub_clean, exits_clean)
    n = nullspace_vector(columns)
    wrench = (0.0, 0.0, weight_f)
    tp = min_norm_solution(columns, wrench)
    taut_lo, taut_hi = alpha_interval(tp, n, min_t_f)
    alpha_lo, alpha_hi = alpha_interval(tp, n, min_t_f, limit_t_f)
    status: str | None = None
    alpha_star = 0.0
    pull_scale = max(weight_f, max(abs(t) for t in tp))
    taut_scale = max(pull_scale, min_t_f)
    taut_interval_tol = PULL_INTERVAL_TOL * taut_scale
    taut_lower_tol = 1e-11 * taut_scale
    taut_limit_tol = max(1e-9 * min(1.0, taut_scale), 1e-11 * max(taut_scale, limit_t_f))
    pull_interval_tol = PULL_INTERVAL_TOL * pull_scale
    pull_lower_tol = 1e-11 * pull_scale
    pull_limit_tol = max(1e-9 * min(1.0, pull_scale), 1e-11 * max(pull_scale, limit_t_f))
    if taut_lo <= taut_hi + taut_interval_tol:
        if taut_lo > taut_hi:
            alpha_taut = 0.5 * (taut_lo + taut_hi)
        else:
            alpha_taut = minimax_alpha(tp, n, taut_lo, taut_hi)
        taut_t = [tp[i] + alpha_taut * n[i] for i in range(4)]
        peak_taut = max(taut_t)
        min_taut = min(taut_t)
        if (
            alpha_lo <= alpha_hi + max(taut_interval_tol, taut_limit_tol)
            and min_taut >= min_t_f - taut_lower_tol
            and peak_taut <= limit_t_f + taut_limit_tol
        ):
            alpha_star = alpha_taut
            status = STATUS_OK
    if status is None:
        pull_lo, pull_hi = alpha_interval(tp, n, 0.0)
        if pull_lo <= pull_hi + pull_interval_tol:
            if pull_lo > pull_hi:
                alpha_star = 0.5 * (pull_lo + pull_hi)
            else:
                alpha_star = minimax_alpha(tp, n, pull_lo, pull_hi)
            raw_t = [tp[i] + alpha_star * n[i] for i in range(4)]
            if min(raw_t) < -pull_lower_tol:
                alpha_star = minimax_alpha(tp, n)
                status = STATUS_UNREACHABLE
            else:
                peak_pull = max(raw_t)
                status = STATUS_OVER_LIMIT if peak_pull > limit_t_f + pull_limit_tol else STATUS_SLACK
        else:
            alpha_star = minimax_alpha(tp, n)
            status = STATUS_UNREACHABLE
    raw_tensions = tuple(tp[i] + alpha_star * n[i] for i in range(4))
    zero_clamp_tol = 1e-11 * pull_scale
    if status != STATUS_UNREACHABLE:
        tensions: Quad = tuple(
            0.0 if -zero_clamp_tol <= t < 0.0 else t for t in raw_tensions
        )  # type: ignore[assignment]
    else:
        tensions = raw_tensions  # type: ignore[assignment]
    if status == STATUS_OK and min(tensions) < min_t_f - taut_lower_tol:
        raise ValueError(
            f"statics postcondition violated: STATUS_OK with min tension {min(tensions):.3e} N < {min_t_f:.3e} N"
        )
    residual = _norm(_sub(columns_times(columns, tensions), wrench))
    res_tol = max(RESIDUAL_TOLERANCE_N * min(1.0, weight_f), 1e-11 * weight_f)
    if (
        not all(math.isfinite(t) for t in tensions)
        or not math.isfinite(residual)
        or residual > res_tol
    ):
        raise ValueError(
            f"ill-conditioned statics geometry: force residual {residual:.3e} N exceeds "
            f"tolerance {res_tol:.3e} N"
        )
    return StaticsSolution(
        hub=hub_clean,
        weight_n=weight_f,
        directions=columns,
        particular_n=tp,
        nullspace=n,
        alpha_lo=alpha_lo,
        alpha_hi=alpha_hi,
        alpha_star=alpha_star,
        tensions_n=tensions,
        residual_n=residual,
        status=status,
    )


def max_supported_weight_n(
    hub: Sequence[float],
    exits: Sequence[Sequence[float]],
    min_tension_n: float = MIN_TENSION_N,
    tension_limit_n: float = TENSION_LIMIT_N,
) -> float | None:
    """Largest hanging weight with every line in [min, limit]; None if no weight works.

    Tensions are T = W * t + alpha * n with t the unit-weight solution, so this is
    a two-variable linear program in (W, alpha). Its optimum is a vertex where two
    constraints are active; every vertex is enumerated and checked exactly.
    """
    min_t_f = _as_finite_float(min_tension_n)
    if min_t_f is None or not (min_t_f >= 0.0):
        raise ValueError(f"min_tension_n must be finite and >= 0, got {_safe_repr(min_tension_n)}")
    limit_t_f = _as_finite_float(tension_limit_n)
    if limit_t_f is None or not (limit_t_f > min_t_f):
        raise ValueError(
            f"tension_limit_n must be finite and > min_tension_n, got {_safe_repr(tension_limit_n)}"
        )
    hub_clean = _require_vec3("hub", hub)
    exits_clean = _require_exits(exits)
    columns = line_directions(hub_clean, exits_clean)
    n = nullspace_vector(columns)
    unit = min_norm_solution(columns, (0.0, 0.0, 1.0))
    constraints: list[tuple[float, float, float, int]] = [(-1.0, 0.0, 0.0, 0)]  # kind 0: W >= 0
    for t, v in zip(unit, n):
        constraints.append((t, v, limit_t_f, 1))  # kind 1: upper bound T_i <= limit
        constraints.append((-t, -v, -min_t_f, 2))  # kind 2: lower bound T_i >= min_t
    best: float | None = None
    best_alpha = 0.0
    for i, (a1, b1, c1, _k1) in enumerate(constraints):
        for a2, b2, c2, _k2 in constraints[i + 1 :]:
            det = a1 * b2 - a2 * b1
            if abs(det) < 1e-12:
                continue
            weight = (c1 * b2 - c2 * b1) / det
            alpha = (a1 * c2 - a2 * c1) / det
            if not (math.isfinite(weight) and math.isfinite(alpha)):
                continue
            t_scale = max(abs(weight), min_t_f, max(abs(weight * t) for t in unit))
            lower_tol = 1e-11 * t_scale
            upper_tol = 1e-11 * max(t_scale, limit_t_f)
            feasible = all(
                a * weight + b * alpha <= c + (upper_tol if kind == 1 else lower_tol)
                for a, b, c, kind in constraints
            )
            if feasible:
                clamped_w = 0.0 if -lower_tol <= weight < 0.0 else weight
                if best is None or clamped_w > best:
                    best = clamped_w
                    best_alpha = alpha
    check_w = best if (best is not None and best > 0.0) else 1.0
    check_t = (
        tuple(best * t + best_alpha * v for t, v in zip(unit, n))
        if (best is not None and best > 0.0)
        else unit
    )
    residual = _norm(_sub(columns_times(columns, check_t), (0.0, 0.0, check_w)))
    res_tol = max(RESIDUAL_TOLERANCE_N * min(1.0, check_w), 1e-11 * check_w)
    if (
        not all(math.isfinite(t) for t in check_t)
        or not math.isfinite(residual)
        or residual > res_tol
    ):
        raise ValueError(
            f"ill-conditioned statics geometry: force residual {residual:.3e} N exceeds "
            f"tolerance {res_tol:.3e} N"
        )
    return best


def solve_hub(
    spec: RoomSpec, x: float, y: float, z: float, payload_kg: float | None = None
) -> StaticsSolution:
    """Statics for a hub at (x, y, z) inside the room, using the spec payload unless overridden."""
    xf = _as_finite_float(x)
    if xf is None:
        raise ValueError(f"x must be a finite number, got {_safe_repr(x)}")
    yf = _as_finite_float(y)
    if yf is None:
        raise ValueError(f"y must be a finite number, got {_safe_repr(y)}")
    zf = _as_finite_float(z)
    if zf is None:
        raise ValueError(f"z must be a finite number, got {_safe_repr(z)}")
    if not (0.0 <= xf <= spec.length_m):
        raise ValueError(f"hub x={_safe_repr(xf)} is outside room bounds [0, {_safe_repr(spec.length_m)}]")
    if not (0.0 <= yf <= spec.width_m):
        raise ValueError(f"hub y={_safe_repr(yf)} is outside room bounds [0, {_safe_repr(spec.width_m)}]")
    if not (0.0 <= zf < spec.anchor_z_m):
        raise ValueError(
            f"hub z={_safe_repr(zf)} is outside valid height [0, {_safe_repr(spec.anchor_z_m)})"
        )
    if payload_kg is None:
        payload = spec.payload_kg
    else:
        payload_f = _as_finite_float(payload_kg)
        if payload_f is None or not (0.0 <= payload_f <= MAX_PAYLOAD_KG):
            raise ValueError(
                f"payload_kg must be a finite number in [0, {MAX_PAYLOAD_KG:g}], got {_safe_repr(payload_kg)}"
            )
        payload = payload_f
    weight = (spec.gripper_mass_kg + payload) * G
    return solve_statics(
        (xf, yf, zf), line_exits(spec), weight, spec.min_tension_n, spec.tension_limit_n
    )


# --------------------------------------------------------------------------- room analysis


@dataclass(frozen=True)
class Sample:
    x_m: float
    y_m: float
    z_m: float
    status: str
    peak_tension_n: float
    residual_n: float


@dataclass(frozen=True)
class Workspace:
    """Hub-position grid: level-major, then y, then x."""

    nx: int
    ny: int
    levels_m: tuple[float, ...]
    samples: tuple[Sample, ...]

    def fraction(self, status: str, level: int | None = None) -> float:
        pool = self.samples if level is None else self.level(level)
        return sum(1 for s in pool if s.status == status) / len(pool)

    def level(self, index: int) -> tuple[Sample, ...]:
        size = self.nx * self.ny
        return self.samples[index * size : (index + 1) * size]

    @property
    def max_residual_n(self) -> float:
        return max(s.residual_n for s in self.samples)


@dataclass(frozen=True)
class Section:
    """Vertical slice y = W/2 for the SVG: nx columns x nz rows of cell-centered samples."""

    nx: int
    nz: int
    z_lo_m: float
    z_hi_m: float
    samples: tuple[Sample, ...]


@dataclass(frozen=True)
class CenterColumn:
    """Closed form at the room center, where symmetry makes all four tensions equal."""

    half_diagonal_m: float
    floor_line_tension_n: float
    floor_payload_capacity_kg: float
    max_hub_z_m: float | None
    clearance_below_anchor_m: float | None
    gripper_tip_z_m: float | None
    min_hub_z_m: float | None = None


@dataclass(frozen=True)
class FloorCapacity:
    """Brake-limited static lift with the hub at floor reach, per plan cell."""

    hub_z_m: float
    payload_capacity_kg: tuple[float | None, ...]
    published_ok_fraction: float
    spec_ok_fraction: float

    @property
    def best_kg(self) -> float | None:
        values = [v for v in self.payload_capacity_kg if v is not None]
        return max(values) if values else None

    @property
    def mean_kg(self) -> float | None:
        values = [v for v in self.payload_capacity_kg if v is not None]
        return sum(values) / len(values) if values else None


@dataclass(frozen=True)
class PowerLineBudget:
    length_m: float
    loop_resistance_ohm: float
    max_power_w: float
    loads: tuple[tuple[float, float | None, float | None], ...]


@dataclass(frozen=True)
class RoomAnalysis:
    spec: RoomSpec
    warnings: tuple[str, ...]
    mounts: tuple[Mount, ...]
    lines: tuple[LinePlan, ...]
    workspace: Workspace
    section: Section
    center: CenterColumn
    floor: FloorCapacity
    power: PowerLineBudget

    @property
    def braided_to_cut_m(self) -> float:
        """Three longest cut lengths: the power line can replace any one line."""
        return round(sum(sorted(p.cut_length_m for p in self.lines)[1:]), 6)

    @property
    def power_line_min_direct_m(self) -> float:
        return max(p.cut_length_m for p in self.lines if not p.routed)

    @property
    def power_line_min_routed_m(self) -> float:
        return max(p.cut_length_m for p in self.lines if p.routed)

    @property
    def pendulum_period_s(self) -> float:
        return 2.0 * math.pi * math.sqrt(self.spec.gripper_rod_m / G)

    @property
    def diagonal_traverse_s(self) -> float:
        return self.spec.diagonal_m / PUBLISHED_SPEED_M_S


def cell_centers(extent_m: float, count: int) -> tuple[float, ...]:
    extent = _as_finite_float(extent_m)
    if extent is None or extent <= 0.0:
        raise ValueError(f"extent_m must be finite and positive, got {_safe_repr(extent_m)}")
    n = _require_int_in_range("count", count, 1, MAX_GRID_COUNT)
    return tuple((i + 0.5) * extent / n for i in range(n))


def hub_levels(spec: RoomSpec, count: int) -> tuple[float, ...]:
    """count hub heights from floor reach (inclusive) toward the anchor plane (exclusive)."""
    if not isinstance(spec, RoomSpec):
        raise TypeError(f"spec must be a RoomSpec instance, got {_safe_repr(spec)}")
    n = _require_int_in_range("count", count, 1, MAX_GRID_COUNT)
    lo, hi = spec.floor_reach_z_m, spec.anchor_z_m
    step = (hi - lo) / n
    return tuple(lo + k * step for k in range(n))


def _sample(spec: RoomSpec, x: float, y: float, z: float) -> Sample:
    sol = solve_hub(spec, x, y, z)
    return Sample(x, y, z, sol.status, sol.peak_tension_n, sol.residual_n)


def _require_grid_count(name: str, count: object) -> int:
    return _require_int_in_range(name, count, 2, MAX_GRID_COUNT)


def evaluate_workspace(spec: RoomSpec, nx: int = 24, ny: int = 24, nz: int = 12) -> Workspace:
    nx = _require_grid_count("nx", nx)
    ny = _require_grid_count("ny", ny)
    nz = _require_grid_count("nz", nz)
    xs, ys, zs = (
        cell_centers(spec.length_m, nx),
        cell_centers(spec.width_m, ny),
        hub_levels(spec, nz),
    )
    samples = tuple(_sample(spec, x, y, z) for z in zs for y in ys for x in xs)
    return Workspace(nx, ny, zs, samples)


def evaluate_section(spec: RoomSpec, nx: int = 24, nz: int = 24) -> Section:
    nx = _require_grid_count("nx", nx)
    nz = _require_grid_count("nz", nz)
    lo, hi = spec.floor_reach_z_m, spec.anchor_z_m
    zs = tuple(lo + (k + 0.5) * (hi - lo) / nz for k in range(nz))
    y = spec.width_m / 2.0
    samples = tuple(_sample(spec, x, y, z) for z in zs for x in cell_centers(spec.length_m, nx))
    return Section(nx, nz, lo, hi, samples)


def center_column(spec: RoomSpec) -> CenterColumn:
    """Room-center closed form: T = W / (4 s) with s the shared vertical direction cosine."""
    half = spec.diagonal_m / 2.0
    drop = spec.anchor_z_m - spec.floor_reach_z_m
    s_floor = drop / math.hypot(drop, half)
    floor_tension = spec.weight_n / (4.0 * s_floor)
    capacity = 4.0 * spec.tension_limit_n * s_floor / G - spec.gripper_mass_kg
    s_star = spec.weight_n / (4.0 * spec.tension_limit_n)
    max_z = clearance = tip = min_z = None
    if s_star < 1.0:
        gap = half * s_star / math.sqrt(1.0 - s_star * s_star)
        if spec.anchor_z_m - gap >= spec.floor_reach_z_m:
            clearance = gap
            max_z = spec.anchor_z_m - gap
            tip = max_z - spec.gripper_rod_m
            if floor_tension >= spec.min_tension_n:
                min_z = spec.floor_reach_z_m
            elif spec.min_tension_n > 0.0:
                s_min = spec.weight_n / (4.0 * spec.min_tension_n)
                if s_min < 1.0:
                    gap_min = half * s_min / math.sqrt(1.0 - s_min * s_min)
                    candidate_min = spec.anchor_z_m - gap_min
                    if candidate_min <= max_z:
                        min_z = max(spec.floor_reach_z_m, candidate_min)
    return CenterColumn(half, floor_tension, capacity, max_z, clearance, tip, min_z)


def floor_capacity(spec: RoomSpec, nx: int = 24, ny: int = 24) -> FloorCapacity:
    nx = _require_grid_count("nx", nx)
    ny = _require_grid_count("ny", ny)
    z = spec.floor_reach_z_m
    exits = line_exits(spec)
    gripper_weight = spec.gripper_mass_kg * G
    published_weight = (spec.gripper_mass_kg + PUBLISHED_FLOOR_PAYLOAD_KG) * G
    capacities: list[float | None] = []
    published_ok = spec_ok = 0
    for y in cell_centers(spec.width_m, ny):
        for x in cell_centers(spec.length_m, nx):
            w_max = max_supported_weight_n(
                (x, y, z), exits, spec.min_tension_n, spec.tension_limit_n
            )
            if w_max is None or w_max < gripper_weight:
                capacities.append(None)
            else:
                capacities.append(w_max / G - spec.gripper_mass_kg)
            hub = (x, y, z)
            if solve_statics(
                hub, exits, published_weight, spec.min_tension_n, spec.tension_limit_n
            ).feasible:
                published_ok += 1
            if solve_statics(
                hub, exits, spec.weight_n, spec.min_tension_n, spec.tension_limit_n
            ).feasible:
                spec_ok += 1
    cells = nx * ny
    return FloorCapacity(z, tuple(capacities), published_ok / cells, spec_ok / cells)


def power_line_budget(
    length_m: float,
    supply_v: float = SUPPLY_V,
    loads_w: Sequence[float] = POWER_LOADS_W,
    ohm_per_m: float = AWG30_OHM_PER_M,
    conductors: int = POWER_LINE_CONDUCTORS,
) -> PowerLineBudget:
    """Voltage at the gripper for constant-power loads: V (Vs - V) / R = P."""
    len_f = _as_finite_float(length_m)
    if len_f is None or not (len_f > 0.0):
        raise ValueError(f"length_m must be finite and > 0, got {_safe_repr(length_m)}")
    vs = _as_finite_float(supply_v)
    if vs is None or not (vs > 0.0):
        raise ValueError(f"supply_v must be finite and > 0, got {_safe_repr(supply_v)}")
    ohm = _as_finite_float(ohm_per_m)
    if ohm is None or not (ohm > 0.0):
        raise ValueError(f"ohm_per_m must be finite and > 0, got {_safe_repr(ohm_per_m)}")
    cond_i = _require_int_in_range("conductors", conductors, 1, MAX_POWER_CONDUCTORS)
    try:
        resistance = ohm * len_f * cond_i
    except OverflowError as exc:
        raise ValueError(
            f"loop resistance overflows IEEE-754 float (conductors={_safe_repr(cond_i)})"
        ) from exc
    if not math.isfinite(resistance) or resistance <= 0.0:
        raise ValueError(
            f"loop resistance must be finite and positive, got {_safe_repr(resistance)}"
        )
    mv, ev = math.frexp(vs)
    mr, er = math.frexp(resistance)
    try:
        max_power_w = math.ldexp((mv * mv) / mr, 2 * ev - er - 2)
    except OverflowError as exc:
        raise ValueError(
            "power line max_power_w overflows or underflows IEEE-754 float "
            f"(supply_v={_safe_repr(supply_v)}, loop_resistance_ohm={_safe_repr(resistance)})"
        ) from exc
    if not math.isfinite(max_power_w) or max_power_w <= 0.0:
        raise ValueError(
            "power line max_power_w overflows or underflows IEEE-754 float "
            f"(supply_v={_safe_repr(supply_v)}, loop_resistance_ohm={_safe_repr(resistance)})"
        )
    vs2 = vs * vs
    four_r = 4.0 * resistance
    use_direct_disc = (
        math.isfinite(vs2)
        and vs2 >= sys.float_info.min
        and math.isfinite(four_r)
        and four_r >= sys.float_info.min
    )
    if isinstance(loads_w, (str, bytes, bytearray, memoryview, range)) or not isinstance(
        loads_w, Sequence
    ):
        raise TypeError(
            f"loads_w must be a sequence of finite non-negative watt loads, got {_safe_repr(loads_w)}"
        )
    rows: list[tuple[float, float | None, float | None]] = []
    for load in loads_w:
        load_f = _as_finite_float(load)
        if load_f is None or not (load_f >= 0.0):
            raise ValueError(f"load must be finite and >= 0, got {_safe_repr(load)}")
        if load_f == 0.0:
            rows.append((0.0, vs, 0.0))
            continue
        if load_f > max_power_w:
            rows.append((load_f, None, None))
            continue
        four_pr = 4.0 * load_f * resistance
        if use_direct_disc and math.isfinite(four_pr) and four_pr >= sys.float_info.min:
            disc = vs2 - four_pr
            v_load = (vs + math.sqrt(max(0.0, disc))) / 2.0
        else:
            ml, el = math.frexp(load_f)
            try:
                ratio = math.ldexp((ml * mr) / (mv * mv), el + er + 2 - 2 * ev)
            except OverflowError:
                ratio = math.inf
            if not math.isfinite(ratio) or ratio > 1.0 + 1e-12:
                rows.append((load_f, None, None))
                continue
            factor = 0.5 * (1.0 + math.sqrt(max(0.0, 1.0 - min(1.0, ratio))))
            v_load = vs * factor
        if not (math.isfinite(v_load) and v_load > 0.0):
            raise ValueError(
                f"computed load voltage is non-finite or non-positive for load={_safe_repr(load)}"
            )
        current_a = load_f / v_load
        if not math.isfinite(current_a) or current_a <= 0.0:
            raise ValueError(
                "computed load current overflows or underflows IEEE-754 float "
                f"for load={_safe_repr(load)}"
            )
        rows.append((load_f, v_load, current_a))
    return PowerLineBudget(len_f, resistance, max_power_w, tuple(rows))


def analyze(
    spec: RoomSpec, nx: int = 24, ny: int = 24, nz: int = 12, section_nz: int = 24
) -> RoomAnalysis:
    nx = _require_grid_count("nx", nx)
    ny = _require_grid_count("ny", ny)
    nz = _require_grid_count("nz", nz)
    section_nz = _require_grid_count("section_nz", section_nz)
    lines = line_plans(spec)
    return RoomAnalysis(
        spec=spec,
        warnings=site_warnings(spec),
        mounts=mounts(spec),
        lines=lines,
        workspace=evaluate_workspace(spec, nx, ny, nz),
        section=evaluate_section(spec, nx, section_nz),
        center=center_column(spec),
        floor=floor_capacity(spec, nx, ny),
        power=power_line_budget(max(p.cut_length_m for p in lines)),
    )


# --------------------------------------------------------------------------- report and JSON


def _pct(value: float) -> str:
    return f"{100.0 * value:5.1f} %"


def _opt(value: float | None, fmt: str = ".2f", missing: str = "n/a") -> str:
    return missing if value is None else format(value, fmt)


def report_text(analysis: RoomAnalysis) -> str:
    spec, ws, center, floor, power = (
        analysis.spec,
        analysis.workspace,
        analysis.center,
        analysis.floor,
        analysis.power,
    )
    z = spec.anchor_z_m
    out: list[str] = []
    add = out.append
    title = "Stringman (Arpeggio) room install and calibration report"
    add(title)
    add("=" * len(title))
    add(
        f"Room        {spec.length_m:.2f} m x {spec.width_m:.2f} m, ceiling {spec.height_m:.2f} m, "
        f"diagonal {spec.diagonal_m:.2f} m"
    )
    add(
        f"Gripper     {spec.gripper_mass_kg:.3f} kg on a {spec.gripper_rod_m:.2f} m rod, payload "
        f"{spec.payload_kg:.2f} kg, hanging weight {spec.weight_n:.2f} N"
    )
    add(
        f"Tension     every line taut at >= {spec.min_tension_n:g} N; the brake relaxes all four "
        f"motors at {spec.tension_limit_n:g} N on any line"
    )
    add("Model       statics; inextensible lines; frictionless eyelets; point hub")
    add("")
    add("Warnings")
    for warning in analysis.warnings or ("none",):
        add(f"  - {warning}")
    add("")
    add("Site survey (tick on site before drilling)")
    lo, hi = DIAGONAL_RANGE_M
    mark = "x" if lo <= spec.diagonal_m <= hi else "!"
    add(f"  [{mark}] diagonal {spec.diagonal_m:.2f} m inside the published {lo:g}-{hi:g} m")
    lo, hi = CEILING_RANGE_M
    mark = "x" if lo <= spec.height_m <= hi else "!"
    add(f"  [{mark}] ceiling {spec.height_m:.2f} m inside the published {lo:g}-{hi:g} m")
    add(
        f"  [ ] wall stud behind all four corners at z = {z:.2f} m (stud finder; no drywall anchors)"
    )
    add("  [ ] outlet within cord reach of anchor corners A and C (one 24 V 5 A supply each)")
    add("  [ ] ordinary home Wi-Fi at both anchor corners (not a guest or client-isolated network)")
    if spec.ceiling_fan_blade_z_m is None:
        add("  [ ] nothing hangs into the room volume (no ceiling fan entered)")
    else:
        add(
            f"  [x] ceiling fan blades at {spec.ceiling_fan_blade_z_m:.2f} m; lines exit at "
            f"{z:.2f} m (at or below blade height)"
        )
    add("")
    add("Mounting points (origin: floor at corner A; x along the length, y along the width)")
    add("  corner  role     x (m)    y (m)    z (m)   below ceiling (m)")
    for m in analysis.mounts:
        add(
            f"  {m.label:<7} {m.role:<7} {m.x_m:7.3f}  {m.y_m:7.3f}  {m.z_m:7.3f}   {m.below_ceiling_m:.3f}"
        )
    add("")
    add("Lines (worst case: hub at floor reach over the far corner)")
    add("  line       exit  spool  wall run (m)  max working (m)  cut (m)")
    for p in analysis.lines:
        add(
            f"  {p.name:<10} {p.exit_label:<5} {p.spool_label:<6} {p.wall_run_m:12.3f}  "
            f"{p.max_working_m:15.3f}  {p.cut_length_m:7.2f}"
        )
    add(
        f"  Cut lengths include {spec.spool_reserve_m:.2f} m of dead wraps on the spool and "
        f"{spec.tie_off_m:.2f} m for knots, rounded up to {spec.cut_increment_m:.2f} m."
    )
    add(f"  Braided line to cut (three longest lines): {analysis.braided_to_cut_m:.2f} m.")
    add(
        f"  Supplied twisted power line must be at least {analysis.power_line_min_direct_m:.2f} m "
        f"on a direct spool, {analysis.power_line_min_routed_m:.2f} m on an eyelet-routed spool."
    )
    add("")
    add(
        f"Workspace: {ws.nx} x {ws.ny} cells x {len(ws.levels_m)} hub heights, hub z "
        f"{ws.levels_m[0]:.2f} m up to {ws.levels_m[-1]:.2f} m (anchor plane {z:.2f} m)"
    )
    summary_rows = (
        (f"safe (every line {spec.min_tension_n:g}-{spec.tension_limit_n:g} N)", STATUS_OK),
        (f"slack (a line under {spec.min_tension_n:g} N)", STATUS_SLACK),
        (f"over the {spec.tension_limit_n:g} N brake", STATUS_OVER_LIMIT),
    )
    label_width = max(len(label) for label, _ in summary_rows) + 2
    for label, status in summary_rows:
        add(f"  {label:<{label_width}}{_pct(ws.fraction(status))}")
    add(
        f"  max force residual ||A T* - W|| {ws.max_residual_n:.1e} N (limit {RESIDUAL_TOLERANCE_N:.0e} N)"
    )
    add("  hub z (m)   tip z (m)   safe      slack     over brake")
    for k, level_z in enumerate(ws.levels_m):
        add(
            f"  {level_z:8.3f}   {level_z - spec.gripper_rod_m:8.3f}   "
            f"{_pct(ws.fraction(STATUS_OK, k))}   {_pct(ws.fraction(STATUS_SLACK, k))}   "
            f"{_pct(ws.fraction(STATUS_OVER_LIMIT, k))}"
        )
    add(
        f"  Slack cells stay at or below the {spec.tension_limit_n:g} N brake, so they are reachable, "
        f"but a line carries under {spec.min_tension_n:g} N."
    )
    add(
        "  Any cell where every non-negative split exceeds the brake is marked over brake. All four "
        "lines pull upward, so light loads near a wall leave far lines loose."
    )
    add("")
    add("Room center column (closed form, four equal tensions)")
    if center.floor_payload_capacity_kg >= 0.0:
        cap_text = f"{center.floor_payload_capacity_kg:.2f} kg"
    else:
        cap_text = (
            f"0.00 kg (bare gripper exceeds brake by {-center.floor_payload_capacity_kg:.2f} kg)"
        )
    add(
        f"  floor reach: each line {center.floor_line_tension_n:.2f} N; brake-limited static payload "
        f"{cap_text}"
    )
    if center.max_hub_z_m is None:
        add("  the configured load cannot leave floor reach at the room center under the brake")
    else:
        safe_max_z = _floor_mm(center.max_hub_z_m)
        has_taut_floor = (
            center.min_hub_z_m is not None
            and center.min_hub_z_m > spec.floor_reach_z_m + 1e-9
        )
        safe_min_z = (
            _ceil_mm(center.min_hub_z_m)
            if center.min_hub_z_m is not None
            else spec.floor_reach_z_m
        )
        if safe_min_z > safe_max_z:
            min_txt = (
                f"{center.min_hub_z_m:.4f}"
                if center.min_hub_z_m is not None
                else f"{spec.floor_reach_z_m:.4f}"
            )
            add(
                f"  safe hub band ({min_txt}-{center.max_hub_z_m:.4f} m) is narrower than 1 mm "
                "(no 1 mm rounded hub height satisfies both limits)"
            )
        else:
            if has_taut_floor:
                add(
                    f"  lowest taut hub: z {safe_min_z:.3f} m "
                    f"(below this, floor tension {center.floor_line_tension_n:.2f} N < {spec.min_tension_n:g} N)"
                )
            safe_clearance = spec.anchor_z_m - safe_max_z
            safe_tip = safe_max_z - spec.gripper_rod_m
            add(
                f"  highest safe hub: z {safe_max_z:.3f} m, {safe_clearance:.3f} m "
                f"below the anchor plane (gripper tip at {safe_tip:.3f} m)"
            )
    add("")
    add(f"Floor-reach lift (hub {floor.hub_z_m:.2f} m, gripper tip on the floor)")
    add(
        f"  published {PUBLISHED_FLOOR_PAYLOAD_KG:g} kg payload is statically safe on "
        f"{_pct(floor.published_ok_fraction).strip()} of floor cells"
    )
    add(
        f"  configured {spec.payload_kg:.2f} kg payload is statically safe on "
        f"{_pct(floor.spec_ok_fraction).strip()} of floor cells"
    )
    add(
        f"  brake-limited payload: best {_opt(floor.best_kg)} kg, mean {_opt(floor.mean_kg)} kg over "
        "cells that can hold the gripper"
    )
    capacity = center.floor_payload_capacity_kg
    if capacity > 0.0:
        add(
            f"  room-center capacity {capacity:.2f} kg is {capacity / PUBLISHED_FLOOR_PAYLOAD_KG:.2f}x "
            f"the published {PUBLISHED_FLOOR_PAYLOAD_KG:g} kg; the gap covers dynamics, eyelet "
            "friction and motor limits this model omits"
        )
    else:
        add("  the brake limit cannot hold the bare gripper at floor reach in the room center")
    add("")
    add(
        f"Power line ({POWER_LINE_CONDUCTORS} x 30 AWG copper, conservative {power.length_m:.2f} m "
        f"from slip ring to gripper)"
    )
    add(
        f"  loop resistance {power.loop_resistance_ohm:.2f} ohm; no load above "
        f"{power.max_power_w:.1f} W can be delivered at the gripper from {SUPPLY_V:g} V"
    )
    for load, volts, amps in power.loads:
        if volts is None:
            add(f"  {load:4.0f} W gripper load: not deliverable (voltage collapses)")
        else:
            add(
                f"  {load:4.0f} W gripper load: {volts:5.2f} V at the gripper, {amps:.3f} A in the line"
            )
    add("")
    add("Dynamics")
    add(
        f"  swing on the {spec.gripper_rod_m:.2f} m rod: period {analysis.pendulum_period_s:.2f} s "
        f"({1.0 / analysis.pendulum_period_s:.2f} Hz), the mode the controller damps"
    )
    add(
        f"  diagonal traverse at the published {PUBLISHED_SPEED_M_S:g} m/s: {analysis.diagonal_traverse_s:.1f} s"
    )
    add("")
    add("Install and calibration checks")
    a, b, c, d = (m.xyz for m in analysis.mounts)
    add(f"  1. Mark every line exit at z = {z:.3f} m; laser-level all four corners to within 1 cm.")
    add(
        f"  2. Tape checks between exits: A-B {math.dist(a, b):.3f} m, A-D {math.dist(a, d):.3f} m, "
        f"A-C {math.dist(a, c):.3f} m (diagonal)."
    )
    add(
        f"  3. Enter anchors A ({a[0]:.3f}, {a[1]:.3f}, {a[2]:.3f}) and C ({c[0]:.3f}, {c[1]:.3f}, "
        f"{c[2]:.3f}), eyelets B ({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}) and D ({d[0]:.3f}, "
        f"{d[1]:.3f}, {d[2]:.3f}) m."
    )
    bare_spec = RoomSpec(
        length_m=spec.length_m,
        width_m=spec.width_m,
        height_m=spec.height_m,
        anchor_drop_m=spec.anchor_drop_m,
        ceiling_fan_blade_z_m=spec.ceiling_fan_blade_z_m,
        gripper_rod_m=spec.gripper_rod_m,
        gripper_mass_kg=spec.gripper_mass_kg,
        payload_kg=0.0,
        tension_limit_n=spec.tension_limit_n,
        min_tension_n=spec.min_tension_n,
        spool_reserve_m=spec.spool_reserve_m,
        tie_off_m=spec.tie_off_m,
        cut_increment_m=spec.cut_increment_m,
    )
    bare_center = center_column(bare_spec)
    if (
        bare_center.max_hub_z_m is not None
        and bare_center.min_hub_z_m is not None
        and bare_center.min_hub_z_m <= bare_center.max_hub_z_m
    ):
        low_z = _ceil_mm(max(spec.floor_reach_z_m, bare_center.min_hub_z_m))
        high_z = _floor_mm(bare_center.max_hub_z_m)
        if low_z <= high_z:
            first_z = max(low_z, _floor_mm(0.5 * (low_z + high_z)))
            add(
                f"  4. First powered motion at the room center, hub near z = {first_z:.3f} m, bare gripper; "
                "stay inside the safe cells of the plan."
            )
        else:
            add(
                "  4. WARNING: safe bare-gripper hub band at the room center is narrower than 1 mm "
                f"({bare_center.min_hub_z_m:.4f}-{bare_center.max_hub_z_m:.4f} m); "
                "relax tension limits before first powered motion."
            )
    else:
        add(
            "  4. WARNING: no safe bare-gripper hub height exists at the room center under the "
            "configured tension limits; resolve site/load warnings before powering on."
        )
    add(
        f"  5. Payload ladder at the room center near the floor: 0.5, 1.0, 1.5, then "
        f"{PUBLISHED_FLOOR_PAYLOAD_KG:g} kg. Stop at any brake trip."
    )
    return "\n".join(out)


def _clean(value: object) -> object:
    if isinstance(value, float):
        return round(value, 6) if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: _clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_clean(v) for v in value]
    return value


def analysis_to_dict(analysis: RoomAnalysis) -> dict:
    spec, ws, center, floor, power = (
        analysis.spec,
        analysis.workspace,
        analysis.center,
        analysis.floor,
        analysis.power,
    )
    data = {
        "room": {
            "length_m": spec.length_m,
            "width_m": spec.width_m,
            "height_m": spec.height_m,
            "diagonal_m": spec.diagonal_m,
            "anchor_drop_m": spec.anchor_drop_m,
            "ceiling_fan_blade_z_m": spec.ceiling_fan_blade_z_m,
            "nominal_anchor_z_m": spec.nominal_anchor_z_m,
            "anchor_z_m": spec.anchor_z_m,
            "fan_lowers_anchors": spec.fan_lowers_anchors,
        },
        "load": {
            "gripper_mass_kg": spec.gripper_mass_kg,
            "gripper_rod_m": spec.gripper_rod_m,
            "payload_kg": spec.payload_kg,
            "weight_n": spec.weight_n,
            "min_tension_n": spec.min_tension_n,
            "tension_limit_n": spec.tension_limit_n,
        },
        "warnings": list(analysis.warnings),
        "mounts": [
            {
                "label": m.label,
                "role": m.role,
                "x_m": m.x_m,
                "y_m": m.y_m,
                "z_m": m.z_m,
                "below_ceiling_m": m.below_ceiling_m,
            }
            for m in analysis.mounts
        ],
        "lines": [
            {
                "name": p.name,
                "exit": p.exit_label,
                "spool": p.spool_label,
                "wall_run_m": p.wall_run_m,
                "max_working_m": p.max_working_m,
                "cut_length_m": p.cut_length_m,
            }
            for p in analysis.lines
        ],
        "cut_list": {
            "spool_reserve_m": spec.spool_reserve_m,
            "tie_off_m": spec.tie_off_m,
            "cut_increment_m": spec.cut_increment_m,
            "braided_to_cut_m": analysis.braided_to_cut_m,
            "power_line_min_direct_m": analysis.power_line_min_direct_m,
            "power_line_min_routed_m": analysis.power_line_min_routed_m,
        },
        "workspace": {
            "grid": [ws.nx, ws.ny, len(ws.levels_m)],
            "levels_m": list(ws.levels_m),
            "ok_fraction": ws.fraction(STATUS_OK),
            "slack_fraction": ws.fraction(STATUS_SLACK),
            "over_limit_fraction": ws.fraction(STATUS_OVER_LIMIT),
            "level_ok_fraction": [ws.fraction(STATUS_OK, k) for k in range(len(ws.levels_m))],
            "max_residual_n": ws.max_residual_n,
        },
        "center_column": {
            "half_diagonal_m": center.half_diagonal_m,
            "floor_line_tension_n": center.floor_line_tension_n,
            "floor_payload_capacity_kg": center.floor_payload_capacity_kg,
            "min_hub_z_m": center.min_hub_z_m,
            "max_hub_z_m": center.max_hub_z_m,
            "clearance_below_anchor_m": center.clearance_below_anchor_m,
            "gripper_tip_z_m": center.gripper_tip_z_m,
        },
        "floor_capacity": {
            "hub_z_m": floor.hub_z_m,
            "published_payload_kg": PUBLISHED_FLOOR_PAYLOAD_KG,
            "published_ok_fraction": floor.published_ok_fraction,
            "spec_ok_fraction": floor.spec_ok_fraction,
            "best_payload_kg": floor.best_kg,
            "mean_payload_kg": floor.mean_kg,
        },
        "power_line": {
            "conductors": POWER_LINE_CONDUCTORS,
            "ohm_per_m": AWG30_OHM_PER_M,
            "length_m": power.length_m,
            "loop_resistance_ohm": power.loop_resistance_ohm,
            "max_power_w": power.max_power_w,
            "loads": [{"load_w": w, "gripper_v": v, "line_a": i} for w, v, i in power.loads],
        },
        "dynamics": {
            "pendulum_period_s": analysis.pendulum_period_s,
            "pendulum_hz": 1.0 / analysis.pendulum_period_s,
            "diagonal_traverse_s": analysis.diagonal_traverse_s,
        },
        "model": "statics; massless inextensible lines; frictionless eyelets; point hub",
    }
    cleaned = _clean(data)
    assert isinstance(cleaned, dict)
    cleaned["workspace"]["max_residual_n"] = (
        float(f"{ws.max_residual_n:.6g}") if math.isfinite(ws.max_residual_n) else None
    )
    return cleaned


# --------------------------------------------------------------------------- SVG

_RAMP = (
    (0.00, (247, 251, 255)),
    (0.25, (198, 219, 239)),
    (0.50, (107, 174, 214)),
    (0.75, (33, 113, 181)),
    (1.00, (8, 48, 107)),
)
_OVER_FILL = "#c62828"
_SLACK_FILL = "url(#slack)"
_INK = "#1f1f1f"
_MUTED = "#5f5f5f"
_BAND = "#eeeeee"
_FONT = "Helvetica, Arial, sans-serif"


def tension_fill(value_n: float, limit_n: float) -> str:
    """Sequential blue ramp from 0 N (light) to the brake limit (dark)."""
    val_f = _as_finite_float(value_n)
    if val_f is None:
        raise ValueError(f"value_n must be a finite number, got {_safe_repr(value_n)}")
    lim_f = _as_finite_float(limit_n)
    if lim_f is None or not (lim_f > 0.0):
        raise ValueError(f"limit_n must be a finite number > 0, got {_safe_repr(limit_n)}")
    u = min(max(val_f / lim_f, 0.0), 1.0)
    for (u0, c0), (u1, c1) in itertools.pairwise(_RAMP):
        if u <= u1:
            f = (u - u0) / (u1 - u0)
            r, g, b = (round(lo + (hi - lo) * f) for lo, hi in zip(c0, c1))
            return f"#{r:02x}{g:02x}{b:02x}"
    return "#08306b"


def _axis_step(extent: float, base_step: float, max_ticks: int = 20) -> float:
    """Choose a clean tick spacing that never emits more than ~max_ticks labels."""
    step = base_step
    while extent / step > max_ticks:
        step *= 2.0
    return step


def _fill_for(sample: Sample, limit_n: float) -> str:
    if sample.status in (STATUS_OVER_LIMIT, STATUS_UNREACHABLE):
        return _OVER_FILL
    if sample.status == STATUS_SLACK:
        return _SLACK_FILL
    return tension_fill(sample.peak_tension_n, limit_n)


def _attrs(**kw: object) -> str:
    return " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in kw.items() if v is not None)


def _edge_digits(span_px: float, count: int) -> int:
    """Choose enough decimal places so rendered heatmap cells never collapse to 0.0 px."""
    cell_px = abs(span_px) / count if count > 0 else 0.0
    if cell_px >= 1.0 or cell_px <= 0.0:
        return 1
    return max(1, min(6, -math.floor(math.log10(cell_px)) + 2))


def _rect(x: float, y: float, w: float, h: float, *, digits: int = 1, **kw: object) -> str:
    return (
        f'<rect x="{x:.{digits}f}" y="{y:.{digits}f}" '
        f'width="{w:.{digits}f}" height="{h:.{digits}f}" {_attrs(**kw)}/>'
    )


def _line(x1: float, y1: float, x2: float, y2: float, **kw: object) -> str:
    return f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" {_attrs(**kw)}/>'


def _text(x: float, y: float, content: str, size: float = 11, **kw: object) -> str:
    kw.setdefault("fill", _INK)
    return f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size:g}" {_attrs(**kw)}>{escape(content)}</text>'


def _edges(
    origin: float,
    scale: float,
    extent: float,
    count: int,
    flip: bool = False,
    digits: int | None = None,
) -> list[float]:
    """Pixel edges of count equal cells, rounded once so neighbouring cells tile exactly."""
    d = _edge_digits(extent * scale, count) if digits is None else digits
    if flip:
        return [round(origin + (extent - i * extent / count) * scale, d) for i in range(count + 1)]
    return [round(origin + i * extent / count * scale, d) for i in range(count + 1)]


def render_svg(analysis: RoomAnalysis) -> str:
    """Plan heatmap at floor reach, elevation section, legend, mounting and cut tables."""
    spec = analysis.spec
    length, width, height = spec.length_m, spec.width_m, spec.height_m
    limit = spec.tension_limit_n
    z_anchor, z_reach = spec.anchor_z_m, spec.floor_reach_z_m
    ws, sec, center = analysis.workspace, analysis.section, analysis.center
    canvas_w = 1100.0

    plan_x, plan_y = 96.0, 150.0
    sp = min(420.0 / length, 360.0 / width)
    plan_w, plan_h = length * sp, width * sp

    def px(x: float) -> float:
        return plan_x + x * sp

    def py(y: float) -> float:
        return plan_y + (width - y) * sp

    sec_x, sec_y = 640.0, 150.0
    ss = min(420.0 / length, 230.0 / height)
    sec_w, sec_h = length * ss, height * ss

    def sx(x: float) -> float:
        return sec_x + x * ss

    def sz(z: float) -> float:
        return sec_y + (height - z) * ss

    body: list[str] = []
    add = body.append

    add(
        _text(
            40,
            44,
            f"Stringman room layout: {length:.2f} m × {width:.2f} m, ceiling {height:.2f} m",
            18,
            font_weight=600,
        )
    )
    add(
        _text(
            40,
            68,
            (
                f"Gripper {spec.gripper_mass_kg:.3f} kg on a {spec.gripper_rod_m:.2f} m rod, payload "
                f"{spec.payload_kg:.2f} kg. Lines must stay between {spec.min_tension_n:g} N and the "
                f"{limit:g} N tension brake. Static model, frictionless eyelets."
            ),
            12,
            fill=_MUTED,
        )
    )

    # Plan heatmap at floor reach.
    add(
        _text(
            plan_x,
            plan_y - 44,
            f"Plan at floor reach (hub {z_reach:.2f} m, gripper tip on the floor)",
            13,
            font_weight=600,
        )
    )
    plan_d = max(_edge_digits(plan_w, ws.nx), _edge_digits(plan_h, ws.ny))
    xe = _edges(plan_x, sp, length, ws.nx, digits=plan_d)
    ye = _edges(plan_y, sp, width, ws.ny, flip=True, digits=plan_d)
    add('<g shape-rendering="crispEdges">')
    for idx, sample in enumerate(ws.level(0)):
        i, j = idx % ws.nx, idx // ws.nx
        add(
            _rect(
                xe[i],
                ye[j + 1],
                xe[i + 1] - xe[i],
                ye[j] - ye[j + 1],
                digits=plan_d,
                fill=_fill_for(sample, limit),
            )
        )
    add("</g>")
    add(_rect(plan_x, plan_y, plan_w, plan_h, fill="none", stroke=_INK, stroke_width=1.5))

    hub_x, hub_y = px(length / 2.0), py(width / 2.0)
    for line in analysis.lines:
        ex, ey = corner_xy(spec, line.exit_label)
        if line.routed:
            sx0, sy0 = corner_xy(spec, line.spool_label)
            x1, y1, x2, y2 = px(sx0), py(sy0), px(ex), py(ey)
            if x1 == x2:
                x1 = x2 = x1 + (6.0 if hub_x > x1 else -6.0)
            else:
                y1 = y2 = y1 + (6.0 if hub_y > y1 else -6.0)
            add(_line(x1, y1, x2, y2, stroke=_INK, stroke_width=1.2, stroke_dasharray="5 3"))
        add(_line(px(ex), py(ey), hub_x, hub_y, stroke=_INK, stroke_width=1.0))
    add(
        f'<circle cx="{hub_x:.1f}" cy="{hub_y:.1f}" r="4" fill="#ffffff" stroke="{_INK}" stroke-width="1.5"/>'
    )
    add(
        _text(
            hub_x + 8, hub_y - 6, "hub", 10, paint_order="stroke", stroke="#ffffff", stroke_width=3
        )
    )

    for m in analysis.mounts:
        cx, cy = px(m.x_m), py(m.y_m)
        if m.role == "anchor":
            add(_rect(cx - 6, cy - 6, 12, 12, fill=_INK))
        else:
            add(
                f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="6" fill="#ffffff" stroke="{_INK}" stroke-width="2"/>'
            )
        anchor = "start" if m.x_m == 0.0 else "end"
        lx = cx - 6 if m.x_m == 0.0 else cx + 6
        ly = cy + 22 if m.y_m == 0.0 else cy - 14
        add(_text(lx, ly, f"{m.label} {m.role}, z {m.z_m:.2f} m", 11, text_anchor=anchor))

    dim_y = plan_y + plan_h + 44
    add(_line(plan_x, dim_y, plan_x + plan_w, dim_y, stroke=_MUTED, stroke_width=1))
    for tick_x in (plan_x, plan_x + plan_w):
        add(_line(tick_x, dim_y - 5, tick_x, dim_y + 5, stroke=_MUTED, stroke_width=1))
    add(
        _text(
            plan_x + plan_w / 2,
            dim_y + 16,
            f"length {length:.2f} m (x)",
            11,
            text_anchor="middle",
            fill=_MUTED,
        )
    )
    dim_x = plan_x - 40
    add(_line(dim_x, plan_y, dim_x, plan_y + plan_h, stroke=_MUTED, stroke_width=1))
    for tick_y in (plan_y, plan_y + plan_h):
        add(_line(dim_x - 5, tick_y, dim_x + 5, tick_y, stroke=_MUTED, stroke_width=1))
    mid_y = plan_y + plan_h / 2
    add(
        _text(
            dim_x - 8,
            mid_y,
            f"width {width:.2f} m (y)",
            11,
            text_anchor="middle",
            fill=_MUTED,
            transform=f"rotate(-90 {dim_x - 8:.1f} {mid_y:.1f})",
        )
    )

    # Elevation section through the room center.
    add(
        _text(
            sec_x,
            plan_y - 44,
            f"Section through the room center (y = {width / 2:.2f} m)",
            13,
            font_weight=600,
        )
    )
    add(_rect(sec_x, sz(height), sec_w, (height - z_anchor) * ss, fill=_BAND))
    add(_rect(sec_x, sz(z_reach), sec_w, z_reach * ss, fill=_BAND))
    sec_d = max(
        _edge_digits(sec_w, sec.nx),
        _edge_digits((sec.z_hi_m - sec.z_lo_m) * ss, sec.nz),
    )
    xe = _edges(sec_x, ss, length, sec.nx, digits=sec_d)
    ze = [
        round(sz(sec.z_lo_m + k * (sec.z_hi_m - sec.z_lo_m) / sec.nz), sec_d)
        for k in range(sec.nz + 1)
    ]
    add('<g shape-rendering="crispEdges">')
    for idx, sample in enumerate(sec.samples):
        i, k = idx % sec.nx, idx // sec.nx
        add(
            _rect(
                xe[i],
                ze[k + 1],
                xe[i + 1] - xe[i],
                ze[k] - ze[k + 1],
                digits=sec_d,
                fill=_fill_for(sample, limit),
            )
        )
    add("</g>")
    add(_rect(sec_x, sec_y, sec_w, sec_h, fill="none", stroke=_INK, stroke_width=1.5))
    add(
        _line(
            sec_x,
            sz(z_anchor),
            sec_x + sec_w,
            sz(z_anchor),
            stroke=_INK,
            stroke_width=1.2,
            stroke_dasharray="6 4",
        )
    )
    if spec.ceiling_fan_blade_z_m is not None:
        fan_z = spec.ceiling_fan_blade_z_m
        add(
            _line(
                sec_x,
                sz(fan_z),
                sec_x + sec_w,
                sz(fan_z),
                stroke=_INK,
                stroke_width=1.2,
                stroke_dasharray="1.5 3",
            )
        )
    if center.max_hub_z_m is not None:
        cx, top, tip = sx(length / 2), sz(center.max_hub_z_m), sz(center.gripper_tip_z_m or 0.0)
        add(_line(cx, top, cx, tip, stroke=_INK, stroke_width=2))
        add(_rect(cx - 5, tip - 2, 10, 6, fill=_INK))
        add(
            f'<circle cx="{cx:.1f}" cy="{top:.1f}" r="4" fill="#ffffff" stroke="{_INK}" stroke-width="1.5"/>'
        )
    x_step = _axis_step(length, 1.0)
    tick_idx = 0
    while (tick := tick_idx * x_step) <= length + 1e-9:
        add(
            _line(
                sx(tick), sec_y + sec_h, sx(tick), sec_y + sec_h + 5, stroke=_MUTED, stroke_width=1
            )
        )
        add(_text(sx(tick), sec_y + sec_h + 17, f"{tick:g}", 10, text_anchor="middle", fill=_MUTED))
        tick_idx += 1
    add(
        _text(
            sec_x + sec_w / 2,
            sec_y + sec_h + 32,
            "x along the length (m)",
            10,
            text_anchor="middle",
            fill=_MUTED,
        )
    )
    z_step = _axis_step(height, 0.5)
    tick_idx = 0
    while (tick := tick_idx * z_step) <= height + 1e-9:
        add(_line(sec_x - 5, sz(tick), sec_x, sz(tick), stroke=_MUTED, stroke_width=1))
        add(_text(sec_x - 8, sz(tick) + 3.5, f"{tick:g}", 10, text_anchor="end", fill=_MUTED))
        tick_idx += 1
    zlabel_y = sec_y + sec_h / 2
    add(
        _text(
            sec_x - 32,
            zlabel_y,
            "height z (m)",
            10,
            text_anchor="middle",
            fill=_MUTED,
            transform=f"rotate(-90 {sec_x - 32:.1f} {zlabel_y:.1f})",
        )
    )

    notes = [
        (
            f"Dashed line: line exits (anchor plane), z {z_anchor:.2f} m, "
            f"{height - z_anchor:.2f} m below the ceiling."
        ),
    ]
    if spec.ceiling_fan_blade_z_m is not None:
        notes.append(f"Dotted line: ceiling fan blades, z {spec.ceiling_fan_blade_z_m:.2f} m.")
    if center.max_hub_z_m is not None:
        lower_bound = (
            max(spec.floor_reach_z_m, center.min_hub_z_m)
            if center.min_hub_z_m is not None
            else spec.floor_reach_z_m
        )
        svg_cm_z = math.floor(center.max_hub_z_m * 100.0 + 1e-9) / 100.0
        svg_mm_z = _floor_mm(center.max_hub_z_m)
        if svg_cm_z >= lower_bound - 1e-12:
            svg_tip_z = max(0.0, svg_cm_z - spec.gripper_rod_m)
            notes.append(
                f"Marker: highest safe hub at the room center, z {svg_cm_z:.2f} m, gripper tip "
                f"{svg_tip_z:.2f} m."
            )
        elif svg_mm_z >= lower_bound - 1e-12:
            svg_tip_z = max(0.0, svg_mm_z - spec.gripper_rod_m)
            notes.append(
                f"Marker: highest safe hub at the room center, z {svg_mm_z:.3f} m, gripper tip "
                f"{svg_tip_z:.3f} m."
            )
        else:
            notes.append(
                f"Marker: safe hub band at the room center ({lower_bound:.4f}-"
                f"{center.max_hub_z_m:.4f} m) is narrower than 1 mm."
            )
    notes.append(
        f"Gray bands: above the line exits, or hub below {z_reach:.2f} m (gripper in the floor)."
    )
    note_y = sec_y + sec_h + 58
    for k, note in enumerate(notes):
        add(_text(sec_x - 40, note_y + 16 * k, note, 11, fill=_MUTED))

    # Legend.
    leg_x, leg_y = sec_x - 40, note_y + 16 * len(notes) + 30
    add(
        _text(
            leg_x,
            leg_y - 10,
            "Peak line tension with the best tension split (N)",
            11,
            font_weight=600,
        )
    )
    steps = 56
    bar_w = 300.0
    add('<g shape-rendering="crispEdges">')
    for k in range(steps):
        x0 = round(leg_x + k * bar_w / steps, 1)
        x1 = round(leg_x + (k + 1) * bar_w / steps, 1)
        add(_rect(x0, leg_y, x1 - x0, 12, fill=tension_fill((k + 0.5) / steps * limit, limit)))
    add("</g>")
    add(_rect(leg_x, leg_y, bar_w, 12, fill="none", stroke=_MUTED, stroke_width=0.8))
    for k in range(5):
        tx = leg_x + k * bar_w / 4
        add(_line(tx, leg_y + 12, tx, leg_y + 17, stroke=_MUTED, stroke_width=1))
        add(_text(tx, leg_y + 29, f"{limit * k / 4:g}", 10, text_anchor="middle", fill=_MUTED))
    sw_y = leg_y + 46
    add(_rect(leg_x, sw_y, 14, 14, fill=_OVER_FILL))
    add(_text(leg_x + 22, sw_y + 11, f"Over {limit:g} N: the tension brake trips", 11))
    add(_rect(leg_x + 250, sw_y, 14, 14, fill=_SLACK_FILL, stroke=_MUTED, stroke_width=0.8))
    add(_text(leg_x + 272, sw_y + 11, f"Slack: a line falls below {spec.min_tension_n:g} N", 11))

    if center.floor_payload_capacity_kg >= 0.0:
        svg_cap_text = f"{center.floor_payload_capacity_kg:.2f} kg."
    else:
        svg_cap_text = (
            f"0.00 kg (bare gripper exceeds brake by {-center.floor_payload_capacity_kg:.2f} kg)."
        )
    summary = [
        (
            f"Safe hub positions: {100 * ws.fraction(STATUS_OK):.0f}% of {len(ws.samples):,} "
            f"sampled ({ws.nx} x {ws.ny} x {len(ws.levels_m)})."
        ),
        (
            f"Floor reach, room center: each line {center.floor_line_tension_n:.2f} N; "
            f"brake-limited payload {svg_cap_text}"
        ),
        (
            f"Published {PUBLISHED_FLOOR_PAYLOAD_KG:g} kg payload: statically safe on "
            f"{100 * analysis.floor.published_ok_fraction:.0f}% of the floor-reach plane."
        ),
    ]
    sum_y = sw_y + 44
    add(_text(leg_x, sum_y - 4, "Workspace", 11, font_weight=600))
    for k, row in enumerate(summary):
        add(_text(leg_x, sum_y + 14 + 16 * k, row, 11))
    right_bottom = sum_y + 14 + 16 * len(summary)

    # Mounting and cut tables under the plan.
    tab_x, tab_y = 40.0, dim_y + 52
    add(_text(tab_x, tab_y, "Mounting points (stud required at every corner)", 11, font_weight=600))
    cols = (tab_x, tab_x + 60, tab_x + 170, tab_x + 230, tab_x + 290, tab_x + 380)
    heads = ("Corner", "Role", "x (m)", "y (m)", "z (m)", "Below ceiling (m)")
    anchors_ = ("start", "start", "end", "end", "end", "end")
    for col, heading, anc in zip(cols, heads, anchors_):
        add(_text(col, tab_y + 20, heading, 10, text_anchor=anc, fill=_MUTED))
    for r, m in enumerate(analysis.mounts):
        row_y = tab_y + 36 + 15 * r
        values = (
            m.label,
            m.role,
            f"{m.x_m:.2f}",
            f"{m.y_m:.2f}",
            f"{m.z_m:.2f}",
            f"{m.below_ceiling_m:.2f}",
        )
        for col, value, anc in zip(cols, values, anchors_):
            add(_text(col, row_y, value, 11, text_anchor=anc))
    cut_y = tab_y + 36 + 15 * 4 + 22
    add(
        _text(
            tab_x,
            cut_y,
            "Line cut list (worst case: hub at floor reach over the far corner)",
            11,
            font_weight=600,
        )
    )
    cols = (tab_x, tab_x + 80, tab_x + 125, tab_x + 230, tab_x + 330, tab_x + 400)
    heads = ("Line", "Exit", "Spool", "Wall run (m)", "Max working (m)", "Cut (m)")
    cut_anchors = ("start", "start", "start", "end", "end", "end")
    for col, heading, anc in zip(cols, heads, cut_anchors):
        add(_text(col, cut_y + 20, heading, 10, text_anchor=anc, fill=_MUTED))
    for r, p in enumerate(analysis.lines):
        row_y = cut_y + 36 + 15 * r
        values = (
            p.name,
            p.exit_label,
            p.spool_label,
            f"{p.wall_run_m:.2f}",
            f"{p.max_working_m:.2f}",
            f"{p.cut_length_m:.2f}",
        )
        for col, value, anc in zip(cols, values, cut_anchors):
            add(_text(col, row_y, value, 11, text_anchor=anc))
    foot_y = cut_y + 36 + 15 * 4 + 8
    add(
        _text(
            tab_x,
            foot_y,
            (
                f"Braided line to cut: {analysis.braided_to_cut_m:.2f} m. Power line from the Neufangled set: "
                f"at least {analysis.power_line_min_direct_m:.2f} m direct, {analysis.power_line_min_routed_m:.2f} m "
                "routed."
            ),
            10,
            fill=_MUTED,
        )
    )
    left_bottom = foot_y

    canvas_h = math.ceil(max(left_bottom, right_bottom) + 28)
    head = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{canvas_w:.0f}" height="{canvas_h}" '
            f'viewBox="0 0 {canvas_w:.0f} {canvas_h}" font-family="{_FONT}">'
        ),
        "<title>Stringman room layout, line tension plan and section</title>",
        "<defs>",
        (
            '<pattern id="slack" width="6" height="6" patternUnits="userSpaceOnUse" '
            'patternTransform="rotate(45)">'
        ),
        '<rect width="6" height="6" fill="#e4e4e4"/>',
        '<line x1="0" y1="0" x2="0" y2="6" stroke="#a8a8a8" stroke-width="1.6"/>',
        "</pattern>",
        "</defs>",
        f'<rect width="{canvas_w:.0f}" height="{canvas_h}" fill="#ffffff"/>',
    ]
    return "\n".join(head + body + ["</svg>", ""])


# --------------------------------------------------------------------------- CLI


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="room_calculator",
        description=(
            "Stringman (Arpeggio) room calculator: anchor layout, line cut lengths, exact four-line "
            "statics, workspace, floor lift capacity, SVG drawing and install report."
        ),
    )
    parser.add_argument("--length", type=float, required=True, help="room length along x (m)")
    parser.add_argument("--width", type=float, required=True, help="room width along y (m)")
    parser.add_argument("--height", type=float, required=True, help="floor-to-ceiling height (m)")
    parser.add_argument(
        "--anchor-drop",
        type=float,
        default=ANCHOR_DROP_M,
        help="line exits below the ceiling (m, default 0.13)",
    )
    parser.add_argument(
        "--fan-blade-z",
        type=float,
        default=None,
        help="ceiling fan blade height above the floor (m); anchors drop to it if lower",
    )
    parser.add_argument("--rod", type=float, default=GRIPPER_ROD_M, help="hub to gripper tip (m)")
    parser.add_argument(
        "--gripper-mass", type=float, default=GRIPPER_MASS_KG, help="gripper mass (kg)"
    )
    parser.add_argument("--payload", type=float, default=0.0, help="payload in the gripper (kg)")
    parser.add_argument(
        "--tension-limit",
        type=float,
        default=TENSION_LIMIT_N,
        help="tension brake threshold per line (N)",
    )
    parser.add_argument(
        "--min-tension",
        type=float,
        default=MIN_TENSION_N,
        help="minimum tension that keeps a line taut (N)",
    )
    parser.add_argument(
        "--spool-reserve", type=float, default=1.0, help="dead wraps left on the spool (m)"
    )
    parser.add_argument("--tie-off", type=float, default=0.30, help="allowance for knots (m)")
    parser.add_argument("--grid", type=int, default=24, help="cells along each horizontal axis")
    parser.add_argument(
        "--levels", type=int, default=12, help="hub heights from floor reach upward"
    )
    parser.add_argument("--svg", metavar="PATH", help="write the plan and section drawing to PATH")
    parser.add_argument(
        "--report", action="store_true", help="print the install and calibration report"
    )
    parser.add_argument("--json", action="store_true", help="print the analysis as JSON")
    parser.add_argument(
        "--strict",
        action="store_true",
        help="exit 1 if any site or load warning is emitted",
    )
    return parser


MAX_CLI_GRID = 200
MAX_CLI_LEVELS = 100


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.svg is not None and not args.svg.strip():
            raise ValueError("--svg path must not be empty")
        if not (2 <= args.grid <= MAX_CLI_GRID):
            raise ValueError(
                f"--grid must be between 2 and {MAX_CLI_GRID}, got {_safe_repr(args.grid)}"
            )
        if not (2 <= args.levels <= MAX_CLI_LEVELS):
            raise ValueError(
                f"--levels must be between 2 and {MAX_CLI_LEVELS}, got {_safe_repr(args.levels)}"
            )
        spec = RoomSpec(
            length_m=args.length,
            width_m=args.width,
            height_m=args.height,
            anchor_drop_m=args.anchor_drop,
            ceiling_fan_blade_z_m=args.fan_blade_z,
            gripper_rod_m=args.rod,
            gripper_mass_kg=args.gripper_mass,
            payload_kg=args.payload,
            tension_limit_n=args.tension_limit,
            min_tension_n=args.min_tension,
            spool_reserve_m=args.spool_reserve,
            tie_off_m=args.tie_off,
        )
        analysis = analyze(spec, nx=args.grid, ny=args.grid, nz=args.levels)
    except (ValueError, TypeError, ArithmeticError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    if args.svg is not None:
        svg_path = Path(args.svg)
        try:
            svg_path.parent.mkdir(parents=True, exist_ok=True)
            svg_path.write_text(render_svg(analysis), encoding="utf-8")
        except OSError as exc:
            print(f"error: cannot write SVG {args.svg}: {exc}", file=sys.stderr)
            return 2
        print(f"wrote {args.svg}", file=sys.stderr)
    if args.json:
        try:
            print(json.dumps(analysis_to_dict(analysis), indent=2, allow_nan=False))
        except ValueError as exc:
            print(f"error: cannot serialize JSON: {exc}", file=sys.stderr)
            return 2
    elif args.report or args.svg is None:
        print(report_text(analysis))
    if analysis.workspace.fraction(STATUS_OK) <= 0.0:
        return 1
    if args.strict and analysis.warnings:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
