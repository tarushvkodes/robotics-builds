#!/usr/bin/env python3
"""3-wheel 120-degree kiwi/omni-drive kinematics, odometry, and power budget tool.

Designed for the XLeRobot Phase-2 mobile manipulator upgrade (IKEA RASKOG cart +
3x 100 mm omni wheels driven by 7.4V Feetech STS3215-C001 servos + dual SO-101 arms +
2-DOF pan/tilt camera head). Uses Python 3.11+ standard library only.

Coordinate convention (right-handed robot body frame):
  +x : forward
  +y : left
  +z : up (omega > 0 is counter-clockwise yaw)

Wheel i sits at radial distance L from the chassis origin at azimuth theta_i
(radians CCW from +x), with axle pointing radially outward and positive rolling
traction along the CCW unit tangent t_i = (-sin(theta_i), cos(theta_i)):

    w_i = (1 / R) * (-sin(theta_i) * vx + cos(theta_i) * vy + L * omega)

Note: This tool models planar kinematics, SE(2) dead-reckoning odometry, and
analytical electrical power only; cart mass, rolling resistance, carpet traction,
and tip-over dynamics are not modelled.
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import sys
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass
from fractions import Fraction
from typing import Any

DEFAULT_WHEEL_AZIMUTHS_DEG: tuple[float, float, float] = (0.0, 120.0, 240.0)
DEFAULT_WHEEL_RADIUS_M: float = 0.050  # 100 mm (4-inch) omni wheel
DEFAULT_BASE_RADIUS_M: float = 0.185  # RASKOG 35x45 cm sub-frame wheel radius
DEFAULT_MAX_WHEEL_RPM: float = (
    40.0  # Conservative loaded STS3215-C001 @ 7.4V (~77% of ~52 RPM no-load)
)
_SINGULAR_DET_EPS: float = 1e-12
_MIN_DIMENSIONLESS_DET: float = 0.25  # ~10% of ideal 120-deg |D| = 3*sqrt(3)/2 ~= 2.598
_MAX_DIMENSIONLESS_COND: float = 100.0
_PLAUSIBLE_WHEEL_RADIUS_M: tuple[float, float] = (0.02, 0.20)
_PLAUSIBLE_BASE_RADIUS_M: tuple[float, float] = (0.05, 1.00)
_MAX_SUPPORTED_RADIUS_M: float = 1000.0
_MIN_SUPPORTED_WHEEL_RAD_S: float = 1e-6
_MAX_SUPPORTED_WHEEL_RAD_S: float = 1e6
_MAX_ANGLE_DEG: float = 1e8
_MAX_ANGLE_RAD: float = 1e6
_MIN_RAIL_VOLTAGE_V: float = 1.0
_MAX_BATTERY_VOLTAGE_V: float = 100.0
_MIN_BATTERY_CAPACITY_AH: float = 1e-3
_MAX_BATTERY_CAPACITY_AH: float = 1000.0
_MAX_CURRENT_RATING_A: float = 1000.0
_MAX_BUCK_COUNT: int = 32
_MAX_CAMERA_COUNT: int = 1000
_MIN_BUCK_DROPOUT_V: float = 1.5  # Minimum step-down buck headroom (Vin >= Vout + 1.5 V)
_MAX_CONTACTOR_COIL_W: float = 50.0
_DEFAULT_CONTACTOR_COIL_W: float = 1.92  # Typical 12 V / 160 mA automotive SPST contactor coil
_STS3215_STALL_CURRENT_7V4_A: float = 2.7  # Datasheet approximation at 7.4V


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


def _require_finite(name: str, value: float) -> float:
    """Validate that a numeric input is a finite float (never bool, NaN, Inf, Mock, or overflow)."""
    if isinstance(value, bool):
        raise TypeError(f"{name} must be a finite number (got {_safe_repr(value)}).")
    if isinstance(value, float):
        try:
            val = float.__float__(value)
        except TypeError as exc:
            raise TypeError(f"{name} must be a finite number (got {_safe_repr(value)}).") from exc
    elif isinstance(value, int):
        try:
            val = float(int.__index__(value))
        except TypeError as exc:
            raise TypeError(f"{name} must be a finite number (got {_safe_repr(value)}).") from exc
        except OverflowError as exc:
            raise ValueError(f"{name} overflows IEEE-754 float: {_safe_repr(value)}.") from exc
    else:
        raise TypeError(f"{name} must be a finite number (got {_safe_repr(value)}).")
    if not math.isfinite(val):
        raise ValueError(f"{name} must be finite (got {_safe_repr(value)}).")
    return val


def _require_finite_positive(name: str, value: float) -> float:
    """Validate that a numeric input is finite and strictly > 0."""
    val = _require_finite(name, value)
    if val <= 0.0:
        raise ValueError(f"{name} must be finite and strictly positive (got {_safe_repr(value)}).")
    return val


def _require_finite_non_negative(name: str, value: float) -> float:
    """Validate that a numeric input is finite and >= 0."""
    val = _require_finite(name, value)
    if val < 0.0:
        raise ValueError(f"{name} must be finite and non-negative (got {_safe_repr(value)}).")
    return val


def _require_int_min(name: str, value: int, minimum: int) -> int:
    """Validate that a count is a real integer >= minimum (rejecting bool, float, and spoofed ints)."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{name} must be an integer >= {minimum} (got {_safe_repr(value)}).")
    try:
        ival = int.__index__(value)
    except TypeError as exc:
        raise TypeError(
            f"{name} must be an integer >= {minimum} (got {_safe_repr(value)})."
        ) from exc
    if ival < minimum:
        raise ValueError(f"{name} must be an integer >= {minimum} (got {_safe_repr(value)}).")
    return ival


def _plain_str(name: str, value: object) -> str:
    """Validate that a field is a str and coerce subclasses to a plain built-in Python str."""
    if not isinstance(value, str):
        raise TypeError(f"{name} must be a str (got {_safe_repr(value)}).")
    try:
        return str.__str__(value)
    except Exception as exc:
        raise TypeError(f"{name} must be a str (got {_safe_repr(value)}).") from exc


def _finite_float_arg(raw: str) -> float:
    """Argparse type parser that rejects NaN, Inf, and non-numeric strings (exit 2)."""
    try:
        val = float(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid float value: {raw!r}") from exc
    if not math.isfinite(val):
        raise argparse.ArgumentTypeError(f"value must be finite (got {raw!r})")
    return val


def rpm_to_rad_s(rpm: float) -> float:
    """Convert revolutions per minute to radians per second."""
    val = _require_finite("rpm", rpm)
    out = val * (2.0 * math.pi / 60.0)
    if not math.isfinite(out):
        raise ValueError(f"rpm={_safe_repr(rpm)} overflows finite rad/s.")
    return out


def rad_s_to_rpm(rad_s: float) -> float:
    """Convert radians per second to revolutions per minute."""
    val = _require_finite("rad_s", rad_s)
    out = val * (60.0 / (2.0 * math.pi))
    if not math.isfinite(out):
        raise ValueError(f"rad_s={_safe_repr(rad_s)} overflows finite RPM.")
    return out


def wrap_angle(rad: float) -> float:
    """Wrap an angle in radians into the canonical interval (-pi, pi]."""
    val = _require_finite("rad", rad)
    wrapped = (val + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        return math.pi
    return wrapped


def _matrix_1norm_3x3(matrix: Sequence[Sequence[float]]) -> float:
    """Compute the induced 1-norm (maximum absolute column sum) of a 3x3 matrix."""
    return max(abs(matrix[0][col]) + abs(matrix[1][col]) + abs(matrix[2][col]) for col in range(3))


@dataclass(frozen=True, slots=True)
class ChassisTwist:
    """Planar robot velocity in the robot body frame."""

    vx_m_s: float
    vy_m_s: float
    omega_rad_s: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "vx_m_s", _require_finite("vx_m_s", self.vx_m_s))
        object.__setattr__(self, "vy_m_s", _require_finite("vy_m_s", self.vy_m_s))
        object.__setattr__(self, "omega_rad_s", _require_finite("omega_rad_s", self.omega_rad_s))

    @property
    def linear_speed_m_s(self) -> float:
        """Euclidean translational speed magnitude in m/s."""
        return math.hypot(self.vx_m_s, self.vy_m_s)

    @property
    def heading_rad(self) -> float:
        """Translational velocity direction in robot body frame (radians)."""
        return math.atan2(self.vy_m_s, self.vx_m_s)


@dataclass(frozen=True, slots=True)
class SaturationResult:
    """Output of direction-preserving wheel velocity saturation."""

    wheel_rad_s: tuple[float, float, float]
    raw_wheel_rad_s: tuple[float, float, float]
    scale: float
    saturated: bool
    achieved_twist: ChassisTwist

    def __post_init__(self) -> None:
        for field_name in ("wheel_rad_s", "raw_wheel_rad_s"):
            raw_seq = getattr(self, field_name)
            if isinstance(raw_seq, (str, bytes, bytearray, memoryview, range)) or not isinstance(
                raw_seq, Sequence
            ):
                raise TypeError(f"{field_name} must be a 3-element sequence of finite speeds.")
            if len(raw_seq) != 3:
                raise ValueError(f"{field_name} must contain exactly 3 wheel speeds.")
            frozen = tuple(
                _require_finite(f"{field_name}[{idx}]", val) for idx, val in enumerate(raw_seq)
            )
            object.__setattr__(self, field_name, frozen)
        scale_f = _require_finite_positive("scale", self.scale)
        object.__setattr__(self, "scale", scale_f)
        if not isinstance(self.saturated, bool):
            raise TypeError(f"saturated must be a bool (got {_safe_repr(self.saturated)}).")
        if not isinstance(self.achieved_twist, ChassisTwist):
            raise TypeError(
                f"achieved_twist must be a ChassisTwist (got {_safe_repr(self.achieved_twist)})."
            )


@dataclass(frozen=True, slots=True)
class Pose2D:
    """Planar robot pose in the world frame."""

    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0
    distance_m: float = 0.0
    elapsed_s: float = 0.0

    def __post_init__(self) -> None:
        object.__setattr__(self, "x_m", _require_finite("x_m", self.x_m))
        object.__setattr__(self, "y_m", _require_finite("y_m", self.y_m))
        object.__setattr__(self, "yaw_rad", _require_finite("yaw_rad", self.yaw_rad))
        object.__setattr__(
            self, "distance_m", _require_finite_non_negative("distance_m", self.distance_m)
        )
        object.__setattr__(
            self, "elapsed_s", _require_finite_non_negative("elapsed_s", self.elapsed_s)
        )


@dataclass(frozen=True, slots=True)
class OmniBaseGeometry:
    """Physical geometry and actuator limits of a 3-wheel omni-drive base."""

    wheel_radius_m: float = DEFAULT_WHEEL_RADIUS_M
    base_radius_m: float = DEFAULT_BASE_RADIUS_M
    wheel_azimuths_rad: tuple[float, float, float] = tuple(
        math.radians(deg) for deg in DEFAULT_WHEEL_AZIMUTHS_DEG
    )
    max_wheel_rad_s: float = rpm_to_rad_s(DEFAULT_MAX_WHEEL_RPM)

    def __post_init__(self) -> None:
        wheel_r = _require_finite_positive("wheel_radius_m", self.wheel_radius_m)
        base_r = _require_finite_positive("base_radius_m", self.base_radius_m)
        if wheel_r < 1e-6:
            raise ValueError(
                f"wheel_radius_m={_safe_repr(self.wheel_radius_m)} m is below minimum physical radius 1e-6 m."
            )
        if wheel_r > _MAX_SUPPORTED_RADIUS_M:
            raise ValueError(
                f"wheel_radius_m={_safe_repr(self.wheel_radius_m)} m exceeds maximum supported physical "
                f"scale {_MAX_SUPPORTED_RADIUS_M:.1f} m (check meters vs millimeters)."
            )
        if base_r < 1e-6:
            raise ValueError(
                f"base_radius_m={_safe_repr(self.base_radius_m)} m is below minimum physical radius 1e-6 m."
            )
        if base_r > _MAX_SUPPORTED_RADIUS_M:
            raise ValueError(
                f"base_radius_m={_safe_repr(self.base_radius_m)} m exceeds maximum supported physical "
                f"scale {_MAX_SUPPORTED_RADIUS_M:.1f} m (check meters vs millimeters)."
            )
        max_w = _require_finite_positive("max_wheel_rad_s", self.max_wheel_rad_s)
        if max_w < _MIN_SUPPORTED_WHEEL_RAD_S:
            raise ValueError(
                f"max_wheel_rad_s={_safe_repr(self.max_wheel_rad_s)} rad/s is below minimum "
                f"supported physical limit {_MIN_SUPPORTED_WHEEL_RAD_S:.1e} rad/s."
            )
        if max_w > _MAX_SUPPORTED_WHEEL_RAD_S:
            raise ValueError(
                f"max_wheel_rad_s={_safe_repr(self.max_wheel_rad_s)} rad/s exceeds maximum supported "
                f"limit {_MAX_SUPPORTED_WHEEL_RAD_S:.1f} rad/s."
            )
        if isinstance(self.wheel_azimuths_rad, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            self.wheel_azimuths_rad, Sequence
        ):
            raise TypeError("wheel_azimuths_rad must be a 3-element sequence of finite angles.")
        if len(self.wheel_azimuths_rad) != 3:
            raise ValueError("wheel_azimuths_rad must contain exactly 3 angles.")
        azimuths_list: list[float] = []
        for idx, angle in enumerate(self.wheel_azimuths_rad):
            rad_val = _require_finite(f"wheel_azimuths_rad[{idx}]", angle)
            if abs(rad_val) > _MAX_ANGLE_RAD:
                raise ValueError(
                    f"wheel_azimuths_rad[{idx}]={_safe_repr(angle)} rad exceeds maximum supported "
                    f"magnitude {_MAX_ANGLE_RAD:.1e} rad."
                )
            azimuths_list.append(rad_val)
        azimuths = (azimuths_list[0], azimuths_list[1], azimuths_list[2])
        object.__setattr__(self, "wheel_radius_m", wheel_r)
        object.__setattr__(self, "base_radius_m", base_r)
        object.__setattr__(self, "max_wheel_rad_s", max_w)
        object.__setattr__(self, "wheel_azimuths_rad", azimuths)

        # Period-safe, scale-free geometric determinant |D| = |det(J) * R^3 / L|.
        geom_det = self.dimensionless_determinant()
        if not math.isfinite(geom_det) or abs(geom_det) < _MIN_DIMENSIONLESS_DET:
            raise ValueError(
                "Degenerate wheel azimuth configuration: dimensionless determinant "
                f"|D|={abs(geom_det):.3e} < {_MIN_DIMENSIONLESS_DET:.2f} "
                "(ideal 120-deg spacing gives 2.598)."
            )

        # Scale-free 1-norm condition number of the normalized Jacobian J_tilde.
        cond1 = self.dimensionless_condition_number()
        if not math.isfinite(cond1) or cond1 > _MAX_DIMENSIONLESS_COND:
            raise ValueError(
                "Degenerate wheel azimuth configuration: dimensionless Jacobian "
                f"cond_1={cond1:.2f} exceeds limit {_MAX_DIMENSIONLESS_COND:.1f}."
            )

        # Verify scaled inverse Jacobian is strictly finite without absolute-scale det bias.
        self.inverse_jacobian()

    @classmethod
    def from_degrees(
        cls,
        wheel_radius_m: float = DEFAULT_WHEEL_RADIUS_M,
        base_radius_m: float = DEFAULT_BASE_RADIUS_M,
        wheel_azimuths_deg: Sequence[float] = DEFAULT_WHEEL_AZIMUTHS_DEG,
        max_wheel_rpm: float = DEFAULT_MAX_WHEEL_RPM,
    ) -> OmniBaseGeometry:
        """Construct an OmniBaseGeometry using degree azimuths and RPM limits."""
        if isinstance(wheel_azimuths_deg, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            wheel_azimuths_deg, Sequence
        ):
            raise TypeError("wheel_azimuths_deg must be a 3-element sequence of finite angles.")
        if len(wheel_azimuths_deg) != 3:
            raise ValueError("wheel_azimuths_deg must contain exactly 3 angles.")
        deg_vals = tuple(
            _require_finite(f"wheel_azimuths_deg[{idx}]", deg)
            for idx, deg in enumerate(wheel_azimuths_deg)
        )
        rpm_val = _require_finite_positive("max_wheel_rpm", max_wheel_rpm)
        # Reduce exact degree multiples modulo 360.0 BEFORE deg -> rad so exact multiples such as
        # 360.0 * (2**51) reduce bit-exact to 0.0 and fail singularity checking without pi drift.
        reduced_deg = tuple(0.0 if (rem := deg % 360.0) == 0.0 else rem for deg in deg_vals)
        geom = cls(
            wheel_radius_m=wheel_radius_m,
            base_radius_m=base_radius_m,
            wheel_azimuths_rad=(
                math.radians(reduced_deg[0]),
                math.radians(reduced_deg[1]),
                math.radians(reduced_deg[2]),
            ),
            max_wheel_rad_s=rpm_to_rad_s(rpm_val),
        )
        for idx, deg in enumerate(deg_vals):
            if abs(deg) > _MAX_ANGLE_DEG:
                raise ValueError(
                    f"wheel_azimuths_deg[{idx}]={_safe_repr(deg)} deg exceeds maximum supported "
                    f"magnitude {_MAX_ANGLE_DEG:.1e} deg."
                )
        return geom

    def _wrapped_azimuths_rad(self) -> tuple[float, float, float]:
        return (
            wrap_angle(self.wheel_azimuths_rad[0]),
            wrap_angle(self.wheel_azimuths_rad[1]),
            wrap_angle(self.wheel_azimuths_rad[2]),
        )

    def dimensionless_determinant(self) -> float:
        """Return scale-free, period-safe geometric determinant det(J) * R^3 / L."""
        t0, t1, t2 = self._wrapped_azimuths_rad()
        d10 = wrap_angle(t1 - t0)
        d21 = wrap_angle(t2 - t1)
        d02 = wrap_angle(t0 - t2)
        return math.sin(d10) + math.sin(d21) + math.sin(d02)

    def dimensionless_jacobian(self) -> tuple[tuple[float, float, float], ...]:
        """Return the dimensionless Jacobian J_tilde with rows (-sin(t), cos(t), 1)."""
        return tuple(
            (-math.sin(theta), math.cos(theta), 1.0) for theta in self._wrapped_azimuths_rad()
        )

    def dimensionless_condition_number(self) -> float:
        """Return the 1-norm condition number kappa_1(J_tilde) (independent of L and R)."""
        j_dim = self.dimensionless_jacobian()
        j_dim_inv = _invert_3x3(j_dim)
        return _matrix_1norm_3x3(j_dim) * _matrix_1norm_3x3(j_dim_inv)

    def jacobian(self) -> tuple[tuple[float, float, float], ...]:
        """Return the 3x3 IK Jacobian J mapping (vx, vy, omega) -> (w1, w2, w3)."""
        inv_r = 1.0 / self.wheel_radius_m
        radius = self.base_radius_m
        return tuple(
            (
                -math.sin(theta) * inv_r,
                math.cos(theta) * inv_r,
                radius * inv_r,
            )
            for theta in self._wrapped_azimuths_rad()
        )

    def inverse_jacobian(
        self,
    ) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
        """Return exact J^{-1} = diag(R, R, R/L) * J_tilde^{-1} (scale-free inversion)."""
        j_dim_inv = _invert_3x3(self.dimensionless_jacobian())
        r = self.wheel_radius_m
        r_over_l = r / self.base_radius_m
        inv = (
            (j_dim_inv[0][0] * r, j_dim_inv[0][1] * r, j_dim_inv[0][2] * r),
            (j_dim_inv[1][0] * r, j_dim_inv[1][1] * r, j_dim_inv[1][2] * r),
            (
                j_dim_inv[2][0] * r_over_l,
                j_dim_inv[2][1] * r_over_l,
                j_dim_inv[2][2] * r_over_l,
            ),
        )
        if not all(math.isfinite(entry) for row in inv for entry in row):
            raise ValueError("Scale overflow: inverse Jacobian produced non-finite entries.")
        return inv

    def plausibility_warnings(self) -> tuple[str, ...]:
        """Return non-fatal warnings when dimensions look like unit typos (e.g. mm vs m)."""
        warnings: list[str] = []
        r_lo, r_hi = _PLAUSIBLE_WHEEL_RADIUS_M
        if not (r_lo <= self.wheel_radius_m <= r_hi):
            warnings.append(
                f"wheel_radius_m={_safe_repr(self.wheel_radius_m)} m is outside plausible omni-wheel "
                f"range [{r_lo:.2f}, {r_hi:.2f}] m (verify meters vs millimeters)."
            )
        l_lo, l_hi = _PLAUSIBLE_BASE_RADIUS_M
        if not (l_lo <= self.base_radius_m <= l_hi):
            warnings.append(
                f"base_radius_m={_safe_repr(self.base_radius_m)} m is outside plausible cart-base "
                f"range [{l_lo:.2f}, {l_hi:.2f}] m (verify meters vs millimeters)."
            )
        return tuple(warnings)


def _invert_3x3(
    matrix: Sequence[Sequence[float]],
) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    """Compute exact 3x3 matrix inverse via cofactors; raises ValueError if singular."""
    a00, a01, a02 = matrix[0]
    a10, a11, a12 = matrix[1]
    a20, a21, a22 = matrix[2]

    c00 = a11 * a22 - a12 * a21
    c01 = -(a10 * a22 - a12 * a20)
    c02 = a10 * a21 - a11 * a20

    c10 = -(a01 * a22 - a02 * a21)
    c11 = a00 * a22 - a02 * a20
    c12 = -(a00 * a21 - a01 * a20)

    c20 = a01 * a12 - a02 * a11
    c21 = -(a00 * a12 - a02 * a10)
    c22 = a00 * a11 - a01 * a10

    det = a00 * c00 + a01 * c01 + a02 * c02
    if not math.isfinite(det) or abs(det) < _SINGULAR_DET_EPS:
        raise ValueError(
            f"Degenerate wheel azimuth configuration: Jacobian determinant is {det:.3e}."
        )

    inv_det = 1.0 / det
    inv = (
        (c00 * inv_det, c10 * inv_det, c20 * inv_det),
        (c01 * inv_det, c11 * inv_det, c21 * inv_det),
        (c02 * inv_det, c12 * inv_det, c22 * inv_det),
    )
    if not all(math.isfinite(entry) for row in inv for entry in row):
        raise ValueError("Degenerate Jacobian produced non-finite inverse entries.")
    return inv


def inverse_kinematics(
    twist: ChassisTwist,
    geometry: OmniBaseGeometry | None = None,
) -> tuple[float, float, float]:
    """Compute unconstrained wheel angular velocities (rad/s) for a chassis twist."""
    if not isinstance(twist, ChassisTwist):
        raise TypeError(f"twist must be a ChassisTwist (got {_safe_repr(twist)}).")
    if geometry is not None and not isinstance(geometry, OmniBaseGeometry):
        raise TypeError(f"geometry must be an OmniBaseGeometry or None (got {_safe_repr(geometry)}).")
    geom = OmniBaseGeometry() if geometry is None else geometry
    j_mat = geom.jacobian()
    wheels = (
        j_mat[0][0] * twist.vx_m_s + j_mat[0][1] * twist.vy_m_s + j_mat[0][2] * twist.omega_rad_s,
        j_mat[1][0] * twist.vx_m_s + j_mat[1][1] * twist.vy_m_s + j_mat[1][2] * twist.omega_rad_s,
        j_mat[2][0] * twist.vx_m_s + j_mat[2][1] * twist.vy_m_s + j_mat[2][2] * twist.omega_rad_s,
    )
    if not all(math.isfinite(w) for w in wheels):
        raise ValueError("Non-finite wheel velocity computed in inverse_kinematics.")
    return wheels


def forward_kinematics(
    wheel_rad_s: Sequence[float],
    geometry: OmniBaseGeometry | None = None,
) -> ChassisTwist:
    """Compute chassis twist (vx, vy, omega) from 3 wheel angular velocities (rad/s)."""
    if isinstance(wheel_rad_s, (str, bytes, bytearray, memoryview, range)) or not isinstance(
        wheel_rad_s, Sequence
    ):
        raise TypeError("wheel_rad_s must be a 3-element sequence of finite wheel speeds.")
    if len(wheel_rad_s) != 3:
        raise ValueError("wheel_rad_s must contain exactly 3 wheel speeds.")
    w0 = _require_finite("wheel_rad_s[0]", wheel_rad_s[0])
    w1 = _require_finite("wheel_rad_s[1]", wheel_rad_s[1])
    w2 = _require_finite("wheel_rad_s[2]", wheel_rad_s[2])
    if geometry is not None and not isinstance(geometry, OmniBaseGeometry):
        raise TypeError(f"geometry must be an OmniBaseGeometry or None (got {_safe_repr(geometry)}).")
    geom = OmniBaseGeometry() if geometry is None else geometry
    j_inv = geom.inverse_jacobian()
    return ChassisTwist(
        vx_m_s=j_inv[0][0] * w0 + j_inv[0][1] * w1 + j_inv[0][2] * w2,
        vy_m_s=j_inv[1][0] * w0 + j_inv[1][1] * w1 + j_inv[1][2] * w2,
        omega_rad_s=j_inv[2][0] * w0 + j_inv[2][1] * w1 + j_inv[2][2] * w2,
    )


def saturate_wheel_speeds(
    twist: ChassisTwist,
    geometry: OmniBaseGeometry | None = None,
) -> SaturationResult:
    """Compute IK wheel speeds with uniform direction-preserving saturation scaling.

    When any wheel exceeds ``geometry.max_wheel_rad_s``, all three wheel speeds are
    scaled down by the same factor ``s = max_wheel_rad_s / max(|w_i|)``. Because the
    kinematic Jacobian is linear, this preserves exact translation heading and path
    curvature (omega / ||v||) instead of veering off course like per-wheel clamping.
    """
    if not isinstance(twist, ChassisTwist):
        raise TypeError(f"twist must be a ChassisTwist (got {_safe_repr(twist)}).")
    if geometry is not None and not isinstance(geometry, OmniBaseGeometry):
        raise TypeError(f"geometry must be an OmniBaseGeometry or None (got {_safe_repr(geometry)}).")
    geom = OmniBaseGeometry() if geometry is None else geometry
    raw = inverse_kinematics(twist, geom)
    if not all(math.isfinite(w) for w in raw):
        raise ValueError("Non-finite wheel command; refusing to saturate.")
    peak = max(abs(w) for w in raw)
    if not math.isfinite(peak):
        raise ValueError("Non-finite peak wheel speed; refusing to saturate.")

    if peak > geom.max_wheel_rad_s:
        scale = geom.max_wheel_rad_s / peak
        max_w = geom.max_wheel_rad_s
        scaled = (
            0.0 if raw[0] == 0.0 else math.copysign(min(abs(raw[0] * scale), max_w), raw[0]),
            0.0 if raw[1] == 0.0 else math.copysign(min(abs(raw[1] * scale), max_w), raw[1]),
            0.0 if raw[2] == 0.0 else math.copysign(min(abs(raw[2] * scale), max_w), raw[2]),
        )
        saturated = True
    else:
        scale = 1.0
        scaled = raw
        saturated = False

    achieved = forward_kinematics(scaled, geom)
    return SaturationResult(
        wheel_rad_s=scaled,
        raw_wheel_rad_s=raw,
        scale=scale,
        saturated=saturated,
        achieved_twist=achieved,
    )


class OmniOdometry:
    """Exact SE(2) dead-reckoning odometry integrator for a 3-wheel omni base."""

    def __init__(
        self,
        geometry: OmniBaseGeometry | None = None,
        initial_pose: Pose2D | None = None,
    ) -> None:
        if geometry is not None and not isinstance(geometry, OmniBaseGeometry):
            raise TypeError(
                f"geometry must be an OmniBaseGeometry or None (got {_safe_repr(geometry)})."
            )
        if initial_pose is not None and not isinstance(initial_pose, Pose2D):
            raise TypeError(
                f"initial_pose must be a Pose2D or None (got {_safe_repr(initial_pose)})."
            )
        self.geometry = OmniBaseGeometry() if geometry is None else geometry
        self.pose = Pose2D() if initial_pose is None else initial_pose

    def step_twist(self, twist: ChassisTwist, dt_s: float) -> Pose2D:
        """Integrate one timestep using exact SE(2) constant-twist kinematics."""
        if not isinstance(twist, ChassisTwist):
            raise TypeError(f"twist must be a ChassisTwist (got {_safe_repr(twist)}).")
        dt = _require_finite_non_negative("dt_s", dt_s)
        vx = _require_finite("twist.vx_m_s", twist.vx_m_s)
        vy = _require_finite("twist.vy_m_s", twist.vy_m_s)
        omega = _require_finite("twist.omega_rad_s", twist.omega_rad_s)
        if dt == 0.0:
            return self.pose

        dtheta = omega * dt
        _require_finite("dtheta", dtheta)
        if abs(dtheta) > 1e-9:
            sin_dt = math.sin(dtheta)
            sin_half = math.sin(0.5 * dtheta)
            one_minus_cos = 2.0 * sin_half * sin_half
            dx_body = (vx * sin_dt - vy * one_minus_cos) / omega
            dy_body = (vx * one_minus_cos + vy * sin_dt) / omega
        else:
            # Smooth Taylor expansion around dtheta = 0 avoids 0/0 cancellation.
            half_dtheta = 0.5 * dtheta
            dx_body = (vx - vy * half_dtheta) * dt
            dy_body = (vy + vx * half_dtheta) * dt

        cos_yaw = math.cos(self.pose.yaw_rad)
        sin_yaw = math.sin(self.pose.yaw_rad)
        dx_world = dx_body * cos_yaw - dy_body * sin_yaw
        dy_world = dx_body * sin_yaw + dy_body * cos_yaw

        arc_step_m = math.hypot(vx, vy) * dt
        next_pose = Pose2D(
            x_m=self.pose.x_m + dx_world,
            y_m=self.pose.y_m + dy_world,
            yaw_rad=wrap_angle(self.pose.yaw_rad + dtheta),
            distance_m=self.pose.distance_m + arc_step_m,
            elapsed_s=self.pose.elapsed_s + dt,
        )
        self.pose = next_pose
        return self.pose

    def step_wheels(self, wheel_rad_s: Sequence[float], dt_s: float) -> Pose2D:
        """Integrate one timestep from measured wheel angular speeds (rad/s)."""
        twist = forward_kinematics(wheel_rad_s, self.geometry)
        return self.step_twist(twist, dt_s)

    def integrate_wheel_trajectory(
        self,
        steps: Iterable[tuple[Sequence[float], float]],
    ) -> list[Pose2D]:
        """Integrate a sequence of ``(wheel_rad_s, dt_s)`` samples, returning poses."""
        history: list[Pose2D] = [self.pose]
        for wheel_speeds, dt_s in steps:
            history.append(self.step_wheels(wheel_speeds, dt_s))
        return history


@dataclass(frozen=True, slots=True)
class PowerProfile:
    """Duty-cycle load profile for XLeRobot runtime estimation."""

    name: str
    description: str
    arm_duty: float
    base_duty: float
    head_duty: float
    sbc_load_w: float
    camera_count: int = 3
    include_onboard_sbc: bool = True

    def __post_init__(self) -> None:
        clean_name = _plain_str("name", self.name).strip()
        if not clean_name:
            raise ValueError("name must be a non-empty string.")
        object.__setattr__(self, "name", clean_name)
        object.__setattr__(self, "description", _plain_str("description", self.description))
        for label, duty in (
            ("arm_duty", self.arm_duty),
            ("base_duty", self.base_duty),
            ("head_duty", self.head_duty),
        ):
            val = _require_finite(label, duty)
            if not (0.0 <= val <= 1.0):
                raise ValueError(f"{label} must be within [0.0, 1.0] (got {_safe_repr(duty)}).")
            object.__setattr__(self, label, val)
        object.__setattr__(
            self, "sbc_load_w", _require_finite_non_negative("sbc_load_w", self.sbc_load_w)
        )
        cams = _require_int_min("camera_count", self.camera_count, 0)
        if cams > _MAX_CAMERA_COUNT:
            raise ValueError(
                f"camera_count={_safe_repr(self.camera_count)} exceeds supported limit {_MAX_CAMERA_COUNT}."
            )
        object.__setattr__(self, "camera_count", cams)
        if not isinstance(self.include_onboard_sbc, bool):
            raise TypeError(
                f"include_onboard_sbc must be a bool (got {_safe_repr(self.include_onboard_sbc)})."
            )


class _FrozenMapping(dict[Any, Any]):
    """Immutable, picklable, deepcopy-compatible, JSON-serializable mapping."""

    __slots__ = ("_frozen",)

    def __init__(self, items: Any = (), /, **kwargs: Any) -> None:
        if getattr(self, "_frozen", False):
            raise AttributeError("_FrozenMapping is immutable")
        dict.__init__(self, items, **kwargs)
        object.__setattr__(self, "_frozen", True)

    def _immutable(self, *args: Any, **kwargs: Any) -> Any:
        raise TypeError("_FrozenMapping is immutable")

    __setitem__ = _immutable
    __delitem__ = _immutable
    pop = _immutable  # type: ignore[assignment]
    popitem = _immutable  # type: ignore[assignment]
    clear = _immutable
    update = _immutable  # type: ignore[assignment]
    setdefault = _immutable  # type: ignore[assignment]
    __ior__ = _immutable  # type: ignore[assignment]

    def __hash__(self) -> int:  # type: ignore[override]
        return hash(frozenset(dict.items(self)))

    def __repr__(self) -> str:
        return f"_FrozenMapping({dict.__repr__(self)})"

    def __setattr__(self, name: str, value: Any) -> None:
        raise AttributeError("_FrozenMapping is immutable")

    def __delattr__(self, name: str) -> None:
        raise AttributeError("_FrozenMapping is immutable")

    def __reduce_ex__(self, protocol: Any) -> tuple[Any, ...]:
        return (_FrozenMapping, (tuple(dict.items(self)),))

    def __reduce__(self) -> tuple[Any, ...]:
        return (_FrozenMapping, (tuple(dict.items(self)),))

    def __copy__(self) -> _FrozenMapping:
        return _FrozenMapping(dict.items(self))

    def __deepcopy__(self, memo: dict[int, Any]) -> _FrozenMapping:
        dup = _FrozenMapping(
            (copy.deepcopy(k, memo), copy.deepcopy(v, memo)) for k, v in dict.items(self)
        )
        memo[id(self)] = dup
        return dup


POWER_PROFILES: Mapping[str, PowerProfile] = _FrozenMapping(
    {
        "idle_standby": PowerProfile(
            name="idle_standby",
            description="Arms holding pose, base parked, cameras streaming over Wi-Fi",
            arm_duty=0.10,
            base_duty=0.00,
            head_duty=0.05,
            sbc_load_w=5.5,
        ),
        "chore_teleop": PowerProfile(
            name="chore_teleop",
            description="Active bimanual household chore with intermittent omni-base moves",
            arm_duty=0.45,
            base_duty=0.30,
            head_duty=0.25,
            sbc_load_w=8.0,
        ),
        "heavy_navigation": PowerProfile(
            name="heavy_navigation",
            description="Sustained mobile navigation + active dual-arm manipulation",
            arm_duty=0.65,
            base_duty=0.75,
            head_duty=0.40,
            sbc_load_w=10.0,
        ),
    }
)


@dataclass(frozen=True, slots=True)
class BatterySpec:
    """Onboard battery, converter efficiency, and protection ratings.

    Default BOM configuration uses two independent 12V->7.4V/10A servo buck rails
    (Buck #1A for dual SO-101 arms + Buck #1B for omni base & pan/tilt head),
    a dedicated 12V->5V/5A USB-C PD buck (Buck #2) for the Raspberry Pi 5, and
    a dedicated 12V->5V/5A DC-DC buck (Buck #3, XLE-10C) for the Powered 7-Port
    USB 3.0 Hub so no consumer logic peripheral ever touches raw 14.6V pack charge.
    """

    nominal_voltage_v: float = 12.8  # 4S LiFePO4 (12V 12Ah pack)
    capacity_ah: float = 12.0
    usable_dod: float = 0.90  # Conservative usable depth-of-discharge
    bms_max_current_a: float = 20.0
    fuse_rating_a: float = 15.0  # Servo branch blade fuse (Buck #1A + Buck #1B via 40A contactor)
    logic_fuse_rating_a: float = 5.0  # Unswitched logic branch blade fuse (Buck #2 + Buck #3)
    servo_rail_v: float = 7.4
    servo_buck_max_a: float = 10.0
    servo_buck_count: int = 2
    servo_buck_efficiency: float = 0.88
    logic_rail_v: float = 5.0
    logic_buck_max_a: float = 5.0
    logic_buck_efficiency: float = 0.90
    hub_buck_max_a: float = 5.0
    hub_buck_efficiency: float = 0.90
    contactor_coil_w: float = _DEFAULT_CONTACTOR_COIL_W

    def __post_init__(self) -> None:
        v_nom = _require_finite_positive("nominal_voltage_v", self.nominal_voltage_v)
        if v_nom > _MAX_BATTERY_VOLTAGE_V:
            raise ValueError(
                f"nominal_voltage_v={_safe_repr(self.nominal_voltage_v)} V exceeds supported limit "
                f"{_MAX_BATTERY_VOLTAGE_V:.1f} V."
            )
        object.__setattr__(self, "nominal_voltage_v", v_nom)
        cap_ah = _require_finite_positive("capacity_ah", self.capacity_ah)
        if cap_ah < _MIN_BATTERY_CAPACITY_AH:
            raise ValueError(
                f"capacity_ah={_safe_repr(self.capacity_ah)} Ah is below minimum supported "
                f"capacity {_MIN_BATTERY_CAPACITY_AH:.3f} Ah."
            )
        if cap_ah > _MAX_BATTERY_CAPACITY_AH:
            raise ValueError(
                f"capacity_ah={_safe_repr(self.capacity_ah)} Ah exceeds supported limit "
                f"{_MAX_BATTERY_CAPACITY_AH:.1f} Ah."
            )
        object.__setattr__(self, "capacity_ah", cap_ah)
        for label, cur in (
            ("bms_max_current_a", self.bms_max_current_a),
            ("fuse_rating_a", self.fuse_rating_a),
            ("logic_fuse_rating_a", self.logic_fuse_rating_a),
            ("servo_buck_max_a", self.servo_buck_max_a),
            ("logic_buck_max_a", self.logic_buck_max_a),
            ("hub_buck_max_a", self.hub_buck_max_a),
        ):
            val = _require_finite_positive(label, cur)
            if val > _MAX_CURRENT_RATING_A:
                raise ValueError(
                    f"{label}={_safe_repr(cur)} A exceeds supported limit {_MAX_CURRENT_RATING_A:.1f} A."
                )
            object.__setattr__(self, label, val)
        for label, rail_v in (("servo_rail_v", self.servo_rail_v), ("logic_rail_v", self.logic_rail_v)):
            val = _require_finite_positive(label, rail_v)
            if val < _MIN_RAIL_VOLTAGE_V or val > _MAX_BATTERY_VOLTAGE_V:
                raise ValueError(
                    f"{label}={_safe_repr(rail_v)} V must be within [{_MIN_RAIL_VOLTAGE_V:.1f}, "
                    f"{_MAX_BATTERY_VOLTAGE_V:.1f}] V."
                )
            min_in_v = val + _MIN_BUCK_DROPOUT_V
            if v_nom < min_in_v:
                raise ValueError(
                    f"nominal_voltage_v={v_nom:.2f} V cannot step-down regulate {label}={val:.2f} V "
                    f"(requires >= {min_in_v:.2f} V including {_MIN_BUCK_DROPOUT_V:.1f} V buck headroom)."
                )
            object.__setattr__(self, label, val)
        coil_w = _require_finite_non_negative("contactor_coil_w", self.contactor_coil_w)
        if coil_w > _MAX_CONTACTOR_COIL_W:
            raise ValueError(
                f"contactor_coil_w={_safe_repr(self.contactor_coil_w)} W exceeds supported limit "
                f"{_MAX_CONTACTOR_COIL_W:.1f} W."
            )
        object.__setattr__(self, "contactor_coil_w", coil_w)
        buck_n = _require_int_min("servo_buck_count", self.servo_buck_count, 1)
        if buck_n > _MAX_BUCK_COUNT:
            raise ValueError(
                f"servo_buck_count={_safe_repr(self.servo_buck_count)} exceeds limit {_MAX_BUCK_COUNT}."
            )
        object.__setattr__(self, "servo_buck_count", buck_n)

        for label, frac in (
            ("usable_dod", self.usable_dod),
            ("servo_buck_efficiency", self.servo_buck_efficiency),
            ("logic_buck_efficiency", self.logic_buck_efficiency),
            ("hub_buck_efficiency", self.hub_buck_efficiency),
        ):
            val = _require_finite(label, frac)
            if not (0.0 < val <= 1.0):
                raise ValueError(f"{label} must be finite and in (0, 1] (got {_safe_repr(frac)}).")
            object.__setattr__(self, label, val)

        if not math.isfinite(self.nominal_wh) or not math.isfinite(self.usable_wh):
            raise ValueError("Battery energy calculation overflowed to non-finite Wh.")

    @property
    def nominal_wh(self) -> float:
        """Total nameplate energy in Watt-hours."""
        return self.nominal_voltage_v * self.capacity_ah

    @property
    def usable_wh(self) -> float:
        """Usable energy in Watt-hours after depth-of-discharge reserve."""
        return self.nominal_wh * self.usable_dod


@dataclass(frozen=True, slots=True)
class PowerBudgetReport:
    """Analytical power consumption, runtime, and safety margin report."""

    profile_name: str
    subsystem_load_w: Mapping[str, float]
    total_load_w: float
    battery_avg_power_w: float
    battery_avg_current_a: float
    servo_rail_avg_current_a: float
    servo_rail_peak_current_a: float
    logic_rail_avg_current_a: float
    logic_rail_peak_current_a: float
    servo_branch_peak_current_a: float
    logic_branch_peak_current_a: float
    battery_peak_current_a: float
    stall_servo_current_a: float
    stall_battery_current_a: float
    usable_energy_wh: float
    estimated_runtime_hours: float
    estimated_runtime_minutes: float
    warnings: tuple[str, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "profile_name", _plain_str("profile_name", self.profile_name))
        if not isinstance(self.subsystem_load_w, Mapping):
            raise TypeError(
                f"subsystem_load_w must be a mapping (got {_safe_repr(self.subsystem_load_w)})."
            )
        frozen_loads = _FrozenMapping(
            (_plain_str("subsystem_load_w key", k), _require_finite("subsystem_load_w value", v))
            for k, v in self.subsystem_load_w.items()
        )
        object.__setattr__(self, "subsystem_load_w", frozen_loads)
        for field_name in (
            "total_load_w",
            "battery_avg_power_w",
            "battery_avg_current_a",
            "servo_rail_avg_current_a",
            "servo_rail_peak_current_a",
            "logic_rail_avg_current_a",
            "logic_rail_peak_current_a",
            "servo_branch_peak_current_a",
            "logic_branch_peak_current_a",
            "battery_peak_current_a",
            "stall_servo_current_a",
            "stall_battery_current_a",
            "usable_energy_wh",
            "estimated_runtime_hours",
            "estimated_runtime_minutes",
        ):
            object.__setattr__(self, field_name, _require_finite(field_name, getattr(self, field_name)))
        if isinstance(self.warnings, (str, bytes, bytearray, memoryview, range)) or not isinstance(
            self.warnings, Sequence
        ):
            raise TypeError(f"warnings must be a sequence of strings (got {_safe_repr(self.warnings)}).")
        object.__setattr__(
            self,
            "warnings",
            tuple(_plain_str("warnings entry", w) for w in self.warnings),
        )

    def to_dict(self) -> dict[str, Any]:
        """Serialize to a JSON-safe plain dict (converting immutable mapping views cleanly)."""
        return {
            "profile_name": self.profile_name,
            "subsystem_load_w": dict(self.subsystem_load_w),
            "total_load_w": self.total_load_w,
            "battery_avg_power_w": self.battery_avg_power_w,
            "battery_avg_current_a": self.battery_avg_current_a,
            "servo_rail_avg_current_a": self.servo_rail_avg_current_a,
            "servo_rail_peak_current_a": self.servo_rail_peak_current_a,
            "logic_rail_avg_current_a": self.logic_rail_avg_current_a,
            "logic_rail_peak_current_a": self.logic_rail_peak_current_a,
            "servo_branch_peak_current_a": self.servo_branch_peak_current_a,
            "logic_branch_peak_current_a": self.logic_branch_peak_current_a,
            "battery_peak_current_a": self.battery_peak_current_a,
            "stall_servo_current_a": self.stall_servo_current_a,
            "stall_battery_current_a": self.stall_battery_current_a,
            "usable_energy_wh": self.usable_energy_wh,
            "estimated_runtime_hours": self.estimated_runtime_hours,
            "estimated_runtime_minutes": self.estimated_runtime_minutes,
            "warnings": list(self.warnings),
        }


def estimate_power_budget(
    profile: str | PowerProfile = "chore_teleop",
    battery: BatterySpec | None = None,
    *,
    include_onboard_sbc: bool | None = None,
) -> PowerBudgetReport:
    """Calculate analytical power budget and battery runtime for XLeRobot.

    Servo current baselines reflect 7.4V Feetech STS3215 serial-bus servos:
      - Arm servo (x12): 0.06 A idle / 0.55 A active manipulation / 1.10 A typical burst
      - Base wheel servo (x3): 0.06 A idle / 1.15 A driving / 1.80 A typical burst
      - Head pan/tilt servo (x2): 0.05 A idle / 0.35 A active / 0.70 A typical burst
      - Hard stall reference: ~2.7 A/servo at 7.4V (datasheet approximation)
    """
    if isinstance(profile, str):
        try:
            profile_key = str.__str__(profile)
        except Exception:  # noqa: BLE001
            profile_key = None
        if profile_key is None or profile_key not in POWER_PROFILES:
            valid = ", ".join(sorted(POWER_PROFILES))
            raise ValueError(f"Unknown power profile {_safe_repr(profile)}. Valid profiles: {valid}.")
        prof = POWER_PROFILES[profile_key]
    elif isinstance(profile, PowerProfile):
        prof = profile
    else:
        raise TypeError(
            f"profile must be a profile name (str) or PowerProfile (got {_safe_repr(profile)})."
        )

    for label, duty in (
        ("arm_duty", prof.arm_duty),
        ("base_duty", prof.base_duty),
        ("head_duty", prof.head_duty),
    ):
        val = _require_finite(label, duty)
        if not (0.0 <= val <= 1.0):
            raise ValueError(f"{label} must be within [0.0, 1.0] (got {_safe_repr(duty)}).")
    _require_finite_non_negative("sbc_load_w", prof.sbc_load_w)
    _require_int_min("camera_count", prof.camera_count, 0)

    if include_onboard_sbc is not None and not isinstance(include_onboard_sbc, bool):
        raise TypeError(
            f"include_onboard_sbc must be a bool or None (got {_safe_repr(include_onboard_sbc)})."
        )
    if battery is not None and not isinstance(battery, BatterySpec):
        raise TypeError(f"battery must be a BatterySpec or None (got {_safe_repr(battery)}).")
    bat = BatterySpec() if battery is None else battery
    use_sbc = prof.include_onboard_sbc if include_onboard_sbc is None else include_onboard_sbc

    v_servo = bat.servo_rail_v
    arms_avg_a = 12 * (0.06 + (0.55 - 0.06) * prof.arm_duty)
    base_avg_a = 3 * (0.06 + (1.15 - 0.06) * prof.base_duty)
    head_avg_a = 2 * (0.05 + (0.35 - 0.05) * prof.head_duty)

    arms_w = arms_avg_a * v_servo
    base_w = base_avg_a * v_servo
    head_w = head_avg_a * v_servo

    sbc_w = prof.sbc_load_w if use_sbc else 0.0
    cameras_w = prof.camera_count * 1.6  # ~320 mA @ 5V per 1080p UVC module
    driver_boards_and_hub_w = 1.5  # 3x Waveshare UART boards + 5V powered USB 3.0 hub quiescent

    # Split-branch wiring (XLEROBOT-BUILD.md):
    # - Master 30A+ DC battery disconnect ahead of BOTH fuses.
    # - Servo branch (15 A fuse, >=14 AWG): 40A DC contactor (driven by NC waist E-stop
    #   with 1N4007 flyback diode) -> Buck #1A (arms) + Buck #1B (base + head) at 7.4 V.
    # - Logic branch (5 A fuse, >=18 AWG, unswitched ahead of contactor):
    #   * Continuous 12 V / ~160 mA (1.92 W) contactor coil feed through the NC waist E-stop.
    #   * With onboard Pi 5 (use_sbc=True): 5V/5A Buck #2 feeds Pi 5 + UVC cameras on Pi
    #     root ports; 5V/5A Buck #3 (XLE-10C, >=15V input) feeds Powered 7-Port USB 3.0 Hub
    #     + 3x Waveshare UART boards at regulated 5.0 V.
    #   * Laptop-on-shelf (use_sbc=False): Pi 5 and 5V Buck #2 are absent (0 A on Buck #2);
    #     UVC cameras + UART boards run from the Powered 7-Port USB 3.0 Hub fed by Buck #3
    #     at hub_buck_efficiency (never raw 14.6V pack voltage).
    servo_rail_w = arms_w + base_w + head_w
    logic_5v_avg_w = (sbc_w + cameras_w) if use_sbc else 0.0
    hub_5v_avg_w = driver_boards_and_hub_w if use_sbc else (cameras_w + driver_boards_and_hub_w)
    coil_w = bat.contactor_coil_w
    total_load_w = servo_rail_w + logic_5v_avg_w + hub_5v_avg_w + coil_w

    battery_servo_w = servo_rail_w / bat.servo_buck_efficiency
    battery_logic_w = (
        logic_5v_avg_w / bat.logic_buck_efficiency
        + hub_5v_avg_w / bat.hub_buck_efficiency
        + coil_w
    )
    battery_avg_power_w = battery_servo_w + battery_logic_w
    battery_avg_current_a = battery_avg_power_w / bat.nominal_voltage_v

    servo_rail_avg_a = servo_rail_w / v_servo
    # Typical concurrent transient peak (always >= profile-scaled average draw):
    # 4 loaded arm joints + 3 driving wheels + 1 active head, floored by profile averages.
    arms_peak_a = max(arms_avg_a, 4 * 1.10 + 8 * 0.15)  # >= 5.60 A on Buck #1A (arms)
    base_head_peak_a = max(
        base_avg_a + head_avg_a, (3 * 1.80) + (1 * 0.70 + 1 * 0.05)
    )  # >= 6.15 A on Buck #1B (base + head)
    servo_rail_peak_a = max(servo_rail_avg_a, arms_peak_a + base_head_peak_a)
    servo_peak_w = servo_rail_peak_a * v_servo
    logic_5v_peak_w = (
        max(logic_5v_avg_w, max(12.0, sbc_w) + prof.camera_count * 2.0) if use_sbc else 0.0
    )
    hub_5v_peak_w = max(hub_5v_avg_w, 2.0 if use_sbc else (prof.camera_count * 2.0 + 2.0))

    servo_branch_peak_w = servo_peak_w / bat.servo_buck_efficiency
    logic_branch_peak_w = (
        logic_5v_peak_w / bat.logic_buck_efficiency
        + hub_5v_peak_w / bat.hub_buck_efficiency
        + coil_w
    )
    servo_branch_peak_a = servo_branch_peak_w / bat.nominal_voltage_v
    logic_branch_peak_a = logic_branch_peak_w / bat.nominal_voltage_v
    battery_peak_current_a = servo_branch_peak_a + logic_branch_peak_a

    # Hard-stall reference: 6 gravity-loaded arm joints + 3 stalled omni wheels @ ~2.7 A each.
    stall_servo_a = 9 * _STS3215_STALL_CURRENT_7V4_A
    stall_battery_w = (stall_servo_a * v_servo) / bat.servo_buck_efficiency + logic_branch_peak_w
    stall_battery_a = stall_battery_w / bat.nominal_voltage_v

    logic_rail_avg_a = logic_5v_avg_w / bat.logic_rail_v
    logic_rail_peak_a = logic_5v_peak_w / bat.logic_rail_v
    hub_rail_avg_a = hub_5v_avg_w / bat.logic_rail_v
    hub_rail_peak_a = hub_5v_peak_w / bat.logic_rail_v

    runtime_hours = bat.usable_wh / battery_avg_power_w
    runtime_minutes = runtime_hours * 60.0

    for metric_name, metric_val in (
        ("total_load_w", total_load_w),
        ("battery_avg_power_w", battery_avg_power_w),
        ("battery_avg_current_a", battery_avg_current_a),
        ("servo_rail_avg_current_a", servo_rail_avg_a),
        ("servo_rail_peak_current_a", servo_rail_peak_a),
        ("logic_rail_avg_current_a", logic_rail_avg_a),
        ("logic_rail_peak_current_a", logic_rail_peak_a),
        ("hub_rail_avg_current_a", hub_rail_avg_a),
        ("hub_rail_peak_current_a", hub_rail_peak_a),
        ("servo_branch_peak_current_a", servo_branch_peak_a),
        ("logic_branch_peak_current_a", logic_branch_peak_a),
        ("battery_peak_current_a", battery_peak_current_a),
        ("stall_battery_current_a", stall_battery_a),
        ("usable_energy_wh", bat.usable_wh),
        ("estimated_runtime_hours", runtime_hours),
        ("estimated_runtime_minutes", runtime_minutes),
    ):
        if not math.isfinite(metric_val):
            raise ValueError(f"Power budget overflowed: {metric_name} is non-finite.")

    warnings: list[str] = []
    total_servo_buck_a = bat.servo_buck_count * bat.servo_buck_max_a
    base_head_avg_a = base_avg_a + head_avg_a
    if servo_rail_avg_a > total_servo_buck_a:
        warnings.append(
            f"Average servo rail current ({servo_rail_avg_a:.2f} A) exceeds combined "
            f"{bat.servo_buck_count}x {bat.servo_buck_max_a:.1f} A buck rating."
        )
    elif bat.servo_buck_count > 1 and max(arms_avg_a, base_head_avg_a) > bat.servo_buck_max_a:
        branch_avg_a = max(arms_avg_a, base_head_avg_a)
        branch_label = "Buck #1A (arms)" if arms_avg_a >= base_head_avg_a else "Buck #1B (base + head)"
        warnings.append(
            f"Single-branch average servo current on {branch_label} ({branch_avg_a:.2f} A) exceeds "
            f"per-buck {bat.servo_buck_max_a:.1f} A continuous rating."
        )
    if bat.servo_buck_count == 1:
        if servo_rail_peak_a > bat.servo_buck_max_a:
            warnings.append(
                f"Typical peak servo rail surge ({servo_rail_peak_a:.2f} A) exceeds single "
                f"{bat.servo_buck_max_a:.1f} A buck; split arms and omni-base onto two "
                f"independent 7.4V/10A bucks."
            )
    else:
        if servo_rail_peak_a > total_servo_buck_a:
            warnings.append(
                f"Typical peak servo rail surge ({servo_rail_peak_a:.2f} A) exceeds combined "
                f"{bat.servo_buck_count}x {bat.servo_buck_max_a:.1f} A buck capacity."
            )
        elif max(arms_peak_a, base_head_peak_a) > bat.servo_buck_max_a:
            warnings.append(
                f"Single-branch servo peak ({max(arms_peak_a, base_head_peak_a):.2f} A) exceeds "
                f"per-buck {bat.servo_buck_max_a:.1f} A rating."
            )
    if logic_rail_avg_a > bat.logic_buck_max_a:
        warnings.append(
            f"Average 5V logic rail current ({logic_rail_avg_a:.2f} A) exceeds "
            f"{bat.logic_buck_max_a:.1f} A buck rating."
        )
    if logic_rail_peak_a > bat.logic_buck_max_a:
        warnings.append(
            f"Peak 5V logic rail current ({logic_rail_peak_a:.2f} A) exceeds "
            f"{bat.logic_buck_max_a:.1f} A buck rating; power USB hub from dedicated Buck #3."
        )
    if hub_rail_avg_a > bat.hub_buck_max_a:
        warnings.append(
            f"Average 5V USB hub rail current ({hub_rail_avg_a:.2f} A) exceeds "
            f"{bat.hub_buck_max_a:.1f} A Buck #3 continuous rating."
        )
    if hub_rail_peak_a > bat.hub_buck_max_a:
        warnings.append(
            f"Peak 5V USB hub rail current ({hub_rail_peak_a:.2f} A) exceeds "
            f"{bat.hub_buck_max_a:.1f} A Buck #3 rating."
        )
    if servo_branch_peak_a > bat.fuse_rating_a:
        warnings.append(
            f"Typical peak servo-branch battery draw ({servo_branch_peak_a:.2f} A) exceeds "
            f"{bat.fuse_rating_a:.1f} A servo-branch fuse rating."
        )
    if logic_branch_peak_a > bat.logic_fuse_rating_a:
        warnings.append(
            f"Typical peak logic-branch battery draw ({logic_branch_peak_a:.2f} A) exceeds "
            f"{bat.logic_fuse_rating_a:.1f} A logic-branch fuse rating."
        )
    if battery_peak_current_a > bat.bms_max_current_a:
        warnings.append(
            f"Typical peak battery draw ({battery_peak_current_a:.2f} A) exceeds "
            f"{bat.bms_max_current_a:.1f} A BMS limit."
        )

    return PowerBudgetReport(
        profile_name=prof.name,
        subsystem_load_w={
            "dual_so101_arms_w": round(arms_w, 3),
            "omni_base_motors_w": round(base_w, 3),
            "pan_tilt_head_w": round(head_w, 3),
            "onboard_sbc_w": round(sbc_w, 3),
            "usb_cameras_w": round(cameras_w, 3),
            "drivers_and_hub_w": round(driver_boards_and_hub_w, 3),
            "contactor_coil_w": round(coil_w, 3),
        },
        total_load_w=round(total_load_w, 3),
        battery_avg_power_w=round(battery_avg_power_w, 3),
        battery_avg_current_a=round(battery_avg_current_a, 3),
        servo_rail_avg_current_a=round(servo_rail_avg_a, 3),
        servo_rail_peak_current_a=round(servo_rail_peak_a, 3),
        logic_rail_avg_current_a=round(logic_rail_avg_a, 3),
        logic_rail_peak_current_a=round(logic_rail_peak_a, 3),
        servo_branch_peak_current_a=round(servo_branch_peak_a, 3),
        logic_branch_peak_current_a=round(logic_branch_peak_a, 3),
        battery_peak_current_a=round(battery_peak_current_a, 3),
        stall_servo_current_a=round(stall_servo_a, 3),
        stall_battery_current_a=round(stall_battery_a, 3),
        usable_energy_wh=round(bat.usable_wh, 3),
        estimated_runtime_hours=round(runtime_hours, 3),
        estimated_runtime_minutes=round(runtime_minutes, 1),
        warnings=tuple(warnings),
    )


def run_demo_payload(
    geometry: OmniBaseGeometry,
    battery: BatterySpec,
) -> dict[str, object]:
    """Build structured demonstration output for IK/FK, saturation, odometry, and power."""
    if not isinstance(geometry, OmniBaseGeometry):
        raise TypeError(f"geometry must be an OmniBaseGeometry (got {_safe_repr(geometry)}).")
    if not isinstance(battery, BatterySpec):
        raise TypeError(f"battery must be a BatterySpec (got {_safe_repr(battery)}).")
    sample_twists = {
        "forward": ChassisTwist(0.20, 0.00, 0.00),
        "strafe_left": ChassisTwist(0.00, 0.20, 0.00),
        "spin_ccw": ChassisTwist(0.00, 0.00, 0.80),
        "diagonal_arc": ChassisTwist(0.15, -0.10, 0.35),
    }

    kinematics_demo: dict[str, object] = {}
    for label, twist in sample_twists.items():
        wheels = inverse_kinematics(twist, geometry)
        recovered = forward_kinematics(wheels, geometry)
        err = max(
            abs(recovered.vx_m_s - twist.vx_m_s),
            abs(recovered.vy_m_s - twist.vy_m_s),
            abs(recovered.omega_rad_s - twist.omega_rad_s),
        )
        kinematics_demo[label] = {
            "command_twist": asdict(twist),
            "wheel_rad_s": [round(w, 6) for w in wheels],
            "wheel_rpm": [round(rad_s_to_rpm(w), 3) for w in wheels],
            "recovered_twist": asdict(recovered),
            "round_trip_max_error": err,
        }

    overspeed_cmd = ChassisTwist(0.40, -0.25, 1.20)
    sat = saturate_wheel_speeds(overspeed_cmd, geometry)
    heading_error_rad = abs(wrap_angle(sat.achieved_twist.heading_rad - overspeed_cmd.heading_rad))

    # Closed-loop square chore trajectory: 0.5 m forward, left, back, right + 360 deg spin.
    odom = OmniOdometry(geometry)
    segments = [
        (ChassisTwist(0.25, 0.00, 0.00), 2.0),
        (ChassisTwist(0.00, 0.25, 0.00), 2.0),
        (ChassisTwist(-0.25, 0.00, 0.00), 2.0),
        (ChassisTwist(0.00, -0.25, 0.00), 2.0),
        (ChassisTwist(0.00, 0.00, math.pi / 2.0), 4.0),
    ]
    for seg_twist, duration_s in segments:
        wheels = inverse_kinematics(seg_twist, geometry)
        odom.step_wheels(wheels, duration_s)

    power_budgets = {name: estimate_power_budget(name, battery).to_dict() for name in POWER_PROFILES}

    return {
        "geometry": {
            "wheel_radius_m": geometry.wheel_radius_m,
            "base_radius_m": geometry.base_radius_m,
            "wheel_azimuths_deg": [
                0.0 if (deg := round(math.degrees(a) % 360.0, 3)) == 360.0 else deg
                for a in geometry._wrapped_azimuths_rad()
            ],
            "max_wheel_rad_s": round(geometry.max_wheel_rad_s, 6),
            "max_wheel_rpm": round(rad_s_to_rpm(geometry.max_wheel_rad_s), 3),
            "dimensionless_det": round(geometry.dimensionless_determinant(), 6),
            "dimensionless_cond_1": round(geometry.dimensionless_condition_number(), 4),
        },
        "kinematics": kinematics_demo,
        "saturation": {
            "command_twist": asdict(overspeed_cmd),
            "result": asdict(sat),
            "heading_error_rad": heading_error_rad,
        },
        "odometry": {
            "trajectory": "0.5m square + 360deg CCW spin (12.0 s)",
            "final_pose": asdict(odom.pose),
            "closure_error_m": math.hypot(odom.pose.x_m, odom.pose.y_m),
        },
        "power_budgets": power_budgets,
    }


def _format_demo_text(payload: dict[str, object]) -> str:
    geom = payload["geometry"]
    assert isinstance(geom, dict)
    lines = [
        "=== XLeRobot 3-Wheel 120-deg Omni Base Kinematics & Power Demo ===",
        (
            f"Geometry: wheel_r={geom['wheel_radius_m']} m, base_L={geom['base_radius_m']} m, "
            f"azimuths={geom['wheel_azimuths_deg']} deg, max_wheel={geom['max_wheel_rpm']} RPM "
            f"({geom['max_wheel_rad_s']} rad/s), |D|={abs(geom['dimensionless_det']):.3f}, "
            f"cond_1={geom['dimensionless_cond_1']:.2f}"
        ),
        "",
        "[1] IK / FK Round-Trip Verification",
    ]

    kin = payload["kinematics"]
    assert isinstance(kin, dict)
    for name, entry in kin.items():
        assert isinstance(entry, dict)
        cmd = entry["command_twist"]
        assert isinstance(cmd, dict)
        lines.append(
            f"  - {name:12s}: cmd=({cmd['vx_m_s']:+.2f}, {cmd['vy_m_s']:+.2f} m/s, "
            f"{cmd['omega_rad_s']:+.2f} rad/s) -> w_rpm={entry['wheel_rpm']} "
            f"(err={entry['round_trip_max_error']:.2e})"
        )

    sat_block = payload["saturation"]
    assert isinstance(sat_block, dict)
    sat_res = sat_block["result"]
    assert isinstance(sat_res, dict)
    achieved = sat_res["achieved_twist"]
    assert isinstance(achieved, dict)
    lines.extend(
        [
            "",
            "[2] Direction-Preserving Saturation Scaling",
            (
                f"  - Overspeed cmd saturated={sat_res['saturated']}, "
                f"scale={sat_res['scale']:.4f}, "
                f"achieved=({achieved['vx_m_s']:+.3f}, {achieved['vy_m_s']:+.3f} m/s, "
                f"{achieved['omega_rad_s']:+.3f} rad/s), "
                f"heading_err={sat_block['heading_error_rad']:.2e} rad"
            ),
        ]
    )

    odom = payload["odometry"]
    assert isinstance(odom, dict)
    pose = odom["final_pose"]
    assert isinstance(pose, dict)
    lines.extend(
        [
            "",
            "[3] SE(2) Dead-Reckoning Odometry Closure",
            (
                f"  - {odom['trajectory']}: final=({pose['x_m']:+.3e}, {pose['y_m']:+.3e} m, "
                f"yaw={pose['yaw_rad']:+.3e} rad), distance={pose['distance_m']:.2f} m, "
                f"closure_err={odom['closure_error_m']:.2e} m"
            ),
        ]
    )

    lines.extend(
        [
            "",
            "[4] Analytical Battery Power & Runtime Budget (12V 12Ah LiFePO4, Dual 7.4V/10A Bucks)",
        ]
    )
    power = payload["power_budgets"]
    assert isinstance(power, dict)
    for prof_name, rep in power.items():
        assert isinstance(rep, dict)
        lines.append(
            f"  - {prof_name:16s}: load={rep['total_load_w']:5.1f} W, "
            f"batt={rep['battery_avg_power_w']:5.1f} W ({rep['battery_avg_current_a']:.2f} A avg, "
            f"{rep['battery_peak_current_a']:.2f} A typical peak, "
            f"{rep['stall_battery_current_a']:.2f} A hard-stall ref) -> "
            f"{rep['estimated_runtime_hours']:.2f} h ({rep['estimated_runtime_minutes']:.1f} min)"
        )
        for warning in rep["warnings"]:
            lines.append(f"      WARNING: {warning}")
    return "\n".join(lines)


def build_arg_parser() -> argparse.ArgumentParser:
    """Create CLI argument parser for omni_kinematics."""
    parser = argparse.ArgumentParser(
        description=(
            "XLeRobot 3-wheel 120-deg kiwi/omni kinematics, direction-preserving saturation, "
            "odometry, and battery runtime calculator."
        )
    )
    parser.add_argument("--demo", action="store_true", help="Run full verification demo suite.")
    parser.add_argument("--json", action="store_true", help="Emit JSON instead of text summary.")
    parser.add_argument(
        "--vx", type=_finite_float_arg, default=None, help="Forward velocity in m/s (default: 0.20)."
    )
    parser.add_argument(
        "--vy", type=_finite_float_arg, default=None, help="Left strafe velocity in m/s (default: 0.00)."
    )
    parser.add_argument(
        "--omega", type=_finite_float_arg, default=None, help="CCW yaw rate in rad/s (default: 0.00)."
    )
    parser.add_argument(
        "--wheel-radius-m",
        type=_finite_float_arg,
        default=None,
        help="Omni wheel radius in meters (default: 0.050 m for 100 mm wheels).",
    )
    parser.add_argument(
        "--base-radius-m",
        type=_finite_float_arg,
        default=None,
        help="Wheel mounting radius from chassis center in meters (default: 0.185 m).",
    )
    parser.add_argument(
        "--max-wheel-rpm",
        type=_finite_float_arg,
        default=None,
        help="Maximum continuous loaded wheel speed in RPM (default: 40.0 RPM at 7.4V).",
    )
    parser.add_argument(
        "--profile",
        choices=sorted(POWER_PROFILES),
        default=None,
        help="Power duty profile for runtime calculation (default: chore_teleop).",
    )
    parser.add_argument(
        "--battery-ah",
        type=_finite_float_arg,
        default=None,
        help="12.8V LiFePO4 battery pack capacity in Ah (default: 12.0 Ah).",
    )
    parser.add_argument(
        "--no-sbc",
        action="store_true",
        help="Exclude Raspberry Pi 5 load (laptop-on-shelf battery configuration).",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    """CLI entry point."""
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if args.demo:
        ignored: list[str] = []
        for flag, val in (
            ("--vx", args.vx),
            ("--vy", args.vy),
            ("--omega", args.omega),
            ("--wheel-radius-m", args.wheel_radius_m),
            ("--base-radius-m", args.base_radius_m),
            ("--max-wheel-rpm", args.max_wheel_rpm),
            ("--profile", args.profile),
            ("--battery-ah", args.battery_ah),
        ):
            if val is not None:
                ignored.append(flag)
        if args.no_sbc:
            ignored.append("--no-sbc")
        if ignored:
            parser.error(
                "--demo runs the canonical XLeRobot defaults and cannot be combined with "
                + ", ".join(ignored)
                + "."
            )

    wheel_radius_m = DEFAULT_WHEEL_RADIUS_M if args.wheel_radius_m is None else args.wheel_radius_m
    base_radius_m = DEFAULT_BASE_RADIUS_M if args.base_radius_m is None else args.base_radius_m
    max_wheel_rpm = DEFAULT_MAX_WHEEL_RPM if args.max_wheel_rpm is None else args.max_wheel_rpm
    battery_ah = 12.0 if args.battery_ah is None else args.battery_ah
    vx = 0.20 if args.vx is None else args.vx
    vy = 0.00 if args.vy is None else args.vy
    omega = 0.00 if args.omega is None else args.omega
    profile = "chore_teleop" if args.profile is None else args.profile

    try:
        geometry = OmniBaseGeometry.from_degrees(
            wheel_radius_m=wheel_radius_m,
            base_radius_m=base_radius_m,
            max_wheel_rpm=max_wheel_rpm,
        )
        battery = BatterySpec(capacity_ah=battery_ah)
    except ValueError as exc:
        parser.error(str(exc))

    for warn in geometry.plausibility_warnings():
        print(f"Plausibility warning: {warn}", file=sys.stderr)

    if args.demo:
        try:
            payload = run_demo_payload(geometry, battery)
            rendered = json.dumps(payload, indent=2, allow_nan=False) if args.json else _format_demo_text(payload)
        except ValueError as exc:
            parser.error(str(exc))
        print(rendered)
        return 0

    try:
        twist = ChassisTwist(vx, vy, omega)
        sat = saturate_wheel_speeds(twist, geometry)
        power = estimate_power_budget(
            profile,
            battery,
            include_onboard_sbc=not args.no_sbc,
        )
        output = {
            "command_twist": asdict(twist),
            "saturation": asdict(sat),
            "wheel_rpm": [round(rad_s_to_rpm(w), 3) for w in sat.wheel_rad_s],
            "power_budget": power.to_dict(),
        }
        if args.json:
            rendered_json = json.dumps(output, indent=2, allow_nan=False)
    except ValueError as exc:
        parser.error(str(exc))

    if args.json:
        print(rendered_json)
    else:
        print(
            f"Command: vx={twist.vx_m_s:+.3f} m/s, vy={twist.vy_m_s:+.3f} m/s, "
            f"omega={twist.omega_rad_s:+.3f} rad/s"
        )
        print(
            f"Wheels (rad/s): {[round(w, 4) for w in sat.wheel_rad_s]} | "
            f"RPM: {output['wheel_rpm']} | saturated={sat.saturated} (scale={sat.scale:.4f})"
        )
        print(
            f"Power ({power.profile_name}): {power.battery_avg_power_w:.1f} W avg "
            f"({power.battery_avg_current_a:.2f} A), runtime={power.estimated_runtime_hours:.2f} h "
            f"({power.estimated_runtime_minutes:.1f} min)"
        )
        for warning in power.warnings:
            print(f"WARNING: {warning}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
