#!/usr/bin/env python3
"""3-wheel 120-degree kiwi/omni-drive kinematics, odometry, and power budget tool.

Designed for the XLeRobot Phase-2 mobile manipulator upgrade (IKEA RASKOG cart +
3x 100 mm omni wheels driven by Feetech STS3215 servos + dual SO-101 arms + 2-DOF
pan/tilt camera head). Uses Python 3.11+ standard library only.

Coordinate convention (right-handed robot body frame):
  +x : forward
  +y : left
  +z : up (omega > 0 is counter-clockwise yaw)

Wheel i sits at radial distance L from the chassis origin at azimuth theta_i
(radians CCW from +x), with axle pointing radially outward and positive rolling
traction along the CCW unit tangent t_i = (-sin(theta_i), cos(theta_i)):

    w_i = (1 / R) * (-sin(theta_i) * vx + cos(theta_i) * vy + L * omega)
"""

from __future__ import annotations

import argparse
import json
import math
from collections.abc import Iterable, Sequence
from dataclasses import asdict, dataclass

DEFAULT_WHEEL_AZIMUTHS_DEG: tuple[float, float, float] = (0.0, 120.0, 240.0)
DEFAULT_WHEEL_RADIUS_M: float = 0.050  # 100 mm (4-inch) omni wheel
DEFAULT_BASE_RADIUS_M: float = 0.185  # RASKOG 35x45 cm sub-frame wheel radius
DEFAULT_MAX_WHEEL_RPM: float = 50.0  # Loaded STS3215-C001 @ 7.4V continuous speed
_SINGULAR_DET_EPS: float = 1e-12


def rpm_to_rad_s(rpm: float) -> float:
    """Convert revolutions per minute to radians per second."""
    return rpm * (2.0 * math.pi / 60.0)


def rad_s_to_rpm(rad_s: float) -> float:
    """Convert radians per second to revolutions per minute."""
    return rad_s * (60.0 / (2.0 * math.pi))


def wrap_angle(rad: float) -> float:
    """Wrap an angle in radians into the canonical interval (-pi, pi]."""
    wrapped = (rad + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        return math.pi
    return wrapped


@dataclass(frozen=True, slots=True)
class ChassisTwist:
    """Planar robot velocity in the robot body frame."""

    vx_m_s: float
    vy_m_s: float
    omega_rad_s: float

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


@dataclass(frozen=True, slots=True)
class Pose2D:
    """Planar robot pose in the world frame."""

    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0
    distance_m: float = 0.0
    elapsed_s: float = 0.0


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
        if self.wheel_radius_m <= 0.0:
            raise ValueError("wheel_radius_m must be strictly positive.")
        if self.base_radius_m <= 0.0:
            raise ValueError("base_radius_m must be strictly positive.")
        if self.max_wheel_rad_s <= 0.0:
            raise ValueError("max_wheel_rad_s must be strictly positive.")
        if len(self.wheel_azimuths_rad) != 3:
            raise ValueError("wheel_azimuths_rad must contain exactly 3 angles.")
        # Validate non-singularity immediately so invalid bases fail fast.
        _invert_3x3(self.jacobian())

    @classmethod
    def from_degrees(
        cls,
        wheel_radius_m: float = DEFAULT_WHEEL_RADIUS_M,
        base_radius_m: float = DEFAULT_BASE_RADIUS_M,
        wheel_azimuths_deg: Sequence[float] = DEFAULT_WHEEL_AZIMUTHS_DEG,
        max_wheel_rpm: float = DEFAULT_MAX_WHEEL_RPM,
    ) -> OmniBaseGeometry:
        """Construct an OmniBaseGeometry using degree azimuths and RPM limits."""
        if len(wheel_azimuths_deg) != 3:
            raise ValueError("wheel_azimuths_deg must contain exactly 3 angles.")
        return cls(
            wheel_radius_m=wheel_radius_m,
            base_radius_m=base_radius_m,
            wheel_azimuths_rad=(
                math.radians(wheel_azimuths_deg[0]),
                math.radians(wheel_azimuths_deg[1]),
                math.radians(wheel_azimuths_deg[2]),
            ),
            max_wheel_rad_s=rpm_to_rad_s(max_wheel_rpm),
        )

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
            for theta in self.wheel_azimuths_rad
        )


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
    if abs(det) < _SINGULAR_DET_EPS:
        raise ValueError(
            f"Degenerate wheel azimuth configuration: Jacobian determinant is {det:.3e}."
        )

    inv_det = 1.0 / det
    return (
        (c00 * inv_det, c10 * inv_det, c20 * inv_det),
        (c01 * inv_det, c11 * inv_det, c21 * inv_det),
        (c02 * inv_det, c12 * inv_det, c22 * inv_det),
    )


def inverse_kinematics(
    twist: ChassisTwist,
    geometry: OmniBaseGeometry | None = None,
) -> tuple[float, float, float]:
    """Compute unconstrained wheel angular velocities (rad/s) for a chassis twist."""
    geom = geometry or OmniBaseGeometry()
    j_mat = geom.jacobian()
    return (
        j_mat[0][0] * twist.vx_m_s + j_mat[0][1] * twist.vy_m_s + j_mat[0][2] * twist.omega_rad_s,
        j_mat[1][0] * twist.vx_m_s + j_mat[1][1] * twist.vy_m_s + j_mat[1][2] * twist.omega_rad_s,
        j_mat[2][0] * twist.vx_m_s + j_mat[2][1] * twist.vy_m_s + j_mat[2][2] * twist.omega_rad_s,
    )


def forward_kinematics(
    wheel_rad_s: Sequence[float],
    geometry: OmniBaseGeometry | None = None,
) -> ChassisTwist:
    """Compute chassis twist (vx, vy, omega) from 3 wheel angular velocities (rad/s)."""
    if len(wheel_rad_s) != 3:
        raise ValueError("wheel_rad_s must contain exactly 3 wheel speeds.")
    geom = geometry or OmniBaseGeometry()
    j_inv = _invert_3x3(geom.jacobian())
    w0, w1, w2 = float(wheel_rad_s[0]), float(wheel_rad_s[1]), float(wheel_rad_s[2])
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
    geom = geometry or OmniBaseGeometry()
    raw = inverse_kinematics(twist, geom)
    peak = max(abs(w) for w in raw)
    if peak > geom.max_wheel_rad_s:
        scale = geom.max_wheel_rad_s / peak
        scaled = (raw[0] * scale, raw[1] * scale, raw[2] * scale)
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
        self.geometry = geometry or OmniBaseGeometry()
        self.pose = initial_pose or Pose2D()

    def step_twist(self, twist: ChassisTwist, dt_s: float) -> Pose2D:
        """Integrate one timestep using exact SE(2) constant-twist kinematics."""
        if dt_s < 0.0:
            raise ValueError("dt_s must be non-negative.")
        if dt_s == 0.0:
            return self.pose

        dtheta = twist.omega_rad_s * dt_s
        if abs(dtheta) > 1e-9:
            sin_dt = math.sin(dtheta)
            one_minus_cos = 1.0 - math.cos(dtheta)
            dx_body = (twist.vx_m_s * sin_dt - twist.vy_m_s * one_minus_cos) / twist.omega_rad_s
            dy_body = (twist.vx_m_s * one_minus_cos + twist.vy_m_s * sin_dt) / twist.omega_rad_s
        else:
            # Smooth Taylor expansion around dtheta = 0 avoids 0/0 cancellation.
            half_dtheta = 0.5 * dtheta
            dx_body = (twist.vx_m_s - twist.vy_m_s * half_dtheta) * dt_s
            dy_body = (twist.vy_m_s + twist.vx_m_s * half_dtheta) * dt_s

        cos_yaw = math.cos(self.pose.yaw_rad)
        sin_yaw = math.sin(self.pose.yaw_rad)
        dx_world = dx_body * cos_yaw - dy_body * sin_yaw
        dy_world = dx_body * sin_yaw + dy_body * cos_yaw

        arc_step_m = twist.linear_speed_m_s * dt_s
        self.pose = Pose2D(
            x_m=self.pose.x_m + dx_world,
            y_m=self.pose.y_m + dy_world,
            yaw_rad=wrap_angle(self.pose.yaw_rad + dtheta),
            distance_m=self.pose.distance_m + arc_step_m,
            elapsed_s=self.pose.elapsed_s + dt_s,
        )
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


POWER_PROFILES: dict[str, PowerProfile] = {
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


@dataclass(frozen=True, slots=True)
class BatterySpec:
    """Onboard battery, converter efficiency, and protection ratings."""

    nominal_voltage_v: float = 12.8  # 4S LiFePO4 (12V 12Ah pack)
    capacity_ah: float = 12.0
    usable_dod: float = 0.90  # Conservative usable depth-of-discharge
    bms_max_current_a: float = 20.0
    fuse_rating_a: float = 15.0
    servo_rail_v: float = 7.4
    servo_buck_max_a: float = 10.0
    servo_buck_efficiency: float = 0.88
    logic_rail_v: float = 5.0
    logic_buck_max_a: float = 5.0
    logic_buck_efficiency: float = 0.90

    def __post_init__(self) -> None:
        if self.nominal_voltage_v <= 0.0 or self.capacity_ah <= 0.0:
            raise ValueError("Battery nominal_voltage_v and capacity_ah must be positive.")
        if not (0.0 < self.usable_dod <= 1.0):
            raise ValueError("usable_dod must be in (0, 1].")
        if not (0.0 < self.servo_buck_efficiency <= 1.0):
            raise ValueError("servo_buck_efficiency must be in (0, 1].")
        if not (0.0 < self.logic_buck_efficiency <= 1.0):
            raise ValueError("logic_buck_efficiency must be in (0, 1].")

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
    subsystem_load_w: dict[str, float]
    total_load_w: float
    battery_avg_power_w: float
    battery_avg_current_a: float
    servo_rail_avg_current_a: float
    servo_rail_peak_current_a: float
    logic_rail_avg_current_a: float
    battery_peak_current_a: float
    usable_energy_wh: float
    estimated_runtime_hours: float
    estimated_runtime_minutes: float
    warnings: tuple[str, ...]


def estimate_power_budget(
    profile: str | PowerProfile = "chore_teleop",
    battery: BatterySpec | None = None,
    *,
    include_onboard_sbc: bool | None = None,
) -> PowerBudgetReport:
    """Calculate analytical power budget and battery runtime for XLeRobot.

    Servo current baselines reflect 7.4V Feetech STS3215 serial-bus servos:
      - Arm servo (x12): 0.06 A idle / 0.55 A active manipulation / 1.10 A burst peak
      - Base wheel servo (x3): 0.06 A idle / 1.15 A driving / 1.80 A burst peak
      - Head pan/tilt servo (x2): 0.05 A idle / 0.35 A active / 0.70 A burst peak
    """
    if isinstance(profile, str):
        if profile not in POWER_PROFILES:
            valid = ", ".join(sorted(POWER_PROFILES))
            raise ValueError(f"Unknown power profile '{profile}'. Valid profiles: {valid}.")
        prof = POWER_PROFILES[profile]
    else:
        prof = profile

    for label, duty in (
        ("arm_duty", prof.arm_duty),
        ("base_duty", prof.base_duty),
        ("head_duty", prof.head_duty),
    ):
        if not (0.0 <= duty <= 1.0):
            raise ValueError(f"{label} must be within [0.0, 1.0].")

    bat = battery or BatterySpec()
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
    driver_boards_and_hub_w = 1.5  # 3x Waveshare boards + USB hub quiescent logic

    servo_rail_w = arms_w + base_w + head_w
    logic_rail_w = sbc_w + cameras_w + driver_boards_and_hub_w
    total_load_w = servo_rail_w + logic_rail_w

    battery_servo_w = servo_rail_w / bat.servo_buck_efficiency
    battery_logic_w = logic_rail_w / bat.logic_buck_efficiency
    battery_avg_power_w = battery_servo_w + battery_logic_w
    battery_avg_current_a = battery_avg_power_w / bat.nominal_voltage_v

    # Concurrent transient peak: 4 arm joints under load + 3 omni base wheels + 1 head servo.
    servo_rail_peak_a = (4 * 1.10 + 8 * 0.15) + (3 * 1.80) + (1 * 0.70 + 1 * 0.05)
    servo_peak_w = servo_rail_peak_a * v_servo
    logic_peak_w = (12.0 if use_sbc else 0.0) + prof.camera_count * 2.0 + 2.0
    battery_peak_w = (
        servo_peak_w / bat.servo_buck_efficiency + logic_peak_w / bat.logic_buck_efficiency
    )
    battery_peak_current_a = battery_peak_w / bat.nominal_voltage_v

    servo_rail_avg_a = servo_rail_w / v_servo
    logic_rail_avg_a = logic_rail_w / bat.logic_rail_v

    runtime_hours = bat.usable_wh / battery_avg_power_w
    runtime_minutes = runtime_hours * 60.0

    warnings: list[str] = []
    if servo_rail_avg_a > bat.servo_buck_max_a:
        warnings.append(
            f"Average servo rail current ({servo_rail_avg_a:.2f} A) exceeds "
            f"{bat.servo_buck_max_a:.1f} A buck rating."
        )
    if servo_rail_peak_a > bat.servo_buck_max_a:
        warnings.append(
            f"Peak servo rail surge ({servo_rail_peak_a:.2f} A) exceeds single "
            f"{bat.servo_buck_max_a:.1f} A buck; split base and arm rails onto separate bucks "
            f"or add bulk capacitance."
        )
    if logic_rail_avg_a > bat.logic_buck_max_a:
        warnings.append(
            f"Average 5V logic rail current ({logic_rail_avg_a:.2f} A) exceeds "
            f"{bat.logic_buck_max_a:.1f} A buck rating."
        )
    if battery_peak_current_a > bat.fuse_rating_a:
        warnings.append(
            f"Peak battery draw ({battery_peak_current_a:.2f} A) exceeds "
            f"{bat.fuse_rating_a:.1f} A fuse rating."
        )
    if battery_peak_current_a > bat.bms_max_current_a:
        warnings.append(
            f"Peak battery draw ({battery_peak_current_a:.2f} A) exceeds "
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
        },
        total_load_w=round(total_load_w, 3),
        battery_avg_power_w=round(battery_avg_power_w, 3),
        battery_avg_current_a=round(battery_avg_current_a, 3),
        servo_rail_avg_current_a=round(servo_rail_avg_a, 3),
        servo_rail_peak_current_a=round(servo_rail_peak_a, 3),
        logic_rail_avg_current_a=round(logic_rail_avg_a, 3),
        battery_peak_current_a=round(battery_peak_current_a, 3),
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
    heading_error_rad = abs(
        wrap_angle(sat.achieved_twist.heading_rad - overspeed_cmd.heading_rad)
    )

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

    power_budgets = {
        name: asdict(estimate_power_budget(name, battery)) for name in POWER_PROFILES
    }

    return {
        "geometry": {
            "wheel_radius_m": geometry.wheel_radius_m,
            "base_radius_m": geometry.base_radius_m,
            "wheel_azimuths_deg": [round(math.degrees(a), 3) for a in geometry.wheel_azimuths_rad],
            "max_wheel_rad_s": round(geometry.max_wheel_rad_s, 6),
            "max_wheel_rpm": round(rad_s_to_rpm(geometry.max_wheel_rad_s), 3),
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
            f"({geom['max_wheel_rad_s']} rad/s)"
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

    lines.extend(["", "[4] Analytical Battery Power & Runtime Budget (12V 12Ah LiFePO4)"])
    power = payload["power_budgets"]
    assert isinstance(power, dict)
    for prof_name, rep in power.items():
        assert isinstance(rep, dict)
        lines.append(
            f"  - {prof_name:16s}: load={rep['total_load_w']:5.1f} W, "
            f"batt={rep['battery_avg_power_w']:5.1f} W ({rep['battery_avg_current_a']:.2f} A avg, "
            f"{rep['battery_peak_current_a']:.2f} A peak) -> "
            f"{rep['estimated_runtime_hours']:.2f} h ({rep['estimated_runtime_minutes']:.0f} min)"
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
    parser.add_argument("--vx", type=float, default=0.20, help="Forward velocity in m/s.")
    parser.add_argument("--vy", type=float, default=0.00, help="Left strafe velocity in m/s.")
    parser.add_argument("--omega", type=float, default=0.00, help="CCW yaw rate in rad/s.")
    parser.add_argument(
        "--wheel-radius-m",
        type=float,
        default=DEFAULT_WHEEL_RADIUS_M,
        help="Omni wheel radius in meters (default: 0.050 m for 100 mm wheels).",
    )
    parser.add_argument(
        "--base-radius-m",
        type=float,
        default=DEFAULT_BASE_RADIUS_M,
        help="Wheel mounting radius from chassis center in meters (default: 0.185 m).",
    )
    parser.add_argument(
        "--max-wheel-rpm",
        type=float,
        default=DEFAULT_MAX_WHEEL_RPM,
        help="Maximum continuous wheel angular speed in RPM (default: 50.0 RPM).",
    )
    parser.add_argument(
        "--profile",
        choices=sorted(POWER_PROFILES),
        default="chore_teleop",
        help="Power duty profile for runtime calculation.",
    )
    parser.add_argument(
        "--battery-ah",
        type=float,
        default=12.0,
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

    geometry = OmniBaseGeometry.from_degrees(
        wheel_radius_m=args.wheel_radius_m,
        base_radius_m=args.base_radius_m,
        max_wheel_rpm=args.max_wheel_rpm,
    )
    battery = BatterySpec(capacity_ah=args.battery_ah)

    if args.demo:
        payload = run_demo_payload(geometry, battery)
        if args.json:
            print(json.dumps(payload, indent=2))
        else:
            print(_format_demo_text(payload))
        return 0

    twist = ChassisTwist(args.vx, args.vy, args.omega)
    sat = saturate_wheel_speeds(twist, geometry)
    power = estimate_power_budget(
        args.profile,
        battery,
        include_onboard_sbc=not args.no_sbc,
    )
    output = {
        "command_twist": asdict(twist),
        "saturation": asdict(sat),
        "wheel_rpm": [round(rad_s_to_rpm(w), 3) for w in sat.wheel_rad_s],
        "power_budget": asdict(power),
    }

    if args.json:
        print(json.dumps(output, indent=2))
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
            f"({power.estimated_runtime_minutes:.0f} min)"
        )
        for warning in power.warnings:
            print(f"WARNING: {warning}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
