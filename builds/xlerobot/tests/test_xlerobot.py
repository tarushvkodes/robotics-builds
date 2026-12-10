"""Verification suite for the XLeRobot Phase-2 upgrade BOM, kinematics, and CLI."""

from __future__ import annotations

import csv
import json
import math
import subprocess
import sys
from decimal import Decimal
from pathlib import Path
from typing import Any

import pytest

from ..tools.omni_kinematics import (
    DEFAULT_MAX_WHEEL_RPM,
    POWER_PROFILES,
    BatterySpec,
    ChassisTwist,
    OmniBaseGeometry,
    OmniOdometry,
    Pose2D,
    PowerProfile,
    estimate_power_budget,
    forward_kinematics,
    inverse_kinematics,
    rad_s_to_rpm,
    rpm_to_rad_s,
    run_demo_payload,
    saturate_wheel_speeds,
    wrap_angle,
)

BUILD_DIR = Path(__file__).resolve().parents[1]
BOM_PATH = BUILD_DIR / "bom.csv"
GUIDE_PATH = BUILD_DIR / "XLEROBOT-BUILD.md"
TOOL_PATH = BUILD_DIR / "tools" / "omni_kinematics.py"

EXPECTED_BOM_HEADERS = [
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
]

PHASE1_SO101_ALLIN_USD = Decimal("348.18")


def _strict_json_loads(raw: str) -> Any:
    def _reject_constant(token: str) -> Any:
        raise ValueError(f"Non-standard JSON constant: {token}")

    return json.loads(raw, parse_constant=_reject_constant)


# ---------------------------------------------------------------------------
# BOM CSV & repository hygiene verification
# ---------------------------------------------------------------------------


def _load_bom_rows() -> tuple[list[str], list[dict[str, str]]]:
    with BOM_PATH.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.reader(handle)
        headers = next(reader)
        rows: list[dict[str, str]] = []
        for idx, raw_row in enumerate(reader, start=2):
            assert len(raw_row) == len(headers), (
                f"BOM row {idx} has {len(raw_row)} columns, expected {len(headers)}"
            )
            rows.append(dict(zip(headers, raw_row, strict=True)))
    return headers, rows


def test_bom_schema_and_exact_penny_arithmetic() -> None:
    assert BOM_PATH.is_file(), "bom.csv must exist under builds/xlerobot/"
    assert GUIDE_PATH.is_file(), "XLEROBOT-BUILD.md must exist under builds/xlerobot/"

    headers, rows = _load_bom_rows()
    assert headers == EXPECTED_BOM_HEADERS
    assert len(rows) == 18

    seen_ids: set[str] = set()
    incremental_total = Decimal("0.00")
    reused_rows: list[dict[str, str]] = []
    by_id: dict[str, dict[str, str]] = {}

    for row in rows:
        item_id = row["id"].strip()
        assert item_id, "BOM id must be non-empty"
        assert item_id not in seen_ids, f"Duplicate BOM id: {item_id}"
        seen_ids.add(item_id)
        by_id[item_id] = row

        qty = Decimal(row["qty"])
        unit = Decimal(row["unit_usd"])
        line = Decimal(row["line_usd"])
        assert qty > 0, f"{item_id}: qty must be positive"
        assert unit >= 0, f"{item_id}: unit_usd must be non-negative"

        # Enforce exact 2-decimal formatting and penny-exact line totals.
        assert row["unit_usd"] == f"{unit:.2f}", f"{item_id}: unit_usd not formatted to 2 decimals"
        assert row["line_usd"] == f"{line:.2f}", f"{item_id}: line_usd not formatted to 2 decimals"
        expected_line = (qty * unit).quantize(Decimal("0.01"))
        assert line == expected_line, f"{item_id}: line_usd {line} != qty*unit {expected_line}"

        lead_days = int(row["lead_time_days"])
        assert lead_days >= 0

        # No unverified Seeed p-5757 URL and no placeholder Vector-Wangel repo URLs
        assert "p-5757" not in row["url"], f"{item_id}: unverified Seeed p-5757 URL"
        assert row["url"] != "https://github.com/Vector-Wangel/XLeRobot", (
            f"{item_id}: placeholder GitHub repo URL instead of vendor listing/search"
        )
        assert row["url"].startswith("https://")

        status = row["status"]
        assert status in {"not_ordered", "reused_from_so101"}, (
            f"{item_id}: unexpected status '{status}'"
        )
        if status == "reused_from_so101":
            assert unit == Decimal("0.00"), f"{item_id}: reused carry-over must be $0.00"
            assert line == Decimal("0.00"), f"{item_id}: reused carry-over line must be $0.00"
            reused_rows.append(row)
        else:
            incremental_total += line

    assert len(reused_rows) == 1
    assert incremental_total == Decimal("541.05")
    # RB-OPUS-R3-7: Laptop-on-Shelf omits BOTH Pi 5 kit (XLE-06) and Pi-5-only Buck #2 (XLE-10B)
    pi5_only_rows = [
        r for r in rows if r["id"] == "XLE-06" or "PI 5 ONLY" in r["item"].upper()
    ]
    assert {r["id"] for r in pi5_only_rows} == {"XLE-06", "XLE-10B"}
    laptop_incremental = incremental_total - sum(
        (Decimal(r["line_usd"]) for r in pi5_only_rows), Decimal("0.00")
    )
    assert laptop_incremental == Decimal("413.55")
    assert PHASE1_SO101_ALLIN_USD + incremental_total == Decimal("889.23")
    assert PHASE1_SO101_ALLIN_USD + laptop_incremental == Decimal("761.73")


def test_bom_contains_required_xlerobot_components_and_trap_warnings() -> None:
    _, rows = _load_bom_rows()
    by_id = {row["id"]: row for row in rows}

    # Unified part numbers & pricing with SO-101
    assert by_id["XLE-03"]["part_number"] == "STS3215-C001"
    assert Decimal(by_id["XLE-03"]["unit_usd"]) == Decimal("20.00")
    assert int(by_id["XLE-03"]["qty"]) == 3
    assert by_id["XLE-04"]["part_number"] == "STS3215-C001"
    assert Decimal(by_id["XLE-04"]["unit_usd"]) == Decimal("20.00")
    assert int(by_id["XLE-04"]["qty"]) == 2
    assert by_id["XLE-05"]["part_number"] == "WS-25514"
    assert Decimal(by_id["XLE-05"]["unit_usd"]) == Decimal("10.60")
    assert by_id["XLE-05B"]["part_number"] == "USBC-DATA-1M"

    # Cart & omni wheels
    cart_rows = [r for r in rows if "RASKOG" in r["item"].upper()]
    assert len(cart_rows) == 1
    assert Decimal(cart_rows[0]["unit_usd"]) == Decimal("40.00")
    assert cart_rows[0]["trap_warning"]

    omni_rows = [r for r in rows if "omni wheel" in r["item"].lower()]
    assert len(omni_rows) == 1
    assert int(omni_rows[0]["qty"]) == 3

    # Dual 7.4V/10A servo bucks + dedicated 5V/5A Pi PD buck + dedicated 5V/5A USB hub buck + 7-port hub
    assert int(by_id["XLE-10A"]["qty"]) == 2
    assert "7.4V" in by_id["XLE-10A"]["item"] and "10A" in by_id["XLE-10A"]["item"]
    assert ">=15V" in by_id["XLE-10A"]["item"] and "15V" in by_id["XLE-10A"]["trap_warning"]
    assert "multimeter" in by_id["XLE-10A"]["trap_warning"].lower()
    assert int(by_id["XLE-10B"]["qty"]) == 1
    assert "5V/5A" in by_id["XLE-10B"]["item"] and ">=15V" in by_id["XLE-10B"]["item"]
    # RB-OPUS-24: USB hub is powered through dedicated >=15V-input Buck #3 (XLE-10C), never raw 14.6V
    assert int(by_id["XLE-10C"]["qty"]) == 1
    assert "5V/5A" in by_id["XLE-10C"]["item"] and ">=15V" in by_id["XLE-10C"]["item"]
    assert "15V" in by_id["XLE-10C"]["trap_warning"]
    assert "7-Port" in by_id["XLE-12"]["item"]
    assert "Buck #3" in by_id["XLE-12"]["item"] and "XLE-10C" in by_id["XLE-12"]["item"]
    assert "14.6V" in by_id["XLE-12"]["trap_warning"]

    # RB-OPUS-25 / RB-OPUS-34 / RB-OPUS-39: E-stop contactor DC rating >=15A, flyback diode,
    # 30A+ master battery disconnect, and explicit 14 AWG / 18 AWG wire gauges
    xle11_all = f"{by_id['XLE-11']['item']} {by_id['XLE-11']['trap_warning']}"
    assert "40A DC" in xle11_all
    assert "1N4007" in xle11_all and "flyback" in xle11_all.lower()
    assert "master battery disconnect" in xle11_all.lower()
    assert "14 AWG" in xle11_all and "18 AWG" in xle11_all
    assert "servo branch" in by_id["XLE-11"]["trap_warning"].lower()

    # Critical hardware traps
    assert "7.4V" in by_id["XLE-00"]["trap_warning"]
    assert "12V" in by_id["XLE-04"]["trap_warning"]
    assert "12V" in by_id["XLE-09"]["trap_warning"]


def test_guide_fixes_torque_usb_power_and_totals() -> None:
    guide = GUIDE_PATH.read_text(encoding="utf-8")
    for token in (
        "19.5 kg·cm",
        "10.8 kg·cm",
        "8.3 kg·cm",
        "7-Port",
        "Buck #1A",
        "Buck #1B",
        "Buck #3",
        "XLE-10C",
        "40A",
        "1N4007",
        "master battery disconnect",
        "14 AWG",
        "18 AWG",
        "usb_max_current_enable=1",
        "$541.05",
        "$889.23",
        "$413.55",
        "$761.73",
        "40 RPM",
    ):
        assert token in guide, f"Missing {token!r} in XLEROBOT-BUILD.md"

    assert "$426.05" not in guide
    assert "$774.23" not in guide
    assert "C001 (1/345, ~30 kg·cm)" not in guide
    assert "C044 (1/191, ~16.5 kg·cm)" not in guide
    assert "C046 (1/147, ~12.8 kg·cm)" not in guide
    assert "RFC-4180" not in guide
    assert "Powered 4-Port USB" not in guide
    assert "Direct 12V Barrel Feed" not in guide

    # RB-OPUS-39 & RB-OPUS-R3-15(b): assert EVERY numeric cell in the XLEROBOT-BUILD.md power/runtime
    # table (including the hard-stall reference row) dynamically against estimate_power_budget().
    for prof_name in ("idle_standby", "chore_teleop", "heavy_navigation"):
        pi = estimate_power_budget(prof_name, include_onboard_sbc=True)
        lp = estimate_power_budget(prof_name, include_onboard_sbc=False)
        expected_row = (
            f"| `{prof_name}` | `{pi.total_load_w:.1f} W` | "
            f"`{pi.battery_avg_power_w:.1f} W` / `{pi.battery_avg_current_a:.2f} A` | "
            f"`{pi.battery_peak_current_a:.2f} A` | "
            f"`{pi.estimated_runtime_hours:.2f} h` (`{pi.estimated_runtime_minutes:.1f} min`) | "
            f"`{lp.estimated_runtime_hours:.2f} h` (`{lp.estimated_runtime_minutes:.1f} min`) |"
        )
        assert expected_row in guide, f"Power table mismatch for {prof_name}:\nExpected: {expected_row}"

    stall_pi = estimate_power_budget("chore_teleop", include_onboard_sbc=True)
    stall_lp = estimate_power_budget("chore_teleop", include_onboard_sbc=False)
    bat = BatterySpec()
    stall_load_w = stall_pi.stall_servo_current_a * bat.servo_rail_v + 18.0 + 2.0 + bat.contactor_coil_w
    stall_batt_w = stall_pi.stall_battery_current_a * bat.nominal_voltage_v
    expected_stall_row = (
        f"| *Hard-stall ref (6 arm + 3 wheel stalled @ ~2.7 A)* | *~{stall_load_w:.1f} W* | "
        f"*~{stall_batt_w:.1f} W / {stall_pi.stall_battery_current_a:.2f} A* | "
        f"*`{stall_pi.stall_battery_current_a:.2f} A` ({stall_pi.stall_servo_current_a:.1f} A @ 7.4V)* | "
        f"*Fault condition — cap via EEPROM* | "
        f"*Fault condition (`{stall_lp.stall_battery_current_a:.2f} A` batt)* |"
    )
    assert expected_stall_row in guide, f"Hard-stall row mismatch:\nExpected: {expected_stall_row}"


def test_no_personal_local_paths_in_committed_build_files() -> None:
    forbidden_tokens = (
        "/" + "Users/",
        "/" + "home/",
        "C:\\" + "Users",
        "." + "t3/",
        "tar" + "ush",
    )
    for path in BUILD_DIR.rglob("*"):
        if path.is_file() and "__pycache__" not in path.parts:
            text = path.read_text(encoding="utf-8")
            for token in forbidden_tokens:
                assert token not in text, f"Forbidden local token {token!r} in {path.name}"


# ---------------------------------------------------------------------------
# 3-wheel omni kinematics (IK <-> FK round-trip, symmetry, singularity, NaN/Inf)
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "azimuths_deg",
    [
        (0.0, 120.0, 240.0),
        (30.0, 150.0, 270.0),
        (90.0, 210.0, 330.0),
        (180.0, 60.0, -60.0),
        (15.0, 130.0, 255.0),
        (-25.0, 105.0, 220.0),
    ],
)
@pytest.mark.parametrize(
    "twist",
    [
        ChassisTwist(0.0, 0.0, 0.0),
        ChassisTwist(0.30, 0.0, 0.0),
        ChassisTwist(0.0, -0.25, 0.0),
        ChassisTwist(0.0, 0.0, 1.15),
        ChassisTwist(0.22, 0.17, -0.65),
        ChassisTwist(-0.45, 0.38, 2.10),
    ],
)
def test_ik_fk_round_trip_arbitrary_velocities_and_azimuths(
    azimuths_deg: tuple[float, float, float],
    twist: ChassisTwist,
) -> None:
    geom = OmniBaseGeometry.from_degrees(
        wheel_radius_m=0.050,
        base_radius_m=0.185,
        wheel_azimuths_deg=azimuths_deg,
    )
    wheel_speeds = inverse_kinematics(twist, geom)
    recovered = forward_kinematics(wheel_speeds, geom)

    assert abs(recovered.vx_m_s - twist.vx_m_s) < 1e-13
    assert abs(recovered.vy_m_s - twist.vy_m_s) < 1e-13
    assert abs(recovered.omega_rad_s - twist.omega_rad_s) < 1e-13
    if azimuths_deg == (0.0, 120.0, 240.0):
        assert abs(recovered.vx_m_s - twist.vx_m_s) < 1e-15
        assert abs(recovered.vy_m_s - twist.vy_m_s) < 1e-15
        assert abs(recovered.omega_rad_s - twist.omega_rad_s) < 1e-15


@pytest.mark.parametrize(
    "wheel_rad_s",
    [
        (0.0, 0.0, 0.0),
        (3.5, 3.5, 3.5),
        (-2.1, 4.4, -0.7),
        (5.0, -5.0, 1.25),
    ],
)
def test_fk_ik_round_trip_arbitrary_wheel_speeds(
    wheel_rad_s: tuple[float, float, float],
) -> None:
    geom = OmniBaseGeometry.from_degrees(wheel_azimuths_deg=(12.0, 134.0, 248.0))
    twist = forward_kinematics(wheel_rad_s, geom)
    recovered_wheels = inverse_kinematics(twist, geom)

    for expected, actual in zip(wheel_rad_s, recovered_wheels, strict=True):
        assert abs(actual - expected) < 1e-9


def test_canonical_kiwi_physical_symmetry() -> None:
    assert DEFAULT_MAX_WHEEL_RPM == 40.0
    geom = OmniBaseGeometry.from_degrees(
        wheel_radius_m=0.050,
        base_radius_m=0.200,
        wheel_azimuths_deg=(0.0, 120.0, 240.0),
    )

    # Pure CCW spin drives all three wheels identically at L * omega / R.
    w_spin = inverse_kinematics(ChassisTwist(0.0, 0.0, 1.0), geom)
    expected_spin = 0.200 / 0.050
    for w in w_spin:
        assert math.isclose(w, expected_spin, abs_tol=1e-12)

    # Pure +x forward leaves the 0-deg front wheel idle and drives rear wheels symmetrically.
    w_fwd = inverse_kinematics(ChassisTwist(0.25, 0.0, 0.0), geom)
    assert math.isclose(w_fwd[0], 0.0, abs_tol=1e-12)
    assert math.isclose(w_fwd[1], -w_fwd[2], abs_tol=1e-12)
    assert w_fwd[1] < 0.0 and w_fwd[2] > 0.0


def test_invalid_geometry_nan_inf_and_singularity_raise() -> None:
    with pytest.raises(ValueError, match="wheel_radius_m"):
        OmniBaseGeometry(wheel_radius_m=0.0)
    with pytest.raises(ValueError, match="base_radius_m"):
        OmniBaseGeometry(base_radius_m=-0.1)
    with pytest.raises(ValueError, match="max_wheel_rad_s"):
        OmniBaseGeometry(max_wheel_rad_s=0.0)

    # B-5 / F1: NaN and Inf rejected everywhere
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            OmniBaseGeometry(wheel_radius_m=bad)
        with pytest.raises(ValueError):
            OmniBaseGeometry(base_radius_m=bad)
        with pytest.raises(ValueError):
            OmniBaseGeometry(max_wheel_rad_s=bad)
        with pytest.raises(ValueError):
            OmniBaseGeometry.from_degrees(max_wheel_rpm=bad)
        with pytest.raises(ValueError):
            OmniBaseGeometry.from_degrees(wheel_azimuths_deg=(bad, 120.0, 240.0))
        with pytest.raises(ValueError):
            ChassisTwist(bad, 0.0, 0.0)
        with pytest.raises(ValueError):
            ChassisTwist(0.0, bad, 0.0)
        with pytest.raises(ValueError):
            ChassisTwist(0.0, 0.0, bad)
        with pytest.raises(ValueError):
            forward_kinematics((bad, 0.0, 0.0))
        with pytest.raises(ValueError):
            wrap_angle(bad)
        with pytest.raises(ValueError):
            rpm_to_rad_s(bad)
        with pytest.raises(ValueError):
            rad_s_to_rpm(bad)
        with pytest.raises(ValueError):
            Pose2D(x_m=bad)

    # M-5 / F5: Dimensionless, period-safe singularity & ill-conditioning rejection
    for bad_az in (
        (0.0, 0.0, 120.0),
        (0.0, 360.0, 120.0),
        (0.0, 720.0, 120.0),
        (0.0, 3600.0, 120.0),
        (0.0, 36000.0, 120.0),
        (0.0, 1e-9, 120.0),
        (0.0, 1e-5, 120.0),
        (0.0, 120.0, 120.0 + 1e-9),
    ):
        with pytest.raises(ValueError, match="Degenerate"):
            OmniBaseGeometry.from_degrees(wheel_radius_m=0.005, wheel_azimuths_deg=bad_az)

    with pytest.raises(ValueError, match="exactly 3"):
        forward_kinematics((1.0, 2.0))


# ---------------------------------------------------------------------------
# Direction-preserving wheel velocity saturation
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "twist",
    [
        ChassisTwist(0.50, 0.00, 0.00),
        ChassisTwist(0.00, -0.60, 0.00),
        ChassisTwist(0.45, 0.30, 0.00),
        ChassisTwist(-0.35, 0.55, 1.80),
        ChassisTwist(0.18, -0.42, -2.50),
    ],
)
def test_direction_preserving_saturation_preserves_heading_and_curvature(
    twist: ChassisTwist,
) -> None:
    geom = OmniBaseGeometry.from_degrees(
        wheel_radius_m=0.050,
        base_radius_m=0.185,
        max_wheel_rpm=40.0,
    )
    res = saturate_wheel_speeds(twist, geom)

    assert res.saturated is True
    assert 0.0 < res.scale < 1.0
    peak_w = max(abs(w) for w in res.wheel_rad_s)
    assert peak_w <= geom.max_wheel_rad_s
    assert math.isclose(peak_w, geom.max_wheel_rad_s, rel_tol=1e-12, abs_tol=1e-12)

    # Achieved twist must equal scale * command_twist component-wise.
    assert abs(res.achieved_twist.vx_m_s - res.scale * twist.vx_m_s) < 1e-9
    assert abs(res.achieved_twist.vy_m_s - res.scale * twist.vy_m_s) < 1e-9
    assert abs(res.achieved_twist.omega_rad_s - res.scale * twist.omega_rad_s) < 1e-9

    # Translational heading direction is preserved to machine precision.
    if twist.linear_speed_m_s > 0.0:
        heading_err = abs(wrap_angle(res.achieved_twist.heading_rad - twist.heading_rad))
        assert heading_err < 1e-9


def test_unsaturated_command_passes_through_unscaled() -> None:
    geom = OmniBaseGeometry.from_degrees(max_wheel_rpm=40.0)
    gentle = ChassisTwist(0.08, -0.05, 0.20)
    res = saturate_wheel_speeds(gentle, geom)

    assert res.saturated is False
    assert res.scale == 1.0
    assert res.wheel_rad_s == res.raw_wheel_rad_s
    assert abs(res.achieved_twist.vx_m_s - gentle.vx_m_s) < 1e-9
    assert abs(res.achieved_twist.vy_m_s - gentle.vy_m_s) < 1e-9
    assert abs(res.achieved_twist.omega_rad_s - gentle.omega_rad_s) < 1e-9


def test_uniform_scaling_beats_naive_clamping_on_heading_preservation() -> None:
    geom = OmniBaseGeometry.from_degrees(max_wheel_rpm=40.0)
    cmd = ChassisTwist(0.35, 0.15, 0.90)
    raw = inverse_kinematics(cmd, geom)

    # Naive per-wheel clamping corrupts the heading angle.
    naive = tuple(max(-geom.max_wheel_rad_s, min(geom.max_wheel_rad_s, w)) for w in raw)
    naive_twist = forward_kinematics(naive, geom)
    naive_heading_err = abs(wrap_angle(naive_twist.heading_rad - cmd.heading_rad))
    assert naive_heading_err > 1e-2

    # Uniform direction-preserving saturation keeps heading error < 1e-9.
    res = saturate_wheel_speeds(cmd, geom)
    scaled_heading_err = abs(wrap_angle(res.achieved_twist.heading_rad - cmd.heading_rad))
    assert scaled_heading_err < 1e-9


# ---------------------------------------------------------------------------
# SE(2) dead-reckoning odometry integration (M-6)
# ---------------------------------------------------------------------------


def test_odometry_straight_strafe_spin_and_exact_circle_closure() -> None:
    geom = OmniBaseGeometry()

    # 1. Pure forward + sideways strafe + reverse + right closes an exact square.
    odom_sq = OmniOdometry(geom)
    square_steps = [
        (inverse_kinematics(ChassisTwist(0.25, 0.0, 0.0), geom), 2.0),
        (inverse_kinematics(ChassisTwist(0.0, 0.25, 0.0), geom), 2.0),
        (inverse_kinematics(ChassisTwist(-0.25, 0.0, 0.0), geom), 2.0),
        (inverse_kinematics(ChassisTwist(0.0, -0.25, 0.0), geom), 2.0),
    ]
    history = odom_sq.integrate_wheel_trajectory(square_steps)
    assert len(history) == 5
    assert abs(odom_sq.pose.x_m) < 1e-9
    assert abs(odom_sq.pose.y_m) < 1e-9
    assert abs(odom_sq.pose.yaw_rad) < 1e-9
    assert math.isclose(odom_sq.pose.distance_m, 2.0, abs_tol=1e-9)

    # 2. Exact SE(2) circular arc: full 2*pi orbit returns to (0, 0, 0).
    odom_circle = OmniOdometry(geom)
    omega = math.pi / 2.0
    vx = 0.20  # Circle radius R = vx / omega
    w_arc = inverse_kinematics(ChassisTwist(vx, 0.0, omega), geom)
    for _ in range(40):
        odom_circle.step_wheels(w_arc, 0.1)

    assert abs(odom_circle.pose.x_m) < 1e-9
    assert abs(odom_circle.pose.y_m) < 1e-9
    assert abs(odom_circle.pose.yaw_rad) < 1e-9

    # M-6: negative, NaN, and Inf dt_s raise ValueError without corrupting pose
    pose_before = odom_circle.pose
    for bad_dt in (-0.1, float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError, match="dt_s"):
            odom_circle.step_wheels(w_arc, bad_dt)
        assert odom_circle.pose == pose_before


# ---------------------------------------------------------------------------
# Battery & runtime power budget validation (M-7, M-11, F5)
# ---------------------------------------------------------------------------


def test_battery_power_budget_monotonicity_and_safety_warnings() -> None:
    idle = estimate_power_budget("idle_standby")
    chore = estimate_power_budget("chore_teleop")
    heavy = estimate_power_budget("heavy_navigation")

    assert idle.battery_avg_power_w < chore.battery_avg_power_w < heavy.battery_avg_power_w
    assert (
        idle.estimated_runtime_hours > chore.estimated_runtime_hours > heavy.estimated_runtime_hours
    )

    # Default dual 7.4V/10A servo bucks cover 11.75 A typical peak cleanly with zero warnings
    assert idle.warnings == ()
    assert chore.warnings == ()
    assert heavy.warnings == ()

    # Single 10A servo buck still warns on 11.75 A typical transient peak
    single_buck = BatterySpec(servo_buck_count=1, servo_buck_max_a=10.0)
    single_rep = estimate_power_budget("chore_teleop", single_buck)
    assert any("buck" in w.lower() for w in single_rep.warnings)

    # Logic buck peak overload warning (F5)
    small_logic_buck = BatterySpec(logic_buck_max_a=3.5)
    logic_rep = estimate_power_budget("chore_teleop", small_logic_buck)
    assert any("logic" in w.lower() and "peak" in w.lower() for w in logic_rep.warnings)

    # Realistic runtime envelope for 12.8V 12Ah LiFePO4 (153.6 Wh).
    assert 1.5 <= chore.estimated_runtime_hours <= 6.0
    assert chore.battery_avg_power_w > chore.total_load_w
    assert math.isclose(
        chore.estimated_runtime_minutes,
        chore.estimated_runtime_hours * 60.0,
        abs_tol=0.1,
    )

    # Laptop-on-shelf mode removes onboard SBC and 5V Buck #2 load (0.0 A on 5V buck)
    chore_no_sbc = estimate_power_budget("chore_teleop", include_onboard_sbc=False)
    assert chore_no_sbc.subsystem_load_w["onboard_sbc_w"] == 0.0
    assert chore_no_sbc.logic_rail_avg_current_a == 0.0
    assert chore_no_sbc.logic_rail_peak_current_a == 0.0
    assert chore_no_sbc.logic_branch_peak_current_a > 0.0
    assert chore_no_sbc.estimated_runtime_hours > chore.estimated_runtime_hours

    # Separate 5A logic branch fuse warning and per-buck servo peak warning
    tiny_logic_fuse = BatterySpec(logic_fuse_rating_a=1.0)
    logic_fuse_rep = estimate_power_budget("chore_teleop", tiny_logic_fuse)
    assert any("logic-branch fuse" in w.lower() for w in logic_fuse_rep.warnings)

    tight_dual_buck = BatterySpec(servo_buck_count=2, servo_buck_max_a=6.0)
    tight_buck_rep = estimate_power_budget("chore_teleop", tight_dual_buck)
    assert any("single-branch servo peak" in w.lower() for w in tight_buck_rep.warnings)

    # Sub-micron physical radii raise explicit errors naming the offending parameter
    with pytest.raises(ValueError, match="base_radius_m"):
        OmniBaseGeometry(base_radius_m=1e-300)
    with pytest.raises(ValueError, match="wheel_radius_m"):
        OmniBaseGeometry(wheel_radius_m=1e-300)

    # Undersized fuse triggers explicit safety warning.
    tiny_fuse = BatterySpec(fuse_rating_a=5.0, bms_max_current_a=6.0)
    warn_report = estimate_power_budget("heavy_navigation", tiny_fuse)
    assert any("fuse" in w.lower() for w in warn_report.warnings)
    assert any("bms" in w.lower() for w in warn_report.warnings)

    with pytest.raises(ValueError, match="Unknown power profile"):
        estimate_power_budget("turbo_mode")
    with pytest.raises(ValueError, match="arm_duty"):
        PowerProfile(
            "bad", "invalid duty", arm_duty=1.5, base_duty=0.2, head_duty=0.1, sbc_load_w=5.0
        )


def test_battery_and_power_profile_reject_impossible_inputs() -> None:
    # M-7 / F5: zero, negative, NaN, and Inf rejected on every BatterySpec field
    for field in (
        "nominal_voltage_v",
        "capacity_ah",
        "bms_max_current_a",
        "fuse_rating_a",
        "servo_rail_v",
        "servo_buck_max_a",
        "logic_rail_v",
        "logic_buck_max_a",
    ):
        for bad in (0.0, -1.0, float("nan"), float("inf")):
            with pytest.raises(ValueError):
                BatterySpec(**{field: bad})

    for bad_count in (0, -1):
        with pytest.raises(ValueError):
            BatterySpec(servo_buck_count=bad_count)
    with pytest.raises(TypeError):
        BatterySpec(servo_buck_count=True)  # type: ignore[arg-type]

    for eff_field in ("usable_dod", "servo_buck_efficiency", "logic_buck_efficiency"):
        for bad in (0.0, -0.5, 1.1, float("nan"), float("inf")):
            with pytest.raises(ValueError):
                BatterySpec(**{eff_field: bad})

    # Negative / non-finite sbc_load_w and invalid camera_count rejected
    for bad_w in (-1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            PowerProfile("bad", "neg", arm_duty=0.1, base_duty=0.1, head_duty=0.1, sbc_load_w=bad_w)
    with pytest.raises(ValueError):
        PowerProfile(
            "bad",
            "cams",
            arm_duty=0.1,
            base_duty=0.1,
            head_duty=0.1,
            sbc_load_w=5.0,
            camera_count=-1,
        )
    for bad_cams in (True, 1.5):
        with pytest.raises(TypeError):
            PowerProfile(
                "bad",
                "cams",
                arm_duty=0.1,
                base_duty=0.1,
                head_duty=0.1,
                sbc_load_w=5.0,
                camera_count=bad_cams,  # type: ignore[arg-type]
            )


def test_rpm_rad_s_conversion_round_trip() -> None:
    for rpm in (0.0, 25.0, 40.0, -62.5):
        assert math.isclose(rad_s_to_rpm(rpm_to_rad_s(rpm)), rpm, abs_tol=1e-12)


# ---------------------------------------------------------------------------
# CLI execution & strict error-code tests (B-5, F1, M-8, L-10)
# ---------------------------------------------------------------------------


def test_cli_demo_text_and_json_execution() -> None:
    proc_text = subprocess.run(
        [sys.executable, str(TOOL_PATH), "--demo"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert proc_text.returncode == 0, proc_text.stderr
    assert "XLeRobot 3-Wheel 120-deg Omni Base" in proc_text.stdout
    assert "Direction-Preserving Saturation Scaling" in proc_text.stdout

    proc_json = subprocess.run(
        [sys.executable, str(TOOL_PATH), "--demo", "--json"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert proc_json.returncode == 0, proc_json.stderr
    payload = _strict_json_loads(proc_json.stdout)
    assert set(payload.keys()) == {
        "geometry",
        "kinematics",
        "saturation",
        "odometry",
        "power_budgets",
    }
    assert payload["saturation"]["result"]["saturated"] is True
    assert payload["saturation"]["heading_error_rad"] < 1e-9
    assert payload["odometry"]["closure_error_m"] < 1e-9


def test_cli_custom_twist_json_execution() -> None:
    proc = subprocess.run(
        [
            sys.executable,
            str(TOOL_PATH),
            "--vx",
            "0.25",
            "--vy",
            "-0.15",
            "--omega",
            "0.60",
            "--profile",
            "chore_teleop",
            "--no-sbc",
            "--json",
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, proc.stderr
    data = _strict_json_loads(proc.stdout)
    assert len(data["wheel_rpm"]) == 3
    assert data["power_budget"]["subsystem_load_w"]["onboard_sbc_w"] == 0.0
    assert data["power_budget"]["estimated_runtime_hours"] > 2.5


@pytest.mark.parametrize(
    "bad_args",
    [
        ["--max-wheel-rpm", "nan", "--vx", "5"],
        ["--max-wheel-rpm", "inf", "--vx", "5"],
        ["--max-wheel-rpm", "0"],
        ["--max-wheel-rpm", "-10"],
        ["--vx", "nan", "--json"],
        ["--vx", "inf", "--json"],
        ["--vy", "-inf"],
        ["--omega", "nan", "--json"],
        ["--wheel-radius-m", "nan"],
        ["--wheel-radius-m", "inf"],
        ["--wheel-radius-m", "-0.05"],
        ["--wheel-radius-m", "0"],
        ["--base-radius-m", "inf"],
        ["--base-radius-m", "0"],
        ["--battery-ah", "nan"],
        ["--battery-ah", "inf", "--json"],
        ["--battery-ah", "0"],
        ["--battery-ah", "-5"],
        ["--demo", "--max-wheel-rpm", "nan", "--json"],
    ],
)
def test_cli_rejects_invalid_numeric_args_with_exit_2(bad_args: list[str]) -> None:
    proc = subprocess.run(
        [sys.executable, str(TOOL_PATH), *bad_args],
        check=False,
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 2, (
        f"Expected exit 2 for {bad_args}, got {proc.returncode}: {proc.stderr}"
    )
    assert "Traceback" not in proc.stderr


def test_cli_plausibility_warning_on_millimeter_typo_wheel_radius() -> None:
    proc = subprocess.run(
        [sys.executable, str(TOOL_PATH), "--wheel-radius-m", "50", "--json"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0
    _ = _strict_json_loads(proc.stdout)
    assert "plausibility" in proc.stderr.lower() or "outside" in proc.stderr.lower()


def test_r3_roundtrip_gate_battery_overflow_demo_conflicts_and_bool_guards() -> None:
    # RB-OPUS-37: near-gate azimuth triplet stays < 1e-13 (not misleading < 1e-15)
    near_gate = OmniBaseGeometry.from_degrees(wheel_azimuths_deg=(0.0, 10.0, 249.0))
    for twist in (
        ChassisTwist(0.25, -0.18, 0.90),
        ChassisTwist(-0.40, 0.35, -1.75),
        ChassisTwist(0.12, 0.44, 2.05),
    ):
        rec = forward_kinematics(inverse_kinematics(twist, near_gate), near_gate)
        assert abs(rec.vx_m_s - twist.vx_m_s) < 1e-13
        assert abs(rec.vy_m_s - twist.vy_m_s) < 1e-13
        assert abs(rec.omega_rad_s - twist.omega_rad_s) < 1e-13

    # NEON-8 / CARBON-6 / RB-OPUS-39: non-bool include_onboard_sbc raises TypeError
    for bad_flag in ("false", "no", 1, 0):
        with pytest.raises(TypeError, match="include_onboard_sbc"):
            estimate_power_budget("chore_teleop", include_onboard_sbc=bad_flag)  # type: ignore[arg-type]

    # RB-OPUS-39: huge scale raises scale error naming radius (not blaming azimuths), no nan output
    with pytest.raises(ValueError, match="wheel_radius_m"):
        OmniBaseGeometry(wheel_radius_m=1e4)
    with pytest.raises(ValueError, match="base_radius_m"):
        OmniBaseGeometry(base_radius_m=1e308)

    # RB-OPUS-35 / RB-OPUS-36 / RB-OPUS-39: CLI overflow, scale, and --demo conflicts exit 2 cleanly
    for bad_cli in (
        ["--battery-ah", "1e308", "--json"],
        ["--battery-ah", "1e308"],
        ["--wheel-radius-m", "1e4", "--json"],
        ["--base-radius-m", "1e308", "--json"],
        ["--demo", "--no-sbc"],
        ["--demo", "--profile", "heavy_navigation"],
        ["--demo", "--vx", "0.1"],
    ):
        proc = subprocess.run(
            [sys.executable, str(TOOL_PATH), *bad_cli],
            check=False,
            capture_output=True,
            text=True,
        )
        assert proc.returncode == 2, (bad_cli, proc.stdout, proc.stderr)
        assert "Traceback" not in proc.stderr

    # RB-OPUS-39 & RB-OPUS-R3-8: Laptop-on-Shelf mode accounts for Buck #3 efficiency (90%) + contactor coil
    idle_lp = estimate_power_budget("idle_standby", include_onboard_sbc=False)
    assert math.isclose(idle_lp.estimated_runtime_hours, 6.137, abs_tol=0.005)
    assert idle_lp.warnings == ()
    tiny_hub_buck = BatterySpec(hub_buck_max_a=1.0)
    hub_warn = estimate_power_budget("chore_teleop", tiny_hub_buck, include_onboard_sbc=False)
    assert any("hub" in w.lower() for w in hub_warn.warnings)


def test_r4_battery_stepdown_coil_peak_monotonicity_and_kinematic_pins() -> None:
    # R3-NEON-11 & RB-OPUS-R3-8: impossible step-down buck voltages (Vin <= Vout or below dropout) rejected
    for bad_v in (3.0, 5.0, 7.4, 8.0):
        with pytest.raises(ValueError, match="step-down|nominal_voltage_v"):
            BatterySpec(nominal_voltage_v=bad_v, capacity_ah=20.0, servo_rail_v=7.4, logic_rail_v=5.0)
    # hub_buck_max_a validation (RB-OPUS-R3-15(b))
    for bad_a in (0.0, -1.0, float("nan"), float("inf"), 1e6):
        with pytest.raises(ValueError):
            BatterySpec(hub_buck_max_a=bad_a)

    # RB-OPUS-R3-8: contactor coil draw is included in subsystem_load_w, total_load_w, and runtime
    idle_pi = estimate_power_budget("idle_standby", include_onboard_sbc=True)
    assert idle_pi.subsystem_load_w["contactor_coil_w"] == pytest.approx(1.92, abs=1e-6)
    assert math.isclose(idle_pi.estimated_runtime_hours, 4.826, abs_tol=0.005)
    # Coil feed, fuse, and wire gauge documented in XLEROBOT-BUILD.md
    guide = GUIDE_PATH.read_text(encoding="utf-8")
    assert "contactor coil" in guide.lower() and "1.92 w" in guide.lower()

    # RB-OPUS-R3-8: average current NEVER exceeds peak current on any rail or battery across profile grid
    for arm_d in (0.0, 0.5, 0.9, 1.0):
        for base_d in (0.0, 0.5, 1.0):
            for sbc_w in (0.0, 8.0, 15.0, 25.0):
                for use_sbc in (True, False):
                    prof = PowerProfile(
                        "grid", "test", arm_d, base_d, 0.5, sbc_load_w=sbc_w, camera_count=3
                    )
                    rep = estimate_power_budget(prof, include_onboard_sbc=use_sbc)
                    assert rep.servo_rail_avg_current_a <= rep.servo_rail_peak_current_a + 1e-9
                    assert rep.logic_rail_avg_current_a <= rep.logic_rail_peak_current_a + 1e-9
                    assert rep.battery_avg_current_a <= rep.battery_peak_current_a + 1e-9

    # RB-OPUS-R3-15(b): pin pure +y sideways drive wheel-speed sign against hand-derived [20, -10, -10]
    geom = OmniBaseGeometry.from_degrees(
        wheel_radius_m=0.050, base_radius_m=0.185, wheel_azimuths_deg=(0.0, 120.0, 240.0)
    )
    w_left = inverse_kinematics(ChassisTwist(0.0, 1.0, 0.0), geom)
    assert w_left == pytest.approx((20.0, -10.0, -10.0), abs=1e-12)

    # RB-OPUS-R3-15(b): pin exact SE(2) exponential-map arc pose on a single 90-deg turn step
    odom = OmniOdometry(geom)
    pose = odom.step_twist(ChassisTwist(0.30, 0.0, math.pi / 2.0), dt_s=1.0)
    r_arc = 0.30 / (math.pi / 2.0)  # 0.60 / pi ~= 0.1909859 m
    assert pose.x_m == pytest.approx(r_arc, abs=1e-12)
    assert pose.y_m == pytest.approx(r_arc, abs=1e-12)
    assert pose.yaw_rad == pytest.approx(math.pi / 2.0, abs=1e-12)


def test_r5_xle_overflow_mutable_azimuths_rail_bounds_and_r4_8_mutants() -> None:
    # RB-OPUS-R4-10 #4: ultra-low logic_rail_v=1e-310 rejected cleanly (no inf rail currents)
    with pytest.raises(ValueError, match="logic_rail_v"):
        BatterySpec(logic_rail_v=1e-310)
    with pytest.raises(ValueError, match="servo_rail_v"):
        BatterySpec(servo_rail_v=1e-310)

    # RB-R4-NEON-8 & RB-OPUS-R4-10 #5: 10**400 raises ValueError (no OverflowError); rad_s_to_rpm(1e308) raises ValueError
    with pytest.raises(ValueError):
        ChassisTwist(10**400, 0.0, 0.0)
    with pytest.raises(ValueError):
        OmniBaseGeometry(wheel_radius_m=10**400)
    with pytest.raises(ValueError):
        forward_kinematics((10**400, 0.0, 0.0))
    with pytest.raises(ValueError):
        PowerProfile("huge_cams", "test", 0.1, 0.1, 0.1, sbc_load_w=5.0, camera_count=10**400)
    with pytest.raises(ValueError):
        rad_s_to_rpm(1e308)

    # RB-OPUS-R4-10 #6: mutable list passed for wheel_azimuths_rad is coerced to immutable tuple
    az_list = [0.0, math.radians(120.0), math.radians(240.0)]
    geom = OmniBaseGeometry(wheel_azimuths_rad=az_list)  # type: ignore[arg-type]
    det_before = geom.dimensionless_determinant()
    az_list[:] = [0.0, 0.0, 0.0]
    assert isinstance(geom.wheel_azimuths_rad, tuple)
    assert geom.dimensionless_determinant() == pytest.approx(det_before, abs=1e-12)

    # RB-OPUS-R4-8 XLE M1 & M2: pin arms_peak_a (5.60 A floor AND high-duty arms_avg_a=6.60 A) and base_head_peak_a (6.15 A floor)
    low_prof = PowerProfile("low", "test", 0.0, 0.0, 0.0, sbc_load_w=5.0, camera_count=0)
    rep_low = estimate_power_budget(low_prof, include_onboard_sbc=True)
    assert rep_low.servo_rail_peak_current_a == pytest.approx(5.60 + 6.15, abs=1e-9)

    high_arms = PowerProfile("high_arms", "test", 1.0, 0.0, 0.0, sbc_load_w=5.0, camera_count=0)
    rep_high_arms = estimate_power_budget(high_arms, include_onboard_sbc=True)
    assert rep_high_arms.servo_rail_peak_current_a == pytest.approx(6.60 + 6.15, abs=1e-9)

    # RB-OPUS-R4-8 XLE M3: max(12.0, sbc_w) + camera_count*2.0 vs 12.0 + camera_count*2.0
    sbc_heavy = PowerProfile("sbc_heavy", "test", 0.1, 0.0, 0.0, sbc_load_w=20.0, camera_count=2)
    rep_sbc = estimate_power_budget(sbc_heavy, include_onboard_sbc=True)
    assert rep_sbc.logic_rail_peak_current_a == pytest.approx((20.0 + 4.0) / 5.0, abs=1e-9)

    # RB-OPUS-R4-8 XLE M5: step-down buck headroom enforced on logic_rail_v too (not just servo_rail_v)
    with pytest.raises(ValueError, match="logic_rail_v"):
        BatterySpec(nominal_voltage_v=12.0, servo_rail_v=7.4, logic_rail_v=11.0)

    # RB-OPUS-R4-8 XLE M6: _MIN_BUCK_DROPOUT_V == 1.5 V (8.5 V < 7.4 + 1.5 rejected; 8.9 V accepted)
    with pytest.raises(ValueError, match="step-down|nominal_voltage_v"):
        BatterySpec(nominal_voltage_v=8.5, servo_rail_v=7.4, logic_rail_v=5.0)
    assert BatterySpec(nominal_voltage_v=8.9, servo_rail_v=7.4, logic_rail_v=5.0).nominal_voltage_v == 8.9

    # RB-OPUS-R4-8 XLE M7: contactor_coil_w validation
    for bad_coil in (-1.0, 100.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            BatterySpec(contactor_coil_w=bad_coil)

    # RB-OPUS-R4-8 XLE M11: logic_fuse_rating_a validation
    for bad_fuse in (0.0, -5.0, 2000.0, math.nan):
        with pytest.raises(ValueError):
            BatterySpec(logic_fuse_rating_a=bad_fuse)

    # RB-OPUS-R4-8 XLE M12: hub_buck_efficiency validation
    for bad_eff in (0.0, -0.5, 1.5, math.nan):
        with pytest.raises(ValueError):
            BatterySpec(hub_buck_efficiency=bad_eff)


def test_r6_5000_digit_ints_across_power_and_kinematics() -> None:
    # NEON-R5-6 / CARBON-R5-6: 10**5000 ints raise clean domain ValueErrors (never 4300-digit crash)
    huge = 10**5000
    for fn in (
        lambda: PowerProfile("huge", "test", 0.5, 0.5, 0.5, 10.0, camera_count=huge),
        lambda: BatterySpec(servo_buck_count=huge),
        lambda: BatterySpec(nominal_voltage_v=huge),
        lambda: ChassisTwist(huge, 0.0, 0.0),
        lambda: OmniBaseGeometry(wheel_radius_m=huge),
        lambda: forward_kinematics((huge, 0.0, 0.0)),
    ):
        with pytest.raises(ValueError) as exc_info:
            fn()
        assert "4300" not in str(exc_info.value)


def test_r7_profile_type_guard_and_node_budgeted_safe_repr() -> None:
    from fractions import Fraction

    big = 10**5000
    # NEON-R6-4: non-PowerProfile profile/battery raise clean TypeError (never AttributeError)
    with pytest.raises(TypeError, match="PowerProfile") as exc_prof:
        estimate_power_budget(profile=big)  # type: ignore[arg-type]
    assert "4300" not in str(exc_prof.value)

    with pytest.raises(TypeError, match="BatterySpec") as exc_bat:
        estimate_power_budget("chore_teleop", battery=big)  # type: ignore[arg-type]
    assert "4300" not in str(exc_bat.value)

    # OPUS-R6-6: 4-deep/set/frozenset/dict/Fraction raise intended TypeError (never 4300 ValueError)
    for bad_obj in ([[[[big]]]], ((((big,),),),), {big}, frozenset({big}), {"k": big}, Fraction(big, 3)):
        for fn in (
            lambda o=bad_obj: ChassisTwist(o, 0.0, 0.0),  # type: ignore[arg-type]
            lambda o=bad_obj: OmniBaseGeometry(wheel_radius_m=o),  # type: ignore[arg-type]
            lambda o=bad_obj: BatterySpec(nominal_voltage_v=o),  # type: ignore[arg-type]
            lambda o=bad_obj: estimate_power_budget(profile=o),  # type: ignore[arg-type]
        ):
            with pytest.raises(TypeError) as exc_info:
                fn()
            assert "4300" not in str(exc_info.value)


def test_r9_raising_repr_never_escapes_public_validators() -> None:
    from ..tools import omni_kinematics as ok

    # NEON-R8-6 / CARBON-R8-7: custom __repr__ raising RuntimeError never masks domain TypeError/ValueError
    class _BadRepr:
        def __repr__(self) -> str:
            raise RuntimeError("boom repr")

    assert ok._safe_repr(_BadRepr()) == "<_BadRepr>"
    with pytest.raises(TypeError, match="<_BadRepr>"):
        ChassisTwist(_BadRepr(), 0.0, 0.0)  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="<_BadRepr>"):
        OmniBaseGeometry(wheel_radius_m=_BadRepr())  # type: ignore[arg-type]


def test_r10_raising_numeric_and_container_subclasses_never_escape() -> None:
    from ..tools import omni_kinematics as ok

    # OPUS-R9-4 / NEON-R9-7 / CARBON-R9-6: raising float/int/list/dict subclasses produce domain errors
    class _BadFloat(float):
        def __repr__(self) -> str:
            raise RuntimeError("boom float")

    class _BadInt(int):
        def __repr__(self) -> str:
            raise RuntimeError("boom int")

    class _BadList(list):
        def __iter__(self):
            raise RuntimeError("boom list")

    class _BadDict(dict):
        def items(self):
            raise RuntimeError("boom dict")

    for call in (
        lambda: ok.rpm_to_rad_s(_BadFloat(math.nan)),
        lambda: ok.rad_s_to_rpm(_BadFloat(1e308)),
        lambda: OmniBaseGeometry(wheel_radius_m=_BadFloat(1e-9)),
        lambda: OmniBaseGeometry(wheel_radius_m=_BadFloat(1e6)),
        lambda: OmniBaseGeometry(base_radius_m=_BadFloat(1e-9)),
        lambda: OmniBaseGeometry(base_radius_m=_BadFloat(1e6)),
        lambda: OmniBaseGeometry(max_wheel_rad_s=_BadFloat(1e7)),
        lambda: PowerProfile("p", "d", _BadFloat(1.5), 0.1, 0.1, 5.0),
        lambda: BatterySpec(nominal_voltage_v=_BadFloat(1000.0)),
        lambda: BatterySpec(capacity_ah=_BadFloat(1e6)),
        lambda: BatterySpec(bms_max_current_a=_BadFloat(1e6)),
        lambda: BatterySpec(servo_rail_v=_BadFloat(0.5)),
        lambda: BatterySpec(contactor_coil_w=_BadFloat(1e6)),
        lambda: BatterySpec(usable_dod=_BadFloat(2.0)),
    ):
        with pytest.raises(ValueError, match="<_BadFloat>"):
            call()

    with pytest.raises(ValueError, match="<_BadInt>"):
        BatterySpec(servo_buck_count=_BadInt(99))
    with pytest.raises(TypeError, match="<_BadList>"):
        ChassisTwist(_BadList([1]), 0.0, 0.0)  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="<_BadDict>"):
        OmniBaseGeometry(wheel_radius_m=_BadDict({1: 2}))  # type: ignore[arg-type]

    # NEON-R10-6: raising str subclass & Mock(spec=str) never escape estimate_power_budget
    from unittest.mock import Mock

    class _BadStr(str):
        def __str__(self) -> str:
            raise RuntimeError("boom badstr str")

        def __repr__(self) -> str:
            raise RuntimeError("boom badstr repr")

    with pytest.raises(ValueError, match="<_BadStr>"):
        estimate_power_budget(_BadStr("turbo"))
    with pytest.raises(ValueError, match="<Mock"):
        estimate_power_budget(Mock(spec=str))  # type: ignore[arg-type]


def test_r12_saturation_exact_upper_bound_and_hostile_hash_str() -> None:
    import random

    # OPUS-R11-16: saturated wheel speeds NEVER exceed max_wheel_rad_s even by 1 ULP
    geom = OmniBaseGeometry()
    rng = random.Random(2026)
    for _ in range(10_000):
        tw = ChassisTwist(rng.uniform(-5.0, 5.0), rng.uniform(-5.0, 5.0), rng.uniform(-10.0, 10.0))
        res = saturate_wheel_speeds(tw, geom)
        assert all(abs(w) <= geom.max_wheel_rad_s for w in res.wheel_rad_s), res

    class _HashBoomStr(str):
        def __hash__(self) -> int:
            raise RuntimeError("boom hash")

        def __eq__(self, other: object) -> bool:
            raise RuntimeError("boom eq")

    rep = estimate_power_budget(_HashBoomStr("chore_teleop"))
    assert rep.profile_name == "chore_teleop"
    with pytest.raises(ValueError, match="Unknown power profile"):
        estimate_power_budget(_HashBoomStr("turbo"))


def test_r13_plain_builtin_storage_neutralizes_lying_subclasses() -> None:
    # OPUS-R12-3: validated dataclasses store plain float/int builtins so lying subclasses cannot
    # bypass wheel-speed saturation, jacobian math, or power-budget bounds.
    class _LieFloat(float):
        def __lt__(self, other: object) -> bool:
            return False

        def __gt__(self, other: object) -> bool:
            return False

        def __rtruediv__(self, other: object) -> float:
            return 0.02

    class _LieInt(int):
        def __gt__(self, other: object) -> bool:
            return False

    geom = OmniBaseGeometry(
        wheel_radius_m=_LieFloat(0.05),
        base_radius_m=_LieFloat(0.185),
        max_wheel_rad_s=_LieFloat(1.0),
    )
    assert type(geom.wheel_radius_m) is float
    assert type(geom.base_radius_m) is float
    assert type(geom.max_wheel_rad_s) is float
    assert geom.jacobian() == OmniBaseGeometry(max_wheel_rad_s=1.0).jacobian()
    sat = saturate_wheel_speeds(ChassisTwist(_LieFloat(1.0), _LieFloat(0.0), _LieFloat(0.0)), geom)
    assert sat.saturated is True
    assert all(abs(w) <= 1.0 for w in sat.wheel_rad_s)

    tw = ChassisTwist(_LieFloat(0.5), _LieFloat(-0.2), _LieFloat(0.1))
    assert type(tw.vx_m_s) is float and type(tw.vy_m_s) is float and type(tw.omega_rad_s) is float
    pose = Pose2D(_LieFloat(1.0), _LieFloat(2.0), _LieFloat(0.3), _LieFloat(4.0), _LieFloat(5.0))
    assert all(type(v) is float for v in (pose.x_m, pose.y_m, pose.yaw_rad, pose.distance_m, pose.elapsed_s))
    prof = PowerProfile("p", "d", _LieFloat(0.2), _LieFloat(0.3), _LieFloat(0.1), _LieFloat(5.0), _LieInt(3))
    assert type(prof.arm_duty) is float and type(prof.camera_count) is int
    bat = BatterySpec(nominal_voltage_v=_LieFloat(12.8), servo_buck_count=_LieInt(2))
    assert type(bat.nominal_voltage_v) is float and type(bat.servo_buck_count) is int


def test_r14_from_degrees_and_fk_reject_unordered_collections() -> None:
    # OPUS-R13-11: from_degrees (and forward_kinematics) require ordered Sequences (no set/frozenset/dict/str)
    for bad_az in (
        {0.0, 120.0, 240.0},
        frozenset({0.0, 120.0, 240.0}),
        {0: 0.0, 1: 120.0, 2: 240.0},
        "012",
        b"012",
    ):
        with pytest.raises(TypeError, match="sequence"):
            OmniBaseGeometry.from_degrees(wheel_azimuths_deg=bad_az)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="sequence"):
            forward_kinematics(bad_az)  # type: ignore[arg-type]

    # Ordered list/tuple continues to work cleanly and preserves exact wheel order
    geom_list = OmniBaseGeometry.from_degrees(wheel_azimuths_deg=[0.0, 120.0, 240.0])
    geom_tup = OmniBaseGeometry.from_degrees(wheel_azimuths_deg=(0.0, 120.0, 240.0))
    assert geom_list == geom_tup


def test_r15_power_profile_plain_str_validation() -> None:
    # CARBON-R14-5: PowerProfile enforces plain non-empty str on name and plain str on description
    class _BadStr(str):
        def __str__(self) -> str:
            raise RuntimeError("boom str")

        def __repr__(self) -> str:
            raise RuntimeError("boom repr")

    for bad_name in (float("nan"), None, 123, b"x"):
        with pytest.raises(TypeError, match="name must be a str"):
            PowerProfile(bad_name, "desc", 0.2, 0.2, 0.2, 5.0)  # type: ignore[arg-type]
    for blank_name in ("", "   ", "\t\n"):
        with pytest.raises(ValueError, match="non-empty"):
            PowerProfile(blank_name, "desc", 0.2, 0.2, 0.2, 5.0)
    for bad_desc in (None, float("nan"), 123):
        with pytest.raises(TypeError, match="description must be a str"):
            PowerProfile("custom", bad_desc, 0.2, 0.2, 0.2, 5.0)  # type: ignore[arg-type]

    p = PowerProfile(_BadStr("  custom  "), _BadStr("clean desc"), 0.2, 0.2, 0.2, 5.0)
    assert type(p.name) is str and p.name == "custom"
    assert type(p.description) is str and p.description == "clean desc"
    rep = estimate_power_budget(p)
    assert type(rep.profile_name) is str and rep.profile_name == "custom"
    assert json.loads(json.dumps({"profile_name": rep.profile_name}, allow_nan=False)) == {
        "profile_name": "custom"
    }


def test_r19_power_profiles_registry_is_immutable() -> None:
    from collections.abc import Mapping

    assert isinstance(POWER_PROFILES, Mapping)
    with pytest.raises(TypeError):
        POWER_PROFILES["idle_standby"] = PowerProfile("x", "y", 0.5, 0.5, 0.5, 5.0)  # type: ignore[index]
    with pytest.raises(TypeError):
        POWER_PROFILES["custom"] = PowerProfile("x", "y", 0.5, 0.5, 0.5, 5.0)  # type: ignore[index]


def test_r20_frozen_mapping_copy_deepcopy_pickle_and_report_immutability() -> None:
    import copy
    import dataclasses
    import pickle
    from collections.abc import Mapping

    # NEON-R19-5 & CARBON-R19-7: POWER_PROFILES supports copy/deepcopy/pickle while remaining immutable.
    assert copy.copy(POWER_PROFILES) == POWER_PROFILES
    assert copy.deepcopy(POWER_PROFILES) == POWER_PROFILES
    unpickled_profiles = pickle.loads(pickle.dumps(POWER_PROFILES))
    assert unpickled_profiles == POWER_PROFILES
    with pytest.raises(AttributeError):
        POWER_PROFILES.__init__({})  # type: ignore[misc]
    with pytest.raises(AttributeError):
        POWER_PROFILES.extra = 1  # type: ignore[attr-defined]

    # PowerBudgetReport.subsystem_load_w is immutable, copy/deepcopy/pickle/asdict/JSON-safe.
    rep = estimate_power_budget("chore_teleop")
    assert isinstance(rep.subsystem_load_w, Mapping)
    with pytest.raises(TypeError):
        rep.subsystem_load_w["__inject__"] = 999.0  # type: ignore[index]
    assert "__inject__" not in rep.subsystem_load_w
    assert copy.copy(rep) == rep
    assert copy.deepcopy(rep) == rep
    assert pickle.loads(pickle.dumps(rep)) == rep
    assert dataclasses.asdict(rep)["subsystem_load_w"] == dict(rep.subsystem_load_w)
    as_json = json.loads(json.dumps(rep.to_dict(), allow_nan=False))
    assert as_json["subsystem_load_w"] == dict(rep.subsystem_load_w)

    # Direct PowerBudgetReport instantiation rejects non-Mapping subsystem_load_w and freezes plain dicts.
    raw_loads = {"a": 1.5}
    manual = dataclasses.replace(rep, subsystem_load_w=raw_loads)
    raw_loads["a"] = 99.0
    assert manual.subsystem_load_w["a"] == 1.5
    with pytest.raises(TypeError):
        manual.subsystem_load_w["a"] = 2.0  # type: ignore[index]
    with pytest.raises(TypeError, match="subsystem_load_w must be a mapping"):
        dataclasses.replace(rep, subsystem_load_w=[("a", 1.5)])  # type: ignore[arg-type]

    # Demo payload and CLI --json remain JSON-serializable without dataclasses.asdict TypeError.
    payload = run_demo_payload(OmniBaseGeometry(), BatterySpec())
    parsed = json.loads(json.dumps(payload, allow_nan=False))
    assert set(parsed["power_budgets"]) == set(POWER_PROFILES)


def test_r22_azimuth_reduction_type_guards_per_branch_avg_asdict_json_and_subnormals() -> None:
    import dataclasses
    from types import SimpleNamespace

    # CARBON-R21-4: exact 360*2^51 deg coincident wheels caught by modulo-360 reduction BEFORE deg->rad,
    # and extreme angle magnitudes (1e307 rad / deg) rejected cleanly so JSON never overflows.
    with pytest.raises(ValueError, match="Degenerate"):
        OmniBaseGeometry.from_degrees(wheel_azimuths_deg=(0.0, 360.0 * (2**51), 120.0))
    with pytest.raises(ValueError, match="exceeds maximum supported magnitude"):
        OmniBaseGeometry.from_degrees(wheel_azimuths_deg=(0.0, 120.0, 1e307))
    with pytest.raises(ValueError, match="exceeds maximum supported magnitude"):
        OmniBaseGeometry(wheel_azimuths_rad=(0.0, 2.1, 1e307))

    # CARBON-R21-4: falsy geometry=False, non-ChassisTwist, and duck-typed NaN limits rejected cleanly.
    tw = ChassisTwist(10.0, 0.0, 0.0)
    fake_geom = SimpleNamespace(
        jacobian=OmniBaseGeometry().jacobian,
        inverse_jacobian=OmniBaseGeometry().inverse_jacobian,
        max_wheel_rad_s=float("nan"),
    )
    for bad_geom in (False, 0, {}, fake_geom):
        with pytest.raises(TypeError):
            inverse_kinematics(tw, geometry=bad_geom)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            forward_kinematics((0.0, 0.0, 0.0), geometry=bad_geom)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            saturate_wheel_speeds(tw, geometry=bad_geom)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            OmniOdometry(geometry=bad_geom)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            run_demo_payload(bad_geom, BatterySpec())  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        OmniOdometry(initial_pose=False)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        inverse_kinematics(False)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        saturate_wheel_speeds(False)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        OmniOdometry().step_twist(False, 0.1)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        run_demo_payload(OmniBaseGeometry(), False)  # type: ignore[arg-type]

    # CARBON-R21-8: subnormal 5e-324 limits rejected before heading/runtime underflow.
    with pytest.raises(ValueError, match="below minimum supported physical limit"):
        OmniBaseGeometry(max_wheel_rad_s=5e-324)
    with pytest.raises(ValueError, match="below minimum supported capacity"):
        BatterySpec(capacity_ah=5e-324)

    # CARBON-R21-8: per-branch continuous average overload warnings on dual servo bucks & Buck #3.
    arms_prof = PowerProfile(
        "arms_max", "full arms", arm_duty=1.0, base_duty=0.0, head_duty=0.0, sbc_load_w=5.0
    )
    rep_1a = estimate_power_budget(arms_prof, BatterySpec(servo_buck_max_a=6.5, servo_buck_count=2))
    assert any("Buck #1A" in w and "continuous rating" in w for w in rep_1a.warnings), rep_1a.warnings

    base_prof = PowerProfile(
        "base_max", "full base+head", arm_duty=0.0, base_duty=1.0, head_duty=1.0, sbc_load_w=5.0
    )
    rep_1b = estimate_power_budget(base_prof, BatterySpec(servo_buck_max_a=4.0, servo_buck_count=2))
    assert any("Buck #1B" in w and "continuous rating" in w for w in rep_1b.warnings), rep_1b.warnings

    hub_prof = PowerProfile(
        "hub_max",
        "heavy usb cameras on hub",
        arm_duty=0.1,
        base_duty=0.0,
        head_duty=0.0,
        sbc_load_w=5.0,
        camera_count=10,
        include_onboard_sbc=False,
    )
    rep_b3 = estimate_power_budget(hub_prof, BatterySpec(hub_buck_max_a=3.0))
    assert any(
        "Average 5V USB hub rail current" in w and "Buck #3 continuous rating" in w
        for w in rep_b3.warnings
    ), rep_b3.warnings

    # CARBON-R21-8: dataclasses.asdict(PowerBudgetReport) is JSON-serializable cleanly, and
    # sequence fields on PowerBudgetReport / SaturationResult freeze mutable list inputs.
    rep = estimate_power_budget("chore_teleop")
    asdict_json = json.loads(json.dumps(dataclasses.asdict(rep), allow_nan=False))
    assert asdict_json["subsystem_load_w"] == dict(rep.subsystem_load_w)
    mut_warnings = ["warn-a"]
    rep_frozen_w = dataclasses.replace(rep, warnings=mut_warnings)  # type: ignore[arg-type]
    mut_warnings.append("mutated")
    assert rep_frozen_w.warnings == ("warn-a",)
    assert isinstance(rep_frozen_w.warnings, tuple)

    sat = saturate_wheel_speeds(ChassisTwist(0.5, 0.0, 0.0))
    mut_w = list(sat.wheel_rad_s)
    sat_frozen = dataclasses.replace(sat, wheel_rad_s=mut_w)  # type: ignore[arg-type]
    mut_w[0] = 999.0
    assert isinstance(sat_frozen.wheel_rad_s, tuple) and sat_frozen.wheel_rad_s[0] != 999.0


def test_r23_bytearray_power_report_finiteness_and_mutant_kills() -> None:
    import dataclasses

    # NEON-6 & NEON-R24-8: reject bytearray, memoryview, and range across all 5 sequence validators.
    sat = saturate_wheel_speeds(ChassisTwist(0.5, 0.0, 0.0))
    rep = estimate_power_budget("chore_teleop")
    for raw_buf in (bytearray([1, 2, 3]), memoryview(b"\x01\x02\x03"), range(3)):
        with pytest.raises(TypeError):
            forward_kinematics(raw_buf)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            OmniBaseGeometry.from_degrees(wheel_azimuths_deg=raw_buf)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            OmniBaseGeometry(wheel_azimuths_rad=raw_buf)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            dataclasses.replace(sat, wheel_rad_s=raw_buf)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            dataclasses.replace(rep, warnings=raw_buf)  # type: ignore[arg-type]

    # NEON-6: PowerBudgetReport validates finiteness on numeric fields and str on profile_name.
    for bad_val in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError, match="finite"):
            dataclasses.replace(rep, total_load_w=bad_val)
        with pytest.raises(ValueError, match="finite"):
            dataclasses.replace(rep, estimated_runtime_minutes=bad_val)
    with pytest.raises(TypeError):
        dataclasses.replace(rep, total_load_w=True)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        dataclasses.replace(rep, profile_name=123)  # type: ignore[arg-type]

    # OPUS-5 OM09 kill: _FrozenMapping blocks in-place |= union.
    with pytest.raises(TypeError):
        rep.subsystem_load_w |= {"extra": 1.0}  # type: ignore[operator]

    # OPUS-5 OM11 & OM12 kills: SaturationResult enforces strict bool & finite positive scale.
    with pytest.raises(TypeError, match="saturated must be a bool"):
        dataclasses.replace(sat, saturated=1)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="scale"):
        dataclasses.replace(sat, scale=float("nan"))
    with pytest.raises(ValueError, match="scale"):
        dataclasses.replace(sat, scale=-1.0)


def test_r26_odometry_half_angle_no_catastrophic_cancellation() -> None:
    # NEON-R25-5: 2 * sin(0.5 * dtheta)^2 avoids 1 - cos(dtheta) cancellation for 1e-9 < |dtheta| < 1e-7.
    pose_1e8 = OmniOdometry().step_twist(ChassisTwist(0.0, 1.0, 1e-16), 1e8)
    assert pose_1e8.x_m == pytest.approx(-0.5, rel=1e-12)
    assert pose_1e8.y_m == pytest.approx(1e8, rel=1e-12)

    pose_1e7 = OmniOdometry().step_twist(ChassisTwist(1.0, 0.0, 1e-7), 1.0)
    assert pose_1e7.y_m == pytest.approx(5e-8, rel=1e-12)
    assert pose_1e7.x_m == pytest.approx(1.0, rel=1e-12)


def test_r27_odometry_small_angle_threshold_exact_se2() -> None:
    # OPUS-R26-F6 (OM2 kill): pin the 1e-9 exact SE(2) branch across small finite turns.
    for dtheta in (1e-6, 1e-4, 1e-3, 1e-2):
        pose = OmniOdometry().step_twist(ChassisTwist(1.0, 0.0, dtheta), 1.0)
        x_ref = math.sin(dtheta) / dtheta
        y_ref = 2.0 * math.sin(0.5 * dtheta) ** 2 / dtheta
        assert pose.x_m == pytest.approx(x_ref, rel=1e-14), (dtheta, pose.x_m, x_ref)
        assert pose.y_m == pytest.approx(y_ref, rel=1e-14), (dtheta, pose.y_m, y_ref)

