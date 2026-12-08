"""Verification suite for the XLeRobot Phase-2 upgrade BOM, kinematics, and CLI."""

from __future__ import annotations

import csv
import json
import math
import subprocess
import sys
from decimal import Decimal
from pathlib import Path

import pytest

from ..tools.omni_kinematics import (
    BatterySpec,
    ChassisTwist,
    OmniBaseGeometry,
    OmniOdometry,
    PowerProfile,
    estimate_power_budget,
    forward_kinematics,
    inverse_kinematics,
    rad_s_to_rpm,
    rpm_to_rad_s,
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

OFFICIAL_SO101_PAIR_BOM_USD = Decimal("229.88")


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
    assert len(rows) >= 10

    seen_ids: set[str] = set()
    incremental_total = Decimal("0.00")
    reused_rows: list[dict[str, str]] = []

    for row in rows:
        item_id = row["id"].strip()
        assert item_id, "BOM id must be non-empty"
        assert item_id not in seen_ids, f"Duplicate BOM id: {item_id}"
        seen_ids.add(item_id)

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

    assert len(reused_rows) >= 1, "BOM must include at least one $0.00 reused_from_so101 row"
    assert Decimal("415.00") <= incremental_total <= Decimal("445.00"), (
        f"Incremental BOM total ${incremental_total} outside ~$430 target band"
    )
    combined_total = OFFICIAL_SO101_PAIR_BOM_USD + incremental_total
    assert Decimal("645.00") <= combined_total <= Decimal("675.00"), (
        f"Combined BOM total ${combined_total} outside ~$660 target band"
    )


def test_bom_contains_required_xlerobot_components_and_trap_warnings() -> None:
    _, rows = _load_bom_rows()
    by_id = {row["id"]: row for row in rows}

    # Verify core Phase-2 components exist with accurate specs.
    cart_rows = [r for r in rows if "RASKOG" in r["item"].upper()]
    assert len(cart_rows) == 1
    assert Decimal(cart_rows[0]["unit_usd"]) == Decimal("40.00")
    assert cart_rows[0]["trap_warning"]

    omni_rows = [r for r in rows if "omni wheel" in r["item"].lower()]
    assert len(omni_rows) == 1
    assert int(omni_rows[0]["qty"]) == 3

    base_servo_rows = [
        r for r in rows if "sts3215" in r["item"].lower() and "omni" in r["item"].lower()
    ]
    assert len(base_servo_rows) == 1
    assert int(base_servo_rows[0]["qty"]) == 3

    head_servo_rows = [
        r for r in rows if "sts3215" in r["item"].lower() and "pan/tilt" in r["item"].lower()
    ]
    assert len(head_servo_rows) == 1
    assert int(head_servo_rows[0]["qty"]) == 2

    # Ensure critical hardware traps (7.4V vs 12V, buck voltage verification) are explicit.
    assert "7.4V" in by_id["XLE-00"]["trap_warning"]
    assert "12V" in by_id["XLE-04"]["trap_warning"]
    assert "12V" in by_id["XLE-09"]["trap_warning"]
    assert "multimeter" in by_id["XLE-10"]["trap_warning"].lower()


def test_no_personal_local_paths_in_committed_build_files() -> None:
    slash = chr(47)
    forbidden_prefix = f"{slash}Users{slash}"
    for path in BUILD_DIR.rglob("*"):
        if path.is_file() and "__pycache__" not in path.parts:
            text = path.read_text(encoding="utf-8")
            assert forbidden_prefix not in text, f"Found personal local path in {path.name}"


# ---------------------------------------------------------------------------
# 3-wheel omni kinematics (IK <-> FK round-trip & physical symmetry)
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

    assert abs(recovered.vx_m_s - twist.vx_m_s) < 1e-9
    assert abs(recovered.vy_m_s - twist.vy_m_s) < 1e-9
    assert abs(recovered.omega_rad_s - twist.omega_rad_s) < 1e-9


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


def test_invalid_geometry_and_inputs_raise() -> None:
    with pytest.raises(ValueError, match="wheel_radius_m"):
        OmniBaseGeometry(wheel_radius_m=0.0)
    with pytest.raises(ValueError, match="base_radius_m"):
        OmniBaseGeometry(base_radius_m=-0.1)
    with pytest.raises(ValueError, match="max_wheel_rad_s"):
        OmniBaseGeometry(max_wheel_rad_s=0.0)
    with pytest.raises(ValueError, match="Degenerate"):
        OmniBaseGeometry.from_degrees(wheel_azimuths_deg=(0.0, 0.0, 120.0))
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
        max_wheel_rpm=50.0,
    )
    res = saturate_wheel_speeds(twist, geom)

    assert res.saturated is True
    assert 0.0 < res.scale < 1.0
    peak_w = max(abs(w) for w in res.wheel_rad_s)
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
    geom = OmniBaseGeometry.from_degrees(max_wheel_rpm=50.0)
    gentle = ChassisTwist(0.08, -0.05, 0.20)
    res = saturate_wheel_speeds(gentle, geom)

    assert res.saturated is False
    assert res.scale == 1.0
    assert res.wheel_rad_s == res.raw_wheel_rad_s
    assert abs(res.achieved_twist.vx_m_s - gentle.vx_m_s) < 1e-9
    assert abs(res.achieved_twist.vy_m_s - gentle.vy_m_s) < 1e-9
    assert abs(res.achieved_twist.omega_rad_s - gentle.omega_rad_s) < 1e-9


def test_uniform_scaling_beats_naive_clamping_on_heading_preservation() -> None:
    geom = OmniBaseGeometry.from_degrees(max_wheel_rpm=50.0)
    cmd = ChassisTwist(0.35, 0.15, 0.90)
    raw = inverse_kinematics(cmd, geom)

    # Naive per-wheel clamping corrupts the heading angle.
    naive = tuple(
        max(-geom.max_wheel_rad_s, min(geom.max_wheel_rad_s, w)) for w in raw
    )
    naive_twist = forward_kinematics(naive, geom)
    naive_heading_err = abs(wrap_angle(naive_twist.heading_rad - cmd.heading_rad))
    assert naive_heading_err > 1e-2

    # Uniform direction-preserving saturation keeps heading error < 1e-9.
    res = saturate_wheel_speeds(cmd, geom)
    scaled_heading_err = abs(wrap_angle(res.achieved_twist.heading_rad - cmd.heading_rad))
    assert scaled_heading_err < 1e-9


# ---------------------------------------------------------------------------
# SE(2) dead-reckoning odometry integration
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

    with pytest.raises(ValueError, match="dt_s"):
        odom_circle.step_wheels(w_arc, -0.1)


# ---------------------------------------------------------------------------
# Battery & runtime power budget sanity
# ---------------------------------------------------------------------------


def test_battery_power_budget_monotonicity_and_safety_warnings() -> None:
    idle = estimate_power_budget("idle_standby")
    chore = estimate_power_budget("chore_teleop")
    heavy = estimate_power_budget("heavy_navigation")

    assert idle.battery_avg_power_w < chore.battery_avg_power_w < heavy.battery_avg_power_w
    assert idle.estimated_runtime_hours > chore.estimated_runtime_hours > heavy.estimated_runtime_hours

    # Realistic runtime envelope for 12.8V 12Ah LiFePO4 (153.6 Wh).
    assert 1.5 <= chore.estimated_runtime_hours <= 6.0
    assert chore.battery_avg_power_w > chore.total_load_w
    assert math.isclose(
        chore.estimated_runtime_minutes,
        chore.estimated_runtime_hours * 60.0,
        abs_tol=0.1,
    )

    # Laptop-on-shelf mode removes onboard SBC load and increases runtime.
    chore_no_sbc = estimate_power_budget("chore_teleop", include_onboard_sbc=False)
    assert chore_no_sbc.subsystem_load_w["onboard_sbc_w"] == 0.0
    assert chore_no_sbc.estimated_runtime_hours > chore.estimated_runtime_hours

    # Undersized fuse triggers explicit safety warning.
    tiny_fuse = BatterySpec(fuse_rating_a=5.0, bms_max_current_a=6.0)
    warn_report = estimate_power_budget("heavy_navigation", tiny_fuse)
    assert any("fuse" in w.lower() for w in warn_report.warnings)
    assert any("bms" in w.lower() for w in warn_report.warnings)

    with pytest.raises(ValueError, match="Unknown power profile"):
        estimate_power_budget("turbo_mode")
    with pytest.raises(ValueError, match="arm_duty"):
        estimate_power_budget(
            PowerProfile("bad", "invalid duty", arm_duty=1.5, base_duty=0.2, head_duty=0.1, sbc_load_w=5.0)
        )


def test_rpm_rad_s_conversion_round_trip() -> None:
    for rpm in (0.0, 25.0, 50.0, -62.5):
        assert math.isclose(rad_s_to_rpm(rpm_to_rad_s(rpm)), rpm, abs_tol=1e-12)


# ---------------------------------------------------------------------------
# CLI execution tests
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
    payload = json.loads(proc_json.stdout)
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
    data = json.loads(proc.stdout)
    assert len(data["wheel_rpm"]) == 3
    assert data["power_budget"]["subsystem_load_w"]["onboard_sbc_w"] == 0.0
    assert data["power_budget"]["estimated_runtime_hours"] > 2.5
