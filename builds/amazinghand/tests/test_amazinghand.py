"""Verification suite for the Pollen Robotics AmazingHand engineering build."""

from __future__ import annotations

import csv
import json
import math
import subprocess
import sys
from decimal import Decimal
from pathlib import Path

import pytest

from ..tools.so101_hand_bridge import (
    DEFAULT_LEFT_START_ID,
    DEFAULT_RIGHT_START_ID,
    FINGER_NAMES,
    PRESET_POSES,
    BusCollisionError,
    DifferentialKinematicsParams,
    FingerPose,
    HandConfig,
    RailVoltageError,
    ServoVariantError,
    SimulatedSCSBus,
    SO101HandBridge,
    allocate_hand_ids,
    compute_scs_checksum,
    deg_to_scs_ticks,
    encode_scs_write_goal_position,
    finger_to_servos,
    scs_ticks_to_deg,
    servos_to_finger,
    validate_bus_topology,
    validate_servo_variant,
    validate_supply_voltage,
)

BUILD_DIR = Path(__file__).resolve().parents[1]
BOM_SINGLE_PATH = BUILD_DIR / "bom.csv"
BOM_PAIR_PATH = BUILD_DIR / "bom_pair.csv"
BRIDGE_CLI_PATH = BUILD_DIR / "tools" / "so101_hand_bridge.py"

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


def _load_bom_rows(csv_path: Path) -> tuple[list[str], list[dict[str, str]]]:
    with csv_path.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        assert reader.fieldnames is not None
        rows = list(reader)
        return list(reader.fieldnames), rows


def _assert_valid_bom_csv(csv_path: Path, expected_total: Decimal) -> list[dict[str, str]]:
    headers, rows = _load_bom_rows(csv_path)
    assert headers == EXPECTED_BOM_HEADERS
    assert len(rows) > 0

    running_total = Decimal("0.00")
    for row in rows:
        qty = Decimal(row["qty"])
        unit = Decimal(row["unit_usd"])
        line = Decimal(row["line_usd"])
        expected_line = (qty * unit).quantize(Decimal("0.01"))
        assert line == expected_line, (
            f"Line arithmetic mismatch in {csv_path.name} for {row['id']}: "
            f"{qty} * {unit} = {expected_line}, got {line}"
        )
        assert row["line_usd"] == f"{expected_line:.2f}"
        assert row["status"] in {"not_ordered", "reused_from_so101"}
        if row["status"] == "reused_from_so101":
            assert unit == Decimal("0.00")
            assert line == Decimal("0.00")
        running_total += line

    assert running_total == expected_total, (
        f"BOM sum mismatch in {csv_path.name}: expected {expected_total}, got {running_total}"
    )
    return rows


# ---------------------------------------------------------------------------
# 1. BOM Arithmetic, Schema, Carry-Over, Pair Cash-Out, and Repo Hygiene
# ---------------------------------------------------------------------------


def test_single_hand_bom_exact_171_82() -> None:
    rows = _assert_valid_bom_csv(BOM_SINGLE_PATH, Decimal("171.82"))
    by_id = {row["id"]: row for row in rows}

    # Servos: 8 x $9.00 = $72.00
    assert Decimal(by_id["ah-servo-scs0009"]["qty"]) == Decimal(8)
    assert Decimal(by_id["ah-servo-scs0009"]["line_usd"]) == Decimal("72.00")

    # M2 L19 ball-joint rod ends: 2 x 10-packs = $26.38
    assert Decimal(by_id["ah-balljoint-m2-l19"]["qty"]) == Decimal(2)
    assert Decimal(by_id["ah-balljoint-m2-l19"]["line_usd"]) == Decimal("26.38")

    # Threaded rod + pivot pins + igus bushings = $16.54
    mechanical_sub = (
        Decimal(by_id["ah-bushing-igus-gfm0608"]["line_usd"])
        + Decimal(by_id["ah-rod-m2-threaded"]["line_usd"])
        + Decimal(by_id["ah-pins-d2x10"]["line_usd"])
        + Decimal(by_id["ah-pins-d2x16"]["line_usd"])
    )
    assert mechanical_sub == Decimal("16.54")

    # Whole-spool checkout filament (1 kg PLA+ $15.00 + 1 kg TPE 83A $27.99) = $42.99
    filament_sub = Decimal(by_id["ah-filament-pla"]["line_usd"]) + Decimal(
        by_id["ah-filament-tpe"]["line_usd"]
    )
    assert filament_sub == Decimal("42.99")
    assert Decimal(by_id["ah-filament-pla"]["qty"]) == Decimal(1)
    assert Decimal(by_id["ah-filament-tpe"]["qty"]) == Decimal(1)

    # Carry-over SO-101 driver board & 5V PSU must match SO-101 part numbers at $0.00
    assert by_id["ah-driver-waveshare-carryover"]["part_number"] == "WS-25514"
    assert by_id["ah-psu-5v-carryover"]["part_number"] == "PSU-5V-5A-5521"
    for carry_id in ("ah-driver-waveshare-carryover", "ah-psu-5v-carryover"):
        assert by_id[carry_id]["status"] == "reused_from_so101"
        assert Decimal(by_id[carry_id]["line_usd"]) == Decimal("0.00")
        assert by_id[carry_id]["shared_with"] == "so-101"


def test_pair_bom_exact_286_76_and_cashout_band() -> None:
    rows = _assert_valid_bom_csv(BOM_PAIR_PATH, Decimal("286.76"))
    by_id = {row["id"]: row for row in rows}

    assert Decimal(by_id["ah-servo-scs0009"]["qty"]) == Decimal(16)
    assert Decimal(by_id["ah-servo-scs0009"]["line_usd"]) == Decimal("144.00")
    assert Decimal(by_id["ah-balljoint-m2-l19"]["qty"]) == Decimal(4)
    assert Decimal(by_id["ah-balljoint-m2-l19"]["line_usd"]) == Decimal("52.76")

    whole_spool_filament = Decimal(by_id["ah-filament-pla"]["line_usd"]) + Decimal(
        by_id["ah-filament-tpe"]["line_usd"]
    )
    assert whole_spool_filament == Decimal("42.99")

    # Whole-spool checkout sits squarely in the honest $285-$305 band with or without 3rd board
    cashout_base = Decimal("286.76")
    cashout_with_3rd_board = cashout_base + Decimal("10.60")
    assert Decimal("285.00") <= cashout_base <= Decimal("305.00")
    assert Decimal("285.00") <= cashout_with_3rd_board <= Decimal("305.00")


def test_all_four_hardware_traps_documented_in_bom_and_docs() -> None:
    _, rows = _load_bom_rows(BOM_SINGLE_PATH)
    by_id = {row["id"]: row for row in rows}

    servo_trap = by_id["ah-servo-scs0009"]["trap_warning"]
    assert "C001" in servo_trap
    assert "C013" in servo_trap
    assert "12V" in servo_trap
    assert "R:1-8" in servo_trap and "L:9-16" in servo_trap

    igus_trap = by_id["ah-bushing-igus-gfm0608"]["trap_warning"]
    assert "RS Online" in igus_trap
    assert "igus" in igus_trap.lower()
    assert "AliExpress" in igus_trap
    assert "artnr=GFM-0608-04" in by_id["ah-bushing-igus-gfm0608"]["url"]

    bom_md = (BUILD_DIR / "AMAZINGHAND-BOM.md").read_text(encoding="utf-8")
    assert "$171.82" in bom_md
    assert "$286.76" in bom_md
    assert "$99" in bom_md
    assert "C013" in bom_md
    assert "RS Online" in bom_md


def test_zero_personal_local_paths_in_build_folder() -> None:
    forbidden_prefix = "/" + "Users" + "/"
    for path in BUILD_DIR.rglob("*"):
        if path.is_file() and "__pycache__" not in path.parts:
            content = path.read_text(encoding="utf-8")
            assert forbidden_prefix not in content, f"Personal local path found in {path.name}"


# ---------------------------------------------------------------------------
# 2. Hardware Safety Guardrails (Traps #1, #2, #3)
# ---------------------------------------------------------------------------


def test_servo_variant_rejects_dual_axis_c013() -> None:
    assert validate_servo_variant("C001") == "C001"
    assert validate_servo_variant("c001") == "C001"

    with pytest.raises(ServoVariantError, match="C013"):
        validate_servo_variant("C013")

    with pytest.raises(ServoVariantError, match="C047"):
        validate_servo_variant("C047")


def test_rail_voltage_rejects_12v_and_out_of_range() -> None:
    for safe_v in (4.0, 5.0, 6.0, 7.4):
        assert validate_supply_voltage(safe_v) == pytest.approx(safe_v)

    with pytest.raises(RailVoltageError, match="12 V"):
        validate_supply_voltage(12.0)

    with pytest.raises(RailVoltageError):
        validate_supply_voltage(7.5)

    with pytest.raises(RailVoltageError):
        validate_supply_voltage(3.9)

    with pytest.raises(RailVoltageError):
        SimulatedSCSBus(supply_voltage_v=12.0)


def test_dual_hand_id_allocation_and_collision_rejection() -> None:
    right_ids = allocate_hand_ids("right")
    left_ids = allocate_hand_ids("left")
    assert right_ids == {"index": (1, 2), "middle": (3, 4), "ring": (5, 6), "thumb": (7, 8)}
    assert left_ids == {"index": (9, 10), "middle": (11, 12), "ring": (13, 14), "thumb": (15, 16)}

    # Valid dual-hand on one SCS bus
    report = validate_bus_topology(
        [
            HandConfig(side="right", start_id=DEFAULT_RIGHT_START_ID),
            HandConfig(side="left", start_id=DEFAULT_LEFT_START_ID),
        ]
    )
    assert report.valid is True
    assert report.servo_count == 16
    assert report.warnings == ()

    # Dual-hand collision on same bus must fail
    with pytest.raises(BusCollisionError, match="ID 1"):
        validate_bus_topology(
            [
                HandConfig(side="right", start_id=1),
                HandConfig(side="left", start_id=1),
            ]
        )

    # Partial overlap (right 1..8, left 8..15) must fail on ID 8
    with pytest.raises(BusCollisionError, match="ID 8"):
        validate_bus_topology(
            [
                HandConfig(side="right", start_id=1),
                HandConfig(side="left", start_id=8),
            ]
        )

    # Sharing physical bus with SO-101 STS IDs 1..6 when hand starts at 1 must fail
    with pytest.raises(BusCollisionError, match="SO-101"):
        validate_bus_topology(
            [HandConfig(side="right", bus_name="sts_arm_bus", start_id=1)],
            shared_physical_bus=True,
        )

    # Sharing physical bus with non-overlapping IDs (11..18) passes ID check with protocol warning
    shared_ok = validate_bus_topology(
        [HandConfig(side="right", bus_name="sts_arm_bus", start_id=11)],
        shared_physical_bus=True,
    )
    assert shared_ok.valid is True
    assert len(shared_ok.warnings) == 1
    assert "SCS" in shared_ok.warnings[0] and "STS" in shared_ok.warnings[0]


# ---------------------------------------------------------------------------
# 3. Analytical Differential Finger Kinematics & Clamping
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("hand_side", ["right", "left"])
@pytest.mark.parametrize(
    "params",
    [
        DifferentialKinematicsParams(),
        DifferentialKinematicsParams(k_flex=1.15, k_abd=0.85),
    ],
)
def test_differential_kinematics_roundtrip_sub_nanodegree(
    hand_side: str,
    params: DifferentialKinematicsParams,
) -> None:
    for flex in (-12.0, -5.0, 0.0, 17.5, 45.0, 72.25, 85.0):
        for abd in (-20.0, -7.5, 0.0, 8.25, 20.0):
            pair = finger_to_servos(
                flex,
                abd,
                hand_side=hand_side,  # type: ignore[arg-type]
                params=params,
                clamp=False,
            )
            recovered = servos_to_finger(
                pair.servo_a_deg,
                pair.servo_b_deg,
                hand_side=hand_side,  # type: ignore[arg-type]
                params=params,
            )
            assert abs(recovered.flex_deg - flex) < 1e-9
            assert abs(recovered.abd_deg - abd) < 1e-9


def test_differential_kinematics_symmetry_and_clamping() -> None:
    # Pure flexion drives servos equal-and-opposite
    pure_flex = finger_to_servos(40.0, 0.0, hand_side="right")
    assert pure_flex.servo_a_deg == pytest.approx(40.0)
    assert pure_flex.servo_b_deg == pytest.approx(-40.0)
    assert pure_flex.clamped is False

    # Pure abduction drives servos in the same rotational sense (mirrored L vs R)
    abd_right = finger_to_servos(0.0, 15.0, hand_side="right")
    abd_left = finger_to_servos(0.0, 15.0, hand_side="left")
    assert abd_right.servo_a_deg == pytest.approx(15.0)
    assert abd_right.servo_b_deg == pytest.approx(15.0)
    assert abd_left.servo_a_deg == pytest.approx(-15.0)
    assert abd_left.servo_b_deg == pytest.approx(-15.0)

    # Extreme out-of-range pose clamps cleanly
    extreme = finger_to_servos(160.0, 60.0, hand_side="right", clamp=True)
    assert extreme.clamped is True
    assert -105.0 <= extreme.servo_a_deg <= 105.0
    assert -105.0 <= extreme.servo_b_deg <= 105.0


def test_scs_tick_conversion_and_big_endian_packet_encoding() -> None:
    assert deg_to_scs_ticks(0.0) == 512
    assert scs_ticks_to_deg(512) == pytest.approx(0.0)

    # Big-endian encoding check: 0x0200 (512) -> high byte 0x02, low byte 0x00
    frame = encode_scs_write_goal_position(servo_id=3, position_ticks=0x0200, time_ms=0x0064)
    assert frame[:2] == b"\xff\xff"
    assert frame[2] == 3  # servo ID
    assert frame[3] == 9  # length = inst(1) + payload(7) + checksum(1)
    assert frame[4] == 0x03  # WRITE instruction
    assert frame[5] == 0x2A  # Goal Position register
    assert frame[6:8] == b"\x02\x00"  # BIG-ENDIAN position (SCS protocol)
    assert frame[8:10] == b"\x00\x64"  # BIG-ENDIAN time_ms = 100
    assert frame[-1] == compute_scs_checksum(frame[2:-1])


# ---------------------------------------------------------------------------
# 4. Bridge Presets, LeRobot Gripper Adapter, and CLI Execution
# ---------------------------------------------------------------------------


def test_bridge_presets_and_lerobot_gripper_mapping() -> None:
    bus = SimulatedSCSBus(supply_voltage_v=5.0)
    bridge = SO101HandBridge(
        [HandConfig(side="right", start_id=1), HandConfig(side="left", start_id=9)],
        bus,
    )

    for preset_name in PRESET_POSES:
        res = bridge.command_preset(preset_name, hand_side="right")
        assert len(res.packets) == 8
        assert set(res.servo_ticks.keys()) == set(range(1, 9))
        readback = bridge.read_hand_state(hand_side="right")
        # 10-bit quantization step is 300/1023 ~= 0.293 deg; readback stays within +/- 0.35 deg
        for finger in FINGER_NAMES:
            target = PRESET_POSES[preset_name][finger]
            assert abs(readback[finger].flex_deg - target.flex_deg) < 0.35
            assert abs(readback[finger].abd_deg - target.abd_deg) < 0.35

    # LeRobot normalized scalar clamping & interpolation
    open_res = bridge.command_lerobot_gripper(-0.4, hand_side="right")
    closed_res = bridge.command_lerobot_gripper(1.5, hand_side="right")
    mid_res = bridge.command_lerobot_gripper(0.5, hand_side="right")

    for finger in FINGER_NAMES:
        assert open_res.finger_poses[finger] == PRESET_POSES["open"][finger]
        assert closed_res.finger_poses[finger] == PRESET_POSES["power_grasp"][finger]
        expected_mid_flex = 0.5 * (
            PRESET_POSES["open"][finger].flex_deg + PRESET_POSES["power_grasp"][finger].flex_deg
        )
        assert mid_res.finger_poses[finger].flex_deg == pytest.approx(expected_mid_flex)

    # Full 8-DOF custom target command with clamping on left hand (IDs 9..16)
    custom_res = bridge.command_finger_targets(
        {
            "index": FingerPose(flex_deg=45.0, abd_deg=10.0),
            "middle": FingerPose(flex_deg=50.0, abd_deg=0.0),
            "ring": FingerPose(flex_deg=55.0, abd_deg=-5.0),
            "thumb": FingerPose(flex_deg=140.0, abd_deg=-40.0),  # exceeds safe bounds -> clamps
        },
        hand_side="left",
    )
    assert set(custom_res.servo_ticks.keys()) == set(range(9, 17))
    assert custom_res.any_clamped is True
    assert custom_res.finger_poses["thumb"] == FingerPose(flex_deg=95.0, abd_deg=-25.0)


def test_cli_demo_and_validate_bus_guardrails() -> None:
    demo = subprocess.run(
        [sys.executable, str(BRIDGE_CLI_PATH), "--demo", "--json"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert demo.returncode == 0, demo.stderr
    data = json.loads(demo.stdout)
    assert data["status"] == "ok"
    assert data["supply_voltage_v"] == 5.0
    assert data["servo_variant"] == "C001"
    assert set(data["presets"].keys()) == {"open", "pinch", "power_grasp", "point"}
    assert data["max_kinematics_roundtrip_error_deg"] < 1e-9

    # Valid dual-hand CLI check
    valid_bus = subprocess.run(
        [
            sys.executable,
            str(BRIDGE_CLI_PATH),
            "--validate-bus",
            "--hands",
            "both",
            "--voltage",
            "5.0",
            "--variant",
            "C001",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert valid_bus.returncode == 0, valid_bus.stderr

    # 12 V rail CLI rejection
    bad_voltage = subprocess.run(
        [sys.executable, str(BRIDGE_CLI_PATH), "--validate-bus", "--voltage", "12.0"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert bad_voltage.returncode == 2
    assert "12 V" in bad_voltage.stderr

    # C013 dual-axis CLI rejection
    bad_variant = subprocess.run(
        [sys.executable, str(BRIDGE_CLI_PATH), "--validate-bus", "--variant", "C013"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert bad_variant.returncode == 2
    assert "C013" in bad_variant.stderr

    # Colliding dual-hand IDs CLI rejection
    bad_ids = subprocess.run(
        [
            sys.executable,
            str(BRIDGE_CLI_PATH),
            "--validate-bus",
            "--hands",
            "both",
            "--left-start-id",
            "1",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert bad_ids.returncode == 2
    assert "collision" in bad_ids.stderr.lower()


def test_bom_part_number_variant_and_non_finite_hardening() -> None:
    # Full BOM part numbers with SCS0009 prefix must normalize cleanly
    assert validate_servo_variant("SCS0009-C001") == "C001"
    assert validate_servo_variant("scs0009 c001") == "C001"
    with pytest.raises(ServoVariantError, match="C013"):
        validate_servo_variant("SCS0009-C013")

    # Non-finite and boolean supply voltages must raise RailVoltageError (fail-closed)
    for bad_v in (math.nan, math.inf, -math.inf, True, False):
        with pytest.raises(RailVoltageError):
            validate_supply_voltage(bad_v)  # type: ignore[arg-type]

    # Non-finite kinematics parameters and inputs must raise ValueError
    with pytest.raises(ValueError):
        DifferentialKinematicsParams(k_flex=math.nan)
    with pytest.raises(ValueError):
        DifferentialKinematicsParams(servo_min_deg=math.inf)
    with pytest.raises(ValueError):
        finger_to_servos(math.nan, 0.0)
    with pytest.raises(ValueError):
        servos_to_finger(math.inf, 0.0)
    with pytest.raises(ValueError):
        deg_to_scs_ticks(math.nan)
    with pytest.raises((TypeError, ValueError)):
        scs_ticks_to_deg(True)  # type: ignore[arg-type]

    bus = SimulatedSCSBus(supply_voltage_v=5.0)
    bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], bus)
    with pytest.raises(ValueError):
        bridge.command_lerobot_gripper(math.nan)

    # CLI accepts SCS0009-C001 and exits 2 (no traceback) on NaN/Inf flags
    ok_bom_pn = subprocess.run(
        [sys.executable, str(BRIDGE_CLI_PATH), "--validate-bus", "--variant", "SCS0009-C001"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert ok_bom_pn.returncode == 0, ok_bom_pn.stderr

    for bad_argv in (
        ["--validate-bus", "--voltage", "nan"],
        ["--validate-bus", "--voltage", "inf"],
        ["--lerobot-gripper", "nan"],
        ["--lerobot-gripper", "inf"],
    ):
        proc = subprocess.run(
            [sys.executable, str(BRIDGE_CLI_PATH), *bad_argv],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 2, bad_argv
        assert "Traceback" not in proc.stderr, bad_argv
