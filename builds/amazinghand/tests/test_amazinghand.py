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
    BridgeCommandResult,
    BusCollisionError,
    BusValidationReport,
    DifferentialKinematicsParams,
    FingerPose,
    HandConfig,
    RailVoltageError,
    ServoPairAngles,
    ServoVariantError,
    SimulatedSCSBus,
    SO101HandBridge,
    allocate_hand_ids,
    compute_scs_checksum,
    deg_to_scs_ticks,
    deg_to_scs_ticks_with_clamp,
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

    # RB-OPUS-30: dynamically derive prorated pair, +3rd board, and simultaneous (+3rd board + 5V PSU)
    consumed_pair_filament = (
        Decimal(360) / Decimal(1000) * Decimal(by_id["ah-filament-pla"]["unit_usd"])
        + Decimal(140) / Decimal(1000) * Decimal(by_id["ah-filament-tpe"]["unit_usd"])
    ).quantize(Decimal("0.01"))
    assert consumed_pair_filament == Decimal("9.32")
    prorated_pair = Decimal("286.76") - whole_spool_filament + consumed_pair_filament
    assert prorated_pair == Decimal("253.09")

    cashout_base = Decimal("286.76")
    cashout_with_3rd_board = cashout_base + Decimal("10.60")
    cashout_simultaneous = cashout_with_3rd_board + Decimal("10.00")
    assert cashout_with_3rd_board == Decimal("297.36")
    assert cashout_simultaneous == Decimal("307.36")

    bom_md = (BUILD_DIR / "AMAZINGHAND-BOM.md").read_text(encoding="utf-8")
    assert "$253.09" in bom_md
    assert "$250.33" not in bom_md
    assert "$297.36" in bom_md
    assert "$307.36" in bom_md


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

    # Valid dual-hand on one SCS bus emits the non-blocking 16-servo ~6.4 A split-V+ PSU warning
    report = validate_bus_topology(
        [
            HandConfig(side="right", start_id=DEFAULT_RIGHT_START_ID),
            HandConfig(side="left", start_id=DEFAULT_LEFT_START_ID),
        ]
    )
    assert report.valid is True
    assert report.servo_count == 16
    assert len(report.warnings) == 1
    assert "6.4 A" in report.warnings[0] and "split V+" in report.warnings[0]

    # Single-hand (8x SCS0009) on one dedicated bus stays within 5 V / 5 A budget with no warnings
    single_report = validate_bus_topology([HandConfig(side="right", start_id=DEFAULT_RIGHT_START_ID)])
    assert single_report.valid is True
    assert single_report.servo_count == 8
    assert single_report.warnings == ()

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

    # RB-OPUS-R3-10: sharing physical bus even with non-overlapping IDs (11..18) fails by default
    # unless caller explicitly acknowledges mixed-protocol sequential bench use
    with pytest.raises(BusCollisionError, match="dedicated"):
        validate_bus_topology(
            [HandConfig(side="right", bus_name="sts_arm_bus", start_id=11)],
            shared_physical_bus=True,
        )

    shared_ok = validate_bus_topology(
        [HandConfig(side="right", bus_name="sts_arm_bus", start_id=11)],
        shared_physical_bus=True,
        allow_mixed_protocol=True,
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

    # RB-OPUS-26: LeRobot gripper defaults to LeRobot's 0..100 RANGE_0_100 percent scale
    # and supports explicit scale="unit" (0.0..1.0), always propagating out-of-range clamps.
    open_pct = bridge.command_lerobot_gripper(-40.0, hand_side="right")
    closed_pct = bridge.command_lerobot_gripper(150.0, hand_side="right")
    mid_pct = bridge.command_lerobot_gripper(50.0, hand_side="right")
    mid_unit = bridge.command_lerobot_gripper(0.5, hand_side="right", scale="unit")
    huge_pct = bridge.command_lerobot_gripper(1e308, hand_side="right")

    assert open_pct.any_clamped is True
    assert closed_pct.any_clamped is True
    assert huge_pct.any_clamped is True
    assert mid_pct.any_clamped is False
    assert mid_pct.servo_ticks == mid_unit.servo_ticks

    for finger in FINGER_NAMES:
        assert open_pct.finger_poses[finger] == PRESET_POSES["open"][finger]
        assert closed_pct.finger_poses[finger] == PRESET_POSES["power_grasp"][finger]
        expected_mid_flex = 0.5 * (
            PRESET_POSES["open"][finger].flex_deg + PRESET_POSES["power_grasp"][finger].flex_deg
        )
        assert mid_pct.finger_poses[finger].flex_deg == pytest.approx(expected_mid_flex)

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
    # RB-OPUS-R3-11 / NEON-R13-4: finger_poses reports executed FK of exact nearest feasible servos (105.0, -85.0) on left palm
    assert custom_res.finger_poses["thumb"] == FingerPose(flex_deg=95.0, abd_deg=-10.0)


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


def test_r3_hand_side_int_guards_cli_safety_and_doc_truth() -> None:
    # NEON-2 / CARBON-2 / RB-OPUS-38: _require_int enforced on start_id, arm_sts_ids, and SCS packets
    for bad_id in (float("nan"), 1.5, 2.5, True, False):
        with pytest.raises(TypeError):
            allocate_hand_ids("right", start_id=bad_id)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            HandConfig(side="right", start_id=bad_id)  # type: ignore[arg-type]

    with pytest.raises(TypeError):
        validate_bus_topology(
            [HandConfig(side="right", start_id=11)],
            shared_physical_bus=True,
            arm_sts_ids=[True],  # type: ignore[list-item]
        )

    for kwargs in (
        {"servo_id": True, "position_ticks": 512},
        {"servo_id": 1, "position_ticks": True},
        {"servo_id": 1, "position_ticks": 512, "time_ms": True},
        {"servo_id": 1, "position_ticks": 512, "speed": 1.5},
    ):
        with pytest.raises(TypeError):
            encode_scs_write_goal_position(**kwargs)  # type: ignore[arg-type]

    # NEON-6 / CARBON-2: invalid hand_side raises ValueError instead of silently mirroring
    for bad_side in ("Right", "LEFT", "r", "both"):
        with pytest.raises(ValueError, match="hand side"):
            finger_to_servos(0.0, 20.0, hand_side=bad_side)  # type: ignore[arg-type]
        with pytest.raises(ValueError, match="hand side"):
            servos_to_finger(20.0, 20.0, hand_side=bad_side)  # type: ignore[arg-type]

    # RB-OPUS-38: boundary voltage error preserves precision (never says "4.00 V is outside [4.0 V, 7.4 V]")
    with pytest.raises(RailVoltageError, match="3.999"):
        validate_supply_voltage(3.999)
    with pytest.raises(RailVoltageError, match="7.401"):
        validate_supply_voltage(7.401)

    # NEON-6 / RB-OPUS-27: CLI rejects unsafe/conflicting flag combinations and enforces shared-bus gate
    for bad_cli in (
        ["--demo", "--voltage", "12.0"],
        ["--demo", "--variant", "C013"],
        ["--preset", "pinch", "--lerobot-gripper", "50"],
        ["--preset", "pinch", "--shared-with-so101"],
        ["--lerobot-gripper", "50", "--shared-with-so101"],
        ["--preset", "pinch", "--gripper-scale", "unit"],
    ):
        proc = subprocess.run(
            [sys.executable, str(BRIDGE_CLI_PATH), *bad_cli],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 2, (bad_cli, proc.stdout, proc.stderr)
        assert "Traceback" not in proc.stderr

    # RB-OPUS-27: --hands left commands left-hand IDs 9..16 (and --hands both commands 1..16)
    proc_left = subprocess.run(
        [sys.executable, str(BRIDGE_CLI_PATH), "--preset", "pinch", "--hands", "left", "--json"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_left.returncode == 0, proc_left.stderr
    left_data = json.loads(proc_left.stdout)
    assert set(left_data["servo_ticks"].keys()) == {str(i) for i in range(9, 17)}

    # RB-OPUS-26: CLI --lerobot-gripper 50 (default percent) == --lerobot-gripper 0.5 --gripper-scale unit
    proc_pct = subprocess.run(
        [sys.executable, str(BRIDGE_CLI_PATH), "--lerobot-gripper", "50", "--json"],
        capture_output=True,
        text=True,
        check=False,
    )
    proc_unit = subprocess.run(
        [
            sys.executable,
            str(BRIDGE_CLI_PATH),
            "--lerobot-gripper",
            "0.5",
            "--gripper-scale",
            "unit",
            "--json",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_pct.returncode == 0 and proc_unit.returncode == 0
    assert json.loads(proc_pct.stdout)["servo_ticks"] == json.loads(proc_unit.stdout)["servo_ticks"]

    # RB-OPUS-31: BUILD_GUIDE.md separates Factory Default ID (`1`) from Assigned Bus IDs
    guide_md = (BUILD_DIR / "BUILD_GUIDE.md").read_text(encoding="utf-8")
    assert "| **Factory Default ID** | `1`" in guide_md
    assert "| **Assigned Bus IDs** |" in guide_md
    assert "Default Factory IDs" not in guide_md

    # RB-OPUS-32: AMAZINGHAND-BOM.md accurately documents Seeed kit's 12 V / 3 A adapter warning
    bom_md = (BUILD_DIR / "AMAZINGHAND-BOM.md").read_text(encoding="utf-8")
    assert "12 V / 3 A" in bom_md
    assert "5 V / 3 A adapter" not in bom_md
    assert "5 V/3 A PSU" not in bom_md


def test_r4_shared_bus_merging_arm_id_bounds_and_warning_surfacing() -> None:
    # RB-OPUS-R3-10: two hands with DIFFERENT bus_names on shared_physical_bus=True must collide
    with pytest.raises(BusCollisionError, match="ID 7"):
        validate_bus_topology(
            [
                HandConfig(side="right", bus_name="hand_a", start_id=7),
                HandConfig(side="left", bus_name="hand_b", start_id=7),
            ],
            shared_physical_bus=True,
            allow_mixed_protocol=True,
        )

    # RB-OPUS-R3-10: arm_sts_ids must be in 0..253 and unique
    for bad_arm_ids in ((0, 999, 999, -4), (-1, 2), (1, 254), (1, 2, 2)):
        with pytest.raises(ValueError):
            validate_bus_topology(
                [HandConfig(side="right", start_id=11)],
                arm_sts_ids=bad_arm_ids,
                shared_physical_bus=True,
                allow_mixed_protocol=True,
            )

    # RB-OPUS-R3-10: CLI --shared-with-so101 without --allow-mixed-protocol must exit non-zero (2)
    for argv in (
        ["--validate-bus", "--hands", "right", "--shared-with-so101", "--right-start-id", "7"],
        ["--preset", "pinch", "--hands", "right", "--shared-with-so101", "--right-start-id", "7"],
        ["--lerobot-gripper", "50", "--hands", "right", "--shared-with-so101", "--right-start-id", "7"],
    ):
        proc = subprocess.run(
            [sys.executable, str(BRIDGE_CLI_PATH), *argv],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 2, (argv, proc.stdout, proc.stderr)

    # R3-NEON-8: when acknowledged via --allow-mixed-protocol, --preset and --lerobot-gripper MUST
    # surface shared-bus warnings in BOTH JSON and text output
    for action_args in (["--preset", "pinch"], ["--lerobot-gripper", "50"]):
        base = [
            *action_args,
            "--hands",
            "right",
            "--shared-with-so101",
            "--allow-mixed-protocol",
            "--right-start-id",
            "7",
        ]
        proc_json = subprocess.run(
            [sys.executable, str(BRIDGE_CLI_PATH), *base, "--json"],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc_json.returncode == 0, proc_json.stderr
        data = json.loads(proc_json.stdout)
        assert len(data["warnings"]) >= 1
        assert "SCS" in data["warnings"][0] and "STS" in data["warnings"][0]

        proc_txt = subprocess.run(
            [sys.executable, str(BRIDGE_CLI_PATH), *base],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc_txt.returncode == 0, proc_txt.stderr
        assert "WARNING:" in proc_txt.stdout


def test_r4_center_tick_bounds_fk_clamped_pose_and_tick_saturation() -> None:
    # R3-NEON-8: center_tick must be within [0, 1023]
    for bad_center in (-100, -1, 1024, 2000):
        with pytest.raises(ValueError, match="center_tick"):
            deg_to_scs_ticks(0.0, center_tick=bad_center)
        with pytest.raises(ValueError, match="center_tick"):
            scs_ticks_to_deg(512, center_tick=bad_center)

    # RB-OPUS-R3-11: servo_min_deg / servo_max_deg outside +/-150 deg tick window rejected
    with pytest.raises(ValueError, match="150"):
        DifferentialKinematicsParams(k_flex=1.7, servo_min_deg=-170.0, servo_max_deg=170.0)

    # RB-OPUS-R3-11: right-hand index (95, 25) clamps servo_a to 105 -> executed FK is (87.5, 17.5)
    bus = SimulatedSCSBus(supply_voltage_v=5.0)
    bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], bus)
    res = bridge.command_finger_targets(
        {
            "index": FingerPose(flex_deg=95.0, abd_deg=25.0),
            "middle": FingerPose(flex_deg=0.0, abd_deg=0.0),
            "ring": FingerPose(flex_deg=0.0, abd_deg=0.0),
            "thumb": FingerPose(flex_deg=0.0, abd_deg=0.0),
        },
        hand_side="right",
    )
    assert res.any_clamped is True
    assert res.finger_poses["index"] == FingerPose(flex_deg=87.5, abd_deg=17.5)

    # RB-OPUS-R3-11: k_flex=1.7 with valid +/-150 deg bounds hits clamp & sets any_clamped=True
    params_17 = DifferentialKinematicsParams(k_flex=1.7, servo_min_deg=-150.0, servo_max_deg=150.0)
    bridge_17 = SO101HandBridge(
        [HandConfig(side="right", start_id=1)],
        SimulatedSCSBus(supply_voltage_v=5.0),
        kinematics=params_17,
    )
    res_17 = bridge_17.command_finger_targets(
        {
            "index": FingerPose(flex_deg=95.0, abd_deg=0.0),
            "middle": FingerPose(flex_deg=0.0, abd_deg=0.0),
            "ring": FingerPose(flex_deg=0.0, abd_deg=0.0),
            "thumb": FingerPose(flex_deg=0.0, abd_deg=0.0),
        },
        hand_side="right",
    )
    assert res_17.any_clamped is True
    assert res_17.finger_poses["index"].flex_deg < 90.0

    # Tick saturation at +150 deg (center_tick=512 -> raw 1024 clamped to 1023) must set any_clamped
    bridge_sat = SO101HandBridge(
        [HandConfig(side="right", start_id=1)],
        SimulatedSCSBus(supply_voltage_v=5.0),
        kinematics=DifferentialKinematicsParams(
            flex_max_deg=150.0, servo_min_deg=-150.0, servo_max_deg=150.0
        ),
    )
    res_sat = bridge_sat.command_finger_targets(
        {
            "index": FingerPose(flex_deg=150.0, abd_deg=0.0),
            "middle": FingerPose(flex_deg=0.0, abd_deg=0.0),
            "ring": FingerPose(flex_deg=0.0, abd_deg=0.0),
            "thumb": FingerPose(flex_deg=0.0, abd_deg=0.0),
        },
        hand_side="right",
    )
    assert res_sat.any_clamped is True


def test_r4_cli_flags_without_action_exit_2() -> None:
    # RB-OPUS-R3-12: --gripper-scale unit and --voltage 12.0 --json without action MUST exit 2
    for argv in (
        ["--gripper-scale", "unit"],
        ["--voltage", "12.0", "--json"],
        ["--voltage", "5.0"],
        ["--variant", "C013"],
    ):
        proc = subprocess.run(
            [sys.executable, str(BRIDGE_CLI_PATH), *argv],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 2, (argv, proc.stdout, proc.stderr)
        assert "Traceback" not in proc.stderr
    # 12 V without action specifically reports the hardware safety block
    proc_12v = subprocess.run(
        [sys.executable, str(BRIDGE_CLI_PATH), "--voltage", "12.0", "--json"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert "12.00 V" in proc_12v.stderr or "12 V" in proc_12v.stderr


def test_r5_asymmetric_servo_window_clamps_within_finger_joint_limits() -> None:
    # RB-OPUS-R4-7: asymmetric servo window (-10, 150) must NOT push abduction past abd_max_deg
    asym = DifferentialKinematicsParams(servo_min_deg=-10.0, servo_max_deg=150.0)
    for side in ("right", "left"):
        bus = SimulatedSCSBus(supply_voltage_v=5.0)
        bridge = SO101HandBridge([HandConfig(side=side, start_id=1)], bus, kinematics=asym)
        res = bridge.command_finger_targets(
            {
                "index": FingerPose(flex_deg=95.0, abd_deg=0.0),
                "middle": FingerPose(flex_deg=95.0, abd_deg=20.0),
                "ring": FingerPose(flex_deg=50.0, abd_deg=25.0),
                "thumb": FingerPose(flex_deg=0.0, abd_deg=0.0),
            },
            hand_side=side,
        )
        assert res.any_clamped is True
        readback = bridge.read_hand_state(hand_side=side)
        for finger in ("index", "middle", "ring", "thumb"):
            pose = res.finger_poses[finger]
            assert asym.flex_min_deg - 1e-6 <= pose.flex_deg <= asym.flex_max_deg + 1e-6, (side, finger, pose)
            assert asym.abd_min_deg - 1e-6 <= pose.abd_deg <= asym.abd_max_deg + 1e-6, (side, finger, pose)
            rb = readback[finger]
            assert abs(rb.abd_deg) <= asym.abd_max_deg + 0.5, (side, finger, rb)
        for deg in res.servo_angles_deg.values():
            assert asym.servo_min_deg - 1e-6 <= deg <= asym.servo_max_deg + 1e-6

    # Positive-shifted window (10, 150) where neutral (0, 0) is outside servo window stays inside all limits
    shifted = DifferentialKinematicsParams(servo_min_deg=10.0, servo_max_deg=150.0)
    pair = finger_to_servos(95.0, 0.0, hand_side="right", params=shifted, clamp=True)
    fk = servos_to_finger(pair.servo_a_deg, pair.servo_b_deg, hand_side="right", params=shifted)
    assert shifted.servo_min_deg - 1e-6 <= pair.servo_a_deg <= shifted.servo_max_deg + 1e-6
    assert shifted.servo_min_deg - 1e-6 <= pair.servo_b_deg <= shifted.servo_max_deg + 1e-6
    assert shifted.flex_min_deg - 1e-6 <= fk.flex_deg <= shifted.flex_max_deg + 1e-6
    assert shifted.abd_min_deg - 1e-6 <= fk.abd_deg <= shifted.abd_max_deg + 1e-6

    # Completely infeasible servo window (40, 150) with abd_max=25 rejected at construction
    with pytest.raises(ValueError, match="no feasible pose"):
        DifferentialKinematicsParams(servo_min_deg=40.0, servo_max_deg=150.0)


def test_r5_hand_bus_voltage_mismatch_overflow_hints_unused_ids_and_r4_8_mutants() -> None:
    # RB-R4-NEON-8: mismatched HandConfig vs bus supply voltage must raise RailVoltageError
    with pytest.raises(RailVoltageError, match="mismatch"):
        SO101HandBridge(
            [HandConfig(side="right", supply_voltage_v=5.0)],
            SimulatedSCSBus(supply_voltage_v=7.4),
        )

    # RB-R4-NEON-8: FingerPose rejects non-finite values at construction
    with pytest.raises(ValueError):
        FingerPose(flex_deg=float("nan"), abd_deg=0.0)
    with pytest.raises(ValueError):
        FingerPose(flex_deg=0.0, abd_deg=float("inf"))

    # RB-R4-NEON-8 & RB-OPUS-R4-10 #7: huge int 10**400 raises RailVoltageError / ValueError (no OverflowError)
    with pytest.raises(RailVoltageError):
        validate_supply_voltage(10**400)
    with pytest.raises(ValueError):
        deg_to_scs_ticks_with_clamp(10**400)

    # RB-OPUS-R4-10 #7: shared-bus collision hint must not suggest right=1..8 on SO-101 arm bus
    with pytest.raises(BusCollisionError) as exc_info:
        validate_bus_topology(
            [
                HandConfig(side="right", start_id=7),
                HandConfig(side="left", start_id=7),
            ],
            shared_physical_bus=True,
            allow_mixed_protocol=True,
        )
    assert "right=1..8" not in str(exc_info.value)

    # RB-R4-NEON-8 & RB-OPUS-R4-10 #7: unused --left-start-id / --right-start-id rejected with exit 2
    for bad_argv in (
        ["--hands", "right", "--left-start-id", "-5", "--validate-bus"],
        ["--hands", "right", "--left-start-id", "9", "--validate-bus"],
        ["--hands", "left", "--right-start-id", "1", "--validate-bus"],
        ["--preset", "pinch", "--left-start-id", "9"],
    ):
        proc = subprocess.run(
            [sys.executable, str(BRIDGE_CLI_PATH), *bad_argv],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 2, (bad_argv, proc.stdout, proc.stderr)

    # RB-OPUS-R4-10 #7: --allow-mixed-protocol documented in BUILD_GUIDE.md §6
    guide_md = (BUILD_DIR / "BUILD_GUIDE.md").read_text(encoding="utf-8")
    assert "--allow-mixed-protocol" in guide_md

    # RB-OPUS-R4-8 AmazingHand M6: hand on bus_name="sts_arm_bus" with shared_physical_bus=False MUST fail
    with pytest.raises(BusCollisionError):
        validate_bus_topology(
            [HandConfig(side="right", bus_name="sts_arm_bus", start_id=1)],
            shared_physical_bus=False,
        )
    with pytest.raises(BusCollisionError):
        validate_bus_topology(
            [HandConfig(side="right", bus_name="sts_arm_bus", start_id=7)],
            shared_physical_bus=False,
            allow_mixed_protocol=False,
        )

    # RB-OPUS-R4-8 AmazingHand M11: pose_clamped alone (flex 200 -> 95, no servo clamp) sets any_clamped=True
    bus = SimulatedSCSBus(supply_voltage_v=5.0)
    bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], bus)
    res_pose = bridge.command_finger_targets(
        {
            "index": FingerPose(flex_deg=200.0, abd_deg=0.0),
            "middle": FingerPose(flex_deg=0.0, abd_deg=0.0),
            "ring": FingerPose(flex_deg=0.0, abd_deg=0.0),
            "thumb": FingerPose(flex_deg=0.0, abd_deg=0.0),
        },
        hand_side="right",
    )
    assert res_pose.any_clamped is True
    assert res_pose.finger_poses["index"].flex_deg == pytest.approx(95.0)

    # CARBON-R4-5: 5000-digit start_id / arm_sts_id must raise clean ValueError (not 4300-digit str error)
    with pytest.raises(ValueError, match="outside valid Feetech bus IDs"):
        allocate_hand_ids("right", start_id=10**5000)
    with pytest.raises(ValueError, match="outside valid Feetech bus ID range"):
        validate_bus_topology(
            [HandConfig(side="right", start_id=1)],
            arm_sts_ids=[10**5000],
        )


def test_r6_asymmetric_zero_bound_continuity_clamp_false_overflow_and_huge_ints() -> None:
    # CARBON-R5-3: zero-bounded asymmetric windows [0, 100] and [-100, 0] must project continuously
    # onto the feasible convex polygon rather than collapsing (50, 25) to (0, 0)
    for side in ("right", "left"):
        p_zero = DifferentialKinematicsParams(servo_min_deg=0.0, servo_max_deg=100.0)
        p_neg_eps = DifferentialKinematicsParams(servo_min_deg=-0.001, servo_max_deg=100.0)
        p_pos_eps = DifferentialKinematicsParams(servo_min_deg=0.001, servo_max_deg=100.0)

        abd_req = 25.0 if side == "right" else -25.0
        out_zero = finger_to_servos(50.0, abd_req, hand_side=side, params=p_zero)
        out_neg = finger_to_servos(50.0, abd_req, hand_side=side, params=p_neg_eps)
        out_pos = finger_to_servos(50.0, abd_req, hand_side=side, params=p_pos_eps)

        assert out_zero.clamped is True
        assert out_zero.servo_a_deg == pytest.approx(50.0, abs=1e-9)
        assert out_zero.servo_b_deg == pytest.approx(0.0, abs=1e-9)
        assert math.copysign(1.0, out_zero.servo_b_deg) > 0.0  # no -0.0
        assert abs(out_zero.servo_a_deg - out_pos.servo_a_deg) < 0.005
        assert abs(out_zero.servo_a_deg - out_neg.servo_a_deg) < 0.005

        for smin in (-5.0, -0.001, 0.0, 0.001, 10.0):
            p = DifferentialKinematicsParams(servo_min_deg=smin, servo_max_deg=100.0)
            pair = finger_to_servos(50.0, abd_req, hand_side=side, params=p)
            fk = servos_to_finger(pair.servo_a_deg, pair.servo_b_deg, hand_side=side, params=p)
            assert p.servo_min_deg - 1e-9 <= pair.servo_a_deg <= p.servo_max_deg + 1e-9
            assert p.servo_min_deg - 1e-9 <= pair.servo_b_deg <= p.servo_max_deg + 1e-9
            assert p.flex_min_deg - 1e-9 <= fk.flex_deg <= p.flex_max_deg + 1e-9
            assert p.abd_min_deg - 1e-9 <= fk.abd_deg <= p.abd_max_deg + 1e-9

        # Mirror negative-bounded window [-100, 0]
        p_hi0 = DifferentialKinematicsParams(servo_min_deg=-100.0, servo_max_deg=0.0)
        p_hi_eps = DifferentialKinematicsParams(servo_min_deg=-100.0, servo_max_deg=-0.001)
        out_hi0 = finger_to_servos(50.0, -abd_req, hand_side=side, params=p_hi0)
        out_hi_eps = finger_to_servos(50.0, -abd_req, hand_side=side, params=p_hi_eps)
        assert out_hi0.servo_a_deg == pytest.approx(0.0, abs=1e-9)
        assert out_hi0.servo_b_deg == pytest.approx(-50.0, abs=1e-9)
        assert abs(out_hi0.servo_b_deg - out_hi_eps.servo_b_deg) < 0.005

    # NEON-R5-6: finger_to_servos(..., clamp=False) must reject non-finite overflow instead of returning +/-inf
    with pytest.raises(ValueError, match="non-finite"):
        finger_to_servos(
            1e308,
            0.0,
            params=DifferentialKinematicsParams(k_flex=2.0),
            clamp=False,
        )

    # NEON-R5-6 / CARBON-R5-6: 10**5000 ints raise clean domain ValueErrors (never 4300-digit str crash)
    huge = 10**5000
    for fn, pattern in (
        (lambda: scs_ticks_to_deg(huge), "10-bit range"),
        (lambda: deg_to_scs_ticks(0.0, center_tick=huge), "center_tick"),
        (lambda: encode_scs_write_goal_position(huge, 512), "Invalid SCS servo ID"),
        (lambda: encode_scs_write_goal_position(1, huge), "position_ticks"),
        (lambda: encode_scs_write_goal_position(1, 512, time_ms=huge), "time_ms"),
        (lambda: encode_scs_write_goal_position(1, 512, speed=huge), "speed"),
    ):
        with pytest.raises(ValueError, match=pattern) as exc_info:
            fn()
        assert "4300" not in str(exc_info.value)


def test_r7_ticks_extreme_float_clamp_and_node_budgeted_safe_repr() -> None:
    from fractions import Fraction

    # NEON-R6-3 / OPUS-R6-5: large finite floats clamp cleanly to 0..1023 (no OverflowError)
    for pos_angle in (1e308, sys.float_info.max):
        assert deg_to_scs_ticks_with_clamp(pos_angle) == (1023, True)
        assert deg_to_scs_ticks(pos_angle) == 1023
    for neg_angle in (-1e308, -sys.float_info.max):
        assert deg_to_scs_ticks_with_clamp(neg_angle) == (0, True)
        assert deg_to_scs_ticks(neg_angle) == 0

    # NEON-R6-4 / OPUS-R6-6: bridge methods + 4-deep/set/frozenset/dict/Fraction safe repr
    big = 10**5000
    bus = SimulatedSCSBus(supply_voltage_v=5.0)
    bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], bus)
    targets = {f: FingerPose(flex_deg=0.0, abd_deg=0.0) for f in ("index", "middle", "ring", "thumb")}

    with pytest.raises(ValueError) as exc_p:
        bridge.command_preset(big)  # type: ignore[arg-type]
    assert "4300" not in str(exc_p.value)

    with pytest.raises(ValueError) as exc_g:
        bridge.command_lerobot_gripper(50.0, grip_preset=big)  # type: ignore[arg-type]
    assert "4300" not in str(exc_g.value)

    with pytest.raises(KeyError) as exc_h:
        bridge.command_finger_targets(targets, hand_side=big)  # type: ignore[arg-type]
    assert "4300" not in str(exc_h.value)

    for bad_obj in ([[[[big]]]], ((((big,),),),), {big}, frozenset({big}), {"k": big}, Fraction(big, 3)):
        with pytest.raises(ValueError) as exc_v:
            deg_to_scs_ticks_with_clamp(bad_obj)  # type: ignore[arg-type]
        assert "4300" not in str(exc_v.value)
        with pytest.raises(TypeError) as exc_t:
            scs_ticks_to_deg(bad_obj)  # type: ignore[arg-type]
        assert "4300" not in str(exc_t.value)
        with pytest.raises(KeyError) as exc_k:
            bridge.command_finger_targets(targets, hand_side=bad_obj)  # type: ignore[arg-type]
        assert "4300" not in str(exc_k.value)


def test_r9_raising_repr_never_escapes_public_validators() -> None:
    from ..tools import so101_hand_bridge as hb

    # NEON-R8-6 / CARBON-R8-7: custom __repr__ raising RuntimeError never masks domain ValueError/RailVoltageError
    class _BadRepr:
        def __repr__(self) -> str:
            raise RuntimeError("boom repr")

    assert hb._safe_repr(_BadRepr()) == "<_BadRepr>"
    with pytest.raises(ValueError, match="<_BadRepr>"):
        FingerPose(_BadRepr(), 0.0)  # type: ignore[arg-type]
    with pytest.raises(RailVoltageError, match="<_BadRepr>"):
        validate_supply_voltage(_BadRepr())  # type: ignore[arg-type]


def test_r10_project_pose_extreme_params_and_raising_subclasses() -> None:
    from ..tools import so101_hand_bridge as hb

    # NEON-R9-6: extreme DifferentialKinematicsParams never raises OverflowError in finger_to_servos
    p_extreme = DifferentialKinematicsParams(
        k_flex=1e-180,
        k_abd=1.0,
        flex_min_deg=-1e180,
        flex_max_deg=2e182,
        abd_min_deg=-25.0,
        abd_max_deg=25.0,
    )
    pair = finger_to_servos(1.5e182, 0.0, params=p_extreme, hand_side="right", clamp=True)
    assert pair.clamped is True
    assert math.isfinite(pair.servo_a_deg) and math.isfinite(pair.servo_b_deg)
    assert pair.servo_a_deg == pytest.approx(p_extreme.servo_max_deg, abs=1e-6)
    assert pair.servo_b_deg == pytest.approx(-p_extreme.servo_max_deg, abs=1e-6)

    # OPUS-R9-4 / NEON-R9-7 / CARBON-R9-6: raising int/float/container subclasses never escape validators
    class _BadInt(int):
        def __repr__(self) -> str:
            raise RuntimeError("boom int")

    class _BadFloat(float):
        def __repr__(self) -> str:
            raise RuntimeError("boom float")

    class _BadList(list):
        def __iter__(self):
            raise RuntimeError("boom list")

    class _BadDict(dict):
        def items(self):
            raise RuntimeError("boom dict")

    with pytest.raises(ValueError, match="1000000000"):
        scs_ticks_to_deg(_BadInt(10**9))
    with pytest.raises(ValueError, match="5000"):
        deg_to_scs_ticks(0.0, center_tick=_BadInt(5000))
    with pytest.raises(ValueError, match="999"):
        allocate_hand_ids("right", start_id=_BadInt(999))
    assert hb._safe_repr(_BadInt(10**9)) == "<_BadInt>"
    with pytest.raises(RailVoltageError, match="<_BadList>"):
        validate_supply_voltage(_BadList([1]))  # type: ignore[arg-type]
    with pytest.raises(RailVoltageError, match="<_BadDict>"):
        validate_supply_voltage(_BadDict({1: 2}))  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="<_BadFloat>"):
        FingerPose(_BadFloat(math.nan), 0.0)
    assert hb._safe_repr(_BadList([1])) == "<_BadList>"
    assert hb._safe_repr(_BadDict({1: 2})) == "<_BadDict>"


def test_r11_bounded_servo_diamond_prevents_cancellation_and_wide_limit_overflow() -> None:
    from ..tools import so101_hand_bridge as hb

    # NEON-R10-4 #1: wide +/-1e20 limits preserve full positive flexion travel
    p_wide = DifferentialKinematicsParams(flex_min_deg=-1e20, flex_max_deg=1e20)
    r_wide = finger_to_servos(120.0, 0.0, params=p_wide, clamp=True)
    assert r_wide.clamped is True
    assert r_wide.servo_a_deg == pytest.approx(105.0, abs=1e-9)
    assert r_wide.servo_b_deg == pytest.approx(-105.0, abs=1e-9)

    # NEON-R10-4 #2: flex_max=1e18 produces zero phantom out-of-window polygon vertices
    p_1e18 = DifferentialKinematicsParams(k_flex=1.0, flex_min_deg=0.0, flex_max_deg=1e18)
    poly_1e18 = hb._feasible_uv_polygon(p_1e18, 1.0)
    assert len(poly_1e18) == 5
    for u, v in poly_1e18:
        assert -105.0 - 1e-9 <= u + v <= 105.0 + 1e-9
        assert -105.0 - 1e-9 <= -u + v <= 105.0 + 1e-9

    # NEON-R10-4 #3: anisotropic high-gain k_flex=1e17 keeps full (105, -85) travel
    p_aniso = DifferentialKinematicsParams(k_flex=1e17, flex_min_deg=0.0, flex_max_deg=90.0)
    r_aniso = finger_to_servos(45.0, 10.0, params=p_aniso, clamp=True)
    assert r_aniso.clamped is True
    assert r_aniso.servo_a_deg == pytest.approx(105.0, abs=1e-9)
    assert r_aniso.servo_b_deg == pytest.approx(-85.0, abs=1e-9)

    # NEON-R10-4 #4 & CARBON-R10-6: wide +/-1e308 limits & high gain k_flex=1e200 construct and clamp cleanly
    p_308 = DifferentialKinematicsParams(
        k_flex=1.0,
        k_abd=1.0,
        flex_min_deg=-1e308,
        flex_max_deg=1e308,
        abd_min_deg=-1e308,
        abd_max_deg=1e308,
    )
    r_308_0 = finger_to_servos(0.0, 0.0, params=p_308, clamp=True)
    assert r_308_0 == hb.ServoPairAngles(0.0, 0.0, clamped=False)
    r_308_x = finger_to_servos(1e308, 0.0, params=p_308, clamp=True)
    assert r_308_x.servo_a_deg == pytest.approx(105.0, abs=1e-9)
    assert r_308_x.servo_b_deg == pytest.approx(-105.0, abs=1e-9)
    r_308_diag = finger_to_servos(1e308, 1e308, params=p_308, clamp=True)
    assert r_308_diag.servo_a_deg == pytest.approx(105.0, abs=1e-9)
    assert r_308_diag.servo_b_deg == pytest.approx(0.0, abs=1e-9)

    p_gain = DifferentialKinematicsParams(
        k_flex=1e200,
        k_abd=1.0,
        flex_min_deg=-1e200,
        flex_max_deg=1e200,
    )
    r_gain = finger_to_servos(1e200, 0.0, params=p_gain, clamp=True)
    assert r_gain.clamped is True
    assert r_gain.servo_a_deg == pytest.approx(105.0, abs=1e-9)
    assert r_gain.servo_b_deg == pytest.approx(-105.0, abs=1e-9)


def test_r12_exact_feasible_clip_point_closer_aniso_projection_and_badstr_bus() -> None:
    from ..tools import so101_hand_bridge as hb

    # NEON-R11-5: disjoint low-gain/narrow-window configs MUST be rejected (no 1e-12 slack bypass)
    with pytest.raises(ValueError, match="no feasible pose"):
        DifferentialKinematicsParams(
            k_flex=1e-15,
            flex_min_deg=100.0,
            flex_max_deg=200.0,
            k_abd=1.0,
            abd_min_deg=105.0,
            abd_max_deg=120.0,
            servo_min_deg=-105.0,
            servo_max_deg=105.0,
        )
    with pytest.raises(ValueError, match="no feasible pose"):
        DifferentialKinematicsParams(
            k_flex=1e-15,
            flex_min_deg=100.0,
            flex_max_deg=200.0,
            k_abd=1.0,
            abd_min_deg=-10.0,
            abd_max_deg=10.0,
            servo_min_deg=0.0,
            servo_max_deg=1e-13,
        )

    # Exact axis-bound pinning preserves full precision on small k_flex
    p_small = DifferentialKinematicsParams(
        k_flex=1e-15,
        flex_min_deg=100.0,
        flex_max_deg=200.0,
        k_abd=1.0,
        abd_min_deg=-10.0,
        abd_max_deg=10.0,
        servo_min_deg=-105.0,
        servo_max_deg=105.0,
    )
    pair_small = finger_to_servos(250.0, 0.0, params=p_small, clamp=True)
    pose_back = servos_to_finger(pair_small.servo_a_deg, pair_small.servo_b_deg, params=p_small)
    assert pose_back.flex_deg == pytest.approx(200.0, rel=1e-12)

    # CARBON-R12-4 / OPUS-R12-9: dead float projection helpers have been removed
    assert not hasattr(hb, "_is_point_closer")
    assert not hasattr(hb, "_project_pose_to_polygon")

    # OPUS-R11-12: exact Fraction projection matches true Euclidean nearest pose at k_flex=1e17
    p_aniso = DifferentialKinematicsParams(k_flex=1e17, flex_min_deg=0.0, flex_max_deg=90.0)
    r_aniso = finger_to_servos(1.138611202249155e-15, -1.2516089694081174, params=p_aniso, clamp=True)
    assert r_aniso.clamped is True
    assert r_aniso.servo_a_deg == pytest.approx(102.49678206118377, abs=1e-11)
    assert r_aniso.servo_b_deg == pytest.approx(-105.0, abs=1e-11)

    # CARBON-6: raising str subclass on bus_name / arm_bus_name never escapes validate_bus_topology
    class _BadStr(str):
        def __str__(self) -> str:
            raise RuntimeError("boom bus str")

        def __repr__(self) -> str:
            raise RuntimeError("boom bus repr")

        def __hash__(self) -> int:
            raise RuntimeError("boom bus hash")

    with pytest.raises(BusCollisionError, match="arm_shared"):
        validate_bus_topology(
            [HandConfig(side="right", bus_name=_BadStr("arm_shared"))],
            arm_bus_name=_BadStr("arm_shared"),
            shared_physical_bus=True,
        )


def test_r13_simultaneous_psu_alignment_validators_projection_and_voltage_msg() -> None:
    from ..tools import so101_hand_bridge as hb

    # OPUS-R12-1 & OPUS-R12-5: all AmazingHand docs/BOMs agree on +$20.60 (3rd board + 5V/5A PSU)
    # and BUILD_GUIDE.md documents the 16x SCS0009 current budget & bench verification step.
    guide_md = (BUILD_DIR / "BUILD_GUIDE.md").read_text(encoding="utf-8")
    bom_md = (BUILD_DIR / "AMAZINGHAND-BOM.md").read_text(encoding="utf-8")
    assert "$20.60" in guide_md and "PSU-5V-5A-5521" in guide_md and "$307.36" in guide_md
    assert "16× SCS0009" in guide_md and "4.0 A" in guide_md and "ammeter" in guide_md.lower()
    assert "$20.60" in bom_md and "$307.36" in bom_md and "4.0 A" in bom_md
    for csv_path in (BOM_SINGLE_PATH, BOM_PAIR_PATH):
        _, rows = _load_bom_rows(csv_path)
        by_id = {r["id"]: r for r in rows}
        drv_warn = by_id["ah-driver-waveshare-carryover"]["trap_warning"]
        assert "WS-25514" in drv_warn and "PSU-5V-5A-5521" in drv_warn and "+$20.60" in drv_warn

    with pytest.raises(BusCollisionError, match=r"\+\$20\.60"):
        validate_bus_topology(
            [HandConfig(side="right", start_id=7)],
            shared_physical_bus=True,
            allow_mixed_protocol=False,
        )

    # OPUS-R12-3: validators return & store plain builtins, neutralizing comparison-lying subclasses
    class _LieInt(int):
        def __lt__(self, other: object) -> bool:
            return False

        def __gt__(self, other: object) -> bool:
            return False

        def __le__(self, other: object) -> bool:
            return True

        def __ge__(self, other: object) -> bool:
            return True

    class _LieFloat(float):
        def __lt__(self, other: object) -> bool:
            return False

        def __gt__(self, other: object) -> bool:
            return False

    class _EqStr(str):
        def __eq__(self, other: object) -> bool:
            return True

    assert type(hb._require_int("x", _LieInt(5))) is int
    with pytest.raises(ValueError):
        hb.encode_scs_write_goal_position(1, _LieInt(5000))
    with pytest.raises(ValueError):
        hb.encode_scs_write_goal_position(1, 512, time_ms=_LieInt(70000))
    with pytest.raises(ValueError):
        hb.scs_ticks_to_deg(_LieInt(5000))
    with pytest.raises(ValueError):
        allocate_hand_ids(_EqStr("palm"))  # type: ignore[arg-type]
    assert finger_to_servos(0.0, 10.0, hand_side=_EqStr("left")) == finger_to_servos(  # type: ignore[arg-type]
        0.0, 10.0, hand_side="left"
    )
    p_plain = DifferentialKinematicsParams(k_flex=_LieFloat(1.0), k_abd=_LieFloat(1.0))
    assert type(p_plain.k_flex) is float and type(p_plain.k_abd) is float
    hc = HandConfig(side=_EqStr("left"), start_id=_LieInt(9))  # type: ignore[arg-type]
    assert type(hc.side) is str and hc.side == "left" and type(hc.start_id) is int

    # NEON-R12-7: out-of-box query hitting servo diamond projects directly without pre-clamp distortion
    p_box = DifferentialKinematicsParams(
        k_flex=1.0,
        k_abd=1.0,
        flex_min_deg=0.0,
        flex_max_deg=100.0,
        abd_min_deg=-50.0,
        abd_max_deg=50.0,
        servo_min_deg=-105.0,
        servo_max_deg=105.0,
    )
    r_box = finger_to_servos(120.0, 40.0, params=p_box, clamp=True)
    fp_box = servos_to_finger(r_box.servo_a_deg, r_box.servo_b_deg, params=p_box)
    assert fp_box.flex_deg == pytest.approx(92.5, abs=1e-9)
    assert fp_box.abd_deg == pytest.approx(12.5, abs=1e-9)

    # OPUS-R12-9 & OPUS-R12-6: non-contradictory boundary voltage text and bounded variant error length
    with pytest.raises(RailVoltageError) as exc_lo:
        validate_supply_voltage(3.9999999)
    assert "4.00 V" not in str(exc_lo.value) and "3.9999999" in str(exc_lo.value)
    with pytest.raises(RailVoltageError) as exc_hi:
        validate_supply_voltage(7.4000001)
    assert "7.40 V" not in str(exc_hi.value) and "7.4000001" in str(exc_hi.value)
    assert hb._format_voltage_precise(-1e-9) != "-0.00"
    assert hb._format_voltage_precise(-0.0) == "0.00"
    with pytest.raises(ServoVariantError) as exc_huge:
        validate_servo_variant("X" * 100_000)
    assert len(str(exc_huge.value)) < 400


def test_r14_bridge_exact_projection_boundary_voltage_coercion_and_pair_psu() -> None:
    import math

    from ..tools import so101_hand_bridge as hb

    # NEON-R13-4 / CARBON-R13-1 / OPUS-R13-1: command_finger_targets projects unclamped targets
    # directly onto the exact feasible polygon without box pre-clamping distortion.
    z = FingerPose(0.0, 0.0)
    p_box = DifferentialKinematicsParams(
        k_flex=1.0,
        k_abd=1.0,
        flex_min_deg=0.0,
        flex_max_deg=100.0,
        abd_min_deg=-50.0,
        abd_max_deg=50.0,
        servo_min_deg=-105.0,
        servo_max_deg=105.0,
    )
    cases = [
        (DifferentialKinematicsParams(), (105.0, 45.0)),
        (DifferentialKinematicsParams(), (105.0, 20.0)),
        (DifferentialKinematicsParams(), (120.0, 40.0)),
        (DifferentialKinematicsParams(), (200.0, -90.0)),
        (p_box, (120.0, 40.0)),
    ]
    for params, (q_flex, q_abd) in cases:
        for side in ("right", "left"):
            direct = finger_to_servos(q_flex, q_abd, hand_side=side, params=params, clamp=True)
            direct_pose = servos_to_finger(
                direct.servo_a_deg, direct.servo_b_deg, hand_side=side, params=params
            )
            bus = SimulatedSCSBus()
            start_id = 1 if side == "right" else 9
            bridge = SO101HandBridge(
                [HandConfig(side=side, start_id=start_id)], bus, kinematics=params
            )
            res = bridge.command_finger_targets(
                {"index": FingerPose(q_flex, q_abd), "middle": z, "ring": z, "thumb": z},
                hand_side=side,
            )
            assert res.any_clamped is True
            assert res.servo_angles_deg[start_id] == pytest.approx(direct.servo_a_deg, abs=1e-12)
            assert res.servo_angles_deg[start_id + 1] == pytest.approx(direct.servo_b_deg, abs=1e-12)
            assert res.finger_poses["index"].flex_deg == pytest.approx(direct_pose.flex_deg, abs=1e-12)
            assert res.finger_poses["index"].abd_deg == pytest.approx(direct_pose.abd_deg, abs=1e-12)

    bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], SimulatedSCSBus())
    with pytest.raises(TypeError, match="FingerPose"):
        bridge.command_finger_targets(
            {"index": (10.0, 0.0), "middle": z, "ring": z, "thumb": z},  # type: ignore[dict-item]
            hand_side="right",
        )

    # OPUS-R13-2: rejected near-boundary voltages never format as in-range "4.00 V" or "7.40 V"
    for bad_v, forbidden_str in (
        (7.4 + 1e-13, "7.40 V"),
        (math.nextafter(7.4, math.inf), "7.40 V"),
        (4.0 - 1e-13, "4.00 V"),
        (math.nextafter(4.0, -math.inf), "4.00 V"),
    ):
        with pytest.raises(RailVoltageError) as exc_info:
            validate_supply_voltage(bad_v)
        msg = str(exc_info.value)
        assert forbidden_str not in msg, (bad_v, msg)
        assert repr(bad_v) in msg, (bad_v, msg)
    assert hb._format_voltage_precise(-1e-14) == repr(-1e-14)
    assert hb._format_voltage_precise(9.9999999) == repr(9.9999999)
    assert hb._format_voltage_precise(5.0) == "5.00"
    assert hb._format_voltage_precise(7.4) == "7.40"
    assert hb._format_voltage_precise(4.0) == "4.00"

    # NEON-R13-6: SimulatedSCSBus, HandConfig, and ServoPairAngles store coerced plain builtins
    class _PoisonFloat(float):
        def __add__(self, other: object) -> float:
            return float("nan")

        def __sub__(self, other: object) -> float:
            return float("nan")

    bus_p = SimulatedSCSBus(supply_voltage_v=_PoisonFloat(5.0))
    assert type(bus_p.supply_voltage_v) is float and bus_p.supply_voltage_v == 5.0
    hc_p = HandConfig(side="right", supply_voltage_v=_PoisonFloat(5.0))
    assert type(hc_p.supply_voltage_v) is float and hc_p.supply_voltage_v == 5.0
    spa_p = hb.ServoPairAngles(_PoisonFloat(10.0), _PoisonFloat(-10.0), clamped=False)
    assert type(spa_p.servo_a_deg) is float and type(spa_p.servo_b_deg) is float

    # OPUS-R13-3: pair full simultaneous baseline budgets 2x 5V/5A PSUs (+$30.60 -> $317.36)
    # matching ~6.4 A rated torque current for 16x SCS0009, with $307.36 as bench-verified downgrade.
    guide_md = (BUILD_DIR / "BUILD_GUIDE.md").read_text(encoding="utf-8")
    bom_md = (BUILD_DIR / "AMAZINGHAND-BOM.md").read_text(encoding="utf-8")
    pair_csv = BOM_PAIR_PATH.read_text(encoding="utf-8")
    for text in (guide_md, bom_md, pair_csv):
        assert "$317.36" in text and "$30.60" in text and "$307.36" in text
        assert "6.4 A" in text or "6.4A" in text


def test_r15_bus_name_validation_dual_hand_psu_advice_and_frozen_reports() -> None:
    import copy
    import pickle
    from collections.abc import Mapping
    from types import MappingProxyType

    # CARBON-R14-3 & OPUS-R14-3: HandConfig and validate_bus_topology reject non-str/blank bus_name,
    # strip whitespace to prevent STS/SCS and dual-hand ID collision bypasses, and stay hashable.
    for bad_non_str in (None, 123, ["x"], b"bus"):
        with pytest.raises(TypeError):
            HandConfig(side="right", bus_name=bad_non_str)  # type: ignore[arg-type]
    for bad_blank in ("", "   ", "\t\n"):
        with pytest.raises(ValueError):
            HandConfig(side="right", bus_name=bad_blank)
    with pytest.raises(ServoVariantError):
        HandConfig(side="right", servo_variant=b"C001")  # type: ignore[arg-type]

    hc_ws = HandConfig(side="right", bus_name="  /dev/tty.usbmodem1  ")
    assert hc_ws.bus_name == "/dev/tty.usbmodem1"
    assert isinstance(hash(hc_ws), int)

    # Trailing space cannot bypass half-duplex STS/SCS collision gate
    with pytest.raises(BusCollisionError):
        validate_bus_topology(
            [HandConfig(side="right", bus_name="/dev/tty.usbmodem1 ")],
            arm_bus_name="/dev/tty.usbmodem1",
        )
    # Trailing space cannot bypass dual-hand servo ID collision gate
    with pytest.raises(BusCollisionError):
        validate_bus_topology(
            [
                HandConfig(side="right", bus_name="busA", start_id=1),
                HandConfig(side="left", bus_name="busA ", start_id=1),
            ]
        )
    # Non-str / blank arm_bus_name rejected directly in validate_bus_topology
    with pytest.raises(TypeError):
        validate_bus_topology([HandConfig(side="right")], arm_bus_name=None)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        validate_bus_topology([HandConfig(side="right")], arm_bus_name="   ")

    # NEON-R14-6 / CARBON-R14-3 / OPUS-R14-1: dual-hand (16-servo) remediation recommends
    # 2x PSU-5V-5A-5521 (+$30.60 -> $317.36 baseline for ~6.4 A rated), while single-hand keeps +$20.60.
    with pytest.raises(BusCollisionError) as exc_1h:
        validate_bus_topology(
            [HandConfig(side="right", start_id=7)],
            shared_physical_bus=True,
            allow_mixed_protocol=False,
        )
    assert "+$20.60 total" in str(exc_1h.value) and "+$30.60" not in str(exc_1h.value)

    pair_hands = [
        HandConfig(side="right", start_id=7),
        HandConfig(side="left", start_id=15),
    ]
    with pytest.raises(BusCollisionError) as exc_2h_mix:
        validate_bus_topology(pair_hands, shared_physical_bus=True, allow_mixed_protocol=False)
    msg_2h_mix = str(exc_2h_mix.value)
    assert "2x PSU-5V-5A-5521" in msg_2h_mix and "+$30.60" in msg_2h_mix and "$317.36" in msg_2h_mix

    with pytest.raises(BusCollisionError) as exc_2h_id:
        validate_bus_topology(
            [HandConfig(side="right", start_id=1), HandConfig(side="left", start_id=9)],
            shared_physical_bus=True,
            allow_mixed_protocol=False,
        )
    msg_2h_id = str(exc_2h_id.value)
    assert "2x PSU-5V-5A-5521" in msg_2h_id and "+$30.60" in msg_2h_id and "$317.36" in msg_2h_id

    rep_2h_warn = validate_bus_topology(
        pair_hands, shared_physical_bus=True, allow_mixed_protocol=True
    )
    assert rep_2h_warn.valid and rep_2h_warn.warnings
    assert "2x PSU-5V-5A-5521" in rep_2h_warn.warnings[0]
    assert "+$30.60" in rep_2h_warn.warnings[0] and "$317.36" in rep_2h_warn.warnings[0]

    # CARBON-R14-7 & OPUS-R14-3: BusValidationReport.allocations and BridgeCommandResult dicts are
    # deeply frozen (_FrozenMapping backed by MappingProxyType, deepcopy/pickle safe).
    bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], SimulatedSCSBus())
    assert isinstance(bridge.report.allocations, Mapping)
    assert not isinstance(bridge.report.allocations, dict)
    assert isinstance(bridge.report.allocations._data, MappingProxyType)
    with pytest.raises(TypeError):
        bridge.report.allocations["right"] = {}  # type: ignore[index]
    with pytest.raises(TypeError):
        bridge.report.allocations["right"]["index"] = (200, 201)  # type: ignore[index]
    with pytest.raises(AttributeError):
        bridge.report.allocations.__init__({})  # type: ignore[misc]
    assert copy.deepcopy(bridge.report) == bridge.report
    assert pickle.loads(pickle.dumps(bridge.report)) == bridge.report

    cmd_res = bridge.command_preset("pinch", hand_side="right")
    for attr in ("finger_poses", "servo_angles_deg", "servo_ticks", "packets"):
        val = getattr(cmd_res, attr)
        assert isinstance(val, Mapping) and not isinstance(val, dict)
        with pytest.raises(TypeError):
            val["bad"] = None
    assert copy.deepcopy(cmd_res) == cmd_res
    assert pickle.loads(pickle.dumps(cmd_res)) == cmd_res


def test_r16_multibus_isolation_hashable_frozen_to_dict_hybrid_psu_and_dual_psu_wiring_docs() -> None:
    import copy

    # CARBON-R15-1: binding a single SCSBusAdapter to multiple hands with distinct bus_name values
    # MUST fail closed so IDs 1..8 can never silently collide on one physical UART bus.
    dual_distinct_hands = [
        HandConfig(side="right", start_id=1, bus_name="/dev/tty.usbmodem_right"),
        HandConfig(side="left", start_id=1, bus_name="/dev/tty.usbmodem_left"),
    ]
    shared_adapter = SimulatedSCSBus(supply_voltage_v=5.0)
    with pytest.raises(BusCollisionError, match="multiple distinct buses"):
        SO101HandBridge(dual_distinct_hands, bus=shared_adapter)

    # Binding the SAME adapter instance under two distinct bus_name keys MUST also fail closed.
    with pytest.raises(BusCollisionError, match="same SCSBusAdapter instance"):
        SO101HandBridge(
            dual_distinct_hands,
            bus={
                "/dev/tty.usbmodem_right": shared_adapter,
                "/dev/tty.usbmodem_left": shared_adapter,
            },
        )

    # Missing bus key or duplicate whitespace-normalized bus keys fail closed with ValueError.
    with pytest.raises(ValueError, match="Missing SCSBusAdapter"):
        SO101HandBridge(
            dual_distinct_hands,
            bus={"/dev/tty.usbmodem_right": SimulatedSCSBus(supply_voltage_v=5.0)},
        )
    with pytest.raises(ValueError, match="Duplicate bus name"):
        SO101HandBridge(
            [HandConfig(side="right", start_id=1, bus_name="bus_r")],
            bus={"bus_r": SimulatedSCSBus(), "bus_r ": SimulatedSCSBus()},
        )

    # Per-bus voltage mismatch fails closed with RailVoltageError.
    with pytest.raises(RailVoltageError, match="mismatch"):
        SO101HandBridge(
            dual_distinct_hands,
            bus={
                "/dev/tty.usbmodem_right": SimulatedSCSBus(supply_voltage_v=5.0),
                "/dev/tty.usbmodem_left": SimulatedSCSBus(supply_voltage_v=7.4),
            },
        )

    # Distinct SCSBusAdapter per bus_name isolates right/left IDs 1..8 cleanly.
    bus_right = SimulatedSCSBus(supply_voltage_v=5.0)
    bus_left = SimulatedSCSBus(supply_voltage_v=5.0)
    bridge = SO101HandBridge(
        dual_distinct_hands,
        bus={
            "/dev/tty.usbmodem_right": bus_right,
            "/dev/tty.usbmodem_left": bus_left,
        },
    )
    assert bridge.report.valid
    assert bridge.bus is None
    assert bridge.buses["/dev/tty.usbmodem_right"] is bus_right
    assert bridge.buses["/dev/tty.usbmodem_left"] is bus_left

    # OPUS-R16-4 A7 mutant kill: verify exact per-bus read routing (not merely left != right,
    # which passes even when left reads hit bus_right because left FK mirrors right FK).
    read_log: list[str] = []
    orig_read_right = bus_right.read_present_positions
    orig_read_left = bus_left.read_present_positions

    def _spy_right(ids: list[int]) -> dict[int, int]:
        read_log.append("right")
        return orig_read_right(ids)

    def _spy_left(ids: list[int]) -> dict[int, int]:
        read_log.append("left")
        return orig_read_left(ids)

    bus_right.read_present_positions = _spy_right  # type: ignore[method-assign]
    bus_left.read_present_positions = _spy_left  # type: ignore[method-assign]

    bridge.command_preset("pinch", hand_side="right")
    right_before = bridge.read_hand_state(hand_side="right")["index"]
    bridge.command_preset("power_grasp", hand_side="left")
    right_after = bridge.read_hand_state(hand_side="right")["index"]
    left_after = bridge.read_hand_state(hand_side="left")["index"]
    assert right_before == right_after
    assert left_after != right_after
    assert right_after.flex_deg == pytest.approx(58.0, abs=0.5)
    assert right_after.abd_deg == pytest.approx(-10.0, abs=0.5)
    assert left_after.flex_deg == pytest.approx(78.0, abs=0.5)
    assert left_after.abd_deg == pytest.approx(-3.0, abs=0.5)
    assert read_log == ["right", "right", "left"]

    # CARBON-R15-5: hybrid topology (1 hand on arm_bus_name, 1 hand on dedicated bus) quotes
    # 1-PSU remediation (+$20.60), NOT 2-PSU (+$30.60 / $317.36).
    with pytest.raises(BusCollisionError) as exc_hybrid:
        validate_bus_topology(
            [
                HandConfig(side="right", start_id=7, bus_name="arm_shared"),
                HandConfig(side="left", start_id=1, bus_name="left_dedicated"),
            ],
            arm_bus_name="arm_shared",
            shared_physical_bus=False,
            allow_mixed_protocol=False,
        )
    msg_hybrid = str(exc_hybrid.value)
    assert "+$20.60 total" in msg_hybrid
    assert "+$30.60" not in msg_hybrid and "$317.36" not in msg_hybrid

    # CARBON-R15-5: _FrozenMapping is hashable -> BusValidationReport & BridgeCommandResult are
    # hashable and provide strict JSON-serializable .to_dict() helpers.
    cmd_res = bridge.command_preset("pinch", hand_side="right")
    assert isinstance(hash(bridge.report), int)
    assert isinstance(hash(cmd_res), int)
    assert hash(bridge.report) == hash(copy.deepcopy(bridge.report))
    assert hash(cmd_res) == hash(copy.deepcopy(cmd_res))
    assert {bridge.report: 1}[bridge.report] == 1
    assert {cmd_res: 2}[cmd_res] == 2

    rep_json = json.loads(json.dumps(bridge.report.to_dict(), allow_nan=False))
    assert rep_json["valid"] is True and rep_json["servo_count"] == 16
    assert rep_json["allocations"]["right"]["index"] == [1, 2]
    assert rep_json["allocations"]["left"]["index"] == [1, 2]

    cmd_json = json.loads(json.dumps(cmd_res.to_dict(), allow_nan=False))
    assert cmd_json["hand_side"] == "right"
    assert isinstance(cmd_json["packets"]["1"], str) and cmd_json["packets"]["1"]
    assert "flex_deg" in cmd_json["finger_poses"]["index"]

    # OPUS-R15-2: dual-hand 2-PSU wiring topology explicitly documents split V+ rails,
    # shared common GND, never paralleling bricks / no back-feed, pre-power isolation/0 V check,
    # and the unmeasured single-board 10 A+ current bench-verify item.
    guide_md = (BUILD_DIR / "BUILD_GUIDE.md").read_text(encoding="utf-8")
    bom_md = (BUILD_DIR / "AMAZINGHAND-BOM.md").read_text(encoding="utf-8")
    pair_csv = BOM_PAIR_PATH.read_text(encoding="utf-8")
    for doc_name, doc_text in (
        ("BUILD_GUIDE.md", guide_md),
        ("AMAZINGHAND-BOM.md", bom_md),
        ("bom_pair.csv", pair_csv),
    ):
        low = doc_text.lower()
        assert "split" in low and "v+" in low, doc_name
        assert "common" in low and "gnd" in low, doc_name
        assert "back-feed" in low or "never parallel" in low or "never tie" in low, doc_name
        assert "unmeasured" in low, doc_name
    assert "0.0 V" in guide_md and "continuity" in guide_md.lower()
    assert "mermaid" in guide_md


def test_r17_runtime_voltage_guard_unhashable_bus_registry_and_16_servo_warning() -> None:
    from collections.abc import Hashable, Mapping

    # NEON-R16-5 & CARBON-R16-5: post-init voltage mutation on custom SCSBusAdapter AND
    # SimulatedSCSBus fails closed on BOTH write and read before touching the bus.
    class _CustomBus:
        def __init__(self, v: float = 5.0) -> None:
            self.supply_voltage_v = v
            self.writes = 0
            self.reads = 0

        def write_goal_positions(
            self,
            targets: Mapping[int, int],
            *,
            time_ms: int = 0,
            speed: int = 0,
        ) -> dict[int, bytes]:
            self.writes += 1
            return {
                s: encode_scs_write_goal_position(s, t, time_ms=time_ms, speed=speed)
                for s, t in targets.items()
            }

        def read_present_positions(self, servo_ids: list[int]) -> dict[int, int]:
            self.reads += 1
            return dict.fromkeys(servo_ids, 512)

    custom_bus = _CustomBus(5.0)
    custom_bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], bus=custom_bus)
    custom_bus.supply_voltage_v = 12.0
    with pytest.raises(RailVoltageError):
        custom_bridge.command_preset("pinch", hand_side="right")
    with pytest.raises(RailVoltageError):
        custom_bridge.command_lerobot_gripper(50.0, hand_side="right")
    with pytest.raises(RailVoltageError):
        custom_bridge.read_hand_state(hand_side="right")
    assert custom_bus.writes == 0 and custom_bus.reads == 0

    sim_bus = SimulatedSCSBus(supply_voltage_v=5.0)
    sim_bridge = SO101HandBridge(
        [HandConfig(side="right", start_id=1, supply_voltage_v=5.0)], bus=sim_bus
    )
    sim_bus.supply_voltage_v = 6.0
    with pytest.raises(RailVoltageError, match="mismatch"):
        sim_bridge.command_preset("pinch", hand_side="right")
    with pytest.raises(RailVoltageError, match="mismatch"):
        sim_bridge.read_hand_state(hand_side="right")
    assert len(sim_bus.packet_log) == 0

    # CARBON-R16-5: bridge.buses is a read-only Mapping that truthfully reports not Hashable
    # across all Python versions (3.11-3.14) while report/result dataclasses remain hashable.
    assert isinstance(sim_bridge.buses, Mapping)
    assert not isinstance(sim_bridge.buses, Hashable)
    with pytest.raises(TypeError):
        sim_bridge.buses["other"] = sim_bus  # type: ignore[index]
    with pytest.raises(TypeError):
        hash(sim_bridge.buses)
    assert sim_bridge.buses["scs_hand_bus"] is sim_bus

    # CARBON-R16-5: 16-servo single-bus validation surfaces the ~6.4 A split-V+ PSU warning.
    rep16 = validate_bus_topology(
        [HandConfig(side="right", start_id=1), HandConfig(side="left", start_id=9)]
    )
    assert rep16.valid and rep16.servo_count == 16
    assert len(rep16.warnings) == 1
    assert "6.4 A" in rep16.warnings[0] and "split V+" in rep16.warnings[0]


def test_r18_immutable_hands_deepcopy_bus_registry_and_read_rail_validation() -> None:
    import copy
    import pickle
    from collections.abc import Mapping

    sim_bus = SimulatedSCSBus(supply_voltage_v=5.0)
    bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], bus=sim_bus)

    # NEON-R17-4 & CARBON-R17-2: bridge.hands is immutable (mapping & attribute) and cannot be hijacked.
    assert isinstance(bridge.hands, Mapping)
    with pytest.raises(TypeError):
        bridge.hands["right"] = HandConfig(side="right", servo_variant="C013")  # type: ignore[index]
    with pytest.raises(AttributeError):
        bridge.hands = {}  # type: ignore[misc]
    with pytest.raises(AttributeError):
        bridge.hands.__init__({})  # type: ignore[misc]

    # _BusRegistryView rejects __init__ re-mutation, attribute replacement, and supports copy/deepcopy/pickle.
    with pytest.raises(AttributeError):
        bridge.buses.__init__({})  # type: ignore[misc]
    with pytest.raises(AttributeError):
        bridge.buses = {}  # type: ignore[misc]
    copied_view = copy.copy(bridge.buses)
    assert dict(copied_view) == dict(bridge.buses)
    unpickled_view = pickle.loads(pickle.dumps(bridge.buses))
    assert list(unpickled_view.keys()) == ["scs_hand_bus"]
    deep_bridge = copy.deepcopy(bridge)
    assert deep_bridge.bus is not None and deep_bridge.bus is not bridge.bus
    assert deep_bridge.buses["scs_hand_bus"] is deep_bridge.bus
    assert deep_bridge.command_preset("open", hand_side="right").hand_side == "right"

    # Even if private _hands is tampered via object.__setattr__, _validated_hand_bus blocks C013/C047,
    # wrong type, wrong side, or drifted start_id on BOTH write and read paths with 0 packets emitted.
    tamper_cases: tuple[tuple[object, type[Exception]], ...] = (
        (HandConfig(side="right", servo_variant="C013", supply_voltage_v=5.0), ServoVariantError),
        (HandConfig(side="right", servo_variant="C047", supply_voltage_v=5.0), ServoVariantError),
        (HandConfig(side="left", start_id=9, supply_voltage_v=5.0), ValueError),
        (HandConfig(side="right", start_id=9, supply_voltage_v=5.0), BusCollisionError),
        ("not-a-hand", TypeError),
    )
    for bad_hand, exc_cls in tamper_cases:
        t_bus = SimulatedSCSBus(supply_voltage_v=5.0)
        t_bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], bus=t_bus)
        object.__setattr__(t_bridge, "_hands", type(t_bridge.hands)({"right": bad_hand}))
        with pytest.raises(exc_cls):
            t_bridge.command_preset("pinch", hand_side="right")
        with pytest.raises(exc_cls):
            t_bridge.read_hand_state(hand_side="right")
        assert len(t_bus.packet_log) == 0

    # NEON-R17-4: SimulatedSCSBus.read_present_positions enforces rail voltage matching write paths.
    sim_bus.supply_voltage_v = 12.0
    with pytest.raises(RailVoltageError):
        sim_bus.read_present_positions([1, 2])
    sim_bus.supply_voltage_v = 5.0
    assert sim_bus.read_present_positions([1, 2]) == {1: 512, 2: 512}


def test_r19_preset_immutability_readonly_props_malformed_csv_servo_id_and_b3_kill(
    tmp_path: Path,
) -> None:
    import copy
    import importlib.util
    import pickle
    from collections.abc import Mapping
    from typing import Any

    # CARBON-R18-3: PRESET_POSES outer and inner mappings are deeply immutable.
    assert isinstance(PRESET_POSES, Mapping)
    with pytest.raises(TypeError):
        PRESET_POSES["custom"] = {}  # type: ignore[index]
    for preset_name, pose_map in PRESET_POSES.items():
        assert isinstance(pose_map, Mapping), preset_name
        with pytest.raises(TypeError):
            pose_map["index"] = FingerPose(35.0, 15.0)  # type: ignore[index]

    # NEON-R18-4: report, bus, and kinematics are read-only properties; invalid kinematics fails __init__.
    sim_bus = SimulatedSCSBus(supply_voltage_v=5.0)
    with pytest.raises(TypeError, match="DifferentialKinematicsParams"):
        SO101HandBridge(
            [HandConfig(side="right", start_id=1)],
            bus=sim_bus,
            kinematics="not-params",  # type: ignore[arg-type]
        )

    bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], bus=sim_bus)
    with pytest.raises(AttributeError):
        bridge.report = bridge.report  # type: ignore[misc]
    with pytest.raises(AttributeError):
        bridge.bus = SimulatedSCSBus(supply_voltage_v=5.0)  # type: ignore[misc]
    with pytest.raises(AttributeError):
        bridge.kinematics = None  # type: ignore[assignment,misc]

    # copy.copy, copy.deepcopy, and pickle round-trips stay intact with read-only properties.
    shallow = copy.copy(bridge)
    assert shallow.bus is bridge.bus and shallow.kinematics == bridge.kinematics
    deep = copy.deepcopy(bridge)
    assert deep.bus is not None and deep.bus is not bridge.bus
    assert deep.buses["scs_hand_bus"] is deep.bus
    assert deep.command_preset("open", hand_side="right").hand_side == "right"
    unpickled = pickle.loads(pickle.dumps(bridge))
    assert unpickled.bus is not None and unpickled.buses["scs_hand_bus"] is unpickled.bus
    assert unpickled.command_preset("pinch", hand_side="right").hand_side == "right"

    # OPUS-R18-5 (B3 mutant kill): explicit start_id=1 matches allocation 1..8, so ONLY the
    # `hand.side != hand_side` guard catches side-mismatch tampering on both write and read paths.
    b3_bus = SimulatedSCSBus(supply_voltage_v=5.0)
    b3_bridge = SO101HandBridge([HandConfig(side="right", start_id=1)], bus=b3_bus)
    object.__setattr__(
        b3_bridge,
        "_hands",
        type(b3_bridge.hands)({"right": HandConfig(side="left", start_id=1, supply_voltage_v=5.0)}),
    )
    with pytest.raises(ValueError, match="Registered hand side mismatch"):
        b3_bridge.command_preset("pinch", hand_side="right")
    with pytest.raises(ValueError, match="Registered hand side mismatch"):
        b3_bridge.read_hand_state(hand_side="right")
    assert len(b3_bus.packet_log) == 0

    # CARBON-R18-3: SimulatedSCSBus.read_present_positions rejects bool, 0, broadcast (254), and >253.
    sim_bus.write_goal_positions({1: 700})
    with pytest.raises(TypeError, match="servo_id"):
        sim_bus.read_present_positions([True])
    for bad_id in (0, -1, 254, 999):
        with pytest.raises(ValueError, match="Invalid SCS servo ID"):
            sim_bus.read_present_positions([bad_id])
    assert sim_bus.read_present_positions([1, 253]) == {1: 700, 253: 512}

    # NEON-R18-4, CARBON-R18-3 & OPUS-R18-4: malformed sibling BOM CSVs degrade cleanly to the
    # static cost-free remediation fallback without crashing __init__ or printing $NaN/$Infinity/$-.
    builds_root = Path(__file__).resolve().parents[2]

    def _load_isolated_bridge(case_name: str, mutate_fn: Any) -> Any:
        dst_builds = tmp_path / f"r19_csv_{case_name}" / "builds"
        (dst_builds / "so-101").mkdir(parents=True)
        (dst_builds / "amazinghand" / "tools").mkdir(parents=True)
        (dst_builds / "so-101" / "bom.csv").write_bytes(
            (builds_root / "so-101" / "bom.csv").read_bytes()
        )
        (dst_builds / "amazinghand" / "bom_pair.csv").write_bytes(
            (builds_root / "amazinghand" / "bom_pair.csv").read_bytes()
        )
        mod_path = dst_builds / "amazinghand" / "tools" / "so101_hand_bridge.py"
        mod_path.write_bytes(
            (builds_root / "amazinghand" / "tools" / "so101_hand_bridge.py").read_bytes()
        )
        mutate_fn(dst_builds)
        spec = importlib.util.spec_from_file_location(f"_r19_bridge_{case_name}", mod_path)
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = mod
        spec.loader.exec_module(mod)
        return mod

    def _replace_cell(path: Path, old: str, new: str) -> None:
        txt = path.read_text(encoding="utf-8")
        assert old in txt, (path, old)
        path.write_text(txt.replace(old, new, 1), encoding="utf-8")

    malformed_cases: tuple[tuple[str, Any], ...] = (
        ("bad_utf8", lambda d: (d / "so-101" / "bom.csv").write_bytes(b"\xff\xfe\x00\x80invalid")),
        (
            "pair_cp1252",
            lambda d: (d / "amazinghand" / "bom_pair.csv").write_bytes(
                (d / "amazinghand" / "bom_pair.csv").read_bytes() + b"\x97"
            ),
        ),
        ("ws_nan", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.60,21.20,", ",2,NaN,21.20,")),
        ("psu_snan", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.00,20.00,", ",2,sNaN,20.00,")),
        ("psu_inf", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.00,20.00,", ",2,Infinity,20.00,")),
        ("ws_neg", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.60,21.20,", ",2,-5.00,21.20,")),
        (
            "psu_overflow",
            lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.00,20.00,", ",2,1e999999999,20.00,"),
        ),
        (
            "pair_nan",
            lambda d: _replace_cell(d / "amazinghand" / "bom_pair.csv", ",16,9.00,144.00,", ",16,9.00,NaN,"),
        ),
    )
    for case_name, mutator in malformed_cases:
        iso = _load_isolated_bridge(case_name, mutator)
        try:
            assert iso._load_bom_remediation_costs() is None, case_name
            iso_bridge = iso.SO101HandBridge(
                [iso.HandConfig(side="right", start_id=1)],
                bus=iso.SimulatedSCSBus(supply_voltage_v=5.0),
            )
            assert iso_bridge.report.valid
            for dual in (False, True):
                rem = iso._format_psu_remediation(dual_hand=dual)
                assert "WS-25514" in rem and "PSU-5V-5A-5521" in rem, (case_name, dual, rem)
                for bad_tok in ("$NaN", "$Infinity", "$-", "$sNaN", "$"):
                    assert bad_tok not in rem, (case_name, dual, rem)
            # Safety collision exception MUST still be BusCollisionError (never masked by CSV errors).
            with pytest.raises(iso.BusCollisionError):
                iso.validate_bus_topology(
                    [iso.HandConfig(side="right", start_id=1)],
                    shared_physical_bus=True,
                )
        finally:
            sys.modules.pop(f"_r19_bridge_{case_name}", None)


def test_r20_write_goal_positions_broadcast_and_bom_cost_bounds(tmp_path: Path) -> None:
    import importlib.util
    from typing import Any

    # CARBON-R19-5: SimulatedSCSBus.write_goal_positions rejects broadcast ID 254, non-Mapping
    # targets, bool/out-of-range IDs, and leaves state untouched atomically on rejection.
    bus = SimulatedSCSBus(positions={1: 512, 2: 512})
    with pytest.raises(ValueError, match="Invalid SCS servo ID 254"):
        bus.write_goal_positions({254: 700})
    with pytest.raises(ValueError, match="Invalid SCS servo ID 254"):
        bus.write_goal_positions({1: 700, 254: 700})
    assert bus.positions == {1: 512, 2: 512}
    assert bus.packet_log == []

    for bad_targets in ([(1, 512)], [1, 2], None, 42):
        with pytest.raises(TypeError, match="Mapping"):
            bus.write_goal_positions(bad_targets)  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="servo_id"):
        bus.write_goal_positions({True: 512})
    for bad_id in (0, -1, 255):
        with pytest.raises(ValueError, match="Invalid SCS servo ID"):
            bus.write_goal_positions({bad_id: 512})
    assert bus.positions == {1: 512, 2: 512}

    # NEON-R19-8 & CARBON-R19-6: _load_bom_remediation_costs rejects duplicate SO101-ELC-01 /
    # SO101-PWR-01 rows, sub-cent positive costs (0.001 -> would format $0.00), and >$1,000,000 costs.
    builds_root = Path(__file__).resolve().parents[2]

    def _run_isolated(case_name: str, mutate_fn: Any) -> None:
        dst_builds = tmp_path / f"r20_csv_{case_name}" / "builds"
        (dst_builds / "so-101").mkdir(parents=True)
        (dst_builds / "amazinghand" / "tools").mkdir(parents=True)
        (dst_builds / "so-101" / "bom.csv").write_bytes(
            (builds_root / "so-101" / "bom.csv").read_bytes()
        )
        (dst_builds / "amazinghand" / "bom_pair.csv").write_bytes(
            (builds_root / "amazinghand" / "bom_pair.csv").read_bytes()
        )
        mod_path = dst_builds / "amazinghand" / "tools" / "so101_hand_bridge.py"
        mod_path.write_bytes(
            (builds_root / "amazinghand" / "tools" / "so101_hand_bridge.py").read_bytes()
        )
        mutate_fn(dst_builds)
        spec = importlib.util.spec_from_file_location(f"_r20_bridge_{case_name}", mod_path)
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = mod
        try:
            spec.loader.exec_module(mod)
            assert mod._load_bom_remediation_costs() is None, case_name
            for dual in (False, True):
                rem = mod._format_psu_remediation(dual_hand=dual)
                assert "$" not in rem and "WS-25514" in rem, (case_name, dual, rem)
        finally:
            sys.modules.pop(spec.name, None)

    def _replace_cell(path: Path, old: str, new: str) -> None:
        txt = path.read_text(encoding="utf-8")
        assert old in txt, (path, old)
        path.write_text(txt.replace(old, new, 1), encoding="utf-8")

    def _append_line(path: Path, line: str) -> None:
        path.write_text(path.read_text(encoding="utf-8").rstrip("\n") + "\n" + line + "\n", encoding="utf-8")

    dup_elc_line = 'SO101-ELC-01,electronics,"Dup Board",WS-25514,1,99.99,99.99,Shop,https://example.com,3,not_ordered,,'
    dup_pwr_line = 'SO101-PWR-01,power,"Dup PSU",PSU-5V-5A-5521,1,99.99,99.99,Shop,https://example.com,3,not_ordered,,'

    for name, fn in (
        ("dup_elc_valid", lambda d: _append_line(d / "so-101" / "bom.csv", dup_elc_line)),
        (
            "dup_elc_bad_first",
            lambda d: (
                _replace_cell(d / "so-101" / "bom.csv", ",2,10.60,21.20,", ",2,-99,21.20,"),
                _append_line(d / "so-101" / "bom.csv", dup_elc_line),
            ),
        ),
        ("dup_pwr_valid", lambda d: _append_line(d / "so-101" / "bom.csv", dup_pwr_line)),
        ("subcent_elc", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.60,21.20,", ",2,0.001,21.20,")),
        ("subcent_pwr", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.00,20.00,", ",2,0.001,20.00,")),
        ("subcent_pair", lambda d: _replace_cell(d / "amazinghand" / "bom_pair.csv", ",16,9.00,144.00,", ",16,9.00,0.001,")),
        ("huge_exp", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.60,21.20,", ",2,1e2000,21.20,")),
        ("over_cap", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.00,20.00,", ",2,1000001,20.00,")),
    ):
        _run_isolated(name, fn)


def test_r21_cost_rounding_ragged_csv_and_duplicate_pair_id_guards(tmp_path: Path) -> None:
    """NEON-R20-6 & CARBON-R20-4: unified cent quantization, ragged-CSV rejection, duplicate ID guards."""
    import importlib.util
    from typing import Any

    from ..tools import so101_hand_bridge as bridge

    assert bridge._parse_finite_cost("0.004") is None
    assert bridge._parse_finite_cost("0.004", allow_zero=True) is None
    assert bridge._parse_finite_cost("0.005") == Decimal("0.01")
    assert bridge._parse_finite_cost("0.005", allow_zero=True) == Decimal("0.01")
    assert bridge._parse_finite_cost("1.005") == Decimal("1.01")
    assert bridge._parse_finite_cost("10.605") == Decimal("10.61")
    assert bridge._parse_finite_cost("10.004") == Decimal("10.00")
    assert bridge._parse_finite_cost("10.004", allow_zero=True) == Decimal("10.00")
    assert bridge._parse_finite_cost("0.00", allow_zero=True) == Decimal("0.00")

    builds_root = Path(__file__).resolve().parents[2]

    def _run_isolated(case_name: str, mutate_fn: Any) -> Any:
        dst_builds = tmp_path / f"r21_csv_{case_name}" / "builds"
        (dst_builds / "so-101").mkdir(parents=True)
        (dst_builds / "amazinghand" / "tools").mkdir(parents=True)
        (dst_builds / "so-101" / "bom.csv").write_bytes(
            (builds_root / "so-101" / "bom.csv").read_bytes()
        )
        (dst_builds / "amazinghand" / "bom_pair.csv").write_bytes(
            (builds_root / "amazinghand" / "bom_pair.csv").read_bytes()
        )
        mod_path = dst_builds / "amazinghand" / "tools" / "so101_hand_bridge.py"
        mod_path.write_bytes(
            (builds_root / "amazinghand" / "tools" / "so101_hand_bridge.py").read_bytes()
        )
        mutate_fn(dst_builds)
        spec = importlib.util.spec_from_file_location(f"_r21_bridge_{case_name}", mod_path)
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = mod
        try:
            spec.loader.exec_module(mod)
            return (
                mod._load_bom_remediation_costs(),
                mod._format_psu_remediation(dual_hand=False),
                mod._format_psu_remediation(dual_hand=True),
            )
        finally:
            sys.modules.pop(spec.name, None)

    def _replace_cell(path: Path, old: str, new: str) -> None:
        txt = path.read_text(encoding="utf-8")
        assert old in txt, (path, old)
        path.write_text(txt.replace(old, new, 1), encoding="utf-8")

    def _append_line(path: Path, line: str) -> None:
        path.write_text(path.read_text(encoding="utf-8").rstrip("\n") + "\n" + line + "\n", encoding="utf-8")

    def _drop_last_col(path: Path, prefix: str) -> None:
        lines = path.read_text(encoding="utf-8").splitlines()
        out = [
            ln.rsplit(",", 1)[0] if ln.startswith(prefix) else ln
            for ln in lines
        ]
        path.write_text("\n".join(out) + "\n", encoding="utf-8")

    dup_pair_line = (
        'ah-servo-scs0009,actuators,"Dup Servo",SCS0009-C001,1,9.00,9.00,'
        'Seeed,https://example.com,10,not_ordered,,'
    )
    dup_so101_other = (
        'SO101-ACT-01,actuators,"Dup Actuator",STS3215-C001,1,20.00,20.00,'
        'Seeed,https://example.com,10,not_ordered,,'
    )

    for name, fn in (
        ("sub_cent_elc", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.60,21.20,", ",2,0.004,21.20,")),
        ("sub_cent_pwr", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",2,10.00,20.00,", ",2,0.004,20.00,")),
        ("sub_cent_pair", lambda d: _replace_cell(d / "amazinghand" / "bom_pair.csv", ",16,9.00,144.00,", ",16,9.00,0.004,")),
        (
            "ragged_extra_so101",
            lambda d: _replace_cell(
                d / "so-101" / "bom.csv",
                '"Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter A)"',
                "Waveshare Board, unquoted",
            ),
        ),
        (
            "ragged_extra_pair",
            lambda d: _replace_cell(
                d / "amazinghand" / "bom_pair.csv",
                '"Feetech SCS0009 Micro Serial Bus Servo (single-axis, 8 per hand x 2 hands)"',
                "Feetech Servo, unquoted, extra",
            ),
        ),
        ("ragged_short_so101", lambda d: _drop_last_col(d / "so-101" / "bom.csv", "SO101-ELC-01,")),
        ("ragged_short_pair", lambda d: _drop_last_col(d / "amazinghand" / "bom_pair.csv", "ah-servo-scs0009,")),
        ("dup_pair_id", lambda d: _append_line(d / "amazinghand" / "bom_pair.csv", dup_pair_line)),
        ("dup_so101_other_id", lambda d: _append_line(d / "so-101" / "bom.csv", dup_so101_other)),
        ("missing_so101_header", lambda d: _replace_cell(d / "so-101" / "bom.csv", ",unit_usd,", ",cost_usd,")),
        ("missing_pair_header", lambda d: _replace_cell(d / "amazinghand" / "bom_pair.csv", ",line_usd,", ",ext_usd,")),
    ):
        costs, rem_1, rem_2 = _run_isolated(name, fn)
        assert costs is None, (name, costs)
        assert "$" not in rem_1 and "WS-25514" in rem_1, (name, rem_1)
        assert "$" not in rem_2 and "WS-25514" in rem_2, (name, rem_2)

    # Quantized arithmetic consistency: 10.004 + 10.004 quantizes to $10.00 + $10.00 = +$20.00,
    # and sub-cent pair line_usd rows (144.004 + 52.764) quantize per line to $286.76 (not $286.77).
    costs_q, rem_q1, rem_q2 = _run_isolated(
        "quantized_sum",
        lambda d: (
            _replace_cell(d / "so-101" / "bom.csv", ",2,10.60,21.20,", ",2,10.004,21.20,"),
            _replace_cell(d / "so-101" / "bom.csv", ",2,10.00,20.00,", ",2,10.004,20.00,"),
            _replace_cell(d / "amazinghand" / "bom_pair.csv", ",16,9.00,144.00,", ",16,9.00,144.004,"),
            _replace_cell(d / "amazinghand" / "bom_pair.csv", ",4,13.19,52.76,", ",4,13.19,52.764,"),
        ),
    )
    assert costs_q == (Decimal("10.00"), Decimal("10.00"), Decimal("286.76"))
    assert "($10.00, WS-25514)" in rem_q1 and "+$20.00 total" in rem_q1, rem_q1
    assert "($20.00, 2x PSU-5V-5A-5521" in rem_q2 and "+$30.00 total" in rem_q2, rem_q2

    # NEON-R21-6 & CARBON-R21-7 (M1, M2): reject duplicate CSV header names and empty/blank id cells.
    def _write_dup_header_so101(d: Path) -> None:
        (d / "so-101" / "bom.csv").write_text(
            "id,unit_usd,unit_usd\nSO101-ELC-01,10.00,99.99\nSO101-PWR-01,10.60,21.20\n",
            encoding="utf-8",
        )

    def _write_dup_header_pair(d: Path) -> None:
        (d / "amazinghand" / "bom_pair.csv").write_text(
            "id,line_usd,line_usd\nAH-01,100.00,500.00\n",
            encoding="utf-8",
        )

    empty_id_so101 = (
        ' ,actuators,"Blank ID Row",STS3215-C001,1,20.00,20.00,'
        'Seeed,https://example.com,10,not_ordered,,'
    )
    empty_id_pair = (
        ' ,actuators,"Blank Pair Row",SCS0009-C001,1,9.00,9.00,'
        'Seeed,https://example.com,10,not_ordered,,'
    )

    for name, fn in (
        ("dup_header_so101", _write_dup_header_so101),
        ("dup_header_pair", _write_dup_header_pair),
        ("empty_id_so101", lambda d: _append_line(d / "so-101" / "bom.csv", empty_id_so101)),
        ("empty_id_pair", lambda d: _append_line(d / "amazinghand" / "bom_pair.csv", empty_id_pair)),
    ):
        costs, rem_1, rem_2 = _run_isolated(name, fn)
        assert costs is None, (name, costs)
        assert "$" not in rem_1 and "WS-25514" in rem_1, (name, rem_1)
        assert "$" not in rem_2 and "WS-25514" in rem_2, (name, rem_2)


def test_r23_strict_bool_guards_on_bridge_dataclasses() -> None:
    # NEON-6: ServoPairAngles, BusValidationReport, and BridgeCommandResult enforce strict bool.
    for bad_bool in ("false", "true", 0, 1, None):
        with pytest.raises(TypeError, match="clamped must be a bool"):
            ServoPairAngles(servo_a_deg=0.0, servo_b_deg=0.0, clamped=bad_bool)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="valid must be a bool"):
            BusValidationReport(valid=bad_bool, allocations={}, servo_count=8)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="any_clamped must be a bool"):
            BridgeCommandResult(
                hand_side="right",
                finger_poses={},
                servo_angles_deg={},
                servo_ticks={},
                packets={},
                any_clamped=bad_bool,  # type: ignore[arg-type]
            )
    assert ServoPairAngles(0.0, 0.0, clamped=False).clamped is False
    assert BusValidationReport(valid=True, allocations={}, servo_count=8).valid is True
    assert BridgeCommandResult("right", {}, {}, {}, {}, any_clamped=True).any_clamped is True


def test_r24_report_validation_buffer_guards_and_strict_bools() -> None:
    # NEON-6: BusValidationReport and BridgeCommandResult full field validation.
    with pytest.raises(TypeError, match="allocations must be a Mapping"):
        BusValidationReport(valid=True, allocations="abc", servo_count=8)  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="servo_count"):
        BusValidationReport(valid=True, allocations={}, servo_count=True)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="servo_count must be >= 0"):
        BusValidationReport(valid=True, allocations={}, servo_count=-5)
    for bad_warn in ("abc", b"abc", bytearray(b"abc"), memoryview(b"abc"), range(3), [123]):
        with pytest.raises(TypeError, match="warnings"):
            BusValidationReport(valid=True, allocations={}, servo_count=8, warnings=bad_warn)  # type: ignore[arg-type]
    rep_ok = BusValidationReport(valid=True, allocations={}, servo_count=8, warnings=["note"])  # type: ignore[arg-type]
    assert rep_ok.warnings == ("note",)

    for bad_side in (123, "middle", None):
        with pytest.raises((TypeError, ValueError)):
            BridgeCommandResult(
                hand_side=bad_side,  # type: ignore[arg-type]
                finger_poses={},
                servo_angles_deg={},
                servo_ticks={},
                packets={},
                any_clamped=False,
            )

    # CARBON-5 & NEON-6: reject str/bytes/bytearray/memoryview/range on hands, arm_sts_ids, servo_ids.
    hc = HandConfig("right", start_id=7)
    bus = SimulatedSCSBus()
    for bad_seq in ("12", b"\x01\x02", bytearray(b"\x01\x02"), memoryview(b"\x01\x02"), range(1, 3)):
        with pytest.raises(TypeError, match="arm_sts_ids"):
            validate_bus_topology([hc], arm_sts_ids=bad_seq)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="hands"):
            validate_bus_topology(bad_seq)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="arm_sts_ids"):
            SO101HandBridge([hc], bus, arm_sts_ids=bad_seq)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="servo_ids"):
            bus.read_present_positions(bad_seq)  # type: ignore[arg-type]

    # CARBON-3: strict bool guards on entry-point safety-gate flags.
    for bad_bool in ("false", "0", 0, 1, None):
        with pytest.raises(TypeError, match="shared_physical_bus must be a bool"):
            validate_bus_topology([hc], shared_physical_bus=bad_bool)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="allow_mixed_protocol must be a bool"):
            validate_bus_topology([hc], shared_physical_bus=True, allow_mixed_protocol=bad_bool)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="shared_physical_bus must be a bool"):
            SO101HandBridge([hc], bus, shared_physical_bus=bad_bool)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="allow_mixed_protocol must be a bool"):
            SO101HandBridge([hc], bus, shared_physical_bus=True, allow_mixed_protocol=bad_bool)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="clamp must be a bool"):
            finger_to_servos(150.0, 0.0, clamp=bad_bool)  # type: ignore[arg-type]


def test_r25_bridge_immutability_params_type_and_bool_float_mutant_kill() -> None:
    from ..tools.so101_hand_bridge import clamp_finger_pose

    # CARBON-8: direct in-range bool rejection killing removal of `isinstance(value, bool)` in _require_finite_float.
    with pytest.raises(ValueError):
        FingerPose(True, 0.0)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        FingerPose(0.0, False)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        ServoPairAngles(True, 0.0)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        finger_to_servos(True, 0.0)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        servos_to_finger(True, 0.0)  # type: ignore[arg-type]
    bridge_bool = SO101HandBridge([HandConfig("right", start_id=7)], SimulatedSCSBus())
    with pytest.raises(ValueError):
        bridge_bool.command_lerobot_gripper(True, hand_side="right")  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        DifferentialKinematicsParams(k_flex=True)  # type: ignore[arg-type]

    # NEON-R24-8: BusValidationReport freezes inner pairs to tuples, BridgeCommandResult validates all fields,
    # and clamp_finger_pose/finger_to_servos/servos_to_finger raise TypeError on bad params.
    mut_pair = [1, 2]
    rep = BusValidationReport(
        valid=True,
        allocations={"right": {"index": mut_pair}},  # type: ignore[dict-item]
        servo_count=8,
        warnings=(),
    )
    mut_pair[0] = 99
    assert rep.allocations["right"]["index"] == (1, 2)
    assert isinstance(rep.allocations["right"]["index"], tuple)

    with pytest.raises(ValueError):
        BridgeCommandResult(
            hand_side="right",
            finger_poses={"index": FingerPose(0.0, 0.0)},
            servo_angles_deg={1: float("nan")},
            servo_ticks={1: 512},
            packets={1: b"\xff\xff"},
            any_clamped=False,
        )
    with pytest.raises(TypeError):
        BridgeCommandResult(
            hand_side="right",
            finger_poses={"index": FingerPose(0.0, 0.0)},
            servo_angles_deg={1: 0.0},
            servo_ticks={1: True},  # type: ignore[dict-item]
            packets={1: b"\xff\xff"},
            any_clamped=False,
        )
    with pytest.raises(TypeError):
        BridgeCommandResult(
            hand_side="right",
            finger_poses={"index": FingerPose(0.0, 0.0)},
            servo_angles_deg={1: 0.0},
            servo_ticks={1: 512},
            packets={1: bytearray(b"\xff\xff")},  # type: ignore[dict-item]
            any_clamped=False,
        )

    with pytest.raises(TypeError, match="params must be a DifferentialKinematicsParams"):
        clamp_finger_pose(FingerPose(0.0, 0.0), params="bad")  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="params must be a DifferentialKinematicsParams"):
        finger_to_servos(0.0, 0.0, params="bad")  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="params must be a DifferentialKinematicsParams"):
        servos_to_finger(0.0, 0.0, params="bad")  # type: ignore[arg-type]

