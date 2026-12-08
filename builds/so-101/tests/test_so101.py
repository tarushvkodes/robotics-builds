"""Comprehensive test suite for the SO-101 engineering build suite."""

from __future__ import annotations

import copy
import csv
import importlib.util
import json
import re
import subprocess
import sys
from collections import Counter
from decimal import Decimal
from pathlib import Path
from typing import Any

import pytest

SO101_DIR = Path(__file__).resolve().parents[1]
BOM_PATH = SO101_DIR / "bom.csv"
BUILD_MD_PATH = SO101_DIR / "SO101-BUILD.md"
PRINTING_MD_PATH = SO101_DIR / "PRINTING.md"
VERIFY_SERVOS_PATH = SO101_DIR / "tools" / "verify_servos.py"
SETUP_SCRIPT_PATH = SO101_DIR / "scripts" / "setup_lerobot_mac.sh"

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


def _load_verify_servos():
    """Load verify_servos.py under an isolated module name to avoid monorepo sys.modules collisions."""
    module_name = "so101_verify_servos"
    if module_name in sys.modules:
        return sys.modules[module_name]
    spec = importlib.util.spec_from_file_location(module_name, VERIFY_SERVOS_PATH)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    return module


vs = _load_verify_servos()


# ---------------------------------------------------------------------------
# BOM CSV schema, exact arithmetic, and hardware-honesty checks
# ---------------------------------------------------------------------------


def test_bom_schema_and_exact_arithmetic() -> None:
    assert BOM_PATH.is_file()
    with BOM_PATH.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.reader(handle)
        headers = next(reader)
        assert headers == EXPECTED_BOM_HEADERS
        rows = list(reader)

    assert len(rows) >= 10
    seen_ids: set[str] = set()
    official_total = Decimal("0.00")
    filament_total = Decimal("0.00")
    vision_total = Decimal("0.00")
    grand_total = Decimal("0.00")

    for row in rows:
        assert len(row) == len(EXPECTED_BOM_HEADERS), f"Malformed CSV row: {row}"
        record = dict(zip(EXPECTED_BOM_HEADERS, row, strict=True))
        row_id = record["id"]
        assert row_id and row_id not in seen_ids
        seen_ids.add(row_id)

        assert re.fullmatch(r"\d+\.\d{2}", record["unit_usd"]), record
        assert re.fullmatch(r"\d+\.\d{2}", record["line_usd"]), record

        qty = Decimal(record["qty"])
        unit = Decimal(record["unit_usd"])
        line = Decimal(record["line_usd"])
        expected_line = (qty * unit).quantize(Decimal("0.01"))
        assert line == expected_line, f"{row_id}: {qty} * {unit} != {line}"

        # Hardware honesty: nothing ordered yet
        assert record["status"] == "not_ordered"
        assert int(record["lead_time_days"]) > 0
        assert record["url"].startswith("https://")

        grand_total += line
        if record["category"] == "filament":
            filament_total += line
        elif record["category"] == "vision":
            vision_total += line
        else:
            official_total += line

    assert Decimal("250.00") <= official_total <= Decimal("260.00")
    assert filament_total == Decimal("15.00")
    assert vision_total == Decimal("30.00")
    assert Decimal("290.00") <= grand_total <= Decimal("300.00")


def test_bom_contains_exact_so101_servos_and_traps() -> None:
    report = vs.validate_bom_csv(BOM_PATH)
    assert report.ok, report.issues
    assert report.summary["observed_counts"] == {"C001": 7, "C044": 2, "C046": 3}
    assert report.summary["driver_boards"] == 2
    assert report.summary["power_supplies_5v"] == 2
    assert report.summary["usb_camera"] is True

    text = BOM_PATH.read_text(encoding="utf-8")
    assert "101090141" in text
    assert "101090142" in text
    assert "DO NOT BUY 12V C047" in text


# ---------------------------------------------------------------------------
# Canonical 12-joint JointSpec table tests
# ---------------------------------------------------------------------------


def test_canonical_joints_table() -> None:
    joints = vs.CANONICAL_JOINTS
    assert len(joints) == 12

    follower = [j for j in joints if j.arm == "follower"]
    leader = [j for j in joints if j.arm == "leader"]
    assert len(follower) == 6
    assert len(leader) == 6

    assert [j.joint_idx for j in follower] == [1, 2, 3, 4, 5, 6]
    assert [j.servo_id for j in follower] == [1, 2, 3, 4, 5, 6]
    assert all(j.required_variant == "C001" and j.gear_ratio == "1/345" for j in follower)

    assert [j.joint_idx for j in leader] == [1, 2, 3, 4, 5, 6]
    assert [j.servo_id for j in leader] == [1, 2, 3, 4, 5, 6]
    assert [j.required_variant for j in leader] == ["C001", "C044", "C044", "C046", "C046", "C046"]
    assert [j.gear_ratio for j in leader] == ["1/345", "1/191", "1/191", "1/147", "1/147", "1/147"]

    assert all(j.nominal_voltage_v == 7.4 for j in joints)
    assert Counter(j.required_variant for j in joints) == {"C001": 7, "C044": 2, "C046": 3}

    for j in leader[1:3]:
        assert j.seeed_sku == "101090141"
    for j in leader[3:6]:
        assert j.seeed_sku == "101090142"


# ---------------------------------------------------------------------------
# Trap rejection tests (C047, swapped ratios, duplicate IDs, missing parts)
# ---------------------------------------------------------------------------


def _valid_manifest() -> dict[str, Any]:
    return vs.build_sample_manifest()


def test_valid_canonical_manifest_passes() -> None:
    report = vs.validate_manifest(_valid_manifest())
    assert report.ok, report.issues
    assert report.issues == []


@pytest.mark.parametrize("bad_variant", ["C047", "STS3215-C047", "st3215-c047", "12V STS3215"])
def test_rejects_12v_c047_in_joint_manifest(bad_variant: str) -> None:
    manifest = _valid_manifest()
    manifest["servos"][0]["variant"] = bad_variant
    manifest.pop("counts", None)
    report = vs.validate_manifest(manifest)
    assert not report.ok
    codes = {i.code for i in report.issues}
    assert "FORBIDDEN_12V_C047" in codes


def test_rejects_12v_c047_in_counts_manifest() -> None:
    manifest = {
        "revision": "SO-101",
        "driver_boards": 2,
        "power_supplies_5v": 2,
        "psu_voltage_v": 5.0,
        "usb_camera": True,
        "counts": {"C001": 5, "C047": 2, "C044": 2, "C046": 3},
    }
    report = vs.validate_manifest(manifest)
    assert not report.ok
    assert any(i.code == "FORBIDDEN_12V_C047" for i in report.issues)


@pytest.mark.parametrize("vague", ["", "STS3215", "unknown", "Amazon Generic"])
def test_rejects_vague_amazon_listing_variant(vague: str) -> None:
    manifest = _valid_manifest()
    manifest["servos"][7]["variant"] = vague
    manifest.pop("counts", None)
    report = vs.validate_manifest(manifest)
    assert not report.ok
    codes = {i.code for i in report.issues}
    assert codes & {"UNSPECIFIED_VARIANT_TRAP", "UNKNOWN_VARIANT"}


@pytest.mark.parametrize(
    ("servo_list_idx", "wrong_variant", "wrong_ratio"),
    [
        (7, "C001", "1/345"),   # leader J2 expects C044 (1/191)
        (8, "C046", "1/147"),   # leader J3 expects C044 (1/191)
        (9, "C001", "1/345"),   # leader J4 expects C046 (1/147)
        (10, "C044", "1/191"),  # leader J5 expects C046 (1/147)
        (11, "C001", "1/345"),  # leader J6 expects C046 (1/147)
        (2, "C044", "1/191"),   # follower J3 expects C001 (1/345)
    ],
)
def test_rejects_swapped_variants_and_gear_ratios(
    servo_list_idx: int,
    wrong_variant: str,
    wrong_ratio: str,
) -> None:
    manifest = _valid_manifest()
    manifest.pop("counts", None)
    manifest["servos"][servo_list_idx]["variant"] = wrong_variant
    manifest["servos"][servo_list_idx]["gear_ratio"] = wrong_ratio
    report = vs.validate_manifest(manifest)
    assert not report.ok
    codes = {i.code for i in report.issues}
    assert "WRONG_JOINT_VARIANT" in codes
    assert "WRONG_GEAR_RATIO" in codes


def test_rejects_12v_voltage_on_servo_or_psu() -> None:
    m1 = _valid_manifest()
    m1.pop("counts", None)
    m1["servos"][3]["voltage_v"] = 12.0
    r1 = vs.validate_manifest(m1)
    assert not r1.ok
    assert any(i.code == "FORBIDDEN_12V_C047" for i in r1.issues)

    m2 = _valid_manifest()
    m2["psu_voltage_v"] = 12.0
    r2 = vs.validate_manifest(m2)
    assert not r2.ok
    assert any(i.code == "WRONG_PSU_VOLTAGE" for i in r2.issues)

    m3 = _valid_manifest()
    m3.pop("counts", None)
    m3["servos"][0]["voltage_v"] = 6.0
    r3 = vs.validate_manifest(m3)
    assert not r3.ok
    assert any(i.code == "WRONG_VOLTAGE" for i in r3.issues)


def test_catches_missing_joint_slot() -> None:
    manifest = _valid_manifest()
    manifest.pop("counts", None)
    manifest["servos"].pop()  # Drop leader J6 gripper
    report = vs.validate_manifest(manifest)
    assert not report.ok
    assert any(i.code == "MISSING_JOINT_SLOT" for i in report.issues)


def test_catches_duplicate_servo_ids_on_same_bus() -> None:
    manifest = _valid_manifest()
    manifest.pop("counts", None)
    # Simulate forgetting to reprogram J2 away from factory default ID 1
    manifest["servos"][1]["servo_id"] = 1
    report = vs.validate_manifest(manifest)
    assert not report.ok
    codes = {i.code for i in report.issues}
    assert "DUPLICATE_SERVO_ID" in codes


def test_catches_missing_peripherals_and_deprecated_so100() -> None:
    manifest = copy.deepcopy(_valid_manifest())
    manifest["revision"] = "SO-100"
    manifest["driver_boards"] = 1
    manifest["power_supplies_5v"] = 1
    manifest["usb_camera"] = False

    report = vs.validate_manifest(manifest)
    assert not report.ok
    codes = {i.code for i in report.issues}
    assert "DEPRECATED_SO100" in codes
    assert "MISSING_DRIVER_BOARD" in codes
    assert "MISSING_POWER_SUPPLY" in codes
    assert "MISSING_CAMERA" in codes


# ---------------------------------------------------------------------------
# CLI subprocess tests (--checklist, --json, --manifest, --counts, --bom)
# ---------------------------------------------------------------------------


def test_cli_checklist_and_json_modes(tmp_path: Path) -> None:
    res_check = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--checklist"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_check.returncode == 0
    assert "24.700 mm" in res_check.stdout
    assert "F-ID6-GRIP-C001" in res_check.stdout
    assert "L-ID2-LIFT-C044" in res_check.stdout
    assert "L-ID6-GRIP-C046" in res_check.stdout
    assert "101090141" in res_check.stdout
    assert "101090142" in res_check.stdout

    res_json = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--json"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_json.returncode == 0
    payload = json.loads(res_json.stdout)
    assert payload["required_variant_counts"] == {"C001": 7, "C044": 2, "C046": 3}
    assert len(payload["canonical_joints"]) == 12

    # Valid manifest via CLI
    valid_path = tmp_path / "valid.json"
    valid_path.write_text(json.dumps(_valid_manifest()), encoding="utf-8")
    res_ok = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(valid_path), "--json"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_ok.returncode == 0
    assert json.loads(res_ok.stdout)["validation"]["ok"] is True

    # Bad C047 manifest via CLI
    bad_manifest = _valid_manifest()
    bad_manifest.pop("counts", None)
    bad_manifest["servos"][0]["variant"] = "C047"
    bad_path = tmp_path / "bad.json"
    bad_path.write_text(json.dumps(bad_manifest), encoding="utf-8")
    res_bad = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(bad_path), "--json"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_bad.returncode == 1
    bad_payload = json.loads(res_bad.stdout)
    assert bad_payload["validation"]["ok"] is False
    assert any(i["code"] == "FORBIDDEN_12V_C047" for i in bad_payload["validation"]["issues"])

    # Inline --counts CLI mode
    res_counts_ok = subprocess.run(
        [
            sys.executable,
            str(VERIFY_SERVOS_PATH),
            "--counts",
            "C001=7,C044=2,C046=3",
            "--driver-boards",
            "2",
            "--power-supplies",
            "2",
            "--camera",
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_counts_ok.returncode == 0

    res_counts_bad = subprocess.run(
        [
            sys.executable,
            str(VERIFY_SERVOS_PATH),
            "--counts",
            "C001=7,C047=2,C046=3",
            "--driver-boards",
            "2",
            "--power-supplies",
            "2",
            "--camera",
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_counts_bad.returncode == 1

    res_bom = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--bom", str(BOM_PATH)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_bom.returncode == 0
    assert "PASS" in res_bom.stdout


# ---------------------------------------------------------------------------
# Shell script syntax & docs hygiene checks
# ---------------------------------------------------------------------------


def test_setup_lerobot_mac_script_syntax_and_readonly_modes() -> None:
    assert SETUP_SCRIPT_PATH.is_file()
    res_syntax = subprocess.run(
        ["bash", "-n", str(SETUP_SCRIPT_PATH)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_syntax.returncode == 0, res_syntax.stderr

    res_check = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--check-env"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_check.returncode == 0, res_check.stderr
    assert "Read-only check complete" in res_check.stdout

    res_cmds = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--commands"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_cmds.returncode == 0, res_cmds.stderr
    for token in (
        "lerobot-find-port",
        "lerobot-setup-motors",
        "lerobot-calibrate",
        "lerobot-teleoperate",
        "lerobot-record",
        "lerobot-train",
        "--policy.type=act",
    ):
        assert token in res_cmds.stdout


def test_docs_completeness_and_zero_personal_paths() -> None:
    build_md = BUILD_MD_PATH.read_text(encoding="utf-8")
    printing_md = PRINTING_MD_PATH.read_text(encoding="utf-8")

    for required_token in (
        "SO-101",
        "SO-100",
        "C001",
        "C044",
        "C046",
        "C047",
        "101090141",
        "101090142",
        "229.88",
        "WowRobo",
        "24.700 mm",
        "STL/Gauges/",
        "Owen Hall",
        "Dec 17",
        "ACT",
    ):
        assert required_token in build_md, f"Missing {required_token!r} in SO101-BUILD.md"

    for required_print_token in ("24.700 mm", "STL/Gauges/", "PLA+", "0.4 mm", "0.20 mm", "15%"):
        assert required_print_token in printing_md, f"Missing {required_print_token!r} in PRINTING.md"

    # Zero personal local paths anywhere under builds/so-101/
    personal_prefix = "/" + "Users/"
    for file_path in SO101_DIR.rglob("*"):
        if file_path.is_file() and "__pycache__" not in file_path.parts:
            content = file_path.read_text(encoding="utf-8")
            assert personal_prefix not in content, f"Personal local path found in {file_path}"
