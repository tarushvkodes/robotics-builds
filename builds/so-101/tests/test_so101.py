"""Comprehensive test suite for the SO-101 engineering build suite."""

from __future__ import annotations

import copy
import csv
import importlib.util
import json
import os
import re
import stat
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
TOOLS_INIT_PATH = SO101_DIR / "tools" / "__init__.py"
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


def _strict_json_loads(raw: str) -> Any:
    def _reject_constant(token: str) -> Any:
        raise ValueError(f"Non-standard JSON constant: {token}")

    return json.loads(raw, parse_constant=_reject_constant)


def _write_bom_csv(path: Path, rows: list[list[str]], headers: list[str] | None = None) -> Path:
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(headers if headers is not None else EXPECTED_BOM_HEADERS)
        writer.writerows(rows)
    return path


def _load_repo_bom_rows() -> list[list[str]]:
    with BOM_PATH.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.reader(handle)
        _ = next(reader)
        return list(reader)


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

    assert len(rows) == 10
    seen_ids: set[str] = set()
    official_total = Decimal("0.00")
    filament_total = Decimal("0.00")
    vision_total = Decimal("0.00")
    grand_total = Decimal("0.00")
    by_id: dict[str, dict[str, str]] = {}

    for row in rows:
        assert len(row) == len(EXPECTED_BOM_HEADERS), f"Malformed CSV row: {row}"
        record = dict(zip(EXPECTED_BOM_HEADERS, row, strict=True))
        row_id = record["id"]
        assert row_id and row_id not in seen_ids
        seen_ids.add(row_id)
        by_id[row_id] = record

        assert re.fullmatch(r"\d+\.\d{2}", record["unit_usd"]), record
        assert re.fullmatch(r"\d+\.\d{2}", record["line_usd"]), record
        assert re.fullmatch(r"[1-9]\d*", record["qty"]), record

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

    # Reconciled uniform US-retail pricing ($20.00 C001, $10.60 WS-25514) and upstream J1/J2 layout
    assert Decimal(by_id["SO101-ACT-01"]["unit_usd"]) == Decimal("20.00")
    assert "Leader J2" in by_id["SO101-ACT-01"]["item"]
    assert "Leader J1 + J3" in by_id["SO101-ACT-02"]["item"]
    assert by_id["SO101-ELC-01"]["part_number"] == "WS-25514"
    assert Decimal(by_id["SO101-ELC-01"]["unit_usd"]) == Decimal("10.60")

    assert official_total == Decimal("303.18")
    assert filament_total == Decimal("15.00")
    assert vision_total == Decimal("30.00")
    assert grand_total == Decimal("348.18")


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
# Canonical 12-joint JointSpec table tests (upstream lerobot so101.mdx)
# ---------------------------------------------------------------------------


def test_canonical_joints_table_matches_upstream_so101() -> None:
    joints = vs.CANONICAL_JOINTS
    assert len(joints) == 12

    follower = [j for j in joints if j.arm == "follower"]
    leader = [j for j in joints if j.arm == "leader"]
    assert len(follower) == 6
    assert len(leader) == 6

    assert [j.joint_idx for j in follower] == [1, 2, 3, 4, 5, 6]
    assert [j.servo_id for j in follower] == [1, 2, 3, 4, 5, 6]
    assert all(j.required_variant == "C001" and j.gear_ratio == "1/345" for j in follower)

    # Upstream so101.mdx: leader J1 (shoulder_pan) = 1/191 C044, J2 (shoulder_lift) = 1/345 C001,
    # J3 (elbow_flex) = 1/191 C044, J4-J6 = 1/147 C046.
    assert [j.joint_idx for j in leader] == [1, 2, 3, 4, 5, 6]
    assert [j.servo_id for j in leader] == [1, 2, 3, 4, 5, 6]
    assert [j.required_variant for j in leader] == ["C044", "C001", "C044", "C046", "C046", "C046"]
    assert [j.gear_ratio for j in leader] == ["1/191", "1/345", "1/191", "1/147", "1/147", "1/147"]

    assert all(j.nominal_voltage_v == 7.4 for j in joints)
    assert Counter(j.required_variant for j in joints) == {"C001": 7, "C044": 2, "C046": 3}

    assert leader[0].seeed_sku == "101090141"
    assert leader[1].seeed_sku is None
    assert leader[2].seeed_sku == "101090141"
    for j in leader[3:6]:
        assert j.seeed_sku == "101090142"


# ---------------------------------------------------------------------------
# Trap rejection tests (B-1, B-2, F2, M-9, L-9)
# ---------------------------------------------------------------------------


def _valid_manifest() -> dict[str, Any]:
    return vs.build_sample_manifest()


def test_valid_canonical_manifest_passes() -> None:
    report = vs.validate_manifest(_valid_manifest())
    assert report.ok, report.issues
    assert report.issues == []


def test_rejects_swapped_leader_j1_j2_trap() -> None:
    """Reject the common J1/J2 swap (C001 on J1 pan, C044 on J2 lift) against upstream so101.mdx."""
    manifest = _valid_manifest()
    manifest.pop("counts", None)
    # Leader J1 is index 6, Leader J2 is index 7
    manifest["servos"][6]["variant"] = "C001"
    manifest["servos"][6]["gear_ratio"] = "1/345"
    manifest["servos"][7]["variant"] = "C044"
    manifest["servos"][7]["gear_ratio"] = "1/191"

    report = vs.validate_manifest(manifest)
    assert not report.ok
    by_loc = {(i.location, i.code) for i in report.issues}
    assert ("leader.J1 (shoulder_pan)", "WRONG_JOINT_VARIANT") in by_loc
    assert ("leader.J1 (shoulder_pan)", "WRONG_GEAR_RATIO") in by_loc
    assert ("leader.J2 (shoulder_lift)", "WRONG_JOINT_VARIANT") in by_loc
    assert ("leader.J2 (shoulder_lift)", "WRONG_GEAR_RATIO") in by_loc


@pytest.mark.parametrize(
    "bad_variant",
    [
        "C047",
        "STS3215-C047",
        "st3215-c047",
        "12V STS3215",
        "STS3215-C001 (12 V)",
        "STS3215-C001 12.0V",
        "STS3215-C047 (Seeed 101090141)",
    ],
)
def test_rejects_12v_c047_and_spaced_12v_in_joint_manifest(bad_variant: str) -> None:
    manifest = _valid_manifest()
    manifest["servos"][0]["variant"] = bad_variant
    manifest.pop("counts", None)
    report = vs.validate_manifest(manifest)
    assert not report.ok
    codes = {i.code for i in report.issues}
    assert "FORBIDDEN_12V_C047" in codes


@pytest.mark.parametrize(
    "ambiguous",
    [
        "STS3215 C001/C044/C046",
        "STS3215-C001 / STS3215-C044",
    ],
)
def test_rejects_ambiguous_multi_variant_titles(ambiguous: str) -> None:
    manifest = _valid_manifest()
    manifest["servos"][0]["variant"] = ambiguous
    manifest.pop("counts", None)
    report = vs.validate_manifest(manifest)
    assert not report.ok
    codes = {i.code for i in report.issues}
    assert "UNSPECIFIED_VARIANT_TRAP" in codes


def test_rejects_sku_variant_conflict() -> None:
    manifest = _valid_manifest()
    manifest["servos"][0]["variant"] = "C001 (Seeed 101090141)"
    manifest.pop("counts", None)
    report = vs.validate_manifest(manifest)
    assert not report.ok
    codes = {i.code for i in report.issues}
    assert "SKU_VARIANT_CONFLICT" in codes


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
        (6, "C001", "1/345"),  # leader J1 expects C044 (1/191)
        (7, "C044", "1/191"),  # leader J2 expects C001 (1/345)
        (8, "C046", "1/147"),  # leader J3 expects C044 (1/191)
        (9, "C001", "1/345"),  # leader J4 expects C046 (1/147)
        (10, "C044", "1/191"),  # leader J5 expects C046 (1/147)
        (11, "C001", "1/345"),  # leader J6 expects C046 (1/147)
        (2, "C044", "1/191"),  # follower J3 expects C001 (1/345)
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


def test_rejects_12v_voltage_on_servo_or_psu_and_missing_psu_voltage() -> None:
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

    # M-9: omitted psu_voltage_v must FAIL, never default to 5.0 V
    m4 = _valid_manifest()
    m4.pop("psu_voltage_v")
    r4 = vs.validate_manifest(m4)
    assert not r4.ok
    assert any(i.code == "MISSING_PSU_VOLTAGE" for i in r4.issues)


def test_manifest_usb_camera_string_no_sets_summary_false() -> None:
    manifest = _valid_manifest()
    manifest["usb_camera"] = "no"
    report = vs.validate_manifest(manifest)
    assert not report.ok
    assert any(i.code == "MISSING_CAMERA" for i in report.issues)
    assert report.summary["usb_camera"] is False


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
# Adversarial --bom CSV hardening tests (B-2, F2, M-8, L-9)
# ---------------------------------------------------------------------------


def test_bom_rejects_c047_with_seeed_sku_and_12v_in_item(tmp_path: Path) -> None:
    # B5: C047 paired with Seeed SKU 101090141 must FAIL with FORBIDDEN_12V_C047
    rows = _load_repo_bom_rows()
    rows[1][3] = "STS3215-C047 (Seeed 101090141)"
    p1 = _write_bom_csv(tmp_path / "b5.csv", rows)
    r1 = vs.validate_bom_csv(p1)
    assert not r1.ok
    assert any(i.code == "FORBIDDEN_12V_C047" for i in r1.issues)

    # B3: C001 part_number with 12V in item text must FAIL with FORBIDDEN_12V_C047
    rows2 = _load_repo_bom_rows()
    rows2[0][2] = "Feetech STS3215-C001 Smart Bus Servo (12 V, 1/345)"
    p2 = _write_bom_csv(tmp_path / "b3.csv", rows2)
    r2 = vs.validate_bom_csv(p2)
    assert not r2.ok
    assert any(i.code == "FORBIDDEN_12V_C047" for i in r2.issues)

    # B6: SKU and C-code conflict (C001 + Seeed 101090141) must FAIL
    rows3 = _load_repo_bom_rows()
    rows3[1][3] = "C001 (Seeed 101090141)"
    p3 = _write_bom_csv(tmp_path / "b6.csv", rows3)
    r3 = vs.validate_bom_csv(p3)
    assert not r3.ok
    assert any(i.code == "SKU_VARIANT_CONFLICT" for i in r3.issues)

    # Multi-variant Amazon listing must FAIL
    rows4 = _load_repo_bom_rows()
    rows4[0][3] = "STS3215 C001/C044/C046"
    p4 = _write_bom_csv(tmp_path / "multi.csv", rows4)
    r4 = vs.validate_bom_csv(p4)
    assert not r4.ok
    assert any(i.code == "UNSPECIFIED_VARIANT_TRAP" for i in r4.issues)


@pytest.mark.parametrize(
    ("psu_item", "psu_part", "expected_code"),
    [
        ("12 V 5A DC Power Supply", "PSU-12V-5A", "WRONG_PSU_VOLTAGE"),
        ("12 V 5A DC Power Supply", "PSU-5A", "WRONG_PSU_VOLTAGE"),
        ("24V 5A DC Power Supply", "PSU-24V-5A", "WRONG_PSU_VOLTAGE"),
        ("9V 5A DC Power Supply", "PSU-9V-5A", "WRONG_PSU_VOLTAGE"),
        ("DC Power Supply 5A Barrel", "PSU-5A-5521", "MISSING_PSU_VOLTAGE"),
    ],
)
def test_bom_rejects_bad_or_missing_psu_voltage(
    tmp_path: Path,
    psu_item: str,
    psu_part: str,
    expected_code: str,
) -> None:
    rows = _load_repo_bom_rows()
    rows[4][2] = psu_item
    rows[4][3] = psu_part
    bom = _write_bom_csv(tmp_path / "psu.csv", rows)
    report = vs.validate_bom_csv(bom)
    assert not report.ok
    assert any(i.code == expected_code for i in report.issues)


def test_bom_allows_5v_psu_with_not_12v_reminder(tmp_path: Path) -> None:
    rows = _load_repo_bom_rows()
    rows[4][2] = "5V 5A DC Power Supply (NOT 12V)"
    rows[4][3] = "PSU-5V-5A-5521"
    bom = _write_bom_csv(tmp_path / "psu_not12.csv", rows)
    report = vs.validate_bom_csv(bom)
    assert report.ok, report.issues


def test_bom_rejects_fractional_zero_and_netting_negative_quantities(tmp_path: Path) -> None:
    # Fractional qty 7.9
    rows_frac = _load_repo_bom_rows()
    rows_frac[0][4] = "7.9"
    r_frac = vs.validate_bom_csv(_write_bom_csv(tmp_path / "frac.csv", rows_frac))
    assert not r_frac.ok
    assert any(i.code == "INVALID_COUNT" for i in r_frac.issues)

    # Zero qty on a row
    rows_zero = _load_repo_bom_rows()
    rows_zero[5][4] = "0"
    r_zero = vs.validate_bom_csv(_write_bom_csv(tmp_path / "zero.csv", rows_zero))
    assert not r_zero.ok
    assert any(i.code == "INVALID_COUNT" for i in r_zero.issues)

    # Negative qty netting out positive (+14 and -7 netting to 7)
    rows_net = _load_repo_bom_rows()
    rows_net[0][4] = "14"
    neg_row = list(rows_net[0])
    neg_row[0] = "SO101-ACT-01-NEG"
    neg_row[4] = "-7"
    rows_net.insert(1, neg_row)
    r_net = vs.validate_bom_csv(_write_bom_csv(tmp_path / "net.csv", rows_net))
    assert not r_net.ok
    assert any(i.code == "INVALID_COUNT" for i in r_net.issues)


def test_bom_rejects_renamed_csv_header(tmp_path: Path) -> None:
    bad_headers = list(EXPECTED_BOM_HEADERS)
    bad_headers[4] = "quantity"
    rows = _load_repo_bom_rows()
    bom = _write_bom_csv(tmp_path / "bad_hdr.csv", rows, headers=bad_headers)
    report = vs.validate_bom_csv(bom)
    assert not report.ok
    assert any(i.code == "INVALID_BOM_HEADER" for i in report.issues)


# ---------------------------------------------------------------------------
# CLI subprocess tests (--checklist, --json, --manifest, --counts, --bom, M-8, L-9)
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
    assert "L-ID1-PAN-C044" in res_check.stdout
    assert "L-ID2-LIFT-C001" in res_check.stdout
    assert "L-ID3-ELB-C044" in res_check.stdout
    assert "L-ID6-GRIP-C046" in res_check.stdout
    assert "101090141" in res_check.stdout
    assert "101090142" in res_check.stdout

    # L-9(d): --checklist --json includes checklist text inside JSON
    res_check_json = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--checklist", "--json"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_check_json.returncode == 0
    cj_payload = _strict_json_loads(res_check_json.stdout)
    assert "checklist" in cj_payload
    assert "L-ID2-LIFT-C001" in cj_payload["checklist"]

    res_json = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--json"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_json.returncode == 0
    payload = _strict_json_loads(res_json.stdout)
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
    assert _strict_json_loads(res_ok.stdout)["validation"]["ok"] is True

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
    bad_payload = _strict_json_loads(res_bad.stdout)
    assert bad_payload["validation"]["ok"] is False
    assert any(i["code"] == "FORBIDDEN_12V_C047" for i in bad_payload["validation"]["issues"])

    # Inline --counts CLI mode (RB-OPUS-23: explicit --psu-voltage 5.0 required)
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
            "--psu-voltage",
            "5.0",
            "--camera",
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_counts_ok.returncode == 0, res_counts_ok.stdout + res_counts_ok.stderr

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
            "--psu-voltage",
            "5.0",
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
    assert "bus IDs" in res_bom.stdout and "checked via --manifest" in res_bom.stdout


def test_cli_edge_cases_exit_2_without_traceback(tmp_path: Path) -> None:
    # B7/B8: qty inf and nan must exit 2 without traceback
    for bad_qty in ("inf", "nan"):
        rows = _load_repo_bom_rows()
        rows[0][4] = bad_qty
        bom = _write_bom_csv(tmp_path / f"qty_{bad_qty}.csv", rows)
        res = subprocess.run(
            [sys.executable, str(VERIFY_SERVOS_PATH), "--bom", str(bom)],
            check=False,
            capture_output=True,
            text=True,
        )
        assert res.returncode == 2
        assert "Traceback" not in res.stderr

    # B13: oversized CSV field (>131072 bytes) must exit 2 without traceback
    rows_big = _load_repo_bom_rows()
    rows_big[0][2] = "A" * 200_000
    bom_big = _write_bom_csv(tmp_path / "big.csv", rows_big)
    res_big = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--bom", str(bom_big)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_big.returncode == 2
    assert "Traceback" not in res_big.stderr

    # M2: UTF-16 manifest must exit 2 without traceback
    utf16_path = tmp_path / "utf16.json"
    utf16_path.write_bytes(json.dumps(_valid_manifest()).encode("utf-16"))
    res_u16 = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(utf16_path)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_u16.returncode == 2
    assert "Traceback" not in res_u16.stderr

    # M3: deeply nested JSON manifest must exit 2 without traceback
    nested_path = tmp_path / "nested.json"
    nested_path.write_text('{"a":' * 60_000 + "1" + "}" * 60_000, encoding="utf-8")
    res_nested = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(nested_path)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_nested.returncode == 2
    assert "Traceback" not in res_nested.stderr

    # L-9(b): duplicate --counts keys exit 2
    res_dup = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--counts", "C001=5,C001=7,C044=2,C046=3"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_dup.returncode == 2

    # L-9(c): mutually exclusive input modes exit 2
    res_mutex = subprocess.run(
        [
            sys.executable,
            str(VERIFY_SERVOS_PATH),
            "--bom",
            str(BOM_PATH),
            "--counts",
            "C047=12",
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_mutex.returncode == 2

    # Non-finite JSON manifest (NaN / Infinity) must exit 2 cleanly in text and --json modes
    for token in ("NaN", "Infinity"):
        nan_manifest = tmp_path / f"manifest_{token}.json"
        nan_manifest.write_text(
            json.dumps(_valid_manifest()).replace("5.0", token, 1), encoding="utf-8"
        )
        for extra_flags in ([], ["--json"]):
            res_nan = subprocess.run(
                [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(nan_manifest), *extra_flags],
                check=False,
                capture_output=True,
                text=True,
            )
            assert res_nan.returncode == 2, (token, extra_flags)
            assert "Traceback" not in res_nan.stderr

    # Non-finite --psu-voltage CLI argument exits 2 cleanly
    res_bad_v = subprocess.run(
        [
            sys.executable,
            str(VERIFY_SERVOS_PATH),
            "--counts",
            "C001=7,C044=2,C046=3",
            "--psu-voltage",
            "nan",
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_bad_v.returncode == 2
    assert "Traceback" not in res_bad_v.stderr

    # Expanded 12 V spellings (12VDC, 12-V, 12volt, 12 volts) caught on manifest & BOM
    for spelling in ("12VDC", "12 VDC", "12-V", "12volt", "12 volts", "DC 12V"):
        assert vs.normalize_variant(f"STS3215 {spelling}") == "C047", spelling
    assert vs.normalize_variant("STS3215-C001 NOT 12VDC") == "C001"
    assert vs.normalize_variant("STS3215-C001 NEVER 12 volts") == "C001"

    rows_12vdc = _load_repo_bom_rows()
    for row in rows_12vdc:
        if row[1] == "power":
            row[2] = "12VDC 5A Power Supply"
            row[3] = "PSU-12VDC-5A"
    bom_12vdc = _write_bom_csv(tmp_path / "bom_12vdc.csv", rows_12vdc)
    res_12vdc = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--bom", str(bom_12vdc)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_12vdc.returncode == 1
    assert "WRONG_PSU_VOLTAGE" in res_12vdc.stdout


# ---------------------------------------------------------------------------
# Shell script syntax, CLT stub resilience, and Python 3.12 / Hub checks
# ---------------------------------------------------------------------------


def test_setup_lerobot_mac_script_syntax_and_readonly_modes(tmp_path: Path) -> None:
    assert SETUP_SCRIPT_PATH.is_file()
    res_syntax = subprocess.run(
        ["bash", "-n", str(SETUP_SCRIPT_PATH)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_syntax.returncode == 0, res_syntax.stderr

    # Controlled Python 3.12+ shim so --check-env PASS works on Python 3.11-3.14 CI runners
    py312_bin = tmp_path / "py312_bin"
    py312_bin.mkdir()
    py312_shim = py312_bin / "python3"
    py312_shim.write_text(
        '#!/usr/bin/env bash\nif [[ "$*" == *"SystemExit"* ]]; then exit 0; else echo "3.12.9"; fi\n',
        encoding="utf-8",
    )
    py312_shim.chmod(py312_shim.stat().st_mode | stat.S_IXUSR)
    env_312 = dict(os.environ)
    env_312["PATH"] = f"{py312_bin}:{env_312.get('PATH', '')}"
    res_check = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--check-env"],
        check=False,
        capture_output=True,
        text=True,
        env=env_312,
    )
    assert res_check.returncode == 0, res_check.stderr + res_check.stdout
    assert "Read-only check complete" in res_check.stdout
    assert "Python >= 3.12" in res_check.stdout

    # Controlled Python 3.11 shim must warn and exit 1 cleanly
    py311_bin = tmp_path / "py311_bin"
    py311_bin.mkdir()
    py311_shim = py311_bin / "python3"
    py311_shim.write_text(
        '#!/usr/bin/env bash\nif [[ "$*" == *"SystemExit"* ]]; then exit 1; else echo "3.11.15"; fi\n',
        encoding="utf-8",
    )
    py311_shim.chmod(py311_shim.stat().st_mode | stat.S_IXUSR)
    env_311 = dict(os.environ)
    env_311["PATH"] = f"{py311_bin}:{env_311.get('PATH', '')}"
    res_311 = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--check-env"],
        check=False,
        capture_output=True,
        text=True,
        env=env_311,
    )
    assert res_311.returncode == 1
    assert "[WARN]" in res_311.stdout
    assert "Read-only check complete" in res_311.stdout

    res_cmds = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--commands"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_cmds.returncode == 0, res_cmds.stderr
    for token in (
        "--python 3.12",
        "lerobot-find-port",
        "lerobot-setup-motors",
        "lerobot-calibrate",
        "lerobot-teleoperate",
        "hf auth login",
        "--dataset.push_to_hub=false",
        "lerobot-record",
        "lerobot-train",
        "--policy.type=act",
        "--policy.repo_id=",
        "--policy.push_to_hub=false",
    ):
        assert token in res_cmds.stdout, f"Missing {token!r} in --commands output"

    script_text = SETUP_SCRIPT_PATH.read_text(encoding="utf-8")
    assert "uv venv --allow-existing --python 3.12" in script_text
    assert "3.11" not in script_text
    assert script_text.index("xcode-select -p") < script_text.index("py_ver=")

    # Conflicting mode flags exit 2
    res_conflict = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--check-env", "--install"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_conflict.returncode == 2

    # Simulated macOS CLT stub python3 failing must NOT crash --check-env mid-output (F6)
    fake_bin = tmp_path / "fake_bin"
    fake_bin.mkdir()
    stub_py = fake_bin / "python3"
    stub_py.write_text("#!/usr/bin/env bash\nexit 1\n", encoding="utf-8")
    stub_py.chmod(stub_py.stat().st_mode | stat.S_IXUSR)
    env = dict(os.environ)
    env["PATH"] = f"{fake_bin}:{env.get('PATH', '')}"
    res_stub = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--check-env"],
        check=False,
        capture_output=True,
        text=True,
        env=env,
    )
    assert "Read-only check complete" in res_stub.stdout
    assert "[WARN]" in res_stub.stdout
    assert res_stub.returncode == 1


# ---------------------------------------------------------------------------
# Package export check (F7) & docs / path hygiene checks
# ---------------------------------------------------------------------------


def test_tools_init_reexports_load_cleanly() -> None:
    pkg_name = "_so101_tools_pkg_test"
    sub_name = f"{pkg_name}.verify_servos"
    try:
        sub_spec = importlib.util.spec_from_file_location(sub_name, VERIFY_SERVOS_PATH)
        assert sub_spec is not None and sub_spec.loader is not None
        sub_mod = importlib.util.module_from_spec(sub_spec)
        sys.modules[sub_name] = sub_mod
        sub_spec.loader.exec_module(sub_mod)

        pkg_spec = importlib.util.spec_from_file_location(
            pkg_name,
            TOOLS_INIT_PATH,
            submodule_search_locations=[str(TOOLS_INIT_PATH.parent)],
        )
        assert pkg_spec is not None and pkg_spec.loader is not None
        pkg_mod = importlib.util.module_from_spec(pkg_spec)
        sys.modules[pkg_name] = pkg_mod
        pkg_spec.loader.exec_module(pkg_mod)

        for name in pkg_mod.__all__:
            assert hasattr(pkg_mod, name), f"Missing export {name}"
    finally:
        sys.modules.pop(pkg_name, None)
        sys.modules.pop(sub_name, None)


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
        "303.18",
        "348.18",
        "so101.mdx",
        "3.12",
        "hf auth login",
        "--policy.repo_id=",
        "--dataset.push_to_hub=false",
        "WowRobo",
        "24.700 mm",
        "STL/Gauges/",
        "Owen Hall",
        "Dec 17",
        "ACT",
    ):
        assert required_token in build_md, f"Missing {required_token!r} in SO101-BUILD.md"

    assert "chess-playing" not in build_md

    for required_print_token in (
        "24.700 mm",
        "STL/Gauges/",
        "Gauge_0.STL",
        "Gauge_tight_1.STL",
        "PLA+",
        "0.4 mm",
        "0.20 mm",
        "15%",
    ):
        assert required_print_token in printing_md, (
            f"Missing {required_print_token!r} in PRINTING.md"
        )

    # Zero personal/local paths anywhere under builds/so-101/
    forbidden_tokens = (
        "/" + "Users/",
        "/" + "home/",
        "C:\\" + "Users",
        "." + "t3/",
        "tar" + "ush",
    )
    for file_path in SO101_DIR.rglob("*"):
        if file_path.is_file() and "__pycache__" not in file_path.parts:
            content = file_path.read_text(encoding="utf-8")
            for token in forbidden_tokens:
                assert token not in content, f"Forbidden local token {token!r} in {file_path}"


def test_r3_counts_psu_gate_bom_hardening_manifest_edges_and_lerobot_ref(tmp_path: Path) -> None:
    # RB-OPUS-23: --counts omitting --psu-voltage MUST FAIL with MISSING_PSU_VOLTAGE (never assume 5 V)
    res_missing_v = subprocess.run(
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
    assert res_missing_v.returncode == 1
    assert "MISSING_PSU_VOLTAGE" in res_missing_v.stdout

    # RB-OPUS-23: counts-only flags combined with --manifest or --bom must exit 2
    valid_path = tmp_path / "valid_r3.json"
    valid_path.write_text(json.dumps(_valid_manifest()), encoding="utf-8")
    for bad_combo in (
        ["--manifest", str(valid_path), "--psu-voltage", "12"],
        ["--bom", str(BOM_PATH), "--psu-voltage", "12"],
        ["--bom", str(BOM_PATH), "--driver-boards", "2"],
        ["--manifest", str(valid_path), "--camera"],
    ):
        res_combo = subprocess.run(
            [sys.executable, str(VERIFY_SERVOS_PATH), *bad_combo],
            check=False,
            capture_output=True,
            text=True,
        )
        assert res_combo.returncode == 2, bad_combo

    # RB-OPUS-23: SO101-BUILD.md checkout command must explicitly pass --psu-voltage 5.0
    build_md = BUILD_MD_PATH.read_text(encoding="utf-8")
    assert "--counts C001=7,C044=2,C046=3 --driver-boards 2 --power-supplies 2 --psu-voltage 5.0" in build_md

    # NEON-5 / CARBON-1: non-12V wrong servo voltages (24V, 6V) caught in --bom mode
    for bad_servo_v in ("24V", "6V"):
        rows_v = _load_repo_bom_rows()
        rows_v[0][2] = rows_v[0][2].replace("7.4V", bad_servo_v)
        bom_v = _write_bom_csv(tmp_path / f"bom_{bad_servo_v}.csv", rows_v)
        rep_v = vs.validate_bom_csv(bom_v)
        assert not rep_v.ok, bad_servo_v
        assert any(i.code == "WRONG_SERVO_VOLTAGE" for i in rep_v.issues), (bad_servo_v, rep_v.issues)

    # CARBON-1 / RB-OPUS-29: electronics "servo extension cable" must NOT count as a driver board
    rows_cab = _load_repo_bom_rows()
    for row in rows_cab:
        if row[3] == "WS-25514":
            row[4] = "1"
            row[6] = "10.60"
    rows_cab.append(
        [
            "SO101-ELEC-CABLE",
            "electronics",
            "3-Pin Servo Bus Extension Cable Pack 20cm",
            "EXT-3PIN-20",
            "1",
            "4.00",
            "4.00",
            "US Retail",
            "https://www.amazon.com/s?k=servo+extension+cable",
            "3",
            "not_ordered",
            "",
            "Check polarity",
        ]
    )
    bom_cab = _write_bom_csv(tmp_path / "one_board_cable.csv", rows_cab)
    rep_cab = vs.validate_bom_csv(bom_cab)
    assert not rep_cab.ok
    assert any(i.code == "MISSING_DRIVER_BOARD" for i in rep_cab.issues), rep_cab.issues

    # RB-OPUS-29: 5V 1A phone charger brick fails INSUFFICIENT_PSU_CURRENT
    rows_1a = _load_repo_bom_rows()
    for row in rows_1a:
        if row[1] == "power":
            row[2] = "5V 1A USB phone charger brick"
            row[3] = "PSU-5V-1A"
    bom_1a = _write_bom_csv(tmp_path / "psu_1a.csv", rows_1a)
    rep_1a = vs.validate_bom_csv(bom_1a)
    assert not rep_1a.ok
    assert any(i.code == "INSUFFICIENT_PSU_CURRENT" for i in rep_1a.issues), rep_1a.issues

    # NEON-5 / CARBON-1: UTF-8-SIG (\ufeff BOM) CSV accepted cleanly
    sig_csv = tmp_path / "utf8_sig.csv"
    sig_csv.write_text("\ufeff" + BOM_PATH.read_text(encoding="utf-8"), encoding="utf-8")
    rep_sig = vs.validate_bom_csv(sig_csv)
    assert rep_sig.ok, rep_sig.issues

    # NEON-5 / RB-OPUS-28: alias duplicate in --counts rejected with exit 2
    res_alias = subprocess.run(
        [
            sys.executable,
            str(VERIFY_SERVOS_PATH),
            "--counts",
            "STS3215-C001=4,C001=3,C044=2,C046=3",
            "--psu-voltage",
            "5.0",
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_alias.returncode == 2
    assert "duplicate" in res_alias.stderr.lower()

    # RB-OPUS-28: overflowed JSON float literal (1e400 -> inf) rejected in BOTH text and --json modes
    for field_name, bad_fragment in (
        ("rev_inf", '"revision": [1e400]'),
        ("boards_inf", '"driver_boards": 1e400'),
    ):
        raw_json = json.dumps(_valid_manifest())
        if field_name == "rev_inf":
            mutated = raw_json.replace('"revision": "SO-101"', bad_fragment, 1)
        else:
            mutated = raw_json.replace('"driver_boards": 2', bad_fragment, 1)
        inf_path = tmp_path / f"{field_name}.json"
        inf_path.write_text(mutated, encoding="utf-8")
        for extra in ([], ["--json"]):
            res_inf = subprocess.run(
                [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(inf_path), *extra],
                check=False,
                capture_output=True,
                text=True,
            )
            assert res_inf.returncode == 2, (field_name, extra, res_inf.stdout, res_inf.stderr)
            assert "Traceback" not in res_inf.stderr

    # RB-OPUS-28: 4300-digit integer count (parsed by json.loads) returns rc 1 cleanly without
    # int->str ValueError traceback; >4300-digit literal rejected cleanly at load with rc 2.
    huge_int_path = tmp_path / "huge_int.json"
    huge_int_path.write_text(
        json.dumps(_valid_manifest()).replace('"driver_boards": 2', f'"driver_boards": {"9" * 4300}', 1),
        encoding="utf-8",
    )
    for extra in ([], ["--json"]):
        res_huge = subprocess.run(
            [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(huge_int_path), *extra],
            check=False,
            capture_output=True,
            text=True,
        )
        assert res_huge.returncode == 1
        assert "Traceback" not in res_huge.stderr
        assert "MISSING_DRIVER_BOARD" in res_huge.stdout
        if extra:
            _strict_json_loads(res_huge.stdout)

    huge_counts_path = tmp_path / "huge_counts_sum.json"
    huge_counts_path.write_text(
        json.dumps(_valid_manifest()).replace(
            '"C001": 7, "C044": 2',
            f'"C001": {"9" * 4300}, "C044": {"9" * 4300}',
            1,
        ),
        encoding="utf-8",
    )
    for extra in ([], ["--json"]):
        res_huge_counts = subprocess.run(
            [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(huge_counts_path), *extra],
            check=False,
            capture_output=True,
            text=True,
        )
        assert res_huge_counts.returncode == 1
        assert "Traceback" not in res_huge_counts.stderr
        assert "INVALID_COUNT" in res_huge_counts.stdout
        if extra:
            _strict_json_loads(res_huge_counts.stdout)

    over_limit_path = tmp_path / "huge_int_4400.json"
    over_limit_path.write_text(
        json.dumps(_valid_manifest()).replace('"driver_boards": 2', f'"driver_boards": {"9" * 4400}', 1),
        encoding="utf-8",
    )
    res_over = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(over_limit_path)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_over.returncode == 2
    assert "Traceback" not in res_over.stderr

    # RB-OPUS-38: stat() rejects oversized sparse manifest (>10 MiB) before reading file body
    sparse_path = tmp_path / "sparse_big.json"
    with sparse_path.open("wb") as handle:
        handle.truncate(12 * 1024 * 1024)
    res_sparse = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(sparse_path)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_sparse.returncode == 2
    assert "Traceback" not in res_sparse.stderr
    assert "exceeds maximum" in res_sparse.stderr.lower()

    # RB-OPUS-33 & RB-OPUS-38 & R3-NEON-3: setup_lerobot_mac.sh LEROBOT_REF pinning (zsh-safe --branch=...)
    res_cmds = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--commands"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_cmds.returncode == 0
    assert 'LEROBOT_REF:+--branch="$LEROBOT_REF"' in res_cmds.stdout
    assert 'LEROBOT_REF:+--branch "$LEROBOT_REF"' not in res_cmds.stdout

    script_text = SETUP_SCRIPT_PATH.read_text(encoding="utf-8")
    assert 'git -C "${LEROBOT_DIR}" fetch --tags' in script_text
    assert 'git -C "${LEROBOT_DIR}" checkout "${LEROBOT_REF}"' in script_text

    res_flag_echo = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--check-env", "--commands"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_flag_echo.returncode == 2
    assert "--check-env" in res_flag_echo.stderr
    assert "(--check and" not in res_flag_echo.stderr


def test_r4_setup_script_zsh_clone_default_pin_and_strict_mode(tmp_path: Path) -> None:
    # RB-OPUS-R3-15(c): set -euo pipefail must stay enabled
    script_text = SETUP_SCRIPT_PATH.read_text(encoding="utf-8")
    assert "\nset -euo pipefail\n" in script_text

    # RB-OPUS-R3-14: default LEROBOT_REF is a non-empty real release tag documented in SO101-BUILD.md
    m = re.search(r'^DEFAULT_LEROBOT_REF="([^"]+)"', script_text, flags=re.MULTILINE)
    assert m is not None
    default_ref = m.group(1)
    assert re.fullmatch(r"v\d+\.\d+\.\d+", default_ref), default_ref
    build_md = BUILD_MD_PATH.read_text(encoding="utf-8")
    assert default_ref in build_md
    assert "LEROBOT_REF=main" in build_md
    assert "LEROBOT_REF=main" in script_text

    # R3-NEON-3: --commands git clone line must execute cleanly in BOTH bash and zsh (when set or empty)
    res_cmds = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--commands"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_cmds.returncode == 0
    clone_line = next(
        line for line in res_cmds.stdout.splitlines() if line.startswith("git clone ")
    )
    assert "--branch=" in clone_line

    # Create a local dummy git repo tagged with default_ref and verify clone_line under bash and zsh
    src_repo = tmp_path / "dummy_lerobot"
    src_repo.mkdir()
    git_env = {
        **os.environ,
        "GIT_AUTHOR_NAME": "Test",
        "GIT_AUTHOR_EMAIL": "test@example.com",
        "GIT_COMMITTER_NAME": "Test",
        "GIT_COMMITTER_EMAIL": "test@example.com",
    }
    subprocess.run(["git", "init", "-b", "main", str(src_repo)], check=True, capture_output=True)
    (src_repo / "README.md").write_text("dummy\n", encoding="utf-8")
    subprocess.run(["git", "-C", str(src_repo), "add", "."], check=True, capture_output=True)
    subprocess.run(
        ["git", "-C", str(src_repo), "commit", "-m", "init"],
        check=True,
        capture_output=True,
        env=git_env,
    )
    subprocess.run(
        ["git", "-C", str(src_repo), "tag", default_ref],
        check=True,
        capture_output=True,
    )
    local_clone_cmd = clone_line.replace(
        "https://github.com/huggingface/lerobot.git", str(src_repo)
    )

    shells = ["bash"]
    if Path("/bin/zsh").exists():
        shells.append("/bin/zsh")
    for shell in shells:
        for idx, ref_val in enumerate((default_ref, "")):
            dest = tmp_path / f"clone_{Path(shell).name}_{idx}"
            cmd_env = {**os.environ, "LEROBOT_REF": ref_val, "LEROBOT_DIR": str(dest)}
            res = subprocess.run(
                [shell, "-c", local_clone_cmd],
                check=False,
                capture_output=True,
                text=True,
                env=cmd_env,
            )
            assert res.returncode == 0, (shell, ref_val, res.stderr)
            assert (dest / "README.md").is_file()


@pytest.mark.parametrize(
    ("extra_row", "expected_code"),
    [
        (
            [
                "SO101-SPR-01",
                "spares",
                "Feetech STS3215-C047 12V Smart Bus Servo (spare)",
                "STS3215-C047",
                "1",
                "20.00",
                "20.00",
                "US Retail",
                "https://www.amazon.com/s?k=STS3215-C047",
                "3",
                "not_ordered",
                "",
                "DO NOT BUY 12V C047",
            ],
            "FORBIDDEN_12V_C047",
        ),
        (
            [
                "SO101-SPR-02",
                "servos",
                "Feetech STS3215-C047 12V Smart Bus Servo (spare)",
                "STS3215-C047",
                "1",
                "20.00",
                "20.00",
                "US Retail",
                "https://www.amazon.com/s?k=STS3215-C047",
                "3",
                "not_ordered",
                "",
                "DO NOT BUY 12V C047",
            ],
            "FORBIDDEN_12V_C047",
        ),
        (
            [
                "SO101-ELC-99",
                "electronics",
                "12V 5A DC power supply 5.5x2.1",
                "PSU-12V-5A",
                "1",
                "12.00",
                "12.00",
                "US Retail",
                "https://www.amazon.com/s?k=12V+5A+power+supply",
                "3",
                "not_ordered",
                "",
                "Wrong voltage brick",
            ],
            "WRONG_PSU_VOLTAGE",
        ),
    ],
)
def test_r4_bom_rejects_miscategorized_servo_and_psu_rows(
    tmp_path: Path, extra_row: list[str], expected_code: str
) -> None:
    # RB-OPUS-R3-3: servos or PSUs placed in spares/servos/electronics must NOT verify clean
    rows = _load_repo_bom_rows() + [extra_row]
    bom = _write_bom_csv(tmp_path / f"{extra_row[0]}.csv", rows)
    report = vs.validate_bom_csv(bom)
    assert not report.ok
    codes = {i.code for i in report.issues}
    assert expected_code in codes, codes
    assert "MISCATEGORIZED_ROW" in codes, codes


def test_r4_variant_text_voltage_and_gear_ratio_contradictions(tmp_path: Path) -> None:
    # RB-OPUS-R3-9: contradictory voltage or gear ratio written inside variant / BOM text must FAIL
    for bad_variant, expected_code in (
        ("STS3215-C001 24V", "WRONG_VOLTAGE"),
        ("STS3215-C001 6V", "WRONG_VOLTAGE"),
        ("STS3215-C044 1/345", "GEAR_RATIO_MISMATCH"),
    ):
        manifest = _valid_manifest()
        manifest.pop("counts", None)
        idx = 6 if "C044" in bad_variant else 0
        manifest["servos"][idx]["variant"] = bad_variant
        manifest["servos"][idx].pop("voltage_v", None)
        manifest["servos"][idx].pop("gear_ratio", None)
        report = vs.validate_manifest(manifest)
        assert not report.ok, (bad_variant, report.issues)
        assert any(i.code == expected_code for i in report.issues), (bad_variant, report.issues)

    # BOM mode: ACT-02 (C044, 1/191) text claiming 1/345 must fail GEAR_RATIO_MISMATCH
    rows = _load_repo_bom_rows()
    rows[1][2] = rows[1][2].replace("1/191", "1/345")
    bom = _write_bom_csv(tmp_path / "bom_bad_ratio.csv", rows)
    report = vs.validate_bom_csv(bom)
    assert not report.ok
    assert any(i.code == "GEAR_RATIO_MISMATCH" for i in report.issues), report.issues


def test_r4_large_int_overflow_in_voltage_and_id_fields_no_traceback(tmp_path: Path) -> None:
    # R3-NEON-5: 350-digit JSON ints in psu_voltage_v, voltage_v, servo_id, joint_idx must not crash
    big_int = "9" * 350
    cases = [
        ("psu_v", '"psu_voltage_v": 5.0', f'"psu_voltage_v": {big_int}', "WRONG_PSU_VOLTAGE"),
        ("servo_v", '"voltage_v": 7.4', f'"voltage_v": {big_int}', "WRONG_VOLTAGE"),
        ("servo_id", '"servo_id": 1', f'"servo_id": {big_int}', "INVALID_SERVO_ID"),
        ("joint_idx", '"joint_idx": 1', f'"joint_idx": {big_int}', "INVALID_ARM_OR_JOINT"),
    ]
    for name, old, new, expected_code in cases:
        raw = json.dumps(_valid_manifest()).replace(old, new, 1)
        path = tmp_path / f"big_{name}.json"
        path.write_text(raw, encoding="utf-8")
        res = subprocess.run(
            [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(path), "--json"],
            check=False,
            capture_output=True,
            text=True,
        )
        assert res.returncode == 1, (name, res.returncode, res.stderr)
        assert "Traceback" not in res.stderr, (name, res.stderr)
        payload = _strict_json_loads(res.stdout)
        assert payload["validation"]["ok"] is False
        assert any(i["code"] == expected_code for i in payload["validation"]["issues"])


def test_r4_tolerance_and_id_mapping_boundaries(tmp_path: Path) -> None:
    # RB-OPUS-R3-15(c): pin PSU current floor (4.5 A), PSU voltage tol (5.4 V), servo voltage tol (7.9 V),
    # and SERVO_ID_JOINT_MISMATCH (swapped joint/ID).
    # 1) 4.5 A PSU in BOM rejected
    rows_45a = _load_repo_bom_rows()
    rows_45a[4][2] = "5V 4.5A DC Power Supply (5.5x2.1mm)"
    rows_45a[4][3] = "PSU-5V-4.5A"
    r_45a = vs.validate_bom_csv(_write_bom_csv(tmp_path / "psu_45a.csv", rows_45a))
    assert not r_45a.ok
    assert any(i.code == "INSUFFICIENT_PSU_CURRENT" for i in r_45a.issues)

    # 2) 5.4 V PSU rejected in BOTH BOM and manifest modes (outside 5.0 +/- 0.25 V)
    rows_54v = _load_repo_bom_rows()
    rows_54v[4][2] = "5.4V 5A DC Power Supply (5.5x2.1mm)"
    rows_54v[4][3] = "PSU-5.4V-5A"
    r_54v_bom = vs.validate_bom_csv(_write_bom_csv(tmp_path / "psu_54v.csv", rows_54v))
    assert not r_54v_bom.ok
    assert any(i.code == "WRONG_PSU_VOLTAGE" for i in r_54v_bom.issues)

    m_54v = _valid_manifest()
    m_54v["psu_voltage_v"] = 5.4
    r_54v_man = vs.validate_manifest(m_54v)
    assert not r_54v_man.ok
    assert any(i.code == "WRONG_PSU_VOLTAGE" for i in r_54v_man.issues)

    # 3) 7.9 V manifest servo voltage rejected (outside 7.4 +/- 0.15 V)
    m_79v = _valid_manifest()
    m_79v.pop("counts", None)
    m_79v["servos"][0]["voltage_v"] = 7.9
    r_79v = vs.validate_manifest(m_79v)
    assert not r_79v.ok
    assert any(i.code == "WRONG_VOLTAGE" for i in r_79v.issues)

    # 4) Swapped bus IDs on follower J1/J2 rejected with SERVO_ID_JOINT_MISMATCH
    m_swap = _valid_manifest()
    m_swap.pop("counts", None)
    m_swap["servos"][0]["servo_id"] = 2
    m_swap["servos"][1]["servo_id"] = 1
    r_swap = vs.validate_manifest(m_swap)
    assert not r_swap.ok
    assert any(i.code == "SERVO_ID_JOINT_MISMATCH" for i in r_swap.issues)


def test_r4_carbon_missing_servo_voltage_and_sample_manifest_exclusivity() -> None:
    # CARBON-R3-4: omitted or null voltage_v on any manifest servo must emit MISSING_SERVO_VOLTAGE
    m_missing = _valid_manifest()
    m_missing.pop("counts", None)
    del m_missing["servos"][0]["voltage_v"]
    m_missing["servos"][1]["voltage_v"] = None
    rep = vs.validate_manifest(m_missing)
    assert not rep.ok
    missing_issues = [i for i in rep.issues if i.code == "MISSING_SERVO_VOLTAGE"]
    assert len(missing_issues) == 2

    # CARBON-R3-4: --sample-manifest must be mutually exclusive with --manifest / --bom / --counts
    for bad_argv in (
        ["--sample-manifest", "--manifest", "/nonexistent/broken.json"],
        ["--sample-manifest", "--bom", "/nonexistent/bom.csv"],
        ["--sample-manifest", "--counts", "C001=7,C044=2,C046=3"],
    ):
        with pytest.raises(SystemExit) as exc:
            vs.main(bad_argv)
        assert exc.value.code == 2, bad_argv


@pytest.mark.parametrize(
    ("row_id", "category", "item", "part_number", "expected_code"),
    [
        (
            "R5-PSU-01",
            "electronics",
            "12V 5A DC power adapter for servo bus",
            "PWR-12V-5A",
            "WRONG_PSU_VOLTAGE",
        ),
        (
            "R5-PSU-02",
            "electronics",
            "Servo Power Adapter 12V 5A (5.5x2.1mm)",
            "ADP-12V5A",
            "WRONG_PSU_VOLTAGE",
        ),
        (
            "R5-PSU-03",
            "electronics",
            "12V 5A servo power supply adapter",
            "PSU-12V",
            "WRONG_PSU_VOLTAGE",
        ),
        (
            "R5-KIT-04",
            "electronics",
            "Feetech STS3215-C047 12V bus servo + URT-1 controller kit",
            "STS3215-C047-KIT",
            "FORBIDDEN_12V_C047",
        ),
        (
            "R5-PSU-05",
            "spares",
            "Mean Well LRS-50-12 switching supply 12V",
            "LRS-50-12",
            "WRONG_PSU_VOLTAGE",
        ),
        (
            "R5-PSU-06",
            "spares",
            "12V DC wall wart (barrel 5.5x2.1)",
            "WW-12V",
            "WRONG_PSU_VOLTAGE",
        ),
    ],
)
def test_r5_bom_closes_all_six_realistic_12v_and_c047_kit_bypasses(
    tmp_path: Path,
    row_id: str,
    category: str,
    item: str,
    part_number: str,
    expected_code: str,
) -> None:
    # RB-OPUS-R4-2: none of the 6 realistic 12 V PSU / C047 kit BOM rows may verify clean
    extra = [
        row_id,
        category,
        item,
        part_number,
        "1",
        "12.00",
        "12.00",
        "US Retail",
        "https://www.amazon.com/s?k=12V+servo",
        "3",
        "not_ordered",
        "",
        "Adversarial test row",
    ]
    bom = _write_bom_csv(tmp_path / f"{row_id}.csv", _load_repo_bom_rows() + [extra])
    res = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--bom", str(bom)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res.returncode == 1, (row_id, res.stdout, res.stderr)
    assert expected_code in res.stdout, (row_id, res.stdout)
    assert "MISCATEGORIZED_ROW" in res.stdout, (row_id, res.stdout)

    # Control: shipped BOM remains valid
    assert vs.validate_bom_csv(BOM_PATH).ok


def test_r5_bom_ac_mains_input_titles_and_gear_ratio_notations(tmp_path: Path) -> None:
    # RB-R4-NEON-5: universal AC 100-240V mains input titles with DC 5V 5A output must PASS
    for good_title in (
        "AC 100-240V to DC 5V 5A Power Supply Adapter (5.5x2.1mm)",
        "100-240V AC input to 5V 5A DC Power Brick",
        "120V AC to 5VDC 5A Power Supply",
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = good_title
        rows[4][3] = "PSU-5V-5A-5521"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "good_ac.csv", rows))
        assert rep.ok, (good_title, rep.issues)

    # AC mains input paired with DC 12V output (or bare 240V DC) must STILL fail WRONG_PSU_VOLTAGE
    for bad_title in (
        "AC 100-240V to DC 12V 5A Power Supply Adapter (5.5x2.1mm)",
        "240V 5A DC Power Supply",
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = bad_title
        rows[4][3] = "PSU-BAD"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "bad_ac.csv", rows))
        assert not rep.ok, bad_title
        assert any(i.code == "WRONG_PSU_VOLTAGE" for i in rep.issues), (bad_title, rep.issues)

    # AC mains input only (missing DC output voltage) fails MISSING_PSU_VOLTAGE
    rows_no_dc = _load_repo_bom_rows()
    rows_no_dc[4][2] = "AC 100-240V 5A Power Supply"
    rows_no_dc[4][3] = "PSU-NODC"
    rep_no_dc = vs.validate_bom_csv(_write_bom_csv(tmp_path / "nodc.csv", rows_no_dc))
    assert not rep_no_dc.ok
    assert any(i.code == "MISSING_PSU_VOLTAGE" for i in rep_no_dc.issues), rep_no_dc.issues

    # RB-OPUS-R4-3: reversed and decimal gear ratio notations on ACT-02 (C044 = 1/191)
    for bad_ratio in ("345:1", "1:345.0", "345.0:1", "1:191.5"):
        rows_r = _load_repo_bom_rows()
        rows_r[1][2] = rows_r[1][2].replace("1/191", bad_ratio)
        rep_r = vs.validate_bom_csv(_write_bom_csv(tmp_path / "bad_ratio.csv", rows_r))
        assert not rep_r.ok, bad_ratio
        assert any(i.code == "GEAR_RATIO_MISMATCH" for i in rep_r.issues), (bad_ratio, rep_r.issues)

    for ok_ratio in ("191:1", "1:191.0", "191.0:1"):
        rows_ok = _load_repo_bom_rows()
        rows_ok[1][2] = rows_ok[1][2].replace("1/191", ok_ratio)
        rep_ok = vs.validate_bom_csv(_write_bom_csv(tmp_path / "ok_ratio.csv", rows_ok))
        assert rep_ok.ok, (ok_ratio, rep_ok.issues)


def test_r5_joint_name_validation_and_lone_surrogate_text_mode(tmp_path: Path) -> None:
    # RB-R4-NEON-2: swapped Leader J1/J2 or Follower J1/J6 joint_name must fail JOINT_NAME_MISMATCH
    m_swap_leader = _valid_manifest()
    m_swap_leader.pop("counts", None)
    m_swap_leader["servos"][6]["joint_name"] = "shoulder_lift"
    m_swap_leader["servos"][7]["joint_name"] = "shoulder_pan"
    rep_l = vs.validate_manifest(m_swap_leader)
    assert not rep_l.ok
    assert sum(1 for i in rep_l.issues if i.code == "JOINT_NAME_MISMATCH") == 2

    m_bad_name = _valid_manifest()
    m_bad_name.pop("counts", None)
    m_bad_name["servos"][0]["joint_name"] = None
    rep_n = vs.validate_manifest(m_bad_name)
    assert not rep_n.ok
    assert any(i.code == "JOINT_NAME_MISMATCH" for i in rep_n.issues)

    # Omitting joint_name altogether remains valid for minimal manifests
    m_min = _valid_manifest()
    m_min.pop("counts", None)
    for s in m_min["servos"]:
        s.pop("joint_name", None)
    assert vs.validate_manifest(m_min).ok

    # RB-OPUS-R4-10 #1: lone surrogate in manifest counts key must not crash text mode with UnicodeEncodeError
    sur_path = tmp_path / "surrogate.json"
    sur_path.write_text(
        '{"revision":"SO-101","driver_boards":2,"power_supplies_5v":2,"psu_voltage_v":5.0,'
        '"usb_camera":true,"counts":{"\\ud800":1,"C001":7,"C044":2,"C046":3}}',
        encoding="utf-8",
    )
    for extra in ([], ["--json"]):
        res = subprocess.run(
            [sys.executable, str(VERIFY_SERVOS_PATH), "--manifest", str(sur_path), *extra],
            check=False,
            capture_output=True,
            text=True,
        )
        assert res.returncode == 1, (extra, res.stdout, res.stderr)
        assert "Traceback" not in res.stderr
        assert "UnicodeEncodeError" not in res.stderr


def test_r5_setup_script_zsh_and_failglob_plus_r4_8_mutants(tmp_path: Path) -> None:
    # RB-R4-NEON-6: --check-env must complete cleanly under macOS zsh and bash -O failglob
    py312_bin = tmp_path / "py312_bin"
    py312_bin.mkdir()
    py312_shim = py312_bin / "python3"
    py312_shim.write_text(
        '#!/usr/bin/env bash\nif [[ "$*" == *"SystemExit"* ]]; then exit 0; else echo "3.12.9"; fi\n',
        encoding="utf-8",
    )
    py312_shim.chmod(py312_shim.stat().st_mode | stat.S_IXUSR)
    env_312 = dict(os.environ)
    env_312["PATH"] = f"{py312_bin}:{env_312.get('PATH', '')}"

    res_fg = subprocess.run(
        ["bash", "-O", "failglob", str(SETUP_SCRIPT_PATH), "--check-env"],
        check=False,
        capture_output=True,
        text=True,
        env=env_312,
    )
    assert res_fg.returncode == 0, res_fg.stderr + res_fg.stdout
    assert "Read-only check complete" in res_fg.stdout

    if Path("/bin/zsh").exists():
        res_zsh = subprocess.run(
            ["/bin/zsh", str(SETUP_SCRIPT_PATH), "--check-env"],
            check=False,
            capture_output=True,
            text=True,
            env=env_312,
        )
        assert res_zsh.returncode == 0, res_zsh.stderr + res_zsh.stdout
        assert "no matches found" not in res_zsh.stderr
        assert "Read-only check complete" in res_zsh.stdout
        # NEON-R5-4 / CARBON-R5-7 / OPUS-R5-4: zsh FUNCTION_ARGZERO must NOT print function name 'check_env'
        assert "check_env --commands" not in res_zsh.stdout
        assert f"'{SETUP_SCRIPT_PATH} --commands'" in res_zsh.stdout

    # RB-OPUS-R4-8 SO-101 M1/M2/M3: pin v0.5.0 default in BOTH --install and --commands
    res_cmds = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--commands"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert res_cmds.returncode == 0
    assert 'export LEROBOT_REF="${LEROBOT_REF:-v0.5.0}"' in res_cmds.stdout

    # M1 behavioral kill: --install with LEROBOT_REF unset must pass --branch=v0.5.0 to git clone
    fake_bin = tmp_path / "install_shims"
    fake_bin.mkdir()
    git_log = tmp_path / "git_calls.log"
    fake_git = fake_bin / "git"
    fake_git.write_text(
        f'#!/usr/bin/env bash\necho "$*" >> "{git_log}"\n'
        'dest="${@: -1}"\nmkdir -p "${dest}/.git"\n',
        encoding="utf-8",
    )
    fake_git.chmod(fake_git.stat().st_mode | stat.S_IXUSR)
    fake_uv = fake_bin / "uv"
    fake_uv.write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    fake_uv.chmod(fake_uv.stat().st_mode | stat.S_IXUSR)

    install_env = {k: v for k, v in os.environ.items() if k != "LEROBOT_REF"}
    install_env["PATH"] = f"{fake_bin}:{install_env.get('PATH', '')}"
    install_env["LEROBOT_DIR"] = str(tmp_path / "fake_lerobot")
    res_inst = subprocess.run(
        ["bash", str(SETUP_SCRIPT_PATH), "--install"],
        check=False,
        capture_output=True,
        text=True,
        env=install_env,
    )
    assert res_inst.returncode == 0, res_inst.stderr + res_inst.stdout
    assert "--branch=v0.5.0" in git_log.read_text(encoding="utf-8")

    # RB-OPUS-R4-8 SO-101 M4: driver board miscategorized under spares must fail MISCATEGORIZED_ROW
    rows_m4 = _load_repo_bom_rows()
    rows_m4[3][1] = "spares"
    rep_m4 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "m4.csv", rows_m4))
    assert not rep_m4.ok
    assert any(i.code == "MISCATEGORIZED_ROW" for i in rep_m4.issues), rep_m4.issues

    # RB-OPUS-R4-8 SO-101 M5: PSU without keywords (volt+amp fallback only, even on cord-named row) caught
    rows_m5 = _load_repo_bom_rows() + [
        [
            "SO101-M5",
            "spares",
            "Generic 12V 5A Barrel Cord",
            "MOD-12-5",
            "1",
            "8.00",
            "8.00",
            "US Retail",
            "https://example.com/mod",
            "3",
            "not_ordered",
            "",
            "M5 fallback test",
        ]
    ]
    rep_m5 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "m5.csv", rows_m5))
    assert not rep_m5.ok
    m5_codes = {i.code for i in rep_m5.issues}
    assert "MISCATEGORIZED_ROW" in m5_codes and "WRONG_PSU_VOLTAGE" in m5_codes, m5_codes

    # RB-OPUS-R4-8 SO-101 M6: generic 'servo' word fallback without STS3215/C-code caught
    rows_m6 = _load_repo_bom_rows() + [
        [
            "SO101-M6",
            "spares",
            "Generic 7.4V Bus Servo",
            "GEN-SRV-1",
            "1",
            "15.00",
            "15.00",
            "US Retail",
            "https://example.com/srv",
            "3",
            "not_ordered",
            "",
            "M6 fallback test",
        ]
    ]
    rep_m6 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "m6.csv", rows_m6))
    assert not rep_m6.ok
    assert any(i.code == "MISCATEGORIZED_ROW" for i in rep_m6.issues), rep_m6.issues

    # RB-OPUS-R4-8 SO-101 M13: _SERVO_CONTENT_RE match without bare 'servo' word or C-code caught
    rows_m13 = _load_repo_bom_rows() + [
        [
            "SO101-M13",
            "spares",
            "Feetech STS3215 7.4V Rotary Actuator",
            "STS3215",
            "1",
            "20.00",
            "20.00",
            "US Retail",
            "https://example.com/sts",
            "3",
            "not_ordered",
            "",
            "M13 content regex test",
        ]
    ]
    rep_m13 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "m13.csv", rows_m13))
    assert not rep_m13.ok
    assert any(i.code == "MISCATEGORIZED_ROW" for i in rep_m13.issues), rep_m13.issues


def test_r5_carbon_passive_splitter_zero_psu_and_usbc_pd_cable(tmp_path: Path) -> None:
    # CARBON-R4-2: passive 5V 5A barrel splitter under category="power" must NOT count as a 5V PSU
    rows_no_psu = _load_repo_bom_rows()
    for row in rows_no_psu:
        if row[1] == "power":
            row[2] = "DC Barrel Splitter Cable 5V 5A (5.5x2.1mm Y-cord)"
            row[3] = "CABLE-5V-5A"
    rep_no_psu = vs.validate_bom_csv(_write_bom_csv(tmp_path / "no_psu.csv", rows_no_psu))
    assert not rep_no_psu.ok
    assert rep_no_psu.summary["power_supplies_5v"] == 0
    assert any(i.code == "MISSING_POWER_SUPPLY" for i in rep_no_psu.issues), (
        rep_no_psu.issues
    )

    # CARBON-R4-2: 20V 5A 100W PD-rated USB-C data cable under category="wiring" must PASS cleanly
    rows_pd = _load_repo_bom_rows()
    for row in rows_pd:
        if row[0] == "SO101-WIR-01":
            row[2] = "USB-C Data Cable (1 m, 20V 5A 100W PD rated, data-capable)"
    rep_pd = vs.validate_bom_csv(_write_bom_csv(tmp_path / "pd_cable.csv", rows_pd))
    assert rep_pd.ok, rep_pd.issues

    # Guard: a USB-C PD wall charger under wiring MUST still fail as a wrong-voltage miscategorized PSU
    rows_charger = _load_repo_bom_rows()
    for row in rows_charger:
        if row[0] == "SO101-WIR-01":
            row[2] = "USB-C PD 20V 5A 100W Wall Charger"
    rep_charger = vs.validate_bom_csv(_write_bom_csv(tmp_path / "pd_charger.csv", rows_charger))
    assert not rep_charger.ok
    codes = {i.code for i in rep_charger.issues}
    assert "MISCATEGORIZED_ROW" in codes and "WRONG_PSU_VOLTAGE" in codes, codes


def test_r6_usbc_active_power_c920_ac_mains_driver_5v_slash_ratio_and_huge_ints(
    tmp_path: Path,
) -> None:
    # NEON-R5-1 / CARBON-R5-1 / OPUS-R5-1: active USB-C power/trigger/decoy/GaN/buck/powerbank rows MUST fail
    active_power_rows = [
        ("wiring", "USBC-12V-TRIG", "USB-C PD 12V 5A Trigger Cable (5.5x2.1mm barrel)", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW"}),
        ("wiring", "USBC-12V-BUCK", "USB-C 12V 5A DC-DC Buck Converter", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW"}),
        ("wiring", "USBC-TRIG-12V", "USB-C to 5.5x2.1mm 12V 5A PD Trigger Cable", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW"}),
        ("wiring", "USBC-GAN-65W", "65W USB-C PD 20V 3.25A GaN Wall Plug", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW", "INSUFFICIENT_PSU_CURRENT"}),
        ("wiring", "USBC-PBANK-12V", "USB-C PD 12V 5A Power Bank", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW"}),
        ("wiring", "USBC-BUCK-12V", "12V to 5V USB-C Buck Converter", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW"}),
        ("wiring", "USBC-DECOY-12V", "USB C PD decoy 12V output pigtail to DC barrel", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW"}),
        ("wiring", "USBC-GAN-CABLE", "USB-C 65W GaN wall plug 20V 3.25A with USB-C cable", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW"}),
        ("wiring", "USBC-BOOST-12V", "USB-C 5V to 12V Step-Up Boost Regulator", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW"}),
        ("wiring", "USBC-DATA-TRIG", "USB-C PD 12V 5A Trigger Data Cable (5.5x2.1mm)", {"WRONG_PSU_VOLTAGE", "MISCATEGORIZED_ROW"}),
        ("power", "USBC-PBANK-5V3A", "5V 3A USB-C Power Bank", {"INSUFFICIENT_PSU_CURRENT"}),
        ("power", "USBC-TRIG-NOV", "USB-C PD Trigger Cable (5.5x2.1mm)", {"MISSING_PSU_VOLTAGE", "MISSING_PSU_CURRENT"}),
    ]
    for idx, (cat, pn, item, expected_codes) in enumerate(active_power_rows):
        rows = _load_repo_bom_rows() + [
            [
                f"SO101-R6-{idx:02d}",
                cat,
                item,
                pn,
                "1",
                "12.00",
                "12.00",
                "US Retail",
                "https://example.com/p",
                "3",
                "not_ordered",
                "",
                "R6 active power trap",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"active_{idx}.csv", rows))
        assert not rep.ok, (cat, item, rep.issues)
        got = {i.code for i in rep.issues}
        assert expected_codes <= got, (cat, item, expected_codes, got)

    # Passive USB-C data cables under category="wiring" still pass cleanly
    for idx, good_cable in enumerate(
        (
            "USB-C Data Cable (1 m, 20V 5A 100W PD rated, data-capable)",
            "USB-C PD 20V 5A 100W Data Cable",
            "USB-C to USB-C Data-Capable Cable (20V 5A)",
        )
    ):
        rows = _load_repo_bom_rows()
        for row in rows:
            if row[0] == "SO101-WIR-01":
                row[2] = good_cable
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"good_cable_{idx}.csv", rows))
        assert rep.ok, (good_cable, rep.issues)

    # NEON-R5-2: Logitech C920 / C922 / C270 webcams under category="vision" must PASS
    for cam_pn, cam_item in (
        ("LOGI-C920", "Logitech C920 HD Pro Webcam"),
        ("C922", "Logitech C922 Pro Stream Webcam"),
        ("C270", "Logitech C270 HD USB Webcam"),
    ):
        rows = _load_repo_bom_rows()
        for row in rows:
            if row[0] == "SO101-VIS-01":
                row[2] = cam_item
                row[3] = cam_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"cam_{cam_pn}.csv", rows))
        assert rep.ok, (cam_pn, cam_item, rep.issues)

    # Guard: C047 under vision or C920 under actuators MUST still fail
    rows_c047_vis = _load_repo_bom_rows() + [
        ["SO101-BAD-VIS", "vision", "Feetech C047 12V", "C047", "1", "20.00", "20.00", "Shop", "https://example.com", "3", "not_ordered", "", ""]
    ]
    rep_c047_vis = vs.validate_bom_csv(_write_bom_csv(tmp_path / "c047_vis.csv", rows_c047_vis))
    assert not rep_c047_vis.ok
    assert {"MISCATEGORIZED_ROW", "FORBIDDEN_12V_C047"} <= {i.code for i in rep_c047_vis.issues}

    # NEON-R5-2 / OPUS-R5-2: standard universal AC mains input titles + multi-negated voltages PASS
    for idx, good_psu in enumerate(
        (
            "AC 100V-240V to DC 5V 5A Power Supply",
            "5V 5A PSU, input 100V-240V",
            "5V 5A PSU (Input: AC 100V-240V)",
            "5V 5A PSU (Input: 90-264V AC)",
            "5V 5A PSU 110V/220V",
            "5V 5A PSU 110V/220V AC",
            "100-240VAC to DC 5V 5A Power Supply",
            "5V 5A DC Power Supply (NOT 12V or 24V)",
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = good_psu
        rows[4][3] = "PSU-5V-5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"good_psu_{idx}.csv", rows))
        assert rep.ok, (good_psu, rep.issues)

    for idx, bad_psu in enumerate(
        (
            "90-264V AC to 12V 5A Power Supply",
            "AC 100V-240V to DC 12V 5A Power Supply",
            "240V 5A DC Power Supply",
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = bad_psu
        rows[4][3] = "PSU-BAD"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"bad_psu_{idx}.csv", rows))
        assert not rep.ok and any(i.code == "WRONG_PSU_VOLTAGE" for i in rep.issues), (bad_psu, rep.issues)

    # NEON-R5-2: 5V-labeled WS-25514 driver board passes; 12V/5V-5A PSU kits and C047 kits fail
    rows_drv5 = _load_repo_bom_rows()
    rows_drv5[3][2] = "Waveshare Bus Servo Adapter (A) 5V USB-C"
    rep_drv5 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "drv5.csv", rows_drv5))
    assert rep_drv5.ok, rep_drv5.issues

    for idx, bad_drv in enumerate(
        (
            "Waveshare Bus Servo Adapter (A) 12V",
            "Waveshare Bus Servo Adapter (A) + 12V 5A PSU Kit",
            "Waveshare Bus Servo Adapter (A) 5V 5A",
            "Waveshare Bus Servo Adapter (A) + STS3215-C047 Kit",
        )
    ):
        rows_b = _load_repo_bom_rows()
        rows_b[3][2] = bad_drv
        rep_b = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"bad_drv_{idx}.csv", rows_b))
        assert not rep_b.ok, (bad_drv, rep_b.issues)

    # OPUS-R5-3: reversed slash gear ratios (345/1, 191/1, 147/1) match colon equivalents
    for slash_r, colon_r, canonical in (
        ("345/1", "345:1", "1/345"),
        ("191/1", "191:1", "1/191"),
        ("147/1", "147:1", "1/147"),
        ("345.0/1", "345.0:1", "1/345"),
    ):
        assert vs._extract_gear_ratios(slash_r) == vs._extract_gear_ratios(colon_r) == [canonical]
        assert vs.normalize_gear_ratio(slash_r) == vs.normalize_gear_ratio(colon_r) == canonical
    assert vs._extract_gear_ratios("order date 12/1/2025") == []

    issues_slash: list[vs.ValidationIssue] = []
    vs._check_variant_traps(issues_slash, "STS3215-C044 345/1", "test")
    assert any(i.code == "GEAR_RATIO_MISMATCH" for i in issues_slash), issues_slash

    rows_slash = _load_repo_bom_rows()
    rows_slash[1][2] = rows_slash[1][2].replace("1/191", "345/1")
    rep_slash = vs.validate_bom_csv(_write_bom_csv(tmp_path / "slash_ratio.csv", rows_slash))
    assert not rep_slash.ok and any(i.code == "GEAR_RATIO_MISMATCH" for i in rep_slash.issues)

    # NEON-R5-6 / CARBON-R5-6 / OPUS-R11-13: >4300-digit ints use unified _safe_repr without crashing
    huge = 10**5000
    assert vs.normalize_variant(huge).startswith("<INT (")
    assert vs.normalize_gear_ratio(huge).startswith("<int(")
    rep_huge = vs.validate_manifest(
        {
            "revision": huge,
            "driver_boards": huge,
            "power_supplies_5v": huge,
            "psu_voltage_v": huge,
            "counts": {huge: 1},
            "servos": [
                {
                    "arm": huge,
                    "joint_idx": huge,
                    "joint_name": huge,
                    "servo_id": huge,
                    "variant": huge,
                    "gear_ratio": huge,
                    "voltage_v": huge,
                }
            ],
        }
    )
    assert not rep_huge.ok
    assert any(i.code == "INVALID_REVISION" for i in rep_huge.issues)

    rows_huge_qty = _load_repo_bom_rows()
    rows_huge_qty[0][4] = "9" * 5000
    rep_huge_qty = vs.validate_bom_csv(_write_bom_csv(tmp_path / "huge_qty.csv", rows_huge_qty))
    assert not rep_huge_qty.ok
    assert any(i.code == "INVALID_COUNT" for i in rep_huge_qty.issues)


@pytest.mark.parametrize(
    ("item", "expect_wrong_v"),
    [
        ("USB-C to DC5521 12V 5A Data Cable", True),
        ("12V 5A DC5521 Data Cable", True),
        ("12V 5A Data Cable", True),
        ("USB-C PD 12V 5A Active Sink Data Cable", True),
        ("USB C to DC 5521 Power Cable, PD 12V, no data", True),
        ("USB C to DC Power Cable 12V (charging only, no data transfer)", True),
        ("USB-C to DC 12V cable, power only, does not support data", True),
        ("USB C to 5521 DC 12V Cable - Not a Data Cable", True),
        ("USB-C PD 12V to DC cable (no data lines)", True),
        ("USB-C 12V PD data+power cable to DC5521", True),
        ("USB-C 12V data cable with 2.1mm DC jack", True),
        ("USB Type-C PD 12V output data cable, DC 5521 male", True),
        ("Type-C PD 20V output data cable", True),
        ("USB-C PD 12V power-bank data cable", True),
        ("USB-C PD 15V emulator data cable", True),
        ("USB-C PD 12V spoofer data cable to DC 2.5mm", True),
        ("USB-C to 12V DC data cable 5521", True),
        ("USB-C PD 12V DC5521 power cable (data lines)", True),
        ("USB-C power-bank", False),
        ("USB-C GaN65W data cable 20V", True),
    ],
)
def test_r7_usbc_data_cable_bypass_rows_rejected(
    tmp_path: Path, item: str, expect_wrong_v: bool
) -> None:
    # NEON-R6-1 / OPUS-R6-1: active/DC/barrel/negated-data/12V wiring rows MUST NEVER bypass
    rows = _load_repo_bom_rows() + [
        [
            "SO101-R7-BYPASS",
            "wiring",
            item,
            "USBC-BYPASS",
            "1",
            "10.00",
            "10.00",
            "US Retail",
            "https://example.com/cable",
            "3",
            "not_ordered",
            "",
            "R7 bypass regression",
        ]
    ]
    rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "bypass.csv", rows))
    assert not rep.ok, (item, rep.issues)
    codes = {i.code for i in rep.issues}
    if expect_wrong_v:
        assert "WRONG_PSU_VOLTAGE" in codes, (item, codes)
    else:
        assert {"MISCATEGORIZED_ROW", "MISSING_PSU_VOLTAGE"} <= codes, (item, codes)


@pytest.mark.parametrize(
    "good_item",
    [
        "USB-C PD 20V 5A 100W Data Cable",
        "USB C to USB C cable, 240W 48V 5A, data + charging",
        "USB-C to USB-A data cable 1m",
    ],
)
def test_r7_passive_usbc_data_cables_pass(tmp_path: Path, good_item: str) -> None:
    rows = _load_repo_bom_rows()
    for row in rows:
        if row[0] == "SO101-WIR-01":
            row[2] = good_item
    rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "good_usbc.csv", rows))
    assert rep.ok, (good_item, rep.issues)
    assert vs.validate_bom_csv(BOM_PATH).ok


def test_r7_waveshare_title_gear_mains_negation_vision_qty_and_safe_repr(
    tmp_path: Path,
) -> None:
    from fractions import Fraction

    # OPUS-R6-4: Waveshare real listing title with WS-25514 passes; PSU kits / 12V still fail
    rows_ws = _load_repo_bom_rows()
    rows_ws[3][2] = (
        "Bus Servo Adapter (A), Integrates Servo Power Supply And Control Circuit, "
        "For ST/SC Series Serial Bus Servos"
    )
    rows_ws[3][3] = "WS-25514"
    rep_ws = vs.validate_bom_csv(_write_bom_csv(tmp_path / "ws_title.csv", rows_ws))
    assert rep_ws.ok, rep_ws.issues

    for idx, bad_ws in enumerate(
        (
            "Waveshare Bus Servo Adapter (A) + 12V 5A PSU Kit",
            "Waveshare Bus Servo Adapter (A), 12V",
        )
    ):
        rows_b = _load_repo_bom_rows()
        rows_b[3][2] = bad_ws
        rows_b[3][3] = "WS-25514"
        assert not vs.validate_bom_csv(_write_bom_csv(tmp_path / f"bad_ws_{idx}.csv", rows_b)).ok

    # OPUS-R6-7: unrelated N/1 text ("restock 12/1", "10/1 pack") passes while 345/1 mismatch fails
    for idx, ok_act in enumerate(
        (
            "Feetech STS3215-C001 7.4V 1/345 servo (restock 12/1)",
            "Feetech STS3215-C001 7.4V 1/345 servo, M2x6 screws 10/1 pack",
        )
    ):
        rows_g = _load_repo_bom_rows()
        rows_g[0][2] = ok_act
        rep_g = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"gear_ok_{idx}.csv", rows_g))
        assert rep_g.ok, (ok_act, rep_g.issues)

    rows_bad_g = _load_repo_bom_rows()
    rows_bad_g[1][2] = "Feetech STS3215-C044 7.4V 345/1"
    rep_bad_g = vs.validate_bom_csv(_write_bom_csv(tmp_path / "gear_bad.csv", rows_bad_g))
    assert not rep_bad_g.ok and any(i.code == "GEAR_RATIO_MISMATCH" for i in rep_bad_g.issues)

    # OPUS-R6-8 / NEON-R6-4: 200-240V/220-240V mains, comma/neither-nor negations, and slash-amp stop
    for idx, ok_psu in enumerate(
        (
            "5V 5A PSU, input 220-240V",
            "5V 5A PSU, input 200-240V",
            "5V 5A PSU (NOT 12V/24V)",
            "5V 5A PSU (NOT 12V, 24V)",
            "5V 5A PSU (neither 12V nor 24V)",
        )
    ):
        rows_p = _load_repo_bom_rows()
        rows_p[4][2] = ok_psu
        rows_p[4][3] = "PSU-5V-5A"
        rep_p = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"psu_ok_{idx}.csv", rows_p))
        assert rep_p.ok, (ok_psu, rep_p.issues)

    for idx, bad_psu in enumerate(
        (
            "5V 5A PSU NOT 5V / 12V 5A",
            "240V DC Power Supply 5A",
            "5V 5A PSU 220-240V DC",
        )
    ):
        rows_bp = _load_repo_bom_rows()
        rows_bp[4][2] = bad_psu
        rows_bp[4][3] = "PSU-BAD"
        rep_bp = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"psu_bad_{idx}.csv", rows_bp))
        assert not rep_bp.ok and any(i.code == "WRONG_PSU_VOLTAGE" for i in rep_bp.issues), (
            bad_psu,
            rep_bp.issues,
        )

    # OPUS-R6-8: Logitech C920 webcam on pan/tilt servo mount under vision passes
    rows_cam = _load_repo_bom_rows()
    rows_cam[-1][2] = "Logitech C920 webcam on pan/tilt servo mount"
    rows_cam[-1][3] = "LOGI-C920"
    rep_cam = vs.validate_bom_csv(_write_bom_csv(tmp_path / "cam_mount.csv", rows_cam))
    assert rep_cam.ok, rep_cam.issues

    # NEON-R6-4 / OPUS-R6-8: qty > 1000 rejected uniformly on ALL rows (wiring, vision, etc.)
    for row_idx, bad_qty in ((5, "1001"), (5, "5000"), (-1, "999999")):
        rows_q = _load_repo_bom_rows()
        rows_q[row_idx][4] = bad_qty
        rep_q = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"qty_{row_idx}_{bad_qty}.csv", rows_q))
        assert not rep_q.ok
        assert any(i.code == "INVALID_COUNT" and "1..1000" in i.message for i in rep_q.issues), (
            row_idx,
            bad_qty,
            rep_q.issues,
        )

    # OPUS-R6-6: node-budgeted _safe_int_repr handles 4-deep/set/frozenset/dict/Fraction without 4300 crash
    big = 10**5000
    payloads: list[object] = [
        [[[[big]]]],
        ((((big,),),),),
        {big},
        frozenset({big}),
        {"a": {"b": {"c": {"d": big}}}},
        Fraction(big, 3),
    ]
    for obj in payloads:
        rep = vs.validate_manifest(
            {
                "revision": obj,
                "driver_boards": obj,
                "power_supplies_5v": obj,
                "psu_voltage_v": obj,
                "counts": {"C001": obj},
                "servos": [
                    {
                        "arm": obj,
                        "joint_idx": obj,
                        "joint_name": obj,
                        "servo_id": obj,
                        "variant": obj,
                        "gear_ratio": obj,
                        "voltage_v": obj,
                    }
                ],
            }
        )
        assert not rep.ok
        serialized = json.dumps(rep.to_dict(), allow_nan=False)
        assert "4300" not in serialized


@pytest.mark.parametrize(
    "item",
    [
        "USB-C PD 20V data cable to 5,5x2,1mm connector",
        "USB-C PD 20V data cable to 5,5 x 2,5 mm male tip",
        "USB-C 20V data cable, 3.5x1.35mm male",
        "USB-C 20V data cable to 4.0x1.7mm male tip",
        "USB-C 20V data cable to 4.5x3.0mm laptop tip",
        "USB-C 20V data cable to 7.4x5.0mm laptop tip",
        "USB-C 20V data cable to 6.3x3.0mm connector",
        "USB-C PD 20V data cable to XT60",
        "USB-C PD 20V data cable to XT30 pigtail",
        "USB-C PD 20V data cable to Anderson Powerpole",
        "USB-C PD 20V data cable with round pin connector",
        "USB-C PD 20V data cable to 2-pin JST",
        "USB-C PD 20V data cable to bare wires",
        "USB-C PD 20V data cable to coaxial power connector",
        "USB-C PD 20V data cable Lenovo slim tip",
        "USB-C PD 20V data cable for laptop (round tip)",
        "USB-C PD 20V data cable to screw terminal",
        "USB-C PD 20V 5A data cable to Dell 4.5mm tip",
        "USB-C 20V data cable, 5,5mm",
        "USB-C PD 48V data cable to XT60",
        "USB-C PD 20V data cable to FooBar9000",
        "USB-C PD 20V data cable, FooBar9000 connector",
        "USB-C PD 20V data cable (5.5/2.1)",
    ],
)
def test_r8_usbc_non_usb_endpoint_and_geometry_leads_rejected(
    tmp_path: Path, item: str
) -> None:
    # OPUS-R7-1: fail-closed USB endpoint allowlist rejects ALL non-USB terminations & barrel sizes
    assert not vs._is_passive_usb_data_cable(item, "USBC-LEAD")
    rows = _load_repo_bom_rows() + [
        [
            "SO101-R8-LEAD",
            "wiring",
            item,
            "USBC-LEAD",
            "1",
            "10.00",
            "10.00",
            "US Retail",
            "https://example.com/lead",
            "3",
            "not_ordered",
            "",
            "R8 endpoint allowlist regression",
        ]
    ]
    rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r8_lead.csv", rows))
    assert not rep.ok, (item, rep.issues)
    assert "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (item, rep.issues)


@pytest.mark.parametrize(
    "item",
    [
        "USB-C 20V 5A Power Cable (not a USB data cable)",
        "USB-C 20V 5A Power Cable (not for data)",
        "USB-C 20V 5A Power Cable (data not supported)",
        "USB-C 20V 5A Power Cable (no USB-C data)",
        "USB-C 20V 5A Power Cable (data: none)",
        "USB-C 20V 5A Power Cable (without any data)",
        "USB-C 20V 5A Power Cable (does not carry USB data)",
        "USB-C 20V cable (w/o data)",
        "USB-C 20V cable, doesn't support data",
        "USB-C 20V cable, not for data transfer",
        "USB-C 20V cable, can't transfer data",
        "USB-C 20V cable, only charging, data: none",
        "USB-C 20V cable, data transfer: no",
        "USB-C 20V cable, no USB 2.0 data lines",
        "USB-C 20V cable, cannot transfer data",
        "USB-C 20V cable, data lines disconnected",
        "USB-C 20V cable lacks data pins",
        "USB-C 20V cable, only for charging (data omitted)",
    ],
)
def test_r8_usbc_negated_data_phrasings_rejected(tmp_path: Path, item: str) -> None:
    # NEON-R7-1 / CARBON-R7-3 / OPUS-R7-1: negated-data / power-cable rows never bypass
    assert not vs._is_passive_usb_data_cable(item, "USBC-CHG")
    rows = _load_repo_bom_rows() + [
        [
            "SO101-R8-NEGDATA",
            "wiring",
            item,
            "USBC-CHG",
            "1",
            "8.00",
            "8.00",
            "US Retail",
            "https://example.com/chg",
            "3",
            "not_ordered",
            "",
            "R8 negated-data regression",
        ]
    ]
    rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r8_negdata.csv", rows))
    assert not rep.ok, (item, rep.issues)
    assert "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (item, rep.issues)


@pytest.mark.parametrize(
    "good_item",
    [
        "USB-C-to-USB-C 20V 5A data cable",
        "USB-C male to USB-C male data cable (20V, up to 100W)",
        "Type-C to USB-A data cable 1m",
        "USB-C PD 20V 5A 100W Data Cable",
        "USB C to USB C cable, 240W 48V 5A, data + charging",
    ],
)
def test_r8_pure_usbc_data_cables_pass(tmp_path: Path, good_item: str) -> None:
    assert vs._is_passive_usb_data_cable(good_item, "USBC-DATA")
    rows = _load_repo_bom_rows()
    for row in rows:
        if row[0] == "SO101-WIR-01":
            row[2] = good_item
    rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r8_good_usbc.csv", rows))
    assert rep.ok, (good_item, rep.issues)


def test_r8_negated_volt_paired_amps_and_positive_list_preservation(
    tmp_path: Path,
) -> None:
    # CARBON-R7-1: negated voltage strips paired amperage so undersized/unrated PSUs cannot borrow 5A
    for idx, (item, exp_code) in enumerate(
        (
            ("5V 2A DC Power Supply (NOT 12V 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V DC Power Supply (NOT 12V 5A)", "MISSING_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V DC 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V-5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V/5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (12V 5A not supported)", "INSUFFICIENT_PSU_CURRENT"),
            # NEON-R7-1 / OPUS-R7-2: positive rated rails following negated clauses stay preserved
            ("5V 5A Power Supply (NOT 9V, 12V DC 5A)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A Power Supply (NOT 9V / 12V DC 5A)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A Power Supply (NOT 9V / 12V-5A)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A Power Supply (NOT 9V / 12V/5A)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU, not 3.3V, 12V output", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU, never 12V or 24V, 36V", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU, no 12V, nor 24V, 36V", "WRONG_PSU_VOLTAGE"),
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = item
        rows[4][3] = "PSU-TEST"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r8_psu_fail_{idx}.csv", rows))
        assert not rep.ok, (item, rep.issues)
        assert exp_code in {i.code for i in rep.issues}, (item, exp_code, rep.issues)

    # Positive 5V 5A rails after negated clauses and WS-25514 with (NOT 12V 5A) pass cleanly
    for idx, ok_item in enumerate(
        (
            "Power Supply (NOT 12V / 5V DC 5A)",
            "Power Supply (NOT 12V, 5V 5A)",
            "Power Supply, NOT 12V (5V 5A)",
            "Power Supply, 12V not supported, 5V 5A output",
            "5V 5A DC Power Supply (NOT 12V 5A)",
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = ok_item
        rows[4][3] = "PSU-OK"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r8_psu_ok_{idx}.csv", rows))
        assert rep.ok, (ok_item, rep.issues)

    rows_ws = _load_repo_bom_rows()
    rows_ws[3][2] = "Waveshare Bus Servo Adapter (A) (NOT 12V 5A)"
    rows_ws[3][3] = "WS-25514"
    rep_ws = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r8_ws_not12v5a.csv", rows_ws))
    assert rep_ws.ok, rep_ws.issues


def test_r8_ac_mains_dc_output_and_multi_ratio_negation(tmp_path: Path) -> None:
    # NEON-R7-4: AC 100-240V DC 5V 5A and multi-voltage/multi-ratio negations pass cleanly
    for idx, ok_psu in enumerate(
        (
            "AC 100-240V DC 5V 5A Power Adapter (5.5x2.1mm)",
            "100-240V DC 5V 5A Power Supply (5.5x2.1mm)",
            "Input: 100-240VAC, Output: 5V 5A Power Supply",
            "5V 5A Power Supply (NOT 12V and 24V)",
            "5V 5A Power Supply (NOT 12V DC or 24V DC)",
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = ok_psu
        rows[4][3] = "PSU-MAINS"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r8_mains_ok_{idx}.csv", rows))
        assert rep.ok, (ok_psu, rep.issues)

    for idx, bad_psu in enumerate(
        (
            "5V 5A PSU 220-240V DC",
            "220-240V DC 5A Power Supply",
            "240V DC Power Supply 5A",
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = bad_psu
        rows[4][3] = "PSU-HVDC"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r8_hvdc_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_psu, rep.issues)

    for idx, ok_act in enumerate(
        (
            "Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345, NOT 1/191 or 1/147)",
            "Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345, neither 1/191 nor 1/147)",
            "Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345, NOT 1:191 and 1:147)",
        )
    ):
        rows = _load_repo_bom_rows()
        rows[0][2] = ok_act
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r8_ratio_ok_{idx}.csv", rows))
        assert rep.ok, (ok_act, rep.issues)

    rows_bad = _load_repo_bom_rows()
    rows_bad[0][2] = "Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345, NOT 1/191 or 1/147), 1/191"
    rep_bad = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r8_ratio_bad.csv", rows_bad))
    assert not rep_bad.ok and "GEAR_RATIO_MISMATCH" in {i.code for i in rep_bad.issues}


def test_r8_ws25514_bundle_guard_and_servo_accessory_exclusion(tmp_path: Path) -> None:
    # OPUS-R7-3: WS-25514 + bundled supply rows are NOT exempt from supply voltage/current checks
    for idx, (bad_drv, pn) in enumerate(
        (
            ("Waveshare Bus Servo Adapter (A) + Power Supply", "WS-25514"),
            ("Bus Servo Adapter (A) + Power Supply", "WS25514"),
            ("Waveshare Bus Servo Adapter (A) bundle with power supply", "WS-25514"),
            ("Waveshare Bus Servo Adapter (A) + 5V power supply", "WS-25514"),
            ("Waveshare Bus Servo Adapter (A) + 5V adapter", "WS-25514"),
            (
                "Bus Servo Adapter (A), Integrates Servo Power Supply And Control Circuit + Power Supply",
                "WS-25514",
            ),
        )
    ):
        assert not vs._is_driver_board_row(bad_drv, pn), bad_drv
        rows = _load_repo_bom_rows()
        rows[3][2] = bad_drv
        rows[3][3] = pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r8_drv_bundle_{idx}.csv", rows))
        assert not rep.ok, (bad_drv, rep.issues)
        codes = {i.code for i in rep.issues}
        assert codes & {"MISSING_PSU_VOLTAGE", "MISSING_PSU_CURRENT"}, (bad_drv, codes)

    # CARBON-R7-3 / OPUS-R7-5: STS3215/SCS0009 accessories & pan/tilt cameras are not classified as servos
    for idx, (cat, pn, item) in enumerate(
        (
            ("wiring", "CAB-3P", "STS3215 3-Pin Servo Extension Cable"),
            ("hardware", "HORN-25T", "STS3215 25T Metal Servo Horn"),
            ("hardware", "BRK-3215", "STS3215 Aluminum Mounting Bracket"),
            ("hardware", "GEAR-0009", "SCS0009 Spare Gear Set"),
            ("vision", "CAM-1080P", "USB Webcam for STS3215 wrist mount"),
            ("vision", "LOGI-C922X", "Logitech C922x Pro (servo pan/tilt)"),
            ("vision", "LOGI-BRIO", "Brio 4K (on servo pan-tilt)"),
            ("vision", "ARDU-CAM", "Arducam 1080p with servo gimbal"),
        )
    ):
        assert not vs._is_servo_row(item, pn), (item, pn)
        rows = _load_repo_bom_rows() + [
            [
                f"SO101-R8-ACC-{idx}",
                cat,
                item,
                pn,
                "1",
                "5.00",
                "5.00",
                "US Retail",
                "https://example.com/acc",
                "3",
                "not_ordered",
                "",
                "R8 accessory check",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r8_acc_{idx}.csv", rows))
        assert rep.ok, (item, rep.issues)

    # Safety check: a 12V STS3215 wiring cable still fails universal non-5V voltage guard
    rows_12v_cab = _load_repo_bom_rows() + [
        [
            "SO101-R8-12VCAB",
            "wiring",
            "STS3215 12V Servo Power Cable",
            "CAB-12V",
            "1",
            "5.00",
            "5.00",
            "US Retail",
            "https://example.com/12v",
            "3",
            "not_ordered",
            "",
            "12V wiring trap",
        ]
    ]
    rep_12v = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r8_12v_cab.csv", rows_12v_cab))
    assert not rep_12v.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_12v.issues}

    # OPUS-R7-5: custom __repr__ raising RuntimeError never escapes _safe_int_repr
    class _BadRepr:
        def __repr__(self) -> str:
            raise RuntimeError("boom")

    assert vs._safe_int_repr(_BadRepr()) == "<_BadRepr>"


@pytest.mark.parametrize(
    "item",
    [
        # NEON-R8-1
        "USB-C to a 20V 5A screw block Data Cable",
        "USB-C to a 20V 5A breakout Data Cable",
        "USB-C to a 48V PoE injector Data Cable",
        "USB-C to c breakout 20V 5A Data Cable",
        "USB-C \u2192 20V 5A Phoenix Data Cable",
        "USB-C / RJ45 48V PoE Data Cable",
        "USB-C 20V 5A Data Cable (up to 20V screw block)",
        # CARBON-R8-2
        "USB-C PD 20V data cable to a FooBar9000",
        "USB-C PD 20V data cable to a ring lug",
        "USB-C \u2192 FooBar9000 20V data cable",
        "USB-C / XLR 20V data cable",
        "USB-C PD 20V data cable with ring lugs",
        "USB-C PD 20V data cable with bullet leads",
        # OPUS-R8-1 mutants + 18 realistic non-USB power leads
        "USB-C PD 20V data cable, FooBar9000 connectors",
        "USB-C PD 20V data cable with FooBar9000 connectors",
        "USB-C PD 20V data cable \u2192 FooBar9000",
        "USB-C PD 20V data cable into FooBar9000",
        "USB-C PD 20V data cable (FooBar9000)",
        "USB-C PD 48V data cable with MR60 connectors",
        "USB-C 20V Data Cable with Deans connectors",
        "USB-C 48V Data Cable with Deans connectors",
        "USB-C PD 20V Data Cable, Tamiya connectors",
        "USB-C PD 20V Data Cable w/ MR30 connectors",
        "USB-C PD 20V Data Cable with EC2 connectors",
        "USB-C PD 20V Data Cable with bullet connectors",
        "USB-C PD 20V Data Cable with wire leads",
        "USB-C PD 20V Data Cable into Tamiya",
        "USB-C \u2192 Deans 20V Data Cable",
        "USB-C \u2192 Tamiya 20V Data Cable",
        "USB-C PD 20V Data Cable with crimped ring lugs",
        "USB-C PD 20V Data Cable with WAGO lever nuts",
        "USB-C PD 20V Data Cable (Deans)",
        "USB-C PD 20V Data Cable \u2013 Deans",
        "USB-C PD 20V Data Cable / Deans",
        "USB-C PD 20V Data Cable with JR servo connectors",
        "USB-C PD 20V Data Cable with M12 aviation connectors",
        "USB-C 48V Data Cable, MR60 ends",
        # Additional fail-closed invariants
        "USB-C 20V Data Cable with male connectors",
        "USB-C 20V Data Cable 5521",
        "USB-C 20V Data Cable to a cable",
        "USB-C 20V Data Cable to 20V",
    ],
)
def test_r9_usbc_true_token_allowlist_rejects_unrecognized_leads(
    tmp_path: Path, item: str
) -> None:
    # OPUS-R8-1 / NEON-R8-1 / CARBON-R8-2: true positive token allowlist fails closed on ANY unknown token
    assert not vs._is_passive_usb_data_cable(item, "USBC-DATA-1M"), item
    rows = _load_repo_bom_rows() + [
        [
            "SO101-R9-LEAD",
            "wiring",
            item,
            "USBC-DATA-1M",
            "1",
            "10.00",
            "10.00",
            "US Retail",
            "https://example.com/lead",
            "3",
            "not_ordered",
            "",
            "R9 allowlist regression",
        ]
    ]
    rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r9_lead.csv", rows))
    assert not rep.ok, (item, rep.issues)
    assert "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (item, rep.issues)


@pytest.mark.parametrize(
    ("good_item", "pn"),
    [
        ("USB-C Data Cable (1 m, data-capable, 1 per controller board)", "USBC-DATA-1M"),
        ("USB-C to A Male 20V 5A Data Cable (1 m)", "USBC-DATA-1M"),
        ("USB-C Male to C Male 20V 5A Data Cable", "USBC-DATA-1M"),
        ("USB-C to C Female 20V 5A Data Cable", "USBC-DATA-1M"),
        ("USB-C to A Female Data Cable (5V 3A)", "USBC-DATA-1M"),
        ("Type-C to C Male 20V 5A Data Cable", "USBC-DATA-1M"),
        ("USB-C to USB-C 20V 5A data cable 500mm", "USBC-X"),
        ("USB-C to USB-C data cable, 300 mm (20V)", "USBC-X"),
        ("USB-C to USB-C Data Cable (1 m, 240W, 48V EPR)", "USBC-DATA-1M"),
        ("USB-C to USB-A Data Cable 20V 3A", "USBC-DATA-1M"),
        ("USB4 240W 48V 5A Data Cable 1m", "USBC-DATA"),
        ("Thunderbolt 4 USB-C Data Cable 20V 5A 0.8m", "USBC-DATA"),
        ("USB-C to USB-C 10Gbps 100W 20V 5A Braided Nylon Data Cable (2-pack)", "USBC-DATA"),
        ("USB-C \u2192 USB-C 20V 5A Data Cable", "USBC-DATA"),
        ("USB-C Male Connector to USB-A Male Connector 20V 5A Data Cable", "USBC-DATA"),
    ],
)
def test_r9_usbc_true_token_allowlist_accepts_valid_cables(
    tmp_path: Path, good_item: str, pn: str
) -> None:
    # NEON-R8-1 / CARBON-R8-2 / OPUS-R8-1: shorthand USB-C to A/C Male/Female + metric mm lengths pass
    assert vs._is_passive_usb_data_cable(good_item, pn), (good_item, pn)
    rows = _load_repo_bom_rows()
    for row in rows:
        if row[0] == "SO101-WIR-01":
            row[2] = good_item
            row[3] = pn
    rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r9_good_usbc.csv", rows))
    assert rep.ok, (good_item, pn, rep.issues)


def test_r9_negated_psu_paired_amps_mixed_rail_and_ma(tmp_path: Path) -> None:
    # NEON-R8-2 / CARBON-R8-1 / OPUS-R8-2: paired amps under all separators stripped; positive rails kept
    for idx, (item, exp_code) in enumerate(
        (
            ("5V 2A DC Power Supply (NOT 12V, 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V at 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V DC Power Supply (NOT 12V at 5A)", "MISSING_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V (5A))", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V 60W, 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V up to 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V (5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU (not 12V, 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V, 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, not 12V x 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V\u20135A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V/24V 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V or 24V at 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 5A DC Power Supply + no 3.3V and 12V buck", "WRONG_PSU_VOLTAGE"),
            ("5V 5A DC Power Supply + no 3.3V 1A and 12V 5A charger", "WRONG_PSU_VOLTAGE"),
            ("5V 5A DC Power Supply + NOT 9V 1A AND 12V 5A CHARGER", "WRONG_PSU_VOLTAGE"),
            ("5V 5A DC Power Supply + NOT 9V AND 12V REGULATOR", "WRONG_PSU_VOLTAGE"),
            ("5V 5A DC Power Supply + no 3.3V and 12V", "WRONG_PSU_VOLTAGE"),
            ("5V 2A PSU (NOT 12V: 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU (NOT 12V; 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU (NOT 12V 5A / 24V 5A)", "INSUFFICIENT_PSU_CURRENT"),
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = item
        rows[4][3] = "PSU-TEST"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r9_psu_bad_{idx}.csv", rows))
        assert not rep.ok, (item, rep.issues)
        assert exp_code in {i.code for i in rep.issues}, (item, exp_code, rep.issues)

    for idx, ok_item in enumerate(
        (
            "5V 5A DC Power Supply (NOT 12V/24V 5A)",
            "5V 5A DC Power Supply (NOT 12V or 24V 5A)",
            "5V 5A DC Power Supply (NOT 12V 2A, 24V 3A)",
            "5V 5A DC Power Supply (NOT a 12V adapter)",
            "5V 5000mA DC Power Supply",
            "5V 5A PSU (NOT 12V 5A / 24V 5A)",
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = ok_item
        rows[4][3] = "PSU-OK"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r9_psu_ok_{idx}.csv", rows))
        assert rep.ok, (ok_item, rep.issues)


def test_r9_servo_accessory_head_noun_and_ws25514_bundles(tmp_path: Path) -> None:
    # NEON-R8-4 / CARBON-R8-3: servos mentioning included horns/screws/brackets/cables MUST be caught
    for idx, (cat, pn, item) in enumerate(
        (
            ("hardware", "STS3215", "Feetech STS3215 Smart Bus Servo with Metal Horn and Screws"),
            ("hardware", "STS3215", "Feetech STS3215 Smart Bus Servo + Servo Bracket"),
            ("electronics", "ST3215", "Waveshare ST3215 Serial Bus Servo (with metal horn & cable)"),
        )
    ):
        assert vs._is_servo_row(item, pn), (item, pn)
        rows = _load_repo_bom_rows() + [
            [
                f"SO101-R9-SRV-{idx}",
                cat,
                item,
                pn,
                "1",
                "19.99",
                "19.99",
                "Shop",
                "https://example.com/srv",
                "5",
                "not_ordered",
                "",
                "R9 servo trap",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r9_srv_{idx}.csv", rows))
        assert not rep.ok, (item, rep.issues)
        assert "MISCATEGORIZED_ROW" in {i.code for i in rep.issues}, (item, rep.issues)

    # Standalone accessories citing C001/C044/STS3215/SCS0009 for compatibility are NOT servos
    for idx, (cat, pn, item) in enumerate(
        (
            ("hardware", "HORN-STS3215-C001", "Feetech STS3215-C001 Aluminum Servo Horn Only"),
            ("hardware", "GEAR-3215", "Spare Gear Set for STS3215-C001"),
            ("hardware", "HORN-25T", "25T Horn for STS3215-C044"),
            ("hardware", "BRK-3215", "Metal Bracket for STS3215"),
            ("wiring", "CAB-0009", "Cable for SCS0009"),
            ("vision", "CAM-PT", "Pan/Tilt Webcam"),
        )
    ):
        assert not vs._is_servo_row(item, pn), (item, pn)
        rows = _load_repo_bom_rows() + [
            [
                f"SO101-R9-ACC-{idx}",
                cat,
                item,
                pn,
                "1",
                "5.00",
                "5.00",
                "Shop",
                "https://example.com/acc",
                "3",
                "not_ordered",
                "",
                "R9 accessory",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r9_acc_{idx}.csv", rows))
        assert rep.ok, (item, rep.issues)

    # NEON-R8-4: WS-25514 in item only (empty part_number) recognized as driver board
    rows_ws_item = _load_repo_bom_rows()
    rows_ws_item[3][2] = (
        "Waveshare WS-25514 Bus Servo Adapter (A) Integrates Servo Power Supply And Control Circuit"
    )
    rows_ws_item[3][3] = ""
    assert vs._is_driver_board_row(rows_ws_item[3][2], "")
    rep_ws_item = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r9_ws_item.csv", rows_ws_item))
    assert rep_ws_item.ok, rep_ws_item.issues

    # CARBON-R8-3: WS-25514 + bundled 5V adapter/PSU rejected regardless of separator
    for idx, bad_ws in enumerate(
        (
            "Waveshare Bus Servo Adapter (A) + 5V adapter",
            "Waveshare Bus Servo Adapter (A), 5V adapter",
            "Waveshare Bus Servo Adapter (A) (5V adapter included)",
            "Waveshare Bus Servo Adapter (A) (with 5V adapter)",
            "Waveshare Bus Servo Adapter (A) / 5V PSU",
            "Waveshare Bus Servo Adapter (A) - 5V adapter",
            "Waveshare Bus Servo Adapter (A) w/ adapter",
        )
    ):
        assert not vs._is_driver_board_row(bad_ws, "WS-25514"), bad_ws
        rows_b = _load_repo_bom_rows()
        rows_b[3][2] = bad_ws
        rows_b[3][3] = "WS-25514"
        rep_b = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r9_ws_bad_{idx}.csv", rows_b))
        assert not rep_b.ok, (bad_ws, rep_b.issues)
        assert {i.code for i in rep_b.issues} & {"MISSING_PSU_VOLTAGE", "MISSING_PSU_CURRENT"}, (
            bad_ws,
            rep_b.issues,
        )


def test_r10_psu_fail_closed_min_amps_and_negation_tightening(tmp_path: Path) -> None:
    # OPUS-R9-1 / NEON-R9-3 / CARBON-R9-1: fail-closed min(output_amps), non-output amp stripping,
    # and tightened _NEGATED_VOLT_RE reject all under-rated 2A/4A and dual-rail 12V supplies.
    for idx, (item, exp_code) in enumerate(
        (
            ("5V 2A DC Power Supply (5A fuse)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (5A peak surge)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (5A rated cable)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (2A/5A selectable)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (Rev 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply Model 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V DC Power Supply (5A fuse)", "MISSING_PSU_CURRENT"),
            ("5V DC Power Supply (Rev 5A)", "MISSING_PSU_CURRENT"),
            ("5V DC Power Supply (5A max peak)", "MISSING_PSU_CURRENT"),
            ("5V 2A PSU (5A peak)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 4A PSU (5A peak)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU with 5A barrel cable", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, 5A fuse inside", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V rated 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V (rated 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V, max. 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V version (5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT the 12V model, which is 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, 3A or 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU (2A or 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V; that one is 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V~5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V output 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V, rated at 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A PSU, NOT 12V at max 5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V DC PSU, NOT 12V (5A max)", "MISSING_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V/24V 5A adapter)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V or 24V 5A adapter)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V DC Power Supply (NOT 12V or 24V 5A PSU)", "MISSING_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V 60W at 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V 60W @ 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V - up to 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V / max 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Power Supply (NOT 12V: at 5A)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 5A DC Power Supply, NOT 9V 2A / 12V 5A Dual-Rail", "WRONG_PSU_VOLTAGE"),
            ("5V 5A DC Power Supply, NOT 9V 2A, 12V 5A", "WRONG_PSU_VOLTAGE"),
            ("5V 5A / no 3.3V 1A / 12V 2A Multi-Rail Power Supply", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU (NOT 9V / 12V dual output)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU \u2014 NOT 9V 2A / 12V 5A barrel", "WRONG_PSU_VOLTAGE"),
            ("5V 5A DC Power Supply + NOT 9V AND 12V AUXILIARY RAIL", "WRONG_PSU_VOLTAGE"),
            ("5V 5A DC Power Supply + NOT 9V AND 12V SWITCHING BUCK", "WRONG_PSU_VOLTAGE"),
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = item
        rows[4][3] = "PSU-TEST"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r10_psu_bad_{idx}.csv", rows))
        assert not rep.ok, (item, rep.issues)
        assert exp_code in {i.code for i in rep.issues}, (item, exp_code, rep.issues)

    # Valid controls: parenthetical AND/UNSUPPORTED negations, AC-mains input current, and 5V/5A pass
    for idx, ok_item in enumerate(
        (
            "5V 5A DC Power Supply (NOT 12V 2A and 24V 3A)",
            "5V 5A DC Power Supply (12V/24V UNSUPPORTED)",
            "5V 5A DC Power Supply (100-240VAC 1.5A input)",
            "5V 5A DC Power Supply (AC 100-240V, 50/60Hz, 1.5A max)",
            "5V 5A DC Power Supply (Input 1.5A max, 100-240VAC)",
            "5V 5A DC Power Supply (6A peak)",
            "5V 5A DC Power Supply (10A fuse)",
            "5V/5A DC Power Supply",
            "5V 5A PSU, NOT 12V 5A",
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = ok_item
        rows[4][3] = "PSU-OK"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r10_psu_ok_{idx}.csv", rows))
        assert rep.ok, (ok_item, rep.issues)


@pytest.mark.parametrize(
    ("bad_item", "pn"),
    [
        # NEON-R9-1: CJK/Katakana/diacritic PD trigger bypasses and cm/m barrel bounds
        ("USB-C Data Cable 20V \u8bf1\u9a97\u5668", "USBC-20V"),
        ("USB-C Data Cable 20V \u7535\u6e90", "USBC-20V"),
        ("USB-C Data Cable 20V (\u30c8\u30ea\u30ac\u30fc)", "USBC-20V"),
        ("USB-C Data Cable 20V (1m)", "USBC-\u7535\u6e90-20V"),
        ("USB-C Data Cable 20V d\u00e9clencheur", "USBC-20V"),
        ("USB-C Data Cable 20V (0.55cm)", "USBC-20V"),
        ("USB-C Data Cable 20V (0,55cm)", "USBC-20V"),
        ("USB-C to C 20V Data Cable (0.0055m)", "USBC-20V"),
        ("USB-C to C 20V Data Cable (0,0055m)", "USBC-20V"),
        # CARBON-R9-3: active UART/serial/TTL converters and cm/m barrel bounds
        ("USB-C UART Serial Data Cable 20V 5A", "USBC-DATA"),
        ("USB-C Serial Telemetry Data Cable 48V", "USBC-DATA"),
        ("USB-C TTL Data Cable 20V", "USBC-DATA"),
        ("USB-C FTDI Data Cable 20V", "USBC-DATA"),
        ("USB-C CH340 Data Cable 20V", "USBC-DATA"),
        ("USB-C CP2102 Data Cable 20V", "USBC-DATA"),
        ("USB-C PL2303 Data Cable 20V", "USBC-DATA"),
        ("USB-C Data Cable 0.55 cm 20V", "USBC-DATA"),
        ("USB-C Data Cable 0.0055 m 20V", "USBC-DATA"),
        # OPUS-R9-3: endpoint-word bypasses after with/for/on/and/,
        ("USB-C PD 20V data cable with serial port", "CBL-TEST"),
        ("USB-C 20V data cable with charging port", "CBL-TEST"),
        ("USB-C PD 48V data cable for serial telemetry", "CBL-TEST"),
        ("USB-C PD 20V data cable with UART port", "CBL-TEST"),
        ("USB-C 20V data cable, host port, serial port", "CBL-TEST"),
        ("USB-C 20V data cable on serial port", "CBL-TEST"),
        ("USB-C 20V data cable and serial UART", "CBL-TEST"),
    ],
)
def test_r10_usbc_unicode_metric_bounds_serial_and_endpoint_rejections(
    tmp_path: Path, bad_item: str, pn: str
) -> None:
    assert not vs._is_passive_usb_data_cable(bad_item, pn), (bad_item, pn)
    rows = _load_repo_bom_rows()
    for row in rows:
        if row[0] == "SO101-WIR-01":
            row[2] = bad_item
            row[3] = pn
    rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r10_bad_usbc.csv", rows))
    assert not rep.ok, (bad_item, pn, rep.issues)
    assert "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_item, pn, rep.issues)


@pytest.mark.parametrize(
    ("good_item", "pn"),
    [
        ("USB-C to C Right Angle 20V Data Cable", "USBC-20V"),
        ("USB-C 2.0 Data Cable 20V 3A 1m", "CBL-TEST"),
        ("USB-C to USB-C 2.0 Data Cable 60W 20V", "CBL-TEST"),
        ("USB-C to USB-C Data Cable (5V 3A, 1 m)", "ANKER-A8432"),
        ("USB-C to USB-C Data Cable (5V 3A, 1 m)", "UGREEN-US287"),
        ("USB-C Data Cable 20V (5cm)", "USBC-20V"),
        ("USB-C Data Cable 20V (0.05m)", "USBC-20V"),
    ],
)
def test_r10_usbc_valid_right_angle_usb2_and_sku_cables_pass(
    tmp_path: Path, good_item: str, pn: str
) -> None:
    # NEON-R9-1 / CARBON-R9-3 / OPUS-R9-3: valid right-angle, USB-C 2.0, and SKU-tagged 5V 3A cables
    assert vs._is_passive_usb_data_cable(good_item, pn), (good_item, pn)
    assert not vs._is_psu_row(good_item, pn), (good_item, pn)
    rows = _load_repo_bom_rows()
    for row in rows:
        if row[0] == "SO101-WIR-01":
            row[2] = good_item
            row[3] = pn
    rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r10_good_usbc.csv", rows))
    assert rep.ok, (good_item, pn, rep.issues)


def test_r10_head_noun_first_servo_detection_and_ws25514_bundles(tmp_path: Path) -> None:
    # NEON-R9-2 / CARBON-R9-2 / OPUS-R9-2: head-noun-first _is_servo_row catches all miscategorized
    # servos (including parentheticals, &, comma, for-application, PN CAB- prefix, and WS-25514 kits).
    for idx, (cat, pn, item) in enumerate(
        (
            ("hardware", "STS3215-C001", "STS3215-C001 Servo for Camera Mount"),
            ("hardware", "STS3215-C044", "STS3215-C044 Servo for Gimbal"),
            ("hardware", "STS3215-C001", "STS3215-C001 Servo (1/345, metal horn, M3 screws)"),
            ("hardware", "STS3215-C046", "STS3215-C046 Servo (1/147, metal horn, bracket)"),
            ("vision", "STS3215-C001", "STS3215-C001 Pan/Tilt Servo for Camera Mount"),
            ("hardware", "STS3215-C001", "Feetech STS3215-C001 7.4V Servo (1/345, metal horn)"),
            ("hardware", "STS3215-C001", "Feetech STS3215-C001 Smart Bus Servo, Metal Horn & Screws"),
            ("hardware", "STS3215-C001", "Feetech STS3215-C001 Smart Bus Servo (Metal Horn, Bracket, 3-Pin Cable)"),
            ("electronics", "ST3215", "Waveshare ST3215 Serial Bus Servo & Metal Servo Horn"),
            ("electronics", "WS-25514", "Waveshare WS-25514 Bus Servo Adapter + 6x STS3215-C001 Servo Kit"),
            ("electronics", "WS-25514", "Waveshare WS-25514 Bus Servo Adapter + 6x STS3215 Servo Kit"),
            ("electronics", "WS-25514", "Waveshare Bus Servo Adapter (A) + STS3215-C013 Servo Kit"),
            ("electronics", "WS-25514", "Waveshare WS-25514 Bus Servo Adapter + 6x SCS0009 Servo Kit"),
            ("electronics", "ST3215", "Waveshare ST3215 Serial Bus Servo & metal horn"),
            ("electronics", "ST3215", "Waveshare ST3215 Serial Bus Servo and metal horn"),
            ("electronics", "ST3215", "Waveshare ST3215 Serial Bus Servo, metal horn & cable included"),
            ("electronics", "ST3215", "Waveshare ST3215 Serial Bus Servo; horn, screws, cable"),
            ("hardware", "ST3215", "Waveshare ST3215 Serial Bus Servo (metal horn, cable)"),
            ("hardware", "ST3215", "ST3215 Servo Motor, 30kg, metal horns"),
            ("hardware", "STS3215", "Feetech STS3215 Servo (bracket bundle)"),
            ("hardware", "CAB-STS3215", "STS3215 Servo Motor"),
            ("hardware", "ST3215", "Waveshare ST3215 Serial Bus Servo / metal horn kit"),
            ("hardware", "ST3215", "Waveshare ST3215 Serial Bus Servo - metal horn and cable"),
            ("hardware", "STS3215", "STS3215 for Camera Mount"),
            ("hardware", "ST3215", "ST3215 (1/345, metal horn, M3 screws)"),
            ("hardware", "STS3215", "STS3215 & horn"),
            ("hardware", "STS3215", "STS3215, bracket"),
        )
    ):
        assert vs._is_servo_row(item, pn), (item, pn)
        rows = _load_repo_bom_rows() + [
            [
                f"SO101-R10-SRV-{idx}",
                cat,
                item,
                pn,
                "1",
                "19.99",
                "19.99",
                "Shop",
                "https://example.com/srv",
                "5",
                "not_ordered",
                "",
                "R10 servo detection",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r10_srv_{idx}.csv", rows))
        codes = {i.code for i in rep.issues}
        assert not rep.ok, (item, rep.issues)
        assert "MISCATEGORIZED_ROW" in codes, (item, codes)
        assert "WRONG_PSU_VOLTAGE" not in codes, (item, codes)


def test_r11_decimal_comma_psu_cli_peak_fuse_or_guard_and_ac_mains(tmp_path: Path) -> None:
    # OPUS-R10-1: EU decimal-comma / middle-dot voltages and currents never pass as 5V/5A
    for idx, (item, exp_code) in enumerate(
        (
            ("12,5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("13,5V 6A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("7,5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("4,5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("Netzteil 7,5V 5A", "WRONG_PSU_VOLTAGE"),
            ("5V 2,5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 0,5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 4,5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2,5 A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2\u00b75A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2,500A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2,500mA DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            # OPUS-R10-2: unpunctuated "<cont>A Peak <peak>A" keeps continuous rating
            ("5V 4A Peak 6A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 4A peak current 6A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 4A surge 6A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("Output 5V 3A Peak 8A Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 6A peak 4A continuous DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            # CARBON-R10-3: unrated 5V bricks citing fuse/transient/DC-jack amps stay rejected
            ("5V DC Power Supply (fused at 5A)", "MISSING_PSU_CURRENT"),
            ("5V DC Power Supply (5A fused)", "MISSING_PSU_CURRENT"),
            ("5V DC Power Supply (transient 5A)", "MISSING_PSU_CURRENT"),
            ("5V DC Power Supply (5A DC jack)", "MISSING_PSU_CURRENT"),
            ("5V DC Power Supply (jack rated 5A)", "MISSING_PSU_CURRENT"),
            # NEON-R10-1: OR|NOR continuations never strip live positive 12V rails
            ("5V 5A PSU (NOT 24V or 12V 5A dual-rail)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU (NOT 24V or 12V 5A output)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU (NOT 24V or 12V 5A charger)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU (NOT 24V or 12V 5A barrel)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU (NOT 24V or 12V selectable)", "WRONG_PSU_VOLTAGE"),
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = item
        rows[4][3] = "PSU-GENERIC"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r11_psu_bad_{idx}.csv", rows))
        assert not rep.ok, (item, rep.issues)
        assert exp_code in {i.code for i in rep.issues}, (item, exp_code, rep.issues)

    # OPUS-R10-1 CLI-level --bom test asserting exit code 1 on "12,5V 5A" and "5V 2,5A"
    for idx, bad_cli_item in enumerate(
        ("12,5V 5A DC Power Supply", "5V 2,5A DC Power Supply")
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = bad_cli_item
        rows[4][3] = "PSU-GENERIC"
        bom_file = _write_bom_csv(tmp_path / f"r11_cli_bad_{idx}.csv", rows)
        proc = subprocess.run(
            [sys.executable, str(VERIFY_SERVOS_PATH), "--bom", str(bom_file)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 1, (bad_cli_item, proc.returncode, proc.stdout, proc.stderr)

    # NEON-R10-2 / CARBON-R10-3 / OPUS-R10-1: legitimate 5V >=5A supplies & comma-separated specs pass
    for idx, (ok_item, pn) in enumerate(
        (
            ("5V, 5A DC Power Supply", "PSU-GENERIC"),
            ("5V,5A DC Power Supply", "PSU-GENERIC"),
            ("5V 5,0A DC Power Supply", "PSU-GENERIC"),
            ("5V 5,000mA DC Power Supply", "PSU-GENERIC"),
            ("Mean Well LRS-50-5 5V 10A Power Supply (100-240VAC 50-60Hz 0.95A)", "LRS-50-5"),
            ("5V 5A DC Power Supply (AC 100-240V 50-60Hz 1.5A)", "PSU-5V5A"),
            ("5V 5A DC Power Supply (input current: 1.5A)", "PSU-5V5A"),
            ("5V 5A DC Power Supply (fuse rating: 2A)", "PSU-5V5A"),
            ("5V 5A DC Power Supply (3.15A T-fuse)", "PSU-5V5A"),
            ("5V 5A DC Power Supply (Input: 100-240V~ 50/60Hz 1.2A)", "PSU-5V"),
            ("5V 5A DC Power Supply (100-240VAC, 50-60Hz, 1.2A)", "PSU-5V"),
            ("5V 5A DC Power Supply (AC 100-240V 50/60Hz 0.8A-1.5A)", "PSU-5V"),
            ("5V 5A DC Power Supply (AC 100-240V 50-60Hz 0.8-1.5A)", "PSU-5V"),
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = ok_item
        rows[4][3] = pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r11_psu_ok_{idx}.csv", rows))
        assert rep.ok, (ok_item, pn, rep.issues)


def test_r11_usbc_pd_chip_leading_dot_lengths_vendor_skus_and_ws25514_kits(
    tmp_path: Path,
) -> None:
    # NEON-R10-1 / CARBON-R10-1: active PD chip cables, leading-dot/comma stubs, and trigger SKUs fail
    for idx, (bad_item, pn) in enumerate(
        (
            ("USB-C Data Cable 20V 5A 1m (PD Chip)", "USBC-20V-1M"),
            ("USB-C Data Cable 20V 5A 1m (PD Fast Charge Chip)", "USBC-20V-1M"),
            ("USB-C to USB-C Data Cable 20V 5A 1m PD Chip", "USBC-PD-20V"),
            ("USB-C Data Cable 20V (.55cm)", "USBC-20V"),
            ("USB-C Data Cable 20V (,55cm)", "USBC-20V"),
            ("USB-C Data Cable 20V (.5mm)", "USBC-20V"),
            ("USB-C Data Cable 20V (.04m)", "USBC-20V"),
            ("USB-C Data Cable 20V (.0055m)", "USBC-20V"),
            ("USB-C Data Cable 20V (.2in)", "USBC-20V"),
            ("USB-C Data Cable 20V (.05ft)", "USBC-20V"),
            ("USB-C Data Cable 20V 5A 1m", "PD-TRIG-20V"),
            ("USB-C Data Cable 20V 5A 1m", "USBC-5521-20V"),
            ("USB-C Data Cable 20V 5A 1m", "CH340-USBC"),
            ("USB-C Data Cable 20V 5A 1m", "ZY12PDN"),
        )
    ):
        assert not vs._is_passive_usb_data_cable(bad_item, pn), (bad_item, pn)
        rows = _load_repo_bom_rows()
        for row in rows:
            if row[0] == "SO101-WIR-01":
                row[2] = bad_item
                row[3] = pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r11_usbc_bad_{idx}.csv", rows))
        assert not rep.ok, (bad_item, pn, rep.issues)
        assert "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_item, pn, rep.issues)

    # NEON-R10-2 / CARBON-R10-1 / OPUS-R10-3: valid branded/SKU passive USB-C data cables & EU lengths pass
    for idx, (good_item, pn) in enumerate(
        (
            ("USB-C to USB-C Data Cable 100W 20V 5A 1m", "ANKER-A8553"),
            ("USB-C to USB-C Data Cable 100W 20V 5A 1m", "UGREEN-US316"),
            ("USB-C Right-Angle Data Cable 20V 5A 1m", "USBC-RA-1M"),
            ("USB-C Data Cable 20V 5A 1m (gold plated connectors)", "USBC-20V-1M"),
            ("USB-C Data Cable 20V 5A 1m (E-Marker Chip)", "USBC-20V-1M"),
            ("USB-C Data Cable 20V (0,5m)", "USBC-20V"),
            ("USB-C to USB-C Data Cable (20V 3A, 1 m)", "ANKER-A8432"),
            ("USB-C to USB-C 2.0 Data Cable 60W 20V 3A 1m", "UGREEN-US287"),
            ("USB4 240W 48V 5A Data Cable 1m", "UGREEN-90440"),
            ("Anker USB-C to USB-C Data Cable 100W 20V 1 m", "A8552"),
            ("UGREEN USB-C 2.0 Data Cable 60W 20V 1 m", "UGREEN-10306"),
            ("Anker USB-C Data Cable 5V 3A 1 m", "A8552"),
            ("USB-C 2.0 Data Cable 20V right angle 1 m", "USBC-RA-1M"),
        )
    ):
        assert vs._is_passive_usb_data_cable(good_item, pn), (good_item, pn)
        rows = _load_repo_bom_rows()
        for row in rows:
            if row[0] == "SO101-WIR-01":
                row[2] = good_item
                row[3] = pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r11_usbc_ok_{idx}.csv", rows))
        assert rep.ok, (good_item, pn, rep.issues)

    # CARBON-R10-2: WS-25514 + servo kits joined by ;, -, (...), [...], or 'and' enter actuator validation
    for idx, kit_item in enumerate(
        (
            "Waveshare Bus Servo Adapter (A); STS3215-C013 Servo Kit",
            "Waveshare Bus Servo Adapter (A) - 6x STS3215 Servo Kit",
            "Waveshare Bus Servo Adapter (A) (6x STS3215-C001 Servo Kit)",
            "Waveshare Bus Servo Adapter (A) [6x STS3215-C001 Servo Kit]",
            "Waveshare Bus Servo Adapter (A) and 6x SCS0009 Servo Kit",
        )
    ):
        assert not vs._is_driver_board_row(kit_item, "WS-25514"), kit_item
        assert vs._is_servo_row(kit_item, "WS-25514"), kit_item
        rows = _load_repo_bom_rows() + [
            [
                f"SO101-R11-KIT-{idx}",
                "electronics",
                kit_item,
                "WS-25514",
                "1",
                "89.99",
                "89.99",
                "Shop",
                "https://example.com/kit",
                "5",
                "not_ordered",
                "",
                "R11 WS-25514 bundle regression",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r11_kit_{idx}.csv", rows))
        assert not rep.ok, (kit_item, rep.issues)
        assert "MISCATEGORIZED_ROW" in {i.code for i in rep.issues}, (kit_item, rep.issues)

    # Negative controls: pure compatibility phrases stay non-actuator accessories
    for compat_item, pn in (
        ("Aluminum Horn (for STS3215-C001)", "HORN-C001"),
        ("Metal Bracket - for STS3215", "BRK-3215"),
        ("Bracket (compatible with STS3215)", "BRK-3215"),
        ("Bracket (fits STS3215)", "BRK-3215"),
        ("Metal Bracket for STS3215 and SCS0009", "BRK-DUAL"),
    ):
        assert not vs._is_servo_row(compat_item, pn), (compat_item, pn)


def test_r12_psu_amp_extraction_usbc_pd_guard_bundles_and_redos(tmp_path: Path) -> None:
    import time

    # OPUS-R11-1 / NEON-R11-1 / CARBON-1: valid 5V >=5A supplies (including guide's barrel-jack
    # wording, Mean Well 47-63Hz, IEC-60127 fuses, and unpunctuated Input/Fuse/Peak) MUST PASS.
    for idx, ok_item in enumerate(
        (
            "5 V / 5 A barrel-jack power supply",
            "5V 5A DC Barrel Jack Power Supply",
            "5V 5A Plug-in Power Supply",
            "5V 5A AC Input 1.5A Power Supply",
            "5V 5A Input 1.5A Switching Power Supply",
            "5V 5A Fuse 2A Power Supply",
            "5V 5A T-Fuse 2A Power Supply",
            "5V 5A Power Supply (Fuse: T3.15A)",
            "Mean Well LRS-50-5 5V 10A Power Supply (85-264VAC 47-63Hz 1.0A)",
            "5V 5A Peak 8A fused DC Power Supply",
            "5V 5A Input 1.2A AC input DC Power Supply",
            "5V 5A DC barrel jack rated 8A Power Supply",
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = ok_item
        rows[4][3] = "PSU-GENERIC"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r12_psu_ok_{idx}.csv", rows))
        assert rep.ok, (ok_item, rep.issues)

    # OPUS-R11-1,4,5 / NEON-R11-1,2 / CARBON-1,3: peak/surge/inrush/fused/OCP/connector-only,
    # 2A bricks, ranges, 12Vout, malformed multi-comma numbers, and live 12V OR/AND rails MUST FAIL.
    for idx, (bad_item, exp_code) in enumerate(
        (
            ("5V 6A (Peak) DC Power Supply", "MISSING_PSU_CURRENT"),
            ("5V 5A-Peak DC Power Supply", "MISSING_PSU_CURRENT"),
            ("5V 5A/Peak DC Power Supply", "MISSING_PSU_CURRENT"),
            ("5V 5A (Surge) DC Power Supply", "MISSING_PSU_CURRENT"),
            ("5V 5A (Inrush) DC Power Supply", "MISSING_PSU_CURRENT"),
            ("5V 5A (Fused) DC Power Supply", "MISSING_PSU_CURRENT"),
            ("5V Power Supply (DC Barrel Jack 10A)", "MISSING_PSU_CURRENT"),
            ("5V Power Supply (5.5x2.1mm Barrel Plug 10A)", "MISSING_PSU_CURRENT"),
            ("5V Power Supply (Fuse Holder 10A)", "MISSING_PSU_CURRENT"),
            ("5V Power Supply (6A OCP)", "MISSING_PSU_CURRENT"),
            ("5V 2A DC Jack Power Supply (6A OCP)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Barrel Jack Power Supply (18AWG cable, 10A rated)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2A DC Barrel Power Supply, up to 6A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 2-5A Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("12-5V 5A Power Supply", "WRONG_PSU_VOLTAGE"),
            ("5V 5A Power Supply 12Vout", "WRONG_PSU_VOLTAGE"),
            ("5V 0,005,000mA Power Supply", "MISSING_PSU_CURRENT"),
            ("5V 5A PSU (NOT 24V or 12V 5A 5.5x2.1mm Barrel)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU (NOT 24V or 12V 5A DC/DC Buck)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU (NOT 24V and 12V AC/DC Converter)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU (not 3.3V or 12V 5A outputs)", "WRONG_PSU_VOLTAGE"),
            ("5V 5A PSU (not 3.3V or 12V 5A, output)", "WRONG_PSU_VOLTAGE"),
        )
    ):
        rows = _load_repo_bom_rows()
        rows[4][2] = bad_item
        rows[4][3] = "PSU-GENERIC"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r12_psu_bad_{idx}.csv", rows))
        assert not rep.ok, (bad_item, rep.issues)
        assert exp_code in {i.code for i in rep.issues}, (bad_item, exp_code, rep.issues)

    # CARBON-3: malformed leading-zero multi-comma tokens never crash CLI --json or validate_manifest
    rows_mc = _load_repo_bom_rows()
    rows_mc[4][2] = "5V 0,005,000mA Power Supply"
    rows_mc[4][3] = "PSU-GENERIC"
    mc_csv = _write_bom_csv(tmp_path / "r12_multicomma.csv", rows_mc)
    proc_mc = subprocess.run(
        [sys.executable, str(VERIFY_SERVOS_PATH), "--bom", str(mc_csv), "--json"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_mc.returncode == 1, (proc_mc.returncode, proc_mc.stdout, proc_mc.stderr)
    payload_mc = json.loads(proc_mc.stdout)
    assert payload_mc["validation"]["ok"] is False
    rep_man = vs.validate_manifest(
        {
            "revision": "SO-101",
            "driver_boards": 2,
            "power_supplies_5v": 2,
            "psu_voltage_v": 5.0,
            "usb_camera": True,
            "servos": [
                {
                    "arm": s.arm,
                    "joint_idx": s.joint_idx,
                    "servo_id": s.servo_id,
                    "variant": "STS3215-C001 (0,100,000V)" if i == 0 else s.required_variant,
                    "voltage_v": 7.4,
                }
                for i, s in enumerate(vs.CANONICAL_JOINTS)
            ],
        }
    )
    assert isinstance(rep_man.ok, bool)

    # NEON-R11-8 & CARBON-2: EU decimal "up to 20,0V" passes; active 20V PD trigger/sink SKUs fail
    assert vs._is_passive_usb_data_cable("USB-C Data Cable up to 20,0V 1m", "USBC-20V")
    rows_eu = _load_repo_bom_rows()
    for row in rows_eu:
        if row[0] == "SO101-WIR-01":
            row[2] = "USB-C Data Cable up to 20,0V 1m"
            row[3] = "USBC-20V"
    assert vs.validate_bom_csv(_write_bom_csv(tmp_path / "r12_usbc_eu.csv", rows_eu)).ok

    for idx, (bad_usbc, bad_pn) in enumerate(
        (
            ("USB-C to USB-C Data Cable 20V 5A 1m", "USBC-PD-20V"),
            ("USB-C Data Cable 20V 5A 1m", "CH224K-20V"),
            ("USB-C Data Cable 20V 5A 1m", "HUSB238-20V"),
            ("USB-C Data Cable 20V 5A 1m", "IP2721-20V"),
            ("USB-C Data Cable 20V 5A 1m", "PD-SINK-20V"),
            ("USB-C Data Cable 1m", "PD-20V"),
            ("USB-C Data Cable 1m", "CBL-20V"),
        )
    ):
        assert not vs._is_passive_usb_data_cable(bad_usbc, bad_pn), (bad_usbc, bad_pn)
        rows = _load_repo_bom_rows()
        for row in rows:
            if row[0] == "SO101-WIR-01":
                row[2] = bad_usbc
                row[3] = bad_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r12_pd_{idx}.csv", rows))
        assert not rep.ok, (bad_usbc, bad_pn, rep.issues)

    # CARBON-4: standalone WS-25514 rows with "for STS3215" / "(compatible with STS3215)" pass
    for idx, compat_drv in enumerate(
        (
            "Waveshare Bus Servo Adapter (A) for STS3215 Servos",
            "Waveshare Bus Servo Adapter (A) (compatible with STS3215)",
        )
    ):
        assert vs._is_driver_board_row(compat_drv, "WS-25514"), compat_drv
        assert not vs._is_servo_row(compat_drv, "WS-25514"), compat_drv
        rows = _load_repo_bom_rows()
        rows[3][2] = compat_drv
        rows[3][3] = "WS-25514"
        assert vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r12_drv_ok_{idx}.csv", rows)).ok

    # OPUS-R11-2 & NEON-R11-3: driver+servo bundles in item (any delimiter) or part_number FAIL
    for idx, (kit_item, kit_pn) in enumerate(
        (
            ("Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter A)", "WS-25514+SCS0009-C013"),
            ("Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter A)", "WS-25514+STS3215"),
            ("Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter A)", "WS-25514+STS3215-C001"),
            ("WS-25514 Bus Servo Adapter x 6 STS3215-C013 Servo", "WS-25514"),
            ("Waveshare Bus Servo Adapter (A) Kit: 6x STS3215-C013 Servos", "WS-25514"),
            ("WS-25514 Bus Servo Adapter | 6x STS3215-C013 Servo", "WS-25514"),
            ("WS-25514 Bus Servo Adapter / 6x STS3215-C013 Servo", "WS-25514"),
            ("WS-25514 Bus Servo Adapter w. 6x STS3215-C013 Servo", "WS-25514"),
            ("WS-25514 Bus Servo Adapter x 6 STS3215-C018 Servo", "WS-25514"),
            ("Waveshare Bus Servo Adapter (A) Kit: 6x STS3215-C018 Servos", "WS-25514"),
            ("WS-25514 Bus Servo Adapter | 6x STS3215-C018 Servo", "WS-25514"),
        )
    ):
        assert not vs._is_driver_board_row(kit_item, kit_pn), (kit_item, kit_pn)
        assert vs._is_servo_row(kit_item, kit_pn), (kit_item, kit_pn)
        rows = _load_repo_bom_rows() + [
            [
                f"SO101-R12-KIT-{idx}",
                "electronics",
                kit_item,
                kit_pn,
                "1",
                "89.99",
                "89.99",
                "Shop",
                "https://example.com/kit",
                "5",
                "not_ordered",
                "",
                "R12 bundle regression",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r12_kit_{idx}.csv", rows))
        assert not rep.ok, (kit_item, kit_pn, rep.issues)

    # OPUS-R11-6 / NEON-R12-8 / OPUS-R12-10: time in-memory parser separately from disk CSV I/O
    # so loaded hosts never flake on disk jitter while still catching any non-linear backtracking.
    base_rows = _load_repo_bom_rows()
    for idx, huge_item in enumerate(
        (
            "5V" + " " * 50_000 + "x",
            "12V" + " OR 12V" * 6_000 + " NOT SUPPORTEDX",
        )
    ):
        t0 = time.perf_counter()
        vs._strip_negated_voltages(huge_item)
        parse_ms = (time.perf_counter() - t0) * 1000.0
        assert parse_ms < 500.0, (idx, parse_ms)

        rows = [list(r) for r in base_rows]
        rows[4][2] = huge_item
        csv_path = _write_bom_csv(tmp_path / f"r12_redos_{idx}.csv", rows)
        rep = vs.validate_bom_csv(csv_path)
        assert not rep.ok and "FIELD_TOO_LONG" in {i.code for i in rep.issues}


def test_r13_psu_current_ranges_components_and_ws25514_forbidden_bundles(tmp_path: Path) -> None:
    # NEON-R12-2, CARBON-R12-1, OPUS-R12-2: amp ranges on non-output qualifiers, parenthesized
    # connector/cable ratings, and all 23 Opus R12 non-continuous wordings MUST FAIL.
    base_rows = _load_repo_bom_rows()
    must_fail_psu = (
        ("5V Power Supply (6A-8A peak)", "MISSING_PSU_CURRENT"),
        ("5V Power Supply (6A/8A OCP)", "MISSING_PSU_CURRENT"),
        ("5V Power Supply (6A-8A surge)", "MISSING_PSU_CURRENT"),
        ("5V Power Supply (6A-8A fuse)", "MISSING_PSU_CURRENT"),
        ("5V Power Supply (6A-8A inrush)", "MISSING_PSU_CURRENT"),
        ("5V 5A (DC barrel jack)", "MISSING_PSU_CURRENT"),
        ("5V DC Power Supply, 5A (DC barrel jack)", "MISSING_PSU_CURRENT"),
        ("5V Wall Adapter, 10A [cable]", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A (pk)", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A momentary", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A for 10 s", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A short-term", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A (10 s)", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A @ 50% duty", "MISSING_PSU_CURRENT"),
        ("5V 2 to 5A Power Supply", "INSUFFICIENT_PSU_CURRENT"),
        ("Dual USB 5V 6A Charger", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A cable rating", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A AWG wire", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 18AWG 6A", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A-rated 5.5x2.1mm barrel", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A rated 5.5x2.1mm barrel", "MISSING_PSU_CURRENT"),
        ("5V Power Supply with 6A switch", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A switch", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A rocker switch", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A terminal block", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A screw terminal", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A relay", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A MOSFET", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A diode", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A charger IC", "MISSING_PSU_CURRENT"),
        ("5V Power Supply 6A battery", "MISSING_PSU_CURRENT"),
    )
    for idx, (bad_item, exp_code) in enumerate(must_fail_psu):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_item
        rows[4][3] = "MEANWELL-01"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r13_psu_bad_{idx}.csv", rows))
        assert not rep.ok, (bad_item, rep.issues)
        assert exp_code in {i.code for i in rep.issues}, (bad_item, exp_code, rep.issues)

    # NEON-R12-2, NEON-R12-6, CARBON-R12-1: legitimate continuous 5V 5A supply wordings MUST PASS
    must_pass_psu = (
        "Power Supply (5V),5A",
        "Power Supply (5V),5A DC Barrel",
        "5V @ 5A DC Barrel Jack",
        "5V x 5A DC Barrel Jack",
        "5V: 5A DC Barrel Jack",
        "5V = 5A barrel jack",
        "5V DC Barrel Jack 5A Power Supply",
        "5V DC Barrel Jack, 5A Power Supply",
        "5V Barrel Jack 5A Power Supply",
        "5V barrel-jack 5A adapter",
        "5V 5A (T3.15A)",
        "AC 50/60Hz (1.5A), 5V 5A",
        "100-240V AC 50/60Hz (1.5A), Output 5V 5A",
        "5V 5A Power Supply (1A-2A AC input)",
        "5V 5A (NOT 12V / 24V) DC Power Supply",
    )
    for idx, ok_item in enumerate(must_pass_psu):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_item
        rows[4][3] = "MEANWELL-01"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r13_psu_ok_{idx}.csv", rows))
        assert rep.ok, (ok_item, rep.issues)

    # NEON-R12-3: WS-25514 compatibility clauses never swallow comma/and/slash bundled servos
    for idx, bad_drv in enumerate(
        (
            "WS-25514 for STS3215, SCS0009-C013",
            "WS-25514 for STS3215 and C013",
            "WS-25514 for STS3215 / C013",
            "WS-25514 for STS3215, C001 (6 pcs)",
        )
    ):
        assert not vs._is_driver_board_row(bad_drv, "WS-25514"), bad_drv
        assert vs._is_servo_row(bad_drv, "WS-25514"), bad_drv
        rows = [list(r) for r in base_rows]
        rows[3][2] = bad_drv
        rows[3][3] = "WS-25514"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r13_drv_bad_{idx}.csv", rows))
        assert not rep.ok, (bad_drv, rep.issues)


def test_r14_tight_vx_multiport_usb_compat_bundles_glued_c013_and_psu_edges(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    # NEON-R13-1: compact Vx ratings (12Vx5A, 12Vx1, 5Vx5A) parsed cleanly without matching L5VX1
    assert vs._extract_volts("L5VX1") == []
    assert vs._extract_volts("ADC5V") == []
    assert vs._extract_volts("DC5V") == [5.0]
    assert vs._extract_volts("5Vx5A") == [5.0]
    assert vs._extract_volts("5VX5A") == [5.0]
    assert vs._extract_volts("12Vx5A") == [12.0]
    assert vs._extract_volts("12Vx1") == [12.0]

    rows_12vx = [list(r) for r in base_rows]
    rows_12vx[4][2] = "5V 5A / 12Vx5A Dual-Rail Power Supply"
    rows_12vx[4][3] = "PSU-DUAL"
    rep_12vx = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r14_12vx_psu.csv", rows_12vx))
    assert not rep_12vx.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_12vx.issues}

    rows_12vx_only = [list(r) for r in base_rows]
    rows_12vx_only[4][2] = "12Vx5A DC Power Supply"
    rows_12vx_only[4][3] = "PSU-01"
    rep_12vx_only = vs.validate_bom_csv(
        _write_bom_csv(tmp_path / "r14_12vx_only.csv", rows_12vx_only)
    )
    assert not rep_12vx_only.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_12vx_only.issues}

    rows_srv_12vx = [list(r) for r in base_rows]
    rows_srv_12vx[0][2] = "Feetech STS3215-C001 Smart Bus Servo (7.4V, 12Vx1, 1/345)"
    rows_srv_12vx[0][3] = "STS3215-C001"
    rep_srv_12vx = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r14_12vx_srv.csv", rows_srv_12vx))
    assert not rep_srv_12vx.ok and (
        {"FORBIDDEN_12V_C047", "WRONG_SERVO_VOLTAGE"} & {i.code for i in rep_srv_12vx.issues}
    )

    rows_5vx = [list(r) for r in base_rows]
    rows_5vx[4][2] = "5Vx5A DC Power Supply"
    rows_5vx[4][3] = "PSU-01"
    rep_5vx = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r14_5vx_ok.csv", rows_5vx))
    assert rep_5vx.ok, rep_5vx.issues

    # NEON-R13-2 / CARBON-R13-3 / OPUS-R13-12: multi-port USB supplies fail closed regardless of noun/plural/10+/Type-C/USBC
    multi_usb_bad = (
        ("5V 6A USB Charger (2 Ports)", "USB-2P"),
        ("5V 8A 4-Ports USB Wall Charger", "USB-4P"),
        ("5V 10A 10-Port USB Charging Station", "USB-10P"),
        ("Dual Type-C 5V 6A Charger", "USBC-2P"),
        ("2-Port USBC 5V 6A Wall Charger", "USBC-2P"),
        ("5V 6A USB Power Adapter (2 Outputs)", "USB-2O"),
        ("5V 6A USB-C Charger (2 Ports)", "USBC-2P"),
        ("Dual USB 5V 6A Power Supply", "MEANWELL-01"),
        ("2-Port USB 5V 6A Power Supply", "MEANWELL-01"),
        ("Multi-Port USB 5V 6A Adapter", "MEANWELL-01"),
        ("Dual USB Power Supply 5V 6A", "GENERIC-PSU"),
        ("Quad USB PSU 5V 8A", "GENERIC-PSU"),
        ("Dual USB Wall Wart 5V 6A", "GENERIC-PSU"),
        ("2-Port USB Power Supply 5V 6A", "GENERIC-PSU"),
    )
    for idx, (bad_item, pn) in enumerate(multi_usb_bad):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_item
        rows[4][3] = pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r14_usb_bad_{idx}.csv", rows))
        assert not rep.ok, (bad_item, rep.issues)
        assert "MISSING_PSU_CURRENT" in {i.code for i in rep.issues}, (bad_item, rep.issues)

    # OPUS-R13-14: explicit per-port escape passes, and two-pass suffix-first/prefix-first amp extraction
    for idx, (ok_item, pn) in enumerate(
        (
            ("Dual USB Charger 5V 6A, 6A per port", "USB-PERPORT"),
            ("5V 5A Single-Port DC Power Supply", "PSU-1P"),
            ("5V Power Supply 6A peak 5A continuous", "PSU-PASS2"),
            ("5V Power Supply 5A Peak 6A", "PSU-PASS1"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_item
        rows[4][3] = pn
        rows[4][8] = "https://example.com/psu-5v-5a"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r14_usb_ok_{idx}.csv", rows))
        assert rep.ok, (ok_item, rep.issues)

    # Distinguishes prefix-first ("4A Peak 6A" -> min 4A) vs suffix-first ("6A peak 4A continuous" -> min 4A):
    # both MUST fail validate_bom_csv with INSUFFICIENT_PSU_CURRENT.
    for idx, low_cont_item in enumerate(
        (
            "5V Power Supply 6A peak 4A continuous",
            "5V Power Supply 4A Peak 6A",
        )
    ):
        assert min(vs._extract_output_amps(low_cont_item)) == 4.0, low_cont_item
        rows = [list(r) for r in base_rows]
        rows[4][2] = low_cont_item
        rows[4][3] = "PSU-LOWCONT"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r14_pass_diff_{idx}.csv", rows))
        assert not rep.ok and "INSUFFICIENT_PSU_CURRENT" in {i.code for i in rep.issues}, (
            low_cont_item,
            rep.issues,
        )

    # NEON-R13-3 / CARBON-R13-3: _SERVO_COMPAT_CLAUSE_RE never strips compat clauses before bundle cues
    bundled_driver_rows = (
        ("Waveshare Bus Servo Adapter (A) for STS3215 x 6", "WS-25514"),
        ("Waveshare Bus Servo Adapter (A) for STS3215 (6 pcs)", "WS-25514"),
        ("Waveshare Bus Servo Adapter (A) for STS3215 + 6 servos", "WS-25514"),
        ("Waveshare Bus Servo Adapter (A) for STS3215 w/ 6 servos", "WS-25514"),
        ("Waveshare Bus Servo Adapter (A) for STS3215-C001 x 6", "WS-25514"),
        ("Waveshare Bus Servo Adapter (A) for STS3215 x 2 servos", "WS-25514"),
        ("WS-25514 for STS3215 (includes 2 servos)", "WS-25514"),
        ("WS-25514 compatible with STS3215 (with 6 servos)", "WS-25514"),
        ("WS-25514 for SCS0009 (pack of 4)", "WS-25514"),
        ("WS-25514 for STS3215, includes 2 servos", "WS-25514"),
        ("Waveshare Bus Servo Adapter (A) (includes 2 servos)", "WS-25514"),
    )
    for idx, (bad_drv, pn) in enumerate(bundled_driver_rows):
        assert not vs._is_driver_board_row(bad_drv, pn), bad_drv
        assert vs._is_servo_row(bad_drv, pn), bad_drv
        rows = [list(r) for r in base_rows]
        rows[3][2] = bad_drv
        rows[3][3] = pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r14_drv_bundle_{idx}.csv", rows))
        assert not rep.ok, (bad_drv, rep.issues)

    # Pure compatibility clauses and board-only packs still pass cleanly
    for idx, ok_drv in enumerate(
        (
            "Waveshare Bus Servo Adapter (A) for STS3215 Servos",
            "Waveshare Bus Servo Adapter (A) (compatible with STS3215)",
            "Waveshare Bus Servo Adapter (A) (2-pack)",
        )
    ):
        assert vs._is_driver_board_row(ok_drv, "WS-25514"), ok_drv
        assert not vs._is_servo_row(ok_drv, "WS-25514"), ok_drv

    # OPUS-R13-13: glued C013 caught identically to C047 in both part_number and item
    for idx, (drv_item, drv_pn) in enumerate(
        (
            ("Waveshare Serial Bus Servo Driver Board", "WS-25514C013"),
            ("Waveshare Serial Bus Servo Driver Board + SCS0009C013", "WS-25514"),
            ("Waveshare Serial Bus Servo Driver Board", "WS-25514C047"),
        )
    ):
        assert not vs._is_driver_board_row(drv_item, drv_pn), (drv_item, drv_pn)
        rows = [list(r) for r in base_rows]
        rows[3][2] = drv_item
        rows[3][3] = drv_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r14_glued_forb_{idx}.csv", rows))
        assert not rep.ok, (drv_item, drv_pn, rep.issues)
        codes = {i.code for i in rep.issues}
        assert "MISSING_DRIVER_BOARD" in codes, (drv_item, drv_pn, codes)
        assert ("FORBIDDEN_12V_C047" in codes) or ("FORBIDDEN_VARIANT" in codes), (
            drv_item,
            drv_pn,
            codes,
        )

    # NEON-R13-5: accessory barrel-cable bypass closed; IEC fuse 250V & (AC 50/60Hz) (1.5A) pass
    for idx, bad_cable_psu in enumerate(
        (
            "5V Power Supply with 5V 5A barrel cable",
            "5V Power Supply with 5V 10A barrel cable",
            "5V Power Supply w/ 5V 10A barrel cable",
            "5V Power Supply + 5V 10A 5.5x2.1mm barrel cable",
            "5V Power Supply (F5A/250V)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_cable_psu
        rows[4][3] = "PSU-NOAMP"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r14_cable_bad_{idx}.csv", rows))
        assert not rep.ok, (bad_cable_psu, rep.issues)
        assert "MISSING_PSU_CURRENT" in {i.code for i in rep.issues}, (bad_cable_psu, rep.issues)

    for idx, ok_edge_psu in enumerate(
        (
            "5V 5A DC Power Supply (T3.15A/250V fuse)",
            "5V 5A DC Power Supply (T3.15A 250V)",
            "5V 5A DC Power Supply (F5A/250V)",
            "5V 5A DC Power Supply (T3.15A/125V fuse)",
            "5V 5A DC Power Supply (AC 50/60Hz) (1.5A)",
            "5V 5A DC Barrel Jack",
            "5V 5A Power Supply with 5V 10A barrel cable",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_edge_psu
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r14_edge_ok_{idx}.csv", rows))
        assert rep.ok, (ok_edge_psu, rep.issues)


def test_r15_glued_12v_port_topology_asins_compat_bundles_and_uniform_forbidden_guard(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    # OPUS-R14-5 & CARBON-R14-2: glued 12V tokens (2x12V, PSU12V5A, SERVO12V, 12Vx.5A) fail closed,
    # while 1x5V passes and L5VX1 / ADC5V remain non-voltage tokens.
    for tok12 in (
        "2x12V",
        "1x12V",
        "6x12V",
        "PSU12V5A",
        "SMPS12V",
        "SMPS12V-5A",
        "ACDC12V",
        "OutputDC12V",
        "Voltage12V",
        "SERVO12V",
        "12Vx.5A",
        "12Vx,5A",
    ):
        assert 12.0 in vs._extract_volts(tok12), tok12
        assert vs._TWELVE_V_RE.search(tok12) is not None, tok12
    assert vs._extract_volts("1x5V") == [5.0]
    assert vs._extract_volts("L5VX1") == []
    assert vs._extract_volts("ADC5V") == []

    for idx, (psu_item, psu_pn) in enumerate(
        (
            (base_rows[4][2], "PSU12V5A"),
            (base_rows[4][2], "SMPS12V-5A"),
            ("5V 5A + 2x12V Dual Output Power Supply", "PSU-DUAL"),
            ("5V 5A Power Supply / 1x12V 6A rail", "PSU-DUAL"),
            ("Power Supply 2x12V 5A", "PSU-5V-5A-5521"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = psu_item
        rows[4][3] = psu_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r15_glued12_psu_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            psu_item,
            psu_pn,
            rep.issues,
        )

    for idx, (srv_item, srv_pn) in enumerate(
        (
            ("Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345) 6x12V", "STS3215-C001"),
            ("Feetech STS3215-C001 (7.4V / 12Vx.5A, 1/345)", "STS3215-C001"),
            ("Feetech STS3215-C001 (7.4V, 1/345)", "STS3215-C001-SERVO12V"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[0][2] = srv_item
        rows[0][3] = srv_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r15_glued12_srv_{idx}.csv", rows))
        assert not rep.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep.issues}, (
            srv_item,
            srv_pn,
            rep.issues,
        )
    assert vs.normalize_variant("STS3215-C001 SERVO12V") == "C047"

    rows_1x5v = [list(r) for r in base_rows]
    rows_1x5v[4][2] = "Power Supply 1x5V 5A"
    rows_1x5v[4][3] = "PSU-5V5A"
    rep_1x5v = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r15_1x5v_ok.csv", rows_1x5v))
    assert rep_1x5v.ok, rep_1x5v.issues

    # NEON-R14-1, CARBON-R14-2, OPUS-R14-7: multi-port USB shared-current, per-port under-rated,
    # unrated barrel-cable PSUs, and negated amps all fail closed.
    for idx, (bad_psu, expected_code) in enumerate(
        (
            ("5V 6A Dual USB Power Supply (up to 3A per port)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 6A Dual USB Power Supply, up to 3A per port", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 6A Dual USB Charger (up to 2.4A per port)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 6A 2-Port USB-C Power Supply (up to 3A each port)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 6A USB-A + USB-C Power Supply", "MISSING_PSU_CURRENT"),
            ("5V 6A USB-A and USB-C Charger", "MISSING_PSU_CURRENT"),
            ("5V 6A USB-C + USB-A Wall Adapter", "MISSING_PSU_CURRENT"),
            ("5V 6A USB-C / USB-A Power Supply", "MISSING_PSU_CURRENT"),
            ("5V 6A 1x USB-A + 1x USB-C Power Supply", "MISSING_PSU_CURRENT"),
            ("USB Charger 5V 6A (USB-A + USB-C)", "MISSING_PSU_CURRENT"),
            ("Dual USB3 5V 6A Power Supply (5.5x2.1mm adapter)", "MISSING_PSU_CURRENT"),
            ("Dual USB2.0 5V 6A Power Supply", "MISSING_PSU_CURRENT"),
            ("Six-Port USB 5V 10A Power Supply (5.5x2.1mm)", "MISSING_PSU_CURRENT"),
            ("Multiport USB Charger 5V 6A", "MISSING_PSU_CURRENT"),
            ("GaN 3-Port Charger 5V 6A", "MISSING_PSU_CURRENT"),
            ("5V DC Power Supply (5V 5A barrel cable)", "MISSING_PSU_CURRENT"),
            ("5V DC Power Supply, 5V 5A barrel cable", "MISSING_PSU_CURRENT"),
            ("5V DC Power Supply - 5V 5A barrel cable", "MISSING_PSU_CURRENT"),
            ("5V Power Supply with a 5V 10A barrel cable", "MISSING_PSU_CURRENT"),
            ("5V Power Supply, 5V 10A barrel cable", "MISSING_PSU_CURRENT"),
            ("5V Power Supply (5V 10A barrel cable included)", "MISSING_PSU_CURRENT"),
            ("5V Power Supply (no 5A)", "MISSING_PSU_CURRENT"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_psu
        rows[4][3] = "PSU-TEST"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r15_psu_bad_{idx}.csv", rows))
        assert not rep.ok and expected_code in {i.code for i in rep.issues}, (
            bad_psu,
            expected_code,
            rep.issues,
        )

    # OPUS-R14-6 & NEON-R14-8: routine adjectives ("Multi-Protection", "double insulated") and
    # parenthesized AC-mains input currents (AC 100-240V) (1.5A) MUST PASS.
    for idx, ok_psu in enumerate(
        (
            "5V 6A USB Power Supply Multi-Protection",
            "5V 6A USB Power Supply double insulated",
            "5V 5A Power Supply (AC 100-240V) (1.5A)",
            "5V 5A Power Supply (100-240VAC) (1.5A)",
            "Dual USB Charger 5V 6A, 6A per port",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_psu
        rows[4][3] = "PSU-OK"
        rows[4][8] = "https://example.com/psu-5v-5a"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r15_psu_ok_{idx}.csv", rows))
        assert rep.ok, (ok_psu, rep.issues)

    # OPUS-R14-6, OPUS-R15-4 & CARBON-1 (R25): ASIN masking is scoped strictly to Amazon URL paths.
    assert vs._find_forbidden_variants("B0C013KQ7Z") == set()
    assert vs._find_forbidden_variants("B01234C013") == {"C013"}
    assert vs._find_forbidden_variants_in_url("https://www.amazon.com/dp/B01234C013") == set()
    assert vs._find_forbidden_variants("HSI-C013A") == set()
    assert vs._find_forbidden_variants("HTTPS://AMAZON.COM/DP/B0C013KQ7Z") == set()
    assert vs._find_forbidden_variants("HTTPS://WWW.AMAZON.COM/DP/B0C047KQ7Z") == set()
    assert vs._find_forbidden_variants("STS3215-C013") == {"C013"}
    assert vs._find_forbidden_variants("WS-25514C013") == {"C013"}
    assert vs._find_forbidden_variants("B0C047KQ7Z") == {"C047"}

    rows_asin = [list(r) for r in base_rows]
    vision_idx = next(i for i, r in enumerate(rows_asin) if r[1].lower() == "vision")
    rows_asin[vision_idx][3] = "B0C013KQ7Z"
    rep_asin = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r15_asin_ok.csv", rows_asin))
    assert rep_asin.ok, rep_asin.issues
    assert rep_asin.summary["total_servos_observed"] == 12
    assert rep_asin.summary["usb_camera"] is True

    rows_hw = [list(r) for r in base_rows]
    rows_hw.append(
        [
            "SO101-HW-99",
            "hardware",
            "M3 Heat-Set Insert Pack",
            "HSI-C013A",
            "1",
            "8.00",
            "8.00",
            "Amazon",
            "https://example.com",
            "3",
            "not_ordered",
            "",
            "",
        ]
    )
    rep_hw = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r15_hw_c013a_ok.csv", rows_hw))
    assert rep_hw.ok, rep_hw.issues
    assert rep_hw.summary["total_servos_observed"] == 12

    # NEON-R14-2 & OPUS-R14-11: forbidden C047 / C013 caught uniformly across power, passive power,
    # wiring, hardware, and accessory rows (killing m11 deletion mutants).
    for idx, (cat, item_txt, pn_txt, exp_code) in enumerate(
        (
            ("power", "5V 5A Power Supply for STS3215-C047", "PSU-5V5A", "FORBIDDEN_12V_C047"),
            ("power", "5V 5A Power Supply", "PSU-5V5A-C047", "FORBIDDEN_12V_C047"),
            ("power", "5V 5A Power Supply for SCS0009-C013", "PSU-5V5A", "FORBIDDEN_VARIANT"),
            ("power", "5V Barrel Splitter for STS3215-C047", "SPL-5V", "FORBIDDEN_12V_C047"),
            ("wiring", "Servo extension cable for STS3215-C013", "CAB-EXT-01", "FORBIDDEN_VARIANT"),
            ("wiring", "Servo extension cable for STS3215-C047", "CAB-EXT-02", "FORBIDDEN_12V_C047"),
            ("hardware", "Mounting bracket for STS3215-C013", "BRK-01", "FORBIDDEN_VARIANT"),
            ("accessories", "Spare horn kit C047", "HORN-01", "FORBIDDEN_12V_C047"),
        )
    ):
        rows = [list(r) for r in base_rows]
        if cat == "power" and "Splitter" not in item_txt:
            rows[4][2] = item_txt
            rows[4][3] = pn_txt
        else:
            rows.append(
                [
                    f"SO101-FORB-{idx}",
                    cat,
                    item_txt,
                    pn_txt,
                    "1",
                    "5.00",
                    "5.00",
                    "Shop",
                    "https://example.com",
                    "3",
                    "not_ordered",
                    "",
                    "",
                ]
            )
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r15_forb_row_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (
            cat,
            item_txt,
            pn_txt,
            rep.issues,
        )

    # NEON-R14-4, CARBON-R14-2, OPUS-R14-7c: unparenthesized quantity/pack suffixes and spelled /
    # passive / starter-set servo bundles on driver-board rows MUST NOT pass as standalone boards.
    for idx, bad_drv in enumerate(
        (
            "Waveshare Bus Servo Adapter (A) for STS3215 6x",
            "Waveshare Bus Servo Adapter (A) for STS3215 6pcs",
            "Waveshare Bus Servo Adapter (A) for STS3215 6 pcs",
            "Waveshare Bus Servo Adapter (A) for STS3215 6 pieces",
            "Waveshare Bus Servo Adapter (A) for STS3215 6 units",
            "Waveshare Bus Servo Adapter (A) for STS3215-C001 6-pack",
            "Waveshare Bus Servo Adapter (A) for STS3215-C001 6 pack",
            "Waveshare WS-25514 (for STS3215) 6 pcs",
            "Waveshare Bus Servo Adapter (A) for STS3215 Servos, includes six servos",
            "Waveshare Bus Servo Adapter (A) for STS3215 Servos (servos included)",
            "Waveshare Bus Servo Adapter (A) for STS3215 Servos plus six servos",
            "Waveshare Bus Servo Adapter (A) for STS3215 Servos, 6 pcs servo",
            "Waveshare Bus Servo Adapter (A) for STS3215 Servos Starter Set",
        )
    ):
        assert not vs._is_driver_board_row(bad_drv, "WS-25514"), bad_drv
        assert vs._is_servo_row(bad_drv, "WS-25514"), bad_drv
        rows = [list(r) for r in base_rows]
        rows[3][2] = bad_drv
        rows[3][3] = "WS-25514"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r15_drv_bundle_{idx}.csv", rows))
        assert not rep.ok, (bad_drv, rep.issues)


def test_r16_ac_output_per_port_qualifiers_unified_glued_volts_sku_hygiene_and_mutant_pins(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    # NEON-R15-1: reject ALL AC-output (5V AC, AC 5V, 5V AC/AC, 120V AC to 5V AC, 5V~) and
    # dual-rail VAC (5V 5A / 12VAC, 5V 5A / 24VAC) supplies while keeping valid AC/DC supplies passing.
    for idx, (ac_item, ac_pn) in enumerate(
        (
            ("5V AC 5A Power Supply", "PSU-5VAC"),
            ("AC 5V 5A Power Supply", "PSU-AC5V"),
            ("5V AC/AC 5A Power Adapter", "PSU-ACAC"),
            ("5V AC-AC 5A Wall Adapter", "PSU-ACAC2"),
            ("5V AC-AC Wall Adapter 5A", "PSU-5V5A"),
            ("120V AC to 5V AC 5A Power Supply", "XFMR-5V"),
            ("5V~ 5A Power Supply", "PSU-TILDE"),
            ("5V 5A / 12VAC Power Supply", "PSU-MIX12"),
            ("5V 5A / 24VAC Power Supply", "PSU-MIX24"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ac_item
        rows[4][3] = ac_pn
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r16_ac_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            ac_item,
            ac_pn,
            rep.issues,
        )
        assert not any("[5.0] V" in i.message for i in rep.issues), rep.issues

    # AC-output rejected on passive power accessory, other hardware, and actuator rows too.
    rows_ac_acc = [list(r) for r in base_rows]
    rows_ac_acc.append(
        [
            "SO101-PWR-99",
            "power",
            "5V AC Barrel Splitter Cable",
            "SPL-5VAC",
            "1",
            "4.00",
            "4.00",
            "Shop",
            "https://example.com",
            "3",
            "not_ordered",
            "",
            "",
        ]
    )
    rep_ac_acc = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_ac_acc.csv", rows_ac_acc))
    assert not rep_ac_acc.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_ac_acc.issues}

    rows_ac_hw = [list(r) for r in base_rows]
    rows_ac_hw.append(
        [
            "SO101-HW-98",
            "hardware",
            "Worklight 5V~ Lamp",
            "LAMP-01",
            "1",
            "6.00",
            "6.00",
            "Shop",
            "https://example.com",
            "3",
            "not_ordered",
            "",
            "",
        ]
    )
    rep_ac_hw = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_ac_hw.csv", rows_ac_hw))
    assert not rep_ac_hw.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_ac_hw.issues}

    rows_ac_act = [list(r) for r in base_rows]
    rows_ac_act[0][2] = "Feetech STS3215-C001 Smart Bus Servo (7.4V AC, 1/345)"
    rep_ac_act = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_ac_act.csv", rows_ac_act))
    assert not rep_ac_act.ok and "WRONG_SERVO_VOLTAGE" in {i.code for i in rep_ac_act.issues}

    for idx, ok_acdc in enumerate(
        (
            "100-240V AC to 5V 5A DC Power Supply",
            "AC 100-240V to DC 5V 5A Power Supply",
            "AC/DC 5V 5A Power Supply",
            "5V AC/DC 5A Power Supply",
            "5V 5A AC-DC Power Supply",
            "5V 5A Power Supply (NOT 12VAC)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_acdc
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r16_acdc_ok_{idx}.csv", rows))
        assert rep.ok, (ok_acdc, rep.issues)

    # NEON-R15-2 & CARBON-R15-2: per-port / per-channel / per-output current parser rejects
    # peak/surge/burst/inrush/input/fuse/stall/duty ratings while passing valid bench supplies.
    for idx, bad_mp in enumerate(
        (
            "Dual USB 5V 6A Power Supply (peak 5A per port)",
            "2-Port 5V 6A Power Supply (surge 5A per port)",
            "2-Port 5V 6A Power Supply (input 5A per port)",
            "2-Port 5V 6A Power Supply (fuse 5A per port)",
            "2-Port 5V 6A Power Supply (5A per port peak)",
            "2-Port 5V 6A Power Supply (3A continuous, peak 5A per port)",
            "2-Port 5V 6A Power Supply (burst 5A per port)",
            "2-Port 5V 6A Power Supply (inrush 5A per port)",
            "2-Port 5V 6A Power Supply (stall 5A per port)",
            "2-Port 5V 6A Power Supply (5A per port surge)",
            "2-Port 5V 6A Power Supply (5A per port inrush)",
            "2-Port 5V 6A Power Supply (5A per port fuse)",
            "2-Port 5V 6A Power Supply (5A per port, surge)",
            "2-Port 5V 6A Power Supply (per port: peak 5A)",
            "2-Port 5V 6A Power Supply (per port: 5A peak)",
            "2-Port 5V 6A Power Supply (5A per port for 100ms)",
            "2-Port 5V 6A Power Supply (5A per port @ 10% duty)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_mp
        rows[4][3] = "PSU-MP"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r16_mp_bad_{idx}.csv", rows))
        assert not rep.ok and "MISSING_PSU_CURRENT" in {i.code for i in rep.issues}, (
            bad_mp,
            rep.issues,
        )

    for idx, ok_mp in enumerate(
        (
            "2-Port 5V 10A Power Supply (5A per port)",
            "2-Port 5V 10A Power Supply (up to 5A per port)",
            "5V 10A 2-Channel DC Bench Power Supply (5A per channel)",
            "5V 10A Dual-Output DC Power Supply, 5A per output",
            "2-Port 5V 10A Power Supply (5A per port, 10A peak)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_mp
        rows[4][3] = "PSU-BENCH"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r16_mp_ok_{idx}.csv", rows))
        assert rep.ok, (ok_mp, rep.issues)

    rows_low_ch = [list(r) for r in base_rows]
    rows_low_ch[4][2] = "5V 10A 2-Channel DC Bench Power Supply (3A per channel)"
    rows_low_ch[4][3] = "PSU-BENCH"
    rep_low_ch = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_mp_low_ch.csv", rows_low_ch))
    assert not rep_low_ch.ok and "INSUFFICIENT_PSU_CURRENT" in {i.code for i in rep_low_ch.issues}

    # OPUS-R15-1 & NEON-R15-3: unified glued non-5V hazard detection across 12V/19V/24V without
    # an ad-hoc prefix allowlist and without self-contradictory "[5.0] V" diagnostics.
    for idx, (psu_item, psu_pn) in enumerate(
        (
            ("5V 5A DC Power Supply + ADAPTER24V", "PSU-5V5A"),
            ("5V 5A DC Power Supply (AC24V)", "PSU-5V5A"),
            ("5V 5A DC Power Supply", "BRICK24V5A"),
            ("5V 5A DC Power Supply (LAPTOP19V)", "PSU-5V5A"),
            ("5V 5A DC Power Supply (VIN24V)", "PSU-5V5A"),
            ("5V 5A DC Power Supply + ADAPTER12V", "PSU-5V5A"),
            ("5V 5A DC Power Supply", "BRICK12V5A"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = psu_item
        rows[4][3] = psu_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r16_glued_psu_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            psu_item,
            psu_pn,
            rep.issues,
        )
        assert not any("[5.0] V" in i.message for i in rep.issues), rep.issues

    for idx, hrd_tail in enumerate(("BRICK24V", "LAPTOP19V", "ADAPTER12V")):
        rows = [list(r) for r in base_rows]
        rows[6][2] = f"Table C-Clamps {hrd_tail}"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r16_glued_hrd_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            hrd_tail,
            rep.issues,
        )

    rows_act_24 = [list(r) for r in base_rows]
    rows_act_24[0][2] = "Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345) MOTOR24V"
    rep_act_24 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_act_motor24v.csv", rows_act_24))
    assert not rep_act_24.ok and "WRONG_SERVO_VOLTAGE" in {i.code for i in rep_act_24.issues}

    rows_act_12 = [list(r) for r in base_rows]
    rows_act_12[0][2] = "Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345) ADAPTER12V"
    rep_act_12 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_act_adapter12v.csv", rows_act_12))
    assert not rep_act_12.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep_act_12.issues}

    # CARBON-R15-2, NEON-R15-3 & R20: ASINs and genuine non-power peripheral SKU codes PASS,
    # while PSU/servo/electrical-context 12 V SKUs (PSU-M12V, M12V-C001) fail closed.
    for tok_non_v in (
        "B08XYZ12V9",
        "B0C12V4K7Z",
        "CAM-A12V-1080P",
        "HW-M12V",
        "HSI-A12V",
        "L12VX1",
        "ADC12V",
        "L5VX1",
        "ADC5V",
    ):
        assert vs._extract_volts(tok_non_v) == [], tok_non_v
    assert vs._extract_volts("PSU-M12V") == [12.0]
    assert vs.normalize_variant("M12V-C001") == "C047"
    assert vs.normalize_variant("B08XYZ12V9") != "C047"

    vision_idx = next(i for i, r in enumerate(base_rows) if r[1].lower() == "vision")
    for idx, safe_vis_pn in enumerate(("B08XYZ12V9", "B0C12V4K7Z", "CAM-A12V-1080P")):
        rows = [list(r) for r in base_rows]
        rows[vision_idx][3] = safe_vis_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r16_vis_ok_{idx}.csv", rows))
        assert rep.ok, (safe_vis_pn, rep.issues)

    rows_psu_m12v = [list(r) for r in base_rows]
    rows_psu_m12v[4][2] = "5V 5A DC Power Supply"
    rows_psu_m12v[4][3] = "PSU-M12V"
    rep_psu_m12v = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_psu_m12v.csv", rows_psu_m12v))
    assert not rep_psu_m12v.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_psu_m12v.issues}

    rows_hw_m12v = [list(r) for r in base_rows]
    rows_hw_m12v.append(
        [
            "SO101-HW-99",
            "hardware",
            "M12V standoff kit",
            "HW-M12V",
            "1",
            "5.00",
            "5.00",
            "Amazon",
            "https://example.com",
            "3",
            "not_ordered",
            "",
            "",
        ]
    )
    rep_hw_m12v = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_hw_m12v.csv", rows_hw_m12v))
    assert rep_hw_m12v.ok, rep_hw_m12v.issues

    sample_manifest = vs.build_sample_manifest()
    sample_manifest["servos"][0]["variant"] = "M12V-C001"
    rep_manifest_m12v = vs.validate_manifest(sample_manifest)
    assert not rep_manifest_m12v.ok and "FORBIDDEN_12V_C047" in {
        i.code for i in rep_manifest_m12v.issues
    }

    # CARBON-R15-2: explicit BOM row["url"] scanning catches C047/C013 purchase links while
    # allowing harmless Amazon ASIN URLs (/dp/B0C047KQ7Z).
    for idx, (row_idx, bad_url, exp_code) in enumerate(
        (
            (0, "https://www.feetechrc.com/STS3215-C047-12V.html", "FORBIDDEN_12V_C047"),
            (0, "https://www.amazon.com/s?k=STS3215-C047", "FORBIDDEN_12V_C047"),
            (0, "https://www.seeedstudio.com/SCS0009-C013.html", "FORBIDDEN_VARIANT"),
            (3, "https://www.feetechrc.com/STS3215-C047.html", "FORBIDDEN_12V_C047"),
            (4, "https://www.feetechrc.com/STS3215-C047.html", "FORBIDDEN_12V_C047"),
            (6, "https://www.seeedstudio.com/STS3215-C013.html", "FORBIDDEN_VARIANT"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[row_idx][8] = bad_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r16_bad_url_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (
            row_idx,
            bad_url,
            rep.issues,
        )

    rows_asin_url = [list(r) for r in base_rows]
    rows_asin_url[vision_idx][8] = "https://www.amazon.com/dp/B0C047KQ7Z"
    rep_asin_url = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_asin_url_ok.csv", rows_asin_url))
    assert rep_asin_url.ok, rep_asin_url.issues

    # OPUS-R15-4: single-layer discriminators pinning S6, S7, S8, S9, and S10 individually.
    for idx, one_layer_bad in enumerate(
        (
            # S6: earlier PSU noun + voltage, no punct/bracket/preposition
            "5V DC Power Supply 5V 5A barrel cable",
            # S7: clause punctuation, no earlier voltage/bracket/preposition
            "Mean Well LRS-50-5 PSU, 5V 5A barrel cable",
            # S8: open bracket, no earlier voltage/punct/preposition
            "Mean Well LRS-50-5 PSU (5V 5A barrel cable)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = one_layer_bad
        rows[4][3] = "PSU-TEST"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r16_s678_{idx}.csv", rows))
        assert not rep.ok and "MISSING_PSU_CURRENT" in {i.code for i in rep.issues}, (
            one_layer_bad,
            rep.issues,
        )

    # S9 BOM-level discriminator (R25 CARBON-1): Amazon /dp/B01234C013 URL passes while bare PN fails closed.
    rows_s9 = [list(r) for r in base_rows]
    rows_s9[3][8] = "https://www.amazon.com/dp/B01234C013"
    rep_s9 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_s9_ok.csv", rows_s9))
    assert rep_s9.ok, rep_s9.issues

    # S10 BOM-level discriminator: URL in item containing B0C047KQ7Z
    rows_s10 = [list(r) for r in base_rows]
    rows_s10[3][2] = rows_s10[3][2] + " https://www.amazon.com/dp/B0C047KQ7Z"
    rep_s10 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r16_s10_ok.csv", rows_s10))
    assert rep_s10.ok, rep_s10.issues


def test_r17_ac_output_multiport_voltage_guards_url_decoding_and_mutant_pins(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    # NEON-R16-1 & CARBON-R16-1: ALL AC-output phrasings fail closed while AC-to-DC and negated AC pass.
    for idx, ac_item in enumerate(
        (
            "5V 5A AC-to-AC Power Supply",
            "5V 5A AC to AC Transformer",
            "5V 5A AC Output Power Supply",
            "Output 5V 5A AC Power Supply",
            "5V 5A Power Supply (Input 100-240V 50/60Hz, Output 5V 5A AC)",
            "5V 5A~ Power Supply",
            "5V 5A AC Power Supply",
            "5V 5A AC Transformer",
            "120V AC to 5V 5A AC Transformer",
            "5 Volts AC 5A Power Supply",
            "5 Volt~ 5A Power Supply",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ac_item
        rows[4][3] = "PSU-5V5A"
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r17_ac_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            ac_item,
            rep.issues,
        )

    rows_act_ac = [list(r) for r in base_rows]
    rows_act_ac[0][2] = "Feetech STS3215-C001 7.4V 5A AC Servo"
    rep_act_ac = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r17_act_ac.csv", rows_act_ac))
    assert not rep_act_ac.ok and "WRONG_SERVO_VOLTAGE" in {i.code for i in rep_act_ac.issues}

    for idx, ok_ac in enumerate(
        (
            "5V 5A DC Power Supply (NOT AC 5V)",
            "5V 5A DC Power Supply (never 5V AC)",
            "5V 5A DC Power Supply (NOT 5V 5A AC)",
            "100-240V AC to 5V 5A DC Power Supply",
            "5V 5A AC/DC Power Supply",
            "5V 5A AC-to-DC Power Supply",
            # OPUS-R16-4 S10 mutant kill: inline URL with 5VAC slug stripped before _AC_OUTPUT_RE
            "5V 5A DC Power Supply https://example.com/p/5VAC-kit",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_ac
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r17_ac_ok_{idx}.csv", rows))
        assert rep.ok, (ok_ac, rep.issues)

    # NEON-R16-2 & CARBON-R16-3: continuous-current downgrades, multi-rail/twin-port, single-port-only,
    # and shared/combined per-port ratings fail closed.
    for idx, bad_curr in enumerate(
        (
            "5V 5A Power Supply (up to 3A continuous)",
            "5V 5A Power Supply, up to 2.5A continuous",
            "5V 5A Power Supply (5A max, up to 3A continuous)",
            "Multi-Output 5V 6A Power Supply",
            "Multi-Channel 5V 6A Power Supply",
            "Dual-Rail 5V 6A Power Supply",
            "2-Rail 5V 6A Power Supply",
            "Twin-Port 5V 6A Power Supply",
            "Twin USB 5V 6A Power Supply",
            "Dual-Port 5V 5A per port (2.4A continuous)",
            "Dual-Port 5V 5A per port (peak 5A, 2.4A continuous)",
            "Dual-Port 5V 5A per output (3A continuous)",
            "Dual-Port 5V 5A per channel (3A rated)",
            "Dual USB 5V 6A Power Supply (5A single port only, 2.4A when both ports used)",
            "2-Port 5V 6A Charger (5A single port max)",
            "Dual-Port 5V 6A Power Supply (5A per port shared)",
            "Dual-Port 5V 6A Power Supply (5A per port combined)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_curr
        rows[4][3] = "PSU-MP"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r17_curr_bad_{idx}.csv", rows))
        assert not rep.ok and (
            {"INSUFFICIENT_PSU_CURRENT", "MISSING_PSU_CURRENT"} & {i.code for i in rep.issues}
        ), (bad_curr, rep.issues)

    # NEON-R16-3 & CARBON-R16-2: benign IC, codec, sensor, flammability, and revision labels pass.
    for idx, (row_idx, ok_item, ok_pn) in enumerate(
        (
            (8, "PLA+ Filament 1.75 mm (1 kg Spool, UL94V-0)", "PLA-PLUS-1KG"),
            (9, "1080p USB UVC Webcam (MP4V)", "UVC-MP4V"),
            (9, "1080p USB UVC Camera (OV5640V)", "CAM-OV5640V"),
            (3, "Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter A, REV2V)", "WS-25514"),
            (9, "ESP32V3 USB Camera Companion", "CAM-ESP32V3"),
            (6, "Mounting Kit for STM32V100", "BRK-STM32V100"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[row_idx][2] = ok_item
        rows[row_idx][3] = ok_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r17_benign_{idx}.csv", rows))
        assert rep.ok, (ok_item, ok_pn, rep.issues)

    # Benign CH340V non-USB-C wiring accessory row passes while keeping SO101-WIR-01 cables present.
    rows_ch340v = [list(r) for r in base_rows] + [
        [
            "SO101-WIR-99",
            "wiring",
            "USB-UART CH340V Adapter Cable",
            "CAB-CH340V",
            "1",
            "4.00",
            "4.00",
            "Amazon",
            "https://example.com/ch340v-adapter",
            "3",
            "not_ordered",
            "",
            "",
        ]
    ]
    rep_ch340v = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r17_benign_ch340v.csv", rows_ch340v))
    assert rep_ch340v.ok, rep_ch340v.issues

    # OPUS-R16-1: single-letter glued 12V tokens (P12V, X12V, V12V, 1 x12V) fail closed even with 5V.
    for idx, glued_12 in enumerate(
        (
            "5V 5A DC Power Supply + P12V rail",
            "5V 5A DC Power Supply (1 x12V aux)",
            "5V 5A DC Power Supply X12V",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = glued_12
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r17_glued12_psu_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            glued_12,
            rep.issues,
        )

    rows_act_p12 = [list(r) for r in base_rows]
    rows_act_p12[0][2] = "Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345) P12V"
    rep_act_p12 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r17_act_p12.csv", rows_act_p12))
    assert not rep_act_p12.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep_act_p12.issues}

    rows_hrd_p12 = [list(r) for r in base_rows]
    rows_hrd_p12[6][2] = "Worklight P12V lamp"
    rep_hrd_p12 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r17_hrd_p12.csv", rows_hrd_p12))
    assert not rep_hrd_p12.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_hrd_p12.issues}

    assert vs.normalize_variant("STS3215 C046 P12V") == "C047"
    assert vs.normalize_variant("STS3215 C046 V12V") == "C047"
    assert vs.normalize_variant("STS3215-C046 X12V") == "C047"

    # NEON-R16-4 & CARBON-R16-1: iterative URL percent-decoding & voltage/SKU URL checks.
    for idx, (row_idx, bad_url, exp_code) in enumerate(
        (
            (0, "https://shop.example/search?q=STS3215%2DC047", "FORBIDDEN_12V_C047"),
            (0, "https://shop.example/search?q=STS3215%5FC047", "FORBIDDEN_12V_C047"),
            (0, "https://shop.example/search?q=STS3215%252DC047", "FORBIDDEN_12V_C047"),
            (0, "https://shop.example/search?q=SCS0009%2DC013", "FORBIDDEN_VARIANT"),
            (0, "https://shop.example/item/STS3215%2D12V", "FORBIDDEN_12V_C047"),
            (0, "https://shop.example/item/STS3215%2DC047?variant=12V", "FORBIDDEN_12V_C047"),
            (1, "https://www.seeedstudio.com/Feetech-STS3215-Servo-101090142.html", "SKU_VARIANT_CONFLICT"),
            (3, "https://www.waveshare.com/product/WS-23062.htm", "SKU_VARIANT_CONFLICT"),
            (4, "https://www.amazon.com/s?k=12V+5A+DC+power+supply", "WRONG_PSU_VOLTAGE"),
            (4, "https://www.meanwell.com/LRS-50-12-12V-DC-Power-Supply.html", "WRONG_PSU_VOLTAGE"),
            (4, "https://shop.example/5V%2D5A%2DAC%2DTransformer", "WRONG_PSU_VOLTAGE"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[row_idx][8] = bad_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r17_bad_url_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (
            row_idx,
            bad_url,
            rep.issues,
        )

    # OPUS-R16-4 S11 mutant kill: ASIN ending in C047 after digit must be stripped before URL scan.
    rows_s11 = [list(r) for r in base_rows]
    rows_s11[0][8] = "https://www.amazon.com/dp/B01234C047"
    rep_s11 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r17_s11_asin_ok.csv", rows_s11))
    assert rep_s11.ok, rep_s11.issues


def test_r18_url_underscore_ac_glued_hazards_usbc_shared_psu_and_mutant_kills(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    # NEON-R17-1, CARBON-R17-1, OPUS-R17-3, OPUS-R17-4 (S6/S7/S8): ALL AC-output PSU phrasings
    # and underscore/%5F URL slugs fail closed, consistently across AC Adapter & AC Power Adapter.
    for idx, ac_item in enumerate(
        (
            "5V 5A AC 50/60Hz Power Supply (5.5x2.1mm)",
            "5V 5A AC 50-60Hz Transformer",
            "5V 5A (AC) Power Supply",
            "5V (AC) 5A Power Supply",
            "5V 5A AC Adapter",
            "AC Adapter 5V 5A",
            "AC Power Adapter 5V 5A",
            "5V 5A AC Power Adapter",
            # OPUS-R17-4 S6/S7/S8 mutant kills (no voltage-adjacent '5V 5A AC' token):
            "AC Power Supply 5V 5A",
            "AC Transformer 5V 5A",
            "AC Wall Transformer, 5V 5A",
            "5V 5A Power Supply, output: AC",
            "5V 5A Power Supply (output type AC)",
            "AC output 5V 5A Power Supply",
            "AC-output 5V 5A Power Supply",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ac_item
        rows[4][3] = "PSU-5V5A"
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_ac_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            ac_item,
            rep.issues,
        )

    for idx, ac_url in enumerate(
        (
            "https://example.com/ac_output_5v_5a",
            "https://example.com/ac_to_ac_5v_5a",
            "https://example.com/5v_5a_ac_adapter",
            "https://shop.example/AC_to_AC_5V_5A",
            "https://shop.example/5V%5F5A%5FAC%5FTransformer",
            "https://shop.example/Output_5V_5A_AC",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][8] = ac_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_ac_url_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            ac_url,
            rep.issues,
        )

    # NEON-R17-1 & OPUS-R17-3: valid DC-output PSUs mentioning AC mains/plug/adapter MUST PASS.
    for idx, ok_dc in enumerate(
        (
            "5V 5A DC Power Supply (AC 50/60Hz) (1.5A)",
            "5V 5A DC output, AC plug",
            "5V 5A DC Power Supply, output DC, AC wall plug",
            "AC Wall Adapter 5V 5A DC",
            "AC Adapter 5V 5A DC Power Supply",
            "AC Power Adapter 5V 5A DC",
            "5V 5A DC AC Adapter",
            "5V 5A DC AC Power Adapter",
            "DC 5V 5A AC Adapter",
            "DC 5V 5A AC Power Adapter",
            "5V 5A DC Power Supply (NOT P12V)",
            "5V 5A DC Power Supply (NOT S12V)",
            "5V 5A DC Power Supply (NOT HV12V)",
            "5V 5A DC Power Supply (shared with AmazingHand)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_dc
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_dc_ok_{idx}.csv", rows))
        assert rep.ok, (ok_dc, rep.issues)

    # NEON-R17-1 & CARBON-R17-1: underscore/%5F Waveshare SKU conflicts & 4x-encoded C047 fail closed.
    for idx, ws_url in enumerate(
        (
            "https://www.waveshare.com/ws_25515.htm",
            "https://www.waveshare.com/product_ws-25515.htm",
            "https://www.waveshare.com/product/WS_23062.htm",
            "https://www.waveshare.com/product/WS%5F23062.htm",
            "https://www.waveshare.com/waveshare_WS-23062_board.htm",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[3][8] = ws_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_ws_url_{idx}.csv", rows))
        assert not rep.ok and "SKU_VARIANT_CONFLICT" in {i.code for i in rep.issues}, (
            ws_url,
            rep.issues,
        )

    rows_4x = [list(r) for r in base_rows]
    rows_4x[0][8] = "https://shop.example/search?q=sts3215%2525252DC047"
    rep_4x = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r18_4x_c047.csv", rows_4x))
    assert not rep_4x.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep_4x.issues}

    # NEON-R17-2, CARBON-R17-1, OPUS-R17-1, OPUS-R17-4 (S1/S12/S13): glued single- & multi-letter
    # 12V/24V rails + PVX non-hazard glued voltages fail closed.
    for idx, bad_pn in enumerate(
        (
            "PSU-L12V5A",
            "PSU-L24V5A",
            "PSU-M24V5A",
            "PSU-A24V5A",
            "PSU-R24V5A",
            "PS12V5A",
            "SPS12V",
            "ADP12V5A",
            "UPS12V",
            "HV12V",
            "LV12V",
            "PS24V",
            "ADP24V",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = "5V 5A DC Power Supply"
        rows[4][3] = bad_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_pn_hazard_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_pn,
            rep.issues,
        )

    for idx, bad_psu_item in enumerate(
        (
            "5V 5A DC Power Supply + L12V rail",
            "5V 5A DC Power Supply S12V",
            "5V 5A DC Power Supply B12V",
            "5V 5A DC Power Supply T24V",
            "5V 5A DC Power Supply S24V",
            "5V 5A DC Power Supply B24V",
            # OPUS-R17-4 S12 mutant kills (single-letter PVX on non-12/24V voltages):
            "5V 5A DC Power Supply P19V",
            "5V 5A DC Power Supply X6V",
            "5V 5A DC Power Supply V9V",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_psu_item
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_psu_glued_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_psu_item,
            rep.issues,
        )

    for idx, (tail, exp_code) in enumerate(
        (
            ("L12V", "FORBIDDEN_12V_C047"),
            ("S12V", "FORBIDDEN_12V_C047"),
            ("H12V", "FORBIDDEN_12V_C047"),
            ("HV12V", "FORBIDDEN_12V_C047"),
            ("UPS12V", "FORBIDDEN_12V_C047"),
            ("STS3215HV12V", "FORBIDDEN_12V_C047"),
            ("S24V", "WRONG_SERVO_VOLTAGE"),
            ("B24V", "WRONG_SERVO_VOLTAGE"),
            ("HV24V", "WRONG_SERVO_VOLTAGE"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[0][2] = f"Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345) {tail}"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_act_glued_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (tail, rep.issues)

    for idx, hw_item in enumerate(("LED strip LED12V", "Fan FAN12V", "Relay RLY12V")):
        rows = [list(r) for r in base_rows]
        rows[6][2] = hw_item
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_hw_glued_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            hw_item,
            rep.issues,
        )

    assert vs.normalize_variant("STS3215 C046 S12V") == "C047"
    assert vs.normalize_variant("STS3215-C001 HV12V") == "C047"
    assert vs.normalize_variant("STS3215-C001 L12V") == "C047"

    # OPUS-R17-4 S3/S4 mutant kills: actuator URL non-7.4V & AC checks.
    for idx, bad_act_url in enumerate(
        (
            "https://shop.example/STS3215-C001-24V-servo",
            "https://shop.example/STS3215-C001-6V-servo",
            "https://shop.example/STS3215-C001-4.8V",
            "https://shop.example/STS3215-C001-7.4V-AC",
            "https://shop.example/STS3215-C001-ac-output",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[0][8] = bad_act_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_act_url_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_SERVO_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_act_url,
            rep.issues,
        )

    # OPUS-R17-3 & CARBON-R17-1: valid hyphen-decimal / 6-8.4V range / AliExpress 9-digit substring
    # actuator URLs and hyphenated UL-94V-0 filament rows MUST PASS cleanly.
    for idx, ok_act_url in enumerate(
        (
            "https://shop.example/STS3215-C001-7-4V-1-345",
            "https://shop.example/STS3215-C001-6V-8.4V",
            "https://shop.example/STS3215-C001-6-8-4V",
            "https://www.aliexpress.com/item/1005001010901428.html",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[0][8] = ok_act_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_act_url_ok_{idx}.csv", rows))
        assert rep.ok, (ok_act_url, rep.issues)

    for idx, ul_item in enumerate(
        (
            "PLA+ Filament 1.75 mm (1 kg Spool, UL-94V-0)",
            "PLA+ Filament 1.75 mm (1 kg Spool, UL 94V-0)",
            "PLA+ Filament 1.75 mm (1 kg Spool, UL94-V0)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[8][2] = ul_item
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_ul_ok_{idx}.csv", rows))
        assert rep.ok, (ul_item, rep.issues)

    # NEON-R17-2: passive USB-C data cable URLs NEVER bypass voltage/AC/PD-trigger checks.
    for idx, bad_usb_url in enumerate(
        (
            "https://example.com/usb-c-12v-pd-trigger-cable",
            "https://example.com/usb-c-24v-cable",
            "https://example.com/5v-ac-output-adapter",
            "https://example.com/usb-c-20v-pd-trigger-cable",
            "https://example.com/usb_c_20v_pd_trigger_cable",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[5][8] = bad_usb_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_usb_url_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_usb_url,
            rep.issues,
        )

    rows_usb_ok = [list(r) for r in base_rows]
    rows_usb_ok[5][8] = "https://example.com/usb-c-20v-data-cable-1m"
    rep_usb_ok = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r18_usb_url_ok.csv", rows_usb_ok))
    assert rep_usb_ok.ok, rep_usb_ok.issues

    # CARBON-R17-1: shared/combined/aggregate/USB-hub PSUs fail closed even without port-count words.
    for idx, bad_shared_psu in enumerate(
        (
            "5V 6A Shared Output Power Supply",
            "Desktop Charger 5V 8A Combined Output",
            "Powered USB Hub 5V 6A Power Supply",
            "5V 6A Aggregate Output Power Supply",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_shared_psu
        rows[4][3] = "PSU-SHR"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r18_shared_bad_{idx}.csv", rows))
        assert not rep.ok and (
            {"INSUFFICIENT_PSU_CURRENT", "MISSING_PSU_CURRENT"} & {i.code for i in rep.issues}
        ), (bad_shared_psu, rep.issues)


def test_r19_hyphen_decimals_ranges_usbc_url_glued_sku_ac_and_mutant_kills(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    # CARBON-R18-1 & NEON-R18-1: hyphen-preceded voltage/current decimals & ranges never drop
    # their leading number across URLs, items, part_numbers, or manifests.
    for idx, bad_pwr_url in enumerate(
        (
            "https://www.amazon.com/Laptop-Charger-19-5V-5A-Barrel/dp/B08ABCDEFG",
            "https://example.com/laptop-psu-19-5v-5a",
            "https://example.com/adapter-12-5v-5a",
            "https://example.com/adapter-24-5v-5a",
            "https://example.com/adapter-15-5v-5a",
            "https://example.com/adapter-9-5v-5a",
            "https://example.com/adapter-7-5v-5a",
            "https://example.com/adapter-6-5v-5a",
            "https://example.com/adapter-5-5v-5a",
            "https://example.com/adapter-4-5v-5a",
            "https://example.com/adapter-3-5v-5a",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][8] = bad_pwr_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_pwr_hurl_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_pwr_url,
            rep.issues,
        )

    for idx, (bad_item, bad_pn, exp_code) in enumerate(
        (
            ("Laptop-Adapter-19-5V 5A DC Power Supply", "PSU-19-5V-5A", "WRONG_PSU_VOLTAGE"),
            ("5V 5A DC Power Supply", "PSU-12-5V-5A", "WRONG_PSU_VOLTAGE"),
            ("5-5V 5A DC Power Supply", "PSU-5-5V-5A", "WRONG_PSU_VOLTAGE"),
            ("Wall-Adapter-5V-1-5A DC Power Supply (5.5x2.1mm)", "PSU-5V-1-5A", "INSUFFICIENT_PSU_CURRENT"),
            ("Wall-Adapter-5V-0-5A DC Power Supply (5.5x2.1mm)", "PSU-5V-0-5A", "INSUFFICIENT_PSU_CURRENT"),
            ("Adapter-5V-2-5A DC Power Supply (5.5x2.1mm)", "PSU-5V-2-5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V DC Power Supply", "PSU-5V-1.5-5A", "INSUFFICIENT_PSU_CURRENT"),
            ("5V DC Power Supply", "PSU-5V-2-10A", "INSUFFICIENT_PSU_CURRENT"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_item
        rows[4][3] = bad_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_pwr_hcell_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (
            bad_item,
            bad_pn,
            rep.issues,
        )

    assert vs._extract_amps("PSU-5V-1-5A") == [1.5]
    assert vs._extract_amps("adapter-5v-0-5a") == [0.5]
    assert vs._extract_amps("Adapter-5V-2-5A") == [2.5]
    assert vs._extract_volts("adapter-5-0v-5a") == [5.0]
    assert vs._extract_volts("5-5V") == [5.5]

    for idx, (bad_act_url, exp_code) in enumerate(
        (
            ("https://example.com/sts3215-c001-12-7.4v", "FORBIDDEN_12V_C047"),
            ("https://example.com/sts3215-c001-12-7-4v-servo", "FORBIDDEN_12V_C047"),
            ("https://example.com/sts3215-c001-24-7-4v", "WRONG_SERVO_VOLTAGE"),
            ("https://example.com/sts3215-c001-3-7.4v", "WRONG_SERVO_VOLTAGE"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[0][8] = bad_act_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_act_hurl_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (bad_act_url, rep.issues)

    assert vs.normalize_variant("STS3215-C001-12-7.4V") == "C047"
    assert vs.normalize_variant("STS3215-C001-12-7-4V") == "C047"
    for idx, (bad_var, bom_code, man_code) in enumerate(
        (
            ("STS3215-C001-12-7.4V", "FORBIDDEN_12V_C047", "FORBIDDEN_12V_C047"),
            ("STS3215-C001-19-7.4V", "WRONG_SERVO_VOLTAGE", "WRONG_VOLTAGE"),
            ("STS3215-C001-24-7.4V", "WRONG_SERVO_VOLTAGE", "WRONG_VOLTAGE"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[0][3] = bad_var
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_act_hpn_{idx}.csv", rows))
        assert not rep.ok and bom_code in {i.code for i in rep.issues}, (bad_var, rep.issues)
        manifest = vs.build_sample_manifest()
        manifest["servos"][0]["variant"] = bad_var
        mrep = vs.validate_manifest(manifest)
        assert not mrep.ok and man_code in {i.code for i in mrep.issues}, (bad_var, mrep.issues)

    for idx, (row_idx, bad_url) in enumerate(
        (
            (3, "https://www.amazon.com/Waveshare-Adapter-19-5V/dp/B08ABCDEFG"),
            (3, "https://example.com/ws-25514-12-5v"),
            (5, "https://www.amazon.com/USB-C-Laptop-Cable-19-5V/dp/B08ABCDEFG"),
            (5, "https://example.com/cable-12-20v"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[row_idx][8] = bad_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_other_hurl_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            row_idx,
            bad_url,
            rep.issues,
        )

    # Benign hyphen-decimal and 4/5-digit SKU/year controls MUST PASS cleanly.
    for idx, (row_idx, ok_url) in enumerate(
        (
            (4, "https://example.com/adapter-5-0v-5a"),
            (4, "https://example.com/psu-5521-5v-5a"),
            (4, "https://example.com/2025-5v"),
            (3, "https://example.com/ws-25514-5v"),
            (0, "https://example.com/sts3215-c001-6-8.4v"),
            (0, "https://example.com/sts3215-c001-6-8-4v"),
            (5, "https://example.com/usb-2-0-5v-data-cable"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[row_idx][8] = ok_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_ok_hurl_{idx}.csv", rows))
        assert rep.ok, (row_idx, ok_url, rep.issues)

    rows_5_0a = [list(r) for r in base_rows]
    rows_5_0a[4][2] = "Adapter-5-0V-5-0A DC Power Supply"
    rows_5_0a[4][3] = "PSU-5-0V-5-0A"
    assert vs.validate_bom_csv(_write_bom_csv(tmp_path / "r19_5_0a_ok.csv", rows_5_0a)).ok

    # NEON-R18-2, CARBON-R18-2 & OPUS-R18-2: unified passive USB-C URL hazard enforcement.
    for idx, bad_usb_url in enumerate(
        (
            "https://example.com/usb-c-to-dc5521-20v-cable",
            "https://example.com/usb-c-to-dc5521-cable",
            "https://example.com/usb-c-to-dc5521",
            "https://example.com/usb-c-5.5x2.1mm-20v-cable",
            "https://example.com/usb-c-5.5x2.1mm-cable",
            "https://example.com/usb-c-to-dc-5-5x2-1",
            "https://example.com/usb-c-to-dc-20v-cord",
            "https://example.com/usb-c-to-dc-cable",
            "https://example.com/anker-20v-gan-charger-100w",
            "https://example.com/20v-power-supply-usbc",
            "https://example.com/20v-power-adapter-usbc",
            "https://example.com/usb-c-20v-pd-module",
            "https://example.com/20v-buck-converter-usbc",
            "https://example.com/pdtrigger-20v-cable",
            "https://example.com/usb-c-pdtrigger-cable",
            "https://example.com/usb-c-pdtrigger-20v",
            "https://example.com/usb-c-pd-20v-trigger",
            "https://example.com/usbc-dcbarrel-5v",
            "https://example.com/usbc-barrel5521-5v",
            "https://example.com/usb-c-charging-only-cable",
            "https://example.com/usb-c-pddecoy-cable",
            "https://example.com/usb-c-to-xt60-20v-pd-cable",
            "https://example.com/usb-c-to-dc-20v-laptop-adapter-cable",
            "https://example.com/usb-c-5v-to-20v-boost-step-up-cable",
            "https://example.com/usb-c-pd-20v-pigtail-bare-wire",
            "https://example.com/usb-c-to-ttl-serial-ch340-cable",
            "https://example.com/usb-c-20v-open-end-cable",
            "https://example.com/usb-c-wall-wart-20v",
            "https://example.com/usb-c-20v-smps-regulator",
            "https://example.com/usb-c-ch224k-20v",
            "https://example.com/usb-c-ip2721-20v",
            "https://example.com/usb-c-husb238-20v",
            "https://example.com/usb-c-stusb-20v",
            "https://example.com/usb-c-fusb-20v",
            "https://example.com/usb-c-ap33772-20v",
            "https://example.com/usb-c-4017-20v-cable",
            "https://example.com/usb-c-35135-20v-cable",
            "https://example.com/usb-c-uart-rs485-ftdi-cable",
            "https://example.com/usb-c-cp2102-pl2303-cable",
            "https://example.com/usb-c-20v-no-data-cable",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[5][8] = bad_usb_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_usb_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_usb_url,
            rep.issues,
        )

    for idx, ok_usb_url in enumerate(
        (
            "https://www.amazon.com/s?k=USB-C+data+cable+1m",
            "https://example.com/anker-usb-c-to-usb-c-20v-5a-100w-fast-charging-data-cable",
            "https://example.com/usb-c-20v-data-cable-1m",
            "https://example.com/usb-c-48v-data-cable",
            "https://example.com/usb-c-20v-5a-data-cable",
            "https://example.com/usb-c-pd-100w-20v-data-cable-1m",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[5][8] = ok_usb_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_usb_ok_{idx}.csv", rows))
        assert rep.ok, (ok_usb_url, rep.issues)

    # OPUS-R18-1, NEON-R18-3 & OPUS-R18-5 (A1 mutant kill): glued 12V SKU allowlist paired with
    # current/power in ANY separator/unit form + XADC12V fail closed across PSU, actuator, driver.
    glued_tokens = (
        "M12V 5A",
        "M12V, 5A",
        "M12V/5A",
        "M12V-5A",
        "M12V_5A",
        "M12V (5A)",
        "M12V @ 5A",
        "M12V x 5A",
        "M12V 5Amp",
        "M12V 5 Amps",
        "A12V 60W",
        "A12V 60 Watt",
        "A12V; 5A",
        "A12V-5A",
        "A12V/5A",
        "ADC12V 5A",
        "ADC12V5A",
        "ADC12V-5A",
        "XADC12V",
        "L12VX1 5A",
        "L12VX1-5A",
    )
    for idx, tok in enumerate(glued_tokens):
        rows = [list(r) for r in base_rows]
        rows[4][2] = f"5V 5A DC Power Supply {tok}"
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_glued_psu_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (tok, rep.issues)

    for idx, pn_tok in enumerate(
        ("M12V 5A", "PSU-M12V-5A", "M12V_5A", "PSU-A12V-5A", "ADC12V-5A", "ADC12V5A", "L12VX1-5A")
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = "5V 5A DC Power Supply"
        rows[4][3] = pn_tok
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_glued_pn_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            pn_tok,
            rep.issues,
        )

    for idx, glued_url in enumerate(
        ("https://example.com/m12v-5a-adapter", "https://example.com/a12v-5a-adapter")
    ):
        rows = [list(r) for r in base_rows]
        rows[4][8] = glued_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_glued_url_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            glued_url,
            rep.issues,
        )

    for idx, act_tok in enumerate(
        ("M12V 5A", "M12V, 5A", "M12V/5A", "M12V-5A", "ADC12V 5A", "L12VX1 5A", "XADC12V")
    ):
        assert vs.normalize_variant(f"STS3215-C001 {act_tok}") == "C047", act_tok
        rows = [list(r) for r in base_rows]
        rows[0][2] = f"{rows[0][2]} {act_tok}"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_glued_act_{idx}.csv", rows))
        assert not rep.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep.issues}, (
            act_tok,
            rep.issues,
        )

    for idx, drv_tok in enumerate(("M12V 5A", "M12V, 5A", "ADC12V 5A")):
        rows = [list(r) for r in base_rows]
        rows[3][2] = f"{rows[3][2]} {drv_tok}"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_glued_drv_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            drv_tok,
            rep.issues,
        )

    # NEON-R18-3, OPUS-R18-6 & OPUS-R18-5 (A16 mutant kill): comma/slash/semicolon AC-output,
    # AC-out, and alternating current phrasings fail closed while benign DC/AC-input controls pass.
    for idx, ac_item in enumerate(
        (
            "5V, AC 5A Brick",
            "5V / AC 5A Supply",
            "5V 5A, AC Brick",
            "5V 5A / AC Supply",
            "Power Supply Output: 5V, AC 5A",
            "Power Brick Output: 5V, 5A, AC",
            "Power Brick Output: 5V 5A; AC",
            "5V 5A Power Supply AC out",
            "5V 5A Power Supply, AC-out",
            "AC Out 5V 5A Power Supply",
            "5V 5A Transformer, AC out",
            "5V 5A Alternating Current Power Supply",
            "5V 5A Power Supply, alternating current output",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ac_item
        rows[4][3] = "PSU-5V5A"
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_ac_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            ac_item,
            rep.issues,
        )

    for idx, ac_url in enumerate(("https://example.com/5v/ac/5a", "https://example.com/5v-5a/ac")):
        rows = [list(r) for r in base_rows]
        rows[4][8] = ac_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_ac_url_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            ac_url,
            rep.issues,
        )

    for idx, ok_ac_ctrl in enumerate(
        (
            "5V 5A, AC/DC Power Supply",
            "5V 5A, AC plug included DC Power Supply",
            "5V 5A DC Power Supply, AC cord",
            "5V 5A DC Power Supply, AC in",
            "5V 5A DC Power Supply (AC input)",
            "5V 5A DC Power Supply, plugs into AC outlet",
            "100-240V AC in, 5V 5A DC out Power Supply",
            "5V 5A DC Power Supply, AC in / DC out",
            # OPUS-R18-5 A16 mutant kills (R21: AC wall charger requires explicit DC output evidence):
            "5V 5A Power Supply, output 5V 5A, AC wall charger (DC output)",
            "5V 5A DC Power Supply output 5V DC AC charger",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_ac_ctrl
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_ac_ok_{idx}.csv", rows))
        assert rep.ok, (ok_ac_ctrl, rep.issues)

    # OPUS-R18-5 A9 mutant kills: part_number | item field boundary prevents cross-field negation
    # or token gluing.
    for idx, (pn_split, item_split, exp_code) in enumerate(
        (
            ("PSU-5V5A-NOT", "12V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("PSU-5V5A (NOT", "12V) DC Power Supply 5V 5A", "WRONG_PSU_VOLTAGE"),
            ("PSU-5V-5", "A DC Power Supply 5V", "MISSING_PSU_CURRENT"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][3] = pn_split
        rows[4][2] = item_split
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_a9_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (
            pn_split,
            item_split,
            rep.issues,
        )

    # OPUS-R18-5 A14 mutant kills: unconditional non-voltage SKU allowlist tokens in actuator URLs pass,
    # while 12 V ambiguous SKUs (M12V/A12V/L12VX1) fail closed on actuator URLs.
    for idx, ok_act_sku_url in enumerate(
        (
            "https://example.com/sts3215-c001-rev2v",
            "https://example.com/sts3215-c001-l5vx1",
            "https://example.com/sts3215-c001-adc5v",
            "https://example.com/sts3215-c001-ul94v-0",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[0][8] = ok_act_sku_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r19_a14_{idx}.csv", rows))
        assert rep.ok, (ok_act_sku_url, rep.issues)


def test_r20_inverted_usbc_guard_front_end_normalizer_sku_and_structural_ac(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    # 1. OPUS-R19-1: ALL 11 voltage-stripped R7 corpus items fail with NON_DATA_USB_CABLE
    # quoting the offending token (hazard words NEVER de-classify a USB-C wiring row).
    stripped_r7_corpus = (
        "USB-C to DC5521 Data Cable",
        "USB-C PD Active Sink Data Cable",
        "USB C to DC 5521 Power Cable, PD, no data",
        "USB C to DC Power Cable (charging only, no data transfer)",
        "USB-C to DC cable, power only, does not support data",
        "USB C to 5521 DC Cable - Not a Data Cable",
        "USB-C PD to DC cable (no data lines)",
        "USB-C data cable with 2.1mm DC jack",
        "USB-C PD emulator data cable",
        "USB-C PD spoofer data cable to DC 2.5mm",
        "USB-C PD DC5521 power cable (data lines)",
    )
    for idx, item in enumerate(stripped_r7_corpus):
        rows = [list(r) for r in base_rows] + [
            [
                f"SO101-R20-STR-{idx}",
                "wiring",
                item,
                "USBC-BYPASS",
                "1",
                "8.00",
                "8.00",
                "US Retail",
                "https://example.com/cable",
                "3",
                "not_ordered",
                "",
                "R20 stripped R7 corpus",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_str_{idx}.csv", rows))
        assert not rep.ok, (item, rep.issues)
        non_data = [i for i in rep.issues if i.code == "NON_DATA_USB_CABLE"]
        assert non_data and "offending token:" in non_data[0].message, (item, rep.issues)

    # In-place SO101-WIR-01 edits: charge-only, power-only, ZY12PDN, TTL, XT60, DC barrel ALL fail
    # with BOTH NON_DATA_USB_CABLE and MISSING_USB_DATA_CABLE.
    for idx, bad_wir_item in enumerate(
        (
            "USB-C Charge-Only Cable (1 m, 1 per controller board)",
            "USB-C Power-Only Cable (1 m, no data, 1 per controller board)",
            "USB-C ZY12PDN Data Cable (1 m, data-capable)",
            "USB-C to TTL Serial Data Cable (1 m, data-capable)",
            "USB-C to XT60 Data Cable (1 m, data-capable)",
            "USB-C to DC Barrel Data Cable (1 m, data-capable)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[5][2] = bad_wir_item
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_wir_bad_{idx}.csv", rows))
        codes = {i.code for i in rep.issues}
        assert not rep.ok and {"NON_DATA_USB_CABLE", "MISSING_USB_DATA_CABLE"} <= codes, (
            bad_wir_item,
            rep.issues,
        )

    # Monotonicity: adding a hazard PN (ZY12PDN-CABLE) NEVER suppresses URL trigger hazard scanning.
    rows_mono = [list(r) for r in base_rows]
    rows_mono[5][3] = "ZY12PDN-CABLE"
    rows_mono[5][8] = "https://example.com/usb-c-pd-trigger-cable"
    rep_mono = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r20_mono.csv", rows_mono))
    mono_codes = {i.code for i in rep_mono.issues}
    assert not rep_mono.ok and {"NON_DATA_USB_CABLE", "WRONG_PSU_VOLTAGE", "MISSING_USB_DATA_CABLE"} <= mono_codes, (
        rep_mono.issues
    )
    assert any("ZY12PDN" in i.message for i in rep_mono.issues if i.code == "NON_DATA_USB_CABLE")

    # Presence count MISSING_USB_DATA_CABLE: dropped row, qty=1, 3 boards with 2 cables, manifest=1.
    rows_dropped = [list(r) for r in base_rows if r[0] != "SO101-WIR-01"]
    rep_dropped = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r20_drop_wir.csv", rows_dropped))
    assert not rep_dropped.ok and "MISSING_USB_DATA_CABLE" in {i.code for i in rep_dropped.issues}

    rows_one = [list(r) for r in base_rows]
    rows_one[5][4] = "1"
    rep_one = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r20_one_wir.csv", rows_one))
    assert not rep_one.ok and "MISSING_USB_DATA_CABLE" in {i.code for i in rep_one.issues}

    rows_3boards = [list(r) for r in base_rows]
    rows_3boards[3][4] = "3"
    rep_3boards = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r20_3boards.csv", rows_3boards))
    assert not rep_3boards.ok and "MISSING_USB_DATA_CABLE" in {i.code for i in rep_3boards.issues}

    bad_man = vs.build_sample_manifest()
    bad_man["usb_data_cables"] = 1
    rep_man_cable = vs.validate_manifest(bad_man)
    assert not rep_man_cable.ok and "MISSING_USB_DATA_CABLE" in {i.code for i in rep_man_cable.issues}

    # 2. NEON-R19-3, CARBON-R19-2, OPUS-R19-2, OPUS-R19-5: unified shared USB-C URL vocabulary,
    # prefix-matched part families, and single barrel-dimension parser (including slash, mm-interleaved,
    # underscore, reversed, glued DC5.5) + Gen 2x2 and tracking-param exemptions.
    bad_usbc_urls = (
        "https://example.com/usb-c-zy12pdn",
        "https://example.com/usb-c-zy12pdn-module",
        "https://example.com/usb-c-zy12pdn-cable",
        "https://example.com/usb-c-trigger-5v",
        "https://example.com/usb-c-trigger-20v-cable",
        "https://example.com/usb-c-pps-trigger",
        "https://example.com/usb-c-qc3-trigger",
        "https://example.com/usb-c-pd-sink-cable",
        "https://example.com/usb-c-pd-sink-board",
        "https://example.com/usb-c-pd-negotiator",
        "https://example.com/usb-c-nodata-cable",
        "https://example.com/usb-c-usb2serial",
        "https://example.com/usb-c-to-xt60h-cable",
        "https://example.com/usb-c-to-ft232rl-cable",
        "https://example.com/usb-c-to-ch340g-cable",
        "https://example.com/usb-c-to-cp2102n-cable",
        "https://example.com/usb-c-to-rs-485-cable",
        "https://example.com/usb-c-to-db9-cable",
        "https://example.com/usb-c-to-jst-cable",
        "https://example.com/usb-c-to-jst-xh-cable",
        "https://example.com/usb-c-to-dupont-cable",
        "https://example.com/usb-c-to-molex-cable",
        "https://example.com/usb-c-to-screw-terminal",
        "https://example.com/usb-c-screw-terminal-adapter",
        "https://example.com/usb-c-to-phoenix-connector",
        "https://example.com/usb-c-wago-breakout",
        "https://example.com/usb-c-to-poe-splitter",
        "https://example.com/usb-c-to-rj45-console",
        "https://example.com/usb-c-to-xlr-cable",
        "https://example.com/usb-c-to-spade-cable",
        "https://example.com/usb-c-to-ring-terminal-cable",
        "https://example.com/usb-c-to-bare-leads",
        "https://example.com/usb-c-5.5mm-2.1mm-cable",
        "https://example.com/usb-c-to-5-5mm-x-2-1mm-cable",
        "https://example.com/usb-c-to-5-5-2-1mm-cable",
        "https://example.com/usb-c-5.5-2.1-mm",
        "https://example.com/usb-c-5-5-2-1-cable",
        "https://example.com/usb-c-to-5.5_2.1",
        "https://example.com/usb-c-to-5.5/2.1-cable",
        "https://example.com/usb-c-to-4.0/1.7-cable",
        "https://example.com/usb-c-2.1x5.5-cable",
        "https://example.com/usb-c-2.1-5.5-cable",
        "https://example.com/usb-c-2-1-5-5-cable",
        "https://example.com/usb-c-2.5mm-5.5mm-cable",
        "https://example.com/usb-c-2155-cable",
        "https://example.com/usb-c-2555-plug",
        "https://example.com/usb-c-to-dc5-5-cable",
        "https://www.amazon.com/s?k=USB-C+to+5.5mm+x+2.1mm+cable",
        "https://www.amazon.com/s?k=USB-C+5.5mmx2.1mm+cable",
        "https://www.amazon.com/s?k=USB-C+trigger+20V+5.5mm+cable",
        "https://www.amazon.com/s?k=ZY12PDN+USB-C+cable",
        "https://www.amazon.com/s?k=USB-C+to+XT60H+cable",
        "https://www.amazon.com/s?k=USB-C+to+DC5.5+cable",
        "https://www.amazon.com/s?k=USB-C+5.5%2F2.1mm+cable",
    )
    for idx, bad_u in enumerate(bad_usbc_urls):
        assert vs._find_passive_usbc_url_hazard(bad_u) is not None, bad_u
        rows = [list(r) for r in base_rows]
        rows[5][8] = bad_u
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_usb_url_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_u,
            rep.issues,
        )

    # Gen 2x2 and tracking query/path params MUST NOT false-fail passive USB-C cables.
    ok_usbc_urls = (
        "https://example.com/usb-3-2-gen-2x2-20gbps-e-marker-usb-c-cable",
        "https://example.com/usb-c-gen2x2-data-cable",
        "https://www.amazon.com/dp/B0ABCDEFGH?ref_=ac_md_1&th=1",
        "https://www.amazon.com/dp/B0ABCDEFGH?ref=ac_md_1&tag=ac-20&psc=1&pd_rd_w=ac&pf_rd_p=dc&qid=1&sr=2&sprefix=ac&crid=ac",
        "https://www.amazon.com/dp/B0ABCDEFGH/ref=ac_md_1",
        "https://example.com/usb-3-1-5v-data-cable",
        "https://example.com/usb-3-2-5v-3a-cable",
    )
    for idx, ok_u in enumerate(ok_usbc_urls):
        assert vs._find_passive_usbc_url_hazard(ok_u) is None, ok_u
        rows = [list(r) for r in base_rows]
        rows[5][8] = ok_u
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_usb_ok_{idx}.csv", rows))
        assert rep.ok, (ok_u, rep.issues)

    # 3. NEON-R19-1 & CARBON-R19-1: single front-end electrical normalizer (Unicode minus,
    # underscore decimals before '_'->' ', glued electrical prefixes, protocol/count protection).
    for idx, (bad_item, exp_code) in enumerate(
        (
            ("DC12-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("DC19-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("PSU12-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("OUT12-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("DC5-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("DC4-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("12_5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("19_5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("5_5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("12\u22125V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("5V DC0-5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V OUT1-5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 1_5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 0_5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_item
        rows[4][3] = "PSU-R20"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_norm_item_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (bad_item, rep.issues)

    for idx, (row_idx, bad_url) in enumerate(
        (
            (4, "https://example.com/dc12-5v-5a"),
            (4, "https://example.com/psu12-5v-5a"),
            (4, "https://example.com/out12-5v-5a"),
            (4, "https://example.com/12_5v-5a"),
            (4, "https://example.com/5_5v-5a"),
            (4, "https://example.com/dc12%2D5v"),
            (3, "https://example.com/dc12-5v-adapter"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[row_idx][8] = bad_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_norm_url_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            row_idx,
            bad_url,
            rep.issues,
        )

    assert vs._extract_amps(vs._normalize_url_for_scan("https://example.com/dc0-5a")) == [0.5]
    assert vs._extract_amps(vs._normalize_url_for_scan("https://example.com/1_5a")) == [1.5]
    assert vs._extract_volts("https://example.com/usb-3-1-5v-5a") == []
    assert vs._extract_volts(vs._normalize_url_for_scan("https://example.com/usb-3-1-5v-5a")) == [5.0]
    assert vs._extract_volts(vs._normalize_url_for_scan("https://example.com/usb-3-2-5v-5a")) == [5.0]
    assert vs._extract_volts(vs._normalize_url_for_scan("https://example.com/2-in-1-5v-5a")) == [5.0]

    assert vs._extract_volts(vs._normalize_url_for_scan("https://example.com/pd-3-1-5v-5a-psu")) == [5.0]
    assert vs._extract_volts(vs._normalize_url_for_scan("https://example.com/qc-3-0-5v-5a-psu")) == [5.0]
    for idx, (row_idx, ok_proto_url) in enumerate(
        (
            (4, "https://example.com/usb-3-1-5v-5a-psu"),
            (4, "https://example.com/usb-3-2-5v-5a-psu"),
            (4, "https://example.com/2-in-1-5v-5a-psu"),
            (4, "https://example.com/gen-2-2-5v-5a-psu"),
            (3, "https://example.com/usb-3-1-5v-adapter"),
            (0, "https://example.com/sts3215-c001-6-8-4v"),
        )
    ):
        rows = [list(r) for r in base_rows]
        if row_idx == 4 and "usb" in ok_proto_url:
            rows[4][2] = "5V 5A DC Power Supply"
            rows[4][3] = "PSU-5V-5A"
        rows[row_idx][8] = ok_proto_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_proto_ok_{idx}.csv", rows))
        assert rep.ok, (row_idx, ok_proto_url, rep.issues)

    # 4. NEON-R19-2, CARBON-R19-3, OPUS-R19-3: collapsed _NON_VOLTAGE_SKU_RE never strips
    # M12V/A12V/ADC12V/ADC24V/L12VX* on power/servo/driver rows or any amp/watt/Ah/separator form.
    for idx, pn_val in enumerate(
        (
            "M12V",
            "A12V",
            "ADC12V",
            "ADC24V",
            "M12V 5-10A",
            "M12V 30-60W",
            "M12V (DC 5A)",
            "M12V = 5A",
            "M12V [5A]",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = "DC Power Supply 5V 5A (5.5x2.1mm)"
        rows[4][3] = pn_val
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_sku_pn_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            pn_val,
            rep.issues,
        )

    for idx, sep_item in enumerate(
        (
            "5V 5A DC Power Supply M12V | 5A",
            "5V 5A DC Power Supply M12V + 5A",
            "5V 5A DC Power Supply M12V [5A]",
            "5V 5A DC Power Supply M12V {5A}",
            "5V 5A DC Power Supply M12V with 5A",
            "5V 5A DC Power Supply M12V & 60W",
            "5V 5A DC Power Supply M12V = 5A",
            "5V 5A DC Power Supply M12V \u2022 5A",
            "5V 5A DC Power Supply M12V \u00b7 5A",
            "5V 5A DC Power Supply M12V . 5A",
            "5V 5A DC Power Supply M12V or 5A",
            "5V 5A DC Power Supply M12V to 5A",
            "5V 5A DC Power Supply M12V 5Ah",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = sep_item
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_sku_sep_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            sep_item,
            rep.issues,
        )

    for idx, (row_idx, sku_url, exp_code) in enumerate(
        (
            (4, "https://example.com/m12v-adapter-5a", "WRONG_PSU_VOLTAGE"),
            (4, "https://example.com/5a-m12v-psu", "WRONG_PSU_VOLTAGE"),
            (4, "https://example.com/a12v-power-supply-5a", "WRONG_PSU_VOLTAGE"),
            (4, "https://example.com/adc12v-adapter-5a", "WRONG_PSU_VOLTAGE"),
            (4, "https://example.com/m12v-5v-5a-psu", "WRONG_PSU_VOLTAGE"),
            (4, "https://example.com/item/m12v", "WRONG_PSU_VOLTAGE"),
            (4, "https://example.com/item/adc12v", "WRONG_PSU_VOLTAGE"),
            (3, "https://example.com/m12v-driver-5a", "WRONG_PSU_VOLTAGE"),
            (3, "https://example.com/item/m12v", "WRONG_PSU_VOLTAGE"),
            (0, "https://example.com/m12v-servo-5a", "FORBIDDEN_12V_C047"),
            (0, "https://example.com/item/m12v", "FORBIDDEN_12V_C047"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[row_idx][8] = sku_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_sku_url_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (
            row_idx,
            sku_url,
            rep.issues,
        )

    for act_var in (
        "STS3215-C001 M12V",
        "STS3215-C001 7.4V M12V 5-10A",
        "STS3215-C001 M12V | 5A",
        "STS3215-C001 M12V + 5A",
    ):
        assert vs.normalize_variant(act_var) == "C047", act_var

    # 5. NEON-R19-4, CARBON-R19-4, OPUS-R19-6: structural AC-output detector catches all
    # non-input/non-ACDC AC-output phrasings regardless of word order or punctuation.
    for idx, ac_item in enumerate(
        (
            "5V 5A switching AC supply",
            "5V 5A: AC (5.5x2.1mm)",
            "5V 5A: AC Power Brick (5.5x2.1mm)",
            "Output: 5V 5A (25W) AC",
            "Output 5V (5A) AC Brick (5.5x2.1mm)",
            "Output: 5V (25W) AC Supply (5.5x2.1mm)",
            "5V (5A) AC Brick (5.5x2.1mm)",
            "5V 5A, alternating current",
            "5V 5A Power Supply, outputs AC",
            "5V 5A Power Supply with AC outputs",
            "5V 5A Power Supply | AC",
            "5V 5A Power Supply, AC only",
            "5V 5A Transformer AC",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ac_item
        rows[4][3] = "PSU-5V5A"
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_ac_item_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            ac_item,
            rep.issues,
        )

    for idx, ac_url in enumerate(
        (
            "https://example.com/5v-5a-switching-ac-supply",
            "https://example.com/5v-5a:ac-brick",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][8] = ac_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r20_ac_url_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            ac_url,
            rep.issues,
        )


def test_r21_usbc_category_unicode_range_decimal_barrel_and_structural_ac(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    # 1. NEON-R20-4, OPUS-R20-1 & CARBON-R20-2/3: category-agnostic + Unicode-normalized USB-C
    # hazard checks across ALL BOM categories (including power PD triggers, plural slugs, M12V/ADC24V).
    extra_usbc_bad = (
        ("accessories", "USB-C Data Cable 1m", "ZY12PDN", "https://example.com/cable"),
        ("accessories", "USB-C Data Cable 1m", "USBC-1M", "https://example.com/usb-c-zy12pdn"),
        ("electronics", "USB-C to 5.5x2.1mm Cable", "USBC-BARREL", "https://example.com/usb-c-5521"),
        ("accessories", "USB-C ZY12PDN", "ZY12PDN", "https://example.com/item/1234"),
        ("electronics", "USB-C to 5.5x2.1mm", "USBC-5521", "https://example.com/item/1234"),
        ("electronics", "USB-C PD Emulator Data Cable to DC 2.5mm", "CBL-01", "https://example.com/item/1234"),
        ("hardware", "USB-C PD Emulator Data Cable to DC 2.5mm", "CBL-01", "https://example.com/item/1234"),
        ("tools", "USB-C PD Emulator Data Cable to DC 2.5mm", "CBL-01", "https://example.com/item/1234"),
        ("vision", "USB-C to DC Power Cable (charging only, no data transfer)", "CBL-01", "https://example.com/item/1234"),
        ("electronics", "USB-C Data Cable 1m", "CBL-01", "https://example.com/usb-c-pd-emulator-cable"),
        ("accessories", "USB-C Data Cable 1m", "CAB-ADC24V", "https://example.com/usb-c-data-cable"),
    )
    for idx, (cat, item, pn, url) in enumerate(extra_usbc_bad):
        rows = [list(r) for r in base_rows] + [
            [
                f"SO101-R21-CAT-{idx}",
                cat,
                item,
                pn,
                "1",
                "8.00",
                "8.00",
                "Shop",
                url,
                "3",
                "not_ordered",
                "",
                "",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_cat_{idx}.csv", rows))
        assert not rep.ok and ({"NON_DATA_USB_CABLE", "WRONG_PSU_VOLTAGE"} & {i.code for i in rep.issues}), (
            cat,
            item,
            pn,
            url,
            rep.issues,
        )

    # Unicode dashes & full-width USB-C across wiring and non-wiring categories with ID-only URL.
    for u_idx, prefix in enumerate(
        ("USB\u2010C", "USB\u2011C", "USB\u2013C", "USB\u2212C", "USB\uff0dC", "\uff35\uff33\uff22-C")
    ):
        for c_idx, cat in enumerate(("wiring", "electronics", "hardware", "tools", "vision")):
            rows = [list(r) for r in base_rows] + [
                [
                    f"SO101-R21-UNI-{u_idx}-{c_idx}",
                    cat,
                    f"{prefix} PD Emulator Data Cable to DC 2.5mm",
                    "CBL-01",
                    "1",
                    "8.00",
                    "8.00",
                    "Shop",
                    "https://www.amazon.com/dp/B0ABCDEFGH",
                    "3",
                    "not_ordered",
                    "",
                    "",
                ]
            ]
            rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_uni_{u_idx}_{c_idx}.csv", rows))
            assert not rep.ok and "NON_DATA_USB_CABLE" in {i.code for i in rep.issues}, (
                prefix,
                cat,
                rep.issues,
            )

    # Valid passive USB-C cable under non-wiring category triggers MISCATEGORIZED_ROW and does not
    # satisfy MISSING_USB_DATA_CABLE.
    rows_miscat_wir = [list(r) for r in base_rows]
    rows_miscat_wir[5][1] = "accessories"
    rep_miscat_wir = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r21_miscat_wir.csv", rows_miscat_wir))
    assert not rep_miscat_wir.ok
    assert {"MISCATEGORIZED_ROW", "MISSING_USB_DATA_CABLE"} <= {i.code for i in rep_miscat_wir.issues}

    # Benign non-cable USB-C devices under vision/electronics MUST PASS cleanly.
    for idx, (cat, item, pn, url) in enumerate(
        (
            ("vision", "1080p 1920x1080 USB-C UVC Webcam (30 fps)", "UVC-CAM-1080P", "https://example.com/usb-c-webcam"),
            ("electronics", "4-Port USB-C Hub", "USB-HUB-4P", "https://example.com/usb-c-hub"),
        )
    ):
        rows = [list(r) for r in base_rows] + [
            [f"SO101-R21-OKDEV-{idx}", cat, item, pn, "1", "20.00", "20.00", "Shop", url, "3", "not_ordered", "", ""]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_okdev_{idx}.csv", rows))
        assert rep.ok, (cat, item, rep.issues)

    # category="power" USB-C PD triggers/sinks/cables MUST FAIL even when stating 5V 5A.
    for idx, (pn, item, url) in enumerate(
        (
            ("ZY12PDN-5V5A", "USB-C 5V 5A PD Trigger Power Cable (5.5x2.1mm)", "https://example.com/zy12pdn-usb-c-pd-trigger-5v-5a"),
            ("CH224K-5V5A", "5V 5A DC Power Supply (5.5x2.1mm)", "https://example.com/psu-5v-5a"),
            ("PSU-5V5A", "5V 5A DC Power Supply (5.5x2.1mm)", "https://example.com/usb-c-zy12pdn-5v-5a"),
            ("USBC-SINK", "USB-C 5V 5A Active Sink Power Supply", "https://example.com/psu-5v-5a"),
            ("USBC-5521", "USB-C to 5.5x2.1mm 5V 5A Power Cable", "https://example.com/usb-c-5521"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = item
        rows[4][3] = pn
        rows[4][8] = url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_pwr_pd_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (pn, item, rep.issues)

    # Plural USB-C hazard URLs, underscore barrel URLs, and M12V/ADC24V wiring SKUs MUST FAIL.
    for idx, bad_u in enumerate(
        (
            "https://example.com/usb_c_5_5_2_1_cable",
            "https://example.com/usb-c-5_5-2_1-cable",
            "https://example.com/usb-c-5_5mm-2_5mm",
            "https://example.com/usb_c_2_1_5_5",
            "https://example.com/usb_c_5_5/2_1",
            "https://example.com/usb_c_dc5_5_cable",
            "https://example.com/usb-c-to-dc5_5-cable",
            "https://example.com/usb_c_dc3_5_cable",
            "https://example.com/usb_c_dc2_1_cable",
            "https://example.com/usb_c_dc4_0_cable",
            "https://example.com/usb-c-pigtails",
            "https://example.com/usb-c-pd-sinks",
            "https://example.com/usb-c-screw-terminals",
            "https://example.com/usb-c-breakouts",
            "https://example.com/usb-c-triggers",
            "https://example.com/usb-c-data-cable-m12v",
            "https://example.com/usb_c_12_20v_cable",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[5][8] = bad_u
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_wir_url_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_u, rep.issues)

    for idx, bad_pn in enumerate(("CAB-ADC24V", "USBC-M12V")):
        rows = [list(r) for r in base_rows]
        rows[5][3] = bad_pn
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_wir_pn_{idx}.csv", rows))
        assert not rep.ok and {"NON_DATA_USB_CABLE", "WRONG_PSU_VOLTAGE"} <= {i.code for i in rep.issues}, (
            bad_pn,
            rep.issues,
        )

    # 2. OPUS-R20-2, CARBON-R20-3 & NEON-R20-5: multipack length URLs, Gen 2x2 Unicode '×', and 90° PASS.
    for s in ("2 x 1.5 m", "2 x 10 ft", "3 x 0.5 m", "2X10FT", "2x1-5m", "2-x-1-8m"):
        assert vs._find_barrel_or_dim_hazard(s) is None, s
    for idx, ok_u in enumerate(
        (
            "https://example.com/usb-c-data-cable-2x10ft",
            "https://example.com/usb-c-data-cable-2x1-5m",
            "https://example.com/usb-c-data-cable-2-x-1-8m",
            "https://example.com/usb_c_gen_2x2_data_cable",
        )
    ):
        assert vs._find_passive_usbc_url_hazard(ok_u) is None, ok_u
        rows = [list(r) for r in base_rows]
        rows[5][8] = ok_u
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_wir_ok_{idx}.csv", rows))
        assert rep.ok, (ok_u, rep.issues)

    assert vs._diagnose_passive_usb_data_cable("USB-C 3.2 Gen 2\u00d72 Data Cable (1 m)", "USBC-1M") is None
    assert vs._diagnose_passive_usb_data_cable("USB-C Data Cable 1m (90\u00b0 right angle)", "USBC-90") is None
    assert vs._diagnose_passive_usb_data_cable("USB-C Data Cable 1m 90\u00b0", "USBC-90") is None
    assert vs._diagnose_passive_usb_data_cable("USB-C Data Cable 1m 90\u00b0x", "USBC-90") is not None

    # 3. NEON-R20-1 & CARBON-R20-1: full electrical prefix unification, >=50V decimals, and range-vs-decimal fail-closed.
    for idx, (bad_psu, exp_code) in enumerate(
        (
            ("4-9V 5A DC Power Supply (5.5x2.1mm center-positive barrel)", "WRONG_PSU_VOLTAGE"),
            ("4-8V 5A DC Power Supply (5.5x2.1mm center-positive barrel)", "WRONG_PSU_VOLTAGE"),
            ("4_9V 5A DC Power Supply (5.5x2.1mm center-positive barrel)", "WRONG_PSU_VOLTAGE"),
            ("5-2V 5A DC Power Supply (5.5x2.1mm center-positive barrel)", "WRONG_PSU_VOLTAGE"),
            ("PSU-5-4-9V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("2025-4-9V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("OUTPUT12-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("VOUT12-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("PWR12-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("LAPTOP19-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("ADAPTER19-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("BUCK12-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("52_5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE"),
            ("5V 5-2A DC Power Supply (5.5x2.1mm center-positive barrel)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V 5_2A DC Power Supply (5.5x2.1mm center-positive barrel)", "INSUFFICIENT_PSU_CURRENT"),
            ("5V OUTPUT1-5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
            ("5V VOUT0-5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_psu
        rows[4][3] = "PSU-R21"
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_rng_{idx}.csv", rows))
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (bad_psu, rep.issues)

    assert vs._extract_volts("52_5V 5A DC Power Supply", allow_ambiguous_12v_sku=False) == [52.5]
    for idx, bad_u_volt in enumerate(
        ("https://example.com/psu_12_5v_5a", "https://example.com/52_5v-5a")
    ):
        rows_u = [list(r) for r in base_rows]
        rows_u[4][8] = bad_u_volt
        rep_u = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_url_v_{idx}.csv", rows_u))
        assert not rep_u.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_u.issues}, (
            bad_u_volt,
            rep_u.issues,
        )

    rows_srv_75 = [list(r) for r in base_rows]
    rows_srv_75[0][2] = "Feetech STS3215-C001 Smart Bus Servo (7-5V, 1/345)"
    rep_srv_75 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r21_srv_75.csv", rows_srv_75))
    assert not rep_srv_75.ok and "WRONG_SERVO_VOLTAGE" in {i.code for i in rep_srv_75.issues}

    assert vs.normalize_variant("STS3215-C001 12-5V") == "C047"
    assert vs.normalize_variant("STS3215-C001 OUTPUT12-5V") == "C047"
    assert vs.normalize_variant("STS3215-C001 12_5V") == "C047"

    # 4. NEON-R20-3, CARBON-R20-2 & OPUS-R20-3: structural AC-output detector (glued 5VAC5A,
    # AC plug-in/wall transformers & AC-only wall chargers fail; valid 100-240V 50/60Hz AC & DC PSUs pass).
    for idx, (ac_item, ac_url) in enumerate(
        (
            ("5VAC5A Power Supply", "https://example.com/5vac5a-power-supply"),
            ("5V 5A AC Plug-in Transformer Power Supply (5.5x2.1mm)", "https://example.com/psu"),
            ("5V 5A AC Plug-In Transformer", "https://example.com/psu"),
            ("5V AC Plug-In Transformer 5A", "https://example.com/psu"),
            ("5V 5A AC Wall Plug Transformer", "https://example.com/5v-5a-ac-wall-plug-transformer"),
            ("5V 5A AC Line Transformer", "https://example.com/psu"),
            ("5V 5A AC Outlet Transformer", "https://example.com/psu"),
            ("5V 5A AC Cord Transformer", "https://example.com/psu"),
            ("5V 5A AC Wall Charger (5.5x2.1mm)", "https://example.com/5v-5a-ac-wall-charger"),
            ("5V 5A AC Wall Plug (5.5x2.1mm)", "https://example.com/psu"),
            ("5V 5A AC Plug Power Supply (5.5x2.1mm)", "https://example.com/psu"),
            ("5V 5A AC Cord Power Supply (5.5x2.1mm)", "https://example.com/psu"),
            ("5V 5A AC Outlet Power Supply (5.5x2.1mm)", "https://example.com/psu"),
            ("5V 5A Power Supply, output 5V 5A, AC wall charger", "https://example.com/psu"),
            ("5V 5A DC Output, AC Plug-In Transformer", "https://example.com/psu"),
            ("5V 5A DC Output, AC Wall Plug Transformer", "https://example.com/psu"),
            ("5V 5A Power Supply (100-240V 50/60Hz, AC output)", "https://example.com/psu"),
            ("5V 5A Power Supply (100-240V 50/60Hz, AC 5V 5A)", "https://example.com/psu"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ac_item
        rows[4][3] = "PSU-5V5A"
        rows[4][8] = ac_url
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_ac_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (ac_item, rep.issues)

    for idx, ok_ac in enumerate(
        (
            "5V 5A DC Power Supply (100-240V 50/60Hz AC, 5.5x2.1mm)",
            "5V 5A DC Power Supply (100-240V, 50/60Hz, AC)",
            "AC Power Supply 5V DC 5A (5.5x2.1mm)",
            "5V 5A, AC/DC Power Supply",
            "5V 5A DC Power Supply, AC in / DC out",
            "Output 5V 5A, AC wall charger (DC output)",
            "5V DC 5A Power Supply with AC Plug",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_ac
        rows[4][3] = "PSU-5V5A"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r21_ac_ok_{idx}.csv", rows))
        assert rep.ok, (ok_ac, rep.issues)


def test_r22_unicode_cf_schemeless_url_prefixes_pd_sink_ac_and_mutant_kills(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    # 1. NEON-R21-4, OPUS-R21-3 & OPUS-R21-5: Cf format stripping (ZWSP/SHY/WJ/%E2%80%8B),
    # uniform Unicode normalization across C047/ratio/USB-C/electrical, U+2015 kill, no dead U+FF0D.
    assert 0xFF0D not in vs._UNICODE_DASH_TRANS
    assert vs._normalize_unicode_text("12\uff0d5V") == "12-5V"
    assert vs._normalize_unicode_text("12\u20155V") == "12-5V"
    assert vs.normalize_gear_ratio("1\uff0f147") == "1/147"
    assert vs.normalize_gear_ratio("1/\u200b147") == "1/147"

    for code in ("\uff23047", "C\u200b047", "C\u00ad047", "C\u2060047"):
        assert vs.normalize_variant(f"STS3215-{code}") == "C047", repr(code)
        rows = [list(r) for r in base_rows]
        rows[0][2] = f"Feetech STS3215-{code} Smart Bus Servo (7.4V, 1/345, Follower J1-J6)"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_c047_{ord(code[1])}.csv", rows))
        assert not rep.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep.issues}, (code, rep.issues)

    for idx, bad_ratio in enumerate(("1\uff0f147", "1/\u200b147", "1\uff1a147")):
        rows = [list(r) for r in base_rows]
        rows[0][2] = f"Feetech STS3215-C001 Smart Bus Servo (7.4V, {bad_ratio}, Follower J1-J6)"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_ratio_{idx}.csv", rows))
        assert not rep.ok and "GEAR_RATIO_MISMATCH" in {i.code for i in rep.issues}, (
            bad_ratio,
            rep.issues,
        )

    for idx, cf_item in enumerate(("USB\u200b-C Charge-Only Cable", "USB\u00ad-C Charge-Only Cable")):
        rows = [list(r) for r in base_rows] + [
            [
                f"SO101-R22-CFW-{idx}",
                "wiring",
                cf_item,
                "CHG-01",
                "1",
                "5.00",
                "5.00",
                "Shop",
                "https://example.com/cable",
                "3",
                "not_ordered",
                "",
                "",
            ]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_cf_wir_{idx}.csv", rows))
        assert not rep.ok and "NON_DATA_USB_CABLE" in {i.code for i in rep.issues}, (
            cf_item,
            rep.issues,
        )

    rows_act_zw = [list(r) for r in base_rows]
    rows_act_zw[0][2] = "Feetech STS3215-C001 Servo 7.4V / 12\u200bV Dual"
    rep_act_zw = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r22_act_zw12.csv", rows_act_zw))
    assert not rep_act_zw.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep_act_zw.issues}

    rows_act_u = [list(r) for r in base_rows]
    rows_act_u[0][8] = "https://example.com/sts3215-c0%E2%80%8B47-12%E2%80%8Bv"
    rep_act_u = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r22_act_uzw.csv", rows_act_u))
    assert not rep_act_u.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep_act_u.issues}

    for idx, (col, val) in enumerate(
        (
            (2, "12\u200bV 5A Power Supply (5V nominal)"),
            (2, "5V 5A A\u200bC Output Transformer"),
            (8, "https://example.com/psu-12%E2%80%8Bv-5a"),
            (2, "12\u20155V 5A DC Power Supply"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][col] = val
        rows[4][3] = "PSU-R22"
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_psu_uni_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (val, rep.issues)

    rows_srv_u2015 = [list(r) for r in base_rows]
    rows_srv_u2015[0][2] = "Feetech STS3215-C001 Smart Bus Servo (12\u20155V, 1/345)"
    rep_srv_u2015 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r22_srv_u2015.csv", rows_srv_u2015))
    assert not rep_srv_u2015.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep_srv_u2015.issues}

    # 2. OPUS-R21-1: schemeless and scheme URLs undergo identical percent-decoding & NFKC in USB-C scan.
    for idx, bad_u in enumerate(
        (
            "example.com/usb-c-data-cable-%74%72%69%67%67%65%72",
            "https://example.com/usb-c-data-cable-%74%72%69%67%67%65%72",
            "example.com/usb-c-data-cable-pd-%73ink",
            "https://example.com/usb-c-data-cable-pd-%73ink",
            "example.com/usb-c-data-cable-%7A%79%31%32%70%64%6E",
            "https://example.com/usb-c-data-cable-%7A%79%31%32%70%64%6E",
            "example.com/usb-c-data-cable-\uff54\uff52\uff49\uff47\uff47\uff45\uff52",
            "https://example.com/usb-c-data-cable-\uff54\uff52\uff49\uff47\uff47\uff45\uff52",
        )
    ):
        assert vs._find_passive_usbc_url_hazard(bad_u) is not None, bad_u
        rows = [list(r) for r in base_rows]
        rows[5][8] = bad_u
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_schemeless_{idx}.csv", rows))
        codes = {i.code for i in rep.issues}
        assert not rep.ok and {"MISSING_USB_DATA_CABLE", "WRONG_PSU_VOLTAGE"} <= codes, (
            bad_u,
            rep.issues,
        )

    for idx, ok_u in enumerate(
        (
            "www.amazon.com/s?k=USB-C+data+cable+1m",
            "https://www.amazon.com/s?k=USB-C+data+cable+1m",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[5][8] = ok_u
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_schemeless_ok_{idx}.csv", rows))
        assert rep.ok, (ok_u, rep.issues)

    # 3. NEON-R21-1, OPUS-R21-2 & CARBON-R21-5: underscore ranges, generalized prefixes, _fold_volt & dashes.
    for idx, act_u in enumerate(
        (
            "https://example.com/sts3215-c001-12_7_4v",
            "https://example.com/sts3215-c001-12_7.4v",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[0][8] = act_u
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_act_ur_{idx}.csv", rows))
        assert not rep.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep.issues}, (act_u, rep.issues)

    for idx, pwr_u in enumerate(
        (
            "https://example.com/psu_12_5_0v_5a",
            "https://example.com/psu_24_5.0v_5a",
            "https://example.com/psu_120_5v_5a",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][8] = pwr_u
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_pwr_ur_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (pwr_u, rep.issues)

    for idx, pfx in enumerate(("XY", "B", "STEPDOWN", "MODULE", "OUTPUT")):
        for sfx, exp_code, pn in (
            ("12-5V 5A DC Power Supply", "WRONG_PSU_VOLTAGE", "PSU-5V-5A-5521"),
            ("12-5.0V 5A DC Power Supply", "WRONG_PSU_VOLTAGE", "PSU-5V-5A-5521"),
            ("1-5A DC Power Supply", "INSUFFICIENT_PSU_CURRENT", "PSU-5V"),
            ("4-9A DC Power Supply", "INSUFFICIENT_PSU_CURRENT", "PSU-5V"),
        ):
            item_txt = f"{pfx}{sfx}" if "V " in sfx else f"5V {pfx}{sfx}"
            rows = [list(r) for r in base_rows]
            rows[4][2] = item_txt
            rows[4][3] = pn
            rows[4][12] = ""
            rep = vs.validate_bom_csv(
                _write_bom_csv(tmp_path / f"r22_pfx_{idx}_{exp_code}_{len(sfx)}.csv", rows)
            )
            assert not rep.ok and exp_code in {i.code for i in rep.issues}, (item_txt, rep.issues)

    assert vs.normalize_variant("STS3215-C001-7-4V") == "C001"
    assert vs._extract_volts("STS3215-C001-7-4V") == [7.4]
    assert vs._extract_volts("STS3215-C001 6.0-7-4V") == [6.0, 7.4]
    assert vs._extract_volts("3_3v") == [3.3]
    assert vs._extract_volts("3-3v") == [3.3]
    assert vs._extract_volts("psu_5_1v_5a_dc") == [5.1]

    for idx, ok_srv in enumerate(
        (
            "Feetech STS3215-C001 (7-4V, 1/345)",
            "Feetech STS3215-C001 (7_4V, 1/345)",
            "STS3215-C001-7-4V (1/345)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[0][2] = ok_srv
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_ok_74v_{idx}.csv", rows))
        assert rep.ok, (ok_srv, rep.issues)

    for idx, (row_idx, ok_u) in enumerate(
        (
            (9, "https://example.com/usb_camera_3_3v"),
            (9, "https://example.com/usb-camera-3-3v"),
            (4, "https://example.com/psu_5_1v_5a_dc"),
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[row_idx][8] = ok_u
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_ok_dec_u_{idx}.csv", rows))
        assert rep.ok, (row_idx, ok_u, rep.issues)

    for idx, dash in enumerate(("\u2010", "\u2011", "\u2012", "\u2013", "\u2014", "\u2015", "\u2212")):
        rows = [list(r) for r in base_rows]
        rows[5][2] = f"USB{dash}C Data Cable 1m"
        rows[5][3] = f"USBC{dash}1M"
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_dash_ok_{idx}.csv", rows))
        assert rep.ok, (repr(dash), rep.issues)

    # 4. NEON-R21-2, CARBON-R21-1, OPUS-R21-4 & CARBON-R21-7 (M3a, M6, M7/M19):
    # Bare PD-sink/trigger ICs and USB-to-barrel leads fail across ALL categories without literal USB-C;
    # power-row USB-C barrel/cable/sink URLs fail; retriggerable / no-trigger PSU wording passes.
    for idx, (cat, item, pn, url) in enumerate(
        (
            ("accessories", "CH224K Breakout Board", "CH224K", "https://example.com/item"),
            ("electronics", "CH224K Breakout Board", "CH224K", "https://example.com/item"),
            ("wiring", "CH224K Breakout Board", "CH224K", "https://example.com/item"),
            ("accessories", "ZY12PDN Breakout Board", "ZY12PDN", "https://example.com/item"),
            ("electronics", "HUSB238 Breakout Board", "HUSB238", "https://example.com/item"),
            ("accessories", "IP2721 Breakout Board", "IP2721", "https://example.com/item"),
            ("accessories", "PD Spoofer Breakout Board", "PD-Spoofer", "https://example.com/item"),
            ("accessories", "QC Trigger Breakout Board", "QC-Trigger", "https://example.com/item"),
            ("electronics", "CH224K USB PD Sink Breakout", "CH224K", "https://www.amazon.com/dp/B0ABCDEFGH"),
            ("electronics", "HUSB238 USB PD Sink Breakout (Adafruit 5807)", "ADA-5807", "https://www.adafruit.com/product/5807"),
            ("wiring", "IP2721 USB PD Negotiator Cable to 5.5x2.1mm", "IP2721-5521", "https://www.amazon.com/dp/B0ABCDEFGH"),
            ("wiring", "USB PD Emulator Data Cable to 5.5x2.1mm", "CBL-01", "https://www.amazon.com/dp/B0ABCDEFGH"),
            ("wiring", "USB to 5.5x2.1mm DC Barrel Power Cable", "USB-5521", "https://www.amazon.com/dp/B0ABCDEFGH"),
            ("accessories", "ZY12PDN Fast Charge Sink Board", "ZY12PDN", "https://www.amazon.com/dp/B0ABCDEFGH"),
        )
    ):
        rows = [list(r) for r in base_rows] + [
            [f"SO101-R22-PD-{idx}", cat, item, pn, "1", "8.00", "8.00", "Shop", url, "3", "not_ordered", "", ""]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_bare_pd_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            cat,
            item,
            rep.issues,
        )

    # Power-row USB-C barrel/cable/sink URLs (incl. M6 url_sink kill)
    for idx, pwr_url in enumerate(
        (
            "https://example.com/usb-c-to-dc-5521-barrel-cable",
            "https://example.com/usb-c-5v-5a-power-cable",
            "https://www.amazon.com/usb-c-power-cable-5v-5a-barrel/dp/B0ABCDEFGH",
            "https://www.amazon.com/usb-c-to-dc-5521-cable-5v-5a/dp/B0ABCDEFGH",
            "https://example.com/usb-c-active-sink",
            "https://example.com/usb-c-5521",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][8] = pwr_url
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_pwr_usbc_u_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            pwr_url,
            rep.issues,
        )

    # Passive power accessory PD-trigger & USB-C barrel URL (kills M3a at verify_servos.py:3402)
    for idx, (item, url) in enumerate(
        (
            ("5V DC Splitter", "https://example.com/usb-c-to-dc-5521-barrel-cable"),
            ("5V DC Splitter (CH224K)", "https://example.com/splitter"),
        )
    ):
        rows = [list(r) for r in base_rows] + [
            [f"SO101-R22-PSPL-{idx}", "power", item, "SPL-5V", "1", "4.00", "4.00", "Shop", url, "3", "not_ordered", "", ""]
        ]
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_pspl_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            item,
            url,
            rep.issues,
        )

    # Non-wiring USB-C row with barrel token ONLY in percent-encoded URL (kills M7/M19 at verify_servos.py:2970)
    rows_m19 = [list(r) for r in base_rows] + [
        [
            "SO101-R22-M19",
            "accessories",
            "USB-C Dongle",
            "ACC-01",
            "1",
            "5.00",
            "5.00",
            "Shop",
            "https://example.com/item-5.5%C3%972.1mm",
            "3",
            "not_ordered",
            "",
            "",
        ]
    ]
    rep_m19 = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r22_m19.csv", rows_m19))
    assert not rep_m19.ok and "NON_DATA_USB_CABLE" in {i.code for i in rep_m19.issues}, rep_m19.issues

    # OPUS-R21-4: retriggerable and negated trigger wording pass while active PD trigger still fails.
    for idx, ok_trig_psu in enumerate(
        (
            "5V 5A Power Supply, retriggerable",
            "5V 5A Power Supply (no trigger needed)",
            "5V 5A Power Supply (without PD trigger)",
            "5V 5A Power Supply (non-trigger fixed DC)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = ok_trig_psu
        rows[4][3] = "PSU-5V-5A-5521"
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_ok_trig_{idx}.csv", rows))
        assert rep.ok, (ok_trig_psu, rep.issues)

    rows_bad_trig = [list(r) for r in base_rows]
    rows_bad_trig[4][2] = "5V 5A USB-C PD Trigger Power Supply"
    rows_bad_trig[4][3] = "PSU-5V-5A-5521"
    rows_bad_trig[4][12] = ""
    rep_bad_trig = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r22_bad_trig.csv", rows_bad_trig))
    assert not rep_bad_trig.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_bad_trig.issues}

    # 5. NEON-R21-3 & CARBON-R21-2: AC 50/60Hz without mains voltage/DC, Plug_In/Adapter-Transformer,
    # DC Jack/Plug/Barrel connector nouns, and prefix IEC '~5V 5A'.
    for idx, bad_ac in enumerate(
        (
            "5V 5A (AC 50/60Hz) Power Supply",
            "5V 5A (AC 50/60Hz) Transformer",
            "5V 5A, AC 50/60Hz Transformer",
            "5V 5A DC AC Plug_In Transformer",
            "5V 5A DC AC Adapter-Transformer",
            "5V 5A DC Jack, AC Wall Adapter",
            "5V 5A DC Plug, AC Power Supply",
            "5V 5A DC Barrel, AC Wall Charger",
            "~5V 5A Power Supply (5.5x2.1mm)",
            "Output: ~ 5V 5A Power Supply (5.5x2.1mm)",
        )
    ):
        rows = [list(r) for r in base_rows]
        rows[4][2] = bad_ac
        rows[4][3] = "PSU-TEST"
        rows[4][12] = ""
        rep = vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r22_ac_bad_{idx}.csv", rows))
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_ac,
            rep.issues,
        )


def test_r23_prefix_clause_negation_unicode_lists_crossfield_driver_url_and_mutants(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()

    def _run_row(tag: str, idx: int, **updates: str) -> vs.ValidationReport:
        col_map = {"cat": 1, "item": 2, "pn": 3, "url": 8, "trap": 12}
        rows = [list(r) for r in base_rows]
        for key, val in updates.items():
            rows[idx][col_map[key]] = val
        return vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r23_{tag}.csv", rows))

    # 1. NEON-1 & VS25: generic prefix splitting NEVER synthesizes English negations/qualifiers.
    for idx, (col, val) in enumerate(
        (
            ("pn", "STS3215-C001-NO12-0V"),
            ("pn", "STS3215-C001-NO12_0V"),
            ("pn", "STS3215-C001-NOT12-0V"),
            ("pn", "STS3215-C001-NON12-0V"),
            ("url", "https://example.com/sts3215-c001-no12-0v"),
        )
    ):
        rep = _run_row(f"act_pfx_{idx}", 0, **{col: val})
        assert not rep.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep.issues}, (val, rep.issues)

    for idx, (col, val) in enumerate(
        (
            ("pn", "PSU-5V-NO12-0V"),
            ("pn", "PSU-5V-NOT12_0V"),
            ("pn", "PSU-5V-NO5-12V"),
            ("url", "https://example.com/psu-5v-5a-no12-0v"),
        )
    ):
        rep = _run_row(f"psu_vpfx_{idx}", 4, **{col: val})
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (val, rep.issues)

    for idx, tok in enumerate(("NO2-0A", "PEAK2-0A", "FUSE2-0A")):
        rep = _run_row(f"psu_apfx_{idx}", 4, pn=f"PSU-5V-{tok}")
        assert not rep.ok and "INSUFFICIENT_PSU_CURRENT" in {i.code for i in rep.issues}, (
            tok,
            rep.issues,
        )

    # VS25 kill: benign glued voltage prefixes ("OUT5_2V", "DC5_1V") + spaced "(NOT 12-0V)" PASS.
    for idx, ok_item in enumerate(
        (
            "OUT5_2V 5A DC Power Supply",
            "DC5_1V 5A DC Power Supply",
            "5V 5A DC Power Supply (NOT 12-0V)",
        )
    ):
        rep = _run_row(f"vs25_ok_{idx}", 4, item=ok_item, pn="PSU-5V-5A-5521", trap="")
        assert rep.ok, (ok_item, rep.issues)

    # 2. OPUS-1 & CARBON-1: clause-aware PD-trigger negation & negated-DC AC handling.
    for idx, bad_trig in enumerate(
        (
            "5V 5A DC Power Supply (useless without a PD trigger board)",
            "5V 5A DC Power Supply; do not use without trigger",
            "5V 5A DC Power Supply (will not output 5V w/o a PD trigger)",
            "5V 5A DC Power Supply (cannot power servos without a QC trigger module)",
            "5V 5A DC Power Supply (no PD trigger? servos will not move)",
            "5V 5A DC Power Supply (only works with no decoy removed)",
        )
    ):
        rep = _run_row(f"trig_req_{idx}", 4, item=bad_trig, pn="PSU-5V-5A-5521", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_trig,
            rep.issues,
        )

    rep_trig_url = _run_row(
        "trig_req_url",
        4,
        url="https://www.amazon.com/s?k=5V+5A+DC+power+supply+useless+without+pd+trigger+board",
    )
    assert not rep_trig_url.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_trig_url.issues}

    for idx, bad_ac in enumerate(
        (
            "5V 5A AC Power Supply, not a DC supply",
            "5V 5A AC Adapter (not DC output)",
            "5V 5A AC Adapter (no DC output)",
        )
    ):
        rep = _run_row(f"neg_dc_ac_{idx}", 4, item=bad_ac, pn="PSU-5V-5A-5521", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_ac,
            rep.issues,
        )

    for idx, (it, u) in enumerate(
        (
            ("5V 5A DC Power Supply (no-trigger design)", base_rows[4][8]),
            (
                "5V 5A DC Power Supply (5.5x2.1mm center-positive barrel, no USB-C PD trigger)",
                "https://www.amazon.com/dp/B07XJ8C8F5",
            ),
            (
                "5V 5A DC Power Supply (5.5x2.1mm barrel)",
                "https://example.com/5V-5A-DC-PSU-no-USB-C-PD-trigger-5521",
            ),
        )
    ):
        rep = _run_row(f"ok_disc_{idx}", 4, item=it, pn="PSU-5V-5A-5521", url=u, trap="")
        assert rep.ok, (it, u, rep.issues)

    # 3. NEON-2 & CARBON-1: cross-field USB/USB-C + barrel monotonicity, PD/PPS sinks & passive cords.
    for idx, (it, pn, u) in enumerate(
        (
            (
                "5V 5A DC Power Supply (5.5x2.1mm barrel)",
                "PSU-5V-5A-5521",
                "https://shop.example/usb-c-5v-5a-power-supply",
            ),
            (
                "USB-C 5V 5A DC Power Supply",
                "PSU-5V-5A",
                "https://shop.example/dc-5521-5v-5a-supply",
            ),
            (
                "USB 5V 5A DC Power Supply",
                "PSU-5V-5A",
                "https://shop.example/dc-5521-5v-5a-supply",
            ),
            (
                "5V 5A USB-C Power Supply",
                "PSU-5V-5A",
                "https://www.amazon.com/USB-to-5.5x2.1mm-5V-5A-Power/dp/B000000001",
            ),
            (
                "5V 5A DC Power Supply (5.5x2.1mm barrel)",
                "PSU-5V-5A-5521",
                "https://www.amazon.com/USB-C-5V-5A-Adapter/dp/B07XJ8C8F5",
            ),
            (
                "Type-C 5V 5A DC Power Supply",
                "PSU-5V-5A",
                "https://shop.example/dc-5521-5v-5a-supply",
            ),
            (
                "5V 5A Power Delivery Sink Module",
                "MOD-5V-5A",
                "https://example.com/mod-5v-5a",
            ),
            (
                "5V 5A PPS Sink Module",
                "MOD-5V-5A",
                "https://example.com/mod-5v-5a",
            ),
        )
    ):
        rep = _run_row(f"cross_pd_{idx}", 4, item=it, pn=pn, url=u, trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            it,
            u,
            rep.issues,
        )

    for idx, (it, pn) in enumerate(
        (
            ("USB 5V 5A Power Cable", "CBL-5V-5A"),
            ("5V 5A DC Power Cord (5.5x2.1mm)", "CORD-5V-5A"),
            ("5V 5A 5.5x2.1mm Barrel Cable", "CBL-5521-5V-5A"),
            ("5V 5A Power Lead", "LEAD-5V-5A"),
            ("5V 5A Barrel Cord", "CORD-5521"),
        )
    ):
        rep = _run_row(
            f"passive_cord_{idx}", 4, item=it, pn=pn, url="https://example.com/cord", trap=""
        )
        assert not rep.ok and "MISSING_POWER_SUPPLY" in {i.code for i in rep.issues}, (
            it,
            rep.issues,
        )

    # 4. OPUS-2, CARBON-2 & NEON-6: combining marks, 10 dashes, fraction slashes, Cyrillic/Greek confusables.
    for cp in (0x30FC, 0x2796, 0x02D7, 0x2043, 0x2E3A, 0x2500, 0x2E3B, 0x23AF, 0x058A, 0x1806):
        rep = _run_row(
            f"dash_{cp:04x}", 4, item=f"12{chr(cp)}5V 5A DC Power Supply", pn="PSU-5V-5A-5521", trap=""
        )
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            hex(cp),
            rep.issues,
        )

    for idx, mark in enumerate(("\u0300", "\u034f", "\ufe0f")):
        rep = _run_row(
            f"mn_12v_{idx}",
            4,
            item=f"5V / 12{mark}V 5A DC Power Supply (5.5x2.1mm)",
            pn="PSU-5V-5A-5521",
            trap="",
        )
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            repr(mark),
            rep.issues,
        )

    # Precomposed accented Greek Alpha-with-tonos (U+0386 -> NFKD U+0391 + U+0301 -> 'A') caught post-NFKD.
    assert vs._normalize_unicode_text("5V 2\u0386") == "5V 2A"
    rep_tonos = _run_row(
        "tonos_2a",
        4,
        item="5V 5A / 2\u0386 DC Power Supply (5.5x2.1mm)",
        pn="PSU-5V-5A-5521",
        trap="",
    )
    assert not rep_tonos.ok and "INSUFFICIENT_PSU_CURRENT" in {i.code for i in rep_tonos.issues}, (
        rep_tonos.issues
    )

    for idx, updates in enumerate(
        (
            {"pn": "STS3215-C\u0300047"},
            {"pn": "STS3215-\u0421047"},
            {"item": "Feetech STS3215-\u0421047 Smart Bus Servo (7.4V, 1/345, Follower J1-J6)"},
            {"item": "Feetech STS3215-\u03f9047 Smart Bus Servo (7.4V, 1/345, Follower J1-J6)"},
            {"url": "https://www.seeedstudio.com/STS3215-C%CC%80047.html"},
            {"url": "https://www.seeedstudio.com/STS3215-%D0%A1047.html"},
        )
    ):
        rep = _run_row(f"conf_c047_{idx}", 0, **updates)
        assert not rep.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep.issues}, (
            updates,
            rep.issues,
        )

    for idx, bad_ratio in enumerate(("1\u2044147", "1\u2215147", "147\u22361")):
        rep = _run_row(
            f"conf_ratio_{idx}",
            0,
            item=f"Feetech STS3215-C001 Smart Bus Servo (7.4V, {bad_ratio}, Follower J1-J6)",
        )
        assert not rep.ok and "GEAR_RATIO_MISMATCH" in {i.code for i in rep.issues}, (
            bad_ratio,
            rep.issues,
        )

    rows_comb_wir = [list(r) for r in base_rows] + [
        [
            "SO101-WIR-02",
            "wiring",
            "USB\u0300-C Cable (charge only, no data)",
            "CBL-1",
            "1",
            "5.00",
            "5.00",
            "Shop",
            "https://example.com/cbl",
            "3",
            "not_ordered",
            "",
            "",
        ]
    ]
    rep_comb_wir = vs.validate_bom_csv(_write_bom_csv(tmp_path / "r23_comb_wir.csv", rows_comb_wir))
    assert not rep_comb_wir.ok and "NON_DATA_USB_CABLE" in {i.code for i in rep_comb_wir.issues}

    # 5. OPUS-3: single-unit voltage & amp lists ("12 to 5V", "Selectable 12 or 5V", "12, 5V", "12..5V", "12 and 5V").
    for idx, v_list in enumerate(
        (
            "12 to 5V 5A DC Power Supply",
            "Selectable 12 or 5V 5A DC Power Supply",
            "12 or 5V 5A DC Power Supply",
            "12, 5V 5A DC Power Supply",
            "12..5V 5A DC Power Supply",
            "12 and 5V 5A DC Power Supply",
        )
    ):
        rep = _run_row(f"vlist_{idx}", 4, item=v_list, pn="PSU-5V-5A-5521", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            v_list,
            rep.issues,
        )

    for idx, a_list in enumerate(
        (
            "5V 1 or 5A DC Power Supply",
            "5V 2, 5A DC Power Supply",
            "5V 1..5A DC Power Supply",
            "5V 2 and 5A DC Power Supply",
        )
    ):
        rep = _run_row(f"alist_{idx}", 4, item=a_list, pn="PSU-5V-5521", trap="")
        assert not rep.ok and "INSUFFICIENT_PSU_CURRENT" in {i.code for i in rep.issues}, (
            a_list,
            rep.issues,
        )

    rep_eu_ok = _run_row("eu_comma_ok", 4, item="5,0V 5,000mA DC Power Supply", pn="PSU-5V-5521", trap="")
    assert rep_eu_ok.ok, rep_eu_ok.issues

    # 6. OPUS-4: benign USB-C accessories pass; real non-wiring USB-C cables fail.
    for tag, r_idx, it in (
        ("usbc_cam", 9, "1080p USB-C UVC Webcam (30 fps, 2 m cable)"),
        ("usbc_tester", 7, "USB-C Cable Tester"),
        ("usbc_clips", 6, "USB-C cable management clips (10-pack)"),
    ):
        rep = _run_row(tag, r_idx, item=it)
        assert rep.ok, (tag, it, rep.issues)

    rep_hrd_cbl = _run_row("hrd_charge_cbl", 6, item="USB-C charge-only cable")
    assert not rep_hrd_cbl.ok and "NON_DATA_USB_CABLE" in {i.code for i in rep_hrd_cbl.issues}

    # 7. CARBON-3: driver-board WS-xxxxx SKU & Bus Servo Adapter (B) checks in item, PN, and URL.
    for idx, updates in enumerate(
        (
            {"item": "Waveshare Bus Servo Adapter (B)", "pn": "WS-25515"},
            {"item": "Waveshare Serial Bus Servo Driver Board", "pn": "WS-19767"},
            {"item": "Waveshare Bus Servo Adapter (B)", "pn": "WS-25514"},
            {"url": "https://www.waveshare.com/bus-servo-adapter-b.htm"},
        )
    ):
        rep = _run_row(f"drv_sku_{idx}", 3, **updates)
        assert not rep.ok and "SKU_VARIANT_CONFLICT" in {i.code for i in rep.issues}, (
            updates,
            rep.issues,
        )

    # 8. CARBON-4: URL length bound & >8-pass percent-encoded URL fail-closed.
    rep_long_url = _run_row("long_url", 4, url="https://example.com/" + "a" * 3000)
    assert not rep_long_url.ok and "FIELD_TOO_LONG" in {i.code for i in rep_long_url.issues}

    enc = "12V-C047"
    for _ in range(9):
        enc = enc.replace("%", "%25") if "%" in enc else "".join(f"%{ord(c):02X}" for c in enc)
    rep_9pass = _run_row("9pass_url", 0, url=f"https://www.seeedstudio.com/{enc}")
    assert not rep_9pass.ok and "EXCESSIVE_URL_ENCODING" in {i.code for i in rep_9pass.issues}

    # 9. OPUS-5 R22 survivor kills: VS12, VS14, VS15, VS17, VS21, VS23.
    # VS12: schemeless tracking URLs strip ref_/tag cleanly.
    rep_vs12_wir = _run_row("vs12_wir", 5, url="www.amazon.com/dp/B0ABCDEFGH?ref_=ac_md_1&th=1")
    assert rep_vs12_wir.ok, rep_vs12_wir.issues
    rep_vs12_psu = _run_row("vs12_psu", 4, url="www.amazon.com/dp/B0ABCDEFGH?tag=12v-20")
    assert rep_vs12_psu.ok, rep_vs12_psu.issues

    # VS14: every PD-sink IC family in _USB_PD_TRIGGER_HAZARD_PATTERN fails closed.
    for ic in (
        "zy12pdn",
        "ch221k",
        "ch224k",
        "husb238",
        "ip2721",
        "stusb4500",
        "fusb302",
        "ap33772",
        "cypd3177",
        "tps65987",
        "tps25750",
        "wt6615",
        "ldr6015",
        "sw2303",
        "sc2021",
    ):
        rep_ic = _run_row(f"vs14_{ic}", 6, item=f"Table C-Clamps with {ic.upper()}")
        assert not rep_ic.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep_ic.issues}, (
            ic,
            rep_ic.issues,
        )

    # VS15: driver-board row PD trigger/sink tokens fail closed in item, PN, and URL.
    for idx, updates in enumerate(
        (
            {"pn": "WS-25514 ZY12PDN"},
            {"item": base_rows[3][2] + " + CH224K sink"},
            {"url": "https://example.com/bus-servo-driver-pd-trigger"},
        )
    ):
        rep = _run_row(f"vs15_{idx}", 3, **updates)
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            updates,
            rep.issues,
        )

    # VS17: fullwidth C001 in item+pn normalizes cleanly to C001 -> OK.
    rep_vs17 = _run_row(
        "vs17_fw",
        0,
        item="Feetech STS3215-\uff23\uff10\uff10\uff11 Smart Bus Servo (7.4V, 1/345, Follower J1-J6 + Leader J2)",
        pn="STS3215-\uff23\uff10\uff10\uff11",
    )
    assert rep_vs17.ok, rep_vs17.issues

    # VS21: AC mains frequency with explicit DC output (50/60Hz, 50Hz, 60 Hz) passes.
    for idx, ok_ac_freq in enumerate(
        (
            "5V 5A DC Power Supply (AC 50/60Hz)",
            "5V 5A DC Output Adapter AC 50Hz",
            "5V DC 5A PSU (AC 60 Hz)",
        )
    ):
        rep = _run_row(f"vs21_{idx}", 4, item=ok_ac_freq, pn="PSU-5V-5A-5521", trap="")
        assert rep.ok, (ok_ac_freq, rep.issues)

    # VS23: QC / Fast Charge sink/adapter phrases fail closed across categories.
    for idx, (r_idx, it) in enumerate(
        (
            (6, "QC Sink Module"),
            (6, "Fast Charge Sink Board"),
            (4, "5V 5A DC Power Supply (QC adapter)"),
        )
    ):
        rep = _run_row(f"vs23_{idx}", r_idx, item=it, trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            it,
            rep.issues,
        )


def test_r24_inverted_pd_lists_unicode_driver_ac_cables_url_bool_and_mutants(
    tmp_path: Path,
) -> None:
    import importlib

    tools_dir = str(Path(__file__).resolve().parents[3] / "tools")
    if tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)
    bs = importlib.import_module("bom_schema")
    assert vs._normalize_unicode_text is bs.normalize_unicode_text

    base_rows = _load_repo_bom_rows()

    def _run_row(tag: str, idx: int, **updates: str) -> vs.ValidationReport:
        col_map = {"cat": 1, "item": 2, "pn": 3, "url": 8, "trap": 12}
        rows = [list(r) for r in base_rows]
        for key, val in updates.items():
            rows[idx][col_map[key]] = val
        return vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r24_{tag}.csv", rows))

    # 1. OPUS-1 & NEON-3: inverted fail-closed whole-clause PD-trigger allowlist + zero PD trigger.
    for idx, bad_trig in enumerate(
        (
            "5V 5A DC Power Supply (not usable without a PD trigger)",
            "5V 5A DC Power Supply (never use without a PD trigger)",
            "5V 5A DC Power Supply (no output without a PD trigger)",
            "5V 5A DC Power Supply (stays off without a PD trigger)",
            "5V 5A DC Power Supply (servos never move without a PD trigger)",
            "5V 5A DC Power Supply (no trigger = no power)",
            "5V 5A DC Power Supply (not usable w/o a PD trigger)",
            "5V 5A DC Power Supply (does nothing without a PD trigger)",
            "5V 5A DC Power Supply (0V out without a PD trigger)",
            "5V 5A DC Power Supply (without a PD trigger it is dead weight)",
            "5V 5A DC Power Supply (useless without a PD trigger board)",
            "5V 5A DC Power Supply (requires a PD trigger unless bypassed)",
            "5V 5A DC Power Supply (only powers on with a PD trigger)",
            "5V 5A DC Power Supply (needs a PD trigger board to output 5V)",
            "5V 5A DC Power Supply (inoperable without a PD trigger)",
            "5V 5A DC Power Supply (blocked without a PD trigger)",
            "5V 5A DC Power Supply (doesn't work without PD trigger)",
            "5V 5A DC Power Supply (does not work without PD trigger)",
            "5V 5A DC Power Supply (does not output without PD trigger)",
            "5V 5A DC Power Supply (without PD trigger there is no 5V)",
        )
    ):
        rep = _run_row(f"pd_bad_{idx}", 4, item=bad_trig, pn="PSU-5V5A", url="https://example.com/psu", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_trig, rep.issues)

    for idx, ok_trig in enumerate(
        (
            "5V 5A DC Power Supply (does not need a trigger)",
            "5V 5A DC Power Supply (does not require a PD trigger)",
            "5V 5A DC Power Supply (works without a PD trigger)",
            "5V 5A DC Power Supply (no PD trigger needed)",
            "5V 5A DC Power Supply (no trigger required)",
            "5V 5A DC Power Supply (without PD trigger)",
            "5V 5A DC Power Supply (no-trigger design)",
            "5V 5A DC Power Supply (non-trigger)",
            "5V 5A DC Power Supply (zero PD trigger)",
            "5V 5A DC Power Supply (not a PD trigger)",
        )
    ):
        rep = _run_row(f"pd_ok_{idx}", 4, item=ok_trig, pn="PSU-5V5A", url="https://example.com/psu", trap="")
        assert rep.ok, (ok_trig, rep.issues)

    # 2. OPUS-2: universal worst-value electrical list tokenizer.
    for idx, bad_v_list in enumerate(
        (
            "12 to 5V 5A DC Power Supply",
            "12 & 5V 5A DC Power Supply",
            "12 + 5V 5A DC Power Supply",
            "12 und 5V 5A DC Power Supply",
            "12|5V 5A DC Power Supply",
            "12\u20265V 5A DC Power Supply",
            "12 thru 5V 5A DC Power Supply",
            "12 through 5V 5A DC Power Supply",
            "12 vs 5V 5A DC Power Supply",
            "12 \u2192 5V 5A DC Power Supply",
            "12, 9 & 5V 5A DC Power Supply",
        )
    ):
        rep = _run_row(f"vlist_{idx}", 4, item=bad_v_list, pn="PSU-5V", url="https://example.com/psu", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_v_list, rep.issues)

    for idx, bad_a_list in enumerate(
        (
            "5V 2 & 5A DC Power Supply",
            "5V 1\u20265A DC Power Supply",
            "5V 1, 2 & 5A DC Power Supply",
        )
    ):
        rep = _run_row(f"alist_{idx}", 4, item=bad_a_list, pn="PSU-5V", url="https://example.com/psu", trap="")
        assert not rep.ok and "INSUFFICIENT_PSU_CURRENT" in {i.code for i in rep.issues}, (bad_a_list, rep.issues)

    for idx, ok_ctrl in enumerate(
        (
            "5V 5A DC Power Supply (5.5x2.1mm center-positive barrel)",
            "2-pack 5V 5A DC Power Supply (5.5x2.1mm barrel)",
            "Model 2 - 5V 5A DC Power Supply (5.5x2.1mm barrel)",
            "5V 5A DC Power Supply (100-240V AC input)",
        )
    ):
        rep = _run_row(f"list_ok_{idx}", 4, item=ok_ctrl, pn="PSU-5V5A", url="https://example.com/psu", trap="")
        assert rep.ok, (ok_ctrl, rep.issues)

    # 3. OPUS-3, OPUS-10 (vs-confusable-0474), CARBON-1, NEON-4: confusables, fillers, O-for-0, uA, row normalization.
    for idx, bad_12v in enumerate(
        (
            "5V / 12\u0474 5A DC Power Supply",
            "5V / 12\u1d20 5A DC Power Supply",
            "5V / 12\u13d9 5A DC Power Supply",
            "5V / 12\ua75e 5A DC Power Supply",
            "5V / 12\u2228 5A DC Power Supply",
            "5V / 12\u3164V 5A DC Power Supply",
            "5V / 12\u2800V 5A DC Power Supply",
            "5V / 12\ua4e6 5A DC Power Supply",
            "5V / 12\uffa0V 5A DC Power Supply",
            "5V / 12\u115fV 5A DC Power Supply",
            "5V / 12\u142f 5A DC Power Supply",  # unlisted exotic script lookalike adjacent to digit
        )
    ):
        rep = _run_row(f"conf12v_{idx}", 4, item=bad_12v, pn="PSU-5V5A", url="https://example.com/psu", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_12v, rep.issues)

    rep_ua = _run_row("ua_5000", 4, item="5V 5000 \u00b5A DC Power Supply", pn="PSU-5V", url="https://example.com/psu", trap="")
    assert not rep_ua.ok and "MISSING_PSU_CURRENT" in {i.code for i in rep_ua.issues}

    for idx, bad_c047_pn in enumerate(
        (
            "STS3215-\u1d04047",
            "STS3215-\u13df047",
            "STS3215-\u2ca4047",
            "STS3215-\ua4da047",
            "STS3215-CO47",
            "STS3215-C\u041e47",
            "STS3215-C\u039f47",
        )
    ):
        rep = _run_row(f"confc047_{idx}", 0, pn=bad_c047_pn)
        assert not rep.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep.issues}, (bad_c047_pn, rep.issues)
        assert any("bom.row[2]" in i.location for i in rep.issues if i.code == "FORBIDDEN_12V_C047")

    for idx, (r_idx, updates) in enumerate(
        (
            (4, {"item": "5V 5A PD \u0442rigger Power Supply", "pn": "PSU-5V5A", "url": "https://www.amazon.com/dp/B08XYZ1234"}),
            (4, {"item": "5V 5A PD \u0500ECOY Power Supply", "pn": "\u04baUSB238", "url": "https://www.amazon.com/dp/B08XYZ1234"}),
            (3, {"item": "Waveshare WS-25514 Bus Servo ca\u200bble", "pn": "WS-25514"}),
            (3, {"item": "Waveshare WS-25514 Bus Servo \u0441able", "pn": "WS-25514"}),
            (3, {"item": "Waveshare WS-25514 Bus Servo Adapter + P\u0300SU K\u0300it", "pn": "WS-25514"}),
            (3, {"item": "Bus Servo Adapter (A) + \u0420SU", "pn": "WS-25514"}),
            (3, {"item": "Bus Servo Adapter (A) \u0421harger", "pn": "WS-25514"}),
            (3, {"item": "Waveshare Bus Servo Adapter (\u0432)", "pn": "WS-25514"}),
            (7, {"item": "Feetech s\u0442s3215 12\u0432", "pn": "s\u0442s3215"}),
        )
    ):
        rep = _run_row(f"c1_n4_{idx}", r_idx, **updates)
        assert not rep.ok, (updates, rep.issues)

    assert _run_row("ws_endash_ok", 3, item="Controller board", pn="WS\u201325514").ok
    assert not vs._is_servo_row("STS3215 Servo \u041dorn", "HORN-25T")
    assert not vs._is_servo_row("STS3215 Servo Ho\u200brn", "HORN-25T")

    # 4. OPUS-4: positive driver-board identity (revs <= {'A'}, skus <= {'25514'}).
    for idx, updates in enumerate(
        (
            {"item": "Waveshare Bus Servo Adapter Rev B"},
            {"item": "Waveshare Bus Servo Adapter Version B"},
            {"item": "Waveshare Bus Servo Adapter (Type B)"},
            {"pn": "Waveshare 25515"},
            {"pn": "25515"},
            {"pn": "SKU 25515"},
            {"pn": "WS-25514-B"},
            {"url": "https://www.waveshare.com/m/25515.htm"},
        )
    ):
        rep = _run_row(f"drv_id_{idx}", 3, **updates)
        assert not rep.ok and "SKU_VARIANT_CONFLICT" in {i.code for i in rep.issues}, (updates, rep.issues)
    assert _run_row("drv_v_a_ok", 3, item="Waveshare Bus Servo Adapter v (A)").ok

    # 5. NEON-2 & CARBON-2: AC-output pre-strip ordering, dual DC/AC, and prefix/suffix DC negations.
    for idx, bad_ac in enumerate(
        (
            "5V 5A DC / 5V 5A AC Power Supply (5.5x2.1mm barrel)",
            "5V DC / 5V 5A AC Adapter (5.5x2.1mm barrel)",
            "5V 5A AC Power Supply (DC output not supported, 5.5x2.1mm barrel)",
            "5V 5A AC Power Supply (DC output: none, 5.5x2.1mm barrel)",
            "5V 5A AC Power Supply (5V DC disabled, 5.5x2.1mm barrel)",
            "5V 5A AC Power Supply (DC output: N/A, 5.5x2.1mm barrel)",
            "5V 5A AC wall adapter (never DC output)",
            "5V 5A AC wall adapter, lacks DC output",
            "5V 5A AC charger (without 5V DC output)",
            "5V 5A AC wall adapter (not regulated 5V DC)",
            "AC charger 5V 5A (without 5V DC output)",
            "AC wall adapter 5V 5A (not regulated 5V DC)",
            "AC wall adapter 5V 5A (not 5V 5A DC output)",
            "AC wall adapter 5V 5A (never DC output)",
            "AC wall adapter 5V 5A (DC output: none)",
        )
    ):
        rep = _run_row(f"ac_bad_{idx}", 4, item=bad_ac, pn="PSU-5V5A", url="https://example.com/psu", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_ac, rep.issues)

    for idx, ok_ac in enumerate(
        (
            "5V 5A DC Power Supply (100-240V AC input)",
            "5V 5A AC/DC Power Supply (5V DC output)",
            "DC 5V 5A AC Adapter",
        )
    ):
        rep = _run_row(f"ac_ok_{idx}", 4, item=ok_ac, pn="PSU-5V5A", url="https://example.com/psu", trap="")
        assert rep.ok, (ok_ac, rep.issues)

    # 6. OPUS-6 & OPUS-10 (vs-cable-after-noun): plain cables fail, post-noun cable accessories pass.
    for idx, (r_idx, bad_cbl) in enumerate(
        (
            (6, "USB-C cable for webcam"),
            (6, "Webcam USB-C cable, 2 m"),
            (6, "USB-C cable for camera mount"),
            (6, "USB-C extension cable for hub"),
            (6, "USB-C cable and cable clips"),
            (6, "USB-C cable, reader-grade"),
            (6, "USB-C cable for display"),
            (6, "USB-C cord for camera"),
            (6, "USB-C 2 m lead for monitor"),
            (9, "USB-C cable for webcam"),
        )
    ):
        rep = _run_row(f"cbl_bad_{idx}", r_idx, item=bad_cbl)
        assert not rep.ok and "NON_DATA_USB_CABLE" in {i.code for i in rep.issues}, (bad_cbl, rep.issues)

    for idx, ok_acc in enumerate(
        (
            "USB-C cable ties (100-pack)",
            "USB-C cable sleeve, 1 m",
            "USB-C Cable Tester",
            "USB-C cable management clips (10-pack)",
        )
    ):
        assert _run_row(f"cbl_ok_{idx}", 6, item=ok_acc).ok, ok_acc

    # 7. CARBON-4: semicolon query params, percent-encoded tracking redirects, and subdomain hazards.
    for idx, bad_u in enumerate(
        (
            "https://example.com/psu?ref=foo;sku=12v_c047_pd_trigger",
            "https://example.com/redirect?ref=https%3A%2F%2Fshop.example%2F12V-C047",
            "https://12v-c047-pd-trigger.example.com/psu",
        )
    ):
        rep = _run_row(f"url_c4_{idx}", 4, url=bad_u)
        assert not rep.ok and "FORBIDDEN_12V_C047" in {i.code for i in rep.issues}, (bad_u, rep.issues)

    # 8. CARBON-3: strict bool guard on skip_psu_voltage_check.
    m12 = vs.build_sample_manifest()
    m12["psu_voltage_v"] = 12.0
    for bad_bool in ("false", "0", 0, 1, None):
        with pytest.raises(TypeError, match="skip_psu_voltage_check must be a bool"):
            vs.validate_manifest(m12, skip_psu_voltage_check=bad_bool)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="skip_psu_voltage_check must be a bool"):
            vs._check_system_peripherals(m12, [], skip_psu_voltage_check=bad_bool)  # type: ignore[arg-type]


def test_r25_scoped_asin_driver_psu_identity_elec_lists_ac_pd_and_unicode_guards(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()
    bar = "(5.5x2.1mm center-positive barrel)"

    def _run_row(tag: str, idx: int, **updates: str) -> vs.ValidationReport:
        col_map = {"cat": 1, "item": 2, "pn": 3, "url": 8, "trap": 12}
        rows = [list(r) for r in base_rows]
        for key, val in updates.items():
            rows[idx][col_map[key]] = val
        return vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r25_{tag}.csv", rows))

    # 1. NEON-R24-5, OPUS-1, OPUS-4: UTS #39 Greek skeletons, Armenian/mixed-script, Cn ignorable & Zs Ogham.
    for idx, (r_idx, updates) in enumerate(
        (
            (4, {"item": f"5V 5A DC Power Supply {bar} + PD DECO\u03a5"}),
            (3, {"item": "Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter A) + PD DECO\u03a5"}),
            (3, {"item": "Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter T\u03a5PE B)"}),
            (4, {"item": f"5V 5A DC Power Supply {bar} + PD DEC\u0555Y"}),
            (4, {"item": f"5V 5A DC Power Supply {bar} + PD DEC\u0548Y"}),
            (4, {"item": "AC Power Supply (5V 5A, \u039do DC output, 5.5x2.1mm center-positive barrel)"}),
            (4, {"item": f"5V / 12\u2065V 5A DC Power Supply {bar}"}),
            (4, {"item": f"5V / 12\ufff0V 5A DC Power Supply {bar}"}),
            (4, {"item": f"5V / 12\U000e0080V 5A DC Power Supply {bar}"}),
            (4, {"item": f"5V / 12\U000e0fffV 5A DC Power Supply {bar}"}),
            (4, {"item": f"5V 5A DC Power Supply {bar} for STS3215-C0\u206547"}),
            (4, {"item": f"5V / 12\u1680V 5A DC Power Supply {bar}"}),
        )
    ):
        rep = _run_row(f"uni_bad_{idx}", r_idx, **updates)
        assert not rep.ok, (updates, rep.issues)

    assert _run_row("uni_ok_not", 4, item=f"5V 5A DC Power Supply (\u039dOT 12V) {bar}").ok
    assert _run_row(
        "uni_ok_newton",
        4,
        item="5V 5A DC Power Supply (12\u039d latch force, 5.5x2.1mm center-positive barrel)",
    ).ok

    # 2. CARBON-1 & NEON-R24-6: Scoped Amazon ASIN masking, tracking params, and 2-label hostnames.
    for idx, (r_idx, updates) in enumerate(
        (
            (0, {"url": "https://www.seeedstudio.com/b012vc047x.html"}),
            (3, {"url": "https://www.waveshare.com/b0ws25515b.htm"}),
            (4, {"pn": "B012V5APSU", "trap": ""}),
            (4, {"pn": "B024V5APSU", "trap": ""}),
            (4, {"url": "https://aliexpress.com/item/b0ch224k12.html"}),
            (5, {"url": "https://shop.example/cable/b0pdtrig01"}),
            (0, {"url": "https://www.amazon.com/dp/B09WW69YRD?ref=C046"}),
            (0, {"url": "https://www.amazon.com/dp/B09WW69YRD?ref=101090142"}),
            (3, {"url": "https://www.amazon.com/dp/B09WW69YRD?ref=WS-25515"}),
            (5, {"url": "https://www.amazon.com/dp/B09WW69YRD?ref=charge-only"}),
            (5, {"url": "https://www.amazon.com/dp/B09WW69YRD?ref=no-data"}),
            (5, {"url": "https://www.amazon.com/dp/B09WW69YRD?ref=uart-ttl"}),
            (4, {"url": "https://www.amazon.com/dp/B09WW69YRD?ref=ac-only"}),
            (4, {"url": "https://example.com/B012V5521A"}),
            (4, {"url": "https://example.com/B0PDTRIG12"}),
            (0, {"url": "https://example.com/B0C047SERV"}),
            (4, {"url": "https://12v-trigger.com/5v-5a-dc-5521"}),
            (0, {"url": "https://c047-servo.com/sts3215"}),
        )
    ):
        rep = _run_row(f"url_bad_{idx}", r_idx, **updates)
        assert not rep.ok, (updates, rep.issues)

    for idx, ok_amzn_url in enumerate(
        (
            "https://www.amazon.com/dp/B09XYZ12V4",
            "https://www.amazon.com/gp/product/B09XYZ12V4",
            "https://www.amazon.com/exec/obidos/ASIN/B09XYZ12V4",
        )
    ):
        assert _run_row(f"amzn_ok_{idx}", 4, url=ok_amzn_url).ok, ok_amzn_url

    # 3. OPUS-2 & NEON-R24-3: Electrical lists (prefixes, ;/:, and/or, plus) & AC/DC dual/negated clauses.
    for idx, bad_item in enumerate(
        (
            f"PD 12/5V 5A DC Power Supply {bar}",
            f"PD 20/5V 5A DC Power Supply {bar}",
            f"PD 12-5V 5A DC Power Supply {bar}",
            f"PD 12~5V 5A DC Power Supply {bar}",
            f"PD 12 or 5V 5A DC Power Supply {bar}",
            f"QC 12/5V 5A DC Power Supply {bar}",
            f"Type 12/5V 5A DC Power Supply {bar}",
            f"Model 12/5V 5A DC Power Supply {bar}",
            f"Model 12 - 5V 5A DC Power Supply {bar}",
            f"Model 8/5V 5A DC Power Supply {bar}",
            f"5V Type 2/5A DC Power Supply {bar}",
            f"Class 12/5V 5A DC Power Supply {bar}",
            f"GaN Gen 12/5V 5A DC Power Supply {bar}",
            f"Dual Ch 12/5V 5A DC Power Supply {bar}",
            f"2-Pin 12/5V 5A DC Power Supply {bar}",
            f"Output Type: 12/5V 5A DC Power Supply {bar}",
            "5.5mm OD / 2.1mm ID 12/5V 5A DC Power Supply (center-positive barrel)",
            f"DC Power Supply # 12/5V 5A {bar}",
            f"12 and/or 5V 5A DC Power Supply {bar}",
            f"12 or/and 5V 5A DC Power Supply {bar}",
            f"12 plus 5V 5A DC Power Supply {bar}",
            f"12- or 5V 5A DC Power Supply {bar}",
            f"12; 5V 5A DC Power Supply {bar}",
            f"12: 5V 5A DC Power Supply {bar}",
            f"5V 2; 5A DC Power Supply {bar}",
            f"5V 2: 5A DC Power Supply {bar}",
            f"5V 5A DC / AC Power Supply {bar}",
            f"5V 5A DC and AC Power Supply {bar}",
            f"5V 5A DC/AC Adapter {bar}",
            "AC Power Supply (5V 5A output, does not output 5V DC, 5.5x2.1mm barrel)",
            "AC Adapter (5V 5A, cannot supply 5V DC, 5.5x2.1mm barrel)",
            "AC Power Supply (5V 5A, no 5V regulated DC output, 5.5x2.1mm barrel)",
            "AC Adapter (5V 5A, no internal DC power supply, 5.5x2.1mm barrel)",
            "AC Power Supply (5V 5A, not for DC output, 5.5x2.1mm barrel)",
        )
    ):
        rep = _run_row(f"elec_ac_bad_{idx}", 4, item=bad_item, pn="PSU-5V5A", url="https://example.com/psu", trap="")
        assert not rep.ok, (bad_item, rep.issues)

    for idx, ok_item in enumerate(
        (
            "Model 2 - 5V 5A DC Power Supply (5.5x2.1mm barrel)",
            "Qty 2 - 5V 5A DC Power Supply (5.5x2.1mm barrel)",
            "Pack of 2, 5V 5A DC Power Supply (5.5x2.1mm barrel)",
        )
    ):
        assert _run_row(f"elec_ok_{idx}", 4, item=ok_item, pn="PSU-5V5A", url="https://example.com/psu", trap="").ok

    # 4. NEON-R24-2 & OPUS-3: Positive driver-board & PSU identity, revision letters, and 5-digit SKU scoping.
    for idx, updates in enumerate(
        (
            {"item": "PCA9685 16-Channel PWM Servo Driver Board", "pn": "PCA9685", "url": "https://www.adafruit.com/product/815"},
            {"item": "Generic UART Servo Driver Board", "pn": "DRV-9999", "url": "https://example.com/servo-driver"},
            {"item": "ESP32 Serial Bus Servo Driver Board", "pn": "ESP32-SERVO", "url": "https://example.com/esp32-servo"},
            {"item": "Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter, Model B)"},
            {"item": "Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter, Version: B)"},
            {"item": "Waveshare Serial Bus Servo Driver Board B"},
            {"item": "Waveshare Serial Bus Servo Driver Board (B version)"},
            {"item": "Waveshare Serial Bus Servo Driver Board (Model: B)"},
            {"item": "Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter/B)"},
            {"item": "Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter: B)"},
        )
    ):
        rep = _run_row(f"drv_bad_{idx}", 3, **updates)
        assert not rep.ok and "SKU_VARIANT_CONFLICT" in {i.code for i in rep.issues}, (updates, rep.issues)

    assert _run_row("drv_lot_ok", 3, pn="WS-25514 lot 20241").ok
    assert _run_row("drv_seeed_ok", 3, url="https://www.seeedstudio.com/Bus-Servo-Adapter-A-p-10001.html").ok

    for idx, (bad_psu, url_psu) in enumerate(
        (
            ("5V 5A USB-C PD 3.0 Charger", "https://example.com/charger"),
            ("5V 5A USB-C DC Power Supply", "https://example.com/psu"),
            ("5V 5A Type-C DC Power Adapter", "https://example.com/psu"),
            ("5V 5A PD 3.0 DC Power Supply (5.5x2.1mm)", "https://example.com/psu"),
            ("5V 5A Power Delivery DC Power Supply (5.5x2.1mm)", "https://example.com/psu"),
            ("5V 5A QC 3.0 DC Power Supply (5.5x2.1mm)", "https://example.com/psu"),
            ("5V 5A PPS DC Power Supply (5.5x2.1mm)", "https://example.com/psu"),
            ("5V 5A DC Power Supply (5.5x2.1mm)", "https://example.com/pd-3-1-5v-5a-psu"),
            ("5V 5A DC Power Supply (5.5x2.1mm)", "https://example.com/qc-3-0-5v-5a-psu"),
        )
    ):
        rep = _run_row(f"psu_proto_bad_{idx}", 4, item=bad_psu, pn="PSU-5V-5A", url=url_psu, trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_psu, url_psu, rep.issues)

    # 5. CARBON-2 & OPUS-5: Decimal-safe PD-trigger clause splitting & benign disclaimers.
    for idx, updates in enumerate(
        (
            {"item": f"5V 5A DC Power Supply {bar}; PD trigger not needed"},
            {"item": f"5V 5A DC Power Supply {bar}, trigger-free"},
            {"item": f"5V 5A DC Power Supply {bar}; no PD trigger or decoy needed"},
            {"item": "5V 5A DC PSU (no PD trigger 5.5x2.1mm)"},
            {"item": "5V 5A DC PSU (without PD trigger 5.0V)"},
            {"item": "5V 5A DC PSU (non-PD, 5.5x2.1mm barrel)"},
            {
                "item": "5V 5A DC PSU (5.5x2.1mm barrel)",
                "url": "https://example.com/5V-5A-DC-PSU-no-USB-C-PD-trigger-5.5x2.1mm",
            },
        )
    ):
        rep = _run_row(f"pd_ok_{idx}", 4, pn="PSU-5V-5A", trap="", **updates)
        assert rep.ok, (updates, rep.issues)

    for idx, bad_pd in enumerate(
        (
            f"5V 5A DC Power Supply {bar}; PD trigger needed",
            f"5V 5A DC Power Supply {bar}; trigger required",
            f"5V 5A DC Power Supply {bar}; needs a PD trigger",
            "5.0V 5A DC PSU PD trigger. No PD trigger",
        )
    ):
        rep = _run_row(f"pd_bad_{idx}", 4, item=bad_pd, pn="PSU-5V-5A", url="https://example.com/psu", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_pd, rep.issues)


def test_r26_dc_to_ac_negated_dc_driver_url_wattage_ctrl_cn_and_mutant_kills(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()
    bar = "(5.5x2.1mm center-positive barrel)"

    def _run_row(tag: str, idx: int, **updates: str) -> vs.ValidationReport:
        col_map = {"cat": 1, "item": 2, "pn": 3, "url": 8, "trap": 12}
        rows = [list(r) for r in base_rows]
        for key, val in updates.items():
            rows[idx][col_map[key]] = val
        return vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r26_{tag}.csv", rows))

    # 1. NEON-R25-1: DC-to-AC / DC-AC inverters and negated-DC PSUs fail with WRONG_PSU_VOLTAGE.
    for idx, bad_psu in enumerate(
        (
            "5V 5A DC-to-AC Power Supply 5.5x2.1mm",
            "5V 5A DC Power Supply (DC-to-AC Power Supply) 5.5x2.1mm",
            "5V 5A DC to AC Power Supply 5.5x2.1mm",
            "5V 5A DC->AC Power Supply 5.5x2.1mm",
            "5V 5A DC=>AC Power Supply 5.5x2.1mm",
            "5V 5A DC\u2192AC Power Supply 5.5x2.1mm",
            "5V 5A DC-AC Power Supply 5.5x2.1mm",
            "100-240V AC 50/60Hz 5V 5A Power Supply (not DC output) 5.5x2.1mm",
            "Non-DC 5V 5A Power Supply 5.5x2.1mm",
            "5V 5A Power Supply (not DC output) 5.5x2.1mm",
        )
    ):
        rep = _run_row(f"ac_negdc_{idx}", 4, item=bad_psu, pn="PSU-5V-5A-5521", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_psu, rep.issues)

    assert vs._has_explicit_dc_output("5V 5A DC-to-AC Power Supply 5.5x2.1mm") is False
    # Benign non-5 V DC negation still passes cleanly.
    assert _run_row(
        "ok_not_12v_dc",
        4,
        item=f"5V 5A DC Power Supply (not 12V DC) {bar}",
        pn="PSU-5V-5A-5521",
        trap="",
    ).ok

    # 2. NEON-R25-1 & OPUS-R25-3: incompatible driver-board tokens in item/pn (with positive ID) and URL.
    #    Directly kills mutating _INCOMPATIBLE_DRIVER_BOARD_RE.search(...) -> None.
    for idx, updates in enumerate(
        (
            {"item": "Waveshare Serial Bus Servo Driver Board (Bus Servo Adapter A) + ESP32 controller"},
            {"item": "Waveshare Bus Servo Adapter (A) with PCA9685 PWM servo hat"},
            {"pn": "WS-25514-PWM"},
            {"url": "https://www.waveshare.com/servo-driver-with-esp32.htm"},
            {"url": "https://www.adafruit.com/product/815-pca9685-pwm"},
            {"url": "https://www.waveshare.com/bus-servo-adapter-raspberry-pi.htm"},
        )
    ):
        rep = _run_row(f"drv_incompat_{idx}", 3, **updates)
        assert not rep.ok, (updates, rep.issues)
        assert any(
            i.code == "SKU_VARIANT_CONFLICT" and "incompatible controller/PWM board token" in i.message
            for i in rep.issues
        ), (updates, rep.issues)

    # 3. NEON-R25-8: _is_amazon_host ASIN guard kill (non-Amazon /dp/B0... MUST NOT be masked).
    for idx, (r_idx, bad_url, exp_code) in enumerate(
        (
            (0, "https://evil.example/dp/B00000C047", "FORBIDDEN_12V_C047"),
            (0, "https://amazon.com.evil.com/dp/B00000C047", "FORBIDDEN_12V_C047"),
            (4, "https://evil.example/gp/product/B012V5521A", "WRONG_PSU_VOLTAGE"),
        )
    ):
        rep = _run_row(f"non_amzn_dp_{idx}", r_idx, url=bad_url)
        assert not rep.ok and exp_code in {i.code for i in rep.issues}, (bad_url, rep.issues)

    # 4. OPUS-R25-4: PSU wattage rating cross-check (W / V >= REQUIRED_PSU_MIN_AMPS).
    for idx, updates in enumerate(
        (
            {"item": f"5V 10W DC Power Supply {bar}"},
            {"item": f"5V 5A 10W DC Power Supply {bar}"},
            {"item": f"5V 5A 10W DC Power Supply {bar}", "pn": "PSU-5V-5521"},
            {"item": f"5V 5A 20W DC Power Supply {bar}", "pn": "PSU-5V-5521"},
            {"item": f"5V 5A 10000mW DC Power Supply {bar}", "pn": "PSU-5V-5521"},
            {"url": "https://example.com/5v-5a-10w-dc-psu"},
        )
    ):
        rep = _run_row(f"watt_bad_{idx}", 4, **updates)
        assert not rep.ok and "INSUFFICIENT_PSU_CURRENT" in {i.code for i in rep.issues}, (
            updates,
            rep.issues,
        )

    for idx, ok_w_item in enumerate(
        (
            f"5V 5A 25W DC Power Supply {bar}",
            f"5V 5A 25W DC Power Supply (<0.5W no-load standby, {bar[1:]}",
        )
    ):
        rep = _run_row(f"watt_ok_{idx}", 4, item=ok_w_item)
        assert rep.ok, (ok_w_item, rep.issues)

    # 5. NEON-R25-2: ASCII Cc control chars, general Cn unassigned code points, and URL U+223C tilde.
    for idx, (r_idx, updates) in enumerate(
        (
            (0, {"pn": "STS3215-C0\x0747"}),
            (0, {"pn": "STS3215-C0\x1b47"}),
            (0, {"pn": "STS3215-C0\u037847"}),
            (0, {"url": "https://vendor.example/c0%0747"}),
            (0, {"url": "https://vendor.example/c0%CD%B847"}),
            (4, {"item": f"5V 5A DC PSU 12\x07V {bar}"}),
            (4, {"item": f"5V 5A DC PSU 12\u0378V {bar}"}),
            (4, {"url": "https://vendor.example/12%07v"}),
            (4, {"url": "https://vendor.example/5v%E2%88%BC-5a-psu"}),
            (0, {"url": "https://vendor.example/sts3215-c0%0701"}),
        )
    ):
        rep = _run_row(f"ctrl_cn_tilde_{idx}", r_idx, **updates)
        assert not rep.ok, (updates, rep.issues)


def test_r27_negated_dc_psu_watts_standby_driver_suffix_and_all_opus_mutant_kills(
    tmp_path: Path,
) -> None:
    base_rows = _load_repo_bom_rows()
    bar = "(5.5x2.1mm center-positive barrel)"

    def _run_row(tag: str, idx: int, **updates: str) -> vs.ValidationReport:
        col_map = {"cat": 1, "item": 2, "pn": 3, "url": 8, "trap": 12}
        rows = [list(r) for r in base_rows]
        for key, val in updates.items():
            rows[idx][col_map[key]] = val
        return vs.validate_bom_csv(_write_bom_csv(tmp_path / f"r27_{tag}.csv", rows))

    # 1. NEON-R26-1 & CARBON-R26-03: negated DC preceded by non-5 V negation in same clause MUST fail.
    for idx, bad_dc in enumerate(
        (
            "5V 5A Power Supply (not 12V and does not output DC)",
            "5V 5A Power Supply (not 12V - cannot output DC)",
            "5V 5A Power Supply (not 12V DC and no DC output)",
            "5V 5A Power Supply (not 12V DC - no 5V DC output)",
            "5V 5A Power Supply (not 12V or DC output) 5.5x2.1mm Center-Positive",
            "5V 5A Power Supply (not 12V - does not output DC) 5.5x2.1mm",
            "5V 5A Power Supply (not 12V DC: no DC output) 5.5x2.1mm",
            f"5V 5A Power Supply, not DC {bar}",
            f"5V 5A Power Supply, DC output: none {bar}",
        )
    ):
        rep = _run_row(f"negdc_bad_{idx}", 4, item=bad_dc, pn="PSU-5V-5A-5521", trap="")
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (bad_dc, rep.issues)

    # 2. OPUS-R26-F4: benign DC accessory/compatibility negations MUST NOT falsely fail.
    for idx, ok_dc in enumerate(
        (
            f"5V 5A DC Power Supply (no DC extension cable) {bar}",
            f"5V 5A DC Power Supply, does not include DC splitter {bar}",
            f"5V 5A DC Power Supply, without DC-DC converter {bar}",
            f"5V 5A DC Power Supply, not compatible with DC fans {bar}",
            f"5V 5A DC Power Supply (not 12V DC) {bar}",
            f"5V 5A DC Power Supply (not 12V - 5V DC output) {bar}",
            f"5V 5A DC Power Supply (not 12V and 5V DC output) {bar}",
        )
    ):
        rep = _run_row(f"negdc_ok_{idx}", 4, item=ok_dc, pn="PSU-5V-5A-5521", trap="")
        assert rep.ok, (ok_dc, rep.issues)

    # 3. NEON-R26-2: clause-crossing ,/; negation bypasses, glued wattage, kW, and range wattages MUST fail.
    for idx, updates in enumerate(
        (
            {"item": f"5V 5A Power Supply (not 12V; 2A) {bar}", "pn": "PSU-5V-5A-5521"},
            {"item": f"5V 5A Power Supply (not 12V; 10W) {bar}", "pn": "PSU-5V-5A-5521"},
            {"item": f"5V 5A Power Supply (not 12V, 10W) {bar}", "pn": "PSU-5V-5A-5521"},
            {"item": f"5V 5A Power Supply (not 12V, 2A) {bar}", "pn": "PSU-5V-5A-5521"},
            {"item": f"10W5V5A DC Power Supply {bar}", "pn": "PSU-5V-5A-5521"},
            {"item": f"5V 5A 10WDC Power Supply {bar}", "pn": "PSU-5V-5A-5521"},
            {"item": f"5V 5A 0.01kW Power Supply {bar}", "pn": "PSU-5V-5A-5521"},
            {"url": "https://example.com/5v-5a-0-01kw-dc-power-supply"},
            {"url": "https://example.com/5v-5a-10-25w-dc-power-supply"},
            {"url": "https://example.com/5v-5a-50-10w-dc-power-supply"},
        )
    ):
        rep = _run_row(f"watt_bad_{idx}", 4, **updates)
        assert not rep.ok and "INSUFFICIENT_PSU_CURRENT" in {i.code for i in rep.issues}, (
            updates,
            rep.issues,
        )

    # 4. NEON-R26-2, CARBON-R26-04, OPUS-R26-F1: valid hyphenated-decimal wattage URL, kW >= 25W,
    #    SKU/query leading boundary, and multi-word/colon standby wattage phrasings MUST pass.
    for idx, updates in enumerate(
        (
            {"url": "https://example.com/5v-5a-25-5w-dc-power-supply"},
            {"item": f"5V 5A 0.025kW DC Power Supply {bar}"},
            {"item": f"5V 5A 25W DC Power Supply {bar}", "pn": "PSU-5V5A-R2W"},
            {"url": "https://www.digikey.com/en/products/detail/mean-well/lrs-35-5/7705019?s=N4IgTCBcDa4w"},
            {"item": f"5V 5A 25W DC Switching Power Supply (No-load power consumption < 0.2W) {bar}"},
            {"item": f"5V 10A 50W DC Power Supply, no-load power consumption <0.3W {bar}"},
            {"item": f"5V 10A 50W DC Power Supply, standby power: 0.5W {bar}"},
            {"item": f"5V 10A 50W DC Power Supply, no-load power draw 0.1W {bar}"},
            {"item": f"5V 5A DC Power Supply (no-load: 0.5W) {bar}"},
            {"item": f"5V 5A DC Power Supply (standby power: < 0.3W) {bar}"},
            {"item": f"5V 5A 25W DC Power Supply (Standby power consumption: 0.15W) {bar}"},
        )
    ):
        rep = _run_row(f"watt_ok_{idx}", 4, **updates)
        assert rep.ok, (updates, rep.issues)

    # 5. NEON-R26-7: suffixed controller/PWM tokens in driver-board URLs/items MUST fail.
    for idx, updates in enumerate(
        (
            {"url": "https://www.waveshare.com/servo-driver-with-esp32s3.htm"},
            {"url": "https://example.com/stm32f103-servo-board"},
            {"url": "https://example.com/pca9685pw-driver"},
            {"url": "https://example.com/16chpwm-servo-driver"},
        )
    ):
        rep = _run_row(f"drv_suffix_{idx}", 3, **updates)
        assert not rep.ok and "SKU_VARIANT_CONFLICT" in {i.code for i in rep.issues}, (
            updates,
            rep.issues,
        )

    # 6. OPUS-R26-F7: pin ALL 6 unpinned PSU/URL guards (VS2, VS4, VS5b, VS5c, VS5d, VS8).
    # VS2: negated-watt stripping on valid 50 W supplies.
    for idx, ok_neg_w in enumerate(
        (
            f"5V 10A 50W DC Power Supply (not 15W) {bar}",
            f"5V 10A 50W DC Power Supply, without 10W fan {bar}",
        )
    ):
        rep = _run_row(f"vs2_ok_{idx}", 4, item=ok_neg_w)
        assert rep.ok, (ok_neg_w, rep.issues)

    # VS4: min(all_watts) catches under-rated continuous wattage paired with higher peak/max.
    for idx, bad_min_w in enumerate(
        (
            f"5V 15W DC Power Supply, 25W peak {bar}",
            f"5V 10/25W DC Power Supply {bar}",
        )
    ):
        rep = _run_row(f"vs4_bad_{idx}", 4, item=bad_min_w)
        assert not rep.ok and "INSUFFICIENT_PSU_CURRENT" in {i.code for i in rep.issues}, (
            bad_min_w,
            rep.issues,
        )

    # VS5c (driver row), VS5b (power row), VS5d (hardware row): suspicious URL control/unassigned chars.
    for idx, (row_idx, exp_code) in enumerate(
        (
            (3, "SKU_VARIANT_CONFLICT"),
            (4, "WRONG_PSU_VOLTAGE"),
            (6, "WRONG_PSU_VOLTAGE"),
        )
    ):
        for s_idx, suffix in enumerate(("%07", "%CD%B8")):
            rep = _run_row(f"vs5_{idx}_{s_idx}", row_idx, url=base_rows[row_idx][8] + suffix)
            assert not rep.ok and exp_code in {i.code for i in rep.issues}, (
                row_idx,
                suffix,
                rep.issues,
            )

    # VS8: negated DC output declared solely in power-row URL.
    for idx, bad_dc_url in enumerate(
        (
            "https://vendor.example/5v-5a-power-supply-not-dc-output",
            "https://vendor.example/non-dc-5v-5a-power-supply",
        )
    ):
        rep = _run_row(f"vs8_bad_{idx}", 4, url=bad_dc_url)
        assert not rep.ok and "WRONG_PSU_VOLTAGE" in {i.code for i in rep.issues}, (
            bad_dc_url,
            rep.issues,
        )



