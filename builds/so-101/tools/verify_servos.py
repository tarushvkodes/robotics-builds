#!/usr/bin/env python3
"""SO-101 servo variant validator, hardware-trap guardrail, and commissioning checklist CLI.

Pure Python 3.11+ standard library (zero external runtime dependencies).

Canonical SO-101 (April 2025) 12-servo specification (all 7.4 V nominal, 5 V PSU rail):
  - 7x STS3215-C001 (1/345) — follower J1-J6 + leader J1
  - 2x STS3215-C044 (1/191) — leader J2-J3 (Seeed SKU 101090141)
  - 3x STS3215-C046 (1/147) — leader J4-J6 (Seeed SKU 101090142)

Manifest JSON formats supported by `validate_manifest`:
  1. Joint-assigned manifest:
     {
       "revision": "SO-101",
       "driver_boards": 2,
       "power_supplies_5v": 2,
       "psu_voltage_v": 5.0,
       "usb_camera": true,
       "servos": [
         {"arm": "follower", "joint_idx": 1, "servo_id": 1, "variant": "C001", "voltage_v": 7.4}
       ]
     }
  2. Cart / bin-count manifest:
     {
       "revision": "SO-101",
       "driver_boards": 2,
       "power_supplies_5v": 2,
       "psu_voltage_v": 5.0,
       "usb_camera": true,
       "counts": {"C001": 7, "C044": 2, "C046": 3}
     }
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from collections import Counter
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Literal

ArmName = Literal["follower", "leader"]
VariantCode = Literal["C001", "C044", "C046"]
Severity = Literal["ERROR", "WARNING"]


@dataclass(frozen=True)
class JointSpec:
    """Canonical SO-101 joint specification for one leader or follower actuator."""

    arm: ArmName
    joint_idx: int
    joint_name: str
    servo_id: int
    required_variant: VariantCode
    part_number: str
    gear_ratio: str
    nominal_voltage_v: float
    seeed_sku: str | None
    role: str

    @property
    def wire_label(self) -> str:
        """Compact cable & servo housing label for bench assembly."""
        arm_prefix = "F" if self.arm == "follower" else "L"
        short_names = {
            "shoulder_pan": "PAN",
            "shoulder_lift": "LIFT",
            "elbow_flex": "ELB",
            "wrist_flex": "WFLX",
            "wrist_roll": "WROL",
            "gripper": "GRIP",
        }
        return f"{arm_prefix}-ID{self.servo_id}-{short_names[self.joint_name]}-{self.required_variant}"


VARIANT_SPECS: dict[str, dict[str, Any]] = {
    "C001": {
        "part_number": "STS3215-C001",
        "gear_ratio": "1/345",
        "nominal_voltage_v": 7.4,
        "seeed_sku": None,
        "role": "High-torque reduction (follower J1-J6 + leader J1 base pan)",
    },
    "C044": {
        "part_number": "STS3215-C044",
        "gear_ratio": "1/191",
        "nominal_voltage_v": 7.4,
        "seeed_sku": "101090141",
        "role": "Mid-reduction backdrivable leader shoulder_lift/elbow_flex (J2-J3)",
    },
    "C046": {
        "part_number": "STS3215-C046",
        "gear_ratio": "1/147",
        "nominal_voltage_v": 7.4,
        "seeed_sku": "101090142",
        "role": "Low-resistance backdrivable leader wrist/gripper (J4-J6)",
    },
}

FORBIDDEN_VARIANTS: dict[str, str] = {
    "C047": (
        "12 V STS3215-C047 lookalike is incompatible with the 7.4 V / 5 V-supplied SO-101 build "
        "and risks downstream 6 V-class AmazingHand SCS0009 reuse."
    ),
    "C013": (
        "C013 is a dual-axis SCS0009 micro-servo variant, not a 7.4 V STS3215 SO-101 arm actuator."
    ),
}

REQUIRED_VARIANT_COUNTS: dict[str, int] = {
    "C001": 7,
    "C044": 2,
    "C046": 3,
}

CANONICAL_JOINTS: tuple[JointSpec, ...] = (
    JointSpec(
        arm="follower",
        joint_idx=1,
        joint_name="shoulder_pan",
        servo_id=1,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="High-torque base rotation for payload stability",
    ),
    JointSpec(
        arm="follower",
        joint_idx=2,
        joint_name="shoulder_lift",
        servo_id=2,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="Peak gravity-holding torque on primary shoulder pitch",
    ),
    JointSpec(
        arm="follower",
        joint_idx=3,
        joint_name="elbow_flex",
        servo_id=3,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="High-torque forearm extension and lift",
    ),
    JointSpec(
        arm="follower",
        joint_idx=4,
        joint_name="wrist_flex",
        servo_id=4,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="Stiff wrist pitch under end-effector payload",
    ),
    JointSpec(
        arm="follower",
        joint_idx=5,
        joint_name="wrist_roll",
        servo_id=5,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="High-torque wrist rotation for manipulation tasks",
    ),
    JointSpec(
        arm="follower",
        joint_idx=6,
        joint_name="gripper",
        servo_id=6,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="High clamping torque for reliable object grasping",
    ),
    JointSpec(
        arm="leader",
        joint_idx=1,
        joint_name="shoulder_pan",
        servo_id=1,
        required_variant="C001",
        part_number="STS3215-C001",
        gear_ratio="1/345",
        nominal_voltage_v=7.4,
        seeed_sku=None,
        role="Damped base yaw so leader holds heading smoothly",
    ),
    JointSpec(
        arm="leader",
        joint_idx=2,
        joint_name="shoulder_lift",
        servo_id=2,
        required_variant="C044",
        part_number="STS3215-C044",
        gear_ratio="1/191",
        nominal_voltage_v=7.4,
        seeed_sku="101090141",
        role="Mid-reduction backdrivable shoulder lift for low-fatigue teleop",
    ),
    JointSpec(
        arm="leader",
        joint_idx=3,
        joint_name="elbow_flex",
        servo_id=3,
        required_variant="C044",
        part_number="STS3215-C044",
        gear_ratio="1/191",
        nominal_voltage_v=7.4,
        seeed_sku="101090141",
        role="Mid-reduction backdrivable elbow for smooth human guidance",
    ),
    JointSpec(
        arm="leader",
        joint_idx=4,
        joint_name="wrist_flex",
        servo_id=4,
        required_variant="C046",
        part_number="STS3215-C046",
        gear_ratio="1/147",
        nominal_voltage_v=7.4,
        seeed_sku="101090142",
        role="Light-touch backdrivable wrist pitch",
    ),
    JointSpec(
        arm="leader",
        joint_idx=5,
        joint_name="wrist_roll",
        servo_id=5,
        required_variant="C046",
        part_number="STS3215-C046",
        gear_ratio="1/147",
        nominal_voltage_v=7.4,
        seeed_sku="101090142",
        role="Effortless wrist roll during fine manipulation demos",
    ),
    JointSpec(
        arm="leader",
        joint_idx=6,
        joint_name="gripper",
        servo_id=6,
        required_variant="C046",
        part_number="STS3215-C046",
        gear_ratio="1/147",
        nominal_voltage_v=7.4,
        seeed_sku="101090142",
        role="Low-friction finger trigger for responsive gripper teleop",
    ),
)

CANONICAL_BY_SLOT: dict[tuple[str, int], JointSpec] = {
    (spec.arm, spec.joint_idx): spec for spec in CANONICAL_JOINTS
}

_SEEED_SKU_TO_VARIANT: dict[str, str] = {
    "101090141": "C044",
    "101090142": "C046",
}


@dataclass(frozen=True)
class ValidationIssue:
    """Single validation error or warning raised against a manifest or BOM."""

    severity: Severity
    code: str
    location: str
    message: str


@dataclass
class ValidationReport:
    """Structured result from SO-101 hardware validation."""

    ok: bool
    issues: list[ValidationIssue]
    summary: dict[str, Any]

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "error_count": sum(1 for i in self.issues if i.severity == "ERROR"),
            "warning_count": sum(1 for i in self.issues if i.severity == "WARNING"),
            "issues": [asdict(i) for i in self.issues],
            "summary": self.summary,
        }


def normalize_variant(raw: str | None) -> str:
    """Normalize a servo variant/part string into a canonical C-code or UNSPECIFIED."""
    if raw is None:
        return "UNSPECIFIED"
    text = str(raw).strip().upper()
    if not text:
        return "UNSPECIFIED"

    for sku, variant in _SEEED_SKU_TO_VARIANT.items():
        if sku in text:
            return variant

    match = re.search(r"\b(C\d{3})\b", text)
    if match:
        return match.group(1)

    compact_match = re.search(r"(?:STS?3215[-_ ]?)(C\d{3})", text)
    if compact_match:
        return compact_match.group(1)

    if text in {"STS3215", "ST3215", "UNKNOWN", "UNSPECIFIED", "GENERIC", "ANY", "AMAZON"}:
        return "UNSPECIFIED"

    if "12V" in text and "C047" not in text:
        return "C047"

    return text


def normalize_gear_ratio(raw: str | None) -> str | None:
    """Normalize gear ratio notation (e.g., '1:191' or '1/191') to '1/NNN'."""
    if raw is None:
        return None
    text = str(raw).strip().replace(":", "/").replace(" ", "")
    return text or None


def _add_issue(
    issues: list[ValidationIssue],
    severity: Severity,
    code: str,
    location: str,
    message: str,
) -> None:
    issues.append(ValidationIssue(severity=severity, code=code, location=location, message=message))


def _check_variant_traps(
    issues: list[ValidationIssue],
    raw_variant: str | None,
    location: str,
) -> str:
    """Check universal variant traps (C047 12V, vague Amazon listing, unknown codes)."""
    variant = normalize_variant(raw_variant)
    raw_upper = str(raw_variant or "").upper()

    if variant == "C047" or "C047" in raw_upper or "12V" in raw_upper:
        _add_issue(
            issues,
            "ERROR",
            "FORBIDDEN_12V_C047",
            location,
            f"Rejected 12 V / C047 servo ('{raw_variant}'): {FORBIDDEN_VARIANTS['C047']}",
        )
        return "C047"

    if variant in FORBIDDEN_VARIANTS:
        _add_issue(
            issues,
            "ERROR",
            "FORBIDDEN_VARIANT",
            location,
            f"Rejected forbidden variant '{variant}': {FORBIDDEN_VARIANTS[variant]}",
        )
        return variant

    if variant == "UNSPECIFIED":
        _add_issue(
            issues,
            "ERROR",
            "UNSPECIFIED_VARIANT_TRAP",
            location,
            (
                f"Unspecified servo variant ('{raw_variant}'): vague listings that omit "
                "C001/C044/C046 often ship C001-only or 12 V C047. Confirm exact variant code."
            ),
        )
        return variant

    if variant not in VARIANT_SPECS:
        _add_issue(
            issues,
            "ERROR",
            "UNKNOWN_VARIANT",
            location,
            f"Unknown STS3215 variant '{variant}'. Expected one of: C001, C044, C046.",
        )
        return variant

    return variant


def _check_system_peripherals(
    manifest: dict[str, Any],
    issues: list[ValidationIssue],
) -> None:
    """Validate revision, Waveshare driver boards, 5 V power supplies, and USB camera."""
    revision = str(manifest.get("revision", "SO-101")).strip().upper()
    if "SO-100" in revision or "SO100" in revision:
        _add_issue(
            issues,
            "ERROR",
            "DEPRECATED_SO100",
            "revision",
            "SO-100 is deprecated (worse tolerances). Target SO-101 (April 2025) only.",
        )

    driver_boards = manifest.get("driver_boards", 0)
    if not isinstance(driver_boards, int) or isinstance(driver_boards, bool) or driver_boards < 2:
        _add_issue(
            issues,
            "ERROR",
            "MISSING_DRIVER_BOARD",
            "driver_boards",
            (
                f"Expected at least 2 Waveshare serial bus servo driver boards (1 per arm); "
                f"found {driver_boards!r}."
            ),
        )

    power_supplies = manifest.get("power_supplies_5v", 0)
    if (
        not isinstance(power_supplies, int)
        or isinstance(power_supplies, bool)
        or power_supplies < 2
    ):
        _add_issue(
            issues,
            "ERROR",
            "MISSING_POWER_SUPPLY",
            "power_supplies_5v",
            (
                f"Expected at least 2x 5 V DC power supplies (1 per arm); "
                f"found {power_supplies!r}."
            ),
        )

    psu_voltage = manifest.get("psu_voltage_v", 5.0)
    try:
        psu_v = float(psu_voltage)
    except (TypeError, ValueError):
        psu_v = -1.0
    if not math.isclose(psu_v, 5.0, abs_tol=0.25):
        _add_issue(
            issues,
            "ERROR",
            "WRONG_PSU_VOLTAGE",
            "psu_voltage_v",
            (
                f"Power supply rail is {psu_voltage!r} V; SO-101 requires 5 V (never 12 V) "
                "to protect 7.4 V STS3215 servos and downstream 6 V-class AmazingHand reuse."
            ),
        )

    camera = manifest.get("usb_camera", False)
    has_camera = (camera is True) or (
        isinstance(camera, int) and not isinstance(camera, bool) and camera >= 1
    )
    if not has_camera:
        _add_issue(
            issues,
            "ERROR",
            "MISSING_CAMERA",
            "usb_camera",
            (
                "Missing USB camera: vision input is mandatory in practice to train "
                "ACT policies instead of blind trajectory replay."
            ),
        )


def _validate_joint_entries(
    servos: list[dict[str, Any]],
    issues: list[ValidationIssue],
) -> Counter[str]:
    """Validate per-joint servo entries against CANONICAL_JOINTS and bus ID rules."""
    observed_counts: Counter[str] = Counter()
    seen_slots: set[tuple[str, int]] = set()
    seen_ids_by_arm: dict[str, dict[int, int]] = {"follower": {}, "leader": {}}

    for idx, entry in enumerate(servos):
        loc = f"servos[{idx}]"
        if not isinstance(entry, dict):
            _add_issue(issues, "ERROR", "INVALID_ENTRY", loc, "Servo entry must be a JSON object.")
            continue

        arm = str(entry.get("arm", "")).strip().lower()
        joint_idx = entry.get("joint_idx")
        if (
            arm not in {"follower", "leader"}
            or not isinstance(joint_idx, int)
            or isinstance(joint_idx, bool)
            or not (1 <= joint_idx <= 6)
        ):
            _add_issue(
                issues,
                "ERROR",
                "INVALID_ARM_OR_JOINT",
                loc,
                f"Invalid arm/joint_idx ({arm!r}, {joint_idx!r}); expected arm in follower|leader and joint_idx 1..6.",
            )
            _check_variant_traps(issues, entry.get("variant"), loc)
            continue

        slot = (arm, joint_idx)
        spec = CANONICAL_BY_SLOT[slot]
        slot_loc = f"{arm}.J{joint_idx} ({spec.joint_name})"

        if slot in seen_slots:
            _add_issue(
                issues,
                "ERROR",
                "DUPLICATE_JOINT_SLOT",
                slot_loc,
                f"Duplicate assignment for {slot_loc}.",
            )
        seen_slots.add(slot)

        # Servo bus ID uniqueness and mapping check (1..6 per arm bus)
        servo_id = entry.get("servo_id")
        if not isinstance(servo_id, int) or isinstance(servo_id, bool) or not (1 <= servo_id <= 6):
            _add_issue(
                issues,
                "ERROR",
                "INVALID_SERVO_ID",
                slot_loc,
                f"Invalid servo_id {servo_id!r}; each arm bus must assign integer IDs 1..6.",
            )
        else:
            if servo_id in seen_ids_by_arm[arm]:
                prev_joint = seen_ids_by_arm[arm][servo_id]
                _add_issue(
                    issues,
                    "ERROR",
                    "DUPLICATE_SERVO_ID",
                    slot_loc,
                    (
                        f"Bus collision on {arm} arm: servo_id={servo_id} already used by "
                        f"{arm}.J{prev_joint}. Program servos 1-at-a-time (factory default is ID 1)."
                    ),
                )
            else:
                seen_ids_by_arm[arm][servo_id] = joint_idx

            if servo_id != spec.servo_id:
                _add_issue(
                    issues,
                    "ERROR",
                    "SERVO_ID_JOINT_MISMATCH",
                    slot_loc,
                    f"Expected bus servo_id={spec.servo_id} for {slot_loc}; got {servo_id}.",
                )

        # Variant traps + joint variant match
        variant = _check_variant_traps(issues, entry.get("variant"), slot_loc)
        observed_counts[variant] += 1

        if variant in VARIANT_SPECS and variant != spec.required_variant:
            actual_ratio = VARIANT_SPECS[variant]["gear_ratio"]
            _add_issue(
                issues,
                "ERROR",
                "WRONG_JOINT_VARIANT",
                slot_loc,
                (
                    f"Wrong variant at {slot_loc}: got {variant} ({actual_ratio}), "
                    f"expected {spec.required_variant} ({spec.gear_ratio})."
                ),
            )

        # Explicit gear ratio check if provided
        if "gear_ratio" in entry and entry["gear_ratio"] is not None:
            norm_ratio = normalize_gear_ratio(entry["gear_ratio"])
            if norm_ratio != spec.gear_ratio:
                _add_issue(
                    issues,
                    "ERROR",
                    "WRONG_GEAR_RATIO",
                    slot_loc,
                    (
                        f"Gear ratio mismatch at {slot_loc}: got {norm_ratio!r}, "
                        f"expected {spec.gear_ratio!r} ({spec.required_variant})."
                    ),
                )

        # Voltage check (must be 7.4 V nominal; reject 12 V class)
        if "voltage_v" in entry and entry["voltage_v"] is not None:
            try:
                volts = float(entry["voltage_v"])
            except (TypeError, ValueError):
                volts = -1.0
            if math.isclose(volts, 12.0, abs_tol=0.5):
                _add_issue(
                    issues,
                    "ERROR",
                    "FORBIDDEN_12V_C047",
                    slot_loc,
                    f"12 V servo voltage ({volts} V) detected at {slot_loc}; must be 7.4 V nominal.",
                )
            elif not math.isclose(volts, spec.nominal_voltage_v, abs_tol=0.15):
                _add_issue(
                    issues,
                    "ERROR",
                    "WRONG_VOLTAGE",
                    slot_loc,
                    f"Servo nominal voltage is {volts} V at {slot_loc}; must be 7.4 V.",
                )

    for spec in CANONICAL_JOINTS:
        if (spec.arm, spec.joint_idx) not in seen_slots:
            _add_issue(
                issues,
                "ERROR",
                "MISSING_JOINT_SLOT",
                f"{spec.arm}.J{spec.joint_idx} ({spec.joint_name})",
                (
                    f"Missing required joint {spec.arm}.J{spec.joint_idx} ({spec.joint_name}): "
                    f"needs {spec.part_number} ({spec.gear_ratio}, 7.4 V)."
                ),
            )

    return observed_counts


def _validate_counts(
    counts: dict[str, Any],
    issues: list[ValidationIssue],
) -> Counter[str]:
    """Validate purchase-cart / bin variant counts against 7x C001, 2x C044, 3x C046."""
    normalized: Counter[str] = Counter()
    for raw_key, raw_qty in counts.items():
        loc = f"counts[{raw_key!r}]"
        if not isinstance(raw_qty, int) or isinstance(raw_qty, bool) or raw_qty < 0:
            _add_issue(
                issues,
                "ERROR",
                "INVALID_COUNT",
                loc,
                f"Count for {raw_key!r} must be a non-negative integer; got {raw_qty!r}.",
            )
            continue
        if raw_qty == 0:
            continue
        variant = _check_variant_traps(issues, raw_key, loc)
        normalized[variant] += raw_qty

    for variant, req_qty in REQUIRED_VARIANT_COUNTS.items():
        actual_qty = normalized.get(variant, 0)
        if actual_qty != req_qty:
            _add_issue(
                issues,
                "ERROR",
                "WRONG_VARIANT_COUNT",
                f"counts.{variant}",
                (
                    f"Expected exactly {req_qty}x STS3215-{variant} "
                    f"({VARIANT_SPECS[variant]['gear_ratio']}); found {actual_qty}."
                ),
            )

    return normalized


def validate_manifest(manifest: dict[str, Any]) -> ValidationReport:
    """Validate an SO-101 inventory/assembly manifest against every hardware trap."""
    if not isinstance(manifest, dict):
        return ValidationReport(
            ok=False,
            issues=[
                ValidationIssue(
                    severity="ERROR",
                    code="INVALID_MANIFEST",
                    location="root",
                    message="Manifest must be a JSON object.",
                )
            ],
            summary={},
        )

    issues: list[ValidationIssue] = []
    _check_system_peripherals(manifest, issues)

    has_servos = "servos" in manifest and manifest["servos"] is not None
    has_counts = "counts" in manifest and manifest["counts"] is not None

    if not has_servos and not has_counts:
        _add_issue(
            issues,
            "ERROR",
            "MISSING_SERVOS",
            "root",
            "Manifest must provide either 'servos' (12 joint assignments) or 'counts' (variant totals).",
        )
        observed_counts: Counter[str] = Counter()
    else:
        observed_counts = Counter()
        if has_servos:
            if not isinstance(manifest["servos"], list):
                _add_issue(
                    issues,
                    "ERROR",
                    "INVALID_SERVOS_LIST",
                    "servos",
                    "'servos' must be a list of joint assignment objects.",
                )
            else:
                observed_counts = _validate_joint_entries(manifest["servos"], issues)

        if has_counts:
            if not isinstance(manifest["counts"], dict):
                _add_issue(
                    issues,
                    "ERROR",
                    "INVALID_COUNTS_MAP",
                    "counts",
                    "'counts' must be a mapping of variant -> quantity.",
                )
            else:
                count_totals = _validate_counts(manifest["counts"], issues)
                if not has_servos:
                    observed_counts = count_totals
                elif count_totals != observed_counts:
                    _add_issue(
                        issues,
                        "ERROR",
                        "COUNTS_SERVOS_MISMATCH",
                        "counts",
                        f"'counts' ({dict(count_totals)}) does not match 'servos' totals ({dict(observed_counts)}).",
                    )

    ok = not any(issue.severity == "ERROR" for issue in issues)
    summary = {
        "revision": manifest.get("revision", "SO-101"),
        "required_counts": dict(REQUIRED_VARIANT_COUNTS),
        "observed_counts": dict(observed_counts),
        "total_servos_observed": sum(observed_counts.values()),
        "driver_boards": manifest.get("driver_boards", 0),
        "power_supplies_5v": manifest.get("power_supplies_5v", 0),
        "usb_camera": bool(manifest.get("usb_camera", False)),
    }
    return ValidationReport(ok=ok, issues=issues, summary=summary)


def validate_bom_csv(bom_path: Path) -> ValidationReport:
    """Validate an SO-101 bom.csv file for required servo variants and peripherals."""
    counts: Counter[str] = Counter()
    driver_boards = 0
    power_supplies_5v = 0
    psu_voltage_v = 5.0
    usb_camera = False

    with bom_path.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            category = (row.get("category") or "").strip().lower()
            item = (row.get("item") or "").strip()
            part_number = (row.get("part_number") or "").strip()
            qty = int(float(row.get("qty") or 0))

            if category == "actuators":
                variant = normalize_variant(part_number or item)
                counts[variant] += qty
            elif category == "electronics" and "servo" in item.lower():
                driver_boards += qty
            elif category == "power":
                power_supplies_5v += qty
                if "12V" in item.upper() or "12V" in part_number.upper():
                    psu_voltage_v = 12.0
            elif category == "vision" and qty >= 1:
                usb_camera = True

    manifest = {
        "revision": "SO-101",
        "counts": dict(counts),
        "driver_boards": driver_boards,
        "power_supplies_5v": power_supplies_5v,
        "psu_voltage_v": psu_voltage_v,
        "usb_camera": usb_camera,
    }
    return validate_manifest(manifest)


def build_sample_manifest() -> dict[str, Any]:
    """Return a complete, valid canonical SO-101 manifest."""
    return {
        "revision": "SO-101",
        "driver_boards": 2,
        "power_supplies_5v": 2,
        "psu_voltage_v": 5.0,
        "usb_camera": True,
        "counts": dict(REQUIRED_VARIANT_COUNTS),
        "servos": [
            {
                "arm": spec.arm,
                "joint_idx": spec.joint_idx,
                "joint_name": spec.joint_name,
                "servo_id": spec.servo_id,
                "variant": spec.required_variant,
                "gear_ratio": spec.gear_ratio,
                "voltage_v": spec.nominal_voltage_v,
            }
            for spec in CANONICAL_JOINTS
        ],
    }


def format_checklist() -> str:
    """Generate a printable 1-motor-at-a-time commissioning & wire-label checklist."""
    lines: list[str] = [
        "==============================================================================",
        "SO-101 (April 2025) — 1-MOTOR-AT-A-TIME COMMISSIONING & WIRE-LABEL CHECKLIST",
        "==============================================================================",
        "",
        "PRE-FLIGHT HARD GATES (STOP IF ANY ITEM FAILS):",
        "  [ ] 3D Print Gate: STL/Gauges/ 24.700 mm zero-clearance pocket fits STS3215 cleanly",
        "  [ ] Voltage Gate : All 12 servos are 7.4 V (ZERO 12 V C047 servos in parts bin)",
        "  [ ] Variant Gate : 7x C001 (1/345) | 2x C044 (1/191, SKU 101090141) | 3x C046 (1/147, SKU 101090142)",
        "  [ ] Power Gate   : Both PSUs verified 5 V / 5 A barrel (NEVER 12 V)",
        "  [ ] Board Gate   : Both Waveshare Bus Servo Adapter (A) jumpers set to USB mode",
        "  [ ] Cable Gate   : Both USB-C cables verified data-capable (/dev/tty.usbmodem* visible)",
        "",
        "CRITICAL BUS RULE:",
        "  All factory-fresh STS3215 servos ship at ID = 1.",
        "  Connect ONLY ONE servo at a time to the Waveshare board during lerobot-setup-motors.",
        "  Apply the wire/housing label immediately before unplugging and moving to the next motor.",
        "",
    ]

    for arm in ("follower", "leader"):
        arm_title = "FOLLOWER ARM (`so101_follower`)" if arm == "follower" else "LEADER ARM (`so101_leader`)"
        cmd_flag = "--robot.type=so101_follower --robot.port=<PORT>" if arm == "follower" else "--teleop.type=so101_leader --teleop.port=<PORT>"
        lines.append(f"--- {arm_title} ---")
        lines.append(f"Command: lerobot-setup-motors {cmd_flag}")
        lines.append("Order  : Gripper (ID 6) -> Shoulder Pan (ID 1), matching lerobot-setup-motors prompts")
        lines.append("")
        arm_specs = [s for s in CANONICAL_JOINTS if s.arm == arm]
        for step, spec in enumerate(reversed(arm_specs), start=1):
            sku_note = f" [Seeed {spec.seeed_sku}]" if spec.seeed_sku else ""
            lines.append(
                f"  [ ] Step {step}: ID {spec.servo_id} | {spec.joint_name:<13} | "
                f"{spec.part_number} ({spec.gear_ratio}, {spec.nominal_voltage_v:.1f} V){sku_note}"
            )
            lines.append(
                f"          Wire/Body Label: {spec.wire_label:<18} | Role: {spec.role}"
            )
        lines.append("")

    lines.extend(
        [
            "POST-ID CHECKS:",
            "  [ ] Clamp both bases rigidly to desk (2x C-clamps per arm)",
            "  [ ] Daisy-chain 3-pin bus cables with slack across full joint travel",
            "  [ ] Run lerobot-calibrate on leader, then follower",
            "  [ ] Run lerobot-teleoperate smoke test (verify smooth mirroring, zero cable snag)",
            "  [ ] Mount 1080p USB UVC webcam and verify index with lerobot-find-cameras opencv",
        ]
    )
    return "\n".join(lines)


def _parse_counts_arg(raw: str) -> dict[str, int]:
    """Parse CLI counts string such as 'C001=7,C044=2,C046=3'."""
    parsed: dict[str, int] = {}
    for token in raw.split(","):
        token = token.strip()
        if not token:
            continue
        if "=" not in token:
            raise ValueError(f"Expected VARIANT=QTY token, got {token!r}")
        key, val = token.split("=", 1)
        parsed[key.strip()] = int(val.strip())
    return parsed


def _format_report_text(report: ValidationReport) -> str:
    status = "PASS" if report.ok else "FAIL"
    observed_servos = report.summary.get("total_servos_observed", 0)
    observed_counts = report.summary.get("observed_counts", {})
    lines = [
        f"SO-101 Hardware Verification: {status}",
        f"  Observed servos : {observed_servos} {observed_counts}",
        f"  Driver boards   : {report.summary.get('driver_boards', 0)}",
        f"  5V power bricks : {report.summary.get('power_supplies_5v', 0)}",
        f"  USB camera      : {report.summary.get('usb_camera', False)}",
    ]
    if report.issues:
        lines.append("Issues:")
        for issue in report.issues:
            lines.append(f"  [{issue.severity}] {issue.code} @ {issue.location}: {issue.message}")
    else:
        lines.append("  All 12 servo variants, voltages, bus IDs, and peripherals verified clean.")
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Validate SO-101 12-servo manifests/BOMs against hardware traps and generate checklists."
    )
    parser.add_argument(
        "--manifest",
        type=Path,
        help="Path to a JSON manifest describing SO-101 servos and peripherals.",
    )
    parser.add_argument(
        "--bom",
        type=Path,
        help="Path to a builds/so-101/bom.csv file to validate servo variants and peripherals.",
    )
    parser.add_argument(
        "--counts",
        type=str,
        help="Inline variant counts, e.g. 'C001=7,C044=2,C046=3'.",
    )
    parser.add_argument(
        "--driver-boards",
        type=int,
        default=2,
        help="Driver board count when using --counts (default: 2).",
    )
    parser.add_argument(
        "--power-supplies",
        type=int,
        default=2,
        help="5 V power supply count when using --counts (default: 2).",
    )
    parser.add_argument(
        "--psu-voltage",
        type=float,
        default=5.0,
        help="Power supply voltage when using --counts (default: 5.0).",
    )
    parser.add_argument(
        "--camera",
        action="store_true",
        help="Confirm USB camera is included when using --counts.",
    )
    parser.add_argument(
        "--checklist",
        action="store_true",
        help="Print the 1-motor-at-a-time commissioning & wire-label checklist.",
    )
    parser.add_argument(
        "--sample-manifest",
        action="store_true",
        help="Print a valid canonical SO-101 JSON manifest to stdout.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Emit machine-readable JSON summary (canonical spec and/or validation report).",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.sample_manifest:
        print(json.dumps(build_sample_manifest(), indent=2))
        return 0

    report: ValidationReport | None = None
    if args.manifest is not None:
        try:
            data = json.loads(args.manifest.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            print(f"Error reading manifest {args.manifest}: {exc}", file=sys.stderr)
            return 2
        report = validate_manifest(data)
    elif args.bom is not None:
        try:
            report = validate_bom_csv(args.bom)
        except (OSError, ValueError) as exc:
            print(f"Error reading BOM {args.bom}: {exc}", file=sys.stderr)
            return 2
    elif args.counts is not None:
        try:
            parsed_counts = _parse_counts_arg(args.counts)
        except ValueError as exc:
            print(f"Invalid --counts value: {exc}", file=sys.stderr)
            return 2
        report = validate_manifest(
            {
                "revision": "SO-101",
                "counts": parsed_counts,
                "driver_boards": args.driver_boards,
                "power_supplies_5v": args.power_supplies,
                "psu_voltage_v": args.psu_voltage,
                "usb_camera": args.camera,
            }
        )

    if args.json:
        payload: dict[str, Any] = {
            "revision": "SO-101 (April 2025)",
            "required_variant_counts": dict(REQUIRED_VARIANT_COUNTS),
            "forbidden_variants": dict(FORBIDDEN_VARIANTS),
            "canonical_joints": [
                {**asdict(spec), "wire_label": spec.wire_label} for spec in CANONICAL_JOINTS
            ],
        }
        if report is not None:
            payload["validation"] = report.to_dict()
        print(json.dumps(payload, indent=2))
        return 0 if (report is None or report.ok) else 1

    if args.checklist:
        print(format_checklist())
        if report is not None:
            print()
            print(_format_report_text(report))
        return 0 if (report is None or report.ok) else 1

    if report is not None:
        print(_format_report_text(report))
        return 0 if report.ok else 1

    # Default output: concise spec summary + usage hint
    print("SO-101 (April 2025) Canonical 12-Servo Spec (All 7.4 V nominal, 5 V PSU rail):")
    for variant, qty in REQUIRED_VARIANT_COUNTS.items():
        info = VARIANT_SPECS[variant]
        sku = f" [Seeed SKU {info['seeed_sku']}]" if info["seeed_sku"] else ""
        print(f"  - {qty}x {info['part_number']} ({info['gear_ratio']}){sku}: {info['role']}")
    print("Run with --checklist, --json, --manifest <file>, --bom <bom.csv>, or --counts ...")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
