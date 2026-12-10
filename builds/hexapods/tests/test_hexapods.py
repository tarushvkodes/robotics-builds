"""pytest suite for the hexapod build.

Covers the simulator (kinematics, gaits, stability, statics), the electrical pre-flight, the SVG
output and the CLI, the BOM arithmetic, and the simulator numbers HEXAPOD-GUIDE.md quotes.
Run from the repository root::

    pytest builds/hexapods/tests/test_hexapods.py
"""

from __future__ import annotations

import ast
import csv
import dataclasses
import functools
import io
import itertools
import json
import math
import random
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections import Counter
from decimal import Decimal
from fractions import Fraction
from pathlib import Path
from typing import Any

import pytest

from ..tools import hexapod_sim as hs

BUILD_DIR = Path(__file__).resolve().parents[1]
TOOL = BUILD_DIR / "tools" / "hexapod_sim.py"
BOM_PATH = BUILD_DIR / "bom.csv"
GUIDE_PATH = BUILD_DIR / "HEXAPOD-GUIDE.md"
DOCS_DIR = BUILD_DIR / "docs"
SVG = "{http://www.w3.org/2000/svg}"
BOM_HEADER = [
    "id", "category", "item", "part_number", "qty", "unit_usd", "line_usd", "vendor", "url",
    "lead_time_days", "status", "shared_with", "trap_warning",
]
HEX = hs.default_hexapod()
GAIT_NAMES = list(hs.GAITS)
GAIT_OBJS = list(hs.GAITS.values())
DEG = "\u00b0"
MINUS = "\u2212"
REGENERATE = (
    "stale docs SVG; regenerate with: python builds/hexapods/tools/hexapod_sim.py "
    "--gait all --svg builds/hexapods/docs/hexapod.svg"
)


# --------------------------------------------------------------------------------------------
# Helpers
# --------------------------------------------------------------------------------------------


def _grid(lo: float, hi: float, n: int) -> list[float]:
    return [lo + (hi - lo) * i / (n - 1) for i in range(n)]


def _q(coxa: float, femur: float, tibia: float) -> hs.JointAngles:
    return hs.JointAngles.from_degrees(coxa, femur, tibia)


def _local(leg: hs.Leg, x: float, y: float, z: float) -> hs.Vec3:
    """A target given in the leg frame, expressed in the body frame."""
    return hs.leg_to_body(leg, (x, y, z))


def _angles_close(a: hs.JointAngles, b: hs.JointAngles, tol: float = 1e-9) -> bool:
    return all(abs(u - v) <= tol for u, v in zip(a, b, strict=True))


@functools.cache
def _sim(
    gait: str = "tripod",
    *,
    steps: int = hs.DEFAULT_STEPS,
    stride: float = hs.DEFAULT_STRIDE_MM,
    heading: float = 0.0,
    mass: float = hs.BODY_MASS_KG,
    com: tuple[float, float] = (0.0, 0.0),
    neutral_radius: float = hs.NEUTRAL_RADIUS_MM,
    stance_height: float = hs.STANCE_HEIGHT_MM,
) -> hs.GaitReport:
    hexapod = hs.default_hexapod(
        mass_kg=mass, com_offset=com, neutral_radius=neutral_radius, stance_height=stance_height
    )
    return hs.simulate_gait(hexapod, gait, steps=steps, stride_mm=stride, heading_deg=heading)


@functools.cache
def _svg(gait: str) -> str:
    return hs.render_svg(HEX, _sim(gait))


@functools.cache
def _guide() -> str:
    return GUIDE_PATH.read_text(encoding="utf-8")


@functools.cache
def _guide_flat() -> str:
    """Guide text with whitespace runs collapsed, for phrases that wrap across lines."""
    return " ".join(_guide().split())


def _table(header_start: str) -> list[list[str]]:
    """Body rows (cells) of the first Markdown table whose header starts with ``header_start``."""
    lines = _guide().splitlines()
    for i, line in enumerate(lines):
        if line.startswith(header_start):
            rows = []
            for row in lines[i + 2 :]:
                if not row.startswith("|"):
                    break
                rows.append([cell.strip() for cell in row.strip().strip("|").split("|")])
            return rows
    raise AssertionError(f"table {header_start!r} not found in {GUIDE_PATH.name}")


def _expand(cell: str, n: int) -> list[str]:
    """Split an ``a / b`` table cell; a single value stands for all ``n`` variants."""
    parts = [part.strip() for part in cell.split(" / ")]
    return parts * n if len(parts) == 1 else parts


def _close(cell: str, values: list[float], tol: float) -> bool:
    """Whether a rounded table cell (``67.8``, ``53%``, ``5.3° / 15.8°``) matches ``values``."""
    parts = [float(part.rstrip("%" + DEG)) for part in _expand(cell, len(values))]
    return len(parts) == len(values) and all(
        abs(p - v) <= tol + 1e-6 for p, v in zip(parts, values, strict=True)
    )


def _bom_rows() -> list[dict[str, str]]:
    with BOM_PATH.open(newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh, strict=True))


def _severities(report: hs.PreflightReport, check: str) -> dict[str, str]:
    """{subject: severity} for one check; ``gpio.pin`` subjects are keyed by pin."""
    return {
        (f.subject.split()[0] if check == "gpio.pin" else f.subject): f.severity
        for f in report.by_check(check)
    }


def _flagged(report: hs.PreflightReport, severity: str) -> set[tuple[str, str]]:
    return {(f.check, f.subject) for f in report.findings if f.severity == severity}


def _counts(report: hs.PreflightReport) -> tuple[int, int, int]:
    return report.count("FAIL"), report.count("WARN"), report.count("PASS")


def _replace_rail(design: hs.PowerDesign, name: str, **changes: Any) -> hs.PowerDesign:
    rails = tuple(
        dataclasses.replace(rail, **changes) if rail.name == name else rail
        for rail in design.rails
    )
    return dataclasses.replace(design, rails=rails)


def _area(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> float:
    return 0.5 * abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))


# --------------------------------------------------------------------------------------------
# Kinematics
# --------------------------------------------------------------------------------------------

JOINT_GRID = [
    _q(c, f, t)
    for c in _grid(-45.0, 45.0, 9)
    for f in _grid(-60.0, 90.0, 16)
    for t in _grid(-150.0, -20.0, 14)
]


@pytest.mark.parametrize("leg", HEX.legs, ids=lambda leg: leg.name)
def test_fk_ik_round_trip_on_every_leg(leg: hs.Leg) -> None:
    usable = [q for q in JOINT_GRID if not hs.configuration_issues(leg, q)]
    assert len(usable) >= 1000
    worst_mm = 0.0
    for q in usable:
        foot = hs.forward_kinematics(leg, q)
        solution = hs.inverse_kinematics(leg, foot)
        assert _angles_close(solution, q), (q.degrees(), solution.degrees())
        worst_mm = max(worst_mm, math.dist(hs.forward_kinematics(leg, solution), foot))
    assert worst_mm < 1e-6


def test_ik_accepts_exactly_the_usable_configurations() -> None:
    """Beyond the joint limits too: IK(FK(q)) returns q exactly when q has no issues."""
    leg = HEX.leg("RF")
    checked = rejected = 0
    for c in _grid(-65.0, 65.0, 14):
        for f in _grid(-85.0, 115.0, 21):
            for t in _grid(-175.0, -5.0, 18):
                q = _q(c, f, t)
                usable = not hs.configuration_issues(leg, q)
                try:
                    solution = hs.inverse_kinematics(leg, hs.forward_kinematics(leg, q))
                except hs.KinematicsError:
                    solution = None
                assert usable == (solution is not None and _angles_close(solution, q)), q
                checked += 1
                rejected += not usable
    assert checked == 14 * 21 * 18
    assert 0 < rejected < checked


def test_random_targets_are_solved_exactly_or_rejected_cleanly() -> None:
    rng = random.Random(20261208)
    solved = rejected = 0
    for i in range(3000):
        leg = HEX.legs[i % 6]
        target = _local(
            leg, rng.uniform(-50.0, 280.0), rng.uniform(-200.0, 200.0), rng.uniform(-220.0, 120.0)
        )
        try:
            solution = hs.inverse_kinematics(leg, target)
        except hs.KinematicsError:
            rejected += 1
            continue
        solved += 1
        assert hs.configuration_issues(leg, solution) == []
        assert math.dist(hs.forward_kinematics(leg, solution), target) < 1e-6
    assert solved > 200
    assert rejected > 200


@pytest.mark.parametrize("gait", GAIT_NAMES)
def test_every_gait_target_solves_with_joint_clearance(gait: str) -> None:
    report = _sim(gait, steps=240)
    assert report.failures == ()
    assert report.targets_solved == 240 * 6
    assert report.max_roundtrip_error_mm < 1e-6
    assert report.min_joint_margin_deg > 10.0


def test_neutral_stance_is_reachable_and_far_from_singular() -> None:
    for leg in HEX.legs:
        q = hs.inverse_kinematics(leg, HEX.neutral_foot(leg))
        assert hs.joint_limit_margin_deg(leg, q)[0] > 10.0
        assert abs(hs.jacobian_determinant(leg, q)) > 1e5


@pytest.mark.parametrize(
    ("local", "match"),
    [
        ((400.0, 0.0, -90.0), "beyond max reach"),
        ((70.0, 0.0, 0.0), "inside min reach"),
        ((0.0, 150.0, -90.0), r"coxa 90\.00 deg outside \[-45\.0, 45\.0\] deg"),
        ((150.0, 0.0, 80.0), r"joint limits violated: femur 1\d\d\.\d\d deg outside"),
        ((math.nan, 0.0, -90.0), "non-finite"),
        ((math.inf, 0.0, -90.0), "non-finite"),
    ],
)
def test_unreachable_targets_are_rejected(local: tuple[float, float, float], match: str) -> None:
    for leg in HEX.legs:
        target = _local(leg, *local) if all(math.isfinite(v) for v in local) else local
        with pytest.raises(hs.UnreachableError, match=match):
            hs.inverse_kinematics(leg, target)
        assert not hs.is_reachable(leg, target)


@pytest.mark.parametrize(
    ("local", "match"),
    [
        ((0.0, 0.0, -90.0), "from the coxa axis"),
        ((3.0, 4.0, -90.0), "from the coxa axis"),
        ((260.0, 0.0, 0.0), "straight/folded"),  # fully stretched: reach = femur + tibia
        ((259.9, 0.0, 0.0), "straight/folded"),  # within 8 deg of stretched
        ((90.0, 0.0, 0.0), "straight/folded"),  # fully folded: reach = tibia - femur
    ],
)
def test_singular_targets_are_rejected(local: tuple[float, float, float], match: str) -> None:
    for leg in HEX.legs:
        with pytest.raises(hs.SingularityError, match=match):
            hs.inverse_kinematics(leg, _local(leg, *local))


def test_kinematics_errors_share_a_value_error_base() -> None:
    assert issubclass(hs.UnreachableError, hs.KinematicsError)
    assert issubclass(hs.SingularityError, hs.KinematicsError)
    assert issubclass(hs.KinematicsError, ValueError)


def test_jacobian_matches_finite_differences_and_the_closed_form_determinant() -> None:
    rng = random.Random(7)
    h = 1e-6
    checked = 0
    while checked < 60:
        leg = rng.choice(HEX.legs)
        q = _q(rng.uniform(-45.0, 45.0), rng.uniform(-60.0, 90.0), rng.uniform(-150.0, -20.0))
        if hs.configuration_issues(leg, q):
            continue
        jac = hs.jacobian(leg, q)
        for k in range(3):
            plus = hs.JointAngles(*(v + h if j == k else v for j, v in enumerate(q)))
            minus = hs.JointAngles(*(v - h if j == k else v for j, v in enumerate(q)))
            fp, fm = hs.forward_kinematics(leg, plus), hs.forward_kinematics(leg, minus)
            for i in range(3):
                assert jac[i][k] == pytest.approx((fp[i] - fm[i]) / (2.0 * h), abs=1e-4)
        assert hs.det3(jac) == pytest.approx(hs.jacobian_determinant(leg, q), rel=1e-9)
        checked += 1
    assert hs.jacobian_determinant(HEX.legs[0], _q(0.0, 0.0, 0.0)) == 0.0


def test_frame_transforms_invert_and_wrap_angle_stays_in_range() -> None:
    rng = random.Random(5)
    for leg in HEX.legs:
        p = (rng.uniform(-300.0, 300.0), rng.uniform(-300.0, 300.0), rng.uniform(-100.0, 100.0))
        assert math.dist(hs.body_to_leg(leg, hs.leg_to_body(leg, p)), p) < 1e-9
    for angle in (-7.0, -math.pi, 0.0, math.pi, 3.0 * math.pi, 10.0):
        wrapped = hs.wrap_angle(angle)
        assert -math.pi < wrapped <= math.pi
        assert math.isclose(math.cos(wrapped), math.cos(angle), abs_tol=1e-12)
        assert math.isclose(math.sin(wrapped), math.sin(angle), abs_tol=1e-12)


def test_ground_workspace_outline_is_reachable() -> None:
    leg = HEX.leg("LF")
    z = -hs.STANCE_HEIGHT_MM
    outline = hs.ground_workspace(leg, z, coxa_samples=7)
    assert len(outline) == 14  # an outer and an inner point per coxa direction
    for x, y in outline:
        assert hs.is_reachable(leg, (x, y, z))


# --------------------------------------------------------------------------------------------
# Gaits
# --------------------------------------------------------------------------------------------

NEIGHBORS = [
    ("LF", "LM"), ("LM", "LR"), ("RF", "RM"), ("RM", "RR"), ("LF", "RF"), ("LM", "RM"),
    ("LR", "RR"),
]


@pytest.mark.parametrize("gait", GAIT_OBJS, ids=lambda g: g.name)
def test_contact_schedule_keeps_six_beta_feet_down(gait: hs.Gait) -> None:
    feet_down = 6 * gait.duty_factor
    assert feet_down.denominator == 1
    phases: list[Any] = [Fraction(k, 360) for k in range(360)]
    phases += [0.123, 0.999, 1.0, -0.25, 7.5]
    for phi in phases:
        grounded = [leg for leg in hs.LEG_ORDER if hs.leg_phase(gait, leg, phi)[0]]
        assert len(grounded) == feet_down, (phi, grounded)
    for leg in hs.LEG_ORDER:
        down = sum(hs.leg_phase(gait, leg, Fraction(k, 360))[0] for k in range(360))
        assert Fraction(down, 360) == gait.duty_factor


@pytest.mark.parametrize("gait", GAIT_OBJS, ids=lambda g: g.name)
def test_adjacent_legs_never_swing_together(gait: hs.Gait) -> None:
    for k in range(360):
        phi = Fraction(k, 360)
        swinging = {leg for leg in hs.LEG_ORDER if not hs.leg_phase(gait, leg, phi)[0]}
        for pair in NEIGHBORS:
            assert not set(pair) <= swinging, (gait.name, phi, pair)


@pytest.mark.parametrize("gait", GAIT_OBJS, ids=lambda g: g.name)
def test_foot_trajectories_are_continuous(gait: hs.Gait) -> None:
    n = 720
    track = [hs.foot_targets(HEX, gait, Fraction(k, n)) for k in range(n + 1)]
    eps = Fraction(1, 10**9)
    for leg in hs.LEG_ORDER:
        assert track[0][leg].position == track[n][leg].position  # phase 1 wraps to phase 0
        jumps = [math.dist(a[leg].position, b[leg].position) for a, b in itertools.pairwise(track)]
        assert max(jumps) < 2.0
        lift = gait.swing_start[leg]
        for event in (lift, lift + gait.swing_fraction):  # lift-off and touch-down
            before = hs.foot_targets(HEX, gait, event - eps)[leg]
            after = hs.foot_targets(HEX, gait, event + eps)[leg]
            assert before.in_contact != after.in_contact
            assert math.dist(before.position, after.position) < 1e-5


@pytest.mark.parametrize("gait", GAIT_OBJS, ids=lambda g: g.name)
def test_stance_feet_stay_on_the_ground_and_swing_feet_lift(gait: hs.Gait) -> None:
    ground = -hs.STANCE_HEIGHT_MM
    for k in range(360):
        for target in hs.foot_targets(HEX, gait, Fraction(k, 360)).values():
            if target.in_contact:
                assert target.position.z == ground
            else:
                assert target.position.z >= ground
    for leg in hs.LEG_ORDER:
        apex = gait.swing_start[leg] + gait.swing_fraction / 2
        z = hs.foot_targets(HEX, gait, apex)[leg].position.z
        assert z == pytest.approx(ground + hs.DEFAULT_LIFT_MM, abs=1e-12)


@pytest.mark.parametrize("heading", [0.0, 30.0])
@pytest.mark.parametrize("gait", GAIT_OBJS, ids=lambda g: g.name)
def test_grounded_feet_do_not_slip(gait: hs.Gait, heading: float) -> None:
    n = 360
    step = hs.DEFAULT_STRIDE_MM / (float(gait.duty_factor) * n)
    expected = (-step * math.cos(math.radians(heading)), -step * math.sin(math.radians(heading)))
    previous = hs.foot_targets(HEX, gait, 0, heading_deg=heading)
    moves = 0
    for k in range(1, n + 1):
        current = hs.foot_targets(HEX, gait, Fraction(k, n), heading_deg=heading)
        for leg in hs.LEG_ORDER:
            if previous[leg].in_contact and current[leg].in_contact:
                dx = current[leg].position.x - previous[leg].position.x
                dy = current[leg].position.y - previous[leg].position.y
                assert (dx, dy) == pytest.approx(expected, abs=1e-9)
                moves += 1
        previous = current
    assert moves > 0


# --------------------------------------------------------------------------------------------
# Static stability
# --------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("gait", "feet_down", "floor_mm"), [("tripod", 3, 60.0), ("wave", 5, 90.0), ("ripple", 4, 80.0)]
)
def test_static_margin_is_positive_over_every_full_cycle(
    gait: str, feet_down: int, floor_mm: float
) -> None:
    report = _sim(gait, steps=360)
    assert report.failures == ()
    assert {len(s.contacts) for s in report.samples} == {feet_down}
    assert all(s.margin_mm > 0.0 for s in report.samples)
    assert report.min_margin_mm > floor_mm
    assert report.stability_ok()


def test_more_feet_down_buys_more_margin() -> None:
    tripod, ripple, wave = (_sim(g).min_margin_mm for g in ("tripod", "ripple", "wave"))
    assert tripod < ripple < wave


@pytest.mark.parametrize("heading", [45.0, 90.0, 180.0])
@pytest.mark.parametrize("gait", GAIT_NAMES)
def test_margin_stays_positive_in_other_walking_directions(gait: str, heading: float) -> None:
    report = _sim(gait, heading=heading)
    assert report.failures == ()
    assert report.min_margin_mm > 0.0


def test_tripod_worst_case_matches_the_hand_calculation() -> None:
    half = hs.DEFAULT_STRIDE_MM / 2.0
    d = hs.NEUTRAL_RADIUS_MM / math.sqrt(2.0)
    lm = (half, hs.BODY_WIDTH_MM / 2.0 + hs.NEUTRAL_RADIUS_MM)
    rr = (-hs.BODY_LENGTH_MM / 2.0 - d + half, -hs.BODY_WIDTH_MM / 2.0 - d)
    expected = abs(lm[0] * rr[1] - lm[1] * rr[0]) / math.dist(lm, rr)  # center to line LM-RR
    report = _sim("tripod")
    assert report.min_margin_mm == pytest.approx(expected, abs=1e-9)
    assert round(expected, 2) == 67.85
    best = report.min_sample
    assert (best.phase, best.contacts) == (0.0, ("LM", "RF", "RR"))
    mirror = next(s for s in report.samples if s.phase == 0.5)
    assert mirror.contacts == ("LF", "LR", "RM")
    assert mirror.margin_mm == pytest.approx(best.margin_mm, abs=1e-9)


def test_stability_margin_geometry() -> None:
    square = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
    assert hs.stability_margin(square, (0.5, 0.0)) == pytest.approx(0.5)
    assert hs.stability_margin(square, (1.5, 0.0)) == pytest.approx(-0.5)
    assert hs.stability_margin(square, (1.0, 0.3)) == pytest.approx(0.0, abs=1e-12)
    assert hs.stability_margin([*square, (0.0, 0.0), (0.2, -0.3)], (0.5, 0.0)) == pytest.approx(
        0.5
    )
    assert hs.convex_hull([*square, (0.0, 0.0), (0.0, -1.0)]) == square
    assert hs.stability_margin([(0.0, 0.0), (1.0, 1.0), (2.0, 2.0)], (1.0, 1.0)) == -math.inf
    assert hs.stability_margin([(0.0, 0.0), (1.0, 0.0)], (0.5, 0.0)) == -math.inf


def test_stability_margin_matches_brute_force_supporting_lines() -> None:
    rng = random.Random(3)
    for _ in range(200):
        pts = [(rng.uniform(-100, 100), rng.uniform(-100, 100)) for _ in range(rng.randint(3, 7))]
        com = (rng.uniform(-60.0, 60.0), rng.uniform(-60.0, 60.0))
        expected = math.inf
        for a, b in itertools.permutations(pts, 2):
            ex, ey = b[0] - a[0], b[1] - a[1]
            if all(ex * (p[1] - a[1]) - ey * (p[0] - a[0]) >= -1e-9 for p in pts):  # hull edge
                signed = (ex * (com[1] - a[1]) - ey * (com[0] - a[0])) / math.hypot(ex, ey)
                expected = min(expected, signed)
        assert hs.stability_margin(pts, com) == pytest.approx(expected, abs=1e-9)


# --------------------------------------------------------------------------------------------
# Statics and servo load
# --------------------------------------------------------------------------------------------


def test_vertical_load_share_balances_force_and_moment() -> None:
    rng = random.Random(11)
    weight = HEX.weight_n
    tested = 0
    for n in (3, 4, 5, 6):
        for _ in range(60):
            feet = [(rng.uniform(-250.0, 250.0), rng.uniform(-250.0, 250.0)) for _ in range(n)]
            com = (rng.uniform(-30.0, 30.0), rng.uniform(-30.0, 30.0))
            if hs.stability_margin(feet, com) <= 5.0:
                continue
            loads = hs.vertical_load_share(feet, com, weight)
            assert sum(loads) == pytest.approx(weight, rel=1e-12)
            for axis in (0, 1):
                moment = sum(f * (p[axis] - com[axis]) for f, p in zip(loads, feet, strict=True))
                assert moment == pytest.approx(0.0, abs=1e-6)
            if n == 3:
                assert min(loads) > 0.0
            tested += 1
    assert tested >= 40
    with pytest.raises(ValueError, match="three"):
        hs.vertical_load_share([(0.0, 0.0), (1.0, 0.0)], (0.5, 0.0), weight)
    with pytest.raises(ValueError, match="collinear"):
        hs.vertical_load_share([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)], (1.0, 0.0), weight)


def test_tripod_load_share_is_the_area_ratio() -> None:
    sample = _sim("tripod").samples[0]
    lm, rf, rr = ((sample.feet[n].x, sample.feet[n].y) for n in ("LM", "RF", "RR"))
    share = _area((0.0, 0.0), rf, rr) / _area(lm, rf, rr)
    assert sample.loads_n["LM"] == pytest.approx(share * HEX.weight_n, rel=1e-12)
    assert share == pytest.approx(0.45368, abs=1e-5)
    assert sum(sample.loads_n.values()) == pytest.approx(HEX.weight_n, rel=1e-12)


def test_tripod_peak_femur_torque() -> None:
    torque, where, fraction = _sim("tripod").peak_torque("femur")
    assert torque == pytest.approx(0.5696, abs=1e-3)
    assert where == "LM at phi=0.000"
    assert fraction == pytest.approx(torque / hs.MG996R.stall_torque_nm)
    assert hs.MG996R.stall_torque_nm == pytest.approx(11.0 * 9.80665 / 100.0)


def test_static_joint_torque_lever_arms() -> None:
    leg = HEX.leg("LM")
    femur, tibia = hs.static_joint_torques(leg, _q(0.0, 0.0, -90.0), 10.0)
    assert femur == pytest.approx(10.0 * hs.FEMUR_MM / 1000.0)  # foot straight below the knee
    assert tibia == pytest.approx(0.0, abs=1e-12)
    with pytest.raises(ValueError, match="vertical_force_n"):
        hs.static_joint_torques(leg, _q(0.0, 0.0, -90.0), -10.0)
    with pytest.raises(ValueError, match="vertical_force_n"):
        hs.static_joint_torques(leg, _q(0.0, 0.0, -90.0), math.nan)
    with pytest.raises(ValueError, match="femur"):
        _sim("tripod").peak_torque("coxa")


def test_unilateral_ground_contact_forbids_suction_feet() -> None:
    # Wave gait with 90 mm forward CoM offset: rear feet must unload to 0 N, never pull negative
    report = _sim("wave", com=(90.0, 0.0))
    assert report.stability_ok()
    for sample in report.samples:
        assert sample.loads_n
        assert min(sample.loads_n.values()) >= 0.0
        assert sum(sample.loads_n.values()) == pytest.approx(HEX.weight_n, rel=1e-9)
        mx = sum(
            f * (sample.feet[name].x - 90.0) for name, f in sample.loads_n.items()
        )
        my = sum(
            f * sample.feet[name].y for name, f in sample.loads_n.items()
        )
        assert abs(mx) < 1e-5
        assert abs(my) < 1e-5
    # With unloaded rear feet, front legs carry extra weight and trip the 50% WARN threshold
    assert report.torque_status() == "WARN"
    assert report.peak_torque("femur")[2] > 0.50


def test_nan_invalid_cli_and_malformed_design_files_fail_closed(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert math.isnan(hs.stability_margin([(0, 0), (100, 0), (50, 100)], (math.nan, 0.0)))
    assert math.isnan(hs.stability_margin([(math.nan, 0), (100, 0), (50, 100)], (0.0, 0.0)))

    # Unreachable stance height where 0 targets solve must still emit strict RFC-8259 JSON
    impossible = _sim("tripod", stance_height=500.0, steps=4)
    assert impossible.targets_solved == 0
    raw_json = json.dumps(impossible.to_dict(), allow_nan=False)
    parsed = json.loads(raw_json)
    assert all(v is None for v in parsed["joint_ranges_deg"].values())

    # Invalid CLI flags exit 2 cleanly (no tracebacks, no false PASS)
    for bad_argv in (
        ["--com", "nan", "0"],
        ["--mass", "nan"],
        ["--mass", "0"],
        ["--mass", "-2"],
        ["--lift", "-30"],
        ["--stride", "-10"],
        ["--ik", "LF", "abc", "0", "0"],
        ["--ik", "LF", "nan", "0", "0"],
    ):
        with pytest.raises(SystemExit) as exc:
            hs.main(bad_argv)
        assert exc.value.code == 2, bad_argv

    # Malformed --design-file payloads (NaN, bad efficiency, string numbers, bad AWG, list) exit 2
    base = hs.design_to_dict(hs.recommended_design())
    bad_payloads = [
        '[{"name": "not_an_object"}]',
        json.dumps({**base, "regulator_efficiency": 0.0}),
        json.dumps({**base, "main_feed_awg": 13}),
        json.dumps({**base, "rails": [{**base["rails"][0], "voltage_v": "6"}]}),
        json.dumps(base).replace("0.9", "NaN", 1),
    ]
    for idx, text in enumerate(bad_payloads):
        path = tmp_path / f"bad_design_{idx}.json"
        path.write_text(text, encoding="utf-8")
        with pytest.raises(SystemExit) as exc:
            hs.main(["--preflight", "--design-file", str(path)])
        assert exc.value.code == 2, f"payload {idx}"
    capsys.readouterr()


@pytest.mark.parametrize(
    ("kwargs", "status"),
    [
        ({"gait": "tripod"}, "WARN"),
        ({"gait": "wave"}, "PASS"),
        ({"gait": "ripple"}, "PASS"),
        ({"mass": 1.8}, "PASS"),
        ({"neutral_radius": 100.0}, "PASS"),
        ({"mass": 4.0}, "FAIL"),
    ],
)
def test_torque_status(kwargs: dict[str, Any], status: str) -> None:
    report = _sim(**kwargs)
    assert report.torque_status() == status
    assert report.stability_ok()
    assert report.passed() is (status != "FAIL")


def test_com_outside_the_support_polygon_fails_and_carries_no_static_load() -> None:
    report = _sim("tripod", com=(0.0, 150.0))
    assert report.min_margin_mm < 0.0
    assert not report.stability_ok()
    assert not report.passed()
    unstable = [s for s in report.samples if s.margin_mm <= 0.0]
    assert unstable
    assert all(not s.loads_n and not s.femur_torque_nm for s in unstable)


def test_stride_limit_is_the_coxa_joint_limit() -> None:
    assert _sim("tripod", stride=140.0).failures == ()
    report = _sim("tripod", stride=160.0)
    assert len(report.failures) == 32
    assert not report.passed()
    coxa = []
    for failure in report.failures:
        match = re.search(r"coxa (-?\d+\.\d+) deg outside", failure)
        assert match, failure
        coxa.append(abs(float(match.group(1))))
    assert 45.0 < max(coxa) < 47.0
    row = next(cells for cells in _table("| Change |") if cells[0] == "Stride 160 mm")
    assert f"{len(report.failures)} of {report.steps * 6} foot targets" in row[1]
    assert f"up to {max(coxa):.1f}{DEG} of coxa travel" in row[1]


def _com_limit_mm(direction: tuple[float, float]) -> float:
    """Largest CoM offset along ``direction`` that keeps the reference tripod margin positive."""
    hulls = [s.hull for s in _sim("tripod").all_samples]
    lo, hi = 0.0, 400.0
    for _ in range(50):
        mid = (lo + hi) / 2.0
        com = (direction[0] * mid, direction[1] * mid)
        if min(hs.stability_margin(h, com) for h in hulls) > 0.0:
            lo = mid
        else:
            hi = mid
    return lo


def test_com_offset_limits() -> None:
    side, rear = _com_limit_mm((0.0, 1.0)), _com_limit_mm((-1.0, 0.0))
    fwd = _com_limit_mm((1.0, 0.0))
    assert side == pytest.approx(_com_limit_mm((0.0, -1.0)), abs=1e-6)  # mirror symmetry
    assert fwd == pytest.approx(rear, abs=1e-6)  # exact contact-event forward/rear symmetry
    for (ux, uy), limit in (((0.0, 1.0), side), ((-1.0, 0.0), rear), ((1.0, 0.0), fwd)):
        inside = _sim("tripod", com=(ux * (limit - 1.0), uy * (limit - 1.0)))
        outside = _sim("tripod", com=(ux * (limit + 1.0), uy * (limit + 1.0)))
        assert inside.min_margin_mm > 0.0 > outside.min_margin_mm
    text = _guide_flat()
    assert f"about {side:.0f} mm off center sideways" in text
    assert f"about {rear:.0f} mm forward or rearward" in text
    reference = _sim("tripod").peak_torque("femur")[2]
    left = _sim("tripod", com=(0.0, 20.0)).peak_torque("femur")[2]
    near_limit = _sim("tripod", com=(0.0, 135.0)).peak_torque("femur")[2]
    assert f"from {reference:.0%} to {left:.1%}, and at 135 mm it is {near_limit:.0%}" in text


# --------------------------------------------------------------------------------------------
# Electrical pre-flight
# --------------------------------------------------------------------------------------------

NAIVE_FAILS = {
    "logic.voltage", "rail.standing", "rail.continuous", "rail.burst", "rail.startup", "wire.drop",
    "wire.ampacity", "battery.c_rating", "gpio.pin", "gpio.total",
}
NAIVE_WARNS = {"rail.all_stall", "logic.isolation", "main.ampacity", "main.drop", "main.fuse"}


def test_recommended_design_passes_with_only_the_all_stall_warnings() -> None:
    report = hs.preflight(hs.recommended_design())
    assert _counts(report) == (0, 2, 31)
    assert _flagged(report, "WARN") == {
        ("rail.all_stall", "servo_left"),
        ("rail.all_stall", "servo_right"),
    }
    assert not report.failed
    assert 20.0 < report.budget["battery.runtime_min"] < 22.0
    rows = dict(report.budget_rows())
    for side in ("servo_left", "servo_right"):
        assert rows[side] == pytest.approx((0.09, 2.25, 6.30, 17.70, 9.00, 22.50))


def test_naive_design_is_caught() -> None:
    report = hs.preflight(hs.naive_design())
    assert {check for check, _ in _flagged(report, "FAIL")} == NAIVE_FAILS
    assert {check for check, _ in _flagged(report, "WARN")} == NAIVE_WARNS
    assert _counts(report) == (10, 5, 5)
    pin = report.by_check("gpio.pin")[0]
    assert pin.value == pytest.approx(0.300)
    assert "ABSOLUTE MAX" in pin.message
    assert "transistor" in pin.message


def test_single_ten_amp_bec_for_all_eighteen_servos_is_under_rated() -> None:
    base = hs.recommended_design()
    single = hs.Rail("servo_all", "one 6 V 10 A UBEC", 6.0, 10.0, 20.0, hs.LEG_ORDER, 14, 0.30)
    report = hs.preflight(dataclasses.replace(base, rails=(single, base.rails[2])))
    by_check = {f.check: f for f in report.findings if f.subject == "servo_all"}
    assert by_check["rail.continuous"].severity == "FAIL"
    assert by_check["rail.continuous"].value == pytest.approx(18 * 0.70)
    assert by_check["rail.burst"].severity == "FAIL"
    assert by_check["rail.burst"].value == pytest.approx(9 * 2.5 + 9 * 0.9)  # one tripod lifts
    assert "brownout" in by_check["rail.burst"].message
    assert report.failed


def test_under_rated_side_bec_fails_only_that_side() -> None:
    design = _replace_rail(hs.recommended_design(), "servo_left", continuous_a=5.0, burst_a=8.0)
    report = hs.preflight(design)
    for check in ("rail.continuous", "rail.burst", "rail.startup"):
        severities = _severities(report, check)
        assert severities["servo_left"] == "FAIL", check
        assert severities["servo_right"] == "PASS", check
    assert _severities(report, "rail.standing")["servo_left"] == "PASS"


def test_servo_rail_above_the_servo_voltage_window_fails() -> None:
    report = hs.preflight(_replace_rail(hs.recommended_design(), "servo_left", voltage_v=8.4))
    assert _severities(report, "rail.voltage") == {"servo_left": "FAIL", "servo_right": "PASS"}
    assert "never wire direct" in report.by_check("rail.voltage")[0].message


def test_thin_long_servo_harness_fails_drop_and_ampacity() -> None:
    design = _replace_rail(hs.recommended_design(), "servo_left", wire_awg=26, wire_one_way_m=0.5)
    report = hs.preflight(design)
    assert _severities(report, "wire.drop")["servo_left"] == "FAIL"
    assert _severities(report, "wire.ampacity")["servo_left"] == "FAIL"
    assert _severities(report, "wire.drop")["servo_right"] == "PASS"


def test_attaching_every_servo_at_once_fails_the_start_up_check() -> None:
    report = hs.preflight(dataclasses.replace(hs.recommended_design(), startup_group_servos=18))
    startup = {f.subject: f for f in report.by_check("rail.startup")}
    assert startup["servo_left"].severity == "FAIL"
    assert startup["servo_left"].value == pytest.approx(9 * 2.5)


@pytest.mark.parametrize(
    ("fuse", "severity"), [(10.0, "FAIL"), (30.0, "PASS"), (50.0, "FAIL"), (None, "WARN")]
)
def test_main_fuse_window(fuse: float | None, severity: str) -> None:
    report = hs.preflight(dataclasses.replace(hs.recommended_design(), main_fuse_a=fuse))
    assert _severities(report, "main.fuse") == {"main fuse": severity}


def test_every_leg_must_be_on_exactly_one_rail() -> None:
    base = hs.recommended_design()
    cases = (
        (("RF", "RM"), "['RR']"),
        (("RF", "RM", "RR", "LF"), "['LF']"),
        (("RF", "RM", "RR", "XX"), "servo_right:XX"),
    )
    for legs, needle in cases:
        finding = hs.preflight(_replace_rail(base, "servo_right", legs=legs)).by_check(
            "power.coverage"
        )[0]
        assert finding.severity == "FAIL"
        assert needle in finding.message
    assert hs.preflight(base).by_check("power.coverage")[0].severity == "PASS"


@pytest.mark.parametrize(
    ("load", "severity", "absolute_max"),
    [
        (hs.GpioLoad("D9", "25 mA load", current_a=0.025), "FAIL", False),
        (hs.GpioLoad("D9", "19 mA load", current_a=0.019), "PASS", False),
        (hs.GpioLoad("D9", "300 mA LED", current_a=0.300), "FAIL", True),
        (hs.GpioLoad("D9", "red LED, 220 Ohm", 5.0, 2.0, 220.0), "PASS", False),
    ],
)
def test_gpio_pin_current_limits(load: hs.GpioLoad, severity: str, absolute_max: bool) -> None:
    report = hs.preflight(dataclasses.replace(hs.recommended_design(), gpio=(load,)))
    finding = report.by_check("gpio.pin")[0]
    assert finding.severity == severity
    assert ("ABSOLUTE MAX" in finding.message) is absolute_max
    assert finding.value == pytest.approx(load.current())


def test_gpio_package_limit_and_unspecified_loads() -> None:
    loads = tuple(hs.GpioLoad(f"D{pin}", "19 mA", current_a=0.019) for pin in range(2, 13))
    report = hs.preflight(dataclasses.replace(hs.recommended_design(), gpio=loads))
    assert set(_severities(report, "gpio.pin").values()) == {"PASS"}
    assert report.by_check("gpio.total")[0].severity == "FAIL"  # 11 x 19 mA > 200 mA
    assert hs.GpioLoad("D2", "LED", 5.0, 2.0, 220.0).current() == pytest.approx(3.0 / 220.0)
    with pytest.raises(ValueError, match="series_ohm"):
        hs.GpioLoad("D3", "no current or resistor given").current()


@pytest.mark.parametrize("name", sorted(hs.DESIGNS))
def test_design_json_round_trip(name: str) -> None:
    design = hs.DESIGNS[name]()
    assert hs.design_from_dict(json.loads(json.dumps(hs.design_to_dict(design)))) == design


def test_design_loader_rejects_bad_input() -> None:
    data = hs.design_to_dict(hs.recommended_design())
    with pytest.raises(ValueError, match="unknown keys"):
        hs.design_from_dict({**data, "rails_typo": []})
    with pytest.raises(ValueError, match="invalid design"):
        hs.design_from_dict({k: v for k, v in data.items() if k != "rails"})
    with pytest.raises(ValueError, match="invalid design"):
        hs.design_from_dict({**data, "battery": {"cell": 2}})


# --------------------------------------------------------------------------------------------
# SVG
# --------------------------------------------------------------------------------------------


def _support_polygon(root: ET.Element) -> ET.Element:
    return next(el for el in root.iter(f"{SVG}polygon") if el.get("id") == "support-min")


def _texts(root: ET.Element) -> list[str]:
    return ["".join(el.itertext()) for el in root.iter(f"{SVG}text")]


@pytest.mark.parametrize("gait", GAIT_NAMES)
def test_svg_is_valid_xml_with_the_expected_figure(gait: str) -> None:
    svg = _svg(gait)
    assert svg.startswith('<?xml version="1.0" encoding="UTF-8"?>\n')
    root = ET.fromstring(svg.encode("utf-8"))
    assert root.tag == f"{SVG}svg"
    view = re.fullmatch(r"0 0 820 (\d+(?:\.\d+)?)", root.get("viewBox", ""))
    assert view is not None
    assert root.get("width") == "820"
    assert root.get("height") == view.group(1)
    ids = {el.get("id") for el in root.iter() if el.get("id")}
    assert {"plan", "body", "support-min", "margin-chart", "footfall"} <= ids
    assert {f"workspace-{leg}" for leg in hs.LEG_ORDER} <= ids
    report = _sim(gait)
    headline = f"Minimum static stability margin {report.min_margin_mm:.1f} mm"
    assert any(text.startswith(headline) for text in _texts(root))
    support = _support_polygon(root)
    assert len(support.get("points", "").split()) == len(report.min_sample.hull)
    assert support.get("stroke") == "#2f855a"
    assert hs.render_svg(HEX, report) == svg  # deterministic: no timestamps


def test_tripod_svg_support_polygon_is_the_three_grounded_feet() -> None:
    root = ET.fromstring(_svg("tripod").encode("utf-8"))
    assert len(_support_polygon(root).get("points", "").split()) == 3


def test_svg_flags_an_unstable_robot_in_red() -> None:
    hexapod = hs.default_hexapod(com_offset=(0.0, 150.0))
    root = ET.fromstring(hs.render_svg(hexapod, hs.simulate_gait(hexapod, "tripod")).encode())
    assert _support_polygon(root).get("stroke") == "#c53030"
    assert any("not statically stable" in text for text in _texts(root))


_NUMBER = re.compile(r"-?\d+(?:\.\d+)?")


def _svg_signature(svg: str) -> list[tuple[str, str, str, list[float]]]:
    """Every attribute and text of an SVG with its numbers pulled out for a tolerant compare."""
    out = []
    for el in ET.fromstring(svg.encode("utf-8")).iter():
        for key, value in [*sorted(el.attrib.items()), ("#text", (el.text or "").strip())]:
            numbers = [float(v) for v in _NUMBER.findall(value)]
            out.append((el.tag, key, _NUMBER.sub("#", value), numbers))
    return out


@pytest.mark.parametrize("gait", GAIT_NAMES)
def test_committed_docs_svg_matches_the_simulator(gait: str) -> None:
    committed = _svg_signature((DOCS_DIR / f"hexapod-{gait}.svg").read_text(encoding="utf-8"))
    fresh = _svg_signature(_svg(gait))
    assert len(committed) == len(fresh), REGENERATE
    for (tag_a, key_a, shape_a, nums_a), (tag_b, key_b, shape_b, nums_b) in zip(
        committed, fresh, strict=True
    ):
        assert (tag_a, key_a, shape_a) == (tag_b, key_b, shape_b), REGENERATE
        assert len(nums_a) == len(nums_b), REGENERATE
        assert all(abs(a - b) <= 0.11 for a, b in zip(nums_a, nums_b, strict=True)), REGENERATE


# --------------------------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------------------------


def test_cli_runs_standalone_and_writes_a_valid_svg(tmp_path: Path) -> None:
    out = tmp_path / "tripod.svg"
    proc = subprocess.run(
        [sys.executable, str(TOOL), "--gait", "tripod", "--svg", str(out)],
        capture_output=True,
        text=True,
        check=False,
        timeout=120,
    )
    assert proc.returncode == 0, proc.stderr
    assert "min margin 67.8 mm at phi=0.000" in proc.stdout
    assert ET.parse(out).getroot().tag == f"{SVG}svg"


@pytest.mark.parametrize(
    ("argv", "code", "needles"),
    [
        (["--preflight", "--design", "naive"], 1,
         ["FAIL  gpio.pin", "Result: 10 FAIL, 5 WARN, 5 PASS"]),
        (["--preflight"], 0, ["Result: 0 FAIL, 2 WARN, 31 PASS"]),
        (["--ik", "LF", "500", "160", "-90"], 1,
         ["REJECTED (UnreachableError)", "beyond max reach"]),
        (["--ik", "lf", "200", "160", "-90"], 0,
         ["LF -> coxa 0.000 deg, femur 23.675 deg, tibia -120.433 deg"]),
        (["--ik", "LM", "0", "80", "-90"], 1, ["REJECTED (SingularityError)"]),
        (["--gait", "tripod"], 0, ["min margin 67.8 mm at phi=0.000 (grounded LM, RF, RR)"]),
        (["--gait", "tripod", "--com", "0", "150"], 1, ["required > 0 mm -> FAIL"]),
        (["--gait", "tripod", "--min-margin", "70"], 1, ["required > 70 mm -> FAIL"]),
        (["--gait", "tripod", "--mass", "4.0"], 1, ["warn at 50% -> FAIL"]),
    ],
)
def test_cli_exit_codes_and_output(
    argv: list[str], code: int, needles: list[str], capsys: pytest.CaptureFixture[str]
) -> None:
    assert hs.main(argv) == code
    out = capsys.readouterr().out
    for needle in needles:
        assert needle in out


@pytest.mark.parametrize(
    "argv",
    [["--ik", "XX", "1", "2", "3"], ["--steps", "0"], ["--gait", "gallop"], ["--design-file"]],
)
def test_cli_rejects_bad_arguments(argv: list[str], tmp_path: Path) -> None:
    if argv == ["--design-file"]:
        argv = ["--preflight", "--design-file", str(tmp_path / "missing.json")]
    with pytest.raises(SystemExit) as exc:
        hs.main(argv)
    assert exc.value.code == 2


def test_cli_json_report(capsys: pytest.CaptureFixture[str]) -> None:
    assert hs.main(["--gait", "all", "--preflight", "--json"]) == 0
    payload = json.loads(capsys.readouterr().out)
    assert set(payload["gaits"]) == set(hs.GAITS)
    assert payload["preflight"]["counts"] == {"FAIL": 0, "WARN": 2, "PASS": 31}
    tripod = payload["gaits"]["tripod"]
    assert tripod["min_margin_contacts"] == ["LM", "RF", "RR"]
    assert tripod["torque_status"] == "WARN"
    assert tripod["passed"] is True
    assert len(tripod["samples"]) == hs.DEFAULT_STEPS


def test_cli_dumped_design_reloads(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    assert hs.main(["--dump-design", "--design", "naive"]) == 0
    path = tmp_path / "naive.json"
    path.write_text(capsys.readouterr().out, encoding="utf-8")
    assert hs.main(["--preflight", "--design-file", str(path)]) == 1
    assert "Result: 10 FAIL, 5 WARN, 5 PASS" in capsys.readouterr().out


# --------------------------------------------------------------------------------------------
# Guide numbers against the simulator
# --------------------------------------------------------------------------------------------


def test_guide_gait_table_matches_the_simulator() -> None:
    rows = {cells[0]: cells for cells in _table("| Gait | Duty factor |")}
    assert set(rows) == set(hs.GAITS)
    for name, gait in hs.GAITS.items():
        report = _sim(name)
        beta = gait.duty_factor
        _, duty, feet, min_margin, mean_margin, femur, status, speed = rows[name]
        assert duty == f"{float(beta):.3f}"
        assert int(feet) == 6 * beta
        assert _close(min_margin, [report.min_margin_mm], 0.05), name
        assert _close(mean_margin, [report.mean_margin_mm], 0.05), name
        assert _close(femur, [100.0 * report.peak_torque("femur")[2]], 0.5), name
        assert status == report.torque_status()
        assert speed == f"{float(Fraction(1, 2) / beta):.2f}"


def test_guide_gait_summary_sentences() -> None:
    reports = [_sim(g) for g in hs.GAITS]
    text = _guide_flat()
    assert all(r.targets_solved == 6 * r.steps == 720 for r in reports)
    assert "All 720 foot targets solve in each gait" in text
    assert max(r.max_roundtrip_error_mm for r in reports) < 1e-12
    clearance = min(r.min_joint_margin_deg for r in reports)
    assert f"no joint comes closer than {clearance:.1f}{DEG} to its limit" in text
    tibia = max(r.peak_torque("tibia")[2] for r in reports)
    assert f"at or below {tibia:.0%} in every gait" in text


SENSITIVITY: dict[str, list[dict[str, Any]]] = {
    "Reference": [{}],
    "Neutral radius 100 mm": [{"neutral_radius": 100.0}],
    "Neutral radius 90 mm": [{"neutral_radius": 90.0}],
    "Mass 1.8 kg": [{"mass": 1.8}],
    "Mass 2.3 kg": [{"mass": 2.3}],
    "Mass 2.3 kg, wave / ripple": [{"mass": 2.3, "gait": "wave"}, {"mass": 2.3, "gait": "ripple"}],
    "Stance height 80 / 100 mm": [{"stance_height": 80.0}, {"stance_height": 100.0}],
    "Stride 100 mm": [{"stride": 100.0}],
    "Stride 140 mm": [{"stride": 140.0}],
    "CoM 20 mm forward / back": [{"com": (20.0, 0.0)}, {"com": (-20.0, 0.0)}],
    "CoM 20 mm left": [{"com": (0.0, 20.0)}],
}


def test_guide_sensitivity_table_matches_the_simulator() -> None:
    rows = {cells[0]: cells[1:] for cells in _table("| Change | Min margin (mm) |")}
    assert set(rows) == set(SENSITIVITY) | {"Stride 160 mm"}
    for label, variants in SENSITIVITY.items():
        reports = [_sim(**kwargs) for kwargs in variants]
        margin, femur, status, clearance = rows[label]
        assert _close(margin, [r.min_margin_mm for r in reports], 0.05), label
        assert _close(femur, [100.0 * r.peak_torque("femur")[2] for r in reports], 0.5), label
        assert _expand(status, len(reports)) == [r.torque_status() for r in reports], label
        assert _close(clearance, [r.min_joint_margin_deg for r in reports], 0.05), label


def _guide_xy(point: hs.Vec3) -> str:
    def fmt(value: float) -> str:
        return f"{value:.1f}".removesuffix(".0").replace("-", MINUS)

    return f"({fmt(point.x)}, {fmt(point.y)})"


def test_guide_tripod_hand_check() -> None:
    report = _sim("tripod")
    sample = report.samples[0]
    assert sample.contacts == ("LM", "RF", "RR")
    feet = {name: _guide_xy(sample.feet[name]) for name in sample.contacts}
    weight = HEX.weight_n
    load = sample.loads_n["LM"]
    torque = sample.femur_torque_nm["LM"]
    arm_mm = torque / load * 1000.0
    text = _guide_flat()
    assert f"LM {feet['LM']}, RF {feet['RF']} and RR {feet['RR']} mm" in text
    assert f"{report.min_margin_mm:.2f} mm from the LM-RR edge" in text
    assert (
        f"= {load / weight:.1%} of the {weight:.1f} N weight, {load:.2f} N, "
        f"on a {arm_mm:.1f} mm femur lever arm: {torque:.3f} N"
    ) in text
    assert f"or {torque / hs.MG996R.stall_torque_nm:.1%} of stall" in text


def test_guide_stronger_servo_option() -> None:
    torque = _sim("tripod").peak_torque("femur")[0]
    stronger = 20.0 * hs.KGF_CM_TO_NM
    text = _guide_flat()
    assert f"~{torque / stronger:.0%} ({torque:.2f} N" in text
    assert f"{stronger:.2f} N" in text


def test_guide_budget_table_matches_the_preflight() -> None:
    rows = dict(hs.preflight(hs.recommended_design()).budget_rows())
    table = _table("| Rail | Idle |")
    assert len(table) == len(rows)
    for cells in table:
        subject = cells[0].split()[0].rstrip(",").lower()
        assert _close(" / ".join(cells[1:]), list(rows[subject]), 0.005), subject


def test_guide_preflight_comparison_matches_the_simulator() -> None:
    text = _guide_flat()
    naive = hs.preflight(hs.naive_design())
    recommended = hs.preflight(hs.recommended_design())
    for report in (naive, recommended):
        fail, warn, passed = _counts(report)
        assert f"**{fail} FAIL, {warn} WARN, {passed} PASS**" in text
        assert f"~{report.budget['battery.runtime_min']:.0f} min walking" in text
    nb, rb = naive.budget, recommended.budget
    assert (
        f"standing {nb['servo_all.standing_a']:.2f} A, walking {nb['servo_all.continuous_a']:.2f} "
        f"A, burst {nb['servo_all.burst_a']:.2f} A, start-up {nb['servo_all.startup_a']:.2f} A"
    ) in text
    assert (
        f"walking {rb['servo_left.continuous_a']:.2f} A, burst {rb['servo_left.burst_a']:.2f} A, "
        f"start-up {rb['servo_left.startup_a']:.2f} A"
    ) in text
    for report, rail in ((naive, "servo_all"), (recommended, "servo_left")):
        drop = next(f for f in report.by_check("wire.drop") if f.subject == rail).value
        assert drop is not None
        assert f"{drop:.3f} V drop ({drop / 6.0:.1%}), {6.0 - drop:.2f} V at the servos" in text
    c_naive = naive.by_check("battery.c_rating")[0]
    c_rec = recommended.by_check("battery.c_rating")[0]
    assert f"{c_naive.value:.1f} A peak against {c_naive.limit:.1f} A derated" in text
    assert f"{c_rec.value:.1f} A against {c_rec.limit:g} A derated" in text
    main_naive = naive.by_check("main.ampacity")[0]
    main_rec = recommended.by_check("main.ampacity")[0]
    assert f"{main_naive.limit:g} A rating against {c_naive.value:.1f} A peak" in text
    assert f"PASS: {main_rec.limit:g} A rating" in text
    fuse_floor = hs.FUSE_HEADROOM * rb["battery.continuous_a"]
    assert f"between {fuse_floor:.1f} A and {main_rec.limit:g} A" in text
    pin = naive.by_check("gpio.pin")[0]
    mcu = hs.Mcu()
    assert pin.value is not None
    assert (
        f"{pin.value * 1000:.0f} mA against {mcu.pin_recommended_a * 1000:g} mA "
        f"({mcu.pin_abs_max_a * 1000:g} mA absolute max); package "
        f"{nb['gpio.total_a'] * 1000:.0f} mA against {mcu.package_max_a * 1000:g} mA"
    ) in text
    led, buzzer = (f.value * 1000 for f in recommended.by_check("gpio.pin") if f.value)
    assert f"{led:.1f} + {buzzer:.1f} = {led + buzzer:.1f} mA" in text


def test_guide_all_stall_paragraph() -> None:
    design = hs.recommended_design()
    budget = hs.preflight(design).budget
    left, right, logic = design.rails
    eff_v = design.regulator_efficiency * design.battery.nominal_v
    one_side = (
        left.voltage_v * budget["servo_left.all_stall_a"]
        + right.voltage_v * budget["servo_right.continuous_a"]
        + logic.voltage_v * budget["logic_5v.continuous_a"]
    ) / eff_v
    both = budget["battery.all_stall_a"]
    fuse = design.main_fuse_a
    assert fuse is not None
    text = _guide_flat()
    assert (
        f"draws {budget['servo_left.all_stall_a']:.1f} A against its UBEC's "
        f"{left.burst_a:g} A burst rating"
    ) in text
    assert f"the pack supplies about {one_side:.0f} A, under the {fuse:g} A fuse" in text
    assert f"about {both:.1f} A from the pack, {both / fuse:.0%} of the fuse rating" in text


@pytest.mark.parametrize(
    "phrase",
    [
        "nothing in this folder has been purchased, printed, assembled, powered or measured",
        "no benchtwin session has been run",
        "benchtwin does not model feetech serial-bus servos",
        "has not been installed or benchmarked",
        "not open source yet and not for sale",
        "whisper hears, gemma thinks and sees, xtts speaks",
        "no cloud, no subscription",
        "rtx 3060 12 gb",
        "24 gib unified memory",
        "builds/rocky-desk/",
        "cgi showcase",
        "not a follow-along",
    ],
)
def test_guide_states_what_is_and_is_not_real(phrase: str) -> None:
    assert phrase in _guide_flat().lower()


def test_guide_relative_links_resolve() -> None:
    targets = re.findall(r"\]\(([^)\s]+)\)", _guide())
    local = [t for t in targets if not t.startswith(("http://", "https://", "#", "mailto:"))]
    assert local
    for target in local:
        assert (BUILD_DIR / target.split("#")[0]).exists(), target


def test_guide_mermaid_blocks_are_flowcharts() -> None:
    blocks = re.findall(r"```mermaid\n(.*?)```", _guide(), flags=re.DOTALL)
    assert len(blocks) == 3
    for block in blocks:
        assert block.startswith("flowchart ")
        assert block.count('["') == block.count('"]')


def test_guide_bom_references_exist() -> None:
    cited = set(re.findall(r"HEX-[A-Z]{3}-\d{2}", _guide()))
    assert cited
    assert cited <= {row["id"] for row in _bom_rows()}


# --------------------------------------------------------------------------------------------
# BOM
# --------------------------------------------------------------------------------------------

PRICE = re.compile(r"\d+\.\d{2}")


def test_bom_header_and_csv_shape() -> None:
    text = BOM_PATH.read_text(encoding="utf-8")
    assert text.splitlines()[0] == ",".join(BOM_HEADER)
    assert text.endswith("\n")
    assert not text.endswith("\n\n")
    rows = list(csv.reader(io.StringIO(text, newline=""), strict=True))
    assert rows[0] == BOM_HEADER
    assert all(len(row) == len(BOM_HEADER) for row in rows)
    assert len(rows) == 27


def test_bom_line_totals_are_exact() -> None:
    for row in _bom_rows():
        assert PRICE.fullmatch(row["unit_usd"]), row["id"]
        assert PRICE.fullmatch(row["line_usd"]), row["id"]
        exact = (Decimal(row["qty"]) * Decimal(row["unit_usd"])).quantize(Decimal("0.01"))
        assert Decimal(row["line_usd"]) == exact, row["id"]
        floated = round(float(row["qty"]) * float(row["unit_usd"]), 2)
        assert f"{floated:.2f}" == row["line_usd"], row["id"]


def test_bom_status_and_carry_over_rules() -> None:
    rows = _bom_rows()
    assert Counter(row["status"] for row in rows) == {"not_ordered": 25, "reused_from_so101": 1}
    for row in rows:
        if row["status"] == "reused_from_so101":
            assert row["unit_usd"] == row["line_usd"] == "0.00"
            assert "so101" in row["shared_with"].split(";")
        else:
            assert Decimal(row["unit_usd"]) > 0


def test_bom_fields_are_well_formed() -> None:
    rows = _bom_rows()
    ids = [row["id"] for row in rows]
    assert len(ids) == len(set(ids))
    for row in rows:
        assert re.fullmatch(r"HEX-[A-Z]{3}-\d{2}", row["id"])
        assert row["category"] == row["category"].lower() != ""
        for key in ("item", "part_number", "vendor"):
            assert row[key].strip(), (row["id"], key)
        assert row["url"].startswith("https://")
        assert row["lead_time_days"].isdigit()
        assert row["qty"].isdigit()
        assert int(row["qty"]) > 0
        assert re.fullmatch(r"([a-z0-9]+(;[a-z0-9]+)*)?", row["shared_with"])


def _bom_item(pattern: str) -> dict[str, str]:
    matches = [row for row in _bom_rows() if re.search(pattern, row["item"])]
    assert matches, pattern
    return matches[0]


def test_bom_covers_the_reference_build() -> None:
    assert _bom_item(r"^MG996R Metal-Gear Servo")["qty"] == "18"
    assert _bom_item(r"PCA9685")["qty"] == "2"
    assert _bom_item(r"^Arduino Uno")["qty"] == "1"
    assert _bom_item(r"^6 V High-Current Switching UBEC")["qty"] == "2"
    for pattern in (
        r"^5 V 3 A UBEC", r"^2S 7\.4 V 5000 mAh LiPo", r"^12 AWG Silicone", r"^14 AWG Silicone",
        r"30 A ATC Fuses", r"^PETG Filament", r"^M3 Socket-Head", r"^623ZZ",
    ):
        _bom_item(pattern)


def test_bom_trap_warnings_cover_the_known_hexapod_traps() -> None:
    traps = {row["id"]: row["trap_warning"].lower() for row in _bom_rows()}
    assert "clone" in traps["HEX-ACT-01"]
    assert "strip" in traps["HEX-ACT-01"]
    for word in ("stall", "single", "brown", "45 a"):
        assert word in traps["HEX-PWR-01"], word
    assert "8.4 v" in traps["HEX-PWR-03"]
    assert "absolute max" in traps["HEX-ELC-02"]


def test_bom_total_and_guide_summary_agree() -> None:
    rows = _bom_rows()
    total = sum((Decimal(row["line_usd"]) for row in rows), Decimal(0))
    assert total == Decimal("534.28")
    text = _guide_flat()
    assert f"**BOM total (estimate, not ordered): ${total}**" in text
    assert f"{len(rows)} lines, ${total} estimated" in text
    by_category: dict[str, tuple[int, Decimal]] = {}
    for row in rows:
        count, subtotal = by_category.get(row["category"], (0, Decimal(0)))
        by_category[row["category"]] = (count + 1, subtotal + Decimal(row["line_usd"]))
    table = {
        cells[0]: (int(cells[1]), Decimal(cells[2].lstrip("$")))
        for cells in _table("| Category | Lines |")
    }
    assert table == by_category
    to_buy = sum(row["status"] == "not_ordered" for row in rows)
    assert f"{to_buy} lines to buy plus one $0.00 carry-over" in text


# --------------------------------------------------------------------------------------------
# Hygiene
# --------------------------------------------------------------------------------------------


def test_no_personal_paths_in_build_files() -> None:
    needles = ("/" + "Users" + "/", "/" + "home" + "/")
    checked = 0
    for path in sorted(BUILD_DIR.rglob("*")):
        if "__pycache__" in path.parts or path.suffix not in {".py", ".md", ".csv", ".svg"}:
            continue
        text = path.read_text(encoding="utf-8")
        for needle in needles:
            assert needle not in text, f"{path.relative_to(BUILD_DIR)} contains {needle}"
        checked += 1
    assert checked >= 9


def test_simulator_imports_only_the_standard_library() -> None:
    modules: set[str] = set()
    for node in ast.walk(ast.parse(TOOL.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            modules |= {alias.name.split(".")[0] for alias in node.names}
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            modules.add(node.module.split(".")[0])
    assert modules
    assert modules <= set(sys.stdlib_module_names) | {"__future__"}


def test_r3_duplicate_rails_boundaries_logic_safety_cli_and_mutations(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # NEON-1 / RB-OPUS-11: duplicate rail names and reserved 'battery' name rejected in API & CLI
    base = hs.recommended_design()
    dup_rails = (
        hs.Rail("servo_bus", "UBEC 1", 6.0, 10.0, 20.0, ("LF", "LM", "LR", "RF", "RM"), 14, 0.30),
        hs.Rail("Servo_Bus", "UBEC 2", 6.0, 10.0, 20.0, ("RR",), 14, 0.30),
        base.rails[2],
    )
    with pytest.raises(ValueError, match="duplicate"):
        dataclasses.replace(base, rails=dup_rails)
    with pytest.raises(ValueError, match="battery"):
        dataclasses.replace(
            base,
            rails=(dataclasses.replace(base.rails[0], name="battery"), base.rails[1], base.rails[2]),
        )
    dup_json = hs.design_to_dict(base)
    dup_json["rails"][1]["name"] = dup_json["rails"][0]["name"]
    dup_path = tmp_path / "dup.json"
    dup_path.write_text(json.dumps(dup_json), encoding="utf-8")
    with pytest.raises(SystemExit) as exc:
        hs.main(["--preflight", "--design-file", str(dup_path)])
    assert exc.value.code == 2

    # RB-OPUS-12: exact contact-event limits make min_margin invariant to --steps and symmetric
    margins_by_steps = [
        hs.simulate_gait(hs.default_hexapod(com_offset=(20.0, 0.0)), "tripod", steps=s).min_margin_mm
        for s in (1, 2, 12, 120)
    ]
    assert all(m == pytest.approx(margins_by_steps[0], abs=1e-9) for m in margins_by_steps)
    rear_margin = hs.simulate_gait(hs.default_hexapod(com_offset=(-20.0, 0.0)), "tripod", steps=120).min_margin_mm
    assert margins_by_steps[0] == pytest.approx(rear_margin, abs=1e-9)
    assert not hs.simulate_gait(hs.default_hexapod(com_offset=(85.0, 0.0)), "tripod", steps=2).stability_ok()
    assert not hs.simulate_gait(hs.default_hexapod(com_offset=(78.9, 0.0)), "tripod", steps=120).stability_ok()

    # RB-OPUS-13 / RB-OPUS-16 / CARBON-6: negative --min-margin exits 2; stability_ok strict '>' & rejects bool
    with pytest.raises(SystemExit) as exc:
        hs.main(["--gait", "tripod", "--min-margin", "-10"])
    assert exc.value.code == 2
    tip_rep = hs.simulate_gait(hs.default_hexapod(com_offset=(0.0, 140.0)), "tripod", steps=24)
    assert tip_rep.min_margin_mm < 0.0
    assert not tip_rep.stability_ok(-10.0)
    ref_rep = _sim("tripod")
    assert not ref_rep.stability_ok(ref_rep.min_margin_mm)  # strict '>' kills '>=' mutant (RB-OPUS-16)
    with pytest.raises(TypeError):
        ref_rep.stability_ok(True)  # type: ignore[arg-type]

    # RB-OPUS-14 / RB-OPUS-16 / RB-OPUS-22: logic rail voltage, missing logic rail, 1S headroom FAIL, 6S max_input_v FAIL, 4V under-voltage
    rep_12v_logic = hs.preflight(_replace_rail(base, "logic_5v", voltage_v=12.0, max_input_v=None))
    assert _severities(rep_12v_logic, "logic.voltage")["logic_5v"] == "FAIL"
    rep_no_logic = hs.preflight(dataclasses.replace(base, rails=(base.rails[0], base.rails[1])))
    assert rep_no_logic.by_check("logic.rail")[0].severity == "FAIL"
    rep_1s = hs.preflight(dataclasses.replace(base, battery=hs.Battery(cells=1)))
    assert rep_1s.by_check("battery.headroom")[0].severity == "FAIL"
    rep_low_cutoff = hs.preflight(
        dataclasses.replace(base, battery=hs.Battery(cells=2, loaded_cutoff_cell_v=3.0))
    )
    assert rep_low_cutoff.by_check("battery.headroom")[0].severity == "WARN"
    rep_6s = hs.preflight(dataclasses.replace(base, battery=hs.Battery(cells=6)))
    assert all(f.severity == "FAIL" for f in rep_6s.by_check("rail.input_voltage"))
    rep_4v = hs.preflight(_replace_rail(base, "servo_left", voltage_v=4.0))
    v_finding = next(f for f in rep_4v.by_check("rail.voltage") if f.subject == "servo_left")
    assert v_finding.severity == "FAIL"
    assert "below minimum servo voltage" in v_finding.message
    assert "8.4 V" not in v_finding.message
    # Torque FAIL at >=90% stall (RB-OPUS-22)
    assert _sim("tripod", com=(0.0, 135.0)).torque_status() == "FAIL"

    # NEON-8 / RB-OPUS-14 / CARBON-6 / RB-OPUS-22: monotonicity & public helper guards
    with pytest.raises(ValueError):
        hs.Rail("r", "src", 6.0, continuous_a=10.0, burst_a=5.0)
    with pytest.raises(ValueError):
        hs.Battery(nominal_cell_v=9.0, full_cell_v=3.0, loaded_cutoff_cell_v=9.0)
    with pytest.raises(ValueError):
        hs.ServoModel(run_avg_a=0.5, run_peak_a=0.1, stall_a=0.1)
    with pytest.raises(ValueError):
        hs.Mcu(pin_recommended_a=0.05, pin_abs_max_a=0.02, package_max_a=0.2)
    with pytest.raises(ValueError):
        hs.GpioLoad("D2", "led", current_a=0.005, series_ohm=-10.0)
    with pytest.raises(TypeError):
        hs.default_hexapod(com_offset=("1", "2"))  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        hs.JointAngles.from_degrees(math.nan, 0.0, -90.0)
    with pytest.raises(ValueError):
        hs.forward_kinematics(HEX.legs[0], hs.JointAngles(math.nan, 0.0, -1.0))
    with pytest.raises(ValueError):
        hs.foot_targets(HEX, hs.GAITS["tripod"], 0.0, stride_mm=math.nan)
    with pytest.raises(TypeError):
        hs.stability_margin([(True, 0), (100, 0), (50, 100)], (50, 20))  # type: ignore[list-item]
    with pytest.raises(TypeError):
        hs.leg_phase(hs.GAITS["tripod"], "LF", True)
    with pytest.raises(ValueError, match="empty"):
        hs.preflight(base, gaits=[])

    # RB-OPUS-15 / RB-OPUS-16: CLI exits 2 on directory --svg with --gait all, 1e999 in mcu.name, NaN in string field, deep JSON
    assert hs.main(["--gait", "all", "--svg", str(tmp_path)]) == 2
    for idx, raw_text in enumerate(
        (
            json.dumps(hs.design_to_dict(base)).replace(
                '"ATmega328P (Arduino Uno R3 / Nano)"', "1e999", 1
            ),
            json.dumps(hs.design_to_dict(base)).replace('"recommended"', "NaN", 1),
            "[" * 20000 + "]" * 20000,
        )
    ):
        p = tmp_path / f"malformed_{idx}.json"
        p.write_text(raw_text, encoding="utf-8")
        with pytest.raises(SystemExit) as exc:
            hs.main(["--preflight", "--design-file", str(p), "--json"])
        assert exc.value.code == 2, idx
    capsys.readouterr()


def test_r4_boundary_ik_failures_joint_ranges_and_steps_invariance() -> None:
    # R3-NEON-1 / RB-OPUS-R3-2: contact-event IK failures must not be discarded regardless of --steps
    for gait in ("wave", "ripple"):
        for steps in (1, 5, 7, 10, 11, 20, 64, 120):
            rep = hs.simulate_gait(HEX, gait, steps=steps, stride_mm=160.0)
            assert not rep.passed(), (gait, steps)
            assert not rep.stability_ok(), (gait, steps)
            assert len(rep.failures) > 0, (gait, steps)

    # Wave/ripple at 156 mm (just past ~155.6 mm corner coxa limit) must fail at coarse steps too
    rep_156 = hs.simulate_gait(HEX, "wave", steps=10, stride_mm=156.0, lift_mm=30.0)
    assert rep_156.passed() is False
    assert len(rep_156.failures) > 0

    # Property: passed() is invariant across steps=1..120 for genuinely reachable (150 mm) and unreachable (157 mm)
    for gait in ("wave", "ripple", "tripod"):
        for stride, expected in ((150.0, True), (157.0, False)):
            results = {
                hs.simulate_gait(HEX, gait, steps=s, stride_mm=stride).passed()
                for s in range(1, 121)
            }
            assert results == {expected}, (gait, stride, results)

    # joint_ranges_deg() must include boundary_samples extrema (not miss peak coxa at non-dividing steps)
    rep_154 = hs.simulate_gait(HEX, "wave", steps=11, stride_mm=154.0)
    coxa_lo, coxa_hi = rep_154.joint_ranges_deg()["coxa"]
    assert coxa_lo < -44.0
    assert coxa_hi > 44.0


def test_r4_logic_rail_wire_drop_brownout_fails_preflight() -> None:
    # R3-NEON-2: logic rail dropping below LOGIC_MIN_V (4.5 V) at load must FAIL wire.drop
    base = hs.recommended_design()
    design = _replace_rail(base, "logic_5v", voltage_v=4.55, wire_awg=26, wire_one_way_m=1.5)
    report = hs.preflight(design)
    assert report.failed
    drop = next(f for f in report.by_check("wire.drop") if f.subject == "logic_5v")
    assert drop.severity == "FAIL"
    assert "4.49 V at the load" in drop.message
    assert "brownout" in drop.message.lower()


def test_r4_oversized_design_and_huge_stride_svg_exit_2_without_traceback(
    tmp_path: Path,
) -> None:
    # RB-OPUS-R3-4: 401-digit voltage_v, 401-digit battery cells, and --stride 1e20 --svg must exit 2
    base = hs.design_to_dict(hs.recommended_design())
    big_int = "9" * 401

    big_v_path = tmp_path / "bigv.json"
    big_v_text = json.dumps(base).replace('"voltage_v": 6.0', f'"voltage_v": {big_int}', 1)
    big_v_path.write_text(big_v_text, encoding="utf-8")

    big_cells_path = tmp_path / "bigcells.json"
    big_cells_text = json.dumps(base).replace('"cells": 2', f'"cells": {big_int}', 1)
    big_cells_path.write_text(big_cells_text, encoding="utf-8")

    svg_out = tmp_path / "huge.svg"
    for argv in (
        ["--preflight", "--design-file", str(big_v_path)],
        ["--preflight", "--design-file", str(big_cells_path)],
        ["--stride", "1e20", "--svg", str(svg_out)],
    ):
        proc = subprocess.run(
            [sys.executable, str(TOOL), *argv],
            capture_output=True,
            text=True,
            check=False,
            timeout=60,
        )
        assert proc.returncode == 2, (argv, proc.returncode, proc.stderr)
        assert "Traceback" not in proc.stderr, (argv, proc.stderr)

    # Physical battery cells bound in API
    with pytest.raises(ValueError, match="cells"):
        hs.Battery(cells=100)


def test_r4_svg_min_margin_label_stays_inside_canvas_at_phase_one() -> None:
    # R3-NEON-9: when best.phase == 1.0, label must anchor left (text-anchor="end", x < 800)
    hexapod = hs.default_hexapod(com_offset=(30.0, -20.0))
    report = hs.simulate_gait(hexapod, "tripod", stride_mm=80.0)
    assert report.min_sample.phase == pytest.approx(1.0)
    svg = hs.render_svg(hexapod, report)
    root = ET.fromstring(svg.encode("utf-8"))
    width = float(root.get("width", "0"))
    label = next(
        el for el in root.iter(f"{SVG}text") if (el.text or "").startswith("min ")
    )
    assert label.get("text-anchor") == "end"
    assert float(label.get("x", "9999")) < width - 20.0


def test_r4_carbon_svg_status_color_and_nominal_headroom_fail(tmp_path: Path) -> None:
    # CARBON-R3-2: render_svg must reflect report.passed(required_margin_mm) (margin & torque failures -> red)
    hexapod = hs.default_hexapod()
    rep = hs.simulate_gait(hexapod, "tripod")
    assert rep.passed(0.0)
    assert hs._OK in hs.render_svg(hexapod, rep, required_margin_mm=0.0)
    assert not rep.passed(999.0)
    svg_fail_margin = hs.render_svg(hexapod, rep, required_margin_mm=999.0)
    assert hs._BAD in svg_fail_margin and hs._OK not in svg_fail_margin
    svg_out = tmp_path / "fail_margin.svg"
    assert hs.main(["--gait", "tripod", "--min-margin", "999", "--svg", str(svg_out)]) == 1
    assert hs._BAD in svg_out.read_text(encoding="utf-8")

    torque_fail = _sim("tripod", com=(0.0, 135.0))
    assert torque_fail.stability_ok() and torque_fail.torque_status() == "FAIL"
    svg_torque = hs.render_svg(hs.default_hexapod(com_offset=(0.0, 135.0)), torque_fail)
    assert hs._BAD in svg_torque and hs._OK not in svg_torque

    # CARBON-R3-5: nominal pack voltage below (rail + regulator_dropout_v) must FAIL (not WARN)
    base = hs.recommended_design()
    rep_nom_drop = hs.preflight(dataclasses.replace(base, regulator_dropout_v=1.5))
    hdr = rep_nom_drop.by_check("battery.headroom")[0]
    assert hdr.severity == "FAIL"
    assert "nominal pack" in hdr.message


def test_r5_svg_boundary_samples_verdict_text_and_worst_contact_state(tmp_path: Path) -> None:
    # RB-R4-NEON-1: render_svg must enclose boundary_samples in y-axis, polyline, and _worst_per_contact_state
    for com_x, steps in ((78.9, 120), (78.9, 5), (90.0, 5)):
        hexapod = hs.default_hexapod(com_offset=(com_x, 0.0))
        rep = hs.simulate_gait(hexapod, "tripod", steps=steps)
        assert rep.min_margin_mm < 0.0
        # _worst_per_contact_state must report the true negative boundary minimum
        worst_states = hs._worst_per_contact_state(rep)
        assert min(s.margin_mm for s in worst_states) == pytest.approx(rep.min_margin_mm, abs=1e-9)

        svg = hs.render_svg(hexapod, rep)
        root = ET.fromstring(svg.encode("utf-8"))
        chart = next(el for el in root.iter(f"{SVG}g") if el.get("id") == "margin-chart")
        frame = next(el for el in chart.findall(f"{SVG}rect"))
        y0 = float(frame.get("y", "0"))
        y1 = y0 + float(frame.get("height", "0"))
        dot = next(el for el in chart.findall(f"{SVG}circle"))
        cy = float(dot.get("cy", "-1"))
        assert y0 - 1e-6 <= cy <= y1 + 1e-6, (com_x, steps, y0, cy, y1)
        # Red zero-line must be present whenever min_margin < 0
        red_lines = [
            el for el in chart.findall(f"{SVG}line") if el.get("stroke") == hs._BAD
        ]
        assert len(red_lines) == 1, (com_x, steps)

    # RB-OPUS-R4-5: SVG verdict text must report the actual failure cause (margin / torque / IK / CoM)
    svg_out = tmp_path / "margin_999.svg"
    assert hs.main(["--gait", "tripod", "--min-margin", "999", "--svg", str(svg_out)]) == 1
    margin_svg = svg_out.read_text(encoding="utf-8")
    assert "does not exceed required" in margin_svg
    assert "leaves the support polygon" not in margin_svg

    torque_hex = hs.default_hexapod(com_offset=(0.0, 135.0))
    torque_rep = hs.simulate_gait(torque_hex, "tripod")
    assert torque_rep.stability_ok() and torque_rep.torque_status() == "FAIL"
    torque_svg = hs.render_svg(torque_hex, torque_rep)
    assert "servo torque over limit" in torque_svg
    assert "leaves the support polygon" not in torque_svg


def test_r5_high_lift_reachability_steps_invariance_and_r4_8_mutants() -> None:
    # RB-OPUS-R4-4: high-lift (60 mm) reachability must FAIL consistently across coarse and fine --steps
    for gait in ("wave", "tripod", "ripple"):
        for steps in (1, 8, 24, 120):
            rep = hs.simulate_gait(HEX, gait, steps=steps, lift_mm=60.0)
            assert not rep.passed(), (gait, steps)
            assert len(rep.failures) > 0, (gait, steps)

    # RB-OPUS-R4-8 HEX-a & HEX-b: pin event/checkpoint min_joint_margin_deg, max_err, and targets_total
    rep_wave_120 = hs.simulate_gait(HEX, "wave", steps=120)
    rep_wave_1 = hs.simulate_gait(HEX, "wave", steps=1)
    assert rep_wave_1.min_joint_margin_deg == pytest.approx(
        rep_wave_120.min_joint_margin_deg, abs=1e-6
    )
    assert rep_wave_1.total_targets > 6
    assert rep_wave_1.targets_solved == rep_wave_1.total_targets

    # Tight stride near coxa limit at steps=1: event contact phase has much tighter margin than phi=0
    rep_154_1 = hs.simulate_gait(HEX, "wave", steps=1, stride_mm=154.0, heading_deg=25.0)
    rep_154_120 = hs.simulate_gait(HEX, "wave", steps=120, stride_mm=154.0, heading_deg=25.0)
    assert rep_154_1.min_joint_margin_deg == pytest.approx(
        rep_154_120.min_joint_margin_deg, abs=1e-6
    )


def test_r5_wire_drop_startup_surge_ground_workspace_and_steps_cap() -> None:
    # RB-OPUS-R4-6: wire.drop must check BOTH burst AND power-up startup surge
    base = hs.recommended_design()
    surge_rail = hs.Rail(
        "servo_left",
        "25A 5V UBEC",
        voltage_v=5.0,
        continuous_a=15.0,
        burst_a=25.0,
        legs=("LF", "LM", "LR"),
        wire_awg=14,
        wire_one_way_m=0.6,
    )
    surge_design = dataclasses.replace(
        base,
        rails=(surge_rail, base.rails[1], base.rails[2]),
        startup_group_servos=9,
    )
    rep = hs.preflight(surge_design)
    assert rep.failed
    drop = next(f for f in rep.by_check("wire.drop") if f.subject == "servo_left")
    assert drop.severity == "FAIL"
    assert "at startup" in drop.message
    assert "below 4.8 V servo min" in drop.message

    # RB-R4-NEON-7: ground_workspace validates coxa_samples >= 2 (rejecting bool), step_mm > 0, finite z
    leg0 = HEX.legs[0]
    for bad_samples in (0, 1, -3):
        with pytest.raises(ValueError):
            hs.ground_workspace(leg0, -90.0, coxa_samples=bad_samples)
    with pytest.raises(TypeError):
        hs.ground_workspace(leg0, -90.0, coxa_samples=True)  # type: ignore[arg-type]
    for bad_step in (0.0, -1.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            hs.ground_workspace(leg0, -90.0, step_mm=bad_step)
    with pytest.raises(ValueError):
        hs.ground_workspace(leg0, math.nan)

    # RB-OPUS-R4-10 #8: --steps capped at MAX_STEPS (rejects huge values cleanly with exit 2 / ValueError)
    with pytest.raises(ValueError):
        hs.simulate_gait(HEX, "tripod", steps=hs.MAX_STEPS + 1)
    for bad_steps in (str(hs.MAX_STEPS + 1), "9" * 29):
        with pytest.raises(SystemExit) as exc:
            hs.main(["--gait", "tripod", "--steps", bad_steps])
        assert exc.value.code == 2


def test_r6_main_drop_ampacity_startup_svg_negative_roundtrip_steps_invariance_and_overflow() -> None:
    base = hs.recommended_design()

    # NEON-R5-5 / CARBON-R5-2: wire.ampacity must check peak_wire_a = max(burst, startup)
    d_surge = dataclasses.replace(
        base,
        rails=tuple(dataclasses.replace(r, wire_awg=18) if r.legs else r for r in base.rails),
        startup_group_servos=9,
    )
    pf_surge = hs.preflight(d_surge, gaits=["wave"])
    wa = next(f for f in pf_surge.by_check("wire.ampacity") if f.subject == "servo_left")
    assert wa.severity == "WARN", wa
    assert "startup" in wa.message

    # CARBON-R5-2: main.drop fails cleanly on brownout / >10% peak drop while recommended passes
    pf_long = hs.preflight(dataclasses.replace(base, main_feed_one_way_m=20.0))
    assert pf_long.failed is True
    md_long = pf_long.by_check("main.drop")[0]
    assert md_long.severity == "FAIL", md_long
    assert "brownout" in md_long.message
    # Regulator dropout at nominal even with < 10% wire drop still FAILs main.drop
    pf_dropout = hs.preflight(
        dataclasses.replace(base, regulator_dropout_v=1.0, main_feed_one_way_m=1.6)
    )
    assert pf_dropout.failed is True
    assert pf_dropout.by_check("main.drop")[0].severity == "FAIL"
    # Low battery cutoff alone (already flagged by battery.headroom WARN) must not falsely fail main.drop
    pf_low_cut = hs.preflight(
        dataclasses.replace(base, battery=hs.Battery(cells=2, loaded_cutoff_cell_v=3.0))
    )
    assert pf_low_cut.by_check("battery.headroom")[0].severity == "WARN"
    assert pf_low_cut.by_check("main.drop")[0].severity == "PASS"

    # OPUS-R5-6: HEXAPOD-GUIDE.md threshold text pins max(burst, startup), logic min, and ampacity
    guide_text = _guide_flat()
    assert "larger of burst and start-up current" in guide_text
    assert "4.5 V logic minimum" in guide_text
    assert "wire ampacity WARN when burst or start-up exceeds chassis rating" in guide_text

    # CARBON-R5-5: render_svg() with ALL margins negative keeps red y=0 line inside chart frame
    bot_neg = hs.default_hexapod(com_offset=(250.0, 0.0))
    rep_neg = hs.simulate_gait(bot_neg, "tripod")
    assert max(s.margin_mm for s in rep_neg.all_samples) < 0.0
    svg_neg = hs.render_svg(bot_neg, rep_neg)
    root = ET.fromstring(svg_neg.encode("utf-8"))
    chart = next(el for el in root.iter(f"{SVG}g") if el.get("id") == "margin-chart")
    frame = next(el for el in chart.findall(f"{SVG}rect"))
    y0 = float(frame.get("y", "0"))
    y1 = y0 + float(frame.get("height", "0"))
    red_lines = [el for el in chart.findall(f"{SVG}line") if el.get("stroke") == hs._BAD]
    assert len(red_lines) == 1
    ry = float(red_lines[0].get("y1", "-1"))
    assert y0 - 1e-6 <= ry <= y1 + 1e-6, (y0, ry, y1)

    # CARBON-R5-5: design_from_dict round-trips both design_to_dict() and raw dataclasses.asdict() tuples
    assert hs.design_from_dict(hs.design_to_dict(base)) == base
    assert hs.design_from_dict(dataclasses.asdict(base)) == base

    # OPUS-R5-5: --steps invariance near threshold (lift=53.488 mm fails consistently at steps 1/120/10000)
    for gait in ("tripod", "ripple", "wave"):
        reps_fail = [hs.simulate_gait(HEX, gait, steps=st, lift_mm=53.488) for st in (1, 120, 10000)]
        assert all((not r.passed()) and len(r.failures) > 0 for r in reps_fail), gait
        # Failure message must never round onto the bound (no self-contradictory "-150.00 deg outside [-150.0, ...]")
        assert "-150.00 deg outside [-150.0" not in reps_fail[0].failures[0]

        reps_pass = [hs.simulate_gait(HEX, gait, steps=st, lift_mm=53.40) for st in (1, 120, 1000)]
        assert all(r.passed() for r in reps_pass), gait
        assert reps_pass[0].min_joint_margin_deg == pytest.approx(
            reps_pass[2].min_joint_margin_deg, abs=1e-6
        )

    # NEON-R5-6: 10**400 and 10**5000 inputs never leak OverflowError or 4300-digit ValueError
    rep_ok = hs.simulate_gait(HEX, "tripod", steps=12)
    for huge in (10**400, 10**5000):
        assert rep_ok.stability_ok(huge) is False
        assert math.isnan(hs.stability_margin([(0, 0), (10, 0), (0, 10)], (huge, 0)))
        assert math.isnan(hs.stability_margin([(huge, 0), (10, 0), (0, 10)], (0, 0)))
        with pytest.raises(hs.UnreachableError):
            hs.inverse_kinematics(HEX.legs[0], (huge, 0, 0))


def test_r7_endpoint_extrema_torque_invariance_bounds_na_ik_type_and_safe_repr(
    capsys: pytest.CaptureFixture[str],
) -> None:
    # NEON-R6-2: endpoint-adjacent interior extremum (RM stance p=0.0420) is invariant to --steps
    b0 = hs.default_hexapod(stance_height=90.0)
    lim_fail = hs.JointLimits(coxa_deg=(-65.0, 65.0), femur_deg=(20.83884, 90.0), tibia_deg=(-150.0, -20.0))
    bf = dataclasses.replace(
        b0, legs=tuple(dataclasses.replace(lg, limits=lim_fail) if lg.name == "RM" else lg for lg in b0.legs)
    )
    reps_rm = [
        hs.simulate_gait(bf, "ripple", steps=st, stride_mm=120.0, lift_mm=25.0, heading_deg=30.0)
        for st in (1, 12, 60, 120, 1000)
    ]
    assert all(not r.passed() for r in reps_rm)
    for r in reps_rm:
        assert r.failures
        assert "20.84 deg outside [20.8," not in r.failures[0]
        assert "[20.83884, 90.0]" in r.failures[0]

    lim_pass = hs.JointLimits(coxa_deg=(-65.0, 65.0), femur_deg=(20.83, 90.0), tibia_deg=(-150.0, -20.0))
    bp = dataclasses.replace(
        b0, legs=tuple(dataclasses.replace(lg, limits=lim_pass) if lg.name == "RM" else lg for lg in b0.legs)
    )
    reps_pass = [
        hs.simulate_gait(bp, "ripple", steps=st, stride_mm=120.0, lift_mm=25.0, heading_deg=30.0)
        for st in (1, 12, 60, 120, 1000)
    ]
    assert all(r.passed() for r in reps_pass)
    for r in reps_pass[1:]:
        assert r.min_joint_margin_deg == pytest.approx(reps_pass[0].min_joint_margin_deg, abs=1e-6)

    # NEON-R6-2: custom non-tenth bound formatting never contradicts itself
    custom_leg = dataclasses.replace(
        HEX.legs[0],
        limits=hs.JointLimits(coxa_deg=(-65.0, 65.0), femur_deg=(-70.0, 90.0), tibia_deg=(-150.06, -20.0)),
    )
    v_msgs = hs.joint_limit_violations(
        custom_leg,
        hs.JointAngles(0.0, 0.0, math.radians(-150.07)),
    )
    assert len(v_msgs) == 1
    assert "[-150.06, -20.0]" in v_msgs[0]
    assert "[-150.1," not in v_msgs[0]

    # OPUS-R6-2 / NEON-R6-2: peak_torque(), torque_status(), passed(), and CLI exit code are --steps invariant
    for mass in (3.057697, 3.057441652):
        bt = hs.default_hexapod(mass_kg=mass, com_offset=(20.0, 20.0))
        reps_t = [
            hs.simulate_gait(bt, "ripple", steps=st, stride_mm=140.0, heading_deg=45.0)
            for st in (1, 7, 120, 2000, 10000)
        ]
        statuses = {r.torque_status() for r in reps_t}
        assert statuses == {"FAIL"}, (mass, statuses)
        assert all(not r.passed() for r in reps_t)
        frac_1 = reps_t[0].peak_torque("femur")[2]
        frac_10k = reps_t[-1].peak_torque("femur")[2]
        assert abs(frac_1 - frac_10k) < 1e-9, (mass, frac_1, frac_10k)

    for st in ("1", "7", "120", "2000"):
        rc_cli = hs.main(
            [
                "--gait",
                "ripple",
                "--steps",
                st,
                "--stride",
                "140",
                "--heading",
                "45",
                "--com",
                "20",
                "20",
                "--mass",
                "3.057697",
            ]
        )
        assert rc_cli == 1
        capsys.readouterr()

    # OPUS-R6-9: zero statically stable samples -> torque n/a in text and JSON (never -> PASS)
    assert hs.main(["--gait", "tripod", "--com", "250", "0"]) == 1
    txt250 = capsys.readouterr().out
    assert "torque n/a (no statically stable sample)" in txt250
    assert "-> PASS" not in txt250

    assert hs.main(["--gait", "tripod", "--com", "250", "0", "--json"]) == 1
    j250 = json.loads(capsys.readouterr().out)
    assert j250["gaits"]["tripod"]["torque_status"] == "n/a"

    # OPUS-R6-9: inverse_kinematics rejects non-sequence targets with a clean domain TypeError
    for bad_target in (None, 123, "123", b"123"):
        with pytest.raises(TypeError, match="3-coordinate sequence"):
            hs.inverse_kinematics(HEX.legs[0], bad_target)  # type: ignore[arg-type]

    # NEON-R6-4 / OPUS-R6-6: AWG validators, Rail/PowerDesign/design_from_dict, and deep/set/Fraction safe repr
    big = 10**5000
    base_dict = hs.design_to_dict(hs.recommended_design())
    bad_rail_dict = {**base_dict, "rails": [{**base_dict["rails"][0], "wire_awg": big}]}
    bad_feed_dict = {**base_dict, "main_feed_awg": big}
    for fn, exc_cls in (
        (lambda: hs.chassis_ampacity_a(big), ValueError),
        (lambda: hs.awg_diameter_mm(big), ValueError),
        (lambda: hs.awg_resistance_ohm_per_m(big), ValueError),
        (lambda: hs.awg_diameter_mm(True), TypeError),  # type: ignore[arg-type]
        (lambda: hs.Rail("r", "s", 6.0, 10.0, 20.0, wire_awg=big), ValueError),
        (lambda: hs.PowerDesign("d", hs.recommended_design().rails, main_feed_awg=big), ValueError),
        (lambda: hs.design_from_dict(bad_rail_dict), ValueError),
        (lambda: hs.design_from_dict(bad_feed_dict), ValueError),
    ):
        with pytest.raises(exc_cls) as exc_info:
            fn()
        assert "4300" not in str(exc_info.value)

    for bad_obj in ([[[[big]]]], ((((big,),),),), {big}, frozenset({big}), {"k": big}):
        with pytest.raises(TypeError) as exc_info:
            hs.default_hexapod(mass_kg=bad_obj)  # type: ignore[arg-type]
        assert "4300" not in str(exc_info.value)
        with pytest.raises(TypeError) as exc_info2:
            hs.inverse_kinematics(HEX.legs[0], (bad_obj, 0.0, 0.0))  # type: ignore[arg-type]
        assert "4300" not in str(exc_info2.value)

    # Overflowing Fraction is a numbers.Real: rejected cleanly with ValueError / UnreachableError
    with pytest.raises(ValueError) as exc_frac_mass:
        hs.default_hexapod(mass_kg=Fraction(big, 3))  # type: ignore[arg-type]
    assert "4300" not in str(exc_frac_mass.value)
    with pytest.raises(hs.UnreachableError) as exc_frac_ik:
        hs.inverse_kinematics(HEX.legs[0], (Fraction(big, 3), 0.0, 0.0))  # type: ignore[arg-type]
    assert "4300" not in str(exc_frac_ik.value)


@pytest.mark.parametrize(
    ("mass_kg", "com_offset", "gait", "stride_mm", "expected_status"),
    [
        (2.942887, (95.0, 35.0), "ripple", 60.0, "FAIL"),
        (2.5, (95.0, 35.0), "ripple", 60.0, "WARN"),
        (2.5, (22.5, 188.0), "tripod", 60.0, "FAIL"),
        (1.60, (24.0, 185.0), "tripod", 60.0, "FAIL"),
        (2.0, (-45.0, -95.0), "ripple", 160.0, "WARN"),
        (2.0, (55.0, -70.0), "ripple", 160.0, "WARN"),
    ],
)
def test_r8_partially_stable_torque_status_steps_invariant(
    mass_kg: float,
    com_offset: tuple[float, float],
    gait: str,
    stride_mm: float,
    expected_status: str,
) -> None:
    # NEON-R7-2 / CARBON-R7-4: analytical hull clipping eliminates stability-cliff --steps drift
    hex_cfg = hs.default_hexapod(mass_kg=mass_kg, com_offset=com_offset)
    reps = [
        hs.simulate_gait(hex_cfg, gait, steps=st, stride_mm=stride_mm)
        for st in (1, 12, 24, 36, 48, 72, 120, 360)
    ]
    statuses = {r.torque_status() for r in reps}
    assert statuses == {expected_status}, (mass_kg, com_offset, gait, statuses)
    femurs = [r.peak_torque("femur")[0] for r in reps]
    tibias = [r.peak_torque("tibia")[0] for r in reps]
    assert max(femurs) - min(femurs) < 1e-5, (mass_kg, com_offset, gait, femurs)
    assert max(tibias) - min(tibias) < 1e-5, (mass_kg, com_offset, gait, tibias)


def test_r8_all_gaits_partially_stable_steps_invariance_sweep() -> None:
    # Broad multi-gait check across partially-stable and fully-stable CoM offsets
    base = hs.default_hexapod(mass_kg=2.5)
    for gait in ("tripod", "ripple", "wave"):
        for com in ((0.0, 0.0), (95.0, 35.0), (22.5, 188.0), (250.0, 0.0)):
            h = dataclasses.replace(base, com_offset=com)
            reps = [hs.simulate_gait(h, gait, steps=st) for st in (12, 24, 72, 120)]
            assert len({r.torque_status() for r in reps}) == 1, (gait, com)
            fems = [r.peak_torque("femur")[0] for r in reps]
            assert max(fems) - min(fems) < 1e-5, (gait, com, fems)


def test_r8_huge_int_geometry_and_torque_guards() -> None:
    # NEON-R7-3 / CARBON-R7-4: 10**5000 and (nan, 10**5000, -1) never crash with 4300-digit or OverflowError
    leg0 = HEX.legs[0]
    big = 10**5000
    for fn in (
        lambda: hs.static_joint_torques(leg0, hs.JointAngles(float("nan"), big, -1.0), 5.0),
        lambda: hs.static_joint_torques(leg0, hs.JointAngles(big, 0.0, -1.0), 5.0),
        lambda: hs.joint_positions(leg0, hs.JointAngles(big, 0.0, -1.0)),
        lambda: hs.joint_limit_violations(leg0, hs.JointAngles(big, 0.0, -1.0)),
        lambda: hs.joint_limit_margin_deg(leg0, hs.JointAngles(big, 0.0, -1.0)),
        lambda: hs.configuration_issues(leg0, hs.JointAngles(big, 0.0, -1.0)),
        lambda: hs.jacobian(leg0, hs.JointAngles(float("nan"), big, -1.0)),
        lambda: hs.jacobian_determinant(leg0, hs.JointAngles(big, 0.0, -1.0)),
        lambda: hs.convex_hull([(0, 0), (big, 0), (0, 1)]),
        lambda: hs.wrap_angle(big),
    ):
        with pytest.raises(ValueError) as exc_info:
            fn()
        assert "4300" not in str(exc_info.value)

    # OPUS-R7-5: bytearray/memoryview/range rejected by IK, and raising __repr__ stays safe
    for bad_seq in (bytearray(3), memoryview(b"abc"), range(3)):
        with pytest.raises(TypeError, match="3-coordinate sequence"):
            hs.inverse_kinematics(leg0, bad_seq)  # type: ignore[arg-type]

    class _BadRepr:
        def __repr__(self) -> str:
            raise RuntimeError("boom")

    assert hs._safe_repr(_BadRepr()) == "<_BadRepr>"


def test_r9_ik_cutoff_post_kink_steps_invariance_and_transform_det3_guards() -> None:
    # CARBON-R8-6: unilateral load-share kink followed by IK cutoff stays --steps invariant
    h = hs.default_hexapod(mass_kg=2.5, com_offset=(-126.5, 102.8))
    reps = [
        hs.simulate_gait(h, "ripple", steps=st, stride_mm=370.0, heading_deg=-38.0)
        for st in (1, 12, 24, 180, 360)
    ]
    fems = [r.peak_torque("femur")[0] for r in reps]
    tibs = [r.peak_torque("tibia")[0] for r in reps]
    assert max(fems) - min(fems) < 1e-5, fems
    assert max(tibs) - min(tibs) < 1e-5, tibs
    assert len({r.torque_status() for r in reps}) == 1

    # CARBON-R8-6: body_to_leg, leg_to_body, det3, and JointAngles.degrees reject 10**5000 & non-finite cleanly
    leg0 = h.legs[0]
    big = 10**5000
    for fn in (
        lambda: hs.body_to_leg(leg0, (big, big, 0)),
        lambda: hs.body_to_leg(leg0, (math.nan, 0.0, 0.0)),
        lambda: hs.body_to_leg(leg0, (1.5e308, 1.5e308, 0.0)),
        lambda: hs.leg_to_body(leg0, (big, big, 0)),
        lambda: hs.leg_to_body(leg0, (math.inf, 0.0, 0.0)),
        lambda: hs.leg_to_body(leg0, (1.5e308, -1.5e308, 0.0)),
        lambda: hs.det3([[big, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
        lambda: hs.det3([[math.nan, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
        lambda: hs.JointAngles(big, 0.0, 0.0).degrees(),
    ):
        with pytest.raises(ValueError) as exc_info:
            fn()
        assert "4300" not in str(exc_info.value)

    # Overflowing finite coordinates in IK still raise UnreachableError (KinematicsError)
    with pytest.raises(hs.UnreachableError):
        hs.inverse_kinematics(leg0, (1.5e308, 1.5e308, 0.0))
    assert not hs.is_reachable(leg0, (1.5e308, 1.5e308, 0.0))


def test_r10_extreme_scale_convex_hull_stability_margin_clip_and_torque_overflow() -> None:
    # NEON-R9-4 / CARBON-R9-5: normalized hull, stability_margin, and ray clipping never overflow to +inf
    tri_big = [(0.0, 0.0), (2e160, 0.0), (1e160, 2e160)]
    m_outside_big = hs.stability_margin(tri_big, (-1e159, 5e159))
    assert math.isfinite(m_outside_big) and m_outside_big < 0.0, m_outside_big
    assert hs._clip_u_to_convex_hull(tri_big, (-1e159, 5e159), (0.0, 1e159)) is None

    collinear_155 = [(0.0, 0.0), (1e155, 1e155), (2e155, 2e155)]
    assert len(hs.convex_hull(collinear_155)) == 2
    assert hs.stability_margin(collinear_155, (0.0, 0.0)) == -math.inf

    collinear_308 = [(1.5e308, -1.5e308), (-1.5e308, 1.5e308), (0.0, 0.0)]
    assert len(hs.convex_hull(collinear_308)) == 2
    assert hs.stability_margin(collinear_308, (100.0, 100.0)) == -math.inf

    tri_left_308 = [(0.0, 0.0), (-1.5e308, 1.5e308), (-1.5e308, -1.5e308)]
    m_outside_308 = hs.stability_margin(tri_left_308, (100.0, 0.0))
    assert math.isfinite(m_outside_308) and m_outside_308 < 0.0, m_outside_308

    # CARBON-R9-5: static_joint_torques raises ValueError on IEEE-754 overflow instead of (inf, inf)
    leg0 = hs.default_hexapod().legs[0]
    with pytest.raises(ValueError, match="overflowed"):
        hs.static_joint_torques(leg0, hs.JointAngles(0.0, -0.2, -1.0), 1.5e308)


def test_r11_stability_margin_far_edge_overflow_scale_gap_and_badstr_gait() -> None:
    from unittest.mock import Mock

    # NEON-R10-5 & CARBON-R10-5: positive ldexp overflow on far non-binding edges never returns NaN
    tri_n = [(-1.5e308, 1.5e308), (1.5e308, 1.5e308), (0.0, -1.5e308)]
    m_int = hs.stability_margin(tri_n, (0.0, -1.4e308))
    assert math.isfinite(m_int) and m_int == pytest.approx(1e307 / math.sqrt(5.0), rel=1e-9)

    m_ext = hs.stability_margin(tri_n, (0.0, -1.55e308))
    assert math.isfinite(m_ext) and m_ext == pytest.approx(-5e306 / math.sqrt(5.0), rel=1e-9)

    m_far = hs.stability_margin(
        [(1e308, 1e308), (1e308, 0.9e308), (0.9e308, 1e308)], (-1e308, -1e308)
    )
    assert m_far == -math.inf

    m_c_int = hs.stability_margin(
        [(-1.5e308, -1.5e308), (1.5e308, -1.5e308), (-1.5e308, 1.5e308)],
        (-1.4e308, -1.4e308),
    )
    assert math.isfinite(m_c_int) and m_c_int == pytest.approx(1e307, rel=1e-9)

    # CARBON-R10-5: tiny/subnormal hull with huge CoM returns exact finite negative distance (not NaN)
    m_tiny = hs.stability_margin([(0.0, 0.0), (1e-20, 0.0), (0.0, 1e-20)], (1e308, 0.0))
    assert math.isfinite(m_tiny) and m_tiny == pytest.approx(-1e308 / math.sqrt(2.0), rel=1e-9)

    m_sub = hs.stability_margin([(0.0, 0.0), (1e-320, 0.0), (0.0, 1e-320)], (-1e308, 0.0))
    assert math.isfinite(m_sub) and m_sub == pytest.approx(-1e308, rel=1e-9)

    # NEON-R10-6: raising str subclass & Mock(spec=str) never escape simulate_gait via raw KeyError
    class _BadStr(str):
        def __str__(self) -> str:
            raise RuntimeError("boom badstr str")

        def __repr__(self) -> str:
            raise RuntimeError("boom badstr repr")

    with pytest.raises(ValueError, match="<_BadStr>"):
        hs.simulate_gait(hs.default_hexapod(), _BadStr("gallop"))
    with pytest.raises(ValueError, match="<Mock"):
        hs.simulate_gait(hs.default_hexapod(), Mock(spec=str))  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="gait must be"):
        hs.simulate_gait(hs.default_hexapod(), 123)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        hs.Rail(_BadStr("bad_rail"), "src", 6.0, continuous_a=10.0, burst_a=5.0)
    with pytest.raises(ValueError):
        hs.GpioLoad(_BadStr("D2"), "led")


def test_r12_exact_on_edge_stability_margin_far_hulls_gait_validation_and_badstr() -> None:
    from fractions import Fraction

    # OPUS-R11-11: exact on-edge CoMs return exact 0.0 (never strictly positive)
    assert hs.stability_margin([(-132, -189), (197, 5), (-140, 127)], (-34.6875, 88.875)) == 0.0
    rng = random.Random(2026)
    for _ in range(2000):
        pts = [(rng.randint(-200, 200), rng.randint(-200, 200)) for _ in range(rng.randint(3, 6))]
        hull = hs.convex_hull(pts)
        if len(hull) < 3:
            continue
        i = rng.randrange(len(hull))
        a, b = hull[i], hull[(i + 1) % len(hull)]
        t = rng.randint(1, 15) / 16.0
        com = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        assert hs.stability_margin(pts, com) == 0.0, (pts, com)

    # NEON-R11-6 & OPUS-R11-11 (H2, H4): far-from-origin hulls never NaN & outside CoMs stay < 0
    pts_far = [(1e99, 0.0), (1e99, 1e-250), (1e99 + 1e89, 0.0)]
    m_out = hs.stability_margin(pts_far, (0.0, 0.0))
    m_in = hs.stability_margin(pts_far, (1e99 + 1e88, 1e-260))
    assert math.isfinite(m_out) and m_out == pytest.approx(-1e99, rel=1e-12)
    assert math.isfinite(m_in) and m_in > 0.0

    x0 = 1e300
    x1 = math.nextafter(x0, math.inf)
    assert hs.stability_margin([(x0, 0.0), (x1, 0.0), (x0, 1e-24)], (x0, 0.0)) == 0.0
    m_h4 = hs.stability_margin([(1e300, 0.0), (x1, 5e-25), (1e300, 1e10)], (x1, 2.5e-25))
    assert math.isfinite(m_h4) and m_h4 == pytest.approx(-2.5e-25, rel=1e-12)

    # OPUS-R11-17: custom Gait validation rejects non-walking duty factors, NaN, and missing legs
    full_starts = dict.fromkeys(hs.LEG_ORDER, Fraction(0))
    for bad_factory in (
        lambda: hs.Gait("duty1", Fraction(1), full_starts, "bad"),
        lambda: hs.Gait("duty3_2", Fraction(3, 2), full_starts, "bad"),
        lambda: hs.Gait("duty0", Fraction(0), full_starts, "bad"),
        lambda: hs.Gait("dutynan", math.nan, full_starts, "bad"),  # type: ignore[arg-type]
        lambda: hs.Gait("missing_lm", Fraction(1, 2), {k: Fraction(0) for k in hs.LEG_ORDER if k != "LM"}, "bad"),
        lambda: hs.Gait("bad_phase", Fraction(1, 2), {**full_starts, "LF": Fraction(1)}, "bad"),
    ):
        with pytest.raises(ValueError):
            bad_factory()

    # CARBON-6: raising str subclasses in Rail.source & PowerDesign.name survive preflight/format
    class _BadStr(str):
        def __str__(self) -> str:
            raise RuntimeError("boom str")

        def __repr__(self) -> str:
            raise RuntimeError("boom repr")

    design = hs.PowerDesign(
        name=_BadStr("custom_hex"),
        rails=(
            hs.Rail(
                _BadStr("servo_bus"),
                _BadStr("6V UBEC"),
                6.0,
                10.0,
                20.0,
                hs.LEG_ORDER,
                14,
                0.3,
                feeds_logic=True,
                max_input_v=12.6,
            ),
        ),
    )
    rep = hs.preflight(design)
    rendered = hs.format_preflight(rep)
    assert "custom_hex" in rendered and "6V UBEC" in rendered


def test_r13_float_gait_coercion_immutability_left_limit_preflight_and_big_int_margin() -> None:
    from collections.abc import Mapping
    from types import MappingProxyType

    bot = hs.default_hexapod()

    # NEON-R12-4, CARBON-R12-3, OPUS-R12-4: float-constructed gaits match exact Fraction gaits
    for name, exact_g in hs.GAITS.items():
        float_g = hs.Gait(
            f"{name}_float",
            float(exact_g.duty_factor),  # type: ignore[arg-type]
            {k: float(v) for k, v in exact_g.swing_start.items()},  # type: ignore[arg-type]
            f"float copy of {name}",
        )
        assert isinstance(float_g.duty_factor, Fraction)
        assert isinstance(float_g.swing_start, Mapping) and not isinstance(float_g.swing_start, dict)
        assert float_g.duty_factor == exact_g.duty_factor
        assert dict(float_g.swing_start) == dict(exact_g.swing_start)
        r_ex = hs.simulate_gait(bot, exact_g, steps=120)
        r_fl = hs.simulate_gait(bot, float_g, steps=120)
        assert r_fl.min_margin_mm == pytest.approx(r_ex.min_margin_mm, abs=1e-12)
        assert r_fl.passed() == r_ex.passed()
        assert r_fl.torque_status() == r_ex.torque_status()

    # Offset CoM ripple verdict must not invert on float construction
    bot_off = hs.default_hexapod(com_offset=(10.0, 0.0))
    g_rip_f = hs.Gait(
        "ripple_f",
        2.0 / 3.0,  # type: ignore[arg-type]
        {"LR": 0.0, "LM": 1.0 / 3.0, "LF": 2.0 / 3.0, "RR": 0.5, "RM": 5.0 / 6.0, "RF": 1.0 / 6.0},  # type: ignore[arg-type]
        "float ripple",
    )
    assert hs.simulate_gait(bot_off, g_rip_f, steps=60).passed() is True

    # 0.7 / 0.3 float gait matches exact Fraction(7, 10) / Fraction(3, 10)
    g_73_ex = hs.Gait(
        "ex73",
        Fraction(7, 10),
        {"LF": Fraction(0), "RM": Fraction(0), "LR": Fraction(0), "RF": Fraction(3, 10), "LM": Fraction(3, 10), "RR": Fraction(3, 10)},
        "exact",
    )
    g_73_fl = hs.Gait(
        "fl73",
        0.7,  # type: ignore[arg-type]
        {"LF": 0.0, "RM": 0.0, "LR": 0.0, "RF": 0.3, "LM": 0.3, "RR": 0.3},  # type: ignore[arg-type]
        "float",
    )
    assert hs.simulate_gait(bot, g_73_fl, steps=10).min_margin_mm == pytest.approx(
        hs.simulate_gait(bot, g_73_ex, steps=10).min_margin_mm, abs=1e-12
    )

    # Post-init dict mutation & GAITS mutation are impossible
    src_dict = dict.fromkeys(hs.LEG_ORDER, Fraction(0))
    g_imm = hs.Gait("imm", Fraction(1, 2), src_dict, "imm")
    src_dict["LF"] = Fraction(7, 2)
    assert g_imm.swing_start["LF"] == Fraction(0)
    with pytest.raises(TypeError):
        g_imm.swing_start["LF"] = Fraction(1, 4)  # type: ignore[index]
    assert isinstance(hs.GAITS, MappingProxyType)

    # NEON-R12-4: exact zero-epsilon _foot_targets_left_limit on narrow-swing 1e-13 gait
    g_tiny = hs.Gait(
        "tiny_swing",
        Fraction(10**13 - 1, 10**13),
        {"LR": Fraction(0), "LM": Fraction(1, 6), "LF": Fraction(2, 6), "RR": Fraction(3, 6), "RM": Fraction(4, 6), "RF": Fraction(5, 6)},
        "narrow swing",
    )
    left_t = hs._foot_targets_left_limit(
        bot, g_tiny, Fraction(1, 10**13), stride_mm=60.0, lift_mm=25.0, heading_deg=0.0
    )
    assert left_t["LR"].in_contact is False and left_t["LR"].progress == 1.0
    assert sum(1 for t in left_t.values() if t.in_contact) == 5

    # OPUS-R12-8: ultra-tiny duty_factor 1/10**400 never raises ZeroDivisionError
    g_ultra = hs.Gait("ultra", Fraction(1, 10**400), dict.fromkeys(hs.LEG_ORDER, Fraction(0)), "u")
    hs.simulate_gait(bot, g_ultra, steps=4)

    # NEON-R12-9, CARBON-R12-3, OPUS-R12-8: preflight raises ValueError/TypeError (never KeyError/AttributeError)
    design = hs.recommended_design()
    with pytest.raises(ValueError, match="Unknown gait"):
        hs.preflight(design, ["nonexistent"])
    for bad_gaits in ([123], [None], "tripod"):
        with pytest.raises(TypeError):
            hs.preflight(design, bad_gaits)  # type: ignore[arg-type]

    # OPUS-R12-8: >2^53 exact integer coordinates in stability_margin preserve exact outside sign
    m_out = hs.stability_margin([(0, 0), (2**60, 0), (0, 2**60)], (2**59, 2**59 + 1))
    m_on = hs.stability_margin([(0, 0), (2**60, 0), (0, 2**60)], (2**59, 2**59))
    m_in = hs.stability_margin([(0, 0), (2**60, 0), (0, 2**60)], (2**59, 2**59 - 1))
    assert m_out == pytest.approx(-math.sqrt(0.5), rel=1e-12) and m_out < 0.0
    assert m_on == 0.0
    assert m_in == pytest.approx(math.sqrt(0.5), rel=1e-12) and m_in > 0.0


def test_r14_gait_pickle_asdict_dataclass_immutability_exact_hull_3s_lipo_rational_and_pipe_cap() -> None:
    import copy
    import pickle

    # OPUS-R13-7: Gait stays immutable AND supports deepcopy, pickle round-trip, and dataclasses.asdict
    for g in hs.GAITS.values():
        assert copy.deepcopy(g) == g
        assert pickle.loads(pickle.dumps(g)) == g
        as_d = dataclasses.asdict(g)
        assert as_d["name"] == g.name
        assert dict(as_d["swing_start"]) == dict(g.swing_start)
        with pytest.raises(TypeError):
            g.swing_start["LF"] = Fraction(1, 3)  # type: ignore[index]

    # NEON-R13-6: mutable caller lists are frozen to tuples; numeric subclasses cannot bypass invariants
    coxa_l = [-45.0, 45.0]
    femur_l = [-60.0, 90.0]
    tibia_l = [-150.0, -20.0]
    jl = hs.JointLimits(coxa_deg=coxa_l, femur_deg=femur_l, tibia_deg=tibia_l)  # type: ignore[arg-type]
    coxa_l[0] = math.nan
    assert type(jl.coxa_deg) is tuple and jl.coxa_deg == (-45.0, 45.0)

    base_hp = hs.default_hexapod()
    com_l = [0.0, 0.0]
    legs_l = list(base_hp.legs)
    hp = dataclasses.replace(base_hp, legs=legs_l, com_offset=com_l)  # type: ignore[arg-type]
    com_l[0] = math.nan
    legs_l.clear()
    assert type(hp.com_offset) is tuple and hp.com_offset == (0.0, 0.0)
    assert type(hp.legs) is tuple and len(hp.legs) == 6
    assert hs.simulate_gait(hp, "tripod", steps=6).passed() is True

    base_des = hs.recommended_design()
    rails_l = list(base_des.rails)
    gpio_l = list(base_des.gpio)
    des = dataclasses.replace(base_des, rails=rails_l, gpio=gpio_l)  # type: ignore[arg-type]
    rails_l.clear()
    gpio_l.clear()
    assert type(des.rails) is tuple and len(des.rails) == 3
    assert type(des.gpio) is tuple and len(des.gpio) == 2

    class _LieFloat(float):
        def __lt__(self, other: object) -> bool:
            return False

        def __le__(self, other: object) -> bool:
            return True

        def __gt__(self, other: object) -> bool:
            return False

        def __ge__(self, other: object) -> bool:
            return True

    class _AlwaysLtFloat(float):
        def __lt__(self, other: object) -> bool:
            return True

    class _PoisonFloat(float):
        def __mul__(self, other: object) -> float:
            return float("nan")

        def __rmul__(self, other: object) -> float:
            return float("nan")

    with pytest.raises(ValueError, match="burst_a"):
        hs.Rail("r", "src", 6.0, continuous_a=_LieFloat(20.0), burst_a=_LieFloat(5.0))
    with pytest.raises(ValueError, match="cell voltages"):
        hs.Battery(
            loaded_cutoff_cell_v=_AlwaysLtFloat(5.0),
            nominal_cell_v=_AlwaysLtFloat(3.7),
            full_cell_v=_AlwaysLtFloat(2.0),
        )
    with pytest.raises(ValueError, match="mcu limits"):
        hs.Mcu(
            pin_recommended_a=_LieFloat(0.5),
            pin_abs_max_a=_LieFloat(0.04),
            package_max_a=_LieFloat(0.01),
        )
    with pytest.raises(ValueError, match="servo"):
        hs.ServoModel(idle_a=_LieFloat(5.0), stall_a=_LieFloat(1.0))

    hp_p = dataclasses.replace(base_hp, mass_kg=_PoisonFloat(2.3))
    assert type(hp_p.mass_kg) is float and hp_p.mass_kg == 2.3
    assert hs.simulate_gait(hp_p, "tripod", steps=6).passed() is True

    # CARBON-R13-5 / OPUS-R14-10: convex_hull_exact preserves >2^53 integer vertices consistently
    # with stability_margin, while float convex_hull returns distinct non-collinear float vertices.
    big_pts = [(0, 0), (2**60, 0), (0, 2**60), (2**59, 2**59 + 1)]
    assert len(hs.convex_hull_exact(big_pts)) == 4
    h_big = hs.convex_hull(big_pts)
    assert len(set(h_big)) == len(h_big) == 3
    assert hs.stability_margin(big_pts[:3], big_pts[3]) < 0.0

    # OPUS-R13-15: stability_margin accepts numbers.Rational (Fraction) cleanly
    m_frac = hs.stability_margin(
        [(Fraction(0), Fraction(0)), (Fraction(1), Fraction(0)), (Fraction(0), Fraction(1))],
        (Fraction(1, 4), Fraction(1, 4)),
    )
    assert m_frac == pytest.approx(0.25, rel=1e-12)
    assert math.isnan(
        hs.stability_margin([(0, 0), (10, 0), (0, 10)], (Fraction(10**400, 1), Fraction(0)))
    )

    # OPUS-R13-8: 3S LiPo (3 * 4.20 V = 12.6 V exact) PASSes 12.6 V regulator max; 4.21 V FAILs
    pf_3s_ok = hs.preflight(dataclasses.replace(base_des, battery=hs.Battery(cells=3)))
    assert all(f.severity == "PASS" for f in pf_3s_ok.by_check("rail.input_voltage"))
    assert not pf_3s_ok.failed
    pf_3s_hi = hs.preflight(
        dataclasses.replace(base_des, battery=hs.Battery(cells=3, full_cell_v=4.21))
    )
    assert all(f.severity == "FAIL" for f in pf_3s_hi.by_check("rail.input_voltage"))

    # OPUS-R13-9: 10 MiB design-file cap enforced on piped /dev/stdin (non-regular fd) as well
    oversized_payload = b"{" + b" " * (hs.MAX_DESIGN_BYTES + 1024) + b"}"
    proc = subprocess.run(
        [sys.executable, str(TOOL), "--preflight", "--design-file", "/dev/stdin"],
        input=oversized_payload,
        capture_output=True,
        check=False,
        timeout=30,
    )
    assert proc.returncode == 2, (proc.returncode, proc.stderr)
    assert b"exceeds" in proc.stderr, proc.stderr
    valid_payload = json.dumps(hs.design_to_dict(base_des)).encode("utf-8")
    proc_ok = subprocess.run(
        [sys.executable, str(TOOL), "--preflight", "--design-file", "/dev/stdin"],
        input=valid_payload,
        capture_output=True,
        check=False,
        timeout=30,
    )
    assert proc_ok.returncode == 0, (proc_ok.returncode, proc_ok.stderr)


def test_r15_preflight_decimal_ties_frozen_reports_hull_collinearity_and_real_scalars() -> None:
    import numbers
    import pickle
    from types import MappingProxyType

    # CARBON-R14-1 / NEON-R14-5 / OPUS-R14-8: unified exact Decimal arithmetic in preflight()
    # battery.headroom AND main.drop eliminates missed cutoff-sag WARNs and 0 m false FAILs.
    def _two_rails(v: float) -> tuple[hs.Rail, hs.Rail]:
        return (
            hs.Rail("left_r", "UBEC", v, 15.0, 25.0, ("LF", "LM", "LR"), max_input_v=15.0),
            hs.Rail("right_r", "UBEC", v, 15.0, 25.0, ("RF", "RM", "RR"), max_input_v=15.0),
        )

    # 1) 5.4 + 1.2 == 6.60 V cutoff tie (2S 3.30 V cutoff) with 0.25 m wire -> 6.53 V < 6.60 V
    bat_lfp = hs.Battery(cells=2, nominal_cell_v=3.4, full_cell_v=3.65, loaded_cutoff_cell_v=3.3)
    rep_lfp = hs.preflight(
        hs.PowerDesign("lfp", rails=_two_rails(5.4), battery=bat_lfp, regulator_dropout_v=1.2, main_feed_one_way_m=0.25)
    )
    assert rep_lfp.by_check("battery.headroom")[0].severity == "PASS"
    md_lfp = rep_lfp.by_check("main.drop")[0]
    assert md_lfp.severity == "WARN" and "sags below 6.60 V" in md_lfp.message

    # 2) 5.4 + 1.2 == 6.60 V nominal tie (3S 2.20 V nominal) with 0 m wire -> NO false FAIL
    bat_nom = hs.Battery(cells=3, nominal_cell_v=2.2, full_cell_v=2.5, loaded_cutoff_cell_v=2.0)
    rep_nom = hs.preflight(
        hs.PowerDesign("nom", rails=_two_rails(5.4), battery=bat_nom, regulator_dropout_v=1.2, main_feed_one_way_m=0.0)
    )
    assert rep_nom.by_check("battery.headroom")[0].severity == "WARN"
    assert rep_nom.by_check("main.drop")[0].severity == "PASS"

    # 3) 6.2 + 0.4 == 6.60 V cutoff & nominal ties (NEON-R14-5)
    bat_n_cut = hs.Battery(cells=2, nominal_cell_v=3.7, full_cell_v=4.2, loaded_cutoff_cell_v=3.3)
    rep_n_cut = hs.preflight(
        hs.PowerDesign("ncut", rails=_two_rails(6.2), battery=bat_n_cut, regulator_dropout_v=0.4, main_feed_awg=14, main_feed_one_way_m=0.2)
    )
    assert rep_n_cut.by_check("battery.headroom")[0].severity == "PASS"
    assert rep_n_cut.by_check("main.drop")[0].severity == "WARN"

    bat_n_nom = hs.Battery(cells=2, nominal_cell_v=3.3, full_cell_v=3.8, loaded_cutoff_cell_v=3.0)
    rep_n_nom = hs.preflight(
        hs.PowerDesign("nnom", rails=_two_rails(6.2), battery=bat_n_nom, regulator_dropout_v=0.4, main_feed_one_way_m=0.0)
    )
    assert rep_n_nom.by_check("battery.headroom")[0].severity == "WARN"
    assert rep_n_nom.by_check("main.drop")[0].severity == "PASS"

    # 4) 6.4 + 0.4 == 6.80 V cutoff tie & 6.4 + 0.9 == 7.30 V nominal tie (OPUS-R14-8; kills m12)
    bat_o_cut = hs.Battery(cells=2, nominal_cell_v=3.7, full_cell_v=4.2, loaded_cutoff_cell_v=3.4)
    rep_o_cut = hs.preflight(
        hs.PowerDesign("ocut", rails=_two_rails(6.4), battery=bat_o_cut, regulator_dropout_v=0.4, main_feed_one_way_m=0.25)
    )
    assert rep_o_cut.by_check("battery.headroom")[0].severity == "PASS"
    md_o = rep_o_cut.by_check("main.drop")[0]
    assert md_o.severity == "WARN" and "sags below 6.80 V" in md_o.message

    bat_o_nom = hs.Battery(cells=2, nominal_cell_v=3.65, full_cell_v=4.2, loaded_cutoff_cell_v=3.5)
    rep_o_nom = hs.preflight(
        hs.PowerDesign("onom", rails=_two_rails(6.4), battery=bat_o_nom, regulator_dropout_v=0.9, main_feed_one_way_m=0.0)
    )
    assert rep_o_nom.by_check("battery.headroom")[0].severity == "WARN"
    assert rep_o_nom.by_check("main.drop")[0].severity == "PASS"

    # OPUS-R14-9 & CARBON-R14-7: hardened _FrozenMapping (MappingProxyType backing, single-shot
    # __init__, pickle 0..HIGHEST, JSON-serializable to_dict() and asdict() mapping helper)
    # plus frozen report dicts on PhaseSample and PreflightReport.
    from collections.abc import Mapping

    tripod = hs.GAITS["tripod"]
    assert isinstance(tripod.swing_start, Mapping) and not isinstance(tripod.swing_start, dict)
    assert isinstance(tripod.swing_start._data, MappingProxyType)
    with pytest.raises(TypeError):
        tripod.swing_start._data["LF"] = Fraction(5)  # type: ignore[index]
    with pytest.raises(AttributeError):
        tripod.swing_start.__init__({})  # type: ignore[misc]
    for proto in range(pickle.HIGHEST_PROTOCOL + 1):
        rt = pickle.loads(pickle.dumps(tripod, protocol=proto))
        assert rt == tripod and isinstance(rt.swing_start._data, MappingProxyType)
    to_dict_payload = json.loads(json.dumps(tripod.to_dict()))
    assert to_dict_payload["name"] == "tripod" and to_dict_payload["swing_start"]["LF"] == 0.0
    asdict_payload = json.loads(
        json.dumps(
            dataclasses.asdict(tripod),
            default=lambda o: dict(o) if isinstance(o, Mapping) else float(o),
        )
    )
    assert asdict_payload["name"] == "tripod" and asdict_payload["swing_start"]["LF"] == 0.0

    # Frozen PhaseSample and PreflightReport dict fields reject in-place mutation
    sim_rep = hs.simulate_gait(hs.default_hexapod(), "tripod", steps=6)
    sample = sim_rep.samples[0]
    for attr in ("feet", "angles", "loads_n", "femur_torque_nm", "tibia_torque_nm"):
        val = getattr(sample, attr)
        assert isinstance(val, Mapping) and not isinstance(val, dict)
        with pytest.raises(TypeError):
            val["LF"] = None
    assert json.loads(json.dumps(sample.to_dict()))["phase"] == sample.phase
    assert isinstance(rep_lfp.budget, Mapping) and not isinstance(rep_lfp.budget, dict)
    with pytest.raises(TypeError):
        rep_lfp.budget["x"] = 1.0  # type: ignore[index]
    assert json.loads(json.dumps(rep_lfp.to_dict()))["design"] == "lfp"

    # OPUS-R14-10: float convex_hull deduplicates & removes float-collinear interior vertices,
    # accepts numbers.Real / numbers.Integral scalars (and numpy if installed), and Hexapod
    # rejects empty legs or duplicate leg names.
    pts_dup = [(0, 0), (2**60, 2**60), (2**60 + 1, 2**60 + 2), (0, 2**61)]
    h_dup = hs.convex_hull(pts_dup)
    assert len(h_dup) == len(set(h_dup)) == 3
    pts_col = [(0, 0), (2**54, 2**54 + 1), (2**55, 2**55)]
    h_col = hs.convex_hull(pts_col)
    assert len(h_col) == len(set(h_col)) == 2
    for hull in (h_dup, h_col):
        for i in range(len(hull)):
            if len(hull) < 3:
                break
            a, b, c = hull[i], hull[(i + 1) % len(hull)], hull[(i + 2) % len(hull)]
            cross = (Fraction(b[0]) - Fraction(a[0])) * (Fraction(c[1]) - Fraction(a[1])) - (
                Fraction(b[1]) - Fraction(a[1])
            ) * (Fraction(c[0]) - Fraction(a[0]))
            assert cross > 0, (hull, i)

    class _CustomReal(numbers.Real):
        def __init__(self, v: float) -> None:
            self._v = float(v)
        def __float__(self) -> float: return self._v
        def __trunc__(self) -> int: return int(self._v)
        def __floor__(self) -> int: return math.floor(self._v)
        def __ceil__(self) -> int: return math.ceil(self._v)
        def __round__(self, ndigits: int | None = None) -> Any: return round(self._v, ndigits)
        def __add__(self, o: Any) -> Any: return self._v + float(o)
        def __radd__(self, o: Any) -> Any: return float(o) + self._v
        def __neg__(self) -> Any: return -self._v
        def __pos__(self) -> Any: return +self._v
        def __mul__(self, o: Any) -> Any: return self._v * float(o)
        def __rmul__(self, o: Any) -> Any: return float(o) * self._v
        def __truediv__(self, o: Any) -> Any: return self._v / float(o)
        def __rtruediv__(self, o: Any) -> Any: return float(o) / self._v
        def __floordiv__(self, o: Any) -> Any: return self._v // float(o)
        def __rfloordiv__(self, o: Any) -> Any: return float(o) // self._v
        def __mod__(self, o: Any) -> Any: return self._v % float(o)
        def __rmod__(self, o: Any) -> Any: return float(o) % self._v
        def __pow__(self, o: Any) -> Any: return self._v ** float(o)
        def __rpow__(self, o: Any) -> Any: return float(o) ** self._v
        def __abs__(self) -> Any: return abs(self._v)
        def __eq__(self, o: object) -> bool: return self._v == o
        def __lt__(self, o: Any) -> bool: return self._v < float(o)
        def __le__(self, o: Any) -> bool: return self._v <= float(o)

    tri_real = [(_CustomReal(0), _CustomReal(0)), (_CustomReal(4), _CustomReal(0)), (_CustomReal(0), _CustomReal(4))]
    assert hs.stability_margin(tri_real, (_CustomReal(1), _CustomReal(1))) == pytest.approx(1.0)
    assert len(hs.convex_hull(tri_real)) == 3

    try:
        import numpy as np  # type: ignore[import-not-found]
    except ImportError:
        np = None
    if np is not None:
        arr_tri = np.array([[0.0, 0.0], [4.0, 0.0], [0.0, 4.0]])
        assert hs.stability_margin(arr_tri, np.array([1.0, 1.0])) == pytest.approx(1.0)
        assert hs.stability_margin(
            [(np.int64(0), np.int64(0)), (np.int64(4), np.int64(0)), (np.int64(0), np.int64(4))],
            (np.float32(1.0), np.float32(1.0)),
        ) == pytest.approx(1.0)
        assert len(hs.convex_hull(arr_tri)) == 3

    hp_default = hs.default_hexapod()
    with pytest.raises(ValueError, match="non-empty"):
        hs.Hexapod(legs=())
    with pytest.raises(ValueError, match="duplicate leg name"):
        hs.Hexapod(legs=(hp_default.legs[0], hp_default.legs[0]))

    # CARBON-R15-5: _FrozenMapping is hashable -> frozen dataclasses Gait, PhaseSample, PreflightReport
    # support hash() cleanly.
    assert isinstance(hash(tripod), int)
    assert isinstance(hash(sample), int)
    assert isinstance(hash(rep_lfp), int)
    assert {tripod: 1}[tripod] == 1
    assert {sample: 2}[sample] == 2
    assert {rep_lfp: 3}[rep_lfp] == 3

    # CARBON-R15-6: inverse_kinematics and body_to_leg accept numbers.Real (Fraction / custom Real / numpy).
    leg_lf = hp_default.legs[0]
    neutral_lf = hp_default.neutral_foot(leg_lf)
    ik_ref = hs.inverse_kinematics(leg_lf, neutral_lf)
    frac_target = tuple(Fraction(v).limit_denominator(10_000) for v in neutral_lf)
    ik_frac = hs.inverse_kinematics(leg_lf, frac_target)  # type: ignore[arg-type]
    assert ik_frac.coxa == pytest.approx(ik_ref.coxa, abs=1e-4)
    assert ik_frac.femur == pytest.approx(ik_ref.femur, abs=1e-4)
    assert ik_frac.tibia == pytest.approx(ik_ref.tibia, abs=1e-4)
    real_target = tuple(_CustomReal(v) for v in neutral_lf)
    ik_real = hs.inverse_kinematics(leg_lf, real_target)  # type: ignore[arg-type]
    assert ik_real == pytest.approx(ik_ref, abs=1e-9)
    b2l_frac = hs.body_to_leg(leg_lf, frac_target)  # type: ignore[arg-type]
    b2l_ref = hs.body_to_leg(leg_lf, neutral_lf)
    assert b2l_frac.x == pytest.approx(b2l_ref.x, abs=1e-3)
    if np is not None:
        ik_np = hs.inverse_kinematics(
            leg_lf,
            (np.float64(neutral_lf.x), np.float64(neutral_lf.y), np.float64(neutral_lf.z)),
        )
        assert ik_np == pytest.approx(ik_ref, abs=1e-9)

    # OPUS-R15-4 (H10 mutant kill): PhaseSample.to_dict() sanitizes -inf margin_mm to None for
    # strict JSON compliance (allow_nan=False) on degenerate support-polygon gaits.
    all_swing = hs.Gait(
        "all_swing", Fraction(1, 10), dict.fromkeys(hs.LEG_ORDER, Fraction(0)), "all swing"
    )
    all_swing_rep = hs.simulate_gait(hp_default, all_swing, steps=12)
    none_margins = 0
    for s in all_swing_rep.samples:
        d = s.to_dict()
        json.dumps(d, allow_nan=False)
        if d["margin_mm"] is None:
            none_margins += 1
    assert none_margins > 0


def test_r17_uniform_numbers_real_overflow_safety_and_require_finite_pin() -> None:
    import numbers

    class _CustomReal(numbers.Real):
        def __init__(self, v: float) -> None:
            self._v = float(v)

        def __float__(self) -> float:
            return self._v

        def __trunc__(self) -> int:
            return int(self._v)

        def __floor__(self) -> int:
            return math.floor(self._v)

        def __ceil__(self) -> int:
            return math.ceil(self._v)

        def __round__(self, ndigits: int | None = None) -> Any:
            return round(self._v, ndigits)

        def __add__(self, o: Any) -> Any:
            return self._v + float(o)

        def __radd__(self, o: Any) -> Any:
            return float(o) + self._v

        def __neg__(self) -> Any:
            return -self._v

        def __pos__(self) -> Any:
            return +self._v

        def __mul__(self, o: Any) -> Any:
            return self._v * float(o)

        def __rmul__(self, o: Any) -> Any:
            return float(o) * self._v

        def __truediv__(self, o: Any) -> Any:
            return self._v / float(o)

        def __rtruediv__(self, o: Any) -> Any:
            return float(o) / self._v

        def __floordiv__(self, o: Any) -> Any:
            return self._v // float(o)

        def __rfloordiv__(self, o: Any) -> Any:
            return float(o) // self._v

        def __mod__(self, o: Any) -> Any:
            return self._v % float(o)

        def __rmod__(self, o: Any) -> Any:
            return float(o) % self._v

        def __pow__(self, o: Any) -> Any:
            return self._v ** float(o)

        def __rpow__(self, o: Any) -> Any:
            return float(o) ** self._v

        def __abs__(self) -> Any:
            return abs(self._v)

        def __eq__(self, o: object) -> bool:
            return self._v == o

        def __lt__(self, o: Any) -> bool:
            return self._v < float(o)

        def __le__(self, o: Any) -> bool:
            return self._v <= float(o)

    class _OverflowReal(_CustomReal):
        def __init__(self, *, negative: bool = False) -> None:
            self._neg = negative

        def __float__(self) -> float:
            raise OverflowError("int too large to convert to float")

        def __lt__(self, o: Any) -> bool:
            return self._neg

    hp = hs.default_hexapod()
    leg_lf = hp.legs[0]
    neutral_lf = hp.neutral_foot(leg_lf)
    b2l_ref = hs.body_to_leg(leg_lf, neutral_lf)

    # OPUS-R16-4 H5 mutant kill: exercise _require_finite's numbers.Real branch directly via
    # _CustomReal (and np.float32 when numpy is installed) through body_to_leg.
    b2l_real = hs.body_to_leg(leg_lf, tuple(_CustomReal(v) for v in neutral_lf))  # type: ignore[arg-type]
    assert b2l_real.x == pytest.approx(b2l_ref.x, abs=1e-9)
    assert b2l_real.y == pytest.approx(b2l_ref.y, abs=1e-9)
    assert b2l_real.z == pytest.approx(b2l_ref.z, abs=1e-9)
    assert hs._require_finite("x", _CustomReal(12.5)) == 12.5
    with pytest.raises(ValueError, match="overflows IEEE-754 float"):
        hs._require_finite("x", _OverflowReal())
    try:
        import numpy as np  # type: ignore[import-not-found]
    except ImportError:
        np = None
    if np is not None:
        b2l_f32 = hs.body_to_leg(
            leg_lf,
            (np.float32(neutral_lf.x), np.float32(neutral_lf.y), np.float32(neutral_lf.z)),
        )
        assert b2l_f32.x == pytest.approx(b2l_ref.x, abs=1e-3)

    # NEON-R16-7, CARBON-R16-6, OPUS-R16-2: uniform Fraction / numbers.Real / OverflowError safety.
    rep = hs.simulate_gait(hp, "tripod", steps=4, stride_mm=Fraction(60, 1))
    assert rep.stability_ok(Fraction(10, 1)) == rep.stability_ok(10.0)
    assert rep.stability_ok(_CustomReal(10.0)) == rep.stability_ok(10.0)
    assert rep.passed(Fraction(10, 1)) == rep.passed(10.0)
    assert rep.passed(_CustomReal(10.0)) == rep.passed(10.0)
    assert rep.stability_ok(_OverflowReal()) is False
    assert rep.passed(_OverflowReal()) is False
    for margin_arg in (Fraction(10, 1), _CustomReal(10.0), _OverflowReal()):
        payload = rep.to_dict(margin_arg)  # type: ignore[arg-type]
        json.dumps(payload, allow_nan=False)
    with pytest.raises(TypeError, match="required_margin_mm"):
        rep.stability_ok(True)

    gait_real = hs.Gait("custom", _CustomReal(0.5), dict.fromkeys(hs.LEG_ORDER, Fraction(0)), "real")  # type: ignore[arg-type]
    assert gait_real.duty_factor == 0.5
    assert hs.leg_phase(hs.GAITS["tripod"], "LF", _CustomReal(0.25)) == hs.leg_phase(  # type: ignore[arg-type]
        hs.GAITS["tripod"], "LF", 0.25
    )
    assert hs.foot_targets(hp, hs.GAITS["tripod"], _CustomReal(0.25)) == hs.foot_targets(  # type: ignore[arg-type]
        hp, hs.GAITS["tripod"], 0.25
    )
    with pytest.raises(ValueError, match="overflows IEEE-754 float"):
        hs.Gait("bad", _OverflowReal(), dict.fromkeys(hs.LEG_ORDER, Fraction(0)), "overflow")  # type: ignore[arg-type]

    assert hs._to_float_or_inf(_OverflowReal(negative=False)) == math.inf
    assert hs._to_float_or_inf(_OverflowReal(negative=True)) == -math.inf
    with pytest.raises(hs.UnreachableError):
        hs.inverse_kinematics(leg_lf, (_OverflowReal(), 0.0, 0.0))  # type: ignore[arg-type]
    assert hs.is_reachable(leg_lf, (_OverflowReal(), 0.0, 0.0)) is False  # type: ignore[arg-type]
    assert math.isnan(hs.stability_margin([(_OverflowReal(), 0.0), (4.0, 0.0), (0.0, 4.0)]))  # type: ignore[list-item]
    assert math.isnan(hs.stability_margin([(0.0, 0.0), (4.0, 0.0), (0.0, 4.0)], (_OverflowReal(), 0.0)))  # type: ignore[arg-type]


def test_r18_format_render_svg_overflow_real_and_nonfinite_mutant_kill() -> None:
    import numbers
    import xml.etree.ElementTree as ET
    from fractions import Fraction

    class _OverflowReal(numbers.Real):
        def __init__(self, *, negative: bool = False) -> None:
            self._neg = negative

        def __float__(self) -> float:
            raise OverflowError("int too large to convert to float")

        def __trunc__(self) -> int:
            return 0

        def __floor__(self) -> int:
            return 0

        def __ceil__(self) -> int:
            return 0

        def __round__(self, ndigits: int | None = None) -> int:
            return 0

        def __add__(self, o: Any) -> Any:
            return NotImplemented

        def __radd__(self, o: Any) -> Any:
            return NotImplemented

        def __neg__(self) -> Any:
            return _OverflowReal(negative=not self._neg)

        def __pos__(self) -> Any:
            return self

        def __mul__(self, o: Any) -> Any:
            return NotImplemented

        def __rmul__(self, o: Any) -> Any:
            return NotImplemented

        def __truediv__(self, o: Any) -> Any:
            return NotImplemented

        def __rtruediv__(self, o: Any) -> Any:
            return NotImplemented

        def __floordiv__(self, o: Any) -> Any:
            return NotImplemented

        def __rfloordiv__(self, o: Any) -> Any:
            return NotImplemented

        def __mod__(self, o: Any) -> Any:
            return NotImplemented

        def __rmod__(self, o: Any) -> Any:
            return NotImplemented

        def __pow__(self, o: Any) -> Any:
            return NotImplemented

        def __rpow__(self, o: Any) -> Any:
            return NotImplemented

        def __abs__(self) -> Any:
            return _OverflowReal(negative=False)

        def __eq__(self, o: object) -> bool:
            return False

        def __lt__(self, o: Any) -> bool:
            return self._neg

        def __le__(self, o: Any) -> bool:
            return self._neg

    hp = hs.default_hexapod()
    rep = hs.simulate_gait(hp, "tripod", steps=6)
    assert rep.stability_ok(0.0) is True and rep.passed(0.0) is True

    # OPUS-R17-4 X4 mutant kill: -inf, -(10**400), and NaN requirements MUST fail stability_ok & passed.
    for bad_nonfinite in (-math.inf, -(10**400), math.nan, math.inf, 10**400):
        assert rep.stability_ok(bad_nonfinite) is False, bad_nonfinite
        assert rep.passed(bad_nonfinite) is False, bad_nonfinite

    # NEON-R17-3: format_gait_report and render_svg normalize Fraction, huge int, and overflowing Real
    # consistently with GaitReport (never leaking OverflowError or TypeError).
    for margin_val in (
        Fraction(500, 1),
        10**400,
        -(10**400),
        _OverflowReal(negative=False),
        _OverflowReal(negative=True),
        math.nan,
    ):
        txt = hs.format_gait_report(hp, rep, required_margin_mm=margin_val)  # type: ignore[arg-type]
        assert "-> FAIL" in txt, (margin_val, txt)
        svg = hs.render_svg(hp, rep, required_margin_mm=margin_val)  # type: ignore[arg-type]
        assert hs._BAD in svg, margin_val
        ET.fromstring(svg.encode("utf-8"))

    for non_real in (True, "5.0"):
        with pytest.raises(TypeError, match="required_margin_mm"):
            hs.format_gait_report(hp, rep, required_margin_mm=non_real)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="required_margin_mm"):
            hs.render_svg(hp, rep, required_margin_mm=non_real)  # type: ignore[arg-type]


def test_r19_format_gait_report_consistency_and_c2_render_svg_mutant_kill() -> None:
    import dataclasses

    hp = hs.default_hexapod()
    rep_ok = hs.simulate_gait(hp, "tripod", steps=6)
    # Build an unstable gait report (CoM shifted outside the support polygon so min_margin_mm < 0).
    hp_bad = dataclasses.replace(hp, com_offset=(250.0, 0.0))
    rep_bad = hs.simulate_gait(hp_bad, "tripod", steps=6)
    assert rep_bad.min_margin_mm < 0.0

    # CARBON-R18-4: format_gait_report never prints self-contradictory "required > -5 mm -> FAIL"
    # or "required > -inf mm -> FAIL"; effective threshold is clamped to >= 0 mm for finite inputs
    # and flagged as non-finite otherwise.
    for neg_req in (-5.0, -0.0):
        txt_bad = hs.format_gait_report(hp_bad, rep_bad, required_margin_mm=neg_req)
        assert "required > 0 mm -> FAIL" in txt_bad, (neg_req, txt_bad)
        assert f"required > {neg_req:g} mm" not in txt_bad or neg_req == 0.0
        assert "required > -0 mm" not in txt_bad, txt_bad
        txt_ok = hs.format_gait_report(hp, rep_ok, required_margin_mm=neg_req)
        assert "required > 0 mm -> PASS" in txt_ok, (neg_req, txt_ok)
        assert "required > -0 mm" not in txt_ok, txt_ok

    # OPUS-R18-5 (C2 mutant kill) & CARBON-R18-4: non-finite margins produce explicit non-finite
    # diagnostics in BOTH format_gait_report() and render_svg().
    for nf_val, nf_label in (
        (math.nan, "nan"),
        (math.inf, "inf"),
        (-math.inf, "-inf"),
        (10**400, "inf"),
        (-(10**400), "-inf"),
    ):
        txt_nf = hs.format_gait_report(hp, rep_ok, required_margin_mm=nf_val)  # type: ignore[arg-type]
        assert f"invalid required margin ({nf_label} mm, non-finite) -> FAIL" in txt_nf, (
            nf_val,
            txt_nf,
        )
        assert "required > -inf mm" not in txt_nf and "required > nan mm" not in txt_nf
        svg_nf = hs.render_svg(hp, rep_ok, required_margin_mm=nf_val)  # type: ignore[arg-type]
        assert f"required stability margin ({nf_label} mm) is not finite" in svg_nf, (
            nf_val,
            svg_nf,
        )


def test_r20_to_dict_clamped_req_and_render_svg_nonfinite_and_ties() -> None:
    import dataclasses

    hp = hs.default_hexapod()
    rep_ok = hs.simulate_gait(hp, "tripod", steps=6)
    hp_bad = dataclasses.replace(hp, com_offset=(79.0, 0.0))
    rep_bad = hs.simulate_gait(hp_bad, "tripod", steps=6)
    assert rep_bad.min_margin_mm < 0.0

    # NEON-R19-6 & CARBON-R19-9: GaitReport.to_dict clamps negative & -0.0 required_margin_mm to +0.0.
    for neg_req in (-5.0, -0.0):
        d_bad = rep_bad.to_dict(neg_req)
        assert d_bad["required_margin_mm"] == 0.0
        assert math.copysign(1.0, d_bad["required_margin_mm"]) == 1.0
        assert d_bad["stability_ok"] is False and d_bad["passed"] is False
        d_ok = rep_ok.to_dict(neg_req)
        assert d_ok["required_margin_mm"] == 0.0
        assert math.copysign(1.0, d_ok["required_margin_mm"]) == 1.0
        assert d_ok["stability_ok"] is True

    # NEON-R19-6: render_svg reports BOTH unstable CoM AND non-finite threshold independently.
    for nf_val, nf_label in ((math.nan, "nan"), (-math.inf, "-inf")):
        svg_both = hs.render_svg(hp_bad, rep_bad, required_margin_mm=nf_val)
        assert "CoM leaves the support polygon: not statically stable" in svg_both
        assert f"required stability margin ({nf_label} mm) is not finite" in svg_both

    # CARBON-R19-9: exact margin equality uses "does not exceed" with full :g precision on ties.
    tie_req = rep_ok.min_margin_mm
    assert not rep_ok.stability_ok(tie_req)
    svg_tie = hs.render_svg(hp, rep_ok, required_margin_mm=tie_req)
    assert "is below" not in svg_tie
    assert f"margin {tie_req:g} mm does not exceed required {tie_req:g} mm" in svg_tie


def test_r23_degree_reduction_and_vertical_load_share_strict_validation() -> None:
    # NEON-4: exact 360-degree multiples produce zero FK / gait stability drift.
    base_hp = hs.default_hexapod()
    base_leg = dataclasses.replace(base_hp.legs[0], mount_yaw_deg=0.0)
    base_angles = hs.JointAngles(0.1, -0.2, -1.0)
    ref_foot = hs.forward_kinematics(base_leg, base_angles)
    ref_gait = hs.simulate_gait(base_hp, "tripod", steps=12, heading_deg=0.0)
    ref_svg = hs.render_svg(base_hp, ref_gait)

    for big_deg in (3.6e14, 3.6e16, 3.6e17, -3.6e17):
        shifted_leg = dataclasses.replace(base_leg, mount_yaw_deg=big_deg)
        shifted_foot = hs.forward_kinematics(shifted_leg, base_angles)
        dist = math.hypot(
            shifted_foot.x - ref_foot.x,
            shifted_foot.y - ref_foot.y,
            shifted_foot.z - ref_foot.z,
        )
        assert dist < 1e-12, (big_deg, dist)

        g_big = hs.simulate_gait(base_hp, "tripod", steps=12, heading_deg=big_deg)
        assert abs(g_big.min_margin_mm - ref_gait.min_margin_mm) < 1e-12, (
            big_deg,
            g_big.min_margin_mm,
            ref_gait.min_margin_mm,
        )
        assert hs.render_svg(base_hp, g_big) == ref_svg

    # NEON-4: vertical_load_share rejects bytearray, memoryview, sets, and 3-tuples.
    good_feet = [(0.0, 0.0), (100.0, 0.0), (50.0, 100.0)]
    good_com = (50.0, 30.0)
    assert len(hs.vertical_load_share(good_feet, good_com, 10.0)) == 3
    for bad_com in (bytearray([50, 30]), memoryview(b"\x32\x1e"), (50.0, 30.0, 0.0), {50.0, 30.0}):
        with pytest.raises(TypeError):
            hs.vertical_load_share(good_feet, bad_com, 10.0)  # type: ignore[arg-type]
    for bad_feet in (
        [bytearray([0, 0]), (100.0, 0.0), (50.0, 100.0)],
        [(0.0, 0.0, 1.0), (100.0, 0.0), (50.0, 100.0)],
        set(good_feet),
        bytearray([1, 2, 3]),
    ):
        with pytest.raises(TypeError):
            hs.vertical_load_share(bad_feet, good_com, 10.0)  # type: ignore[arg-type]


def test_r24_det3_and_sequence_buffer_guards() -> None:
    # CARBON-5 (kills M5 det3 mutant): det3 rejects bytearray, memoryview, and range for m and m[i].
    for bad_m in (
        bytearray(),
        memoryview(b""),
        range(0),
        bytearray(b"\x01\x02\x03"),
        memoryview(b"\x01\x02\x03"),
        range(3),
    ):
        with pytest.raises(TypeError, match="m must be a 3x3 numeric matrix"):
            hs.det3(bad_m)  # type: ignore[arg-type]
    for bad_row in (
        bytearray(),
        memoryview(b""),
        range(0),
        bytearray(b"\x01\x02\x03"),
        memoryview(b"\x01\x02\x03"),
        range(3),
    ):
        with pytest.raises(TypeError, match=r"m\[0\] must be a 3-element row"):
            hs.det3([bad_row, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)])  # type: ignore[list-item]

    # CARBON-5: PowerDesign, Hexapod, design_from_dict, and preflight reject bytearray/memoryview/range.
    base_design = hs.recommended_design()
    for bad_seq in (bytearray(), memoryview(b""), range(0)):
        with pytest.raises(TypeError):
            dataclasses.replace(base_design, gpio=bad_seq)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            dataclasses.replace(base_design, rails=bad_seq)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            hs.Hexapod(legs=bad_seq)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            hs.preflight(base_design, gaits=bad_seq)  # type: ignore[arg-type]
        d = hs.design_to_dict(base_design)
        d["gpio"] = bad_seq
        with pytest.raises(ValueError, match="gpio"):
            hs.design_from_dict(d)
        d_rails = hs.design_to_dict(base_design)
        d_rails["rails"] = bad_seq
        with pytest.raises(ValueError, match="rails"):
            hs.design_from_dict(d_rails)
        d2 = hs.design_to_dict(base_design)
        d2["rails"][0]["legs"] = bad_seq
        with pytest.raises(ValueError, match="legs"):
            hs.design_from_dict(d2)


def test_r25_exact_qp_vertical_load_share_and_phase_sample_immutability() -> None:
    # CARBON-5: 11-point stable convex hull (margin > 0) must solve to exact minimum-norm KKT optimum.
    pts_11 = [
        (91.1, -1.1),
        (28.1, -50.5),
        (-85.6, -87.7),
        (-52.0, -32.5),
        (36.3, -75.2),
        (80.0, 89.7),
        (72.3, 45.7),
        (-35.6, -80.8),
        (75.8, -96.4),
        (72.5, 50.3),
        (-95.2, 51.4),
    ]
    com = (80.0, 80.0)
    assert hs.stability_margin(pts_11, com) > 1.0
    loads_11 = hs.vertical_load_share(pts_11, com, 10.0)
    assert len(loads_11) == 11
    assert min(loads_11) >= 0.0
    assert sum(loads_11) == pytest.approx(10.0, abs=1e-9)
    assert sum((x - com[0]) * f for (x, _), f in zip(pts_11, loads_11)) == pytest.approx(0.0, abs=1e-9)
    assert sum((y - com[1]) * f for (_, y), f in zip(pts_11, loads_11)) == pytest.approx(0.0, abs=1e-9)
    # Adding a grounded foot cannot increase the optimal L2 norm^2 vs any 10-point subset.
    loads_10 = hs.vertical_load_share(pts_11[:1] + pts_11[2:], com, 10.0)
    assert sum(f * f for f in loads_11) <= sum(f * f for f in loads_10) + 1e-9
    # Verify exact KKT dual optimality on active set.
    active = [i for i, f in enumerate(loads_11) if f > 1e-9]
    assert len(active) >= 3
    sub_x = [pts_11[i][0] - com[0] for i in active]
    sub_y = [pts_11[i][1] - com[1] for i in active]
    n_a = float(len(active))
    sx, sy = sum(sub_x), sum(sub_y)
    sxx = sum(x * x for x in sub_x)
    syy = sum(y * y for y in sub_y)
    sxy = sum(x * y for x, y in zip(sub_x, sub_y))
    lam0, lam1, lam2 = hs._solve3(((n_a, sx, sy), (sx, sxx, sxy), (sy, sxy, syy)), (10.0, 0.0, 0.0))
    for i, (px, py) in enumerate(pts_11):
        kkt_f = max(0.0, lam0 + lam1 * (px - com[0]) + lam2 * (py - com[1]))
        assert loads_11[i] == pytest.approx(kkt_f, abs=1e-7)

    # count > 10 degenerate boundary faces (on 2-foot edge, on 4-collinear-foot edge, on vertex, outside hull).
    pts_edge = [
        (-50.0, 0.0),
        (-20.0, 0.0),
        (20.0, 0.0),
        (50.0, 0.0),
        (-40.0, 30.0),
        (0.0, 50.0),
        (40.0, 30.0),
        (-30.0, 60.0),
        (30.0, 60.0),
        (-10.0, 70.0),
        (10.0, 70.0),
    ]
    edge_loads = hs.vertical_load_share(pts_edge, (0.0, 0.0), 12.0)
    assert sum(edge_loads) == pytest.approx(12.0, abs=1e-9)
    assert sum(edge_loads[:4]) == pytest.approx(12.0, abs=1e-9)
    assert all(f == pytest.approx(3.0, abs=1e-6) for f in edge_loads[:4])
    assert all(f == pytest.approx(0.0, abs=1e-9) for f in edge_loads[4:])

    vtx_loads = hs.vertical_load_share(pts_edge, (-50.0, 0.0), 10.0)
    assert vtx_loads[0] == pytest.approx(10.0, abs=1e-9)
    assert sum(vtx_loads[1:]) == pytest.approx(0.0, abs=1e-9)

    with pytest.raises(ValueError, match="no non-negative static equilibrium"):
        hs.vertical_load_share(pts_edge, (0.0, -5.0), 10.0)

    # NEON-R24-8: _FrozenMapping rejects non-Mapping sequences, and PhaseSample validates & freezes internals.
    with pytest.raises(TypeError, match="Mapping"):
        hs._FrozenMapping([("a", 1)])  # type: ignore[arg-type]

    sample_ok = hs.PhaseSample(
        phase=0.25,
        contacts=["LF", "RM", "LR"],  # type: ignore[arg-type]
        feet={"LF": hs.Vec3(1.0, 2.0, 3.0)},
        angles={"LF": hs.JointAngles(0.0, 0.1, -0.2)},
        hull=[[0.0, 0.0], [10.0, 0.0], [0.0, 10.0]],  # type: ignore[arg-type]
        margin_mm=1.5,
        loads_n={"LF": 3.0},
        femur_torque_nm={"LF": 0.1},
        tibia_torque_nm={"LF": 0.05},
        left_limit=False,
    )
    assert isinstance(sample_ok.contacts, tuple)
    assert isinstance(sample_ok.hull, tuple) and all(isinstance(pt, tuple) for pt in sample_ok.hull)
    with pytest.raises(TypeError):
        hs.PhaseSample(
            phase=True,  # type: ignore[arg-type]
            contacts=(),
            feet={},
            angles={},
            hull=(),
            margin_mm=0.0,
            loads_n={},
            femur_torque_nm={},
            tibia_torque_nm={},
        )
    with pytest.raises(ValueError):
        hs.PhaseSample(
            phase=0.0,
            contacts=(),
            feet={},
            angles={},
            hull=(),
            margin_mm=float("nan"),
            loads_n={},
            femur_torque_nm={},
            tibia_torque_nm={},
        )
    with pytest.raises(TypeError):
        hs.PhaseSample(
            phase=0.0,
            contacts=(),
            feet={"LF": [1.0, 2.0, 3.0]},  # type: ignore[dict-item]
            angles={},
            hull=(),
            margin_mm=0.0,
            loads_n={},
            femur_torque_nm={},
            tibia_torque_nm={},
        )


def test_r26_equilibrated_qp_scale_invariance_boundary_tol_weak_duality_and_preflight_freeze() -> None:
    # 1. NEON-R25-3 & CARBON-R25-3: scale- and rotation-invariant load sharing across extreme scales
    #    (1e-12 to 1e100, zero OverflowError) and narrow stances.
    for s in (1e-12, 1e-5, 1e-4, 1e-3, 1.0, 200.0, 2e6, 1e7, 1e52, 1e100):
        tri = [(s, 0.0), (-0.5 * s, 0.8660254037844386 * s), (-0.5 * s, -0.8660254037844386 * s)]
        tri_loads = hs.vertical_load_share(tri, (0.0, 0.0), 12.0)
        assert all(f == pytest.approx(4.0, rel=1e-9) for f in tri_loads), (s, tri_loads)

        feet4 = [(s, 0.0), (-0.5 * s, 0.8660254 * s), (-0.5 * s, -0.8660254 * s), (0.5 * s, 0.5 * s)]
        loads4 = hs.vertical_load_share(feet4, (0.0, 0.0), 20.0)
        assert [round(v, 3) for v in loads4] == [4.0, 4.845, 7.155, 4.0], (s, loads4)

    narrow = [(-100.0, -0.01), (100.0, -0.01), (100.0, 0.01), (-100.0, 0.01)]
    narrow_loads = hs.vertical_load_share(narrow, (0.0, 0.0), 10.0)
    assert all(f == pytest.approx(2.5, abs=1e-9) for f in narrow_loads), narrow_loads

    ang = 0.7
    ct, st = math.cos(ang), math.sin(ang)
    rot_narrow = [(x * ct - y * st, x * st + y * ct) for x, y in narrow]
    rot_loads = hs.vertical_load_share(rot_narrow, (0.0, 0.0), 10.0)
    assert all(f == pytest.approx(2.5, abs=1e-9) for f in rot_loads), rot_loads

    # _solve3 equilibrates rows/columns cleanly without OverflowError at 1e150.
    sol3 = hs._solve3(((4.0, 0.0, 0.0), (0.0, 4e150, 0.0), (0.0, 0.0, 4e150)), (8.0, 0.0, 0.0))
    assert sol3 == pytest.approx((2.0, 0.0, 0.0))

    # 2. NEON-R25-7: strictly outside-hull CoM (margin = -1e-4 mm on 100 mm hull) must raise ValueError.
    tri_100 = [(100.0, 0.0), (-50.0, 86.60254), (-50.0, -86.60254)]
    assert hs.stability_margin(tri_100, (-50.0001, 0.0)) < 0.0
    with pytest.raises(ValueError, match="no non-negative static equilibrium"):
        hs.vertical_load_share(tri_100, (-50.0001, 0.0), 10.0)

    quad_100 = [(100.0, 0.0), (0.0, 50.0), (-50.0, 86.60254), (-50.0, -86.60254)]
    with pytest.raises(ValueError, match="no non-negative static equilibrium"):
        hs.vertical_load_share(quad_100, (-50.0001, 0.0), 10.0)

    # Exact boundary edge still solves cleanly.
    on_edge = hs.vertical_load_share(tri_100, (-50.0, 0.0), 10.0)
    assert on_edge == pytest.approx([0.0, 5.0, 5.0], abs=1e-9)

    # 3. NEON-R25-8: direct unit test pinning weak-duality early exit in _solve_load_share_qp_dual_newton.
    ux_out = [-1.0, -0.4, 0.4, 1.0, 0.0]
    uy_out = [0.1, 0.1, 0.1, 0.1, 1.0]
    loads_wd, certified_infeasible = hs._solve_load_share_qp_dual_newton(
        ux_out, uy_out, 10.0, 1e-8 * 10.0
    )
    assert loads_wd is None and certified_infeasible is True

    # 4. NEON-R25-7: PreflightReport freezes gaits and findings tuples against caller mutation.
    gaits_mut = ["tripod"]
    findings_mut = [hs.Finding("PASS", "power", "rail", "ok")]
    pr = hs.PreflightReport("demo", gaits_mut, findings_mut, {"a": 1.0})  # type: ignore[arg-type]
    gaits_mut.append("MUTATED")
    findings_mut.append(hs.Finding("FAIL", "x", "y", "z"))
    assert isinstance(pr.gaits, tuple) and pr.gaits == ("tripod",)
    assert isinstance(pr.findings, tuple) and len(pr.findings) == 1
    with pytest.raises(TypeError):
        hs.PreflightReport("demo", "tripod", (), {})  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        hs.PreflightReport("demo", ("tripod",), ["not-a-finding"], {})  # type: ignore[list-item]


def test_r27_narrow_outside_hull_qp_and_collinearity_mutant_kills() -> None:
    # 1. NEON-R26-6: narrow outside-hull polygons (aspect <= 1e-6, axis-aligned and rotated)
    #    must report outside-hull infeasibility, never 'collinear support feet'.
    for ar in (1e-6, 1e-7, 1e-8):
        for ang in (0.0, 0.65):
            ct, st = math.cos(ang), math.sin(ang)
            raw = [(-1.0, 1.0), (1.0, 1.0), (-1.0, 1.0 + ar), (1.0, 1.0 + ar)]
            feet = [(x * ct - y * st, x * st + y * ct) for x, y in raw]
            with pytest.raises(ValueError, match="no non-negative static equilibrium"):
                hs.vertical_load_share(feet, (0.0, 0.0), 10.0)
    ux_n = [-1.0 / (1.0 + 1e-6), 1.0 / (1.0 + 1e-6), -1.0 / (1.0 + 1e-6), 1.0 / (1.0 + 1e-6)]
    uy_n = [1.0 / (1.0 + 1e-6), 1.0 / (1.0 + 1e-6), 1.0, 1.0]
    loads_n, cert_n = hs._solve_load_share_qp_dual_newton(ux_n, uy_n, 10.0, 1e-7)
    assert loads_n is None and cert_n is True

    # 2. OPUS-R26-F9 (HX4 kill): duplicate-foot tripod & 1e-12 sliver must raise collinearity ValueError.
    foot_a = (8.755201399647117, 98.68925811603171)
    foot_b = (-66.02922768088119, -64.04295176431438)
    with pytest.raises(ValueError, match="collinear support feet"):
        hs.vertical_load_share(
            [foot_a, foot_a, foot_b],
            (18.511570626104714, -39.98584171784702),
            0.7921361462040265,
        )

    ct30, st30 = math.cos(math.radians(30.0)), math.sin(math.radians(30.0))
    sliver_1e12 = [
        (x * ct30 - y * st30, x * st30 + y * ct30)
        for x, y in ((-100.0, -1e-10), (100.0, -1e-10), (100.0, 1e-10), (-100.0, 1e-10))
    ]
    with pytest.raises(ValueError, match="collinear support feet"):
        hs.vertical_load_share(sliver_1e12, (0.0, 0.0), 10.0)

    # 3. HX9 kill: principal-axis rotation keeps rotated 1e-9 aspect-ratio slivers O(1) conditioned.
    sliver_1e9 = [
        (x * ct30 - y * st30, x * st30 + y * ct30)
        for x, y in ((-100.0, -1e-7), (100.0, -1e-7), (100.0, 1e-7), (-100.0, 1e-7))
    ]
    loads = hs.vertical_load_share(sliver_1e9, (0.0, 0.0), 12.0)
    assert all(f == pytest.approx(3.0, rel=1e-7) for f in loads), loads



