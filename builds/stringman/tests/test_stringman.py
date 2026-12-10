"""Stringman (Neufangled Arpeggio) build suite tests.

Covers the shared 13-column BOM (exact $631.05 total, the Foxtech motor trap, no
BNO085 IMU), the manual and order schedule, and the stdlib CDPR room calculator:
exact statics with a force residual under 1e-9 N, min-max optimality, the 28 N
brake near the ceiling, the ceiling-fan rule, cut lengths, and well-formed SVG.
"""

from __future__ import annotations

import csv
import importlib.util
import io
import itertools
import json
import math
import random
import re
import sys
import xml.etree.ElementTree as ET
from decimal import Decimal
from pathlib import Path

import pytest

BUILD_DIR = Path(__file__).resolve().parents[1]
BOM_PATH = BUILD_DIR / "bom.csv"
MANUAL_PATH = BUILD_DIR / "STRINGMAN-BUILD.md"
SCHEDULE_PATH = BUILD_DIR / "ORDER_SCHEDULE.md"
CALCULATOR_PATH = BUILD_DIR / "tools" / "room_calculator.py"
EXAMPLE_SVG_PATH = BUILD_DIR / "examples" / "example-room-plan.svg"

BOM_HEADERS = [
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
BOM_TOTAL = Decimal("631.05")
VERIFIED_MAJOR_LINES = {
    "4x DM-H6215 motors via the BOM's Foxtech link": (("SM-01",), Decimal("244.00")),
    "cameras (2x Camera Module 3 + 1x Wide)": (("SM-05",), Decimal("97.00")),
    "Pi boards (2x 3A+ + 1x Zero 2 W)": (("SM-03", "SM-04"), Decimal("65.00")),
    "Neufangled custom PCBs and wires set": (("SM-02",), Decimal("55.00")),
    "STS3215 gripper servos": (("SM-06",), Decimal("40.00")),
    "two 24 V 5 A supplies": (("SM-07",), Decimal("39.40")),
    "microSD cards": (("SM-08",), Decimal("32.40")),
}
REMAINDER_TOTAL = Decimal("58.25")
WAVES = {
    "0": ("SM-01", "SM-02", "SM-06", "SM-07", "SM-09", "SM-10", "SM-11", "SM-14"),
    "1": ("SM-03", "SM-04", "SM-05", "SM-08", "SM-12", "SM-13"),
}
SVG_NS = "{http://www.w3.org/2000/svg}"
EXAMPLE_ROOM = {"length_m": 4.27, "width_m": 3.66, "height_m": 2.44}
TEST_ROOMS = (
    EXAMPLE_ROOM,
    {"length_m": 3.2, "width_m": 5.1, "height_m": 2.7},
    {"length_m": 7.5, "width_m": 6.0, "height_m": 3.6, "ceiling_fan_blade_z_m": 3.0},
)
PERSONAL_PATH_NEEDLES = ("/" + "Users" + "/", "/" + "home" + "/", "C:" + "\\" + "Users")


def _load_calculator():
    name = "stringman_room_calculator"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, CALCULATOR_PATH)
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # dataclasses resolve their module through sys.modules
    spec.loader.exec_module(module)
    return module


rc = _load_calculator()


# --------------------------------------------------------------------------- fixtures


@pytest.fixture(scope="module")
def bom_rows() -> list[dict[str, str]]:
    with BOM_PATH.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle, strict=True))


@pytest.fixture(scope="module")
def bom_by_id(bom_rows: list[dict[str, str]]) -> dict[str, dict[str, str]]:
    return {row["id"]: row for row in bom_rows}


@pytest.fixture(scope="module")
def manual() -> str:
    return MANUAL_PATH.read_text(encoding="utf-8")


@pytest.fixture(scope="module")
def schedule() -> str:
    return SCHEDULE_PATH.read_text(encoding="utf-8")


@pytest.fixture(scope="module")
def example_analysis():
    return rc.analyze(rc.RoomSpec(**EXAMPLE_ROOM))


def _interior_points(spec, count: int, seed: int) -> list[tuple[float, float, float]]:
    """Seeded hub positions inside the room, from floor reach to 2 cm under the anchor plane."""
    rng = random.Random(seed)
    margin = 0.02
    return [
        (
            rng.uniform(margin, spec.length_m - margin),
            rng.uniform(margin, spec.width_m - margin),
            rng.uniform(spec.floor_reach_z_m, spec.anchor_z_m - 0.02),
        )
        for _ in range(count)
    ]


def _independent_residual(hub, exits, tensions, weight_n: float) -> float:
    """||sum T_i u_i - [0, 0, W]|| recomputed from raw geometry, not from the solver's matrix."""
    force = [0.0, 0.0, -weight_n]
    for exit_point, tension in zip(exits, tensions):
        length = math.dist(exit_point, hub)
        for axis in range(3):
            force[axis] += tension * (exit_point[axis] - hub[axis]) / length
    return math.hypot(*force)


# --------------------------------------------------------------------------- BOM


def test_bom_header_is_the_shared_13_column_schema(bom_rows: list[dict[str, str]]) -> None:
    first_line = BOM_PATH.read_text(encoding="utf-8").split("\n", 1)[0]
    assert first_line == ",".join(BOM_HEADERS)
    assert list(bom_rows[0]) == BOM_HEADERS
    assert len(BOM_HEADERS) == 13


def test_bom_round_trips_as_strict_rfc4180_csv() -> None:
    text = BOM_PATH.read_text(encoding="utf-8")
    rows = list(csv.reader(io.StringIO(text, newline=""), strict=True))
    assert all(len(row) == len(BOM_HEADERS) for row in rows)
    rewritten = io.StringIO()
    csv.writer(rewritten, quoting=csv.QUOTE_MINIMAL, lineterminator="\n").writerows(rows)
    assert rewritten.getvalue() == text, "quoting or line endings drift from minimal RFC-4180"
    assert any('"' in line for line in text.splitlines()), "fields with commas must be quoted"


def test_bom_line_totals_are_exact_and_sum_to_631_05(bom_rows: list[dict[str, str]]) -> None:
    total = Decimal(0)
    for row in bom_rows:
        assert re.fullmatch(r"\d+\.\d{2}", row["unit_usd"]), row["id"]
        assert re.fullmatch(r"\d+\.\d{2}", row["line_usd"]), row["id"]
        expected = f"{round(float(row['qty']) * float(row['unit_usd']), 2):.2f}"
        assert row["line_usd"] == expected, row["id"]
        exact = (Decimal(row["qty"]) * Decimal(row["unit_usd"])).quantize(Decimal("0.01"))
        assert Decimal(row["line_usd"]) == exact, row["id"]
        total += Decimal(row["line_usd"])
    assert total == BOM_TOTAL


def test_bom_matches_every_verified_major_line(bom_by_id: dict[str, dict[str, str]]) -> None:
    major_ids: set[str] = set()
    for label, (ids, amount) in VERIFIED_MAJOR_LINES.items():
        assert sum(Decimal(bom_by_id[rid]["line_usd"]) for rid in ids) == amount, label
        major_ids.update(ids)
    remainder = [row for rid, row in bom_by_id.items() if rid not in major_ids]
    assert sum(Decimal(row["line_usd"]) for row in remainder) == REMAINDER_TOTAL
    labeled = [row for row in remainder if row["category"] == "remainder"]
    assert sum(Decimal(row["line_usd"]) for row in labeled) == REMAINDER_TOTAL
    items = " ".join(row["item"] for row in labeled).lower()
    for part in ("slip ring", "vl53l1", "force-sensing resistor", "braided", "petg", "hardware"):
        assert part in items, part


def test_bom_rows_are_well_formed(bom_rows: list[dict[str, str]]) -> None:
    ids = [row["id"] for row in bom_rows]
    assert len(ids) == len(set(ids))
    for row in bom_rows:
        assert re.fullmatch(r"SM-\d{2}", row["id"])
        assert float(row["qty"]) > 0
        assert int(row["lead_time_days"]) >= 0
        assert row["url"].startswith("https://")
        assert row["item"]
        assert row["vendor"]
        assert row["status"] in {"not_ordered", "reused_from_so101"}
        if row["status"] == "reused_from_so101":
            assert row["unit_usd"] == "0.00"
            assert row["line_usd"] == "0.00"
            assert "so101" in row["shared_with"].split(";")


def test_nothing_is_marked_as_bought(bom_rows: list[dict[str, str]]) -> None:
    paid = [row for row in bom_rows if Decimal(row["line_usd"]) > 0]
    assert paid
    assert all(row["status"] == "not_ordered" for row in paid)


def test_foxtech_motor_trap_is_flagged(bom_by_id: dict[str, dict[str, str]], manual: str) -> None:
    motors = bom_by_id["SM-01"]
    assert motors["part_number"] == "DM-H6215"
    assert motors["qty"] == "4"
    assert motors["unit_usd"] == "61.00"
    assert motors["line_usd"] == "244.00"
    assert "Foxtech" in motors["vendor"]
    trap = motors["trap_warning"]
    retail = re.search(r"~\$(\d+) each", trap)
    assert retail is not None
    extra = int(motors["qty"]) * (int(retail.group(1)) - 61)
    assert extra == 120
    assert f"+${extra}" in trap
    assert "$61" in trap
    for needle in ("Foxtech", "$61", "$91", "+$120", "$244"):
        assert needle in manual, needle


def test_bom_flags_known_hardware_traps(bom_by_id: dict[str, dict[str, str]]) -> None:
    expected = {
        "SM-02": "BNO085",
        "SM-04": "Zero W",
        "SM-05": "Wide",
        "SM-06": "variant",
        "SM-07": "12 V",
        "SM-10": "VL53L0X",
        "SM-12": "monofilament",
        "SM-13": "PLA",
        "SM-14": "drywall",
    }
    for rid, needle in expected.items():
        assert needle in bom_by_id[rid]["trap_warning"], rid


def test_arpeggio_bom_has_no_bno085_imu(bom_rows: list[dict[str, str]]) -> None:
    for row in bom_rows:
        bought = f"{row['category']} {row['item']} {row['part_number']}"
        assert "BNO085" not in bought.upper(), row["id"]
        assert not re.search(r"\bIMU\b", bought, flags=re.IGNORECASE), row["id"]
    items = " ".join(row["item"] for row in bom_rows)
    for sensor in ("VL53L1X", "Force-sensing resistor", "Camera Module 3 Wide", "AprilTag"):
        assert sensor in items, sensor


# --------------------------------------------------------------------------- documents


def test_manual_records_route_sensing_correction_and_site_rules(manual: str) -> None:
    for needle in (
        "$631.05",
        "$634.05",
        "$965",
        "$795",
        "$655",
        "$55",
        "BNO085",
        "pilot",
        "VL53L1",
        "FSR",
        "AprilTag",
        "1080p",
        "DM-H6215",
        "28 N",
        "Owen Hall",
        "studs",
        "guest",
        "mDNS",
        "13 cm",
        "blade height",
        "Dec 17",
        "Jan 11",
        "slip ring",
        "30 AWG",
        "FEP",
        "Pi Zero 2 W",
        "Pi 3A+",
        "stringman-headless",
        "Kalman",
        "pendulum",
        "LeRobot",
        "MCP",
        "MuJoCo",
        "638 g",
        "50 cm",
        "2.2 kg",
    ):
        assert needle in manual, needle
    assert "Nothing has been ordered" in manual


def test_manual_quotes_current_calculator_numbers(manual: str, example_analysis) -> None:
    a = example_analysis
    a22 = rc.analyze(rc.RoomSpec(**EXAMPLE_ROOM, payload_kg=2.2))
    a22_fan = rc.analyze(
        rc.RoomSpec(**EXAMPLE_ROOM, payload_kg=2.2, ceiling_fan_blade_z_m=2.10)
    )
    v_15w = next(v for w, v, _ in a.power.loads if w == 15.0)
    assert v_15w is not None
    assert a.center.max_hub_z_m is not None
    assert a22.center.max_hub_z_m is not None
    first_z = 0.5 * (a.spec.floor_reach_z_m + a.center.max_hub_z_m)
    for needle in (
        f"{a.center.floor_payload_capacity_kg:.2f} kg",
        f"{rc._floor_mm(a.center.max_hub_z_m):.3f} m",
        f"{a.braided_to_cut_m:.2f} m",
        f"{a.power_line_min_direct_m:.2f} m",
        f"{a.power_line_min_routed_m:.2f} m",
        f"{a.pendulum_period_s:.2f} s",
        f"{100 * a.floor.published_ok_fraction:.0f}%",
        # RB-OPUS-R3-15(a): pin the 7 additional calculator-derived manual numbers in context
        f"drops to {rc._floor_mm(a22.center.max_hub_z_m):.3f} m",
        f"({a.spec.anchor_z_m:.2f} m in the example room)",
        (
            f"falls from {100 * a22.workspace.fraction(rc.STATUS_OK):.1f}% "
            f"to {100 * a22_fan.workspace.fraction(rc.STATUS_OK):.1f}%"
        ),
        (
            f"falls from {a22.center.floor_payload_capacity_kg:.2f} kg "
            f"to {a22_fan.center.floor_payload_capacity_kg:.2f} kg"
        ),
        f"the gripper sees {v_15w:.2f} V",
        f"hub near {first_z:.2f} m",
        (
            f"goes from {100 * a.floor.spec_ok_fraction:.0f}% bare "
            f"to {100 * a.floor.published_ok_fraction:.0f}% with 2.2 kg"
        ),
    ):
        assert needle in manual, needle


def test_order_schedule_waves_cover_the_bom(
    schedule: str, bom_by_id: dict[str, dict[str, str]]
) -> None:
    sections = {}
    for chunk in re.split(r"^## ", schedule, flags=re.MULTILINE):
        match = re.match(r"Wave (\d)", chunk)
        if match:
            sections[match.group(1)] = chunk
    assert set(sections) == set(WAVES)
    for wave, ids in WAVES.items():
        for rid in ids:
            assert rid in sections[wave], (wave, rid)
        subtotal = sum(Decimal(bom_by_id[rid]["line_usd"]) for rid in ids)
        assert f"${subtotal:,.2f}" in sections[wave], (wave, subtotal)
    for rid in WAVES["0"]:
        assert re.search(r"AliExpress|Foxtech|Neufangled|Seeed", bom_by_id[rid]["vendor"]), rid
    assigned = {rid for ids in WAVES.values() for rid in ids}
    carried = {rid for rid, row in bom_by_id.items() if row["status"] == "reused_from_so101"}
    assert assigned | carried == set(bom_by_id)
    assert not assigned & carried
    for rid in carried:
        assert rid in schedule
    for needle in ("$631.05", "$634.05", "Dec 17", "Jan 11", "Owen Hall", "estimate"):
        assert needle in schedule, needle


def test_no_personal_paths_in_build_files() -> None:
    files = [
        path
        for path in BUILD_DIR.rglob("*")
        if path.is_file() and "__pycache__" not in path.parts and path.suffix != ".pyc"
    ]
    assert len(files) >= 8
    for path in files:
        data = path.read_bytes()
        for needle in PERSONAL_PATH_NEEDLES:
            assert needle.encode() not in data, path.name


def test_manual_report_excerpt_matches_the_calculator(manual: str, example_analysis) -> None:
    match = re.search(
        r"Excerpt of the example-room report[^\n]*\n\n```text\n(.*?)\n```", manual, flags=re.DOTALL
    )
    assert match is not None
    report_lines = set(rc.report_text(example_analysis).splitlines())
    excerpt = [line for line in match.group(1).splitlines() if line.strip()]
    assert len(excerpt) >= 20
    missing = [line for line in excerpt if line not in report_lines]
    assert not missing, missing


# --------------------------------------------------------------------------- geometry


def test_mount_coordinates_and_routing_for_a_4_by_3_room() -> None:
    spec = rc.RoomSpec(length_m=4.0, width_m=3.0, height_m=2.5)
    expected = {
        "A": ("anchor", 0.0, 0.0),
        "B": ("eyelet", 4.0, 0.0),
        "C": ("anchor", 4.0, 3.0),
        "D": ("eyelet", 0.0, 3.0),
    }
    mounts = rc.mounts(spec)
    assert [m.label for m in mounts] == ["A", "B", "C", "D"]
    for m in mounts:
        role, x, y = expected[m.label]
        assert (m.role, m.x_m, m.y_m) == (role, x, y)
        assert m.z_m == pytest.approx(2.37, abs=1e-12)
        assert m.below_ceiling_m == pytest.approx(0.13, abs=1e-12)
    assert rc.routing(spec) == (("A", "A", 0.0), ("B", "C", 3.0), ("C", "C", 0.0), ("D", "A", 3.0))


def test_routed_lines_follow_the_shorter_walls() -> None:
    tall = rc.RoomSpec(length_m=3.0, width_m=5.0, height_m=2.5)
    assert rc.routing(tall) == (("A", "A", 0.0), ("B", "A", 3.0), ("C", "C", 0.0), ("D", "C", 3.0))
    for spec in (tall, rc.RoomSpec(length_m=5.0, width_m=3.0, height_m=2.5)):
        spools = [spool for _, spool, _ in rc.routing(spec)]
        assert spools.count("A") == 2
        assert spools.count("C") == 2
        assert min(spec.length_m, spec.width_m) == max(run for _, _, run in rc.routing(spec))


def test_cut_lengths_match_hand_math() -> None:
    spec = rc.RoomSpec(length_m=4.0, width_m=3.0, height_m=2.5)
    plans = {p.name: p for p in rc.line_plans(spec)}
    assert set(plans) == {"A-direct", "C-via-B", "C-direct", "A-via-D"}
    direct = math.sqrt(5.0**2 + (2.37 - 0.50) ** 2)  # 5.33825 m: far floor corner from an exit
    assert plans["A-direct"].max_working_m == pytest.approx(direct, abs=1e-12)
    assert plans["C-via-B"].max_working_m == pytest.approx(3.0 + direct, abs=1e-12)
    # + 1.00 m dead wraps + 0.30 m knots, rounded up to 0.10 m
    assert plans["A-direct"].cut_length_m == pytest.approx(6.70)
    assert plans["C-direct"].cut_length_m == pytest.approx(6.70)
    assert plans["C-via-B"].cut_length_m == pytest.approx(9.70)
    assert plans["A-via-D"].cut_length_m == pytest.approx(9.70)
    analysis = rc.analyze(spec, nx=4, ny=4, nz=2, section_nz=2)
    assert analysis.braided_to_cut_m == pytest.approx(9.70 + 9.70 + 6.70)
    assert analysis.power_line_min_direct_m == pytest.approx(6.70)
    assert analysis.power_line_min_routed_m == pytest.approx(9.70)


def test_cut_length_rounds_up_without_float_creep() -> None:
    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    assert rc.cut_length_m(spec, 5.4) == pytest.approx(6.7)  # 6.7 exactly, not 6.8
    assert rc.cut_length_m(spec, 5.41) == pytest.approx(6.8)


# --------------------------------------------------------------------------- statics


def test_equilibrium_residual_below_1e9_newton_at_hundreds_of_points() -> None:
    assert rc.RESIDUAL_TOLERANCE_N == 1e-9
    residuals: list[float] = []
    statuses: set[str] = set()
    for i, room in enumerate(TEST_ROOMS):
        for j, payload in enumerate((0.0, 1.0, 2.2)):
            spec = rc.RoomSpec(**room, payload_kg=payload)
            exits = rc.line_exits(spec)
            for hub in _interior_points(spec, 40, seed=100 * i + j):
                sol = rc.solve_hub(spec, *hub)
                assert sol.residual_n < 1e-9
                residuals.append(_independent_residual(hub, exits, sol.tensions_n, spec.weight_n))
                statuses.add(sol.status)
    assert len(residuals) >= 100
    assert max(residuals) < 1e-9
    assert statuses == {rc.STATUS_OK, rc.STATUS_SLACK, rc.STATUS_OVER_LIMIT}


def test_nullspace_vector_spans_the_kernel() -> None:
    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    exits = rc.line_exits(spec)
    for hub in _interior_points(spec, 25, seed=11):
        columns = rc.line_directions(hub, exits)
        n = rc.nullspace_vector(columns)
        assert math.hypot(*n) == pytest.approx(1.0, abs=1e-12)
        assert math.hypot(*rc.columns_times(columns, n)) < 1e-12
        assert n[0] > 0


def test_min_max_split_is_optimal_inside_the_exact_interval() -> None:
    spec = rc.RoomSpec(**EXAMPLE_ROOM, payload_kg=1.0)
    exits = rc.line_exits(spec)
    solutions = [
        rc.solve_statics(hub, exits, spec.weight_n, spec.min_tension_n, spec.tension_limit_n)
        for hub in _interior_points(spec, 80, seed=7)
    ]
    feasible = [sol for sol in solutions if sol.feasible]
    assert len(feasible) >= 20
    bounds = (spec.min_tension_n, spec.tension_limit_n)
    for sol in feasible:
        lo, hi = sol.alpha_lo, sol.alpha_hi
        assert lo <= sol.alpha_star <= hi
        assert all(bounds[0] - 1e-9 <= t <= bounds[1] + 1e-9 for t in sol.tensions_n)
        for alpha in (lo, hi):  # each interval end puts some line exactly on a bound
            ends = [p + alpha * n for p, n in zip(sol.particular_n, sol.nullspace)]
            assert min(abs(t - b) for t in ends for b in bounds) < 1e-9
        for k in range(2001):
            alpha = lo + (hi - lo) * k / 2000
            peak = max(p + alpha * n for p, n in zip(sol.particular_n, sol.nullspace))
            assert peak >= sol.peak_tension_n - 1e-9


def test_slack_split_never_pushes() -> None:
    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    slack = [
        rc.solve_hub(spec, *hub)
        for hub in _interior_points(spec, 120, seed=3)
        if rc.solve_hub(spec, *hub).status == rc.STATUS_SLACK
    ]
    assert slack
    for sol in slack:
        assert min(sol.tensions_n) >= -1e-9
        assert min(sol.tensions_n) < spec.min_tension_n


def test_room_center_matches_the_closed_form(example_analysis) -> None:
    spec = example_analysis.spec
    center = example_analysis.center
    cx, cy, z = spec.length_m / 2, spec.width_m / 2, spec.floor_reach_z_m
    sol = rc.solve_hub(spec, cx, cy, z)
    drop = spec.anchor_z_m - z
    s = drop / math.hypot(drop, spec.diagonal_m / 2)
    assert center.floor_line_tension_n == pytest.approx(spec.weight_n / (4 * s), rel=1e-12)
    for tension in sol.tensions_n:
        assert tension == pytest.approx(center.floor_line_tension_n, rel=1e-9)
    capacity = rc.max_supported_weight_n(
        (cx, cy, z), rc.line_exits(spec), spec.min_tension_n, spec.tension_limit_n
    )
    assert capacity is not None
    assert capacity / rc.G - spec.gripper_mass_kg == pytest.approx(
        center.floor_payload_capacity_kg, abs=1e-6
    )


def test_28n_brake_makes_hubs_near_the_ceiling_infeasible(example_analysis) -> None:
    spec = example_analysis.spec
    top = example_analysis.center.max_hub_z_m
    assert top is not None
    assert spec.floor_reach_z_m < top < spec.anchor_z_m
    cx, cy = spec.length_m / 2, spec.width_m / 2
    below = rc.solve_hub(spec, cx, cy, top - 1e-6)
    above = rc.solve_hub(spec, cx, cy, top + 1e-6)
    assert below.status == rc.STATUS_OK
    assert above.status == rc.STATUS_OVER_LIMIT
    assert below.peak_tension_n <= 28.0 < above.peak_tension_n
    assert rc.solve_hub(spec, cx, cy, top).peak_tension_n == pytest.approx(28.0, rel=1e-9)
    column = [
        rc.solve_hub(spec, cx, cy, spec.floor_reach_z_m + k * 0.01).status
        for k in range(int((spec.anchor_z_m - 0.005 - spec.floor_reach_z_m) / 0.01) + 1)
    ]
    flips = sum(1 for a, b in itertools.pairwise(column) if a != b)
    assert column[0] == rc.STATUS_OK
    assert column[-1] == rc.STATUS_OVER_LIMIT
    assert flips == 1
    ws = example_analysis.workspace
    assert ws.fraction(rc.STATUS_OVER_LIMIT, 0) == 0.0
    assert ws.fraction(rc.STATUS_OVER_LIMIT, len(ws.levels_m) - 1) > 0.5


def test_heavier_payload_lowers_the_safe_ceiling() -> None:
    tops = [
        rc.center_column(rc.RoomSpec(**EXAMPLE_ROOM, payload_kg=kg)).max_hub_z_m
        for kg in (0.0, 0.5, 1.0, 2.2)
    ]
    assert all(t is not None for t in tops)
    assert tops == sorted(tops, reverse=True)
    assert len(set(tops)) == len(tops)


def test_published_2_2_kg_lifts_at_the_room_center_floor(example_analysis) -> None:
    spec = example_analysis.spec
    sol = rc.solve_hub(
        spec, spec.length_m / 2, spec.width_m / 2, spec.floor_reach_z_m, payload_kg=2.2
    )
    assert sol.feasible
    assert example_analysis.center.floor_payload_capacity_kg > rc.PUBLISHED_FLOOR_PAYLOAD_KG
    assert 0.5 < example_analysis.floor.published_ok_fraction <= 1.0


def test_floor_lift_capacity_is_tight() -> None:
    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    exits = rc.line_exits(spec)
    rng = random.Random(5)
    hubs = [
        (rng.uniform(0.4, spec.length_m - 0.4), rng.uniform(0.4, spec.width_m - 0.4), 0.5)
        for _ in range(20)
    ]
    limits = (spec.min_tension_n, spec.tension_limit_n)
    for hub in hubs:
        w_max = rc.max_supported_weight_n(hub, exits, *limits)
        assert w_max is not None
        assert rc.solve_statics(hub, exits, w_max * (1 - 1e-6), *limits).feasible
        assert not rc.solve_statics(hub, exits, w_max * (1 + 1e-6), *limits).feasible


def test_workspace_fractions_partition_every_level(example_analysis) -> None:
    spec = example_analysis.spec
    ws = example_analysis.workspace
    statuses = (rc.STATUS_OK, rc.STATUS_SLACK, rc.STATUS_OVER_LIMIT)
    assert len(ws.samples) == ws.nx * ws.ny * len(ws.levels_m)
    for level in range(len(ws.levels_m)):
        assert sum(ws.fraction(s, level) for s in statuses) == pytest.approx(1.0)
    assert ws.levels_m[0] == pytest.approx(spec.floor_reach_z_m)
    assert ws.levels_m[-1] < spec.anchor_z_m
    assert ws.max_residual_n < 1e-9


# --------------------------------------------------------------------------- ceiling fan


def test_ceiling_fan_lowers_anchors_to_blade_height() -> None:
    spec = rc.RoomSpec(**EXAMPLE_ROOM, ceiling_fan_blade_z_m=2.10)
    assert spec.nominal_anchor_z_m == pytest.approx(2.31)
    assert spec.anchor_z_m == pytest.approx(2.10)
    assert spec.fan_lowers_anchors
    assert all(m.z_m <= 2.10 for m in rc.mounts(spec))
    assert all(exit_point[2] <= 2.10 for exit_point in rc.line_exits(spec))
    assert any("fan" in w.lower() and "lowered" in w for w in rc.site_warnings(spec))
    analysis = rc.analyze(spec, nx=6, ny=6, nz=4, section_nz=4)
    assert max(analysis.workspace.levels_m) < 2.10
    assert "ceiling fan blades at 2.10 m" in rc.report_text(analysis)
    for blade in (0.9, 1.5, 2.0, 2.2, 2.3, 2.31, 2.35, 2.44):
        s = rc.RoomSpec(**EXAMPLE_ROOM, ceiling_fan_blade_z_m=blade)
        assert s.anchor_z_m <= blade
        assert s.anchor_z_m == pytest.approx(min(blade, s.height_m - s.anchor_drop_m))


def test_fan_above_the_anchor_plane_changes_nothing() -> None:
    spec = rc.RoomSpec(**EXAMPLE_ROOM, ceiling_fan_blade_z_m=2.40)
    assert spec.anchor_z_m == pytest.approx(2.31)
    assert not spec.fan_lowers_anchors
    assert not any("fan" in w.lower() for w in rc.site_warnings(spec))


@pytest.mark.parametrize("blade", [2.5, 0.0, -1.0, 0.4, math.nan])
def test_invalid_fan_heights_are_rejected(blade: float) -> None:
    with pytest.raises(ValueError, match="ceiling|rod"):
        rc.RoomSpec(**EXAMPLE_ROOM, ceiling_fan_blade_z_m=blade)


@pytest.mark.parametrize(
    "overrides",
    [
        {"length_m": -4.0},
        {"height_m": math.inf},
        {"payload_kg": -0.1},
        {"min_tension_n": 30.0},
        {"anchor_drop_m": 2.44},
        {"height_m": 0.6},
    ],
)
def test_invalid_room_specs_are_rejected(overrides: dict[str, float]) -> None:
    with pytest.raises(ValueError):
        rc.RoomSpec(**{**EXAMPLE_ROOM, **overrides})


def test_site_warnings_flag_out_of_range_rooms() -> None:
    small = rc.RoomSpec(length_m=2.0, width_m=1.5, height_m=2.0, payload_kg=3.0)
    text = " ".join(rc.site_warnings(small))
    assert "diagonal" in text
    assert "Ceiling" in text
    assert "Payload" in text
    assert rc.site_warnings(rc.RoomSpec(**EXAMPLE_ROOM)) == ()


# --------------------------------------------------------------------------- power line


def test_power_line_budget_satisfies_the_load_equation() -> None:
    budget = rc.power_line_budget(10.9)
    resistance = 0.3386 * 10.9 * 2
    assert budget.loop_resistance_ohm == pytest.approx(resistance)
    assert budget.max_power_w == pytest.approx(24.0**2 / (4 * resistance))
    for load, volts, amps in budget.loads:
        assert volts is not None
        assert amps is not None
        assert volts * (24.0 - volts) / resistance == pytest.approx(load, rel=1e-12)
        assert amps == pytest.approx(load / volts)
        assert volts > 12.0  # the efficient high-voltage root
    collapsed = rc.power_line_budget(10.9, loads_w=(budget.max_power_w * 1.01,))
    assert collapsed.loads[0][1] is None


# --------------------------------------------------------------------------- outputs


def test_svg_is_well_formed_standalone_vector(example_analysis) -> None:
    svg = rc.render_svg(example_analysis)
    root = ET.fromstring(svg)
    assert root.tag == f"{SVG_NS}svg"
    assert root.get("viewBox", "").startswith("0 0 1100 ")
    title = root.find(f"{SVG_NS}title")
    assert title is not None
    assert "Stringman" in (title.text or "")
    ws, sec = example_analysis.workspace, example_analysis.section
    rects = list(root.iter(f"{SVG_NS}rect"))
    assert len(rects) >= ws.nx * ws.ny + sec.nx * sec.nz
    fills = {el.get("fill") for el in root.iter() if el.get("fill") is not None}
    assert all(re.fullmatch(r"#[0-9a-f]{6}|none|url\(#slack\)", f) for f in fills), fills
    words = " ".join(el.text or "" for el in root.iter(f"{SVG_NS}text"))
    for needle in ("28 N", "anchor", "eyelet", "stud", "Cut (m)", "Slack"):
        assert needle in words, needle
    assert not re.search(r"\b(nan|inf)\b", svg)
    for banned in ("<script", "<image", "xlink", "monospace"):
        assert banned not in svg


def test_svg_shows_the_fan_line_when_one_is_entered() -> None:
    spec = rc.RoomSpec(**EXAMPLE_ROOM, ceiling_fan_blade_z_m=2.10, payload_kg=2.2)
    svg = rc.render_svg(rc.analyze(spec, nx=8, ny=8, nz=4, section_nz=6))
    ET.fromstring(svg)
    assert "ceiling fan blades, z 2.10 m" in svg


def test_committed_example_svg_matches_the_calculator(example_analysis) -> None:
    assert EXAMPLE_SVG_PATH.read_text(encoding="utf-8") == rc.render_svg(example_analysis)


def test_cli_json_report_svg_and_errors(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    base = ["--length", "4.27", "--width", "3.66", "--height", "2.44", "--grid", "6"]
    assert rc.main([*base, "--levels", "4", "--json"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["room"]["anchor_z_m"] == pytest.approx(2.31)
    assert data["workspace"]["grid"] == [6, 6, 4]
    assert data["workspace"]["max_residual_n"] < 1e-9
    assert [m["label"] for m in data["mounts"]] == ["A", "B", "C", "D"]
    assert rc.main([*base, "--fan-blade-z", "2.2", "--report"]) == 0
    report = capsys.readouterr().out
    for heading in ("Site survey", "Mounting points", "Lines", "Workspace", "Power line"):
        assert heading in report, heading
    assert "lowered from 2.31 m to 2.20 m" in report
    svg_path = tmp_path / "room.svg"
    assert rc.main([*base, "--svg", str(svg_path)]) == 0
    assert ET.parse(svg_path).getroot().tag == f"{SVG_NS}svg"
    capsys.readouterr()
    assert rc.main(["--length", "-1", "--width", "3", "--height", "2.4"]) == 2
    assert "error:" in capsys.readouterr().err


def test_hardened_validators_center_min_tension_and_cli_edges(
    tmp_path: Path, capsys: pytest.CaptureFixture
) -> None:
    # power_line_budget and solve_statics reject zero/negative/non-finite inputs
    for bad_len in (0.0, -2.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            rc.power_line_budget(bad_len)
    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    exits = rc.line_exits(spec)
    for bad_w in (0.0, -5.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            rc.solve_statics((2.0, 1.8, 1.0), exits, bad_w)

    # center_column computes min_hub_z_m when floor_line_tension < min_tension_n
    taut_spec = rc.RoomSpec(**EXAMPLE_ROOM, min_tension_n=3.5)
    center = rc.center_column(taut_spec)
    assert center.floor_line_tension_n < taut_spec.min_tension_n
    assert center.min_hub_z_m is not None
    assert center.min_hub_z_m > taut_spec.floor_reach_z_m
    sol = rc.solve_hub(
        taut_spec, taut_spec.length_m / 2, taut_spec.width_m / 2, center.min_hub_z_m
    )
    assert sol.peak_tension_n == pytest.approx(taut_spec.min_tension_n, rel=1e-6)

    # CLI grid/level bounds, nested --svg parent creation, unwritable path, and infeasible exit 1
    base = ["--length", "4.27", "--width", "3.66", "--height", "2.44"]
    assert rc.main([*base, "--grid", "500"]) == 2
    assert rc.main([*base, "--levels", "500"]) == 2
    nested_svg = tmp_path / "nested" / "sub" / "room.svg"
    assert rc.main([*base, "--grid", "4", "--levels", "3", "--svg", str(nested_svg)]) == 0
    assert nested_svg.is_file()
    assert rc.main([*base, "--grid", "4", "--levels", "3", "--svg", str(tmp_path)]) == 2
    assert rc.main([*base, "--grid", "4", "--levels", "3", "--payload", "50", "--json"]) == 1
    capsys.readouterr()


def test_r3_brake_trip_slack_fix_first_z_bounds_and_timeline(
    tmp_path: Path, manual: str, bom_by_id: dict[str, dict[str, str]], capsys: pytest.CaptureFixture[str]
) -> None:
    # RB-OPUS-10: cell whose lowest non-negative split exceeds 28 N is over_limit, NEVER slack
    spec_22 = rc.RoomSpec(**EXAMPLE_ROOM, payload_kg=2.2)
    sol = rc.solve_hub(spec_22, 0.97854, 0.07625, 1.25417)
    assert sol.status == rc.STATUS_OVER_LIMIT
    assert sol.peak_tension_n > spec_22.tension_limit_n
    for room in TEST_ROOMS:
        for payload in (0.5, 1.0, 2.2):
            spec_p = rc.RoomSpec(**room, payload_kg=payload)
            ws = rc.evaluate_workspace(spec_p, nx=12, ny=12, nz=8)
            for sample in ws.samples:
                if sample.status == rc.STATUS_SLACK:
                    assert sample.peak_tension_n <= spec_p.tension_limit_n + 1e-9

    # NEON-4 / CARBON-4 / RB-OPUS-21: solve_hub rejects negative/bool/NaN payload_kg & degenerate corner stays >=0
    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    for bad_payload in (-0.1, True, False, math.nan, math.inf):
        with pytest.raises(ValueError):
            rc.solve_hub(spec, 2.0, 1.8, 1.0, payload_kg=bad_payload)
    corner_sol = rc.solve_hub(spec, 0.0, 0.0, 1.0)
    assert min(corner_sol.tensions_n) >= -1e-11
    assert corner_sol.residual_n < 1e-9

    # CARBON-4: grid counts & tension_fill validation
    for bad_n in (0, 1, True, False, 2.5):
        with pytest.raises(ValueError):
            rc.evaluate_workspace(spec, nx=bad_n)  # type: ignore[arg-type]
        with pytest.raises(ValueError):
            rc.evaluate_section(spec, nx=bad_n)  # type: ignore[arg-type]
        with pytest.raises(ValueError):
            rc.floor_capacity(spec, nx=bad_n)  # type: ignore[arg-type]
    for args in ((math.nan, 28.0), (10.0, 0.0), (10.0, -1.0), (True, 28.0)):
        with pytest.raises(ValueError):
            rc.tension_fill(*args)  # type: ignore[arg-type]

    # NEON-4 / RB-OPUS-18: step 4 first_z is always feasible for bare gripper (or warns)
    cx, cy = spec.length_m / 2.0, spec.width_m / 2.0
    for min_t in (3.5, 5.0, 6.0):
        for payload in (0.0, 2.2):
            sp = rc.RoomSpec(**EXAMPLE_ROOM, min_tension_n=min_t, payload_kg=payload)
            rep = rc.report_text(rc.analyze(sp, nx=6, ny=6, nz=4, section_nz=4))
            m = re.search(r"4\. First powered motion .* z = ([0-9.]+) m", rep)
            assert m is not None, (min_t, payload, rep)
            first_z = float(m.group(1))
            bare_sol = rc.solve_hub(sp, cx, cy, first_z, payload_kg=0.0)
            assert bare_sol.feasible, (min_t, payload, first_z, bare_sol)
    # Heavy bare gripper has no safe bare-gripper center hub height
    heavy_infeasible = rc.RoomSpec(**EXAMPLE_ROOM, gripper_mass_kg=10.0)
    rep_warn = rc.report_text(rc.analyze(heavy_infeasible, nx=4, ny=4, nz=3, section_nz=3))
    assert "4. WARNING: no safe bare-gripper hub height" in rep_warn

    # RB-OPUS-19 / RB-OPUS-21: plausibility bounds, --svg "", JSON residual precision, --gripper-mass 10
    for bad_cli in (
        ["--length", "1e200", "--width", "3.66", "--height", "2.44"],
        ["--length", "4.27", "--width", "3.66", "--height", "2.44", "--spool-reserve", "1.7e308"],
        ["--length", "1e-9", "--width", "3.66", "--height", "2.44"],
        ["--length", "427", "--width", "366", "--height", "244"],
        ["--length", "4.27", "--width", "3.66", "--height", "2.44", "--svg", ""],
    ):
        assert rc.main(bad_cli) == 2, bad_cli
    capsys.readouterr()
    assert rc.main(["--length", "4.27", "--width", "3.66", "--height", "2.44", "--grid", "6", "--levels", "4", "--json"]) == 0
    jdata = json.loads(capsys.readouterr().out)
    assert 0.0 <= jdata["workspace"]["max_residual_n"] < 1e-9
    # Verify non-zero residual is not truncated to 0.0 by 6-decimal rounding
    exact_ws = rc.analyze(spec, nx=6, ny=6, nz=4, section_nz=4)
    if exact_ws.workspace.max_residual_n > 0.0:
        assert jdata["workspace"]["max_residual_n"] > 0.0

    # Heavy bare gripper does not report negative static payload
    heavy = rc.RoomSpec(**EXAMPLE_ROOM, gripper_mass_kg=10.0)
    heavy_rep = rc.report_text(rc.analyze(heavy, nx=4, ny=4, nz=3, section_nz=3))
    assert "static payload -" not in heavy_rep
    assert "0.00 kg (bare gripper exceeds brake" in heavy_rep

    # --strict exits 1 on out-of-range room warnings
    assert rc.main(["--length", "2.0", "--width", "1.5", "--height", "2.0", "--grid", "4", "--levels", "3", "--strict"]) == 1
    capsys.readouterr()

    # RB-OPUS-17: timeline powered motor bench-spin and gripper 22-pin ribbon wait for Dec 29-30 SM-07/SM-14
    assert bom_by_id["SM-06"]["lead_time_days"] == "10"
    assert "Seeed Studio" in bom_by_id["SM-06"]["vendor"]
    dec22_line = next(line for line in manual.splitlines() if line.startswith("| About Dec 22 |"))
    assert "waits for the 24 V 5 A supplies in SM-07" in dec22_line
    dec30_line = next(line for line in manual.splitlines() if line.startswith("| Dec 30 – Jan 2 |"))
    assert "Bench-spin all four DM-H6215 motors" in dec30_line
    assert "SM-14" in dec30_line


def test_r4_taut_over_limit_falls_through_to_slack_and_out_of_room_rejected() -> None:
    # RB-OPUS-R3-5: when taut split exceeds brake limit but a non-negative split stays <= limit,
    # the cell must be classified STATUS_SLACK (not false red STATUS_OVER_LIMIT).
    spec_22 = rc.RoomSpec(**EXAMPLE_ROOM, payload_kg=2.2)
    sol = rc.solve_hub(spec_22, 0.97854, 0.53375, 1.405)
    assert sol.status == rc.STATUS_SLACK
    assert sol.peak_tension_n <= spec_22.tension_limit_n + 1e-9
    assert min(sol.tensions_n) >= -1e-9

    # Sweep property: over_limit_fraction is invariant to min_tension_n, and no over_limit cell
    # admits a non-negative tension split <= tension_limit_n.
    ws_15 = rc.evaluate_workspace(spec_22, nx=12, ny=12, nz=8)
    ws_00 = rc.evaluate_workspace(
        rc.RoomSpec(**EXAMPLE_ROOM, payload_kg=2.2, min_tension_n=0.0), nx=12, ny=12, nz=8
    )
    assert ws_15.fraction(rc.STATUS_OVER_LIMIT) == pytest.approx(
        ws_00.fraction(rc.STATUS_OVER_LIMIT), abs=1e-12
    )
    exits = rc.line_exits(spec_22)
    for sample in ws_15.samples:
        if sample.status == rc.STATUS_OVER_LIMIT:
            sol0 = rc.solve_statics(
                (sample.x_m, sample.y_m, sample.z_m),
                exits,
                spec_22.weight_n,
                0.0,
                spec_22.tension_limit_n,
            )
            assert sol0.peak_tension_n > spec_22.tension_limit_n + 1e-9

    # Out-of-room hubs must be rejected by solve_hub, and direct solve_statics must NEVER label
    # negative-tension (pushing cable) solutions as STATUS_SLACK.
    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    for out_hub in ((2.0, 3.67, 1.5), (-0.5, 1.0, 1.0), (5.0, 1.0, 1.0), (2.0, 1.0, -0.1)):
        with pytest.raises(ValueError):
            rc.solve_hub(spec, *out_hub)
    for out_hub in ((2.0, 3.67, 1.5), (-0.5, 1.0, 1.0)):
        sol_out = rc.solve_statics(out_hub, rc.line_exits(spec), spec.weight_n)
        assert sol_out.status != rc.STATUS_SLACK
        assert sol_out.status == rc.STATUS_UNREACHABLE


def test_r4_svg_clamps_negative_brake_limited_payload() -> None:
    # R3-NEON-7: render_svg() must never emit a negative payload when bare gripper exceeds brake
    heavy = rc.RoomSpec(length_m=4.0, width_m=3.6, height_m=2.7, gripper_mass_kg=10.0, payload_kg=0.5)
    svg = rc.render_svg(rc.analyze(heavy, nx=4, ny=4, nz=3, section_nz=3))
    ET.fromstring(svg)
    assert "brake-limited payload -" not in svg
    assert "brake-limited payload 0.00 kg (bare gripper exceeds brake" in svg


def test_r4_carbon_first_z_millimeter_precision_stays_inside_narrow_band() -> None:
    # CARBON-R3-10: step 4 first_z formatted to 3 decimals (:.3f) stays inside narrow feasible bands
    narrow = rc.RoomSpec(**EXAMPLE_ROOM, min_tension_n=27.8)
    rep = rc.report_text(rc.analyze(narrow, nx=4, ny=4, nz=3, section_nz=3))
    m = re.search(r"4\. First powered motion .* z = ([0-9]+\.[0-9]{3}) m", rep)
    assert m is not None, rep
    first_z = float(m.group(1))
    sol = rc.solve_hub(narrow, narrow.length_m / 2.0, narrow.width_m / 2.0, first_z, payload_kg=0.0)
    assert sol.feasible, (first_z, sol)


def test_r5_inward_safe_hub_rounding_sub_mm_band_and_huge_int_overflow() -> None:
    # RB-OPUS-R4-9: printed highest safe hub & lowest taut hub must round INWARD so solve_hub returns ok
    for kwargs in ({}, {"payload_kg": 2.2}, {"min_tension_n": 3.5}):
        spec = rc.RoomSpec(**EXAMPLE_ROOM, **kwargs)
        rep = rc.report_text(rc.analyze(spec, nx=4, ny=4, nz=3, section_nz=3))
        cx, cy = spec.length_m / 2.0, spec.width_m / 2.0
        m_hi = re.search(r"highest safe hub: z ([0-9]+\.[0-9]{3}) m", rep)
        assert m_hi is not None, (kwargs, rep)
        hi_z = float(m_hi.group(1))
        assert rc.solve_hub(spec, cx, cy, hi_z).status == rc.STATUS_OK, (kwargs, hi_z)
        m_lo = re.search(r"lowest taut hub: z ([0-9]+\.[0-9]{3}) m", rep)
        if m_lo is not None:
            lo_z = float(m_lo.group(1))
            assert rc.solve_hub(spec, cx, cy, lo_z).status == rc.STATUS_OK, (kwargs, lo_z)

    # Default room must print 2.152 m (never infeasible 2.153 m)
    default_rep = rc.report_text(rc.analyze(rc.RoomSpec(**EXAMPLE_ROOM), nx=4, ny=4, nz=3, section_nz=3))
    assert "highest safe hub: z 2.152 m, 0.158 m below the anchor plane (gripper tip at 1.652 m)" in default_rep

    # Sub-millimeter feasible band (--min-tension 27.95) must skip Step 4 motion and report < 1 mm band
    sub_mm = rc.RoomSpec(**EXAMPLE_ROOM, min_tension_n=27.95)
    sub_rep = rc.report_text(rc.analyze(sub_mm, nx=4, ny=4, nz=3, section_nz=3))
    assert "narrower than 1 mm" in sub_rep
    assert "4. First powered motion" not in sub_rep
    assert "4. WARNING:" in sub_rep

    # RB-R4-NEON-8: huge ints (10**400) raise ValueError cleanly (never OverflowError)
    spec0 = rc.RoomSpec(**EXAMPLE_ROOM)
    exits = rc.line_exits(spec0)
    with pytest.raises(ValueError):
        rc.RoomSpec(length_m=10**400, width_m=3.66, height_m=2.44)
    with pytest.raises(ValueError):
        rc.solve_statics((10**400, 1.0, 1.0), exits, spec0.weight_n)
    with pytest.raises(ValueError):
        rc.solve_statics((2.0, 1.8, 1.0), exits, 10**400)
    with pytest.raises(ValueError):
        rc.max_supported_weight_n((10**400, 1.0, 1.0), exits)
    with pytest.raises(ValueError):
        rc.solve_hub(spec0, 10**400, 1.0, 1.0)
    with pytest.raises(ValueError):
        rc.power_line_budget(10**400)
    with pytest.raises(ValueError):
        rc.tension_fill(10**400, 28.0)


def test_r6_svg_narrow_band_subfloor_guard_and_5000_digit_ints() -> None:
    # NEON-R5-3: render_svg() must never emit a negative sub-floor gripper tip or slack hub height
    for spec in (
        rc.RoomSpec(**EXAMPLE_ROOM, gripper_rod_m=0.505, payload_kg=5.525),
        rc.RoomSpec(**EXAMPLE_ROOM, gripper_mass_kg=1.22, min_tension_n=27.6, tension_limit_n=28.0),
    ):
        svg = rc.render_svg(rc.analyze(spec, nx=4, ny=4, nz=3, section_nz=3))
        ET.fromstring(svg)
        m = re.search(
            r"highest safe hub at the room center, z ([0-9.]+) m, gripper tip (-?[0-9.]+) m",
            svg,
        )
        assert m is not None, svg
        hz, tz = float(m.group(1)), float(m.group(2))
        assert tz >= 0.0, (hz, tz)
        sol = rc.solve_hub(spec, spec.length_m / 2.0, spec.width_m / 2.0, hz)
        assert sol.feasible, (hz, tz, sol)

    # Sub-mm safe band emits explicit narrow-band note instead of slack/sub-floor height
    sub_spec = rc.RoomSpec(**EXAMPLE_ROOM, min_tension_n=27.95)
    sub_svg = rc.render_svg(rc.analyze(sub_spec, nx=4, ny=4, nz=3, section_nz=3))
    ET.fromstring(sub_svg)
    assert "narrower than 1 mm" in sub_svg

    # NEON-R5-6 / CARBON-R5-6: 10**5000 ints raise clean domain ValueErrors (never 4300-digit crash)
    huge = 10**5000
    spec0 = rc.RoomSpec(**EXAMPLE_ROOM)
    exits = rc.line_exits(spec0)
    for fn in (
        lambda: rc.RoomSpec(length_m=huge, width_m=3.66, height_m=2.44),
        lambda: rc.RoomSpec(length_m=4.27, width_m=3.66, height_m=2.44, payload_kg=huge),
        lambda: rc.solve_statics((huge, 1.0, 1.0), exits, spec0.weight_n),
        lambda: rc.solve_statics((2.0, 1.8, 1.0), exits, huge),
        lambda: rc.max_supported_weight_n((huge, 1.0, 1.0), exits),
        lambda: rc.solve_hub(spec0, huge, 1.0, 1.0),
        lambda: rc.power_line_budget(huge),
        lambda: rc.tension_fill(huge, 28.0),
    ):
        with pytest.raises(ValueError) as exc_info:
            fn()
        assert "4300" not in str(exc_info.value)


def test_r7_grid_and_conductor_bounds_plus_node_budgeted_safe_repr() -> None:
    from fractions import Fraction

    spec0 = rc.RoomSpec(**EXAMPLE_ROOM)
    exits = rc.line_exits(spec0)
    big = 10**5000

    # NEON-R6-4 / OPUS-R6-5: bounded grid counts and power_line_budget conductors (no OverflowError)
    for fn in (
        lambda: rc.analyze(spec0, nx=big),
        lambda: rc.evaluate_workspace(spec0, nx=rc.MAX_GRID_COUNT + 1),
        lambda: rc.evaluate_section(spec0, nz=big),
        lambda: rc.floor_capacity(spec0, ny=big),
        lambda: rc.power_line_budget(5.0, conductors=10**400),
        lambda: rc.power_line_budget(5.0, conductors=big),
        lambda: rc.power_line_budget(5.0, conductors=rc.MAX_POWER_CONDUCTORS + 1),
    ):
        with pytest.raises(ValueError) as exc_info:
            fn()
        assert "4300" not in str(exc_info.value)

    # OPUS-R6-6: 4-deep/set/frozenset/dict/Fraction inputs produce clean ValueError without 4300 leak
    for bad_obj in ([[[[big]]]], ((((big,),),),), {big}, frozenset({big}), {"k": big}, Fraction(big, 3)):
        for fn in (
            lambda o=bad_obj: rc.RoomSpec(length_m=o, width_m=3.66, height_m=2.44),  # type: ignore[arg-type]
            lambda o=bad_obj: rc.solve_statics((o, 1.0, 1.0), exits, spec0.weight_n),  # type: ignore[arg-type]
            lambda o=bad_obj: rc.power_line_budget(o),  # type: ignore[arg-type]
            lambda o=bad_obj: rc.tension_fill(o, 28.0),  # type: ignore[arg-type]
        ):
            with pytest.raises(ValueError) as exc_info:
                fn()
            assert "4300" not in str(exc_info.value)


def test_r8_power_line_budget_extreme_finite_overflow_guards() -> None:
    # NEON-R7-5: huge finite supply_v / loads_w never silently emit inf or NaN
    with pytest.raises(ValueError, match="overflows or underflows"):
        rc.power_line_budget(10.0, supply_v=1e200, loads_w=(10.0,))
    with pytest.raises(ValueError, match="overflows or underflows"):
        rc.power_line_budget(10.0, supply_v=1e-200, loads_w=(1.0,))
    with pytest.raises(ValueError, match="overflows or underflows"):
        rc.power_line_budget(1e-308, supply_v=24.0, loads_w=(1.0,), ohm_per_m=1.0)

    # Scaled path handles large balanced (length, supply_v, load) without inf - inf = NaN
    b_collapse = rc.power_line_budget(1e200, supply_v=1e200, loads_w=(1e200,), ohm_per_m=1.0)
    assert math.isfinite(b_collapse.max_power_w)
    assert b_collapse.max_power_w == pytest.approx(1.25e199)
    assert b_collapse.loads == ((1e200, None, None),)
    json.dumps(
        {
            "max_power_w": b_collapse.max_power_w,
            "loop_resistance_ohm": b_collapse.loop_resistance_ohm,
            "loads": b_collapse.loads,
        },
        allow_nan=False,
    )

    b_feasible = rc.power_line_budget(1e200, supply_v=1e200, loads_w=(1e199,), ohm_per_m=1.0)
    load_w, v_load, amps = b_feasible.loads[0]
    assert v_load is not None and amps is not None
    assert math.isfinite(v_load) and math.isfinite(amps)
    assert load_w == 1e199
    assert amps == pytest.approx(load_w / v_load)

    # OPUS-R7-5: custom __repr__ raising RuntimeError never escapes _safe_repr
    class _BadRepr:
        def __repr__(self) -> str:
            raise RuntimeError("boom")

    assert rc._safe_repr(_BadRepr()) == "<_BadRepr>"


def test_r9_power_line_budget_exponent_scaled_subnormal_and_underflow_guards() -> None:
    # NEON-R8-5 / CARBON-R8-5: small balanced scales must NOT underflow vs*vs to 0.0
    b_bal = rc.power_line_budget(1e-200, supply_v=1e-200, loads_w=(1e-201,), ohm_per_m=1.0, conductors=1)
    assert math.isclose(b_bal.max_power_w, 2.5e-201, rel_tol=1e-12)
    load_w, v_load, amps = b_bal.loads[0]
    assert load_w == 1e-201 and v_load is not None and amps is not None
    assert math.isfinite(v_load) and v_load > 0.0
    assert math.isfinite(amps) and amps > 0.0
    assert math.isclose(v_load * amps, load_w, rel_tol=1e-12)

    # NEON-R8-5 regression case: exact normal max_power_w with subnormal vs*vs
    b_neon = rc.power_line_budget(
        length_m=1e-200, supply_v=1e-170, loads_w=(1e-42,), ohm_per_m=1e-100, conductors=1
    )
    assert math.isclose(b_neon.max_power_w, 2.5e-41, rel_tol=1e-12)
    assert b_neon.loads[0][1] is not None and b_neon.loads[0][2] is not None

    # Full 53-bit precision when vs*vs would otherwise fall into IEEE-754 subnormals
    b_prec = rc.power_line_budget(1.0, supply_v=1e-155, loads_w=(1e-12,), ohm_per_m=1e-300, conductors=1)
    assert abs(b_prec.max_power_w - 2.5e-11) / 2.5e-11 < 1e-15

    # CARBON-R8-5: subnormal vs*vs never violates load <= max_power_w invariant
    b_sub = rc.power_line_budget(
        1.0, supply_v=1e-161, loads_w=(2.48e-23, 2.51e-23), ohm_per_m=1e-300, conductors=1
    )
    assert math.isclose(b_sub.max_power_w, 2.5e-23, rel_tol=1e-12)
    assert b_sub.loads[0][0] <= b_sub.max_power_w and b_sub.loads[0][1] is not None
    assert b_sub.loads[1] == (2.51e-23, None, None)

    # CARBON-R8-5: positive load whose current underflows to 0.0 A must raise ValueError
    with pytest.raises(ValueError, match="overflows or underflows"):
        rc.power_line_budget(1e200, supply_v=1e200, loads_w=(1e-200,), ohm_per_m=1.0, conductors=1)


def test_r10_safe_repr_raising_container_and_numeric_subclasses() -> None:
    # NEON-R9-7 / CARBON-R9-6 / OPUS-R9-4: raising container and numeric subclasses never escape validators
    class _BadFloat(float):
        def __repr__(self) -> str:
            raise RuntimeError("boom float")

    class _BadList(list):
        def __iter__(self):
            raise RuntimeError("boom list")

    class _BadDict(dict):
        def items(self):
            raise RuntimeError("boom dict")

    assert rc._safe_repr(_BadList([1])) == "<_BadList>"
    assert rc._safe_repr(_BadDict({1: 2})) == "<_BadDict>"
    with pytest.raises(ValueError, match="<_BadList>"):
        rc.RoomSpec(length_m=_BadList([1]), width_m=3.0, height_m=2.5)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="<_BadDict>"):
        rc.RoomSpec(length_m=4.0, width_m=_BadDict({1: 2}), height_m=2.5)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="999.0"):
        rc.RoomSpec(length_m=_BadFloat(999.0), width_m=3.0, height_m=2.5)
    with pytest.raises(ValueError, match="<_BadFloat>"):
        rc.RoomSpec(length_m=_BadFloat(math.nan), width_m=3.0, height_m=2.5)


def test_r13_plain_builtin_storage_and_spoofed_int_guards() -> None:
    # OPUS-R12-3: RoomSpec, solve_hub, and power_line_budget coerce to plain builtins before
    # bounds checks and formatting, rejecting comparison-lying floats, raising __float__, and SpoofInt.
    class _LieFloat(float):
        def __lt__(self, other: object) -> bool:
            return False

        def __gt__(self, other: object) -> bool:
            return False

        def __le__(self, other: object) -> bool:
            return True

        def __ge__(self, other: object) -> bool:
            return True

    class _BoomFloat(float):
        def __float__(self) -> float:
            raise RuntimeError("boom __float__")

    class _SpoofInt:
        @property
        def __class__(self) -> type:
            return int

    with pytest.raises(ValueError):
        rc.RoomSpec(length_m=_LieFloat(1_000_000.0), width_m=3.0, height_m=2.5)
    with pytest.raises(ValueError):
        rc.RoomSpec(length_m=4.0, width_m=3.0, height_m=2.5, gripper_rod_m=_BoomFloat(2.9))
    with pytest.raises(ValueError):
        rc.RoomSpec(length_m=4.0, width_m=3.0, height_m=2.5, ceiling_fan_blade_z_m=_BoomFloat(0.2))

    spec = rc.RoomSpec(length_m=_LieFloat(4.27), width_m=_LieFloat(3.66), height_m=_LieFloat(2.44))
    assert type(spec.length_m) is float and type(spec.width_m) is float and type(spec.height_m) is float
    with pytest.raises(ValueError):
        rc.solve_hub(spec, _LieFloat(999.0), 1.0, 1.0)
    with pytest.raises(ValueError):
        rc.power_line_budget(5.0, conductors=_SpoofInt())  # type: ignore[arg-type]


def test_r14_grid_count_coerces_plain_int_and_rejects_lying_int_subclass() -> None:
    # OPUS-R13-10: _require_grid_count coerces via int.__index__ and callers rebind plain ints
    class _LieInt(int):
        def __le__(self, other: object) -> bool:
            return True

        def __ge__(self, other: object) -> bool:
            return True

    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    for bad in (_LieInt(0), _LieInt(-3), _LieInt(1), _LieInt(10**9)):
        with pytest.raises(ValueError):
            rc._require_grid_count("nx", bad)
        with pytest.raises(ValueError):
            rc.evaluate_workspace(spec, 2, 2, bad)
        with pytest.raises(ValueError):
            rc.evaluate_section(spec, 2, bad)
        with pytest.raises(ValueError):
            rc.floor_capacity(spec, bad, 2)
        with pytest.raises(ValueError):
            rc.analyze(spec, nx=2, ny=2, nz=2, section_nz=bad)

    clean = rc._require_grid_count("nx", _LieInt(4))
    assert type(clean) is int and clean == 4
    ws = rc.evaluate_workspace(spec, _LieInt(2), _LieInt(2), _LieInt(2))
    assert type(ws.nx) is int and type(ws.ny) is int
    sec = rc.evaluate_section(spec, _LieInt(2), _LieInt(2))
    assert type(sec.nx) is int and type(sec.nz) is int


def test_r15_cell_centers_and_hub_levels_input_validation() -> None:
    # CARBON-R14-6: public cell_centers() and hub_levels() validate extent_m, spec, and count
    class _LieInt(int):
        def __le__(self, other: object) -> bool:
            return True

        def __ge__(self, other: object) -> bool:
            return True

    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    for bad_count in (0, -1, True, False, 1.5, 10**5000, rc.MAX_GRID_COUNT + 1, _LieInt(0), _LieInt(-2)):
        with pytest.raises(ValueError):
            rc.cell_centers(3.0, bad_count)  # type: ignore[arg-type]
        with pytest.raises(ValueError):
            rc.hub_levels(spec, bad_count)  # type: ignore[arg-type]

    for bad_extent in (0.0, -1.0, float("nan"), float("inf"), float("-inf"), True, "3.0", None):
        with pytest.raises(ValueError):
            rc.cell_centers(bad_extent, 4)  # type: ignore[arg-type]

    with pytest.raises(TypeError, match="RoomSpec"):
        rc.hub_levels("not-a-spec", 4)  # type: ignore[arg-type]

    assert rc.cell_centers(3.0, 1) == pytest.approx((1.5,))
    assert rc.cell_centers(4.0, _LieInt(2)) == pytest.approx((1.0, 3.0))
    assert rc.hub_levels(spec, 1) == pytest.approx((spec.floor_reach_z_m,))
    assert len(rc.hub_levels(spec, _LieInt(4))) == 4


def test_r22_rank_tolerance_clearance_svg_precision_ordered_inputs_and_shared_with(
    bom_by_id: dict[str, dict[str, str]],
    manual: str,
) -> None:
    # CARBON-R21-3: coplanar rank-2 cable curtain MUST NOT certify status="ok".
    exits_coplanar = [(k, 0.7 * k + 0.1, 2.3) for k in (0.0, 1.1, 2.3, 3.7)]
    hub_coplanar = (1.5, 0.7 * 1.5 + 0.1, 1.0)
    with pytest.raises(ValueError, match="degenerate|singular|ill-conditioned"):
        rc.solve_statics(hub_coplanar, exits_coplanar, 10.0)
    with pytest.raises(ValueError, match="degenerate|singular"):
        rc.max_supported_weight_n(hub_coplanar, exits_coplanar)
    cols_coplanar = rc.line_directions(hub_coplanar, exits_coplanar)
    with pytest.raises(ValueError, match="degenerate"):
        rc.nullspace_vector(cols_coplanar)

    # Near-singular 3x3 Gram matrix rejected by scaled pivot tolerance (not only exact 0.0).
    with pytest.raises(ValueError, match="singular"):
        rc._solve3(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1e-16)), (1.0, 1.0, 1.0))

    # CARBON-R21-3: degenerate 1-ULP and sub-5cm vertical workspace clearances rejected upfront,
    # while minimum valid clearance (0.05 m) analyzes cleanly within RESIDUAL_TOLERANCE_N.
    for bad_blade in (math.nextafter(0.50, math.inf), 0.500000000001, 0.54):
        with pytest.raises(ValueError, match="rod|clearance"):
            rc.RoomSpec(4.27, 3.66, 2.44, gripper_rod_m=0.50, ceiling_fan_blade_z_m=bad_blade)

    thin_spec = rc.RoomSpec(4.27, 3.66, 2.44, gripper_rod_m=0.50, ceiling_fan_blade_z_m=0.55)
    thin_analysis = rc.analyze(thin_spec, nx=6, ny=6, nz=4, section_nz=48)
    assert thin_analysis.workspace.max_residual_n <= rc.RESIDUAL_TOLERANCE_N

    # CARBON-R21-9: render_svg() never emits zero-width or zero-height heatmap rects on dense/thin grids.
    dense_spec = rc.RoomSpec(1.0, 20.0, 2.44)
    dense_analysis = rc.analyze(dense_spec, nx=200, ny=12, nz=2, section_nz=2)
    for svg_text in (rc.render_svg(dense_analysis), rc.render_svg(thin_analysis)):
        root = ET.fromstring(svg_text)
        rects = root.findall(f".//{SVG_NS}rect")
        assert rects
        for rect in rects:
            assert float(rect.attrib["width"]) > 0.0, rect.attrib
            assert float(rect.attrib["height"]) > 0.0, rect.attrib

    # CARBON-R21-9: statics & direction helpers reject unordered set/dict containers; cut helpers reject bad inputs.
    spec = rc.RoomSpec(**EXAMPLE_ROOM)
    valid_exits = rc.line_exits(spec)
    valid_hub = (2.0, 1.8, 1.0)
    for bad_hub in ({2.0, 1.8, 1.0}, {0: 2.0, 1: 1.8, 2: 1.0}, "123", b"123"):
        with pytest.raises(TypeError):
            rc.solve_statics(bad_hub, valid_exits, 10.0)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            rc.max_supported_weight_n(bad_hub, valid_exits)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            rc.line_directions(bad_hub, valid_exits)  # type: ignore[arg-type]
    for bad_exits in (set(valid_exits), {i: e for i, e in enumerate(valid_exits)}):
        with pytest.raises(TypeError):
            rc.solve_statics(valid_hub, bad_exits, 10.0)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            rc.max_supported_weight_n(valid_hub, bad_exits)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            rc.line_directions(valid_hub, bad_exits)  # type: ignore[arg-type]
    for bad_len in (-10.0, -0.001, math.nan, math.inf, -math.inf, True, "5.0"):
        with pytest.raises(ValueError):
            rc.cut_length_m(spec, bad_len)  # type: ignore[arg-type]
        with pytest.raises(ValueError):
            rc.max_working_length_m(spec, bad_len)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        rc.cut_length_m("not-a-spec", 5.0)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        rc.max_working_length_m("not-a-spec", 3.0)  # type: ignore[arg-type]

    # CARBON-R21-6: STRINGMAN-BUILD.md names every build listed in SM-13's shared_with column.
    shared_builds = [s.strip() for s in bom_by_id["SM-13"]["shared_with"].split(";") if s.strip()]
    assert set(shared_builds) == {"xlerobot", "hexapods", "tk1"}
    petg_line = next(ln for ln in manual.splitlines() if "PETG spool as shared with" in ln)
    for slug in shared_builds:
        assert slug in petg_line, (slug, petg_line)


def test_r23_gram_conditioning_alpha_tol_large_scale_clearance_and_mutant_kills() -> None:
    # NEON-3 #1: off-diagonal Gram pivot bypass rejected consistently by symmetric LDL^T conditioning.
    for eps in (1e-9, 1e-8, 1e-7):
        exits_nc = [(0.0, 0.0, 2.0), (1.0, 0.0, 2.0), (2.0, eps, 2.0), (3.0, 0.0, 2.0)]
        with pytest.raises(ValueError, match="singular|degenerate"):
            rc.solve_statics((1.5, 0.0, 1.0), exits_nc, 10.0, 0.0, 100.0)
        with pytest.raises(ValueError, match="singular|degenerate"):
            rc.max_supported_weight_n((1.5, 0.0, 1.0), exits_nc, 0.0, 100.0)

    # NEON-3 #1b: zero-tolerance alpha_interval jitter on zero-minor feasible poses never returns unreachable.
    for eps in (1e-5, 0.01, 0.1, 2.0):
        exits_ok = [(0.0, 0.0, 2.0), (1.0, 0.0, 2.0), (2.0, eps, 2.0), (3.0, 0.0, 2.0)]
        sol = rc.solve_statics((1.5, 0.0, 1.0), exits_ok, 10.0, 0.0, 100.0)
        assert sol.status == rc.STATUS_OK, (eps, sol)
        assert sol.residual_n <= rc.RESIDUAL_TOLERANCE_N
    lo, hi = rc.alpha_interval((2.71, 5.86, -3.944e-31, 5.86), (0.5, -0.5, -0.0, 0.5), 0.0, 100.0)
    assert lo <= hi

    # NEON-3 #2: tilted near-coplanar exits & ill-conditioned shallow pose raise in max_supported_weight_n.
    tilted = [(0.0, 0.0, 2.0), (1.0, 1.0, 2.0), (2.0 - 1e-9, 2.0 + 1e-9, 2.0), (3.0, 3.0, 2.0)]
    with pytest.raises(ValueError, match="singular|degenerate|ill-conditioned"):
        rc.solve_statics((1.5, 1.5, 1.0), tilted, 10.0)
    with pytest.raises(ValueError, match="singular|degenerate|ill-conditioned"):
        rc.max_supported_weight_n((1.5, 1.5, 1.0), tilted)

    sq = ((0.0, 0.0, 2.0), (4.0, 0.0, 2.0), (4.0, 4.0, 2.0), (0.0, 4.0, 2.0))
    # RM03 kill + max_supported_weight_n force-residual guard kill.
    with pytest.raises(ValueError, match="force residual"):
        rc.solve_statics((3.9, 0.1, 2.0 - 2.8e-7), sq, 100.0, 0.0, 1e15)
    with pytest.raises(ValueError, match="force residual"):
        rc.max_supported_weight_n((3.9, 0.1, 2.0 - 2.8e-7), sq, 0.0, 1e15)

    # NEON-3 #3: max_supported_weight_n & solve_statics stay aligned at 1e200 tension limit.
    for hub in ((2.0, 2.0, 1.0), (1.0, 1.0, 1.0)):
        mw = rc.max_supported_weight_n(hub, sq, 0.0, 1e200)
        assert mw is not None and math.isfinite(mw)
        sol_big = rc.solve_statics(hub, sq, mw, 0.0, 1e200)
        assert sol_big.status == rc.STATUS_OK, (hub, mw, sol_big)

    # OPUS-6: exact 5 cm decimal clearances accepted; 4.9 cm rejected.
    for h, rod in ((3.13, 2.95), (2.57, 2.39), (2.63, 2.45)):
        spec_5cm = rc.RoomSpec(length_m=4.0, width_m=4.0, height_m=h, gripper_rod_m=rod)
        assert spec_5cm.anchor_z_m - spec_5cm.gripper_rod_m == pytest.approx(0.05, abs=1e-12)
    with pytest.raises(ValueError, match="clearance"):
        rc.RoomSpec(length_m=4.0, width_m=4.0, height_m=3.13, gripper_rod_m=2.951)

    # OPUS-5 RM13 kill: non-finite _solve3 output raises explicit non-finite solution error.
    with pytest.raises(ValueError, match="non-finite solution"):
        rc.solve_statics((2.0, 2.0, 1.0), sq, 1.7e308, 0.0, 1.7e308)

    # OPUS-5 RM14 kill: 1e-200-scaled geometry uses math.hypot without underflow.
    ex_ref = ((0.0, 0.0, 2.5), (4.0, 0.0, 2.5), (4.0, 4.0, 2.5), (0.0, 4.0, 2.5))
    scale = 1e-200
    dirs_ref = rc.line_directions((2.0, 2.0, 1.0), ex_ref)
    dirs_tiny = rc.line_directions(
        (2.0 * scale, 2.0 * scale, 1.0 * scale),
        tuple(tuple(c * scale for c in pt) for pt in ex_ref),
    )
    for d_ref, d_tiny in zip(dirs_ref, dirs_tiny):
        assert d_tiny == pytest.approx(d_ref, abs=1e-12)


def test_r24_statics_force_scale_tolerance_zero_clamp_and_buffer_guards() -> None:
    sq = ((0.0, 0.0, 2.0), (4.0, 0.0, 2.0), (4.0, 4.0, 2.0), (0.0, 4.0, 2.0))

    # OPUS-5: huge tension_limit_n never scales lower/interval tolerance to accept infeasible or slack poses.
    sol_unreach_big = rc.solve_statics((5.0, 2.0, 1.0), sq, 1.0, 0.0, 1e12)
    assert sol_unreach_big.status == rc.STATUS_UNREACHABLE
    assert min(sol_unreach_big.tensions_n) < 0.0

    sol_slack_big = rc.solve_statics((2.0, 2.0, 1.0), sq, 1.0, 1.5, 1e12)
    assert sol_slack_big.status == rc.STATUS_SLACK

    for tiny_w in (1e-9, 1e-13):
        sol_tiny = rc.solve_statics((5.0, 2.0, 1.0), sq, tiny_w, 0.0, 500.0)
        assert sol_tiny.status == rc.STATUS_UNREACHABLE, (tiny_w, sol_tiny)

    # OPUS-5 property: max_supported_weight_n == 0.0 implies no W > 0 solves to STATUS_OK.
    for ext_hub in ((5.0, 2.0, 1.0), (4.5, 2.0, 1.0), (-0.5, 2.0, 1.0)):
        assert rc.max_supported_weight_n(ext_hub, sq, 0.0, 1e12) == 0.0
        for w in (1e-12, 1e-9, 1e-3, 1.0, 1e6):
            assert rc.solve_statics(ext_hub, sq, w, 0.0, 1e12).status != rc.STATUS_OK

    # alpha_interval n == 0 lower bound does NOT widen with huge tension_limit_n.
    lo_z, hi_z = rc.alpha_interval((2.0, 2.0, -0.5, 2.0), (0.5, -0.5, 0.0, 0.5), 0.0, 1e12)
    assert lo_z > hi_z

    # OPUS-10 (rc-zero-clamp kill): tiny negative numerical noise clamps cleanly to >= 0.0.
    sol_clamp = rc.solve_statics((0.25, 0.5, 1.5), sq, 1e6, 0.0, 1e7)
    assert sol_clamp.status == rc.STATUS_OK
    assert min(sol_clamp.tensions_n) >= 0.0

    # NEON-5 & CARBON-5: reject memoryview, bytearray, bytes, str, and range uniformly.
    for bad_vec in (memoryview(b"\x02\x02\x01"), bytearray(b"\x02\x02\x01"), b"\x02\x02\x01", "123", range(1, 4)):
        with pytest.raises(TypeError):
            rc.solve_statics(bad_vec, sq, 10.0)  # type: ignore[arg-type]
        with pytest.raises(TypeError):
            rc.max_supported_weight_n(bad_vec, sq)  # type: ignore[arg-type]
    for bad_exits in (memoryview(b"1234"), bytearray(b"1234"), range(4)):
        with pytest.raises(TypeError):
            rc.solve_statics((2.0, 2.0, 1.0), bad_exits, 10.0)  # type: ignore[arg-type]
    for bad_loads in (memoryview(b"abc"), bytearray(b"abc"), b"abc", "123", range(1, 4)):
        with pytest.raises(TypeError):
            rc.power_line_budget(5.0, loads_w=bad_loads)  # type: ignore[arg-type]


def test_r25_max_supported_weight_scale_invariance_and_tol_mutant_kills() -> None:
    room = rc.RoomSpec(3.0, 3.0, 2.5)
    exits = rc.line_exits(room)
    sq = ((0.0, 0.0, 2.0), (4.0, 0.0, 2.0), (4.0, 4.0, 2.0), (0.0, 4.0, 2.0))

    # NEON-R24-4: max_supported_weight_n uses force-scale-invariant tolerances consistent with solve_statics.
    for pt, min_t, tlim in (
        ((0.5, 0.5, 1.25), 8e-11, 1e-10),
        ((0.01, 0.01, 2.35), 8e-11, 1e-10),
        ((0.1, 0.1, 2.35), 9.9e-9, 1e-8),
        ((0.1, 0.1, 2.35), 9.9e-11, 1e-10),
    ):
        assert rc.max_supported_weight_n(pt, exits, min_t, tlim) is None

    # Exact linear scale invariance across 1e-10, 1.0, and 1e6 force scales, plus solve_statics agreement.
    w_unit = rc.max_supported_weight_n((1.5, 1.5, 1.25), exits, 0.1, 1.0)
    assert w_unit is not None and w_unit > 0.0
    for scale in (1e-10, 1e-6, 1e4):
        w_s = rc.max_supported_weight_n((1.5, 1.5, 1.25), exits, 0.1 * scale, 1.0 * scale)
        assert w_s is not None and w_s == pytest.approx(w_unit * scale, rel=1e-9)
        sol_s = rc.solve_statics((1.5, 1.5, 1.25), exits, w_s, 0.1 * scale, 1.0 * scale)
        assert sol_s.feasible, (scale, w_s, sol_s)
        assert max(sol_s.tensions_n) <= 1.0 * scale * (1.0 + 1e-8)
        assert min(sol_s.tensions_n) >= 0.1 * scale * (1.0 - 1e-8)

    # NEON-R24-9 (kills M11_room_calc_statics_limit_tol): small-force limit_tol scales with min(1.0, force_scale).
    sol_small_over = rc.solve_statics((0.5, 0.5, 1.25), exits, 4e-10, 8e-11, 1e-10)
    assert sol_small_over.status == rc.STATUS_OVER_LIMIT

    # NEON-R24-9 (kills M11b_room_calc_interval_tol): interval_tol scales with force_scale at large boundary forces.
    sol_big_boundary = rc.solve_statics((0.0, 0.7, 1.1), sq, 1e6, 0.0, 1e7)
    assert sol_big_boundary.status == rc.STATUS_OK
    assert min(sol_big_boundary.tensions_n) >= 0.0


def test_r26_solve_statics_tiny_weight_below_min_tension_boundary() -> None:
    # CARBON-R25-4: pull_scale (T >= 0) must not be inflated by min_tension_n when weight_n << min_tension_n.
    exits = ((0.0, 0.0, 2.31), (4.27, 0.0, 2.31), (4.27, 3.66, 2.31), (0.0, 3.66, 2.31))
    sol_out = rc.solve_statics((-1e-6, 1.83, 1.0), exits, weight_n=1e-6, min_tension_n=1.5, tension_limit_n=28.0)
    assert sol_out.status == rc.STATUS_UNREACHABLE
    assert sol_out.residual_n <= 1e-20

    sol_in = rc.solve_statics((2.13, 1.83, 1.0), exits, weight_n=1e-6, min_tension_n=1.5, tension_limit_n=28.0)
    assert sol_in.status == rc.STATUS_SLACK
    assert min(sol_in.tensions_n) >= 0.0
    assert sol_in.residual_n <= 1e-20


