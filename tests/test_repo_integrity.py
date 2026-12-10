"""Tests for the root tools: validate_repo.py, order_planner.py and sync_docs.py.

Small repositories written to tmp_path pin down each rule. The live checks at the
end run the same code on this checkout; strict validation needs every build merged.
"""

from __future__ import annotations

import csv
import io
import json
import os
import re
import shutil
import subprocess
import sys
from datetime import date
from decimal import Decimal
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import bom_schema as bs
import order_planner as op
import sync_docs
import validate_repo as vr

# Built by concatenation so this file does not trip the leak check it tests.
USERS = "/" + "Users" + "/"
HOME = "/" + "home" + "/"
FOLDERS = "/" + "var" + "/" + "folders" + "/"
WIN_USERS_BS = "C:" + "\\" + "Users" + "\\"
WIN_USERS_FS = "C:" + "/" + "Users" + "/"
FILE_URL = "file" + ":" + "///"

TODAY = date(2026, 12, 8)
CARRY = {
    "id": "B01",
    "status": "reused_from_alpha",
    "qty": "1",
    "unit_usd": "0.00",
    "line_usd": "0.00",
    "lead_time_days": "",
}


def make_row(**columns: str) -> dict[str, str]:
    """A valid, not-yet-ordered BOM row; keyword arguments replace columns."""
    data = {
        "id": "A01",
        "category": "Electronics",
        "item": "USB-C cable",
        "part_number": "CAB-1",
        "qty": "2",
        "unit_usd": "4.50",
        "line_usd": "9.00",
        "vendor": "Example Supply",
        "url": "https://example.com/cable",
        "lead_time_days": "5",
        "status": "not_ordered",
        "shared_with": "",
        "trap_warning": "",
    }
    unknown = set(columns) - set(data)
    assert not unknown, f"not BOM columns: {sorted(unknown)}"
    data.update(columns)
    return data


def bom_text(*rows: dict[str, str]) -> str:
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(bs.BOM_COLUMNS)
    for data in rows:
        writer.writerow([data[column] for column in bs.BOM_COLUMNS])
    return out.getvalue()


def write(root: Path, rel: str, text: str) -> Path:
    path = root / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    return path


def write_bom(root: Path, slug: str, *rows: dict[str, str]) -> Path:
    return write(root, f"builds/{slug}/bom.csv", bom_text(*rows))


def parse(root: Path, text: str) -> tuple[list[bs.BomRow], list[bs.Issue]]:
    return bs.parse_bom(write(root, "builds/alpha/bom.csv", text), root, "alpha")


def load(root: Path) -> list[bs.Build]:
    builds, issues = bs.load_builds(root)
    assert issues == [], [str(issue) for issue in issues]
    return builds


def relaxed(root: Path) -> vr.Report:
    return vr.validate(root, allow_empty_builds=True)


def messages(report: vr.Report, check: str) -> str:
    return "\n".join(issue.message for issue in report.issues if issue.check == check)


def quoted(issues: list[bs.Issue], check: str) -> set[str]:
    """The first quoted value of each error message, e.g. the raw link target."""
    return {issue.message.split("'")[1] for issue in issues if issue.check == check}


def two_builds(root: Path) -> list[bs.Build]:
    """alpha buys servos and a driver board; beta shares the servo variant and reuses
    alpha's board. Totals: alpha $104.34, beta $50.28 (+$12.00 reused)."""
    trap = "Order the 7.4 V C001; the 12 V C047 burns out on a 7.4 V bus"
    servo = {
        "category": "Actuators",
        "item": "Feetech STS3215 servo 7.4 V",
        "part_number": "STS3215-C001",
        "unit_usd": "13.89",
        "vendor": "Feetech / Alibaba",
        "url": "https://example.com/sts3215-c001",
        "lead_time_days": "21",
        "trap_warning": trap,
    }
    write_bom(
        root,
        "alpha",
        make_row(id="A01", qty="6", line_usd="83.34", **servo),
        make_row(
            id="A02",
            item="Servo driver board",
            part_number="BOARD-1",
            qty="1",
            unit_usd="12.00",
            line_usd="12.00",
            url="https://example.com/board",
            lead_time_days="7",
        ),
        make_row(
            id="A03",
            category="Power",
            item="5 V 4 A power supply",
            part_number="PSU-5V4A",
            qty="1",
            unit_usd="9.00",
            line_usd="9.00",
            url="https://example.com/psu",
            lead_time_days="3",
        ),
    )
    write_bom(
        root,
        "beta",
        make_row(id="B01", qty="2", line_usd="27.78", **servo),
        make_row(
            id="B02",
            category="Actuators",
            item="Feetech STS3215 servo 12 V",
            part_number="STS3215-C047",
            qty="1",
            unit_usd="18.50",
            line_usd="18.50",
            url="https://example.com/sts3215-c047",
            lead_time_days="21",
            trap_warning="12 V variant <C047>: never mix it with C001 & never on the *7.4 V* bus",
        ),
        make_row(
            **(CARRY | {"id": "B03", "item": "Servo driver board (reused)", "part_number": "BOARD-1"})
        ),
        make_row(
            id="B04",
            category="Fasteners",
            item="M3 x 8 screws",
            part_number="",
            qty="1",
            unit_usd="4.00",
            line_usd="4.00",
            vendor="Hardware store",
            url="",
            lead_time_days="0",
        ),
    )
    return load(root)


# BOM schema ---------------------------------------------------------------------------


def test_valid_synthetic_repo_passes(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", make_row())
    write(tmp_path, "README.md", "# Demo\n\nThe [alpha BOM](builds/alpha/bom.csv) is valid.\n")
    report = relaxed(tmp_path)
    assert report.ok, report.render()
    assert report.status("schema") == "ok"
    assert report.status("price") == "ok"
    assert report.status("build") == "warn"  # alpha is not in the build catalog
    assert report.status("sync") == "skip"
    assert report.render().endswith("PASS: 0 error(s), 1 warning(s) (allow-empty-builds)")


@pytest.mark.parametrize(
    ("qty", "unit", "line"),
    [
        ("2", "4.50", "9.00"),
        ("0.5", "19.99", "10.00"),
        ("0.25", "24.99", "6.25"),
        ("1", "0.125", "0.13"),
        ("1", "0.125", "0.12"),
        ("3", "0", "0.00"),
    ],
)
def test_line_total_matches_qty_times_unit_to_the_cent(
    tmp_path: Path, qty: str, unit: str, line: str
) -> None:
    rows, issues = parse(tmp_path, bom_text(make_row(qty=qty, unit_usd=unit, line_usd=line)))
    assert issues == []
    assert rows[0].line_usd == Decimal(line)


@pytest.mark.parametrize(
    ("qty", "unit", "line", "expected"),
    [
        ("3", "1.10", "3.31", "3.30"),
        ("2", "4.50", "9.01", "9.00"),
        ("1", "0.125", "0.11", "0.13"),
        ("12", "15.49", "185.87", "185.88"),
    ],
)
def test_line_total_mismatch_fails_the_price_check(
    tmp_path: Path, qty: str, unit: str, line: str, expected: str
) -> None:
    _, issues = parse(tmp_path, bom_text(make_row(qty=qty, unit_usd=unit, line_usd=line)))
    assert [(issue.check, issue.line) for issue in issues] == [("price", 2)]
    assert f"line_usd {line} != qty {qty} x unit_usd {unit} = {expected}" in issues[0].message


@pytest.mark.parametrize(
    ("column", "value"),
    [("qty", "-2"), ("unit_usd", "-4.50"), ("line_usd", "-9.00")],
)
def test_negative_numbers_fail_and_drop_the_row(tmp_path: Path, column: str, value: str) -> None:
    rows, issues = parse(tmp_path, bom_text(make_row(**{column: value})))
    assert rows == []
    assert [(issue.check, issue.line) for issue in issues] == [("price", 2)]
    assert f"negative {column} {value}" in issues[0].message


HIGH_RISK = [
    ("Feetech STS3215 servo, 7.4 V", "STS3215-C001", "STS3215"),
    ("Waveshare ST3215 serial bus servo", "ST3215", "STS3215"),
    ("Feetech SCS0009 micro servo", "SCS0009", "SCS0009"),
    ("Damiao gimbal motor", "DM-H6215", "DM-H6215"),
    ("Damiao gimbal motor", "DM H6215", "DM-H6215"),
    ("TowerPro metal-gear servo", "MG996R", "MG996R"),
    ("MG996R metal-gear servo", "", "MG996R"),
]


@pytest.mark.parametrize(("item", "part", "label"), HIGH_RISK)
def test_high_risk_part_without_a_trap_warning_fails(
    tmp_path: Path, item: str, part: str, label: str
) -> None:
    _, issues = parse(tmp_path, bom_text(make_row(item=item, part_number=part)))
    assert [issue.check for issue in issues] == ["trap"]
    assert f"{label} is a known high-risk part" in issues[0].message


@pytest.mark.parametrize(("item", "part", "label"), HIGH_RISK)
def test_high_risk_part_with_a_trap_warning_passes(
    tmp_path: Path, item: str, part: str, label: str
) -> None:
    text = bom_text(make_row(item=item, part_number=part, trap_warning="Check the variant code"))
    rows, issues = parse(tmp_path, text)
    assert issues == []
    assert label in rows[0].high_risk


@pytest.mark.parametrize(
    ("item", "part"),
    [("SG90 micro servo", "SG90"), ("Feetech STS3250 servo", "STS3250"), ("MG995 servo", "MG995")],
)
def test_other_parts_need_no_trap_warning(tmp_path: Path, item: str, part: str) -> None:
    rows, issues = parse(tmp_path, bom_text(make_row(item=item, part_number=part)))
    assert issues == []
    assert rows[0].high_risk == ()


@pytest.mark.parametrize(
    ("columns", "check", "fragment"),
    [
        ({"status": "bought"}, "schema", "status 'bought' must be one of"),
        ({"line_usd": "9.0"}, "schema", "must have exactly two decimals"),
        ({"qty": "two"}, "schema", "qty 'two' is not a number"),
        ({"unit_usd": ""}, "schema", "unit_usd '' is not a number"),
        ({"lead_time_days": "2 weeks"}, "schema", "must be whole days"),
        ({"lead_time_days": "14-7"}, "schema", "range '14-7' is reversed"),
        ({"lead_time_days": ""}, "schema", "lead_time_days is empty"),
        ({"url": "ftp://example.com/x"}, "schema", "is not an http(s) URL"),
        ({"id": ""}, "schema", "empty id"),
        ({"item": ""}, "schema", "A01: empty item"),
        (
            {"status": "reused_from_beta", "unit_usd": "4.50"},
            "price",
            "carry-over rows must have unit_usd 0.00",
        ),
    ],
)
def test_bad_fields_are_reported_once(
    tmp_path: Path, columns: dict[str, str], check: str, fragment: str
) -> None:
    _, issues = parse(tmp_path, bom_text(make_row(**columns)))
    assert [(issue.check, issue.line) for issue in issues] == [(check, 2)]
    assert fragment in issues[0].message


def test_lead_ranges_carry_overs_and_excel_byte_order_marks_parse(tmp_path: Path) -> None:
    text = "\ufeff" + bom_text(
        make_row(lead_time_days="7-14"),
        make_row(**(CARRY | {"id": "A02", "lead_time_days": ""})),
        make_row(**(CARRY | {"id": "A03", "status": "reused", "shared_with": "so101"})),
    )
    rows, issues = parse(tmp_path, text)
    assert issues == []
    assert [row.lead_time_days for row in rows] == [14, None, None]
    assert [row.carry_source for row in rows] == [None, "alpha", "so101"]


def test_header_must_match_exactly(tmp_path: Path) -> None:
    columns = list(bs.BOM_COLUMNS)
    columns[4], columns[5] = columns[5], columns[4]
    rows, issues = parse(tmp_path, ",".join(columns) + "\n" + bom_text(make_row()))
    assert rows == []
    [issue] = issues
    assert (issue.check, issue.line) == ("schema", 1)
    assert issue.message.startswith("header must be exactly " + ",".join(bs.BOM_COLUMNS))
    assert "columns out of order" in issue.message


def test_header_names_missing_and_unexpected_columns(tmp_path: Path) -> None:
    header = ",".join(bs.BOM_COLUMNS).replace("trap_warning", "notes")
    _, issues = parse(tmp_path, header + "\n")
    [issue] = issues
    assert "missing trap_warning" in issue.message
    assert "unexpected notes" in issue.message


def test_field_count_duplicate_ids_and_empty_files(tmp_path: Path) -> None:
    rows, issues = parse(tmp_path, bom_text(make_row(), make_row()) + "A03,Electronics,Short\n")
    assert [row.id for row in rows] == ["A01", "A01"]
    assert [(issue.line, issue.message) for issue in issues] == [
        (3, "A01: duplicate id (first used on line 2)"),
        (4, "expected 13 fields, found 3"),
    ]
    _, issues = parse(tmp_path, "")
    assert [issue.message for issue in issues] == ["file is empty; expected the BOM header"]


def test_validator_reports_bom_errors_by_file_and_line(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", make_row(), make_row(id="A02", qty="3"))
    report = relaxed(tmp_path)
    assert not report.ok
    [issue] = report.errors
    assert (issue.check, issue.path, issue.line) == ("price", "builds/alpha/bom.csv", 3)
    assert report.status("price") == "FAIL"
    assert "Fix the BOM errors first" in report.render()
    assert report.render().endswith("FAIL: 1 error(s), 1 warning(s) (allow-empty-builds)")


def test_extra_bom_files_are_validated_but_not_totalled(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", make_row())
    spares = make_row(id="S01", part_number="SPARE-1", qty="3", unit_usd="1.10", line_usd="3.31")
    write(tmp_path, "builds/alpha/bom_spares.csv", bom_text(spares))
    report = relaxed(tmp_path)
    [issue] = report.errors
    assert (issue.check, issue.path) == ("price", "builds/alpha/bom_spares.csv")
    [build] = report.builds
    assert build.total == Decimal("9.00")
    assert report.stats["bom_files"] == 2
    assert report.stats["bom_rows"] == 2


# builds and references ----------------------------------------------------------------


def test_empty_checkout_fails_strict_and_passes_allow_empty(tmp_path: Path) -> None:
    write(tmp_path, "README.md", "# Demo\n")
    strict = vr.validate(tmp_path)
    assert not strict.ok
    assert [issue.message for issue in strict.errors] == [
        "no builds found; pass --allow-empty-builds for a partial checkout"
    ]
    report = relaxed(tmp_path)
    assert report.ok, report.render()
    assert report.cost_table() == ["No builds found under builds/."]
    assert report.as_dict()["totals"] is None


def test_strict_mode_requires_every_catalog_build(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", make_row())
    strict = vr.validate(tmp_path)
    missing = {issue.path for issue in strict.errors if issue.check == "build"}
    assert missing == {f"builds/{info.slug}" for info in bs.CATALOG}
    assert relaxed(tmp_path).stats["builds_absent"] == len(bs.CATALOG)


def test_build_without_a_bom(tmp_path: Path) -> None:
    write(tmp_path, "builds/alpha/NOTES.md", "# Notes\n")
    strict = vr.validate(tmp_path)
    assert ("builds/alpha", "build has no bom.csv") in {
        (issue.path, issue.message) for issue in strict.errors
    }
    report = relaxed(tmp_path)
    assert report.ok, report.render()
    assert "build has no bom.csv" in {issue.message for issue in report.warnings}
    assert report.cost_rows()[0]["status"] == "no bom.csv"


def test_carry_over_sources_and_shared_with_tokens(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", make_row())
    write_bom(
        tmp_path,
        "beta",
        make_row(**CARRY),
        make_row(**(CARRY | {"id": "B02", "status": "reused_from_ghost"})),
        make_row(**(CARRY | {"id": "B03", "status": "reused_from_beta"})),
        make_row(**(CARRY | {"id": "B04", "status": "reused"})),
        make_row(id="B05", shared_with="tk1 zorblax"),
        make_row(
            **(CARRY | {"id": "B06", "item": "Mystery widget", "part_number": "", "url": ""}),
            category="Misc",
        ),
    )
    report = relaxed(tmp_path)
    refs = messages(report, "refs")
    assert "B01" not in refs
    assert "B02: carry-over source 'ghost' is not a build in this repository" in refs
    assert "B03: a build cannot reuse its own part" in refs
    assert "B04: carry-over row names no source" in refs
    assert "B05: shared_with names 'zorblax'" in refs
    assert "'tk1'" not in refs
    assert "B06: no line in alpha/bom.csv matches this carry-over" in refs
    assert [issue.level for issue in report.issues if issue.check == "refs"].count("error") == 3


def test_carry_over_from_an_absent_catalog_build(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", make_row(**(CARRY | {"status": "reused_from_so-101"})))
    report = relaxed(tmp_path)
    assert report.ok, report.render()
    assert report.stats["refs_skipped"] == 1
    strict = vr.validate(tmp_path)
    assert "B01: carry-over source build so-101 is not in builds/" in messages(strict, "refs")


# links ----------------------------------------------------------------------------------


def test_markdown_links_and_anchors(tmp_path: Path) -> None:
    write(tmp_path, "docs/guide.md", "# Guide\n\n## Wiring and power\n\nBack to [the top](#guide).\n")
    lines = [
        "# Demo",
        "",
        "Good: [guide](docs/guide.md), [part](docs/guide.md#wiring-and-power), [top](#demo).",
        "Bad: [missing](docs/nope.md) and [anchor](docs/guide.md#no-such-heading).",
        "![diagram](img/missing.png)",
        '<a href="docs/also-missing.md">html link</a>',
        "[ref]: docs/missing-ref.md",
        "[outside](../outside.md)",
        "External: [site](https://example.com/nope.md) and <mailto:someone@example.com>.",
        "Inline code `[x](in-code-span.md)` is not a link.",
        "<!-- [x](in-comment.md) -->",
        "```",
        "[x](in-fence.md)",
        "```",
    ]
    write(tmp_path, "README.md", "\n".join(lines) + "\n")
    report = relaxed(tmp_path)
    flagged = {(i.line, i.message.split("'")[1]) for i in report.errors if i.check == "link"}
    assert flagged == {
        (4, "docs/nope.md"),
        (4, "docs/guide.md#no-such-heading"),
        (5, "img/missing.png"),
        (6, "docs/also-missing.md"),
        (7, "docs/missing-ref.md"),
        (8, "../outside.md"),
    }
    assert "'../outside.md' points outside the repository" in messages(report, "link")


def test_partial_checkout_skips_links_into_absent_builds_and_study(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", make_row())
    write(
        tmp_path,
        "README.md",
        "# Demo\n\n[zeta](builds/zeta/GUIDE.md) [arm](builds/so-101/SO101-BUILD.md) "
        "[study](study/NOTES.md#intro)\n\n[typo](builds/alpha/MISSING.md)\n",
    )
    report = relaxed(tmp_path)
    assert report.stats["links_skipped"] == 3
    assert "3 into absent directories skipped" in report.detail("link")
    assert quoted(report.errors, "link") == {"builds/alpha/MISSING.md"}
    assert quoted(vr.validate(tmp_path).errors, "link") == {
        "builds/zeta/GUIDE.md",
        "builds/so-101/SO101-BUILD.md",
        "study/NOTES.md#intro",
        "builds/alpha/MISSING.md",
    }


@pytest.mark.parametrize(
    ("heading", "slug"),
    [
        ("Wiring and power", "wiring-and-power"),
        ("Step 3: flash the `ESP32-S3`", "step-3-flash-the-esp32-s3"),
        ("SO-101 (leader + follower)", "so-101-leader--follower"),
        ("**Bold** and _emphasis_", "bold-and-emphasis"),
        ("[Linked](https://example.com) heading", "linked-heading"),
        ("snake_case_name stays", "snake_case_name-stays"),
    ],
)
def test_github_slug(heading: str, slug: str) -> None:
    assert vr.github_slug(heading) == slug


def test_markdown_anchors_number_duplicates_and_skip_code() -> None:
    lines = (
        "# Setup",
        "## Setup",
        "Parts list",
        "----------",
        "```",
        "# not a heading",
        "```",
        '<a id="Wiring-Diagram"></a>',
        "### Setup",
    )
    assert vr.markdown_anchors("\n".join(lines)) == {
        "setup",
        "setup-1",
        "setup-2",
        "parts-list",
        "wiring-diagram",
    }


# leaks ----------------------------------------------------------------------------------


def test_leak_needles() -> None:
    assert vr.LEAK_NEEDLES == (WIN_USERS_BS, WIN_USERS_FS, USERS, HOME, FOLDERS)
    assert vr.FILE_URL == FILE_URL


@pytest.mark.parametrize(
    ("line", "needle"),
    [
        ("see " + USERS + "someone/robot/README.md", USERS),
        ("cd " + HOME + "pi/robot", HOME),
        ("temp dir /private" + FOLDERS + "xy/T/", FOLDERS),
        ("open " + FILE_URL + "tmp/page.html", FILE_URL),
        ("path " + WIN_USERS_BS + "alice\\robot", WIN_USERS_BS),
        ("path " + WIN_USERS_FS + "alice/robot", WIN_USERS_FS),
        ("[link](https://example.com) and " + USERS + "alice/file.txt", USERS),
    ],
)
def test_leak_in_flags_local_paths(line: str, needle: str) -> None:
    assert vr.leak_in(line) == needle


@pytest.mark.parametrize(
    "line",
    [
        "https://example.com" + HOME + "page",
        "https://github.com/someone" + USERS + "file",
        "~/robot/builds",
        "builds/so-101/SO101-BUILD.md",
        "/dev/ttyACM0 and /etc/udev/rules.d",
    ],
)
def test_leak_in_ignores_web_urls_and_portable_paths(line: str) -> None:
    assert vr.leak_in(line) is None


def test_leaked_paths_fail_the_leak_check(tmp_path: Path) -> None:
    write(tmp_path, "notes/setup.txt", "fine\nport: " + HOME + "pi/dev\n")
    write(tmp_path, "notes/many.md", "".join(f"line {n}: {USERS}x/{n}\n" for n in range(25)))
    (tmp_path / "notes" / "blob.bin").write_bytes(b"\0" + USERS.encode())
    report = relaxed(tmp_path)
    leaks = [issue for issue in report.errors if issue.check == "leak"]
    assert ("notes/setup.txt", 2) in {(issue.path, issue.line) for issue in leaks}
    many = [issue for issue in leaks if issue.path == "notes/many.md"]
    assert len(many) == vr.MAX_LEAKS_PER_FILE + 1
    assert many[0].message == "5 more line(s) with local paths"
    assert all(issue.path != "notes/blob.bin" for issue in leaks)


# html -----------------------------------------------------------------------------------

PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Test page</title>
<style>.bar { fill: url(#fade); }</style>
</head>
<body>
<a href="https://example.com/">External links are fine</a>
<a href="../README.md#demo">Back to the README</a>
<label for="q">Search</label> <input id="q">
<svg><defs><linearGradient id="fade"></linearGradient></defs><rect fill="url(#fade)"/></svg>
<script type="application/json" id="data">{"builds": [{"guide": "README.md"}]}</script>
<script>document.getElementById("q").focus();</script>
EXTRA
</body>
</html>
"""


def page_report(root: Path, extra: str = "") -> vr.Report:
    write(root, "README.md", "# Demo\n")
    write(root, "docs/page.html", PAGE.replace("EXTRA", extra))
    return relaxed(root)


def test_self_contained_page_passes(tmp_path: Path) -> None:
    report = page_report(tmp_path)
    assert report.ok, report.render()
    assert report.stats["html_files"] == 1


@pytest.mark.parametrize(
    ("extra", "fragment"),
    [
        (
            '<script src="https://cdn.example.com/lib.js"></script>',
            "<script src> loads 'https://cdn.example.com/lib.js' from the network",
        ),
        ('<img src="//cdn.example.com/x.png" alt="">', "loads '//cdn.example.com/x.png'"),
        ('<link rel="stylesheet" href="https://cdn.example.com/x.css">', "<link href> loads"),
        ('<a href="missing.html">Broken</a>', "broken link 'missing.html'"),
        ('<a href="../README.md#nope">Bad anchor</a>', "broken anchor '../README.md#nope'"),
        ('<a href="/README.md">Root-relative</a>', "'/README.md' is root-relative"),
        ('<button aria-controls="nowhere">Toggle</button>', 'aria-controls="nowhere"> names'),
        ('<svg><rect fill="url(#nogradient)"/></svg>', "references missing #nogradient"),
        ('<div id="q"></div>', "duplicate id 'q' on 2 elements"),
        ('<script type="application/json" id="x">{"a": 1,}</script>', "#x block is not valid JSON"),
        (
            '<script type="application/json" id="x">{"tool": "tools/missing.py"}</script>',
            "broken link 'tools/missing.py'",
        ),
        ('<script>fetch("data.json").then((r) => r.json());</script>', "script calls 'fetch('"),
        ('<script>import("./extra.js");</script>', "script calls 'import('"),
        ("<style>@import url(theme.css);</style>", "CSS @import"),
        (
            '<div style="background: url(https://cdn.example.com/bg.png)"></div>',
            "CSS url(https://cdn.example.com/bg.png) loads from the network",
        ),
    ],
)
def test_page_problems_fail_the_html_check(tmp_path: Path, extra: str, fragment: str) -> None:
    report = page_report(tmp_path, extra)
    assert report.status("html") == "FAIL"
    assert fragment in messages(report, "html")


# command line ---------------------------------------------------------------------------


def run_tool(name: str, *args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(ROOT / "tools" / name), *args],
        capture_output=True,
        text=True,
        check=False,
        timeout=120,
    )


def test_validator_cli_exit_codes_and_json(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", make_row())
    passed = run_tool("validate_repo.py", "--root", str(tmp_path), "--allow-empty-builds")
    assert passed.returncode == 0, passed.stdout + passed.stderr
    assert passed.stdout.rstrip().splitlines()[-1].startswith("PASS:")

    strict = run_tool("validate_repo.py", "--root", str(tmp_path))
    assert strict.returncode == 1
    assert "catalog build SO-101 leader + follower arms is missing" in strict.stdout

    as_json = run_tool("validate_repo.py", "--root", str(tmp_path), "--allow-empty-builds", "--json")
    data = json.loads(as_json.stdout)
    assert (data["ok"], data["mode"], data["errors"]) == (True, "allow-empty-builds", 0)
    assert list(data["checks"]) == list(vr.CHECKS)

    write_bom(tmp_path, "alpha", make_row(qty="3"))
    failed = run_tool("validate_repo.py", "--root", str(tmp_path), "--allow-empty-builds")
    assert failed.returncode == 1
    assert failed.stdout.rstrip().splitlines()[-1].startswith("FAIL: 1 error(s)")


def test_planner_and_sync_run_as_scripts(tmp_path: Path) -> None:
    two_builds(tmp_path)
    plan = run_tool("order_planner.py", "--root", str(tmp_path), "--deadline", "2026-12-17")
    assert plan.returncode == 0, plan.stderr
    assert "Wave 1: Long lead, 14+ days: order first" in plan.stdout

    unknown = run_tool("order_planner.py", "--root", str(tmp_path), "--builds", "zzz")
    assert unknown.returncode == 2
    assert "unknown build 'zzz' (known: alpha, beta)" in unknown.stderr

    stale = run_tool("sync_docs.py", "--root", str(tmp_path), "--check")
    assert stale.returncode == 1
    assert "README.md" in stale.stderr


# order planner --------------------------------------------------------------------------


@pytest.mark.parametrize(("lead", "wave"), [(21, 1), (14, 1), (13, 2), (1, 2), (0, 3)])
def test_wave_for(lead: int, wave: int) -> None:
    assert op.wave_for(lead) == wave


@pytest.mark.parametrize(
    ("vendor", "primary"),
    [
        ("US Retail (eSUN / Hatchbox)", "US Retail"),
        ("Seeed Studio / Waveshare", "Seeed Studio"),
        ("", "Unspecified vendor"),
    ],
)
def test_primary_vendor(vendor: str, primary: str) -> None:
    assert op.primary_vendor(vendor) == primary


@pytest.mark.parametrize(
    ("columns", "key"),
    [
        ({"item": "Feetech STS3215 servo", "part_number": "STS3215-C001"}, "STS3215-C001"),
        ({"item": "Feetech STS3215 servo", "part_number": "STS3215 C047 12V"}, "STS3215-C047"),
        ({"item": "Waveshare ST3215 servo 12 V", "part_number": "ST3215"}, "STS3215@12V"),
        (
            {"item": "MG996R metal-gear servo", "part_number": "", "category": "Actuators"},
            "MG996R",
        ),
        ({"item": "Driver board", "part_number": "BOARD-1 (rev B)"}, "BOARD1"),
        ({"item": "M3 x 8 screws", "part_number": ""}, "ITEM:M3X8SCREWS"),
    ],
)
def test_cart_key(tmp_path: Path, columns: dict[str, str], key: str) -> None:
    rows, issues = parse(tmp_path, bom_text(make_row(trap_warning="checked", **columns)))
    assert issues == []
    assert op.cart_key(rows[0]) == key


def test_same_servo_variant_merges_across_builds_and_c047_stays_apart(tmp_path: Path) -> None:
    plan = op.build_plan(two_builds(tmp_path), today=TODAY)
    lines = {line.key: line for line in plan.cart}
    c001 = lines["STS3215-C001"]
    assert (c001.qty, c001.total, c001.builds) == (Decimal(8), Decimal("111.12"), ["alpha", "beta"])
    assert (c001.wave, c001.high_risk) == (1, ("STS3215",))
    assert lines["STS3215-C047"].builds == ["beta"]
    assert lines["ITEM:M3X8SCREWS"].wave == 3


def test_plan_totals_count_reused_parts_once(tmp_path: Path) -> None:
    plan = op.build_plan(two_builds(tmp_path), today=TODAY)
    assert plan.listed == Decimal("154.62")
    assert plan.standalone("alpha") == Decimal("104.34")
    assert plan.standalone("beta") == Decimal("62.28")
    assert plan.standalone_total == Decimal("166.62")
    assert plan.cash_out == Decimal("154.62")
    assert plan.savings == Decimal("12.00")
    [carry] = plan.carryovers
    assert carry.match is not None
    assert (carry.method, carry.match.id, carry.value, carry.covered) == (
        "same part number",
        "A02",
        Decimal("12.00"),
        True,
    )
    assert [len(plan.wave_lines(wave)) for wave in (1, 2, 3)] == [2, 2, 1]
    assert [c.row.id for c in plan.reused()] == ["B03"]


def test_shared_page_note_only_flags_lines_from_different_builds(tmp_path: Path) -> None:
    index = "https://example.com/project-bom"
    hub = "https://example.com/hub"
    write_bom(
        tmp_path,
        "alpha",
        make_row(id="A01", part_number="ROD-1", url=index),
        make_row(id="A02", part_number="ROD-2", url=index),
        make_row(id="A03", part_number="HUB-1", url=hub),
    )
    write_bom(tmp_path, "beta", make_row(id="B01", part_number="HUB-2", url=hub + "/"))
    notes = op.build_plan(load(tmp_path), today=TODAY).notes
    [note] = [note for note in notes if note.startswith("Same product page")]
    assert "HUB1 (alpha)" in note
    assert "HUB2 (beta)" in note
    assert "ROD" not in note
    assert note.endswith(", kept as separate lines: check whether one order covers both.")


@pytest.mark.parametrize(
    ("items", "joined"),
    [([], ""), (["a"], "a"), (["a", "b"], "a and b"), (["a", "b", "c"], "a, b and c")],
)
def test_join_names(items: list[str], joined: str) -> None:
    assert bs.join_names(items) == joined


def test_planning_one_build_buys_the_parts_it_reuses(tmp_path: Path) -> None:
    plan = op.build_plan(two_builds(tmp_path), selected=["beta"], today=TODAY)
    [carry] = plan.carryovers
    assert not carry.covered
    assert [(line.key, line.total) for line in plan.cart if line.kind == "carry"] == [
        ("BOARD1", Decimal("12.00"))
    ]
    assert plan.cash_out == plan.standalone_total == Decimal("62.28")
    assert plan.savings == 0


SOURCE_ROWS = (
    make_row(
        id="A01",
        item="Servo driver board",
        part_number="BOARD-1",
        qty="1",
        unit_usd="12.00",
        line_usd="12.00",
        url="https://example.com/board",
    ),
    make_row(
        id="A02",
        category="Power",
        item="5 V 4 A power supply",
        part_number="PSU-5V4A",
        qty="1",
        unit_usd="9.00",
        line_usd="9.00",
        url="https://example.com/psu",
    ),
    make_row(
        id="A03",
        category="Fasteners",
        item="M3 screw assortment",
        part_number="M3-KIT",
        qty="1",
        unit_usd="7.00",
        line_usd="7.00",
        url="https://example.com/m3",
    ),
    make_row(
        id="A04",
        category="Fasteners",
        item="M2 screw assortment",
        part_number="M2-KIT",
        qty="1",
        unit_usd="6.00",
        line_usd="6.00",
        url="https://example.com/m2",
    ),
)


@pytest.mark.parametrize(
    ("columns", "method", "matched", "value"),
    [
        ({"part_number": "BOARD-1 (spare)", "qty": "2"}, "same part number", "A01", "24.00"),
        ({"part_number": "", "url": "https://EXAMPLE.com/psu/"}, "same URL", "A02", "9.00"),
        ({"part_number": "", "url": "", "item": "Alpha arm, whole"}, "whole build", None, "34.00"),
        (
            {"part_number": "", "url": "", "item": "Bench supply", "category": "Power"},
            "same category",
            "A02",
            "9.00",
        ),
        (
            {"part_number": "", "url": "", "item": "M3 screw assortment leftovers"},
            "similar name",
            "A03",
            "7.00",
        ),
        (
            {"part_number": "", "url": "", "item": "Mystery widget", "category": "Misc"},
            "no match",
            None,
            "0.00",
        ),
    ],
)
def test_match_carryover(
    tmp_path: Path, columns: dict[str, str], method: str, matched: str | None, value: str
) -> None:
    write_bom(tmp_path, "alpha", *SOURCE_ROWS)
    write_bom(tmp_path, "beta", make_row(**(CARRY | {"category": "Hardware"} | columns)))
    alpha, beta = load(tmp_path)
    found, hit, worth = op.match_carryover(beta.rows[0], alpha)
    assert found == method
    assert (hit.id if hit else None) == matched
    assert worth == Decimal(value)


def test_whole_build_carry_over_covers_the_other_reused_parts(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", *SOURCE_ROWS)
    write_bom(
        tmp_path,
        "beta",
        make_row(**(CARRY | {"part_number": "", "url": "", "item": "Alpha arm, whole"})),
        make_row(**(CARRY | {"id": "B02", "part_number": "BOARD-1"})),
        make_row(id="B03", item="Gripper tips", part_number="TIP-1", qty="1", unit_usd="3.00",
                 line_usd="3.00"),
    )
    plan = op.build_plan(load(tmp_path), selected=["beta"], today=TODAY)
    carry = {c.row.id: c for c in plan.carryovers}
    assert (carry["B01"].method, carry["B01"].covered) == ("whole build", False)
    assert carry["B02"].covered
    assert [line.key for line in plan.cart if line.kind == "carry"] == ["build:alpha"]
    assert plan.cash_out == Decimal("37.00")


@pytest.mark.parametrize(
    ("lead", "arrival"),
    [
        (0, "on time"),
        (9, "on time"),
        (10, "late, in break"),
        (34, "late, in break"),
        (35, "misses break"),
    ],
)
def test_arrival_against_the_winter_break(lead: int, arrival: str) -> None:
    plan = op.build_plan([], today=TODAY)
    assert plan.arrival(lead) == arrival
    assert plan.order_by(21) == date(2026, 11, 26)


def test_planner_json(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    two_builds(tmp_path)
    assert op.main(["--root", str(tmp_path), "--today", "2026-12-08", "--json"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["totals"] == {
        "listed_usd": "154.62",
        "standalone_usd": "166.62",
        "cash_out_usd": "154.62",
        "savings_usd": "12.00",
    }
    first = data["waves"][0]
    assert (first["lines"], first["usd"], first["order_by"]) == (2, "129.62", "2026-11-26")
    assert {item["arrival"] for item in first["items"]} == {"late, in break"}
    assert data["waves"][2]["reused"] == 1
    assert data["carryovers"][0]["matched_id"] == "A02"
    assert data["bom_errors"] == []


def test_planner_text_for_one_build(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    two_builds(tmp_path)
    assert op.main(["--root", str(tmp_path), "--today", "2026-12-08", "--builds", "beta"]) == 0
    assert capsys.readouterr().out.startswith("Order plan for 1 build(s): beta")


def test_dashboard_payload_lists_dependencies_and_traps(tmp_path: Path) -> None:
    payload = op.dashboard_payload(two_builds(tmp_path))
    builds = {entry["slug"]: entry for entry in payload["builds"]}
    assert builds["beta"]["depends_on"] == ["alpha"]
    assert builds["beta"]["standalone_usd"] == "62.28"
    assert {(trap["build"], trap["id"]) for trap in payload["traps"]} == {
        ("alpha", "A01"),
        ("beta", "B01"),
        ("beta", "B02"),
    }
    assert (payload["deadline"], payload["window_end"]) == ("2026-12-17", "2027-01-11")


# generated docs -------------------------------------------------------------------------

README_STUB = f"# Demo\n\nIntro.\n\n{sync_docs.README_START}\n{sync_docs.README_END}\n\nFooter.\n"
DASHBOARD_STUB = """<!doctype html>
<html lang="en">
<head><meta charset="utf-8"><title>Dashboard</title></head>
<body>
<script type="application/json" id="bom-data">{}</script>
</body>
</html>
"""


def test_readme_block_round_trips(tmp_path: Path) -> None:
    builds = two_builds(tmp_path)
    once = sync_docs.update_readme(README_STUB, builds)
    assert sync_docs.update_readme(once, builds) == once
    assert once.startswith("# Demo\n\nIntro.\n\n" + sync_docs.README_START)
    assert once.endswith(sync_docs.README_END + "\n\nFooter.\n")
    assert "| **All builds** | | **$154.62** | $166.62 | | 21 days | | | |" in once
    assert (
        "Ordered together, the 2 builds cost **$154.62**. Bought one at a time they would "
        "cost $166.62, because beta reuses parts from alpha; sharing saves $12.00."
    ) in once
    with pytest.raises(ValueError, match="missing the generated-matrix markers"):
        sync_docs.update_readme("# Demo\n", builds)


def test_dashboard_json_is_escaped_and_round_trips(tmp_path: Path) -> None:
    builds = two_builds(tmp_path)
    block = sync_docs.dashboard_json(builds)
    assert not set(block) & set("<>&*")
    assert json.loads(block) == op.dashboard_payload(builds)
    once = sync_docs.update_dashboard(DASHBOARD_STUB, builds)
    assert sync_docs.update_dashboard(once, builds) == once
    with pytest.raises(ValueError, match="bom-data"):
        sync_docs.update_dashboard("<p>no data block</p>", builds)


def test_priced_skips_builds_without_a_bom(tmp_path: Path) -> None:
    write_bom(tmp_path, "alpha", make_row())
    (tmp_path / "builds" / "beta").mkdir()
    builds, _ = bs.load_builds(tmp_path)
    assert [build.slug for build in builds] == ["alpha", "beta"]
    assert [build.slug for build in sync_docs.priced(builds)] == ["alpha"]


def test_sync_reports_missing_stale_and_fresh_files(tmp_path: Path) -> None:
    builds = two_builds(tmp_path)
    assert sync_docs.readme_problem(tmp_path, builds) == "file is missing; it must hold the build matrix"
    write(tmp_path, "README.md", "# Demo\n")
    assert "missing the generated-matrix markers" in str(sync_docs.readme_problem(tmp_path, builds))
    write(tmp_path, "README.md", README_STUB)
    write(tmp_path, "docs/dashboard.html", DASHBOARD_STUB)
    stale = "is out of date; run python3 tools/sync_docs.py"
    assert sync_docs.readme_problem(tmp_path, builds) == "the build matrix " + stale
    assert sync_docs.dashboard_problem(tmp_path, builds) == "the bom-data block " + stale
    assert sync_docs.main(["--root", str(tmp_path), "--check"]) == 1
    assert sync_docs.main(["--root", str(tmp_path)]) == 0
    assert sync_docs.readme_problem(tmp_path, builds) is None
    assert sync_docs.dashboard_problem(tmp_path, builds) is None
    assert sync_docs.main(["--root", str(tmp_path), "--check"]) == 0


def test_sync_refuses_to_publish_broken_boms(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    write_bom(tmp_path, "alpha", make_row(qty="3"))
    write(tmp_path, "README.md", README_STUB)
    assert sync_docs.main(["--root", str(tmp_path)]) == 1
    assert "before syncing" in capsys.readouterr().err
    assert (tmp_path / "README.md").read_text(encoding="utf-8") == README_STUB


def catalog_repo(root: Path) -> None:
    """Every catalog build with a guide, a tool and a one-line BOM. AmazingHand reuses
    the SO-101 driver board, so the repo lists $132.00 and costs $144.00 bought apart."""
    for info in bs.CATALOG:
        write(root, info.guide, f"# {info.name}\n")
        if info.slug == "so-101":
            write(
                root,
                info.tool,
                "from types import SimpleNamespace\n"
                "def validate_bom_csv(path):\n"
                "    return SimpleNamespace(ok=True, issues=[])\n",
            )
        else:
            write(root, info.tool, "print('demo')\n")
        code = info.slug[:2].upper()
        frame = make_row(
            id=f"{code}01",
            item=f"{info.short} frame parts",
            part_number=f"FRAME-{code}",
            qty="1",
            unit_usd="20.00",
            line_usd="20.00",
        )
        extra = []
        if info.slug == "so-101":
            extra = [make_row(id="SO02", item="Servo driver board", part_number="BOARD-1",
                              qty="1", unit_usd="12.00", line_usd="12.00")]
        elif info.slug == "amazinghand":
            extra = [make_row(**(CARRY | {"id": "AM02", "status": "reused_from_so-101",
                                          "item": "Servo driver board", "part_number": "BOARD-1"}))]
        write_bom(root, info.slug, frame, *extra)
    write(root, "README.md", README_STUB)
    write(root, "docs/dashboard.html", DASHBOARD_STUB)


def test_full_catalog_repo_passes_strict_once_synced(tmp_path: Path) -> None:
    catalog_repo(tmp_path)
    assert vr.validate(tmp_path).status("sync") == "FAIL"
    assert sync_docs.main(["--root", str(tmp_path)]) == 0

    report = vr.validate(tmp_path)
    assert report.ok, report.render()
    assert report.status("sync") == "ok"
    assert report.totals() == {
        "listed_usd": "132.00",
        "standalone_usd": "144.00",
        "cash_out_usd": "132.00",
        "savings_usd": "12.00",
    }
    readme = (tmp_path / "README.md").read_text(encoding="utf-8")
    assert "because AmazingHand reuses parts from SO-101; sharing saves $12.00." in readme
    for info in bs.CATALOG:
        assert f"]({info.guide})" in readme
        assert f"]({info.tool})" in readme


def test_full_catalog_repo_flags_docs_that_drift_from_the_boms(tmp_path: Path) -> None:
    catalog_repo(tmp_path)
    assert sync_docs.main(["--root", str(tmp_path)]) == 0
    write_bom(tmp_path, "stringman", make_row(id="ST01", qty="1", unit_usd="25.00", line_usd="25.00"))
    report = vr.validate(tmp_path)
    assert report.status("sync") == "FAIL"
    assert {issue.path for issue in report.errors} == {"README.md", "docs/dashboard.html"}

    write_bom(tmp_path, "stringman", make_row(qty="3"))
    blocked = vr.validate(tmp_path)
    assert blocked.status("sync") == "skip"
    assert blocked.detail("sync") == "skipped while a build has BOM errors or no bom.csv"


# live checks on this checkout -----------------------------------------------------------


def test_live_repo_passes_allow_empty_validation() -> None:
    report = relaxed(ROOT)
    assert report.ok, report.render()


def test_live_repo_passes_strict_validation_once_every_build_is_merged() -> None:
    absent = [info.slug for info in bs.CATALOG if not (ROOT / "builds" / info.slug).is_dir()]
    if absent:
        pytest.skip("partial checkout without builds/" + ", builds/".join(absent))
    report = vr.validate(ROOT, strict=True)
    assert report.ok, report.render()
    assert not report.warnings, report.render()


def test_live_order_plan(capsys: pytest.CaptureFixture[str]) -> None:
    assert op.main(["--today", "2026-12-08", "--json"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert (data["deadline"], data["window_end"]) == ("2026-12-17", "2027-01-11")
    assert len(data["waves"]) == 3
    assert data["bom_errors"] == []


def test_live_dashboard_data_parses_and_page_has_no_comment_openers() -> None:
    text = (ROOT / "docs" / "dashboard.html").read_text(encoding="utf-8")
    pattern = r'<script type="application/json" id="([^"]+)">(.*?)</script>'
    blocks = dict(re.findall(pattern, text, re.DOTALL))
    assert {"bom-data", "portfolio-data"} <= set(blocks)
    for body in blocks.values():
        json.loads(body)
    assert "/" + "*" not in text


def test_live_readme_links_every_guide_and_tool() -> None:
    text = (ROOT / "README.md").read_text(encoding="utf-8")
    assert sync_docs.README_START in text
    assert sync_docs.README_END in text
    for info in bs.CATALOG:
        assert f"]({info.guide})" in text, info.guide
        assert f"]({info.tool})" in text, info.tool
    for rel in (
        "ROADMAP.md",
        "docs/dashboard.html",
        "tools/validate_repo.py",
        "tools/order_planner.py",
        "tools/sync_docs.py",
    ):
        assert f"]({rel})" in text, rel


def test_live_roadmap_names_every_build_in_sequence() -> None:
    text = (ROOT / "ROADMAP.md").read_text(encoding="utf-8")
    for name in ("SO-101", "Stringman", "AmazingHand", "XLeRobot", "Rocky", "Hexapods", "TK1"):
        assert name in text, name


def test_live_license_and_ci_workflow() -> None:
    license_text = (ROOT / "LICENSE").read_text(encoding="utf-8")
    assert license_text.startswith("MIT License")
    assert "Copyright (c) 2026 Tarushv Kosgi" in license_text
    ci = (ROOT / ".github" / "workflows" / "ci.yml").read_text(encoding="utf-8")
    for needle in (
        "push:",
        "pull_request:",
        "contents: read",
        "ruff check .",
        "pytest",
        "python3 tools/validate_repo.py --strict",
    ):
        assert needle in ci, needle
    actions = re.findall(r"uses:\s*(\S+)", ci)
    assert actions
    for action in actions:
        assert re.fullmatch(r"[\w.-]+/[\w.-]+@[0-9a-f]{40}", action), action


def test_hardened_schema_refs_prices_planner_and_dashboard(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # qty == 0 rejected in parse_bom
    rows, issues = parse(tmp_path, bom_text(make_row(qty="0", unit_usd="4.50", line_usd="0.00")))
    assert rows == []
    assert any("qty must be positive" in i.message for i in issues)

    # resolve_ref rejects bogus suffixes like so101-only and stringman_v2
    assert bs.resolve_ref("so101", ["so-101"]) == "so-101"
    assert bs.resolve_ref("rocky", ["rocky-desk"]) == "rocky-desk"
    assert bs.resolve_ref("so101-only", ["so-101"]) is None
    assert bs.resolve_ref("stringman_v2", ["stringman"]) is None
    assert bs.resolve_ref("amazinghand_pair", ["amazinghand"]) is None

    # Validator errors on self-ref shared_with, carry-over PN mismatch, and cross-BOM price conflict
    write_bom(
        tmp_path,
        "alpha",
        make_row(id="A01", part_number="SHARED-1", qty="1", unit_usd="10.00", line_usd="10.00"),
        make_row(
            id="A02",
            part_number="SELF-1",
            qty="1",
            unit_usd="5.00",
            line_usd="5.00",
            shared_with="alpha",
        ),
    )
    write_bom(
        tmp_path,
        "beta",
        make_row(id="B01", part_number="SHARED-1", qty="1", unit_usd="12.00", line_usd="12.00"),
        make_row(
            **(
                CARRY
                | {
                    "id": "B02",
                    "item": "Different part on same URL",
                    "part_number": "WRONG-PN",
                    "url": "https://example.com/cable",
                }
            )
        ),
    )
    report = relaxed(tmp_path)
    assert not report.ok
    assert "shared_with references its own build 'alpha'" in messages(report, "refs")
    assert "cross-BOM unit_usd conflict on SHARED1" in messages(report, "price")

    # MG996R voltage range (4.8-7.2 V) merges with spare MG996R row
    r1, _ = parse(
        tmp_path,
        bom_text(
            make_row(
                id="H01",
                category="actuators",
                item="MG996R Servo (180 deg, 4.8-7.2 V)",
                part_number="MG996R",
                qty="18",
                unit_usd="6.50",
                line_usd="117.00",
                trap_warning="Check stall current",
            ),
            make_row(
                id="H02",
                category="actuators",
                item="MG996R Spare Servos",
                part_number="MG996R",
                qty="2",
                unit_usd="6.50",
                line_usd="13.00",
                trap_warning="Same batch",
            ),
        ),
    )
    assert op.cart_key(r1[0]) == "MG996R"
    assert op.cart_key(r1[1]) == "MG996R"

    # order_planner exits 2 on inverted dates and 1 on broken BOM (0 with --allow-partial)
    assert (
        op.main(
            [
                "--root",
                str(tmp_path),
                "--deadline",
                "2027-01-15",
                "--window-end",
                "2027-01-11",
            ]
        )
        == 2
    )
    write_bom(tmp_path, "broken", make_row(qty="3", unit_usd="4.50", line_usd="9.00"))
    assert op.main(["--root", str(tmp_path)]) == 1
    assert op.main(["--root", str(tmp_path), "--allow-partial"]) == 0
    capsys.readouterr()

    # Live repo order plan: 20x MG996R merged, 0 price conflicts, 0 prorated lines
    assert op.main(["--today", "2026-12-08", "--json"]) == 0
    live = json.loads(capsys.readouterr().out)
    all_items = {item["key"]: item for w in live["waves"] for item in w["items"]}
    assert all_items["MG996R"]["qty"] == "20"
    assert all_items["STS3215-C001"]["qty"] == "14"
    assert not any("Price conflict" in n for n in live["notes"])
    assert not any("Prorated lines" in n for n in live["notes"])
    assert any("Carry-over contention on so-101" in n for n in live["notes"])

    # Live dashboard static fallback totals populated (no "Needs JavaScript")
    dash = (ROOT / "docs" / "dashboard.html").read_text(encoding="utf-8")
    assert "Needs JavaScript" not in dash
    assert f'<dd id="fact-together">${Decimal(live["totals"]["cash_out_usd"]):,.2f}</dd>' in dash
    assert f'<dd id="fact-alone">${Decimal(live["totals"]["standalone_usd"]):,.2f}</dd>' in dash


def test_r3_intra_bom_price_conflict_extra_bom_refs_and_lead_conflicts(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # NEON-3 / RB-OPUS-3: intra-BOM multi-row unit_usd conflict detected by validator and planner
    write_bom(
        tmp_path,
        "alpha",
        make_row(
            id="A01",
            category="Actuators",
            item="Feetech STS3215-C001 servo",
            part_number="STS3215-C001",
            qty="2",
            unit_usd="20.00",
            line_usd="40.00",
            vendor="Seeed Studio",
            lead_time_days="10",
            trap_warning="7.4 V C001 only",
        ),
        make_row(
            id="A02",
            category="Actuators",
            item="Feetech STS3215-C001 servo",
            part_number="STS3215-C001",
            qty="1",
            unit_usd="26.00",
            line_usd="26.00",
            vendor="Seeed Studio",
            lead_time_days="10",
            trap_warning="7.4 V C001 only",
        ),
    )
    rep = relaxed(tmp_path)
    assert not rep.ok
    assert "cross-BOM unit_usd conflict on STS3215-C001" in messages(rep, "price")
    assert "A01" in messages(rep, "price") and "A02" in messages(rep, "price")
    plan = op.build_plan(load(tmp_path), today=TODAY)
    assert any("Price conflict on STS3215-C001" in n for n in plan.notes)

    # CARBON-3: secondary BOM (bom_pair.csv) checked for price conflicts, refs, and carry-over PN
    pair_root = tmp_path / "pair"
    write_bom(
        pair_root,
        "alpha",
        make_row(
            id="A01",
            item="Driver board",
            part_number="WS-25514",
            qty="1",
            unit_usd="10.60",
            line_usd="10.60",
            url="https://example.com/ws25514",
        ),
    )
    write_bom(
        pair_root,
        "beta",
        make_row(
            id="B01",
            item="Micro servo",
            part_number="SCS0009-C001",
            qty="8",
            unit_usd="9.00",
            line_usd="72.00",
            trap_warning="5 V C001 only",
        ),
    )
    write(
        pair_root,
        "builds/beta/bom_pair.csv",
        bom_text(
            make_row(
                id="BP01",
                item="Micro servo",
                part_number="SCS0009-C001",
                qty="16",
                unit_usd="99.00",
                line_usd="1584.00",
                trap_warning="5 V C001 only",
            ),
            make_row(
                **(
                    CARRY
                    | {
                        "id": "BP02",
                        "status": "reused_from_ghost",
                        "item": "Ghost board",
                        "part_number": "GHOST-1",
                        "shared_with": "beta",
                    }
                )
            ),
            make_row(
                **(
                    CARRY
                    | {
                        "id": "BP03",
                        "item": "Wrong PN board",
                        "part_number": "WRONG-PN-999",
                        "url": "https://example.com/ws25514",
                    }
                )
            ),
        ),
    )
    pair_rep = relaxed(pair_root)
    assert not pair_rep.ok
    assert pair_rep.stats["bom_files"] == 3
    assert pair_rep.stats["bom_rows"] == 5
    assert "unit_usd conflict on SCS0009-C001 involving secondary BOM" in messages(pair_rep, "price")
    refs_msg = messages(pair_rep, "refs")
    assert "BP02: carry-over source 'ghost'" in refs_msg
    assert "BP02: shared_with references its own build 'beta'" in refs_msg
    assert "BP03: carry-over part_number 'WRONG-PN-999' does not match alpha A01" in refs_msg

    # RB-OPUS-4: lead-time conflict warns in validator, notes in planner, attributes lead per vendor
    lead_root = tmp_path / "lead"
    write_bom(
        lead_root,
        "alpha",
        make_row(
            id="A01",
            category="Actuators",
            item="Feetech STS3215-C001",
            part_number="STS3215-C001",
            qty="2",
            unit_usd="20.00",
            line_usd="40.00",
            vendor="Seeed Studio",
            lead_time_days="10",
            trap_warning="7.4 V C001",
        ),
    )
    write_bom(
        lead_root,
        "beta",
        make_row(
            id="B01",
            category="Actuators",
            item="Feetech STS3215-C001",
            part_number="STS3215-C001",
            qty="2",
            unit_usd="20.00",
            line_usd="40.00",
            vendor="AliExpress",
            lead_time_days="21",
            trap_warning="7.4 V C001",
        ),
    )
    lead_plan = op.build_plan(load(lead_root), today=TODAY)
    assert any("Lead-time conflict on STS3215-C001" in n for n in lead_plan.notes)
    vendors = {v: lead for v, _cnt, _tot, lead in lead_plan.vendor_groups()}
    assert vendors["Seeed Studio"] == 10
    assert vendors["AliExpress"] == 21
    lead_rep = relaxed(lead_root)
    assert any(
        i.level == "warning" and "lead-time conflict on STS3215-C001" in i.message
        for i in lead_rep.issues
    )

    # CARBON-7: undefined Markdown reference-style links caught, valid refs pass
    md_root = tmp_path / "md"
    write_bom(md_root, "alpha", make_row())
    write(
        md_root,
        "README.md",
        "# Demo\n\nValid [ok][known] and [known][].\nBad [broken][missing-ref] and [ghost][].\n"
        "Code `[not][a-ref]` ignored.\n\n[known]: builds/alpha/bom.csv\n",
    )
    md_rep = relaxed(md_root)
    link_msgs = messages(md_rep, "link")
    assert "undefined Markdown reference link 'missing-ref'" in link_msgs
    assert "undefined Markdown reference link 'ghost'" in link_msgs
    assert "'known'" not in link_msgs
    assert "'a-ref'" not in link_msgs

    # CARBON-7 + RB-OPUS-7 + RB-OPUS-8 + RB-OPUS-9: --remaining, prorated rows, bad --root, spool pooling
    misc_root = tmp_path / "misc"
    write_bom(
        misc_root,
        "alpha",
        make_row(
            id="A01",
            category="Filament",
            item="PLA+ 1 kg (~800 g used)",
            part_number="PLA-PLUS-1KG",
            qty="1",
            unit_usd="15.00",
            line_usd="15.00",
            status="received",
        ),
    )
    write_bom(
        misc_root,
        "beta",
        make_row(
            id="B01",
            category="Filament",
            item="PLA+ 1 kg (~150 g used)",
            part_number="PLA-PLUS-1KG",
            qty="0.2",
            unit_usd="15.00",
            line_usd="3.00",
            status="not_ordered",
        ),
    )
    full_plan = op.build_plan(load(misc_root), today=TODAY)
    assert full_plan.cash_out == Decimal("18.00")
    [prorated_note] = [n for n in full_plan.notes if n.startswith("Prorated lines")]
    assert "beta B01" in prorated_note
    assert "alpha A01" not in prorated_note

    rem_plan = op.build_plan(load(misc_root), today=TODAY, remaining_only=True)
    assert rem_plan.cash_out == Decimal("3.00")
    assert op.main(["--root", str(misc_root), "--today", "2026-12-08", "--remaining", "--json"]) == 0
    rem_json = json.loads(capsys.readouterr().out)
    assert rem_json["totals"]["cash_out_usd"] == "3.00"

    # RB-OPUS-8: missing --root exits 2
    assert op.main(["--root", str(tmp_path / "does_not_exist")]) == 2
    assert "must be a directory containing builds/" in capsys.readouterr().err

    # RB-OPUS-9: spool pooling note on merged whole-spool 1 kg filament
    pool_root = tmp_path / "pool"
    write_bom(
        pool_root,
        "alpha",
        make_row(
            id="A01",
            category="Filament",
            item="PLA+ Filament 1 kg (~850 g used)",
            part_number="PLA-PLUS-1KG",
            qty="1",
            unit_usd="15.00",
            line_usd="15.00",
        ),
    )
    write_bom(
        pool_root,
        "beta",
        make_row(
            id="B01",
            category="Filament",
            item="PLA+ Filament 1 kg (~120 g used)",
            part_number="PLA-PLUS-1KG",
            qty="1",
            unit_usd="15.00",
            line_usd="15.00",
        ),
    )
    pool_plan = op.build_plan(load(pool_root), today=TODAY)
    assert any("Spool pooling note on PLAPLUS1KG" in n for n in pool_plan.notes)


def test_r4_remaining_partial_whole_build_and_multivendor_waves(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # R3-NEON-4: --remaining on partially ordered whole-build carry-over charges ONLY unpurchased rows + lead
    partial_root = tmp_path / "partial_carry"
    write_bom(
        partial_root,
        "alpha",
        make_row(
            id="A01",
            item="Motor pack",
            part_number="MOT-1",
            qty="1",
            unit_usd="100.00",
            line_usd="100.00",
            lead_time_days="10",
            status="received",
        ),
        make_row(
            id="A02",
            item="Webcam",
            part_number="CAM-1",
            qty="1",
            unit_usd="30.00",
            line_usd="30.00",
            lead_time_days="3",
            status="not_ordered",
        ),
    )
    write_bom(
        partial_root,
        "beta",
        make_row(
            id="B01",
            item="Mobile cart",
            part_number="CART-1",
            qty="1",
            unit_usd="50.00",
            line_usd="50.00",
            lead_time_days="5",
            status="not_ordered",
        ),
        make_row(
            **(
                CARRY
                | {
                    "id": "B02",
                    "item": "alpha whole build carry-over",
                    "part_number": "ALPHA-PAIR",
                    "status": "reused_from_alpha",
                }
            )
        ),
    )
    rem_plan = op.build_plan(
        load(partial_root), selected=["beta"], today=TODAY, remaining_only=True
    )
    assert rem_plan.cash_out == Decimal("80.00")  # 50 (beta) + 30 (only unpurchased alpha row)
    carry_lines = [line for line in rem_plan.cart if line.kind == "carry"]
    assert len(carry_lines) == 1
    assert carry_lines[0].total == Decimal("30.00")
    assert carry_lines[0].lead == 3

    # R3-NEON-10: _wave_summaries includes ALL primary vendors on multi-vendor merged CartLines
    mv_root = tmp_path / "multivendor"
    write_bom(
        mv_root,
        "alpha",
        make_row(
            id="A01",
            item="Shared Widget",
            part_number="TEST-SKU",
            qty="1",
            unit_usd="10.00",
            line_usd="10.00",
            vendor="Vendor Alpha / Backup",
            lead_time_days="5",
        ),
    )
    write_bom(
        mv_root,
        "beta",
        make_row(
            id="B01",
            item="Shared Widget",
            part_number="TEST-SKU",
            qty="2",
            unit_usd="10.00",
            line_usd="20.00",
            vendor="Vendor Beta",
            lead_time_days="5",
        ),
    )
    mv_plan = op.build_plan(load(mv_root), today=TODAY)
    payload = op.plan_json(mv_plan)
    wave2 = next(w for w in payload["waves"] if w["wave"] == 2)
    assert wave2["vendors"] == ["Vendor Alpha", "Vendor Beta"]
    capsys.readouterr()


def test_r4_strict_warning_prints_fail_and_portfolio_cost_mutation_caught(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # RB-OPUS-R3-13(a): --strict failing on a warning MUST print FAIL (never PASS) and exit 1
    warn_root = tmp_path / "warn_strict"
    catalog_repo(warn_root)
    # Add an unmatched carry-over row to stringman so refs check emits 1 warning, 0 errors
    sm_path = warn_root / "builds" / "stringman" / "bom.csv"
    with sm_path.open("a", encoding="utf-8", newline="") as fh:
        fh.write(
            "ST99,tools,Hex driver bits carried over,TOOL-HEX-BITS,1,0.00,0.00,"
            "Carry-over,https://example.com/hex,0,reused_from_so-101,so-101,\n"
        )
    assert sync_docs.main(["--root", str(warn_root)]) == 0
    capsys.readouterr()

    rc_strict = vr.main(["--root", str(warn_root), "--strict"])
    strict_out = capsys.readouterr().out
    assert rc_strict == 1
    assert "FAIL: 0 error(s), 1 warning(s) (strict)" in strict_out
    assert "PASS:" not in strict_out

    rc_strict_json = vr.main(["--root", str(warn_root), "--strict", "--json"])
    strict_data = json.loads(capsys.readouterr().out)
    assert rc_strict_json == 1
    assert strict_data["ok"] is False
    assert strict_data["mode"] == "strict"

    # Non-strict mode still exits 0 on warnings and prints mode != strict
    rc_default = vr.main(["--root", str(warn_root)])
    default_out = capsys.readouterr().out
    assert rc_default == 0
    assert "PASS: 0 error(s), 1 warning(s)" in default_out
    assert "(strict)" not in default_out

    # RB-OPUS-R3-13(b): mutating dog1 cost_usd to 2200.00 (the budget figure) MUST fail validation
    port_root = tmp_path / "port_mut"
    catalog_repo(port_root)
    study_src = (ROOT / "study" / "TOTAL_KINEMATICS_PORTFOLIO.md").read_text(encoding="utf-8")
    write(port_root, "study/TOTAL_KINEMATICS_PORTFOLIO.md", study_src)
    dash_src = (ROOT / "docs" / "dashboard.html").read_text(encoding="utf-8")
    # Point all relative links inside dashboard to valid files or just test with minimal dashboard
    port_script = re.search(
        r'<script type="application/json" id="portfolio-data">.*?</script>',
        dash_src,
        flags=re.DOTALL,
    )
    assert port_script is not None
    mutated_port = port_script.group(0).replace('"cost_usd":"2370.53"', '"cost_usd":"2200.00"', 1)
    assert mutated_port != port_script.group(0)
    dash_html = (
        '<!doctype html><html lang="en"><head><meta charset="utf-8"><title>T</title></head><body>'
        f'{mutated_port}<script type="application/json" id="bom-data">{{}}</script></body></html>\n'
    )
    write(port_root, "docs/dashboard.html", dash_html)
    assert sync_docs.main(["--root", str(port_root)]) == 0
    capsys.readouterr()

    rc_mut = vr.main(["--root", str(port_root), "--strict"])
    mut_out = capsys.readouterr().out
    assert rc_mut == 1
    assert "dog1" in mut_out and "$2,200.00" in mut_out


def test_r4_roadmap_so101_cost_honesty_and_portfolio_tier_alignment() -> None:
    # RB-OPUS-R3-6: ROADMAP.md must quote live SO-101 BOM total ($348.18) and never say "about the same"
    so101_builds, _ = bs.load_builds(ROOT)
    so101 = next(b for b in so101_builds if b.slug == "so-101")
    roadmap = (ROOT / "ROADMAP.md").read_text(encoding="utf-8")
    so101_line = next(line for line in roadmap.splitlines() if "November 25" in line)
    assert bs.usd(so101.total) in so101_line
    assert "about the same" not in so101_line.lower()

    # RB-OPUS-R3-7: Every build node inside "Committed Open-Source Builds (Build First)" must be tier=="committed"
    portfolio = (ROOT / "study" / "TOTAL_KINEMATICS_PORTFOLIO.md").read_text(encoding="utf-8")
    os_block = re.search(
        r'subgraph OS\["Committed Open-Source Builds \(Build First\)"\](.*?)end',
        portfolio,
        flags=re.DOTALL,
    )
    assert os_block is not None
    committed_slugs = {info.slug for info in bs.CATALOG if info.tier == "committed"}
    node_to_slug = {"SO101": "so-101", "SM": "stringman", "AH": "amazinghand", "XLE": "xlerobot"}
    nodes_in_os = re.findall(r"^\s*([A-Z0-9]+)\[", os_block.group(1), flags=re.MULTILINE)
    assert nodes_in_os
    for node_id in nodes_in_os:
        assert node_id in node_to_slug, node_id
        assert node_to_slug[node_id] in committed_slugs, (node_id, committed_slugs)
    assert "XLE" not in nodes_in_os
    assert "$426.05" not in portfolio
    assert "$413.55" in portfolio


def test_r4_carbon_remaining_savings_root_validation_and_secondary_bom_leads(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # CARBON-R3-7: --remaining must not conflate already-ordered spend with carry-over savings
    ordered_root = tmp_path / "ordered_only"
    write_bom(
        ordered_root,
        "alpha",
        make_row(
            id="A01",
            item="Controller",
            part_number="CTRL-1",
            qty="1",
            unit_usd="86.92",
            line_usd="86.92",
            lead_time_days="3",
            status="ordered",
        ),
    )
    rem_plan = op.build_plan(load(ordered_root), today=TODAY, remaining_only=True)
    assert rem_plan.cash_out == Decimal("0.00")
    assert rem_plan.already_ordered == Decimal("86.92")
    assert rem_plan.savings == Decimal("0.00")
    assert op.main(["--root", str(ordered_root), "--today", "2026-12-08", "--remaining", "--json"]) == 0
    jdata = json.loads(capsys.readouterr().out)
    assert jdata["totals"]["savings_usd"] == "0.00"
    assert jdata["totals"]["already_ordered_usd"] == "86.92"

    # CARBON-R3-7: partial whole-build carry-over reports actual source status_summary (not hardcoded not_ordered)
    partial_root = tmp_path / "partial_status"
    write_bom(
        partial_root,
        "alpha",
        make_row(id="A01", part_number="M1", qty="1", unit_usd="40.00", line_usd="40.00", status="received"),
        make_row(id="A02", part_number="M2", qty="1", unit_usd="20.00", line_usd="20.00", status="not_ordered"),
    )
    write_bom(
        partial_root,
        "beta",
        make_row(id="B01", part_number="B1", qty="1", unit_usd="10.00", line_usd="10.00", status="not_ordered"),
        make_row(**(CARRY | {"id": "B02", "item": "alpha whole build", "status": "reused_from_alpha"})),
    )
    p_rem = op.build_plan(load(partial_root), selected=["beta"], today=TODAY, remaining_only=True)
    assert p_rem.already_ordered == Decimal("40.00")
    assert p_rem.savings == Decimal("0.00")
    carry_line = next(line for line in p_rem.cart if line.kind == "carry")
    assert carry_line.status_summary != "not_ordered"

    # CARBON-R3-8: validate_repo.py & sync_docs.py exit 2 on nonexistent or non-directory --root
    regular_file = tmp_path / "not_a_dir.txt"
    regular_file.write_text("hi\n", encoding="utf-8")
    for bad_root in (tmp_path / "missing_dir", regular_file):
        with pytest.raises(SystemExit) as exc1:
            vr.main(["--root", str(bad_root), "--allow-empty-builds"])
        assert exc1.value.code == 2
        with pytest.raises(SystemExit) as exc2:
            sync_docs.main(["--root", str(bad_root), "--check"])
        assert exc2.value.code == 2

    # CARBON-R3-8: secondary BOM lead_time_days drift emits a refs warning
    lead_root = tmp_path / "extra_lead"
    write_bom(
        lead_root,
        "alpha",
        make_row(id="A01", part_number="SKU-LEAD", qty="1", unit_usd="10.00", line_usd="10.00", lead_time_days="5"),
    )
    write(
        lead_root,
        "builds/alpha/bom_pair.csv",
        bom_text(
            make_row(
                id="AP01",
                part_number="SKU-LEAD",
                qty="2",
                unit_usd="10.00",
                line_usd="20.00",
                lead_time_days="12",
            )
        ),
    )
    lead_rep = vr.validate(lead_root, allow_empty_builds=True)
    assert any(
        i.level == "warning" and i.check == "refs" and "lead-time conflict" in i.message
        for i in lead_rep.issues
    ), lead_rep.issues


def test_r5_order_planner_carry_vendor_and_oneshot_iterator(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # RB-R4-NEON-3: primary_vendor must NOT split "see builds/so-101/bom.csv" to "see builds"
    assert op.primary_vendor("see builds/so-101/bom.csv") == "see builds/so-101/bom.csv"
    assert op.primary_vendor("Seeed Studio / Waveshare") == "Seeed Studio"
    assert (
        op.main(
            [
                "--root",
                str(ROOT),
                "--builds",
                "xlerobot",
                "--today",
                "2026-12-08",
                "--json",
            ]
        )
        == 0
    )
    payload = json.loads(capsys.readouterr().out)
    item_vendors = [item["vendor"] for w in payload["waves"] for item in w["items"]]
    table_vendors = [v["vendor"] for v in payload["vendors"]]
    wave_vendors = [v for w in payload["waves"] for v in w["vendors"]]
    for group in (item_vendors, table_vendors, wave_vendors):
        assert "see builds" not in group, group
        assert "see builds/so-101/bom.csv" in group, group

    # RB-OPUS-R4-10 #9: passing a one-shot iterator to build_plan(..., remaining_only=True) matches list
    it_root = tmp_path / "iter_plan"
    write_bom(
        it_root,
        "alpha",
        make_row(id="A01", part_number="P1", qty="1", unit_usd="240.00", line_usd="240.00", status="ordered"),
        make_row(id="A02", part_number="P2", qty="1", unit_usd="108.18", line_usd="108.18", status="not_ordered"),
    )
    loaded = load(it_root)
    plan_list = op.build_plan(loaded, selected=["alpha"], today=TODAY, remaining_only=True)
    plan_iter = op.build_plan(
        loaded, selected=(slug for slug in ["alpha"]), today=TODAY, remaining_only=True
    )
    assert plan_iter.already_ordered == plan_list.already_ordered == Decimal("240.00")
    assert plan_iter.cash_out == plan_list.cash_out == Decimal("108.18")
    assert plan_iter.savings == plan_list.savings == Decimal("0.00")


def test_r5_carbon_remaining_whole_build_carry_status_and_composite_cartline(
    tmp_path: Path,
) -> None:
    # CARBON-R4-6: partial-receipt whole-build carryover under --remaining must report ONLY remaining rows
    rem_root = tmp_path / "rem_carry"
    write_bom(
        rem_root,
        "alpha",
        make_row(id="A01", part_number="P1", qty="1", unit_usd="20.00", line_usd="20.00", status="received"),
        make_row(id="A02", part_number="P2", qty="1", unit_usd="30.00", line_usd="30.00", status="received"),
        make_row(id="A03", part_number="P3", qty="1", unit_usd="15.00", line_usd="15.00", status="not_ordered"),
        make_row(id="A04", part_number="P4", qty="1", unit_usd="25.00", line_usd="25.00", status="not_ordered"),
    )
    write_bom(
        rem_root,
        "beta",
        make_row(**(CARRY | {"part_number": "", "url": "", "item": "Alpha kit, whole build"})),
        make_row(id="B02", part_number="B-PART", qty="1", unit_usd="10.00", line_usd="10.00", status="not_ordered"),
    )
    plan = op.build_plan(load(rem_root), selected=["beta"], today=TODAY, remaining_only=True)
    carry_line = next(line for line in plan.cart if line.key == "build:alpha")
    assert carry_line.total == Decimal("40.00")
    assert "remaining (2/4 rows)" in carry_line.item
    assert "whole build" not in carry_line.item
    assert carry_line.status_summary == "not yet ordered"
    assert "received" not in carry_line.status_summary

    # CARBON-R4-6: CartLine.status_summary must NOT drop custom/composite status strings when merging
    merged = op.CartLine(
        key="build:alpha",
        kind="carry",
        item="Alpha",
        part_number="",
        category="build",
        url="",
        lead=3,
        qty=Decimal(1),
        total=Decimal("40.00"),
        statuses=[("beta", "B01", "not_ordered"), ("gamma", "G01", "2 not ordered, 1 shipped")],
    )
    summary = merged.status_summary
    assert "1 not ordered" in summary and "1 2 not ordered, 1 shipped" in summary, summary


def test_r9_all_six_build_tools_safe_repr_contract() -> None:
    import importlib.util
    from fractions import Fraction

    # CARBON-R8-7 / NEON-R8-6 / NEON-R9-7 / CARBON-R9-6 / OPUS-R9-4:
    # enforce portfolio-wide _safe_repr contract across all 6 build tools including raising
    # float, int, list, dict, tuple, set, frozenset, and Fraction subclasses.
    class _BadRepr:
        def __repr__(self) -> str:
            raise RuntimeError("boom repr")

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

    class _BadTuple(tuple):
        def __iter__(self):
            raise RuntimeError("boom tuple")

    class _BadSet(set):
        def __iter__(self):
            raise RuntimeError("boom set")

    class _BadFrozenSet(frozenset):
        def __iter__(self):
            raise RuntimeError("boom frozenset")

    class _BadFraction(Fraction):
        @property
        def numerator(self) -> int:
            raise RuntimeError("boom fraction")

    huge = 10**5000
    tool_helpers = (
        ("builds/so-101/tools/verify_servos.py", "_safe_int_repr"),
        ("builds/rocky-desk/host/rocky_brain.py", "_safe_repr"),
        ("builds/hexapods/tools/hexapod_sim.py", "_safe_repr"),
        ("builds/stringman/tools/room_calculator.py", "_safe_repr"),
        ("builds/amazinghand/tools/so101_hand_bridge.py", "_safe_repr"),
        ("builds/xlerobot/tools/omni_kinematics.py", "_safe_repr"),
    )
    loaded: dict[str, object] = {}
    created_names: list[str] = []
    try:
        for idx, (rel_path, fn_name) in enumerate(tool_helpers):
            mod_name = f"r9_tool_{idx}"
            spec = importlib.util.spec_from_file_location(mod_name, ROOT / rel_path)
            assert spec is not None and spec.loader is not None
            mod = importlib.util.module_from_spec(spec)
            sys.modules[mod_name] = mod
            created_names.append(mod_name)
            spec.loader.exec_module(mod)
            loaded[rel_path] = mod
            helper = getattr(mod, fn_name)
            assert helper(_BadRepr()) == "<_BadRepr>", rel_path
            assert helper(_BadFloat(1.0)) == "<_BadFloat>", rel_path
            assert helper(_BadInt(1)) == "<_BadInt>", rel_path
            assert helper(_BadList([1])) == "<_BadList>", rel_path
            assert helper(_BadDict({1: 2})) == "<_BadDict>", rel_path
            assert helper(_BadTuple((1,))) == "<_BadTuple>", rel_path
            assert helper(_BadSet({1})) == "<_BadSet>", rel_path
            assert helper(_BadFrozenSet({1})) == "<_BadFrozenSet>", rel_path
            assert helper(_BadFraction(1, 2)) == "<_BadFraction>", rel_path
            huge_repr = helper(huge)
            assert "4300" not in huge_repr and len(huge_repr) < 64, (rel_path, huge_repr)

        # Public validator end-to-end checks across all 6 build tools with raising subclasses
        vs = loaded["builds/so-101/tools/verify_servos.py"]
        rep = vs.validate_manifest(
            {
                "revision": _BadList([1]),
                "driver_boards": _BadDict({1: 2}),
                "power_supplies_5v": _BadInt(9999),
                "psu_voltage_v": _BadFloat(12.0),
                "usb_camera": False,
                "counts": {"C001": 7, "C044": 2, "C046": 3},
            }
        )
        assert not rep.ok
        joined = " ".join(i.message for i in rep.issues)
        assert "<_BadList>" in joined and "<_BadDict>" in joined and "<_BadInt>" in joined and "<_BadFloat>" in joined

        rb = loaded["builds/rocky-desk/host/rocky_brain.py"]
        with pytest.raises(TypeError, match="<_BadList>"):
            rb.RockyBrain(allow_wake_on_command=_BadList([1]))
        with pytest.raises(ValueError, match="<_BadFloat>"):
            rb.CostProfile("bad", "cloud", _BadFloat(-1.0), 0.0, 0.0, 0.0, "")

        hs = loaded["builds/hexapods/tools/hexapod_sim.py"]
        with pytest.raises(TypeError, match="<_BadList>"):
            hs.stability_margin([(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)], com=_BadList([1]))
        with pytest.raises(TypeError, match="<_BadList>"):
            hs.stability_margin([(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)], com=_BadList(["x", "y"]))
        with pytest.raises(ValueError, match="3 coordinates"):
            hs.body_to_leg(hs.default_hexapod().legs[0], _BadList([1, 2]))
        with pytest.raises(TypeError, match="<_BadDict>"):
            hs.body_to_leg(hs.default_hexapod().legs[0], _BadDict({1: 2}))
        with pytest.raises(ValueError, match="<_BadFloat>"):
            hs.ServoModel(min_v=_BadFloat(8.0), nominal_v=6.0, max_v=7.2)

        rc = loaded["builds/stringman/tools/room_calculator.py"]
        with pytest.raises(ValueError, match="<_BadList>"):
            rc.RoomSpec(length_m=_BadList([1]), width_m=3.0, height_m=2.5)
        with pytest.raises(ValueError, match="999.0"):
            rc.RoomSpec(length_m=_BadFloat(999.0), width_m=3.0, height_m=2.5)
        with pytest.raises(ValueError, match="<_BadFloat>"):
            rc.RoomSpec(length_m=_BadFloat("nan"), width_m=3.0, height_m=2.5)

        ah = loaded["builds/amazinghand/tools/so101_hand_bridge.py"]
        with pytest.raises(ah.RailVoltageError, match="<_BadList>"):
            ah.validate_supply_voltage(_BadList([1]))
        with pytest.raises(ValueError, match="1000000000"):
            ah.scs_ticks_to_deg(_BadInt(10**9))
        assert ah._safe_repr(_BadInt(10**9)) == "<_BadInt>"

        ok = loaded["builds/xlerobot/tools/omni_kinematics.py"]
        with pytest.raises(ValueError, match="<_BadFloat>"):
            ok.OmniBaseGeometry(wheel_radius_m=_BadFloat(1e-9))
        with pytest.raises(TypeError, match="<_BadDict>"):
            ok.ChassisTwist(_BadDict({1: 2}), 0.0, 0.0)

        # OPUS-R10-6 / NEON-R10-6: Mock(spec=int), __class__=int spoof, and raising str subclasses
        # never crash _safe_repr / _safe_int_str / _sanitize_summary_value across all 6 build tools.
        from unittest.mock import Mock

        class _IntSpoof:
            __class__ = int  # type: ignore[assignment]

        class _BadStr(str):
            def __str__(self) -> str:
                raise RuntimeError("boom str")

            def __repr__(self) -> str:
                raise RuntimeError("boom repr")

        class _BadFloatConv(float):
            def __float__(self) -> float:
                raise RuntimeError("boom float conv")

            def __repr__(self) -> str:
                raise RuntimeError("boom float repr")

        for rel_path, fn_name in tool_helpers:
            helper = getattr(loaded[rel_path], fn_name)
            assert helper(Mock(spec=int)) == "<Mock>", rel_path
            assert helper(_IntSpoof()) == "<_IntSpoof>", rel_path
            assert helper(_BadStr("bad")) == "<_BadStr>", rel_path

        assert ah._safe_int_str(Mock(spec=int)) == "<Mock>"
        assert ah._safe_int_str(_IntSpoof()) == "<_IntSpoof>"
        assert vs._sanitize_summary_value(_BadFloatConv(1.0)) == 1.0
        assert vs._sanitize_summary_value(Mock(spec=float)).startswith("<Mock")
        assert vs._sanitize_summary_value(Mock(spec=int)) == "<Mock>"
        assert vs._sanitize_summary_value(_IntSpoof()) == "<_IntSpoof>"
        assert vs._safe_str(_BadStr("ok")) == "ok"
        assert vs._safe_str(Mock(spec=str)).startswith("<Mock")
        with pytest.raises(ValueError, match="<_BadStr>"):
            ok.estimate_power_budget(_BadStr("turbo"))
        with pytest.raises(ValueError, match="<_BadStr>"):
            hs.simulate_gait(hs.default_hexapod(), _BadStr("gallop"))
    finally:
        for mod_name in created_names:
            sys.modules.pop(mod_name, None)


def test_r12_safe_repr_ast_parity_numeric_validators_and_rocky_cc_pulldown() -> None:
    import ast
    import csv
    import importlib.util
    from unittest.mock import Mock

    # OPUS-R11-13: all 6 build tools MUST share an AST-identical _safe_repr implementation
    tool_paths = (
        "builds/so-101/tools/verify_servos.py",
        "builds/rocky-desk/host/rocky_brain.py",
        "builds/hexapods/tools/hexapod_sim.py",
        "builds/stringman/tools/room_calculator.py",
        "builds/amazinghand/tools/so101_hand_bridge.py",
        "builds/xlerobot/tools/omni_kinematics.py",
    )
    ast_dumps: dict[str, str] = {}
    for rel_path in tool_paths:
        tree = ast.parse((ROOT / rel_path).read_text(encoding="utf-8"))
        defs = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "_safe_repr"]
        assert len(defs) == 1, (rel_path, len(defs))
        ast_dumps[rel_path] = ast.dump(defs[0])
    assert len(set(ast_dumps.values())) == 1, "Portfolio _safe_repr AST implementations diverged!"

    loaded: dict[str, object] = {}
    created_names: list[str] = []
    try:
        for idx, rel_path in enumerate(tool_paths):
            mod_name = f"r12_tool_{idx}"
            spec = importlib.util.spec_from_file_location(mod_name, ROOT / rel_path)
            assert spec is not None and spec.loader is not None
            mod = importlib.util.module_from_spec(spec)
            sys.modules[mod_name] = mod
            created_names.append(mod_name)
            spec.loader.exec_module(mod)
            loaded[rel_path] = mod

        # Identical runtime output for 2**70, 2**2000, and bounded megabyte strings across all 6 tools
        r70 = {loaded[p]._safe_repr(2**70) for p in tool_paths}  # type: ignore[attr-defined]
        r2000 = {loaded[p]._safe_repr(2**2000) for p in tool_paths}  # type: ignore[attr-defined]
        assert len(r70) == 1 and r70 == {str(2**70)}
        assert len(r2000) == 1 and next(iter(r2000)).startswith("<int (~")

        # OPUS-R12-6: _safe_repr bounds megabyte strings, bytes, custom reprs, and containers identically
        class _Loud:
            def __repr__(self) -> str:
                return "L" * 300_000

        for sample in ("A" * 1_000_000, b"B" * 1_000_000, _Loud(), ["C" * 50_000] * 40):
            outs = {loaded[p]._safe_repr(sample) for p in tool_paths}  # type: ignore[attr-defined]
            assert len(outs) == 1, (type(sample), len(outs))
            out = next(iter(outs))
            assert len(out) <= 240 and "...(+" in out, (type(sample), len(out))

        # CARBON-R12-4: zero unused private top-level functions across all 6 build tools
        for rel_path in tool_paths:
            tree = ast.parse((ROOT / rel_path).read_text(encoding="utf-8"))
            loads = {
                n.id
                for n in ast.walk(tree)
                if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load)
            }
            dead = [
                n.name
                for n in tree.body
                if isinstance(n, ast.FunctionDef) and n.name.startswith("_") and n.name not in loads
            ]
            assert dead == [], (rel_path, dead)

        # NEON-R11-7 & OPUS-R12-3: numeric validators reject mocks/spoofs and return plain builtins
        class _BadFloat(float):
            def __float__(self) -> float:
                raise RuntimeError("boom __float__")

            def __repr__(self) -> str:
                raise RuntimeError("boom __repr__")

        class _LieInt(int):
            def __lt__(self, other: object) -> bool:
                return False

        class _FakeFloat:
            __class__ = float  # type: ignore[assignment]

        class _FakeInt:
            __class__ = int  # type: ignore[assignment]

        rc = loaded["builds/stringman/tools/room_calculator.py"]
        assert rc._as_finite_float(Mock(spec=int)) is None  # type: ignore[attr-defined]
        assert rc._as_finite_float(Mock(spec=float)) is None  # type: ignore[attr-defined]
        assert rc._as_finite_float(_FakeFloat()) is None  # type: ignore[attr-defined]
        assert rc._as_finite_float(_FakeInt()) is None  # type: ignore[attr-defined]
        bf_rc = rc._as_finite_float(_BadFloat(4.0))  # type: ignore[attr-defined]
        assert type(bf_rc) is float and bf_rc == 4.0
        with pytest.raises(ValueError):
            rc.RoomSpec(Mock(spec=int), 3.0, 2.5)  # type: ignore[attr-defined]

        ah = loaded["builds/amazinghand/tools/so101_hand_bridge.py"]
        for bad_v in (Mock(spec=float), Mock(spec=int), _FakeFloat(), _FakeInt()):
            with pytest.raises(ah.RailVoltageError):  # type: ignore[attr-defined]
                ah.validate_supply_voltage(bad_v)  # type: ignore[attr-defined]
        assert ah.validate_supply_voltage(_BadFloat(5.0)) == 5.0  # type: ignore[attr-defined]
        for bad_i in (Mock(spec=int), _FakeInt(), True):
            with pytest.raises(TypeError):
                ah._require_int("x", bad_i)  # type: ignore[attr-defined]
        coerced_i = ah._require_int("x", _LieInt(5))  # type: ignore[attr-defined]
        assert type(coerced_i) is int and coerced_i == 5

        rb = loaded["builds/rocky-desk/host/rocky_brain.py"]
        for bad_ang in (Mock(spec=int), Mock(spec=float), _FakeFloat(), _FakeInt()):
            assert rb.clamp_pan(bad_ang) == 0.0  # type: ignore[attr-defined]
            assert rb.clamp_tilt(bad_ang) == 0.0  # type: ignore[attr-defined]
        assert rb.clamp_pan(_BadFloat(5.0)) == 5.0  # type: ignore[attr-defined]
        assert rb.clamp_tilt(_BadFloat(-5.0)) == -5.0  # type: ignore[attr-defined]

        hs = loaded["builds/hexapods/tools/hexapod_sim.py"]
        for bad_coord in (Mock(spec=int), Mock(spec=float), _FakeFloat(), _FakeInt()):
            with pytest.raises(TypeError, match="<"):
                hs.stability_margin([(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)], (bad_coord, 0.0))  # type: ignore[attr-defined]

        ok = loaded["builds/xlerobot/tools/omni_kinematics.py"]
        for bad_num in (Mock(spec=int), Mock(spec=float), _FakeFloat(), _FakeInt()):
            with pytest.raises(TypeError, match="<"):
                ok._require_finite("x", bad_num)  # type: ignore[attr-defined]

        # OPUS-R11-14: ROCKY-10 trap warning documents 5.1 kOhm Rd CC pull-down requirement
        rocky_bom = ROOT / "builds" / "rocky-desk" / "bom.csv"
        with rocky_bom.open("r", encoding="utf-8", newline="") as handle:
            rows = {r["id"]: r for r in csv.DictReader(handle)}
        rocky10_trap = rows["ROCKY-10"]["trap_warning"]
        assert "5.1" in rocky10_trap and "CC1" in rocky10_trap and "Rd" in rocky10_trap, rocky10_trap

        # OPUS-R12-1 & CARBON-R17-3: every surface mentioning simultaneous AmazingHand + WS-25514
        # must agree on the live BOM-derived 3rd WS-25514 board + dedicated 5V/5A PSU add-on cost.
        with (ROOT / "builds/so-101/bom.csv").open(encoding="utf-8-sig", newline="") as f_so:
            so_rows = {r["id"]: r for r in csv.DictReader(f_so)}
        live_ws_unit = Decimal(so_rows["SO101-ELC-01"]["unit_usd"])
        live_psu_unit = Decimal(so_rows["SO101-PWR-01"]["unit_usd"])
        live_addon_1psu = bs.usd(live_ws_unit + live_psu_unit)
        for rel_surface in (
            "builds/amazinghand/BUILD_GUIDE.md",
            "builds/amazinghand/AMAZINGHAND-BOM.md",
            "builds/amazinghand/bom.csv",
            "builds/amazinghand/bom_pair.csv",
            "builds/so-101/SO101-BUILD.md",
            "docs/dashboard.html",
        ):
            text = (ROOT / rel_surface).read_text(encoding="utf-8")
            assert "WS-25514" in text, rel_surface
            assert "PSU-5V-5A-5521" in text, rel_surface
            assert live_addon_1psu in text, (rel_surface, live_addon_1psu)
        bridge_mod = loaded["builds/amazinghand/tools/so101_hand_bridge.py"]
        with pytest.raises(bridge_mod.BusCollisionError) as bridge_exc:  # type: ignore[attr-defined]
            bridge_mod.validate_bus_topology(  # type: ignore[attr-defined]
                [bridge_mod.HandConfig(side="right", bus_name="sts_arm_bus")]  # type: ignore[attr-defined]
            )
        bridge_msg = str(bridge_exc.value)
        assert "WS-25514" in bridge_msg and "PSU-5V-5A-5521" in bridge_msg
        assert live_addon_1psu in bridge_msg, (bridge_msg, live_addon_1psu)
    finally:
        for mod_name in created_names:
            sys.modules.pop(mod_name, None)


def test_r15_order_planner_boundary_dates_dashboard_arg_groups_and_doc_cost_totals(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    import os
    import shutil
    import subprocess

    # CARBON-R14-7: extreme ISO boundary dates exit 2 cleanly instead of uncaught OverflowError
    for argv in (
        ["--root", str(ROOT), "--deadline", "0001-01-05"],
        ["--root", str(ROOT), "--deadline", "0001-01-05", "--json"],
        [
            "--root",
            str(ROOT),
            "--today",
            "9999-12-25",
            "--deadline",
            "9999-12-30",
            "--window-end",
            "9999-12-31",
        ],
        [
            "--root",
            str(ROOT),
            "--today",
            "9999-12-25",
            "--deadline",
            "9999-12-30",
            "--window-end",
            "9999-12-31",
            "--json",
        ],
    ):
        rc = op.main(argv)
        captured = capsys.readouterr()
        assert rc == 2, (argv, rc, captured.err)
        assert "error:" in captured.err and "out of range" in captured.err

    # CARBON-R14-7: dashboard argGroups keeps negative leading-dot decimals attached to flags
    node = shutil.which("node")
    if node is not None:
        html = (ROOT / "docs" / "dashboard.html").read_text(encoding="utf-8")
        m_fn = re.search(r"function argGroups\(args\)\s*\{[\s\S]*?\n  \}", html)
        assert m_fn is not None
        js = (
            m_fn.group(0)
            + "\nconsole.log(JSON.stringify(argGroups('--vx -.5 --vy -1.5 --omega -0.25 --flag')));\n"
        )
        res = subprocess.run([node, "-e", js], capture_output=True, text=True, check=False)
        assert res.returncode == 0, res.stderr
        assert json.loads(res.stdout) == ["--vx -.5", "--vy -1.5", "--omega -0.25", "--flag"]

    # OPUS-R14-4, OPUS-R15-3, CARBON-R15-4, CARBON-R15-6: validate_repo catches hand-written doc
    # cost drift across build guides, ORDER_SCHEDULE.md, ROADMAP.md, and
    # study/TOTAL_KINEMATICS_PORTFOLIO.md (anchors and reworded labels)
    # and works cleanly even when ROOT is mounted read-only (chmod -R a-w).
    assert vr.validate(ROOT, strict=True).ok

    def _copy_repo_writable(dst: Path) -> Path:
        shutil.copytree(
            ROOT,
            dst,
            ignore=shutil.ignore_patterns(
                ".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"
            ),
            copy_function=shutil.copy,
        )
        for dirpath, dirnames, filenames in os.walk(dst):
            dp = Path(dirpath)
            dp.chmod(dp.stat().st_mode | 0o700)
            for fname in filenames:
                fp = dp / fname
                fp.chmod(fp.stat().st_mode | 0o200)
            for dname in dirnames:
                sub = dp / dname
                sub.chmod(sub.stat().st_mode | 0o700)
        return dst

    clone = _copy_repo_writable(tmp_path / "doc_drift_repo")
    for rel_file, old_str, new_str in (
        # Original R15 anchor probes
        ("builds/rocky-desk/ROCKY-BUILD.md", "**$86.92**", "**$87.92**"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", "**`$286.76`**", "**`$285.76`**"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", "**All-in `$348.18`**", "**All-in `$349.18`**"),
        ("builds/hexapods/HEXAPOD-GUIDE.md", "**BOM total (estimate, not ordered): $534.28**", "**BOM total (estimate, not ordered): $535.28**"),
        ("builds/stringman/STRINGMAN-BUILD.md", "| **Total** | | **$631.05** |", "| **Total** | | **$632.05** |"),
        ("builds/xlerobot/XLEROBOT-BUILD.md", "**`$541.05`**", "**`$542.05`**"),
        # OPUS-R15-3 M01..M18 non-anchor & reworded-label probes + CARBON-R15-6 reworded label
        ("builds/stringman/STRINGMAN-BUILD.md", "$631.05 repo BOM", "$632.05 repo BOM"),
        ("builds/stringman/STRINGMAN-BUILD.md", "totalling $631.05", "totalling $632.05"),
        ("builds/stringman/ORDER_SCHEDULE.md", "| **Total at BOM listed prices** | 15 lines | **$631.05** |", "| **Total at BOM listed prices** | 15 lines | **$632.05** |"),
        ("builds/so-101/SO101-BUILD.md", "`$541.05` realistic US-retail incremental", "`$542.05` realistic US-retail incremental"),
        ("builds/xlerobot/XLEROBOT-BUILD.md", "| | | **Phase-2 Incremental Subtotal (with Pi 5 kit)** | | | **`$541.05`** | |", "| | | **Phase-2 Incremental Subtotal (with Pi 5 kit)** | | | **`$542.05`** | |"),
        ("builds/xlerobot/XLEROBOT-BUILD.md", "**`$761.73`** | |", "**`$762.73`** | |"),
        ("builds/xlerobot/XLEROBOT-BUILD.md", "**`$889.23`** | |", "**`$890.23`** | |"),
        ("ROADMAP.md", "($348.18 vs $259", "($349.18 vs $259"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 'SO101["SO-101 Pair ($348.18 US retail', 'SO101["SO-101 Pair ($349.18 US retail'),
        ("builds/rocky-desk/ROCKY-BUILD.md", "`SO-101` arms `$348.18`", "`SO-101` arms `$349.18`"),
        ("builds/so-101/SO101-BUILD.md", "**Honest all-in US-retail self-source total** (`bom.csv`) | **All 10 lines** | **$348.18**", "**Honest all-in US-retail self-sourced total** (`bom.csv`) | **All 10 lines** | **$349.18**"),
        ("builds/hexapods/HEXAPOD-GUIDE.md", "**BOM total (estimate, not ordered): $534.28**", "**BOM total (estimated): $999.99**"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "| **$286.76** checkout", "| **$287.76** checkout"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "| **Pair Cash-Out (with 3rd driver board, sequential 5 V PSU)** | **$297.36** |", "| **Pair Cash-Out (with 3rd driver board, sequential 5 V PSU)** | **$298.36** |"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "standalone = `$192.42`", "standalone = `$193.42`"),
        ("builds/amazinghand/BUILD_GUIDE.md", "`$317.36` baseline", "`$318.36` baseline"),
    ):
        target = clone / rel_file
        orig = target.read_text(encoding="utf-8")
        assert old_str in orig, (rel_file, old_str)
        try:
            target.write_text(orig.replace(old_str, new_str, 1), encoding="utf-8")
            rep = vr.validate(clone, strict=True)
            assert not rep.ok, (rel_file, old_str, new_str)
            assert any(
                i.check == "sync" and i.path == rel_file and i.level == "error" for i in rep.issues
            ), (rel_file, old_str, new_str, rep.issues)
        finally:
            target.write_text(orig, encoding="utf-8")


def test_r17_dynamic_bom_doc_costs_all_docs_partial_checkout_and_mutant_pins(
    tmp_path: Path,
) -> None:
    import os
    import shutil

    def _copy_writable(src: Path, dst: Path) -> Path:
        shutil.copytree(
            src,
            dst,
            ignore=shutil.ignore_patterns(
                ".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"
            ),
            copy_function=shutil.copy,
        )
        for dirpath, dirnames, filenames in os.walk(dst):
            dp = Path(dirpath)
            dp.chmod(dp.stat().st_mode | 0o700)
            for fname in filenames:
                fp = dp / fname
                fp.chmod(fp.stat().st_mode | 0o200)
            for dname in dirnames:
                sub = dp / dname
                sub.chmod(sub.stat().st_mode | 0o700)
        return dst

    # CARBON-R16-4: --allow-empty-builds passes cleanly on single-build partial checkouts.
    for slug in ("so-101", "rocky-desk", "amazinghand"):
        partial = tmp_path / f"partial_{slug}"
        _copy_writable(ROOT / "builds" / slug, partial / "builds" / slug)
        rep_part = vr.validate(partial, allow_empty_builds=True)
        assert rep_part.errors == [], (slug, rep_part.errors)

    clone = _copy_writable(ROOT, tmp_path / "r17_doc_mut_clone")

    # OPUS-R16-3, NEON-R16-6, CARBON-R16-4: every previously uncovered BOM-derived figure across
    # all 10+ docs fails strict validation individually AND when mutated simultaneously.
    single_muts = (
        (
            "builds/stringman/ORDER_SCHEDULE.md",
            "| Wave 0 | SM-01, SM-02, SM-06, SM-07, SM-09, SM-10, SM-11, SM-14 | $411.66 |",
            "| Wave 0 | SM-01, SM-02, SM-06, SM-07, SM-09, SM-10, SM-11, SM-14 | $499.66 |",
        ),
        (
            "builds/stringman/ORDER_SCHEDULE.md",
            "| Wave 1 | SM-03, SM-04, SM-05, SM-08, SM-12, SM-13 | $219.39 |",
            "| Wave 1 | SM-03, SM-04, SM-05, SM-08, SM-12, SM-13 | $119.39 |",
        ),
        (
            "builds/stringman/STRINGMAN-BUILD.md",
            "Rejected: $333.95 more than self-sourcing at repo BOM prices",
            "Rejected: $3.95 more than self-sourcing at repo BOM prices",
        ),
        (
            "builds/stringman/STRINGMAN-BUILD.md",
            "| SM-09 to SM-14 | $58.25 |",
            "| SM-09 to SM-14 | $68.25 |",
        ),
        (
            "builds/stringman/STRINGMAN-BUILD.md",
            "replace the $58.25 allocation",
            "replace the $68.25 allocation",
        ),
        ("builds/rocky-desk/ROCKY-BUILD.md", "$11.98 |", "$41.98 |"),
        ("builds/rocky-desk/ROCKY-BUILD.md", "$13.99 |", "$23.99 |"),
        ("builds/rocky-desk/ROCKY-BUILD.md", "$16.98 |", "$26.98 |"),
        ("builds/xlerobot/XLEROBOT-BUILD.md", "(saves $127.50: skips XLE-06 & 10B)", "(saves $27.50: skips XLE-06 & 10B)"),
        ("builds/xlerobot/XLEROBOT-BUILD.md", "(`+$127.50`: `XLE-06` + `XLE-10B`)", "(`+$27.50`: `XLE-06` + `XLE-10B`)"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "= $16.54`", "= $61.54`"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "= $6.96`", "= $16.96`"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "(`+$20.60` standalone = `$192.42`)", "(`+$2.60` standalone = `$192.42`)"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "not in `$317.36` PSU+board tally", "not in `$318.36` PSU+board tally"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "saving `$13.89`", "saving `$23.89`"),
        ("builds/amazinghand/BUILD_GUIDE.md", "dedicated 5 V / 5 A PSU, +$20.60)", "dedicated 5 V / 5 A PSU, +$2.60)"),
        ("builds/so-101/SO101-BUILD.md", "`+$10.00` = `+$20.60`", "`+$10.00` = `+$2.60`"),
        ("builds/so-101/PRINTING.md", "Buy 2× 1 kg PLA+ spools up front (+$15)", "Buy 2× 1 kg PLA+ spools up front (+$19)"),
        ("builds/hexapods/HEXAPOD-GUIDE.md", "| actuators | 3 | $153.98 |", "| actuators | 3 | $154.98 |"),
        ("builds/hexapods/HEXAPOD-GUIDE.md", "| power | 6 | $150.93 |", "| power | 6 | $151.93 |"),
        ("ROADMAP.md", "Self-sourcing costs $89.18 more", "Self-sourcing costs $9.18 more"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", "`$133.49` parts basis)", "`$313.49` parts basis)"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", "`$133.49` parts basis;", "`$313.49` parts basis;"),
        ("study/ARCHITECTURES_AND_LIGHTWEIGHTING.md", "vs `$348.18` US-retail", "vs `$384.18` US-retail"),
        ("study/ARCHITECTURES_AND_LIGHTWEIGHTING.md", "(`$348.18` all-in)", "(`$384.18` all-in)"),
        ("study/ARCHITECTURES_AND_LIGHTWEIGHTING.md", "(`$348.18` US retail", "(`$384.18` US retail"),
    )
    for rel_file, old_str, new_str in single_muts:
        target = clone / rel_file
        orig = target.read_text(encoding="utf-8")
        assert old_str in orig, (rel_file, old_str)
        try:
            target.write_text(orig.replace(old_str, new_str, 1), encoding="utf-8")
            rep = vr.validate(clone, strict=True)
            assert not rep.ok, (rel_file, old_str, new_str)
            assert any(
                i.check == "sync" and i.path == rel_file and i.level == "error" for i in rep.issues
            ), (rel_file, old_str, rep.issues)
        finally:
            target.write_text(orig, encoding="utf-8")

    # Combined 10-doc simultaneous mutant (OPUS-R16-3): must report >= 10 sync errors.
    combo_originals: dict[Path, str] = {}
    combo_edits = (
        ("builds/stringman/ORDER_SCHEDULE.md", "| Wave 0 | SM-01, SM-02, SM-06, SM-07, SM-09, SM-10, SM-11, SM-14 | $411.66 |", "| Wave 0 | SM-01, SM-02, SM-06, SM-07, SM-09, SM-10, SM-11, SM-14 | $499.66 |"),
        ("builds/stringman/ORDER_SCHEDULE.md", "| Wave 1 | SM-03, SM-04, SM-05, SM-08, SM-12, SM-13 | $219.39 |", "| Wave 1 | SM-03, SM-04, SM-05, SM-08, SM-12, SM-13 | $119.39 |"),
        ("builds/stringman/STRINGMAN-BUILD.md", "Rejected: $333.95 more", "Rejected: $3.95 more"),
        ("builds/rocky-desk/ROCKY-BUILD.md", "$11.98 |", "$41.98 |"),
        ("builds/xlerobot/XLEROBOT-BUILD.md", "saves $127.50:", "saves $27.50:"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "= $16.54`", "= $61.54`"),
        ("builds/amazinghand/BUILD_GUIDE.md", "PSU, +$20.60)", "PSU, +$2.60)"),
        ("ROADMAP.md", "costs $89.18 more", "costs $9.18 more"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", "`$133.49` parts basis)", "`$313.49` parts basis)"),
        ("study/ARCHITECTURES_AND_LIGHTWEIGHTING.md", "vs `$348.18` US-retail", "vs `$384.18` US-retail"),
    )
    try:
        for rel_file, old_str, new_str in combo_edits:
            p = clone / rel_file
            if p not in combo_originals:
                combo_originals[p] = p.read_text(encoding="utf-8")
            p.write_text(p.read_text(encoding="utf-8").replace(old_str, new_str, 1), encoding="utf-8")
        rep_combo = vr.validate(clone, strict=True)
        sync_errs = [i for i in rep_combo.errors if i.check == "sync"]
        assert len(sync_errs) >= 10, sync_errs
    finally:
        for p, orig_txt in combo_originals.items():
            p.write_text(orig_txt, encoding="utf-8")

    # OPUS-R16-4 mutant kills: T2 (min_matches), T3 (Layer 2 bold), T4 (Layer 2 plain total line),
    # PLUS CARBON-R16-4 /mo-line and top-level/study Layer 2 prose drift.
    sm_path = clone / "builds/stringman/STRINGMAN-BUILD.md"
    orig_sm = sm_path.read_text(encoding="utf-8")
    try:
        sm_path.write_text(
            orig_sm.replace("outside the $631.05 repo BOM", "outside the $640.00 BOM", 1),
            encoding="utf-8",
        )
        rep_t2 = vr.validate(clone, strict=True)
        assert any("found 2, expected >= 3" in i.message for i in rep_t2.errors), rep_t2.errors
    finally:
        sm_path.write_text(orig_sm, encoding="utf-8")

    for rel_file, appended in (
        ("builds/rocky-desk/ROCKY-BUILD.md", "\nGrand total with spares: **$999.99**\n"),
        ("builds/rocky-desk/ROCKY-BUILD.md", "\nGrand total with spares: $999.99\n"),
        ("builds/rocky-desk/ROCKY-BUILD.md", "\nAll-in Rocky build total is **$999.99** (+$2.25/mo API).\n"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", "\nSummary: SO-101 all-in total is **$999.99**.\n"),
        ("ROADMAP.md", "\nSummary: SO-101 all-in total is **$999.99**.\n"),
    ):
        p = clone / rel_file
        orig = p.read_text(encoding="utf-8")
        try:
            p.write_text(orig + appended, encoding="utf-8")
            rep_l2 = vr.validate(clone, strict=True)
            assert any(
                i.check == "sync" and i.path == rel_file and "unreconciled" in i.message
                for i in rep_l2.errors
            ), (rel_file, appended, rep_l2.errors)
        finally:
            p.write_text(orig, encoding="utf-8")

    # NEON-R16-6: live dynamic BOM price update (SO101-PWR-01 $10.00 -> $12.00) with synced docs
    # MUST pass validate_repo --strict with zero hardcoded +$30.60 / +$20.60 failures.
    psu_clone = _copy_writable(ROOT, tmp_path / "r17_psu_reprice_clone")
    so_bom = psu_clone / "builds/so-101/bom.csv"
    so_bom.write_text(
        so_bom.read_text(encoding="utf-8").replace(",2,10.00,20.00,", ",2,12.00,24.00,", 1),
        encoding="utf-8",
    )
    for rel_file, pairs in (
        (
            "builds/so-101/SO101-BUILD.md",
            (
                ("`+$10.00` = `+$20.60`", "`+$12.00` = `+$22.60`"),
                ("`power` ($20.00)", "`power` ($24.00)"),
                ("**$303.18**", "**$307.18**"),
                ("**$348.18**", "**$352.18**"),
                ("($348.18 US Retail", "($352.18 US Retail"),
            ),
        ),
        (
            "builds/amazinghand/AMAZINGHAND-BOM.md",
            (
                ("+$30.60", "+$34.60"),
                ("$317.36", "$321.36"),
                ("+$20.60", "+$22.60"),
                ("$307.36", "$309.36"),
                ("$192.42", "$194.42"),
                ("+$20.00", "+$24.00"),
                ("$20.00", "$24.00"),
                ("$10.00", "$12.00"),
            ),
        ),
        (
            "builds/amazinghand/BUILD_GUIDE.md",
            (
                ("+$30.60", "+$34.60"),
                ("$317.36", "$321.36"),
                ("+$20.60", "+$22.60"),
                ("$307.36", "$309.36"),
                ("$192.42", "$194.42"),
                ("$10.00", "$12.00"),
            ),
        ),
        (
            "builds/xlerobot/XLEROBOT-BUILD.md",
            (
                ("$348.18", "$352.18"),
                ("$889.23", "$893.23"),
                ("$761.73", "$765.73"),
            ),
        ),
        ("builds/rocky-desk/ROCKY-BUILD.md", (("$348.18", "$352.18"),)),
        ("ROADMAP.md", (("$89.18", "$93.18"), ("$348.18", "$352.18"), ("+34.4%", "+36.0%"))),
        (
            "study/TOTAL_KINEMATICS_PORTFOLIO.md",
            (
                ("$303.18", "$307.18"),
                ("$348.18", "$352.18"),
                ("$317.36", "$321.36"),
                ("$307.36", "$309.36"),
            ),
        ),
        ("study/ARCHITECTURES_AND_LIGHTWEIGHTING.md", (("$348.18", "$352.18"),)),
        (
            "builds/amazinghand/bom.csv",
            (
                ("+$20.60", "+$22.60"),
                ("+$10.00", "+$12.00"),
            ),
        ),
        (
            "builds/amazinghand/bom_pair.csv",
            (
                ("+$30.60", "+$34.60"),
                ("$317.36", "$321.36"),
                ("+$20.60", "+$22.60"),
                ("$307.36", "$309.36"),
                ("+$20.00", "+$24.00"),
            ),
        ),
        ("builds/xlerobot/bom.csv", (("$348.18", "$352.18"),)),
    ):
        p = psu_clone / rel_file
        txt = p.read_text(encoding="utf-8")
        for a, b in pairs:
            txt = txt.replace(a, b)
        p.write_text(txt, encoding="utf-8")
    assert sync_docs.main(["--root", str(psu_clone)]) == 0
    rep_psu = vr.validate(psu_clone, strict=True)
    assert rep_psu.ok, rep_psu.render()

    # OPUS-R17-2, NEON-R17-6, CARBON-R17-3, OPUS-R17-4 (V5): reverting ANY of the 7 previously
    # surviving PSU reprice doc tokens OR any BOM CSV carry-over note MUST fail --strict.
    for rel_file, new_tok, old_tok in (
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "| $12.00 ea |", "| $10.00 ea |"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "**1× (`$12.00`)**", "**1× (`$10.00`)**"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "**2× (`$24.00`,", "**2× (`$20.00`,"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "`+$12.00` ded. 5 V PSU", "`+$10.00` ded. 5 V PSU"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "`+$24.00` for 2× ded.", "`+$20.00` for 2× ded."),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "or `+$12.00` 1-PSU", "or `+$10.00` 1-PSU"),
        ("builds/amazinghand/BUILD_GUIDE.md", "(`PSU-5V-5A-5521`, `$12.00`)", "(`PSU-5V-5A-5521`, `$10.00`)"),
        ("builds/amazinghand/bom.csv", "+$22.60", "+$20.60"),
        ("builds/amazinghand/bom_pair.csv", "$321.36 pair", "$317.36 pair"),
        ("builds/xlerobot/bom.csv", "$352.18 US-retail Phase-1 all-in", "$348.18 US-retail Phase-1 all-in"),
        ("ROADMAP.md", "+36.0%", "+34.4%"),
    ):
        target = psu_clone / rel_file
        orig = target.read_text(encoding="utf-8")
        assert new_tok in orig, (rel_file, new_tok)
        try:
            target.write_text(orig.replace(new_tok, old_tok, 1), encoding="utf-8")
            rep_rev = vr.validate(psu_clone, strict=True)
            assert not rep_rev.ok, (rel_file, new_tok, old_tok)
            assert any(i.check == "sync" and i.path == rel_file for i in rep_rev.errors), (
                rel_file,
                rep_rev.errors,
            )
        finally:
            target.write_text(orig, encoding="utf-8")


def test_r18_validate_repo_roadmap_ref_layer2_bold_whole_scoped_and_partial_checkout(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import dataclasses
    import os
    import shutil

    def _copy_writable(src: Path, dst: Path) -> Path:
        shutil.copytree(
            src,
            dst,
            ignore=shutil.ignore_patterns(
                ".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"
            ),
            copy_function=shutil.copy,
        )
        for dirpath, dirnames, filenames in os.walk(dst):
            dp = Path(dirpath)
            dp.chmod(dp.stat().st_mode | 0o700)
            for fname in filenames:
                fp = dp / fname
                fp.chmod(fp.stat().st_mode | 0o200)
            for dname in dirnames:
                sub = dp / dname
                sub.chmod(sub.stat().st_mode | 0o700)
        return dst

    clone = _copy_writable(ROOT, tmp_path / "r18_vr_clone")

    # NEON-R17-6: ROADMAP.md WowRobo benchmark is dynamically checked from CATALOG (not hardcoded \$259).
    roadmap_path = clone / "ROADMAP.md"
    orig_roadmap = roadmap_path.read_text(encoding="utf-8")
    try:
        roadmap_path.write_text(orig_roadmap.replace("vs $259", "vs $260", 1), encoding="utf-8")
        rep_rm = vr.validate(clone, strict=True)
        assert not rep_rm.ok and any(
            i.check == "sync" and i.path == "ROADMAP.md" for i in rep_rm.errors
        ), rep_rm.errors

        # Repricing the WowRobo benchmark dynamically in CATALOG + every referencing doc MUST
        # pass full validate(strict=True) without failing on a hardcoded \$259 regex literal,
        # while ANY stale $259 or stale +34.4% percentage MUST fail --strict (OPUS-R18-3).
        new_catalog = tuple(
            dataclasses.replace(
                info,
                compare=tuple(
                    (lbl, "269.00") if "wowrobo" in lbl.lower() else (lbl, val)
                    for lbl, val in info.compare
                ),
            )
            if info.slug == "so-101"
            else info
            for info in bs.CATALOG
        )
        monkeypatch.setattr(bs, "CATALOG", new_catalog)
        monkeypatch.setattr(bs, "CATALOG_BY_SLUG", {i.slug: i for i in new_catalog})
        so101_guide_path = clone / "builds/so-101/SO101-BUILD.md"
        portfolio_path = clone / "study/TOTAL_KINEMATICS_PORTFOLIO.md"
        orig_so101_guide = so101_guide_path.read_text(encoding="utf-8")
        orig_portfolio = portfolio_path.read_text(encoding="utf-8")
        try:
            roadmap_path.write_text(
                orig_roadmap.replace("$259", "$269")
                .replace("$89.18", "$79.18")
                .replace("+34.4%", "+29.4%"),
                encoding="utf-8",
            )
            so101_guide_path.write_text(orig_so101_guide.replace("$259", "$269"), encoding="utf-8")
            portfolio_path.write_text(orig_portfolio.replace("$259", "$269"), encoding="utf-8")
            assert sync_docs.main(["--root", str(clone)]) == 0
            rep_dyn = vr.validate(clone, strict=True)
            assert rep_dyn.ok, rep_dyn.render()

            # Negative checks: stale +34.4%, stale leading WowRobo's $259, and stale $259 at
            # SO101-BUILD.md:4 / :95 / :96 MUST all fail validate(strict=True).
            for target_path, rel_name, new_s, old_s, expected_line in (
                (roadmap_path, "ROADMAP.md", "+29.4%", "+34.4%", 66),
                (roadmap_path, "ROADMAP.md", "WowRobo's $269", "WowRobo's $259", 66),
                (so101_guide_path, "builds/so-101/SO101-BUILD.md", "(over the $269 WowRobo kit)", "(over the $259 WowRobo kit)", 4),
                (so101_guide_path, "builds/so-101/SO101-BUILD.md", "Pair Kit ($269)", "Pair Kit ($259)", 95),
                (so101_guide_path, "builds/so-101/SO101-BUILD.md", "**WowRobo $269 kit**", "**WowRobo $259 kit**", 96),
            ):
                synced_txt = target_path.read_text(encoding="utf-8")
                assert new_s in synced_txt, (rel_name, new_s)
                try:
                    target_path.write_text(synced_txt.replace(new_s, old_s, 1), encoding="utf-8")
                    rep_stale = vr.validate(clone, strict=True)
                    assert not rep_stale.ok, (rel_name, old_s)
                    assert any(
                        i.check == "sync" and i.path == rel_name and i.line == expected_line
                        for i in rep_stale.errors
                    ), (rel_name, expected_line, rep_stale.errors)
                finally:
                    target_path.write_text(synced_txt, encoding="utf-8")
        finally:
            so101_guide_path.write_text(orig_so101_guide, encoding="utf-8")
            portfolio_path.write_text(orig_portfolio, encoding="utf-8")
    finally:
        monkeypatch.undo()
        roadmap_path.write_text(orig_roadmap, encoding="utf-8")
        assert sync_docs.main(["--root", str(clone)]) == 0

    # NEON-R17-6, CARBON-R17-3, OPUS-R17-2 (S4), OPUS-R17-4 (V5): signed/labeled/USD bold spans on
    # non-total lines, whole-dollar totals, and cross-build figures inside build-local docs ALL fail.
    for rel_file, appended in (
        ("builds/amazinghand/AMAZINGHAND-BOM.md", "\nSpare finger kit (estimate): **$999.99**\n"),
        ("builds/so-101/SO101-BUILD.md", "\n**$888.88** standalone\n"),
        ("builds/so-101/SO101-BUILD.md", "\n**+$999.99** for test\n"),
        ("builds/so-101/SO101-BUILD.md", "\n**`+$666.66`** delta\n"),
        ("builds/so-101/SO101-BUILD.md", "\n**Budget $777.77 for option**\n"),
        ("ROADMAP.md", "\nSummary: **$999.99 USD**\n"),
        ("builds/rocky-desk/ROCKY-BUILD.md", "\nGrand total: **$999**\n"),
        # OPUS-R17-2 S4: cross-build totals (XLeRobot $889.23 / $761.73, AmazingHand $317.36)
        # must NOT pass Layer 2 inside SO101-BUILD.md.
        ("builds/so-101/SO101-BUILD.md", "\nSO-101 checkout total: $889.23\n"),
        ("builds/so-101/SO101-BUILD.md", "\nSO-101 all-in total: $761.73\n"),
        ("builds/so-101/SO101-BUILD.md", "\nSO-101 subtotal: **$317.36**\n"),
    ):
        target = clone / rel_file
        orig = target.read_text(encoding="utf-8")
        try:
            target.write_text(orig + appended, encoding="utf-8")
            rep_bad = vr.validate(clone, strict=True)
            assert any(
                i.check == "sync" and i.path == rel_file and "unreconciled" in i.message
                for i in rep_bad.errors
            ), (rel_file, appended, rep_bad.errors)
        finally:
            target.write_text(orig, encoding="utf-8")

    # CARBON-R17-3: --allow-empty-builds keeps Layer 2 active on present self-contained/dependency-met
    # build docs AND exempts absent non-CATALOG secondary guides (ORDER_SCHEDULE.md, AMAZINGHAND-BOM.md).
    partial_2 = tmp_path / "partial_so_ah"
    _copy_writable(ROOT / "builds" / "so-101", partial_2 / "builds" / "so-101")
    _copy_writable(ROOT / "builds" / "amazinghand", partial_2 / "builds" / "amazinghand")
    assert vr.validate(partial_2, allow_empty_builds=True).errors == []
    ah_bom_md = partial_2 / "builds" / "amazinghand" / "AMAZINGHAND-BOM.md"
    orig_ah_md = ah_bom_md.read_text(encoding="utf-8")
    ah_bom_md.write_text(orig_ah_md + "\nGrand total with spares: **$999.99**\n", encoding="utf-8")
    rep_p2 = vr.validate(partial_2, allow_empty_builds=True)
    assert any(
        i.check == "sync" and i.path == "builds/amazinghand/AMAZINGHAND-BOM.md"
        for i in rep_p2.errors
    ), rep_p2.errors

    # Absent non-CATALOG secondary guides in a minimal partial checkout emit zero sync errors
    # under --allow-empty-builds (both ORDER_SCHEDULE.md and AMAZINGHAND-BOM.md).
    partial_min = tmp_path / "partial_min_sec"
    _copy_writable(ROOT / "builds" / "stringman", partial_min / "builds" / "stringman")
    (partial_min / "builds" / "stringman" / "ORDER_SCHEDULE.md").unlink()
    rep_min = vr.validate(partial_min, allow_empty_builds=True)
    assert [i for i in rep_min.errors if i.check == "sync"] == [], rep_min.errors

    partial_min_ah = tmp_path / "partial_min_ah"
    _copy_writable(ROOT / "builds" / "amazinghand", partial_min_ah / "builds" / "amazinghand")
    (partial_min_ah / "builds" / "amazinghand" / "AMAZINGHAND-BOM.md").unlink()
    rep_min_ah = vr.validate(partial_min_ah, allow_empty_builds=True)
    assert [i for i in rep_min_ah.errors if i.check == "sync"] == [], rep_min_ah.errors


def test_r19_official_benchmark_sync_and_e3_key_part_mutant_kill(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import dataclasses
    import os
    import shutil

    def _copy_writable(src: Path, dst: Path) -> Path:
        shutil.copytree(
            src,
            dst,
            ignore=shutil.ignore_patterns(
                ".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"
            ),
            copy_function=shutil.copy,
        )
        for dirpath, dirnames, filenames in os.walk(dst):
            dp = Path(dirpath)
            dp.chmod(dp.stat().st_mode | 0o700)
            for fname in filenames:
                fp = dp / fname
                fp.chmod(fp.stat().st_mode | 0o200)
            for dname in dirnames:
                sub = dp / dname
                sub.chmod(sub.stat().st_mode | 0o700)
        return dst

    clone = _copy_writable(ROOT, tmp_path / "r19_ref_e3_clone")

    # OPUS-R18-5 (E3 mutant kill) & R19 compare_ref_line_re kill: bumping $10.60 at
    # XLEROBOT-BUILD.md:99 / AMAZINGHAND-BOM.md:19 OR bumping $99 on a Seeed-kit prose line
    # (AMAZINGHAND-BOM.md:118, ROCKY-BUILD.md:11) MUST produce a sync error at that exact line.
    for rel_file, line_no, old_tok, new_tok in (
        ("builds/xlerobot/XLEROBOT-BUILD.md", 99, "$10.60", "$10.70"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", 19, "$10.60", "$10.70"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", 118, "$99", "$109"),
        ("builds/rocky-desk/ROCKY-BUILD.md", 11, "$99", "$109"),
    ):
        target = clone / rel_file
        orig = target.read_text(encoding="utf-8")
        lines = orig.splitlines(keepends=True)
        assert old_tok in lines[line_no - 1], (rel_file, line_no, lines[line_no - 1])
        lines[line_no - 1] = lines[line_no - 1].replace(old_tok, new_tok, 1)
        try:
            target.write_text("".join(lines), encoding="utf-8")
            rep_e3 = vr.validate(clone, strict=True)
            assert not rep_e3.ok, (rel_file, line_no)
            assert any(
                i.check == "sync" and i.path == rel_file and i.line == line_no
                for i in rep_e3.errors
            ), (rel_file, line_no, rep_e3.errors)
        finally:
            target.write_text(orig, encoding="utf-8")

    # OPUS-R18-3: repricing the Official SO-101 BOM benchmark ($229.88 -> $239.88) across CATALOG,
    # docs, and BOM trap notes passes validate(strict=True) when all mentions sync, and reverting
    # ANY single stale $229.88 source line (including SO101-BUILD.md:91/92, bom.csv:10/11,
    # XLEROBOT-BUILD.md:17/18, xlerobot/bom.csv:2, TOTAL_KINEMATICS_PORTFOLIO.md:21/101,
    # ARCHITECTURES_AND_LIGHTWEIGHTING.md:54/71) MUST fail validate(strict=True).
    new_catalog = tuple(
        dataclasses.replace(
            info,
            compare=tuple(
                (lbl, "239.88") if "official" in lbl.lower() else (lbl, val)
                for lbl, val in info.compare
            ),
        )
        if info.slug == "so-101"
        else info
        for info in bs.CATALOG
    )
    ref_files = (
        "builds/so-101/SO101-BUILD.md",
        "builds/so-101/bom.csv",
        "builds/xlerobot/XLEROBOT-BUILD.md",
        "builds/xlerobot/bom.csv",
        "study/TOTAL_KINEMATICS_PORTFOLIO.md",
        "study/ARCHITECTURES_AND_LIGHTWEIGHTING.md",
    )
    monkeypatch.setattr(bs, "CATALOG", new_catalog)
    monkeypatch.setattr(bs, "CATALOG_BY_SLUG", {i.slug: i for i in new_catalog})
    for rel_file in ref_files:
        p = clone / rel_file
        p.write_text(p.read_text(encoding="utf-8").replace("$229.88", "$239.88"), encoding="utf-8")
    assert sync_docs.main(["--root", str(clone)]) == 0
    rep_ref_ok = vr.validate(clone, strict=True)
    assert rep_ref_ok.ok, rep_ref_ok.render()

    for rel_file, line_no in (
        ("builds/so-101/SO101-BUILD.md", 89),
        ("builds/so-101/SO101-BUILD.md", 91),
        ("builds/so-101/SO101-BUILD.md", 92),
        ("builds/so-101/bom.csv", 10),
        ("builds/so-101/bom.csv", 11),
        ("builds/xlerobot/XLEROBOT-BUILD.md", 17),
        ("builds/xlerobot/XLEROBOT-BUILD.md", 18),
        ("builds/xlerobot/bom.csv", 2),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 21),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 101),
        ("study/ARCHITECTURES_AND_LIGHTWEIGHTING.md", 54),
        ("study/ARCHITECTURES_AND_LIGHTWEIGHTING.md", 71),
    ):
        target = clone / rel_file
        synced_txt = target.read_text(encoding="utf-8")
        lines = synced_txt.splitlines(keepends=True)
        assert "$239.88" in lines[line_no - 1], (rel_file, line_no, lines[line_no - 1])
        lines[line_no - 1] = lines[line_no - 1].replace("$239.88", "$229.88", 1)
        try:
            target.write_text("".join(lines), encoding="utf-8")
            rep_stale = vr.validate(clone, strict=True)
            assert not rep_stale.ok, (rel_file, line_no)
            assert any(
                i.check == "sync" and i.path == rel_file and i.line == line_no
                for i in rep_stale.errors
            ), (rel_file, line_no, rep_stale.errors)
        finally:
            target.write_text(synced_txt, encoding="utf-8")


def test_r20_benchmark_sync_and_percentage_anchors(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import dataclasses
    import os
    import shutil

    def _copy_writable(src: Path, dst: Path) -> Path:
        shutil.copytree(
            src,
            dst,
            ignore=shutil.ignore_patterns(
                ".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"
            ),
            copy_function=shutil.copy,
        )
        for dirpath, dirnames, filenames in os.walk(dst):
            dp = Path(dirpath)
            dp.chmod(dp.stat().st_mode | 0o700)
            for fname in filenames:
                fp = dp / fname
                fp.chmod(fp.stat().st_mode | 0o200)
            for dname in dirnames:
                sub = dp / dname
                sub.chmod(sub.stat().st_mode | 0o700)
        return dst

    clone = _copy_writable(ROOT, tmp_path / "r20_bench_pct_clone")

    # NEON-R19-7, CARBON-R19-8 & OPUS-R19-4: drifting ANY Stringman ($655/$965/$634.05),
    # AmazingHand Mermaid ($99 Seeed), XLeRobot (`~$660` / "starts from $660"), or AmazingHand
    # servo share percentage (41.9% / 53.9%) MUST fail validate(strict=True) at that exact line.
    drift_cases = (
        ("builds/stringman/STRINGMAN-BUILD.md", 7, "$634.05", "$644.05"),
        ("builds/stringman/STRINGMAN-BUILD.md", 33, "$965", "$975"),
        ("builds/stringman/STRINGMAN-BUILD.md", 33, "$634.05", "$644.05"),
        ("builds/stringman/STRINGMAN-BUILD.md", 34, "$655", "$665"),
        ("builds/stringman/STRINGMAN-BUILD.md", 35, "$634.05", "$644.05"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$634.05", "$635.05"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$965", "$966"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$655", "$656"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 23, "$99 Seeed", "$98 Seeed"),
        ("builds/xlerobot/XLEROBOT-BUILD.md", 17, "`~$660`", "`~$661`"),
        ("builds/xlerobot/XLEROBOT-BUILD.md", 17, "starts from $660", "starts from $670"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", 63, "41.9%", "44.4%"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", 63, "53.9%", "12.3%"),
    )
    for rel_file, line_no, old_tok, new_tok in drift_cases:
        target = clone / rel_file
        orig = target.read_text(encoding="utf-8")
        lines = orig.splitlines(keepends=True)
        assert old_tok in lines[line_no - 1], (rel_file, line_no, lines[line_no - 1])
        lines[line_no - 1] = lines[line_no - 1].replace(old_tok, new_tok, 1)
        try:
            target.write_text("".join(lines), encoding="utf-8")
            rep = vr.validate(clone, strict=True)
            assert not rep.ok, (rel_file, line_no, old_tok, new_tok)
            assert any(
                i.check == "sync" and i.path == rel_file and i.line == line_no
                for i in rep.errors
            ), (rel_file, line_no, rep.errors)
        finally:
            target.write_text(orig, encoding="utf-8")

    # Layer-1 pct_anchors kill: dropping the percentage parenthetical on AMAZINGHAND-BOM.md:63
    # still fails with a missing pct anchor error (cannot be bypassed by omitting percentages).
    ah_bom_md = clone / "builds/amazinghand/AMAZINGHAND-BOM.md"
    orig_ah_md = ah_bom_md.read_text(encoding="utf-8")
    try:
        ah_lines = orig_ah_md.splitlines(keepends=True)
        ah_lines[62] = "- **Servos:** `$72.00` (of `$171.82` checkout; `$133.49` parts basis)\n"
        ah_bom_md.write_text("".join(ah_lines), encoding="utf-8")
        rep_omit = vr.validate(clone, strict=True)
        assert not rep_omit.ok and any(
            i.check == "sync" and i.path == "builds/amazinghand/AMAZINGHAND-BOM.md"
            for i in rep_omit.errors
        ), rep_omit.errors
    finally:
        ah_bom_md.write_text(orig_ah_md, encoding="utf-8")

    # Generalized Layer-2 "N% of $X" check: catches wrong derived share on ANY registered cost doc
    # while allowing an arithmetically exact derived share.
    xle_md = clone / "builds/xlerobot/XLEROBOT-BUILD.md"
    orig_xle_md = xle_md.read_text(encoding="utf-8")
    try:
        xle_md.write_text(
            orig_xle_md + "\n- **Sample share:** `$50.00` (`99.9%` of `$541.05` total)\n",
            encoding="utf-8",
        )
        rep_bad_share = vr.validate(clone, strict=True)
        assert not rep_bad_share.ok and any(
            i.check == "sync" and i.path == "builds/xlerobot/XLEROBOT-BUILD.md" and "derived share" in i.message
            for i in rep_bad_share.errors
        ), rep_bad_share.errors

        xle_md.write_text(
            orig_xle_md + "\n- **Sample share:** `$127.50` (`23.6%` of `$541.05` total)\n",
            encoding="utf-8",
        )
        rep_ok_share = vr.validate(clone, strict=True)
        assert rep_ok_share.ok, rep_ok_share.render()
    finally:
        xle_md.write_text(orig_xle_md, encoding="utf-8")

    # Dynamic CATALOG repricing of Stringman ($655 -> $675, $965 -> $985) and XLeRobot ($660 -> $680)
    # passes validate(strict=True) cleanly once docs and generated views sync.
    new_catalog = tuple(
        dataclasses.replace(
            info,
            compare=(("DIY kit (out of stock)", "675.00"), ("Assembled", "985.00")),
        )
        if info.slug == "stringman"
        else dataclasses.replace(info, compare=(("Upstream headline", "680.00"),))
        if info.slug == "xlerobot"
        else info
        for info in bs.CATALOG
    )
    monkeypatch.setattr(bs, "CATALOG", new_catalog)
    monkeypatch.setattr(bs, "CATALOG_BY_SLUG", {i.slug: i for i in new_catalog})
    sm_md = clone / "builds/stringman/STRINGMAN-BUILD.md"
    pf_md = clone / "study/TOTAL_KINEMATICS_PORTFOLIO.md"
    orig_sm = sm_md.read_text(encoding="utf-8")
    orig_pf = pf_md.read_text(encoding="utf-8")
    try:
        sm_md.write_text(
            orig_sm.replace("$965", "$985")
            .replace("$655", "$675")
            .replace("$333.95", "$353.95")
            .replace("$330.95", "$350.95"),
            encoding="utf-8",
        )
        pf_md.write_text(orig_pf.replace("$965", "$985").replace("$655", "$675"), encoding="utf-8")
        xle_md.write_text(orig_xle_md.replace("$660", "$680"), encoding="utf-8")
        assert sync_docs.main(["--root", str(clone)]) == 0
        rep_dyn = vr.validate(clone, strict=True)
        assert rep_dyn.ok, rep_dyn.render()
    finally:
        sm_md.write_text(orig_sm, encoding="utf-8")
        pf_md.write_text(orig_pf, encoding="utf-8")
        xle_md.write_text(orig_xle_md, encoding="utf-8")
        monkeypatch.undo()
        assert sync_docs.main(["--root", str(clone)]) == 0


def test_r21_remaining_benchmark_anchors_and_layer2_share_guards(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """NEON-R20-7, CARBON-R20-5 & OPUS-R20-4: remaining $99/$634.05 anchors, plural totals, bold/whole-dollar shares."""
    import dataclasses
    import os
    import shutil

    def _copy_writable(src: Path, dst: Path) -> Path:
        shutil.copytree(
            src,
            dst,
            ignore=shutil.ignore_patterns(
                ".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"
            ),
            copy_function=shutil.copy,
        )
        for dirpath, dirnames, filenames in os.walk(dst):
            dp = Path(dirpath)
            dp.chmod(dp.stat().st_mode | 0o700)
            for fname in filenames:
                fp = dp / fname
                fp.chmod(fp.stat().st_mode | 0o200)
            for dname in dirnames:
                sub = dp / dname
                sub.chmod(sub.stat().st_mode | 0o700)
        return dst

    clone = _copy_writable(ROOT, tmp_path / "r21_bench_share_clone")

    # 1. All remaining benchmark & unified-price copies fail validate(strict=True) at exact line,
    # including cross-BOM collision values like $97 (SM-05) on ROADMAP.md / README.md.
    for rel_file, line_no, old_tok, new_tok in (
        ("builds/stringman/ORDER_SCHEDULE.md", 6, "$634.05", "$635.05"),
        ("builds/stringman/ORDER_SCHEDULE.md", 6, "$634.05", "$631.05"),
        ("builds/stringman/ORDER_SCHEDULE.md", 6, "$634.05", "$9,876.54"),
        ("builds/stringman/ORDER_SCHEDULE.md", 6, "$20.00", "$21.00"),
        ("builds/stringman/ORDER_SCHEDULE.md", 6, "$20.00", "$15.00"),
        ("builds/stringman/ORDER_SCHEDULE.md", 6, "$15.00", "$16.00"),
        ("builds/stringman/ORDER_SCHEDULE.md", 6, "$15.00", "$20.00"),
        ("README.md", 36, "$99", "$98"),
        ("README.md", 36, "$99", "$97"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", 99, "$99", "$98"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", 99, "$99", "$15"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", 111, "$99", "$98"),
        ("builds/amazinghand/AMAZINGHAND-BOM.md", 111, "$99", "$15"),
        ("ROADMAP.md", 20, "$99", "$97"),
        ("ROADMAP.md", 72, "$99", "$97"),
    ):
        target = clone / rel_file
        orig = target.read_text(encoding="utf-8")
        lines = orig.splitlines(keepends=True)
        assert old_tok in lines[line_no - 1], (rel_file, line_no, lines[line_no - 1])
        lines[line_no - 1] = lines[line_no - 1].replace(old_tok, new_tok, 1)
        try:
            target.write_text("".join(lines), encoding="utf-8")
            rep = vr.validate(clone, strict=True)
            assert not rep.ok, (rel_file, line_no, old_tok, new_tok)
            assert any(
                i.check == "sync" and i.path == rel_file and i.line == line_no
                for i in rep.errors
            ), (rel_file, line_no, rep.errors)
        finally:
            target.write_text(orig, encoding="utf-8")

    # 2. Layer-2 "N% of $X" share arithmetic: bold spans, whole-dollar numerators, "of the",
    # fabricated dollar operands, and plural "totals" all fail closed, while exact bold share passes.
    ah_md = clone / "builds/amazinghand/AMAZINGHAND-BOM.md"
    orig_ah = ah_md.read_text(encoding="utf-8")
    try:
        for bad_line, exp_needle in (
            ("- **Share:** **$72.00** (10.0% of $171.82)", "derived share"),
            ("- **Share:** **$72.00** (**10.0%** of $171.82)", "derived share"),
            ("- **Share:** **$72.00** (`10.0%` of `$171.82`)", "derived share"),
            ("- **Share:** $72.00 (**10.0%** of $171.82)", "derived share"),
            ("- **Share:** $72 (10.0% of $171.82)", "derived share"),
            ("- **Share:** **`$72.00`** (`10.0%` of the `$171.82` total)", "derived share"),
            ("- **Fabricated share:** `$50.00` (`50.0%` of `$100.00` parts basis)", "unreconciled cost figure"),
            ("- Package totals $9,999.99 before tax", "unreconciled cost figure"),
        ):
            ah_md.write_text(orig_ah + "\n" + bad_line + "\n", encoding="utf-8")
            rep = vr.validate(clone, strict=True)
            assert not rep.ok and any(
                i.check == "sync"
                and i.path == "builds/amazinghand/AMAZINGHAND-BOM.md"
                and exp_needle in i.message
                for i in rep.errors
            ), (bad_line, rep.errors)

        ah_md.write_text(
            orig_ah + "\n- **Share:** **$72.00** (**41.9%** of the `$171.82` checkout)\n",
            encoding="utf-8",
        )
        rep_ok = vr.validate(clone, strict=True)
        assert rep_ok.ok, rep_ok.render()
    finally:
        ah_md.write_text(orig_ah, encoding="utf-8")

    # 3. Dynamic CATALOG repricing of AmazingHand Seeed kit ($99 -> $109) stays green when all
    # anchored docs sync.
    new_catalog = tuple(
        dataclasses.replace(info, compare=(("Seeed right-hand kit", "109.00"),))
        if info.slug == "amazinghand"
        else info
        for info in bs.CATALOG
    )
    monkeypatch.setattr(bs, "CATALOG", new_catalog)
    monkeypatch.setattr(bs, "CATALOG_BY_SLUG", {i.slug: i for i in new_catalog})
    seeed_files = (
        "README.md",
        "ROADMAP.md",
        "builds/amazinghand/AMAZINGHAND-BOM.md",
        "builds/rocky-desk/ROCKY-BUILD.md",
        "study/TOTAL_KINEMATICS_PORTFOLIO.md",
    )
    saved = {rel: (clone / rel).read_text(encoding="utf-8") for rel in seeed_files}
    try:
        for rel in seeed_files:
            txt = saved[rel].replace("$99.00", "$109.00").replace("$99", "$109")
            if rel == "builds/amazinghand/AMAZINGHAND-BOM.md":
                txt = txt.replace("$72.82", "$62.82").replace("$34.49", "$24.49")
            (clone / rel).write_text(txt, encoding="utf-8")
        assert sync_docs.main(["--root", str(clone)]) == 0
        rep_seeed = vr.validate(clone, strict=True)
        assert rep_seeed.ok, rep_seeed.render()
    finally:
        for rel, txt in saved.items():
            (clone / rel).write_text(txt, encoding="utf-8")
        monkeypatch.undo()
        assert sync_docs.main(["--root", str(clone)]) == 0


def test_r22_remaining_doc_anchors_portfolio_matrix_and_r21_mutant_kills(tmp_path: Path) -> None:
    """NEON-R21-5, CARBON-R21-6, OPUS-R21-5 & OPUS-R21-6: remaining anchors, portfolio matrix & mutant kills."""
    import os
    import shutil

    def _copy_writable(src: Path, dst: Path) -> Path:
        shutil.copytree(
            src,
            dst,
            ignore=shutil.ignore_patterns(
                ".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"
            ),
            copy_function=shutil.copy,
        )
        for dirpath, dirnames, filenames in os.walk(dst):
            dp = Path(dirpath)
            dp.chmod(dp.stat().st_mode | 0o700)
            for fname in filenames:
                fp = dp / fname
                fp.chmod(fp.stat().st_mode | 0o200)
            for dname in dirnames:
                sub = dp / dname
                sub.chmod(sub.stat().st_mode | 0o700)
        return dst

    clone = _copy_writable(ROOT, tmp_path / "r22_doc_anchors_clone")

    # 1. NEON-R21-5, CARBON-R21-6, OPUS-R21-5 & OPUS-R21-6: every remaining doc figure & cross-ref
    # anchor fails validate(strict=True) at its exact line, including cross-BOM collisions ($9, $15, $65).
    for rel_file, line_no, old_tok, new_tok in (
        ("builds/stringman/STRINGMAN-BUILD.md", 7, "$20.00", "$21.00"),
        ("builds/stringman/STRINGMAN-BUILD.md", 7, "$20.00", "$15.00"),
        ("builds/stringman/STRINGMAN-BUILD.md", 47, "$20.00", "$21.00"),
        ("builds/stringman/STRINGMAN-BUILD.md", 47, "$40.00", "$41.00"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 78, "$99", "$65"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 93, "= $674", "= $675"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$244", "$245"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$61", "$62"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$97", "$96"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$65", "$66"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$40", "$41"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$39.40", "$39.50"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$32.40", "$32.50"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 102, "$55", "$56"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 103, "$99", "$65"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 103, "$9` Seeed", "$8` Seeed"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 103, "$72` for", "$73` for"),
        ("builds/rocky-desk/ROCKY-BUILD.md", 11, "`$99` Seeed kit", "`$9` Seeed kit"),
    ):
        target = clone / rel_file
        orig = target.read_text(encoding="utf-8")
        lines = orig.splitlines(keepends=True)
        assert old_tok in lines[line_no - 1], (rel_file, line_no, lines[line_no - 1])
        lines[line_no - 1] = lines[line_no - 1].replace(old_tok, new_tok, 1)
        try:
            target.write_text("".join(lines), encoding="utf-8")
            rep = vr.validate(clone, strict=True)
            assert not rep.ok, (rel_file, line_no, old_tok, new_tok)
            assert any(
                i.check == "sync" and i.path == rel_file and i.line == line_no
                for i in rep.errors
            ), (rel_file, line_no, rep.errors)
        finally:
            target.write_text(orig, encoding="utf-8")

    # Swap $72.82 <-> $34.49 on AMAZINGHAND-BOM.md:116 (both values exist in ah_allowed).
    ah_md = clone / "builds/amazinghand/AMAZINGHAND-BOM.md"
    orig_ah = ah_md.read_text(encoding="utf-8")
    try:
        ah_lines = orig_ah.splitlines(keepends=True)
        assert "$72.82" in ah_lines[115] and "$34.49" in ah_lines[115]
        ah_lines[115] = (
            ah_lines[115]
            .replace("$72.82", "__TMP__")
            .replace("$34.49", "$72.82")
            .replace("__TMP__", "$34.49")
        )
        ah_md.write_text("".join(ah_lines), encoding="utf-8")
        rep_swap = vr.validate(clone, strict=True)
        assert not rep_swap.ok and any(
            i.check == "sync" and i.path == "builds/amazinghand/AMAZINGHAND-BOM.md" and i.line == 116
            for i in rep_swap.errors
        ), rep_swap.errors
    finally:
        ah_md.write_text(orig_ah, encoding="utf-8")

    # 2. CARBON-R21-6: Layer-2 multi-word qualifier ("of the full"), "totalling", "Neufangled BOM benchmark".
    sm_md = clone / "builds/stringman/STRINGMAN-BUILD.md"
    orig_sm = sm_md.read_text(encoding="utf-8")
    try:
        for bad_line, needle in (
            ("- **Share:** **$40.00** (`10.0%` of the full `$631.05` checkout)", "derived share"),
            ("- Extra kit totalling $9,999.99 before tax", "unreconciled cost figure"),
            ("- Reference Neufangled BOM benchmark $9,999.99", "unreconciled cost figure"),
            ("- Discount note (`50%` of `$1,000 = $600`)", "derived equation"),
        ):
            sm_md.write_text(orig_sm + "\n" + bad_line + "\n", encoding="utf-8")
            rep = vr.validate(clone, strict=True)
            assert not rep.ok and any(
                i.check == "sync"
                and i.path == "builds/stringman/STRINGMAN-BUILD.md"
                and needle in i.message
                for i in rep.errors
            ), (bad_line, rep.errors)
    finally:
        sm_md.write_text(orig_sm, encoding="utf-8")

    # 3. OPUS-R21-5: approximate-figure lookbehinds (?<![0-9~≈]) on pct_of_usd_span_re & pct_of_clause_re.
    rocky_md = clone / "builds/rocky-desk/ROCKY-BUILD.md"
    orig_rocky = rocky_md.read_text(encoding="utf-8")
    try:
        rocky_md.write_text(
            orig_rocky
            + "\n- Estimate: ~$300 (45% of $700) and ≈$350 (50% of ~$700) and **~$300** (45% of $700) "
            + "and ~**$300** (45% of $700) and $86.92 (12% of ~$700)\n",
            encoding="utf-8",
        )
        rep_approx = vr.validate(clone, strict=True)
        assert rep_approx.ok, rep_approx.render()

        rocky_md.write_text(
            orig_rocky + "\n- Exact wrong share: $86.92 (10% of $348.18)\n",
            encoding="utf-8",
        )
        rep_exact_bad = vr.validate(clone, strict=True)
        assert not rep_exact_bad.ok and any(
            i.check == "sync"
            and i.path == "builds/rocky-desk/ROCKY-BUILD.md"
            and "derived share" in i.message
            for i in rep_exact_bad.errors
        ), rep_exact_bad.errors
    finally:
        rocky_md.write_text(orig_rocky, encoding="utf-8")


def test_r23_unicode_confusables_url_bounds_so101_wiring_pct_eq_and_opus7_anchors(
    tmp_path: Path,
) -> None:
    import os
    import shutil

    def _copy_writable(src: Path, dst: Path) -> Path:
        shutil.copytree(
            src,
            dst,
            ignore=shutil.ignore_patterns(
                ".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"
            ),
            copy_function=shutil.copy,
        )
        for dirpath, dirnames, filenames in os.walk(dst):
            dp = Path(dirpath)
            dp.chmod(dp.stat().st_mode | 0o700)
            for fname in filenames:
                fp = dp / fname
                fp.chmod(fp.stat().st_mode | 0o200)
            for dname in dirnames:
                sub = dp / dname
                sub.chmod(sub.stat().st_mode | 0o700)
        return dst

    # CARBON-2: bom_schema.high_risk_labels canonicalizes fullwidth, Cyrillic, combining marks & dashes.
    assert bs.high_risk_labels("Feetech \uff33\uff34\uff33\uff13\uff12\uff11\uff15 Servo") == ("STS3215",)
    assert bs.high_risk_labels("Feetech \u0405\u0422\u04053215 Servo") == ("STS3215",)
    assert bs.high_risk_labels("Feetech S\u0300TS3215 Servo") == ("STS3215",)
    assert bs.high_risk_labels("Damiao DM\u30fcH6215 Motor") == ("DM-H6215",)

    # CARBON-4: bom_schema.parse_bom rejects >2048-char URLs and >8-pass percent-encoded URLs.
    long_bom = tmp_path / "long_url_bom.csv"
    long_bom.write_text(
        bom_text(make_row(url="https://example.com/" + "a" * 2100)), encoding="utf-8"
    )
    _, long_issues = bs.parse_bom(long_bom, tmp_path, "demo")
    assert any("exceeds maximum" in i.message for i in long_issues), long_issues

    enc = "12V-C047"
    for _ in range(9):
        enc = enc.replace("%", "%25") if "%" in enc else "".join(f"%{ord(c):02X}" for c in enc)
    enc_bom = tmp_path / "enc_url_bom.csv"
    enc_bom.write_text(
        bom_text(make_row(url=f"https://example.com/{enc}")), encoding="utf-8"
    )
    _, enc_issues = bs.parse_bom(enc_bom, tmp_path, "demo")
    assert any("excessive nested percent-encoding" in i.message for i in enc_issues), enc_issues

    clone = _copy_writable(ROOT, tmp_path / "r23_clone")

    # NEON-5: Layer-2 pct_of_eq_re reconciles its $ operands against allowed_for_doc.
    rocky_md = clone / "builds/rocky-desk/ROCKY-BUILD.md"
    orig_rocky = rocky_md.read_text(encoding="utf-8")
    try:
        rocky_md.write_text(
            orig_rocky + "\n- Unreconciled self-consistent equation: 50% of $1,000.00 = $500.00\n",
            encoding="utf-8",
        )
        rep_eq = vr.validate(clone, strict=True)
        assert not rep_eq.ok and any(
            i.check == "sync"
            and i.path == "builds/rocky-desk/ROCKY-BUILD.md"
            and "unreconciled cost figure" in i.message
            for i in rep_eq.errors
        ), rep_eq.errors
    finally:
        rocky_md.write_text(orig_rocky, encoding="utf-8")

    # OPUS-7: PCBWay quotes (portfolio:93, :116, ROADMAP:58) and SM-06 AliExpress ref (STRINGMAN-BUILD:47).
    for rel_file, line_no, old_tok, new_tok in (
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 93, "(**`$618`**)", "(**`$619`**)"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 93, "(**`$730`**)", "(**`$731`**)"),
        (
            "study/TOTAL_KINEMATICS_PORTFOLIO.md",
            93,
            "**up to `$200` in account credit**",
            "**up to `$250` in account credit**",
        ),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 93, "`$200` credit cap", "`$250` credit cap"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 116, "`$618` CNC", "`$619` CNC"),
        ("ROADMAP.md", 58, "($618 quote)", "($619 quote)"),
        ("builds/stringman/STRINGMAN-BUILD.md", 47, "vs $21.55 AliExpress", "vs $21.65 AliExpress"),
    ):
        target = clone / rel_file
        orig = target.read_text(encoding="utf-8")
        lines = orig.splitlines(keepends=True)
        assert old_tok in lines[line_no - 1], (rel_file, line_no, lines[line_no - 1])
        lines[line_no - 1] = lines[line_no - 1].replace(old_tok, new_tok, 1)
        try:
            target.write_text("".join(lines), encoding="utf-8")
            rep = vr.validate(clone, strict=True)
            assert not rep.ok, (rel_file, line_no, old_tok, new_tok)
            assert any(
                i.check == "sync" and i.path == rel_file and i.line == line_no
                for i in rep.errors
            ), (rel_file, line_no, rep.errors)
        finally:
            target.write_text(orig, encoding="utf-8")

    # Coordinated drift of $618 -> $619 across all 3 PCBWay locations without updating $1,348 sum fails at :93.
    pf_p = clone / "study/TOTAL_KINEMATICS_PORTFOLIO.md"
    rm_p = clone / "ROADMAP.md"
    orig_pf, orig_rm = pf_p.read_text(encoding="utf-8"), rm_p.read_text(encoding="utf-8")
    try:
        pf_p.write_text(orig_pf.replace("$618", "$619"), encoding="utf-8")
        rm_p.write_text(orig_rm.replace("$618", "$619"), encoding="utf-8")
        rep_sum = vr.validate(clone, strict=True)
        assert not rep_sum.ok and any(
            i.check == "sync"
            and i.path == "study/TOTAL_KINEMATICS_PORTFOLIO.md"
            and i.line == 93
            and "do not sum" in i.message
            for i in rep_sum.errors
        ), rep_sum.errors
    finally:
        pf_p.write_text(orig_pf, encoding="utf-8")
        rm_p.write_text(orig_rm, encoding="utf-8")

    # CARBON-2 #3: validate_repo.validate(..., strict=True) enforces verify_servos on builds/so-101/bom.csv.
    so101_bom = clone / "builds/so-101/bom.csv"
    orig_so101 = so101_bom.read_text(encoding="utf-8")
    for old_s, new_s in (
        (",STS3215-C001,", ",STS3215-\u0421047,"),
        (",WS-25514,", ",WS-25515,"),
        (',"5V 5A DC Power Supply', ',"12\u0300V 5V 5A DC Power Supply'),
    ):
        assert old_s in orig_so101
        try:
            so101_bom.write_text(orig_so101.replace(old_s, new_s, 1), encoding="utf-8")
            rep_so = vr.validate(clone, strict=True)
            assert not rep_so.ok and any(
                i.check == "trap" and i.path == "builds/so-101/bom.csv"
                for i in rep_so.errors
            ), (new_s, rep_so.errors)
        finally:
            so101_bom.write_text(orig_so101, encoding="utf-8")


def test_r24_unicode_case_closure_cart_key_equations_wiring_html_and_anchors(
    tmp_path: Path,
) -> None:
    import unicodedata

    # 1. Exhaustive 0..0x10FFFF case-closure sweep & single-source normalizer identity (CARBON-1, OPUS-3, OPUS-10).
    vs_mod = vr._load_verify_servos(ROOT / "builds/so-101/tools/verify_servos.py")
    assert vs_mod._normalize_unicode_text is bs.normalize_unicode_text
    assert bs.normalize_unicode_text("\u0474") == "V"
    assert bs.normalize_unicode_text("\u0475") == "v"
    assert bs.normalize_unicode_text("\u2800") == " "
    for ch_conf, exp_ch in (
        ("\u1d20", "V"),
        ("\u13d9", "V"),
        ("\ua75e", "V"),
        ("\u2228", "V"),
        ("\u1d04", "C"),
        ("\u13df", "C"),
        ("\u2ca4", "C"),
        ("\ua4e6", "V"),
        ("\ua4da", "C"),
        ("\u041e", "O"),
        ("\u039f", "O"),
    ):
        assert bs.normalize_unicode_text(ch_conf) == exp_ch, hex(ord(ch_conf))
    for filler in ("\u115f", "\u1160", "\u3164", "\uffa0"):
        assert bs.normalize_unicode_text(f"12{filler}V") == "12V", hex(ord(filler))

    # Exhaustive 0..0x10FFFF idempotence + strict case-closure sweep (including multi-char upper/casefold
    # like ß/ẞ, ﬁ/ﬀ, İ) with ONLY visually-divergent UTS #39 Greek pairs (Ν/ν, Υ/υ, Σ/ς/σ, \u0345) exempted.
    divergent_greek_bases = {"\u039d", "\u03bd", "\u03a5", "\u03c5", "\u03a3", "\u03c2", "\u03c3", "\u0345"}
    idem_fail: list[int] = []
    asym_compact: list[int] = []
    asym_slug: list[int] = []
    for cp in range(0x110000):
        if 0xD800 <= cp <= 0xDFFF:
            continue
        ch = chr(cp)
        norm_ch = bs.normalize_unicode_text(ch)
        if bs.normalize_unicode_text(norm_ch) != norm_ch:
            idem_fail.append(cp)
        cat = unicodedata.category(ch)
        if cat in {"Cn", "Mn", "Mc", "Me", "Cf"}:
            continue
        u, lo, cf = ch.upper(), ch.lower(), ch.casefold()
        if u == ch and lo == ch and cf == ch:
            continue
        nfkd = unicodedata.normalize("NFKD", ch)
        if any(c in divergent_greek_bases for c in nfkd):
            continue
        c_forms = {bs.compact(ch), bs.compact(u), bs.compact(lo), bs.compact(cf)}
        s_forms = {bs.slug_key(ch), bs.slug_key(u), bs.slug_key(lo), bs.slug_key(cf)}
        if len(c_forms) > 1:
            asym_compact.append(cp)
        if len(s_forms) > 1 or bs.compact(ch).lower() != bs.slug_key(ch):
            asym_slug.append(cp)
    assert idem_fail == [], [hex(cp) for cp in idem_fail[:10]]
    assert asym_compact == [], [hex(cp) for cp in asym_compact[:10]]
    assert asym_slug == [], [hex(cp) for cp in asym_slug[:10]]

    # CARBON-1 & OPUS-3 high_risk_labels across lowercase Cyrillic/Greek, Lisu, small-caps, Cherokee.
    for item_txt, pn_txt, expected in (
        ("Feetech s\u0442s3215", "s\u0442s3215-c001", ("STS3215",)),
        ("TowerPro \u043cg996r", "\u043cg996r", ("MG996R",)),
        ("TowerPro \u03bcg996r", "\u00b5g996r", ("MG996R",)),
        ("Feetech \ua4e2\ua4d4\ua4e23215", "", ("STS3215",)),
        ("Feetech \ua731\u1d1b\ua7313215", "", ("STS3215",)),
        ("Feetech \u13da\u13a2\u13da3215", "", ("STS3215",)),
    ):
        assert bs.high_risk_labels(item_txt, pn_txt) == expected, (item_txt, pn_txt)

    # 2. NEON-1: order_planner.cart_key normalizes Unicode before SERVO_RE/ACTUATOR_RE/VOLT_RE.
    def _mk(pn: str, item: str, cat: str = "actuators") -> bs.BomRow:
        return bs.BomRow(
            "so-101", "bom.csv", 2, "X", cat, item, pn,
            Decimal(1), Decimal("20.00"), Decimal("20.00"), "V", "", 5, "not_ordered", (), "",
        )

    assert op.cart_key(_mk("STS3215\u2013C001", "Feetech servo 7.4V")) == "STS3215-C001"
    assert op.cart_key(_mk("STS3215\u2013C044", "Feetech servo 7.4V")) == "STS3215-C044"
    assert op.cart_key(_mk("STS3215\u2212C044", "Feetech servo 7.4V")) == "STS3215-C044"
    assert op.cart_key(_mk("ST\u04053215-C001", "Feetech servo 7.4V")) == "STS3215-C001"
    assert op.cart_key(_mk("DM\u2013H6215", "Damiao hub motor")) == "DM-H6215"
    assert op.cart_key(_mk("SCS0009", "Feetech servo 6\u200bV")) == "SCS0009@6V"

    # 3. CARBON-3: strict bool guards on validate() and Validator().
    for bad_bool in ("false", "0", 0, 1, None):
        with pytest.raises(TypeError, match="allow_empty_builds must be a bool"):
            vr.validate(tmp_path, allow_empty_builds=bad_bool)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="strict must be a bool"):
            vr.validate(tmp_path, strict=bad_bool)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="allow_empty_builds must be a bool"):
            vr.Validator(tmp_path, allow_empty=bad_bool)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="strict must be a bool"):
            vr.Validator(tmp_path, False, strict=bad_bool)  # type: ignore[arg-type]

    # 4. CARBON-6: offline HTML catches external/broken srcset, imagesrcset, and meta refresh.
    for tag, body_html in (
        (
            "srcset_ext",
            (
                '<img src="data:image/gif;base64,R0lGODlhAQABAAAAACw=" '
                'srcset="https://cdn.example.com/x.png 2x" alt="">'
            ),
        ),
        (
            "imagesrcset_ext",
            (
                '<link rel="preload" as="image" imagesrcset="data:image/gif;base64,R0lGODlhAQABAAAAACw= 1x, '
                'https://cdn.example.com/y.png 2x">'
            ),
        ),
        (
            "meta_refresh_ext",
            '<meta http-equiv="refresh" content="0;url=https://evil.example">',
        ),
        (
            "srcset_broken",
            '<img src="data:image/gif;base64,R0lGODlhAQABAAAAACw=" srcset="missing.png 2x" alt="">',
        ),
        (
            "meta_refresh_broken",
            '<meta http-equiv="refresh" content="0; url=missing.html">',
        ),
    ):
        hp = tmp_path / f"html_{tag}"
        write(hp, "README.md", "# T\n")
        write(
            hp,
            "docs/p.html",
            f'<!doctype html><html lang="en"><head><meta charset="utf-8">{body_html}'
            "<title>T</title></head><body></body></html>\n",
        )
        rep_h = vr.validate(hp, allow_empty_builds=True)
        assert rep_h.status("html") == "FAIL", (tag, rep_h.errors)

    # Full clone checks for NEON-1 end-to-end, OPUS-7, OPUS-8, OPUS-9, and CARBON-7.
    clone = tmp_path / "repo_r24"
    shutil.copytree(
        ROOT,
        clone,
        ignore=shutil.ignore_patterns(".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"),
        copy_function=shutil.copy,
    )
    for dirpath, dirnames, filenames in os.walk(clone):
        dp = Path(dirpath)
        dp.chmod(dp.stat().st_mode | 0o700)
        for fname in filenames:
            fp = dp / fname
            fp.chmod(fp.stat().st_mode | 0o200)
        for dname in dirnames:
            sub = dp / dname
            sub.chmod(sub.stat().st_mode | 0o700)
    assert vr.validate(clone, strict=True).ok

    # NEON-1 end-to-end: cross-BOM price conflict on en-dash STS3215\u2013C001 is caught by Validator.
    sm_bom = clone / "builds/stringman/bom.csv"
    orig_sm_bom = sm_bom.read_text(encoding="utf-8")
    try:
        mut_sm = orig_sm_bom.replace(
            "SM-06,servos,Feetech STS3215-C001 serial-bus servo (7.4 V 1/345; gripper fingers and wrist),STS3215-C001,2,20.00,40.00,",
            "SM-06,servos,Feetech STS3215-C001 serial-bus servo (7.4 V 1/345; gripper fingers and wrist),STS3215\u2013C001,2,25.00,50.00,",
            1,
        )
        assert mut_sm != orig_sm_bom
        sm_bom.write_text(mut_sm, encoding="utf-8")
        rep_endash = vr.validate(clone, strict=True)
        assert any(
            i.check == "price" and "cross-BOM unit_usd conflict on STS3215-C001" in i.message
            for i in rep_endash.errors
        ), rep_endash.errors
    finally:
        sm_bom.write_text(orig_sm_bom, encoding="utf-8")

    # OPUS-7: all 6 D4 + 2 D1 + quarter derived-equation variants caught.
    rocky_md = clone / "builds/rocky-desk/ROCKY-BUILD.md"
    orig_rocky = rocky_md.read_text(encoding="utf-8")
    try:
        for line_txt, exp_needle in (
            ("Test line: 50% of $86.92 = $86.92", "derived equation"),
            ("Test line: 50 % of $86.92 = $86.92", "derived equation"),
            ("Test line: 50\u00a0% of $86.92 = $86.92", "derived equation"),
            ("Test line: 50 percent of $86.92 = $86.92", "derived equation"),
            ("Test line: half of $86.92 = $86.92", "derived equation"),
            ("Test line: total: 50 % of $86.92 = $86.92", "derived equation"),
            ("Test line: quarter of $86.92 = $86.92", "derived equation"),
            ("Test line: 50 % of $1,000.00 = $400.00", "derived equation"),
            ("Test line: 50 % of $1,000.00 = $500.00", "unreconciled cost figure"),
            ("Test line: half of $1,000.00 = $500.00", "unreconciled cost figure"),
        ):
            rocky_md.write_text(orig_rocky + "\n" + line_txt + "\n", encoding="utf-8")
            rep_eq = vr.validate(clone, strict=True)
            assert not rep_eq.ok and any(
                i.check == "sync" and i.path == "builds/rocky-desk/ROCKY-BUILD.md" and exp_needle in i.message
                for i in rep_eq.errors
            ), (line_txt, rep_eq.errors)
    finally:
        rocky_md.write_text(orig_rocky, encoding="utf-8")

    # OPUS-8: check_so101_bom fails closed on renamed validate_bom_csv & attaches bom.row[N] to C047.
    so101_tool = clone / "builds/so-101/tools/verify_servos.py"
    orig_so101_tool = so101_tool.read_text(encoding="utf-8")
    try:
        so101_tool.write_text(
            orig_so101_tool.replace("def validate_bom_csv(", "def broken_validate_bom_csv(", 1),
            encoding="utf-8",
        )
        rep_renamed = vr.validate(clone, strict=True)
        assert not rep_renamed.ok and any(
            i.check == "build" and i.path == "builds/so-101/tools/verify_servos.py"
            for i in rep_renamed.errors
        ), rep_renamed.errors
    finally:
        so101_tool.write_text(orig_so101_tool, encoding="utf-8")

    so101_bom = clone / "builds/so-101/bom.csv"
    orig_so101_bom = so101_bom.read_text(encoding="utf-8")
    try:
        so101_bom.write_text(orig_so101_bom.replace(",STS3215-C001,", ",STS3215-C047,", 1), encoding="utf-8")
        rep_c047 = vr.validate(clone, strict=True)
        assert any(
            i.check == "trap"
            and i.path == "builds/so-101/bom.csv"
            and i.line == 2
            and "FORBIDDEN_12V_C047" in i.message
            for i in rep_c047.errors
        ), rep_c047.errors
    finally:
        so101_bom.write_text(orig_so101_bom, encoding="utf-8")

    # OPUS-9: rewording SM-06 AliExpress quote in BOM + drifting doc fails closed.
    sm_doc = clone / "builds/stringman/STRINGMAN-BUILD.md"
    orig_sm_doc = sm_doc.read_text(encoding="utf-8")
    try:
        sm_bom.write_text(
            orig_sm_bom.replace("upstream AliExpress quote", "upstream AliExpress listing", 1),
            encoding="utf-8",
        )
        sm_doc.write_text(orig_sm_doc.replace("vs $21.55 AliExpress ref", "vs $21.65 AliExpress ref", 1), encoding="utf-8")
        rep_ali = vr.validate(clone, strict=True)
        assert not rep_ali.ok and any(
            i.check == "sync" and i.path == "builds/stringman/STRINGMAN-BUILD.md" and "AliExpress ref" in i.message
            for i in rep_ali.errors
        ), rep_ali.errors
    finally:
        sm_bom.write_text(orig_sm_bom, encoding="utf-8")
        sm_doc.write_text(orig_sm_doc, encoding="utf-8")

    # CARBON-7: README.md:66-69, STRINGMAN-BUILD.md:43-51, ORDER_SCHEDULE.md, and MAD Components anchors.
    for entry in (
        ("README.md", 67, "$529.48", "$599.48", ""),
        ("README.md", 67, "$600.00", "$650.00", ""),
        ("README.md", 68, "$668.78", "$699.78", ""),
        ("README.md", 68, "$800.00", "$850.00", ""),
        ("README.md", 69, "$2,370.53", "$2,400.53", ""),
        ("README.md", 69, "$2,200.00", "$2,250.00", ""),
        ("README.md", 69, "$170.53 over", "$199.53 over", ""),
        ("builds/stringman/STRINGMAN-BUILD.md", 43, "$244.00", "$245.00", ""),
        ("builds/stringman/STRINGMAN-BUILD.md", 44, "$97.00", "$98.00", ""),
        ("builds/stringman/STRINGMAN-BUILD.md", 46, "$55.00", "$56.00", ""),
        ("builds/stringman/STRINGMAN-BUILD.md", 48, "$39.40", "$40.40", ""),
        ("builds/stringman/STRINGMAN-BUILD.md", 49, "$32.40", "$33.40", ""),
        ("builds/stringman/STRINGMAN-BUILD.md", 51, "$0.00", "$1.00", ""),
        ("builds/stringman/ORDER_SCHEDULE.md", 46, "$244.00", "$245.00", ""),
        ("builds/stringman/ORDER_SCHEDULE.md", 53, "$15.51", "$16.51", ""),
        ("ROADMAP.md", 59, "$76 each", "$77 each", "MAD Components"),
        ("ROADMAP.md", 59, "$729.60", "$739.60", "ROADMAP MAD Components total"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 94, "$76 × 12", "$77 × 12", "MAD Components list total"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 94, "$912", "$913", "MAD Components list total"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 94, "$729.60", "$739.60", "MAD Components discounted total"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 16, "$729.60", "$739.60", "MAD Components"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 67, "$729.60", "$739.60", "MAD Components"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 81, "$729.60", "$739.60", "MAD Components"),
        ("study/TOTAL_KINEMATICS_PORTFOLIO.md", 116, "$729.60", "$739.60", "MAD Components"),
    ):
        rel_file, line_no, old_tok, new_tok, exp_msg = entry
        target = clone / rel_file
        orig = target.read_text(encoding="utf-8")
        lines = orig.splitlines(keepends=True)
        assert old_tok in lines[line_no - 1], (rel_file, line_no, lines[line_no - 1])
        lines[line_no - 1] = lines[line_no - 1].replace(old_tok, new_tok, 1)
        try:
            target.write_text("".join(lines), encoding="utf-8")
            rep_m = vr.validate(clone, strict=True)
            assert not rep_m.ok and any(
                i.check == "sync" and i.path == rel_file and exp_msg in i.message
                for i in rep_m.errors
            ), (rel_file, line_no, old_tok, exp_msg, rep_m.errors)
        finally:
            target.write_text(orig, encoding="utf-8")


def test_r25_unicode_cn_zs_sharp_s_cart_key_srcset_equations_and_playbook(
    tmp_path: Path,
) -> None:
    # 1. NEON-R24-5, OPUS-1, OPUS-4, CARBON-6, NEON-R24-9: UTS #39 Greek skeletons, sharp S, Cn & Zs kills.
    assert bs.normalize_unicode_text("\u039d\u03a5\u03bd\u03c5") == "NYvu"
    assert bs.normalize_unicode_text("\u039do DC") == "No DC"
    assert bs.normalize_unicode_text("12\u039d torque") == "12N torque"
    assert bs.normalize_unicode_text("PD DECO\u03a5 / \u039dO DATA / T\u03a5PE B") == "PD DECOY / NO DATA / TYPE B"
    assert bs.normalize_unicode_text("PD DEC\u0555Y") == "PD DECOY"
    assert bs.normalize_unicode_text("\u03a3") == "\u03a3"
    assert bs.normalize_unicode_text("\u03f9\u03f2\u03c2") == "Ccc"
    assert bs.normalize_unicode_text("\u00df") == "ss"
    assert bs.normalize_unicode_text("\u1e9e") == "SS"
    assert bs.compact("ST\u00df3215") == bs.compact("ST\u1e9e3215") == "STSS3215"
    assert bs.slug_key("\u00df") == bs.slug_key("\u1e9e") == "ss"
    assert bs.high_risk_labels("ST\u00df3215") == bs.high_risk_labels("ST\u1e9e3215") == ()
    assert bs.high_risk_labels("\u00dfT3215") == bs.high_risk_labels("\u1e9eT3215") == ("STS3215",)

    # Direct mutation-killing tests for unassigned Cn default-ignorable stripping & Zs space mapping.
    for cn_cp in ("\u2065", "\ufff0", "\ufff8", "\U000e0000", "\U000e0080", "\U000e0fff"):
        assert bs.normalize_unicode_text(f"12{cn_cp}V") == "12V", hex(ord(cn_cp))
        assert bs.normalize_unicode_text(f"C0{cn_cp}47") == "C047", hex(ord(cn_cp))
    norm_ogham = bs.normalize_unicode_text("12\u1680V")
    assert norm_ogham == "12 V" and "\u1680" not in norm_ogham and ord(norm_ogham[2]) == 0x20

    # 2. NEON-R24-1 & CARBON-4: order_planner.cart_key & _part_key variant/voltage/ratio separation & Unicode.
    def _mk(pn: str, item: str, cat: str = "actuators", build: str = "so-101") -> bs.BomRow:
        return bs.BomRow(
            build, "bom.csv", 2, "X", cat, item, pn,
            Decimal(2), Decimal("20.00"), Decimal("40.00"), "V", "", 5, "not_ordered", (), "",
        )

    assert op.cart_key(_mk("STS3215-7.4V-C001", "Feetech servo")) == "STS3215-C001"
    assert op.cart_key(_mk("STS3215-12V-C047", "Feetech servo")) == "STS3215-C047"
    assert op.cart_key(_mk("STS3215-7.4V-C001", "Feetech servo")) != op.cart_key(
        _mk("STS3215-12V-C047", "Feetech servo")
    )
    assert op.cart_key(_mk("STS3215 (7.4V, C001)", "Feetech servo")) == "STS3215-C001"
    assert op.cart_key(_mk("STS3215 (C001)", "Feetech Servo 7.4V")) == "STS3215-C001"
    assert op.cart_key(_mk("STS3215_C001", "Feetech Servo 7.4V")) == "STS3215-C001"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215 7.4V (1/191 C044)")) == "STS3215-C044"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215 7.4V (1/345 C001)")) == "STS3215-C001"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215-C001 7.4V (NOT C047)")) == "STS3215-C001"
    assert op.cart_key(_mk("STS3215 (Seeed 101090141)", "Feetech servo")) == "STS3215-C044"
    assert op.cart_key(_mk("STS3215 (Seeed 101090142)", "Feetech servo")) == "STS3215-C046"
    assert op.cart_key(_mk("STS3215-7.4V", "Feetech servo")) == "STS3215@7.4V"
    assert op.cart_key(_mk("STS3215-12V", "Feetech servo")) == "STS3215@12V"
    assert op.cart_key(_mk("STS3215 1/345 7.4V", "Feetech servo")) != op.cart_key(
        _mk("STS3215 1/191 7.4V", "Feetech servo")
    )
    assert op.cart_key(_mk("\u039dEMA17-42", "stepper", cat="hardware")) == op.cart_key(
        _mk("NEMA17-42", "stepper", cat="hardware")
    )
    assert op._part_key("WS-25514 \uff08Rev A\uff09") == "WS25514"

    # 3. CARBON-3: _parse_srcset_urls preserves candidates after descriptor-less data: URIs.
    assert vr._parse_srcset_urls(
        "data:image/gif;base64,R0lGODlhAQABAAAAACw=, https://cdn.example.com/evil.png 2x"
    ) == ["data:image/gif;base64,R0lGODlhAQABAAAAACw=", "https://cdn.example.com/evil.png"]
    assert vr._parse_srcset_urls(
        "data:image/gif;base64,R0lGODlhAQABAAAAACw=, missing.png 2x"
    ) == ["data:image/gif;base64,R0lGODlhAQABAAAAACw=", "missing.png"]
    assert vr._parse_srcset_urls(
        "data:image/png;base64,AAAA,https://cdn.example.com/evil.png 2x"
    ) == ["data:image/png;base64,AAAA", "https://cdn.example.com/evil.png"]

    # End-to-end HTML check for descriptor-less data: srcset leak & missing local asset.
    for tag, srcset_val in (
        ("remote", "data:image/gif;base64,R0lGODlhAQABAAAAACw=, https://cdn.example.com/evil.png 2x"),
        ("missing", "data:image/gif;base64,R0lGODlhAQABAAAAACw=, missing.png 2x"),
    ):
        html_root = tmp_path / f"srcset_{tag}"
        write(html_root, "docs/page.html", f'<img srcset="{srcset_val}" alt="x">\n')
        rep_h = vr.validate(html_root, allow_empty_builds=True, strict=True)
        assert rep_h.status("html") == "FAIL", (tag, rep_h.errors)

    # 4. CARBON-7: _canonicalize_equation_line handles three-quarter(s) and per cent accurately.
    assert "75% of $86.92 = $65.19" in vr._canonicalize_equation_line(
        "three-quarter of $86.92 = $65.19"
    )
    assert "75% of $86.92 = $65.19" in vr._canonicalize_equation_line(
        "three-quarters of $86.92 = $65.19"
    )
    assert "50% of $86.92 = $43.46" in vr._canonicalize_equation_line(
        "50 per cent of $86.92 = $43.46"
    )

    # 5. Full clone checks: NEON-R24-1 cross-BOM price conflict, NEON-R24-7 Unicode doc bypass,
    #    CARBON-7 equation checks, and OPUS-6 SIM_FIRST_PLAYBOOK reconciliation.
    clone = tmp_path / "repo_r25"
    shutil.copytree(
        ROOT,
        clone,
        ignore=shutil.ignore_patterns(".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"),
        copy_function=shutil.copy,
    )
    for dirpath, dirnames, filenames in os.walk(clone):
        dp = Path(dirpath)
        dp.chmod(dp.stat().st_mode | 0o700)
        for fname in filenames:
            fp = dp / fname
            fp.chmod(fp.stat().st_mode | 0o200)
        for dname in dirnames:
            sub = dp / dname
            sub.chmod(sub.stat().st_mode | 0o700)
    assert vr.validate(clone, strict=True).ok

    # NEON-R24-1 end-to-end: separated parenthetical C001 on XLE-03 triggers cross-BOM price conflict.
    xle_bom = clone / "builds/xlerobot/bom.csv"
    orig_xle = xle_bom.read_text(encoding="utf-8")
    try:
        mut_xle = orig_xle.replace(
            ",STS3215-C001,3,20.00,60.00,",
            ",STS3215 (7.4V C001),3,25.00,75.00,",
            1,
        )
        assert mut_xle != orig_xle
        xle_bom.write_text(mut_xle, encoding="utf-8")
        rep_p = vr.validate(clone, strict=True)
        assert any(
            i.check == "price" and "cross-BOM unit_usd conflict on STS3215-C001" in i.message
            for i in rep_p.errors
        ), rep_p.errors
    finally:
        xle_bom.write_text(orig_xle, encoding="utf-8")

    # NEON-R24-7 & CARBON-7 end-to-end doc scans on README.md.
    readme_p = clone / "README.md"
    orig_readme = readme_p.read_text(encoding="utf-8")
    try:
        for bad_line, exp_needle in (
            ("50\u200b% of $86.92 = $86.92", "derived equation"),
            ("50 \u0440ercent of $86.92 = $86.92", "derived equation"),
            ("50 per cent of $86.92 = $86.92", "derived equation"),
            ("three-quarters of $86.92 = $86.92", "derived equation"),
            ("Total: **\uff04999.99**", "unreconciled cost figure"),
            ("Total cost is \uff04999.99 today.", "unreconciled cost figure"),
        ):
            readme_p.write_text(orig_readme + "\n" + bad_line + "\n", encoding="utf-8")
            rep_d = vr.validate(clone, strict=True)
            assert not rep_d.ok and any(
                i.check == "sync" and exp_needle in i.message for i in rep_d.errors
            ), (bad_line, rep_d.errors)
        # Valid three-quarter arithmetic must NOT trigger a false derived-equation error.
        readme_p.write_text(
            orig_readme + "\nthree-quarter of $86.92 = $65.19\n", encoding="utf-8"
        )
        rep_ok34 = vr.validate(clone, strict=True)
        assert not any("derived equation" in i.message for i in rep_ok34.errors), rep_ok34.errors
    finally:
        readme_p.write_text(orig_readme, encoding="utf-8")

    # OPUS-6: study/SIM_FIRST_PLAYBOOK.md MAD Components $729.60 figures fail closed on drift.
    pb_path = clone / "study/SIM_FIRST_PLAYBOOK.md"
    orig_pb = pb_path.read_text(encoding="utf-8")
    try:
        for old_snip, new_snip in (
            ("paying **`$729.60`**", "paying **`$739.60`**"),
            ("Before releasing the `$729.60` MAD motor order", "Before releasing the `$739.60` MAD motor order"),
            ("before un-holding `$729.60` MAD motor order", "before un-holding `$739.60` MAD motor order"),
        ):
            assert old_snip in orig_pb
            pb_path.write_text(orig_pb.replace(old_snip, new_snip, 1), encoding="utf-8")
            rep_pb = vr.validate(clone, strict=True)
            assert not rep_pb.ok and any(
                i.check == "sync"
                and i.path == "study/SIM_FIRST_PLAYBOOK.md"
                and "MAD Components" in i.message
                for i in rep_pb.errors
            ), (old_snip, rep_pb.errors)
    finally:
        pb_path.write_text(orig_pb, encoding="utf-8")


def test_r26_unicode_ctrl_cn_tilde_order_planner_srcset_equations_and_anchors(
    tmp_path: Path,
) -> None:
    # 1. NEON-R25-2: normalize_unicode_text strips ASCII/C1 Cc (keeping \t\n\r), all Cn, and maps U+223C -> '~'.
    assert bs.normalize_unicode_text("STS3215-C0\x0747") == "STS3215-C047"
    assert bs.normalize_unicode_text("STS3215-C0\x1b47") == "STS3215-C047"
    assert bs.normalize_unicode_text("STS3215-C0\x7f47") == "STS3215-C047"
    assert bs.normalize_unicode_text("STS3215-C0\x8547") == "STS3215-C047"
    assert bs.normalize_unicode_text("STS3215-C0\u037847") == "STS3215-C047"
    assert bs.normalize_unicode_text("5V\u223c-5A") == "5V~-5A"
    assert bs.normalize_unicode_text("a\tb\nc\r") == "a\tb\nc\r"

    # 2. NEON-R25-4, CARBON-R25-1, OPUS-R25-1: order_planner voltage, decimal/cued ratios,
    #    non-servo accessory separation, sentence-bounded negation, nested parens & Unicode vendors.
    def _mk(pn: str, item: str, cat: str = "actuators", build: str = "so-101") -> bs.BomRow:
        return bs.BomRow(
            build, "bom.csv", 2, "X", cat, item, pn,
            Decimal(2), Decimal("20.00"), Decimal("40.00"), "Seeed Studio", "", 10, "not_ordered", (), "",
        )

    assert op.cart_key(_mk("STS3215", "Feetech STS3215 12VDC servo")) == "STS3215@12V"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215 7.4VDC servo")) == "STS3215@7.4V"
    assert op.cart_key(_mk("STS3215", "STS3215 12.00V servo")) == "STS3215@12V"
    assert op.cart_key(_mk("STS3215", "STS3215 7.40V servo")) == "STS3215@7.4V"
    assert op.cart_key(_mk("STS3215", "STS3215 7,4V servo")) == "STS3215@7.4V"
    assert op.cart_key(_mk("SCS0009", "SCS0009 6VDC")) == "SCS0009@6V"
    assert op.cart_key(_mk("SCS0009", "SCS0009 7.4VDC")) == "SCS0009@7.4V"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215 (7.4V, 1/345.0)")) == "STS3215@7.4V@1/345"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215 (7.4V, 1/191.0)")) == "STS3215@7.4V@1/191"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215 (7.4V, 345.0:1)")) == "STS3215@7.4V@1/345"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215 (7.4V, 1:191.0)")) == "STS3215@7.4V@1/191"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215 (7.4V, gear ratio 345)")) == "STS3215@7.4V@1/345"
    assert op.cart_key(_mk("STS3215", "Feetech STS3215 (7.4V, gear ratio 191)")) == "STS3215@7.4V@1/191"
    assert op.cart_key(_mk("HORN-STS3215-C001", "Aluminum Servo Horn", cat="hardware")) == "HORNSTS3215C001"
    assert op.cart_key(_mk("CABLE-STS3215-3PIN", "3-Pin Servo Cable", cat="wiring")) == "CABLESTS32153PIN"
    assert op.cart_key(_mk("STS3215-HORN", "Aluminum Servo Horn", cat="hardware")) == "STS3215HORN"
    assert (
        op.cart_key(_mk("STS3215", "Do not buy 12V C047. STS3215 7.4V 1/345"))
        == "STS3215@7.4V@1/345"
    )
    assert op.cart_key(_mk("STS3215", "Avoid C047. Buy C001")) == "STS3215-C001"
    assert op.cart_key(_mk("STS3215", "Do not buy 12.0V C047. Buy 7.4V C001")) == "STS3215-C001"
    assert op._part_key("WS-25514 (Bus Servo (A) Adapter)") == "WS25514"
    assert op.primary_vendor("Seeed Studio\uff08US\uff09 \uff0f AliExpress") == "Seeed Studio"
    assert op.primary_vendor("Seeed Studio (US (West)) \u2215 Waveshare") == "Seeed Studio"

    # OPUS-R25-1 integration: two variant-less STS3215 rows with 1/191.0 vs 1/345.0 must stay split.
    b1 = bs.Build("stringman", tmp_path / "b1", rows=[_mk("STS3215", "Feetech STS3215 (7.4 V 1/191.0)", build="stringman")], has_bom=True)
    b2 = bs.Build("xlerobot", tmp_path / "b2", rows=[_mk("STS3215", "Feetech STS3215 7.4V (1/345.0 ratio)", build="xlerobot")], has_bom=True)
    plan_split = op.build_plan([b1, b2], today=date(2026, 12, 1))
    assert len(plan_split.cart) == 2
    assert {line.key for line in plan_split.cart} == {"STS3215@7.4V@1/191", "STS3215@7.4V@1/345"}

    # 3. NEON-R25-6, CARBON-R25-2, OPUS-R25-2: WHATWG srcset parsing & offline HTML validation.
    for tag, srcset_val in (
        ("empty_data", "data:, https://cdn.example.com/evil.png 2x"),
        ("textplain_sep", "data:text/plain, https://cdn.example.com/evil.png 2x"),
        ("base64_empty", "data:image/gif;base64, https://cdn.example.com/evil.png 2x"),
        ("commaless_desc", "data:foo 1x, https://cdn.example.com/evil.png 2x"),
        ("protorel", "data:, //cdn.example.com/evil.png 2x"),
        ("missing_local", "data:, missing.png 2x"),
        ("upper_https", "data:text/plain,x,HTTPS://evil.com/tracker.png 2x"),
        ("ftp_scheme", "data:text/plain,x,ftp://evil.com/file.png 2x"),
        ("wss_scheme", "data:text/plain,x,wss://evil.com/s 2x"),
        ("subdir_missing", "data:image/svg+xml,%3Csvg/%3E,assets/missing.png 2x"),
    ):
        html_root = tmp_path / f"r26_srcset_{tag}"
        write(html_root, "docs/page.html", f'<img srcset="{srcset_val}" alt="x">\n')
        rep_h = vr.validate(html_root, allow_empty_builds=True, strict=True)
        assert rep_h.status("html") == "FAIL", (tag, srcset_val, rep_h.errors)

    assert vr._parse_srcset_urls("data:, https://cdn.example.com/evil1.png 2x, ok.png 3x") == [
        "data:",
        "https://cdn.example.com/evil1.png",
        "ok.png",
    ]
    assert vr._parse_srcset_urls("dashboard.html (1,2), https://evil.example/b.png 2x") == [
        "dashboard.html",
        "https://evil.example/b.png",
    ]
    paren_root = tmp_path / "r26_srcset_paren"
    write(paren_root, "docs/dashboard.html", "<!doctype html><html><body></body></html>\n")
    write(
        paren_root,
        "docs/page.html",
        '<img srcset="dashboard.html (1,2), https://evil.example/b.png 2x" alt="x">\n',
    )
    rep_paren = vr.validate(paren_root, allow_empty_builds=True, strict=True)
    assert rep_paren.status("html") == "FAIL"
    assert not any("2)" in e.message for e in rep_paren.errors), rep_paren.errors
    assert any("https://evil.example/b.png" in e.message for e in rep_paren.errors), rep_paren.errors

    # 4. NEON-R25-6 & CARBON-R25-5: zero-width percent, vulgar/slash fractions, and NFD/İ anchors.
    assert vr._canonicalize_equation_line("50\u200bpercent of $348.18 = $10.00") == "50% of $348.18 = $10.00"
    assert vr._canonicalize_equation_line("\u00be of $100.00 = $80.00") == "75% of $100.00 = $80.00"
    assert vr._canonicalize_equation_line("\u00bd of $100.00 = $40.00") == "50% of $100.00 = $40.00"
    assert vr._canonicalize_equation_line("\u00bc of $100.00 = $30.00") == "25% of $100.00 = $30.00"
    assert vr._canonicalize_equation_line("3/4 of $100.00 = $80.00") == "75% of $100.00 = $80.00"
    assert vr._canonicalize_equation_line("2/4 of $100.00 = $40.00") == "50% of $100.00 = $40.00"

    anchor_root = tmp_path / "r26_anchors"
    write(
        anchor_root,
        "README.md",
        "# \u0130stanbul\n## Cafe\u0301\n### IKEA RA\u030aSKOG\n"
        "[a](#\u0130stanbul) [b](#Cafe\u0301) [c](#Caf\u00e9) [d](#IKEA-RA\u030aSKOG) [e](#ikea-r\u00e5skog)\n",
    )
    rep_anc = vr.validate(anchor_root, allow_empty_builds=True, strict=True)
    assert rep_anc.status("link") == "ok", rep_anc.errors

    # End-to-end derived-equation enforcement on 50\u200bpercent and ¾ of.
    clone = tmp_path / "repo_r26_eq"
    shutil.copytree(
        ROOT,
        clone,
        ignore=shutil.ignore_patterns(".git", "__pycache__", "*.pyc", ".pytest_cache", ".ruff_cache"),
        copy_function=shutil.copy,
    )
    for dirpath, dirnames, filenames in os.walk(clone):
        dp = Path(dirpath)
        dp.chmod(dp.stat().st_mode | 0o700)
        for fname in filenames:
            fp = dp / fname
            fp.chmod(fp.stat().st_mode | 0o200)
        for dname in dirnames:
            sub = dp / dname
            sub.chmod(sub.stat().st_mode | 0o700)
    readme_p = clone / "README.md"
    orig_readme = readme_p.read_text(encoding="utf-8")
    try:
        for bad_eq in (
            "50\u200bpercent of $348.18 = $10.00",
            "\u00be of $86.92 = $86.92",
            "3/4 of $86.92 = $86.92",
        ):
            readme_p.write_text(orig_readme + "\n" + bad_eq + "\n", encoding="utf-8")
            rep_eq = vr.validate(clone, strict=True)
            assert not rep_eq.ok and any(
                i.check == "sync" and "derived equation" in i.message for i in rep_eq.errors
            ), (bad_eq, rep_eq.errors)
    finally:
        readme_p.write_text(orig_readme, encoding="utf-8")


def test_r27_srcset_script_mime_gfm_anchors_and_order_planner(tmp_path: Path) -> None:
    # 1. CARBON-R26-01 & OPUS-R26-F5: WHATWG srcset non-nesting in_parens state.
    assert vr._parse_srcset_urls("dashboard.html ((1), https://evil.example/steal.png 2x") == [
        "dashboard.html",
        "https://evil.example/steal.png",
    ]
    assert vr._parse_srcset_urls("a.png ((x) y, missing.png 2x") == ["a.png", "missing.png"]
    assert vr._parse_srcset_urls("a.png (x) y, missing.png 2x") == ["a.png", "missing.png"]
    assert vr._parse_srcset_urls("a.png 1x (x, y), missing.png 2x") == ["a.png", "missing.png"]

    for tag, srcset_val, needle in (
        ("nested_net", "dashboard.html ((1), https://evil.example/steal.png 2x", "evil.example"),
        ("nested_missing", "dashboard.html ((x) y, missing.png 2x", "missing.png"),
    ):
        root = tmp_path / f"r27_srcset_{tag}"
        write(root, "docs/dashboard.html", "<!doctype html><html><body></body></html>\n")
        write(root, "docs/page.html", f'<img srcset="{srcset_val}" alt="x">\n')
        rep = vr.validate(root, allow_empty_builds=True, strict=True)
        assert rep.status("html") == "FAIL", (tag, rep.errors)
        assert any(needle in e.message for e in rep.errors), (tag, rep.errors)

    # 2. CARBON-R26-01 & NEON-R26-5: inline SVG data: URIs with decimal coordinates stay intact,
    #    and VR2 (;base64) + VR6 (unspaced comma) branches remain pinned.
    for idx, svg_data in enumerate(
        (
            "data:image/svg+xml,%3Csvg%20viewBox='0,0,10.5,20.5'%3E%3C/svg%3E",
            "data:image/svg+xml,<svg><g%20transform='translate(1.5,2.5)'/></svg>",
            "data:image/svg+xml,<svg_xmlns='http://www.w3.org/2000/svg'_viewBox='0,0,1.5,1.5'/>",
            "data:image/svg+xml,<svg><text>1,2/3</text></svg>",
        )
    ):
        assert vr._parse_srcset_urls(f"{svg_data} 1x") == [svg_data]
        root = tmp_path / f"r27_svg_data_{idx}"
        write(root, "docs/page.html", f'<img srcset="{svg_data} 1x" alt="x">\n')
        rep = vr.validate(root, allow_empty_builds=True, strict=True)
        assert rep.status("html") == "ok", (svg_data, rep.errors)

    assert vr._parse_srcset_urls("data:image/png;base64,AAAA,missing 2x") == [
        "data:image/png;base64,AAAA",
        "missing",
    ]
    assert vr._parse_srcset_urls("a.png,b.png 2x") == ["a.png", "b.png"]

    # 3. NEON-R26-4: WHATWG JS MIME type essences (including parameters & legacy types) and data-type spoof.
    for idx, open_tag in enumerate(
        (
            '<script type="text/javascript;charset=utf-8">',
            '<script type="text/javascript; charset=utf-8">',
            '<script type="application/ecmascript">',
            '<script type="text/ecmascript">',
            '<script type="application/x-javascript">',
            '<script type="text/javascript1.5; charset=utf-8">',
            '<script type="text/jscript">',
            '<script type="text/livescript">',
            '<script data-type="text/plain">',
        )
    ):
        root = tmp_path / f"r27_script_mime_{idx}"
        write(root, "docs/page.html", f'{open_tag}fetch("https://evil.example/x")</script>\n')
        rep = vr.validate(root, allow_empty_builds=True, strict=True)
        assert rep.status("html") == "FAIL", (open_tag, rep.errors)

    plain_root = tmp_path / "r27_script_plain"
    write(plain_root, "docs/page.html", '<script type="text/plain">fetch("https://ok.example/doc")</script>\n')
    assert vr.validate(plain_root, allow_empty_builds=True, strict=True).status("html") == "ok"

    # 4. OPUS-R26-F3 & NEON-R26-8: GFM-exact .lower() anchors & literal underscores inside code spans.
    for idx, (heading, bad_frag) in enumerate(
        (("Straße", "strasse"), ("ﬁle", "file"), ("ſeal", "seal"), ("Λόγος", "λόγοσ"))
    ):
        root = tmp_path / f"r27_anchor_bad_{idx}"
        write(root, "README.md", f"# {heading}\n\n[x](#{bad_frag})\n")
        rep = vr.validate(root, allow_empty_builds=True, strict=True)
        assert rep.status("link") == "FAIL", (heading, bad_frag, rep.errors)

    assert vr.github_slug("`__init__`") == "__init__"
    assert vr.github_slug("`_solve3` helper") == "_solve3-helper"
    assert vr.github_slug("**`__init__`**") == "__init__"
    ok_anchor_root = tmp_path / "r27_anchor_ok"
    write(
        ok_anchor_root,
        "README.md",
        "# Straße\n## ﬁle\n### ſeal\n#### Λόγος\n## `__init__`\n## `_solve3` helper\n"
        "[a](#straße) [b](#ﬁle) [c](#ſeal) [d](#λόγος) [e](#__init__) [f](#_solve3-helper)\n",
    )
    rep_ok = vr.validate(ok_anchor_root, allow_empty_builds=True, strict=True)
    assert rep_ok.status("link") == "ok", rep_ok.errors

    # 5. NEON-R26-3, CARBON-R26-02, OPUS-R26-F2, OPUS-R26-F8: unified accessory guards & benign No:/no-load.
    def _mk(cat: str, pn: str, item: str, build: str = "x") -> bs.BomRow:
        return bs.BomRow(
            build, "bom.csv", 2, "X", cat, item, pn,
            Decimal(1), Decimal("5.00"), Decimal("5.00"), "Vendor", "", 5, "not_ordered", (), "",
        )

    for cat, pn, item, exp_key in (
        ("actuators", "STS3215-BRK-01", "STS3215 Aluminum Part", "STS3215BRK01"),  # pins PN accessory guard
        ("actuators", "25T-AL-10PK", "25T Aluminum Round Servo Horn for MG996R", "25TAL10PK"),  # pins item token guard
        ("actuators", "STS3215-HORN", "STS3215-C001 Metal Horn", "STS3215HORN"),
        ("actuators", "STS3215-HORN", "Aluminum Servo Horn for STS3215-C001", "STS3215HORN"),
        ("actuators", "25T-AL-HORN", "MG996R 25T Aluminum Servo Horn", "25TALHORN"),
        ("actuators", "MG996R-HORN-25T", "25T Aluminum Round Servo Horn", "MG996RHORN25T"),
        ("actuators", "STS3215-BRK-01", "STS3215 Aluminum Mounting Bracket", "STS3215BRK01"),
        ("actuators", "MG996R-GEARSET", "MG996R Spare Gear Set", "MG996RGEARSET"),
        ("actuators", "HORN-STS3215-C001", "Feetech STS3215-C001 Aluminum Servo Horn", "HORNSTS3215C001"),
        ("actuators", "BRACKET-STS3215-C001", "STS3215-C001 servo bracket", "BRACKETSTS3215C001"),
        ("actuators", "HORN-25T", "STS3215 25T Metal Servo Horn", "HORN25T"),
        ("hardware", "STS3215", "Feetech STS3215 7.4V servo horn", "STS3215"),  # pins item token guard on non-actuator
        ("hardware", "STS3215-C001", "Feetech STS3215-C001 servo bracket", "STS3215C001"),
        ("mobility", "STS3215-HUB-8MM", "8mm Omni Wheel Hub for STS3215-C001 7.4V", "STS3215HUB8MM"),
        ("power", "STS3215-PSU-5V", "5V 5A DC Power Supply", "STS3215PSU5V"),
        ("mobility", "STS3215-COUPLER-8MM", "8mm Aluminum Coupler for STS3215-C001", "STS3215COUPLER8MM"),  # pins PN tail guard
    ):
        assert op.cart_key(_mk(cat, pn, item)) == exp_key, (cat, pn, item)

    # Integration: servo + actuator-category horn never merge into one cart line.
    servo_row = _mk("actuators", "STS3215-C001", "Feetech STS3215-C001 Smart Bus Servo (7.4V, 1/345)", build="a")
    horn_row = _mk("actuators", "STS3215-HORN", "Aluminum Servo Horn for STS3215-C001", build="b")
    plan_acc = op.build_plan(
        [bs.Build("a", tmp_path / "a", rows=[servo_row], has_bom=True),
         bs.Build("b", tmp_path / "b", rows=[horn_row], has_bom=True)],
        today=date(2026, 12, 1),
    )
    assert {line.key for line in plan_acc.cart} == {"STS3215-C001", "STS3215HORN"}

    # OPUS-R26-F2: Model No:/Part No./no-load are not negations, so 12 V and 7.4 V stay split.
    for item_a, item_b, key_a, key_b in (
        ("Feetech STS3215 servo, Model No: C047 12V", "Feetech STS3215 servo, Model No: C001 7.4V", "STS3215-C047", "STS3215-C001"),
        ("Feetech STS3215 servo, Part No. C047 12V", "Feetech STS3215 servo, Part No. C001 7.4V", "STS3215-C047", "STS3215-C001"),
        ("Feetech STS3215 servo, no-load speed 0.16 s/60deg at 12V", "Feetech STS3215 servo, no-load speed 0.222 s/60deg at 7.4V", "STS3215@12V", "STS3215@7.4V"),
    ):
        ra = _mk("actuators", "STS3215", item_a, build="xlerobot")
        rb = _mk("actuators", "STS3215", item_b, build="stringman")
        assert (op.cart_key(ra), op.cart_key(rb)) == (key_a, key_b)
        plan_no = op.build_plan(
            [bs.Build("xlerobot", tmp_path / "x", rows=[ra], has_bom=True),
             bs.Build("stringman", tmp_path / "s", rows=[rb], has_bom=True)],
            today=date(2026, 12, 1),
        )
        assert len(plan_no.cart) == 2

    # True negation ("no 12V") still stripped; multi-voltage / multi-ratio rows stay distinct; 1/00 ignored.
    assert op.cart_key(_mk("actuators", "STS3215", "Feetech STS3215 servo (7.4V, no 12V C047)")) == "STS3215@7.4V"
    assert op.cart_key(_mk("actuators", "STS3215", "STS3215 7.4V / 12V Servo")) == "STS3215@7.4V+12V"
    assert op.cart_key(_mk("actuators", "STS3215", "STS3215 7.4V 1/345 or 1/147")) == "STS3215@7.4V@1/147+1/345"
    assert bs.extract_gear_ratios("1/00") == []
    assert bs.extract_gear_ratios("1/00.00") == []



