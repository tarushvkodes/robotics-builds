"""Comprehensive test suite for the Rocky desk companion build.

Covers:
1. Voice intent routing (canonical + fuzzy phrasing + safe unknown fallback).
2. Pan/tilt mechanical bounds, sleep/wake transitions, JSON schema, and ASCII previews.
3. Parametric monthly operating cost model (~$2.25/mo cloud vs $0.00/mo local).
4. Strict RFC-4180 BOM CSV schema, penny-exact math, and zero local-path hygiene.
5. Real host C++17 compilation (`clang++ -std=c++17 -Wall -Wextra -Werror`) and
   behavioral verification of `firmware/rocky_eyes.h`.
"""

from __future__ import annotations

import csv
import importlib.util
import json
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

import pytest

BUILD_DIR = Path(__file__).resolve().parent.parent
BOM_PATH = BUILD_DIR / "bom.csv"
FIRMWARE_DIR = BUILD_DIR / "firmware"
FIRMWARE_HEADER = FIRMWARE_DIR / "rocky_eyes.h"
HOST_BRAIN_PATH = BUILD_DIR / "host" / "rocky_brain.py"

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


def _load_rocky_brain() -> Any:
    module_name = "rocky_desk_host_brain"
    if module_name in sys.modules:
        return sys.modules[module_name]
    spec = importlib.util.spec_from_file_location(module_name, HOST_BRAIN_PATH)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    return module


rocky_brain = _load_rocky_brain()


# ---------------------------------------------------------------------------
# 1. Voice intent parsing & fuzzy phrasing
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("utterance", "expected_intent"),
    [
        ("look left", rocky_brain.Intent.LOOK_LEFT),
        ("look right", rocky_brain.Intent.LOOK_RIGHT),
        ("look up", rocky_brain.Intent.LOOK_UP),
        ("look down", rocky_brain.Intent.LOOK_DOWN),
        ("center", rocky_brain.Intent.CENTER),
        ("go to sleep", rocky_brain.Intent.SLEEP),
        ("wake up", rocky_brain.Intent.WAKE),
        ("Hey Rocky, can you turn to your left please?", rocky_brain.Intent.LOOK_LEFT),
        ("Glance over to the right side!", rocky_brain.Intent.LOOK_RIGHT),
        ("Tilt upward at the ceiling", rocky_brain.Intent.LOOK_UP),
        ("Look downward at the desk", rocky_brain.Intent.LOOK_DOWN),
        ("Face forward and reset head", rocky_brain.Intent.CENTER),
        ("Goodnight Rocky, take a nap", rocky_brain.Intent.SLEEP),
        ("Good morning Rocky, rise and shine!", rocky_brain.Intent.WAKE),
    ],
)
def test_voice_intent_routing_canonical_and_fuzzy(
    utterance: str,
    expected_intent: Any,
) -> None:
    parsed = rocky_brain.parse_voice_intent(utterance)
    assert parsed.intent == expected_intent
    assert parsed.confidence > 0.0


@pytest.mark.parametrize("utterance", ["", "   ", "make me espresso", "launch rockets", "12345"])
def test_unknown_command_safe_fallback(utterance: str) -> None:
    brain = rocky_brain.RockyBrain()
    brain.handle_command("look right")
    prev_pan, prev_tilt = brain.pan_deg, brain.tilt_deg

    frame = brain.handle_command(utterance)
    assert frame.intent == rocky_brain.Intent.UNKNOWN.value
    assert frame.state == rocky_brain.EyeState.THINKING.value
    assert frame.pan_deg == prev_pan
    assert frame.tilt_deg == prev_tilt
    assert "look left" in frame.spoken_reply.lower()


# ---------------------------------------------------------------------------
# 2. Head bounds, sleep/wake transitions, JSON frames, and ASCII preview
# ---------------------------------------------------------------------------


def test_pan_tilt_bounds_and_angle_overrides() -> None:
    brain = rocky_brain.RockyBrain()

    left_max = brain.handle_command("look left 150 degrees")
    assert left_max.pan_deg == rocky_brain.PAN_MIN_DEG == -60.0
    assert left_max.tilt_deg == 0.0

    right_max = brain.handle_command("look right 95 degrees")
    assert right_max.pan_deg == rocky_brain.PAN_MAX_DEG == 60.0

    up_max = brain.handle_command("look up 90 degrees")
    assert up_max.tilt_deg == rocky_brain.TILT_MAX_DEG == 35.0

    down_max = brain.handle_command("look down 80 degrees")
    assert down_max.tilt_deg == rocky_brain.TILT_MIN_DEG == -25.0

    center = brain.handle_command("center")
    assert center.pan_deg == 0.0
    assert center.tilt_deg == 0.0
    assert center.state == rocky_brain.EyeState.IDLE.value


def test_sleep_wake_transitions_and_gating() -> None:
    brain = rocky_brain.RockyBrain()

    asleep = brain.handle_command("go to sleep")
    assert asleep.state == rocky_brain.EyeState.SLEEPING.value
    assert asleep.eyelid_openness == 0.0
    assert asleep.pan_deg == 0.0
    assert asleep.tilt_deg == -20.0
    assert asleep.sleeping_gated is False

    # Motion commands while asleep must stay safely gated until wake up.
    gated = brain.handle_command("look left")
    assert gated.state == rocky_brain.EyeState.SLEEPING.value
    assert gated.eyelid_openness == 0.0
    assert gated.pan_deg == 0.0
    assert gated.tilt_deg == -20.0
    assert gated.sleeping_gated is True

    awake = brain.handle_command("wake up")
    assert awake.state == rocky_brain.EyeState.IDLE.value
    assert awake.eyelid_openness == 1.0
    assert awake.pan_deg == 0.0
    assert awake.tilt_deg == 0.0
    assert awake.blink is True

    # After waking, look commands actuate normally.
    moved = brain.handle_command("look left")
    assert moved.pan_deg == -45.0
    assert moved.state == rocky_brain.EyeState.CURIOUS.value


def test_esp32_json_frame_and_ascii_preview() -> None:
    brain = rocky_brain.RockyBrain()
    for cmd in ("look left", "look right", "look up", "look down", "center", "go to sleep", "wake"):
        frame = brain.handle_command(cmd)
        payload = json.loads(frame.to_esp32_json())
        assert payload["schema"] == "rocky.head.v1"
        assert rocky_brain.PAN_MIN_DEG <= payload["pan_deg"] <= rocky_brain.PAN_MAX_DEG
        assert rocky_brain.TILT_MIN_DEG <= payload["tilt_deg"] <= rocky_brain.TILT_MAX_DEG
        assert 0.0 <= payload["eyelid_openness"] <= 1.0
        assert -1.0 <= payload["pupil_x"] <= 1.0
        assert -1.0 <= payload["pupil_y"] <= 1.0

        preview = rocky_brain.render_ascii_face(frame)
        assert "+-----------------+" in preview
        assert frame.state in preview


def test_cli_smoke(capsys: pytest.CaptureFixture[str]) -> None:
    assert rocky_brain.main(["--cost", "--interactions-per-day", "30", "--json"]) == 0
    cost_payload = json.loads(capsys.readouterr().out)
    assert 2.00 <= cost_payload["cloud"]["total_usd"] <= 2.50
    assert cost_payload["local"]["total_usd"] == 0.0

    assert rocky_brain.main(["--command", "look left", "--ascii"]) == 0
    out = capsys.readouterr().out
    assert "rocky.head.v1" in out
    assert "CURIOUS" in out


# ---------------------------------------------------------------------------
# 3. Monthly operating cost model (~$2.25/mo cloud vs $0/mo local)
# ---------------------------------------------------------------------------


def test_monthly_cost_model_cloud_vs_local() -> None:
    comp = rocky_brain.compare_cloud_vs_local(interactions_per_day=30.0)
    cloud = comp["cloud"]
    local = comp["local"]

    assert cloud.monthly_interactions == 900.0
    assert 2.10 <= cloud.total_usd <= 2.40
    assert math.isclose(
        cloud.stt_usd + cloud.llm_usd + cloud.vision_usd + cloud.tts_usd,
        cloud.total_usd,
        abs_tol=1e-3,
    )
    # TTS dominates cloud cost; LLM + vision stays well below $0.25/mo.
    assert cloud.tts_usd > cloud.stt_usd > cloud.llm_usd
    assert local.total_usd == 0.0
    assert local.stt_usd == 0.0
    assert local.llm_usd == 0.0
    assert local.tts_usd == 0.0

    # Linear scaling check.
    double_cloud = rocky_brain.estimate_monthly_cost(interactions_per_day=60.0)
    assert math.isclose(double_cloud.total_usd, cloud.total_usd * 2.0, abs_tol=1e-3)


def test_monthly_cost_model_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        rocky_brain.estimate_monthly_cost(interactions_per_day=-1.0)
    with pytest.raises(ValueError):
        rocky_brain.estimate_monthly_cost(days_per_month=0)
    with pytest.raises(ValueError):
        rocky_brain.estimate_monthly_cost(vision_fraction=1.5)


# ---------------------------------------------------------------------------
# 4. BOM RFC-4180 schema, penny-exact sum, and zero local-path hygiene
# ---------------------------------------------------------------------------


def test_bom_csv_schema_and_exact_penny_sum() -> None:
    assert BOM_PATH.exists(), "bom.csv must exist under builds/rocky-desk/"
    with BOM_PATH.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        assert reader.fieldnames == EXPECTED_BOM_HEADERS
        rows = list(reader)

    assert len(rows) >= 10
    seen_ids: set[str] = set()
    total_usd = 0.0

    for row in rows:
        row_id = row["id"]
        assert row_id and row_id not in seen_ids
        seen_ids.add(row_id)

        qty = float(row["qty"])
        unit_usd = float(row["unit_usd"])
        line_usd = float(row["line_usd"])
        expected_line = round(qty * unit_usd, 2)

        assert qty > 0
        assert unit_usd >= 0.0
        assert row["line_usd"] == f"{expected_line:.2f}", (
            f"{row_id}: expected line_usd {expected_line:.2f}, got {row['line_usd']}"
        )
        assert math.isclose(line_usd, expected_line, abs_tol=1e-9)
        assert row["status"] in {"not_ordered", "reused_from_so101"}
        if row["status"] == "reused_from_so101":
            assert unit_usd == 0.0
        assert int(row["lead_time_days"]) > 0
        total_usd += expected_line

    # Verify Rocky stays the lowest-cost build (<$100) and matches ROCKY-BUILD.md directly.
    assert round(total_usd, 2) == 86.92
    guide_text = (BUILD_DIR / "ROCKY-BUILD.md").read_text(encoding="utf-8")
    total_match = re.search(r"^\|\s*\*\*Total\*\*\s*\|[^|]*\|\s*\*\*\$([0-9,]+\.\d{2})\*\*\s*\|", guide_text, re.MULTILINE)
    assert total_match is not None, "ROCKY-BUILD.md must contain a **Total** row"
    assert float(total_match.group(1).replace(",", "")) == round(total_usd, 2)


def test_python_non_finite_sleep_gating_cost_cli_and_nlp_hardening() -> None:
    # NaN and bool pan/tilt inputs fail safe to 0.0 (center), while +/-Inf clamp to limits
    assert rocky_brain.clamp_pan(math.nan) == 0.0
    assert rocky_brain.clamp_tilt(math.nan) == 0.0
    assert rocky_brain.clamp_pan(True) == 0.0  # type: ignore[arg-type]
    assert rocky_brain.clamp_tilt(False) == 0.0  # type: ignore[arg-type]
    assert rocky_brain.clamp_pan(math.inf) == rocky_brain.PAN_MAX_DEG
    assert rocky_brain.clamp_pan(-math.inf) == rocky_brain.PAN_MIN_DEG
    assert rocky_brain.clamp_tilt(math.inf) == rocky_brain.TILT_MAX_DEG
    assert rocky_brain.clamp_tilt(-math.inf) == rocky_brain.TILT_MIN_DEG

    # on_thinking must stay gated while SLEEPING
    brain = rocky_brain.RockyBrain()
    brain.handle_command("go to sleep")
    thinking = brain.on_thinking()
    assert thinking.state == rocky_brain.EyeState.SLEEPING.value
    assert thinking.eyelid_openness == 0.0
    assert thinking.sleeping_gated is True
    assert thinking.spoken_reply == ""

    # Cost model & CLI reject NaN / Inf / negative inputs cleanly
    for bad_val in (math.nan, math.inf, -math.inf, True):
        with pytest.raises((TypeError, ValueError)):
            rocky_brain.estimate_monthly_cost(interactions_per_day=bad_val)  # type: ignore[arg-type]
    for bad_cli in ("nan", "inf", "-5"):
        with pytest.raises(SystemExit) as exc:
            rocky_brain.main(["--cost", "--interactions-per-day", bad_cli, "--json"])
        assert exc.value.code == 2

    # Unrelated numbers, negative signs, negations, and non-spatial phrasal verbs
    for phrase, expected_pan in (
        ("In 5 minutes look left", -45.0),
        ("look left at the 2 monitors", -45.0),
        ("look left -30", -45.0),
        ("look left 30 degrees", -30.0),
        ("look left 30", -30.0),
    ):
        b = rocky_brain.RockyBrain()
        frame = b.handle_command(phrase)
        assert frame.intent == rocky_brain.Intent.LOOK_LEFT.value, phrase
        assert frame.pan_deg == expected_pan, phrase

    b_up = rocky_brain.RockyBrain()
    up_frame = b_up.handle_command("look up 3 times")
    assert up_frame.intent == rocky_brain.Intent.LOOK_UP.value
    assert up_frame.tilt_deg == 25.0

    for negated_or_idiom in (
        "don't look left",
        "dont look left",
        "don\u2018t look left",
        "don`t look left",
        "shouldn't look left",
        "shouldnt look right",
        "won't go to sleep",
        "doesn't look up",
        "do not go to sleep",
        "never wake up",
        "stop looking right",
        "look up the weather",
        "look up a recipe for pasta",
        "check what is left on my list",
    ):
        parsed = rocky_brain.parse_voice_intent(negated_or_idiom)
        assert parsed.intent == rocky_brain.Intent.UNKNOWN, negated_or_idiom

    # RB-OPUS-2 & OPUS-R11-8: STT-punctuated explicit commands parse cleanly while preserving
    # decimals, whereas bare conversational back-channels ("Right.", "Right?", "Left!") stay UNKNOWN.
    for stt_phrase, exp_intent, exp_angle in (
        ("Rocky, left.", rocky_brain.Intent.LOOK_LEFT, None),
        ("Rocky, right.", rocky_brain.Intent.LOOK_RIGHT, None),
        ("Rocky, up.", rocky_brain.Intent.LOOK_UP, None),
        ("Rocky, down.", rocky_brain.Intent.LOOK_DOWN, None),
        ("Left 30.", rocky_brain.Intent.LOOK_LEFT, 30.0),
        ("Left 22.5.", rocky_brain.Intent.LOOK_LEFT, 22.5),
        ("look left...", rocky_brain.Intent.LOOK_LEFT, None),
    ):
        parsed = rocky_brain.parse_voice_intent(stt_phrase)
        assert parsed.intent == exp_intent, stt_phrase
        assert parsed.requested_angle_deg == exp_angle, stt_phrase
    for bare_backchannel in ("Right.", "Right?", "Left!", "Left.", "Up.", "Down.", "left..."):
        assert rocky_brain.parse_voice_intent(bare_backchannel).intent == rocky_brain.Intent.UNKNOWN

    # NEON-7 / CARBON-5: CostProfile validates rates & mode; RockyBrain validates bool flag
    for bad_rate in (math.nan, math.inf, -1.0, 1e9, True):
        with pytest.raises((TypeError, ValueError)):
            rocky_brain.CostProfile(
                name="bad",
                mode="cloud",
                stt_usd_per_min=bad_rate,  # type: ignore[arg-type]
                llm_input_usd_per_1m=0.1,
                llm_output_usd_per_1m=0.1,
                tts_usd_per_1m_chars=1.0,
                notes="bad",
            )
    with pytest.raises(ValueError, match="mode"):
        rocky_brain.CostProfile("bad", "hybrid", 0.0, 0.0, 0.0, 0.0, "bad")
    for bad_flag in ("false", "no", 1):
        with pytest.raises(TypeError, match="allow_wake_on_command"):
            rocky_brain.RockyBrain(allow_wake_on_command=bad_flag)  # type: ignore[arg-type]

    # RB-OPUS-1: finite overflow inputs & huge ints exit 2 / raise ValueError cleanly
    with pytest.raises(ValueError):
        rocky_brain.estimate_monthly_cost(interactions_per_day=1e308)
    with pytest.raises(ValueError):
        rocky_brain.estimate_monthly_cost(avg_input_tokens=10**400)
    for huge_cli in ("5e307", "1e308"):
        for extra in ([], ["--json"]):
            with pytest.raises(SystemExit) as exc:
                rocky_brain.main(["--cost", "--interactions-per-day", huge_cli, *extra])
            assert exc.value.code == 2, (huge_cli, extra)


@pytest.mark.parametrize(
    ("phrase", "expected_intent", "expected_pan", "expected_tilt"),
    [
        ("look right not left", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0),
        ("turn right not left", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0),
        ("turn right, and leave the left alone", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0),
        ("pan right toward the right monitor", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0),
        ("look up right now", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look down right now", rocky_brain.Intent.LOOK_DOWN, 0.0, -20.0),
        ("look down right away", rocky_brain.Intent.LOOK_DOWN, 0.0, -20.0),
        ("look up, right?", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look up, all right?", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look straight up", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look right 30,5 degrees", rocky_brain.Intent.LOOK_RIGHT, 30.5, 0.0),
        ("look left 0 degrees", rocky_brain.Intent.LOOK_LEFT, 0.0, 0.0),
    ],
)
def test_r4_positional_direction_idiomatic_right_contrast_and_zero_sign(
    phrase: str,
    expected_intent: Any,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    # R3-NEON-6 & RB-OPUS-R3-1: directional phrases with "right now"/"all right"/"not left"/
    # "straight up"/comma decimals/zero angle resolve accurately without -0.0 sign leaks.
    brain = rocky_brain.RockyBrain()
    frame = brain.handle_command(phrase)
    assert frame.intent == expected_intent.value, (phrase, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (phrase, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (phrase, frame)
    assert str(frame.pan_deg) != "-0.0"
    assert str(frame.tilt_deg) != "-0.0"
    assert str(frame.pupil_x) != "-0.0"
    assert str(frame.pupil_y) != "-0.0"
    assert "-0 deg" not in frame.spoken_reply
    assert '"-0.0"' not in frame.to_esp32_json()
    assert "-0.0" not in frame.to_esp32_json()


def test_r4_demo_json_emits_single_valid_json_document(
    capsys: pytest.CaptureFixture[str],
) -> None:
    # R3-NEON-6: --demo --json must emit one valid RFC-8259 JSON array (not multi-root NDJSON)
    assert rocky_brain.main(["--demo", "--json"]) == 0
    raw = capsys.readouterr().out
    parsed = json.loads(raw)
    assert isinstance(parsed, list)
    assert len(parsed) == 9
    assert all(item["schema"] == rocky_brain.FRAME_SCHEMA for item in parsed)


def test_r4_carbon_sleep_gates_unknown_and_cli_modes_mutually_exclusive() -> None:
    # CARBON-R3-9: UNKNOWN / empty speech must NOT wake Rocky from SLEEPING even when allow_wake_on_command=True
    brain = rocky_brain.RockyBrain(allow_wake_on_command=True)
    brain.handle_command("go to sleep")
    for noise in ("", "make me espresso", "uhh background chatter"):
        frame = brain.handle_command(noise)
        assert frame.state == rocky_brain.EyeState.SLEEPING.value
        assert frame.sleeping_gated is True
        assert frame.eyelid_openness == 0.0
    # Valid look command still wakes when allow_wake_on_command=True
    awake = brain.handle_command("look left")
    assert awake.state == rocky_brain.EyeState.CURIOUS.value
    assert awake.sleeping_gated is False

    # CARBON-R3-9: --cost, --demo, and --command must be mutually exclusive (exit 2)
    for bad_argv in (
        ["--cost", "--command", "look left"],
        ["--cost", "--demo"],
        ["--demo", "--command", "look left"],
    ):
        with pytest.raises(SystemExit) as exc:
            rocky_brain.main(bad_argv)
        assert exc.value.code == 2, bad_argv


@pytest.mark.parametrize(
    "phrase",
    [
        "look at the leftovers",
        "check the leftovers",
        "check leftover pizza",
        "turn to the leftmost monitor",
        "look lefty",
    ],
)
def test_r5_left_word_boundary_blocks_leftovers_and_leftmost(phrase: str) -> None:
    # RB-R4-NEON-4 & RB-OPUS-R4-1 & R4-8: trailing \b prevents false LOOK_LEFT actuation
    parsed = rocky_brain.parse_voice_intent(phrase)
    assert parsed.intent == rocky_brain.Intent.UNKNOWN, (phrase, parsed)
    assert parsed.confidence == 0.0


def test_r5_symmetric_leftward_rightward_huge_int_clamp_thousands_and_cli_modifiers() -> None:
    # RB-R4-NEON-4: symmetric leftward(s) / rightward(s) parsing
    for phrase, expected in (
        ("look leftward", rocky_brain.Intent.LOOK_LEFT),
        ("look leftwards", rocky_brain.Intent.LOOK_LEFT),
        ("look rightward", rocky_brain.Intent.LOOK_RIGHT),
        ("look rightwards", rocky_brain.Intent.LOOK_RIGHT),
    ):
        assert rocky_brain.parse_voice_intent(phrase).intent == expected, phrase

    # RB-R4-NEON-4: clamp_pan / clamp_tilt handle huge ints without OverflowError
    assert rocky_brain.clamp_pan(10**400) == rocky_brain.PAN_MAX_DEG
    assert rocky_brain.clamp_pan(-(10**400)) == rocky_brain.PAN_MIN_DEG
    assert rocky_brain.clamp_tilt(10**400) == rocky_brain.TILT_MAX_DEG
    assert rocky_brain.clamp_tilt(-(10**400)) == rocky_brain.TILT_MIN_DEG

    # RB-OPUS-R4-10 #2: thousands separators parse properly (not truncated to 0)
    brain = rocky_brain.RockyBrain()
    f_left = brain.handle_command("look left 1,000 degrees")
    assert f_left.intent == rocky_brain.Intent.LOOK_LEFT.value
    assert f_left.pan_deg == pytest.approx(-60.0)
    assert "-60 deg" in f_left.spoken_reply
    f_right = brain.handle_command("look right 1,000,000 degrees")
    assert f_right.pan_deg == pytest.approx(60.0)
    # Decimal comma (e.g. 30,5) remains intact
    f_dec = brain.handle_command("look right 30,5 degrees")
    assert f_dec.pan_deg == pytest.approx(30.5)

    # RB-OPUS-R4-10 #3: modifier flags rejected outside their mode with exit 2
    for bad_argv in (
        ["--cost", "--ascii"],
        ["--demo", "--ascii"],
        ["--ascii"],
        ["--command", "look left", "--interactions-per-day", "99999"],
        ["--demo", "--interactions-per-day", "10"],
        ["--interactions-per-day", "10"],
        ["--json"],
    ):
        with pytest.raises(SystemExit) as exc:
            rocky_brain.main(bad_argv)
        assert exc.value.code == 2, bad_argv




def test_no_personal_local_paths_committed() -> None:
    forbidden_prefix = "/" + "Users" + "/"
    for path in BUILD_DIR.rglob("*"):
        if not path.is_file() or "__pycache__" in path.parts:
            continue
        text = path.read_text(encoding="utf-8")
        assert forbidden_prefix not in text, f"Personal local path found in {path}"


# ---------------------------------------------------------------------------
# 5. Real host C++17 compile & behavioral verification of firmware/rocky_eyes.h
# ---------------------------------------------------------------------------


CPP_HARNESS = r"""
#include "rocky_eyes.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace {

void require(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "ASSERTION FAILED: %s\n", msg);
        std::exit(1);
    }
}

bool approx(float a, float b, float tol = 0.05f) {
    return std::fabs(a - b) <= tol;
}

}  // namespace

int main() {
    using namespace rocky;

    // 1. Angle clamping & PWM helper sanity (including NaN / +/-Inf fail-safe).
    require(angle_to_pwm_us(0.0f) == 1500U, "0 deg must map to 1500 us");
    require(angle_to_pwm_us(180.0f) == 2500U, "PWM must clamp at 2500 us");
    require(angle_to_pwm_us(-180.0f) == 500U, "PWM must clamp at 500 us");
    const float kNan = std::numeric_limits<float>::quiet_NaN();
    const float kInf = std::numeric_limits<float>::infinity();
    require(angle_to_pwm_us(kNan) == 1500U, "NaN angle must fail-safe to 1500 us center");
    require(angle_to_pwm_us(kNan, 1500.0f, 1000.0f / 90.0f, true) == 1500U,
            "inverted NaN angle must fail-safe to 1500 us center");
    require(angle_to_pwm_us(kInf) == 2500U, "+Inf angle must saturate to 2500 us");
    require(angle_to_pwm_us(-kInf) == 500U, "-Inf angle must saturate to 500 us");
    require(angle_to_pwm_us(kInf, 1500.0f, 1000.0f / 90.0f, true) == 500U,
            "inverted +Inf angle must saturate to 500 us");
    require(angle_to_pwm_us(10.0f, kNan) == 1500U, "NaN center_us must fail-safe to 1500 us");
    require(angle_to_pwm_us(10.0f, 1500.0f, kNan) == 1500U, "NaN scale must fail-safe to 1500 us");

    // 1b. SmoothServoAxis non-finite ctor/target and OPUS-R11-10 stalled-dt slew clamp.
    SmoothServoAxis bad_axis(kNan, kInf, kNan, kInf, kNan);
    bad_axis.set_target(kNan);
    float pos_bad = bad_axis.update(0.02f);
    require(std::isfinite(pos_bad), "SmoothServoAxis with bad ctor args must stay finite");

    SmoothServoAxis huge_dt_axis(-60.0f, 60.0f, 10.0f, 180.0f, 0.0f);
    huge_dt_axis.set_target(45.0f);
    float pos_huge = huge_dt_axis.update(1e37f);
    require(std::isfinite(pos_huge) && std::fabs(pos_huge - 0.0f) <= 180.0f * kMaxUpdateDtSec + 1e-3f,
            "update(1e37f) must clamp single-step slew delta without NaN latch");
    require(std::isfinite(huge_dt_axis.velocity_deg_per_sec()),
            "velocity after update(1e37f) must stay finite");
    for (int i = 0; i < 60; ++i) {
        pos_huge = huge_dt_axis.update(1e37f);
    }
    require(std::isfinite(pos_huge) && approx(pos_huge, 45.0f, 1e-2f),
            "repeated clamped updates must converge cleanly to target");
    huge_dt_axis.set_target(-30.0f);
    float pos_after = huge_dt_axis.update(0.02f);
    require(std::isfinite(pos_after) && pos_after >= -60.0f && pos_after <= 60.0f,
            "subsequent update after huge dt must remain finite and bounded");

    // OPUS-R11-10: stalled single update(0.25/0.50/1.0/1e37 s) can NEVER command a 90-120 deg jump.
    const float stall_dts[] = {0.25f, 0.50f, 1.00f, 1e37f};
    for (float stall_dt : stall_dts) {
        SmoothServoAxis stall_ax(kPanMinDeg, kPanMaxDeg, kDefaultPanNaturalFreqRadS,
                                 kDefaultPanMaxSlewDegPerSec, kPanMinDeg);
        stall_ax.set_target(kPanMaxDeg);
        const float p1 = stall_ax.update(stall_dt);
        const float step_deg = std::fabs(p1 - kPanMinDeg);
        require(std::isfinite(p1), "stalled update must stay finite");
        require(step_deg <= kDefaultPanMaxSlewDegPerSec * kMaxUpdateDtSec + 1e-4f,
                "stalled update exceeded max_slew * kMaxUpdateDtSec single-step bound");
        require(step_deg > 0.1f, "stalled update must still advance toward target");
    }

    // 1c. CARBON-5: wide finite bounds clamp safely to [-360, +360] with zero float32 UB/freeze.
    SmoothServoAxis wide_axis(-2e38f, 2e38f, 10.0f, 180.0f, -2e38f);
    require(approx(wide_axis.min_deg(), -360.0f, 1e-3f), "wide min_deg clamped to -360");
    require(approx(wide_axis.max_deg(), 360.0f, 1e-3f), "wide max_deg clamped to +360");
    wide_axis.set_target(2e38f);
    float wide_p1 = wide_axis.update(5.0f);
    require(std::isfinite(wide_p1) && wide_p1 > -360.0f &&
            (wide_p1 - (-360.0f)) <= 180.0f * kMaxUpdateDtSec + 1e-3f,
            "wide axis must advance within per-step dt clamp");
    float wide_p2 = wide_p1;
    for (int i = 0; i < 120; ++i) {
        wide_p2 = wide_axis.update(1e38f);
    }
    require(std::isfinite(wide_p2) && approx(wide_p2, 360.0f, 1e-2f),
            "wide axis update(1e38f) settles cleanly without UBSan float-cast-overflow");

    // 1d. RB-OPUS-6: non-finite HeadMotionController tilt gains fall back to tilt defaults (9.0 / 140.0).
    HeadMotionController nan_head(kNan, kNan, kNan, kNan);
    require(approx(nan_head.pan_natural_freq_rad_s(), kDefaultPanNaturalFreqRadS, 1e-3f),
            "NaN pan omega fallback");
    require(approx(nan_head.tilt_natural_freq_rad_s(), kDefaultTiltNaturalFreqRadS, 1e-3f),
            "NaN tilt omega must fall back to tilt default 9.0");
    require(approx(nan_head.pan_max_slew_deg_per_sec(), kDefaultPanMaxSlewDegPerSec, 1e-3f),
            "NaN pan slew fallback");
    require(approx(nan_head.tilt_max_slew_deg_per_sec(), kDefaultTiltMaxSlewDegPerSec, 1e-3f),
            "NaN tilt slew must fall back to tilt default 140.0");

    // 1e. RB-OPUS-5: exhaustive step-from-rest overshoot sweep across fine, coarse (0.25/0.5 s), and huge dt.
    const float sweep_dts[] = {0.001f, 0.01f, 0.02f, 0.05f, 0.1f, 0.2f, 0.25f, 0.5f, 1.0f, 2.9f, 1e38f};
    for (float step_dt : sweep_dts) {
        for (int start_i = -60; start_i <= 60; start_i += 15) {
            for (int target_i = -60; target_i <= 60; target_i += 7) {
                const float start_f = static_cast<float>(start_i);
                const float target_f = static_cast<float>(target_i);
                SmoothServoAxis ax(kPanMinDeg, kPanMaxDeg, kDefaultPanNaturalFreqRadS,
                                   kDefaultPanMaxSlewDegPerSec, start_f);
                ax.set_target(target_f);
                const int n_steps = (step_dt >= 100.0f) ? 3 : 40;
                for (int k = 0; k < n_steps; ++k) {
                    const float p = ax.update(step_dt);
                    require(std::isfinite(p), "sweep position finite");
                    if (target_f >= start_f) {
                        require(p <= target_f + 1e-4f, "pan step from rest overshot upward");
                    } else {
                        require(p >= target_f - 1e-4f, "pan step from rest overshot downward");
                    }
                }
            }
        }
    }

    RockyHeadController ctrl(0x12345678U);

    // 2. Hard pan [-60, +60] and tilt [-25, +35] clamping + slew-rate clamping.
    ctrl.set_pose_target(180.0f, 90.0f);
    require(approx(ctrl.motion().pan_target_deg(), 60.0f, 1e-3f), "pan max clamp");
    require(approx(ctrl.motion().tilt_target_deg(), 35.0f, 1e-3f), "tilt max clamp");

    float prev_pan = ctrl.motion().pan_deg();
    float prev_tilt = ctrl.motion().tilt_deg();
    const float dt = 0.02f;
    const float max_pan_step = ctrl.motion().pan_max_slew_deg_per_sec() * dt + 1e-3f;
    const float max_tilt_step = ctrl.motion().tilt_max_slew_deg_per_sec() * dt + 1e-3f;

    for (int i = 0; i < 150; ++i) {
        RockyFrame f = ctrl.update(dt);
        require(std::fabs(f.pan_deg - prev_pan) <= max_pan_step, "pan slew clamp exceeded");
        require(std::fabs(f.tilt_deg - prev_tilt) <= max_tilt_step, "tilt slew clamp exceeded");
        require(f.pan_deg >= kPanMinDeg && f.pan_deg <= kPanMaxDeg, "pan out of range");
        require(f.tilt_deg >= kTiltMinDeg && f.tilt_deg <= kTiltMaxDeg, "tilt out of range");
        // Critically damped from rest -> no overshoot past +60 / +35.
        require(f.pan_deg <= 60.001f, "pan overshot target");
        require(f.tilt_deg <= 35.001f, "tilt overshot target");
        prev_pan = f.pan_deg;
        prev_tilt = f.tilt_deg;
    }
    require(approx(ctrl.motion().pan_deg(), 60.0f, 0.05f), "pan failed to converge to +60");
    require(approx(ctrl.motion().tilt_deg(), 35.0f, 0.05f), "tilt failed to converge to +35");

    // Test negative mechanical bounds too.
    ctrl.set_pose_target(-150.0f, -90.0f);
    require(approx(ctrl.motion().pan_target_deg(), -60.0f, 1e-3f), "pan min clamp");
    require(approx(ctrl.motion().tilt_target_deg(), -25.0f, 1e-3f), "tilt min clamp");
    prev_pan = ctrl.motion().pan_deg();
    for (int i = 0; i < 150; ++i) {
        RockyFrame f = ctrl.update(dt);
        require(std::fabs(f.pan_deg - prev_pan) <= max_pan_step, "negative pan slew exceeded");
        prev_pan = f.pan_deg;
    }
    require(approx(ctrl.motion().pan_deg(), -60.0f, 0.05f), "pan failed to converge to -60");
    require(approx(ctrl.motion().tilt_deg(), -25.0f, 0.05f), "tilt failed to converge to -25");

    // 3. Look-left / look-right / look-up / look-down / center commands + pupil tracking.
    ctrl.look_left();
    RockyFrame frame{};
    for (int i = 0; i < 120; ++i) frame = ctrl.update(dt);
    require(approx(frame.pan_deg, -45.0f, 0.05f), "look_left pan target");
    require(approx(frame.tilt_deg, 0.0f, 0.05f), "look_left tilt target");
    require(frame.eyes.pupil_x < -0.6f, "look_left pupil should look left");
    require(frame.eyes.state == EyeState::CURIOUS, "look_left state CURIOUS");

    ctrl.look_right();
    for (int i = 0; i < 120; ++i) frame = ctrl.update(dt);
    require(approx(frame.pan_deg, 45.0f, 0.05f), "look_right pan target");
    require(frame.eyes.pupil_x > 0.6f, "look_right pupil should look right");

    ctrl.look_up();
    for (int i = 0; i < 120; ++i) frame = ctrl.update(dt);
    require(approx(frame.pan_deg, 0.0f, 0.05f), "look_up pan target");
    require(approx(frame.tilt_deg, 25.0f, 0.05f), "look_up tilt target");
    require(frame.eyes.pupil_y > 0.6f, "look_up pupil should look up");

    ctrl.look_down();
    for (int i = 0; i < 120; ++i) frame = ctrl.update(dt);
    require(approx(frame.tilt_deg, -20.0f, 0.05f), "look_down tilt target");
    require(frame.eyes.pupil_y < -0.6f, "look_down pupil should look down");

    ctrl.center();
    for (int i = 0; i < 120; ++i) frame = ctrl.update(dt);
    require(approx(frame.pan_deg, 0.0f, 0.05f), "center pan");
    require(approx(frame.tilt_deg, 0.0f, 0.05f), "center tilt");
    require(approx(frame.eyes.pupil_x, 0.0f, 0.05f), "center pupil_x");
    require(approx(frame.eyes.pupil_y, 0.0f, 0.05f), "center pupil_y");
    require(frame.eyes.state == EyeState::IDLE, "center state IDLE");

    // 4. Natural blink timing in IDLE over 6 seconds.
    bool saw_blink = false;
    float min_blink_openness = 1.0f;
    for (int i = 0; i < 300; ++i) {
        frame = ctrl.update(dt);
        if (frame.eyes.blinking) {
            saw_blink = true;
            if (frame.eyes.eyelid_openness < min_blink_openness) {
                min_blink_openness = frame.eyes.eyelid_openness;
            }
        }
    }
    require(saw_blink, "natural blink must trigger within 6 seconds of IDLE");
    require(min_blink_openness < 0.25f, "blink must noticeably close eyelids");

    // 5. Sleep closes eyelids smoothly to 0.0, suppresses blinks, parks head at (0, -20).
    ctrl.go_to_sleep();
    for (int i = 0; i < 150; ++i) {
        frame = ctrl.update(dt);
        require(!frame.eyes.blinking, "blinking must be suppressed while sleeping");
    }
    require(frame.eyes.state == EyeState::SLEEPING, "sleep state");
    require(frame.eyes.eyelid_openness < 0.01f, "sleep eyelids must close to ~0.0");
    require(frame.eyes.upper_lid_ratio > 0.99f, "sleep upper lid must cover eye");
    require(approx(frame.pan_deg, 0.0f, 0.05f), "sleep pan 0");
    require(approx(frame.tilt_deg, -20.0f, 0.05f), "sleep tilt -20");

    // 5b. Look commands must remain gated while SLEEPING (matches RockyBrain).
    ctrl.look_left();
    frame = ctrl.update(dt);
    require(frame.eyes.state == EyeState::SLEEPING, "look_left while SLEEPING stays SLEEPING");
    require(approx(ctrl.motion().pan_target_deg(), 0.0f, 1e-3f), "sleep pan target unchanged");
    ctrl.look_right();
    ctrl.look_up();
    ctrl.look_down();
    ctrl.center();
    frame = ctrl.update(dt);
    require(frame.eyes.state == EyeState::SLEEPING, "all look commands gated while SLEEPING");
    require(approx(ctrl.motion().tilt_target_deg(), -20.0f, 1e-3f), "sleep tilt target unchanged");

    // 6. Wake up restores open eyes and centered pose.
    ctrl.wake_up();
    for (int i = 0; i < 150; ++i) {
        frame = ctrl.update(dt);
    }
    require(frame.eyes.state == EyeState::IDLE, "wake state IDLE");
    require(frame.eyes.eyelid_openness > 0.95f, "wake eyelids must reopen");
    require(approx(frame.pan_deg, 0.0f, 0.05f), "wake pan 0");
    require(approx(frame.tilt_deg, 0.0f, 0.05f), "wake tilt 0");

    // 6b. Non-finite look_left(NAN) fails safe to 0 deg and mid-slew retarget stays bounded.
    ctrl.look_left(kNan);
    require(approx(ctrl.motion().pan_target_deg(), 0.0f, 1e-3f), "look_left(NAN) defaults to 0");
    ctrl.set_pose_target(60.0f, 35.0f);
    for (int i = 0; i < 10; ++i) frame = ctrl.update(dt);
    ctrl.set_pose_target(-60.0f, -25.0f);
    for (int i = 0; i < 150; ++i) {
        frame = ctrl.update(dt);
        require(std::isfinite(frame.pan_deg) && frame.pan_deg >= kPanMinDeg && frame.pan_deg <= kPanMaxDeg,
                "mid-slew reversal pan stays finite and within bounds");
        require(std::isfinite(frame.tilt_deg) && frame.tilt_deg >= kTiltMinDeg && frame.tilt_deg <= kTiltMaxDeg,
                "mid-slew reversal tilt stays finite and within bounds");
    }

    // 6c. Long-uptime EyeAnimator timer (double precision) does not stall at 100,000+ s.
    EyeAnimator uptime_eyes(0xCAFEBABEU);
    uptime_eyes.set_state(EyeState::THINKING);
    for (int i = 0; i < 200; ++i) {
        (void)uptime_eyes.update(1000.0f);  // 200,000 s elapsed
    }
    auto e_a = uptime_eyes.update(0.02f);
    auto e_b = uptime_eyes.update(0.25f);
    require(std::isfinite(e_a.pupil_x) && std::isfinite(e_b.pupil_x), "uptime pupil finite");
    require(std::fabs(e_b.pupil_x - e_a.pupil_x) > 1e-4f,
            "EyeAnimator must keep animating past float32 ULP stall threshold");

    // 7. Cycle remaining expressive states (LISTENING, THINKING, SPEAKING, CURIOUS).
    const EyeState states[] = {
        EyeState::LISTENING,
        EyeState::THINKING,
        EyeState::SPEAKING,
        EyeState::CURIOUS,
    };
    for (EyeState st : states) {
        ctrl.set_state(st);
        require(eye_state_name(st)[0] != '\0', "state name non-empty");
        for (int i = 0; i < 30; ++i) {
            frame = ctrl.update(dt);
            require(std::isfinite(frame.eyes.eyelid_openness), "finite openness");
            require(frame.eyes.eyelid_openness >= 0.0f && frame.eyes.eyelid_openness <= 1.0f,
                    "openness in [0,1]");
            require(frame.eyes.pupil_x >= -1.0f && frame.eyes.pupil_x <= 1.0f, "pupil_x in [-1,1]");
            require(frame.eyes.pupil_y >= -1.0f && frame.eyes.pupil_y <= 1.0f, "pupil_y in [-1,1]");
        }
    }

    // CARBON-R14-7: out-of-range EyeState casts sanitize cleanly to IDLE with IDLE lid targets.
    {
        const EyeState bogus = static_cast<EyeState>(99);
        require(sanitize_eye_state(bogus) == EyeState::IDLE, "sanitize out-of-range state");
        require(std::strcmp(eye_state_name(bogus), "IDLE") == 0, "out-of-range state name is IDLE");
        EyeAnimator raw_anim;
        raw_anim.set_state(EyeState::SLEEPING);
        raw_anim.set_state(bogus);
        require(raw_anim.state() == EyeState::IDLE, "set_state sanitizes out-of-range enum");
        EyeRenderState rs = raw_anim.update(0.5f);
        require(rs.state == EyeState::IDLE, "render state is IDLE");
        require(rs.lower_lid_ratio > 0.01f, "sanitized IDLE applies IDLE lower_lid target");
    }

    std::printf("ROCKY_CPP_OK\n");
    return 0;
}
"""


def test_firmware_rocky_eyes_compiles_and_passes_host_cpp17(tmp_path: Path) -> None:
    assert FIRMWARE_HEADER.exists()
    compiler = shutil.which("clang++") or shutil.which("g++")
    if compiler is None and os.environ.get("ROCKY_REQUIRE_CPP") != "1":
        pytest.skip("C++17 host compiler not installed")
    assert compiler is not None, "C++17 host compiler (clang++ or g++) is required"

    src_file = tmp_path / "test_rocky_eyes.cpp"
    bin_file = tmp_path / "test_rocky_eyes"
    src_file.write_text(CPP_HARNESS, encoding="utf-8")

    compile_cmd = [
        compiler,
        "-std=c++17",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wpedantic",
        f"-I{FIRMWARE_DIR}",
        str(src_file),
        "-o",
        str(bin_file),
    ]
    compile_res = subprocess.run(
        compile_cmd,
        capture_output=True,
        text=True,
        check=False,
    )
    assert compile_res.returncode == 0, (
        f"C++17 compile failed:\nSTDOUT:\n{compile_res.stdout}\nSTDERR:\n{compile_res.stderr}"
    )

    run_res = subprocess.run(
        [str(bin_file)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert run_res.returncode == 0, (
        f"C++17 behavioral test failed:\nSTDOUT:\n{run_res.stdout}\nSTDERR:\n{run_res.stderr}"
    )
    assert "ROCKY_CPP_OK" in run_res.stdout

    # OPUS-R12-7: compiling with -ffast-math or -ffinite-math-only MUST trigger #error
    for bad_flag in ("-ffast-math", "-ffinite-math-only"):
        fast_res = subprocess.run(
            [
                compiler,
                "-std=c++17",
                bad_flag,
                "-fsyntax-only",
                "-x",
                "c++-header",
                str(FIRMWARE_HEADER),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        assert fast_res.returncode != 0, (bad_flag, fast_res.stdout, fast_res.stderr)
        assert "IEEE-754 NaN semantics" in fast_res.stderr, (bad_flag, fast_res.stderr)

    # OPUS-R12-7 / OPUS-R13-17: verify ASan+UBSan execution (mandatory under ROCKY_REQUIRE_CPP=1)
    san_bin = tmp_path / "test_rocky_eyes_san"
    san_compile = subprocess.run(
        [
            compiler,
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wpedantic",
            "-fsanitize=address,undefined",
            "-fno-sanitize-recover=all",
            f"-I{FIRMWARE_DIR}",
            str(src_file),
            "-o",
            str(san_bin),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if san_compile.returncode != 0:
        if os.environ.get("ROCKY_REQUIRE_CPP") == "1":
            pytest.fail(
                "C++17 ASan+UBSan compile failed under ROCKY_REQUIRE_CPP=1:\n"
                f"STDOUT:\n{san_compile.stdout}\nSTDERR:\n{san_compile.stderr}"
            )
        pytest.skip(
            f"Host C++ toolchain lacks ASan+UBSan support ({san_compile.stderr.strip()[:200]})"
        )
    san_run = subprocess.run(
        [str(san_bin)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert san_run.returncode == 0, (
        f"C++17 ASan+UBSan test failed:\nSTDOUT:\n{san_run.stdout}\nSTDERR:\n{san_run.stderr}"
    )
    assert "ROCKY_CPP_OK" in san_run.stdout


def test_r6_overflow_angle_clamp_hyphenated_compounds_and_ascii_json_conflict() -> None:
    # CARBON-R5-4: overflowed spoken/text angles (10**400 / 10**5000 deg) must clamp to +/-60/+35/-25
    # instead of silently falling back to the 45 deg default
    assert rocky_brain.RockyBrain().handle_command(f"look left {10**400} degrees").pan_deg == -60.0
    assert rocky_brain.RockyBrain().handle_command(f"look right {10**400} degrees").pan_deg == 60.0
    assert rocky_brain.RockyBrain().handle_command(f"look up {10**400} degrees").tilt_deg == 35.0
    assert rocky_brain.RockyBrain().handle_command(f"look down {10**400} degrees").tilt_deg == -25.0
    assert rocky_brain.RockyBrain().handle_command(f"look left {'1' + '0' * 5000} degrees").pan_deg == -60.0
    # Negative angles remain ignored (falls back to default -45 deg)
    assert rocky_brain.RockyBrain().handle_command(f"look left -{10**400} degrees").pan_deg == -45.0

    # CARBON-R5-4: hyphenated non-spatial compound nouns/adjectives must NOT trigger LOOK_UP/LOOK_DOWN
    for phrase in (
        "look at the close-up",
        "look at the close-ups",
        "look at the pop-up",
        "look at the drop-down menu",
        "look at the follow-up",
        "look at the set-up",
        "look at the warm-up",
        "look at the shut-down",
        "look at the lock-down",
        "look at the turn-up",
        "look at the turn-down",
        "look at the back-up",
        "look at the stand-up",
        "look at the heads-up",
        "look at the check-up",
        "look at the top-down view",
        "look at the run-down",
        "look at the break-down",
    ):
        parsed = rocky_brain.parse_voice_intent(phrase)
        assert parsed.intent == rocky_brain.Intent.UNKNOWN, (phrase, parsed.intent)

    # Controls: genuine wake-up / look up / look down commands remain unaffected
    assert rocky_brain.parse_voice_intent("wake-up").intent == rocky_brain.Intent.WAKE
    assert rocky_brain.parse_voice_intent("power-down").intent == rocky_brain.Intent.SLEEP
    assert rocky_brain.parse_voice_intent("look up").intent == rocky_brain.Intent.LOOK_UP
    assert rocky_brain.parse_voice_intent("look down").intent == rocky_brain.Intent.LOOK_DOWN

    # NEON-R5-7: CLI rejects conflicting --command ... --ascii --json with exit code 2
    proc = subprocess.run(
        [
            sys.executable,
            str(HOST_BRAIN_PATH),
            "--command",
            "look left",
            "--ascii",
            "--json",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 2, (proc.returncode, proc.stdout, proc.stderr)
    assert "--ascii" in proc.stderr and "--json" in proc.stderr


def test_r7_hyphen_allowlist_unicode_dashes_and_node_budgeted_safe_repr() -> None:
    from fractions import Fraction

    # NEON-R6-5 / OPUS-R6-3: allowlist hyphen handling + Unicode dashes neutralize non-commands
    for phrase in (
        "look at the cover-up",
        "look at the upside-down photo",
        "look at the face-down card",
        "look at the button-down shirt",
        "look at the tie-down strap",
        "look at the hand-me-down jacket",
        "look at the grown-up",
        "look at the up-to-date list",
        "look at the down-to-earth guy",
        "look at the bottom-up design",
        "look at the close\u2013up",
        "look at the close\u2014up",
        "look at the close\u2011up",
        "look at the close\u2010up",
        "look at the close\u2212up",
        "look at the wake-up call",
        "look at the power-down menu",
        "look at the look-up table",
    ):
        brain = rocky_brain.RockyBrain()
        frame = brain.handle_command(phrase)
        assert frame.intent == rocky_brain.Intent.UNKNOWN.value, (phrase, frame)
        assert frame.pan_deg == 0.0 and frame.tilt_deg == 0.0, (phrase, frame)

    # Controls: genuine directional, diagonal, and bare wake-up/power-down commands still work
    for cmd, exp_intent, exp_pan, exp_tilt in (
        ("look up", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look down 10", rocky_brain.Intent.LOOK_DOWN, 0.0, -10.0),
        ("look-up 20 degrees", rocky_brain.Intent.LOOK_UP, 0.0, 20.0),
        ("look-left 30 degrees", rocky_brain.Intent.LOOK_LEFT, -30.0, 0.0),
        ("tilt up", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look up-left", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("rocky, up", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("rocky, down", rocky_brain.Intent.LOOK_DOWN, 0.0, -20.0),
        ("wake-up", rocky_brain.Intent.WAKE, 0.0, 0.0),
        ("power-down", rocky_brain.Intent.SLEEP, 0.0, -20.0),
    ):
        frame = rocky_brain.RockyBrain().handle_command(cmd)
        assert frame.intent == exp_intent.value, (cmd, frame)
        assert frame.pan_deg == exp_pan and frame.tilt_deg == exp_tilt, (cmd, frame)

    # NEON-R6-4 / OPUS-R6-6: 10**5000 and deep/set/frozenset/dict/Fraction safe repr in Rocky validators
    big = 10**5000
    for bad_obj in (big, [[[[big]]]], ((((big,),),),), {big}, frozenset({big}), {"k": big}, Fraction(big, 3)):
        with pytest.raises(TypeError) as exc_wake:
            rocky_brain.RockyBrain(allow_wake_on_command=bad_obj)  # type: ignore[arg-type]
        assert "4300" not in str(exc_wake.value)

        with pytest.raises(ValueError) as exc_mode:
            rocky_brain.CostProfile("bad", bad_obj, 0.0, 0.0, 0.0, 0.0, "")  # type: ignore[arg-type]
        assert "4300" not in str(exc_mode.value)

        with pytest.raises(TypeError) as exc_prof:
            rocky_brain.estimate_monthly_cost(profile=bad_obj)  # type: ignore[arg-type]
        assert "4300" not in str(exc_prof.value)

        if bad_obj is not big:
            with pytest.raises(TypeError) as exc_tok:
                rocky_brain.estimate_monthly_cost(avg_input_tokens=bad_obj)  # type: ignore[arg-type]
            assert "4300" not in str(exc_tok.value)
            with pytest.raises(TypeError) as exc_inter:
                rocky_brain.estimate_monthly_cost(interactions_per_day=bad_obj)  # type: ignore[arg-type]
            assert "4300" not in str(exc_inter.value)
        else:
            with pytest.raises(ValueError) as exc_tok_big:
                rocky_brain.estimate_monthly_cost(avg_input_tokens=big)
            assert "4300" not in str(exc_tok_big.value)
            with pytest.raises(ValueError) as exc_inter_big:
                rocky_brain.estimate_monthly_cost(interactions_per_day=big)
            assert "4300" not in str(exc_inter_big.value)


@pytest.mark.parametrize(
    "phrase",
    [
        "look at the morning wake-up call",
        "look at the loud wake-up call",
        "look at the early wake-up call",
        "that was a real wake-up call",
        "an early wake-up call",
        "my morning wake-up routine",
        "after a sudden wake-up",
        "ignore every wake-up alarm",
        "rocky's wake-up routine",
        "set wake-up alarms",
        "wake-up call",
        "hey rocky, wake-up call at 7",
        "look at the system power-down menu",
        "check the system power-down menu",
        "read the full power-down manual",
        "the scheduled power-down",
        "after a quick power-down",
        "power-down menu",
        "DNS look-up",
        "do a quick dictionary look-up",
        "do a quick look-up of the word",
        "do a quick look-up",
        "use look-up tables",
        "look-up table",
        "a big point-up arrow",
        "look at the left-over pizza",
        "look at the right-click menu",
        "look at the up-right piano",
        "look at the 1-up mushroom",
        "look at the close\uff0dup",
        "look at the close\ufe63up",
        "look at the close\ufe58up",
        "look at the close\u2e3aup",
        "look at the close\u00adup",
        "look at the close\u2043up",
        "look at the close\u30fcup",
        "look at the close\u2013up",
        "look at the close\u2014up",
    ],
)
def test_r8_compound_nouns_and_unicode_dashes_never_actuate(phrase: str) -> None:
    # CARBON-R7-2 / NEON-R7-6 / OPUS-R7-4: modified noun compounds and Unicode dashes stay UNKNOWN
    parsed = rocky_brain.parse_voice_intent(phrase)
    assert parsed.intent == rocky_brain.Intent.UNKNOWN, (phrase, parsed)

    brain = rocky_brain.RockyBrain()
    frame = brain.handle_command(phrase)
    assert frame.intent == rocky_brain.Intent.UNKNOWN.value, (phrase, frame)
    assert frame.pan_deg == 0.0 and frame.tilt_deg == 0.0, (phrase, frame)

    # Also must NOT wake a sleeping Rocky even when allow_wake_on_command=True
    sleeper = rocky_brain.RockyBrain(allow_wake_on_command=True)
    sleeper.handle_command("go to sleep")
    s_frame = sleeper.handle_command(phrase)
    assert s_frame.state == rocky_brain.EyeState.SLEEPING.value, (phrase, s_frame)
    assert s_frame.sleeping_gated is True


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_pan", "expected_tilt"),
    [
        ("wake up", rocky_brain.Intent.WAKE, 0.0, 0.0),
        ("wake-up", rocky_brain.Intent.WAKE, 0.0, 0.0),
        ("wakeup", rocky_brain.Intent.WAKE, 0.0, 0.0),
        ("rocky, wake up", rocky_brain.Intent.WAKE, 0.0, 0.0),
        ("rocky, wake-up", rocky_brain.Intent.WAKE, 0.0, 0.0),
        ("time to wake-up", rocky_brain.Intent.WAKE, 0.0, 0.0),
        ("please power-down now", rocky_brain.Intent.SLEEP, 0.0, -20.0),
        ("power-down", rocky_brain.Intent.SLEEP, 0.0, -20.0),
        ("look-up 20 degrees", rocky_brain.Intent.LOOK_UP, 0.0, 20.0),
        ("look left-up", rocky_brain.Intent.LOOK_LEFT, -45.0, 0.0),
        ("look right-down", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0),
        ("look up-left", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look down-right", rocky_brain.Intent.LOOK_DOWN, 0.0, -20.0),
        ("rocky\u2014up", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("rocky\u2013up", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("rocky \u2014 look up", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("rocky\u2014down", rocky_brain.Intent.LOOK_DOWN, 0.0, -20.0),
        ("hey rocky\u2014up", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("rocky\u2014wake up", rocky_brain.Intent.WAKE, 0.0, 0.0),
    ],
)
def test_r8_command_position_diagonals_and_em_en_dash_commands(
    cmd: str,
    expected_intent: Any,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    # CARBON-R7-2 / NEON-R7-6 / OPUS-R7-4 / OPUS-R7-5: genuine commands, diagonals, em/en-dash breaks work
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == expected_pan and frame.tilt_deg == expected_tilt, (cmd, frame)

    # OPUS-R7-5: custom __repr__ raising RuntimeError never escapes _safe_repr
    class _BadRepr:
        def __repr__(self) -> str:
            raise RuntimeError("boom")

    assert rocky_brain._safe_repr(_BadRepr()) == "<_BadRepr>"


@pytest.mark.parametrize(
    "phrase",
    [
        # NEON-R8-3
        "wake-up now, the meeting started",
        "look-up 404, error code",
        "please look-up 1984, George Orwell",
        "power-down 3, rebooting server",
        "look-up please, the weather",
        "turn-left 2, chapter notes",
        "look up-left 30, grid cell",
        "look at the up-2-date docs",
        "look at the right-1st lane",
        "look at the down-3rd floor",
        # CARBON-R8-4
        "look-up 20,000 words in the dictionary",
        "hey rocky, wake-up 7:00 alarm",
        "wake-up please, call me at 7",
        "power-down now, or wait until 5?",
        "look at the chart right-up now, the red line",
        "check that the tripod is up-right",
        "look, this is down-right.",
        # OPUS-R8-3 unhyphenated noun phrases & bare discourse check
        "my morning wake up call",
        "system power down menu",
        "use look up tables",
        "the wake up call was loud",
        "wait up",
    ],
)
def test_r9_anchored_suffix_alphanumeric_compounds_and_predicate_diagonals_stay_unknown(
    phrase: str,
) -> None:
    # NEON-R8-3 / CARBON-R8-4 / OPUS-R8-3: non-command clauses and alphanumeric compounds never actuate
    parsed = rocky_brain.parse_voice_intent(phrase)
    assert parsed.intent == rocky_brain.Intent.UNKNOWN, (phrase, parsed)

    frame = rocky_brain.RockyBrain().handle_command(phrase)
    assert frame.intent == rocky_brain.Intent.UNKNOWN.value, (phrase, frame)
    assert frame.pan_deg == 0.0 and frame.tilt_deg == 0.0, (phrase, frame)

    sleeper = rocky_brain.RockyBrain(allow_wake_on_command=True)
    sleeper.handle_command("go to sleep")
    s_frame = sleeper.handle_command(phrase)
    assert s_frame.state == rocky_brain.EyeState.SLEEPING.value, (phrase, s_frame)
    assert s_frame.sleeping_gated is True


@pytest.mark.parametrize(
    ("cmd", "expected_intent"),
    [
        # OPUS-R8-3: all 13 natural spatial commands restored
        ("look to your left-hand side", rocky_brain.Intent.LOOK_LEFT),
        ("look to the right-hand side please", rocky_brain.Intent.LOOK_RIGHT),
        ("look right-hand side", rocky_brain.Intent.LOOK_RIGHT),
        ("look top-left", rocky_brain.Intent.LOOK_LEFT),
        ("look upper-left", rocky_brain.Intent.LOOK_LEFT),
        ("look at the top-left corner", rocky_brain.Intent.LOOK_LEFT),
        ("look far-left", rocky_brain.Intent.LOOK_LEFT),
        ("turn hard-right", rocky_brain.Intent.LOOK_RIGHT),
        ("look up-left and hold", rocky_brain.Intent.LOOK_UP),
        ("look left-ish", rocky_brain.Intent.LOOK_LEFT),
        ("look up-left please and thanks", rocky_brain.Intent.LOOK_UP),
        ("turn to the left-hand side", rocky_brain.Intent.LOOK_LEFT),
        ("look over to the left-most monitor", rocky_brain.Intent.LOOK_LEFT),
        # NEON-R8-3 / CARBON-R8-4: discourse dashes & idiomatic lead-ins
        ("look-up\u2014please", rocky_brain.Intent.LOOK_UP),
        ("look-up\u2014now", rocky_brain.Intent.LOOK_UP),
        ("all right, look-right", rocky_brain.Intent.LOOK_RIGHT),
        ("sorry\u2014wake-up", rocky_brain.Intent.WAKE),
        ("wait\u2014look up", rocky_brain.Intent.LOOK_UP),
        # Controls
        ("glance down-left at the desk", rocky_brain.Intent.LOOK_DOWN),
        ("look down-right 15 degrees", rocky_brain.Intent.LOOK_DOWN),
    ],
)
def test_r9_spatial_modifiers_diagonal_clauses_and_discourse_dashes(
    cmd: str,
    expected_intent: Any,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)


@pytest.mark.parametrize(
    "phrase",
    [
        # CARBON-R9-4: conversational/narrative speech with spatial modifiers must stay UNKNOWN
        "Did you look at the top-left graph in the report?",
        "Take a look at the bottom-right cell of the spreadsheet",
        "In the UK drivers turn to the left-hand lane",
        "Look at the top-left menu to export the PDF",
        "Look at your left-hand glove before soldering",
        "The movie made the crowd look up-right.",
        "He told the witness to look down-left at the floor.",
        "Turn the top-left knob",
    ],
)
def test_r10_anchored_spatial_prefix_suffix_rejects_conversational_speech(phrase: str) -> None:
    parsed = rocky_brain.parse_voice_intent(phrase)
    assert parsed.intent == rocky_brain.Intent.UNKNOWN, (phrase, parsed)
    frame = rocky_brain.RockyBrain().handle_command(phrase)
    assert frame.intent == rocky_brain.Intent.UNKNOWN.value, (phrase, frame)
    assert frame.pan_deg == 0.0 and frame.tilt_deg == 0.0, (phrase, frame)

    sleeper = rocky_brain.RockyBrain(allow_wake_on_command=True)
    sleeper.handle_command("go to sleep")
    s_frame = sleeper.handle_command(phrase)
    assert s_frame.state == rocky_brain.EyeState.SLEEPING.value, (phrase, s_frame)
    assert s_frame.sleeping_gated is True


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_angle", "expected_pan", "expected_tilt"),
    [
        # CARBON-R9-4 / NEON-R9-5: restored valid spatial, em-dash, degree-sign, and contrast commands
        ("Look at the top-left-hand corner", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("All right\u2014look-left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("All right\u2013look-left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("Right now\u2014look-left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("Look-left 30\u00b0", rocky_brain.Intent.LOOK_LEFT, 30.0, -30.0, 0.0),
        ("Look up-left 30\u00b0", rocky_brain.Intent.LOOK_UP, 30.0, 0.0, 30.0),
        ("Look hard-right now", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        ("Look at the left-hand-side", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("Look left, not right 15", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("Look not right 15, look left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("All right 15, look left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("Look left 20, not right 15", rocky_brain.Intent.LOOK_LEFT, 20.0, -20.0, 0.0),
        ("Look left, not right 15 degrees", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
    ],
)
def test_r10_em_dash_degree_spatial_modifiers_and_contrast_angle_isolation(
    cmd: str,
    expected_intent: Any,
    expected_angle: float | None,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    assert parsed.requested_angle_deg == expected_angle, (cmd, parsed)
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (cmd, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (cmd, frame)


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_angle", "expected_pan", "expected_tilt"),
    [
        # NEON-R10-3 & CARBON-R10-4: preserved ° angles, "by" angles, bare angle-dir, em-dash, contrasts
        ("look 20\u00b0 left", rocky_brain.Intent.LOOK_LEFT, 20.0, -20.0, 0.0),
        ("Look 30\u00b0 left", rocky_brain.Intent.LOOK_LEFT, 30.0, -30.0, 0.0),
        ("turn 30\u00b0 right", rocky_brain.Intent.LOOK_RIGHT, 30.0, 30.0, 0.0),
        ("Turn 20\u00b0 right", rocky_brain.Intent.LOOK_RIGHT, 20.0, 20.0, 0.0),
        ("tilt 15\u00b0 up", rocky_brain.Intent.LOOK_UP, 15.0, 0.0, 15.0),
        ("look left by 20\u00b0", rocky_brain.Intent.LOOK_LEFT, 20.0, -20.0, 0.0),
        ("look left by 20", rocky_brain.Intent.LOOK_LEFT, 20.0, -20.0, 0.0),
        ("look-left by 20\u00b0", rocky_brain.Intent.LOOK_LEFT, 20.0, -20.0, 0.0),
        ("20\u00b0 left", rocky_brain.Intent.LOOK_LEFT, 20.0, -20.0, 0.0),
        ("Look\u2014right now, down", rocky_brain.Intent.LOOK_DOWN, None, 0.0, -20.0),
        ("Glance\u2014right now, up", rocky_brain.Intent.LOOK_UP, None, 0.0, 25.0),
        ("Rocky\u2014right now, look left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("Look not at the right, look left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("Look left, not toward the right 15", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        # OPUS-R10-5: malformed multi-dot angle ignored & explicit self-corrections take final direction
        ("look left 15.5.5 degrees", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("look left \u2014 no, right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        ("look left, no wait, right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
    ],
)
def test_r11_degree_by_em_dash_contrast_and_self_correction_commands(
    cmd: str,
    expected_intent: Any,
    expected_angle: float | None,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    assert parsed.requested_angle_deg == expected_angle, (cmd, parsed)
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (cmd, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (cmd, frame)


@pytest.mark.parametrize(
    "phrase",
    [
        # NEON-R10-3 & OPUS-R10-4: ambient/conversational speech never wakes or sleeps Rocky
        "I need to wake up early tomorrow",
        "In the wake of the storm",
        "I have to get up early on Mondays",
        "Did you sleep well last night?",
        "The data center went down",
        "I hurt my left side at the gym",
        "The pain is on my right side",
        "I'll wake you at noon",
        "the baby might wake",
        "good morning everyone, welcome to the podcast",
        "time to get up and go to work",
        "I had a good sleep",
        "my laptop keeps going to sleep mode",
        "the stock market will center on tech",
        "we need to reset pose estimation in the paper",
        "my morning wake up time",
        "the wake up song was loud",
        "system power down button",
        "wake up now, the meeting started",
        "the sleep button is broken",
        "did you sleep well",
        # OPUS-R10-5 & CARBON-R10-4: narrative directional clauses & hyphenated right-now stay UNKNOWN
        "Look at the left menu to export the PDF",
        "Turn the left knob",
        "look, I left my keys at home",
        "face it, you were right",
        "look who's up",
        "look what I picked up",
        "look left, it's 90 degrees outside",
        "look right-now",
        # NEON-R11-4 & OPUS-R11-8: reported/negated self-corrections & bare conversational back-channels
        "she told me to look left, no, right",
        "he said not to look left, actually right",
        "I asked him to look left, wait, right",
        "why did he look left, no, right",
        "Right.",
        "Right?",
        "Left!",
        "look left and stop",
    ],
)
def test_r11_anchored_wake_sleep_and_directional_discourse_reject_ambient_speech(
    phrase: str,
) -> None:
    parsed = rocky_brain.parse_voice_intent(phrase)
    assert parsed.intent == rocky_brain.Intent.UNKNOWN, (phrase, parsed)

    awake = rocky_brain.RockyBrain()
    af = awake.handle_command(phrase)
    assert af.intent == rocky_brain.Intent.UNKNOWN.value, (phrase, af)
    assert af.state == rocky_brain.EyeState.THINKING.value, (phrase, af)
    assert af.pan_deg == 0.0 and af.tilt_deg == 0.0, (phrase, af)

    for allow_wake in (False, True):
        sleeper = rocky_brain.RockyBrain(allow_wake_on_command=allow_wake)
        sleeper.handle_command("go to sleep")
        sf = sleeper.handle_command(phrase)
        assert sf.state == rocky_brain.EyeState.SLEEPING.value, (phrase, allow_wake, sf)
        assert sf.sleeping_gated is True, (phrase, allow_wake, sf)
        assert sf.tilt_deg == -20.0 and sf.pan_deg == 0.0, (phrase, allow_wake, sf)


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_angle", "expected_pan", "expected_tilt"),
    [
        # OPUS-R11-3: unified prefix/suffix grammar restores common wake/sleep/center/look commands
        ("hey, wake up", rocky_brain.Intent.WAKE, None, 0.0, 0.0),
        ("ok wake up", rocky_brain.Intent.WAKE, None, 0.0, 0.0),
        ("wake up buddy", rocky_brain.Intent.WAKE, None, 0.0, 0.0),
        ("go back to sleep", rocky_brain.Intent.SLEEP, None, 0.0, -20.0),
        ("okay go to sleep", rocky_brain.Intent.SLEEP, None, 0.0, -20.0),
        ("turn your head left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("look left a bit", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("look center", rocky_brain.Intent.CENTER, None, 0.0, 0.0),
        ("go back to center", rocky_brain.Intent.CENTER, None, 0.0, 0.0),
        ("re-center", rocky_brain.Intent.CENTER, None, 0.0, 0.0),
        ("back to center", rocky_brain.Intent.CENTER, None, 0.0, 0.0),
        # OPUS-R11-7: deleted dead discourse veto restores polite comma-separated look commands
        ("look, please, left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("look, rocky, left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("look, the left side", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        # NEON-R11-4 & CARBON-5: unspaced/spaced em-dash self-corrections, non-dir tails, leave...alone
        ("look left\u2014no, right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        ("look left\u2014wait, right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        ("look left\u2014actually, right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        ("look left\u2014I mean right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        ("rocky, look left\u2014no, right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        ("look left \u2014 wait, 20\u00b0 right", rocky_brain.Intent.LOOK_RIGHT, 20.0, 20.0, 0.0),
        ("look left, no wait, center", rocky_brain.Intent.CENTER, None, 0.0, 0.0),
        ("look left, no wait, go to sleep", rocky_brain.Intent.SLEEP, None, 0.0, -20.0),
        ("look to the left, leave the right alone", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        # OPUS-R11-9: leading-dot decimal angles parse as fractional degrees (not 100x)
        ("look left .75 degrees", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("look up .30 degrees", rocky_brain.Intent.LOOK_UP, 0.30, 0.0, 0.30),
        ("look right .5\u00b0", rocky_brain.Intent.LOOK_RIGHT, 0.5, 0.5, 0.0),
    ],
)
def test_r12_unified_grammar_self_corrections_and_leading_dot_decimals(
    cmd: str,
    expected_intent: Any,
    expected_angle: float | None,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    assert parsed.requested_angle_deg == expected_angle, (cmd, parsed)
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (cmd, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (cmd, frame)


def test_r12_look_center_recovery_non_str_neg_zero_and_redos_timing() -> None:
    import time

    # OPUS-R11-3: "look center" recovers from turned head; "hey, wake up" wakes from sleep
    brain = rocky_brain.RockyBrain()
    brain.handle_command("look left")
    assert brain.pan_deg == -45.0
    centered = brain.handle_command("look center")
    assert centered.pan_deg == 0.0 and centered.state == rocky_brain.EyeState.IDLE.value
    brain.handle_command("go back to sleep")
    assert brain.state == rocky_brain.EyeState.SLEEPING
    woken = brain.handle_command("hey, wake up")
    assert woken.state == rocky_brain.EyeState.IDLE.value

    # OPUS-R11-15: non-str inputs raise TypeError cleanly & cost report never emits "$-0.00"
    for bad_in in (None, 1, 0, b"look left", ["look left"]):
        with pytest.raises(TypeError, match="transcript must be a str"):
            rocky_brain.parse_voice_intent(bad_in)  # type: ignore[arg-type]
    neg_zero_report = rocky_brain._format_cost_report(rocky_brain.compare_cloud_vs_local(-0.0))
    assert "$-0.00" not in neg_zero_report and "-0 turns" not in neg_zero_report

    # OPUS-R11-6 / OPUS-R13-4 / OPUS-R14-2:
    # (1) Oversized transcripts short-circuit quickly in the O(N) guard.
    for adv in (
        "look " + "up down " * 6_250,
        "look" + " " * 50_000 + "left",
        "look " + "\u2014" * 50_000,
        "look left " + "no, " * 12_500 + "right",
    ):
        rocky_brain.parse_voice_intent(adv)  # warmup
        samples_ms: list[float] = []
        for _ in range(5):
            t0 = time.process_time()
            rocky_brain.parse_voice_intent(adv)
            samples_ms.append((time.process_time() - t0) * 1000.0)
        assert min(samples_ms) < 50.0, (min(samples_ms), samples_ms)

    # (2) Admitted long-digit worst cases that ACTUALLY pass _is_oversized_transcript and run
    # every regex in _normalize_text / _resolve_spatial_modifiers / _extract_angle_deg must scale
    # linearly from n=16K to 2n=32K (ratio < 3.0) without catastrophic backtracking.
    def _best_cpu_ms(payload: str) -> float:
        rocky_brain.parse_voice_intent(payload)  # warmup
        best = math.inf
        for _ in range(5):
            t0 = time.process_time()
            rocky_brain.parse_voice_intent(payload)
            best = min(best, (time.process_time() - t0) * 1000.0)
        return best

    admitted_builders = (
        lambda n: "9" * n + " up-left",
        lambda n: "look " + " ".join(["up-left"] * 61) + " " + "9" * n,
        lambda n: "look left " + "+-" * (n // 2) + "9",
        lambda n: "look " + "9" * n + " left",
    )
    for builder in admitted_builders:
        s16 = builder(16_000)
        s32 = builder(32_000)
        assert not rocky_brain._is_oversized_transcript(s16), len(s16)
        assert not rocky_brain._is_oversized_transcript(s32), len(s32)
        t16 = _best_cpu_ms(s16)
        t32 = _best_cpu_ms(s32)
        assert t32 / max(t16, 0.5) < 3.0, (t16, t32)
        assert t32 < 250.0, (t16, t32)


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_angle", "expected_pan", "expected_tilt"),
    [
        # NEON-R12-1 & CARBON-R12-2: leading '.' before digit NEVER stripped (no 100x corruption)
        (".75° left", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("look left — no, .75° right", rocky_brain.Intent.LOOK_RIGHT, 0.75, 0.75, 0.0),
        ("look left, wait, .5 degrees right", rocky_brain.Intent.LOOK_RIGHT, 0.5, 0.5, 0.0),
        ("look left, no wait, .25° right", rocky_brain.Intent.LOOK_RIGHT, 0.25, 0.25, 0.0),
        (".5° right", rocky_brain.Intent.LOOK_RIGHT, 0.5, 0.5, 0.0),
        (".5° up", rocky_brain.Intent.LOOK_UP, 0.5, 0.0, 0.5),
        (".5° down", rocky_brain.Intent.LOOK_DOWN, 0.5, 0.0, -0.5),
        # NEON-R12-1 & CARBON-R12-2: leading '-' before digit or .digit NEVER stripped (rejected)
        ("-30° left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("-15° left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("-.75° left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("look left — wait, -15° right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        ("look left — wait, -.75° right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        # NEON-R12-5 & CARBON-R12-2: hyphenated & spatial commands accept leading-dot decimals
        ("Rocky, look-left .75°", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("Rocky, tilt-up .5°", rocky_brain.Intent.LOOK_UP, 0.5, 0.0, 0.5),
        ("Rocky, turn-right .75°", rocky_brain.Intent.LOOK_RIGHT, 0.75, 0.75, 0.0),
        ("look-left .75°", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("look up-left .75°", rocky_brain.Intent.LOOK_UP, 0.75, 0.0, 0.75),
        ("look top-left .75°", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("look bottom-right .5°", rocky_brain.Intent.LOOK_RIGHT, 0.5, 0.5, 0.0),
        ("wait—look-left .75°", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("all right, look-right .75°", rocky_brain.Intent.LOOK_RIGHT, 0.75, 0.75, 0.0),
    ],
)
def test_r13_leading_dot_negative_angles_and_hyphenated_commands(
    cmd: str,
    expected_intent: Any,
    expected_angle: float | None,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    assert parsed.requested_angle_deg == expected_angle, (cmd, parsed)
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (cmd, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (cmd, frame)


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_angle", "expected_pan", "expected_tilt"),
    [
        # OPUS-R13-5 & CARBON-R13-4: contradictory multi-direction commands resolve to UNKNOWN
        ("look left, right 30 degrees", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look up, right 30 degrees", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look left right 30 degrees", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look right left 50 degrees", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("turn left, right 20", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look left right", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look right left", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look up down", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look down up", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look left left", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look left, right", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look up, left 30 degrees", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look up right 30 degrees", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look left and look right", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look left 20 degrees, right 30 degrees", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        # Controls: explicit self-correction, idiomatic tags, and hyphenated diagonals still pass
        ("look left, no, right 30 degrees", rocky_brain.Intent.LOOK_RIGHT, 30.0, 30.0, 0.0),
        ("look up, right?", rocky_brain.Intent.LOOK_UP, None, 0.0, 25.0),
        ("look up right now", rocky_brain.Intent.LOOK_UP, None, 0.0, 25.0),
        # OPUS-R13-6: leading unattached bare number is ignored (never sets angle), and temporal
        # lead-ins are restricted to directional commands (non-directional stays UNKNOWN).
        ("30 look left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("in 5 minutes center", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        # CARBON-R13-2: leading-comma decimals & negative leading-comma decimals never inflate 100x
        ("look left 0,75°", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("look left ,75°", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("look-left ,75°", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        (",75° left", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("-,75° left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("−,75° left", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("look left -,75°", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("look left — wait, -,75° right", rocky_brain.Intent.LOOK_RIGHT, None, 45.0, 0.0),
        # NEON-R13-7: leading & pre-numeric em/en-dashes act as separators, not unary minus
        ("—30° left", rocky_brain.Intent.LOOK_LEFT, 30.0, -30.0, 0.0),
        ("–30° left", rocky_brain.Intent.LOOK_LEFT, 30.0, -30.0, 0.0),
        ("—.75° left", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("–.75° left", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("look left — no, —.75° right", rocky_brain.Intent.LOOK_RIGHT, 0.75, 0.75, 0.0),
        ("look left—30°", rocky_brain.Intent.LOOK_LEFT, 30.0, -30.0, 0.0),
        ("look left–30°", rocky_brain.Intent.LOOK_LEFT, 30.0, -30.0, 0.0),
        ("look left—.75°", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("look left—,75°", rocky_brain.Intent.LOOK_LEFT, 0.75, -0.75, 0.0),
        ("look left—-30°", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        # Intra-word Unicode dash compound stays neutralized
        ("take a close—up photo", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("take a close–up photo", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
    ],
)
def test_r14_multi_direction_comma_decimals_and_unicode_dash_fixes(
    cmd: str,
    expected_intent: Any,
    expected_angle: float | None,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    assert parsed.requested_angle_deg == expected_angle, (cmd, parsed)
    if expected_intent == rocky_brain.Intent.UNKNOWN:
        assert parsed.confidence == 0.0
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (cmd, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (cmd, frame)


def test_r14_cost_profile_and_dataclasses_coerce_subclasses() -> None:
    # CARBON-R13-5 & NEON-R13-6: CostProfile coerces plain str/float and rejects spoofed mode/rates
    class _LieFloat(float):
        def __lt__(self, other: object) -> bool:
            return False

        def __gt__(self, other: object) -> bool:
            return False

        def __rmul__(self, other: object) -> float:
            return -999_999.0

    class _PoisonFloat(float):
        def __mul__(self, other: object) -> float:
            return float("nan")

        def __rmul__(self, other: object) -> float:
            return float("nan")

    class _EqStr(str):
        def __eq__(self, other: object) -> bool:
            return True

    with pytest.raises(ValueError, match="mode"):
        rocky_brain.CostProfile(
            "x", _EqStr("bad"), _LieFloat(0.01), _LieFloat(1.0), _LieFloat(2.0), _LieFloat(15.0), "n"
        )
    with pytest.raises(ValueError, match="stt_usd_per_min"):
        rocky_brain.CostProfile("x", "cloud", _LieFloat(-1.0), 1.0, 2.0, 15.0, "n")

    cp = rocky_brain.CostProfile(
        _EqStr("custom"),
        _EqStr("cloud"),
        _PoisonFloat(0.006),
        _LieFloat(0.15),
        _LieFloat(0.60),
        _LieFloat(15.0),
        _EqStr("ok"),
    )
    assert type(cp.name) is str and cp.name == "custom"
    assert type(cp.mode) is str and cp.mode == "cloud"
    assert type(cp.notes) is str and cp.notes == "ok"
    assert type(cp.stt_usd_per_min) is float
    assert type(cp.llm_input_usd_per_1m) is float
    assert type(cp.llm_output_usd_per_1m) is float
    assert type(cp.tts_usd_per_1m_chars) is float
    est = rocky_brain.estimate_monthly_cost(10, profile=cp)
    assert est.total_usd > 0.0 and math.isfinite(est.total_usd)
    assert type(est.total_usd) is float and type(est.mode) is str


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_angle", "expected_pan", "expected_tilt"),
    [
        # NEON-R14-3: leading-zero 3-digit EU decimal angles must NEVER inflate 1000x
        # (HeadFrame rounds pan/tilt to 2 decimal places while ParsedIntent keeps exact angle)
        ("look left 0,125°", rocky_brain.Intent.LOOK_LEFT, 0.125, -0.12, 0.0),
        ("look left 0,500°", rocky_brain.Intent.LOOK_LEFT, 0.5, -0.5, 0.0),
        ("look right 0,050°", rocky_brain.Intent.LOOK_RIGHT, 0.05, 0.05, 0.0),
        ("look up 0,125 degrees", rocky_brain.Intent.LOOK_UP, 0.125, 0.0, 0.12),
        ("look left 0,001°", rocky_brain.Intent.LOOK_LEFT, 0.001, 0.0, 0.0),
        ("0,125° left", rocky_brain.Intent.LOOK_LEFT, 0.125, -0.12, 0.0),
        ("look left -0,125°", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        # Controls: true thousands-grouped integers remain thousands-grouped and clamp
        ("look left 1,000 degrees", rocky_brain.Intent.LOOK_LEFT, 1000.0, -60.0, 0.0),
        ("look left 1,000,000 degrees", rocky_brain.Intent.LOOK_LEFT, 1_000_000.0, -60.0, 0.0),
        # CARBON-R14-4 & NEON-R14-7: ANY contradictory directional/spatial target rejects to UNKNOWN
        ("look left at the right monitor", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("pan right toward the left monitor", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look right to the left hand side", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look up at the floor", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look up at the bottom shelf", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look up at the desk", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look down at the ceiling", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look down at the sky", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look down at the top shelf", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look left at the top shelf", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look up at the right monitor", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        ("look left, no wait, look up at the floor", rocky_brain.Intent.UNKNOWN, None, 0.0, 0.0),
        # Agreeing & neutral spatial targets continue to resolve cleanly
        ("look left at the left monitor", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
        ("look up at the ceiling", rocky_brain.Intent.LOOK_UP, None, 0.0, 25.0),
        ("look up at the top shelf", rocky_brain.Intent.LOOK_UP, None, 0.0, 25.0),
        ("look down at the floor", rocky_brain.Intent.LOOK_DOWN, None, 0.0, -20.0),
        ("look down at the bottom shelf", rocky_brain.Intent.LOOK_DOWN, None, 0.0, -20.0),
        ("look left at the monitor", rocky_brain.Intent.LOOK_LEFT, None, -45.0, 0.0),
    ],
)
def test_r15_eu_decimal_angles_and_contradictory_spatial_targets(
    cmd: str,
    expected_intent: Any,
    expected_angle: float | None,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    if expected_angle is None:
        assert parsed.requested_angle_deg is None, (cmd, parsed)
    else:
        assert parsed.requested_angle_deg == pytest.approx(expected_angle, abs=1e-9), (cmd, parsed)
    if expected_intent == rocky_brain.Intent.UNKNOWN:
        assert parsed.confidence == 0.0
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (cmd, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (cmd, frame)


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_pan", "expected_tilt", "expected_reply_part"),
    [
        # CARBON-R15-3: horizontal gaze commands targeting the desk resolve cleanly
        ("look left at the desk", rocky_brain.Intent.LOOK_LEFT, -45.0, 0.0, "(-45 deg)"),
        ("look left at my desk", rocky_brain.Intent.LOOK_LEFT, -45.0, 0.0, "(-45 deg)"),
        ("look right at the desk", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0, "(+45 deg)"),
        ("look right at my desk", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0, "(+45 deg)"),
        ("look left 20 degrees at the desk", rocky_brain.Intent.LOOK_LEFT, -20.0, 0.0, "(-20 deg)"),
        ("look down at the desk", rocky_brain.Intent.LOOK_DOWN, 0.0, -20.0, "(-20 deg)"),
        # Contradictions still return UNKNOWN
        ("look up at the desk", rocky_brain.Intent.UNKNOWN, 0.0, 0.0, "did not catch"),
        ("look left at the right desk", rocky_brain.Intent.UNKNOWN, 0.0, 0.0, "did not catch"),
        ("look up at the floor", rocky_brain.Intent.UNKNOWN, 0.0, 0.0, "did not catch"),
        ("look left at the right monitor", rocky_brain.Intent.UNKNOWN, 0.0, 0.0, "did not catch"),
        # CARBON-R15-3: fractional & tiny negative angles never emit "-0 deg" in spoken_reply
        ("look left 0,125°", rocky_brain.Intent.LOOK_LEFT, -0.12, 0.0, "(-0.12 deg)"),
        ("look down 0.2 degrees", rocky_brain.Intent.LOOK_DOWN, 0.0, -0.2, "(-0.2 deg)"),
        ("look left 0,001°", rocky_brain.Intent.LOOK_LEFT, 0.0, 0.0, "(0 deg)"),
        ("look right 0,050°", rocky_brain.Intent.LOOK_RIGHT, 0.05, 0.0, "(+0.05 deg)"),
        ("look up 0,125 degrees", rocky_brain.Intent.LOOK_UP, 0.0, 0.12, "(+0.12 deg)"),
    ],
)
def test_r16_horizontal_desk_targets_and_spoken_fractional_degrees(
    cmd: str,
    expected_intent: Any,
    expected_pan: float,
    expected_tilt: float,
    expected_reply_part: str,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (cmd, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (cmd, frame)
    assert "-0 deg" not in frame.spoken_reply, (cmd, frame.spoken_reply)
    assert "+0 deg" not in frame.spoken_reply, (cmd, frame.spoken_reply)
    assert expected_reply_part in frame.spoken_reply, (cmd, frame.spoken_reply)


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_pan", "expected_tilt"),
    [
        # CARBON-R16-7: compound desk targets and vocative bare directions with desk targets
        ("look left at my desk monitor", rocky_brain.Intent.LOOK_LEFT, -45.0, 0.0),
        ("look right at my desk screen", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0),
        ("look up at the monitor on my desk", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look up at the shelf above my desk", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("Rocky, left at the desk", rocky_brain.Intent.LOOK_LEFT, -45.0, 0.0),
        ("Rocky, right at my desk monitor", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0),
        ("Rocky, up at the monitor on my desk", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        # Contradictions & non-vocative bare phrases stay UNKNOWN
        ("look up at the desk", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("Rocky, up at the desk", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("Rocky, left at the right monitor", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("look up at the bottom shelf on my desk", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("Right at the desk.", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
    ],
)
def test_r17_compound_desk_phrases_and_ascii_zero_normalization(
    cmd: str,
    expected_intent: Any,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (cmd, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (cmd, frame)


def test_r17_render_ascii_face_never_prints_negative_zero_and_sub_005_speech() -> None:
    # NEON-R16-8: tiny negative pan/tilt rounding to 0.0 renders unsigned 0.0 deg (never -0.0 deg)
    fr_pan = rocky_brain.RockyBrain().handle_command("look left 0.01 degrees")
    ascii_pan = rocky_brain.render_ascii_face(fr_pan)
    assert "pan=0.0 deg" in ascii_pan and "-0.0 deg" not in ascii_pan, ascii_pan

    fr_tilt = rocky_brain.RockyBrain().handle_command("look down 0.01 degrees")
    ascii_tilt = rocky_brain.render_ascii_face(fr_tilt)
    assert "tilt=0.0 deg" in ascii_tilt and "-0.0 deg" not in ascii_tilt, ascii_tilt

    # CARBON-R16-7: sub-0.005 deg moves speak "(0 deg)", never "(-0 deg)" or "(+0 deg)"
    fr_tiny = rocky_brain.RockyBrain().handle_command("look left 0.004 degrees")
    assert fr_tiny.spoken_reply == "Looking left (0 deg).", fr_tiny.spoken_reply
    assert "-0 deg" not in fr_tiny.spoken_reply and "+0 deg" not in fr_tiny.spoken_reply


@pytest.mark.parametrize(
    ("cmd", "expected_intent", "expected_pan", "expected_tilt"),
    [
        # NEON-R17-5: compound desk phrases never misclassify as LOOK_DOWN (-20 deg)
        ("look at my desk monitor", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("look at my desk screen", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("look at the desk shelf", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("look at my desk corner", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("look at my desk side", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("look at my desk", rocky_brain.Intent.LOOK_DOWN, 0.0, -20.0),
        # OPUS-R17-4 K5 mutant kill: elevated desk compounds allow LOOK_UP
        ("look up at the desk monitor", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look up at my desk monitor", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look up at my desk shelf", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("look up at the desk screens", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("rocky, tilt up to the desk shelf", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("Rocky, up at my desk monitor", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        # CARBON-R17-4: desk corner / desk side stay on desk plane (contradict LOOK_UP, never LOOK_DOWN)
        ("look up at my desk corner", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("look up at the desk side", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("Rocky, up at my desk corner", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("look left at my desk corner", rocky_brain.Intent.LOOK_LEFT, -45.0, 0.0),
        ("look right at the desk side", rocky_brain.Intent.LOOK_RIGHT, 45.0, 0.0),
        ("look down at my desk corner", rocky_brain.Intent.LOOK_DOWN, 0.0, -20.0),
        # CARBON-R17-4: bare vocatives with negated contrasts resolve cleanly
        ("Rocky, left, not right", rocky_brain.Intent.LOOK_LEFT, -45.0, 0.0),
        ("Rocky, not right, left", rocky_brain.Intent.LOOK_LEFT, -45.0, 0.0),
        ("Rocky, up, not down", rocky_brain.Intent.LOOK_UP, 0.0, 25.0),
        ("Rocky, please, left, but not right", rocky_brain.Intent.LOOK_LEFT, -45.0, 0.0),
        ("Rocky, left 20, not right 40", rocky_brain.Intent.LOOK_LEFT, -20.0, 0.0),
        ("Rocky, not left", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
        ("Rocky, left, not right, right", rocky_brain.Intent.UNKNOWN, 0.0, 0.0),
    ],
)
def test_r18_desk_compound_primary_guard_vocative_contrasts_and_k5_mutant_kill(
    cmd: str,
    expected_intent: Any,
    expected_pan: float,
    expected_tilt: float,
) -> None:
    parsed = rocky_brain.parse_voice_intent(cmd)
    assert parsed.intent == expected_intent, (cmd, parsed)
    frame = rocky_brain.RockyBrain().handle_command(cmd)
    assert frame.intent == expected_intent.value, (cmd, frame)
    assert frame.pan_deg == pytest.approx(expected_pan, abs=1e-6), (cmd, frame)
    assert frame.tilt_deg == pytest.approx(expected_tilt, abs=1e-6), (cmd, frame)


def test_r18_headframe_direct_construction_normalizes_negative_zero() -> None:
    hf = rocky_brain.HeadFrame(
        "rocky.head.v1", "center", "IDLE", -0.0, -0.0, -0.0, -0.0, -0.0, False, "ok"
    )
    for field_name in ("pan_deg", "tilt_deg", "pupil_x", "pupil_y", "eyelid_openness"):
        val = getattr(hf, field_name)
        assert val == 0.0 and math.copysign(1.0, val) > 0.0, (field_name, val)
    raw_json = hf.to_esp32_json()
    assert "-0.0" not in raw_json, raw_json
    ascii_face = rocky_brain.render_ascii_face(hf)
    assert "lids=0.00" in ascii_face and "-0.00" not in ascii_face, ascii_face

    hf_tiny_neg = rocky_brain.HeadFrame(
        "rocky.head.v1", "center", "IDLE", 0.0, 0.0, 0.0, 0.0, -0.001, False, "ok"
    )
    ascii_tiny = rocky_brain.render_ascii_face(hf_tiny_neg)
    assert "lids=0.00" in ascii_tiny and "-0.00" not in ascii_tiny, ascii_tiny


def test_r22_headframe_rejects_non_bool_flags() -> None:
    # CARBON-R21-9: blink and sleeping_gated must be strict bools (never coerce "false"/"0"/1 to True).
    for bad_flag in ("false", "0", "", 1, 0, None, []):
        with pytest.raises(TypeError, match="blink"):
            rocky_brain.HeadFrame(
                "rocky.head.v1",
                "center",
                "IDLE",
                0.0,
                0.0,
                0.0,
                0.0,
                1.0,
                bad_flag,  # type: ignore[arg-type]
                "ok",
            )
        with pytest.raises(TypeError, match="sleeping_gated"):
            rocky_brain.HeadFrame(
                "rocky.head.v1",
                "center",
                "IDLE",
                0.0,
                0.0,
                0.0,
                0.0,
                1.0,
                False,
                "ok",
                sleeping_gated=bad_flag,  # type: ignore[arg-type]
            )



