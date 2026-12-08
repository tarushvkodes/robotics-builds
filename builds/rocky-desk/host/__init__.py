"""Host-side voice intent router, eye simulator, and cost estimator for Rocky."""

from .rocky_brain import (
    PAN_MAX_DEG,
    PAN_MIN_DEG,
    TILT_MAX_DEG,
    TILT_MIN_DEG,
    CostProfile,
    EyeState,
    HeadFrame,
    Intent,
    MonthlyCostEstimate,
    RockyBrain,
    compare_cloud_vs_local,
    estimate_monthly_cost,
    parse_voice_intent,
    render_ascii_face,
)

__all__ = [
    "PAN_MAX_DEG",
    "PAN_MIN_DEG",
    "TILT_MAX_DEG",
    "TILT_MIN_DEG",
    "CostProfile",
    "EyeState",
    "HeadFrame",
    "Intent",
    "MonthlyCostEstimate",
    "RockyBrain",
    "compare_cloud_vs_local",
    "estimate_monthly_cost",
    "parse_voice_intent",
    "render_ascii_face",
]
