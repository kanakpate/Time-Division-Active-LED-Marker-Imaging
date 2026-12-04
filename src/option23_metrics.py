"""Pure Option-23 benchmark metrics (hardware-free, unit-testable).

Publication protocol notes
--------------------------
Pre-motion start rejection
    Logged as an attempt with stage ``pre_motion_start_reject``.  Not counted in
    the positioning success denominator.

Post-motion failure
    Motion or final verification failed after the trial was accepted to start.
    Logged with stage ``post_motion_failure``, counted as unsuccessful in the
    attempt-based denominator, and any retry is a new attempt linked by
    ``linked_prior_attempt_id``.

Completed trial
    Final verified angle is valid.  Signed error is ``wrap_deg(target - final)``.
    ``tolerance_achieved`` is True only when the final measurement is valid and
    ``abs(error) <= tolerance`` (inclusive, default ±0.75°).

Aborted / safety-stopped controller
    ``controller_termination_reason`` retains the trim status
    (e.g. ``opposite_motion_safety_stop``, ``maximum_correction_pulses_reached``).
    If a valid final angle exists, the trial still enters the completed-row
    metrics with ``tolerance_achieved`` derived from that angle; otherwise it is
    a post-motion failure.
"""

from __future__ import annotations

from typing import Any, Dict, Optional


OPTION23_PROTOCOL_VERSION = 5
BENCHMARK_FEEDBACK_TOLERANCE_DEG = 0.75

# Table 4 / Option-25 published selected-repeatability condition.
# Option 21 interactive defaults (55% / 85 ms) intentionally differ.
TABLE4_SELECTED_REPEATABILITY = {
    "joint": "B",
    "direction": "R",
    "pwm": 50,
    "duration_ms": 40,
    "repeats": 10,
    "command": "PRB50,40",
    "note": (
        "Published Table 4 condition from selected_repeatability_20260811_110903.csv. "
        "Option 21 menu defaults are NOT this condition; enter these values explicitly "
        "or accept the Table-4 preset when reproducing."
    ),
}

# Legacy Option-23 matched feed-forward command used in open_vs_feedback_20260810_123915.csv.
LEGACY_OPTION23_FEEDFORWARD = {
    "motor": "B",
    "direction": "R",
    "pwm": 50,
    "duration_ms": 93,
    "note": (
        "Published Option 23 rows used a fixed 93 ms command on both open-loop and "
        "vision-corrected arms for the matched +10° comparison. New protocol-5 runs "
        "still take duration from the loaded pulse model; to reproduce the legacy "
        "experiment, pin the model / command to this 93 ms condition."
    ),
}


def wrap_deg(angle: float) -> float:
    """Wrap an angle in degrees to (-180, 180]."""
    return (float(angle) + 180.0) % 360.0 - 180.0


def option23_finalize_trial_outcome(
    *,
    target_deg: float,
    final_angle: Optional[float],
    final_measurement_valid: bool,
    controller_termination_reason: str,
    tolerance_deg: float = BENCHMARK_FEEDBACK_TOLERANCE_DEG,
) -> Dict[str, Any]:
    """Derive signed final error and inclusive tolerance success from the verified angle."""
    reason = str(controller_termination_reason or "unspecified")
    if (not final_measurement_valid) or final_angle is None:
        return {
            "final_measurement_valid": False,
            "final_error_deg": None,
            "signed_final_error_deg": None,
            "tolerance_achieved": False,
            "controller_termination_reason": reason,
            "denominator_role": "post_motion_failure",
        }

    signed_error = wrap_deg(float(target_deg) - float(final_angle))
    within = abs(signed_error) <= float(tolerance_deg)
    return {
        "final_measurement_valid": True,
        "final_error_deg": float(signed_error),
        "signed_final_error_deg": float(signed_error),
        "tolerance_achieved": bool(within),
        "controller_termination_reason": reason,
        "denominator_role": "completed_trial",
    }


def option23_apply_final_verification_status(
    *,
    method: str,
    controller_termination_reason: str,
    tolerance_achieved: bool,
    final_measurement_valid: bool,
) -> str:
    """Separate controller stop reason from post-trim final-verification outcome."""
    reason = str(controller_termination_reason or "unspecified")
    if method != "vision_corrected":
        return reason
    if not final_measurement_valid:
        return "final_verification_missing"
    if tolerance_achieved:
        return "final_verification_within_tolerance"
    if reason in {
        "corrected_within_tolerance",
        "within_tolerance_after_one_shot",
        "already_within_tolerance",
        "open_loop_no_correction",
    }:
        return "final_verification_outside_tolerance"
    return reason


def option23_pre_pulse_headroom(
    *,
    current_elbow_deg: float,
    commanded_delta_deg: float,
    elbow_min_deg: float,
    elbow_max_deg: float,
    margin_deg: float = 0.0,
) -> Dict[str, Any]:
    """Check that a planned elbow pulse stays inside the saved limit map."""
    predicted = wrap_deg(float(current_elbow_deg) + float(commanded_delta_deg))
    lo = float(elbow_min_deg) + float(margin_deg)
    hi = float(elbow_max_deg) - float(margin_deg)
    # Handle wrap-aware range only for ordinary contiguous limit maps.
    ok = lo <= predicted <= hi if lo <= hi else (predicted >= lo or predicted <= hi)
    return {
        "ok": bool(ok),
        "predicted_elbow_deg": float(predicted),
        "elbow_min_deg": float(elbow_min_deg),
        "elbow_max_deg": float(elbow_max_deg),
        "margin_deg": float(margin_deg),
        "reason": None if ok else "pre_pulse_range_headroom_exceeded",
    }


def option23_post_pulse_joint_monitor(
    *,
    shoulder_before_deg: float,
    shoulder_after_deg: Optional[float],
    elbow_before_deg: float,
    elbow_after_deg: Optional[float],
    max_shoulder_delta_deg: float = 1.5,
) -> Dict[str, Any]:
    """Monitor both joints after a pulse; flag missing captures or large shoulder drift."""
    if shoulder_after_deg is None or elbow_after_deg is None:
        return {
            "ok": False,
            "shoulder_delta_deg": None,
            "elbow_delta_deg": None,
            "reason": "post_pulse_joint_capture_missing",
        }
    shoulder_delta = wrap_deg(float(shoulder_after_deg) - float(shoulder_before_deg))
    elbow_delta = wrap_deg(float(elbow_after_deg) - float(elbow_before_deg))
    ok = abs(shoulder_delta) <= float(max_shoulder_delta_deg)
    return {
        "ok": bool(ok),
        "shoulder_delta_deg": float(shoulder_delta),
        "elbow_delta_deg": float(elbow_delta),
        "reason": None if ok else "post_pulse_shoulder_drift_exceeded",
    }


def option23_configs_match(
    checkpoint: Dict[str, Any],
    *,
    offsets_deg,
    repeats: int,
    tolerance_deg: float,
    max_correction_pulses: int,
    reference_shoulder_raw_deg: float,
    reference_elbow_raw_deg: float,
    abs_tol: float = 1e-6,
) -> Optional[str]:
    """Return an error string if resumed checkpoint config drifts from the pinned plan."""
    try:
        ck_offsets = [float(v) for v in checkpoint["offsets_deg"]]
        plan_offsets = [float(v) for v in offsets_deg]
        if len(ck_offsets) != len(plan_offsets) or any(
            abs(a - b) > abs_tol for a, b in zip(ck_offsets, plan_offsets)
        ):
            return "offsets_deg mismatch vs pinned plan"
        if int(checkpoint["repeats_per_target_per_method"]) != int(repeats):
            return "repeats_per_target_per_method mismatch vs pinned plan"
        if "benchmark_feedback_tolerance_deg" in checkpoint:
            if abs(float(checkpoint["benchmark_feedback_tolerance_deg"]) - float(tolerance_deg)) > abs_tol:
                return "benchmark_feedback_tolerance_deg mismatch vs pinned plan"
        if "maximum_correction_pulses" in checkpoint:
            if int(checkpoint["maximum_correction_pulses"]) != int(max_correction_pulses):
                return "maximum_correction_pulses mismatch vs pinned plan"
        if abs(float(checkpoint["reference_shoulder_raw_deg"]) - float(reference_shoulder_raw_deg)) > 0.05:
            return "reference_shoulder_raw_deg mismatch vs midpoint"
        if abs(float(checkpoint["reference_elbow_raw_deg"]) - float(reference_elbow_raw_deg)) > 0.05:
            return "reference_elbow_raw_deg mismatch vs midpoint"
    except (KeyError, TypeError, ValueError) as exc:
        return f"invalid checkpoint config: {exc}"
    return None


def option23_success_rate(attempt_rows) -> Dict[str, Any]:
    """Attempt-based success rate with documented denominators."""
    completed = [r for r in attempt_rows if str(r.get("stage")) == "completed_trial"]
    post_fail = [r for r in attempt_rows if str(r.get("stage")) == "post_motion_failure"]
    start_reject = [r for r in attempt_rows if str(r.get("stage")) == "pre_motion_start_reject"]
    successes = [
        r for r in completed
        if str(r.get("tolerance_achieved", "")).strip().lower() in {"true", "1"}
    ]
    positioning_denom = len(completed) + len(post_fail)
    return {
        "completed_trials": len(completed),
        "post_motion_failures": len(post_fail),
        "pre_motion_start_rejects": len(start_reject),
        "tolerance_successes": len(successes),
        "positioning_denominator": positioning_denom,
        "tolerance_success_rate": (
            None if positioning_denom == 0 else float(len(successes) / positioning_denom)
        ),
        "note": (
            "Positioning denominator = completed_trial + post_motion_failure. "
            "pre_motion_start_reject is excluded."
        ),
    }
