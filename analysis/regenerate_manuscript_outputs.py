#!/usr/bin/env python3
"""Hardware-free regeneration of manuscript Tables 2–5 and Fig. 4 from immutable logs.

Usage (from repository root):
    python analysis/regenerate_manuscript_outputs.py

Outputs are written under analysis/regenerated/.
Never invents experimental rows; missing sources are flagged.
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
import os
import statistics
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
# Prefer GitHub layout `data/`; fall back to local paper-package `Results/`.
RESULTS = REPO / "data" if (REPO / "data").is_dir() else REPO / "Results"
OUT = Path(__file__).resolve().parent / "regenerated"
TOLERANCE_DEG = 0.75


def data_path(*parts: str) -> Path:
    """Resolve Option folders under data/ or Results/, with/without spaces in names."""
    candidates = [RESULTS.joinpath(*parts)]
    # GitHub mirror uses Option23/Option25; local package used "Option 23"/"Option 25".
    mapped = []
    for p in parts:
        if p == "Option23":
            mapped.append("Option 23")
        elif p == "Option25":
            mapped.append("Option 25")
        elif p == "Option 23":
            mapped.append("Option23")
        elif p == "Option 25":
            mapped.append("Option25")
        elif p == "midpoint":
            mapped.append("mid point")
        elif p == "mid point":
            mapped.append("midpoint")
        else:
            mapped.append(p)
    if mapped != list(parts):
        candidates.append(RESULTS.joinpath(*mapped))
    for alt_root in (REPO / "data", REPO / "Results"):
        if alt_root == RESULTS:
            continue
        candidates.append(alt_root.joinpath(*parts))
        candidates.append(alt_root.joinpath(*mapped))
    for c in candidates:
        if c.exists():
            return c
    return candidates[0]


def sha256_file(path: Path) -> str | None:
    if not path.is_file():
        return None
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def load_csv(path: Path) -> list[dict]:
    with open(path, newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def fnum(row, key, default=None):
    raw = row.get(key, "")
    if raw is None or str(raw).strip() == "":
        return default
    return float(raw)


def truthy(value) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes", "y"}


def mean(xs):
    return float(statistics.fmean(xs)) if xs else None


def rmse(xs):
    return math.sqrt(mean([x * x for x in xs])) if xs else None


def sample_sd(xs):
    return float(statistics.stdev(xs)) if len(xs) >= 2 else None


def wilson_interval(successes: int, n: int, z: float = 1.96):
    if n <= 0:
        return None, None
    p = successes / n
    denom = 1.0 + z * z / n
    centre = (p + z * z / (2 * n)) / denom
    half = (z / denom) * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return max(0.0, centre - half), min(1.0, centre + half)


def bootstrap_mean_ci(values, n_boot=5000, alpha=0.05, seed=23):
    if not values:
        return None, None, None
    import random

    rng = random.Random(seed)
    means = []
    n = len(values)
    for _ in range(n_boot):
        sample = [values[rng.randrange(n)] for _ in range(n)]
        means.append(sum(sample) / n)
    means.sort()
    lo = means[int((alpha / 2) * n_boot)]
    hi = means[int((1 - alpha / 2) * n_boot) - 1]
    return mean(values), lo, hi


def paired_mean_diff_ci(open_abs, vision_abs, n_boot=5000, alpha=0.05, seed=23):
    diffs = [o - v for o, v in zip(open_abs, vision_abs)]
    m, lo, hi = bootstrap_mean_ci(diffs, n_boot=n_boot, alpha=alpha, seed=seed)
    return {
        "mean_paired_reduction_deg": m,
        "bootstrap_95ci_low": lo,
        "bootstrap_95ci_high": hi,
        "n_pairs": len(diffs),
        "method": f"percentile bootstrap of paired (open-vision) absolute-error differences, n_boot={n_boot}, seed={seed}",
    }


def write_csv(path: Path, rows: list[dict], fieldnames=None):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows and fieldnames is None:
        fieldnames = []
    if fieldnames is None:
        fieldnames = list(rows[0].keys())
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)


def write_markdown_table(path: Path, title: str, headers, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [f"# {title}", "", "| " + " | ".join(headers) + " |", "| " + " | ".join(["---"] * len(headers)) + " |"]
    for row in rows:
        lines.append("| " + " | ".join(str(c) for c in row) + " |")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def table2_stationary():
    csv_path = data_path("Option11", "static_repeatability_20260806_122156.csv")
    json_path = data_path("Option11", "static_repeatability_20260806_122156.json")
    source = {
        "csv": str(csv_path.relative_to(REPO)).replace("\\", "/"),
        "json": str(json_path.relative_to(REPO)).replace("\\", "/"),
        "sha256_csv": sha256_file(csv_path),
        "sha256_json": sha256_file(json_path),
    }
    if not csv_path.is_file():
        return {"missing": True, "source": source}

    rows = load_csv(csv_path)
    meta = {}
    if json_path.is_file():
        meta = json.loads(json_path.read_text(encoding="utf-8"))

    accepted = []
    rejected = []
    reject_reasons = defaultdict(int)
    for r in rows:
        if truthy(r.get("accepted", r.get("valid", True))):
            accepted.append(r)
        else:
            rejected.append(r)
            reject_reasons[str(r.get("reason") or "unspecified")] += 1

    def col(name_candidates):
        for name in name_candidates:
            vals = [fnum(r, name) for r in accepted if fnum(r, name) is not None]
            if vals:
                return name, vals
        return None, []

    shoulder_key, shoulder = col(["shoulder_deg", "shoulder_angle_deg", "S_deg", "shoulder"])
    elbow_key, elbow = col(["elbow_deg", "elbow_angle_deg", "E_deg", "elbow"])
    upper_key, upper = col(["upper_px", "upper_length_px", "link_upper_px"])
    fore_key, fore = col(["forearm_px", "fore_px", "fore_length_px", "link_fore_px"])

    n_requested = int(meta.get("requested_n", meta.get("n_requested", len(rows))) or len(rows))
    n_accepted = len(accepted)
    elbow_sd = sample_sd(elbow)
    shoulder_sd = sample_sd(shoulder)
    result = {
        "table": 2,
        "title": "Stationary vision-measurement repeatability",
        "units": {"angles": "deg", "link_lengths": "px"},
        "source": source,
        "n_requested": n_requested,
        "n_accepted": n_accepted,
        "n_rejected": len(rejected),
        "rejection_breakdown": dict(reject_reasons) if reject_reasons else "no rejected reasons recorded",
        "columns_used": {
            "shoulder": shoulder_key,
            "elbow": elbow_key,
            "upper": upper_key,
            "fore": fore_key,
        },
        "accepted_shoulder_mean_deg": mean(shoulder),
        "accepted_shoulder_sd_deg": shoulder_sd,
        "accepted_elbow_mean_deg": mean(elbow),
        "accepted_elbow_sd_deg": elbow_sd,
        "accepted_upper_mean_px": mean(upper),
        "accepted_upper_sd_px": sample_sd(upper),
        "accepted_fore_mean_px": mean(fore),
        "accepted_fore_sd_px": sample_sd(fore),
        "json_sidecar": {
            "requested_n": meta.get("requested_n"),
            "accepted_n": meta.get("accepted_n"),
            "shoulder_sd_deg": meta.get("shoulder_sd_deg"),
            "elbow_sd_deg": meta.get("elbow_sd_deg"),
            "upper_sd_px": meta.get("upper_sd_px"),
            "forearm_sd_px": meta.get("forearm_sd_px"),
        },
        "manuscript_reported": {
            "accepted_n": 44,
            "elbow_sd_deg": 0.167,
            "shoulder_sd_deg": 0.133,
        },
        "reconciliation": {
            "verdict": (
                "Immutable Option 11 CSV/JSON give 48/50 accepted with elbow SD=0.220° and "
                "shoulder SD=0.178°. The manuscript text (44/50, elbow 0.167°, shoulder 0.133°) "
                "does not match this source file. Prefer the CSV/JSON values for any revision, or "
                "locate a different immutable log if the manuscript reflects a later filter pass "
                "not present in this repository."
            )
        },
        "notes": (
            "Report accepted-sample SD alongside all requested attempts and rejection breakdown. "
            "Tolerance basis comments that still cite 0.22° match this CSV; comments/manuscript "
            "citing 0.167° need an alternate source or correction."
        ),
    }

    md_rows = [
        ["Requested measurements", result["n_requested"]],
        ["Accepted measurements", result["n_accepted"]],
        ["Rejected measurements", result["n_rejected"]],
        ["Shoulder SD (deg)", f"{result['accepted_shoulder_sd_deg']:.6f}"],
        ["Elbow SD (deg)", f"{result['accepted_elbow_sd_deg']:.6f}"],
        ["Upper-link SD (px)", f"{result['accepted_upper_sd_px']:.6f}"],
        ["Forearm-link SD (px)", f"{result['accepted_fore_sd_px']:.6f}"],
        ["Manuscript elbow SD (deg)", "0.167 (DOES NOT MATCH SOURCE)"],
    ]
    write_markdown_table(OUT / "table2_stationary.md", "Table 2 (regenerated)", ["Quantity", "Value"], md_rows)
    return result


def table3_pulse_calibration():
    path = data_path("Option16", "elbow_pulse_model.json")
    source = {"json": str(path.relative_to(REPO)).replace("\\", "/"), "sha256": sha256_file(path)}
    if not path.is_file():
        return {"missing": True, "source": source}
    model = json.loads(path.read_text(encoding="utf-8"))
    rows = []
    for label in ("up", "down"):
        branch = model[label]
        for sample in branch.get("valid_samples", []):
            rows.append({
                "direction_label": label,
                "physical_direction": branch["direction"],
                "pwm": branch["speed"],
                "duration_ms": sample["duration_ms"],
                "delta_deg": sample["delta_deg"],
                "shoulder_delta_deg": sample["shoulder_delta_deg"],
                "deg_per_ms": sample["deg_per_ms"],
            })
    write_csv(OUT / "table3_pulse_calibration_rows.csv", rows)
    summary = {
        "table": 3,
        "title": "Bidirectional elbow pulse-response calibration",
        "source": source,
        "pwm_percent": model["up"]["speed"],
        "up": {
            "direction": model["up"]["direction"],
            "n_valid": model["up"]["valid_sample_count"],
            "gain_deg_per_ms": model["up"]["deg_per_ms"],
            "sign_consistency": model["up"]["sign_consistency"],
        },
        "down": {
            "direction": model["down"]["direction"],
            "n_valid": model["down"]["valid_sample_count"],
            "gain_deg_per_ms": model["down"]["deg_per_ms"],
            "sign_consistency": model["down"]["sign_consistency"],
        },
        "units": {"gain": "deg/ms", "delta": "deg", "duration": "ms"},
    }
    write_markdown_table(
        OUT / "table3_pulse_calibration.md",
        "Table 3 (regenerated)",
        ["Branch", "Physical dir", "N valid", "Gain (deg/ms)", "Sign consistency"],
        [
            ["up", summary["up"]["direction"], summary["up"]["n_valid"], f"{summary['up']['gain_deg_per_ms']:.6f}", summary["up"]["sign_consistency"]],
            ["down", summary["down"]["direction"], summary["down"]["n_valid"], f"{summary['down']['gain_deg_per_ms']:.6f}", summary["down"]["sign_consistency"]],
        ],
    )
    return summary


def table4_fixed_pulse():
    path = data_path("Option25", "selected_repeatability_20260811_110903.csv")
    source = {
        "csv": str(path.relative_to(REPO)).replace("\\", "/"),
        "sha256": sha256_file(path),
        "declared_command": "PRB50,40",
        "declared_condition": "motor B, direction R, PWM 50%, 40 ms, 10 repeats",
    }
    if not path.is_file():
        return {"missing": True, "source": source}

    rows = load_csv(path)
    valid = [r for r in rows if truthy(r.get("valid", True))]
    joint = [fnum(r, "joint_displacement_deg") for r in valid]
    cross = [fnum(r, "cross_joint_displacement_deg") for r in valid]
    commands = sorted({r.get("command", "") for r in valid})

    joint_abs = [abs(v) for v in joint]
    cross_abs = [abs(v) for v in cross]
    # Resolve manuscript conflict: rows max |cross| vs text 0.510°.
    max_cross = max(cross_abs) if cross_abs else None
    max_cross_signed_at_absmax = None
    if cross:
        max_cross_signed_at_absmax = max(cross, key=lambda v: abs(v))

    # The text value 0.510° matches abs(cross) of trial 7 exactly.
    trial7_cross = fnum(valid[6], "cross_joint_displacement_deg") if len(valid) >= 7 else None

    summary = {
        "table": 4,
        "title": "Fixed-pulse open-loop repeatability of PRB50,40",
        "source": source,
        "n_rows": len(rows),
        "n_valid": len(valid),
        "commands_observed": commands,
        "command_matches_declared": commands == ["PRB50,40"],
        "elbow_displacement_deg": {
            "mean": mean(joint),
            "sd": sample_sd(joint),
            "min": min(joint) if joint else None,
            "max": max(joint) if joint else None,
            "cv_percent": (100.0 * sample_sd(joint) / abs(mean(joint))) if joint and mean(joint) else None,
            "mae_abs": mean(joint_abs),
        },
        "shoulder_cross_displacement_deg": {
            "mean": mean(cross),
            "sd": sample_sd(cross),
            "min": min(cross) if cross else None,
            "max": max(cross) if cross else None,
            "max_abs": max_cross,
            "value_at_max_abs": max_cross_signed_at_absmax,
            "trial7_signed": trial7_cross,
            "trial7_abs": abs(trial7_cross) if trial7_cross is not None else None,
        },
        "reconciliation": {
            "manuscript_text_max_abs_shoulder_deg": 0.510,
            "manuscript_table_row_shows": 0.746,
            "from_csv_max_abs_cross_joint_deg": max_cross,
            "from_csv_max_signed_cross_joint_deg": max(cross) if cross else None,
            "from_csv_min_signed_cross_joint_deg": min(cross) if cross else None,
            "verdict": (
                "Use max abs(cross_joint_displacement_deg)=0.746° as the correct maximum absolute "
                "shoulder displacement from the immutable CSV. The results-text value 0.510° equals "
                "abs(trial 7 cross_joint)=0.510045975° and is not the maximum across the ten trials. "
                "Manuscript text should be corrected to 0.746° (or equivalently report the signed range "
                f"[{min(cross):+.3f}, {max(cross):+.3f}]°)."
            ),
        },
        "units": "deg",
    }

    detail_rows = []
    for r in valid:
        detail_rows.append([
            r["repeat"],
            r["command"],
            f"{fnum(r, 'joint_displacement_deg'):.6f}",
            f"{fnum(r, 'cross_joint_displacement_deg'):.6f}",
        ])
    write_markdown_table(
        OUT / "table4_fixed_pulse.md",
        "Table 4 (regenerated)",
        ["Repeat", "Command", "Elbow Δ (deg)", "Shoulder cross Δ (deg)"],
        detail_rows,
    )
    write_csv(OUT / "table4_fixed_pulse_rows.csv", valid)
    return summary


def table5_matched_benchmark():
    path = data_path("Option23", "open_vs_feedback_20260810_123915.csv")
    source = {
        "csv": str(path.relative_to(REPO)).replace("\\", "/"),
        "sha256": sha256_file(path),
        "declared_target": "+10° relative to saved mechanical mid-point / reference",
        "declared_feedforward": "PRB50,93",
    }
    if not path.is_file():
        return {"missing": True, "source": source}

    rows = load_csv(path)
    missing_endpoint = [
        r for r in rows
        if r.get("final_deg", "").strip() == "" or r.get("final_error_deg", "").strip() == ""
    ]

    by_rep = defaultdict(dict)
    for r in rows:
        by_rep[int(float(r["repeat"]))][r["method"]] = r

    panel_a = []
    open_abs = []
    vision_abs = []
    open_times = []
    vision_times = []
    vision_pulses = []
    open_success = 0
    vision_success = 0
    pair_improved = 0
    pair_orders = []
    ff_commands = set()

    for rep in sorted(by_rep):
        block = by_rep[rep]
        if "open_loop" not in block or "vision_corrected" not in block:
            continue
        o = block["open_loop"]
        v = block["vision_corrected"]
        o_err = abs(fnum(o, "final_error_deg"))
        v_err = abs(fnum(v, "final_error_deg"))
        o_ok = truthy(o.get("tolerance_achieved"))
        v_ok = truthy(v.get("tolerance_achieved"))
        # Recompute inclusive tolerance from full-precision final_error for audit.
        o_ok_re = abs(fnum(o, "final_error_deg")) <= TOLERANCE_DEG
        v_ok_re = abs(fnum(v, "final_error_deg")) <= TOLERANCE_DEG
        open_abs.append(o_err)
        vision_abs.append(v_err)
        open_times.append(fnum(o, "settling_time_s"))
        vision_times.append(fnum(v, "settling_time_s"))
        vision_pulses.append(int(float(v.get("correction_pulse_count", 0) or 0)))
        open_success += int(o_ok_re)
        vision_success += int(v_ok_re)
        if v_err < o_err:
            pair_improved += 1
        pair_orders.append(o.get("pair_order") or v.get("pair_order"))
        ff_commands.add(
            f"P{o.get('ff_direction')}{ 'B' }{o.get('ff_pwm')},{o.get('ff_duration_ms')}"
        )
        ff_commands.add(
            f"P{v.get('ff_direction')}B{v.get('ff_pwm')},{v.get('ff_duration_ms')}"
        )

        # Detect intermediate-pass / final-fail using pulse trace last error vs final_error.
        intermediate_note = ""
        trace_raw = v.get("correction_pulses_json") or "[]"
        try:
            trace = json.loads(trace_raw)
        except json.JSONDecodeError:
            trace = []
        if trace:
            last = trace[-1]
            last_err = last.get("error_after_deg")
            if last_err is not None and abs(float(last_err)) <= TOLERANCE_DEG and not v_ok_re:
                intermediate_note = "intermediate_within_tol_final_outside"
            elif last.get("result") == "within_tolerance" and not v_ok_re:
                intermediate_note = "trim_reported_within_tol_final_outside"

        actual_start = fnum(v, "start_deg")
        actual_disp = None
        if actual_start is not None and fnum(v, "final_deg") is not None:
            # Displacement relative to this trial's accepted start, wrapped.
            d = fnum(v, "final_deg") - actual_start
            actual_disp = (d + 180.0) % 360.0 - 180.0

        panel_a.append({
            "trial": rep,
            "pair_order": o.get("pair_order"),
            "open_final_error_deg": fnum(o, "final_error_deg"),
            "open_abs_error_deg": o_err,
            "open_tolerance_csv": o_ok,
            "open_tolerance_recomputed": o_ok_re,
            "vision_final_error_deg": fnum(v, "final_error_deg"),
            "vision_abs_error_deg": v_err,
            "vision_tolerance_csv": v_ok,
            "vision_tolerance_recomputed": v_ok_re,
            "vision_correction_pulses": int(float(v.get("correction_pulse_count", 0) or 0)),
            "vision_controller_status": v.get("correction_status"),
            "open_command_to_final_s": fnum(o, "settling_time_s"),
            "vision_command_to_final_s": fnum(v, "settling_time_s"),
            "vision_feedback_duration_s": fnum(v, "feedback_duration_s"),
            "paired_abs_reduction_deg": o_err - v_err,
            "actual_start_elbow_deg_vision": actual_start,
            "actual_displacement_deg_vision": actual_disp,
            "target_deg": fnum(v, "target_deg"),
            "offset_deg": fnum(v, "offset_deg"),
            "intermediate_vs_final_note": intermediate_note,
            "ff_command": f"P{v.get('ff_direction')}B{v.get('ff_pwm')},{v.get('ff_duration_ms')}",
        })

    n = len(panel_a)
    open_mae = mean(open_abs)
    vision_mae = mean(vision_abs)
    open_rmse = rmse(open_abs)
    vision_rmse = rmse(vision_abs)
    mae_reduction = None if not open_mae else 100.0 * (open_mae - vision_mae) / open_mae
    paired = paired_mean_diff_ci(open_abs, vision_abs)
    _, vision_mae_lo, vision_mae_hi = bootstrap_mean_ci(vision_abs)
    _, open_mae_lo, open_mae_hi = bootstrap_mean_ci(open_abs)
    vision_sr_lo, vision_sr_hi = wilson_interval(vision_success, n)
    open_sr_lo, open_sr_hi = wilson_interval(open_success, n)

    # Rounding audit for 0.4334 vs 0.434
    vision_mae_4 = round(vision_mae, 4) if vision_mae is not None else None
    vision_mae_3 = round(vision_mae, 3) if vision_mae is not None else None

    timing_note = {
        "csv_field": "settling_time_s",
        "recommended_name": "command_to_final_measurement_elapsed_s",
        "semantics_confirmed": (
            "In Option 23 code, settling_time_s = perf_counter() from issuance of the initial "
            "feed-forward command until after final verification capture and circular-metric "
            "computation immediately before the CSV row is assembled. It therefore includes host "
            "image processing, correction-loop work, and optional endpoint calculations — not "
            "motor-on time alone."
        ),
        "available_separate_fields_in_csv": [
            "ff_duration_ms (commanded initial pulse width)",
            "feedback_duration_s (vision trim loop duration only)",
            "settling_time_s (end-to-end command-to-final-measurement)",
        ],
        "not_separately_instrumented_in_this_log": [
            "deliberate post-pulse wait alone",
            "capture/validation alone",
            "ESP32 LED/motor actuation wall time separate from host processing",
        ],
        "open_mean_s": mean(open_times),
        "vision_mean_s": mean(vision_times),
        "mean_increase_s": (mean(vision_times) - mean(open_times)) if open_times and vision_times else None,
    }

    panel_b = {
        "n_matched_pairs": n,
        "denominator_definition": (
            "Success rate = count(abs(final_error_deg) <= 0.75°) / n matched completed pairs "
            "present in the immutable CSV. No post-motion failures are present in this historical "
            "file; all 20 method rows have final endpoints."
        ),
        "open_loop": {
            "mae_deg": open_mae,
            "mae_bootstrap_95ci": [open_mae_lo, open_mae_hi],
            "rmse_deg": open_rmse,
            "max_abs_error_deg": max(open_abs) if open_abs else None,
            "within_tolerance_n": open_success,
            "within_tolerance_rate": open_success / n if n else None,
            "within_tolerance_wilson_95ci": [open_sr_lo, open_sr_hi],
            "mean_command_to_final_measurement_s": mean(open_times),
        },
        "vision_corrected": {
            "mae_deg": vision_mae,
            "mae_rounded_3dp": vision_mae_3,
            "mae_rounded_4dp": vision_mae_4,
            "mae_bootstrap_95ci": [vision_mae_lo, vision_mae_hi],
            "rmse_deg": vision_rmse,
            "max_abs_error_deg": max(vision_abs) if vision_abs else None,
            "within_tolerance_n": vision_success,
            "within_tolerance_rate": vision_success / n if n else None,
            "within_tolerance_wilson_95ci": [vision_sr_lo, vision_sr_hi],
            "mean_correction_pulses": mean(vision_pulses),
            "mean_command_to_final_measurement_s": mean(vision_times),
        },
        "mae_reduction_percent": mae_reduction,
        "paired_effect": paired,
        "pairs_with_vision_abs_error_smaller": pair_improved,
        "exact_sign_test_note": (
            "With N=10 and all pairs improved on absolute error, an exact sign test is "
            "exploratory only for this pilot and is not presented as confirmatory inference."
        ),
        "rounding_reconciliation": {
            "manuscript_text_corrected_mae": 0.434,
            "manuscript_table_abs_error_mean_printed": 0.4334,
            "full_precision_mae_deg": vision_mae,
            "rounded_3dp": vision_mae_3,
            "rounded_4dp": vision_mae_4,
            "verdict": (
                f"Full-precision vision MAE = {vision_mae:.10f}°. "
                f"Rounded to 4 d.p. = {vision_mae_4}°; rounded to 3 d.p. = {vision_mae_3}°. "
                "The manuscript text value 0.434° is justified by ordinary 3-decimal rounding of "
                "0.433504…. The printed table value 0.4334° is a slightly inconsistent 4-digit "
                "display (true 4 d.p. is 0.4335°). Prefer 0.4335° (4 d.p.) or 0.434° (3 d.p.)."
            ),
        },
        "feedforward_commands_observed": sorted(ff_commands),
        "pair_orders_observed": sorted(set(pair_orders)),
        "declared_vs_actual": {
            "offset_deg_all_10": all(abs(fnum(r, "offset_deg") - 10.0) < 1e-9 for r in rows),
            "ff_all_PRB50_93": ff_commands == {"PRB50,93"},
            "missing_endpoint_rows": len(missing_endpoint),
        },
        "timing": timing_note,
        "geometry_claim_binding": (
            "Optical angles in this CSV are camera-plane self-referenced measurements under the "
            "fixed-view setup used for the run. Plane-mm fields are FALSE throughout, so claims "
            "remain image-plane / relative-angle claims, not metrically calibrated camera-to-world angles."
        ),
        "host_vs_esp32": (
            "Host PC performs image processing and control decisions; ESP32 performs LED TDM and "
            "motor pulse actuation. This log does not split those latencies into separate columns."
        ),
        "manuscript_checklist": {
            "hundred_elbow_target_table_entry": (
                "Manuscript table text '100 elbow target; 10 matched...' appears to be a corrupted "
                "/ OCR-like phrasing of '+10° elbow target'. Regenerated summary uses offset_deg=10 "
                "from the CSV."
            ),
            "repository_url": "not present as a verified field in the immutable result CSVs; check the rendered Word/PDF manually",
            "figure_4": "regenerated SVG/CSV written beside this summary",
        },
    }

    write_csv(OUT / "table5_panel_a_trials.csv", panel_a)
    write_markdown_table(
        OUT / "table5_panel_a.md",
        "Table 5a (regenerated) — trial-wise matched results",
        [
            "Trial", "Order", "Open |err|", "Vision |err|", "Vision pulses",
            "Open t_cmd→final (s)", "Vision t_cmd→final (s)", "Note",
        ],
        [
            [
                r["trial"], r["pair_order"],
                f"{r['open_abs_error_deg']:.4f}", f"{r['vision_abs_error_deg']:.4f}",
                r["vision_correction_pulses"],
                f"{r['open_command_to_final_s']:.3f}", f"{r['vision_command_to_final_s']:.3f}",
                r["intermediate_vs_final_note"] or "",
            ]
            for r in panel_a
        ],
    )
    write_markdown_table(
        OUT / "table5_panel_b.md",
        "Table 5b (regenerated) — aggregate summary",
        ["Metric", "Open-loop", "Vision-corrected"],
        [
            ["N matched pairs", n, n],
            ["MAE (deg)", f"{open_mae:.6f}", f"{vision_mae:.6f}"],
            ["RMSE (deg)", f"{open_rmse:.6f}", f"{vision_rmse:.6f}"],
            ["Within ±0.75°", f"{open_success}/{n}", f"{vision_success}/{n}"],
            ["Wilson 95% CI success", f"[{open_sr_lo:.3f}, {open_sr_hi:.3f}]", f"[{vision_sr_lo:.3f}, {vision_sr_hi:.3f}]"],
            ["Mean cmd→final (s)", f"{mean(open_times):.3f}", f"{mean(vision_times):.3f}"],
            ["Mean correction pulses", "0", f"{mean(vision_pulses):.2f}"],
            ["MAE reduction", "—", f"{mae_reduction:.2f}%"],
            ["Mean paired |err| reduction (deg)", "—", f"{paired['mean_paired_reduction_deg']:.6f}"],
            ["Paired reduction 95% CI", "—", f"[{paired['bootstrap_95ci_low']:.6f}, {paired['bootstrap_95ci_high']:.6f}]"],
        ],
    )

    # Figure 4 data + simple SVG
    fig_rows = [{"trial": r["trial"], "open_abs_error_deg": r["open_abs_error_deg"], "vision_abs_error_deg": r["vision_abs_error_deg"]} for r in panel_a]
    write_csv(OUT / "figure4_trial_abs_errors.csv", fig_rows)
    _write_figure4_svg(OUT / "figure4_trial_abs_errors.svg", fig_rows)

    return {
        "table": 5,
        "title": "Matched open-loop vs vision-corrected positioning",
        "source": source,
        "panel_a_trials": panel_a,
        "panel_b": panel_b,
        "missing_endpoint_rows": missing_endpoint,
    }


def _write_figure4_svg(path: Path, rows):
    width, height = 720, 420
    pad_l, pad_r, pad_t, pad_b = 60, 20, 30, 50
    plot_w = width - pad_l - pad_r
    plot_h = height - pad_t - pad_b
    ymax = max(0.75, max(max(r["open_abs_error_deg"], r["vision_abs_error_deg"]) for r in rows) * 1.1)
    n = len(rows)

    def x_at(i):
        return pad_l + (i + 0.5) * plot_w / n

    def y_at(v):
        return pad_t + plot_h * (1.0 - v / ymax)

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<text x="{width/2}" y="20" text-anchor="middle" font-size="14" font-family="Segoe UI, Arial">Figure 4 (regenerated): matched absolute errors</text>',
        f'<line x1="{pad_l}" y1="{pad_t}" x2="{pad_l}" y2="{pad_t+plot_h}" stroke="#333"/>',
        f'<line x1="{pad_l}" y1="{pad_t+plot_h}" x2="{pad_l+plot_w}" y2="{pad_t+plot_h}" stroke="#333"/>',
        f'<line x1="{pad_l}" y1="{y_at(0.75)}" x2="{pad_l+plot_w}" y2="{y_at(0.75)}" stroke="#c00" stroke-dasharray="6,4"/>',
        f'<text x="{pad_l+plot_w-4}" y="{y_at(0.75)-4}" text-anchor="end" font-size="11" fill="#c00" font-family="Segoe UI, Arial">±0.75°</text>',
    ]
    bar_w = plot_w / n * 0.35
    for i, r in enumerate(rows):
        x = x_at(i)
        yo = y_at(r["open_abs_error_deg"])
        yv = y_at(r["vision_abs_error_deg"])
        parts.append(
            f'<rect x="{x-bar_w-2}" y="{yo}" width="{bar_w}" height="{pad_t+plot_h-yo}" fill="#4C78A8"/>'
        )
        parts.append(
            f'<rect x="{x+2}" y="{yv}" width="{bar_w}" height="{pad_t+plot_h-yv}" fill="#F58518"/>'
        )
        parts.append(
            f'<text x="{x}" y="{pad_t+plot_h+18}" text-anchor="middle" font-size="11" font-family="Segoe UI, Arial">{r["trial"]}</text>'
        )
    parts.append(
        f'<text x="{pad_l-10}" y="{pad_t+12}" text-anchor="end" font-size="11" font-family="Segoe UI, Arial">{ymax:.2f}</text>'
    )
    parts.append(
        f'<text x="{pad_l-10}" y="{pad_t+plot_h}" text-anchor="end" font-size="11" font-family="Segoe UI, Arial">0</text>'
    )
    parts.append(
        f'<text x="{pad_l}" y="{height-10}" font-size="12" font-family="Segoe UI, Arial">Blue=open-loop, orange=vision-corrected; y = absolute final error (deg)</text>'
    )
    parts.append("</svg>")
    path.write_text("\n".join(parts), encoding="utf-8")


def manuscript_hygiene_flags():
    return {
        "target_definition": "+10° relative to the saved reference / mechanical mid-point (offset_deg=10 in Option 23 CSV)",
        "settling_time_rename": "Use 'command-to-final-measurement elapsed time' for settling_time_s",
        "table_entry_100_elbow_target": "Treat as typo/corruption of '+10° elbow target'",
        "optical_geometry_binding": "Near-frontoparallel / fixed-view self-referenced image-plane angles; plane_mm_available=FALSE in published Option 23 CSV",
        "repository_url": "Verify manually in rendered DOCX/PDF; not recoverable from result CSVs",
        "word_equations": "Verify manually in DOCX; regenerator does not rewrite Word equations",
        "figure_citations": "Fig. 4 regenerated from Option 23 CSV; replace manuscript figure with analysis/regenerated/figure4_trial_abs_errors.svg when revising",
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    report = {
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "repo": str(REPO),
        "command": "python analysis/regenerate_manuscript_outputs.py",
        "immutable_sources_only": True,
        "table2": table2_stationary(),
        "table3": table3_pulse_calibration(),
        "table4": table4_fixed_pulse(),
        "table5": table5_matched_benchmark(),
        "manuscript_hygiene": manuscript_hygiene_flags(),
        "provenance": {
            "git_commit_for_published_csvs": "unresolved",
            "firmware_flash_identity": "unresolved",
            "note": "See P0_Provenance_and_Protocol.md",
        },
    }

    # Compact machine-readable summary without huge panel_a duplication in print.
    compact = json.loads(json.dumps(report))
    if "panel_a_trials" in compact.get("table5", {}):
        compact["table5"]["panel_a_trials_path"] = "analysis/regenerated/table5_panel_a_trials.csv"
        del compact["table5"]["panel_a_trials"]

    out_json = OUT / "manuscript_metrics_summary.json"
    out_json.write_text(json.dumps(compact, indent=2), encoding="utf-8")

    # Human brief
    t4 = report["table4"]
    t5b = report["table5"]["panel_b"]
    brief = [
        "# Regenerated manuscript metrics brief",
        "",
        f"Generated: {report['generated_at_utc']}",
        "",
        "## Table 4 shoulder max reconciliation",
        t4.get("reconciliation", {}).get("verdict", "n/a"),
        "",
        "## Table 5 MAE rounding reconciliation",
        t5b.get("rounding_reconciliation", {}).get("verdict", "n/a"),
        "",
        "## Timing semantics",
        t5b.get("timing", {}).get("semantics_confirmed", "n/a"),
        "",
        "## Key regenerated numbers",
        f"- Vision MAE: {t5b['vision_corrected']['mae_deg']:.6f}°",
        f"- Open MAE: {t5b['open_loop']['mae_deg']:.6f}°",
        f"- Mean paired |err| reduction: {t5b['paired_effect']['mean_paired_reduction_deg']:.6f}°",
        f"- Vision success: {t5b['vision_corrected']['within_tolerance_n']}/{t5b['n_matched_pairs']}",
        f"- Mean cmd→final open/vision: {t5b['timing']['open_mean_s']:.3f}s / {t5b['timing']['vision_mean_s']:.3f}s",
        "",
        "Artifacts are in analysis/regenerated/.",
    ]
    (OUT / "README_regenerated.md").write_text("\n".join(brief) + "\n", encoding="utf-8")
    print(f"Wrote {out_json}")
    print(f"Wrote {OUT / 'README_regenerated.md'}")
    print("Table4 verdict:", t4.get("reconciliation", {}).get("verdict", "n/a")[:120], "...")
    print("Table5 MAE:", f"{t5b['vision_corrected']['mae_deg']:.6f}")


if __name__ == "__main__":
    main()
