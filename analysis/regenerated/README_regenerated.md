# Regenerated manuscript metrics brief

Generated: 2026-12-04T16:20:44.943036+00:00

## Table 4 shoulder max reconciliation
Use max abs(cross_joint_displacement_deg)=0.746° as the correct maximum absolute shoulder displacement from the immutable CSV. The results-text value 0.510° equals abs(trial 7 cross_joint)=0.510045975° and is not the maximum across the ten trials. Manuscript text should be corrected to 0.746° (or equivalently report the signed range [-0.510, +0.746]°).

## Table 5 MAE rounding reconciliation
Full-precision vision MAE = 0.4335041887°. Rounded to 4 d.p. = 0.4335°; rounded to 3 d.p. = 0.434°. The manuscript text value 0.434° is justified by ordinary 3-decimal rounding of 0.433504…. The printed table value 0.4334° is a slightly inconsistent 4-digit display (true 4 d.p. is 0.4335°). Prefer 0.4335° (4 d.p.) or 0.434° (3 d.p.).

## Timing semantics
In Option 23 code, settling_time_s = perf_counter() from issuance of the initial feed-forward command until after final verification capture and circular-metric computation immediately before the CSV row is assembled. It therefore includes host image processing, correction-loop work, and optional endpoint calculations — not motor-on time alone.

## Key regenerated numbers
- Vision MAE: 0.433504°
- Open MAE: 2.297192°
- Mean paired |err| reduction: 1.863688°
- Vision success: 8/10
- Mean cmd→final open/vision: 5.706s / 13.215s

Artifacts are in analysis/regenerated/.
