# Manuscript claims checklist

This file binds each substantive claim in the JRM revision to repository artifacts.

## Sensing / method claims

### C1 — Time-division marker identity
- **Claim:** Three same-appearance LEDs are identified by sequential illumination commands A/B/C (0 = all off), not by colour or coded patterns.
- **Evidence:** `firmware/MotorCal_conti_holding_torque.ino` LED pin control; host `src/` serial commands and `capture_tdm_cycle`.

### C2 — Localization / aggregation pipeline
- **Claim:** Non-negative background differencing, morphology, connected-component filters, within-activation centroid averaging, cross-cycle median aggregation, circular angle statistics.
- **Evidence:** Host vision functions in `src/Self-Referenced Vision-Corrected Pulse Control for Low-Cost Robot Arms Using Time-Division LED Markers.py`.

### C3 — Self-referenced planar angles
- **Claim:** Shoulder/elbow angles from relative image-plane vectors; no pixel-to-millimetre or camera-to-world transform required for the evaluated relative-angle task. A fixed-view **reference-pose offset calibration** is still required.
- **Evidence:** Angle equations and calibration routines in `src/`; calibration JSON in `data/Option1/`.

### C4 — Geometry validation
- **Claim:** Formal stationary validation uses stricter link-length criteria; online control uses more permissive 25%/40% plausibility thresholds.
- **Evidence:** Geometry-validation code paths in `src/`; protocol text in the JRM manuscript package.

## Experimental claims (immutable logs)

### C5 — Table 2 stationary repeatability
- **Claim:** 48/50 accepted; shoulder SD 0.178°; elbow SD 0.220°; upper/forearm SD 1.298/0.709 px.
- **Evidence:** `data/Option11/static_repeatability_20260806_122156.csv` + `.json`
- **Reproduce:** `python analysis/regenerate_manuscript_outputs.py` → `analysis/regenerated/table2_stationary.md`

### C6 — Table 3 pulse calibration
- **Claim:** At 50% PWM, median gains 0.07514 °/ms (R/up) and 0.13848 °/ms (F/down).
- **Evidence:** `data/Option16/elbow_pulse_model.json`

### C7 — Table 4 fixed-pulse variability
- **Claim:** Command `PRB50,40`, ten trials; elbow mean 2.433°, SD 0.743°, CV 30.5%; max abs shoulder cross-joint **0.746°** (signed range [−0.510, +0.746]°).
- **Evidence:** `data/Option25/selected_repeatability_20260811_110903.csv`

### C8 — Table 5 matched +10° pilot
- **Claim:** Shared feed-forward `PRB50,93`; target +10° vs saved reference; open MAE 2.297° → vision 0.4335° (0.434° at 3 d.p.); 8/10 within ±0.75°; mean command-to-final-measurement time 5.71 s → 13.21 s; mean 1.5 correction pulses.
- **Evidence:** `data/Option23/open_vs_feedback_20260810_123915.csv`

### C9 — Final verification rule
- **Claim:** Success uses the final synchronized verification, not an intermediate post-correction reading. Trials 4 and 10 illustrate intermediate within-tol / final outside-tol.
- **Evidence:** Rows in Option 23 CSV; metric helpers in `src/option23_metrics.py`; protocol-5 Option-23 path in host controller.

### C10 — Bounded claims / limitations
- **Claim:** Same camera for feedback and evaluation; no independent angular reference; one arm, one camera, one main +10° direction/amplitude pilot.
- **Evidence:** This document; `docs/P0_Provenance_and_Protocol.md`; manuscript Discussion.

## Software integrity claims

### S1 — Option-23 final-error logging
- Final signed error is derived from the verified final angle before CSV write (`option23_finalize_trial_outcome`).
- Inclusive ±0.75° tolerance only when final measurement is valid.

### S2 — Attempt logging / resume safety (protocol 5)
- Pre-motion start rejects excluded from positioning denominator; post-motion failures included and linked on retry; completed trial keys are not overwritten.

### S3 — Table regeneration without inventing data
- Regenerator refuses to fabricate rows; missing sources are flagged; SHA-256 of source files emitted in summary JSON.
