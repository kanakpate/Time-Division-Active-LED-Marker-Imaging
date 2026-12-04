# P0 provenance and protocol notes

Status: **published-run provenance unresolved for exact git/firmware commit**. Historical result files are preserved; new Option-23 software runs use **protocol version 5** and must not overwrite the 2026-08-10 CSV.

## Recovered publication artifacts (on disk)

| Artifact | Path | Role |
|---|---|---|
| Option 23 CSV | `Results/Option 23/open_vs_feedback_20260810_123915.csv` | Published +10° open vs vision comparison; feed-forward **R/B/50%/93 ms** on every row |
| Option 23 notes | `Results/Option 23/option23.docx` | Author notes for that run |
| Option 25 / Table 4 CSV | `Results/Option 25/selected_repeatability_20260811_110903.csv` | Command **`PRB50,40`** (motor B, R, 50%, 40 ms), 10 repeats |
| Pulse model | `Results/Option16/elbow_pulse_model.json` | Elbow pulse model used around the PoC / benchmark period |
| PoC params | `Results/Option16/poc_final_parameters.json` | Option-16 final parameters |
| Mid-point | `Results/mid point/midpoint_summary.json` | Mechanical mid-point summary |
| Calibration | `Results/Option1/vision_3led_reference_calibration.json` | Reference-pose calibration |
| Firmware snapshot | `JEI/FinalCode/MotorCal_conti_holding_torque/MotorCal_conti_holding_torque.ino` | ESP32 sketch present in the submission tree |

## Unresolved

- Exact **git commit hash** for the code that wrote `open_vs_feedback_20260810_123915.csv` (no usable git history in this workspace root).
- Exact firmware binary / flash timestamp paired to that CSV.
- Whether the live pulse model on the machine that day byte-matched `Results/Option16/elbow_pulse_model.json`.

Until those are recovered, treat the August 2026 CSVs as immutable historical evidence. Any new physical re-run must use a **new session id** (`open_vs_feedback_<timestamp>`) under protocol 5.

## Software protocol 5 (this P0 fix)

- Final signed error is always `wrap_deg(target - final_verified_angle)` before the CSV row is built.
- `tolerance_achieved` requires a valid final measurement and inclusive `abs(error) <= 0.75°`.
- Controller stop reason is stored separately from final-verification status.
- Attempt log `*_attempts.csv`:
  - `pre_motion_start_reject` — excluded from positioning denominator
  - `post_motion_failure` — included as unsuccessful; retries link via `linked_prior_attempt_id`
  - `completed_trial` — successful write of a result row
- Resume pins offsets, repeats, tolerance, max correction pulses, and mid-point references.
- Already completed `(target, repeat, method)` keys are never overwritten.

## Table 4 vs Option 21 defaults

- **Table 4 publication condition:** motor **B**, direction **R**, PWM **50%**, duration **40 ms**, **10** repeats (`PRB50,40`).
- Option 21 menu defaults were **55% / 85 ms** and intentionally differ. The menu now offers a Table-4 preset.

## Legacy Option 23 feed-forward

- Published matched command: **93 ms** at PWM 50%, direction R, motor B, on **both** open-loop and vision-corrected arms.
- Protocol-5 runs take feed-forward duration from the loaded pulse model. To reproduce the legacy experiment, pin the model/command to that 93 ms condition before collecting new hardware data.

## How to run mocked P0 tests

```text
python -m unittest tests.test_option23_benchmark -v
```

from the repository root `RobotArmsTime-DivisionLED-Markers`.
