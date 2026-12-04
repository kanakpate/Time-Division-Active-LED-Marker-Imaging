# Time-Division Active LED Marker Imaging

**Self-referenced planar joint-angle sensing and vision-corrected pulse control for a low-cost encoderless 2-DOF arm**

This repository supports the *Journal of Robotics and Mechatronics* (JRM) manuscript package. It contains the controller software, ESP32 firmware, immutable experimental logs used in the paper, hardware-free table regeneration, and unit tests.

**Paper title (JRM revision):**  
Encoderless Planar Joint Sensing with Time-Division LED Markers and Vision-Corrected Pulse Control: A Low-Cost Pilot Study

**Canonical upstream (manuscript URL):** https://github.com/kanakpate/Time-Division-Active-LED-Marker-Imaging  
**Maintained fork (this push target when upstream write access is unavailable):** https://github.com/hsmazumdar/Time-Division-Active-LED-Marker-Imaging

---

## Paper claims → repository evidence

| Paper claim | Where it is addressed in this repo |
|---|---|
| **C1** Command-synchronized TDM identification of three identical LEDs (A/B/C) without colour/fiducial decoding | `src/` controller (`capture_tdm_cycle`, LED commands); `firmware/*.ino` |
| **C2** Lightweight localization pipeline: background differencing, morphology, component filters, within-activation averaging, cross-cycle median, circular angles | `src/` vision/aggregation functions |
| **C3** Self-referenced planar joint angles from base–elbow–wrist vectors; no metric camera-to-world calibration for the evaluated fixed-view setup | `src/` angle estimation + reference-pose calibration; documented in `docs/CLAIMS.md` |
| **C4** Image-plane rigid-link / geometry validation (formal vs online thresholds) | `src/` geometry validation paths; thresholds documented in `docs/CLAIMS.md` |
| **C5** Stationary repeatability (Table 2): 48/50 accepted; shoulder/elbow SD 0.178°/0.220° | `data/Option11/`; regenerate with `analysis/regenerate_manuscript_outputs.py` |
| **C6** Bidirectional pulse calibration (Table 3): gains 0.07514 and 0.13848 °/ms at 50% PWM | `data/Option16/elbow_pulse_model.json` |
| **C7** Fixed-pulse variability (Table 4): `PRB50,40`, CV 30.5%, max \|shoulder\| 0.746° | `data/Option25/selected_repeatability_20260811_110903.csv` |
| **C8** Matched +10° open vs vision pilot (Table 5): shared `PRB50,93`; MAE 2.297°→0.434°; 8/10 within ±0.75°; cmd→final 5.71→13.21 s | `data/Option23/open_vs_feedback_20260810_123915.csv`; Option-23 code path in `src/` |
| **C9** Final verification (not intermediate) decides success; Trials 4 & 10 intermediate-pass/final-fail | Option-23 final capture + `src/option23_metrics.py`; notes in regenerated Table 5 |
| **C10** Explicit limitations: same camera for feedback & scoring; no independent encoder; pilot scope | `docs/CLAIMS.md`, manuscript package |

Claims **not** claimed / deferred (hardware required): independent ground-truth encoder validation; multi-amplitude/direction/session expansion; lighting/view ablations.

---

## Repository layout

```text
src/                 Python host controller + Option-23 metric helpers
firmware/            ESP32 LED TDM + motor pulse firmware
data/                Immutable CSVs/JSON for Tables 2–5 (do not invent rows)
analysis/            Hardware-free regenerator for manuscript tables/figures
tests/               Mocked unit tests (no camera/ESP32 required)
docs/                Claims map, provenance, revision notes
archive/             Legacy single-file snapshot previously on GitHub
```

---

## Reviewer launchers (recommended)

```text
reviewers/
  00_reviewer_menu.bat / .sh     interactive menu
  01_run_tests.*                 unit tests
  02_regenerate_tables.*         rebuild Tables 2–5 / Fig. 4
  06_run_all_checks.*            tests + regenerate
  REVIEWER_CHECKLIST.md
```

Windows: double-click `reviewers/00_reviewer_menu.bat` or `reviewers/06_run_all_checks.bat`.  
macOS/Linux: `chmod +x reviewers/*.sh && ./reviewers/00_reviewer_menu.sh`

## Reproduce manuscript tables (no hardware)

```bash
python -m unittest discover -s tests -v
python analysis/regenerate_manuscript_outputs.py
```

Outputs go to `analysis/regenerated/` (Tables 2–5 markdown/CSV, Fig. 4 SVG, `manuscript_metrics_summary.json` with SHA-256 of sources).

---

## Hardware note

Physical runs need: fixed camera, ESP32 + firmware, L298N, MY ARM (or equivalent) 2-DOF geared-DC arm, three LEDs. The published numbers in the JRM revision are from the archived `data/` logs; new physical runs are **not** required to regenerate those tables.

---

## Citation / contact

Kanak Patel — kanakpatel.rnd@ddu.ac.in  
Himanshu S. Mazumdar — hsmazumdar@ddu.ac.in
