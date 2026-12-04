# Reviewer launchers (no hardware required)

These scripts let you check the paper’s software claims on a laptop with **Python 3.9+** only.  
No camera, ESP32, or robot arm is needed.

## One-minute path

| Goal | Windows | macOS / Linux |
|---|---|---|
| Interactive menu | double-click `00_reviewer_menu.bat` or `python 00_reviewer_menu.py` | `./00_reviewer_menu.sh` or `python3 00_reviewer_menu.py` |
| Run unit tests | `01_run_tests.bat` | `./01_run_tests.sh` |
| Rebuild Tables 2–5 + Fig. 4 | `02_regenerate_tables.bat` | `./02_regenerate_tables.sh` |
| Open claim → file map | `03_open_claims.bat` | `./03_open_claims.sh` |
| Open regenerated metric summary | `04_open_results_summary.bat` | `./04_open_results_summary.sh` |
| Open Fig. 4 (regenerated) | `05_open_figure4.bat` | `./05_open_figure4.sh` |

Run all scripts from this `reviewers/` folder **or** from the repository root; they locate the repo automatically.

## What “pass” looks like

1. **Tests:** `Ran 20 tests … OK`
2. **Regenerate:** writes `analysis/regenerated/` including `manuscript_metrics_summary.json`
3. **Key numbers to spot-check** against the manuscript:
   - Table 2: 48/50 accepted; elbow SD ≈ 0.220°
   - Table 4: max \|shoulder\| ≈ 0.746°
   - Table 5: vision MAE ≈ 0.4335°; 8/10 within ±0.75°

## Requirements

- Python 3 (stdlib only for tests + regenerator; no `pip install` required for reviewer checks)
- Optional: a text editor / browser to view Markdown, CSV, SVG, JSON

## Not included here

Physical robot control (serial/camera). That path is for authors with hardware, not for reproducing the published tables.
