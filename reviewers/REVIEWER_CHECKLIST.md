# Reviewer checklist (software / reproducibility)

Use with the launchers in this folder. **No robot hardware is required.**

## A. Environment

- [ ] Python 3.9+ available (`python --version` or `python3 --version`)
- [ ] Repository cloned or submission `GitHub_mirror/` extracted

## B. Automated checks

- [ ] Run **01_run_tests** → expect `Ran 20 tests … OK`
- [ ] Run **02_regenerate_tables** → creates/updates `analysis/regenerated/`

## C. Spot-check manuscript numbers vs regenerated outputs

Open `analysis/regenerated/manuscript_metrics_summary.json` or the Markdown tables:

| Check | Expected from immutable logs |
|---|---|
| Table 2 accepted / requested | **48 / 50** |
| Table 2 elbow SD | **≈ 0.220°** |
| Table 4 command | **PRB50,40** |
| Table 4 max \|shoulder cross\| | **≈ 0.746°** |
| Table 5 shared FF | **PRB50,93** |
| Table 5 target | **+10°** |
| Table 5 vision MAE | **≈ 0.4335°** (0.434° at 3 d.p.) |
| Table 5 success | **8/10** within ±0.75° |
| Table 5 mean cmd→final | **≈ 5.71 s / 13.21 s** |

## D. Claim map

- [ ] Open `docs/CLAIMS.md` and confirm C1–C10 / S1–S3 point to real files under `src/`, `firmware/`, `data/`

## E. Scope / limitations (should match the paper)

- [ ] Same camera used for feedback and evaluation
- [ ] No independent encoder / ground-truth angle sensor in this package
- [ ] Pilot scope: one arm, one main +10° elbow condition set

## F. Optional inspection

- [ ] `data/Option23/open_vs_feedback_20260810_123915.csv` — ten matched pairs
- [ ] `data/Option25/selected_repeatability_20260811_110903.csv` — ten `PRB50,40` rows
- [ ] `figures/Fig4_matched_absolute_errors_regenerated.svg` — trial-wise absolute errors
