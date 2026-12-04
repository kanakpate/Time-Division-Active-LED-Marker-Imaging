# Manuscript revision notes (software-only, no new hardware)

Target use: revise the JEI-rejected manuscript for a **Scopus Q2/Q3 mechatronics / robotics / instrumentation** venue using only immutable logs already in `Results/`.

Regenerator command:

```text
python analysis/regenerate_manuscript_outputs.py
```

## Venue framing (important)

| Avoid | Prefer |
|---|---|
| Imaging breakthrough / absolute joint metrology | Low-cost encoderless planar arm + TDM LED sensing system |
| “Self-referenced” without qualification | No metric camera-to-world calibration; one fixed-view reference-pose offset is required |
| Broad generalization | Pilot on one 2-DOF arm, one camera, +10° elbow task, one direction |
| Confirmatory statistics as main claim | Descriptive pilot stats + bootstrap/Wilson intervals as support |

**Selected venue:** *Journal of Robotics and Mechatronics* (JRM, Fuji Technology Press) — Scopus Q3 robotics/mechatronics; accepts Papers and Development Reports; submission https://mm.fujipress.jp/jrm.

Backup options if needed: *ROBOMECH Journal*, Inderscience mechatronics titles, or MDPI *Robotics* (APC).

## Old → new number map

| Location | Old (JEI draft) | New (from immutable logs) |
|---|---|---|
| Table 2 accepted / requested | 44 / 50 (88%) | **48 / 50 (96%)** |
| Table 2 shoulder SD | 0.133° | **0.178°** |
| Table 2 elbow SD | 0.167° | **0.220°** |
| Table 2 upper / forearm SD | 1.111 / 0.512 px | **1.298 / 0.709 px** |
| Table 4 max \|shoulder\| text | 0.510° | **0.746°** (signed range **[−0.510, +0.746]°**) |
| Table 5 vision MAE | 0.4334° / 0.434° mix | **0.4335°** (4 d.p.) or **0.434°** (3 d.p.) |
| Table 5 open MAE | 2.297° | **2.297°** (unchanged at 3 d.p.) |
| Mean paired \|err\| reduction | 1.8639° | **1.864°** |
| MAE reduction | 81.1% | **81.1%** |
| Success | 8/10 vs 0/10 | **8/10** (Wilson 95% CI **[0.49, 0.94]**) vs **0/10** |
| Mean cmd→final time | 5.71 s / 13.21 s | **5.71 s / 13.21 s** (rename: not pure settling) |
| Target phrasing | “100 elbow target” (corrupt) | **+10° elbow target** |
| FF command (Table 5) | PRB50,93 | **PRB50,93** confirmed in CSV |
| Table 4 command | PRB50,40 | **PRB50,40** confirmed |

## Claims that stay (no hardware needed)

- TDM LED identification + geometry validation pipeline description
- Stationary repeatability from Option 11
- Bidirectional pulse calibration from Option 16 JSON
- Fixed-pulse variability from Option 25
- Matched open vs vision pilot from Option 23
- Honest limitation: same camera for feedback and evaluation; no external encoder

## Claims deferred until hardware is rebuilt (do not add now)

- Independent ground-truth angle validation
- Multi-amplitude / bidirectional / multi-session expansion
- Ablations under new lighting/tilt campaigns
- Second mechanism / payload sweeps

## Files produced for the revision

- `Manuscript_Q2Q3_Revision_Draft.md` — full revision-ready draft
- `analysis/regenerated/` — tables, Fig. 4 SVG, machine-readable JSON
