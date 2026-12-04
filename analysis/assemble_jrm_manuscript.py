"""Assemble the full JRM-targeted revision from JEI extract + corrected tables."""

from __future__ import annotations

from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
EXTRACT = REPO / "analysis" / "regenerated" / "_manuscript_extract.txt"
OUT_MD = REPO / "Manuscript_JRM_Full_Revision.md"
OUT_ABSTRACT = REPO / "JRM_Short_Abstract.txt"
OUT_COVER = REPO / "JRM_Cover_Letter.md"


def load_extract_paras():
    paras = []
    for line in EXTRACT.read_text(encoding="utf-8").splitlines():
        if "|" not in line:
            continue
        _, text = line.split("|", 1)
        paras.append(text)
    return paras


def fix_text(s: str) -> str:
    replacements = [
        ("100 elbow target; 10 matched open-loop and vision-corrected trials",
         "+10° elbow target; 10 matched open-loop and vision-corrected trials"),
        ("Settling time was measured from issuance of the initial feed-forward command to acquisition of the final valid synchronized endpoint measurement.",
         "Command-to-final-measurement elapsed time was measured from issuance of the initial feed-forward command to acquisition of the final valid synchronized endpoint measurement (historically logged as settling_time_s; it includes host image processing and correction-loop work, not motor-on time alone)."),
        ("mean settling time", "mean command-to-final-measurement elapsed time"),
        ("Mean settling time", "Mean command-to-final-measurement elapsed time"),
        ("associated settling-time cost", "associated command-to-final-measurement time cost"),
        ("accuracy-settling-time trade-off", "accuracy–latency trade-off"),
        ("relative  elbow-movement", "relative +10° elbow-movement"),
        ("relative  target", "relative +10° target"),
        ("the prescribed  tolerance", "the prescribed ±0.75° tolerance"),
        ("prescribed  absolute-error", "prescribed ±0.75° absolute-error"),
        ("three times the accepted stationary elbow standard deviation (0.501°)",
         "three times the accepted stationary elbow standard deviation (0.661°, from SD = 0.220°)"),
    ]
    for a, b in replacements:
        s = s.replace(a, b)
    return s


def front_matter() -> str:
    return """# Encoderless Planar Joint Sensing with Time-Division LED Markers and Vision-Corrected Pulse Control: A Low-Cost Pilot Study

**Kanak Patel<sup>1\\*</sup> and Himanshu S. Mazumdar<sup>2</sup>**

<sup>1\\*</sup>Research and Development Center, Dharmsinh Desai University, College Road, Nadiad, 387001, Gujarat, India.  
<sup>2</sup>Research and Development Center, Dharmsinh Desai University, College Road, Nadiad, 387001, Gujarat, India.  
\\*Corresponding author: kanakpatel.rnd@ddu.ac.in  
Contributing author: hsmazumdar@ddu.ac.in

> **Target journal:** *Journal of Robotics and Mechatronics* (JRM), Fuji Technology Press — Scopus-indexed robotics/mechatronics journal accepting Papers and Development Reports.  
> **Submission portal:** https://mm.fujipress.jp/jrm  
> **Author info:** https://www.fujipress.jp/jrm/rb-authors/  
> **Note:** Metrics reconciled from immutable logs (`python analysis/regenerate_manuscript_outputs.py`). No new hardware experiments.

## Abstract

Reliable joint sensing on low-cost encoderless arms is difficult when identical LED markers must be identified amid reflections and detection noise. This paper presents a command-synchronized time-division LED marker method for self-referenced planar joint-angle sensing and vision-corrected pulse control. A fixed camera observes base, elbow, and wrist LEDs illuminated one at a time, so marker identity follows the activation command. Background differencing, morphological filtering, connected-component checks, two-stage aggregation, circular angle processing, and image-plane rigid-link validation yield relative angles without rotary encoders or metric camera-to-world calibration for the evaluated fixed-view setup.

On a 2-DOF geared-DC arm, 48 of 50 stationary measurements were accepted (shoulder/elbow SD 0.178°/0.220°). An identical `PRB50,40` pulse produced elbow-displacement CV 30.5% over ten trials. In ten matched +10° elbow trials sharing `PRB50,93`, vision correction reduced camera-derived MAE from 2.297° to 0.434° (8/10 finals within ±0.75°; Wilson 95% CI [0.49, 0.94]), while mean command-to-final-measurement time rose from 5.71 s to 13.21 s. The same camera provided feedback and evaluation; no independent angular reference was used. The study is a bounded mechatronic pilot of sensing utility under pulse variability, not absolute metrology.

**Keywords:** active LED markers; time-division imaging; joint-angle sensing; vision-corrected pulse control; low-cost robot arm; encoderless mechatronics

## 1. Introduction
"""


def corrected_results_and_discussion() -> str:
    return r"""
## 5. Results

All tabulated values below were recomputed from immutable logs in `Results/` (see `analysis/regenerated/manuscript_metrics_summary.json`).

### 5.1 Stationary Imaging Repeatability and Geometry Consistency

**Table 2.** Stationary vision-measurement repeatability based on the final 50-measurement evaluation.

| Quantity | Shoulder angle | Elbow angle | Upper-arm length | Forearm length |
|---|---:|---:|---:|---:|
| Requested measurements | 50 | 50 | 50 | 50 |
| Accepted measurements | **48** | **48** | **48** | **48** |
| Rejected measurements | **2** | **2** | **2** | **2** |
| Mean | 58.378° | −137.633° | 175.754 px | 178.080 px |
| Sample SD | **0.178°** | **0.220°** | **1.298 px** | **0.709 px** |

Of 50 requested measurements, **48** were accepted (96%) after acquisition, geometry-consistency, and angular-outlier filters; both rejects were labelled `shoulder_MAD` in the source log. These values supersede an earlier inconsistent draft (44/50; 0.133°/0.167°). The results characterize internal repeatability of accepted measurements, not absolute accuracy.

### 5.2 Direction-Dependent Pulse-Response Calibration

**Table 3.** Bidirectional elbow pulse-response calibration (50% PWM).

| Branch | Physical dir. | Duration (ms) | Elbow Δ (°) | Shoulder Δ (°) | Gain (°/ms) |
|---|---|---:|---:|---:|---:|
| Increase | R | 40 | +3.006 | −0.165 | 0.07514 |
| Increase | R | 55 | +4.096 | −0.018 | 0.07447 |
| Increase | R | 70 | +6.652 | −0.502 | 0.09503 |
| Decrease | F | 25 | −4.236 | +0.242 | 0.16942 |
| Decrease | F | 40 | −5.539 | +0.288 | 0.13848 |
| Decrease | F | 55 | −5.707 | +0.206 | 0.10377 |

Median gains: **0.07514 °/ms** (increase/R) and **0.13848 °/ms** (decrease/F); ratio ≈ 1.84. Maximum absolute unintended shoulder displacement among calibration samples: **0.502°**.

### 5.3 Open-Loop Variability Under an Identical Pulse

**Table 4.** Fixed-pulse open-loop repeatability of `PRB50,40` (ten trials).

| Summary quantity | Value |
|---|---:|
| Elbow Δ mean | 2.433° |
| Elbow Δ SD | 0.743° |
| Elbow Δ CV | **30.5%** |
| Elbow Δ range | [1.422°, 3.731°] |
| Shoulder cross-joint signed range | **[−0.510°, +0.746°]** |
| Max \|shoulder cross-joint\| | **0.746°** |

Fig. 3 (file: `Results/Figures/Figure3_fixed_pulse_repeatability.svg`) shows the trial-level displacements.

### 5.4 Matched Open-Loop and Vision-Corrected Positioning

Target: **+10°** relative to the saved reference. Shared feed-forward: **`PRB50,93`**.

**Table 5a.** Trial-wise matched absolute final errors and command-to-final-measurement times.

| Trial | Order | Open \|err\| (°) | Vision \|err\| (°) | Pulses | Open t (s) | Vision t (s) | Note |
|---:|---|---:|---:|---:|---:|---:|---|
| 1 | Open→Vision | 2.540 | 0.108 | 2 | 5.411 | 14.797 | |
| 2 | Vision→Open | 2.422 | 0.297 | 3 | 5.514 | 17.286 | |
| 3 | Open→Vision | 1.837 | 0.384 | 1 | 5.502 | 12.444 | |
| 4 | Vision→Open | 2.316 | 1.071 | 1 | 5.677 | 12.471 | intermediate OK, final fail |
| 5 | Open→Vision | 1.698 | 0.550 | 1 | 5.459 | 12.574 | |
| 6 | Vision→Open | 2.730 | 0.162 | 1 | 7.512 | 12.628 | |
| 7 | Open→Vision | 2.320 | 0.482 | 1 | 5.512 | 12.445 | |
| 8 | Vision→Open | 1.434 | 0.110 | 0 | 5.392 | 5.460 | within tol. after one-shot |
| 9 | Open→Vision | 3.374 | 0.316 | 3 | 5.412 | 17.125 | |
| 10 | Vision→Open | 2.302 | 0.854 | 2 | 5.674 | 14.919 | intermediate OK, final fail |

**Table 5b.** Aggregate summary (N = 10 matched completed pairs).

| Metric | Open-loop | Vision-corrected |
|---|---:|---:|
| MAE (°) | 2.297 | **0.4335** (0.434 at 3 d.p.) |
| Bootstrap 95% CI MAE (°) | [1.984, 2.630] | [0.261, 0.634] |
| RMSE (°) | 2.356 | 0.529 |
| Max \|error\| (°) | 3.374 | 1.071 |
| Within ±0.75° | 0/10 | **8/10** |
| Wilson 95% CI success | [0.00, 0.28] | **[0.49, 0.94]** |
| Mean command→final (s) | 5.71 | 13.21 |
| Mean correction pulses | 0 | 1.5 |
| MAE reduction | — | **81.1%** |
| Mean paired \|err\| reduction (°) | — | **1.864** [1.499, 2.267] |
| Pairs improved | — | 10/10 |

Vision correction reduced absolute error in all ten pairs. An exploratory two-sided exact sign test on 10/10 improvements yields p = 0.00195; with N = 10 and one amplitude/direction, this is **not** confirmatory population inference. Median within-pair absolute-error reduction was 1.646°.

Mean command-to-final-measurement elapsed time increased from 5.71 s to 13.21 s (+7.51 s). Fig. 4: `analysis/regenerated/figure4_trial_abs_errors.svg` (also `Results/Figures/Figure4_matched_absolute_errors.svg`).

Success used **final** verification only. Trials 4 and 10 had intermediate within-tolerance readings but final absolute errors 1.071° and 0.854°.

## 6. Discussion

The stationary evaluation characterizes repeatability of accepted measurements, not absolute accuracy. With **48/50** accepted samples, shoulder/elbow SDs were **0.178°/0.220°** and link-length SDs **1.298/0.709 px**. No independent angular reference was used.

The robot application shows why repeated sensing helps: `PRB50,40` produced **30.5%** CV in camera-derived elbow displacement. In ten matched +10° trials, vision correction reduced MAE from **2.297°** to **0.434°** and RMSE from **2.356°** to **0.529°**, with **8/10** finals inside ±0.75°. The accuracy–latency trade-off is explicit: mean command-to-final time rose from 5.71 s to 13.21 s at 1.5 mean corrective pulses.

Comparing 3× accepted elbow SD (**0.661°**) with the ±0.75° tolerance is only a scale comparison, not a probabilistic accuracy bound. Because the same camera scored endpoints, the matched experiment shows relative improvement inside the camera loop, not independently verified physical accuracy.

### Limitations and future work

Evidence is restricted to one 2-DOF planar arm, one fixed camera/illumination arrangement, 50% PWM actuation, no payload, and one main +10° elbow task with ten matched pairs. No independent encoder, lighting/view ablation, or multi-amplitude campaign is included. Those extensions require rebuilt hardware and are deferred; they are not required to publish this corrected pilot as a mechatronics system study.

## 7. Conclusion

A command-synchronized TDM LED marker pipeline can provide self-referenced planar joint-angle sensing for a low-cost encoderless arm and can reduce camera-derived endpoint error after a shared feed-forward pulse. Using immutable logs: stationary accepted SDs are **0.178°/0.220°**; fixed-pulse elbow CV is **30.5%**; vision correction reduces MAE from **2.297°** to **0.434°** with **8/10** finals within ±0.75°, at longer command-to-final time (**13.21 s** vs **5.71 s**). The contribution is a lightweight sensing/control pilot for the validated planar configuration.

## Acknowledgments

The authors thank colleagues and students at Dharmsinh Desai University for discussions during development. Large language models were used only for English-language editing and organization; the authors reviewed and verified the manuscript and accept full responsibility for its content.

## Disclosures

The authors declare no financial interests, commercial affiliations, or other conflicts of interest that could have influenced this work.

## Funding

Not applicable.

## Author Contributions

Kanak Patel: conceptualization, methodology, software, investigation, data curation, visualization, original draft; prepared Figures 1–4 and Tables 1–5. Himanshu S. Mazumdar: supervision and manuscript revision.

## Code, Data, and Materials Availability

Python source and experimental logs supporting this study are available from the authors / project repository. Historical result CSVs used for Tables 2–5 are archived under `Results/`. Figure assets: `Results/Figures/` and `analysis/regenerated/figure4_trial_abs_errors.svg`. Platform photograph: `Results/Figures/Robot_2dofpic.jpg`.

**Figure inventory for Word paste-up**

| Manuscript figure | File |
|---|---|
| Fig. 1 marker geometry | `Results/Figures/Figure2_LED_marker_geometry.svg` |
| Fig. 2 experimental setup | `Results/Figures/Robot_2dofpic.jpg` |
| Fig. 3 fixed-pulse repeatability | `Results/Figures/Figure3_fixed_pulse_repeatability.svg` |
| Fig. 4 matched absolute errors | `analysis/regenerated/figure4_trial_abs_errors.svg` |

"""


def main() -> None:
    paras = load_extract_paras()
    # Related Work: indices 27..54 (0-based: 26..53)
    related = [fix_text(p) for p in paras[26:54]]
    # Methods through evaluation protocol end before Results: 55..348 -> 54..347
    methods = [fix_text(p) for p in paras[54:348]]
    # References 682..end -> 681..
    references = paras[681:]

    parts = [front_matter()]
    # Introduction body from original paras 11-26 but with claim-boundary already in front; use 10-25
    intro_body = [fix_text(p) for p in paras[10:26]]
    parts.append("\n\n".join(intro_body))
    parts.append("\n\n## 2. Related Work\n\n")
    # Skip the bare "Related Work" heading already in related[0]
    related_body = related[1:] if related and related[0].strip() == "Related Work" else related
    parts.append("\n\n".join(related_body))
    parts.append("\n\n## 3–4. Methods and Experimental Protocol\n\n")
    methods_body = methods[1:] if methods and methods[0].startswith("Time-Division") else methods
    # Soften first methods overview heading
    parts.append("\n\n".join(methods_body))
    parts.append(corrected_results_and_discussion())
    parts.append("\n## References\n\n")
    parts.append("\n\n".join(references))

    OUT_MD.write_text("".join(parts), encoding="utf-8")
    print(f"Wrote {OUT_MD} ({OUT_MD.stat().st_size} bytes)")

    OUT_ABSTRACT.write_text(
        "Reliable joint sensing on low-cost encoderless arms is difficult when identical "
        "LED markers must be identified amid reflections and detection noise. This paper "
        "presents a command-synchronized time-division LED marker method for self-referenced "
        "planar joint-angle sensing and vision-corrected pulse control on a 2-DOF geared-DC arm. "
        "A fixed camera observes base, elbow, and wrist LEDs illuminated sequentially, so marker "
        "identity follows the activation command rather than colour or pattern decoding. "
        "Background differencing, morphological filtering, two-stage aggregation, circular angle "
        "processing, and image-plane rigid-link validation yield relative angles without rotary "
        "encoders or metric camera-to-world calibration for the evaluated fixed-view setup. "
        "In experiments, 48 of 50 stationary measurements were accepted (shoulder/elbow SD "
        "0.178°/0.220°). An identical PRB50,40 pulse produced 30.5% CV in elbow displacement "
        "over ten trials. In ten matched +10° trials sharing PRB50,93, vision correction reduced "
        "camera-derived MAE from 2.297° to 0.434°, with 8/10 finals inside ±0.75° (Wilson 95% CI "
        "[0.49, 0.94]), while mean command-to-final-measurement time increased from 5.71 s to "
        "13.21 s. The same camera provided feedback and evaluation; no independent angular "
        "reference was used. The work is a bounded mechatronic pilot demonstrating sensing utility "
        "under pulse variability, not absolute joint metrology.\n",
        encoding="utf-8",
    )
    print(f"Wrote {OUT_ABSTRACT}")

    OUT_COVER.write_text(
        r"""# Cover Letter — Journal of Robotics and Mechatronics

**To:** Editor-in-Chief / Editorial Office  
**Journal:** Journal of Robotics and Mechatronics (Fuji Technology Press)  
**Submission site:** https://mm.fujipress.jp/jrm  
**Date:** 4 December 2026

Dear Editor,

Please consider our manuscript entitled:

**“Encoderless Planar Joint Sensing with Time-Division LED Markers and Vision-Corrected Pulse Control: A Low-Cost Pilot Study”**

for publication as a **Paper** (or, if preferred by the editors, a **Development Report**) in the *Journal of Robotics and Mechatronics*.

### Why JRM

JRM’s scope in robot mechanisms, sensing/perception, and mechatronic system integration matches this work better than an imaging-only journal. The contribution is an integrated low-cost sensing and pulse-control pilot:

1. command-synchronized time-division identification of three identical LEDs;
2. self-referenced planar joint-angle sensing without metric camera-to-world calibration for a fixed-view setup;
3. experimental evidence that the same imaging chain can reduce camera-derived endpoint error after a shared feed-forward pulse on a geared-DC arm.

### What is new / what is bounded

We do **not** claim a new general visual-servoing law, absolute angular metrology, or broad workspace generalization. We report a reproducible pilot on one 2-DOF arm and one main +10° elbow task, with explicit limitations: the same camera provides feedback and evaluation, and no independent encoder reference is used. Metrics were recomputed from immutable experimental logs to remove earlier table/text inconsistencies.

### Key quantitative results (from archived CSVs)

- Stationary sensing: **48/50** accepted; shoulder/elbow SD **0.178° / 0.220°**
- Fixed pulse `PRB50,40`: elbow-displacement CV **30.5%**; max \|shoulder cross-joint\| **0.746°**
- Matched +10° pilot sharing `PRB50,93`: MAE **2.297° → 0.434°** (81.1% reduction); **8/10** within ±0.75°; mean command-to-final time **5.71 s → 13.21 s**

### Originality and prior submission

This manuscript is original, has not been published, and is not under consideration elsewhere. An earlier version was declined by *Journal of Electronic Imaging* for scope/impact reasons (imaging-journal fit). The present revision retargets the work as a **robotics/mechatronics system pilot**, corrects all numerical inconsistencies against source logs, and strengthens claim boundaries.

### Suggested article type

**Paper** (full system study). We would also accept reclassification as a **Development Report** if the editors consider that a better fit for the pilot scope.

### Correspondence

Kanak Patel  
Research and Development Center, Dharmsinh Desai University  
Nadiad 387001, Gujarat, India  
Email: kanakpatel.rnd@ddu.ac.in

Thank you for your consideration.

Sincerely,  

Kanak Patel  
Himanshu S. Mazumdar  

---

### Submission checklist (JRM)

- [ ] Format using official JRM Word or LuaLaTeX template (https://www.fujipress.jp/jrm/rb-authors/)
- [ ] Single PDF for review containing text, tables, and figures
- [ ] ≥20 references (current draft has 20)
- [ ] Keywords (≤5–6 as required by template)
- [ ] Cover letter uploaded with manuscript
- [ ] Confirm APC / copyright policy on Fujipress site before submit
- [ ] Embed Figs. 1–4 from paths listed in the manuscript figure inventory
""",
        encoding="utf-8",
    )
    print(f"Wrote {OUT_COVER}")


if __name__ == "__main__":
    main()
