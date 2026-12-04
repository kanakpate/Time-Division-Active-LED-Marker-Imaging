"""Smoke tests for hardware-free manuscript regeneration."""

from __future__ import annotations

import json
import os
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "analysis"))

import regenerate_manuscript_outputs as regen  # noqa: E402


class TestRegenerate(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        regen.main()
        cls.summary = json.loads(
            (REPO / "analysis" / "regenerated" / "manuscript_metrics_summary.json").read_text(
                encoding="utf-8"
            )
        )

    def test_outputs_exist(self):
        out = REPO / "analysis" / "regenerated"
        for name in (
            "manuscript_metrics_summary.json",
            "table2_stationary.md",
            "table3_pulse_calibration.md",
            "table4_fixed_pulse.md",
            "table5_panel_a.md",
            "table5_panel_b.md",
            "figure4_trial_abs_errors.svg",
            "figure4_trial_abs_errors.csv",
        ):
            self.assertTrue((out / name).is_file(), name)

    def test_table4_max_shoulder_is_0_746(self):
        cross = self.summary["table4"]["shoulder_cross_displacement_deg"]
        self.assertAlmostEqual(cross["max_abs"], 0.745938131, places=6)

    def test_table5_mae_rounding(self):
        mae = self.summary["table5"]["panel_b"]["vision_corrected"]["mae_deg"]
        self.assertAlmostEqual(mae, 0.4335041887, places=6)
        self.assertEqual(self.summary["table5"]["panel_b"]["vision_corrected"]["mae_rounded_3dp"], 0.434)

    def test_table2_matches_option11_csv(self):
        t2 = self.summary["table2"]
        self.assertEqual(t2["n_accepted"], 48)
        self.assertAlmostEqual(t2["accepted_elbow_sd_deg"], 0.22035297145456031, places=6)

    def test_hashes_present(self):
        self.assertTrue(self.summary["table5"]["source"]["sha256"])
        self.assertTrue(self.summary["table4"]["source"]["sha256"])


if __name__ == "__main__":
    unittest.main()
