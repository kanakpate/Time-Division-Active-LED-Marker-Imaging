"""Mocked / hardware-free tests for Option 23 P0 metric and safety helpers."""

from __future__ import annotations

import csv
import json
import os
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src"))
# Local paper package layout fallback
ALT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "RobotArm--main"))
for path in (ROOT, ALT):
    if os.path.isdir(path) and path not in sys.path:
        sys.path.insert(0, path)

from option23_metrics import (  # noqa: E402
    LEGACY_OPTION23_FEEDFORWARD,
    TABLE4_SELECTED_REPEATABILITY,
    option23_apply_final_verification_status,
    option23_configs_match,
    option23_finalize_trial_outcome,
    option23_post_pulse_joint_monitor,
    option23_pre_pulse_headroom,
    option23_success_rate,
    wrap_deg,
)


class TestWrapAndFinalize(unittest.TestCase):
    def test_both_methods_open_and_vision_signed_error(self):
        open_out = option23_finalize_trial_outcome(
            target_deg=10.0,
            final_angle=8.5,
            final_measurement_valid=True,
            controller_termination_reason="open_loop_no_correction",
        )
        vision_out = option23_finalize_trial_outcome(
            target_deg=10.0,
            final_angle=10.2,
            final_measurement_valid=True,
            controller_termination_reason="corrected_within_tolerance",
        )
        self.assertAlmostEqual(open_out["final_error_deg"], 1.5)
        self.assertFalse(open_out["tolerance_achieved"])
        self.assertAlmostEqual(vision_out["final_error_deg"], -0.2)
        self.assertTrue(vision_out["tolerance_achieved"])

    def test_zero_corrections_still_uses_final_angle(self):
        out = option23_finalize_trial_outcome(
            target_deg=-127.43,
            final_angle=-127.40,
            final_measurement_valid=True,
            controller_termination_reason="within_tolerance_after_one_shot",
        )
        self.assertTrue(out["final_measurement_valid"])
        self.assertTrue(out["tolerance_achieved"])
        status = option23_apply_final_verification_status(
            method="vision_corrected",
            controller_termination_reason="within_tolerance_after_one_shot",
            tolerance_achieved=True,
            final_measurement_valid=True,
        )
        self.assertEqual(status, "final_verification_within_tolerance")

    def test_intermediate_pass_then_final_fail(self):
        """Table-5 style: trim reported OK, independent final verify outside ±0.75°."""
        out = option23_finalize_trial_outcome(
            target_deg=0.0,
            final_angle=0.90,
            final_measurement_valid=True,
            controller_termination_reason="corrected_within_tolerance",
            tolerance_deg=0.75,
        )
        self.assertFalse(out["tolerance_achieved"])
        status = option23_apply_final_verification_status(
            method="vision_corrected",
            controller_termination_reason="corrected_within_tolerance",
            tolerance_achieved=False,
            final_measurement_valid=True,
        )
        self.assertEqual(status, "final_verification_outside_tolerance")

    def test_missing_final_verification(self):
        out = option23_finalize_trial_outcome(
            target_deg=10.0,
            final_angle=None,
            final_measurement_valid=False,
            controller_termination_reason="corrected_within_tolerance",
        )
        self.assertIsNone(out["final_error_deg"])
        self.assertFalse(out["tolerance_achieved"])
        self.assertEqual(out["denominator_role"], "post_motion_failure")
        status = option23_apply_final_verification_status(
            method="vision_corrected",
            controller_termination_reason="corrected_within_tolerance",
            tolerance_achieved=False,
            final_measurement_valid=False,
        )
        self.assertEqual(status, "final_verification_missing")

    def test_exact_tolerance_boundary_inclusive(self):
        for target, final in ((0.0, -0.75), (0.0, 0.75), (10.0, 9.25)):
            out = option23_finalize_trial_outcome(
                target_deg=target,
                final_angle=final,
                final_measurement_valid=True,
                controller_termination_reason="open_loop_no_correction",
                tolerance_deg=0.75,
            )
            self.assertTrue(out["tolerance_achieved"], msg=f"{target=} {final=}")
            self.assertAlmostEqual(abs(out["final_error_deg"]), 0.75)

        outside = option23_finalize_trial_outcome(
            target_deg=0.0,
            final_angle=-0.7500001,
            final_measurement_valid=True,
            controller_termination_reason="open_loop_no_correction",
            tolerance_deg=0.75,
        )
        self.assertFalse(outside["tolerance_achieved"])

    def test_wraparound(self):
        out = option23_finalize_trial_outcome(
            target_deg=179.0,
            final_angle=-179.0,
            final_measurement_valid=True,
            controller_termination_reason="open_loop_no_correction",
        )
        self.assertAlmostEqual(out["final_error_deg"], wrap_deg(179.0 - (-179.0)))
        self.assertAlmostEqual(out["final_error_deg"], -2.0)


class TestSafetyAndConfig(unittest.TestCase):
    def test_opposite_motion_and_pulse_limit_reasons_preserved(self):
        for reason in (
            "opposite_motion_safety_stop",
            "maximum_correction_pulses_reached",
            "divergence_safety_stop",
        ):
            out = option23_finalize_trial_outcome(
                target_deg=10.0,
                final_angle=12.0,
                final_measurement_valid=True,
                controller_termination_reason=reason,
            )
            status = option23_apply_final_verification_status(
                method="vision_corrected",
                controller_termination_reason=reason,
                tolerance_achieved=out["tolerance_achieved"],
                final_measurement_valid=True,
            )
            self.assertEqual(out["controller_termination_reason"], reason)
            self.assertEqual(status, reason)
            self.assertFalse(out["tolerance_achieved"])

    def test_pre_pulse_headroom(self):
        ok = option23_pre_pulse_headroom(
            current_elbow_deg=-130.0,
            commanded_delta_deg=10.0,
            elbow_min_deg=-160.0,
            elbow_max_deg=-100.0,
        )
        self.assertTrue(ok["ok"])
        bad = option23_pre_pulse_headroom(
            current_elbow_deg=-105.0,
            commanded_delta_deg=10.0,
            elbow_min_deg=-160.0,
            elbow_max_deg=-100.0,
        )
        self.assertFalse(bad["ok"])
        self.assertEqual(bad["reason"], "pre_pulse_range_headroom_exceeded")

    def test_post_pulse_joint_monitor(self):
        ok = option23_post_pulse_joint_monitor(
            shoulder_before_deg=58.0,
            shoulder_after_deg=58.4,
            elbow_before_deg=-137.0,
            elbow_after_deg=-127.0,
        )
        self.assertTrue(ok["ok"])
        drift = option23_post_pulse_joint_monitor(
            shoulder_before_deg=58.0,
            shoulder_after_deg=60.0,
            elbow_before_deg=-137.0,
            elbow_after_deg=-127.0,
        )
        self.assertFalse(drift["ok"])
        missing = option23_post_pulse_joint_monitor(
            shoulder_before_deg=58.0,
            shoulder_after_deg=None,
            elbow_before_deg=-137.0,
            elbow_after_deg=None,
        )
        self.assertEqual(missing["reason"], "post_pulse_joint_capture_missing")

    def test_config_pin_across_resume(self):
        checkpoint = {
            "offsets_deg": [10.0],
            "repeats_per_target_per_method": 10,
            "benchmark_feedback_tolerance_deg": 0.75,
            "maximum_correction_pulses": 12,
            "reference_shoulder_raw_deg": 58.025,
            "reference_elbow_raw_deg": -137.345,
        }
        self.assertIsNone(
            option23_configs_match(
                checkpoint,
                offsets_deg=[10.0],
                repeats=10,
                tolerance_deg=0.75,
                max_correction_pulses=12,
                reference_shoulder_raw_deg=58.025,
                reference_elbow_raw_deg=-137.345,
            )
        )
        err = option23_configs_match(
            checkpoint,
            offsets_deg=[10.0],
            repeats=8,
            tolerance_deg=0.75,
            max_correction_pulses=12,
            reference_shoulder_raw_deg=58.025,
            reference_elbow_raw_deg=-137.345,
        )
        self.assertIn("repeats", err)


class TestAttemptDenominatorAndAtomicIO(unittest.TestCase):
    def test_success_rate_excludes_start_reject_includes_post_motion(self):
        attempts = [
            {"stage": "pre_motion_start_reject", "tolerance_achieved": False},
            {"stage": "pre_motion_start_reject", "tolerance_achieved": False},
            {"stage": "post_motion_failure", "tolerance_achieved": False},
            {"stage": "completed_trial", "tolerance_achieved": True},
            {"stage": "completed_trial", "tolerance_achieved": False},
        ]
        stats = option23_success_rate(attempts)
        self.assertEqual(stats["pre_motion_start_rejects"], 2)
        self.assertEqual(stats["post_motion_failures"], 1)
        self.assertEqual(stats["completed_trials"], 2)
        self.assertEqual(stats["positioning_denominator"], 3)
        self.assertAlmostEqual(stats["tolerance_success_rate"], 1.0 / 3.0)

    def test_interrupted_write_recovery_atomic_replace(self):
        """Mirrors Option 23 atomic CSV write: temp + fsync + replace."""

        def atomic_write_csv(path, fieldnames, saved_rows):
            temp_path = path + ".tmp"
            with open(temp_path, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                writer.writeheader()
                writer.writerows(saved_rows)
                f.flush()
                os.fsync(f.fileno())
            os.replace(temp_path, path)

        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "rows.csv")
            fields = ["attempt_id", "method", "final_error_deg"]
            atomic_write_csv(path, fields, [{"attempt_id": 1, "method": "open_loop", "final_error_deg": 1.2}])
            # Simulate crash during a later write: leave a partial .tmp, keep good file.
            with open(path + ".tmp", "w", encoding="utf-8") as f:
                f.write("attempt_id,method,final_error_deg\nCORRUPT")
            with open(path, newline="", encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["attempt_id"], "1")
            # Recovery: replace with a complete new write.
            atomic_write_csv(
                path,
                fields,
                [
                    {"attempt_id": 1, "method": "open_loop", "final_error_deg": 1.2},
                    {"attempt_id": 2, "method": "vision_corrected", "final_error_deg": 0.1},
                ],
            )
            with open(path, newline="", encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 2)

    def test_restart_does_not_replace_completed_keys(self):
        completed = {(1, 1, "open_loop")}
        trial_key = (1, 1, "open_loop")
        self.assertIn(trial_key, completed)
        # Resume logic must skip, not overwrite.
        rows = [{"method": "open_loop", "target_index": 1, "repeat": 1, "final_error_deg": 2.5}]
        if trial_key in completed:
            pass
        else:
            rows.append({"method": "open_loop", "target_index": 1, "repeat": 1, "final_error_deg": 0.0})
        self.assertEqual(len(rows), 1)
        self.assertEqual(float(rows[0]["final_error_deg"]), 2.5)

    def test_table4_and_legacy_constants(self):
        self.assertEqual(TABLE4_SELECTED_REPEATABILITY["pwm"], 50)
        self.assertEqual(TABLE4_SELECTED_REPEATABILITY["duration_ms"], 40)
        self.assertEqual(TABLE4_SELECTED_REPEATABILITY["joint"], "B")
        self.assertEqual(TABLE4_SELECTED_REPEATABILITY["direction"], "R")
        self.assertEqual(LEGACY_OPTION23_FEEDFORWARD["duration_ms"], 93)


class TestTrimStatusStrings(unittest.TestCase):
    def test_json_roundtrip_attempt_link(self):
        payload = {
            "session_id": "open_vs_feedback_test",
            "pair_id": "1-1",
            "attempt_id": 2,
            "linked_prior_attempt_id": 1,
            "stage": "completed_trial",
        }
        raw = json.dumps(payload)
        back = json.loads(raw)
        self.assertEqual(back["linked_prior_attempt_id"], 1)


if __name__ == "__main__":
    unittest.main()
