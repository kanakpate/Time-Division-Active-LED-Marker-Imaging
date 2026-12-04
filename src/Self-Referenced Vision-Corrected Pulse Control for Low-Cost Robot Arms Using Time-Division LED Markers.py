"""
Three-marker, single-camera closed-loop controller.

Markers
-------
C = fixed base/shoulder-pivot marker
B = elbow marker
A = wrist marker

The measured geometry is self-referenced in every cycle:
  shoulder direction = base -> elbow
  forearm direction  = elbow -> wrist
  elbow angle        = forearm direction - shoulder direction

The ESP32 sketch MotorCal11_conti_holding_torque.ino is required
(pulses P..., continuous FA/RB, holding H..., LEDs A/B/C/0).
Important: standard ESP32 GPIO35 is input-only; the sketch uses GPIO25 for LED C.
"""

import csv
import json
import math
import os
import sys
import time
from datetime import datetime
import inspect
# Windows terminals often default to cp1252; avoid crashes on status symbols.
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
if hasattr(sys.stderr, "reconfigure"):
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")

import cv2
import numpy as np
import serial
from serial.tools import list_ports

from option23_metrics import (
    LEGACY_OPTION23_FEEDFORWARD,
    OPTION23_PROTOCOL_VERSION,
    TABLE4_SELECTED_REPEATABILITY,
    option23_apply_final_verification_status,
    option23_configs_match,
    option23_finalize_trial_outcome,
    option23_post_pulse_joint_monitor,
    option23_pre_pulse_headroom,
    option23_success_rate,
)

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
# ---------- User configuration ----------
CAMERA_ID = 0
SERIAL_PORT = "COM6"          # Change to the ESP32 port shown by Arduino IDE / Device Manager.
BAUD_RATE = 115200
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
FRAME_TIME = 0.15
BACKGROUND_SETTLE = 0.12
CALIBRATION_FILE = os.path.join(BASE_DIR, "vision_3led_reference_calibration.json")
CAMERA_PLANE_CALIBRATION_FILE = os.path.join(BASE_DIR, "camera_plane_led_calibration.json")
DATA_FOLDER = os.path.join(BASE_DIR, "experiment_data")
MIDPOINT_FOLDER = os.path.join(BASE_DIR, "mid point")
os.makedirs(DATA_FOLDER, exist_ok=True)
os.makedirs(MIDPOINT_FOLDER, exist_ok=True)

# Motor-pulse tuning: test unloaded first.
PULSE_MIN_MS = 80
PULSE_MAX_MS = 180
PULSE_MS_PER_DEG = 4.0
# Allow the arm, camera exposure and LED identification to settle before the
# post-pulse measurement.  This is deliberately conservative for Options 16/23.
SETTLE_AFTER_PULSE = 0.80
MIN_COMMAND_SPEED = 50

# Vision-supervised holding mode. The motors are NEVER continuously energised.
# The camera checks the pose; only when gravity/backlash causes an error outside
# HOLD_DEADBAND_DEG does it apply one short corrective pulse and measure again.
AUTO_HOLD_AFTER_SUCCESS = True
AUTO_HOLD_SECONDS = 8.0       # short initial hold period after an automatic move
HOLD_DEADBAND_DEG = 2.5       # no motor action within this band
HOLD_MIN_SPEED = 50            # shoulder may need more than normal motion threshold
HOLD_MAX_SPEED = 75
HOLD_PULSE_MIN_MS = 45
HOLD_PULSE_MAX_MS = 140
HOLD_PULSE_MS_PER_DEG = 4.0
HOLD_SETTLE_SECONDS = 0.18
HOLD_MAX_LOST_CYCLES = 3
HOLD_CONFIRM_CYCLES = 2       # same-direction drift must be seen twice before a correction
HOLD_COOLDOWN_SECONDS = 0.35  # allow the arm and camera image to settle after a correction
HOLD_MAX_CORRECTIONS = 12     # safety limit for one hold session
HOLD_MEASUREMENT_CYCLES = 1   # lighter vision loop while holding (moves still use MEASUREMENT_CYCLES)
HOLD_MEASUREMENT_MIN_VALID = 1
HOLD_POSE_HOLDOVER_SECONDS = 0.8  # tolerate a brief marker dropout before aborting hold mode

# Live view overlay: per-marker background, multi-sample median, temporal filter.
LIVE_DETECT_SAMPLES = 3
LIVE_DETECT_INTERVAL = 3.0      # seconds between automatic LED re-locations
LIVE_POSITION_DEADBAND_PX = 6    # ignore tiny moves when arm is still
LIVE_STABILITY_WINDOW = 4        # median over this many consecutive scans
LIVE_STABILITY_OUTLIER_PX = 10   # drop stray readings before averaging

# Gravity-compensated elbow oscillation: PRB=up (against gravity), PFB=down (with gravity).
GRAVITY_OSC_CYCLES = 5
GRAVITY_HOLD_SECONDS = 5.0
GRAVITY_ANGLE_TOLERANCE = 2.5
GRAVITY_PULSE_MAX_STEPS = 12
GRAVITY_UP_PULSE = {"direction": "R", "speed": 50, "duration_ms": 100}   # PRB50,100
GRAVITY_DOWN_PULSE = {"direction": "F", "speed": 50, "duration_ms": 30}   # PFB50,30
GRAVITY_DURATION_STEP_MS = 8
GRAVITY_SPEED_STEP = 3
GRAVITY_MAX_DURATION_MS = 220
GRAVITY_MIN_DURATION_MS = 15
GRAVITY_MAX_SPEED = 80
GRAVITY_MIN_SPEED = 35

# Auto-calibrated feedback control PoC (menu option 16).
PULSE_MODEL_FILE = os.path.join(BASE_DIR, "elbow_pulse_model.json")
POC_CYCLES = 5
POC_HOLD_SECONDS = 5.0
PROBE_SPEED = 50
PROBE_START_MS = 25
PROBE_STEP_MS = 15
PROBE_MAX_MS = 160
PROBE_MIN_DELTA_DEG = 0.8
PROBE_REQUIRED_VALID_SAMPLES = 3
PROBE_MAX_SHOULDER_DELTA_DEG = 1.5
PROBE_SIGN_CONSISTENCY_FRACTION = 1.0
POC_FEEDFORWARD_TOLERANCE_DEG = 1.5
# Publication benchmark (option 23) uses its own evidence-based tolerance.
# Option 11 stationary repeatability: elbow SD = 0.22 deg; 3*SD = 0.66 deg,
# rounded upward to the practical acceptance band below.  Do not reuse the
# wider option-16 PoC tolerance for the open-loop/closed-loop comparison.
BENCHMARK_FEEDBACK_TOLERANCE_DEG = 0.75
BENCHMARK_TOLERANCE_BASIS = "Option 11 elbow SD=0.22 deg; 3sigma=0.66 deg; rounded up"
BENCHMARK_MAX_CORRECTION_PULSES = 12
BENCHMARK_POST_PULSE_VISION_RETRIES = 3
# Option 23 publication benchmark: repeat one safe +10-degree elbow movement.
# With the default 10 repetitions this produces 10 open-loop and 10
# vision-corrected movement trials (20 movement trials total).  A 0-degree
# stationary row and the unsafe +20...+90 sweep are intentionally excluded.
BENCHMARK_CIRCULAR_OFFSETS_DEG = [10.0]
# Shoulder drift limit used when documenting / checking post-pulse joint monitor.
BENCHMARK_POST_PULSE_MAX_SHOULDER_DELTA_DEG = 1.5
CAMERA_PLANE_ALIGNMENT_MAX_PX = 10.0
CAMERA_PLANE_BASELINE_REL_TOL = 0.03
POC_GAIN_MIN_DEG_PER_MS = 0.03
POC_GAIN_MAX_DEG_PER_MS = 0.60
POC_GAIN_FALLBACK_DEG_PER_MS = 0.13
POC_FINAL_PARAMS_FILE = os.path.join(BASE_DIR, "poc_final_parameters.json")
ARM_LIMITS_FILE = os.path.join(BASE_DIR, "arm_limit_map.json")
LIMIT_MAP_MARGIN_DEG = 3.0
LIMIT_MAP_FAST_CYCLES = 1
LIMIT_WARNING_MARGIN_DEG = 3.0
POC_FEEDFORWARD_SCALE = 0.70
POC_MAX_FEEDFORWARD_MS = 120
POC_MIN_TRIM_MS = 40
POC_OPPOSITE_CONFIRM_COUNT = 2
POC_VISION_FAILURE_LIMIT = 3
POC_REMEASURE_ATTEMPTS = 3

# Robust vision: a single TDM cycle can be disturbed by glare, LED switching, or a buffered frame.
# The controller therefore uses several complete C→A→B→background cycles and accepts only
# geometrically plausible samples.
MEASUREMENT_CYCLES = 3
MIN_VALID_CYCLES = 2
MEASUREMENT_RETRY_DELAY = 0.08
MAX_LINK_LENGTH_REL_ERROR = 0.25   # normal controller tolerance during steady-state measurement
MAX_LINK_LENGTH_REL_ERROR_MOTION = 0.40  # looser threshold when the arm is moving

# Paper-quality stationary validation thresholds (options 1, 9 and 11).
CALIBRATION_REPEAT_ANGLE_TOL_DEG = 1.5
CALIBRATION_REPEAT_LINK_REL_TOL = 0.05
CALIBRATION_MIN_ACCEPTED_REPEATS = 3
STATIC_LINK_REL_TOL = 0.05
STATIC_ANGLE_MAD_Z = 3.5
STATIC_MIN_ACCEPTANCE_RATE = 0.80
STATIC_PASS_SHOULDER_SD_DEG = 1.0
STATIC_PASS_ELBOW_SD_DEG = 0.7
STATIC_PASS_LINK_SD_PX = 2.0
GEOMETRY_VALIDATION_SAMPLES = 5
GEOMETRY_PASS_MAX_REL_DEV = 0.05
GEOMETRY_PASS_LINK_SD_PX = 2.0

# Motor labels: A drives shoulder, B drives elbow.
# These directions are aligned with the successful PRB/PFB pulse model used in option 16.

# DIR_MAP = {
#     "A": {"inc": "R", "dec": "F"},
#     "B": {"inc": "F", "dec": "R"},   # R = up (increase), F = down (decrease) # B: R=physical up/angle decrease; F=physical down/angle increase
# }

DIR_MAP = {
    "A": {"inc": "R", "dec": "F"},
    # Bench-test default for the current elbow wiring.  Option 16 verifies both
    # physical commands and overwrites this mapping from measured signed motion.
    "B": {"inc": "F", "dec": "R"},
}
# Marker label
# s sent to the ESP32.
MARKER_BASE = "C"
MARKER_ELBOW = "B"  # Physical wiring: B is the elbow LED
MARKER_WRIST = "A"  # Physical wiring: A is the wrist LED

# Calibration is a single known physical pose; it converts camera directions
# into the user's joint-angle convention.
CALIBRATION = {"calibrated": False}
ARM_LIMITS = {"active": False}
home = None
arduino = None
cap = None
LAST_CAPTURE_FRAMES = {}


def wrap_deg(angle):
    """Return equivalent angle in [-180, 180)."""
    arr = np.asarray(angle)
    if arr.shape == ():
        return (float(arr) + 180.0) % 360.0 - 180.0
    return (arr + 180.0) % 360.0 - 180.0


def circular_mean_deg(values):
    if not values:
        return None
    radians = np.radians(values)
    return math.degrees(math.atan2(float(np.mean(np.sin(radians))), float(np.mean(np.cos(radians)))))


def circular_median_deg(values):
    """Robust circular centre chosen from the observed values."""
    values = [float(v) for v in values]
    if not values:
        return None
    return min(values, key=lambda c: sum(abs(wrap_deg(v - c)) for v in values))


def mad_inlier_mask(values, z_limit=3.5, floor=1e-6):
    """Return a robust median-absolute-deviation inlier mask."""
    arr = np.asarray(values, dtype=float)
    if arr.size == 0:
        return np.zeros(0, dtype=bool)
    med = float(np.median(arr))
    abs_dev = np.abs(arr - med)
    mad = float(np.median(abs_dev))
    if mad <= floor:
        return abs_dev <= max(floor, 1e-3)
    robust_z = 0.67448975 * abs_dev / mad
    return robust_z <= float(z_limit)


def circular_tolerance_mask(values, tolerance_deg):
    centre = circular_median_deg(values)
    return np.asarray([abs(wrap_deg(float(v) - centre)) <= tolerance_deg for v in values], dtype=bool), centre


def save_calibration():
    with open(CALIBRATION_FILE, "w", encoding="utf-8") as f:
        json.dump(CALIBRATION, f, indent=2)
    print(f"✓ Calibration saved: {CALIBRATION_FILE}")
    refresh_arm_limits_calibrated()


def load_calibration():
    global CALIBRATION
    if not os.path.exists(CALIBRATION_FILE):
        return
    try:
        with open(CALIBRATION_FILE, "r", encoding="utf-8") as f:
            loaded = json.load(f)
        if isinstance(loaded, dict):
            CALIBRATION = loaded
            print(f"✓ Calibration loaded: {CALIBRATION_FILE}")
            refresh_arm_limits_calibrated()
    except (OSError, json.JSONDecodeError) as exc:
        print(f"⚠️ Could not load calibration: {exc}")


def send_command(command, pause=0.02):
    arduino.write((command + "\n").encode("ascii"))
    arduino.flush()
    if pause:
        time.sleep(pause)


def stop_all_motors():
    send_command("S")


def capture_frame(flush_frames=2):
    frame = None
    for _ in range(max(1, flush_frames)):
        ok, frame = cap.read()
        if not ok:
            return None
    return frame


def save_rejected_cycle_images(timestamp, reason):
    """Save one on-frame and background per marker to DATA_FOLDER for offline analysis."""
    try:
        os.makedirs(DATA_FOLDER, exist_ok=True)
        for marker in (MARKER_BASE, MARKER_ELBOW, MARKER_WRIST):
            frames = LAST_CAPTURE_FRAMES.get(marker)
            if not frames:
                continue
            bg = frames.get("background")
            on_frames = frames.get("on_frames") or []
            # save background
            if bg is not None:
                fname_bg = os.path.join(DATA_FOLDER, f"rejected_{timestamp}_{marker}_{reason}_background.png")
                try:
                    cv2.imwrite(fname_bg, bg)
                except Exception:
                    pass
            # save first on-frame if available
            if on_frames:
                of = on_frames[0]
                fname_on = os.path.join(DATA_FOLDER, f"rejected_{timestamp}_{marker}_{reason}_on.png")
                try:
                    cv2.imwrite(fname_on, of)
                except Exception:
                    pass
        # write a small text log
        logname = os.path.join(DATA_FOLDER, f"rejected_{timestamp}_{reason}.txt")
        try:
            with open(logname, "w", encoding="utf-8") as f:
                f.write(f"reason: {reason}\n")
                f.write(f"timestamp: {timestamp}\n")
                for m in (MARKER_BASE, MARKER_ELBOW, MARKER_WRIST):
                    frames = LAST_CAPTURE_FRAMES.get(m)
                    f.write(f"marker {m}: present_frames={bool(frames)}\n")
        except Exception:
            pass
    except Exception:
        return


def find_led_centroid(image, threshold=25, min_area=3):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    _, binary = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY)
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < min_area:
        return None
    moments = cv2.moments(contour)
    if moments["m00"] == 0:
        return None
    return float(moments["m10"] / moments["m00"]), float(moments["m01"] / moments["m00"])


def difference_centroid(on_frame, background, threshold=25, min_diff=150):
    if on_frame is None or background is None:
        return None
    diff = cv2.subtract(on_frame, background)
    gray_diff = cv2.cvtColor(diff, cv2.COLOR_BGR2GRAY)
    if int(np.max(gray_diff)) < min_diff:
        return None

    for thr in (max(10, threshold - 10), threshold, min(255, threshold + 10)):
        _, binary = cv2.threshold(gray_diff, thr, 255, cv2.THRESH_BINARY)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        contour = max(contours, key=cv2.contourArea)
        if cv2.contourArea(contour) < 3:
            continue
        moments = cv2.moments(contour)
        if moments["m00"] == 0:
            continue
        return float(moments["m10"] / moments["m00"]), float(moments["m01"] / moments["m00"])
    return None


def capture_marker_centroid(marker, samples=3, threshold=25, min_diff=150):
    """Capture one marker after selecting it, then subtract an all-LED-off frame."""
    send_command(marker)
    time.sleep(FRAME_TIME)
    on_frames = [capture_frame() for _ in range(samples)]

    send_command("0")
    time.sleep(BACKGROUND_SETTLE)
    background = capture_frame()

    points = []
    for frame in on_frames:
        point = difference_centroid(frame, background, threshold=threshold, min_diff=min_diff)
        if point is not None:
            points.append(point)
    # store the raw frames for possible debugging / rejected-cycle dumps
    try:
        LAST_CAPTURE_FRAMES[marker] = {"on_frames": on_frames, "background": background}
    except Exception:
        pass
    if not points:
        return None
    arr = np.asarray(points, dtype=float)
    return float(np.mean(arr[:, 0])), float(np.mean(arr[:, 1]))


def vector_angle_deg(origin, endpoint):
    """Camera-plane direction in mathematical coordinates (x right, y upward)."""
    dx = endpoint[0] - origin[0]
    dy = -(endpoint[1] - origin[1])  # image y grows downward
    return math.degrees(math.atan2(dy, dx))


def raw_angles_from_points(base, elbow, wrist):
    """Return raw shoulder and elbow-relative angles plus link lengths."""
    shoulder_raw = vector_angle_deg(base, elbow)
    forearm_raw = vector_angle_deg(elbow, wrist)
    elbow_raw = wrap_deg(forearm_raw - shoulder_raw)
    l_upper = math.hypot(elbow[0] - base[0], elbow[1] - base[1])
    l_fore = math.hypot(wrist[0] - elbow[0], wrist[1] - elbow[1])
    return shoulder_raw, elbow_raw, l_upper, l_fore


def calibrated_angles_from_points(base, elbow, wrist):
    shoulder_raw, elbow_raw, l_upper, l_fore = raw_angles_from_points(base, elbow, wrist)
    if not CALIBRATION.get("calibrated", False):
        return shoulder_raw, elbow_raw, {"upper_length_px": l_upper, "fore_length_px": l_fore,
                                         "shoulder_raw_deg": shoulder_raw, "elbow_raw_deg": elbow_raw,
                                         "used_raw_angles": True}
    # Apply optional two-pose affine correction if present
    if CALIBRATION.get("use_affine", False) and "affine" in CALIBRATION:
        a_s, b_s = CALIBRATION["affine"]["shoulder"]
        a_e, b_e = CALIBRATION["affine"]["elbow"]
        shoulder = float(a_s * shoulder_raw + b_s)
        elbow_angle = float(a_e * elbow_raw + b_e)
    else:
        shoulder = wrap_deg(shoulder_raw + float(CALIBRATION.get("shoulder_offset_deg", 0.0)))
        elbow_angle = wrap_deg(elbow_raw + float(CALIBRATION.get("elbow_offset_deg", 0.0)))
    return shoulder, elbow_angle, {"upper_length_px": l_upper, "fore_length_px": l_fore,
                                   "shoulder_raw_deg": shoulder_raw, "elbow_raw_deg": elbow_raw}


def link_geometry_is_plausible(upper_length_px, fore_length_px, motion=False):
    """Reject clear marker swaps/occlusions using calibrated link lengths."""
    if not CALIBRATION.get("calibrated", False):
        return True, "not calibrated"
    ref_upper = float(CALIBRATION.get("upper_length_px_mean", 0.0))
    ref_fore = float(CALIBRATION.get("fore_length_px_mean", 0.0))
    if ref_upper <= 1.0 or ref_fore <= 1.0:
        return True, "no reference lengths"
    eu = abs(upper_length_px - ref_upper) / ref_upper
    ef = abs(fore_length_px - ref_fore) / ref_fore
    tolerance = MAX_LINK_LENGTH_REL_ERROR_MOTION if motion else MAX_LINK_LENGTH_REL_ERROR
    if eu > tolerance or ef > tolerance:
        return False, f"link-length change too large (upper={100*eu:.1f}%, forearm={100*ef:.1f}%)"
    return True, "ok"


def capture_tdm_cycle(cycles=MEASUREMENT_CYCLES, min_valid=None, motion=False):
    """Robust C→A→B TDM measurement using median geometry over several valid cycles.

    Motors must be OFF throughout. A cycle is rejected if a marker is missing or the
    apparent rigid-link lengths are inconsistent with the calibration geometry.
    """
    if min_valid is None:
        min_valid = MIN_VALID_CYCLES
    observations = []
    rejected = []
    for _ in range(max(1, int(cycles))):
        base = capture_marker_centroid(MARKER_BASE)
        elbow = capture_marker_centroid(MARKER_ELBOW)
        wrist = capture_marker_centroid(MARKER_WRIST)
        if base is None or elbow is None or wrist is None:
            rejected.append("missing marker")
            # save frames for offline debugging
            try:
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                reason = "missing_marker"
                save_rejected_cycle_images(timestamp, reason)
            except Exception:
                pass
            time.sleep(MEASUREMENT_RETRY_DELAY)
            continue

        shoulder, elbow_angle, diagnostics = calibrated_angles_from_points(base, elbow, wrist)
        # During calibration this function is not used; in normal use shoulder/elbow are valid.
        if shoulder is None or elbow_angle is None:
            rejected.append("not calibrated")
            try:
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                save_rejected_cycle_images(timestamp, "not_calibrated")
            except Exception:
                pass
            time.sleep(MEASUREMENT_RETRY_DELAY)
            continue
        plausible, reason = link_geometry_is_plausible(
            diagnostics["upper_length_px"], diagnostics["fore_length_px"], motion=motion
        )
        if not plausible:
            rejected.append(reason)
            try:
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                save_rejected_cycle_images(timestamp, reason.replace(' ', '_').replace('%','pct'))
            except Exception:
                pass
            time.sleep(MEASUREMENT_RETRY_DELAY)
            continue

        observations.append({
            "shoulder": shoulder,
            "elbow_angle": elbow_angle,
            "base": base,
            "elbow": elbow,
            "wrist": wrist,
            **diagnostics,
        })
        time.sleep(MEASUREMENT_RETRY_DELAY)

    if len(observations) < min_valid:
        return None, None, {
            "base": None, "elbow": None, "wrist": None,
            "valid_cycles": len(observations), "requested_cycles": cycles,
            "rejected_cycles": rejected,
        }

    def median_point(key):
        values = np.asarray([o[key] for o in observations], dtype=float)
        return float(np.median(values[:, 0])), float(np.median(values[:, 1]))

    shoulder = circular_mean_deg([o["shoulder"] for o in observations])
    elbow_angle = circular_mean_deg([o["elbow_angle"] for o in observations])
    warn_if_near_limit(shoulder, elbow_angle)
    diag = {
        "base": median_point("base"),
        "elbow": median_point("elbow"),
        "wrist": median_point("wrist"),
        "upper_length_px": float(np.median([o["upper_length_px"] for o in observations])),
        "fore_length_px": float(np.median([o["fore_length_px"] for o in observations])),
        "shoulder_raw_deg": circular_mean_deg([o["shoulder_raw_deg"] for o in observations]),
        "elbow_raw_deg": circular_mean_deg([o["elbow_raw_deg"] for o in observations]),
        "valid_cycles": len(observations),
        "requested_cycles": int(cycles),
        "rejected_cycles": rejected,
        "calibrated": CALIBRATION.get("calibrated", False),
        "geometry_status": "ok" if CALIBRATION.get("calibrated", False) else "raw angles",
    }
    return shoulder, elbow_angle, diag


def capture_raw_angles_fast():
    """One lightweight TDM read returning raw shoulder/elbow image-plane angles."""
    base = capture_marker_centroid(MARKER_BASE, samples=LIMIT_MAP_FAST_CYCLES, min_diff=120)
    elbow = capture_marker_centroid(MARKER_ELBOW, samples=LIMIT_MAP_FAST_CYCLES, min_diff=120)
    wrist = capture_marker_centroid(MARKER_WRIST, samples=LIMIT_MAP_FAST_CYCLES, min_diff=120)
    if base is None or elbow is None or wrist is None:
        return None, None, None, None, None, None
    shoulder_raw, elbow_raw, upper_px, fore_px = raw_angles_from_points(base, elbow, wrist)
    diag = {
        "base": base, "elbow": elbow, "wrist": wrist,
        "upper_length_px": upper_px, "fore_length_px": fore_px,
    }
    return shoulder_raw, elbow_raw, base, elbow, wrist, diag


def save_arm_limits(limits):
    with open(ARM_LIMITS_FILE, "w", encoding="utf-8") as f:
        json.dump(limits, f, indent=2)
    print(f"✓ Arm limit map saved: {ARM_LIMITS_FILE}")


def load_arm_limits():
    global ARM_LIMITS
    if not os.path.exists(ARM_LIMITS_FILE):
        ARM_LIMITS = {"active": False}
        return
    try:
        with open(ARM_LIMITS_FILE, "r", encoding="utf-8") as f:
            loaded = json.load(f)
        if isinstance(loaded, dict) and loaded.get("active"):
            ARM_LIMITS = loaded
            refresh_arm_limits_calibrated()
            print(f"✓ Arm limit map loaded: {ARM_LIMITS_FILE}")
    except (OSError, json.JSONDecodeError) as exc:
        print(f"⚠️ Could not load arm limits: {exc}")
        ARM_LIMITS = {"active": False}


def raw_to_calibrated_angle(motor, raw_angle):
    if not CALIBRATION.get("calibrated", False):
        return float(raw_angle)
    if CALIBRATION.get("use_affine", False) and "affine" in CALIBRATION:
        key = "shoulder" if motor == "A" else "elbow"
        a, b = CALIBRATION["affine"][key]
        return wrap_deg(float(a) * float(raw_angle) + float(b))
    if motor == "A":
        return wrap_deg(float(raw_angle) + float(CALIBRATION.get("shoulder_offset_deg", 0.0)))
    return wrap_deg(float(raw_angle) + float(CALIBRATION.get("elbow_offset_deg", 0.0)))


def calibrated_to_raw_angle(motor, cal_angle):
    if not CALIBRATION.get("calibrated", False):
        return float(cal_angle)
    if CALIBRATION.get("use_affine", False) and "affine" in CALIBRATION:
        key = "shoulder" if motor == "A" else "elbow"
        a, b = CALIBRATION["affine"][key]
        if abs(float(a)) < 1e-12:
            raise ValueError(f"Invalid {key} affine calibration: scale is zero")
        return wrap_deg((float(cal_angle) - float(b)) / float(a))
    if motor == "A":
        return wrap_deg(float(cal_angle) - float(CALIBRATION.get("shoulder_offset_deg", 0.0)))
    return wrap_deg(float(cal_angle) - float(CALIBRATION.get("elbow_offset_deg", 0.0)))


def refresh_arm_limits_calibrated():
    """Convert raw limit envelope to calibrated shoulder/elbow bounds for control."""
    if not ARM_LIMITS.get("active"):
        return
    ARM_LIMITS["A_min"] = raw_to_calibrated_angle("A", ARM_LIMITS["shoulder_raw_min"])
    ARM_LIMITS["A_max"] = raw_to_calibrated_angle("A", ARM_LIMITS["shoulder_raw_max"])
    ARM_LIMITS["B_min"] = raw_to_calibrated_angle("B", ARM_LIMITS["elbow_raw_min"])
    ARM_LIMITS["B_max"] = raw_to_calibrated_angle("B", ARM_LIMITS["elbow_raw_max"])


def arm_limits_summary_line():
    if not ARM_LIMITS.get("active"):
        return "Arm limits: not mapped (run option 0 before calibration)"
    if CALIBRATION.get("calibrated", False):
        return (f"Arm limits: shoulder [{ARM_LIMITS['A_min']:.1f}, {ARM_LIMITS['A_max']:.1f}]°  "
                f"elbow [{ARM_LIMITS['B_min']:.1f}, {ARM_LIMITS['B_max']:.1f}]°")
    return (f"Arm limits (raw): shoulder [{ARM_LIMITS['shoulder_raw_min']:.1f}, "
            f"{ARM_LIMITS['shoulder_raw_max']:.1f}]°  elbow [{ARM_LIMITS['elbow_raw_min']:.1f}, "
            f"{ARM_LIMITS['elbow_raw_max']:.1f}]°")


def get_limit_bounds_for_motor(motor):
    """Return the active limit bounds for a motor in the current coordinate convention."""
    if not ARM_LIMITS.get("active"):
        return None, None
    if CALIBRATION.get("calibrated", False):
        return ARM_LIMITS.get(f"{motor}_min"), ARM_LIMITS.get(f"{motor}_max")
    if motor == "A":
        return ARM_LIMITS.get("shoulder_raw_min"), ARM_LIMITS.get("shoulder_raw_max")
    return ARM_LIMITS.get("elbow_raw_min"), ARM_LIMITS.get("elbow_raw_max")


def warn_if_near_limit(shoulder_angle, elbow_angle):
    """Print a one-line warning if the current pose is close to the mapped hard limits."""
    if not ARM_LIMITS.get("active"):
        return

    warnings = []
    for motor, angle in (("A", shoulder_angle), ("B", elbow_angle)):
        if angle is None:
            continue
        lo, hi = get_limit_bounds_for_motor(motor)
        if lo is None or hi is None:
            continue
        lo, hi = float(lo), float(hi)
        if lo <= hi:
            near_lo = abs(angle - lo) <= LIMIT_WARNING_MARGIN_DEG
            near_hi = abs(angle - hi) <= LIMIT_WARNING_MARGIN_DEG
        else:
            near_lo = near_hi = False
        if near_lo or near_hi:
            label = "shoulder" if motor == "A" else "elbow"
            warnings.append(f"{label}={angle:.1f}° near [{lo:.1f}, {hi:.1f}]°")

    if warnings:
        print(f"  ⚠️ Near limit: {'; '.join(warnings)}")


def clamp_motor_angle(motor, angle_deg):
    """Clamp a target angle to the mapped envelope. Returns (angle, was_clipped)."""
    lo, hi = get_limit_bounds_for_motor(motor)
    if lo is None or hi is None:
        return float(angle_deg), False
    lo, hi = float(lo), float(hi)
    if lo <= hi:
        clamped = float(np.clip(angle_deg, lo, hi))
    else:
        clamped = float(angle_deg)
    return clamped, abs(clamped - float(angle_deg)) > 1e-6


def clamp_pose_targets(targets):
    """Clamp shoulder/elbow targets; warn when clipped."""
    clamped = {}
    for motor, angle in targets.items():
        if motor not in ("A", "B"):
            continue
        new_angle, clipped = clamp_motor_angle(motor, float(angle))
        if clipped:
            label = "shoulder" if motor == "A" else "elbow"
            print(f"  ⚠️ {label} target {angle:.2f}° clipped to within-limit {new_angle:.2f}°")
        clamped[motor] = new_angle
    return clamped


def prompt_manual_pose(hint):
    """Prompt for a manual arm pose, allowing inline motor commands."""
    while True:
        answer = input(
            f"\n{hint}\n  Motors OFF, place arm, press Enter ...\n"
            "  Or type M to open SF/SR/EU/ED motor panel: "
        ).strip().upper()
        if answer == "M":
            motor_jog_panel()
            continue
        if answer == "":
            return True
        print("  Enter = capture pose, M = motor panel, or Ctrl+C to abort.")


def motor_jog_panel(default_speed=50, default_duration_ms=80,
                    with_live_preview=False, target_shoulder_raw=None, target_elbow_raw=None):
    """Popup panel: SF / SR / EU / ED buttons with duration textboxes (ms).

    SF = Shoulder Forward (PFA), SR = Shoulder Reverse (PRA),
    EU = Elbow Up (PRB), ED = Elbow Down (PFB).

    Note: do not open a second camera from live view — use keys 1/2/3/4 there instead.
    with_live_preview is ignored (kept for call-site compatibility).
    """
    try:
        import tkinter as tk
        from tkinter import ttk, messagebox
    except ImportError:
        print("✗ tkinter not available; falling back to text motor commands.")
        manual_motor_control()
        return

    print("\nMotor jog panel open. Close the window when finished.")
    print("  Tip: for mid-point with live dS/dE, use option 1 → L, then keys 1/2/3/4.")

    root = tk.Tk()
    root.title("Motor Jog — SF / SR / EU / ED")
    root.attributes("-topmost", True)
    root.resizable(False, False)

    actions = [
        ("SF", "A", "F", "Shoulder Forward"),
        ("SR", "A", "R", "Shoulder Reverse"),
        ("EU", "B", "R", "Elbow Up"),
        ("ED", "B", "F", "Elbow Down"),
        # actions = [
        # ("SF", "A", "F", "Shoulder Forward"),
        # ("SR", "A", "R", "Shoulder Reverse"),
        # ("EU", "B", "R", "Elbow Up / angle decrease"),
        # ("ED", "B", "F", "Elbow Down / angle increase"),
        ]
    

    status_var = tk.StringVar(value="Ready — enter pulse duration (ms), then press a button")
    speed_var = tk.StringVar(value=str(default_speed))
    duration_vars = {key: tk.StringVar(value=str(default_duration_ms)) for key, *_ in actions}

    def parse_positive_int(text, name, lo, hi):
        try:
            value = int(str(text).strip())
        except (TypeError, ValueError):
            raise ValueError(f"{name} must be an integer") from None
        if not lo <= value <= hi:
            raise ValueError(f"{name} must be between {lo} and {hi}")
        return value

    def on_jog(key, motor, direction, title):
        try:
            speed = parse_positive_int(speed_var.get(), "Speed", 1, 100)
            duration_ms = parse_positive_int(duration_vars[key].get(), f"{key} duration", 10, 2000)
        except ValueError as exc:
            messagebox.showerror("Invalid input", str(exc), parent=root)
            return
        cmd = f"P{direction}{motor}{speed},{duration_ms}"
        status_var.set(f"Sending {title}: {cmd}")
        root.update_idletasks()
        try:
            pulse_motor(motor, direction, speed, duration_ms)
            status_var.set(f"Done {title}: {cmd}")
            print(f"  Panel {key}: {cmd}")
        except Exception as exc:
            stop_all_motors()
            status_var.set(f"Error: {exc}")
            messagebox.showerror("Motor error", str(exc), parent=root)

    def on_stop():
        stop_all_motors()
        status_var.set("STOP sent (S)")
        print("  Panel: S (stop)")

    def on_close():
        stop_all_motors()
        root.destroy()

    pad = {"padx": 8, "pady": 6}
    frm = ttk.Frame(root, padding=12)
    frm.grid(row=0, column=0, sticky="nsew")

    ttk.Label(frm, text="Pulse duration (ms) per button", font=("Segoe UI", 10, "bold")).grid(
        row=0, column=0, columnspan=3, sticky="w", **pad
    )

    speed_row = ttk.Frame(frm)
    speed_row.grid(row=1, column=0, columnspan=3, sticky="w", **pad)
    ttk.Label(speed_row, text="Speed %").pack(side=tk.LEFT)
    ttk.Entry(speed_row, textvariable=speed_var, width=6).pack(side=tk.LEFT, padx=(6, 0))

    for row, (key, motor, direction, title) in enumerate(actions, start=2):
        ttk.Label(frm, text=f"{key}  {title}").grid(row=row, column=0, sticky="w", **pad)
        ttk.Entry(frm, textvariable=duration_vars[key], width=8).grid(row=row, column=1, **pad)
        ttk.Button(
            frm, text=key, width=8,
            command=lambda k=key, m=motor, d=direction, t=title: on_jog(k, m, d, t),
        ).grid(row=row, column=2, **pad)

    btn_row = ttk.Frame(frm)
    btn_row.grid(row=6, column=0, columnspan=3, sticky="ew", **pad)
    ttk.Button(btn_row, text="STOP", command=on_stop).pack(side=tk.LEFT, padx=(0, 8))
    ttk.Button(btn_row, text="Done", command=on_close).pack(side=tk.RIGHT)

    ttk.Label(frm, textvariable=status_var, wraplength=360).grid(
        row=7, column=0, columnspan=3, sticky="w", **pad
    )
    ttk.Label(
        frm,
        text="SF=PFA  SR=PRA  EU=PRB  ED=PFB  |  For live mid-point use option1→L then keys 1-4",
        foreground="#555",
    ).grid(row=8, column=0, columnspan=3, sticky="w", padx=8, pady=(0, 6))

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()
    stop_all_motors()
    print("✓ Motor jog panel closed.")


def circular_midpoint_deg(a, b):
    """Mid-angle on the circle between two degree values."""
    return circular_mean_deg([float(a), float(b)])


LIMIT_CAPTURE_REPEATS = 5  # samples per pose for repeatability


def capture_raw_angles_repeatable(repeats=LIMIT_CAPTURE_REPEATS, settle=0.12):
    """Take several raw-angle reads at a fixed pose; return mean ± std and median pixels."""
    samples = []
    frames = []
    for i in range(1, max(1, repeats) + 1):
        frame = capture_frame(flush_frames=3 if i == 1 else 1)
        captured = capture_raw_angles_fast()
        if captured[0] is None:
            print(f"    sample {i}/{repeats}: markers missing")
            time.sleep(settle)
            continue
        shoulder_raw, elbow_raw, base, elbow, wrist, _diag = captured
        samples.append({
            "shoulder_raw": float(shoulder_raw),
            "elbow_raw": float(elbow_raw),
            "base_px": list(base),
            "elbow_px": list(elbow),
            "wrist_px": list(wrist),
        })
        frames.append(frame)
        print(f"    sample {i}/{repeats}: "
              f"shoulder_raw={shoulder_raw:.2f}°  elbow_raw={elbow_raw:.2f}°")
        time.sleep(settle)

    if not samples:
        return None

    shoulders = [s["shoulder_raw"] for s in samples]
    elbows = [s["elbow_raw"] for s in samples]
    bases = np.asarray([s["base_px"] for s in samples], dtype=float)
    elbows_px = np.asarray([s["elbow_px"] for s in samples], dtype=float)
    wrists = np.asarray([s["wrist_px"] for s in samples], dtype=float)

    return {
        "shoulder_raw": float(circular_mean_deg(shoulders)),
        "elbow_raw": float(circular_mean_deg(elbows)),
        "shoulder_raw_std": float(np.std(shoulders)) if len(shoulders) > 1 else 0.0,
        "elbow_raw_std": float(np.std(elbows)) if len(elbows) > 1 else 0.0,
        "base_px": [float(np.median(bases[:, 0])), float(np.median(bases[:, 1]))],
        "elbow_px": [float(np.median(elbows_px[:, 0])), float(np.median(elbows_px[:, 1]))],
        "wrist_px": [float(np.median(wrists[:, 0])), float(np.median(wrists[:, 1]))],
        "n_valid": len(samples),
        "n_requested": repeats,
        "samples": samples,
        "frames": frames,
    }


def capture_midpoint_limit_pictures():
    """Drive to min/max shoulder and elbow with motor commands, save pictures, compute center.

    Saves annotated frames into the 'mid point' folder for option-1 calibration support:
      shoulder_min.png, shoulder_max.png, elbow_min.png, elbow_max.png
      plus per-sample images label_r01.png ... label_r05.png
    Also writes midpoint_summary.json with raw angles and the computed mid-range center.
    """
    print("\n" + "=" * 64)
    print("MID-POINT LIMIT PICTURES  (for option 1 calibration)")
    print("=" * 64)
    print("Use motor commands (type M) to reach each extreme, then press Enter to capture.")
    print(f"Each pose is measured {LIMIT_CAPTURE_REPEATS} times for repeatability.")
    print(f"Pictures are saved in: {MIDPOINT_FOLDER}")
    os.makedirs(MIDPOINT_FOLDER, exist_ok=True)

    steps = [
        ("shoulder_min", "1/4  Command SHOULDER to MINIMUM (elbow safe mid-range)"),
        ("shoulder_max", "2/4  Command SHOULDER to MAXIMUM"),
        ("elbow_min", "3/4  Command ELBOW to MINIMUM (shoulder safe mid-range)"),
        ("elbow_max", "4/4  Command ELBOW to MAXIMUM"),
    ]

    captures = {}
    stop_all_motors()
    for label, hint in steps:
        if not prompt_manual_pose(hint):
            return None
        stop_all_motors()
        time.sleep(0.15)

        print(f"  Capturing {label} × {LIMIT_CAPTURE_REPEATS} ...")
        result = capture_raw_angles_repeatable(repeats=LIMIT_CAPTURE_REPEATS)
        if result is None:
            print(f"  ✗ {label}: camera/markers failed; aborting.")
            return None

        image_path, sample_images = save_limit_pose_pictures(label, result)
        if image_path is None:
            print(f"  ✗ {label}: no frame to save; aborting.")
            return None

        captures[label] = {
            "label": label,
            "image": image_path,
            "sample_images": sample_images,
            "shoulder_raw": float(result["shoulder_raw"]),
            "elbow_raw": float(result["elbow_raw"]),
            "shoulder_raw_std": float(result["shoulder_raw_std"]),
            "elbow_raw_std": float(result["elbow_raw_std"]),
            "n_valid": int(result["n_valid"]),
            "base_px": list(result["base_px"]),
            "elbow_px": list(result["elbow_px"]),
            "wrist_px": list(result["wrist_px"]),
            "samples": result["samples"],
        }
        print(f"  ✓ Saved {label}.png (+ {len(sample_images)} repeats)  "
              f"shoulder_raw={result['shoulder_raw']:.2f}±{result['shoulder_raw_std']:.2f}°  "
              f"elbow_raw={result['elbow_raw']:.2f}±{result['elbow_raw_std']:.2f}°")

    try:
        cv2.destroyWindow("Limit pose capture")
    except cv2.error:
        pass

    s_min = captures["shoulder_min"]["shoulder_raw"]
    s_max = captures["shoulder_max"]["shoulder_raw"]
    e_min = captures["elbow_min"]["elbow_raw"]
    e_max = captures["elbow_max"]["elbow_raw"]
    shoulder_center_raw = circular_midpoint_deg(s_min, s_max)
    elbow_center_raw = circular_midpoint_deg(e_min, e_max)

    summary = {
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "folder": MIDPOINT_FOLDER,
        "repeats_per_pose": LIMIT_CAPTURE_REPEATS,
        "captures": captures,
        "shoulder_raw_min": float(min(s_min, s_max)),
        "shoulder_raw_max": float(max(s_min, s_max)),
        "elbow_raw_min": float(min(e_min, e_max)),
        "elbow_raw_max": float(max(e_min, e_max)),
        "shoulder_center_raw_deg": float(shoulder_center_raw),
        "elbow_center_raw_deg": float(elbow_center_raw),
        "note": "Center is mid-range of commanded min/max extremes; use for option 1 reference pose.",
    }
    summary_path = os.path.join(MIDPOINT_FOLDER, "midpoint_summary.json")
    with open(summary_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    print("\n✓ Mid-point limit pictures complete")
    print(f"  Folder: {MIDPOINT_FOLDER}")
    print("  Files: shoulder_min.png, shoulder_max.png, elbow_min.png, elbow_max.png")
    print(f"  (+ {LIMIT_CAPTURE_REPEATS} repeat images per pose)")
    print(f"  Shoulder center raw: {shoulder_center_raw:.2f}°  "
          f"(from {s_min:.2f}° .. {s_max:.2f}°)")
    print(f"  Elbow center raw:    {elbow_center_raw:.2f}°  "
          f"(from {e_min:.2f}° .. {e_max:.2f}°)")
    print(f"  Summary: {summary_path}")
    return summary


def pose_within_limits(targets):
    """Return False if any motor target lies outside the mapped envelope."""
    if not ARM_LIMITS.get("active"):
        return True
    for motor, angle in targets.items():
        if motor not in ("A", "B"):
            continue
        clamped, clipped = clamp_motor_angle(motor, float(angle))
        if clipped:
            return False
    return True


def save_limit_pose_pictures(label, result, folder=None):
    """Save mean + per-repeat annotated pictures for one min/max pose into mid point folder."""
    folder = folder or MIDPOINT_FOLDER
    os.makedirs(folder, exist_ok=True)

    sample_images = []
    for idx, (sample, frame) in enumerate(zip(result["samples"], result["frames"]), start=1):
        if frame is None:
            continue
        display_i = frame.copy()
        status_i = (
            f"{label} r{idx}/{result['n_valid']}  "
            f"S={sample['shoulder_raw']:.1f}  E={sample['elbow_raw']:.1f}"
        )
        draw_arm_triangle_overlay(
            display_i,
            tuple(sample["base_px"]),
            tuple(sample["elbow_px"]),
            tuple(sample["wrist_px"]),
            color=(255, 0, 0),
            status_text=status_i,
        )
        path_i = os.path.join(folder, f"{label}_r{idx:02d}.png")
        cv2.imwrite(path_i, display_i)
        sample_images.append(path_i)

    good_frames = [f for f in result["frames"] if f is not None]
    frame = good_frames[-1] if good_frames else capture_frame(flush_frames=2)
    if frame is None:
        return None, sample_images

    base = tuple(result["base_px"])
    elbow = tuple(result["elbow_px"])
    wrist = tuple(result["wrist_px"])
    display = frame.copy()
    status = (
        f"{label} mean n={result['n_valid']}  "
        f"shoulder={result['shoulder_raw']:.1f}±{result['shoulder_raw_std']:.2f}  "
        f"elbow={result['elbow_raw']:.1f}±{result['elbow_raw_std']:.2f}"
    )
    draw_arm_triangle_overlay(display, base, elbow, wrist, color=(0, 255, 0), status_text=status)
    cv2.putText(display, label, (12, FRAME_HEIGHT - 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    image_path = os.path.join(folder, f"{label}.png")
    cv2.imwrite(image_path, display)
    cv2.imshow("Limit pose capture", display)
    cv2.waitKey(300)
    return image_path, sample_images


def fast_arm_limit_map():
    """Fast pre-calibration map of shoulder/elbow combinations (raw image angles)."""
    global ARM_LIMITS
    print("\n" + "=" * 64)
    print("FAST ARM LIMIT MAP  (run before option 1 calibration)")
    print("=" * 64)
    print("Place the arm at each physical limit. Vision records raw image-plane angles.")
    print(f"Each pose is measured {LIMIT_CAPTURE_REPEATS} times for repeatability.")
    print(f"Pictures are also saved in: {MIDPOINT_FOLDER}")
    print("If desired, use option 7 to move the arm, then stop motors with S before pressing Enter.")
    print("All later targets are clipped to stay inside this envelope.")
    os.makedirs(MIDPOINT_FOLDER, exist_ok=True)

    if ARM_LIMITS.get("active"):
        remap = input("Existing limit map found. Re-capture manual limits? [y/N]: ").strip().lower()
        if remap not in {"y", "yes"}:
            print("  ✓ Reusing existing limit map; no changes made.")
            return True

    steps = [
        ("shoulder_min", "1/4  Shoulder at MINIMUM (elbow relaxed anywhere safe)"),
        ("shoulder_max", "2/4  Shoulder at MAXIMUM"),
        ("elbow_min", "3/4  Elbow at MINIMUM (shoulder mid-range)"),
        ("elbow_max", "4/4  Elbow at MAXIMUM"),
    ]
    combo_steps = [
        ("combo_low_low", "5/8  Combination: shoulder LOW + elbow LOW"),
        ("combo_low_high", "6/8  Combination: shoulder LOW + elbow HIGH"),
        ("combo_high_low", "7/8  Combination: shoulder HIGH + elbow LOW"),
        ("combo_high_high", "8/8  Combination: shoulder HIGH + elbow HIGH"),
    ]
    map_combo = (input("Map 4 shoulder+elbow corner combinations too? [y/N]: ").strip().lower() == "y")

    points = []
    saved_images = []
    stop_all_motors()
    for label, hint in steps:
        if not prompt_manual_pose(hint):
            return False
        stop_all_motors()
        print(f"  Capturing {label} × {LIMIT_CAPTURE_REPEATS} ...")
        result = capture_raw_angles_repeatable(repeats=LIMIT_CAPTURE_REPEATS)
        if result is None:
            print("  ✗ Could not see all three markers; pose skipped.")
            continue
        image_path, sample_images = save_limit_pose_pictures(label, result)
        if image_path:
            saved_images.append(image_path)
            print(f"  ✓ Picture saved: {os.path.basename(image_path)} "
                  f"(+ {len(sample_images)} repeats)")
        points.append({
            "label": label,
            "shoulder_raw": float(result["shoulder_raw"]),
            "elbow_raw": float(result["elbow_raw"]),
            "shoulder_raw_std": float(result["shoulder_raw_std"]),
            "elbow_raw_std": float(result["elbow_raw_std"]),
            "n_valid": int(result["n_valid"]),
            "base_px": list(result["base_px"]),
            "elbow_px": list(result["elbow_px"]),
            "wrist_px": list(result["wrist_px"]),
            "image": image_path,
            "sample_images": sample_images,
            "samples": result["samples"],
        })
        print(f"  ✓ {label}: shoulder_raw={result['shoulder_raw']:.2f}±{result['shoulder_raw_std']:.2f}°  "
              f"elbow_raw={result['elbow_raw']:.2f}±{result['elbow_raw_std']:.2f}°  "
              f"(n={result['n_valid']})")

    if map_combo:
        for label, hint in combo_steps:
            if not prompt_manual_pose(hint):
                return False
            stop_all_motors()
            print(f"  Capturing {label} × {LIMIT_CAPTURE_REPEATS} ...")
            result = capture_raw_angles_repeatable(repeats=LIMIT_CAPTURE_REPEATS)
            if result is None:
                print("  ✗ Could not see all three markers; pose skipped.")
                continue
            image_path, sample_images = save_limit_pose_pictures(label, result)
            if image_path:
                saved_images.append(image_path)
                print(f"  ✓ Picture saved: {os.path.basename(image_path)} "
                      f"(+ {len(sample_images)} repeats)")
            points.append({
                "label": label,
                "shoulder_raw": float(result["shoulder_raw"]),
                "elbow_raw": float(result["elbow_raw"]),
                "shoulder_raw_std": float(result["shoulder_raw_std"]),
                "elbow_raw_std": float(result["elbow_raw_std"]),
                "n_valid": int(result["n_valid"]),
                "base_px": list(result["base_px"]),
                "elbow_px": list(result["elbow_px"]),
                "wrist_px": list(result["wrist_px"]),
                "image": image_path,
                "sample_images": sample_images,
                "samples": result["samples"],
            })
            print(f"  ✓ {label}: shoulder_raw={result['shoulder_raw']:.2f}±{result['shoulder_raw_std']:.2f}°  "
                  f"elbow_raw={result['elbow_raw']:.2f}±{result['elbow_raw_std']:.2f}°  "
                  f"(n={result['n_valid']})")

    try:
        cv2.destroyWindow("Limit pose capture")
    except cv2.error:
        pass

    if len(points) < 4:
        print("✗ Need at least 4 limit poses. Limit map not saved.")
        return False

    def pick(label):
        matches = [p for p in points if p["label"] == label]
        return matches[0] if matches else None

    s_min = pick("shoulder_min")
    s_max = pick("shoulder_max")
    e_min = pick("elbow_min")
    e_max = pick("elbow_max")
    if not all((s_min, s_max, e_min, e_max)):
        print("✗ Missing one of the four primary limit poses. Limit map not saved.")
        return False
    margin = LIMIT_MAP_MARGIN_DEG
    shoulder_raw_min = min(s_min["shoulder_raw"], s_max["shoulder_raw"]) + margin
    shoulder_raw_max = max(s_min["shoulder_raw"], s_max["shoulder_raw"]) - margin
    elbow_raw_min = min(e_min["elbow_raw"], e_max["elbow_raw"]) + margin
    elbow_raw_max = max(e_min["elbow_raw"], e_max["elbow_raw"]) - margin
    

    # shoulder_raw_min = min(s_min["shoulder_raw"], s_max["shoulder_raw"]) - margin
    # shoulder_raw_max = max(s_min["shoulder_raw"], s_max["shoulder_raw"]) + margin
    # elbow_raw_min = min(e_min["elbow_raw"], e_max["elbow_raw"]) - margin
    # elbow_raw_max = max(e_min["elbow_raw"], e_max["elbow_raw"]) + margin

    shoulder_center_raw = circular_midpoint_deg(s_min["shoulder_raw"], s_max["shoulder_raw"])
    elbow_center_raw = circular_midpoint_deg(e_min["elbow_raw"], e_max["elbow_raw"])

    ARM_LIMITS = {
        "active": True,
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "margin_deg": margin,
        "shoulder_raw_min": float(shoulder_raw_min),
        "shoulder_raw_max": float(shoulder_raw_max),
        "elbow_raw_min": float(elbow_raw_min),
        "elbow_raw_max": float(elbow_raw_max),
        "shoulder_center_raw_deg": float(shoulder_center_raw),
        "elbow_center_raw_deg": float(elbow_center_raw),
        "pictures_folder": MIDPOINT_FOLDER,
        "limit_points": points,
        "combination_corners": [p for p in points if p["label"].startswith("combo_")],
    }
    refresh_arm_limits_calibrated()
    save_arm_limits(ARM_LIMITS)

    # Also write a picture index next to the images
    picture_index = {
        "created_at": ARM_LIMITS["created_at"],
        "folder": MIDPOINT_FOLDER,
        "images": saved_images,
        "shoulder_center_raw_deg": float(shoulder_center_raw),
        "elbow_center_raw_deg": float(elbow_center_raw),
        "limit_points": [
            {
                "label": p["label"],
                "image": p.get("image"),
                "sample_images": p.get("sample_images", []),
                "shoulder_raw": p["shoulder_raw"],
                "elbow_raw": p["elbow_raw"],
                "shoulder_raw_std": p.get("shoulder_raw_std"),
                "elbow_raw_std": p.get("elbow_raw_std"),
            }
            for p in points
        ],
    }
    index_path = os.path.join(MIDPOINT_FOLDER, "midpoint_summary.json")
    with open(index_path, "w", encoding="utf-8") as f:
        json.dump(picture_index, f, indent=2)

    print("\n✓ Fast limit map complete:")
    print(f"  Shoulder raw: [{shoulder_raw_min:.1f}, {shoulder_raw_max:.1f}]°")
    print(f"  Elbow raw:    [{elbow_raw_min:.1f}, {elbow_raw_max:.1f}]°")
    print(f"  Center raw:   shoulder={shoulder_center_raw:.2f}°  elbow={elbow_center_raw:.2f}°")
    if CALIBRATION.get("calibrated", False):
        print(f"  Shoulder cal: [{ARM_LIMITS['A_min']:.1f}, {ARM_LIMITS['A_max']:.1f}]°")
        print(f"  Elbow cal:    [{ARM_LIMITS['B_min']:.1f}, {ARM_LIMITS['B_max']:.1f}]°")
    print(f"  Recorded {len(points)} map points ({len(ARM_LIMITS['combination_corners'])} combinations)")
    print(f"  Pictures ({len(saved_images)}): {MIDPOINT_FOLDER}")
    print("    shoulder_min.png, shoulder_max.png, elbow_min.png, elbow_max.png")
    print(f"  Picture index: {index_path}")
    return True


def pulse_motor(motor, direction, speed, duration_ms):
    command = f"P{direction}{motor}{int(speed)},{int(duration_ms)}"
    send_command(command, pause=0.0)
    time.sleep(duration_ms / 1000.0 + 0.05)
    time.sleep(SETTLE_AFTER_PULSE)


def select_hold_correction_params(motor, error_deg, pulse_model=None):
    """Return a pulse-parameter dict for hold-mode corrections using the learned model when available."""
    if motor == "B" and isinstance(pulse_model, dict):
        return pulse_params_from_model(pulse_model, error_deg)

    direction = DIR_MAP[motor]["inc"] if error_deg > 0 else DIR_MAP[motor]["dec"]
    speed = int(np.clip(HOLD_MIN_SPEED + 1.0 * abs(error_deg), HOLD_MIN_SPEED, HOLD_MAX_SPEED))
    duration_ms = int(np.clip(HOLD_PULSE_MIN_MS + 2.5 * abs(error_deg),
                              HOLD_PULSE_MIN_MS, HOLD_PULSE_MAX_MS))
    return {
        "direction": direction,
        "speed": speed,
        "duration_ms": duration_ms,
        "branch": None,
    }


def hold_target_pose(targets, duration_seconds=5.0, pulse_model=None, deadband_deg=None):
    """Camera-supervised holding using confirmed, short, corrective pulses only."""
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate the three-marker reference pose first.")
        return False

    if pulse_model is None:
        pulse_model = load_pulse_model() if os.path.exists(PULSE_MODEL_FILE) else None
    active_deadband = (
        HOLD_DEADBAND_DEG if deadband_deg is None else max(0.1, float(deadband_deg))
    )
    valid_targets = {m: float(a) for m, a in targets.items() if m in ("A", "B")}
    valid_targets = clamp_pose_targets(valid_targets)
    if not valid_targets:
        print("✗ No valid hold target supplied.")
        return False

    labels = []
    if "A" in valid_targets:
        labels.append(f"shoulder={valid_targets['A']:.1f}°")
    if "B" in valid_targets:
        labels.append(f"elbow={valid_targets['B']:.1f}°")
    print(f"\nHOLD MODE for {duration_seconds:.1f} s: " + ", ".join(labels))
    print(f"  Deadband ±{active_deadband:.1f}°. A drift must persist for {HOLD_CONFIRM_CYCLES} measurements.")
    print("  Motors are OFF between corrections.")

    end_time = time.monotonic() + max(0.5, float(duration_seconds))
    lost_cycles = 0
    corrections = 0
    confirm_count = {m: 0 for m in valid_targets}
    previous_sign = {m: 0 for m in valid_targets}
    holdover_until = None
    last_good_actuals = None
    hold_log = []
    pulse_on_ms_total = 0.0
    hold_t0 = time.monotonic()

    while time.monotonic() < end_time:
        shoulder, elbow_angle, diag = capture_tdm_cycle(
            cycles=HOLD_MEASUREMENT_CYCLES,
            min_valid=HOLD_MEASUREMENT_MIN_VALID,
        )
        if shoulder is None or elbow_angle is None:
            if last_good_actuals is not None and holdover_until is not None and time.monotonic() < holdover_until:
                remaining = max(0.0, holdover_until - time.monotonic())
                print(f"  ↺ brief holdover: using last good pose for {remaining:.1f}s")
                time.sleep(HOLD_SETTLE_SECONDS)
                continue

            lost_cycles += 1
            stop_all_motors()
            print(f"  ⚠️ Unreliable marker geometry ({lost_cycles}/{HOLD_MAX_LOST_CYCLES}); motors stopped. {diag.get('rejected_cycles', [])}")
            if lost_cycles >= HOLD_MAX_LOST_CYCLES:
                print("  ✗ Hold aborted: marker visibility/geometry is unreliable.")
                return False
            time.sleep(HOLD_SETTLE_SECONDS)
            continue

        lost_cycles = 0
        actuals = {"A": shoulder, "B": elbow_angle}
        last_good_actuals = actuals
        holdover_until = time.monotonic() + HOLD_POSE_HOLDOVER_SECONDS
        errors = {m: wrap_deg(valid_targets[m] - actuals[m]) for m in valid_targets}
        report = ", ".join(
            f"{'shoulder' if m == 'A' else 'elbow'}={actuals[m]:.2f}° err={errors[m]:+.2f}°"
            for m in valid_targets
        )
        print(f"  hold: {report}  [valid {diag['valid_cycles']}/{diag['requested_cycles']}]")
        poc_live_update(phase="hold", elbow=elbow_angle, shoulder=shoulder,
                        target=valid_targets.get("B"), diag=diag)
        hold_log.append({
            "t_s": round(time.monotonic() - hold_t0, 3),
            "mode": "pulse_hold",
            "shoulder_deg": round(shoulder, 4),
            "elbow_deg": round(elbow_angle, 4),
            "err_shoulder_deg": round(errors["A"], 4) if "A" in errors else "",
            "err_elbow_deg": round(errors["B"], 4) if "B" in errors else "",
            "correction": 0,
            "pulse_ms": 0,
        })

        candidates = []
        for motor, error in errors.items():
            if abs(error) <= active_deadband:
                confirm_count[motor] = 0
                previous_sign[motor] = 0
                continue
            sign = 1 if error > 0 else -1
            if sign == previous_sign[motor]:
                confirm_count[motor] += 1
            else:
                previous_sign[motor] = sign
                confirm_count[motor] = 1
            if confirm_count[motor] >= HOLD_CONFIRM_CYCLES:
                candidates.append(motor)

        if not candidates:
            time.sleep(0.05)
            continue

        # Correct only the confirmed largest error; then re-measure before any further action.
        motor = max(candidates, key=lambda m: abs(errors[m]))
        error = errors[motor]
        params = select_hold_correction_params(motor, error, pulse_model=pulse_model)
        direction = params["direction"]
        speed = int(params["speed"])
        duration_ms = int(params["duration_ms"])
        if params.get("branch") is not None:
            print(f"       confirmed correction: {direction}{motor}, speed={speed}%, duration={duration_ms} ms (model)")
        else:
            print(f"       confirmed correction: {direction}{motor}, speed={speed}%, duration={duration_ms} ms")
        pulse_motor(motor, direction, speed, duration_ms)
        corrections += 1
        pulse_on_ms_total += float(duration_ms)
        if hold_log:
            hold_log[-1]["correction"] = 1
            hold_log[-1]["pulse_ms"] = duration_ms
        confirm_count = {m: 0 for m in valid_targets}
        previous_sign = {m: 0 for m in valid_targets}
        if corrections >= HOLD_MAX_CORRECTIONS:
            stop_all_motors()
            print("  ✗ Hold stopped: correction safety limit reached.")
            _save_hold_timeseries(hold_log, "pulse_hold", duration_seconds, corrections, pulse_on_ms_total)
            return False
        time.sleep(HOLD_COOLDOWN_SECONDS)

    stop_all_motors()
    print(f"✓ Hold complete. Corrective pulses used: {corrections}. Motors OFF.")
    _save_hold_timeseries(hold_log, "pulse_hold", duration_seconds, corrections, pulse_on_ms_total)
    return True


def _save_hold_timeseries(rows, mode, duration_seconds, corrections, pulse_on_ms_total):
    """Archive hold angle stream for paper Table V (RMS / on-time)."""
    if not rows:
        return
    os.makedirs(DATA_FOLDER, exist_ok=True)
    path = os.path.join(DATA_FOLDER, f"hold_{mode}_{datetime.now():%Y%m%d_%H%M%S}.csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    errs = []
    for row in rows:
        for key in ("err_elbow_deg", "err_shoulder_deg"):
            val = row.get(key, "")
            if val == "" or val is None:
                continue
            try:
                errs.append(abs(float(val)))
            except (TypeError, ValueError):
                pass
    rms = float(np.sqrt(np.mean(np.square(errs)))) if errs else float("nan")
    on_pct = 100.0 * float(pulse_on_ms_total) / max(1000.0 * float(duration_seconds), 1.0)
    summary = {
        "mode": mode,
        "duration_s": float(duration_seconds),
        "samples": len(rows),
        "corrections": int(corrections),
        "pulse_on_ms_total": float(pulse_on_ms_total),
        "motor_on_time_pct": round(on_pct, 2),
        "hold_error_rms_deg": None if np.isnan(rms) else round(rms, 4),
        "csv": os.path.basename(path),
        "saved_at": datetime.now().isoformat(timespec="seconds"),
    }
    summary_path = os.path.join(DATA_FOLDER, f"hold_{mode}_summary_{datetime.now():%Y%m%d_%H%M%S}.json")
    with open(summary_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"  Saved hold log: {path}")
    print(f"  Hold RMS≈{summary['hold_error_rms_deg']}°, on-time≈{summary['motor_on_time_pct']:.1f}% → {summary_path}")


def measure_elbow_angle(motion=False):
    """Return calibrated elbow angle from one lightweight vision cycle."""
    shoulder, elbow_angle, diag = capture_tdm_cycle(
        cycles=HOLD_MEASUREMENT_CYCLES,
        min_valid=HOLD_MEASUREMENT_MIN_VALID,
        motion=motion,
    )
    poc_live_update(shoulder=shoulder, elbow=elbow_angle, diag=diag)
    return elbow_angle, diag


def adapt_gravity_pulse_params(params, error_before, error_after):
    """Tune pulse speed/duration from optical feedback after one move attempt."""
    tuned = dict(params)
    moved = error_before - error_after
    if abs(error_after) <= GRAVITY_ANGLE_TOLERANCE:
        return tuned

    if abs(moved) < 0.4:
        tuned["duration_ms"] = min(
            tuned["duration_ms"] + GRAVITY_DURATION_STEP_MS, GRAVITY_MAX_DURATION_MS
        )
        if tuned["duration_ms"] > 90:
            tuned["speed"] = min(tuned["speed"] + GRAVITY_SPEED_STEP, GRAVITY_MAX_SPEED)
    elif error_before * error_after < 0:
        tuned["duration_ms"] = max(
            GRAVITY_MIN_DURATION_MS, int(tuned["duration_ms"] * 0.75)
        )
        tuned["speed"] = max(GRAVITY_MIN_SPEED, tuned["speed"] - GRAVITY_SPEED_STEP)
    else:
        scale = 0.85 + 0.35 * (abs(error_after) / max(abs(moved), 0.3))
        tuned["duration_ms"] = int(np.clip(
            tuned["duration_ms"] * scale, GRAVITY_MIN_DURATION_MS, GRAVITY_MAX_DURATION_MS
        ))
    return tuned


def vision_pulse_elbow_to_target(target_angle, params, label="move", tolerance_deg=None,
                                 min_pulse_ms=None):
    motor = "B"
    pulse_dir = params["direction"]
    speed = int(params["speed"])
    duration_ms = int(params["duration_ms"])
    final_angle = None
    active_tolerance = (
        GRAVITY_ANGLE_TOLERANCE if tolerance_deg is None else max(0.1, float(tolerance_deg))
    )
    active_min_pulse_ms = GRAVITY_MIN_DURATION_MS if min_pulse_ms is None else max(
        GRAVITY_MIN_DURATION_MS, int(min_pulse_ms)
    )
    opposite_count = 0
    consecutive_vision_failures = 0

    print(
        f"  {label}: target elbow={target_angle:.2f}° "
        f"using P{pulse_dir}{motor}{speed},{duration_ms}"
    )

    for step in range(1, GRAVITY_PULSE_MAX_STEPS + 1):
        elbow, diag = measure_elbow_angle()

        if elbow is None:
            print(
                f"    step {step:02d}: vision failed "
                f"{diag.get('rejected_cycles', [])}"
            )
            consecutive_vision_failures += 1
            if consecutive_vision_failures >= POC_VISION_FAILURE_LIMIT:
                stop_all_motors()
                print("    ✗ SAFETY STOP: repeated vision failures before correction pulse.")
                return False, params, final_angle
            time.sleep(0.1)
            continue
        consecutive_vision_failures = 0

        error = wrap_deg(target_angle - elbow)
        final_angle = elbow

        if abs(error) <= active_tolerance:
            print(
                f"    ✓ reached elbow={elbow:.2f}° "
                f"err={error:+.2f}°"
            )
            return True, params, elbow

        needed_dir = (
            DIR_MAP[motor]["inc"]
            if error > 0
            else DIR_MAP[motor]["dec"]
        )
        use_dir = needed_dir

        # Recalculate duration from current remaining error.
        if abs(error) <= 3.0:
            duration_cmd = active_min_pulse_ms
        elif abs(error) <= 7.5:
            duration_cmd = max(active_min_pulse_ms, min(duration_ms, 40))
        elif abs(error) <= 15.0:
            duration_cmd = max(active_min_pulse_ms, min(duration_ms, 80))
        else:
            duration_cmd = max(active_min_pulse_ms, min(duration_ms, 160))

        print(
            f"    step {step:02d}: elbow={elbow:.2f}° "
            f"err={error:+.2f}° "
            f"→ P{use_dir}{motor}{speed},{duration_cmd}"
        )

        pulse_motor(motor, use_dir, speed, duration_cmd)

        elbow_after, diag_after = None, {}
        for _ in range(POC_REMEASURE_ATTEMPTS):
            elbow_after, diag_after = measure_elbow_angle(motion=True)
            if elbow_after is not None:
                break
            time.sleep(MEASUREMENT_RETRY_DELAY)

        if elbow_after is None:
            print(
                f"    step {step:02d}: post-pulse vision failed "
                f"{diag_after.get('rejected_cycles', [])}"
            )
            consecutive_vision_failures += 1
            if consecutive_vision_failures >= POC_VISION_FAILURE_LIMIT:
                stop_all_motors()
                print("    ✗ SAFETY STOP: repeated post-pulse vision failures.")
                return False, params, final_angle
            continue
        consecutive_vision_failures = 0

        # -------------------------------------------------------
        # INSERT OPPOSITE-MOTION SAFETY CHECK HERE
        # -------------------------------------------------------
        actual_delta = wrap_deg(elbow_after - elbow)
        expected_sign = (
            1 if use_dir == DIR_MAP[motor]["inc"] else -1
        )

        if actual_delta * expected_sign < -0.5:
            # Confirm the endpoint without moving. A single bad LED frame must
            # not be interpreted as a motor reversal.
            confirmed_after, _ = measure_elbow_angle(motion=False)
            if confirmed_after is not None:
                elbow_after = confirmed_after
                actual_delta = wrap_deg(elbow_after - elbow)
            if actual_delta * expected_sign < -0.5:
                opposite_count += 1
                print(
                    f"    ⚠️ opposite-motion indication {opposite_count}/"
                    f"{POC_OPPOSITE_CONFIRM_COUNT}: before={elbow:.2f}°, "
                    f"confirmed after={elbow_after:.2f}°, Δ={actual_delta:+.2f}°"
                )
                if opposite_count >= POC_OPPOSITE_CONFIRM_COUNT:
                    stop_all_motors()
                    print("    ✗ SAFETY STOP: opposite motion confirmed twice consecutively.")
                    return False, params, elbow_after
                continue
            print("    ✓ suspected reversal disappeared on settled remeasurement.")
            opposite_count = 0
        else:
            opposite_count = 0

        error_after = wrap_deg(target_angle - elbow_after)
        final_angle = elbow_after

        # Divergence protection
        if abs(error_after) > abs(error) + 3.0:
            stop_all_motors()
            print(
                "    ✗ SAFETY STOP: target error increased "
                f"from {abs(error):.2f}° to "
                f"{abs(error_after):.2f}°."
            )
            return False, params, elbow_after

        if abs(error_after) <= active_tolerance:
            print(
                f"    ✓ reached elbow={elbow_after:.2f}° "
                f"err={error_after:+.2f}°"
            )
            return True, params, elbow_after

        params = adapt_gravity_pulse_params(
            {
                "direction": use_dir,
                "speed": speed,
                "duration_ms": duration_cmd,
            },
            error,
            error_after,
        )

        speed = int(params["speed"])
        duration_ms = int(params["duration_ms"])

    stop_all_motors()
    print(f"  ✗ {label} timeout at elbow={final_angle}")
    return False, params, final_angle


def run_gravity_compensated_oscillation_test():
    """Five up/down elbow cycles with 5 s holds; pulse time and PWM adapt via vision."""
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate the three-marker reference pose first.")
        return []

    print("\nGRAVITY-COMPENSATED ELBOW OSCILLATION")
    print("Defaults: up=PRB50,100 (against gravity), down=PFB50,30 (with gravity).")
    print("Vision tunes pulse duration and PWM so both endpoints stay stable.")

    elbow_now, diag = measure_elbow_angle()
    if elbow_now is None:
        print(f"✗ Cannot see all three markers. {diag}")
        return []

    try:
        up_default = elbow_now + 15.0
        down_default = elbow_now - 15.0
        up_target = float(input(f"Up elbow target [{up_default:.1f}]: ").strip() or up_default)
        down_target = float(input(f"Down elbow target [{down_default:.1f}]: ").strip() or down_default)
        up_target, _ = clamp_motor_angle("B", up_target)
        down_target, _ = clamp_motor_angle("B", down_target)
        cycles = int(input(f"Number of up/down cycles [{GRAVITY_OSC_CYCLES}]: ").strip() or GRAVITY_OSC_CYCLES)
        hold_s = float(input(f"Hold after each move seconds [{GRAVITY_HOLD_SECONDS}]: ").strip()
                       or GRAVITY_HOLD_SECONDS)
        up_speed = int(input(f"Initial up PWM % [{GRAVITY_UP_PULSE['speed']}]: ").strip()
                       or GRAVITY_UP_PULSE["speed"])
        up_ms = int(input(f"Initial up pulse ms [{GRAVITY_UP_PULSE['duration_ms']}]: ").strip()
                    or GRAVITY_UP_PULSE["duration_ms"])
        down_speed = int(input(f"Initial down PWM % [{GRAVITY_DOWN_PULSE['speed']}]: ").strip()
                         or GRAVITY_DOWN_PULSE["speed"])
        down_ms = int(input(f"Initial down pulse ms [{GRAVITY_DOWN_PULSE['duration_ms']}]: ").strip()
                      or GRAVITY_DOWN_PULSE["duration_ms"])
    except ValueError:
        print("✗ Enter valid numbers.")
        return []

    up_params = {"direction": "R", "speed": up_speed, "duration_ms": up_ms}
    down_params = {"direction": "F", "speed": down_speed, "duration_ms": down_ms}
    results = []
    stop_all_motors()

    try:
        for cycle in range(1, max(1, cycles) + 1):
            print(f"\n--- Cycle {cycle}/{cycles} ---")

            ok_up, up_params, elbow_up = vision_pulse_elbow_to_target(
                up_target, up_params, label="UP (PRB)"
            )
            results.append({
                "cycle": cycle, "endpoint": "up", "target_deg": up_target,
                "actual_deg": elbow_up, "ok": ok_up,
                "direction": up_params["direction"], "speed": up_params["speed"],
                "duration_ms": up_params["duration_ms"],
                "timestamp": datetime.now().isoformat(timespec="seconds"),
            })
            if ok_up:
                hold_target_pose({"B": up_target}, duration_seconds=hold_s)
            else:
                print("  ⚠️ Up endpoint not stable; continuing.")

            ok_down, down_params, elbow_down = vision_pulse_elbow_to_target(
                down_target, down_params, label="DOWN (PFB)"
            )
            results.append({
                "cycle": cycle, "endpoint": "down", "target_deg": down_target,
                "actual_deg": elbow_down, "ok": ok_down,
                "direction": down_params["direction"], "speed": down_params["speed"],
                "duration_ms": down_params["duration_ms"],
                "timestamp": datetime.now().isoformat(timespec="seconds"),
            })
            if ok_down:
                hold_target_pose({"B": down_target}, duration_seconds=hold_s)
            else:
                print("  ⚠️ Down endpoint not stable; continuing.")

    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        stop_all_motors()

    print("\nLearned pulse commands:")
    print(f"  UP   P{up_params['direction']}B{up_params['speed']},{up_params['duration_ms']}")
    print(f"  DOWN P{down_params['direction']}B{down_params['speed']},{down_params['duration_ms']}")

    if results:
        filename = os.path.join(
            DATA_FOLDER, f"gravity_oscillation_{datetime.now():%Y%m%d_%H%M%S}.csv"
        )
        with open(filename, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=results[0].keys())
            writer.writeheader()
            writer.writerows(results)
        print(f"✓ Log saved: {filename}")

    return results


def measure_joint_angles():
    """Return calibrated shoulder and elbow angles from one vision cycle."""
    shoulder, elbow_angle, diag = capture_tdm_cycle(
        cycles=HOLD_MEASUREMENT_CYCLES,
        min_valid=HOLD_MEASUREMENT_MIN_VALID,
    )
    return shoulder, elbow_angle, diag


def save_pulse_model(model):
    with open(PULSE_MODEL_FILE, "w", encoding="utf-8") as f:
        json.dump(model, f, indent=2)
    print(f"✓ Pulse model saved: {PULSE_MODEL_FILE}")


def load_pulse_model():
    if not os.path.exists(PULSE_MODEL_FILE):
        return None
    try:
        with open(PULSE_MODEL_FILE, "r", encoding="utf-8") as f:
            loaded = json.load(f)
        if isinstance(loaded, dict) and loaded.get("motor") == "B":
            branches_validated = all(
                isinstance(loaded.get(name), dict)
                and int(loaded[name].get("valid_sample_count", 0)) >= PROBE_REQUIRED_VALID_SAMPLES
                and float(loaded[name].get("sign_consistency", 0.0)) >= PROBE_SIGN_CONSISTENCY_FRACTION
                for name in ("up", "down")
            )
            if not branches_validated or not _apply_model_direction_map(loaded):
                print("⚠️ Saved pulse model is legacy/unvalidated; Option 16 will recalibrate it.")
                return None
            print(f"✓ Pulse model loaded: {PULSE_MODEL_FILE}")
            return loaded
    except (OSError, json.JSONDecodeError) as exc:
        print(f"⚠️ Could not load pulse model: {exc}")
    return None


def _apply_model_direction_map(model):
    """Synchronise controller safety checks with a validated pulse model."""
    if not isinstance(model, dict):
        return False
    up = model.get("up", {})
    down = model.get("down", {})
    inc_dir = up.get("direction") if isinstance(up, dict) else None
    dec_dir = down.get("direction") if isinstance(down, dict) else None
    if inc_dir not in ("F", "R") or dec_dir not in ("F", "R") or inc_dir == dec_dir:
        return False
    DIR_MAP["B"] = {"inc": inc_dir, "dec": dec_dir}
    return True


def probe_elbow_command(direction, speed=PROBE_SPEED):
    """Probe one physical elbow command and require three consistent signed samples."""
    print(f"  Testing physical command P{direction}B ({PROBE_REQUIRED_VALID_SAMPLES} valid samples required) ...")
    poc_live_update(phase="calibrating", status=f"Testing P{direction}B")
    samples = []
    for duration_ms in range(PROBE_START_MS, PROBE_MAX_MS + 1, PROBE_STEP_MS):
        shoulder_before, elbow_before, diag_before = capture_tdm_cycle(
            cycles=MEASUREMENT_CYCLES, min_valid=MIN_VALID_CYCLES, motion=False
        )
        if elbow_before is None or shoulder_before is None:
            print(f"    probe {duration_ms} ms: pre-pulse vision failed {diag_before.get('rejected_cycles', [])}")
            continue

        pulse_motor("B", direction, speed, duration_ms)
        shoulder_after, elbow_after, diag_after = capture_tdm_cycle(
            cycles=MEASUREMENT_CYCLES, min_valid=MIN_VALID_CYCLES, motion=True
        )
        if elbow_after is None or shoulder_after is None:
            print(f"    probe {duration_ms} ms: post-pulse vision failed {diag_after.get('rejected_cycles', [])}")
            continue

        delta = wrap_deg(elbow_after - elbow_before)
        shoulder_delta = wrap_deg(shoulder_after - shoulder_before)
        print(f"    P{direction}B{speed},{duration_ms} -> Δelbow={delta:+.2f}°, Δshoulder={shoulder_delta:+.2f}°")
        poc_live_update(status=f"Probe P{direction}B{speed},{duration_ms} dE={delta:+.1f}deg")
        if abs(shoulder_delta) > PROBE_MAX_SHOULDER_DELTA_DEG:
            print("      rejected: shoulder moved too far")
            continue
        if abs(delta) < PROBE_MIN_DELTA_DEG:
            print("      rejected: elbow change below minimum")
            continue
        samples.append({
            "duration_ms": int(duration_ms),
            "delta_deg": float(delta),
            "shoulder_delta_deg": float(shoulder_delta),
            "deg_per_ms": float(abs(delta) / max(duration_ms, 1)),
        })
        if len(samples) >= PROBE_REQUIRED_VALID_SAMPLES:
            break

    if len(samples) < PROBE_REQUIRED_VALID_SAMPLES:
        print(f"  ✗ P{direction}B calibration failed: only {len(samples)} valid sample(s).")
        return None

    signs = np.sign([s["delta_deg"] for s in samples])
    median_delta = float(np.median([s["delta_deg"] for s in samples]))
    median_sign = 1 if median_delta > 0 else -1
    consistent = float(np.mean(signs == median_sign))
    if consistent < PROBE_SIGN_CONSISTENCY_FRACTION:
        print(f"  ✗ P{direction}B calibration failed: inconsistent motion signs.")
        return None

    return {
        "direction": direction,
        "speed": int(speed),
        "duration_ms": int(round(np.median([s["duration_ms"] for s in samples]))),
        "deg_per_ms": float(np.median([s["deg_per_ms"] for s in samples])),
        "sample_delta_deg": median_delta,
        "gain_method": "median of all valid abs(delta)/duration samples",
        "valid_samples": samples,
        "valid_sample_count": len(samples),
        "sign_consistency": consistent,
    }


def auto_calibrate_elbow_pulse_model():
    """Learn up/down elbow pulse gains from optical probe pulses (no manual tuning)."""
    print("\nAUTO-CALIBRATION: probing elbow pulse response (motors will twitch briefly).")
    poc_live_update(phase="calibrating", status="Auto-calibration: learning up/down pulse gains")
    stop_all_motors()
    elbow_now, diag = measure_elbow_angle(motion=False)
    if elbow_now is None:
        print(f"✗ Cannot see markers for probing. {diag}")
        return None

    physical = {}
    for direction in ("R", "F"):
        physical[direction] = probe_elbow_command(direction)
        if physical[direction] is None:
            stop_all_motors()
            print("✗ Auto-calibration aborted. Previous pulse model was not changed.")
            return None

    signed = {direction: branch["sample_delta_deg"] for direction, branch in physical.items()}
    positive = [direction for direction, delta in signed.items() if delta > 0]
    negative = [direction for direction, delta in signed.items() if delta < 0]
    if len(positive) != 1 or len(negative) != 1:
        stop_all_motors()
        print(f"✗ Direction identification failed: signed medians={signed}. Previous model preserved.")
        return None

    up_direction, down_direction = positive[0], negative[0]
    up_branch = dict(physical[up_direction], label="up")
    down_branch = dict(physical[down_direction], label="down")
    model = {
        "motor": "B",
        "calibrated_at": datetime.now().isoformat(timespec="seconds"),
        "reference_elbow_deg": float(elbow_now),
        "tolerance_deg": POC_FEEDFORWARD_TOLERANCE_DEG,
        "direction_identification": "signed median of three settled valid samples per physical command",
        "up": up_branch,
        "down": down_branch,
    }
    for branch_name in ("up", "down"):
        branch = model[branch_name]
        gain = _sanitize_pulse_gain_deg_per_ms(branch)
        if gain != branch.get("deg_per_ms", gain):
            branch["deg_per_ms"] = gain
            print(f"  ⚠️ {branch_name} gain adjusted to safe range: {gain:.4f}°/ms")
    if not _apply_model_direction_map(model):
        print("✗ Auto-calibration produced an invalid direction map. Previous model preserved.")
        return None
    print("\nLearned branch gains:")
    for branch in ("up", "down"):
        b = model[branch]
        print(f"  {branch.upper():4s} P{b['direction']}B{b['speed']},{b['duration_ms']}  "
              f"gain={b['deg_per_ms']:.4f}°/ms  "
              f"(median Δ={b['sample_delta_deg']:+.2f}°; all 3 samples used)")
    print("  Calibration PASS (model is provisional until the full demonstration passes).")
    return model


def branch_for_elbow_error(error_deg):
    """Select the dynamically identified increase/decrease branch."""
    return "up" if error_deg > 0 else "down"


def _sanitize_pulse_gain_deg_per_ms(branch, fallback_deg_per_ms=POC_GAIN_FALLBACK_DEG_PER_MS):
    try:
        gain = float(branch.get("deg_per_ms", fallback_deg_per_ms))
    except Exception:
        gain = fallback_deg_per_ms
    if not np.isfinite(gain) or gain <= 0:
        return float(fallback_deg_per_ms)
    return float(np.clip(gain, POC_GAIN_MIN_DEG_PER_MS, POC_GAIN_MAX_DEG_PER_MS))


def pulse_params_from_model(model, error_deg):
    """Feed-forward pulse duration/PWM from auto-calibrated deg/ms model."""

    branch_name = branch_for_elbow_error(error_deg)

    branch = (
        (model or {}).get(branch_name, {})
        if isinstance(model, dict)
        else {}
    )

    if not isinstance(branch, dict) or not branch:
        branch = {
            "direction": (
                GRAVITY_UP_PULSE["direction"]
                if branch_name == "up"
                else GRAVITY_DOWN_PULSE["direction"]
            ),
            "speed": (
                GRAVITY_UP_PULSE["speed"]
                if branch_name == "up"
                else GRAVITY_DOWN_PULSE["speed"]
            ),
            "duration_ms": (
                GRAVITY_UP_PULSE["duration_ms"]
                if branch_name == "up"
                else GRAVITY_DOWN_PULSE["duration_ms"]
            ),
            "deg_per_ms": POC_GAIN_FALLBACK_DEG_PER_MS,
        }

    gain = _sanitize_pulse_gain_deg_per_ms(branch)

    # Conservative feed-forward:
    # intentionally undershoot so vision trim can complete the move safely.
    duration_ms = int(
        np.clip(POC_FEEDFORWARD_SCALE* abs(error_deg)/ max(gain, 0.05),GRAVITY_MIN_DURATION_MS,POC_MAX_FEEDFORWARD_MS,))

    default_speed = (
        GRAVITY_UP_PULSE["speed"]
        if branch_name == "up"
        else GRAVITY_DOWN_PULSE["speed"]
    )

    default_direction = (
        GRAVITY_UP_PULSE["direction"]
        if branch_name == "up"
        else GRAVITY_DOWN_PULSE["direction"]
    )

    return {
        "direction": branch.get("direction", default_direction),
        "speed": int(branch.get("speed", default_speed)),
        "duration_ms": duration_ms,
        "branch": branch_name,
        "gain_deg_per_ms": gain,
    }


def feedback_move_elbow_with_model(target_angle, model, label="move"):
    """Feed-forward pulse from auto-cal model, then vision-closed-loop trim."""
    params_seed = None
    final_angle = None
    poc_live_update(phase="moving", target=target_angle, status=label)

    for step in range(1, GRAVITY_PULSE_MAX_STEPS + 1):
        elbow, diag = measure_elbow_angle()
        if elbow is None:
            print(f"    {label} step {step:02d}: vision failed")
            time.sleep(0.1)
            continue

        error = wrap_deg(target_angle - elbow)
        final_angle = elbow
        if abs(error) <= POC_FEEDFORWARD_TOLERANCE_DEG:
            print(f"    ✓ {label}: elbow={elbow:.2f}° err={error:+.2f}°")
            return True, model, elbow

        ff = pulse_params_from_model(model, error)
        ff["duration_ms"] = max(POC_MIN_TRIM_MS, int(ff["duration_ms"]))
        params_seed = {
            "direction": ff["direction"],
            "speed": ff["speed"],
            "duration_ms": ff["duration_ms"],
        }
        print(f"    {label} step {step:02d}: elbow={elbow:.2f}° err={error:+.2f}° "
              f"FF {ff['branch']} P{ff['direction']}B{ff['speed']},{ff['duration_ms']}")
        pulse_motor("B", ff["direction"], ff["speed"], ff["duration_ms"])

        elbow_after, _ = measure_elbow_angle()
        if elbow_after is None:
            continue
        error_after = wrap_deg(target_angle - elbow_after)
        final_angle = elbow_after
        if abs(error_after) <= POC_FEEDFORWARD_TOLERANCE_DEG:
            print(f"    ✓ {label}: elbow={elbow_after:.2f}° err={error_after:+.2f}°")
            return True, model, elbow_after

        # Trim with adaptive pulse using the same branch seed.
        ok, tuned, elbow_trim = vision_pulse_elbow_to_target(
            target_angle,
            params_seed,
            label=f"{label} trim",
            tolerance_deg=POC_FEEDFORWARD_TOLERANCE_DEG,
            min_pulse_ms=POC_MIN_TRIM_MS,
        )

        branch_name = branch_for_elbow_error(error_after)

        if isinstance(tuned, dict):
            model[branch_name]["duration_ms"] = int(
                tuned.get("duration_ms", model[branch_name]["duration_ms"])
            )
            model[branch_name]["speed"] = int(
                tuned.get("speed", model[branch_name]["speed"])
            )

        if ok:
            return True, model, elbow_trim

        stop_all_motors()
        print(
            f"  ✗ {label} aborted because the closed-loop trim "
            "reported unsafe or divergent motion."
        )
        return False, model, elbow_trim


def benchmark_trim_elbow_to_target(target_angle, initial_angle, model):
    """Option-23-only vision trim after the common one-shot command.

    The initial feed-forward pulse is deliberately *not* repeated here.  Each
    subsequent pulse is selected from a fresh camera error measurement and is
    recorded individually so the benchmark can distinguish one-shot response
    from genuine feedback correction.
    """
    tolerance = BENCHMARK_FEEDBACK_TOLERANCE_DEG
    final_angle = initial_angle
    pulse_trace = []
    feedback_started = time.perf_counter()

    if initial_angle is None:
        return {
            "ok": False,
            "final_angle": None,
            "pulse_count": 0,
            "pulse_trace": pulse_trace,
            "status": "missing_one_shot_endpoint",
            "feedback_duration_s": 0.0,
        }

    initial_error = wrap_deg(target_angle - initial_angle)
    if abs(initial_error) <= tolerance:
        return {
            "ok": True,
            "final_angle": initial_angle,
            "pulse_count": 0,
            "pulse_trace": pulse_trace,
            "status": "within_tolerance_after_one_shot",
            "feedback_duration_s": 0.0,
        }

    for step in range(1, BENCHMARK_MAX_CORRECTION_PULSES + 1):
        error_before = wrap_deg(target_angle - final_angle)
        correction = pulse_params_from_model(model, error_before)
        command = {
            "step": step,
            "before_deg": float(final_angle),
            "error_before_deg": float(error_before),
            "direction": correction["direction"],
            "pwm": int(correction["speed"]),
            "duration_ms": int(correction["duration_ms"]),
        }
        print(
            f"    correction {step:02d}: elbow={final_angle:.2f}° "
            f"err={error_before:+.2f}° -> "
            f"P{command['direction']}B{command['pwm']},{command['duration_ms']}"
        )
        pulse_motor(
            "B", command["direction"], command["pwm"], command["duration_ms"]
        )

        elbow_after = None
        diag_after = {}
        for _ in range(BENCHMARK_POST_PULSE_VISION_RETRIES):
            elbow_after, diag_after = measure_elbow_angle(motion=True)
            if elbow_after is not None:
                break
            time.sleep(MEASUREMENT_RETRY_DELAY)

        if elbow_after is None:
            command.update({
                "after_deg": None,
                "error_after_deg": None,
                "result": "post_pulse_vision_failed",
                "rejected_cycles": diag_after.get("rejected_cycles", []),
            })
            pulse_trace.append(command)
            stop_all_motors()
            return {
                "ok": False,
                "final_angle": final_angle,
                "pulse_count": len(pulse_trace),
                "pulse_trace": pulse_trace,
                "status": "post_pulse_vision_failed",
                "feedback_duration_s": time.perf_counter() - feedback_started,
            }

        error_after = wrap_deg(target_angle - elbow_after)
        actual_delta = wrap_deg(elbow_after - final_angle)
        expected_sign = (
            1 if command["direction"] == DIR_MAP["B"]["inc"] else -1
        )
        command.update({
            "after_deg": float(elbow_after),
            "error_after_deg": float(error_after),
            "actual_delta_deg": float(actual_delta),
        })
        final_angle = elbow_after

        if actual_delta * expected_sign < -0.5:
            command["result"] = "opposite_motion_safety_stop"
            pulse_trace.append(command)
            stop_all_motors()
            return {
                "ok": False,
                "final_angle": final_angle,
                "pulse_count": len(pulse_trace),
                "pulse_trace": pulse_trace,
                "status": "opposite_motion_safety_stop",
                "feedback_duration_s": time.perf_counter() - feedback_started,
            }

        if abs(error_after) > abs(error_before) + 3.0:
            command["result"] = "divergence_safety_stop"
            pulse_trace.append(command)
            stop_all_motors()
            return {
                "ok": False,
                "final_angle": final_angle,
                "pulse_count": len(pulse_trace),
                "pulse_trace": pulse_trace,
                "status": "divergence_safety_stop",
                "feedback_duration_s": time.perf_counter() - feedback_started,
            }

        if abs(error_after) <= tolerance:
            command["result"] = "within_tolerance"
            pulse_trace.append(command)
            print(
                f"    ✓ benchmark trim: elbow={elbow_after:.2f}° "
                f"err={error_after:+.2f}° after {len(pulse_trace)} correction pulse(s)"
            )
            return {
                "ok": True,
                "final_angle": final_angle,
                "pulse_count": len(pulse_trace),
                "pulse_trace": pulse_trace,
                "status": "corrected_within_tolerance",
                "feedback_duration_s": time.perf_counter() - feedback_started,
            }

        command["result"] = "continue"
        pulse_trace.append(command)

    stop_all_motors()
    return {
        "ok": False,
        "final_angle": final_angle,
        "pulse_count": len(pulse_trace),
        "pulse_trace": pulse_trace,
        "status": "maximum_correction_pulses_reached",
        "feedback_duration_s": time.perf_counter() - feedback_started,
    }


def run_autocal_feedback_poc():
    """PoC: auto-calibrate elbow pulse model, then run vision feedback up/down cycles."""
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate the three-marker reference pose first (option 1).")
        return []

    print("\n" + "=" * 64)
    print("AUTO-CALIBRATED FEEDBACK CONTROL — PROOF OF CONCEPT")
    print("=" * 64)
    print("Phase 1: optical probe learns up/down pulse gains (deg/ms).")
    print("Phase 2: feed-forward + vision trim moves elbow between targets.")
    print("Phase 3: vision-supervised hold at each endpoint.")
    print("Live camera window opens during calibration and control (like option 6).")

    elbow_now, diag = measure_elbow_angle()
    if elbow_now is None:
        print(f"✗ Cannot see all three markers. {diag}")
        return []

    try:
        recal = (input("Re-run auto probe calibration? [Y/n]: ").strip().lower() or "y")
        up_default = elbow_now + 15.0
        down_default = elbow_now - 15.0
        up_target = float(input(f"Up elbow target [{up_default:.1f}]: ").strip() or up_default)
        down_target = float(input(f"Down elbow target [{down_default:.1f}]: ").strip() or down_default)
        up_target, _ = clamp_motor_angle("B", up_target)
        down_target, _ = clamp_motor_angle("B", down_target)
        cycles = int(input(f"Feedback cycles [{POC_CYCLES}]: ").strip() or POC_CYCLES)
        hold_s = float(input(f"Hold after each move [s] [{POC_HOLD_SECONDS}]: ").strip()
                       or POC_HOLD_SECONDS)
    except ValueError:
        print("✗ Enter valid numbers.")
        return []

    poc_live_start(up_target, down_target, cycles=cycles)
    results = []
    model = None
    run_succeeded = False
    stop_all_motors()

    try:
        model = None if recal.startswith("y") else load_pulse_model()
        if model is None:
            model = auto_calibrate_elbow_pulse_model()
        if model is None:
            return []

        # Probing moves the arm. Restore the exact pre-probe elbow reference
        # before starting cycle 1 so the demonstration has a controlled start.
        reference_elbow = float(model.get("reference_elbow_deg", elbow_now))
        print(f"\n--- RESTORING PRE-PROBE REFERENCE: elbow={reference_elbow:.2f}° ---")
        restored, model, restored_elbow = feedback_move_elbow_with_model(
            reference_elbow, model, label="Reference restore"
        )
        if not restored:
            print("✗ Could not restore the pre-probe pose safely; demonstration not started.")
            return []
        print(f"✓ Pre-probe reference restored at elbow={restored_elbow:.2f}°")

        print("\n--- FEEDBACK CONTROL DEMONSTRATION ---")
        for cycle in range(1, max(1, cycles) + 1):
            print(f"\nCycle {cycle}/{cycles}")
            poc_live_update(cycle=cycle, phase="control", status=f"Cycle {cycle}/{cycles}")

            ok_up, model, elbow_up = feedback_move_elbow_with_model(
                up_target, model, label=f"UP cycle {cycle}"
            )
            results.append({
                "phase": "control", "cycle": cycle, "endpoint": "up",
                "target_deg": up_target, "actual_deg": elbow_up, "ok": ok_up,
                "pwm_up": model["up"]["speed"], "ms_up": model["up"]["duration_ms"],
                "gain_up": model["up"]["deg_per_ms"],
                "pwm_down": model["down"]["speed"], "ms_down": model["down"]["duration_ms"],
                "gain_down": model["down"]["deg_per_ms"],
                "timestamp": datetime.now().isoformat(timespec="seconds"),
            })
            if ok_up:
                hold_ok = hold_target_pose(
                    {"B": up_target}, duration_seconds=hold_s,
                    pulse_model=model, deadband_deg=POC_FEEDFORWARD_TOLERANCE_DEG,
                )
                if not hold_ok:
                    ok_up = False
                    results[-1]["ok"] = False

            if not ok_up:
                stop_all_motors()
                print(
                    f"✗ Option 16 stopped during UP cycle {cycle}. "
                    "Return the arm manually to a safe pose."
                )
                break

            ok_down, model, elbow_down = feedback_move_elbow_with_model(
                down_target, model, label=f"DOWN cycle {cycle}"
            )

            if not ok_down:
                stop_all_motors()
                print(
                    f"✗ Option 16 stopped during DOWN cycle {cycle}. "
                    "Return the arm manually to a safe pose."
                )
                break
            results.append({
                "phase": "control", "cycle": cycle, "endpoint": "down",
                "target_deg": down_target, "actual_deg": elbow_down, "ok": ok_down,
                "pwm_up": model["up"]["speed"], "ms_up": model["up"]["duration_ms"],
                "gain_up": model["up"]["deg_per_ms"],
                "pwm_down": model["down"]["speed"], "ms_down": model["down"]["duration_ms"],
                "gain_down": model["down"]["deg_per_ms"],
                "timestamp": datetime.now().isoformat(timespec="seconds"),
            })
            if ok_down:
                hold_ok = hold_target_pose(
                    {"B": down_target}, duration_seconds=hold_s,
                    pulse_model=model, deadband_deg=POC_FEEDFORWARD_TOLERANCE_DEG,
                )
                if not hold_ok:
                    ok_down = False
                    results[-1]["ok"] = False

            if not ok_down:
                stop_all_motors()
                print(
                    f"✗ Option 16 stopped because the DOWN hold failed in cycle {cycle}. "
                    "Previous model preserved."
                )
                break

        expected_endpoints = 2 * max(1, cycles)
        run_succeeded = (
            len(results) == expected_endpoints
            and all(bool(row.get("ok")) for row in results)
        )

    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        stop_all_motors()
        poc_live_stop()

    errors = [abs(wrap_deg(r["target_deg"] - r["actual_deg"]))
              for r in results if r.get("actual_deg") is not None and r.get("ok")]
    if errors:
        print(f"\nEndpoint MAE: {float(np.mean(errors)):.2f}°  "
              f"(max {float(np.max(errors)):.2f}°)")

    if model is not None and run_succeeded:
        save_pulse_model(model)
        print("\nFinal auto-calibrated commands:")
        u, d = model["up"], model["down"]
        print(f"  UP   P{u['direction']}B{u['speed']},{u['duration_ms']}  ({u['deg_per_ms']:.4f}°/ms)")
        print(f"  DOWN P{d['direction']}B{d['speed']},{d['duration_ms']}  ({d['deg_per_ms']:.4f}°/ms)")
        save_final_poc_parameters()
    elif model is not None:
        print("\n✗ Option 16 did not complete all moves and holds; previous saved model was preserved.")

    if results:
        filename = os.path.join(
            DATA_FOLDER, f"autocal_feedback_poc_{datetime.now():%Y%m%d_%H%M%S}.csv"
        )
        with open(filename, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=results[0].keys())
            writer.writeheader()
            writer.writerows(results)
        print(f"✓ PoC log saved: {filename}")

    return results


def _pulse_command(branch):
    return f"P{branch['direction']}B{int(branch['speed'])},{int(branch['duration_ms'])}"


def _duration_for_step_deg(deg_per_ms, step_deg, min_ms=15, max_ms=220):
    if deg_per_ms <= 0:
        return None
    return int(np.clip(abs(step_deg) / deg_per_ms, min_ms, max_ms))


def build_final_poc_parameters(step_deg=15.0):
    """Assemble paper-ready final parameter set from PoC outputs and current config."""
    pulse_model = load_pulse_model()
    if pulse_model is None:
        pulse_model = {
            "motor": "B",
            "up": dict(GRAVITY_UP_PULSE, label="up", direction="R",
                       deg_per_ms=100 / max(GRAVITY_UP_PULSE["duration_ms"], 1) * 0.5),
            "down": dict(GRAVITY_DOWN_PULSE, label="down", direction="F",
                         deg_per_ms=30 / max(GRAVITY_DOWN_PULSE["duration_ms"], 1) * 0.5),
        }

    up = pulse_model.get("up", {})
    down = pulse_model.get("down", {})
    up_gain = float(up.get("deg_per_ms", 0.1))
    down_gain = float(down.get("deg_per_ms", 0.3))
    up_ms_15 = _duration_for_step_deg(up_gain, step_deg)
    down_ms_15 = _duration_for_step_deg(down_gain, step_deg)

    cal = CALIBRATION if CALIBRATION.get("calibrated", False) else {}
    return {
        "title": "Vision-guided PWM pulse PoC — final parameter set",
        "updated_at": datetime.now().isoformat(timespec="seconds"),
        "purpose": "Quick reuse for experiments and IEEE paper reporting",
        "error_definition": {
            "formula": "error = wrap_deg(target_angle - measured_angle)",
            "measured_elbow_angle": "wrap( angle(elbow->wrist) - angle(base->elbow) ) + elbow_offset",
            "units": "degrees in calibrated joint convention (not pixel error)",
            "acceptance_tolerance_deg": POC_FEEDFORWARD_TOLERANCE_DEG,
            "hold_deadband_deg": HOLD_DEADBAND_DEG,
            "note": "Blue LED overlay tracks pixels; reported error is angular target mismatch.",
        },
        "poc_findings_motivating_paper": [
            "Gravity asymmetry: upward elbow moves need much longer/higher-energy PWM pulses than downward moves.",
            "Auto-probe measured unequal deg/ms gains for PRB (up) vs PFB (down); both duration and PWM must be tuned.",
            "Single-camera three-LED TDM vision is sufficient for pulse-based feedback but elbow angle couples all three markers.",
            "Vision-supervised hold with deadband avoids continuous motor energization while limiting sag.",
            "Pixel overlay accuracy does not guarantee small angular error; calibration frame and pulse dynamics dominate endpoint error.",
        ],
        "hardware": {
            "camera_id": CAMERA_ID,
            "serial_port": SERIAL_PORT,
            "baud_rate": BAUD_RATE,
            "frame_size": [FRAME_WIDTH, FRAME_HEIGHT],
            "markers": {"C": "base/shoulder pivot", "B": "elbow", "A": "wrist"},
            "motors": {"A": "shoulder", "B": "elbow"},
        },
        "vision_parameters": {
            "measurement_cycles": MEASUREMENT_CYCLES,
            "min_valid_cycles": MIN_VALID_CYCLES,
            "hold_measurement_cycles": HOLD_MEASUREMENT_CYCLES,
            "max_link_length_rel_error": MAX_LINK_LENGTH_REL_ERROR,
            "live_detect_samples": LIVE_DETECT_SAMPLES,
            "live_stability_window": LIVE_STABILITY_WINDOW,
            "live_position_deadband_px": LIVE_POSITION_DEADBAND_PX,
            "upper_link_px_mean": cal.get("upper_length_px_mean"),
            "forearm_link_px_mean": cal.get("fore_length_px_mean"),
        },
        "manual_seed_commands": {
            "up_against_gravity": _pulse_command({
                "direction": GRAVITY_UP_PULSE["direction"],
                "speed": GRAVITY_UP_PULSE["speed"],
                "duration_ms": GRAVITY_UP_PULSE["duration_ms"],
            }),
            "down_with_gravity": _pulse_command({
                "direction": GRAVITY_DOWN_PULSE["direction"],
                "speed": GRAVITY_DOWN_PULSE["speed"],
                "duration_ms": GRAVITY_DOWN_PULSE["duration_ms"],
            }),
            "source": "Initial bench tuning (Okcode/SpedUp_Down.txt)",
        },
        "learned_elbow_pulse_model": pulse_model,
        "recommended_commands": {
            "up": _pulse_command({
                "direction": up.get("direction", "R"),
                "speed": up.get("speed", 50),
                "duration_ms": up.get("duration_ms", GRAVITY_UP_PULSE["duration_ms"]),
            }),
            "down": _pulse_command({
                "direction": down.get("direction", "F"),
                "speed": down.get("speed", 50),
                "duration_ms": down.get("duration_ms", GRAVITY_DOWN_PULSE["duration_ms"]),
            }),
            f"estimated_for_{int(step_deg)}deg_step": {
                "up": (f"P{up.get('direction', 'R')}B{int(up.get('speed', 50))},{up_ms_15}"
                       if up_ms_15 else None),
                "down": (f"P{down.get('direction', 'F')}B{int(down.get('speed', 50))},{down_ms_15}"
                         if down_ms_15 else None),
            },
            "gain_ratio_up_over_down": round(up_gain / max(down_gain, 1e-6), 2),
        },
        "control_parameters": {
            "poc_cycles": POC_CYCLES,
            "poc_hold_seconds": POC_HOLD_SECONDS,
            "poc_tolerance_deg": POC_FEEDFORWARD_TOLERANCE_DEG,
            "gravity_angle_tolerance_deg": GRAVITY_ANGLE_TOLERANCE,
            "probe_speed_pwm": PROBE_SPEED,
            "probe_start_ms": PROBE_START_MS,
            "probe_step_ms": PROBE_STEP_MS,
            "pulse_min_ms": GRAVITY_MIN_DURATION_MS,
            "pulse_max_ms": GRAVITY_MAX_DURATION_MS,
            "pwm_min": GRAVITY_MIN_SPEED,
            "pwm_max": GRAVITY_MAX_SPEED,
        },
        "paper_experiments": [
            {
                "id": "E1",
                "title": "Gravity asymmetry quantification",
                "menu_option": 16,
                "procedure": "Auto-probe PRB/PFB; report deg/ms, recommended ms for 15 deg step, gain ratio.",
                "metrics": ["deg_per_ms_up", "deg_per_ms_down", "gain_ratio", "PRB/PFB commands"],
            },
            {
                "id": "E2",
                "title": "Auto-cal vs manual seed convergence",
                "menu_option": "16 vs 17",
                "procedure": "Compare option 16 learned commands with manual PRB50,100 / PFB50,30 seeds over 5 cycles.",
                "metrics": ["endpoint_MAE_deg", "final_PWM_ms", "corrections_per_hold"],
            },
            {
                "id": "E3",
                "title": "Vision repeatability baseline",
                "menu_option": 11,
                "procedure": "Arm stationary; record shoulder/elbow SD to separate vision noise from mechanical error.",
                "metrics": ["shoulder_SD_deg", "elbow_SD_deg"],
            },
            {
                "id": "E4",
                "title": "Pulse-only hold vs continuous PWM",
                "menu_option": "10 vs 12",
                "procedure": "Hold endpoint with vision pulses (10) vs brief continuous H command (12); compare drift. Both modes now auto-save angle CSV + RMS summary under experiment_data/.",
                "metrics": ["hold_error_RMS", "motor_on_time_percent"],
            },
            {
                "id": "E5",
                "title": "Overlay vs control angle consistency",
                "menu_option": "6 + 16",
                "procedure": "Verify blue triangle tracks LEDs while logging angular error during PoC moves.",
                "metrics": ["pixel_deadband_px", "angular_error_deg"],
            },
        ],
        "quick_start": {
            "1_calibrate_pose": "Menu 1 — set known reference pose",
            "2_run_poc": "Menu 16 — auto-calibrate + 5 up/down cycles with live camera",
            "3_export_params": "Menu 18 — refresh poc_final_parameters.json",
            "4_manual_test": "Menu 7 — send recommended_commands up/down",
        },
    }


def save_final_poc_parameters(step_deg=15.0):
    params = build_final_poc_parameters(step_deg=step_deg)
    with open(POC_FINAL_PARAMS_FILE, "w", encoding="utf-8") as f:
        json.dump(params, f, indent=2)
    print(f"✓ Final PoC parameters saved: {POC_FINAL_PARAMS_FILE}")
    return params


def load_final_poc_parameters():
    if not os.path.exists(POC_FINAL_PARAMS_FILE):
        return None
    try:
        with open(POC_FINAL_PARAMS_FILE, "r", encoding="utf-8") as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError) as exc:
        print(f"⚠️ Could not load final parameters: {exc}")
        return None


def apply_final_poc_parameters(params=None):
    """Apply saved final parameters to runtime globals for quick reuse."""
    global GRAVITY_UP_PULSE, GRAVITY_DOWN_PULSE, POC_CYCLES, POC_HOLD_SECONDS
    global POC_FEEDFORWARD_TOLERANCE_DEG, GRAVITY_ANGLE_TOLERANCE, PROBE_SPEED

    if params is None:
        params = load_final_poc_parameters()
    if not params:
        print("✗ No final parameter file found. Run export first (menu 18).")
        return False

    model = params.get("learned_elbow_pulse_model", {})
    up = model.get("up", {})
    down = model.get("down", {})
    if up:
        GRAVITY_UP_PULSE = {
            "direction": up.get("direction", "R"),
            "speed": int(up.get("speed", 50)),
            "duration_ms": int(up.get("duration_ms", 100)),
        }
    if down:
        GRAVITY_DOWN_PULSE = {
            "direction": down.get("direction", "F"),
            "speed": int(down.get("speed", 50)),
            "duration_ms": int(down.get("duration_ms", 30)),
        }

    ctrl = params.get("control_parameters", {})
    POC_CYCLES = int(ctrl.get("poc_cycles", POC_CYCLES))
    POC_HOLD_SECONDS = float(ctrl.get("poc_hold_seconds", POC_HOLD_SECONDS))
    POC_FEEDFORWARD_TOLERANCE_DEG = float(ctrl.get("poc_tolerance_deg", POC_FEEDFORWARD_TOLERANCE_DEG))
    GRAVITY_ANGLE_TOLERANCE = float(ctrl.get("gravity_angle_tolerance_deg", GRAVITY_ANGLE_TOLERANCE))
    PROBE_SPEED = int(ctrl.get("probe_speed_pwm", PROBE_SPEED))

    print("✓ Final PoC parameters applied to runtime.")
    rec = params.get("recommended_commands", {})
    print(f"  UP   {rec.get('up', _pulse_command(GRAVITY_UP_PULSE))}")
    print(f"  DOWN {rec.get('down', _pulse_command(GRAVITY_DOWN_PULSE))}")
    return True


def print_final_poc_summary(params=None):
    if params is None:
        params = load_final_poc_parameters()
    if not params:
        params = save_final_poc_parameters()
    print("\n" + "=" * 64)
    print(params.get("title", "Final PoC parameters"))
    print("=" * 64)
    err = params.get("error_definition", {})
    print(f"Error: {err.get('formula')}  (tolerance {err.get('acceptance_tolerance_deg')}°)")
    rec = params.get("recommended_commands", {})
    print(f"Recommended UP:   {rec.get('up')}")
    print(f"Recommended DOWN: {rec.get('down')}")
    est = rec.get("estimated_for_15deg_step", {})
    if est.get("up") or est.get("down"):
        print(f"Estimated 15° step: up={est.get('up')}  down={est.get('down')}")
    print(f"Gain ratio (up/down): {rec.get('gain_ratio_up_over_down')}")
    print("\nPaper experiments:")
    for exp in params.get("paper_experiments", []):
        print(f"  {exp.get('id')}: {exp.get('title')}  [option {exp.get('menu_option')}]")
    print(f"\nFile: {POC_FINAL_PARAMS_FILE}")


def export_or_load_final_poc_parameters():
    print("\nFINAL PoC PARAMETER SET")
    print("1  Export current PoC results to poc_final_parameters.json")
    print("2  Load saved parameters into runtime")
    print("3  Print summary only")
    choice = input("Select [1]: ").strip() or "1"
    if choice == "2":
        apply_final_poc_parameters()
        return load_final_poc_parameters()
    if choice == "3":
        print_final_poc_summary()
        return load_final_poc_parameters()
    try:
        step = float(input("Nominal step size for ms estimates [15]: ").strip() or "15")
    except ValueError:
        step = 15.0
    params = save_final_poc_parameters(step_deg=step)
    print_final_poc_summary(params)
    return params


def move_to_angle(motor, target_angle, kp_speed=1.0, tolerance=3.0,
                  max_speed=65, max_iterations=40, max_lost_cycles=5):
    """Closed-loop move of shoulder motor A or elbow motor B.
    Uses a short initial kick pulse to reduce static friction and then applies
    proportional corrective pulses while tracking the measured angle.
    """
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate the three-marker reference pose first.")
        return False

    target_angle, clipped = clamp_motor_angle(motor, target_angle)
    if clipped:
        label = "shoulder" if motor == "A" else "elbow"
        print(f"  ⚠️ Target clipped to within-limit {label} angle {target_angle:.2f}°")

    joint_name = "shoulder" if motor == "A" else "elbow"
    print(f"\nMoving {joint_name} (motor {motor}) to {target_angle:.1f}°")
    previous_actual = None
    no_motion_count = 0
    lost_cycles = 0

    for iteration in range(1, max_iterations + 1):
        shoulder, elbow_angle, diag = capture_tdm_cycle()
        actual = shoulder if motor == "A" else elbow_angle
        if actual is None:
            lost_cycles += 1
            stop_all_motors()
            print(f"  ⚠️ Marker lost ({lost_cycles}/{max_lost_cycles}); motors stopped. {diag}")
            if lost_cycles >= max_lost_cycles:
                print("  ✗ Aborted: cannot measure all three markers reliably.")
                return False
            continue
        lost_cycles = 0

        error = wrap_deg(target_angle - actual)
        print(f"  {iteration:02d}: shoulder={shoulder:7.2f}°, elbow={elbow_angle:7.2f}°, "
              f"controlled={actual:7.2f}°, error={error:+6.2f}°")

        if abs(error) <= tolerance:
            time.sleep(0.15)
            verify_shoulder, verify_elbow, _ = capture_tdm_cycle()
            verified = verify_shoulder if motor == "A" else verify_elbow
            if verified is not None and abs(wrap_deg(target_angle - verified)) <= tolerance:
                stop_all_motors()
                print(f"  ✓ Reached {verified:.2f}°; motors are OFF.")
                if AUTO_HOLD_AFTER_SUCCESS:
                    hold_target_pose({motor: target_angle}, duration_seconds=AUTO_HOLD_SECONDS)
                return True
            print("  Verification changed; continuing.")
            previous_actual = verified
            continue

        direction = DIR_MAP[motor]["inc"] if error > 0 else DIR_MAP[motor]["dec"]

        # ---- Backlash compensation: first pulse is stronger ----
        if iteration == 1:
            # Kick-start: higher speed and longer duration to overcome stiction
            speed = min(max_speed, 80)           # 80% speed
            duration_ms = 150                    # 150 ms
            print(f"       kick-start pulse: {direction}{motor}, speed={speed}%, duration={duration_ms} ms")
        else:
            # Normal pulse calculation
            speed = int(np.clip(MIN_COMMAND_SPEED + kp_speed * abs(error), MIN_COMMAND_SPEED, max_speed))
            duration_ms = int(np.clip(PULSE_MIN_MS + PULSE_MS_PER_DEG * abs(error),
                                      PULSE_MIN_MS, PULSE_MAX_MS))
            print(f"       pulse: {direction}{motor}, speed={speed}%, duration={duration_ms} ms")

        pulse_motor(motor, direction, speed, duration_ms)

        # ---- Motion detection ----
        # Do not abort immediately on a few unchanged measurements; the LED may need
        # additional pulse energy or a slightly longer settle interval before the next
        # measurement reflects the movement.
        if previous_actual is not None and abs(wrap_deg(actual - previous_actual)) < 0.35:
            no_motion_count += 1
        else:
            no_motion_count = 0
        if no_motion_count >= 4:
            print(f"  ⚠️ No motion detected for {no_motion_count} consecutive measurements; continuing with the next pulse.")
        previous_actual = actual

    stop_all_motors()
    print("  ✗ Timeout; motors stopped safely.")
    return False


def load_midpoint_targets(require_summary=False):
    """Load saved shoulder/elbow mid-point raw angles.

    By default the arm-limit map is a deterministic fallback for older data.
    Set ``require_summary=True`` for publication experiments that must use the
    explicitly saved ``midpoint_summary.json`` and must never adopt the arm's
    current pose as a new reference.
    """
    summary_path = os.path.join(MIDPOINT_FOLDER, "midpoint_summary.json")
    if os.path.exists(summary_path):
        try:
            with open(summary_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            s = data.get("shoulder_center_raw_deg")
            e = data.get("elbow_center_raw_deg")
            if s is not None and e is not None:
                return {
                    "shoulder_center_raw_deg": float(s),
                    "elbow_center_raw_deg": float(e),
                    "source": summary_path,
                }
        except (OSError, json.JSONDecodeError, TypeError, ValueError):
            pass
    if require_summary:
        return None
    if ARM_LIMITS.get("active"):
        s = ARM_LIMITS.get("shoulder_center_raw_deg")
        e = ARM_LIMITS.get("elbow_center_raw_deg")
        if s is not None and e is not None:
            return {
                "shoulder_center_raw_deg": float(s),
                "elbow_center_raw_deg": float(e),
                "source": ARM_LIMITS_FILE,
            }
        s_min = ARM_LIMITS.get("shoulder_raw_min")
        s_max = ARM_LIMITS.get("shoulder_raw_max")
        e_min = ARM_LIMITS.get("elbow_raw_min")
        e_max = ARM_LIMITS.get("elbow_raw_max")
        if None not in (s_min, s_max, e_min, e_max):
            margin = float(ARM_LIMITS.get("margin_deg", 0.0))
            return {
                "shoulder_center_raw_deg": float(circular_midpoint_deg(s_min + margin, s_max - margin)),
                "elbow_center_raw_deg": float(circular_midpoint_deg(e_min + margin, e_max - margin)),
                "source": ARM_LIMITS_FILE + " (from min/max)",
            }
    return None


def midpoint_steering_hint(d_s, d_e, tol=3.0):
    """Return on-screen coaching for which jog key reduces mid-point error.

    Mapping confirmed from your bench log:
      SF (1/PFA) decreases shoulder raw   SR (2/PRA) increases shoulder raw
      ED (4/PFB) makes elbow more negative EU (3/PRB) makes elbow less negative
    dS = target_S - now_S,  dE = target_E - now_E
    """
    s_ok = abs(d_s) <= tol
    e_ok = abs(d_e) <= tol
    if s_ok and e_ok:
        return "NEAR MID — press Esc, then Enter to calibrate", True

    parts = []
    # Shoulder: negative dS => NOW too high => need SF to lower S
    if not s_ok:
        if d_s < 0:
            parts.append(f"S high by {abs(d_s):.0f}deg -> press 1/SF")
        else:
            parts.append(f"S low by {abs(d_s):.0f}deg -> press 2/SR")
    else:
        parts.append("S OK")

    # Elbow: negative dE => NOW too high (e.g. -120 vs -137) => need ED
    #         positive dE => NOW too low  (e.g. -164 vs -137) => need EU
    if not e_ok:
        if d_e < 0:
            parts.append(f"E high by {abs(d_e):.0f}deg -> press 4/ED")
        else:
            parts.append(f"E low by {abs(d_e):.0f}deg -> press 3/EU")
    else:
        parts.append("E OK")

    # Prioritize the larger error so user fixes one joint at a time
    if abs(d_s) >= abs(d_e) and not s_ok:
        first = "1/SF" if d_s < 0 else "2/SR"
        priority = f"NEXT: {first} (fix shoulder first)"
    elif not e_ok:
        first = "4/ED" if d_e < 0 else "3/EU"
        priority = f"NEXT: {first} (fix elbow first)"
    else:
        priority = "NEXT: fine-tune"
    return priority + "  |  " + "  ".join(parts), False


def calibrate_three_marker_reference():
    """Calibrate one known pose rather than fitting separate individual LED circles."""
    global CALIBRATION
    print("\n" + "=" * 64)
    print("THREE-MARKER REFERENCE CALIBRATION")
    print("=" * 64)
    print("Markers: C=fixed base, A=wrist, B=elbow.")
    print("Set the arm at the mid-point (or other known pose). Camera must stay fixed.")

    mid = load_midpoint_targets()
    if mid:
        print("\nSaved mid-point targets (raw image angles):")
        print(f"  Shoulder center raw ≈ {mid['shoulder_center_raw_deg']:.2f}°")
        print(f"  Elbow center raw    ≈ {mid['elbow_center_raw_deg']:.2f}°")
        print(f"  Source: {mid['source']}")
    else:
        print("\n⚠️ No mid-point file yet. Run option 0 / 1m first, or set any known pose.")

    print("\nHow to set the pose:")
    print("  L = Live view (recommended) — stay on ONE camera window")
    print("      Keys: 1=SF  2=SR  3=EU  4=ED   (live dS/dE on same screen)")
    print("      M = motor panel buttons, then auto-remeasure when you close it")
    print("  M = Motor panel only (from this menu)")
    print("  Enter = arm already at the reference pose — continue to capture")

    target_s = mid["shoulder_center_raw_deg"] if mid else None
    target_e = mid["elbow_center_raw_deg"] if mid else None

    while True:
        pose_cmd = input("\nPose setup [L=live view / M=motor panel / Enter=ready]: ").strip().upper()
        if pose_cmd == "L":
            print("Live view: use 1/2/3/4 only. Watch dS/dE on the SAME window. Esc when NEAR MID.")
            live_view(
                target_shoulder_raw=target_s,
                target_elbow_raw=target_e,
                window_title="Option 1 — set mid-point",
            )
            continue
        if pose_cmd == "M":
            print("Motor panel (no live mid-point). Prefer L + keys 1/2/3/4 for mid-point.")
            motor_jog_panel()
            continue
        if pose_cmd == "":
            break
        print("  Type L, M, or press Enter.")

    try:
        default_s = "0"
        default_e = "0"
        shoulder_ref = float(input(f"Known shoulder angle at this pose [{default_s}]: ").strip() or default_s)
        elbow_ref = float(input(f"Known elbow angle at this pose [{default_e}]: ").strip() or default_e)
    except ValueError:
        print("✗ Enter valid numeric angles.")
        return False

    print("\nStandardised calibration procedure:")
    print(" - Prefer the mid-point pose from option 0 (not hard stops).")
    print(" - Ensure the camera is rigid and does not move during the procedure.")
    print(" - Keep ambient lighting stable; avoid touching the rig while capturing.")
    try:
        repeats = int(input("Number of calibration repeats to assess repeatability [1]: ").strip() or "1")
    except ValueError:
        repeats = 1

    stop_all_motors()
    all_calibs = []
    for rep in range(1, max(1, repeats) + 1):
        while True:
            ready = input(
                f"\nRepeat {rep}/{repeats}: pose ready?\n"
                "  Enter = capture now, L = live view again, M = motor panel: "
            ).strip().upper()
            if ready == "L":
                live_view(
                    target_shoulder_raw=target_s,
                    target_elbow_raw=target_e,
                    window_title="Option 1 — set mid-point",
                )
                continue
            if ready == "M":
                motor_jog_panel()
                continue
            if ready == "":
                break
            print("  Enter / L / M only.")

        stop_all_motors()

        samples = []
        for attempt in range(1, 6):
            base = capture_marker_centroid(MARKER_BASE)
            elbow = capture_marker_centroid(MARKER_ELBOW)
            wrist = capture_marker_centroid(MARKER_WRIST)
            if base is not None and elbow is not None and wrist is not None:
                samples.append((base, elbow, wrist))
            else:
                print(f"  Capture {attempt}: missing marker; retrying.")
            time.sleep(0.12)

        if len(samples) < 3:
            print("✗ Calibration failed for this repeat: all three LEDs must be detected clearly.")
            continue

        # median marker pixel positions
        bases = np.asarray([s[0] for s in samples], dtype=float)
        elbows = np.asarray([s[1] for s in samples], dtype=float)
        wrists = np.asarray([s[2] for s in samples], dtype=float)
        ref_base = (float(np.median(bases[:, 0])), float(np.median(bases[:, 1])))
        ref_elbow = (float(np.median(elbows[:, 0])), float(np.median(elbows[:, 1])))
        ref_wrist = (float(np.median(wrists[:, 0])), float(np.median(wrists[:, 1])))

        raws_all = [raw_angles_from_points(*sample) for sample in samples]
        s_vals = [r[0] for r in raws_all]
        e_vals = [r[1] for r in raws_all]
        u_vals = np.asarray([r[2] for r in raws_all], dtype=float)
        f_vals = np.asarray([r[3] for r in raws_all], dtype=float)
        s_mask, s_med = circular_tolerance_mask(s_vals, CALIBRATION_REPEAT_ANGLE_TOL_DEG)
        e_mask, e_med = circular_tolerance_mask(e_vals, CALIBRATION_REPEAT_ANGLE_TOL_DEG)
        u_med = float(np.median(u_vals))
        f_med = float(np.median(f_vals))
        u_mask = np.abs(u_vals - u_med) / max(u_med, 1.0) <= CALIBRATION_REPEAT_LINK_REL_TOL
        f_mask = np.abs(f_vals - f_med) / max(f_med, 1.0) <= CALIBRATION_REPEAT_LINK_REL_TOL
        sample_mask = s_mask & e_mask & u_mask & f_mask
        raws = [r for r, keep in zip(raws_all, sample_mask) if keep]
        kept_samples = [s for s, keep in zip(samples, sample_mask) if keep]
        if len(raws) < 3:
            print(f"  ✗ Repeat {rep} rejected: only {len(raws)}/5 internally consistent captures.")
            continue
        if len(raws) < len(raws_all):
            print(f"  Robust filter retained {len(raws)}/{len(raws_all)} captures in repeat {rep}.")

        bases = np.asarray([s[0] for s in kept_samples], dtype=float)
        elbows = np.asarray([s[1] for s in kept_samples], dtype=float)
        wrists = np.asarray([s[2] for s in kept_samples], dtype=float)
        ref_base = (float(np.median(bases[:, 0])), float(np.median(bases[:, 1])))
        ref_elbow = (float(np.median(elbows[:, 0])), float(np.median(elbows[:, 1])))
        ref_wrist = (float(np.median(wrists[:, 0])), float(np.median(wrists[:, 1])))

        shoulder_raw = circular_mean_deg([r[0] for r in raws])
        elbow_raw = circular_mean_deg([r[1] for r in raws])
        upper_lengths = [r[2] for r in raws]
        fore_lengths = [r[3] for r in raws]

        if mid:
            ds = abs(wrap_deg(shoulder_raw - mid["shoulder_center_raw_deg"]))
            de = abs(wrap_deg(elbow_raw - mid["elbow_center_raw_deg"]))
            print(f"  Measured raw: shoulder={shoulder_raw:.2f}°  elbow={elbow_raw:.2f}°")
            print(f"  Distance to mid-point: ΔS={ds:.2f}°  ΔE={de:.2f}°")
            if ds > 8.0 or de > 8.0:
                print("  ⚠️ Far from saved mid-point; consider L/M to re-position before accepting.")
                keep = (input("  Keep this pose for calibration? [Y/n]: ").strip().lower() or "y")
                if keep not in {"y", "yes"}:
                    continue

        cal = {
            "shoulder_offset_deg": float(wrap_deg(shoulder_ref - shoulder_raw)),
            "elbow_offset_deg": float(wrap_deg(elbow_ref - elbow_raw)),
            "reference_shoulder_deg": shoulder_ref,
            "reference_elbow_deg": elbow_ref,
            "reference_raw_shoulder_deg": float(shoulder_raw),
            "reference_raw_elbow_deg": float(elbow_raw),
            "upper_length_px_mean": float(np.mean(upper_lengths)),
            "upper_length_px_std": float(np.std(upper_lengths)),
            "fore_length_px_mean": float(np.mean(fore_lengths)),
            "fore_length_px_std": float(np.std(fore_lengths)),
            "reference_base_px": ref_base,
            "reference_elbow_px": ref_elbow,
            "reference_wrist_px": ref_wrist,
            "accepted_internal_captures": int(len(raws)),
            "requested_internal_captures": int(len(raws_all)),
            "created": datetime.now().isoformat(timespec="seconds"),
        }
        all_calibs.append(cal)

    if not all_calibs:
        print("✗ All calibration repeats failed.")
        return False

    # Reject inconsistent complete repeats before saving the calibration.
    s_repeat = [c["reference_raw_shoulder_deg"] for c in all_calibs]
    e_repeat = [c["reference_raw_elbow_deg"] for c in all_calibs]
    u_repeat = np.asarray([c["upper_length_px_mean"] for c in all_calibs], dtype=float)
    f_repeat = np.asarray([c["fore_length_px_mean"] for c in all_calibs], dtype=float)
    s_mask, s_centre = circular_tolerance_mask(s_repeat, CALIBRATION_REPEAT_ANGLE_TOL_DEG)
    e_mask, e_centre = circular_tolerance_mask(e_repeat, CALIBRATION_REPEAT_ANGLE_TOL_DEG)
    u_centre = float(np.median(u_repeat))
    f_centre = float(np.median(f_repeat))
    repeat_mask = (s_mask & e_mask &
                   (np.abs(u_repeat-u_centre)/max(u_centre,1.0) <= CALIBRATION_REPEAT_LINK_REL_TOL) &
                   (np.abs(f_repeat-f_centre)/max(f_centre,1.0) <= CALIBRATION_REPEAT_LINK_REL_TOL))
    accepted_calibs = [c for c, keep in zip(all_calibs, repeat_mask) if keep]
    rejected_count = len(all_calibs) - len(accepted_calibs)
    print(f"\nCalibration repeat filter: accepted {len(accepted_calibs)}/{len(all_calibs)}, rejected {rejected_count}.")
    if len(accepted_calibs) < min(CALIBRATION_MIN_ACCEPTED_REPEATS, len(all_calibs)):
        print("✗ Too few consistent calibration repeats. Calibration was NOT overwritten.")
        return False
    all_calibs_raw = all_calibs
    all_calibs = accepted_calibs

    # aggregate accepted repeats only
    def mean_of(key):
        return float(np.mean([c[key] for c in all_calibs]))
    def std_of(key):
        return float(np.std([c[key] for c in all_calibs]))

    CALIBRATION = {
        "calibrated": True,
        "shoulder_offset_deg": mean_of("shoulder_offset_deg"),
        "elbow_offset_deg": mean_of("elbow_offset_deg"),
        "reference_shoulder_deg": all_calibs[0]["reference_shoulder_deg"],
        "reference_elbow_deg": all_calibs[0]["reference_elbow_deg"],
        "reference_raw_shoulder_deg": mean_of("reference_raw_shoulder_deg"),
        "reference_raw_elbow_deg": mean_of("reference_raw_elbow_deg"),
        "upper_length_px_mean": mean_of("upper_length_px_mean"),
        "upper_length_px_std": std_of("upper_length_px_mean"),
        "fore_length_px_mean": mean_of("fore_length_px_mean"),
        "fore_length_px_std": std_of("fore_length_px_mean"),
        "reference_base_px": tuple(np.mean([c["reference_base_px"] for c in all_calibs], axis=0).tolist()),
        "reference_elbow_px": tuple(np.mean([c["reference_elbow_px"] for c in all_calibs], axis=0).tolist()),
        "reference_wrist_px": tuple(np.mean([c["reference_wrist_px"] for c in all_calibs], axis=0).tolist()),
        "history": all_calibs,
        "history_all_attempts": all_calibs_raw,
        "accepted_repeat_count": len(all_calibs),
        "rejected_repeat_count": rejected_count,
        "created": datetime.now().isoformat(timespec="seconds"),
    }
    if mid:
        CALIBRATION["midpoint_target_raw_shoulder_deg"] = mid["shoulder_center_raw_deg"]
        CALIBRATION["midpoint_target_raw_elbow_deg"] = mid["elbow_center_raw_deg"]
    save_calibration()
    print("✓ Reference calibration complete")
    print(f"  upper-link pixel length: {CALIBRATION['upper_length_px_mean']:.1f} ± {CALIBRATION['upper_length_px_std']:.2f}")
    print(f"  forearm pixel length   : {CALIBRATION['fore_length_px_mean']:.1f} ± {CALIBRATION['fore_length_px_std']:.2f}")
    report_calibration_quality(shoulder_ref, elbow_ref)
    return True


def report_calibration_quality(shoulder_ref, elbow_ref, cycles=5):
    if not CALIBRATION.get("calibrated", False):
        print("⚠️ Calibration quality cannot be assessed because calibration is not active.")
        return

    print("\nAssessing calibration quality with repeated measurements at the reference pose...")
    measurements = []
    for attempt in range(1, int(cycles) + 1):
        shoulder, elbow_angle, diag = capture_tdm_cycle()
        if shoulder is None or elbow_angle is None:
            print(f"  {attempt:02d}: failed ({diag.get('rejected_cycles', [])})")
            continue
        measurements.append((shoulder, elbow_angle, diag["upper_length_px"], diag["fore_length_px"]))
        print(f"  {attempt:02d}: shoulder={shoulder:+.2f}°, elbow={elbow_angle:+.2f}°, "
              f"upper={diag['upper_length_px']:.1f}px, fore={diag['fore_length_px']:.1f}px")

    if not measurements:
        print("✗ Calibration quality assessment failed: no valid measurements.")
        return

    arr = np.asarray(measurements, dtype=float)
    # Robustly reject measurements with inconsistent rigid-link geometry
    upper = arr[:, 2]
    fore = arr[:, 3]

    upper_med = float(np.median(upper))
    fore_med = float(np.median(fore))

    geometry_mask = (
            np.abs(upper - upper_med) / max(upper_med, 1.0) <= 0.05
        ) & (
            np.abs(fore - fore_med) / max(fore_med, 1.0) <= 0.05
        )

    rejected = int(np.sum(~geometry_mask))
    arr = arr[geometry_mask]

    print(f"  Robust geometry filter: retained {len(arr)}/{len(measurements)}, "
            f"rejected {rejected}")

    if len(arr) < 3:
            print("✗ Calibration quality assessment failed: fewer than 3 consistent measurements.")
            return
    shoulder_errors = wrap_deg(arr[:, 0] - shoulder_ref)
    elbow_errors = wrap_deg(arr[:, 1] - elbow_ref)
    print("\nCalibration quality summary:")
    print(f"  shoulder error: mean={np.mean(shoulder_errors):+.2f}°, sd={np.std(shoulder_errors):.2f}°")
    print(f"  elbow error   : mean={np.mean(elbow_errors):+.2f}°, sd={np.std(elbow_errors):.2f}°")
    print(f"  upper length  : mean={np.mean(arr[:,2]):.1f}px, sd={np.std(arr[:,2]):.2f}px")
    print(f"  fore length   : mean={np.mean(arr[:,3]):.1f}px, sd={np.std(arr[:,3]):.2f}px")

    quality_ok = (
        abs(np.mean(shoulder_errors)) <= 2.0
        and abs(np.mean(elbow_errors)) <= 2.0
        and np.std(shoulder_errors) <= 1.0
        and np.std(elbow_errors) <= 0.7
        and np.std(arr[:, 2]) <= 2.0
        and np.std(arr[:, 3]) <= 2.0
    )

    if quality_ok:
        print("✓ Calibration quality is acceptable.")
    else:
        print("⚠️ Calibration quality contains unstable geometry or angle measurements.")


def show_calibration_history():
    if not CALIBRATION.get("calibrated", False):
        print("No calibration available.")
        return
    history = CALIBRATION.get("history", [])
    if not history:
        print("No calibration history stored.")
        return
    print(f"Calibration history ({len(history)} repeats):")
    for i, h in enumerate(history, start=1):
        print(f" {i}: shoulder_off={h['shoulder_offset_deg']:+.3f}°, elbow_off={h['elbow_offset_deg']:+.3f}°, "
              f"upper={h['upper_length_px_mean']:.1f}px ±{h['upper_length_px_std']:.2f}, "
              f"fore={h['fore_length_px_mean']:.1f}px ±{h['fore_length_px_std']:.2f}, created={h['created']}")
    shoulder_offsets = np.asarray([h['shoulder_offset_deg'] for h in history], dtype=float)
    elbow_offsets = np.asarray([h['elbow_offset_deg'] for h in history], dtype=float)
    print("Summary:")
    print(f"  shoulder offset mean={np.mean(shoulder_offsets):+.3f}°, sd={np.std(shoulder_offsets):.3f}°")
    print(f"  elbow offset    mean={np.mean(elbow_offsets):+.3f}°, sd={np.std(elbow_offsets):.3f}°")


def calibrate_two_pose_affine():
    """Collect two known poses and compute a linear affine mapping from raw image angles to joint angles."""
    print("\nTWO-POSE AFFINE CALIBRATION")
    print("Provide two distinct known poses (physically move the arm between prompts).")
    try:
        s1 = float(input("Pose 1 known shoulder angle [deg]: ").strip())
        e1 = float(input("Pose 1 known elbow angle [deg]: ").strip())
        input("Set pose 1 and press Enter to capture ... ")
    except Exception:
        print("✗ Invalid input for pose 1.")
        return False
    stop_all_motors()
    sh1_raw, el1_raw, diag1 = capture_tdm_cycle()
    if sh1_raw is None:
        print("✗ Could not capture pose 1 markers.")
        return False

    try:
        s2 = float(input("Pose 2 known shoulder angle [deg]: ").strip())
        e2 = float(input("Pose 2 known elbow angle [deg]: ").strip())
        input("Set pose 2 and press Enter to capture ... ")
    except Exception:
        print("✗ Invalid input for pose 2.")
        return False
    stop_all_motors()
    sh2_raw, el2_raw, diag2 = capture_tdm_cycle()
    if sh2_raw is None:
        print("✗ Could not capture pose 2 markers.")
        return False

    # Solve affine mapping: target = a*raw + b
    def solve_affine(raw1, raw2, tgt1, tgt2):
        if abs(raw2 - raw1) < 1e-6:
            return None
        a = (tgt2 - tgt1) / (raw2 - raw1)
        b = tgt1 - a * raw1
        return a, b

    shoulder_affine = solve_affine(sh1_raw, sh2_raw, s1, s2)
    elbow_affine = solve_affine(el1_raw, el2_raw, e1, e2)
    if shoulder_affine is None or elbow_affine is None:
        print("✗ Could not compute affine mapping (raw angles too similar).")
        return False

    CALIBRATION["use_affine"] = True
    CALIBRATION.setdefault("history", [])
    CALIBRATION["affine"] = {"shoulder": [float(shoulder_affine[0]), float(shoulder_affine[1])],
                              "elbow": [float(elbow_affine[0]), float(elbow_affine[1])],
                              "created": datetime.now().isoformat(timespec="seconds")}
    save_calibration()
    print(f"✓ Two-pose affine mapping saved. Shoulder: a={shoulder_affine[0]:.6f}, b={shoulder_affine[1]:.3f}")
    print(f"                              Elbow: a={elbow_affine[0]:.6f}, b={elbow_affine[1]:.3f}")
    print("Assessing affine calibration quality at both poses:")
    report_calibration_quality(s1, e1)
    report_calibration_quality(s2, e2)
    return True


def validate_marker_geometry(samples=GEOMETRY_VALIDATION_SAMPLES):
    """Option 9: repeated stationary geometry validation with robust outlier rejection."""
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate first.")
        return False

    print(f"\nMARKER GEOMETRY VALIDATION: collecting {samples} stationary measurements.")

    rows = []
    for i in range(1, int(samples) + 1):
        shoulder, elbow_angle, diag = capture_tdm_cycle()

        if shoulder is None:
            print(f"  {i:02d}: rejected ({diag.get('rejected_cycles', [])})")
            continue

        row = {
            "index": i,
            "shoulder": float(shoulder),
            "elbow": float(elbow_angle),
            "upper": float(diag["upper_length_px"]),
            "fore": float(diag["fore_length_px"]),
        }
        rows.append(row)

        print(
            f"  {i:02d}: shoulder={shoulder:+.2f}°, "
            f"elbow={elbow_angle:+.2f}°, "
            f"upper={row['upper']:.1f}px, "
            f"fore={row['fore']:.1f}px"
        )

    if len(rows) < 3:
        print("✗ FAIL: fewer than 3 valid geometry measurements.")
        return False

    upper = np.asarray([r["upper"] for r in rows], dtype=float)
    fore = np.asarray([r["fore"] for r in rows], dtype=float)

    med_upper = float(np.median(upper))
    med_fore = float(np.median(fore))

    # Stationary geometry outlier threshold: ±3% from batch median
    batch_tol = 0.03

    accepted = []
    rejected = []

    for row in rows:
        upper_dev = abs(row["upper"] - med_upper) / max(med_upper, 1.0)
        fore_dev = abs(row["fore"] - med_fore) / max(med_fore, 1.0)

        if upper_dev <= batch_tol and fore_dev <= batch_tol:
            accepted.append(row)
        else:
            reasons = []
            if upper_dev > batch_tol:
                reasons.append(f"upper deviation={100*upper_dev:.2f}%")
            if fore_dev > batch_tol:
                reasons.append(f"fore deviation={100*fore_dev:.2f}%")
            rejected.append((row, ", ".join(reasons)))

    print("\nRobust geometry filtering:")
    print(f"  batch median upper={med_upper:.2f}px")
    print(f"  batch median fore ={med_fore:.2f}px")
    print(f"  accepted={len(accepted)}/{len(rows)}")

    for row, reason in rejected:
        print(f"  rejected sample {row['index']:02d}: {reason}")

    if len(accepted) < 4:
        print("✗ FAIL: fewer than 4 consistent measurements remain.")
        return False

    arr = np.asarray(
        [[r["shoulder"], r["elbow"], r["upper"], r["fore"]] for r in accepted],
        dtype=float
    )

    ref_u = float(CALIBRATION["upper_length_px_mean"])
    ref_f = float(CALIBRATION["fore_length_px_mean"])

    u_rel = np.abs(arr[:, 2] - ref_u) / max(ref_u, 1.0)
    f_rel = np.abs(arr[:, 3] - ref_f) / max(ref_f, 1.0)

    max_u = float(np.max(u_rel))
    max_f = float(np.max(f_rel))

    sd_u = float(np.std(arr[:, 2], ddof=1))
    sd_f = float(np.std(arr[:, 3], ddof=1))

    passed = (
        max_u <= GEOMETRY_PASS_MAX_REL_DEV
        and max_f <= GEOMETRY_PASS_MAX_REL_DEV
        and sd_u <= GEOMETRY_PASS_LINK_SD_PX
        and sd_f <= GEOMETRY_PASS_LINK_SD_PX
        and len(accepted) >= 4
    )

    print("\nGeometry validation summary:")
    print(f"  raw valid measurements: {len(rows)}/{samples}")
    print(f"  robust accepted       : {len(accepted)}/{len(rows)}")
    print(
        f"  upper: mean={np.mean(arr[:, 2]):.2f}px, "
        f"SD={sd_u:.2f}px, "
        f"max reference deviation={100*max_u:.2f}%"
    )
    print(
        f"  fore : mean={np.mean(arr[:, 3]):.2f}px, "
        f"SD={sd_f:.2f}px, "
        f"max reference deviation={100*max_f:.2f}%"
    )
    print(
        f"  criteria: max deviation ≤{100*GEOMETRY_PASS_MAX_REL_DEV:.1f}%, "
        f"link SD ≤{GEOMETRY_PASS_LINK_SD_PX:.1f}px, "
        f"accepted samples ≥4"
    )

    if passed:
        print("✓ PASS: marker geometry is stable after robust outlier rejection.")
    else:
        print("✗ FAIL: marker geometry is not sufficiently stable.")

    return passed


def set_home_position():
    global home
    shoulder, elbow_angle, _ = capture_tdm_cycle()
    if shoulder is None:
        print("✗ Cannot set home: all three markers are not visible.")
        return
    home = {"shoulder": shoulder, "elbow": elbow_angle}
    print(f"✓ Home set: shoulder={shoulder:.2f}°, elbow={elbow_angle:.2f}°")


def robust_point_from_samples(points, outlier_px=LIVE_STABILITY_OUTLIER_PX):
    """Median position with inlier rejection to avoid two-point flicker."""
    if not points:
        return None
    if len(points) == 1:
        return points[0]
    arr = np.asarray(points, dtype=float)
    mx = float(np.median(arr[:, 0]))
    my = float(np.median(arr[:, 1]))
    dists = np.hypot(arr[:, 0] - mx, arr[:, 1] - my)
    inliers = arr[dists <= outlier_px]
    if len(inliers) == 0:
        inliers = arr
    return float(np.mean(inliers[:, 0])), float(np.mean(inliers[:, 1]))


def detect_all_marker_positions(samples=LIVE_DETECT_SAMPLES, threshold=25, min_diff=120):
    """Detect base, elbow, and wrist LEDs with a fresh background per marker."""
    positions = {}
    for marker, key in ((MARKER_BASE, "base"), (MARKER_ELBOW, "elbow"), (MARKER_WRIST, "wrist")):
        send_command("0")
        time.sleep(BACKGROUND_SETTLE)
        background = capture_frame(flush_frames=3)
        if background is None:
            positions[key] = None
            continue

        send_command(marker)
        time.sleep(FRAME_TIME)
        points = []
        for _ in range(max(1, int(samples))):
            frame = capture_frame()
            if frame is None:
                continue
            point = difference_centroid(frame, background, threshold=threshold, min_diff=min_diff)
            if point is not None:
                points.append(point)
        positions[key] = robust_point_from_samples(points)
        send_command("0")
        time.sleep(BACKGROUND_SETTLE)

    send_command("0")
    return positions


def live_positions_are_plausible(base, elbow, wrist):
    """Reject a live overlay update that breaks rigid-link geometry."""
    if base is None or elbow is None or wrist is None:
        return False, "missing marker"
    _, _, upper_length_px, fore_length_px = raw_angles_from_points(base, elbow, wrist)
    return link_geometry_is_plausible(upper_length_px, fore_length_px)


def stabilize_live_positions(previous, history, new_detected, manual=False,
                            deadband_px=LIVE_POSITION_DEADBAND_PX):
    """Filter marker positions over time so A/B/C do not flicker between two spots."""
    stabilized = {}
    for key in ("base", "elbow", "wrist"):
        new_pt = new_detected.get(key)
        if new_pt is None:
            stabilized[key] = previous.get(key)
            continue

        if manual:
            history[key] = [new_pt]
        else:
            history[key].append(new_pt)
            history[key] = history[key][-LIVE_STABILITY_WINDOW:]

        filtered = robust_point_from_samples(history[key])
        old_pt = previous.get(key)
        if old_pt is None or manual:
            stabilized[key] = filtered
            continue

        if math.hypot(filtered[0] - old_pt[0], filtered[1] - old_pt[1]) <= deadband_px:
            stabilized[key] = old_pt
        else:
            stabilized[key] = filtered
    return stabilized


def draw_arm_triangle_overlay(display, base, elbow, wrist, color=(255, 0, 0), status_text=""):
    """Draw the arm triangle and marker labels at detected pixel positions."""
    if base is None or elbow is None or wrist is None:
        return False

    rb = (int(round(base[0])), int(round(base[1])))
    re = (int(round(elbow[0])), int(round(elbow[1])))
    rw = (int(round(wrist[0])), int(round(wrist[1])))

    cv2.line(display, rb, re, color, 2)
    cv2.line(display, re, rw, color, 2)
    cv2.line(display, rb, rw, color, 1)
    for label, point in (("C", rb), ("B", re), ("A", rw)):
        cv2.circle(display, point, 8, color, 2)
        cv2.putText(display, label, (point[0] + 8, point[1] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    if status_text:
        cv2.putText(display, status_text, (12, 54),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    return True


POC_LIVE_WINDOW = "PoC Live Camera"
_POC_LIVE = None


class PoCLiveMonitor:
    """Non-blocking live camera overlay for option 16 (same triangle view as option 6)."""

    def __init__(self):
        self.active = False
        self.detected = {"base": None, "elbow": None, "wrist": None}
        self.phase = "idle"
        self.status = ""
        self.elbow_deg = None
        self.shoulder_deg = None
        self.target_deg = None
        self.up_target = None
        self.down_target = None
        self.cycle = 0
        self.cycles_total = 1

    def start(self, up_target, down_target, cycles=1):
        self.active = True
        self.up_target = float(up_target)
        self.down_target = float(down_target)
        self.cycles_total = max(1, int(cycles))
        self.phase = "setup"
        self.status = "Live view — Esc in camera window aborts PoC"
        cv2.namedWindow(POC_LIVE_WINDOW, cv2.WINDOW_NORMAL)
        initial = detect_all_marker_positions(samples=1)
        for key in ("base", "elbow", "wrist"):
            if initial.get(key) is not None:
                self.detected[key] = initial[key]
        self.refresh()

    def stop(self):
        self.active = False
        try:
            cv2.destroyWindow(POC_LIVE_WINDOW)
        except cv2.error:
            pass

    def update(self, phase=None, status=None, elbow=None, shoulder=None, target=None,
               diag=None, cycle=None):
        if phase is not None:
            self.phase = phase
        if status is not None:
            self.status = status
        if elbow is not None:
            self.elbow_deg = float(elbow)
        if shoulder is not None:
            self.shoulder_deg = float(shoulder)
        if target is not None:
            self.target_deg = float(target)
        if cycle is not None:
            self.cycle = int(cycle)
        if isinstance(diag, dict):
            for key in ("base", "elbow", "wrist"):
                pt = diag.get(key)
                if pt is not None:
                    self.detected[key] = pt
        if self.active:
            self.refresh()

    def refresh(self):
        if not self.active:
            return
        frame = capture_frame(flush_frames=1)
        if frame is None:
            return
        display = frame.copy()
        triangle_status = self.status or self.phase
        if self.elbow_deg is not None and self.target_deg is not None:
            err = wrap_deg(self.target_deg - self.elbow_deg)
            triangle_status = (
                f"{self.phase} | elbow={self.elbow_deg:.1f} target={self.target_deg:.1f} "
                f"err={err:+.1f} deg"
            )
        draw_arm_triangle_overlay(
            display, self.detected["base"], self.detected["elbow"], self.detected["wrist"],
            color=(255, 0, 0), status_text=triangle_status,
        )
        cv2.putText(display, f"Option 16 PoC | {self.phase.upper()}", (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 255), 2)
        cv2.putText(display, f"Up={self.up_target:.1f}  Down={self.down_target:.1f}",
                    (12, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 0, 0), 1)
        if self.cycle > 0:
            cv2.putText(display, f"Cycle {self.cycle}/{self.cycles_total}", (12, 100),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 0), 1)
        cv2.putText(display, "Esc=abort", (12, FRAME_HEIGHT - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)
        cv2.imshow(POC_LIVE_WINDOW, display)
        if (cv2.waitKey(1) & 0xFF) == 27:
            raise KeyboardInterrupt("PoC aborted from live camera (Esc)")


def poc_live_start(up_target, down_target, cycles=1):
    global _POC_LIVE
    _POC_LIVE = PoCLiveMonitor()
    _POC_LIVE.start(up_target, down_target, cycles=cycles)


def poc_live_stop():
    global _POC_LIVE
    if _POC_LIVE is not None:
        _POC_LIVE.stop()
    _POC_LIVE = None


def poc_live_update(**kwargs):
    if _POC_LIVE is not None and _POC_LIVE.active:
        _POC_LIVE.update(**kwargs)


def capture_raw_angles_live_robust(repeats=5, angle_tol_deg=3.0,
                                   link_tol_rel=0.05):
    """Robust raw-angle measurement for option-1 live midpoint positioning.

    Takes several complete TDM readings, rejects marker swaps/reflections,
    and returns the median geometry from at least three consistent samples.
    """
    observations = []

    for _ in range(max(3, int(repeats))):
        captured = capture_raw_angles_fast()

        if captured[0] is None:
            time.sleep(0.05)
            continue

        shoulder_raw, elbow_raw, base, elbow, wrist, diag = captured

        observations.append({
            "shoulder": float(shoulder_raw),
            "elbow_angle": float(elbow_raw),
            "base": base,
            "elbow": elbow,
            "wrist": wrist,
            "upper": float(diag["upper_length_px"]),
            "fore": float(diag["fore_length_px"]),
        })

        time.sleep(0.05)

    if len(observations) < 3:
        return None, None, None, None, None, None

    shoulder_values = np.asarray(
        [o["shoulder"] for o in observations], dtype=float
    )
    elbow_values = np.asarray(
        [o["elbow_angle"] for o in observations], dtype=float
    )
    upper_values = np.asarray(
        [o["upper"] for o in observations], dtype=float
    )
    fore_values = np.asarray(
        [o["fore"] for o in observations], dtype=float
    )

    median_s = float(np.median(shoulder_values))
    median_e = float(np.median(elbow_values))
    median_u = float(np.median(upper_values))
    median_f = float(np.median(fore_values))

    accepted = []

    for obs in observations:
        ds = abs(wrap_deg(obs["shoulder"] - median_s))
        de = abs(wrap_deg(obs["elbow_angle"] - median_e))

        du = abs(obs["upper"] - median_u) / max(median_u, 1.0)
        df = abs(obs["fore"] - median_f) / max(median_f, 1.0)

        if (
            ds <= angle_tol_deg
            and de <= angle_tol_deg
            and du <= link_tol_rel
            and df <= link_tol_rel
        ):
            accepted.append(obs)

    if len(accepted) < 3:
        return None, None, None, None, None, None

    shoulder_raw = circular_mean_deg(
        [o["shoulder"] for o in accepted]
    )
    elbow_raw = circular_mean_deg(
        [o["elbow_angle"] for o in accepted]
    )

    def median_point(key):
        pts = np.asarray([o[key] for o in accepted], dtype=float)
        return (
            float(np.median(pts[:, 0])),
            float(np.median(pts[:, 1])),
        )

    base = median_point("base")
    elbow = median_point("elbow")
    wrist = median_point("wrist")

    diag = {
        "upper_length_px": float(
            np.median([o["upper"] for o in accepted])
        ),
        "fore_length_px": float(
            np.median([o["fore"] for o in accepted])
        ),
        "accepted": len(accepted),
        "requested": len(observations),
    }

    return shoulder_raw, elbow_raw, base, elbow, wrist, diag

def live_view(target_shoulder_raw=None, target_elbow_raw=None, window_title="Live camera"):
    """Live camera diagnostic with LED detection and arm-triangle overlay.

    For mid-point mode (targets set), angles are force-remeasured after every jog
    using capture_raw_angles_fast() so dS/dE cannot stick on a stale triangle.
    """
    mid_mode = target_shoulder_raw is not None and target_elbow_raw is not None
    print("\nLIVE VIEW: detecting LEDs first, then drawing blue arm triangle.")
    if mid_mode:
        print(f"  Mid-point TARGET (raw): S≈{target_shoulder_raw:.1f}°   E≈{target_elbow_raw:.1f}°")
        print("  Coaching (from your motor directions):")
        print("    dS negative (S too high) -> press 1 / SF")
        print("    dS positive (S too low)  -> press 2 / SR")
        print("    dE negative (E too high, e.g. -120) -> press 4 / ED")
        print("    dE positive (E too low,  e.g. -164) -> press 3 / EU")
        print("  Fix the joint with larger |dS| or |dE| first. Stop when NEAR MID.")
    print("Keys: 1=SF  2=SR  3=EU  4=ED   (click camera window first)")
    print("      M=motor panel — returns here and remeasures")
    print("      SPACE=remeasure now   [ / ]=pulse ms   - / ==speed")
    print("      r=refresh   s=stop   Esc=exit")

    active_marker = None
    background = None
    detected = {"base": None, "elbow": None, "wrist": None}
    position_history = {"base": [], "elbow": [], "wrist": []}
    last_detect_time = 0.0
    locating = False
    marker_names = {"A": "WRIST", "B": "ELBOW", "C": "BASE"}
    jog_speed = 50
    jog_duration_ms = 80
    jog_status = ""
    # Latest forced measurement used for mid-point dS/dE (never "keep previous")
    pose_now = {
        "shoulder_raw": None,
        "elbow_raw": None,
        "ok": False,
    }
    detect_interval = 2.0 if mid_mode else LIVE_DETECT_INTERVAL

    jog_map = {
        ord("1"): ("SF", "A", "F", "Shoulder Forward"),
        ord("2"): ("SR", "A", "R", "Shoulder Reverse"),
        ord("3"): ("EU", "B", "R", "Elbow Up"),
        ord("4"): ("ED", "B", "F", "Elbow Down"),
        # ord("1"): ("SF", "A", "F", "Shoulder Forward"),
        # ord("2"): ("SR", "A", "R", "Shoulder Reverse"),
        # ord("3"): ("EU", "B", "R", "Elbow Up / angle decrease"),
        # ord("4"): ("ED", "B", "F", "Elbow Down / angle increase"),
        # letter backups if number keys are not received by OpenCV
        ord("f"): ("SF", "A", "F", "Shoulder Forward"),
        ord("g"): ("SR", "A", "R", "Shoulder Reverse"),
        ord("u"): ("EU", "B", "R", "Elbow Up"),
        ord("n"): ("ED", "B", "F", "Elbow Down"),
    }

    def apply_pose_points(base, elbow, wrist, shoulder_raw, elbow_raw):
        nonlocal detected, position_history, last_detect_time, pose_now, jog_status
        detected = {"base": base, "elbow": elbow, "wrist": wrist}
        position_history = {"base": [base], "elbow": [elbow], "wrist": [wrist]}
        last_detect_time = time.monotonic()
        pose_now = {
            "shoulder_raw": float(shoulder_raw),
            "elbow_raw": float(elbow_raw),
            "ok": True,
        }
        if mid_mode:
            d_s = wrap_deg(target_shoulder_raw - shoulder_raw)
            d_e = wrap_deg(target_elbow_raw - elbow_raw)
            hint, near = midpoint_steering_hint(d_s, d_e)
            jog_status = (
                f"NOW S={shoulder_raw:.1f} E={elbow_raw:.1f}  "
                f"dS={d_s:+.1f} dE={d_e:+.1f}  |  {hint}"
            )
            print(f"  ✓ Remeasured: NOW S={shoulder_raw:.1f} E={elbow_raw:.1f}  "
                  f"dS={d_s:+.1f} dE={d_e:+.1f}")
            print(f"    -> {hint}")
        else:
            jog_status = f"NOW S={shoulder_raw:.1f} E={elbow_raw:.1f}"
            print(f"  ✓ Remeasured: {jog_status}")

    def remeasure_pose(allow_large_jump=False):
        """Force a fresh raw-angle read."""
        nonlocal locating, active_marker, background, jog_status

        locating = True
        active_marker = None
        background = None

        stop_all_motors()
        send_command("0")
        time.sleep(0.05)

        captured = capture_raw_angles_live_robust(repeats=5)
        locating = False

        if captured[0] is None:
            jog_status = "Robust remeasure FAILED — press SPACE"
            print("  ✗ Robust remeasure failed.")
            return False

        shoulder_raw, elbow_raw, base, elbow, wrist, _diag = captured

        if pose_now.get("ok") and not allow_large_jump:
            jump_s = abs(wrap_deg(
                shoulder_raw - pose_now["shoulder_raw"]
            ))
            jump_e = abs(wrap_deg(
                elbow_raw - pose_now["elbow_raw"]
            ))

            if jump_s > 12.0 or jump_e > 12.0:
                jog_status = (
                    f"Rejected false jump: dS={jump_s:.1f}°, "
                    f"dE={jump_e:.1f}° — press SPACE"
                )
                print(f"  ⚠️ {jog_status}")
                return False

        apply_pose_points(
            base,
            elbow,
            wrist,
            shoulder_raw,
            elbow_raw
        )

        return True

    def refresh_detection(manual=False):
        nonlocal detected, active_marker, background, last_detect_time, locating, position_history
        # In mid-point mode always use force remeasure (never keep previous triangle)
        if mid_mode:
            return remeasure_pose()

        locating = True
        active_marker = None
        background = None
        if manual:
            print("  Manual LED re-location (C→B→A) ...")
        else:
            print("  Scheduled LED re-location (C→B→A) ...")

        new_detected = detect_all_marker_positions()
        missing = [name for name, key in (("BASE", "base"), ("ELBOW", "elbow"), ("WRIST", "wrist"))
                     if new_detected[key] is None]
        if missing:
            print(f"  ⚠️ Could not detect: {', '.join(missing)}")
            locating = False
            return detected

        plausible, reason = live_positions_are_plausible(
            new_detected["base"], new_detected["elbow"], new_detected["wrist"]
        )
        if plausible:
            detected = stabilize_live_positions(detected, position_history, new_detected, manual=manual)
            last_detect_time = time.monotonic()
            s_raw, e_raw, _, _ = raw_angles_from_points(
                detected["base"], detected["elbow"], detected["wrist"]
            )
            pose_now["shoulder_raw"] = float(s_raw)
            pose_now["elbow_raw"] = float(e_raw)
            pose_now["ok"] = True
            print("  ✓ LED positions updated.")
        elif all(detected.get(key) for key in ("base", "elbow", "wrist")):
            print(f"  ⚠️ Kept previous triangle ({reason}).")
        else:
            detected = stabilize_live_positions(
                detected, position_history, new_detected, manual=True
            )
            last_detect_time = time.monotonic()
            print("  ✓ LED positions accepted (no prior overlay).")

        locating = False
        return detected

    # Initial measure
    if mid_mode:
        remeasure_pose()
    else:
        refresh_detection(manual=True)

    def select_marker(marker):
        nonlocal active_marker, background
        send_command("0")
        time.sleep(BACKGROUND_SETTLE)
        background = capture_frame(flush_frames=3)
        if background is None:
            print("  ✗ Could not capture background.")
            active_marker = None
            return
        send_command(marker)
        time.sleep(FRAME_TIME + 0.08)
        active_marker = marker
        print(f"  ✓ {marker_names[marker]} LED selected; centroid overlay enabled.")

    def do_inline_jog(key_code):
        nonlocal jog_status, jog_speed, jog_duration_ms
        spec = jog_map.get(key_code)
        if not spec:
            return
        label, motor, direction, title = spec
        cmd = f"P{direction}{motor}{jog_speed},{jog_duration_ms}"
        jog_status = f"{label} {cmd} ..."
        print(f"  Live jog {label}: {cmd}")
        # Paint immediate feedback so user sees the key was received
        frame = capture_frame(flush_frames=1)
        if frame is not None:
            disp = frame.copy()
            cv2.putText(disp, f"Jogging {label} ...", (12, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow(window_title, disp)
            cv2.waitKey(1)
        try:
            pulse_motor(motor, direction, jog_speed, jog_duration_ms)
        except Exception as exc:
            stop_all_motors()
            jog_status = f"Jog error: {exc}"
            print(f"  ✗ {jog_status}")
            return
        time.sleep(0.12)  # let arm settle before measure
        remeasure_pose(allow_large_jump=True)
        # remeasure_pose()  # FORCE new mid-point numbers

    while True:
        if (
            active_marker is None
            and not locating
            and time.monotonic() - last_detect_time >= detect_interval
        ):
            if mid_mode:
                # Automatic stationary refresh:
                # reject sudden large jumps as false marker detections.
                remeasure_pose(allow_large_jump=False)
            else:
                refresh_detection(manual=False)

        frame = capture_frame(flush_frames=1)
        if frame is None:
            continue

        display = frame.copy()

        triangle_status = ""
        guide_line = ""

        if locating:
            triangle_status = "Remeasuring pose ..."

        elif (
            detected["base"] is not None
            and detected["elbow"] is not None
            and detected["wrist"] is not None
        ):
            age = time.monotonic() - last_detect_time

            if pose_now.get("ok"):
                # Use only the last accepted robust pose.
                shoulder_raw = pose_now["shoulder_raw"]
                elbow_raw = pose_now["elbow_raw"]
            else:
                # Fallback only when no accepted robust pose exists yet.
                shoulder_raw, elbow_raw, _, _ = raw_angles_from_points(
                    detected["base"],
                    detected["elbow"],
                    detected["wrist"],
                )

            # Mid-point steering always uses RAW image angles,
            # matching option 0 and midpoint_summary.json.
            if mid_mode:
                d_s = wrap_deg(target_shoulder_raw - shoulder_raw)
                d_e = wrap_deg(target_elbow_raw - elbow_raw)

                hint, near = midpoint_steering_hint(
                    d_s,
                    d_e,
                    tol=1.5,
                )

                triangle_status = (
                    f"RAW NOW S={shoulder_raw:.1f} E={elbow_raw:.1f}   "
                    f"TARGET S={target_shoulder_raw:.1f} "
                    f"E={target_elbow_raw:.1f}"
                )

                guide_line = (
                    f"dS={d_s:+.1f} dE={d_e:+.1f}   {hint}"
                )

            elif CALIBRATION.get("calibrated", False):
                shoulder, elbow_angle, _ = calibrated_angles_from_points(
                    detected["base"],
                    detected["elbow"],
                    detected["wrist"],
                )

                triangle_status = (
                    f"LIVE shoulder={shoulder:.1f} deg "
                    f"elbow={elbow_angle:.1f} deg "
                    f"| sync {age:.1f}s ago"
                )

            else:
                triangle_status = (
                    f"NOW shoulder={shoulder_raw:.1f} deg "
                    f"elbow={elbow_raw:.1f} deg "
                    f"| sync {age:.1f}s ago"
                )

        else:
            triangle_status = (
                "Triangle incomplete - press SPACE to remeasure"
            )

        draw_arm_triangle_overlay(
            display, detected["base"], detected["elbow"], detected["wrist"],
            color=(255, 0, 0), status_text=triangle_status,
        )

        if active_marker is not None and background is not None:
            centroid = difference_centroid(frame, background, threshold=25, min_diff=120)
            if centroid is not None:
                x, y = int(round(centroid[0])), int(round(centroid[1]))
                cv2.circle(display, (x, y), 12, (0, 255, 0), 2)
                cv2.drawMarker(display, (x, y), (0, 255, 0),
                               markerType=cv2.MARKER_CROSS, markerSize=20, thickness=2)
                cv2.putText(display, f"{marker_names[active_marker]} centroid: ({x}, {y})",
                            (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 0), 2)
            else:
                cv2.putText(display, f"{marker_names[active_marker]}: NOT DETECTED",
                            (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 0, 255), 2)
        elif guide_line:
            color = (0, 255, 0) if "NEAR MID" in guide_line else (0, 255, 255)
            cv2.putText(display, guide_line, (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, color, 2)
            # Second coaching line for mid-point (larger)
            if mid_mode and pose_now.get("ok"):
                d_s = wrap_deg(target_shoulder_raw - pose_now["shoulder_raw"])
                d_e = wrap_deg(target_elbow_raw - pose_now["elbow_raw"])
                hint, near = midpoint_steering_hint(d_s, d_e)
                cv2.putText(display, hint.split("  |  ")[0], (12, FRAME_HEIGHT - 58),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.62,
                            (0, 255, 0) if near else (0, 200, 255), 2)
        elif not triangle_status.startswith("Triangle incomplete"):
            cv2.putText(display, f"Auto remeasure every {detect_interval:.1f}s (SPACE=now)",
                        (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 0), 2)
        else:
            cv2.putText(display, triangle_status,
                        (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 0, 255), 2)

        cv2.putText(
            display,
            f"1/F=SF 2/G=SR 3/U=EU 4/N=ED  M=panel  spd={jog_speed}% ms={jog_duration_ms}  "
            f"SPACE=remeasure  S=stop  ESC=done",
            (12, FRAME_HEIGHT - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 0), 1,
        )
        if jog_status:
            cv2.putText(display, jog_status, (12, FRAME_HEIGHT - 36),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 255, 200), 2)
        cv2.imshow(window_title, display)

        key = cv2.waitKey(20) & 0xFF
        if key == 27:
            break
        elif key in (ord("r"), ord("R"), ord(" ")):
            remeasure_pose() if mid_mode else refresh_detection(manual=True)
        elif key == ord("a"):
            select_marker("A")
        elif key == ord("b"):
            select_marker("B")
        elif key == ord("c"):
            select_marker("C")
        elif key in jog_map:
            do_inline_jog(key)
        elif key in (ord("["),):
            jog_duration_ms = max(15, jog_duration_ms - 10)
            jog_status = f"pulse ms={jog_duration_ms}"
        elif key in (ord("]"),):
            jog_duration_ms = min(500, jog_duration_ms + 10)
            jog_status = f"pulse ms={jog_duration_ms}"
        elif key == ord("-"):
            jog_speed = max(20, jog_speed - 5)
            jog_status = f"speed={jog_speed}%"
        elif key in (ord("="), ord("+")):
            jog_speed = min(100, jog_speed + 5)
            jog_status = f"speed={jog_speed}%"
        elif key in (ord("s"), ord("S")):
            stop_all_motors()
            jog_status = "STOP"
            print("  Live jog: S (stop)")
        elif key == ord("m") or key == ord("M"):
            # Panel for button jogging; no second camera. Remeasure on return.
            print("  Opening motor panel (no second camera). Close/Done to return and remeasure.")
            motor_jog_panel(
                default_speed=jog_speed,
                default_duration_ms=jog_duration_ms,
            )
            time.sleep(0.12)
            remeasure_pose() if mid_mode else refresh_detection(manual=True)
        elif key == ord("0"):
            send_command("0")
            active_marker = None
            background = None
            print("  LEDs off; single-marker overlay cleared.")

    send_command("0")
    cv2.destroyAllWindows()


def continuous_holding_torque_test():
    """Short supervised continuous holding-torque test.

    Uses MotorCal11_conti_holding_torque.ino H commands (15 s hardware timeout).
    Angle stream is saved for paper Table V.
    """
    print("\nCONTINUOUS HOLDING-TORQUE TEST")
    print("Use only briefly. Keep clear of the arm. S or Ctrl+C stops motors.")
    print("Motor A normally needs reverse holding direction after an upward PRA move.")
    try:
        motor = (input("Motor [A]: ").strip().upper() or "A")
        direction = (input("Holding direction F/R [R]: ").strip().upper() or "R")
        speed = int(input("Holding speed percent [65]: ").strip() or "65")
        seconds = float(input("Test duration seconds [5, max 14]: ").strip() or "5")
    except ValueError:
        print("✗ Use numeric speed and duration.")
        return
    if motor not in ("A", "B") or direction not in ("F", "R") or not 1 <= speed <= 100:
        print("✗ Invalid holding command.")
        return
    seconds = max(0.5, min(14.0, seconds))
    print(f"Starting H{direction}{motor}{speed} for {seconds:.1f} s. Hardware timeout = 15 s.")
    send_command(f"H{direction}{motor}{speed}", pause=0.05)
    start = time.monotonic()
    hold_log = []
    try:
        while time.monotonic() - start < seconds:
            shoulder, elbow_angle, diag = capture_tdm_cycle(cycles=2)
            elapsed = time.monotonic() - start
            if shoulder is None:
                print(f"  {elapsed:4.1f}s: marker reading unreliable; stopping.")
                break
            print(f"  {elapsed:4.1f}s: shoulder={shoulder:+.2f}°, elbow={elbow_angle:+.2f}°")
            hold_log.append({
                "t_s": round(elapsed, 3),
                "mode": "continuous_hold",
                "shoulder_deg": round(shoulder, 4),
                "elbow_deg": round(elbow_angle, 4),
                "err_shoulder_deg": "",
                "err_elbow_deg": "",
                "correction": 0,
                "pulse_ms": 0,
            })
    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        stop_all_motors()
        print("✓ Holding torque OFF; motors stopped.")
        if hold_log:
            angles = np.asarray([[r["shoulder_deg"], r["elbow_deg"]] for r in hold_log], dtype=float)
            dS = angles[:, 0] - angles[0, 0]
            dE = angles[:, 1] - angles[0, 1]
            for i, row in enumerate(hold_log):
                row["err_shoulder_deg"] = round(float(dS[i]), 4)
                row["err_elbow_deg"] = round(float(dE[i]), 4)
            _save_hold_timeseries(
                hold_log,
                "continuous_hold",
                seconds,
                corrections=0,
                pulse_on_ms_total=1000.0 * seconds,
            )
            print("  Continuous mode motor on-time modeled as 100% while H active.")


def manual_motor_control():
    print("\nManual motor commands: FA40, RA40, FB40, RB40, PRA40,120, HRA70, S")
    print("Marker LEDs: A=wrist, B=elbow, C=base, 0=off. HRA70=continuous hold (max 15 s). Current zero is Z. Q exits.")
    while True:
        command = input("> ").strip().upper()
        if command == "Q":
            stop_all_motors()
            return
        if command:
            send_command(command)


def run_open_loop_error_experiment():
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate first.")
        return []
    test_angles = [0, 30, 45, 60, 90, 120, 135, 150, 180]
    results = []
    for motor, label in (("A", "shoulder"), ("B", "elbow")):
        for target in test_angles:
            for trial in range(1, 4):
                input(f"Set {label} to {target}° manually; press Enter for trial {trial}/3 ... ")
                shoulder, elbow_angle, _ = capture_tdm_cycle()
                actual = shoulder if motor == "A" else elbow_angle
                if actual is None:
                    print("  Marker missing; trial skipped.")
                    continue
                error = wrap_deg(target - actual)
                results.append({"joint": label, "target_angle": target, "trial": trial,
                                "actual_angle": actual, "error": error,
                                "timestamp": datetime.now().isoformat(timespec="seconds")})
                print(f"  actual={actual:.2f}°, error={error:+.2f}°")
    return results


def save_results(results):
    if not results:
        return
    filename = os.path.join(DATA_FOLDER, f"open_loop_errors_3LED_{datetime.now():%Y%m%d_%H%M%S}.csv")
    with open(filename, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)
    print(f"✓ Results saved: {filename}")


def print_summary(results):
    for label in ("shoulder", "elbow"):
        errors = np.asarray([r["error"] for r in results if r["joint"] == label], dtype=float)
        if len(errors):
            print(f"{label}: n={len(errors)}, bias={np.mean(errors):+.2f}°, "
                  f"MAE={np.mean(np.abs(errors)):.2f}°, SD={np.std(errors):.2f}°")


def static_repeatability_test(samples=10):
    """Option 11: stationary repeatability with robust geometry and MAD filtering."""
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate first.")
        return False
    print(f"\nSTATIC REPEATABILITY TEST: keep arm still; collecting {samples} measurements.")
    raw_rows = []
    for index in range(1, int(samples) + 1):
        shoulder, elbow_angle, diag = capture_tdm_cycle()
        if shoulder is None:
            print(f"  {index:02d}: acquisition rejected ({diag.get('rejected_cycles', [])})")
            raw_rows.append({"index": index, "accepted": False, "reason": "acquisition",
                             "shoulder_deg": "", "elbow_deg": "", "upper_px": "", "forearm_px": ""})
            continue
        row = {"index": index, "accepted": True, "reason": "",
               "shoulder_deg": float(shoulder), "elbow_deg": float(elbow_angle),
               "upper_px": float(diag["upper_length_px"]), "forearm_px": float(diag["fore_length_px"])}
        raw_rows.append(row)
        print(f"  {index:02d}: shoulder={shoulder:+.2f}°, elbow={elbow_angle:+.2f}°, "
              f"upper={diag['upper_length_px']:.1f}px, fore={diag['fore_length_px']:.1f}px")

    measured = [r for r in raw_rows if r["accepted"]]
    if len(measured) < 3:
        print("✗ Too few measured samples.")
        return False
    arr = np.asarray([[r["shoulder_deg"], r["elbow_deg"], r["upper_px"], r["forearm_px"]] for r in measured], dtype=float)
    u_med = float(np.median(arr[:,2])); f_med = float(np.median(arr[:,3]))
    geometry_mask = ((np.abs(arr[:,2]-u_med)/max(u_med,1.0) <= STATIC_LINK_REL_TOL) &
                     (np.abs(arr[:,3]-f_med)/max(f_med,1.0) <= STATIC_LINK_REL_TOL))
    shoulder_mask = mad_inlier_mask(arr[:,0], STATIC_ANGLE_MAD_Z)
    elbow_mask = mad_inlier_mask(arr[:,1], STATIC_ANGLE_MAD_Z)
    final_mask = geometry_mask & shoulder_mask & elbow_mask
    for r, keep, g_ok, s_ok, e_ok in zip(measured, final_mask, geometry_mask, shoulder_mask, elbow_mask):
        r["accepted"] = bool(keep)
        if not keep:
            reasons=[]
            if not g_ok: reasons.append("geometry")
            if not s_ok: reasons.append("shoulder_MAD")
            if not e_ok: reasons.append("elbow_MAD")
            r["reason"] = "+".join(reasons)
    accepted = [r for r in measured if r["accepted"]]
    acceptance_rate = len(accepted) / max(int(samples), 1)
    if len(accepted) < 3:
        print("✗ Robust filtering left fewer than 3 samples.")
        return False
    clean = np.asarray([[r["shoulder_deg"], r["elbow_deg"], r["upper_px"], r["forearm_px"]] for r in accepted], dtype=float)
    summary = {
        "requested_n": int(samples), "measured_n": len(measured), "accepted_n": len(accepted),
        "rejected_n": int(samples)-len(accepted), "acceptance_rate": float(acceptance_rate),
        "shoulder_sd_deg": float(np.std(clean[:,0], ddof=1)),
        "elbow_sd_deg": float(np.std(clean[:,1], ddof=1)),
        "upper_sd_px": float(np.std(clean[:,2], ddof=1)),
        "forearm_sd_px": float(np.std(clean[:,3], ddof=1)),
        "shoulder_mean_deg": float(np.mean(clean[:,0])),
        "elbow_mean_deg": float(np.mean(clean[:,1])),
        "filter_link_rel_tol": STATIC_LINK_REL_TOL, "filter_mad_z": STATIC_ANGLE_MAD_Z,
        "saved_at": datetime.now().isoformat(timespec="seconds"),
    }
    summary["pass_acceptance_rate"] = acceptance_rate >= STATIC_MIN_ACCEPTANCE_RATE
    summary["pass_shoulder_sd"] = summary["shoulder_sd_deg"] <= STATIC_PASS_SHOULDER_SD_DEG
    summary["pass_elbow_sd"] = summary["elbow_sd_deg"] <= STATIC_PASS_ELBOW_SD_DEG
    summary["pass_upper_sd"] = summary["upper_sd_px"] <= STATIC_PASS_LINK_SD_PX
    summary["pass_forearm_sd"] = summary["forearm_sd_px"] <= STATIC_PASS_LINK_SD_PX
    summary["overall_pass"] = all(summary[k] for k in ("pass_acceptance_rate","pass_shoulder_sd","pass_elbow_sd","pass_upper_sd","pass_forearm_sd"))

    print("\nRobust static repeatability summary:")
    print(f"  accepted = {len(accepted)}/{samples} ({100*acceptance_rate:.1f}%)")
    print(f"  shoulder SD = {summary['shoulder_sd_deg']:.2f}°  (limit {STATIC_PASS_SHOULDER_SD_DEG:.2f}°)")
    print(f"  elbow SD    = {summary['elbow_sd_deg']:.2f}°  (limit {STATIC_PASS_ELBOW_SD_DEG:.2f}°)")
    print(f"  upper SD    = {summary['upper_sd_px']:.2f}px (limit {STATIC_PASS_LINK_SD_PX:.2f}px)")
    print(f"  forearm SD  = {summary['forearm_sd_px']:.2f}px (limit {STATIC_PASS_LINK_SD_PX:.2f}px)")
    print("✓ PASS: paper-quality stationary repeatability criteria met." if summary["overall_pass"]
          else "✗ FAIL: one or more stationary repeatability criteria were not met.")

    os.makedirs(DATA_FOLDER, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(DATA_FOLDER, f"static_repeatability_{stamp}.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=["index","accepted","reason","shoulder_deg","elbow_deg","upper_px","forearm_px"])
        writer.writeheader(); writer.writerows(raw_rows)
    summary["csv"] = os.path.basename(csv_path)
    json_path = os.path.join(DATA_FOLDER, f"static_repeatability_{stamp}.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"  Saved: {csv_path}")
    print(f"  Saved: {json_path}")
    return summary["overall_pass"]



# ---------------------------------------------------------------------------
# Additional reviewer-requested validation experiments (options 20–24)
# ---------------------------------------------------------------------------

REVIEWER_RESULTS_FOLDER = os.path.join(DATA_FOLDER, "reviewer_validation")
os.makedirs(REVIEWER_RESULTS_FOLDER, exist_ok=True)


def _safe_sample_sd(values):
    arr = np.asarray(values, dtype=float)
    return float(np.std(arr, ddof=1)) if arr.size > 1 else 0.0


def _regression_metrics(actual, predicted):
    actual = np.asarray(actual, dtype=float)
    predicted = np.asarray(predicted, dtype=float)
    if actual.size == 0:
        return {"n": 0, "mae": None, "rmse": None, "max_abs_error": None, "bias": None, "r2": None}
    errors = predicted - actual
    ss_res = float(np.sum((actual - predicted) ** 2))
    ss_tot = float(np.sum((actual - np.mean(actual)) ** 2))
    r2 = None if ss_tot <= 1e-12 else 1.0 - ss_res / ss_tot
    return {
        "n": int(actual.size),
        "mae": float(np.mean(np.abs(errors))),
        "rmse": float(np.sqrt(np.mean(errors ** 2))),
        "max_abs_error": float(np.max(np.abs(errors))),
        "bias": float(np.mean(errors)),
        "r2": r2,
    }


def selected_condition_repeatability_test():
    """Option 21: repeat one PWM/duration condition 10 times from one reference.

    Published Table 4 condition (see TABLE4_SELECTED_REPEATABILITY / Option 25 CSV):
    motor B, direction R, PWM 50%, duration 40 ms, ten valid repeats (command PRB50,40).
    Interactive defaults below are convenience values and intentionally differ from
    that publication condition — choose the Table-4 preset or type the Table-4
    values explicitly when reproducing manuscript Table 4.
    """
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate first.")
        return False

    print("\n" + "=" * 72)
    print("SELECTED PWM CONDITION — 10-REPEAT VALIDATION")
    print("=" * 72)
    print(
        "Table 4 publication condition: "
        f"{TABLE4_SELECTED_REPEATABILITY['command']} "
        f"({TABLE4_SELECTED_REPEATABILITY['joint']}/"
        f"{TABLE4_SELECTED_REPEATABILITY['direction']}/"
        f"{TABLE4_SELECTED_REPEATABILITY['pwm']}%/"
        f"{TABLE4_SELECTED_REPEATABILITY['duration_ms']} ms, "
        f"{TABLE4_SELECTED_REPEATABILITY['repeats']} repeats)."
    )
    preset = input("Use Table 4 publication preset? [Y/n]: ").strip().upper()
    try:
        if preset in {"", "Y", "YES"}:
            joint = TABLE4_SELECTED_REPEATABILITY["joint"]
            direction = TABLE4_SELECTED_REPEATABILITY["direction"]
            pwm = int(TABLE4_SELECTED_REPEATABILITY["pwm"])
            duration_ms = int(TABLE4_SELECTED_REPEATABILITY["duration_ms"])
            repeats = int(TABLE4_SELECTED_REPEATABILITY["repeats"])
            print(f"✓ Using Table 4 preset {TABLE4_SELECTED_REPEATABILITY['command']}")
        else:
            joint = (input("Motor/joint A=shoulder, B=elbow [B]: ").strip().upper() or "B")
            direction = (input("Direction F/R [R]: ").strip().upper() or "R")
            # Defaults intentionally differ from Table 4 (50%/40 ms).
            pwm = int(input("PWM percent [55]: ").strip() or "55")
            duration_ms = int(input("Pulse duration ms [85]: ").strip() or "85")
            repeats = int(input("Number of valid repeats [10]: ").strip() or "10")
    except ValueError:
        print("✗ Invalid numeric entry.")
        return False
    if joint not in {"A", "B"} or direction not in {"F", "R"}:
        print("✗ Joint must be A/B and direction F/R.")
        return False
    pwm = int(np.clip(pwm, 1, 100))
    duration_ms = int(np.clip(duration_ms, 10, 2000))
    repeats = max(5, repeats)
    command = f"P{direction}{joint}{pwm},{duration_ms}"

    stop_all_motors()
    input("Set fixed reference pose, then press Enter to capture it ... ")
    ref_s, ref_e, ref_diag = capture_tdm_cycle()
    if ref_s is None:
        print("✗ Reference capture failed.")
        return False
    ref_u = float(ref_diag["upper_length_px"])
    ref_f = float(ref_diag["fore_length_px"])
    print(f"✓ Reference S={ref_s:+.2f}°, E={ref_e:+.2f}°, upper={ref_u:.1f}px, fore={ref_f:.1f}px")

    fields = [
        "repeat", "valid", "reason", "command", "shoulder_before_deg", "elbow_before_deg",
        "shoulder_after_deg", "elbow_after_deg", "joint_displacement_deg",
        "cross_joint_displacement_deg", "start_shoulder_error_deg", "start_elbow_error_deg",
        "upper_before_px", "fore_before_px", "upper_after_px", "fore_after_px", "timestamp",
    ]
    rows = []
    valid_count = 0
    while valid_count < repeats:
        rep = valid_count + 1
        action = input(
            f"\nRepeat {rep}/{repeats}: return to reference. Enter=fire, L=live, M=panel, Q=quit: "
        ).strip().upper()
        if action == "Q":
            break
        if action == "L":
            live_view(
                target_shoulder_raw=calibrated_to_raw_angle("A", ref_s),
                target_elbow_raw=calibrated_to_raw_angle("B", ref_e),
                window_title="Selected-condition repeatability — return to reference",
            )
            continue
        if action == "M":
            motor_jog_panel(default_speed=pwm, default_duration_ms=duration_ms)
            continue
        if action != "":
            continue

        stop_all_motors()
        time.sleep(0.4)
        sb, eb, db = capture_tdm_cycle()
        if sb is None:
            print("  ✗ Before capture failed; retry same repeat.")
            continue
        ds = wrap_deg(sb - ref_s)
        de = wrap_deg(eb - ref_e)
        ub, fb = float(db["upper_length_px"]), float(db["fore_length_px"])
        pose_ok = abs(ds) <= 1.5 and abs(de) <= 1.5
        geom_ok = (
            abs(ub - ref_u) / max(ref_u, 1.0) <= 0.05
            and abs(fb - ref_f) / max(ref_f, 1.0) <= 0.05
        )
        if not pose_ok or not geom_ok:
            print(
                f"  ✗ Not fired: dS={ds:+.2f}°, dE={de:+.2f}°, "
                f"upper={100*abs(ub-ref_u)/max(ref_u,1):.1f}%, "
                f"fore={100*abs(fb-ref_f)/max(ref_f,1):.1f}%"
            )
            continue

        print(f"  before S={sb:+.2f}°, E={eb:+.2f}°; sending {command}")
        send_command(command)
        time.sleep(duration_ms / 1000.0 + max(0.5, SETTLE_AFTER_PULSE))
        stop_all_motors()
        time.sleep(0.15)
        sa, ea, da = capture_tdm_cycle(motion=True)
        if sa is None:
            print("  ✗ After capture failed; retry same repeat.")
            continue
        ua, fa = float(da["upper_length_px"]), float(da["fore_length_px"])
        geom_after = (
            abs(ua - ref_u) / max(ref_u, 1.0) <= 0.15
            and abs(fa - ref_f) / max(ref_f, 1.0) <= 0.15
        )
        joint_before = sb if joint == "A" else eb
        joint_after = sa if joint == "A" else ea
        cross_before = eb if joint == "A" else sb
        cross_after = ea if joint == "A" else sa
        delta = wrap_deg(joint_after - joint_before)
        cross_delta = wrap_deg(cross_after - cross_before)
        row = {
            "repeat": rep, "valid": bool(geom_after),
            "reason": "" if geom_after else "after_geometry_outside_15pct",
            "command": command, "shoulder_before_deg": sb, "elbow_before_deg": eb,
            "shoulder_after_deg": sa, "elbow_after_deg": ea,
            "joint_displacement_deg": delta, "cross_joint_displacement_deg": cross_delta,
            "start_shoulder_error_deg": ds, "start_elbow_error_deg": de,
            "upper_before_px": ub, "fore_before_px": fb,
            "upper_after_px": ua, "fore_after_px": fa,
            "timestamp": datetime.now().isoformat(timespec="seconds"),
        }
        rows.append(row)
        if not geom_after:
            print("  ✗ After geometry outside ±15%; repeat not counted.")
            continue
        valid_count += 1
        print(f"  ✓ Δjoint={delta:+.2f}°, cross={cross_delta:+.2f}°")

    valid_rows = [r for r in rows if r["valid"]]
    if not valid_rows:
        print("✗ No valid repeats.")
        return False
    deltas = np.asarray([r["joint_displacement_deg"] for r in valid_rows], dtype=float)
    crosses = np.asarray([r["cross_joint_displacement_deg"] for r in valid_rows], dtype=float)
    summary = {
        "experiment": "Selected PWM condition repeatability",
        "joint": joint, "direction": direction, "pwm_percent": pwm,
        "duration_ms": duration_ms, "command": command,
        "valid_n": len(valid_rows),
        "joint_mean_deg": float(np.mean(deltas)),
        "joint_sd_deg": _safe_sample_sd(deltas),
        "joint_cv_percent": None if abs(np.mean(deltas)) < 1e-9 else float(100*np.std(deltas, ddof=1)/abs(np.mean(deltas))),
        "cross_mean_deg": float(np.mean(crosses)),
        "cross_sd_deg": _safe_sample_sd(crosses),
        "saved_at": datetime.now().isoformat(timespec="seconds"),
    }
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(REVIEWER_RESULTS_FOLDER, f"selected_repeatability_{stamp}.csv")
    json_path = os.path.join(REVIEWER_RESULTS_FOLDER, f"selected_repeatability_{stamp}.json")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    summary["csv"] = os.path.basename(csv_path)
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(
        f"\nResult: Δjoint={summary['joint_mean_deg']:+.2f}±{summary['joint_sd_deg']:.2f}°, "
        f"cross={summary['cross_mean_deg']:+.2f}±{summary['cross_sd_deg']:.2f}°"
    )
    print(f"Saved: {csv_path}")
    return len(valid_rows) >= repeats


def cross_joint_coupling_validation():
    """Option 22: compare cross-joint motion with non-commanded joint free vs held.

    Holding mode uses the ESP32 H command on the non-commanded motor. The operator
    must confirm the safe holding direction and speed. This test is intentionally
    short and supervised.
    """
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate first.")
        return False

    print("\n" + "=" * 72)
    print("CROSS-JOINT COUPLING — FREE VS HOLDING TORQUE")
    print("=" * 72)
    print("Run unloaded first. Keep clear of the arm. Each H command is stopped immediately after the pulse.")
    try:
        driven = (input("Driven motor A=shoulder, B=elbow [A]: ").strip().upper() or "A")
        direction = (input("Driven direction F/R [R]: ").strip().upper() or "R")
        pwm = int(input("Driven PWM [55]: ").strip() or "55")
        duration_ms = int(input("Driven duration ms [85]: ").strip() or "85")
        repeats = int(input("Repeats per mode [5]: ").strip() or "5")
    except ValueError:
        print("✗ Invalid input.")
        return False
    if driven not in {"A", "B"} or direction not in {"F", "R"}:
        print("✗ Invalid motor/direction.")
        return False
    held = "B" if driven == "A" else "A"
    try:
        hold_direction = (input(f"Holding direction for non-commanded motor {held}, F/R [R]: ").strip().upper() or "R")
        hold_speed = int(input("Holding PWM percent [45]: ").strip() or "45")
    except ValueError:
        print("✗ Invalid holding settings.")
        return False
    if hold_direction not in {"F", "R"}:
        print("✗ Holding direction must be F/R.")
        return False
    repeats = max(3, repeats)
    pwm = int(np.clip(pwm, 1, 100))
    hold_speed = int(np.clip(hold_speed, 1, 100))
    duration_ms = int(np.clip(duration_ms, 10, 1000))
    command = f"P{direction}{driven}{pwm},{duration_ms}"
    hold_command = f"H{hold_direction}{held}{hold_speed}"

    stop_all_motors()
    input("Set fixed reference pose, then press Enter ... ")
    ref_s, ref_e, ref_diag = capture_tdm_cycle()
    if ref_s is None:
        print("✗ Reference capture failed.")
        return False
    ref_u, ref_f = float(ref_diag["upper_length_px"]), float(ref_diag["fore_length_px"])

    rows = []
    for mode in ("free", "holding"):
        print(f"\n--- Mode: {mode.upper()} ---")
        valid = 0
        while valid < repeats:
            rep = valid + 1
            action = input(
                f"{mode} repeat {rep}/{repeats}: return to reference; Enter=run, L=live, M=panel, Q=quit: "
            ).strip().upper()
            if action == "Q":
                stop_all_motors()
                break
            if action == "L":
                live_view(
                    target_shoulder_raw=calibrated_to_raw_angle("A", ref_s),
                    target_elbow_raw=calibrated_to_raw_angle("B", ref_e),
                    window_title=f"Coupling test {mode} — return to reference",
                )
                continue
            if action == "M":
                motor_jog_panel(default_speed=pwm, default_duration_ms=duration_ms)
                continue
            if action != "":
                continue

            stop_all_motors()
            time.sleep(0.4)
            sb, eb, db = capture_tdm_cycle()
            if sb is None:
                continue
            ds, de = wrap_deg(sb-ref_s), wrap_deg(eb-ref_e)
            ub, fb = float(db["upper_length_px"]), float(db["fore_length_px"])
            if abs(ds) > 1.5 or abs(de) > 1.5:
                print(f"  ✗ Start pose outside ±1.5°: dS={ds:+.2f}, dE={de:+.2f}")
                continue
            if abs(ub-ref_u)/max(ref_u,1) > 0.05 or abs(fb-ref_f)/max(ref_f,1) > 0.05:
                print("  ✗ Start geometry outside ±5%.")
                continue

            if mode == "holding":
                print(f"  Starting brief hold {hold_command}, then driven pulse {command}")
                send_command(hold_command, pause=0.05)
                time.sleep(0.10)
            else:
                print(f"  Sending {command} with non-commanded motor free")
            send_command(command)
            time.sleep(duration_ms/1000.0 + max(0.5, SETTLE_AFTER_PULSE))
            stop_all_motors()
            time.sleep(0.15)
            sa, ea, da = capture_tdm_cycle(motion=True)
            if sa is None:
                print("  ✗ After capture failed; retry.")
                continue
            ua, fa = float(da["upper_length_px"]), float(da["fore_length_px"])
            if abs(ua-ref_u)/max(ref_u,1) > 0.15 or abs(fa-ref_f)/max(ref_f,1) > 0.15:
                print("  ✗ After geometry outside ±15%; retry.")
                continue

            driven_before = sb if driven == "A" else eb
            driven_after = sa if driven == "A" else ea
            cross_before = eb if driven == "A" else sb
            cross_after = ea if driven == "A" else sa
            row = {
                "mode": mode, "repeat": rep, "driven_motor": driven,
                "held_motor": held, "command": command,
                "hold_command": hold_command if mode == "holding" else "",
                "driven_displacement_deg": wrap_deg(driven_after-driven_before),
                "cross_displacement_deg": wrap_deg(cross_after-cross_before),
                "shoulder_before_deg": sb, "elbow_before_deg": eb,
                "shoulder_after_deg": sa, "elbow_after_deg": ea,
                "timestamp": datetime.now().isoformat(timespec="seconds"),
            }
            rows.append(row)
            valid += 1
            print(
                f"  ✓ driven={row['driven_displacement_deg']:+.2f}°, "
                f"cross={row['cross_displacement_deg']:+.2f}°"
            )
        if action == "Q":
            break

    stop_all_motors()
    if not rows:
        return False
    summary = {"experiment": "Cross-joint coupling free versus holding", "groups": {}}
    for mode in ("free", "holding"):
        group = [r for r in rows if r["mode"] == mode]
        if not group:
            continue
        driven_vals = np.asarray([r["driven_displacement_deg"] for r in group], dtype=float)
        cross_vals = np.asarray([r["cross_displacement_deg"] for r in group], dtype=float)
        summary["groups"][mode] = {
            "n": len(group),
            "driven_mean_deg": float(np.mean(driven_vals)),
            "driven_sd_deg": _safe_sample_sd(driven_vals),
            "cross_abs_mean_deg": float(np.mean(np.abs(cross_vals))),
            "cross_sd_deg": _safe_sample_sd(cross_vals),
        }
    if "free" in summary["groups"] and "holding" in summary["groups"]:
        free_cross = summary["groups"]["free"]["cross_abs_mean_deg"]
        held_cross = summary["groups"]["holding"]["cross_abs_mean_deg"]
        summary["cross_motion_reduction_percent"] = (
            None if free_cross <= 1e-9 else float(100*(free_cross-held_cross)/free_cross)
        )

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(REVIEWER_RESULTS_FOLDER, f"cross_joint_coupling_{stamp}.csv")
    json_path = os.path.join(REVIEWER_RESULTS_FOLDER, f"cross_joint_coupling_{stamp}.json")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    summary["csv"] = os.path.basename(csv_path)
    summary["saved_at"] = datetime.now().isoformat(timespec="seconds")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print("\nCoupling summary:")
    for mode, g in summary["groups"].items():
        print(
            f"  {mode}: driven={g['driven_mean_deg']:+.2f}±{g['driven_sd_deg']:.2f}°, "
            f"mean |cross|={g['cross_abs_mean_deg']:.2f}°"
        )
    if summary.get("cross_motion_reduction_percent") is not None:
        print(f"  Holding reduction in mean |cross motion| = {summary['cross_motion_reduction_percent']:.1f}%")
    print(f"Saved: {csv_path}")
    return True


def load_option23_camera_plane_calibration():
    """Load Option 21 affine mapping for optional millimetre reporting.

    The mapping is accepted only structurally here.  Each Option 23 trial also
    checks that its live fixed C/B markers still align with the Option 21
    acquisition geometry; a stale mapping is never silently applied.
    """
    try:
        with open(CAMERA_PLANE_CALIBRATION_FILE, "r", encoding="utf-8") as f:
            data = json.load(f)
        coeff = np.asarray(
            data["affine_calibration_only"]
                ["matrix_coeff_for_[u,v,1]_to_[X,Y]"],
            dtype=float,
        )
        summaries = data.get("point_summaries", [])
        if coeff.shape != (3, 2) or len(summaries) < 3 or not np.all(np.isfinite(coeff)):
            raise ValueError("invalid affine matrix or point summaries")
        b = np.asarray([[p["B_u_px"], p["B_v_px"]] for p in summaries], dtype=float)
        c = np.asarray([[p["C_u_px"], p["C_v_px"]] for p in summaries], dtype=float)
        return {
            "available": True,
            "coeff": coeff,
            "reference_b_px": np.mean(b, axis=0),
            "reference_c_px": np.mean(c, axis=0),
            "reference_baseline_px": float(np.mean(np.linalg.norm(b-c, axis=1))),
            "validation_rmse_mm": float(
                data["affine_calibration_only"]["validation_metrics"]
                    ["rmse_euclidean_mm"]
            ),
            "source": os.path.basename(CAMERA_PLANE_CALIBRATION_FILE),
        }
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
        return {"available": False, "reason": str(exc)}


def option23_plane_alignment(diag, plane):
    """Confirm that live fixed-marker geometry matches the Option 21 setup."""
    if not plane.get("available", False):
        return False, plane.get("reason", "Option 21 calibration unavailable")
    try:
        b = np.asarray(diag["elbow"], dtype=float)
        c = np.asarray(diag["base"], dtype=float)
        b_shift = float(np.linalg.norm(b-plane["reference_b_px"]))
        c_shift = float(np.linalg.norm(c-plane["reference_c_px"]))
        baseline = float(np.linalg.norm(b-c))
        baseline_rel = abs(baseline-plane["reference_baseline_px"]) / plane["reference_baseline_px"]
    except (KeyError, TypeError, ValueError, ZeroDivisionError):
        return False, "live fixed-marker geometry unavailable"
    ok = (
        b_shift <= CAMERA_PLANE_ALIGNMENT_MAX_PX
        and c_shift <= CAMERA_PLANE_ALIGNMENT_MAX_PX
        and baseline_rel <= CAMERA_PLANE_BASELINE_REL_TOL
    )
    reason = (
        f"B shift={b_shift:.2f}px, C shift={c_shift:.2f}px, "
        f"baseline change={100*baseline_rel:.2f}%"
    )
    return ok, reason


def option23_pixel_to_mm(point, plane):
    p = np.asarray([float(point[0]), float(point[1]), 1.0], dtype=float)
    xy = p @ plane["coeff"]
    return float(xy[0]), float(xy[1])


def option23_circular_endpoint_metrics(start_diag, endpoint_diag, rotation_deg, plane):
    """Evaluate a wrist endpoint against the circle implied by the start pose.

    B is the live circle centre and A is the wrist.  The desired B->A vector is
    the starting vector rotated by the required calibrated elbow change.  This
    records measured circular behaviour without treating synthetic targets as
    observations.
    """
    b0 = np.asarray(start_diag["elbow"], dtype=float)
    a0 = np.asarray(start_diag["wrist"], dtype=float)
    b1 = np.asarray(endpoint_diag["elbow"], dtype=float)
    a1 = np.asarray(endpoint_diag["wrist"], dtype=float)
    dx = float(a0[0]-b0[0])
    dy_math = float(-(a0[1]-b0[1]))
    start_direction_deg = math.degrees(math.atan2(dy_math, dx))
    target_direction_deg = start_direction_deg + float(rotation_deg)
    radius_px = math.hypot(dx, dy_math)
    target_a = np.asarray([
        b0[0] + radius_px*math.cos(math.radians(target_direction_deg)),
        b0[1] - radius_px*math.sin(math.radians(target_direction_deg)),
    ], dtype=float)
    endpoint_radius_px = float(np.linalg.norm(a1-b1))
    result = {
        "target_wrist_u_px": float(target_a[0]),
        "target_wrist_v_px": float(target_a[1]),
        "measured_wrist_u_px": float(a1[0]),
        "measured_wrist_v_px": float(a1[1]),
        "measured_elbow_u_px": float(b1[0]),
        "measured_elbow_v_px": float(b1[1]),
        "reference_radius_px": float(radius_px),
        "measured_radius_px": endpoint_radius_px,
        "radial_deviation_px": float(endpoint_radius_px-radius_px),
        "centre_drift_px": float(np.linalg.norm(b1-b0)),
        "planar_endpoint_error_px": float(np.linalg.norm(a1-target_a)),
        "target_camera_direction_deg": float(wrap_deg(target_direction_deg)),
        "plane_mm_available": False,
        "target_wrist_x_mm": "", "target_wrist_y_mm": "",
        "measured_wrist_x_mm": "", "measured_wrist_y_mm": "",
        "planar_endpoint_error_mm": "", "radial_deviation_mm": "",
        "centre_drift_mm": "",
    }
    aligned, alignment_note = option23_plane_alignment(start_diag, plane)
    result["plane_alignment_note"] = alignment_note
    if aligned:
        target_mm = np.asarray(option23_pixel_to_mm(target_a, plane), dtype=float)
        a1_mm = np.asarray(option23_pixel_to_mm(a1, plane), dtype=float)
        b0_mm = np.asarray(option23_pixel_to_mm(b0, plane), dtype=float)
        b1_mm = np.asarray(option23_pixel_to_mm(b1, plane), dtype=float)
        a0_mm = np.asarray(option23_pixel_to_mm(a0, plane), dtype=float)
        result.update({
            "plane_mm_available": True,
            "target_wrist_x_mm": float(target_mm[0]),
            "target_wrist_y_mm": float(target_mm[1]),
            "measured_wrist_x_mm": float(a1_mm[0]),
            "measured_wrist_y_mm": float(a1_mm[1]),
            "planar_endpoint_error_mm": float(np.linalg.norm(a1_mm-target_mm)),
            "radial_deviation_mm": float(np.linalg.norm(a1_mm-b1_mm)-np.linalg.norm(a0_mm-b0_mm)),
            "centre_drift_mm": float(np.linalg.norm(b1_mm-b0_mm)),
        })
    return result


def elbow_open_loop_vs_feedback_benchmark():
    """Option 23: repeated safe 10-degree Open-loop versus Vision benchmark.

    Every accepted trial is saved immediately.  If Windows, the Python process,
    or the computer stops before the full experiment finishes, selecting option
    23 again offers to resume the newest incomplete run at its exact next
    target/repeat/method.
    """
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate first.")
        return False
    model = load_pulse_model()
    if model is None:
        print("✗ No elbow pulse model. Run option 16 auto-calibration first.")
        return False

    print("\n" + "=" * 72)
    print("ELBOW OPEN-LOOP VS VISION-CORRECTED POSITIONING")
    print("=" * 72)
    # Publication benchmark: use the fixed raw mid-point saved by option 0/1m.
    # Never redefine the reference from whatever pose happens to be present when
    # option 23 starts.
    midpoint = load_midpoint_targets(require_summary=True)
    midpoint_path = os.path.join(MIDPOINT_FOLDER, "midpoint_summary.json")
    if midpoint is None:
        print("✗ Saved mid-point is missing or invalid.")
        print(f"  Expected: {midpoint_path}")
        print("  Run option 0 or 1m to save the mechanical mid-point, then option 1 to calibrate it.")
        return False

    start_shoulder_tolerance = 1.0
    start_elbow_tolerance = 0.5
    circular_metric_names = [
        "target_wrist_u_px", "target_wrist_v_px", "measured_wrist_u_px",
        "measured_wrist_v_px", "measured_elbow_u_px", "measured_elbow_v_px",
        "reference_radius_px", "measured_radius_px", "radial_deviation_px",
        "centre_drift_px", "planar_endpoint_error_px",
        "target_camera_direction_deg", "plane_mm_available",
        "target_wrist_x_mm", "target_wrist_y_mm", "measured_wrist_x_mm",
        "measured_wrist_y_mm", "planar_endpoint_error_mm",
        "radial_deviation_mm", "centre_drift_mm", "plane_alignment_note",
    ]
    core_fields = [
        "method", "target_index", "target_deg", "offset_deg", "repeat",
        "pair_order", "sequence_in_pair", "reference_shoulder_raw_deg",
        "reference_elbow_raw_deg", "start_shoulder_raw_deg",
        "start_elbow_raw_deg", "start_shoulder_deg", "start_deg",
        "start_shoulder_error_deg", "start_elbow_error_deg", "one_shot_deg",
        "final_deg", "one_shot_error_deg", "final_error_deg",
        "benchmark_tolerance_deg", "tolerance_achieved",
        "correction_status", "correction_pulse_count",
        "correction_pulses_json", "nominal_initial_error_deg",
        "ff_direction", "ff_pwm",
        "ff_duration_ms", "feedback_duration_s", "settling_time_s",
        "start_base_u_px", "start_base_v_px", "start_elbow_u_px",
        "start_elbow_v_px", "start_wrist_u_px", "start_wrist_v_px",
    ] + [f"one_shot_{name}" for name in circular_metric_names] + [
        f"final_{name}" for name in circular_metric_names
    ] + [
        "circular_summary_eligible", "timestamp",
    ]
    # Protocol 5 identity / verification columns (padded when resuming older CSVs).
    identity_fields = [
        "session_id", "pair_id", "attempt_id", "linked_prior_attempt_id",
        "final_measurement_valid", "signed_final_error_deg",
        "controller_termination_reason", "failure_reason", "denominator_role",
        "pre_pulse_headroom_ok", "post_pulse_shoulder_delta_deg",
        "post_pulse_elbow_delta_deg", "post_pulse_monitor_ok",
    ]
    fields = core_fields + identity_fields
    attempt_fields = [
        "session_id", "pair_id", "method", "attempt_id", "linked_prior_attempt_id",
        "target_index", "repeat", "sequence_in_pair", "stage", "failure_reason",
        "final_measurement_valid", "signed_final_error_deg", "tolerance_achieved",
        "controller_termination_reason", "denominator_role", "timestamp",
    ]

    def atomic_write_csv(path, saved_rows):
        """Replace the whole small result CSV so a power loss cannot leave a half-row."""
        temp_path = path + ".tmp"
        with open(temp_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(saved_rows)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp_path, path)

    def atomic_write_json(path, payload):
        temp_path = path + ".tmp"
        with open(temp_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp_path, path)

    def atomic_write_attempts(path, saved_attempts):
        temp_path = path + ".tmp"
        with open(temp_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=attempt_fields)
            writer.writeheader()
            writer.writerows(saved_attempts)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp_path, path)

    def trial_key_from_row(row):
        try:
            return (
                int(float(row["target_index"])),
                int(float(row["repeat"])),
                str(row["method"]).strip(),
            )
        except (KeyError, TypeError, ValueError):
            return None

    # Locate only genuine, incomplete Option-23 checkpoints.  The newest is
    # offered first; completed runs are never resumed.  Protocol 4 and 5 both
    # resume; writes upgrade the checkpoint to protocol 5.
    incomplete = []
    try:
        names = os.listdir(REVIEWER_RESULTS_FOLDER)
    except OSError:
        names = []
    for name in names:
        if not (name.startswith("open_vs_feedback_") and name.endswith("_checkpoint.json")):
            continue
        path = os.path.join(REVIEWER_RESULTS_FOLDER, name)
        try:
            with open(path, "r", encoding="utf-8") as f:
                state = json.load(f)
            protocol = int(state.get("protocol_version", 0) or 0)
            if (
                state.get("experiment") == "Repeated 10-degree Open-loop versus vision-corrected elbow positioning"
                and protocol in {4, 5, OPTION23_PROTOCOL_VERSION}
                and not state.get("complete", False)
            ):
                incomplete.append((os.path.getmtime(path), path, state))
        except (OSError, ValueError, TypeError):
            continue
    incomplete.sort(key=lambda item: item[0], reverse=True)

    resume = False
    checkpoint_path = None
    csv_path = None
    json_path = None
    attempts_path = None
    rows = []
    attempt_rows = []
    next_attempt_id = 1
    session_id = None
    if incomplete:
        _, candidate_path, candidate = incomplete[0]
        done = int(candidate.get("completed_trials", 0))
        planned = int(candidate.get("planned_trials", 0))
        print("\nIncomplete Option 23 run found:")
        print(f"  Completed: {done}/{planned} trials")
        print(f"  Protocol: {candidate.get('protocol_version', 'unknown')}")
        print(f"  Last saved: {candidate.get('updated_at', 'unknown')}")
        answer = input("Resume this run from its next incomplete trial? [Y/n]: ").strip().upper()
        resume = answer in {"", "Y", "YES"}
        if not resume:
            print(
                "  Starting a NEW session. Prior incomplete physical attempts remain on disk "
                "and will not be overwritten."
            )

    if resume:
        state = candidate
        checkpoint_path = candidate_path
        try:
            offsets = [float(v) for v in state["offsets_deg"]]
            repeats = int(state["repeats_per_target_per_method"])
            reference_s_raw = float(state["reference_shoulder_raw_deg"])
            reference_e_raw = float(state["reference_elbow_raw_deg"])
            csv_path = os.path.join(REVIEWER_RESULTS_FOLDER, os.path.basename(state["csv"]))
            json_path = os.path.join(REVIEWER_RESULTS_FOLDER, os.path.basename(state["final_json"]))
            attempts_name = state.get("attempts_csv") or (
                os.path.splitext(os.path.basename(state["csv"]))[0] + "_attempts.csv"
            )
            attempts_path = os.path.join(REVIEWER_RESULTS_FOLDER, os.path.basename(attempts_name))
            session_id = str(state.get("session_id") or os.path.splitext(os.path.basename(csv_path))[0])
        except (KeyError, TypeError, ValueError):
            print("✗ The incomplete checkpoint is invalid; it cannot be resumed safely.")
            return False

        saved_s = float(midpoint["shoulder_center_raw_deg"])
        saved_e = float(midpoint["elbow_center_raw_deg"])
        if abs(wrap_deg(saved_s-reference_s_raw)) > 0.05 or abs(wrap_deg(saved_e-reference_e_raw)) > 0.05:
            print("✗ The currently saved mid-point differs from the interrupted run.")
            print(f"  Interrupted run: S={reference_s_raw:.2f}°, E={reference_e_raw:.2f}°")
            print(f"  Current file:    S={saved_s:.2f}°, E={saved_e:.2f}°")
            print("  Do not mix these references. Start a new run or restore the original mid-point file.")
            return False
        pin_error = option23_configs_match(
            state,
            offsets_deg=offsets,
            repeats=repeats,
            tolerance_deg=BENCHMARK_FEEDBACK_TOLERANCE_DEG,
            max_correction_pulses=BENCHMARK_MAX_CORRECTION_PULSES,
            reference_shoulder_raw_deg=reference_s_raw,
            reference_elbow_raw_deg=reference_e_raw,
        )
        if pin_error:
            print(f"✗ Cannot resume: pinned configuration drift ({pin_error}).")
            return False
        try:
            with open(csv_path, "r", newline="", encoding="utf-8-sig") as f:
                reader = csv.DictReader(f)
                if not reader.fieldnames or any(field not in reader.fieldnames for field in core_fields):
                    raise ValueError("CSV header does not match resumable Option 23 core fields")
                rows = list(reader)
            for row in rows:
                for field in fields:
                    row.setdefault(field, "")
            if os.path.isfile(attempts_path):
                with open(attempts_path, "r", newline="", encoding="utf-8-sig") as f:
                    attempt_rows = list(csv.DictReader(f))
                for row in attempt_rows:
                    try:
                        next_attempt_id = max(next_attempt_id, int(float(row.get("attempt_id", 0))) + 1)
                    except (TypeError, ValueError):
                        pass
            else:
                attempt_rows = []
                atomic_write_attempts(attempts_path, attempt_rows)
        except (OSError, ValueError, csv.Error) as exc:
            print(f"✗ Cannot resume because the saved CSV is unavailable or invalid: {exc}")
            return False
        print("\n✓ RESUME MODE")
        print(f"  Restored {len(rows)} completed trials from: {csv_path}")
        print(f"  Attempt log: {attempts_path} (next attempt_id={next_attempt_id})")
        print(f"  Offsets: {', '.join(f'{v:+.1f}°' for v in offsets)}; repeats: {repeats}")
        print(f"  Legacy matched FF note: {LEGACY_OPTION23_FEEDFORWARD['duration_ms']} ms was used in the 2026-08-10 publication CSV.")
    else:
        try:
            repeats = int(input("Repeats per target per method [10]: ").strip() or "10")
        except ValueError:
            print("✗ Invalid values.")
            return False
        repeats = max(3, repeats)
        reference_s_raw = float(midpoint["shoulder_center_raw_deg"])
        reference_e_raw = float(midpoint["elbow_center_raw_deg"])
        offsets = [float(v) for v in BENCHMARK_CIRCULAR_OFFSETS_DEG]
        print("  Fixed safe target selected: +10° from the saved mechanical mid-point.")
        print(f"  Planned movement trials: {repeats} open-loop + {repeats} vision-corrected = {2 * repeats}.")
        print(
            f"  Protocol {OPTION23_PROTOCOL_VERSION}: final error is derived from the verified "
            "final angle; start rejects and post-motion failures are logged separately."
        )
        print(
            f"  Legacy publication FF was {LEGACY_OPTION23_FEEDFORWARD['duration_ms']} ms "
            f"@ PWM {LEGACY_OPTION23_FEEDFORWARD['pwm']}% "
            f"({LEGACY_OPTION23_FEEDFORWARD['direction']}{LEGACY_OPTION23_FEEDFORWARD['motor']}); "
            "this run uses the loaded pulse model for feed-forward duration."
        )
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        base_name = f"open_vs_feedback_{stamp}"
        session_id = base_name
        csv_path = os.path.join(REVIEWER_RESULTS_FOLDER, base_name + ".csv")
        json_path = os.path.join(REVIEWER_RESULTS_FOLDER, base_name + ".json")
        attempts_path = os.path.join(REVIEWER_RESULTS_FOLDER, base_name + "_attempts.csv")
        checkpoint_path = os.path.join(REVIEWER_RESULTS_FOLDER, base_name + "_checkpoint.json")
        atomic_write_csv(csv_path, rows)
        atomic_write_attempts(attempts_path, attempt_rows)

    targets_n = len(offsets)
    s0 = raw_to_calibrated_angle("A", reference_s_raw)
    e0 = raw_to_calibrated_angle("B", reference_e_raw)
    plane_calibration = load_option23_camera_plane_calibration()
    unsafe_offsets = []
    for value in offsets:
        requested = wrap_deg(e0+value)
        _, clipped = clamp_motor_angle("B", requested)
        if clipped:
            unsafe_offsets.append(value)
    if unsafe_offsets:
        print(
            "✗ The following circular offsets exceed the saved elbow limit map: "
            + ", ".join(f"{v:+.0f}°" for v in unsafe_offsets)
        )
        print("  Update the safe limit map or reduce the circular range; no trial was started.")
        return False
    approval = input(
        "Confirm that the +10° elbow movement is mechanically safe [y/N]: "
    ).strip().upper()
    if approval not in {"Y", "YES"}:
        print("✗ Circular benchmark cancelled before motor motion.")
        return False
    total_planned = targets_n * repeats * 2

    def planned_methods(rep):
        return (
            ("open_loop", "vision_corrected")
            if rep % 2 == 1
            else ("vision_corrected", "open_loop")
        )

    valid_methods = {"open_loop", "vision_corrected"}
    completed_keys = set()
    for row in rows:
        key = trial_key_from_row(row)
        if (
            key is not None
            and 1 <= key[0] <= targets_n
            and 1 <= key[1] <= repeats
            and key[2] in valid_methods
        ):
            completed_keys.add(key)

    def next_missing_trial():
        for target_index in range(1, targets_n + 1):
            for rep in range(1, repeats + 1):
                for method in planned_methods(rep):
                    if (target_index, rep, method) not in completed_keys:
                        return {
                            "target_index": target_index,
                            "offset_deg": offsets[target_index-1],
                            "repeat": rep,
                            "method": method,
                        }
        return None

    def write_checkpoint(complete=False, interrupted=False):
        state = {
            "experiment": "Repeated 10-degree Open-loop versus vision-corrected elbow positioning",
            "checkpoint_version": 4,
            "protocol_version": OPTION23_PROTOCOL_VERSION,
            "protocol": (
                "Repeated fixed +10-degree matched command; angle control plus planar "
                "endpoint validation; final error from verified final angle; attempt log"
            ),
            "complete": bool(complete),
            "interrupted": bool(interrupted),
            "planned_trials": total_planned,
            "completed_trials": len(completed_keys),
            "remaining_trials": total_planned-len(completed_keys),
            "offsets_deg": offsets,
            "repeats_per_target_per_method": repeats,
            "method_order": "Odd pairs Open→Vision; even pairs Vision→Open",
            "reference_shoulder_raw_deg": reference_s_raw,
            "reference_elbow_raw_deg": reference_e_raw,
            "start_shoulder_tolerance_deg": start_shoulder_tolerance,
            "start_elbow_tolerance_deg": start_elbow_tolerance,
            "benchmark_feedback_tolerance_deg": BENCHMARK_FEEDBACK_TOLERANCE_DEG,
            "benchmark_tolerance_basis": BENCHMARK_TOLERANCE_BASIS,
            "maximum_correction_pulses": BENCHMARK_MAX_CORRECTION_PULSES,
            "post_pulse_max_shoulder_delta_deg": BENCHMARK_POST_PULSE_MAX_SHOULDER_DELTA_DEG,
            "zero_offset_role": "not collected in protocol version 5",
            "legacy_feedforward_ms_note": LEGACY_OPTION23_FEEDFORWARD,
            "metric_inclusion": (
                "pre_motion_start_reject excluded from positioning denominator; "
                "post_motion_failure included as unsuccessful; completed_trial uses "
                "inclusive ±tolerance on verified final angle"
            ),
            "camera_plane_calibration_source": plane_calibration.get("source"),
            "camera_plane_validation_rmse_mm": plane_calibration.get("validation_rmse_mm"),
            "midpoint_source": midpoint["source"],
            "session_id": session_id,
            "csv": os.path.basename(csv_path),
            "attempts_csv": os.path.basename(attempts_path),
            "final_json": os.path.basename(json_path),
            "next_required_trial": None if complete else next_missing_trial(),
            "attempt_success_summary": option23_success_rate(attempt_rows),
            "updated_at": datetime.now().isoformat(timespec="seconds"),
        }
        atomic_write_json(checkpoint_path, state)

    def append_attempt(
        *,
        pair_id,
        method,
        target_index,
        repeat,
        sequence_in_pair,
        stage,
        failure_reason,
        final_measurement_valid,
        signed_final_error_deg,
        tolerance_achieved,
        controller_termination_reason,
        denominator_role,
        linked_prior_attempt_id=None,
    ):
        nonlocal next_attempt_id
        attempt_id = next_attempt_id
        next_attempt_id += 1
        row = {
            "session_id": session_id,
            "pair_id": pair_id,
            "method": method,
            "attempt_id": attempt_id,
            "linked_prior_attempt_id": (
                "" if linked_prior_attempt_id is None else linked_prior_attempt_id
            ),
            "target_index": target_index,
            "repeat": repeat,
            "sequence_in_pair": sequence_in_pair,
            "stage": stage,
            "failure_reason": failure_reason or "",
            "final_measurement_valid": bool(final_measurement_valid),
            "signed_final_error_deg": (
                "" if signed_final_error_deg is None else signed_final_error_deg
            ),
            "tolerance_achieved": bool(tolerance_achieved),
            "controller_termination_reason": controller_termination_reason or "",
            "denominator_role": denominator_role or "",
            "timestamp": datetime.now().isoformat(timespec="seconds"),
        }
        attempt_rows.append(row)
        atomic_write_attempts(attempts_path, attempt_rows)
        write_checkpoint()
        return attempt_id

    write_checkpoint()

    current_s, current_e, current_diag = capture_tdm_cycle()
    if current_s is None or current_e is None:
        print("✗ Cannot measure the current pose. Check the camera/LEDs and retry.")
        return False
    current_s_raw = float(current_diag.get(
        "shoulder_raw_deg", calibrated_to_raw_angle("A", current_s)
    ))
    current_e_raw = float(current_diag.get(
        "elbow_raw_deg", calibrated_to_raw_angle("B", current_e)
    ))
    print(f"Saved fixed mid-point (raw): S={reference_s_raw:.2f}°, E={reference_e_raw:.2f}°")
    print(f"Current measured pose (raw): S={current_s_raw:.2f}°, E={current_e_raw:.2f}°")
    print(f"Control reference (calibrated): S={s0:.2f}°, E={e0:.2f}°")
    print(f"Allowed start error (raw): S±{start_shoulder_tolerance:.1f}°, E±{start_elbow_tolerance:.1f}°")
    print(
        f"Vision final tolerance: ±{BENCHMARK_FEEDBACK_TOLERANCE_DEG:.2f}° "
        f"({BENCHMARK_TOLERANCE_BASIS})"
    )
    print("Open and Vision trials use the same nominal feed-forward command for each target.")
    plane_ok, plane_note = option23_plane_alignment(current_diag, plane_calibration)
    if plane_ok:
        print(
            "Option 21 plane alignment: PASS; circular endpoint errors will also be "
            f"reported in mm (validation RMSE={plane_calibration['validation_rmse_mm']:.2f} mm)."
        )
    else:
        print("Option 21 plane alignment: NOT COMPATIBLE for this camera pose.")
        print(f"  {plane_note}")
        print("  Circular endpoint/radius data will be saved in pixels only.")
    print(f"Mid-point source: {midpoint['source']}")
    print("Every completed trial is saved immediately.")
    print("At every trial prompt: Q=live adjustment, Enter=verify/run, X=save and exit.")

    try:
      for target_index, offset in enumerate(offsets, 1):
        target = wrap_deg(e0 + offset)
        print(f"\nTarget elbow={target:.2f}° (offset {offset:+.1f}°)")
        for rep in range(1, repeats + 1):
            # Counterbalance time, warming and mechanical-settling effects.
            # Odd pairs: Open -> Vision; even pairs: Vision -> Open.
            method_order = planned_methods(rep)
            order_text = "Open → Vision" if rep % 2 == 1 else "Vision → Open"
            missing_in_pair = [
                method for method in method_order
                if (target_index, rep, method) not in completed_keys
            ]
            if not missing_in_pair:
                continue
            print(f"\n  Pair {rep}/{repeats}: {order_text}")

            for sequence_in_pair, method in enumerate(method_order, 1):
                trial_key = (target_index, rep, method)
                if trial_key in completed_keys:
                    print(f"    ✓ {method} repeat {rep}/{repeats} already saved — skipped")
                    continue
                method_label = "open_loop" if method == "open_loop" else "vision_corrected"
                pair_id = f"{target_index}-{rep}"
                linked_prior_attempt_id = None

                # Never silently replace a physical trial that is already saved.
                if trial_key in completed_keys:
                    print(f"    ✓ {method} repeat {rep}/{repeats} already saved — skipped")
                    continue

                # Keep the same trial pending until a completed row is written.
                # Start rejects stay out of the positioning denominator; post-motion
                # failures are logged into that denominator and linked on retry.
                while True:
                    action = input(
                        f"    {method_label} repeat {rep}/{repeats}: return to "
                        f"raw S≈{reference_s_raw:.2f}°, E≈{reference_e_raw:.2f}°; "
                        "Q=live midpoint adjustment, Enter=verify/run, X=save/exit: "
                    ).strip().upper()

                    if action in {"X", "EXIT"}:
                        write_checkpoint(interrupted=True)
                        print(f"      ✓ Progress saved: {len(completed_keys)}/{total_planned} trials complete.")
                        print("      Select option 23 later to resume the next incomplete trial.")
                        return False
                    if action == "Q":
                        live_view(
                            target_shoulder_raw=reference_s_raw,
                            target_elbow_raw=reference_e_raw,
                            window_title=(
                                f"Option 23 midpoint — {method_label} "
                                f"pair {rep}/{repeats}"
                            ),
                        )
                        continue
                    if action not in {"", "ENTER"}:
                        print("      Use Q for live motor adjustment or press Enter to verify/run.")
                        continue

                    stop_all_motors()
                    time.sleep(0.5)
                    sb, eb, db = capture_tdm_cycle()
                    if sb is None or eb is None:
                        print("      ✗ Starting-pose measurement failed. Adjust/check and retry this SAME trial.")
                        continue

                    start_shoulder_raw = float(db.get(
                        "shoulder_raw_deg", calibrated_to_raw_angle("A", sb)
                    ))
                    start_elbow_raw = float(db.get(
                        "elbow_raw_deg", calibrated_to_raw_angle("B", eb)
                    ))
                    start_shoulder_error = wrap_deg(start_shoulder_raw - reference_s_raw)
                    start_elbow_error = wrap_deg(start_elbow_raw - reference_e_raw)
                    print(
                        f"      start raw S={start_shoulder_raw:+.2f}° "
                        f"(Δ={start_shoulder_error:+.2f}°), "
                        f"E={start_elbow_raw:+.2f}° (Δ={start_elbow_error:+.2f}°)"
                    )
                    if (
                        abs(start_shoulder_error) > start_shoulder_tolerance
                        or abs(start_elbow_error) > start_elbow_tolerance
                    ):
                        append_attempt(
                            pair_id=pair_id,
                            method=method,
                            target_index=target_index,
                            repeat=rep,
                            sequence_in_pair=sequence_in_pair,
                            stage="pre_motion_start_reject",
                            failure_reason="start_pose_outside_tolerance",
                            final_measurement_valid=False,
                            signed_final_error_deg=None,
                            tolerance_achieved=False,
                            controller_termination_reason="",
                            denominator_role="excluded_start_reject",
                            linked_prior_attempt_id=linked_prior_attempt_id,
                        )
                        print(
                            "      ✗ Start rejected: midpoint must be within "
                            f"S±{start_shoulder_tolerance:.1f}°, E±{start_elbow_tolerance:.1f}°. "
                            "Press Q to adjust, then retry."
                        )
                        continue

                    # The common one-shot command is calculated from the fixed
                    # reference and target, not from small accepted start-pose
                    # differences.  Thus Open and Vision receive an identical
                    # initial command for every matched target.
                    nominal_initial_error = wrap_deg(target - e0)
                    move_started = time.perf_counter()
                    pre_pulse = {"ok": True, "reason": None}
                    post_pulse = {
                        "ok": True,
                        "shoulder_delta_deg": "",
                        "elbow_delta_deg": "",
                        "reason": None,
                    }
                    if abs(offset) < 1e-9:
                        # A zero-offset row validates stationary measurement only.
                        # Firing the model's minimum pulse here would corrupt the
                        # reference and bias the comparison.
                        ff = {
                            "direction": "NONE", "speed": 0,
                            "duration_ms": 0, "branch": "stationary_reference",
                        }
                        s1, e1, d1 = sb, eb, db
                    else:
                        ff = pulse_params_from_model(model, nominal_initial_error)
                        elbow_min, elbow_max = get_limit_bounds_for_motor("B")
                        if elbow_min is not None and elbow_max is not None:
                            pre_pulse = option23_pre_pulse_headroom(
                                current_elbow_deg=eb,
                                commanded_delta_deg=nominal_initial_error,
                                elbow_min_deg=float(elbow_min),
                                elbow_max_deg=float(elbow_max),
                                margin_deg=LIMIT_WARNING_MARGIN_DEG,
                            )
                            if not pre_pulse["ok"]:
                                append_attempt(
                                    pair_id=pair_id,
                                    method=method,
                                    target_index=target_index,
                                    repeat=rep,
                                    sequence_in_pair=sequence_in_pair,
                                    stage="pre_motion_start_reject",
                                    failure_reason=pre_pulse["reason"],
                                    final_measurement_valid=False,
                                    signed_final_error_deg=None,
                                    tolerance_achieved=False,
                                    controller_termination_reason="",
                                    denominator_role="excluded_start_reject",
                                    linked_prior_attempt_id=linked_prior_attempt_id,
                                )
                                print(
                                    "      ✗ Pre-pulse headroom check failed "
                                    f"(predicted {pre_pulse['predicted_elbow_deg']:.2f}°). "
                                    "Retry after confirming the limit map."
                                )
                                continue
                        pulse_motor("B", ff["direction"], ff["speed"], ff["duration_ms"])
                        s1, e1, d1 = capture_tdm_cycle(motion=True)
                        post_pulse = option23_post_pulse_joint_monitor(
                            shoulder_before_deg=sb,
                            shoulder_after_deg=s1,
                            elbow_before_deg=eb,
                            elbow_after_deg=e1,
                            max_shoulder_delta_deg=BENCHMARK_POST_PULSE_MAX_SHOULDER_DELTA_DEG,
                        )
                    if e1 is None:
                        linked_prior_attempt_id = append_attempt(
                            pair_id=pair_id,
                            method=method,
                            target_index=target_index,
                            repeat=rep,
                            sequence_in_pair=sequence_in_pair,
                            stage="post_motion_failure",
                            failure_reason="one_shot_endpoint_measurement_failed",
                            final_measurement_valid=False,
                            signed_final_error_deg=None,
                            tolerance_achieved=False,
                            controller_termination_reason="one_shot_endpoint_measurement_failed",
                            denominator_role="post_motion_failure",
                            linked_prior_attempt_id=linked_prior_attempt_id,
                        )
                        print(
                            "      ✗ Endpoint measurement failed (logged as post-motion "
                            "failure). Return to midpoint and retry this SAME trial."
                        )
                        continue

                    open_error = wrap_deg(target - e1)
                    final_e = e1
                    correction_count = 0
                    correction_trace = []
                    feedback_duration_s = 0.0
                    controller_termination_reason = "open_loop_no_correction"
                    if method == "vision_corrected":
                        trim = benchmark_trim_elbow_to_target(
                            target, e1, model
                        )
                        final_e = trim["final_angle"]
                        correction_count = int(trim["pulse_count"])
                        correction_trace = trim["pulse_trace"]
                        feedback_duration_s = float(trim["feedback_duration_s"])
                        controller_termination_reason = trim["status"]
                        if final_e is None:
                            linked_prior_attempt_id = append_attempt(
                                pair_id=pair_id,
                                method=method,
                                target_index=target_index,
                                repeat=rep,
                                sequence_in_pair=sequence_in_pair,
                                stage="post_motion_failure",
                                failure_reason="vision_correction_no_endpoint",
                                final_measurement_valid=False,
                                signed_final_error_deg=None,
                                tolerance_achieved=False,
                                controller_termination_reason=controller_termination_reason,
                                denominator_role="post_motion_failure",
                                linked_prior_attempt_id=linked_prior_attempt_id,
                            )
                            print(
                                "      ✗ Vision correction produced no endpoint "
                                "(logged as post-motion failure). Retry same trial."
                            )
                            continue

                    # One synchronized final C/B/A capture supplies both the
                    # reported joint angle and the circular endpoint geometry.
                    final_measurement_valid = True
                    failure_reason = ""
                    if method == "vision_corrected" and correction_count > 0:
                        sf, ef, df = capture_tdm_cycle(motion=True)
                        if ef is None:
                            linked_prior_attempt_id = append_attempt(
                                pair_id=pair_id,
                                method=method,
                                target_index=target_index,
                                repeat=rep,
                                sequence_in_pair=sequence_in_pair,
                                stage="post_motion_failure",
                                failure_reason="final_verification_missing",
                                final_measurement_valid=False,
                                signed_final_error_deg=None,
                                tolerance_achieved=False,
                                controller_termination_reason=controller_termination_reason,
                                denominator_role="post_motion_failure",
                                linked_prior_attempt_id=linked_prior_attempt_id,
                            )
                            print(
                                "      ✗ Final circular endpoint capture failed "
                                "(logged as post-motion failure). Retry same trial."
                            )
                            continue
                        final_e = ef
                    else:
                        sf, ef, df = s1, e1, d1

                    outcome = option23_finalize_trial_outcome(
                        target_deg=target,
                        final_angle=final_e,
                        final_measurement_valid=final_measurement_valid and final_e is not None,
                        controller_termination_reason=controller_termination_reason,
                        tolerance_deg=BENCHMARK_FEEDBACK_TOLERANCE_DEG,
                    )
                    final_error = outcome["final_error_deg"]
                    tolerance_achieved = outcome["tolerance_achieved"]
                    correction_status = option23_apply_final_verification_status(
                        method=method,
                        controller_termination_reason=controller_termination_reason,
                        tolerance_achieved=tolerance_achieved,
                        final_measurement_valid=outcome["final_measurement_valid"],
                    )
                    required_rotation = wrap_deg(target-eb)
                    one_shot_circular = option23_circular_endpoint_metrics(
                        db, d1, required_rotation, plane_calibration
                    )
                    final_circular = option23_circular_endpoint_metrics(
                        db, df, required_rotation, plane_calibration
                    )
                    settling_time_s = time.perf_counter() - move_started
                    if trial_key in completed_keys:
                        print(
                            "      ✗ Refusing to overwrite an already completed physical "
                            f"trial {trial_key}."
                        )
                        break
                    attempt_id = append_attempt(
                        pair_id=pair_id,
                        method=method,
                        target_index=target_index,
                        repeat=rep,
                        sequence_in_pair=sequence_in_pair,
                        stage="completed_trial",
                        failure_reason=failure_reason,
                        final_measurement_valid=outcome["final_measurement_valid"],
                        signed_final_error_deg=final_error,
                        tolerance_achieved=tolerance_achieved,
                        controller_termination_reason=controller_termination_reason,
                        denominator_role=outcome["denominator_role"],
                        linked_prior_attempt_id=linked_prior_attempt_id,
                    )
                    row = {
                        "method": method, "target_index": target_index,
                        "target_deg": target, "offset_deg": offset,
                        "repeat": rep, "pair_order": order_text,
                        "sequence_in_pair": sequence_in_pair,
                        "reference_shoulder_raw_deg": reference_s_raw,
                        "reference_elbow_raw_deg": reference_e_raw,
                        "start_shoulder_raw_deg": start_shoulder_raw,
                        "start_elbow_raw_deg": start_elbow_raw,
                        "start_shoulder_deg": sb, "start_deg": eb,
                        "start_shoulder_error_deg": start_shoulder_error,
                        "start_elbow_error_deg": start_elbow_error,
                        "one_shot_deg": e1, "final_deg": final_e,
                        "one_shot_error_deg": open_error,
                        "final_error_deg": final_error,
                        "benchmark_tolerance_deg": BENCHMARK_FEEDBACK_TOLERANCE_DEG,
                        "tolerance_achieved": tolerance_achieved,
                        "correction_status": correction_status,
                        "correction_pulse_count": correction_count,
                        "correction_pulses_json": json.dumps(
                            correction_trace, separators=(",", ":"), default=str
                        ),
                        "nominal_initial_error_deg": nominal_initial_error,
                        "ff_direction": ff["direction"], "ff_pwm": ff["speed"],
                        "ff_duration_ms": ff["duration_ms"],
                        "feedback_duration_s": round(feedback_duration_s, 6),
                        "settling_time_s": round(settling_time_s, 6),
                        "start_base_u_px": db["base"][0],
                        "start_base_v_px": db["base"][1],
                        "start_elbow_u_px": db["elbow"][0],
                        "start_elbow_v_px": db["elbow"][1],
                        "start_wrist_u_px": db["wrist"][0],
                        "start_wrist_v_px": db["wrist"][1],
                        **{f"one_shot_{k}": v for k, v in one_shot_circular.items()},
                        **{f"final_{k}": v for k, v in final_circular.items()},
                        "circular_summary_eligible": abs(offset) >= 1e-9,
                        "timestamp": datetime.now().isoformat(timespec="seconds"),
                        "session_id": session_id,
                        "pair_id": pair_id,
                        "attempt_id": attempt_id,
                        "linked_prior_attempt_id": (
                            "" if linked_prior_attempt_id is None else linked_prior_attempt_id
                        ),
                        "final_measurement_valid": outcome["final_measurement_valid"],
                        "signed_final_error_deg": final_error,
                        "controller_termination_reason": controller_termination_reason,
                        "failure_reason": failure_reason,
                        "denominator_role": outcome["denominator_role"],
                        "pre_pulse_headroom_ok": pre_pulse.get("ok", True),
                        "post_pulse_shoulder_delta_deg": post_pulse.get("shoulder_delta_deg", ""),
                        "post_pulse_elbow_delta_deg": post_pulse.get("elbow_delta_deg", ""),
                        "post_pulse_monitor_ok": post_pulse.get("ok", True),
                    }
                    rows.append(row)
                    completed_keys.add(trial_key)
                    # Save the result before reporting completion.  Atomic
                    # replacement keeps the previous good CSV if power fails
                    # during a write; the checkpoint identifies what comes next.
                    atomic_write_csv(csv_path, rows)
                    write_checkpoint()
                    print(
                        f"      final={final_e:+.2f}°, error={final_error:+.2f}° "
                        f"(one-shot error={open_error:+.2f}°)"
                    )
                    print(
                        f"      corrections={correction_count}, "
                        f"status={correction_status}, "
                        f"controller={controller_termination_reason}, "
                        f"within ±{BENCHMARK_FEEDBACK_TOLERANCE_DEG:.2f}°={tolerance_achieved}"
                    )
                    print(
                        f"      circular endpoint error={final_circular['planar_endpoint_error_px']:.2f}px, "
                        f"radial deviation={final_circular['radial_deviation_px']:+.2f}px, "
                        f"centre drift={final_circular['centre_drift_px']:.2f}px"
                    )
                    if final_circular["plane_mm_available"]:
                        print(
                            f"      calibrated planar endpoint error="
                            f"{final_circular['planar_endpoint_error_mm']:.2f}mm"
                        )
                    print(
                        f"      ✓ Saved immediately: {len(completed_keys)}/"
                        f"{total_planned} trials complete"
                    )
                    break

    except KeyboardInterrupt:
        stop_all_motors()
        write_checkpoint(interrupted=True)
        print("\n✓ Option 23 interrupted safely; all completed trials remain saved.")
        print("  Select option 23 again to resume the exact next incomplete trial.")
        return False

    if not rows:
        return False
    summary = {
        "experiment": "Repeated 10-degree Open-loop versus vision-corrected elbow positioning",
        "protocol_version": OPTION23_PROTOCOL_VERSION,
        "protocol": (
            "Repeated fixed +10-degree matched command; angle control plus planar "
            "endpoint validation; final error from verified final angle; attempt log"
        ),
        "method_order": "Odd pairs Open→Vision; even pairs Vision→Open",
        "session_id": session_id,
        "reference_shoulder_deg": s0,
        "reference_elbow_deg": e0,
        "reference_shoulder_raw_deg": reference_s_raw,
        "reference_elbow_raw_deg": reference_e_raw,
        "midpoint_source": midpoint["source"],
        "start_shoulder_tolerance_deg": start_shoulder_tolerance,
        "start_elbow_tolerance_deg": start_elbow_tolerance,
        "benchmark_feedback_tolerance_deg": BENCHMARK_FEEDBACK_TOLERANCE_DEG,
        "benchmark_tolerance_basis": BENCHMARK_TOLERANCE_BASIS,
        "maximum_correction_pulses": BENCHMARK_MAX_CORRECTION_PULSES,
        "offsets_deg": offsets,
        "zero_offset_role": "not collected in protocol version 5",
        "legacy_feedforward_ms_note": LEGACY_OPTION23_FEEDFORWARD,
        "attempts_csv": os.path.basename(attempts_path),
        "attempt_success_summary": option23_success_rate(attempt_rows),
        "metric_inclusion": (
            "pre_motion_start_reject excluded from positioning denominator; "
            "post_motion_failure included as unsuccessful; completed_trial uses "
            "inclusive ±tolerance on verified final angle"
        ),
        "camera_plane_calibration_source": plane_calibration.get("source"),
        "camera_plane_validation_rmse_mm": plane_calibration.get("validation_rmse_mm"),
        "methods": {},
    }
    for method in ("open_loop", "vision_corrected"):
        method_rows = [
            r for r in rows
            if r["method"] == method and abs(float(r.get("offset_deg", 0))) >= 1e-9
        ]
        vals = [abs(float(r["final_error_deg"])) for r in method_rows]
        if vals:
            one_shot_vals = [abs(float(r["one_shot_error_deg"])) for r in method_rows]
            within_count = sum(
                str(r.get("tolerance_achieved", "")).strip().lower() == "true"
                for r in method_rows
            )
            pulse_counts = [
                int(float(r.get("correction_pulse_count", 0) or 0))
                for r in method_rows
            ]
            settling_times = [
                float(r.get("settling_time_s", 0) or 0) for r in method_rows
            ]
            circular_px = [
                float(r["final_planar_endpoint_error_px"])
                for r in method_rows
                if str(r.get("final_planar_endpoint_error_px", "")).strip() != ""
            ]
            radial_px = [
                abs(float(r["final_radial_deviation_px"]))
                for r in method_rows
                if str(r.get("final_radial_deviation_px", "")).strip() != ""
            ]
            circular_mm = [
                float(r["final_planar_endpoint_error_mm"])
                for r in method_rows
                if str(r.get("final_plane_mm_available", "")).strip().lower() == "true"
                and str(r.get("final_planar_endpoint_error_mm", "")).strip() != ""
            ]
            summary["methods"][method] = {
                "n": len(vals),
                "one_shot_mae_deg": float(np.mean(one_shot_vals)),
                "mae_deg": float(np.mean(vals)),
                "rmse_deg": float(np.sqrt(np.mean(np.square(vals)))),
                "max_abs_error_deg": float(np.max(vals)),
                "within_tolerance_n": within_count,
                "within_tolerance_percent": float(100*within_count/len(method_rows)),
                "total_correction_pulses": int(sum(pulse_counts)),
                "mean_correction_pulses": float(np.mean(pulse_counts)),
                "mean_settling_time_s": float(np.mean(settling_times)),
                "circular_endpoint_mae_px": None if not circular_px else float(np.mean(circular_px)),
                "circular_endpoint_rmse_px": None if not circular_px else float(np.sqrt(np.mean(np.square(circular_px)))),
                "mean_abs_radial_deviation_px": None if not radial_px else float(np.mean(radial_px)),
                "circular_endpoint_mae_mm": None if not circular_mm else float(np.mean(circular_mm)),
                "circular_endpoint_rmse_mm": None if not circular_mm else float(np.sqrt(np.mean(np.square(circular_mm)))),
            }
    if all(k in summary["methods"] for k in ("open_loop", "vision_corrected")):
        o = summary["methods"]["open_loop"]["mae_deg"]
        c = summary["methods"]["vision_corrected"]["mae_deg"]
        summary["mae_reduction_percent"] = None if o <= 1e-9 else float(100*(o-c)/o)
        op = summary["methods"]["open_loop"].get("circular_endpoint_mae_px")
        cp = summary["methods"]["vision_corrected"].get("circular_endpoint_mae_px")
        summary["circular_endpoint_mae_reduction_percent"] = (
            None if op is None or cp is None or op <= 1e-9 else float(100*(op-cp)/op)
        )

    summary["csv"] = os.path.basename(csv_path)
    summary["checkpoint"] = os.path.basename(checkpoint_path)
    summary["planned_trials"] = total_planned
    summary["completed_trials"] = len(completed_keys)
    summary["saved_at"] = datetime.now().isoformat(timespec="seconds")
    atomic_write_json(json_path, summary)
    write_checkpoint(complete=True)
    print("\nBenchmark summary:")
    for method, g in summary["methods"].items():
        print(f"  {method}: MAE={g['mae_deg']:.2f}°, RMSE={g['rmse_deg']:.2f}°, max={g['max_abs_error_deg']:.2f}°")
        if g.get("circular_endpoint_mae_px") is not None:
            print(
                f"    circular endpoint MAE={g['circular_endpoint_mae_px']:.2f}px, "
                f"radial |deviation|={g['mean_abs_radial_deviation_px']:.2f}px"
            )
        if g.get("circular_endpoint_mae_mm") is not None:
            print(f"    calibrated circular endpoint MAE={g['circular_endpoint_mae_mm']:.2f}mm")
    if summary.get("mae_reduction_percent") is not None:
        print(f"  Vision correction reduced MAE by {summary['mae_reduction_percent']:.1f}%")
    if summary.get("circular_endpoint_mae_reduction_percent") is not None:
        print(
            "  Vision correction reduced circular endpoint MAE by "
            f"{summary['circular_endpoint_mae_reduction_percent']:.1f}%"
        )
    print(f"Saved: {csv_path}")
    print(f"Saved: {json_path}")
    print("✓ Checkpoint marked complete; this run will not be offered for resume again.")
    return True


def fit_pwm_response_models():
    """Option 24: fit and test separate response models from a completed PWM CSV."""
    folder = os.path.join(BASE_DIR, "PWM results")
    files = []
    if os.path.isdir(folder):
        files = sorted(
            [os.path.join(folder, n) for n in os.listdir(folder)
             if n.lower().startswith("pwm_matrix_both_joints_") and n.lower().endswith(".csv")],
            key=lambda p: os.path.getmtime(p), reverse=True
        )
    if not files:
        print("✗ No PWM matrix CSV found.")
        return False
    print("\nPWM CSV files:")
    for i, fp in enumerate(files, 1):
        print(f"  {i}: {os.path.basename(fp)}")
    try:
        idx = int(input("Select file [1]: ").strip() or "1")
        csv_path = files[idx-1]
    except (ValueError, IndexError):
        print("✗ Invalid selection.")
        return False

    with open(csv_path, "r", newline="", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    valid = [r for r in rows if str(r.get("valid","")).strip().lower() in {"true","1","yes","y"}]
    if len(valid) < 20:
        print("✗ Too few valid rows.")
        return False

    groups = {}
    for r in valid:
        key = (r["motor"].strip().upper(), r["direction"].strip().upper())
        try:
            groups.setdefault(key, []).append({
                "pwm": float(r["pwm_percent"]),
                "duration": float(r["duration_ms"]),
                "y": float(r["joint_displacement_deg"]),
                "repeat": int(float(r["repeat"])),
            })
        except (ValueError, KeyError):
            continue

    summaries = {}
    prediction_rows = []
    for key, data in sorted(groups.items()):
        # Repeat 3 is held out as a deterministic test set; repeats 1–2 train.
        train = [d for d in data if d["repeat"] in (1,2)]
        test = [d for d in data if d["repeat"] == 3]
        if len(train) < 6 or len(test) < 3:
            continue

        def design(ds):
            return np.asarray([
                [1.0, d["pwm"], d["duration"], d["pwm"]*d["duration"],
                 d["pwm"]**2, d["duration"]**2]
                for d in ds
            ], dtype=float)

        Xtr = design(train)
        ytr = np.asarray([d["y"] for d in train], dtype=float)
        coef, *_ = np.linalg.lstsq(Xtr, ytr, rcond=None)
        Xte = design(test)
        yte = np.asarray([d["y"] for d in test], dtype=float)
        pred = Xte @ coef
        metrics = _regression_metrics(yte, pred)
        group_name = f"{key[0]}_{key[1]}"
        summaries[group_name] = {
            "motor": key[0], "direction": key[1],
            "model": "quadratic interaction: 1,pwm,duration,pwm*duration,pwm^2,duration^2",
            "coefficients": [float(c) for c in coef],
            "train_n": len(train), "test_n": len(test),
            "test_metrics": metrics,
        }
        for d, yp in zip(test, pred):
            prediction_rows.append({
                "group": group_name, "motor": key[0], "direction": key[1],
                "pwm_percent": d["pwm"], "duration_ms": d["duration"],
                "repeat": d["repeat"], "actual_displacement_deg": d["y"],
                "predicted_displacement_deg": float(yp),
                "residual_deg": float(d["y"]-yp),
            })

    if not summaries:
        print("✗ Could not fit models.")
        return False
    summary = {
        "experiment": "Direction-specific PWM response model train/test validation",
        "source_csv": os.path.basename(csv_path),
        "split": "repeats 1-2 training; repeat 3 testing",
        "groups": summaries,
        "saved_at": datetime.now().isoformat(timespec="seconds"),
    }
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    pred_path = os.path.join(REVIEWER_RESULTS_FOLDER, f"pwm_model_predictions_{stamp}.csv")
    json_path = os.path.join(REVIEWER_RESULTS_FOLDER, f"pwm_model_summary_{stamp}.json")
    with open(pred_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(prediction_rows[0].keys()))
        writer.writeheader()
        writer.writerows(prediction_rows)
    summary["predictions_csv"] = os.path.basename(pred_path)
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    print("\nDirection-specific model test results:")
    for name, g in summaries.items():
        m = g["test_metrics"]
        print(
            f"  {name}: n={m['n']}, MAE={m['mae']:.2f}°, "
            f"RMSE={m['rmse']:.2f}°, max={m['max_abs_error']:.2f}°, "
            f"R²={m['r2'] if m['r2'] is not None else 'NA'}"
        )
    print(f"Saved: {pred_path}")
    print(f"Saved: {json_path}")
    return True


def run_planar_led_camera_calibration():
    """Option 21: planar camera calibration using two fixed LEDs and one movable LED.

    Physical arrangement:
      C = fixed reference LED at physical (0, 0)
      B = fixed reference LED at physical (baseline_mm, 0)
      A = manually moved LED

    At each movable-LED location, the user enters the measured distances:
      d_CA = distance from fixed LED C to movable LED A
      d_BA = distance from fixed LED B to movable LED A

    The physical A coordinate is recovered by trilateration. Five repeated camera
    captures estimate centroid repeatability. Multiple non-collinear locations are
    then used to fit affine and planar-homography mappings from pixels to millimetres.
    This option does not overwrite the robot joint-angle calibration.
    """
    print("\n" + "=" * 76)
    print("OPTION 21 — TWO FIXED LEDs + ONE MOVABLE LED CAMERA-PLANE CALIBRATION")
    print("=" * 76)
    print("Fixed LEDs: C=(0,0), B=(D,0). Movable LED: A.")
    print("For each A position, manually measure CA and BA in millimetres.")
    print("Use several non-collinear positions distributed over the full working area.")
    print("Default design: 9 positions × 5 camera captures; last 3 are validation points.")
    print("This calibrates the 2D image plane; it does not identify shoulder or elbow.")

    try:
        baseline_mm = float(input("Measured fixed baseline C–B in mm: ").strip())
        n_positions = int(input("Number of movable-LED positions [9]: ").strip() or "9")
        repeats = int(input("Camera captures per position [5]: ").strip() or "5")
        n_validation = int(input("Independent validation positions [3]: ").strip() or "3")
    except ValueError:
        print("✗ Enter valid numeric values.")
        return False

    if baseline_mm <= 0:
        print("✗ Baseline must be positive.")
        return False
    if n_positions < 4:
        print("✗ At least 4 non-collinear positions are required.")
        return False
    if repeats < 3:
        print("✗ Use at least 3 camera captures per position; 5 is recommended.")
        return False
    n_validation = max(1, min(n_validation, n_positions - 3))
    n_calibration = n_positions - n_validation

    folder = os.path.join(BASE_DIR, "camera_plane_calibration")
    os.makedirs(folder, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(folder, f"planar_led_points_{stamp}.csv")
    json_path = os.path.join(folder, f"planar_led_calibration_{stamp}.json")

    rows = []
    point_summaries = []

    def trilaterate(d_c, d_b, side_sign):
        x = (d_c*d_c - d_b*d_b + baseline_mm*baseline_mm) / (2.0*baseline_mm)
        y_sq = d_c*d_c - x*x
        tolerance = max(1e-6, 1e-6*d_c*d_c)
        if y_sq < -tolerance:
            raise ValueError(
                "Distances are geometrically inconsistent: no real intersection "
                f"(computed y²={y_sq:.3f}). Recheck C–B, C–A and B–A."
            )
        y = math.sqrt(max(0.0, y_sq))
        return float(x), float(side_sign*y)

    print("\nPosition guidance:")
    print("  Distribute A across upper-left, upper-centre, upper-right, centre,")
    print("  lower-left, lower-centre and lower-right regions where practical.")
    print("  Keep C and B completely fixed throughout all positions.")
    print("  Use the same side of baseline C→B; enter + unless deliberately using the other side.")

    stop_all_motors()
    send_command("0")

    for pos in range(1, n_positions + 1):
        role = "CALIBRATION" if pos <= n_calibration else "VALIDATION"
        print("\n" + "-" * 68)
        print(f"Position {pos}/{n_positions} — {role}")
        print("Move only LED A. Do not move fixed LEDs B and C.")
        while True:
            try:
                d_c = float(input("  Measured distance C–A [mm]: ").strip())
                d_b = float(input("  Measured distance B–A [mm]: ").strip())
                side_text = input("  Side of directed baseline C→B, + or - [+]: ").strip() or "+"
                side_sign = -1.0 if side_text.startswith("-") else 1.0
                if d_c <= 0 or d_b <= 0:
                    raise ValueError("Distances must be positive.")
                x_mm, y_mm = trilaterate(d_c, d_b, side_sign)
                break
            except ValueError as exc:
                print(f"  ✗ {exc}")
                again = input("  Re-enter this position? [Y/n]: ").strip().lower() or "y"
                if again not in {"y", "yes"}:
                    print("Calibration cancelled; no transform saved.")
                    return False

        print(f"  Computed physical coordinate A=({x_mm:.2f}, {y_mm:.2f}) mm")
        input("  Place A at this measured position and press Enter to capture ... ")

        captures = []
        for rep in range(1, repeats + 1):
            stop_all_motors()
            base = capture_marker_centroid(MARKER_BASE)
            elbow = capture_marker_centroid(MARKER_ELBOW)
            wrist = capture_marker_centroid(MARKER_WRIST)
            if base is None or elbow is None or wrist is None:
                print(f"    capture {rep}/{repeats}: marker missing — rejected")
                rows.append({
                    "position": pos, "role": role, "repeat": rep, "valid": False,
                    "reason": "missing_marker", "baseline_mm": baseline_mm,
                    "distance_CA_mm": d_c, "distance_BA_mm": d_b,
                    "physical_x_mm": x_mm, "physical_y_mm": y_mm,
                    "C_u_px": "", "C_v_px": "", "B_u_px": "", "B_v_px": "",
                    "A_u_px": "", "A_v_px": "",
                })
                continue
            captures.append((base, elbow, wrist))
            rows.append({
                "position": pos, "role": role, "repeat": rep, "valid": True,
                "reason": "", "baseline_mm": baseline_mm,
                "distance_CA_mm": d_c, "distance_BA_mm": d_b,
                "physical_x_mm": x_mm, "physical_y_mm": y_mm,
                "C_u_px": base[0], "C_v_px": base[1],
                "B_u_px": elbow[0], "B_v_px": elbow[1],
                "A_u_px": wrist[0], "A_v_px": wrist[1],
            })
            print(
                f"    capture {rep}/{repeats}: "
                f"C=({base[0]:.1f},{base[1]:.1f}) "
                f"B=({elbow[0]:.1f},{elbow[1]:.1f}) "
                f"A=({wrist[0]:.1f},{wrist[1]:.1f})"
            )

        if len(captures) < 3:
            print(f"  ✗ Position {pos} has only {len(captures)} valid captures; repeat position.")
            return False

        c_arr = np.asarray([c[0] for c in captures], dtype=float)
        b_arr = np.asarray([c[1] for c in captures], dtype=float)
        a_arr = np.asarray([c[2] for c in captures], dtype=float)

        a_median = np.median(a_arr, axis=0)
        a_dist = np.hypot(a_arr[:, 0]-a_median[0], a_arr[:, 1]-a_median[1])
        a_mad = float(np.median(np.abs(a_dist - np.median(a_dist))))
        gate = max(2.0, 3.5*1.4826*a_mad)
        inlier_mask = a_dist <= gate
        if int(np.sum(inlier_mask)) < 3:
            inlier_mask[:] = True

        c_clean = c_arr[inlier_mask]
        b_clean = b_arr[inlier_mask]
        a_clean = a_arr[inlier_mask]
        c_mean = np.mean(c_clean, axis=0)
        b_mean = np.mean(b_clean, axis=0)
        a_mean = np.mean(a_clean, axis=0)

        point_summaries.append({
            "position": pos,
            "role": role,
            "physical_x_mm": x_mm,
            "physical_y_mm": y_mm,
            "pixel_u": float(a_mean[0]),
            "pixel_v": float(a_mean[1]),
            "A_sd_u_px": float(np.std(a_clean[:, 0], ddof=1)) if len(a_clean) > 1 else 0.0,
            "A_sd_v_px": float(np.std(a_clean[:, 1], ddof=1)) if len(a_clean) > 1 else 0.0,
            "C_u_px": float(c_mean[0]), "C_v_px": float(c_mean[1]),
            "B_u_px": float(b_mean[0]), "B_v_px": float(b_mean[1]),
            "fixed_baseline_px": float(np.hypot(*(b_mean-c_mean))),
            "accepted_repeats": int(np.sum(inlier_mask)),
            "requested_repeats": repeats,
        })
        print(
            f"  ✓ Position mean A=({a_mean[0]:.2f},{a_mean[1]:.2f}) px; "
            f"SDu={point_summaries[-1]['A_sd_u_px']:.2f}px, "
            f"SDv={point_summaries[-1]['A_sd_v_px']:.2f}px; "
            f"accepted={int(np.sum(inlier_mask))}/{repeats}"
        )

    # Save raw rows first.
    fieldnames = [
        "position", "role", "repeat", "valid", "reason", "baseline_mm",
        "distance_CA_mm", "distance_BA_mm", "physical_x_mm", "physical_y_mm",
        "C_u_px", "C_v_px", "B_u_px", "B_v_px", "A_u_px", "A_v_px",
    ]
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    pixels = np.asarray([[p["pixel_u"], p["pixel_v"]] for p in point_summaries], dtype=float)
    physical = np.asarray([[p["physical_x_mm"], p["physical_y_mm"]] for p in point_summaries], dtype=float)
    cal_px = pixels[:n_calibration]
    cal_xy = physical[:n_calibration]
    val_px = pixels[n_calibration:]
    val_xy = physical[n_calibration:]

    # Check 2-D spread/rank.
    centred = cal_xy - np.mean(cal_xy, axis=0)
    if np.linalg.matrix_rank(centred) < 2:
        print("✗ Calibration positions are collinear. Use points distributed in both X and Y.")
        return False

    def fit_affine(px, xy):
        design = np.column_stack([px[:, 0], px[:, 1], np.ones(len(px))])
        coeff, _, _, _ = np.linalg.lstsq(design, xy, rcond=None)
        # coeff shape 3x2: [u,v,1] @ coeff -> [X,Y]
        return coeff

    def apply_affine(coeff, px):
        design = np.column_stack([px[:, 0], px[:, 1], np.ones(len(px))])
        return design @ coeff

    affine = fit_affine(cal_px, cal_xy)
    pred_cal_aff = apply_affine(affine, cal_px)
    pred_val_aff = apply_affine(affine, val_px)

    H, hmask = cv2.findHomography(cal_px.astype(np.float64), cal_xy.astype(np.float64), method=0)
    if H is None:
        print("✗ Homography fit failed. Ensure at least four well-spread non-collinear positions.")
        return False

    def apply_homography(Hm, px):
        homo = np.column_stack([px, np.ones(len(px))])
        out = (Hm @ homo.T).T
        return out[:, :2] / out[:, 2:3]

    pred_cal_h = apply_homography(H, cal_px)
    pred_val_h = apply_homography(H, val_px)

    def metrics(pred, truth):
        delta = pred - truth
        radial = np.hypot(delta[:, 0], delta[:, 1])
        return {
            "n": int(len(truth)),
            "rmse_x_mm": float(np.sqrt(np.mean(delta[:, 0]**2))),
            "rmse_y_mm": float(np.sqrt(np.mean(delta[:, 1]**2))),
            "rmse_euclidean_mm": float(np.sqrt(np.mean(radial**2))),
            "mae_euclidean_mm": float(np.mean(radial)),
            "max_error_mm": float(np.max(radial)),
            "errors_mm": radial.tolist(),
        }

    affine_cal_metrics = metrics(pred_cal_aff, cal_xy)
    affine_val_metrics = metrics(pred_val_aff, val_xy)
    homography_cal_metrics = metrics(pred_cal_h, cal_xy)
    homography_val_metrics = metrics(pred_val_h, val_xy)

    fixed_c = np.asarray([[p["C_u_px"], p["C_v_px"]] for p in point_summaries], dtype=float)
    fixed_b = np.asarray([[p["B_u_px"], p["B_v_px"]] for p in point_summaries], dtype=float)
    baseline_px_values = np.asarray([p["fixed_baseline_px"] for p in point_summaries], dtype=float)
    fixed_stability = {
        "C_sd_u_px": float(np.std(fixed_c[:, 0], ddof=1)),
        "C_sd_v_px": float(np.std(fixed_c[:, 1], ddof=1)),
        "B_sd_u_px": float(np.std(fixed_b[:, 0], ddof=1)),
        "B_sd_v_px": float(np.std(fixed_b[:, 1], ddof=1)),
        "baseline_px_mean": float(np.mean(baseline_px_values)),
        "baseline_px_sd": float(np.std(baseline_px_values, ddof=1)),
        "baseline_px_cv_percent": float(
            100.0*np.std(baseline_px_values, ddof=1)/max(np.mean(baseline_px_values), 1e-9)
        ),
    }

    # Fit final transforms using all points after independent validation has been reported.
    affine_all = fit_affine(pixels, physical)
    H_all, _ = cv2.findHomography(pixels.astype(np.float64), physical.astype(np.float64), method=0)

    report = {
        "title": "Two fixed LEDs plus one movable LED planar camera calibration",
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "marker_roles": {
            "C": "fixed physical origin (0,0)",
            "B": "fixed point on +X baseline",
            "A": "manually moved calibration point",
        },
        "units": "millimetres",
        "baseline_mm": baseline_mm,
        "positions_total": n_positions,
        "positions_for_fit": n_calibration,
        "positions_for_independent_validation": n_validation,
        "captures_per_position": repeats,
        "trilateration_formula": {
            "x": "(CA^2 - BA^2 + CB^2)/(2*CB)",
            "y": "side*sqrt(CA^2 - x^2)",
        },
        "point_summaries": point_summaries,
        "fixed_LED_stability": fixed_stability,
        "affine_calibration_only": {
            "matrix_coeff_for_[u,v,1]_to_[X,Y]": affine.tolist(),
            "fit_metrics": affine_cal_metrics,
            "validation_metrics": affine_val_metrics,
        },
        "homography_calibration_only": {
            "H_pixel_to_mm": H.tolist(),
            "fit_metrics": homography_cal_metrics,
            "validation_metrics": homography_val_metrics,
        },
        "final_transform_fitted_to_all_points": {
            "affine_coeff": affine_all.tolist(),
            "homography_H": None if H_all is None else H_all.tolist(),
        },
        "raw_csv": os.path.basename(csv_path),
        "note": (
            "Independent validation metrics use the last requested positions, which "
            "were not used to fit the reported calibration-only transforms. This "
            "option does not overwrite vision_3led_reference_calibration.json."
        ),
    }

    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    with open(CAMERA_PLANE_CALIBRATION_FILE, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)

    print("\n" + "=" * 76)
    print("OPTION 21 CALIBRATION SUMMARY")
    print("=" * 76)
    print(
        f"Fixed baseline stability: mean={fixed_stability['baseline_px_mean']:.2f}px, "
        f"SD={fixed_stability['baseline_px_sd']:.2f}px, "
        f"CV={fixed_stability['baseline_px_cv_percent']:.2f}%"
    )
    print("\nAffine independent validation:")
    print(
        f"  RMSE X={affine_val_metrics['rmse_x_mm']:.2f} mm, "
        f"RMSE Y={affine_val_metrics['rmse_y_mm']:.2f} mm, "
        f"2D RMSE={affine_val_metrics['rmse_euclidean_mm']:.2f} mm, "
        f"max={affine_val_metrics['max_error_mm']:.2f} mm"
    )
    print("Homography independent validation:")
    print(
        f"  RMSE X={homography_val_metrics['rmse_x_mm']:.2f} mm, "
        f"RMSE Y={homography_val_metrics['rmse_y_mm']:.2f} mm, "
        f"2D RMSE={homography_val_metrics['rmse_euclidean_mm']:.2f} mm, "
        f"max={homography_val_metrics['max_error_mm']:.2f} mm"
    )
    better = (
        "homography" if homography_val_metrics["rmse_euclidean_mm"]
        < affine_val_metrics["rmse_euclidean_mm"] else "affine"
    )
    print(f"  Lower independent-validation 2D RMSE: {better}")
    print(f"\n✓ Raw repeated measurements: {csv_path}")
    print(f"✓ Detailed report: {json_path}")
    print(f"✓ Latest calibration copy: {CAMERA_PLANE_CALIBRATION_FILE}")
    print("Important: do not move the camera or the two fixed LEDs after calibration.")
    return True

def initialize():
    global arduino, cap
    print("=" * 64)
    print("THREE-LED, SINGLE-CAMERA CLOSED-LOOP CONTROLLER")
    print("C=base, A=wrist, B=elbow | robust TDM + pulse + continuous hold test")
    print("=" * 64)

    ports = list(list_ports.comports())
    print("Available serial ports:")
    for port in ports:
        print(f"  {port.device}: {port.description}")
    try:
        arduino = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.2)
    except serial.SerialException as exc:
        print(f"✗ Cannot open {SERIAL_PORT}: {exc}")
        print("Close Arduino Serial Monitor, find the ESP32 COM port, then change SERIAL_PORT.")
        raise SystemExit(1)
    time.sleep(2.0)

    cap = cv2.VideoCapture(CAMERA_ID)
    if not cap.isOpened():
        arduino.close()
        raise RuntimeError("Could not open camera")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
    load_calibration()
    load_arm_limits()
    if not CALIBRATION.get("calibrated", False):
        print("⚠️ Calibration file not found or not calibrated. Run option 1 to calibrate the reference pose.")
    if not ARM_LIMITS.get("active"):
        print("⚠️ Arm limit map not found. Run option 0 before calibration for safe operating envelope.")
    else:
        print(arm_limits_summary_line())
    print("⚠️ NOTE: the vision model is 2D and assumes the camera optical axis is roughly perpendicular to the arm motion plane.")
    print("✓ Serial and camera ready")
print("\nDEBUG PROGRAM FILE:")
print(os.path.abspath(__file__))

print("\nDEBUG OPTION 9 FUNCTION:")
print(inspect.signature(validate_marker_geometry))
print("Defined at line:", inspect.getsourcelines(validate_marker_geometry)[1])
print(inspect.getsource(validate_marker_geometry))





def run_pwm_pulse_matrix_experiment():
    """Option 19: resumable 108-trial PWM matrix for both joints.

    The experiment may be stopped by Q, Ctrl+C, PC restart or power failure.
    On the next run, select the previous CSV. The program reads all VALID saved
    trials, restores the original reference pose from their start-error fields,
    and continues from the first missing planned trial. At the end of each pass,\n    it audits all 108 planned keys and can immediately retry only invalid or\n    missing trials without restarting the program.

    Manual return-to-reference remains mandatory. No automatic repositioning
    controller is used, so each measured displacement belongs only to the
    scheduled PWM pulse.
    """
    if not CALIBRATION.get("calibrated", False):
        print("✗ Calibrate first (option 1).")
        return False

    pwm_values = [40, 55, 70]
    duration_values = [40, 85, 130]
    joints = ["A", "B"]
    direction_order = ["R", "F"]
    repeats = 3

    joint_names = {"A": "shoulder", "B": "elbow"}
    direction_labels = {
        ("A", "R"): "reverse",
        ("A", "F"): "forward",
        ("B", "R"): "PRB / EU",
        ("B", "F"): "PFB / ED",
    }

    fields = [
        "timestamp", "trial_index", "condition_index", "joint", "motor",
        "direction", "direction_label", "pwm_percent", "duration_ms",
        "repeat", "command", "valid", "reason",
        "shoulder_before_deg", "elbow_before_deg",
        "shoulder_after_deg", "elbow_after_deg",
        "joint_before_deg", "joint_after_deg", "joint_displacement_deg",
        "cross_joint_displacement_deg", "pulse_average_velocity_deg_s",
        "upper_before_px", "fore_before_px", "upper_after_px", "fore_after_px",
        "start_shoulder_error_deg", "start_elbow_error_deg",
    ]

    # Fixed planned order. Each tuple uniquely identifies one required trial.
    plan = []
    condition_index = 0
    for joint in joints:
        for direction in direction_order:
            for pwm in pwm_values:
                for duration_ms in duration_values:
                    condition_index += 1
                    for rep in range(1, repeats + 1):
                        plan.append({
                            "joint": joint,
                            "joint_name": joint_names[joint],
                            "direction": direction,
                            "direction_label": direction_labels[(joint, direction)],
                            "pwm": pwm,
                            "duration_ms": duration_ms,
                            "repeat": rep,
                            "condition_index": condition_index,
                            "command": f"P{direction}{joint}{pwm},{duration_ms}",
                        })

    total = len(plan)
    pwm_results_folder = os.path.join(BASE_DIR, "PWM results")
    os.makedirs(pwm_results_folder, exist_ok=True)

    print("\nRESUMABLE PWM–PULSE-DURATION PAPER EXPERIMENT")
    print("  3 PWM × 3 duration × 2 directions × 3 repeats × 2 joints = 108 valid trials")
    print(f"  Results folder: {pwm_results_folder}")
    print("  Manual return-to-reference remains compulsory.")
    print("  Existing valid rows are never repeated.")

    existing_files = sorted(
        [
            os.path.join(pwm_results_folder, name)
            for name in os.listdir(pwm_results_folder)
            if name.lower().startswith("pwm_matrix_both_joints_")
            and name.lower().endswith(".csv")
        ],
        key=lambda p: os.path.getmtime(p),
        reverse=True,
    )

    resume = False
    csv_path = None
    json_path = None
    existing_rows = []
    completed_keys = set()
    max_trial_index = 0

    if existing_files:
        print("\nExisting PWM result files:")
        for idx, path in enumerate(existing_files, start=1):
            print(f"  {idx}: {os.path.basename(path)}")
        print("  0: Start a completely new 108-trial experiment")
        raw_choice = input("Resume file number [1]: ").strip() or "1"
        try:
            choice_num = int(raw_choice)
        except ValueError:
            print("✗ Invalid selection.")
            return False

        if choice_num == 0:
            resume = False
        elif 1 <= choice_num <= len(existing_files):
            resume = True
            csv_path = existing_files[choice_num - 1]
        else:
            print("✗ Invalid selection.")
            return False

    if resume:
        try:
            with open(csv_path, "r", newline="", encoding="utf-8-sig") as rf:
                reader = csv.DictReader(rf)
                if not reader.fieldnames:
                    raise ValueError("CSV has no header")
                missing_fields = [name for name in fields if name not in reader.fieldnames]
                if missing_fields:
                    raise ValueError(
                        "CSV format does not match this program. Missing: "
                        + ", ".join(missing_fields)
                    )
                existing_rows = list(reader)
        except (OSError, ValueError, csv.Error) as exc:
            print(f"✗ Could not resume CSV: {exc}")
            return False

        def is_true(value):
            return str(value).strip().lower() in {"true", "1", "yes", "y"}

        def row_key(row):
            try:
                motor = str(row.get("motor", "")).strip().upper()
                direction = str(row.get("direction", "")).strip().upper()
                pwm = int(float(row.get("pwm_percent", "")))
                duration = int(float(row.get("duration_ms", "")))
                repeat = int(float(row.get("repeat", "")))
                return motor, direction, pwm, duration, repeat
            except (TypeError, ValueError):
                return None

        for row in existing_rows:
            try:
                max_trial_index = max(
                    max_trial_index, int(float(row.get("trial_index", 0) or 0))
                )
            except (TypeError, ValueError):
                pass
            key = row_key(row)
            if key is not None and is_true(row.get("valid", "")):
                completed_keys.add(key)

        # Reconstruct the ORIGINAL angular reference:
        # start_error = before_angle - reference_angle.
        ref_s_samples = []
        ref_e_samples = []
        ref_u_samples = []
        ref_f_samples = []
        for row in existing_rows:
            try:
                sb = float(row["shoulder_before_deg"])
                eb = float(row["elbow_before_deg"])
                ds = float(row["start_shoulder_error_deg"])
                de = float(row["start_elbow_error_deg"])
                ref_s_samples.append(sb - ds)
                ref_e_samples.append(eb - de)
                ref_u_samples.append(float(row["upper_before_px"]))
                ref_f_samples.append(float(row["fore_before_px"]))
            except (KeyError, TypeError, ValueError):
                continue

        if not ref_s_samples or not ref_e_samples:
            print("✗ Existing CSV does not contain enough information to restore the reference.")
            return False

        ref_s = float(np.median(ref_s_samples))
        ref_e = float(np.median(ref_e_samples))
        ref_u = float(np.median(ref_u_samples))
        ref_f = float(np.median(ref_f_samples))
        json_path = os.path.splitext(csv_path)[0] + ".json"

        print("\n✓ RESUME MODE")
        print(f"  CSV: {csv_path}")
        print(f"  Valid completed trials: {len(completed_keys)}/{total}")
        print(f"  Restored fixed reference: S={ref_s:+.2f}°, E={ref_e:+.2f}°")
        print(f"  Restored reference geometry: upper={ref_u:.1f}px, fore={ref_f:.1f}px")
        print("  Bring the arm back to this SAME reference before continuing.")
    else:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(
            pwm_results_folder, f"pwm_matrix_both_joints_{stamp}.csv"
        )
        json_path = os.path.join(
            pwm_results_folder, f"pwm_matrix_both_joints_{stamp}.json"
        )

        stop_all_motors()
        time.sleep(0.5)
        input("Set the fixed midpoint/reference pose, then press Enter to capture it ... ")
        ref_s, ref_e, ref_diag = capture_tdm_cycle()
        if ref_s is None:
            print("✗ Could not capture the matrix reference pose.")
            return False
        ref_u = float(ref_diag["upper_length_px"])
        ref_f = float(ref_diag["fore_length_px"])
        print(
            f"✓ Matrix reference: shoulder={ref_s:+.2f}°, elbow={ref_e:+.2f}°, "
            f"upper={ref_u:.1f}px, fore={ref_f:.1f}px"
        )

        with open(csv_path, "w", newline="", encoding="utf-8") as wf:
            writer = csv.DictWriter(wf, fieldnames=fields)
            writer.writeheader()
            wf.flush()

    start_tol_deg = 1.5

    geometry_before_tol_rel = 0.05   # 5% before pulse
    geometry_after_tol_rel = 0.15    # 15% after pulse

    settle_s = max(0.5, float(SETTLE_AFTER_PULSE))
    
    aborted = False

    def planned_key(item):
        return (
            item["joint"], item["direction"], item["pwm"],
            item["duration_ms"], item["repeat"],
        )

    def write_checkpoint():
        """Update summary after every completed pulse, including interruptions."""
        valid_count = len(completed_keys)
        valid_by_joint = {
            "shoulder": sum(1 for key in completed_keys if key[0] == "A"),
            "elbow": sum(1 for key in completed_keys if key[0] == "B"),
        }
        next_item = next(
            (item for item in plan if planned_key(item) not in completed_keys),
            None,
        )
        summary = {
            "experiment": "Resumable reduced balanced PWM pulse-duration matrix",
            "design": "3 PWM x 3 duration x 2 directions x 3 repeats x 2 joints",
            "planned_trials": total,
            "valid_completed_trials": valid_count,
            "remaining_trials": total - valid_count,
            "valid_trials_by_joint": valid_by_joint,
            "complete": valid_count == total,
            "aborted_or_interrupted": bool(aborted),
            "manual_reference_return": True,
            "reference_pose": {
                "shoulder_deg": ref_s,
                "elbow_deg": ref_e,
                "upper_px": ref_u,
                "forearm_px": ref_f,
            },
            "start_pose_tolerance_deg": start_tol_deg,
            "geometry_before_tolerance_relative": geometry_before_tol_rel,
            "geometry_after_tolerance_relative": geometry_after_tol_rel,
            "csv": os.path.basename(csv_path),
            "next_required_trial": None if next_item is None else {
                "progress_number": valid_count + 1,
                "joint": next_item["joint_name"],
                "motor": next_item["joint"],
                "direction": next_item["direction"],
                "pwm_percent": next_item["pwm"],
                "duration_ms": next_item["duration_ms"],
                "repeat": next_item["repeat"],
                "command": next_item["command"],
            },
            "updated_at": datetime.now().isoformat(timespec="seconds"),
        }
        temp_path = json_path + ".tmp"
        with open(temp_path, "w", encoding="utf-8") as jf:
            json.dump(summary, jf, indent=2)
        os.replace(temp_path, json_path)

    write_checkpoint()

    file_mode = "a"
    try:
        with open(csv_path, file_mode, newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields)

            retry_pass = 0
            while True:
                retry_pass += 1
                missing_at_pass_start = [
                    item for item in plan
                    if planned_key(item) not in completed_keys
                ]
                if not missing_at_pass_start:
                    break

                if retry_pass > 1:
                    print("\n" + "=" * 64)
                    print(f"RETRY PASS {retry_pass}: {len(missing_at_pass_start)} valid trials still missing")
                    print("=" * 64)

                for item in plan:
                    key = planned_key(item)
                    if key in completed_keys:
                        continue

                    joint = item["joint"]
                    joint_name = item["joint_name"]
                    direction = item["direction"]
                    pwm = item["pwm"]
                    duration_ms = item["duration_ms"]
                    rep = item["repeat"]
                    command = item["command"]
                    condition_idx = item["condition_index"]

                    while True:
                        progress_number = len(completed_keys) + 1
                        print(
                            f"\n[{progress_number}/{total}] {joint_name} "
                            f"{item['direction_label']}: PWM={pwm}%, "
                            f"duration={duration_ms} ms, repeat={rep}/{repeats}"
                        )
                        action = input(
                            "Return to reference pose; Enter=measure/fire, "
                            "M=motor panel, L=live reference view, "
                            "C=show progress, Q=save/quit: "
                        ).strip().upper()

                        if action == "Q":
                            aborted = True
                            raise KeyboardInterrupt
                        if action == "C":
                            print(
                                f"  Completed={len(completed_keys)}/{total}; "
                                f"remaining={total-len(completed_keys)}"
                            )
                            print(
                                f"  Fixed reference: S={ref_s:+.2f}°, "
                                f"E={ref_e:+.2f}°"
                            )
                            continue
                        if action == "M":
                            motor_jog_panel(
                                default_speed=pwm,
                                default_duration_ms=duration_ms,
                            )
                            continue
                        if action == "L":
                            # Convert calibrated fixed reference to raw targets for the
                            # midpoint coaching display used by live_view().
                            target_s_raw = calibrated_to_raw_angle("A", ref_s)
                            target_e_raw = calibrated_to_raw_angle("B", ref_e)
                            live_view(
                                target_shoulder_raw=target_s_raw,
                                target_elbow_raw=target_e_raw,
                                window_title=(
                                    f"PWM resume — return to fixed reference "
                                    f"S={ref_s:.2f}, E={ref_e:.2f}"
                                ),
                            )
                            continue
                        if action not in {"", "ENTER"}:
                            print("  Use Enter, M, L, C, or Q.")
                            continue

                        stop_all_motors()
                        time.sleep(0.5)
                        sb, eb, db = capture_tdm_cycle()
                        if sb is None:
                            print("✗ Before measurement failed. Retry this SAME trial.")
                            continue

                        ds0 = wrap_deg(float(sb) - ref_s)
                        de0 = wrap_deg(float(eb) - ref_e)
                        ub = float(db["upper_length_px"])
                        fb = float(db["fore_length_px"])

                        geom_before = (
                            abs(ub - ref_u) / max(ref_u, 1.0) <= geometry_before_tol_rel
                            and abs(fb - ref_f) / max(ref_f, 1.0) <= geometry_before_tol_rel
                        )
                        pose_before = (
                            abs(ds0) <= start_tol_deg
                            and abs(de0) <= start_tol_deg
                        )

                        if not geom_before or not pose_before:
                            reasons = []
                            if not pose_before:
                                reasons.append(
                                    f"pose error dS={ds0:+.2f}°, dE={de0:+.2f}° "
                                    f"(limit ±{start_tol_deg:.1f}°)"
                                )
                            if not geom_before:
                                du = 100.0 * abs(ub - ref_u) / max(ref_u, 1.0)
                                df = 100.0 * abs(fb - ref_f) / max(ref_f, 1.0)
                                reasons.append(
                                    f"geometry upper={du:.1f}%, fore={df:.1f}% "
                                    f"(limit {100*geometry_before_tol_rel:.1f}%)"
                                )
                            print("✗ Trial not fired: " + "; ".join(reasons))
                            print("  Use M or L and retry this SAME planned trial.")
                            continue

                        max_trial_index += 1
                        row = {name: "" for name in fields}
                        row.update({
                            "timestamp": datetime.now().isoformat(timespec="seconds"),
                            "trial_index": max_trial_index,
                            "condition_index": condition_idx,
                            "joint": joint_name,
                            "motor": joint,
                            "direction": direction,
                            "direction_label": item["direction_label"],
                            "pwm_percent": pwm,
                            "duration_ms": duration_ms,
                            "repeat": rep,
                            "command": command,
                            "valid": False,
                            "shoulder_before_deg": sb,
                            "elbow_before_deg": eb,
                            "upper_before_px": ub,
                            "fore_before_px": fb,
                            "start_shoulder_error_deg": ds0,
                            "start_elbow_error_deg": de0,
                        })
                        break

                    print(
                        f"  before: S={sb:+.2f}°, E={eb:+.2f}°; sending {command}"
                    )
                    send_command(command)
                    time.sleep(duration_ms / 1000.0 + settle_s)
                    stop_all_motors()
                    time.sleep(0.15)

                    sa, ea, da = capture_tdm_cycle()
                    if sa is None:
                        row["reason"] = "after_acquisition_failed"
                        writer.writerow(row)
                        f.flush()
                        os.fsync(f.fileno())
                        print(
                            "✗ After measurement failed. Invalid row saved; this "
                            "planned condition will be repeated on the next run."
                        )
                        write_checkpoint()
                        continue

                    ua = float(da["upper_length_px"])
                    fa = float(da["fore_length_px"])
                    geom_after = (
                        abs(ua - ref_u) / max(ref_u, 1.0) <= geometry_after_tol_rel
                        and abs(fa - ref_f) / max(ref_f, 1.0) <= geometry_after_tol_rel
                    )

                    joint_before = float(sb if joint == "A" else eb)
                    joint_after = float(sa if joint == "A" else ea)
                    cross_before = float(eb if joint == "A" else sb)
                    cross_after = float(ea if joint == "A" else sa)
                    delta = wrap_deg(joint_after - joint_before)
                    cross_delta = wrap_deg(cross_after - cross_before)

                    row.update({
                        "shoulder_after_deg": sa,
                        "elbow_after_deg": ea,
                        "joint_before_deg": joint_before,
                        "joint_after_deg": joint_after,
                        "joint_displacement_deg": delta,
                        "cross_joint_displacement_deg": cross_delta,
                        "pulse_average_velocity_deg_s": (
                            delta / (duration_ms / 1000.0)
                        ),
                        "upper_after_px": ua,
                        "fore_after_px": fa,
                        "valid": bool(geom_after),
                        "reason": "" if geom_after else "after_geometry_outside_15pct",
                    })
                    writer.writerow(row)
                    f.flush()
                    os.fsync(f.fileno())

                    if geom_after:
                        completed_keys.add(key)
                        mark = "✓"
                    else:
                        mark = "✗"

                    write_checkpoint()
                    print(
                        f"{mark} after: S={sa:+.2f}°, E={ea:+.2f}°, "
                        f"Δjoint={delta:+.2f}°, cross Δ={cross_delta:+.2f}°; "
                        "CSV and resume checkpoint saved"
                    )


                missing_items = [
                    item for item in plan
                    if planned_key(item) not in completed_keys
                ]
                if not missing_items:
                    print("\n✓ All planned conditions now have valid results.")
                    break

                print("\n" + "=" * 64)
                print("END-OF-PASS VALIDITY AUDIT")
                print("=" * 64)
                print(
                    f"  Valid completed={len(completed_keys)}/{total}; "
                    f"missing valid trials={len(missing_items)}"
                )
                missing_shoulder = sum(1 for item in missing_items if item["joint"] == "A")
                missing_elbow = sum(1 for item in missing_items if item["joint"] == "B")
                print(
                    f"  Missing shoulder={missing_shoulder}; "
                    f"missing elbow={missing_elbow}"
                )
                for number, item in enumerate(missing_items, start=1):
                    print(
                        f"  {number:02d}. {item['joint_name']} "
                        f"{item['direction_label']} | {item['command']} | "
                        f"repeat {item['repeat']}/{repeats}"
                    )

                retry_now = input(
                    "Retry all missing/invalid trials now, without restarting "
                    "the program? [Y/n]: "
                ).strip().lower()
                if retry_now in {"n", "no"}:
                    print(
                        "  Remaining trials are checkpointed. Select option 19 "
                        "later and choose this same CSV."
                    )
                    break

                print(
                    "\nStarting another pass containing ONLY the missing valid "
                    "conditions. Completed trials will remain skipped."
                )

    except KeyboardInterrupt:
        print("\nPWM matrix paused safely. Existing CSV data are preserved.")
    finally:
        try:
            stop_all_motors()
        except Exception:
            pass
        write_checkpoint()

    valid_count = len(completed_keys)
    print(f"\n✓ PWM results folder: {pwm_results_folder}")
    print(f"✓ Resumable CSV: {csv_path}")
    print(f"✓ Checkpoint JSON: {json_path}")
    print(f"  completed={valid_count}/{total}; remaining={total-valid_count}")
    if valid_count < total:
        print("  Restart the program → option 19 → choose this CSV to continue.")
    else:
        print("✓ All 108 valid trials are complete.")
    return valid_count == total

def main():
    initialize()
    try:
        while True:
            print("\n0  Fast arm limit map (before calibration)")
            print("1  Calibrate mid-point reference (live view + motor panel)")
            print("1m Capture min/max shoulder+elbow pictures → 'mid point' folder")
            print("2  Closed-loop shoulder move (motor A)")
            print("3  Closed-loop elbow move (motor B)")
            print("4  Open-loop error experiment")
            print("5  Single three-marker measurement")
            print("6  Live camera / LED test")
            print("7  Motor jog panel (SF/SR/EU/ED) + text commands")
            print("8  Set home position")
            print("9  Validate marker geometry")
            print("10 Vision-supervised hold mode")
            print("11 Static repeatability test (arm must remain still)")
            print("12 Continuous holding-torque test (H cmd; logs CSV for paper)")
            print("13 Exit")
            print("14 Calibration history & repeatability")
            print("15 Two-pose affine calibration")
            print("16 Auto-calibrated feedback control PoC (elbow)")
            print("17 Gravity-compensated elbow up/down test (manual seed pulses)")
            print("18 Export/load final PoC parameters (paper)")
            print("19 Resumable PWM matrix — audit/retry missing trials")
            print("21 Planar camera calibration — 2 fixed LEDs + 1 movable LED")
            print("22 Cross-joint coupling — free vs holding torque")
            print("23 10-degree circular Open-loop vs Vision benchmark")
            print("24 Fit/test direction-specific PWM response models")
            print("25 Selected PWM condition — 10-repeat validation")
            choice = input("Select: ").strip()

            if choice == "0":
                fast_arm_limit_map()
            elif choice == "1":
                if not ARM_LIMITS.get("active"):
                    print("⚠️ Recommend option 0 first to map arm limits / mid-point.")
                if load_midpoint_targets() is None:
                    want_caps = (input(
                        "No mid-point yet. Capture min/max pictures first? [Y/n]: "
                    ).strip().lower() or "y")
                    if want_caps in {"y", "yes"}:
                        capture_midpoint_limit_pictures()
                calibrate_three_marker_reference()
            elif choice in {"1m", "1M"}:
                capture_midpoint_limit_pictures()
            elif choice == "2":
                try:
                    target = float(input("Target shoulder angle (deg): "))
                    target, _ = clamp_motor_angle("A", target)
                    move_to_angle("A", target)
                except ValueError:
                    print("Enter a valid number.")
            elif choice == "3":
                try:
                    target = float(input("Target elbow angle (deg): "))
                    target, _ = clamp_motor_angle("B", target)
                    move_to_angle("B", target)
                except ValueError:
                    print("Enter a valid number.")
            elif choice == "4":
                results = run_open_loop_error_experiment()
                save_results(results)
                print_summary(results)
            elif choice == "5":
                shoulder, elbow_angle, diag = capture_tdm_cycle()
                if shoulder is None or elbow_angle is None:
                    print("✗ Measurement failed; no valid three-marker cycle was captured.")
                    print(f"  diagnostics={diag}")
                elif diag.get("calibrated", False):
                    print(f"Shoulder={shoulder:.4f}°, Elbow={elbow_angle:.4f}°, markers={diag}")
                else:
                    print("Calibration is not active. Reporting raw image-plane angles:")
                    print(f"  raw shoulder={diag.get('shoulder_raw_deg', float('nan')):.4f}°, "
                          f"raw elbow={diag.get('elbow_raw_deg', float('nan')):.4f}°")
                    print(f"  markers={diag}")
                if home is not None and shoulder is not None:
                    print(f"Δ shoulder={wrap_deg(shoulder-home['shoulder']):+.2f}°, "
                          f"Δ elbow={wrap_deg(elbow_angle-home['elbow']):+.2f}°")
            elif choice == "6":
                live_view()
            elif choice == "7":
                motor_jog_panel()
            elif choice == "8":
                set_home_position()
            elif choice == "9":
                validate_marker_geometry()
            elif choice == "10":
                if not CALIBRATION.get("calibrated", False):
                    print("✗ Calibrate first.")
                    continue
                try:
                    shoulder_now, elbow_now, _ = capture_tdm_cycle()
                    if shoulder_now is None:
                        print("✗ Cannot see all three markers.")
                        continue
                    shoulder_target = float(input(f"Hold shoulder target [{shoulder_now:.2f}]: ").strip() or shoulder_now)
                    elbow_target = float(input(f"Hold elbow target [{elbow_now:.2f}]: ").strip() or elbow_now)
                    seconds = float(input("Hold duration in seconds [10]: ").strip() or "10")
                    targets = clamp_pose_targets({"A": shoulder_target, "B": elbow_target})
                    hold_target_pose(targets, seconds)
                except ValueError:
                    print("Enter valid numeric targets and duration.")
            elif choice == "11":
                raw = input("Number of measurements [10]: ").strip()
                try:
                    static_repeatability_test(int(raw) if raw else 10)
                except ValueError:
                    print("Enter a whole number.")
            elif choice == "12":
                continuous_holding_torque_test()
            elif choice == "13":
                break
            elif choice == "14":
                show_calibration_history()
            elif choice == "15":
                calibrate_two_pose_affine()
            elif choice == "16":
                run_autocal_feedback_poc()
            elif choice == "17":
                run_gravity_compensated_oscillation_test()
            elif choice == "18":
                export_or_load_final_poc_parameters()
            elif choice == "19":
                run_pwm_pulse_matrix_experiment()
            elif choice == "21":
                run_planar_led_camera_calibration()
            elif choice == "22":
                cross_joint_coupling_validation()
            elif choice == "23":
                elbow_open_loop_vs_feedback_benchmark()
            elif choice == "24":
                fit_pwm_response_models()
            elif choice == "25":
                selected_condition_repeatability_test()
            else:
                print("Invalid selection.")
    finally:
        try:
            stop_all_motors()
            send_command("0")
        except Exception:
            pass
        if arduino is not None:
            arduino.close()
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()
        print("Stopped safely.")


if __name__ == "__main__":
    main()
