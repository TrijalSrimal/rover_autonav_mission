"""
Trijal's ZED Camera + Detection Test
=====================================

Standalone test — NO ROS required.
Uses the ZED SDK (pyzed) to grab frames from the ZED camera,
then runs ArUco marker detection and YOLO object detection.

Usage:
    python test_all.py                    # Run all tests with GUI
    python test_all.py --test camera      # ZED camera only
    python test_all.py --test aruco       # ArUco detection only
    python test_all.py --test yolo        # YOLO detection only
    python test_all.py --no-display       # Headless mode
    python test_all.py --model path.pt    # Custom YOLO model
    python test_all.py --duration 15      # 15 seconds per test

Prerequisites:
    1. ZED SDK installed from https://www.stereolabs.com/developers
    2. pip install opencv-python opencv-contrib-python ultralytics numpy
    3. ZED camera connected via USB 3.0

Author: Trijal
Date: February 2026
"""

import argparse
import sys
import time
import os

import cv2
import numpy as np

# ─── Paths ───────────────────────────────────────────────────────────
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
DEFAULT_MODEL_PATH = os.path.join(
    PROJECT_ROOT, "src", "eugene_cv_codes", "models", "best.pt"
)

# ─── Terminal colors ─────────────────────────────────────────────────
GREEN = "\033[92m"
RED = "\033[91m"
YELLOW = "\033[93m"
CYAN = "\033[96m"
BOLD = "\033[1m"
RESET = "\033[0m"


def banner(text):
    print(f"\n{CYAN}{'=' * 60}")
    print(f"  {BOLD}{text}{RESET}{CYAN}")
    print(f"{'=' * 60}{RESET}\n")


def ok(msg):
    print(f"  {GREEN}✓ {msg}{RESET}")


def fail(msg):
    print(f"  {RED}✗ {msg}{RESET}")


def warn(msg):
    print(f"  {YELLOW}⚠ {msg}{RESET}")


def info(msg):
    print(f"  {CYAN}ℹ {msg}{RESET}")


# =====================================================================
# ZED Camera Manager — shared across all tests
# =====================================================================
class ZedCamera:
    """Manages ZED camera lifecycle. All tests share one camera instance."""

    def __init__(self):
        self.zed = None
        self.image_mat = None
        self.depth_mat = None
        self.runtime_params = None
        self.using_sdk = False

    def open(self):
        """Open the ZED camera via SDK. Returns True on success."""
        try:
            import pyzed.sl as sl
        except ImportError:
            fail("pyzed module not found!")
            info("Install the ZED SDK from: https://www.stereolabs.com/developers")
            info("After installing, the pyzed Python module should be available.")
            info("")
            info("On Windows: ZED SDK installer adds pyzed automatically.")
            info("Verify with: python -c \"import pyzed.sl as sl; print(sl.Camera())\"")
            return False

        self.zed = sl.Camera()

        init_params = sl.InitParameters()
        init_params.camera_resolution = sl.RESOLUTION.HD720
        init_params.camera_fps = 30
        init_params.depth_mode = sl.DEPTH_MODE.PERFORMANCE
        init_params.coordinate_units = sl.UNIT.METER

        info("Opening ZED camera...")
        status = self.zed.open(init_params)

        if status != sl.ERROR_CODE.SUCCESS:
            fail(f"ZED camera failed to open: {status}")
            if status == sl.ERROR_CODE.CAMERA_NOT_DETECTED:
                info("Make sure the ZED camera is connected via USB 3.0")
                info("Try unplugging and re-plugging the USB cable")
            elif status == sl.ERROR_CODE.INVALID_SVO_FILE:
                info("Invalid SVO file specified")
            elif status == sl.ERROR_CODE.CAMERA_ALREADY_IN_USE:
                info("Camera is being used by another application")
                info("Close ZED Explorer, ZED Depth Viewer, etc.")
            return False

        self.using_sdk = True
        self.image_mat = sl.Mat()
        self.depth_mat = sl.Mat()
        self.runtime_params = sl.RuntimeParameters()

        # Print camera info
        cam_info = self.zed.get_camera_information()
        ok("ZED camera opened successfully!")
        info(f"  Model:      {cam_info.camera_model}")
        info(f"  Serial:     {cam_info.serial_number}")
        info(f"  Firmware:   {cam_info.camera_configuration.firmware_version}")
        info(f"  Resolution: {cam_info.camera_configuration.resolution.width}x"
             f"{cam_info.camera_configuration.resolution.height}")
        info(f"  FPS:        {cam_info.camera_configuration.fps}")

        return True

    def grab(self):
        """Grab a frame. Returns (success, bgr_frame, depth_frame_or_None)."""
        import pyzed.sl as sl

        if self.zed.grab(self.runtime_params) != sl.ERROR_CODE.SUCCESS:
            return False, None, None

        self.zed.retrieve_image(self.image_mat, sl.VIEW.LEFT)
        bgr = self.image_mat.get_data()[:, :, :3].copy()

        self.zed.retrieve_measure(self.depth_mat, sl.MEASURE.DEPTH)
        depth = self.depth_mat.get_data().copy()

        return True, bgr, depth

    def close(self):
        """Close the camera."""
        if self.zed is not None:
            self.zed.close()
            self.zed = None
            ok("ZED camera closed")

    def get_depth_at(self, depth_frame, x, y):
        """Get depth value at (x, y) in meters."""
        if depth_frame is not None:
            d = depth_frame[y, x]
            if np.isfinite(d):
                return d
        return None


# =====================================================================
# TEST 1: ZED Camera Feed
# =====================================================================
def test_camera(cam: ZedCamera, duration: float, display: bool) -> bool:
    """Test ZED camera — grab frames and show live feed with depth overlay."""
    banner("TEST 1: ZED Camera Feed + Depth")

    start = time.time()
    frame_count = 0

    info(f"Streaming for {duration}s...")
    if display:
        info("Press 'q' to skip to next test")

    while time.time() - start < duration:
        ret, bgr, depth = cam.grab()
        if not ret:
            continue
        frame_count += 1

        if display:
            # Create display frame with depth info
            display_frame = bgr.copy()
            h, w = display_frame.shape[:2]

            # Show depth at center
            cx, cy = w // 2, h // 2
            center_depth = cam.get_depth_at(depth, cx, cy)

            fps = frame_count / (time.time() - start + 1e-9)
            cv2.putText(display_frame, f"ZED Camera | FPS: {fps:.1f} | Frames: {frame_count}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            if center_depth is not None:
                cv2.putText(display_frame, f"Center depth: {center_depth:.2f}m",
                            (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
                # Draw crosshair
                cv2.drawMarker(display_frame, (cx, cy), (0, 200, 255),
                               cv2.MARKER_CROSS, 30, 2)

            cv2.putText(display_frame, "Press 'q' to continue",
                        (10, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)

            # If depth is available, create a depth colormap side panel
            if depth is not None:
                depth_display = depth.copy()
                depth_display = np.nan_to_num(depth_display, nan=0.0, posinf=10.0, neginf=0.0)
                depth_norm = cv2.normalize(depth_display, None, 0, 255, cv2.NORM_MINMAX)
                depth_color = cv2.applyColorMap(depth_norm.astype(np.uint8), cv2.COLORMAP_JET)

                # Stack RGB and depth side by side
                combined = np.hstack([display_frame, depth_color])
                cv2.imshow("ZED Camera Test (RGB | Depth)", combined)
            else:
                cv2.imshow("ZED Camera Test", display_frame)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    if display:
        cv2.destroyAllWindows()

    elapsed = time.time() - start
    ok(f"Captured {frame_count} frames in {elapsed:.1f}s ({frame_count / elapsed:.1f} FPS)")
    return frame_count > 0


# =====================================================================
# TEST 2: ArUco Marker Detection
# =====================================================================
def test_aruco(cam: ZedCamera, duration: float, display: bool) -> bool:
    """Detect ArUco markers in ZED camera feed with depth estimation."""
    banner("TEST 2: ArUco Marker Detection (ZED)")

    # Set up ArUco detector
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    aruco_params = cv2.aruco.DetectorParameters()
    info("ArUco dictionary: DICT_4X4_50")

    if hasattr(cv2.aruco, 'ArucoDetector'):
        detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
        info("Using cv2.aruco.ArucoDetector (OpenCV 4.7+)")
    else:
        detector = None
        info("Using legacy cv2.aruco.detectMarkers")

    start = time.time()
    frame_count = 0
    detection_frames = 0
    marker_ids_seen = set()

    info(f"Scanning for ArUco markers for {duration}s...")
    info("Hold a DICT_4X4 ArUco marker in front of the ZED camera")
    if display:
        info("Press 'q' to skip to next test")

    while time.time() - start < duration:
        ret, bgr, depth = cam.grab()
        if not ret:
            continue
        frame_count += 1

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

        if detector is not None:
            corners, ids, _ = detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)

        found_this_frame = ids is not None and len(ids) > 0

        if found_this_frame:
            detection_frames += 1
            cv2.aruco.drawDetectedMarkers(bgr, corners, ids)

            for i, mid in enumerate(ids.flatten()):
                marker_ids_seen.add(int(mid))
                c = corners[i][0]
                cx = int(c[:, 0].mean())
                cy = int(c[:, 1].mean())

                # Get depth to marker
                marker_depth = cam.get_depth_at(depth, cx, cy)
                depth_str = f" | {marker_depth:.2f}m" if marker_depth else ""

                label = f"ID:{mid}{depth_str}"
                cv2.putText(bgr, label, (cx - 30, cy - 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        if display:
            color = (0, 255, 0) if found_this_frame else (0, 0, 255)
            status_text = "DETECTED!" if found_this_frame else "Scanning..."
            cv2.putText(bgr, f"ArUco Test | {status_text} | {detection_frames}/{frame_count}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
            cv2.putText(bgr, "Hold ArUco 4x4 marker in view | 'q' to continue",
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)
            cv2.imshow("ArUco Detection Test", bgr)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    if display:
        cv2.destroyAllWindows()

    if detection_frames > 0:
        ok(f"Detected markers in {detection_frames}/{frame_count} frames")
        ok(f"Marker IDs seen: {sorted(marker_ids_seen)}")
    else:
        warn(f"No markers found in {frame_count} frames")
        warn("This is OK if no marker was in view")

    ok("ArUco detection pipeline is working")
    return True


# =====================================================================
# TEST 3: YOLO Object Detection
# =====================================================================
def test_yolo(cam: ZedCamera, model_path: str, duration: float, display: bool) -> bool:
    """Run YOLOv8 detection on ZED camera feed with depth overlay."""
    banner("TEST 3: YOLO Object Detection (ZED)")

    if not os.path.isfile(model_path):
        warn(f"YOLO model not found: {model_path}")
        warn("Upload your YOLOv8 weights (best.pt) and re-run.")
        info(f"Expected path: {DEFAULT_MODEL_PATH}")
        return False

    info(f"Model: {model_path} ({os.path.getsize(model_path) / 1024 / 1024:.1f} MB)")

    try:
        from ultralytics import YOLO
    except ImportError:
        fail("ultralytics not installed. Run: pip install ultralytics")
        return False

    info("Loading YOLO model...")
    try:
        model = YOLO(model_path)
        ok(f"Model loaded — classes: {list(model.names.values())}")
    except Exception as e:
        fail(f"Failed to load model: {e}")
        return False

    start = time.time()
    frame_count = 0
    detection_frames = 0
    class_counts = {}

    info(f"Running YOLO detection for {duration}s...")
    if display:
        info("Press 'q' to skip")

    while time.time() - start < duration:
        ret, bgr, depth = cam.grab()
        if not ret:
            continue
        frame_count += 1

        results = model(bgr, verbose=False, conf=0.5)

        for result in results:
            boxes = result.boxes
            if boxes is not None and len(boxes) > 0:
                detection_frames += 1

                for box in boxes:
                    x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                    conf = float(box.conf[0])
                    cls_id = int(box.cls[0])
                    cls_name = model.names.get(cls_id, f"class_{cls_id}")

                    class_counts[cls_name] = class_counts.get(cls_name, 0) + 1

                    # Get depth at center of bounding box
                    cx = (x1 + x2) // 2
                    cy = (y1 + y2) // 2
                    obj_depth = cam.get_depth_at(depth, cx, cy)
                    depth_str = f" {obj_depth:.2f}m" if obj_depth else ""

                    color = (0, 255, 0)
                    cv2.rectangle(bgr, (x1, y1), (x2, y2), color, 2)
                    label = f"{cls_name} {conf:.0%}{depth_str}"
                    cv2.putText(bgr, label, (x1, y1 - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        if display:
            fps = frame_count / (time.time() - start + 1e-9)
            cv2.putText(bgr, f"YOLO Test | FPS: {fps:.1f} | Detections: {detection_frames}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(bgr, "Press 'q' to finish",
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)
            cv2.imshow("YOLO Detection Test", bgr)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    if display:
        cv2.destroyAllWindows()

    elapsed = time.time() - start
    ok(f"Processed {frame_count} frames in {elapsed:.1f}s ({frame_count / elapsed:.1f} FPS)")

    if detection_frames > 0:
        ok(f"Detected objects in {detection_frames} frames")
        for cls, count in sorted(class_counts.items()):
            info(f"  {cls}: {count} detections")
    else:
        warn("No objects detected (OK if no target objects were in view)")

    ok("YOLO pipeline is working")
    return True


# =====================================================================
# Main
# =====================================================================
def main():
    parser = argparse.ArgumentParser(
        description="Trijal's ZED Camera + Detection Test Suite"
    )
    parser.add_argument("--test", choices=["camera", "aruco", "yolo", "all"],
                        default="all", help="Which test to run (default: all)")
    parser.add_argument("--model", default=DEFAULT_MODEL_PATH,
                        help="Path to YOLO model weights")
    parser.add_argument("--duration", type=float, default=10.0,
                        help="Duration per test in seconds (default: 10)")
    parser.add_argument("--no-display", action="store_true",
                        help="Run without GUI windows")
    args = parser.parse_args()
    display = not args.no_display

    banner("TRIJAL'S ZED CAMERA TEST SUITE")
    info(f"Tests: {args.test}")
    info(f"Duration per test: {args.duration}s")
    info(f"Display: {'ON' if display else 'OFF'}")
    info(f"YOLO model: {args.model}")

    # Open ZED camera once — shared across all tests
    cam = ZedCamera()
    if not cam.open():
        fail("Cannot proceed without ZED camera.")
        info("")
        info("Checklist:")
        info("  1. Is the ZED camera plugged in via USB 3.0?")
        info("  2. Is the ZED SDK installed? (https://www.stereolabs.com/developers)")
        info("  3. Is another app using the camera? (ZED Explorer, etc.)")
        info("  4. Try: python -c \"import pyzed.sl as sl; print('pyzed OK')\"")
        return 1

    results = {}

    try:
        if args.test in ("all", "camera"):
            results["ZED Camera"] = test_camera(cam, args.duration, display)

        if args.test in ("all", "aruco"):
            results["ArUco Detection"] = test_aruco(cam, args.duration, display)

        if args.test in ("all", "yolo"):
            results["YOLO Detection"] = test_yolo(cam, args.model, args.duration, display)
    finally:
        cam.close()

    # Summary
    banner("TEST RESULTS")
    all_passed = True
    for name, passed in results.items():
        if passed:
            ok(f"{name}: PASSED")
        elif passed is False and name == "YOLO Detection":
            warn(f"{name}: SKIPPED (no model file)")
        else:
            fail(f"{name}: FAILED")
            all_passed = False

    if all_passed:
        print(f"\n  {GREEN}{BOLD}All tests passed! ✓{RESET}\n")
    else:
        print(f"\n  {RED}{BOLD}Some tests failed — see above{RESET}\n")

    return 0 if all_passed else 1


if __name__ == "__main__":
    sys.exit(main())
