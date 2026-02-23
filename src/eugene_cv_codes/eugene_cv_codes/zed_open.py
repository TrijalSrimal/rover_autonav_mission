"""ZED camera live view utility.

Adapted from PR #1 contribution and made reusable for SAR bringup checks.
"""

import argparse
import sys

import cv2
import numpy as np

try:
    import pyzed.sl as sl
except ImportError as exc:  # pragma: no cover - environment dependent
    sl = None
    _IMPORT_ERROR = exc
else:
    _IMPORT_ERROR = None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Open ZED camera and visualize RGB + depth.')
    parser.add_argument('--fps', type=int, default=30, help='Camera FPS')
    parser.add_argument('--resolution', default='HD720', help='ZED resolution enum name (e.g. HD720, HD1080)')
    return parser.parse_args()


def get_resolution(name: str):
    if not hasattr(sl.RESOLUTION, name):
        return sl.RESOLUTION.HD720
    return getattr(sl.RESOLUTION, name)


def normalize_depth_for_display(depth_map: np.ndarray) -> np.ndarray:
    depth = np.nan_to_num(depth_map, nan=0.0, posinf=0.0, neginf=0.0)
    normalized = cv2.normalize(depth, None, 0, 255, cv2.NORM_MINMAX)
    return normalized.astype(np.uint8)


def main() -> int:
    if sl is None:
        print(f'pyzed is not available: {_IMPORT_ERROR}', file=sys.stderr)
        return 1

    args = parse_args()

    zed = sl.Camera()
    init_params = sl.InitParameters()
    init_params.camera_resolution = get_resolution(args.resolution)
    init_params.camera_fps = args.fps
    init_params.depth_mode = sl.DEPTH_MODE.ULTRA
    init_params.coordinate_units = sl.UNIT.METER

    err = zed.open(init_params)
    if err != sl.ERROR_CODE.SUCCESS:
        print(f'Camera open failed: {err}', file=sys.stderr)
        return 1

    runtime_parameters = sl.RuntimeParameters()
    image_zed = sl.Mat()
    depth_map_zed = sl.Mat()

    print("Running... Press 'q' to quit")
    try:
        while True:
            if zed.grab(runtime_parameters) == sl.ERROR_CODE.SUCCESS:
                zed.retrieve_image(image_zed, sl.VIEW.LEFT)
                image_ocv = image_zed.get_data()

                zed.retrieve_measure(depth_map_zed, sl.MEASURE.DEPTH)
                depth_map_ocv = depth_map_zed.get_data()

                cv2.imshow('ZED Left Image', image_ocv)
                cv2.imshow('ZED Depth Map', normalize_depth_for_display(depth_map_ocv))

                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
    finally:
        zed.close()
        cv2.destroyAllWindows()

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
