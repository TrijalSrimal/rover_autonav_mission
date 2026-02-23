"""ZED single-image capture utility.

Adapted from PR #1 contribution and parameterized for repeatable testing.
"""

import argparse
import os
import sys
from datetime import datetime

import cv2

try:
    import pyzed.sl as sl
except ImportError as exc:  # pragma: no cover - environment dependent
    sl = None
    _IMPORT_ERROR = exc
else:
    _IMPORT_ERROR = None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Capture one image from ZED camera.')
    parser.add_argument('--output-dir', default='zed_output_images', help='Directory to save image into')
    parser.add_argument('--fps', type=int, default=30, help='Camera FPS')
    parser.add_argument('--resolution', default='HD1080', help='ZED resolution enum name')
    return parser.parse_args()


def get_resolution(name: str):
    if not hasattr(sl.RESOLUTION, name):
        return sl.RESOLUTION.HD1080
    return getattr(sl.RESOLUTION, name)


def main() -> int:
    if sl is None:
        print(f'pyzed is not available: {_IMPORT_ERROR}', file=sys.stderr)
        return 1

    args = parse_args()

    zed = sl.Camera()
    init_params = sl.InitParameters()
    init_params.camera_resolution = get_resolution(args.resolution)
    init_params.camera_fps = args.fps

    err = zed.open(init_params)
    if err != sl.ERROR_CODE.SUCCESS:
        print(f'Error opening camera: {err}', file=sys.stderr)
        return 1

    image_sl = sl.Mat()
    runtime_parameters = sl.RuntimeParameters()

    try:
        if zed.grab(runtime_parameters) != sl.ERROR_CODE.SUCCESS:
            print('Failed to grab frame', file=sys.stderr)
            return 1

        zed.retrieve_image(image_sl, sl.VIEW.LEFT)
        image_ocv = image_sl.get_data()

        os.makedirs(args.output_dir, exist_ok=True)
        timestamp = datetime.utcnow().strftime('%Y%m%d_%H%M%S_%f')
        filename = f'zed_photo_{timestamp}.png'
        full_path = os.path.join(args.output_dir, filename)

        if not cv2.imwrite(full_path, image_ocv):
            print(f'Failed to save image at {full_path}', file=sys.stderr)
            return 1

        print(f'Photo saved as {full_path}')
        return 0
    finally:
        zed.close()


if __name__ == '__main__':
    raise SystemExit(main())
