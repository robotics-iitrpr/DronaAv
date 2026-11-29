#!/usr/bin/env python3
"""Interactive chessboard camera calibrator for pluto_localization.

Generates camera_calibration.npz (camera_matrix + dist_coeffs) at the exact
resolution used by aruco_localization_node.py (default 1280x720).
"""

import argparse
import sys
import cv2
import numpy as np


def main(args=None):
    parser = argparse.ArgumentParser(description='Calibrate overhead camera for pluto_localization')
    parser.add_argument('--camera-index', type=int, default=0, help='OpenCV camera index (default: 0)')
    parser.add_argument('--width', type=int, default=1280, help='Frame width (default: 1280)')
    parser.add_argument('--height', type=int, default=720, help='Frame height (default: 720)')
    parser.add_argument('--cols', type=int, default=9, help='Inner chessboard corners horizontally (default: 9)')
    parser.add_argument('--rows', type=int, default=6, help='Inner chessboard corners vertically (default: 6)')
    parser.add_argument('--square-cm', type=float, default=2.5, help='Chessboard square size in cm (default: 2.5)')
    parser.add_argument('--output', type=str, default='camera_calibration.npz', help='Output .npz path')
    parsed, _ = parser.parse_known_args(args)

    pattern_size = (parsed.cols, parsed.rows)
    objp = np.zeros((parsed.rows * parsed.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:parsed.cols, 0:parsed.rows].T.reshape(-1, 2) * float(parsed.square_cm)

    backend = cv2.CAP_V4L2 if sys.platform.startswith('linux') else cv2.CAP_DSHOW
    cap = cv2.VideoCapture(parsed.camera_index, backend)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, parsed.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, parsed.height)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))

    if not cap.isOpened():
        raise RuntimeError(f'Cannot open camera index {parsed.camera_index}')

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    objpoints = []
    imgpoints = []
    img_size = None

    print(f'Opened camera {parsed.camera_index} | Target: {parsed.width}x{parsed.height} | '
          f'Chessboard: {parsed.cols}x{parsed.rows} ({parsed.square_cm} cm squares)')
    print('Controls: SPACE/C = capture sample | U = undo | ENTER/S = calibrate & save | Q/ESC = quit')

    try:
        while True:
            ret, frame = cap.read()
            if not ret or frame is None:
                continue

            h, w = frame.shape[:2]
            if img_size is None:
                img_size = (w, h)
                if (w, h) != (parsed.width, parsed.height):
                    print(f'WARNING: camera delivered {w}x{h} instead of {parsed.width}x{parsed.height}. '
                          'Pass matching frame_width/frame_height to aruco_localization.')

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCorners(
                gray, pattern_size,
                cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_FAST_CHECK
            )

            disp = frame.copy()
            if found:
                corners_sub = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
                cv2.drawChessboardCorners(disp, pattern_size, corners_sub, found)

            status = f'Samples: {len(objpoints)} (min 10, rec 15-25) | {"BOARD FOUND" if found else "NO BOARD"}'
            cv2.putText(disp, status, (16, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 255, 0) if found else (0, 0, 255), 2)
            cv2.putText(disp, 'SPACE: capture | U: undo | ENTER: calibrate & save | Q: quit',
                        (16, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)

            cv2.imshow('Camera Calibration', cv2.resize(disp, (960, int(960 * h / w))))
            key = cv2.waitKey(1) & 0xFF

            if key in (ord('q'), 27):
                print('Calibration cancelled.')
                break
            elif key in (ord(' '), ord('c')) and found:
                objpoints.append(objp)
                imgpoints.append(corners_sub)
                print(f'Captured sample #{len(objpoints)}')
            elif key == ord('u') and objpoints:
                objpoints.pop()
                imgpoints.pop()
                print(f'Undid last sample ({len(objpoints)} remaining)')
            elif key in (13, 10, ord('s')):
                if len(objpoints) < 10:
                    print(f'Need at least 10 samples (currently {len(objpoints)}).')
                    continue
                print('Running cv2.calibrateCamera...')
                rms, mtx, dist, _, _ = cv2.calibrateCamera(objpoints, imgpoints, img_size, None, None)
                np.savez(parsed.output, camera_matrix=mtx, dist_coeffs=dist)
                print(f'Saved {parsed.output} | RMS reprojection error: {rms:.4f} px')
                print('camera_matrix:\n', mtx)
                print('dist_coeffs:\n', dist.ravel())
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
