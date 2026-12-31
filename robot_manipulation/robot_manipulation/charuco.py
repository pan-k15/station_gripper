"""The ChArUco board: drawing it and finding it in an image."""
import cv2
import numpy as np

DEFAULTS = {'squares': [7, 5], 'square_size': 0.04, 'marker_size': 0.03, 'dictionary': 'DICT_5X5_100',
            'min_corners': 8, 'max_error': 1.0,
            'camera_frame': 'calibration_camera', 'board_frame': 'charuco_board'}


def board(p):
    names = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, p['dictionary']))
    return cv2.aruco.CharucoBoard(tuple(p['squares']), p['square_size'], p['marker_size'], names)


def draw(p, pixels_per_metre):
    size = [round(n * p['square_size'] * pixels_per_metre) for n in p['squares']]
    return board(p).generateImage(tuple(size))


def find(p, detector, gray, k, d):
    """Rotation matrix, position of the board in the optical frame and the error in px, or None."""
    corners, ids, _, _ = detector.detectBoard(gray)
    if ids is None or len(ids) < p['min_corners']:
        return None
    object_points, image_points = detector.getBoard().matchImagePoints(corners, ids)
    ok, r, t = cv2.solvePnP(object_points, image_points, k, d)
    if not ok:
        return None
    seen, _ = cv2.projectPoints(object_points, r, t, k, d)
    error = float(np.sqrt(np.mean(np.sum((seen - image_points) ** 2, axis=2))))
    return cv2.Rodrigues(r)[0], t.ravel(), error
