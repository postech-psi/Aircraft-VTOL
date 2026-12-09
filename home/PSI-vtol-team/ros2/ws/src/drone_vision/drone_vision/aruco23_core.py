"""ROS-independent ArUco 4x4 ID 23 detection, PnP and PX4 NED geometry.

INPUT: camera BGR/gray pixels; camera matrix K, distortion coefficients;
       marker physical BLACK-OUTER-SQUARE side length in meters.
OUTPUT: optical-frame center tvec (X right, Y down, Z forward), NED target.

Only geometric information is inferred from a color image; no depth map is read.
The threshold-recovery path handles photographs with heavy shadows but only
accepts a known ID with STRICT all-cell template separation. It does not
invent a detection from the previous frame.
"""
from dataclasses import dataclass
import math
from typing import Optional

import cv2
import numpy as np


@dataclass
class MarkerObservation:
    corners: np.ndarray  # 4x2, detector's marker-corner order (pixels)
    method: str
    contrast_margin: float


@dataclass
class MarkerPose:
    tvec_camera_xyz_m: np.ndarray
    rvec: np.ndarray
    reprojection_rmse_px: float


def _dictionary():
    if not hasattr(cv2, 'aruco'):
        raise RuntimeError('OpenCV ArUco module unavailable. Install a single OpenCV build with aruco support.')
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def _detect(gray, dictionary):
    par = cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, 'DetectorParameters') else cv2.aruco.DetectorParameters_create()
    par.minMarkerPerimeterRate = 0.01
    par.polygonalApproxAccuracyRate = 0.065
    par.minDistanceToBorder = 2
    par.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if hasattr(cv2.aruco, 'ArucoDetector'):
        return cv2.aruco.ArucoDetector(dictionary, par).detectMarkers(gray)
    return cv2.aruco.detectMarkers(gray, dictionary, parameters=par)


def _reference_bits(dictionary, marker_id, grid=6):
    if hasattr(cv2.aruco, 'generateImageMarker'):
        m = cv2.aruco.generateImageMarker(dictionary, marker_id, grid * 20)
    else:
        m = np.zeros((grid * 20, grid * 20), dtype=np.uint8)
        cv2.aruco.drawMarker(dictionary, marker_id, grid * 20, m)
    return m.reshape(grid, 20, grid, 20)[:, 10, :, 10] >= 127


def _template_recovery(gray, corners, reference_bits, min_margin=18.0):
    """Contrast-separation test for exact ID23 bits, incl. black border.

    Unlike unbounded Hamming matching, this rejects any mismatched pixels and
    uses a gap between the darkest WHITE cell and brightest BLACK cell.
    Call ONLY on rejected rectangular candidates from cv2.aruco.
    """
    q = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    target = np.array([[0, 0], [239, 0], [239, 239], [0, 239]], dtype=np.float32)
    try:
        h = cv2.getPerspectiveTransform(q, target)
        rect = cv2.warpPerspective(gray, h, (240, 240), flags=cv2.INTER_LINEAR)
    except cv2.error:
        return None
    vals = np.empty((6, 6), dtype=np.float32)
    for iy in range(6):
        for ix in range(6):
            # 40 px per cell. Avoid black-white boundary, warped corners and wrinkles.
            vals[iy, ix] = np.median(rect[iy*40+14:iy*40+26, ix*40+14:ix*40+26])
    top = None
    for rotations in range(4):
        bits = np.rot90(reference_bits, rotations)
        white = vals[bits]
        black = vals[~bits]
        gap = float(np.min(white) - np.max(black))
        if gap < min_margin:
            continue
        if float(np.mean(white) - np.mean(black)) < 40.0:
            continue
        if top is None or gap > top[0]:
            top = (gap, rotations)
    if top is None:
        return None
    gap, rotations = top
    # The rotated pixel pattern corresponds to physical marker corners in a
    # cyclically shifted order. tvec remains identical for all four shifts.
    return MarkerObservation(np.roll(q, rotations, axis=0), 'TEMPLATE_RECOVERY', gap)


def detect_id23(frame_bgr_or_gray, max_processing_side=960, use_recovery=True,
                recovery_min_area_fraction=0.0005):
    """Return MarkerObservation or None. No temporal tracking or false last-frame fallback."""
    a = np.asarray(frame_bgr_or_gray)
    if a.ndim == 3:
        gray = cv2.cvtColor(a, cv2.COLOR_BGR2GRAY)
    elif a.ndim == 2:
        gray = a
    else:
        raise ValueError('Expected a BGR or grayscale image')
    if gray.dtype != np.uint8:
        raise ValueError('Image must be 8-bit')
    original_height, original_width = gray.shape
    scale = min(1.0, float(max_processing_side)/max(original_width,original_height))
    if scale < 1.0:
        proc = cv2.resize(gray, (round(original_width*scale), round(original_height*scale)), interpolation=cv2.INTER_AREA)
    else:
        proc = gray
    dictionary = _dictionary()
    corners, ids, rejected = _detect(proc, dictionary)
    if ids is not None:
        candidates = []
        for q, marker_id in zip(corners, ids.reshape(-1)):
            if int(marker_id) == 23:
                pts = np.asarray(q, dtype=np.float32).reshape(4, 2)
                area = abs(cv2.contourArea(pts))
                candidates.append((area, MarkerObservation(pts / scale, 'STANDARD', math.nan)))
        if candidates:
            return max(candidates, key=lambda x:x[0])[1]
    if not use_recovery:
        return None
    image_area = float(proc.shape[0] * proc.shape[1])
    significant = []
    for q in rejected:
        pts = np.asarray(q, dtype=np.float32).reshape(4, 2)
        area = abs(cv2.contourArea(pts))
        if area < recovery_min_area_fraction * image_area:
            continue
        significant.append((area, pts))
    significant.sort(key=lambda entry:entry[0], reverse=True)
    ref = _reference_bits(dictionary, marker_id=23)
    best = None
    for _, q in significant[:64]:
        recovered = _template_recovery(proc, q, ref)
        if recovered is None:
            continue
        if best is None or recovered.contrast_margin > best.contrast_margin:
            best = recovered
    if best is None:
        return None
    best.corners = best.corners / scale
    return best


def estimate_marker_pose(corners, marker_size_m, camera_matrix, distortion=None,
                         max_reprojection_rmse_px=8.0):
    """PnP from known marker dimensions; no RealSense depth frames needed."""
    side = float(marker_size_m)
    if not 0.0 < side < 10.0:
        raise ValueError('marker_size_m must be known, positive and in METERS')
    K = np.asarray(camera_matrix, dtype=np.float64).reshape(3,3)
    if not np.all(np.isfinite(K)) or K[0,0]<=0 or K[1,1]<=0:
        raise ValueError('Invalid camera intrinsics')
    dist = np.asarray(distortion if distortion is not None else np.zeros(5), dtype=np.float64).ravel()
    if not np.all(np.isfinite(dist)):
        raise ValueError('Invalid distortion coefficients')
    s=side/2.0
    objects = np.array([[-s,s,0],[s,s,0],[s,-s,0],[-s,-s,0]], dtype=np.float64)
    pixels = np.asarray(corners, dtype=np.float64).reshape(4,2)
    def candidate(flag):
        ok,rvec,tvec = cv2.solvePnP(objects,pixels,K,dist,flags=flag)
        if not ok:
            return None
        vec=np.asarray(tvec,dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(vec)) or vec[2] <= 0:
            return None
        projected,_=cv2.projectPoints(objects,rvec,tvec,K,dist)
        rmse=float(np.sqrt(np.mean(np.sum((projected.reshape(4,2)-pixels)**2,axis=1))))
        if not math.isfinite(rmse):
            return None
        return MarkerPose(vec,np.asarray(rvec,dtype=np.float64).reshape(3),rmse)
    primary=candidate(cv2.SOLVEPNP_IPPE_SQUARE)
    # Degenerate head-on squares can make IPPE return the mirror solution;
    # validate actual reprojection and fall back to iterative optimization.
    if primary is None or primary.reprojection_rmse_px > float(max_reprojection_rmse_px):
        secondary=candidate(cv2.SOLVEPNP_ITERATIVE)
        if secondary is not None and (primary is None or secondary.reprojection_rmse_px < primary.reprojection_rmse_px):
            primary=secondary
    if primary is None or primary.reprojection_rmse_px > float(max_reprojection_rmse_px):
        return None
    return primary


# Optical frame: x RIGHT, y image DOWN, z along camera optical axis (DOWN when mounted).
# User-specified mounting: body-FRD forward=-camera-X, right=-camera-Y, down=+camera-Z.
DEFAULT_CAMERA_TO_BODY_FRD = np.array([[-1.,0.,0.],
                                       [0.,-1.,0.],
                                       [0., 0.,1.]],dtype=np.float64)


def quaternion_wxyz_to_rotation(q):
    """PX4 attitude q=(w,x,y,z), rotation from body FRD to world NED."""
    w,x,y,z = np.asarray(q,dtype=np.float64).reshape(4)
    norm=math.sqrt(w*w+x*x+y*y+z*z)
    if not np.isfinite(norm) or norm < 1e-6:
        raise ValueError('Invalid PX4 vehicle attitude quaternion')
    w,x,y,z = np.array([w,x,y,z])/norm
    return np.array([
        [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],
    ])


def marker_camera_to_ned(camera_tvec_xyz, local_pos_ned,
                         body_quaternion_wxyz, camera_offset_body_frd=(0.,0.,0.),
                         camera_to_body_rotation=None):
    v=np.asarray(camera_tvec_xyz,dtype=np.float64).reshape(3)
    position=np.asarray(local_pos_ned,dtype=np.float64).reshape(3)
    camera_offset=np.asarray(camera_offset_body_frd,dtype=np.float64).reshape(3)
    body_from_cam=np.asarray(camera_to_body_rotation if camera_to_body_rotation is not None else DEFAULT_CAMERA_TO_BODY_FRD, dtype=np.float64).reshape(3,3)
    if not np.all(np.isfinite(v)) or not np.all(np.isfinite(position)) or not np.all(np.isfinite(camera_offset)):
        raise ValueError('Nonfinite input to NED transform')
    if not np.allclose(body_from_cam.T@body_from_cam, np.eye(3), atol=.005) or np.linalg.det(body_from_cam)<.995:
        raise ValueError('camera_to_body_rotation must be a proper 3D rotation')
    n_R_b=quaternion_wxyz_to_rotation(body_quaternion_wxyz)
    return position + n_R_b @ (camera_offset + body_from_cam @ v)
