#!/usr/bin/env python3
"""
multi_aruco_pose_estimator_v2.py

ROS2 node for detecting ArUco markers from multiple dictionaries,
performing enhanced preprocessing, pose recovery, and filtering.
"""

import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from hb_interfaces.msg import Pose2D, Poses2D
from scipy.spatial.transform import Rotation as R

# --- Configuration constants ---
ARENA_SIZE_MM = 2438.4
MARKER_LENGTH = 50.0
CORNER_IDS = [1, 3, 7, 5]
BOT_MARKER = 9
POSE_LIMIT_MM = 3000
POSE_MIN_MM = -200
SAVE_PATH = os.path.expanduser('~/hb_ws/detection_images')

if not os.path.exists(SAVE_PATH):
    os.makedirs(SAVE_PATH, exist_ok=True)


class MultiArucoPoseNode(Node):
    """Enhanced multi-dictionary ArUco pose detector with outlier filtering."""

    def __init__(self):
        super().__init__('multi_aruco_pose_node')

        # --- ROS interfaces ---
        self._bridge = CvBridge()
        self._sub_cam_info = self.create_subscription(CameraInfo, '/camera/camera_info', self._camera_info_cb, 1)
        self._sub_image = self.create_subscription(Image, '/camera/image_raw', self._image_cb, 10)
        self._pub_bot_pose = self.create_publisher(Poses2D, '/bot_pose', 5)
        self._pub_crate_pose = self.create_publisher(Poses2D, '/crate_pose', 5)

        # --- Camera & state ---
        self._intrinsics = None
        self._dist_coeffs = None
        self._Tcw = None
        self._pose_cache = {}

        # --- Preprocessing tools ---
        self._clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self._filter_kernel = np.array([[-1, -1, -1],
                                        [-1, 9, -1],
                                        [-1, -1, -1]])

        # --- Multiple ArUco dictionaries ---
        self._dicts = [
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100),
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
        ]

        self._detector_params = cv2.aruco.DetectorParameters()
        self._detector_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self._detector_params.adaptiveThreshWinSizeMin = 5
        self._detector_params.adaptiveThreshWinSizeMax = 23
        self._detector_params.adaptiveThreshWinSizeStep = 9

        self.get_logger().info("Multi ArUco Pose Node initialized.")

    # -------------------------------------------------------------------------
    def _camera_info_cb(self, msg: CameraInfo):
        """Stores intrinsic parameters from camera info."""
        if self._intrinsics is not None:
            return
        self._intrinsics = np.array(msg.k).reshape(3, 3)
        self._dist_coeffs = np.array(msg.d)
        self.get_logger().info("Camera intrinsics received and stored.")

    # -------------------------------------------------------------------------
    def _enhance_image(self, gray: np.ndarray) -> np.ndarray:
        """Apply CLAHE and sharpening to gray image."""
        eq = self._clahe.apply(gray)
        blur = cv2.GaussianBlur(eq, (3, 3), 0.6)
        return cv2.filter2D(blur, -1, self._filter_kernel)

    # -------------------------------------------------------------------------
    def _find_all_markers(self, gray: np.ndarray):
        """Detect markers from all loaded dictionaries."""
        combined_corners, combined_ids = [], []
        for dictionary in self._dicts:
            detector = cv2.aruco.ArucoDetector(dictionary, self._detector_params)
            corners, ids, _ = detector.detectMarkers(gray)
            if ids is not None:
                combined_corners += corners
                combined_ids += ids.flatten().tolist()
        if not combined_ids:
            return None, None
        return combined_corners, np.array(combined_ids).reshape(-1, 1)

    # -------------------------------------------------------------------------
    def _build_camera_to_world(self, corners, ids):
        """Derive world transform from 4 corner markers."""
        ids_flat = ids.flatten().tolist()
        if any(i not in ids_flat for i in CORNER_IDS):
            return None

        img_pts, obj_pts = [], []
        world_corners = [
            [0, 0, 0],
            [ARENA_SIZE_MM, 0, 0],
            [ARENA_SIZE_MM, ARENA_SIZE_MM, 0],
            [0, ARENA_SIZE_MM, 0]
        ]

        for i, cid in enumerate(CORNER_IDS):
            idx = ids_flat.index(cid)
            img_pts.append(corners[idx][0].mean(axis=0))
            obj_pts.append(world_corners[i])

        ok, rvec, tvec = cv2.solvePnP(np.array(obj_pts, np.float64),
                                      np.array(img_pts, np.float64),
                                      self._intrinsics, self._dist_coeffs)

        if not ok:
            return None

        R_cam, _ = cv2.Rodrigues(rvec)
        T_cam = np.eye(4)
        T_cam[:3, :3], T_cam[:3, 3] = R_cam, tvec.flatten()

        try:
            return np.linalg.inv(T_cam)
        except np.linalg.LinAlgError:
            return None

    # -------------------------------------------------------------------------
    def _estimate_marker_pose(self, corners):
        """SolvePnP for a single marker."""
        model_points = np.array([
            [-0.5, 0.5, 0],
            [0.5, 0.5, 0],
            [0.5, -0.5, 0],
            [-0.5, -0.5, 0]
        ]) * MARKER_LENGTH
        ok, rvec, tvec = cv2.solvePnP(model_points, corners[0].astype(np.float64),
                                      self._intrinsics, self._dist_coeffs)
        return (rvec, tvec) if ok else (None, None)

    # -------------------------------------------------------------------------
    def _pose_is_valid(self, x, y, yaw):
        """Check pose bounds."""
        if not (POSE_MIN_MM <= x <= POSE_LIMIT_MM and POSE_MIN_MM <= y <= POSE_LIMIT_MM):
            return False
        return 0 <= yaw < 360

    # -------------------------------------------------------------------------
    def _pose_changed(self, mid, pose, tol=1.0):
        """Track whether pose meaningfully changed."""
        last = self._pose_cache.get(mid)
        if last is None:
            self._pose_cache[mid] = pose
            return True
        dx, dy = abs(pose['x'] - last['x']), abs(pose['y'] - last['y'])
        dyaw = abs((pose['w'] - last['w'] + 180) % 360 - 180)
        if dx > tol or dy > tol or dyaw > 1.0:
            self._pose_cache[mid] = pose
            return True
        return False

    # -------------------------------------------------------------------------
    def _image_cb(self, msg: Image):
        """Main image callback performing detection and publishing."""
        if self._intrinsics is None:
            return

        frame = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        gray = self._enhance_image(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        corners, ids = self._find_all_markers(gray)
        if ids is None:
            cv2.imshow("multi_aruco_pose", frame)
            cv2.waitKey(1)
            return

        if self._Tcw is None:
            self._Tcw = self._build_camera_to_world(corners, ids)
            if self._Tcw is None:
                return
            self.get_logger().info("Camera-to-world transform estimated.")

        annotated = frame.copy()
        cv2.aruco.drawDetectedMarkers(annotated, corners, ids)

        bots, crates = [], []

        for i, mid in enumerate(ids.flatten()):
            if mid in CORNER_IDS:
                continue

            rvec, tvec = self._estimate_marker_pose(corners[i])
            if rvec is None:
                continue

            Rm, _ = cv2.Rodrigues(rvec)
            Tm = np.eye(4)
            Tm[:3, :3], Tm[:3, 3] = Rm, tvec.flatten()
            Tw = self._Tcw @ Tm

            x, y = float(Tw[0, 3]), float(Tw[1, 3])
            yaw = (360.0 - R.from_matrix(Tw[:3, :3]).as_euler('zyx', degrees=True)[0]) % 360

            if not self._pose_is_valid(x, y, yaw):
                self.get_logger().warn(f"Invalid pose for marker {mid}: x={x:.1f}, y={y:.1f}, yaw={yaw:.1f}")
                continue

            pose_data = {'x': abs(x), 'y': abs(y), 'w': yaw}
            if self._pose_changed(mid, pose_data):
                self.get_logger().info(f"Marker {mid}: X={x:.1f}, Y={y:.1f}, Yaw={yaw:.1f}")

            if mid == BOT_MARKER:
                bots.append({'id': int(mid), **pose_data})   # cast to int here
            else:
                crates.append({'id': int(mid), **pose_data}) # cast to int here

            # Draw info text and axes
            cv2.putText(annotated,
                        f"ID:{int(mid)} X:{x:.1f} Y:{y:.1f} Yaw:{yaw:.1f}",
                        tuple(corners[i][0][0].astype(int)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 0), 2)
            cv2.drawFrameAxes(annotated, self._intrinsics, self._dist_coeffs, rvec, tvec, MARKER_LENGTH * 0.05)

        # --- Publish results ---
        if bots:
            msg = Poses2D()
            for d in bots:
                p = Pose2D()
                p.id = int(d['id'])      # <-- FIXED cast
                p.x = float(d['x'])
                p.y = float(d['y'])
                p.w = float(d['w'])
                msg.poses.append(p)
            self._pub_bot_pose.publish(msg)

        if crates:
            msg = Poses2D()
            for d in crates:
                p = Pose2D()
                p.id = int(d['id'])      # <-- FIXED cast
                p.x = float(d['x'])
                p.y = float(d['y'])
                p.w = float(d['w'])
                msg.poses.append(p)
            self._pub_crate_pose.publish(msg)

        cv2.imshow("multi_aruco_pose", annotated)
        cv2.waitKey(1)


# -----------------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = MultiArucoPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
