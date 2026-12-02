"""Detect ArUco rack markers in the front camera image and publish the closest one.

Subscribes:  /camera/front/image_raw (sensor_msgs/Image, rgb8), /camera/front/camera_info
Publishes:   /rack_marker/pose        geometry_msgs/PoseStamped  marker pose in the camera optical frame
             /rack_marker/id          std_msgs/Int32             id of that marker
             /detected_dock_pose      geometry_msgs/PoseStamped  the same marker as a Nav2 dock pose: x axis
                                      points into the rack (the direction the robot drives to dock), z up.
                                      Read by opennav_docking's SimpleChargingDock.
             /rack_marker/debug_image sensor_msgs/Image          camera image with the marker outlined

Camera optical frame: x right, y down, z forward, so pose.position.x > 0 means the marker is to
the right of the image centre and pose.position.z is the distance along the optical axis.
No cv_bridge needed: the image is read straight from the message buffer.

Ignition Gazebo notes:
  - marker_size is the black square (0.20 m): the texture is a 400 px marker with a 50 px white margin
    on a 0.25 m plate.
  - Box UV orientation can mirror the texture, so a mirrored marker is accepted too (allow_mirrored).
  - If /camera/front/camera_info is not received, intrinsics are built from the image size and hfov.
"""
import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32


def make_detector(dict_name):
    """Return detect(gray) -> (corners, ids) that works on OpenCV 4.5 (Ubuntu 22.04) and 4.7+."""
    aruco = cv2.aruco
    dict_id = getattr(aruco, dict_name)
    if hasattr(aruco, 'ArucoDetector'):
        detector = aruco.ArucoDetector(aruco.getPredefinedDictionary(dict_id),
                                       aruco.DetectorParameters())

        def detect(gray):
            corners, ids, _ = detector.detectMarkers(gray)
            return corners, ids
    else:
        dictionary = aruco.Dictionary_get(dict_id)
        params = aruco.DetectorParameters_create()

        def detect(gray):
            corners, ids, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
            return corners, ids
    return detect


def rotation_to_quaternion(R):
    """3x3 rotation matrix to (x, y, z, w)."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


# Marker axes (x right, y up, z towards the viewer) -> Nav2 dock axes (x into the rack, y left, z up).
# Columns are the dock x, y and z axes written in marker coordinates.
MARKER_TO_DOCK = np.array([[0.0, -1.0, 0.0],
                           [0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0]])


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')
        self.declare_parameter('image_topic', '/camera/front/image_raw')
        self.declare_parameter('info_topic', '/camera/front/camera_info')
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('marker_size', 0.20)   # metres, black square edge incl. its frame
        self.declare_parameter('hfov', 1.2)           # rad, fallback when no camera_info arrives
        self.declare_parameter('allow_mirrored', True)
        self.declare_parameter('target_id', -1)       # -1 accepts any id

        self.marker_size = self.get_parameter('marker_size').value
        self.target_id = self.get_parameter('target_id').value
        self.detect = make_detector(self.get_parameter('dictionary').value)

        self.hfov = self.get_parameter('hfov').value
        self.allow_mirrored = self.get_parameter('allow_mirrored').value
        self.K = None
        self.D = None
        self.K_from_info = False
        s = self.marker_size / 2.0
        self.obj_points = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)

        self.pose_pub = self.create_publisher(PoseStamped, '/rack_marker/pose', 10)
        self.id_pub = self.create_publisher(Int32, '/rack_marker/id', 10)
        self.dock_pub = self.create_publisher(PoseStamped, '/detected_dock_pose', 10)
        self.debug_pub = self.create_publisher(Image, '/rack_marker/debug_image', 1)
        self.create_subscription(CameraInfo, self.get_parameter('info_topic').value,
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.on_image, qos_profile_sensor_data)
        self.get_logger().info('aruco_detector ready, waiting for camera_info and images')

    def on_info(self, msg):
        if not self.K_from_info and msg.k[0] > 0.0:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)
            self.K_from_info = True
            self.get_logger().info(f'camera intrinsics received, fx={self.K[0, 0]:.1f}')

    def fallback_intrinsics(self, width, height):
        fx = (width / 2.0) / math.tan(self.hfov / 2.0)
        self.K = np.array([[fx, 0.0, width / 2.0], [0.0, fx, height / 2.0], [0.0, 0.0, 1.0]])
        self.D = np.zeros(5)
        self.get_logger().warn(
            f'no camera_info yet, using hfov={self.hfov} rad (fx={fx:.1f}); it is replaced when camera_info arrives',
            throttle_duration_sec=10.0)

    def detect_any(self, gray):
        """Detect markers; if none, retry on the mirrored image and map the corners back."""
        corners, ids = self.detect(gray)
        if ids is not None and len(ids):
            return corners, ids
        if not self.allow_mirrored:
            return corners, ids
        corners, ids = self.detect(cv2.flip(gray, 1))
        if ids is None or not len(ids):
            return corners, ids
        w = gray.shape[1]
        fixed = []
        for c in corners:
            p = c.reshape(4, 2).copy()
            p[:, 0] = (w - 1) - p[:, 0]
            fixed.append(p[[1, 0, 3, 2]].reshape(1, 4, 2))   # restore TL, TR, BR, BL order on screen
        return fixed, ids

    def on_image(self, msg):
        if self.K is None:
            self.fallback_intrinsics(msg.width, msg.height)
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'unsupported encoding {msg.encoding}', throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        code = cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY
        gray = cv2.cvtColor(img, code)

        corners, ids = self.detect_any(gray)
        self.target_id = self.get_parameter('target_id').value   # can be changed while running
        best = None
        if ids is not None:
            for c, marker_id in zip(corners, ids.flatten()):
                if self.target_id >= 0 and marker_id != self.target_id:
                    continue
                pts = c.reshape(4, 2).astype(np.float32)
                ok, rvec, tvec = cv2.solvePnP(self.obj_points, pts, self.K, self.D,
                                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok:
                    continue
                dist = float(tvec[2])
                if dist > 0 and (best is None or dist < best[0]):
                    best = (dist, int(marker_id), rvec, tvec, pts)

        if best is not None:
            _, marker_id, rvec, tvec, pts = best
            R, _ = cv2.Rodrigues(rvec)
            qx, qy, qz, qw = rotation_to_quaternion(R)
            out = PoseStamped()
            out.header = msg.header
            out.pose.position.x = float(tvec[0])
            out.pose.position.y = float(tvec[1])
            out.pose.position.z = float(tvec[2])
            out.pose.orientation.x, out.pose.orientation.y = qx, qy
            out.pose.orientation.z, out.pose.orientation.w = qz, qw
            self.pose_pub.publish(out)
            self.id_pub.publish(Int32(data=marker_id))

            # Same marker as a dock pose for the Nav2 docking server (rotation only, same origin).
            dock = PoseStamped()
            dock.header = msg.header
            dock.pose.position = out.pose.position
            qx, qy, qz, qw = rotation_to_quaternion(R @ MARKER_TO_DOCK)
            dock.pose.orientation.x, dock.pose.orientation.y = qx, qy
            dock.pose.orientation.z, dock.pose.orientation.w = qz, qw
            self.dock_pub.publish(dock)

        if self.debug_pub.get_subscription_count() > 0:
            vis = img.copy()
            if best is not None:
                poly = best[4].astype(np.int32).reshape(-1, 1, 2)
                cv2.polylines(vis, [poly], True, (0, 255, 0), 2)
                cv2.putText(vis, f'id {best[1]}  {best[0]:.2f} m', (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            dbg = Image()
            dbg.header = msg.header
            dbg.height, dbg.width = vis.shape[:2]
            dbg.encoding = msg.encoding
            dbg.step = dbg.width * 3
            dbg.data = vis.tobytes()
            self.debug_pub.publish(dbg)


def main():
    rclpy.init()
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
