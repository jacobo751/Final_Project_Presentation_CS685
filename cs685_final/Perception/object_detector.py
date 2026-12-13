#!/usr/bin/env python3
"""Detect the water bottle / milk carton and publish *virtual ArUco markers* for them.

The simulator has no real markers on these objects, so this node publishes
visualization_msgs/MarkerArray messages in the same shape detect_aruco_sim.py uses
(id, pose in the camera optical frame) with id 101 = water bottle, 102 = milk carton.
The pose is the object's top-centre, like the marker on the jam-jar lid.
grabJam.py can then be pointed at them:  ros2 param set /grab_jam marker_id 101

Run one instance per camera (marker topics are different):
  head camera    (defaults)                               -> /aruco/marker_array
  gripper camera  camera:=gripper                         -> /gripper_aruco/marker_array
A marker is only published in frames where the object is really detected, so
grabJam's "marker seen" logic keeps working.

Also (head instance) publishes the registry in the map frame:
  /objects/json   std_msgs/String JSON list, latched: [{"label","position":[x,y,z],"hits","confirmed"}]
  /objects/debug_image  boxes drawn on the colour image

Backends: backend:=hsv (default, TUNE the ranges below) or backend:=yolo (needs ultralytics).
"""
import json
import math
import sys, os

import numpy as np
import cv2
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import object_geometry as og                      # noqa: E402
from handle_detector import image_to_numpy       # noqa: E402
from handle_geometry import depth_to_meters      # noqa: E402

LABELS = {'water bottle': 101, 'milk carton': 102}

# Colour ranges (OpenCV HSV), measured on the simulator's head camera (Dec 12):
#   water bottle: black plastic (V 0-40); the grey sink is V ~95, the navy cabinets have S ~150.
#   milk carton:  blue print, median HSV (104, 185, 208); the navy cabinets are far darker (V ~45).
# The faucet and the floor tiles are as dark as the bottle, so every blob is also measured in 3D
# and must fit SIZE_DEFAULTS (map frame, metres): 'top' = highest point, 'height', 'width'.
HSV_DEFAULTS = {
    'water bottle': {'low': [0, 0, 0], 'high': [179, 90, 40], 'min_area': 120},
    'milk carton': {'low': [95, 120, 120], 'high': [120, 255, 255], 'min_area': 40},
}
SIZE_DEFAULTS = {
    # width is measured across the line of sight. Measured: bottle in the sink ~0.08; the black utensil
    # holder on the counter 0.15 (same colour and height as the bottle); milk carton 0.06.
    # 'bottom' must be at or below the counter top (0.92 m): the object stands on something. The coffee
    # machine's black spout part (bottom 1.00) otherwise looks like the bottle.
    'water bottle': {'top': [0.80, 1.15], 'bottom': [0.60, 0.97], 'height': [0.08, 0.35], 'width': [0.04, 0.11]},
    'milk carton': {'top': [0.75, 1.40], 'bottom': [0.60, 0.97], 'height': [0.05, 0.35], 'width': [0.03, 0.12]},
}


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector')
        p = self.declare_parameter
        p('camera', 'head')
        p('backend', 'hsv')
        p('process_hz', 4.0)
        p('min_hits', 4)
        p('min_range', 0.5)                   # ignore blobs this close to the camera (the robot itself)
        p('half_depth', 0.03)                 # half the objects' depth (bottle and carton are ~6-7 cm)
        p('max_range', 2.0)                   # ignore blobs further than this (sizes get unreliable;
                                              # at 2.9 m a kitchen stool passed as the bottle)
        p('log_blobs', False)                 # log every blob's 3D size (for tuning SIZE_DEFAULTS)
        p('map_frame', 'map')
        p('yolo_weights', 'yolov8s-worldv2.pt')
        p('yolo_conf', 0.25)
        for label, rg in HSV_DEFAULTS.items():
            key = label.replace(' ', '_')
            p(f'{key}_hsv_low', rg['low'])
            p(f'{key}_hsv_high', rg['high'])
            p(f'{key}_min_area', rg['min_area'])
            p(f'{key}_marker_id', LABELS[label])
            for dim, rng in SIZE_DEFAULTS[label].items():
                p(f'{key}_{dim}_range', rng)
        cam = self.get_parameter('camera').value
        if cam == 'gripper':
            color, depth, info = '/gripper_camera/image_raw', '/gripper_camera/depth/image_rect_raw', '/gripper_camera/camera_info'
            self.marker_topic, self.default_frame = '/gripper_aruco/marker_array', 'gripper_camera_color_optical_frame'
        else:
            color, depth, info = '/camera/color/image_raw', '/camera/depth/image_rect_raw', '/camera/color/camera_info'
            self.marker_topic, self.default_frame = '/aruco/marker_array', 'camera_color_optical_frame'
        for name, val in (('color_topic', color), ('depth_topic', depth), ('info_topic', info)):
            p(name, val)

        self.ids = {l: int(self.get_parameter(l.replace(' ', '_') + '_marker_id').value) for l in LABELS}
        self.sizes = {l: {dim: tuple(self.get_parameter(f"{l.replace(' ', '_')}_{dim}_range").value)
                          for dim in SIZE_DEFAULTS[l]} for l in LABELS}
        if self.get_parameter('backend').value == 'yolo':
            self.backend = og.YoloWorldBackend(list(LABELS), self.get_parameter('yolo_weights').value,
                                               self.get_parameter('yolo_conf').value)
            self.get_logger().info('YOLO-World backend')
        else:
            ranges = {}
            for label in LABELS:
                key = label.replace(' ', '_')
                ranges[label] = {'low': tuple(self.get_parameter(f'{key}_hsv_low').value),
                                 'high': tuple(self.get_parameter(f'{key}_hsv_high').value),
                                 'min_area': int(self.get_parameter(f'{key}_min_area').value)}
            self.backend = og.HsvBackend(ranges, max_blobs=6)
            self.get_logger().info('HSV backend: tune the *_hsv_low/high parameters with the debug image')
        self.registry = og.ObjectRegistry(min_hits=int(self.get_parameter('min_hits').value))
        self.K, self.depth, self.last_run = None, None, 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, info, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, depth, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, color, self.on_color, qos_profile_sensor_data)
        self.marker_pub = self.create_publisher(MarkerArray, self.marker_topic, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.json_pub = self.create_publisher(String, f'/objects/json' if cam != 'gripper' else '/objects_gripper/json', latched)
        self.debug_pub = self.create_publisher(Image, '/objects/debug_image' if cam != 'gripper' else '/objects_gripper/debug_image', 1)
        self.create_service(Trigger, '/objects/reset' if cam != 'gripper' else '/objects_gripper/reset', self.on_reset)
        self.get_logger().info(f'{cam} camera: virtual ArUco ids {self.ids} -> {self.marker_topic}')

    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_depth(self, msg):
        try:
            self.depth = depth_to_meters(image_to_numpy(msg)[0])
        except ValueError:
            pass

    def on_reset(self, _req, res):
        self.registry.reset()
        self._publish_json()
        res.success, res.message = True, 'object registry cleared'
        return res

    def on_color(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_run < 1.0 / self.get_parameter('process_hz').value:
            return
        if self.K is None or self.depth is None:
            self.get_logger().warning('waiting for camera_info and depth', throttle_duration_sec=5.0)
            return
        self.last_run = now
        image, rgb = image_to_numpy(msg)
        if image.ndim != 3:
            return
        self.backend.rgb = rgb
        detections = self.backend.detect(image)
        fx, fy, cx, cy = self.K
        frame = msg.header.frame_id or self.default_frame
        markers, seen = MarkerArray(), []
        depth = self.depth
        if depth.shape[:2] != image.shape[:2]:
            depth = cv2.resize(depth, (image.shape[1], image.shape[0]), interpolation=cv2.INTER_NEAREST)
        try:
            tf = self.tf_buffer.lookup_transform(self.get_parameter('map_frame').value, frame, Time())
        except TransformException:
            self.get_logger().warning(f'no TF {frame} -> map yet', throttle_duration_sec=5.0)
            return
        q, t = tf.transform.rotation, tf.transform.translation
        R, T = og.quat_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])
        done = set()
        for det in detections:                       # largest blobs first, several per label
            if det.label in done:
                continue
            if det.pixels is not None:
                # Measure the blob in 3D (map frame) and keep it only if its size and height fit the object.
                pts = og.blob_points(det.pixels, depth, fx, fy, cx, cy)
                m = og.measure(pts @ R.T + T, camera_xy=T[:2]) if len(pts) else None
                if m is not None and self.get_parameter('log_blobs').value:
                    self.get_logger().info(f"blob {det.label}: top {m['top']:.2f} bottom {m['bottom']:.2f} "
                                           f"height {m['height']:.2f} width {m['width']:.2f} at "
                                           f"({m['xy'][0]:.2f}, {m['xy'][1]:.2f}) fits={og.fits(m, self.sizes[det.label])}")
                if m is None or not og.fits(m, self.sizes[det.label]):
                    continue
                rng = np.hypot(m['xy'][0] - T[0], m['xy'][1] - T[1])
                if rng < self.get_parameter('min_range').value:
                    continue                         # the robot's own (black) gripper and arm
                if rng > self.get_parameter('max_range').value:
                    continue                         # too far to measure the size reliably
                # The camera sees only the near side, so move the point back along the line of sight by half
                # the object's depth: the marker goes on the centre of the top (a grab aimed at the front
                # face knocked the carton over).
                sight = np.array([m['xy'][0] - T[0], m['xy'][1] - T[1]])
                sight /= max(1e-6, float(np.hypot(*sight)))
                half = self.get_parameter('half_depth').value
                top_map = np.array([m['xy'][0] + half * sight[0], m['xy'][1] + half * sight[1], m['top']])
                xyz = tuple(R.T @ (top_map - T))     # top-centre, back in the camera frame
                self.registry.add(det.label, tuple(top_map))
            else:                                    # YOLO boxes: no pixel mask
                xyz = og.box_to_camera_xyz(det.box, depth, fx, fy, cx, cy)
                if xyz is None:
                    continue
                self.map_register(det.label, frame, xyz)
            done.add(det.label)
            seen.append((det, xyz))
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, msg.header.stamp
            m.ns, m.id, m.type, m.action = 'virtual_aruco', self.ids[det.label], Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(c) for c in xyz)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.05
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.8, 0.9, 1.0
            markers.markers.append(m)
        if markers.markers:
            self.marker_pub.publish(markers)
            self._publish_json()
        self.debug(msg.header, image, rgb, seen)

    def map_register(self, label, frame, xyz):
        try:
            tf = self.tf_buffer.lookup_transform(self.get_parameter('map_frame').value, frame, Time())
        except TransformException:
            return
        pt = PointStamped()
        pt.header.frame_id = frame
        pt.point.x, pt.point.y, pt.point.z = (float(c) for c in xyz)
        q = do_transform_point(pt, tf).point
        if 0.3 < q.z < 2.0:                               # ignore floor / ceiling false hits
            self.registry.add(label, (q.x, q.y, q.z))

    def _publish_json(self):
        text = json.dumps(self.registry.as_list())
        if text != getattr(self, '_last', None):
            self._last = text
            self.json_pub.publish(String(data=text))

    def debug(self, header, image, rgb, seen):
        if self.debug_pub.get_subscription_count() == 0:
            return
        bgr = image[:, :, ::-1].copy() if rgb else image.copy()
        for det, xyz in seen:
            x0, y0, x1, y1 = det.box
            cv2.rectangle(bgr, (x0, y0), (x1, y1), (0, 255, 255), 2)
            cv2.putText(bgr, f'{det.label} {xyz[2]:.2f}m id{self.ids[det.label]}', (x0, max(12, y0 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        out = Image()
        out.header, out.height, out.width, out.encoding = header, bgr.shape[0], bgr.shape[1], 'bgr8'
        out.step, out.data = bgr.shape[1] * 3, bgr.tobytes()
        self.debug_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
