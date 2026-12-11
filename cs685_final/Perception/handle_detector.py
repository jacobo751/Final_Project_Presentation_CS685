#!/usr/bin/env python3
"""ROS 2 node: find drawer and cabinet-door handles with the head camera.

Run it like grabJam.py (a plain script, after the simulator is up):

    python3 handle_detector.py --ros-args -p use_sim_time:=true

Subscribes (override with -p name:=value):
    color_topic  /camera/color/image_raw
    depth_topic  /camera/depth/image_rect_raw      (same remap the ArUco node uses)
    info_topic   /camera/color/camera_info

Publishes:
    /handles/json          std_msgs/String  JSON list, latched.  One entry per confirmed handle:
                           {"id", "kind": "drawer"|"door", "position": [x,y,z] (map),
                            "bar_axis": [..], "normal": [..] (points out of the cabinet), "hits"}
    /handles/markers       visualization_msgs/MarkerArray   (add it in RViz)
    /handles/debug_image   sensor_msgs/Image (bgr8)         (open in rqt_image_view to tune colours)

Service:
    /handles/reset         std_srvs/Trigger                 forget everything seen so far

Tuning without restarting:  ros2 param set /handle_detector hsv_low "[10,60,60]"
"""

import json

import cv2
import numpy as np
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

import handle_geometry as hg


def image_to_numpy(msg):
    """sensor_msgs/Image -> (array, is_rgb).  No cv_bridge needed."""
    enc = msg.encoding
    if enc in ('rgb8', 'bgr8'):
        dtype, ch = np.uint8, 3
    elif enc in ('rgba8', 'bgra8'):
        dtype, ch = np.uint8, 4
    elif enc in ('mono8', '8UC1'):
        dtype, ch = np.uint8, 1
    elif enc in ('16UC1', 'mono16'):
        dtype, ch = np.uint16, 1
    elif enc == '32FC1':
        dtype, ch = np.float32, 1
    else:
        raise ValueError(f'unsupported image encoding {enc!r}')
    item = np.dtype(dtype).itemsize
    # msg.data is bytes, array.array('B') or a numpy array depending on the rclpy version;
    # all of them support the buffer protocol.
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    rows = np.ascontiguousarray(rows[:, :msg.width * ch * item])
    arr = rows.view(dtype).reshape(msg.height, msg.width, ch)
    if ch == 4:
        arr = np.ascontiguousarray(arr[:, :, :3])
    if ch == 1:
        arr = arr[:, :, 0]
    return arr, enc in ('rgb8', 'rgba8')


class HandleDetector(Node):
    def __init__(self):
        super().__init__('handle_detector')
        p = self.declare_parameter
        p('color_topic', '/camera/color/image_raw')
        p('depth_topic', '/camera/depth/image_rect_raw')
        p('info_topic', '/camera/color/camera_info')
        p('map_frame', 'map')
        p('hsv_low', list(hg.DEFAULT_HSV_LOW))
        p('hsv_high', list(hg.DEFAULT_HSV_HIGH))
        p('min_area', 25)                 # pixels
        p('min_elongation', 2.5)          # length / thickness
        p('depth_min', 0.25)              # metres from the camera
        p('depth_max', 3.0)
        p('z_min', 0.05)                  # keep handles between these map heights:
        p('z_max', 0.90)                  # below the counter top = "lower cabinets/drawers"
        p('merge_radius', 0.10)           # detections closer than this are the same handle
        p('min_hits', 5)                  # detections needed before a handle is reported
        p('process_hz', 4.0)
        p('snap_normal_to_axes', True)    # kitchen fronts are axis aligned
        p('publish_debug', True)

        self.K = None
        self.depth = None
        self.tracks = []
        self.next_id = 0
        self.last_run = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, self.get_parameter('info_topic').value,
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('depth_topic').value,
                                 self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('color_topic').value,
                                 self.on_color, qos_profile_sensor_data)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.json_pub = self.create_publisher(String, '/handles/json', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/handles/markers', 10)
        self.debug_pub = self.create_publisher(Image, '/handles/debug_image', 1)
        self.create_service(Trigger, '/handles/reset', self.on_reset)
        self.get_logger().info('Handle detector ready. Point the head at the cabinets '
                               '(see GUIDE.md step 4) and watch /handles/debug_image.')

    # ------------------------------------------------------------ inputs
    def on_info(self, msg):
        self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])      # fx, fy, cx, cy

    def on_depth(self, msg):
        try:
            self.depth, _ = image_to_numpy(msg)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)

    def on_reset(self, _request, response):
        self.tracks.clear()
        self.publish([])
        response.success = True
        response.message = 'Forgot all handles.'
        return response

    # ------------------------------------------------------------ detection
    def on_color(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_run < 1.0 / self.get_parameter('process_hz').value:
            return
        if self.K is None or self.depth is None:
            self.get_logger().warning('Waiting for camera_info and depth image...',
                                      throttle_duration_sec=5.0)
            return
        self.last_run = now

        try:
            image, rgb = image_to_numpy(msg)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return
        depth = hg.depth_to_meters(self.depth)
        if depth.shape != image.shape[:2]:
            depth = cv2.resize(depth, (image.shape[1], image.shape[0]),
                               interpolation=cv2.INTER_NEAREST)

        gp = self.get_parameter
        fx, fy, cx, cy = self.K
        mask = hg.brass_mask(image, tuple(gp('hsv_low').value), tuple(gp('hsv_high').value), rgb)
        cands = hg.find_handles(
            image, depth, fx, fy, cx, cy, rgb=rgb, mask=mask,
            min_area=gp('min_area').value, min_elongation=gp('min_elongation').value,
            depth_range=(gp('depth_min').value, gp('depth_max').value))

        observations = self.to_map(cands, msg.header.frame_id)
        for obs in observations:
            self.update_tracks(obs)
        self.publish(self.confirmed())

        if gp('publish_debug').value:
            bgr = image[:, :, ::-1] if rgb else image
            self.publish_debug(msg.header, hg.annotate(np.ascontiguousarray(bgr), mask, cands))

    def to_map(self, cands, camera_frame):
        """Camera-frame candidates -> map-frame observations (filtered by height)."""
        if not cands:
            return []
        map_frame = self.get_parameter('map_frame').value
        try:
            tf = self.tf_buffer.lookup_transform(map_frame, camera_frame, Time())
        except TransformException as exc:
            self.get_logger().warning(f'No TF {camera_frame} -> {map_frame}: {exc}',
                                      throttle_duration_sec=5.0)
            return []

        def conv(xyz):
            pt = PointStamped()
            pt.header.frame_id = camera_frame
            pt.point.x, pt.point.y, pt.point.z = (float(c) for c in xyz)
            q = do_transform_point(pt, tf).point
            return np.array([q.x, q.y, q.z])

        cam_origin = conv((0.0, 0.0, 0.0))
        z_min, z_max = self.get_parameter('z_min').value, self.get_parameter('z_max').value
        out = []
        for c in cands:
            pos = conv(c.xyz_cam)
            if not (z_min <= pos[2] <= z_max):
                continue
            ang = np.radians(c.angle_deg)
            along = conv(np.array(c.xyz_cam) + 0.05 * np.array([np.cos(ang), np.sin(ang), 0.0]))
            axis = along - pos
            axis /= (np.linalg.norm(axis) or 1.0)
            to_cam = cam_origin[:2] - pos[:2]
            if self.get_parameter('snap_normal_to_axes').value:
                to_cam = np.array(hg.snap_to_axis(tuple(to_cam)))
            normal = np.array([to_cam[0], to_cam[1], 0.0])
            normal /= (np.linalg.norm(normal) or 1.0)
            # Classify in the MAP frame: a bar lying flat is a drawer pull.
            kind = 'drawer' if abs(axis[2]) < 0.5 else 'door'
            out.append({'pos': pos, 'axis': axis, 'normal': normal, 'kind': kind})
        return out

    # ------------------------------------------------------------ tracking
    def update_tracks(self, obs):
        radius = self.get_parameter('merge_radius').value
        best, best_d = None, radius
        for t in self.tracks:
            d = float(np.linalg.norm(t['pos'] - obs['pos']))
            if d < best_d:
                best, best_d = t, d
        if best is None:
            self.tracks.append({'id': self.next_id, 'hits': 1, **obs})
            self.next_id += 1
            return
        best['hits'] += 1
        a = 1.0 / min(best['hits'], 30)            # running mean, then slow adaptation
        for key in ('pos', 'axis', 'normal'):
            best[key] = best[key] + a * (obs[key] - best[key])
        for key in ('axis', 'normal'):
            best[key] = best[key] / (np.linalg.norm(best[key]) or 1.0)

    def confirmed(self):
        need = self.get_parameter('min_hits').value
        return [t for t in self.tracks if t['hits'] >= need]

    # ------------------------------------------------------------ outputs
    def publish(self, tracks):
        payload = [{'id': t['id'], 'kind': t['kind'],
                    'position': [round(float(c), 3) for c in t['pos']],
                    'bar_axis': [round(float(c), 3) for c in t['axis']],
                    'normal': [round(float(c), 3) for c in t['normal']],
                    'hits': t['hits']} for t in tracks]
        text = json.dumps(payload)
        if text != getattr(self, '_last_json', None):
            self._last_json = text
            self.json_pub.publish(String(data=text))
            self.get_logger().info(f'{len(payload)} confirmed handle(s): ' + ', '.join(
                f'#{h["id"]} {h["kind"]} @ ({h["position"][0]:.2f}, {h["position"][1]:.2f}, '
                f'{h["position"][2]:.2f})' for h in payload), throttle_duration_sec=2.0)

        frame = self.get_parameter('map_frame').value
        markers = MarkerArray()
        wipe = Marker()
        wipe.action = Marker.DELETEALL
        markers.markers.append(wipe)
        for t in tracks:
            colour = (0.1, 0.9, 0.2) if t['kind'] == 'drawer' else (1.0, 0.55, 0.0)
            for offset, mtype in ((0, Marker.SPHERE), (1, Marker.TEXT_VIEW_FACING)):
                m = Marker()
                m.header.frame_id = frame
                m.ns = 'handles'
                m.id = 2 * t['id'] + offset
                m.type = mtype
                m.action = Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(c) for c in t['pos'])
                m.pose.position.z += 0.0 if offset == 0 else 0.08
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.05 if offset == 0 else 0.06
                m.color.r, m.color.g, m.color.b = colour
                m.color.a = 1.0
                if offset:
                    m.text = f'{t["kind"]} #{t["id"]}'
                markers.markers.append(m)
        self.marker_pub.publish(markers)

    def publish_debug(self, header, bgr):
        img = Image()
        img.header = header
        img.height, img.width = bgr.shape[:2]
        img.encoding = 'bgr8'
        img.step = img.width * 3
        img.data = bgr.tobytes()
        self.debug_pub.publish(img)


def main(args=None):
    rclpy.init(args=args)
    node = HandleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
