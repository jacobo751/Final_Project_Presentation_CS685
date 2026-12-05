#!/usr/bin/env python3
"""Publish odom -> base_link from /odom, without the driver's map -> odom.

With broadcast_odom_tf=True the Stretch MuJoCo driver also re-sends an
identity map -> odom on /tf_static every cycle. tf2 replaces a frame's
dynamic history whenever a static transform for it arrives, so that message
keeps erasing the map -> odom published by SLAM Toolbox or AMCL, causing
"extrapolation" lookups and overwriting AMCL's correction with identity.

cs685_nav therefore starts the driver with broadcast_odom_tf=False and
publishes the two transforms that flag also controlled:
  - odom -> base_link, copied from each /odom message with its own stamp
  - base_link -> base_footprint (identity, static), used by SLAM and AMCL
Only the localization source (SLAM Toolbox or AMCL) publishes map -> odom.
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


class OdomTfPublisher(Node):
    def __init__(self):
        super().__init__("cs685_odom_tf")
        base_frame = self.declare_parameter("base_frame", "base_link").value
        footprint_frame = self.declare_parameter(
            "footprint_frame", "base_footprint").value
        self.broadcaster = TransformBroadcaster(self)

        # Sent once at startup (latched) so AMCL and SLAM find it with
        # their first scan; static transforms ignore the stamp.
        self.static_broadcaster = StaticTransformBroadcaster(self)
        footprint = TransformStamped()
        footprint.header.stamp = self.get_clock().now().to_msg()
        footprint.header.frame_id = base_frame
        footprint.child_frame_id = footprint_frame
        footprint.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(footprint)

        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.get_logger().info("Publishing odom -> base_link from /odom")

    def on_odom(self, odom):
        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = odom.pose.pose.position.x
        transform.transform.translation.y = odom.pose.pose.position.y
        transform.transform.translation.z = odom.pose.pose.position.z
        transform.transform.rotation = odom.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = OdomTfPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
