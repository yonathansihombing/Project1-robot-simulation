"""Publish TF map -> base_link from Gazebo ground-truth odometry.

This keeps RViz's RobotModel and map-frame field markers in the same TF tree,
without relying on wheel encoders for localization.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class GroundTruthTFNode(Node):
    def __init__(self):
        super().__init__("ground_truth_tf")
        self.declare_parameter("parent_frame", "map")
        self.declare_parameter("child_frame", "base_link")
        self.parent_frame = self.get_parameter("parent_frame").value
        self.child_frame = self.get_parameter("child_frame").value
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_odom, 20)
        self.get_logger().info("TF map -> base_link menggunakan /ground_truth/odom")

    def on_odom(self, msg: Odometry):
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = self.parent_frame
        tf.child_frame_id = self.child_frame
        tf.transform.translation.x = msg.pose.pose.position.x
        tf.transform.translation.y = msg.pose.pose.position.y
        tf.transform.translation.z = msg.pose.pose.position.z
        tf.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthTFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
