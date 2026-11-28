"""Node encoder_odometry: JointState roda -> tick encoder -> kecepatan roda -> /odom + TF odom->base_link."""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Empty, Float64MultiArray, Int64
from tf2_ros import TransformBroadcaster

from .core.odometry import EncoderOdometry
from .ros_helpers import now_sec, quat_to_yaw, yaw_to_quat



class EncoderOdometryNode(Node):
    def __init__(self):
        super().__init__("encoder_odometry")
        self.declare_parameter("wheel_radius", 0.0385)
        self.declare_parameter("wheel_separation", 0.143)
        self.declare_parameter("ticks_per_rev", 1024)
        self.declare_parameter("joint_left", "left_wheel_joint")
        self.declare_parameter("joint_right", "right_wheel_joint")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("min_update_dt", 0.02)   # odometri diperbarui paling cepat 50 Hz
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.odo = EncoderOdometry(g("wheel_radius"), g("wheel_separation"), int(g("ticks_per_rev")))
        self.jl, self.jr = g("joint_left"), g("joint_right")
        self.odom_frame, self.base_frame = g("odom_frame"), g("base_frame")
        self.publish_tf = bool(g("publish_tf"))
        self.min_dt = float(g("min_update_dt"))
        self.last_t = None
        self.tf_br = TransformBroadcaster(self)
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.pub_l = self.create_publisher(Int64, "/encoder/left_ticks", 10)
        self.pub_r = self.create_publisher(Int64, "/encoder/right_ticks", 10)
        self.pub_speed = self.create_publisher(Float64MultiArray, "/encoder/wheel_speed", 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 20)
        self.create_subscription(Empty, "/odometry/reset", self.on_reset, 1)
        self.create_subscription(Imu, "/imu", self.on_imu, 20)
        self.imu_yaw = None
        self.get_logger().info(
            f"encoder_odometry siap: r={g('wheel_radius')} m, b={g('wheel_separation')} m, {int(g('ticks_per_rev'))} tick/putaran, fusing IMU")

    def on_imu(self, msg: Imu):
        yaw = quat_to_yaw(msg.orientation)
        self.imu_yaw = yaw
        self.odo.set_yaw(yaw)


    def on_reset(self, _msg):
        self.odo.reset()
        self.last_t = None
        self.get_logger().info("odometri di-reset")

    def on_joints(self, msg: JointState):
        try:
            il, ir = msg.name.index(self.jl), msg.name.index(self.jr)
        except ValueError:
            self.get_logger().warn("joint roda tidak ada di /joint_states", throttle_duration_sec=5.0)
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t == 0.0:
            t = now_sec(self)
        if self.last_t is not None and t < self.last_t:   # waktu mundur (world di-reset)
            self.odo.reset()
            self.last_t = None
        if self.last_t is not None and (t - self.last_t) < self.min_dt:
            return
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        lt = self.odo.angle_to_ticks(msg.position[il])
        rt = self.odo.angle_to_ticks(msg.position[ir])
        s = self.odo.update(lt, rt, dt)

        stamp = msg.header.stamp
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x, od.pose.pose.position.y = s.x, s.y
        q = yaw_to_quat(s.yaw)
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = q[2], q[3]
        od.twist.twist.linear.x, od.twist.twist.angular.z = s.v, s.w
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.02
        cov[35] = 0.05
        od.pose.covariance = cov
        od.twist.covariance = cov
        self.pub_odom.publish(od)
        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = s.x, s.y
            tf.transform.rotation.z, tf.transform.rotation.w = q[2], q[3]
            self.tf_br.sendTransform(tf)
        a, b = Int64(), Int64()
        a.data, b.data = int(s.left_ticks), int(s.right_ticks)
        self.pub_l.publish(a)
        self.pub_r.publish(b)
        sp = Float64MultiArray()
        r = self.odo.r
        sp.data = [s.left_rad_s, s.right_rad_s, s.left_rad_s * r, s.right_rad_s * r]
        self.pub_speed.publish(sp)


def main(args=None):
    rclpy.init(args=args)
    node = EncoderOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
