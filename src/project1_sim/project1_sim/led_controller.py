"""Kontrol LED berdasarkan jarak ke kotak; semua mati di awal dan menyala saat kasus terjadi."""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String

try:
    from tf2_msgs.msg import TFMessage
    HAS_TF2_MSGS = True
except ImportError:
    TFMessage = None
    HAS_TF2_MSGS = False

from .ros_helpers import declare_field_params, field_from_params, from_json, quat_to_yaw


def _rect_distance(px: float, py: float, bx: float, by: float, yaw: float, hx: float, hy: float) -> float:
    """Jarak terdekat dari titik (px, py) ke permukaan persegi panjang berorientasi (bx, by, yaw, hx, hy)."""
    dx, dy = px - bx, py - by
    c, s = math.cos(yaw), math.sin(yaw)
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = max(abs(lx) - hx, 0.0)
    qy = max(abs(ly) - hy, 0.0)
    return math.hypot(qx, qy)


class LedControllerNode(Node):
    def __init__(self):
        super().__init__("led_controller")
        declare_field_params(self)
        self.declare_parameter("lit_position", 0.15)
        self.declare_parameter("off_position", -0.01)
        self.declare_parameter("rate", 20.0)
        self.declare_parameter("proximity_radius", 1.35)

        self.lit = float(self.get_parameter("lit_position").value)
        self.off = float(self.get_parameter("off_position").value)
        self.radius = float(self.get_parameter("proximity_radius").value)
        if self.radius <= 0:
            raise ValueError("proximity_radius harus positif")

        self.field = field_from_params(self)
        self.boxes = {
            b.color: (b.x, b.y, b.yaw, b.size_x * 0.5, b.size_y * 0.5)
            for b in self.field.boxes
        }

        self.robot_xy = None
        self.finished = False
        self.color = "off"
        self.prev = None

        self.pubs = {
            c: self.create_publisher(Float64, f"/led/{c}/cmd_pos", 10)
            for c in ("blue", "green", "red")
        }
        self.pub_status = self.create_publisher(Bool, "/led/blue/status", 10)
        self.pub_state = self.create_publisher(String, "/led/blue/state", 10)

        self.create_subscription(Odometry, "/ground_truth/odom", self.on_odom, 10)
        self.create_subscription(String, "/mission/state", self.on_mission, 10)
        self.create_subscription(String, "/mission/status", self.on_mission_status, 10)
        self.create_subscription(String, "/camera/objects", self.on_camera_objects, 10)
        if HAS_TF2_MSGS:
            self.create_subscription(TFMessage, "/gazebo/model_poses", self.on_tf, 10)
            self.create_subscription(TFMessage, "/world/p1_world/pose/info", self.on_tf, 10)
            self.create_subscription(TFMessage, "/tf", self.on_tf, 10)

        self.create_timer(1.0 / float(self.get_parameter("rate").value), self.tick)

        self.get_logger().info(
            f"LED jarak aktif (awal=OFF): radius_permukaan={self.radius:.2f} m, "
            f"boxes={ {k: (round(v[0], 2), round(v[1], 2)) for k, v in self.boxes.items()} }"
        )

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.robot_xy = (float(p.x), float(p.y))

    def on_tf(self, msg):
        for tf in msg.transforms:
            name = tf.child_frame_id.split("/")[-1].lower()
            for c in ("blue", "green"):
                if f"box_{c}" in name:
                    _, _, _, hx, hy = self.boxes.get(c, (0.0, 0.0, 0.0, 0.3, 0.15))
                    self.boxes[c] = (
                        float(tf.transform.translation.x),
                        float(tf.transform.translation.y),
                        quat_to_yaw(tf.transform.rotation),
                        hx,
                        hy,
                    )

    def on_camera_objects(self, msg: String):
        d = from_json(msg.data)
        if d and isinstance(d, dict) and "boxes" in d:
            boxes = d["boxes"]
            for c in ("blue", "green"):
                if c in boxes and boxes[c] and len(boxes[c]) >= 2:
                    _, _, prev_yaw, hx, hy = self.boxes.get(c, (0.0, 0.0, 0.0, 0.3, 0.15))
                    self.boxes[c] = (float(boxes[c][0]), float(boxes[c][1]), prev_yaw, hx, hy)

    def _apply_mission_state(self, state_str: str):
        st = state_str.strip().upper()
        if st == "FINISHED":
            self.finished = True
            self.color = "red"
        elif st in ("WAITING", "START", "NAVIGATING"):
            self.finished = False

    def on_mission(self, msg):
        self._apply_mission_state(msg.data)

    def on_mission_status(self, msg):
        d = from_json(msg.data)
        if isinstance(d, dict) and "state" in d:
            self._apply_mission_state(str(d.get("state", "")))

    def update_color(self):
        if self.finished:
            self.color = "red"
            return

        if self.robot_xy is None or not self.boxes:
            self.color = "off"
            return

        x, y = self.robot_xy
        distances = {
            name: _rect_distance(x, y, bx, by, byaw, hx, hy)
            for name, (bx, by, byaw, hx, hy) in self.boxes.items()
        }
        nearest = min(distances, key=distances.get)
        self.color = nearest if distances[nearest] <= self.radius else "off"

    def tick(self):
        self.update_color()

        if self.color != self.prev:
            self.get_logger().info(f"LED -> {self.color.upper()} (posisi={self.robot_xy})")
            self.prev = self.color

        for color, pub in self.pubs.items():
            msg = Float64()
            msg.data = self.lit if self.color == color else self.off
            pub.publish(msg)

        status = Bool()
        status.data = self.color != "off"
        self.pub_status.publish(status)

        state = String()
        state.data = self.color.upper()
        self.pub_state.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = LedControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
