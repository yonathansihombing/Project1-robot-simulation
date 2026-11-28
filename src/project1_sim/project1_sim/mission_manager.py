"""Node mission_manager: status misi (WAITING, START, NAVIGATING, OBSTACLE_AVOIDANCE, OBJECT_DETECTED,
SAFE_STOP, FINISHED), izin gerak (/mission/enable) dan penilaian gerbang."""
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from .core.mission import GateTracker, MissionParams, MissionStateMachine
from .ros_helpers import declare_field_params, field_from_params, from_json, now_sec, to_json


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__("mission_manager")
        declare_field_params(self)
        d = self.declare_parameter
        d("ready_hold", 1.0)
        d("start_delay", 2.0)
        d("object_hold", 1.0)
        d("avoid_hold", 1.0)
        d("require_camera", True)
        d("require_obstacle", False)
        d("robot_half_width", 0.075)
        d("rate", 10.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.field = field_from_params(self)
        self.sm = MissionStateMachine(MissionParams(float(g("ready_hold")), float(g("start_delay")),
                                                    float(g("object_hold")), float(g("avoid_hold"))))
        self.gates = GateTracker(self.field.gates, self.field.ball_radius, float(g("robot_half_width")))
        self.require_camera = bool(g("require_camera"))
        self.require_obstacle = bool(g("require_obstacle"))
        self.nav_state = "IDLE"
        self.obst_ok = False
        self.pose_t = None
        self.cam_ok_t = None
        self.cam_ok = False
        self.conf = {"blue": False, "green": False}
        self.gt_t = None
        self.pub_status = self.create_publisher(String, "/mission/status", 10)
        self.pub_state = self.create_publisher(String, "/mission/state", 10)
        self.pub_enable = self.create_publisher(Bool, "/mission/enable", 10)
        self.pub_nav_reset = self.create_publisher(Empty, "/navigation/reset", 1)
        self.pub_odo_reset = self.create_publisher(Empty, "/odometry/reset", 1)
        self.pub_loc_reset = self.create_publisher(Empty, "/localization/reset", 1)
        self.create_subscription(String, "/navigation/status", self.on_nav, 10)
        self.create_subscription(String, "/obstacle/status", self.on_obst, 10)
        self.create_subscription(String, "/camera/detection", self.on_det, 10)
        self.create_subscription(PoseStamped, "/localization/pose", self.on_loc, 10)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, 10)
        self.create_service(Trigger, "/mission/reset", self.on_reset)
        self.create_timer(1.0 / float(g("rate")), self.tick)
        self.prev_state = None
        self.get_logger().info(f"mission_manager siap: {len(self.field.gates)} gerbang")

    def on_nav(self, m: String):
        d = from_json(m.data)
        if d:
            self.nav_state = d.get("state", "IDLE")

    def on_obst(self, m: String):
        d = from_json(m.data)
        self.obst_ok = bool(d and d.get("valid"))

    def on_det(self, m: String):
        d = from_json(m.data)
        if not d:
            return
        self.cam_ok, self.cam_ok_t = bool(d.get("image_ok")), now_sec(self)
        self.conf = {c: bool((d.get(c) or {}).get("confirmed")) for c in ("blue", "green")} if self.cam_ok else \
            {"blue": False, "green": False}

    def on_loc(self, m: PoseStamped):
        self.pose_t = now_sec(self)
        if self.gt_t is None or now_sec(self) - self.gt_t > 1.0:   # pakai ground truth bila ada (hanya untuk penilaian)
            self.gates.update(m.pose.position.x, m.pose.position.y)

    def on_gt(self, m: Odometry):
        self.gt_t = now_sec(self)
        # Ground-truth Gazebo menjadi sumber pose aktif saat localization berbasis lidar dimatikan.
        self.pose_t = self.gt_t
        self.gates.update(m.pose.pose.position.x, m.pose.pose.position.y)

    def on_reset(self, _req, resp):
        self.sm.reset()
        self.gates.reset()
        for p in (self.pub_nav_reset, self.pub_odo_reset, self.pub_loc_reset):
            p.publish(Empty())
        resp.success, resp.message = True, "misi di-reset"
        self.get_logger().info("misi di-reset")
        return resp

    def tick(self):
        now = now_sec(self)
        pose_ok = self.pose_t is not None and (now - self.pose_t) < 1.0
        cam_fresh = self.cam_ok_t is not None and (now - self.cam_ok_t) < 2.5 and self.cam_ok
        ready = pose_ok and (self.obst_ok or not self.require_obstacle) and (cam_fresh or not self.require_camera)
        conf = self.conf if cam_fresh else {"blue": False, "green": False}
        state = self.sm.update(now, ready, self.nav_state, conf)
        if state != self.prev_state:
            self.get_logger().info(f"STATUS MISI: {state}  (gerbang {self.gates.passed_count}/{len(self.field.gates)})")
            self.prev_state = state
        e = Bool()
        e.data = bool(self.sm.enable)
        self.pub_enable.publish(e)
        s = String()
        s.data = state
        self.pub_state.publish(s)
        st = String()
        st.data = to_json({
            "state": state, "nav_state": self.nav_state,
            "object": self.sm.object_color if state == "OBJECT_DETECTED" else "",
            "gates_passed": self.gates.passed_count, "gates_total": len(self.field.gates),
            "gates": {str(k): {"passed": r.passed, "offset_m": round(r.lateral_offset, 3),
                               "free_margin_m": round(r.free_margin, 3)} for k, r in self.gates.results.items()}})
        self.pub_status.publish(st)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
