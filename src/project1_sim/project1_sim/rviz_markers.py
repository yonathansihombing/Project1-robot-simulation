"""Node rviz_markers: marker lapangan (bola, gerbang, kotak, dock, garis), jalur waypoint, dan panel status misi."""
import math

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

try:
    from tf2_msgs.msg import TFMessage
    HAS_TF2_MSGS = True
except ImportError:
    TFMessage = None
    HAS_TF2_MSGS = False

from .ros_helpers import LATCHED_QOS, declare_field_params, field_from_params, from_json, quat_to_yaw

RGB = {"red": (0.9, 0.1, 0.1), "green": (0.0, 0.8, 0.1), "blue": (0.0, 0.2, 1.0), "gray": (0.6, 0.6, 0.6),
       "black": (0.05, 0.05, 0.05), "yellow": (1.0, 0.85, 0.0), "orange": (1.0, 0.5, 0.0), "magenta": (0.9, 0.0, 0.9),
       "cyan": (0.0, 0.85, 1.0)}


def _mk(ns, i, typ, rgb, a=1.0, frame="map"):
    m = Marker()
    m.header.frame_id = frame
    m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
    m.pose.orientation.w = 1.0
    # ROS 2 generated ColorRGBA setters require Python float (not int).
    m.color.r = float(rgb[0])
    m.color.g = float(rgb[1])
    m.color.b = float(rgb[2])
    m.color.a = float(a)
    return m


class RvizMarkersNode(Node):
    def __init__(self):
        super().__init__("rviz_markers")
        declare_field_params(self)
        self.f = field_from_params(self)
        self.pub_field = self.create_publisher(MarkerArray, "/field/markers", LATCHED_QOS)
        self.pub_path = self.create_publisher(Path, "/mission/path", LATCHED_QOS)
        self.pub_dyn = self.create_publisher(MarkerArray, "/mission/markers", 10)
        self.mission, self.led, self.led_color, self.det, self.nav = {}, False, "OFF", {}, {}

        # Peta objek yang dapat berpindah secara real-time dari Gazebo
        self.box_poses = {b.color: (b.x, b.y, b.yaw) for b in self.f.boxes}
        self.gate_lefts = {g.id: (g.left[0], g.left[1]) for g in self.f.gates}
        self.gate_rights = {g.id: (g.right[0], g.right[1]) for g in self.f.gates}

        self.create_subscription(String, "/mission/status", lambda m: setattr(self, "mission", from_json(m.data) or {}), 10)
        self.create_subscription(Bool, "/led/blue/status", lambda m: setattr(self, "led", bool(m.data)), 10)
        self.create_subscription(String, "/led/blue/state", lambda m: setattr(self, "led_color", m.data.strip().upper()), 10)
        self.create_subscription(String, "/camera/detection", lambda m: setattr(self, "det", from_json(m.data) or {}), 10)
        self.create_subscription(String, "/navigation/status", lambda m: setattr(self, "nav", from_json(m.data) or {}), 10)
        self.create_subscription(String, "/camera/objects", self.on_camera_objects, 10)

        if HAS_TF2_MSGS:
            self.create_subscription(TFMessage, "/gazebo/model_poses", self.on_tf, 10)
            self.create_subscription(TFMessage, "/world/p1_world/pose/info", self.on_tf, 10)
            self.create_subscription(TFMessage, "/tf", self.on_tf, 10)

        self.publish_static()
        self.create_timer(0.2, self.publish_field_markers)
        self.create_timer(0.5, self.publish_dynamic)
        self.get_logger().info("rviz_markers siap: pelacakan real-time objek Gazebo aktif")

    def on_tf(self, msg):
        updated = False
        for tf in msg.transforms:
            name = tf.child_frame_id.split("/")[-1].lower()
            tx = float(tf.transform.translation.x)
            ty = float(tf.transform.translation.y)
            yaw = quat_to_yaw(tf.transform.rotation)
            if "box_blue" in name or name == "box_blue":
                self.box_poses["blue"] = (tx, ty, yaw)
                updated = True
            elif "box_green" in name or name == "box_green":
                self.box_poses["green"] = (tx, ty, yaw)
                updated = True
            elif "gate" in name:
                # Contoh: gate1_left_green, gate10_right_red (startswith agar gate1 tidak menimpa gate10)
                for g in self.f.gates:
                    gid = g.id
                    if name.startswith(f"gate{gid}_left"):
                        self.gate_lefts[gid] = (tx, ty)
                        updated = True
                    elif name.startswith(f"gate{gid}_right"):
                        self.gate_rights[gid] = (tx, ty)
                        updated = True
        if updated:
            self.publish_field_markers()

    def on_camera_objects(self, msg: String):
        d = from_json(msg.data)
        if not d or not isinstance(d, dict):
            return
        updated = False
        boxes = d.get("boxes", {})
        for c in ("blue", "green"):
            if c in boxes and boxes[c] and len(boxes[c]) >= 2:
                prev_yaw = self.box_poses.get(c, (0, 0, 0))[2]
                self.box_poses[c] = (float(boxes[c][0]), float(boxes[c][1]), prev_yaw)
                updated = True
        gates = d.get("gates", {})
        for gid_str, gdata in gates.items():
            try:
                gid = int(gid_str)
                if "left" in gdata:
                    self.gate_lefts[gid] = (float(gdata["left"][0]), float(gdata["left"][1]))
                    updated = True
                if "right" in gdata:
                    self.gate_rights[gid] = (float(gdata["right"][0]), float(gdata["right"][1]))
                    updated = True
            except (ValueError, KeyError):
                pass
        if updated:
            self.publish_field_markers()

    def publish_field_markers(self):
        f = self.f
        arr = MarkerArray()
        d = f.ball_radius * 2
        i = 0
        for idx, g in enumerate(f.gates):
            lx, ly = self.gate_lefts.get(g.id, g.left)
            rx, ry = self.gate_rights.get(g.id, g.right)
            for (x, y), col in (((lx, ly), g.left_color), ((rx, ry), g.right_color)):
                i += 1
                m = _mk("balls", i, Marker.SPHERE, RGB[col], 0.95)
                m.pose.position = Point(x=float(x), y=float(y), z=f.ball_radius)
                m.scale.x = m.scale.y = m.scale.z = d
                arr.markers.append(m)

            # Garis penuh penghubung bola merah dan hijau + panah arah mengarah ke tengah gate selanjutnya
            m = _mk("gates", g.id, Marker.LINE_LIST, RGB["yellow"])
            m.scale.x = 0.03
            z = 0.02
            m.points = [Point(x=float(lx), y=float(ly), z=z), Point(x=float(rx), y=float(ry), z=z)]
            arr.markers.append(m)

            cx, cy = (lx + rx) / 2.0, (ly + ry) / 2.0
            if idx + 1 < len(f.gates):
                ng = f.gates[idx + 1]
                nlx, nly = self.gate_lefts.get(ng.id, ng.left)
                nrx, nry = self.gate_rights.get(ng.id, ng.right)
                nx, ny = (nlx + nrx) / 2.0 - cx, (nly + nry) / 2.0 - cy
            elif "blue" in self.box_poses:
                bx, by, _ = self.box_poses["blue"]
                blue_b = next((b for b in f.boxes if b.color == "blue"), None)
                side_off = (blue_b.size_x * 0.5 + 0.70) if blue_b is not None else 0.90
                nx, ny = float(bx) + side_off - cx, float(by) - cy
            else:
                nx, ny = float(f.finish[0]) - cx, float(f.finish[1]) - cy
            yaw_gate = math.atan2(ny, nx) if math.hypot(nx, ny) > 1e-6 else math.atan2(rx - lx, -(ry - ly))
            ar = _mk("gate_arrows", g.id, Marker.ARROW, RGB["yellow"], 0.95)
            ar.pose.position = Point(x=float(cx - 0.25 * math.cos(yaw_gate)), y=float(cy - 0.25 * math.sin(yaw_gate)), z=0.05)
            ar.pose.orientation.z = math.sin(yaw_gate / 2.0)
            ar.pose.orientation.w = math.cos(yaw_gate / 2.0)
            ar.scale.x, ar.scale.y, ar.scale.z = 0.65, 0.14, 0.14
            arr.markers.append(ar)

            t = _mk("gate_labels", g.id, Marker.TEXT_VIEW_FACING, (1, 1, 1))
            t.pose.position = Point(x=float(cx), y=float(cy), z=0.95)
            t.scale.z = 0.35
            t.text = f"G{g.id}"
            arr.markers.append(t)

        for k, b in enumerate(f.boxes):
            bx, by, byaw = self.box_poses.get(b.color, (b.x, b.y, b.yaw))
            m = _mk("boxes", k, Marker.CUBE, RGB[b.color], 0.9)
            h = f.box_height
            m.pose.position = Point(x=float(bx), y=float(by), z=h / 2.0)
            m.pose.orientation.z, m.pose.orientation.w = math.sin(byaw / 2.0), math.cos(byaw / 2.0)
            m.scale.x, m.scale.y, m.scale.z = b.size_x, b.size_y, h
            arr.markers.append(m)

        # Panah tambahan: START -> G1, box biru -> box hijau, box hijau -> FINISH (real-time)
        nav_links = []
        if f.gates:
            g1 = f.gates[0]
            g1lx, g1ly = self.gate_lefts.get(g1.id, g1.left)
            g1rx, g1ry = self.gate_rights.get(g1.id, g1.right)
            nav_links.append((0, (f.start[0], f.start[1]), ((g1lx + g1rx) / 2.0, (g1ly + g1ry) / 2.0)))
        if "blue" in self.box_poses and "green" in self.box_poses:
            bx, by, _ = self.box_poses["blue"]
            gx, gy, _ = self.box_poses["green"]
            mx, my = (float(bx) + float(gx)) * 0.5, (float(by) + float(gy)) * 0.5
            nav_links.append((1, (bx, by), (gx, gy)))
            nav_links.append((2, (gx, gy), (f.finish[0], f.finish[1])))
            nav_links.append((3, (mx, my), (f.finish[0], f.finish[1])))

            # Garis antara box biru & box hijau + titik tengah merah sebagai jalur acuan
            bline = _mk("box_line", 0, Marker.LINE_LIST, RGB["cyan"], 0.90)
            bline.scale.x = 0.08
            bline.points = [Point(x=float(bx), y=float(by), z=0.06), Point(x=float(gx), y=float(gy), z=0.06)]
            arr.markers.append(bline)

            bmid = _mk("box_midpoint", 0, Marker.SPHERE, RGB["red"], 0.95)
            bmid.pose.position = Point(x=mx, y=my, z=0.10)
            bmid.scale.x = bmid.scale.y = bmid.scale.z = 0.24
            arr.markers.append(bmid)
        for nid, (sx, sy), (tx, ty) in nav_links:
            dx, dy = float(tx) - float(sx), float(ty) - float(sy)
            if math.hypot(dx, dy) > 1e-6:
                yaw_n = math.atan2(dy, dx)
                ar = _mk("nav_arrows", nid, Marker.ARROW, RGB["yellow"], 0.95)
                ar.pose.position = Point(x=float(sx - 0.15 * math.cos(yaw_n)), y=float(sy - 0.15 * math.sin(yaw_n)), z=0.18)
                ar.pose.orientation.z = math.sin(yaw_n / 2.0)
                ar.pose.orientation.w = math.cos(yaw_n / 2.0)
                ar.scale.x, ar.scale.y, ar.scale.z = 0.65, 0.14, 0.14
                arr.markers.append(ar)

        # Titik-titik waypoint RViz dihapus agar robot tidak bergantung pada acuan RViz

        for name, (x, y), rgb in (("START", (f.start[0], f.start[1]), "orange"), ("FINISH", f.finish, "magenta")):
            t = _mk("labels", 0 if name == "START" else 1, Marker.TEXT_VIEW_FACING, RGB[rgb])
            t.pose.position = Point(x=float(x), y=float(y), z=1.0)
            t.scale.z = 0.45
            t.text = name
            arr.markers.append(t)

        self.pub_field.publish(arr)

    def publish_static(self):
        self.publish_field_markers()
        path = Path()
        path.header.frame_id = "map"
        for x, y in self.f.waypoints:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_path.publish(path)

    def publish_dynamic(self):
        arr = MarkerArray()
        state = self.mission.get("state") or self.nav.get("state", "-")
        gp = self.mission.get("gates_passed", self.nav.get("gates_passed", 0))
        gt = self.mission.get("gates_total", self.nav.get("gates_total", len(self.f.gates)))
        progress_pct = int(100 * self.nav.get("progress", 0.0))

        # Gunakan led_color (/led/blue/state) agar status & kubus hanya aktif saat dekat kotak
        led_rgb_map = {"BLUE": RGB["blue"], "GREEN": RGB["green"], "RED": RGB["red"]}
        led_active = self.led_color in led_rgb_map
        led_col = led_rgb_map.get(self.led_color, (0.25, 0.25, 0.25))
        obj_map = {"BLUE": "BIRU", "GREEN": "HIJAU", "RED": "MERAH"}
        objek_str = obj_map.get(self.led_color, "-")

        t = _mk("status", 0, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0), frame="base_link")
        t.pose.position.z = 1.30
        t.scale.z = 0.24
        t.text = (
            f"[ {state} ]\n"
            f"Gerbang: {gp}/{gt}  |  Progres: {progress_pct}%\n"
            f"Objek: {objek_str}  |  LED: {self.led_color}"
        )
        arr.markers.append(t)

        led = _mk("led", 0, Marker.SPHERE, led_col, frame="base_link")
        led.pose.position.z = 0.85
        led.scale.x = led.scale.y = led.scale.z = 0.20 if led_active else 0.09
        arr.markers.append(led)

        dm = _mk(
            "detected",
            0,
            Marker.CUBE,
            led_col if led_active else (0.25, 0.25, 0.25),
            1.0 if led_active else 0.20,
            frame="base_link",
        )
        dm.pose.position.z = 1.04
        dm.pose.position.x = 0.0
        dm.scale.x = dm.scale.y = dm.scale.z = 0.16
        arr.markers.append(dm)
        self.pub_dyn.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = RvizMarkersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
