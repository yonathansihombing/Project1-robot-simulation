"""Fungsi bantu kecil untuk node ROS 2."""
import json
import math

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def now_sec(node) -> float:
    t = node.get_clock().now().nanoseconds
    return t * 1e-9


def to_json(d: dict) -> str:
    return json.dumps(d, separators=(",", ":"), default=float)


def from_json(s: str):
    try:
        return json.loads(s)
    except (ValueError, TypeError):
        return None


def field_from_params(node):
    """Muat Field dari parameter node: field_file ('' = bawaan paket) dan field_scale."""
    from .field import load_field
    path = node.get_parameter("field_file").value or None
    scale = float(node.get_parameter("field_scale").value)
    return load_field(path, scale=scale)


def declare_field_params(node):
    node.declare_parameter("field_file", "")
    node.declare_parameter("field_scale", 0.46)
