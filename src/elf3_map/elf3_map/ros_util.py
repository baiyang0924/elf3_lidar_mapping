import numpy as np
import rclpy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs_py import point_cloud2 as pc
from .geometry import matrix


def xyz(msg):
    data = pc.read_points(msg, field_names=("x", "y", "z"), skip_nans=False)
    if isinstance(data, np.ndarray) and data.dtype.names:
        return np.column_stack([data[k].ravel() for k in ("x", "y", "z")])
    return np.asarray(list(data), dtype=float).reshape(-1, 3)


def as_matrix(tr):
    t, q = tr.translation, tr.rotation
    return matrix([t.x, t.y, t.z], Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix())


def fresh(node, stamp, limit):
    age = (node.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9
    return -0.05 <= age <= limit and (stamp.sec != 0 or stamp.nanosec != 0)


def run(cls):
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
