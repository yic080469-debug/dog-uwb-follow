"""Transform obstacle samples into base_link and remove the measured body box.

No output is produced for bad/old stamps, missing TF or malformed clouds. An
empty *filtered* cloud is valid when a nonempty raw scan contains no obstacles.
"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener, TransformException


def transform_xyz(x, y, z, t):
    q = t.rotation
    # v' = v + 2*w*(q x v) + 2*q x (q x v)
    ux, uy, uz = q.y*z-q.z*y, q.z*x-q.x*z, q.x*y-q.y*x
    return (x+2*(q.w*ux+q.y*uz-q.z*uy)+t.translation.x,
            y+2*(q.w*uy+q.z*ux-q.x*uz)+t.translation.y,
            z+2*(q.w*uz+q.x*uy-q.y*ux)+t.translation.z)


class CloudFilter(Node):
    def __init__(self):
        super().__init__("cloud_filter", namespace="uwb_follow")
        self.declare_parameter("input_topic", "/LIDAR/POINTS")
        self.declare_parameter("min_height", -0.35)
        self.declare_parameter("max_height", 1.5)
        self.declare_parameter("self_x", 0.65)
        self.declare_parameter("self_y", 0.35)
        self.bounds = [self.get_parameter(k).value for k in
                       ("min_height", "max_height", "self_x", "self_y")]
        lo, hi, sx, sy = self.bounds
        if not (-3 <= lo < hi <= 3 and 0 < sx < 0.9 and 0 < sy < 0.55):
            raise ValueError("body filter must stay inside collision stop polygon")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(PointCloud2, "obstacles", qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.get_parameter("input_topic").value,
                                 self.receive, qos_profile_sensor_data)
        self.warn_at = 0.0

    def receive(self, msg):
        try:
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9
            if not 0 <= age <= 0.2 or not msg.data or not msg.width*msg.height:
                raise ValueError("empty raw cloud or stale/future timestamp")
            transform = self.buffer.lookup_transform("base_link", msg.header.frame_id, stamp).transform
            lo, hi, sx, sy = self.bounds
            result = []
            finite_count = 0
            for p in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
                x, y, z = transform_xyz(float(p[0]), float(p[1]), float(p[2]), transform)
                if all(math.isfinite(v) for v in (x, y, z)):
                    finite_count += 1
                if (all(math.isfinite(v) for v in (x, y, z)) and lo <= z <= hi
                        and not (abs(x) <= sx and abs(y) <= sy)):
                    result.append((x, y, z))
            if not finite_count:
                raise ValueError("raw cloud contains no finite samples")
            if (self.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9 > 0.2:
                raise ValueError("cloud processing exceeded freshness bound")
            self.pub.publish(point_cloud2.create_cloud_xyz32(
                Header(stamp=msg.header.stamp, frame_id="base_link"), result))
        except (TransformException, ValueError, TypeError, KeyError, IndexError, AssertionError) as exc:
            if time.monotonic() >= self.warn_at:
                self.get_logger().warning(str(exc))
                self.warn_at = time.monotonic() + 5


def main():
    rclpy.init()
    node = CloudFilter()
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
