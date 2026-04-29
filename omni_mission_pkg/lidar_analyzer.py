"""
LiDAR Analyzer Node

Her scan callback'inde:
  - min_range..max_range aralığındaki geçerli noktaları filtreler
  - nearest_search_range (15m) içindeki en yakın noktayı bulur
  - Tüm geçerli noktalar içinde en uzak noktayı bulur

Yayınlar:
  /nearest_point  (geometry_msgs/PointStamped, base_link frame)
  /farthest_point (geometry_msgs/PointStamped, base_link frame)
  /scan_ready     (std_msgs/Bool) — ilk geçerli scan geldiğinde bir kez True
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class LidarAnalyzer(Node):

    def __init__(self):
        super().__init__('lidar_analyzer')

        self.declare_parameter('lidar_min_range',      0.30)
        self.declare_parameter('lidar_max_range',      8.0)
        self.declare_parameter('nearest_search_range', 15.0)
        self.declare_parameter('base_frame_id',        'base_link')

        self._min_r  = self.get_parameter('lidar_min_range').value
        self._max_r  = self.get_parameter('lidar_max_range').value
        self._near_r = self.get_parameter('nearest_search_range').value
        self._frame  = self.get_parameter('base_frame_id').value

        self._scan_ready_sent = False

        self._sub = self.create_subscription(LaserScan, '/scan', self._cb, 10)

        self._pub_nearest  = self.create_publisher(PointStamped, '/nearest_point',  10)
        self._pub_farthest = self.create_publisher(PointStamped, '/farthest_point', 10)
        self._pub_ready    = self.create_publisher(Bool,         '/scan_ready',      10)

        self.get_logger().info(
            f'LiDAR Analyzer başlatıldı. '
            f'Filtre: [{self._min_r}m, {self._max_r}m], '
            f'En yakın arama: {self._near_r}m')

    # ------------------------------------------------------------------

    def _cb(self, msg: LaserScan):
        nearest_r   = float('inf')
        nearest_xy  = None
        farthest_r  = 0.0
        farthest_xy = None

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            if r < self._min_r or r > self._max_r:
                continue

            angle = msg.angle_min + i * msg.angle_increment
            x = r * math.cos(angle)
            y = r * math.sin(angle)

            if r <= self._near_r and r < nearest_r:
                nearest_r  = r
                nearest_xy = (x, y)

            if r > farthest_r:
                farthest_r  = r
                farthest_xy = (x, y)

        now = self.get_clock().now().to_msg()

        if nearest_xy is not None:
            pt = PointStamped()
            pt.header.stamp    = now
            pt.header.frame_id = self._frame
            pt.point.x, pt.point.y = nearest_xy
            self._pub_nearest.publish(pt)

        if farthest_xy is not None:
            pt = PointStamped()
            pt.header.stamp    = now
            pt.header.frame_id = self._frame
            pt.point.x, pt.point.y = farthest_xy
            self._pub_farthest.publish(pt)

            if not self._scan_ready_sent:
                self._scan_ready_sent = True
                ready = Bool()
                ready.data = True
                self._pub_ready.publish(ready)
                self.get_logger().info('LiDAR ilk geçerli taramayı aldı.')


# ------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = LidarAnalyzer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
