"""
Simple Mission Node

Otomatik başlar — dışarıdan servis çağrısı gerekmez.

Görev:
  (0,0,0) → (2m, 0, 0) → (0, 0, 0) → BİTTİ

Durum makinesi:
  INIT        → /odom alınana kadar bekle
  GO_TARGET   → (2, 0) hedefine quintic_planner ile git
  RETURN_HOME → (0, 0) başlangıç noktasına geri dön
  DONE        → dur
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String


class State:
    INIT        = 'INIT'
    GO_TARGET   = 'GO_TARGET'
    RETURN_HOME = 'RETURN_HOME'
    DONE        = 'DONE'


class SimpleMission(Node):

    def __init__(self):
        super().__init__('simple_mission')

        self.declare_parameter('target_x',      2.0)
        self.declare_parameter('target_y',      0.0)
        self.declare_parameter('goal_tolerance', 0.12)

        self._tx   = self.get_parameter('target_x').value
        self._ty   = self.get_parameter('target_y').value

        self._odom_received = False
        self._navigating    = False
        self._state         = State.INIT

        self.create_subscription(Odometry, '/odom',         self._odom_cb,    10)
        self.create_subscription(Bool,     '/goal_reached', self._reached_cb, 10)

        self._goal_pub  = self.create_publisher(PoseStamped, '/goal_pose',     10)
        self._state_pub = self.create_publisher(String,      '/mission_state', 10)

        self.create_timer(0.1, self._loop)

        self.get_logger().info(
            f'Simple Mission başlatıldı. Hedef: ({self._tx}, {self._ty})')

    def _odom_cb(self, msg: Odometry):
        if not self._odom_received:
            self._odom_received = True
            self.get_logger().info('Odometri alındı. Görev başlıyor...')

    def _reached_cb(self, msg: Bool):
        if msg.data and self._navigating:
            self._navigating = False
            self.get_logger().info('Hedefe ulaşıldı.')

    def _publish_goal(self, x: float, y: float):
        msg = PoseStamped()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.w = 1.0
        self._goal_pub.publish(msg)
        self._navigating = True
        self.get_logger().info(f'Hedef yayınlandı: ({x:.2f}, {y:.2f})')

    def _set_state(self, state: str):
        self._state = state
        msg = String()
        msg.data = state
        self._state_pub.publish(msg)
        self.get_logger().info(f'Durum → {state}')

    def _loop(self):
        s = self._state

        if s == State.INIT:
            if self._odom_received:
                self._set_state(State.GO_TARGET)
                self._publish_goal(self._tx, self._ty)

        elif s == State.GO_TARGET:
            if not self._navigating:
                self._set_state(State.RETURN_HOME)
                self._publish_goal(0.0, 0.0)

        elif s == State.RETURN_HOME:
            if not self._navigating:
                self._set_state(State.DONE)

        elif s == State.DONE:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = SimpleMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
