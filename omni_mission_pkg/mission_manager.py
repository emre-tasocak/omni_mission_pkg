"""
Mission Manager Node

Görev dışarıdan servis çağrısı gerekmeden otomatik başlar.
Robot, başlangıç konumunu (0,0,0) kaydeder.

Durum makinesi:
  INIT
    → LiDAR hazır olana kadar bekle
  SCAN_NEAREST
    → scan_settle_time bekle, 15m içindeki en yakın noktayı al
    → Hedefe 50cm kala durulacak şekilde goal_pose hesapla
  NAVIGATE_NEAREST
    → /goal_pose yayınla, goal_reached bekle
  SCAN_FARTHEST
    → scan_settle_time bekle, en uzak noktayı al
    → Hedefe 50cm kala durulacak şekilde goal_pose hesapla
  NAVIGATE_FARTHEST
    → /goal_pose yayınla, goal_reached bekle
  RETURN_HOME
    → Başlangıç noktasına (0,0,0) doğrudan dön
  DONE
    → Tamamlandı

Konum hesabı:
  LiDAR noktaları base_link frame'inde gelir.
  Mission manager, robot pozunu /odom'dan okuyarak
  bu noktaları odom frame'ine dönüştürür.
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String


class State:
    INIT              = 'INIT'
    SCAN_NEAREST      = 'SCAN_NEAREST'
    NAVIGATE_NEAREST  = 'NAVIGATE_NEAREST'
    SCAN_FARTHEST     = 'SCAN_FARTHEST'
    NAVIGATE_FARTHEST = 'NAVIGATE_FARTHEST'
    RETURN_HOME       = 'RETURN_HOME'
    DONE              = 'DONE'


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')

        self.declare_parameter('mission_stop_distance', 0.50)
        self.declare_parameter('scan_settle_time',      2.0)
        self.declare_parameter('goal_tolerance',        0.12)

        self._stop_d     = self.get_parameter('mission_stop_distance').value
        self._settle_t   = self.get_parameter('scan_settle_time').value

        # Robot anlık pozu (odom frame)
        self._x   = 0.0
        self._y   = 0.0
        self._yaw = 0.0

        # Başlangıç noktası (her zaman odom orijini = 0,0)
        self._home_x = 0.0
        self._home_y = 0.0

        # Durum makinesi
        self._state       = State.INIT
        self._scan_ready  = False
        self._scan_t0     = None      # tarama bekleme başlangıcı
        self._navigating  = False

        # Son alınan LiDAR noktaları (base_link frame)
        self._nearest_pt  = None   # (x, y)
        self._farthest_pt = None   # (x, y)

        # Aboneler
        self.create_subscription(Odometry,     '/odom',           self._odom_cb,     10)
        self.create_subscription(Bool,         '/scan_ready',     self._ready_cb,    10)
        self.create_subscription(Bool,         '/goal_reached',   self._reached_cb,  10)
        self.create_subscription(PointStamped, '/nearest_point',  self._nearest_cb,  10)
        self.create_subscription(PointStamped, '/farthest_point', self._farthest_cb, 10)

        # Yayıncılar
        self._goal_pub  = self.create_publisher(PoseStamped, '/goal_pose',     10)
        self._state_pub = self.create_publisher(String,      '/mission_state', 10)

        self.create_timer(0.1, self._loop)   # 10 Hz durum makinesi

        self.get_logger().info('Mission Manager başlatıldı. LiDAR bekleniyor...')

    # ------------------------------------------------------------------
    # Callback'ler
    # ------------------------------------------------------------------

    def _odom_cb(self, msg: Odometry):
        self._x = msg.pose.pose.position.x
        self._y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._yaw = math.atan2(siny, cosy)

    def _ready_cb(self, msg: Bool):
        if msg.data and not self._scan_ready:
            self._scan_ready = True
            self.get_logger().info('LiDAR hazır. Görev başlıyor...')

    def _nearest_cb(self, msg: PointStamped):
        self._nearest_pt = (msg.point.x, msg.point.y)

    def _farthest_cb(self, msg: PointStamped):
        self._farthest_pt = (msg.point.x, msg.point.y)

    def _reached_cb(self, msg: Bool):
        if msg.data and self._navigating:
            self._navigating = False
            self.get_logger().info('Hedefe ulaşıldı bildirimi alındı.')

    # ------------------------------------------------------------------
    # Yardımcılar
    # ------------------------------------------------------------------

    def _base_to_odom(self, bx: float, by: float) -> tuple:
        """base_link noktasını odom frame'ine çevir."""
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        ox = self._x + c * bx - s * by
        oy = self._y + s * bx + c * by
        return ox, oy

    def _goal_before_point(self, bx: float, by: float) -> tuple:
        """
        base_link frame'indeki (bx,by) noktasına stop_distance kadar
        yakın bir hedef noktası döndür (odom frame'inde).
        """
        r = math.sqrt(bx**2 + by**2)
        if r < 1e-3:
            return self._x, self._y

        # Hedef: noktanın stop_d kadar gerisinde (robota doğru)
        safe_r = max(r - self._stop_d, 0.05)
        scale  = safe_r / r
        goal_b = (bx * scale, by * scale)
        return self._base_to_odom(*goal_b)

    def _publish_goal(self, gx: float, gy: float):
        msg = PoseStamped()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.pose.position.x = gx
        msg.pose.position.y = gy
        msg.pose.orientation.w = 1.0
        self._goal_pub.publish(msg)
        self._navigating = True
        self.get_logger().info(f'Hedef yayınlandı: ({gx:.2f}, {gy:.2f})')

    def _set_state(self, new_state: str):
        self._state = new_state
        msg = String()
        msg.data = new_state
        self._state_pub.publish(msg)
        self.get_logger().info(f'Durum → {new_state}')

    # ------------------------------------------------------------------
    # Durum Makinesi
    # ------------------------------------------------------------------

    def _loop(self):
        s = self._state

        # ---- INIT ----------------------------------------------------
        if s == State.INIT:
            if self._scan_ready:
                self._set_state(State.SCAN_NEAREST)
                self._scan_t0 = time.time()

        # ---- SCAN_NEAREST -------------------------------------------
        elif s == State.SCAN_NEAREST:
            elapsed = time.time() - self._scan_t0
            if elapsed >= self._settle_t:
                if self._nearest_pt is None:
                    self.get_logger().warn('En yakın nokta bulunamadı, bekleniyor...')
                    self._scan_t0 = time.time()   # tekrar bekle
                    return
                gx, gy = self._goal_before_point(*self._nearest_pt)
                self._set_state(State.NAVIGATE_NEAREST)
                self._publish_goal(gx, gy)

        # ---- NAVIGATE_NEAREST ---------------------------------------
        elif s == State.NAVIGATE_NEAREST:
            if not self._navigating:
                self._set_state(State.SCAN_FARTHEST)
                self._scan_t0 = time.time()

        # ---- SCAN_FARTHEST ------------------------------------------
        elif s == State.SCAN_FARTHEST:
            elapsed = time.time() - self._scan_t0
            if elapsed >= self._settle_t:
                if self._farthest_pt is None:
                    self.get_logger().warn('En uzak nokta bulunamadı, bekleniyor...')
                    self._scan_t0 = time.time()
                    return
                gx, gy = self._goal_before_point(*self._farthest_pt)
                self._set_state(State.NAVIGATE_FARTHEST)
                self._publish_goal(gx, gy)

        # ---- NAVIGATE_FARTHEST --------------------------------------
        elif s == State.NAVIGATE_FARTHEST:
            if not self._navigating:
                self._set_state(State.RETURN_HOME)
                self._publish_goal(self._home_x, self._home_y)

        # ---- RETURN_HOME --------------------------------------------
        elif s == State.RETURN_HOME:
            if not self._navigating:
                self._set_state(State.DONE)

        # ---- DONE ---------------------------------------------------
        elif s == State.DONE:
            pass   # Quintic planner cmd_vel=0 zaten


# ------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
