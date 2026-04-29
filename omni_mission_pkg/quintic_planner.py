"""
Quintic Polynomial Path Planner with Dynamic Obstacle Avoidance

Robot gövdesini mevcut konumdan hedefe 5. derece polinom yörüngesiyle götürür.
Yol üzerinde engel algılandığında, engeli geçmek için yeni bir polinom yolu
anlık olarak hesaplanır (dynamic replanning).

Abone:
  /goal_pose   (geometry_msgs/PoseStamped)  — odom çerçevesinde hedef
  /odom        (nav_msgs/Odometry)          — anlık robot pozu
  /scan        (sensor_msgs/LaserScan)      — engel tespiti

Yayın:
  /cmd_vel     (geometry_msgs/Twist)        — robot hız komutu
  /goal_reached (std_msgs/Bool)             — hedefe varıldığında True

5. Derece Polinom:
  x(t) = Σ cxᵢ · tⁱ   (i=0..5)
  Sınır koşulları (her iki uçta hız ve ivme sıfır):
    x(0)=x₀, ẋ(0)=vx₀, ẍ(0)=0
    x(T)=xf, ẋ(T)=0,    ẍ(T)=0
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class QuinticPlanner(Node):

    def __init__(self):
        super().__init__('quintic_planner')

        self.declare_parameter('max_linear_velocity',    0.30)
        self.declare_parameter('max_angular_velocity',   1.0)
        self.declare_parameter('goal_tolerance',         0.12)
        self.declare_parameter('obstacle_safety_radius', 0.50)
        self.declare_parameter('obstacle_warning_radius',1.20)
        self.declare_parameter('lidar_min_range',        0.30)
        self.declare_parameter('lidar_max_range',        8.0)
        self.declare_parameter('heading_gain',           2.0)
        self.declare_parameter('replan_clear_count',     10)
        self.declare_parameter('control_frequency',      20.0)

        self._max_vel   = self.get_parameter('max_linear_velocity').value
        self._max_omega = self.get_parameter('max_angular_velocity').value
        self._tol       = self.get_parameter('goal_tolerance').value
        self._safe_r    = self.get_parameter('obstacle_safety_radius').value
        self._warn_r    = self.get_parameter('obstacle_warning_radius').value
        self._lmin      = self.get_parameter('lidar_min_range').value
        self._lmax      = self.get_parameter('lidar_max_range').value
        self._k_hdg     = self.get_parameter('heading_gain').value
        self._clear_thr = self.get_parameter('replan_clear_count').value
        freq            = self.get_parameter('control_frequency').value
        self._dt        = 1.0 / freq

        # Polinom katsayıları (world frame)
        self._cx = np.zeros(6)
        self._cy = np.zeros(6)
        self._T  = 1.0
        self._t  = 0.0

        # Durum
        self._goal_world: tuple | None = None   # (gx, gy) odom frame
        self._active   = False
        self._avoiding = False
        self._clear_count = 0

        # Robot pozu
        self._x   = 0.0
        self._y   = 0.0
        self._yaw = 0.0

        # Engel verisi (base_link frame)
        self._obs_points: list = []
        self._nearest_obs_r = float('inf')

        self.create_subscription(PoseStamped, '/goal_pose', self._goal_cb, 10)
        self.create_subscription(Odometry,    '/odom',      self._odom_cb, 10)
        self.create_subscription(LaserScan,   '/scan',      self._scan_cb, 10)

        self._cmd_pub     = self.create_publisher(Twist, '/cmd_vel',      10)
        self._reached_pub = self.create_publisher(Bool,  '/goal_reached', 10)

        self.create_timer(self._dt, self._loop)
        self.get_logger().info('Quintic Planner başlatıldı.')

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

    def _scan_cb(self, msg: LaserScan):
        pts = []
        min_r = float('inf')
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            if r < self._lmin or r > self._lmax:
                continue
            a = msg.angle_min + i * msg.angle_increment
            pts.append((r * math.cos(a), r * math.sin(a), r))
            if r < min_r:
                min_r = r
        self._obs_points     = pts
        self._nearest_obs_r  = min_r

    def _goal_cb(self, msg: PoseStamped):
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        self._goal_world  = (gx, gy)
        self._active      = True
        self._avoiding    = False
        self._clear_count = 0
        self._t           = 0.0
        self._replan(gx, gy, vx0=0.0, vy0=0.0)
        self.get_logger().info(f'Yeni hedef: ({gx:.2f}, {gy:.2f})')

    # ------------------------------------------------------------------
    # 5. Derece Polinom
    # ------------------------------------------------------------------

    def _replan(self, gx: float, gy: float, vx0: float = 0.0, vy0: float = 0.0):
        """Mevcut konumdan (gx,gy) hedefine 5. derece polinom yolu hesapla."""
        dx   = gx - self._x
        dy   = gy - self._y
        dist = math.sqrt(dx * dx + dy * dy)
        T    = max(dist / self._max_vel, 0.5)
        self._T = T

        T2, T3, T4, T5 = T**2, T**3, T**4, T**5
        A = np.array([
            [T3,      T4,       T5      ],
            [3*T2,    4*T3,     5*T4    ],
            [6*T,     12*T2,    20*T3   ],
        ])
        bx = np.array([dx - vx0 * T, -vx0, 0.0])
        by = np.array([dy - vy0 * T, -vy0, 0.0])

        try:
            sx = np.linalg.solve(A, bx)
            sy = np.linalg.solve(A, by)
        except np.linalg.LinAlgError:
            sx = np.array([dx / max(T3, 1e-6), 0.0, 0.0])
            sy = np.array([dy / max(T3, 1e-6), 0.0, 0.0])

        self._cx = np.array([self._x, vx0, 0.0, sx[0], sx[1], sx[2]])
        self._cy = np.array([self._y, vy0, 0.0, sy[0], sy[1], sy[2]])

    def _eval(self, t: float):
        """Polinomu t anında değerlendir → (px, py, vx, vy)."""
        t2, t3, t4, t5 = t**2, t**3, t**4, t**5
        px = (self._cx[0] + self._cx[1]*t  + self._cx[2]*t2
              + self._cx[3]*t3 + self._cx[4]*t4 + self._cx[5]*t5)
        py = (self._cy[0] + self._cy[1]*t  + self._cy[2]*t2
              + self._cy[3]*t3 + self._cy[4]*t4 + self._cy[5]*t5)
        vx = (self._cx[1] + 2*self._cx[2]*t  + 3*self._cx[3]*t2
              + 4*self._cx[4]*t3 + 5*self._cx[5]*t4)
        vy = (self._cy[1] + 2*self._cy[2]*t  + 3*self._cy[3]*t2
              + 4*self._cy[4]*t3 + 5*self._cy[5]*t4)
        return px, py, vx, vy

    # ------------------------------------------------------------------
    # Engel Kaçınma (Dynamic Replanning)
    # ------------------------------------------------------------------

    def _find_nearest_obs_in_warning(self):
        """Warning mesafesindeki en yakın engeli döndür veya None."""
        best = None
        best_r = float('inf')
        for ox, oy, r in self._obs_points:
            if r < self._warn_r and r < best_r:
                best_r = r
                best   = (ox, oy, r)
        return best

    def _compute_avoidance_goal(self, obs) -> tuple:
        """
        Engeli geçmek için anlık bir ara hedef üret.
        Engeli, robot-hedef doğrusuna dik yönde atlayarak geçer.
        """
        gx, gy = self._goal_world
        ox_b, oy_b, r = obs

        # Engeli odom frame'e taşı
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        ox_w = self._x + c * ox_b - s * oy_b
        oy_w = self._y + s * ox_b + c * oy_b

        # Robot→hedef doğrultu
        gdx = gx - self._x
        gdy = gy - self._y
        gd  = math.sqrt(gdx**2 + gdy**2)
        if gd < 1e-3:
            return gx, gy

        gnx, gny = gdx / gd, gdy / gd   # normalize

        # Engelin yol boyunca izdüşümü
        odx = ox_w - self._x
        ody = oy_w - self._y
        along = odx * gnx + ody * gny

        # Dik yön (2 seçenek) — engelin hangi tarafında olduğuna bak
        perp_x, perp_y = -gny, gnx
        side = odx * perp_x + ody * perp_y
        if side > 0:
            perp_x, perp_y = -perp_x, -perp_y  # engelin karşı tarafına git

        dodge = self._safe_r + 0.35   # ne kadar yan açılacak
        avoid_x = self._x + gnx * along + perp_x * dodge
        avoid_y = self._y + gny * along + perp_y * dodge
        return avoid_x, avoid_y

    # ------------------------------------------------------------------
    # Kontrol Döngüsü
    # ------------------------------------------------------------------

    def _loop(self):
        if not self._active or self._goal_world is None:
            return

        gx, gy = self._goal_world
        dist   = math.sqrt((gx - self._x)**2 + (gy - self._y)**2)

        # Hedefe ulaşıldı
        if dist < self._tol:
            self._stop()
            self._active = False
            msg = Bool()
            msg.data = True
            self._reached_pub.publish(msg)
            self.get_logger().info(f'Hedefe ulaşıldı: ({gx:.2f}, {gy:.2f})')
            return

        # Mevcut polinom hızını al (anlık başlangıç hızı olarak kullanılır)
        tc = min(self._t, self._T)
        _, _, vx_c, vy_c = self._eval(tc)

        # Engel kontrolü ve dinamik yeniden planlama
        obs = self._find_nearest_obs_in_warning()

        if obs is not None and obs[2] < self._warn_r:
            self._clear_count = 0
            if not self._avoiding or self._t > self._T * 0.8:
                # Engeli geç: ara hedef hesapla, yeni polinom planla
                ax, ay = self._compute_avoidance_goal(obs)
                self._replan(ax, ay, vx0=vx_c, vy0=vy_c)
                self._t       = 0.0
                self._avoiding = True
                self.get_logger().debug(
                    f'Engel kaçınma: ara hedef ({ax:.2f}, {ay:.2f}), '
                    f'engel mesafesi {obs[2]:.2f}m')
        else:
            self._clear_count += 1
            if self._avoiding and self._clear_count >= self._clear_thr:
                # Yol açık, orijinal hedefe yeniden planla
                self._replan(gx, gy, vx0=vx_c, vy0=vy_c)
                self._t        = 0.0
                self._avoiding  = False
                self._clear_count = 0

        # Polinom referans hızını hesapla
        tc = min(self._t, self._T)
        _, _, vx_ref, vy_ref = self._eval(tc)

        # Hız sınırlama
        speed = math.sqrt(vx_ref**2 + vy_ref**2)
        if speed > self._max_vel:
            vx_ref *= self._max_vel / speed
            vy_ref *= self._max_vel / speed

        # Odom frame → robot frame dönüşümü
        c, s   = math.cos(self._yaw), math.sin(self._yaw)
        vx_r   =  c * vx_ref + s * vy_ref
        vy_r   = -s * vx_ref + c * vy_ref

        # Yön kontrolü (P)
        target_yaw = math.atan2(gy - self._y, gx - self._x)
        err_yaw    = math.atan2(math.sin(target_yaw - self._yaw),
                                math.cos(target_yaw - self._yaw))
        omega = max(-self._max_omega,
                    min(self._max_omega, self._k_hdg * err_yaw))

        cmd = Twist()
        cmd.linear.x  = vx_r
        cmd.linear.y  = vy_r
        cmd.angular.z = omega
        self._cmd_pub.publish(cmd)

        self._t += self._dt

    def _stop(self):
        self._cmd_pub.publish(Twist())


# ------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = QuinticPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()
