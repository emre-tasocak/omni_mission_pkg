# omni_mission_pkg

3-tekerli omni yönlü robot için ROS 2 Jazzy gelişmiş görev paketi.

**Görev:** Robot başlar başlamaz LiDAR ile 15m içindeki en yakın noktayı bulur, oraya 50cm kala durur. Ardından çevreyi tekrar tarar, en uzak noktaya gider ve yine 50cm kala durur. Son olarak başlangıç noktasına (0, 0) döner. Yol boyunca 5. derece polinom yörüngesi ve dinamik engel kaçınma kullanılır.

---

## Düğümler

| Düğüm | Görev |
|---|---|
| `lidar_analyzer` | `/scan` → 15m içinde en yakın + tüm alanda en uzak nokta |
| `quintic_planner` | 5. derece polinom yörüngesi + engel varsa anlık yeniden planlama |
| `mission_manager` | Otomatik başlayan durum makinesi |

---

## Görev Akışı

```
INIT → SCAN_NEAREST → NAVIGATE_NEAREST (50cm önde dur)
     → SCAN_FARTHEST → NAVIGATE_FARTHEST (50cm önde dur)
     → RETURN_HOME (0,0,0'a dön) → DONE
```

Dışarıdan servis çağrısı **gerekmez** — robot başlar başlamaz görev otomatik çalışır.

---

## Gereksinimler

Bu paket donanım sürücüleri için `omni_robot_pkg`'ya bağımlıdır.

```bash
sudo apt install ros-jazzy-robot-state-publisher ros-jazzy-xacro \
     ros-jazzy-ros-gz ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-sim \
     python3-numpy python3-serial
```

---

## Kurulum

### İlk Kez

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src

# Donanım sürücü paketi
git clone https://github.com/emre-tasocak/ros_yeni_sim_gorev.git

# Görev paketi
git clone https://github.com/emre-tasocak/omni_mission_pkg.git

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select omni_robot_pkg omni_mission_pkg
source install/setup.bash
```

### Güncelleme

```bash
cd ~/ros2_ws/src/omni_mission_pkg && git pull
cd ~/ros2_ws
colcon build --packages-select omni_mission_pkg
source install/setup.bash
```

---

## Gerçek Robot — Çalıştırma

```bash
sudo chmod 666 /dev/ttyAMA0 /dev/ttyUSB0
source ~/ros2_ws/install/setup.bash
ros2 launch omni_mission_pkg real_robot.launch.py
```

RViz ile izlemek için:

```bash
ros2 launch omni_mission_pkg real_robot.launch.py rviz:=true
```

---

## Simülasyon (Gazebo Harmonic)

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch omni_mission_pkg simulation.launch.py
```

GUI ve RViz olmadan:

```bash
ros2 launch omni_mission_pkg simulation.launch.py gui:=false rviz:=false
```

---

## Görev Durumunu İzle

```bash
ros2 topic echo /mission_state
```

---

## Düğüm Mimarisi

```
[lidar_node / Gazebo gpu_lidar]
        │
        ▼ /scan
[lidar_analyzer] ──► /nearest_point
        │            /farthest_point
        │            /scan_ready
        │
[mission_manager] ──► /goal_pose ──► [quintic_planner]
        ▲                                    │
        │ /goal_reached                      ▼ /cmd_vel
        └────────────────────────── [roboclaw_driver / Gazebo VelocityControl]

[odometry_node / Gazebo OdometryPublisher] ──► /odom ──► [quintic_planner]
                                                     └──► [mission_manager]
```

---

## Parametreler

Tüm parametreler `config/params.yaml` dosyasındadır:

| Parametre | Değer | Açıklama |
|---|---|---|
| `nearest_search_range` | 15.0 m | En yakın nokta arama menzili |
| `mission_stop_distance` | 0.50 m | Hedefe ne kadar uzakta durulsun (danger zone) |
| `obstacle_safety_radius` | 0.50 m | Engele minimum yaklaşma mesafesi |
| `obstacle_warning_radius` | 1.20 m | Kaçınmaya başlama mesafesi |
| `max_linear_velocity` | 0.30 m/s | Maksimum hız |
| `scan_settle_time` | 2.0 s | Tarama bekleme süresi |
| `lidar_min_range` | 0.30 m | Filtre alt sınırı (tekerleri görmemek için) |

---

## Hata Ayıklama

```bash
# Görev durumu
ros2 topic echo /mission_state

# Hedef nokta geldi mi?
ros2 topic echo /goal_pose

# Hız komutu gidiyor mu?
ros2 topic echo /cmd_vel

# En yakın / en uzak nokta
ros2 topic echo /nearest_point
ros2 topic echo /farthest_point

# Odometri
ros2 topic echo /odom
```
