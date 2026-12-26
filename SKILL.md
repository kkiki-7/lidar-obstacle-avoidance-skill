---
name: lidar-obstacle-avoidance
description: 给 ROS 2 小车（含两轮平衡车）接入 YDLIDAR X2/X2K/X2N/M1C1 激光雷达并做避障时使用：启动雷达驱动发布 /scan、发布 base_footprint→base_link→laser_frame TF、在机体坐标系里过滤 /scan（车体自遮挡、量程、平衡车俯仰扫地）、用 scan_gate 在 /cmd_vel 前按激光包络自动刹停，以及移植到新车时要改哪些参数、怎么编译和验收。
---

# 激光雷达避障（lidar-obstacle-avoidance）

从 FishBot 4WD 项目（`fishbot4wd_v2`，提交 fdc0e3a）抽出的雷达方案：雷达驱动、laser TF、/scan 过滤和激光安全门控。
底盘运控、固件、网页控制台、SLAM 建图、Nav2 导航都不在这里。

## 1. 架构

```text
YDLIDAR ──TCP/UDP(8889) 或串口──> ydlidar_node ──/scan──> lidar_scan_gate ──/cmd_vel──> 底盘控制器
                                                          ^
遥控 / 规划器 ──────────────────────/cmd_vel_raw──────────┘
static_transform_publisher ×2 ──/tf_static──> base_footprint → base_link → laser_frame
```

| 节点（包） | 订阅 | 发布 | 作用 |
|---|---|---|---|
| `ydlidar_node`（`ydlidar`） | 网络 8889 端口或串口 | `/scan` `sensor_msgs/LaserScan` | 解析雷达协议。X2K 每圈固定 720 点，时间戳取一圈中点并减去 `stamp_latency` |
| `base_link_static_tf`（`tf2_ros`） | — | `/tf_static` | `base_footprint → base_link`，`publish_base_tf:=false` 时不启动 |
| `laser_static_tf`（`tf2_ros`） | — | `/tf_static` | `base_link → laser_frame`（雷达外参） |
| `lidar_scan_gate`（`lidar_avoidance`） | `/cmd_vel_raw` `Twist`、`/scan`、TF | `/cmd_vel` `Twist`、`/lidar_avoidance/status` `String`(JSON, 1 Hz) | 限速、限加速度，并按激光包络刹停 |

### QoS

| 话题 | 类型 | QoS |
|---|---|---|
| `/scan` | LaserScan | `qos_profile_sensor_data`（BEST_EFFORT, VOLATILE, depth 5）。订阅方必须也用 sensor_data；RELIABLE 订阅收不到 |
| `/cmd_vel_raw` | Twist | 默认 RELIABLE, depth 10 |
| `/cmd_vel` | Twist | 默认 RELIABLE, depth 10 |
| `/lidar_avoidance/status` | String | 默认 RELIABLE, depth 10 |
| `/tf_static` | TFMessage | static_transform_publisher 默认（RELIABLE + TRANSIENT_LOCAL） |

### TF 父子关系

```text
base_footprint          车体中心在地面的投影，x 朝前、y 朝左、z 朝上
└── base_link           原车：z = 0.075（底盘中心）
    └── laser_frame     原车：x = -0.090, y = 0, z = 0.070（离地 0.145），rpy = 0
```

`scan_gate` 查询 `base_footprint ← laser_frame` 的完整变换（含 roll/pitch），把每个激光点投影到机体平面。
`map`、`odom` 由各车自己的里程计或 SLAM 提供，本 skill 不碰。

### 门控停车规则（`lidar_avoidance/safety.py`）

点先去掉 `|x| ≤ self_box_x 且 |y| ≤ self_box_y` 的车体自遮挡点，再按下表判定。一个包络里至少有 `min_hits`（2）个点才算障碍，单根杂散射线不触发。

| stop_reason | 含义 |
|---|---|
| `obstacle_in_front_envelope` | 前进时，`-half_length ≤ x ≤ half_length + stop_margin + v × stop_time` 且 `|y| < half_corridor` 内有障碍 |
| `obstacle_in_turn_envelope` | 转向时，半径 `turn_radius` 的圆内有障碍 |
| `insufficient_front_returns` | 前方 ±45° 内少于 `min_front_returns` 个回波，可能是玻璃、遮挡或雷达坏了，不盲开 |
| `reverse_disabled` / `obstacle_in_rear_envelope` / `insufficient_rear_returns` | 默认禁止倒车；`allow_reverse: true` 时按后向包络判定 |
| `scan_stale` / `scan_stamp_stale` | 0.4 s 没收到 /scan，或时间戳偏差超出 [-0.1, 0.5) s |
| `laser_tf_missing` / `insufficient_scan_returns` | 查不到 TF，或有效点少于 20 |
| `command_stale` | 0.25 s 没收到 `/cmd_vel_raw` |

有 stop_reason 就立即输出零速。停住 0.5 s 后，门控不再发布 `/cmd_vel`，好让遥控节点直接接管。这时底盘固件必须自己做指令超时停车（原车 500 ms）。

## 2. 移植到新车要改的参数

> **⚠ 下面所有默认值都是原车（FishBot 4WD，车体 0.280 × 0.185 m）实测的数值，新车必须重新标定，不能直接用。**
> 数值原样保留在 `launch/lidar.launch.py` 和 `config/scan_gate.yaml`。

| 项 | 在哪改 | 原车值 | 说明 |
|---|---|---|---|
| 雷达型号 | launch `laser_type` | `2`（X2K） | 1=X2，2=X2K，3=X2N，5=M1C1，0=自动探测 |
| 接入方式 | launch `protocol` | `net` | `net`：雷达转发板通过 Wi-Fi 以 TCP/UDP 连到本机 `socket_port`（8889）。`serial`：雷达直接接 USB，改 `serial_port`、`baudrate` |
| 雷达外参 | launch `laser_x/y/z/roll/pitch/yaw` | `-0.090 / 0 / 0.070 / 0 / 0 / 0` | 相对 `base_link`，单位 m、rad。**原车数值，新车必须重新标定**。朝向用 `tools/scan_direction_probe.py` 拿纸箱验证 |
| 底盘高度 | launch `base_z` | `0.075` | `base_footprint → base_link`；车上已有 URDF 或动态 TF 的，设 `publish_base_tf:=false` |
| 车体尺寸 | yaml `self_box_x/y`、`half_length`、`half_corridor`、`turn_radius` | `0.145 / 0.095 / 0.14 / 0.165 / 0.235` | `half_length` 取车长的一半；`self_box` 比车体大 5 mm 左右；`turn_radius` 要能包住整车（平衡车原地转时取对角线的一半再加余量） |
| 避障距离阈值 | yaml `stop_margin`、`stop_time` | `0.09`、`0.5` | 前向刹停距离 = `half_length + stop_margin + v × stop_time` |
| 速度上限 | yaml `max_linear_speed`、`max_angular_speed`、`linear_accel`、`angular_accel` | `0.25 / 0.25 / 0.10 / 0.4` | |
| 速度话题名 | yaml `input_topic`、`output_topic` | `/cmd_vel_raw` → `/cmd_vel` | 都是 `geometry_msgs/Twist`。Nav2 输出 TwistStamped 的，要把 `enable_stamped_cmd_vel` 设为 false |
| 雷达帧名 | launch `frame_id` | `laser_frame` | |

yaml 里的浮点参数一定要带小数点（写 `0.0`，不要写 `0`），ROS 参数有类型，写错会启动报错。

## 3. 平衡车注意事项（重要）

两轮平衡车行驶时一直在前后俯仰。2D 雷达的扫描平面跟着倾斜：

- **前倾（低头）**：扫描平面打到前方地面。离地 h、俯仰 θ 时，落地距离约为 `h / tan θ`（h = 0.145 m、θ = 10° 时约 0.82 m）。地面会被当成障碍，导致误刹停，平衡车也可能因为频繁急停而失稳。
- **后仰（抬头）**：扫描平面抬高，**矮障碍物会扫不到，这是不安全的方向**。

处理方法：

1. **把俯仰角发布进 TF（必须做）**：`base_footprint` 必须保持水平（重力对齐），`base_footprint → base_link` 要由平衡车自己的节点根据 IMU pitch 动态发布，频率不低于 50 Hz。launch 时设 `publish_base_tf:=false`。
2. **开地面过滤**：yaml 里设 `min_obstacle_height: 0.03`。`scan_gate` 用完整 3D 变换算出每个点离地的高度，低于阈值的当成地面丢掉（见 `safety.scan_points` 和测试 `test_pitched_scan_plane_drops_floor_hits`）。
3. **雷达尽量装高、装在车轴正上方**：越靠近俯仰轴，俯仰引起的高度变化越小。
4. **限制俯仰角**：俯仰超过阈值（例如 ±8°）时，上层控制直接停发 `/cmd_vel_raw`，门控会因 `command_stale` 停车。这一步要写在平衡车自己的控制里。
5. **平衡控制环绝不能经过门控**：门控只管上层速度指令（`/cmd_vel`）。平衡环在底盘 MCU 上独立运行；门控输出零速表示“目标速度为 0、保持平衡”，不是断电。
6. 平衡车不能瞬间停住。`stop_time` 要按实测制动距离放大（先从 0.8–1.0 s 试起），`linear_accel` 要和平衡控制器能跟上的加速度匹配。

## 4. 编译

```bash
source /opt/ros/<distro>/setup.bash      # 原项目用 lyrical；humble/jazzy 也可以，launch 用的是新式 static_transform_publisher 参数
cd ros2_ws
rosdep install --from-paths src --ignore-src -y   # rclpy, sensor_msgs, tf2_ros, python3-serial, python3-numpy ...
colcon build
source install/setup.bash
colcon test && colcon test-result --verbose       # 48 个测试
```

只想快速跑纯几何测试（不需要 ROS）：`cd ros2_ws/src/lidar_avoidance && python3 -m pytest -q test`。

## 5. 运行与验收

```bash
export ROS_DOMAIN_ID=0
# 网络模式（雷达转发板连本机 8889）
ros2 launch lidar_avoidance lidar.launch.py
# 串口模式 + 平衡车（俯仰由车自己发 TF）
ros2 launch lidar_avoidance lidar.launch.py protocol:=serial serial_port:=/dev/ttyUSB0 publish_base_tf:=false
```

验收顺序（全程车轮离地或断开电机）：

1. `python3 tools/check_lidar.py`：只读检查 10 秒，要求 `/scan` ≥ 5 Hz、有效点 ≥ 20、时间戳偏差在 [-0.1, 0.5) s、`base_footprint → laser_frame` 能查到。退出码 0 表示通过。
2. `ros2 run tf2_ros tf2_echo base_footprint laser_frame`：平移应等于你标定的外参（原车 `[-0.090, 0.000, 0.145]`）。
3. 朝向验证：`python3 tools/scan_direction_probe.py --output base.json`，然后在车正前方约 0.5 m 放一个纸箱，再跑 `python3 tools/scan_direction_probe.py --output box.json --baseline base.json`。`target_bearing_degrees` 应接近 0°；偏多少，就把 `laser_yaw` 补多少。
4. 门控空载测试：`ros2 topic pub -r 20 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`，同时 `ros2 topic echo /lidar_avoidance/status`。前方空旷时 `stop_reason` 应为空、`/cmd_vel` 逐渐加到 0.1。把手放到车前约 0.2 m，`stop_reason` 应立刻变为 `obstacle_in_front_envelope`，`/cmd_vel` 变为 0。
5. 平衡车：手扶车体前倾约 10°，前方没有障碍时，`stop_reason` 不应出现 `obstacle_in_front_envelope`（检验地面过滤）。
6. 以上都通过后，再低速（≤ 0.1 m/s）落地试车，人手放在急停上。

## 6. 文件与来源

| 文件 | 来源（fishbot4wd_v2 @ fdc0e3a） | 依赖 |
|---|---|---|
| `ros2_ws/src/ydlidar_ros2/`（包名 `ydlidar`） | `extra_packages/ydlidar_ros2/` 原样拷贝。只补了 package.xml 和 setup.py 的描述、许可证、`python3-numpy` 依赖，删掉了 3 个 ament 代码风格测试 | rclpy, sensor_msgs, python3-serial, python3-numpy |
| `ros2_ws/src/lidar_avoidance/lidar_avoidance/safety.py` | `extra_packages/fishbot_autonomy/fishbot_autonomy/safety.py`。常量改成 `Envelope` 参数，默认值不变。投影改为完整 3D 变换并加了地面过滤；删掉了 `escape_direction` | 纯 Python |
| `ros2_ws/src/lidar_avoidance/lidar_avoidance/scan_gate.py` | 由 `fishbot_autonomy/velocity_gate.py` 精简而来。去掉了 Nav2 TwistStamped 输入、map TF 和里程计健康检查、禁行带和网页控制台监督、放行/暂停/脱困服务、MotionWatchdog | rclpy, geometry_msgs, sensor_msgs, std_msgs, tf2_ros |
| `ros2_ws/src/lidar_avoidance/launch/lidar.launch.py` | 新写。驱动参数取自 `tools/start_laser.sh`；TF 数值取自 `fishbot_description/urdf/fishbot.urdf` 的 `base_footprint_to_base_link`、`base_link_to_laser_frame` 两个关节 | ydlidar, tf2_ros, launch_ros |
| `ros2_ws/src/lidar_avoidance/config/scan_gate.yaml` | 新写，数值取自 safety.py 和 velocity_gate.py | — |
| `ros2_ws/src/lidar_avoidance/test/test_safety.py` | `fishbot_autonomy/test/test_safety.py`，适配新签名，并新增俯仰地面过滤和车体尺寸参数的测试 | pytest |
| `tools/scan_direction_probe.py` | `tools/scan_direction_probe.py` 原样 | rclpy |
| `tools/check_lidar.py` | 新写，参考 `tools/verify_tf.py` | rclpy, tf2_ros |

许可证：`ydlidar_ros2/` 是合肥幻刃科技的 GPL-3.0-or-later 代码，保留原版权头和 `ydlidar_ros2/LICENSE`。其余文件采用仓库根目录的 Apache-2.0。
