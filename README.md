# lidar-obstacle-avoidance-skill

一个 Claude Code skill，内容是给 ROS 2 小车接 YDLIDAR 激光雷达并做避障的完整方案：雷达驱动、laser TF、/scan 过滤和 `/cmd_vel` 激光安全门控。
方案从 FishBot 4WD 项目抽出，用于移植到两轮平衡雷达小车。

- 详细说明（架构、QoS、TF、移植参数、平衡车注意事项、验收步骤）见 [SKILL.md](SKILL.md)
- ROS 2 工作空间：`ros2_ws/src/`
  - `ydlidar_ros2/`（包名 `ydlidar`）：雷达驱动，发布 `/scan`
  - `lidar_avoidance/`：launch（驱动 + 静态 TF + 门控）、`scan_gate` 门控节点、纯几何 `safety.py` 及单测
- `tools/`：`check_lidar.py`（只读体检）、`scan_direction_probe.py`（雷达朝向标定）

## 作为 skill 安装

```bash
git clone <本仓库地址> ~/.claude/skills/lidar-obstacle-avoidance
```

## 快速开始

```bash
cd ros2_ws
source /opt/ros/<distro>/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
ros2 launch lidar_avoidance lidar.launch.py            # 网络模式，原车参数
python3 ../tools/check_lidar.py                         # 另开终端做体检
```

> ⚠ launch 和 yaml 里的雷达外参、车体尺寸、避障阈值都是**原车数值，新车必须重新标定**。

## 剔除了什么

底盘运控和 ESP32 固件、micro-ROS、网页控制台、SLAM（slam_toolbox）、AMCL、Nav2、前沿探索、EKF/rf2o 里程计、禁行带都不在本仓库。
原 `velocity_gate` 里依赖这些模块的功能（map TF 健康检查、禁行带监督、网页控制台监督、放行/脱困服务）已删掉，只留下激光避障部分。

## 许可证

- `ros2_ws/src/ydlidar_ros2/`：GPL-3.0-or-later，© 2025 合肥幻刃科技有限责任公司，见该目录下的 `LICENSE`
- 其余文件：Apache-2.0，见根目录 [LICENSE](LICENSE)
