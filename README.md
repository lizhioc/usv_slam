# USV SLAM 工作空间

本工作空间用于实船上的定位、二维激光建图和静态地图全局路径规划，当前使用 STM32 串口数据、思岚 S2 激光雷达、`robot_localization` 的 EKF、`slam_toolbox` 和 Nav2 全局规划器。

## 当前数据链路

```text
STM32 串口 /dev/ttyTHS1
  -> usvslam_serial/serial_receiver
  -> /usv/gps/fix       sensor_msgs/NavSatFix
  -> /usv/imu/data      sensor_msgs/Imu
  -> /usv/twist         geometry_msgs/TwistWithCovarianceStamped

思岚 S2 /dev/ttyUSB0
  -> rplidar_ros/rplidar_node
  -> /scan              sensor_msgs/LaserScan

GPS 适配
  -> gps_odometry_node
  -> /usv/odom/gps      nav_msgs/Odometry

定位融合
  -> robot_localization/ekf_node
  -> /odometry/filtered nav_msgs/Odometry
  -> TF: odom -> base_link

建图
  -> slam_toolbox
  -> /map
  -> TF: map -> odom

静态地图规划
  -> nav2_map_server
  -> nav2_amcl
  -> nav2_planner
  -> usvslam_navigation/rviz_goal_planner
  -> /planned_global_path nav_msgs/Path

船体模型
  -> robot_state_publisher
  -> /robot_description
  -> TF: base_link -> lidar_link/gps_link/imu_link/...
```

当前 EKF 融合 GPS 的 x/y 位置和 IMU 的 roll/pitch/yaw。三轴角速度 `angular_velocity_x/y/z` 暂时没有启用，等提供后再打开。

## 数据解析示例

STM32 通过 `/dev/ttyTHS1` 发送 54 字节数据帧，`serial_receiver.cpp` 会完成帧头搜索、CRC 校验、字段解析，并发布 GPS、IMU 和速度相关 ROS 2 标准话题。

如果要先查看是否接收到单片机传感器数据包，则运行：

```bash
ros2 launch usvslam_serial serial_receiver.launch.py
```

确认有数据后请关闭该节点，避免运行后续 launch 命令时重复启动。

![串口接收与解析日志](docs/images/serlog.gif)

## 建图效果

RViz 中可以同时查看无人船模型、思岚 S2 雷达扫描、EKF 里程计、TF 和 `slam_toolbox` 生成的二维栅格地图。

放大视角：

![USV SLAM 放大视角](docs/images/slam1.gif)

缩小视角：

![USV SLAM 缩小视角](docs/images/slam2.gif)

## 拉取思岚雷达驱动

本仓库不包含 `rplidar_ros` 功能包。拉取本工作空间后，请根据本机操作系统、ROS 版本和所使用的思岚雷达型号，自行选择匹配的 `rplidar_ros` 版本或分支。

当前工程使用 ROS 2，因此以官方仓库的 `ros2` 分支为例。在工作空间根目录执行：

```bash
git clone --branch ros2 --single-branch \
  https://github.com/Slamtec/rplidar_ros.git \
  src/rplidar_ros
```

功能包应位于以下目录：

```text
<工作空间根目录>/src/rplidar_ros
```

拉取完成后，再按下文步骤安装依赖并编译工作空间。

## 编译

```bash
cd /home/jetson/usvslam_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 启动定位与建图

默认会启动串口、雷达、GPS 适配、EKF、slam_toolbox 和 RViz：

```bash
cd /home/jetson/usvslam_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch usvslam_localization_mapping localization_mapping.launch.py
```

RViz 中会显示 `/map`、`/scan`、`/odometry/filtered`、TF 和从仿真工程移植过来的无人船 RobotModel。

SSH 登录但要显示到 Jetson 本机屏幕时：

```bash
export DISPLAY=:0
ros2 launch usvslam_localization_mapping localization_mapping.launch.py display:=:0
```

只后台运行，不打开 RViz：

```bash
ros2 launch usvslam_localization_mapping localization_mapping.launch.py rviz:=false
```

## 启动静态地图规划

该模式会启动串口、雷达、RobotModel、GPS 里程计、EKF、静态地图、AMCL、Nav2 planner 和 RViz，但会关闭 `slam_toolbox` 建图。默认地图是：

```text
/home/jetson/usvslam_ws/maps/nanshan_lake.yaml
```

启动：

```bash
cd /home/jetson/usvslam_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch usvslam_navigation static_navigation.launch.py
```

在 RViz 中先用 `2D Pose Estimate` 给 AMCL 初始位姿，再用 `2D Goal Pose` 点目标点。节点会调用 `compute_path_to_pose`，并把结果发布为：

```text
/planned_global_path  nav_msgs/Path
```

这一路只做静态地图路径规划，不做路径跟踪，不发布 `/cmd_vel_nav`，也不向 STM32 下发控制或路径点。

如果不打开 RViz，可以直接给起点和终点规划；运行前仍需要已有可用的 `map -> base_link` TF，例如 AMCL 已经收到初始位姿，或者外部定位节点正在发布 `map -> odom`：

```bash
ros2 launch usvslam_navigation static_navigation.launch.py rviz:=false
ros2 run usvslam_navigation global_path_client --ros-args \
  -p start_x:=0.0 -p start_y:=0.0 \
  -p goal_x:=10.0 -p goal_y:=5.0
```

如果已有可用的 `map -> base_link` TF，也可以不传 `start_x/start_y`，规划器会使用当前船位作为起点。

## 常用检查命令

查看关键话题：

```bash
ros2 topic list -t
```

检查雷达频率：

```bash
ros2 topic hz /scan
```

检查 EKF 输出：

```bash
ros2 topic echo --once /odometry/filtered
```

检查 TF：

```bash
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map base_link
```

保存地图，保存时自定义地图名称，文件会保存到当前工作空间的 `maps` 文件夹下：

```bash
MAP_NAME=my_map
ros2 run nav2_map_server map_saver_cli -f /home/jetson/usvslam_ws/maps/${MAP_NAME}
```

例如 `MAP_NAME=test1` 会生成：

```text
/home/jetson/usvslam_ws/maps/test1.yaml
/home/jetson/usvslam_ws/maps/test1.pgm
```

如果同名地图已经存在，建议换一个新的 `MAP_NAME`，或者先删除旧的同名 `.yaml` 和 `.pgm` 文件。

## 常用参数

串口设备默认是 `/dev/ttyTHS1`，雷达设备默认是 `/dev/ttyUSB0`。如果设备号变化，可以启动时指定：

```bash
ros2 launch usvslam_localization_mapping localization_mapping.launch.py \
  serial_device:=/dev/ttyTHS1 \
  lidar_serial_port:=/dev/ttyUSB0
```

如果雷达安装位置不是 `base_link` 原点，需要修改 `localization_mapping.launch.py` 里的 `base_link -> laser` 静态变换。

## 雷达方向调整

当前雷达数据使用独立的 `laser` 坐标系，默认静态变换为：

```text
base_link -> laser
x=0.2, y=0.0, z=0.45, roll=0, pitch=0, yaw=3.14159
```

当前思岚 S2 的默认安装方向已经按实测反转 180 度，`lidar_yaw` 默认就是 `3.14159`，正常启动时不需要再指定：

```bash
ros2 launch usvslam_localization_mapping localization_mapping.launch.py
```

如果后续重新安装雷达，RViz 里 `/scan` 方向又和船体模型不一致，可以再通过启动参数临时调整：

```text
雷达前后反了：lidar_yaw:=0.0 或 lidar_yaw:=3.14159
雷达向左偏 90 度：lidar_yaw:=1.5708
雷达向右偏 90 度：lidar_yaw:=-1.5708
扫描方向镜像或顺逆时针不对：尝试 lidar_inverted:=true
前后方向仍不对：尝试 lidar_flip_x_axis:=true
```

也可以同时指定：

```bash
ros2 launch usvslam_localization_mapping localization_mapping.launch.py \
  lidar_yaw:=3.14159 \
  lidar_inverted:=true
```

## 静止时模型轻微漂移

如果船没有动，但 RViz 里的模型或 EKF 箭头在缓慢移动，通常是 GPS 经纬度抖动导致的。当前 `/usv/odom/gps` 由 GPS 经纬度换算成本地 x/y，GPS 在静止时也可能产生几十厘米到数米的跳动，EKF 会跟随这个位置变化。

可以用下面命令检查：

```bash
ros2 topic echo /usv/gps/fix
ros2 topic echo /usv/odom/gps
ros2 topic echo /odometry/filtered
```

如果静止时 `/usv/odom/gps` 的 x/y 一直变化，说明主要是 GPS 抖动。后续可以通过增大 GPS 协方差、增加静止检测、融合真实 yaw/速度或使用更稳定的定位源来减小漂移。
