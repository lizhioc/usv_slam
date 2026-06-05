# USV SLAM 工作空间

本工作空间用于实船上的定位与二维激光建图，当前使用 STM32 串口数据、思岚 S2 激光雷达、`robot_localization` 的 EKF，以及 `slam_toolbox`。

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
```

当前 EKF 融合 GPS 的 x/y 位置和 IMU 的 roll/pitch/yaw。三轴角速度 `angular_velocity_x/y/z` 暂时没有启用，等提供后再打开。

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

SSH 登录但要显示到 Jetson 本机屏幕时：

```bash
export DISPLAY=:0
ros2 launch usvslam_localization_mapping localization_mapping.launch.py display:=:0
```

只后台运行，不打开 RViz：

```bash
ros2 launch usvslam_localization_mapping localization_mapping.launch.py rviz:=false
```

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

保存地图：

```bash
mkdir -p /home/jetson/usvslam_ws/maps
ros2 run nav2_map_server map_saver_cli -f /home/jetson/usvslam_ws/maps/usvslam_map
```

## 常用参数

串口设备默认是 `/dev/ttyTHS1`，雷达设备默认是 `/dev/ttyUSB0`。如果设备号变化，可以启动时指定：

```bash
ros2 launch usvslam_localization_mapping localization_mapping.launch.py \
  serial_device:=/dev/ttyTHS1 \
  lidar_serial_port:=/dev/ttyUSB0
```

如果雷达安装位置不是 `base_link` 原点，需要修改 `localization_mapping.launch.py` 里的 `base_link -> laser` 静态变换。
