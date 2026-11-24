# AutoDRIVE Multi-Agent F1TENTH Autonomous Racing Architecture

This package provides a multi-agent autonomous racing and co-simulation framework for AutoDRIVE 24 on ROS 2 Humble.

## Supported Multi-Agent Architecture

```
/autodrive/
  ├── f1tenth_1/
  │    ├── lidar              [sensor_msgs/msg/LaserScan]
  │    ├── imu                [sensor_msgs/msg/Imu]
  │    ├── ips                [geometry_msgs/msg/Point]
  │    ├── speed              [std_msgs/msg/Float32]
  │    ├── throttle           [std_msgs/msg/Float32]
  │    ├── steering           [std_msgs/msg/Float32]
  │    ├── left_encoder       [sensor_msgs/msg/JointState]
  │    ├── right_encoder      [sensor_msgs/msg/JointState]
  │    ├── front_camera       [sensor_msgs/msg/Image]
  │    ├── throttle_command   [std_msgs/msg/Float32]
  │    └── steering_command   [std_msgs/msg/Float32]
  │
  ├── f1tenth_2/
  │    ├── lidar              [sensor_msgs/msg/LaserScan]
  │    ├── imu                [sensor_msgs/msg/Imu]
  │    ├── ips                [geometry_msgs/msg/Point]
  │    ├── speed              [std_msgs/msg/Float32]
  │    ├── throttle           [std_msgs/msg/Float32]
  │    ├── steering           [std_msgs/msg/Float32]
  │    ├── left_encoder       [sensor_msgs/msg/JointState]
  │    ├── right_encoder      [sensor_msgs/msg/JointState]
  │    ├── front_camera       [sensor_msgs/msg/Image]
  │    ├── throttle_command   [std_msgs/msg/Float32]
  │    └── steering_command   [std_msgs/msg/Float32]
  │
  └── race_status             [std_msgs/msg/String]
```

## Quickstart

### 1. Build the Package
```bash
cd ~/autodrive_ws
source /opt/ros/humble/setup.bash
source venv/bin/activate
colcon build --symlink-install --packages-select autodrive_multiagent
source install/setup.bash
```

### 2. Launch Multi-Agent Racing System
```bash
ros2 launch autodrive_multiagent multiagent_racing.launch.py
```

### 3. Verify Isolation & Racing Topics
```bash
ros2 topic list | grep autodrive
ros2 topic echo /autodrive/race_status
```
