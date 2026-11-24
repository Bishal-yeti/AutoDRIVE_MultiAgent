# 🏎️ AutoDRIVE Multi-Agent Autonomous Racing: Complete Step-by-Step Installation & Setup Guide

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-HUMBLE-1e293b?style=for-the-badge&logo=ros&logoColor=white&labelColor=0f172a)
![Python 3.10](https://img.shields.io/badge/PYTHON-3.10-2563eb?style=for-the-badge&logo=python&logoColor=white&labelColor=1e293b)
![Unity Engine](https://img.shields.io/badge/SIMULATOR-UNITY_3D-000000?style=for-the-badge&logo=unity&logoColor=white&labelColor=1e293b)
![License](https://img.shields.io/badge/LICENSE-MIT%20%2F%20BSD-16a34a?style=for-the-badge&labelColor=1e293b)

This guide provides the complete, zero-to-racing installation procedure for deploying the **AutoDRIVE Multi-Agent Autonomous Racing System** on **Ubuntu 22.04 LTS with ROS 2 Humble**.

---

## 📑 Table of Contents

1. [System Requirements & Architecture](#1-system-requirements--architecture)
2. [Step 1: Install ROS 2 Humble & Build Dependencies](#step-1-install-ros-2-humble--build-dependencies)
3. [Step 2: Clone Repository & Setup Workspace](#step-2-clone-repository--setup-workspace)
4. [Step 3: Setup Python Environment & Pinned Dependencies](#step-3-setup-python-environment--pinned-dependencies)
5. [Step 4: Build the ROS 2 Packages](#step-4-build-the-ros-2-packages)
6. [Step 5: AutoDRIVE Simulator Setup & Scene Preparation](#step-5-autodrive-simulator-setup--scene-preparation)
7. [Step 6: Running Multi-Agent Autonomous Racing](#step-6-running-multi-agent-autonomous-racing)
8. [Step 7: Real-Time Telemetry & Monitoring](#step-7-real-time-telemetry--monitoring)
9. [Step 8: Running the Single-Agent ("Normal") Bridge](#step-8-running-the-single-agent-normal-bridge)
10. [Troubleshooting & Common Pitfalls](#10-troubleshooting--common-pitfalls)

---

## 1. System Requirements & Architecture

- **Operating System**: Ubuntu 22.04 LTS (Jammy Jellyfish) x86_64
- **ROS 2 Distribution**: ROS 2 Humble Hawksbill
- **Python**: Python 3.10.x
- **Hardware**: Dedicated GPU (NVIDIA/AMD/Intel) recommended for running the Unity 3D simulator window smoothly at 60 FPS.
- **Port Allocation**:
  - `4567`: WebSocket port (AutoDRIVE Simulator ↔ ROS 2 Bridge communication)
  - `ROS_DOMAIN_ID=7`: Dedicated ROS 2 isolated DDS domain

---

## Step 1: Install ROS 2 Humble & Build Dependencies

If you already have ROS 2 Humble installed, skip to **Step 2**. Otherwise, install ROS 2 Humble and essential development tools:

```bash
# 1. Ensure UTF-8 locale
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 2. Add ROS 2 apt repository
sudo apt install -y software-properties-common curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(source /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 3. Install ROS 2 Humble Desktop & Robotics Libraries
sudo apt update
sudo apt install -y \
    ros-humble-desktop \
    ros-humble-cv-bridge \
    ros-humble-tf-transformations \
    ros-humble-ackermann-msgs \
    python3-colcon-common-extensions \
    python3-pip \
    python3-venv \
    git \
    libgl1-mesa-glx \
    libgl1-mesa-dri
```

---

## Step 2: Clone Repository & Setup Workspace

Create a dedicated ROS 2 workspace (e.g. `autodrive_ws`):

```bash
# 1. Create workspace directory structure
mkdir -p ~/autodrive_ws/src
cd ~/autodrive_ws/src

# 2. Clone the repository
git clone https://github.com/Bishal-yeti/F1Tenth-Repository.git

# 3. Symlink / copy packages into your workspace
cd ~/autodrive_ws/src
ln -s F1Tenth-Repository/src/autodrive_multiagent .
ln -s F1Tenth-Repository/src/autodrive_f1tenth .
cp F1Tenth-Repository/run_multiagent.sh ~/autodrive_ws/
chmod +x ~/autodrive_ws/run_multiagent.sh
```

---

## Step 3: Setup Python Environment & Pinned Dependencies

> [!CAUTION]
> **Strict Version Pinning is Required!**
> - **`numpy==1.26.4`**: `numpy 2.x` breaks ROS 2 Humble's C-bindings in `cv_bridge` with an `AttributeError: _ARRAY_API not found` error.
> - **`python-socketio==4.2.0` & `python-engineio==3.13.0`**: The AutoDRIVE Unity simulator uses **Socket.IO Protocol v2**. Modern `socketio 5.x` uses Engine.IO v4/v5, which immediately rejects the simulator's connection handshake.

Create a virtual environment with system site-packages enabled so it can access ROS 2's Python packages while pinning required libraries:

```bash
# 1. Create virtual environment
python3 -m venv ~/autodrive_ws/venv --system-site-packages

# 2. Activate virtual environment
source ~/autodrive_ws/venv/bin/activate

# 3. Install strictly pinned dependencies
pip install --upgrade pip setuptools wheel
pip install \
    "numpy==1.26.4" \
    "python-socketio==4.2.0" \
    "python-engineio==3.13.0" \
    "gevent==26.9.0" \
    "gevent-websocket==0.10.1" \
    "UnityPy==1.25.4" \
    "scipy==1.15.3" \
    "scikit-image==0.25.2" \
    "opencv-contrib-python==4.11.0.86" \
    "transforms3d==0.4.2" \
    "matplotlib==3.10.9" \
    "Pillow==12.3.0"
```

Verify your numpy version does not exceed `1.x`:
```bash
python3 -c "import numpy; print('NumPy version:', numpy.__version__)"
# Expected output: NumPy version: 1.26.4
```

---

## Step 4: Build the ROS 2 Packages

With your environment active, build the ROS 2 packages using `colcon`:

```bash
cd ~/autodrive_ws

# 1. Source ROS 2 base
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7

# 2. Build the workspace
colcon build --symlink-install --packages-select autodrive_multiagent autodrive_f1tenth

# 3. Source the workspace install setup
source ~/autodrive_ws/install/setup.bash
```

---

## Step 5: AutoDRIVE Simulator Setup & Scene Preparation

### 5.1 Download the Simulator
Download the standalone Linux simulator **AutoDRIVE Simulator 2024 Practice**:
```bash
mkdir -p ~/Downloads
cd ~/Downloads
# Extract the AutoDRIVE Simulator zip/tarball here so that the executable is at:
# ~/Downloads/AutoDRIVE_Sim_2024_Practice/AutoDRIVE Simulator.x86_64
chmod +x ~/Downloads/AutoDRIVE_Sim_2024_Practice/"AutoDRIVE Simulator.x86_64"
```

### 5.2 Dual-Car Scene Cloning (`level0`)
The stock simulator scene contains only one car (`f1tenth_1`). To spawn two physical vehicles in the exact same physics scene, run the automated cloner script:

```bash
cd ~/autodrive_ws/src/F1Tenth-Repository
python3 tools/clone_two_cars.py
```
What this script does automatically:
1. Backs up the original single-car scene to `Data/level0.original_single_car`.
2. Clones all 2,399 GameObject components of `f1tenth_1` (Colliders, WheelColliders, Rigidbodies, and WebSocket keys) into `f1tenth_2`.
3. Places both cars on the main straightaway starting grid:
   - **Car 1 (`f1tenth_1`)**: Leader / Pole position $(-3.03, 0.01, 0.80)$
   - **Car 2 (`f1tenth_2`)**: Follower position $(-4.22, 0.01, 0.65)$

---

## Step 6: Running Multi-Agent Autonomous Racing

### Method A: One-Command Master Launcher (Recommended)

Run the included master launcher script:

```bash
cd ~/autodrive_ws
./run_multiagent.sh race
```

This single command:
1. Checks and clears port `4567`.
2. Starts the multiplexed WebSocket bridge and dual Pure Pursuit controllers in ROS 2.
3. Launches the AutoDRIVE Simulator window connected to `DISPLAY=:0`.

To cleanly stop all nodes and the simulator at any time:
```bash
./run_multiagent.sh stop
```

---

### Method B: Manual Modular Execution (Separate Terminals)

If you prefer to run nodes in separate terminal tabs for debugging:

#### **Terminal 1: ROS 2 Multi-Agent Stack**
```bash
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
export ROS_DOMAIN_ID=7
export PYTHONPATH="~/autodrive_ws/venv/lib/python3.10/site-packages:$PYTHONPATH"

ros2 launch autodrive_multiagent multiagent_racing.launch.py
```

#### **Terminal 2: Launch AutoDRIVE Simulator**
```bash
cd ~/Downloads/AutoDRIVE_Sim_2024_Practice
DISPLAY=:0 ./'AutoDRIVE Simulator.x86_64' -screen-width 1280 -screen-height 720 -screen-fullscreen 0
```

---

## Step 7: Real-Time Telemetry & Monitoring

In a separate terminal, monitor real-time telemetry from both vehicles:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7

# Real-time position, speed, inter-vehicle headway, and collision status:
ros2 topic echo /autodrive/race_status

# Individual car lap completions and dynamic pace scaling:
ros2 topic echo /autodrive/f1tenth_1/lap_info
ros2 topic echo /autodrive/f1tenth_2/lap_info
```

### Telemetry Topic Reference

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/autodrive/race_status` | `std_msgs/String` (JSON) | Live status: speeds, distance between cars, collisions |
| `/autodrive/f1tenth_1/lap_info` | `std_msgs/String` | Car 1 completed laps, lap time, current pace |
| `/autodrive/f1tenth_2/lap_info` | `std_msgs/String` | Car 2 completed laps, lap time, current pace |
| `/autodrive/f1tenth_1/lidar` | `sensor_msgs/LaserScan` | 1081-ray LiDAR data from Car 1 |
| `/autodrive/f1tenth_2/lidar` | `sensor_msgs/LaserScan` | 1081-ray LiDAR data from Car 2 |

---

## Step 8: Running the Single-Agent ("Normal") Bridge

To run the standard single-car AutoDRIVE configuration for solo time trials:

```bash
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
export ROS_DOMAIN_ID=7

ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py
```

---

## 10. Troubleshooting & Common Pitfalls

### 1. `AttributeError: _ARRAY_API not found` in `cv_bridge`
- **Cause**: `numpy 2.x` was installed instead of `1.x`.
- **Fix**:
  ```bash
  source ~/autodrive_ws/venv/bin/activate
  pip install --force-reinstall "numpy==1.26.4"
  ```

### 2. Simulator cannot connect to port 4567
- **Cause**: An old bridge process is still bound to the port.
- **Fix**:
  ```bash
  sudo fuser -k 4567/tcp || pkill -f multiagent_bridge
  ```

### 3. Socket.IO Handshake Error / 400 Bad Request
- **Cause**: Modern `python-socketio 5.x` is installed. Unity AutoDRIVE speaks Socket.IO v2.
- **Fix**:
  ```bash
  pip install "python-socketio==4.2.0" "python-engineio==3.13.0"
  ```

### 4. Simulator window opens as a black screen
- **Cause**: OpenGL / Mesa hardware acceleration mismatch in WSL2 or VM.
- **Fix**:
  ```bash
  export MESA_LOADER_DRIVER_OVERRIDE=zink
  # or force software rendering:
  export LIBGL_ALWAYS_SOFTWARE=1
  ```
