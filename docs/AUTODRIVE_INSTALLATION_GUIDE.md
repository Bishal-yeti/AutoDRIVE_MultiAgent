# 🏎️ AutoDRIVE Multi-Agent Autonomous Racing: Complete Installation & Setup Guide

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-HUMBLE-1e293b?style=for-the-badge&logo=ros&logoColor=white&labelColor=0f172a)
![Python 3.10](https://img.shields.io/badge/PYTHON-3.10-2563eb?style=for-the-badge&logo=python&logoColor=white&labelColor=1e293b)
![Unity Engine](https://img.shields.io/badge/SIMULATOR-UNITY_3D-000000?style=for-the-badge&logo=unity&logoColor=white&labelColor=1e293b)
![License](https://img.shields.io/badge/LICENSE-MIT%20%2F%20BSD-16a34a?style=for-the-badge&labelColor=1e293b)

This guide provides the complete, zero-to-racing installation procedure for deploying the **AutoDRIVE Multi-Agent Autonomous Racing System** on **Ubuntu 22.04 LTS with ROS 2 Humble**.

---

## 📑 Table of Contents

1. [System Requirements & Architecture](#1-system-requirements--architecture)
2. [⚡ Quick Install (Recommended: Automated 1-Script Setup)](#2--quick-install-recommended-automated-1-script-setup)
3. [Manual Installation & Setup (Alternative)](#3-manual-installation--setup-alternative)
   - [Step 1: Install ROS 2 Humble & Build Tools](#step-1-install-ros-2-humble--build-tools)
   - [Step 2: Clone Workspace](#step-2-clone-workspace)
   - [Step 3: Setup Python Environment & Pinned Dependencies](#step-3-setup-python-environment--pinned-dependencies)
   - [Step 4: Build ROS 2 Packages](#step-4-build-ros-2-packages)
4. [Simulator Setup & Dual-Car Scene Cloning](#4-simulator-setup--dual-car-scene-cloning)
5. [Running Multi-Agent Autonomous Racing](#5-running-multi-agent-autonomous-racing)
6. [Interactive Teleoperation](#6-interactive-teleoperation)
7. [Real-Time Telemetry & Monitoring](#7-real-time-telemetry--monitoring)
8. [Running Single-Agent ("Normal") Mode](#8-running-single-agent-normal-mode)
9. [Troubleshooting & Common Pitfalls](#9-troubleshooting--common-pitfalls)

---

## 1. System Requirements & Architecture

- **Operating System**: Ubuntu 22.04 LTS (Jammy Jellyfish) x86_64
- **ROS 2 Distribution**: ROS 2 Humble Hawksbill
- **Python**: Python 3.10.x
- **Hardware**: Dedicated GPU (NVIDIA/AMD/Intel) recommended for running the Unity 3D simulator window smoothly at 60 FPS.
- **Port Allocation**:
  - `4567`: WebSocket port (AutoDRIVE Simulator ↔ ROS 2 Bridge communication)
  - `ROS_DOMAIN_ID`: Dedicated ROS 2 isolated DDS domain (user-chosen, 0-101)

> [!IMPORTANT]
> ### 🚨 CRITICAL MARKER: CHOOSE YOUR OWN UNIQUE `ROS_DOMAIN_ID`
> In ROS 2, `ROS_DOMAIN_ID` partitions the DDS network. **Avoid using a default ID in shared lab/classroom networks** to prevent interference and cross-talk between different users' vehicles.
> ```bash
> export ROS_DOMAIN_ID=<YOUR_UNIQUE_ID>   # Choose any integer between 0 and 101 (e.g. 42)
> ```
> **Every terminal** interacting with the simulator or ROS 2 nodes must have the exact same ID set! Verify with `echo $ROS_DOMAIN_ID`.

---

## 2. ⚡ Quick Install (Recommended: Automated 1-Script Setup)

The repository provides an automated installation script `install.sh` that checks system dependencies, creates a Python virtual environment with pinned versions, builds all packages, and prepares the simulator scene.

```bash
# 1. Clone the repository
git clone https://github.com/Bishal-yeti/AutoDRIVE_MultiAgent.git autodrive_ws
cd autodrive_ws

# 2. Run the automated installer
chmod +x install.sh
./install.sh
```

Once installed, simply activate the environment and launch:
```bash
source env.sh
./run_multiagent.sh race
```

---

## 3. Manual Installation & Setup (Alternative)

If you prefer to configure each component manually, follow the steps below:

### Step 1: Install ROS 2 Humble & Build Tools

Ensure your system has ROS 2 Humble and essential robotics dependencies:

```bash
# 1. Ensure UTF-8 locale
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 2. Install ROS 2 Humble & development libraries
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

### Step 2: Clone Workspace

Clone the repository directly as your ROS 2 workspace:

```bash
git clone https://github.com/Bishal-yeti/AutoDRIVE_MultiAgent.git autodrive_ws
cd autodrive_ws
```

### Step 3: Setup Python Environment & Pinned Dependencies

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

# 3. Install strictly pinned dependencies from requirements.txt
pip install --upgrade pip setuptools wheel
pip install -r requirements.txt
```

Verify your NumPy version:
```bash
python3 -c "import numpy; print('NumPy version:', numpy.__version__)"
# Expected output: NumPy version: 1.26.4
```

### Step 4: Build ROS 2 Packages

With your virtual environment active, build the workspace using `colcon`:

```bash
cd ~/autodrive_ws

# 1. Source ROS 2 base
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7

# 2. Build all packages
colcon build --symlink-install

# 3. Source the workspace install setup
source ~/autodrive_ws/install/setup.bash
```

---

## 4. Simulator Setup & Dual-Car Scene Cloning

### 4.1 Download the Simulator
Download the standalone Linux simulator **AutoDRIVE Simulator 2024 Practice**:
```bash
mkdir -p ~/Downloads
cd ~/Downloads
# Extract the AutoDRIVE Simulator zip/tarball here so that the executable is at:
# ~/Downloads/AutoDRIVE_Sim_2024_Practice/AutoDRIVE Simulator.x86_64
chmod +x ~/Downloads/AutoDRIVE_Sim_2024_Practice/"AutoDRIVE Simulator.x86_64"
```

### 4.2 Dual-Car Scene Cloning (`level0`)
The stock simulator scene contains only one car (`f1tenth_1`). To spawn two physical vehicles in the exact same physics scene, run the automated cloner tool:

```bash
cd ~/autodrive_ws
python3 tools/clone_two_cars.py
```

> [!TIP]
> 👉 **For the complete, in-depth step-by-step walkthrough, starting grid parameters, and troubleshooting, read the dedicated guide: [docs/HOW_TO_SPAWN_SECOND_CAR.md](HOW_TO_SPAWN_SECOND_CAR.md)**.

Options for `tools/clone_two_cars.py`:
- `--sim-dir /path/to/AutoDRIVE_Sim_2024_Practice`: Specify custom simulator location
- `--status`: Check if the current scene is single-car or dual-car
- `--restore`: Revert scene back to original single-car mode

What this tool does automatically:
1. Backs up the original single-car scene to `Data/level0.original_single_car`.
2. Clones all 2,399 GameObject components of `f1tenth_1` (Colliders, WheelColliders, Rigidbodies, and WebSocket keys) into `f1tenth_2`.
3. Places both cars on the Porto starting grid:
   - **Car 1 (`f1tenth_1`)**: Leader / Pole position $(-3.03, 0.01, 0.80)$
   - **Car 2 (`f1tenth_2`)**: Follower position $(-4.22, 0.01, 0.65)$
4. Multiplexes bidirectional telemetry on port `4567`.

---

## 5. Running Multi-Agent Autonomous Racing

### Method A: One-Command Master Launcher (Recommended)

Run the included master launcher script:

```bash
cd ~/autodrive_ws
./run_multiagent.sh race
```

This single command:
1. Validates and clears port `4567` if held by previous sessions.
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
source ~/autodrive_ws/env.sh
ros2 launch autodrive_multiagent multiagent_racing.launch.py
```

#### **Terminal 2: Launch AutoDRIVE Simulator**
```bash
cd ~/Downloads/AutoDRIVE_Sim_2024_Practice
DISPLAY=:0 ./'AutoDRIVE Simulator.x86_64' -screen-width 1280 -screen-height 720 -screen-fullscreen 0
```

---

## 6. Interactive Teleoperation

You can manually drive either or both vehicles using keyboard teleoperation:

```bash
source ~/autodrive_ws/env.sh
./run_multiagent.sh teleop
# or: ros2 run autodrive_multiagent teleop_multi
```

- Press `[1]` to select Vehicle 1 (`f1tenth_1`)
- Press `[2]` to select Vehicle 2 (`f1tenth_2`)
- Press `[3]` to control both simultaneously
- Use `W`/`A`/`S`/`D` to throttle and steer
- Press `[Q]` to center steer, `[E]` to coast, `[X]` for full stop

---

## 7. Real-Time Telemetry & Monitoring

In a separate terminal, monitor real-time telemetry from both vehicles:

```bash
source ~/autodrive_ws/env.sh

# Real-time position, speed, inter-vehicle headway, and collision status:
./run_multiagent.sh status
# or: ros2 topic echo /autodrive/race_status

# Individual car lap completions and dynamic pace scaling:
./run_multiagent.sh laps
```

### Telemetry Topic Reference

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/autodrive/race_status` | `std_msgs/String` (JSON) | Live status: speeds, distance between cars, collisions |
| `/autodrive/f1tenth_1/lap_info` | `std_msgs/String` | Car 1 completed laps, lap time, current pace |
| `/autodrive/f1tenth_2/lap_info` | `std_msgs/String` | Car 2 completed laps, lap time, current pace |
| `/autodrive/f1tenth_1/lidar` | `sensor_msgs/LaserScan` | 1081-ray LiDAR data from Car 1 |
| `/autodrive/f1tenth_2/lidar` | `sensor_msgs/LaserScan` | 1081-ray LiDAR data from Car 2 |
| `/autodrive/f1tenth_1/throttle_command` | `std_msgs/Float32` | Car 1 throttle command $[-1.0, 1.0]$ |
| `/autodrive/f1tenth_1/steering_command` | `std_msgs/Float32` | Car 1 steering command $[-1.0, 1.0]$ |
| `/autodrive/f1tenth_2/throttle_command` | `std_msgs/Float32` | Car 2 throttle command $[-1.0, 1.0]$ |
| `/autodrive/f1tenth_2/steering_command` | `std_msgs/Float32` | Car 2 steering command $[-1.0, 1.0]$ |

---

## 8. Running Single-Agent ("Normal") Mode

To run standard single-car AutoDRIVE configurations for solo time trials:

```bash
# 1. Restore single-car scene (if cloned)
python3 tools/clone_two_cars.py --restore

# 2. Launch single-agent bridge
source ~/autodrive_ws/env.sh
ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py
```

---

## 9. Troubleshooting & Common Pitfalls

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
  ./run_multiagent.sh stop
  # or: sudo fuser -k 4567/tcp || pkill -f multiagent_bridge
  ```

### 3. Socket.IO Handshake Error / 400 Bad Request
- **Cause**: Modern `python-socketio 5.x` is installed. Unity AutoDRIVE speaks Socket.IO v2.
- **Fix**:
  ```bash
  source ~/autodrive_ws/venv/bin/activate
  pip install "python-socketio==4.2.0" "python-engineio==3.13.0"
  ```

### 4. Simulator window opens as a black screen
- **Cause**: OpenGL / Mesa hardware acceleration mismatch in WSL2 or virtual machine.
- **Fix**:
  ```bash
  export MESA_LOADER_DRIVER_OVERRIDE=zink
  # or force software rendering:
  export LIBGL_ALWAYS_SOFTWARE=1
  ```
