# 🏎️ Complete Step-by-Step Guide: Spawning the Second Car on AutoDRIVE Simulator

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-HUMBLE-1e293b?style=for-the-badge&logo=ros&logoColor=white&labelColor=0f172a)
![Python 3.10](https://img.shields.io/badge/PYTHON-3.10-2563eb?style=for-the-badge&logo=python&logoColor=white&labelColor=1e293b)
![Unity Engine](https://img.shields.io/badge/SIMULATOR-UNITY_3D-000000?style=for-the-badge&logo=unity&logoColor=white&labelColor=1e293b)
![Status](https://img.shields.io/badge/FEATURE-MULTI--AGENT%20SPAWN-16a34a?style=for-the-badge&labelColor=1e293b)

This guide walks you through the exact procedure for cloning and spawning a second physical vehicle (**`f1tenth_2`**) into the **AutoDRIVE Simulator** (Unity 3D Engine) alongside the primary vehicle (**`f1tenth_1`**).

Both vehicles share the same physical 3D world with full collision physics, individual raycast LiDARs, wheel colliders, and independent ROS 2 control channels multiplexed over WebSocket port `4567`.

---

> [!IMPORTANT]
> ### 🚨 CRITICAL NETWORK REQUIREMENT: SET YOUR OWN UNIQUE `ROS_DOMAIN_ID`
> 
> ```bash
> export ROS_DOMAIN_ID=<YOUR_UNIQUE_ID>
> ```
> 
> **⚠️ DO NOT RELY ON A DEFAULT OR SHARED DOMAIN ID!**
> - In ROS 2, nodes automatically discover each other across the entire local network (LAN / Wi-Fi) via DDS multicast.
> - **If multiple students or colleagues in the same lab or classroom share the same domain ID, your vehicles will cross-talk!** Your controller will inadvertently send throttle/steering commands to another user's car, and your bridge will receive another user's LiDAR and pose telemetry, causing erratic control, phantom collisions, and packet loss.
> - **Each user MUST choose and export their OWN unique integer between `0` and `101`** (e.g., student ID digits, team number, or assigned station ID):
>   ```bash
>   export ROS_DOMAIN_ID=42   # Example: replace 42 with your own unique ID
>   ```
> - **Every single terminal** that interacts with your race session (launchers, controllers, teleop, or topic monitors) **MUST** export the exact same ID!
> 
> **Pro Tip — Set it permanently in your `~/.bashrc`**:
> ```bash
> echo "export ROS_DOMAIN_ID=42" >> ~/.bashrc   # Choose your unique number (0-101)
> source ~/.bashrc
> ```
> 
> **Verify your domain ID**:
> ```bash
> echo $ROS_DOMAIN_ID
> # Output must be your chosen ID (e.g. 42)
> ```

---

## 📑 Table of Contents

1. [How It Works: Under the Hood](#1-how-it-works-under-the-hood)
2. [Starting Grid Positions](#2-starting-grid-positions)
3. [Prerequisites](#3-prerequisites)
4. [Step-by-Step Procedure to Spawn the Second Car](#4-step-by-step-procedure-to-spawn-the-second-car)
   - [Step 1: Activate Environment](#step-1-activate-environment)
   - [Step 2: Run the Scene Cloner Tool](#step-2-run-the-scene-cloner-tool)
   - [Step 3: Verify Scene Configuration](#step-3-verify-scene-configuration)
5. [How to Run the Multi-Agent System](#5-how-to-run-the-multi-agent-system)
   - [Method A: 1-Command Master Launcher (Race Mode)](#method-a-1-command-master-launcher-race-mode)
   - [Method B: Interactive Keyboard Teleoperation](#method-b-interactive-keyboard-teleoperation)
   - [Method C: Manual Modular Launch (Multi-Terminal)](#method-c-manual-modular-launch-multi-terminal)
6. [Verifying Dual-Car Operation in ROS 2](#6-verifying-dual-car-operation-in-ros-2)
7. [How to Restore Original Single-Car Mode](#7-how-to-restore-original-single-car-mode)
8. [Troubleshooting & Common Questions](#8-troubleshooting--common-questions)

---

## 1. How It Works: Under the Hood

The stock **AutoDRIVE Simulator** comes with a pre-compiled Unity scene file (`Data/level0`) containing only **one** vehicle (`f1tenth_1`).

Instead of requiring Unity Editor to manually duplicate GameObjects and re-export the binary, this repository includes an automated binary patch tool: **[`tools/clone_two_cars.py`](file:///home/ad/autodrive_ws/tools/clone_two_cars.py)** powered by `UnityPy`.

```
┌────────────────────────────────────────────────────────────────────────┐
│                        Unity Scene (Data/level0)                       │
│                                                                        │
│  [Stock Scene]                                                         │
│  └── GameObject PID 90 ("F1TENTH")                                     │
│      ├── 2,399 components (Colliders, WheelColliders, Rigidbodies)     │
│      └── Socket PID 2933 (Arrays of Length 1)                          │
│                                                                        │
│                       ⬇  tools/clone_two_cars.py                       │
│                                                                        │
│  [Multi-Agent Scene]                                                   │
│  ├── Car 1: GameObject PID 90 ("F1TENTH") -> Grid Slot 1 (Pole)        │
│  ├── Car 2: GameObject PID 100090 ("F1TEN_2") -> Grid Slot 2 (P2)      │
│  │   └── 2,399 cloned components with internal PPtrs remapped          │
│  │   └── Driver camera disabled (prevents main viewport flicker)       │
│  └── Socket PID 2933 (Arrays updated to Length 2)                      │
│      └── Port 4567 multiplexes telemetry for BOTH vehicles!            │
└────────────────────────────────────────────────────────────────────────┘
```

---

## 2. Starting Grid Positions

When the scene is cloned, both cars are automatically placed onto the main straightaway starting grid of the **Porto Track**:

| Vehicle | Role | Grid Slot | Position $(X, Y, Z)$ | Rotation Quaternion $(x, y, z, w)$ |
| :--- | :--- | :--- | :--- | :--- |
| **`f1tenth_1`** | **Leader / Pole** | Left Lane | `(-3.03, 0.01, 0.80)` | `(0.0, 0.7071068, 0.0, 0.7071068)` |
| **`f1tenth_2`** | **Follower / P2** | Right Lane | `(-4.22, 0.01, 0.65)` | `(0.0, 0.7071068, 0.0, 0.7071068)` |

> [!NOTE]
> Car 2 is staggered **1.2 meters behind** Car 1 in the adjacent lane, providing an authentic motorsport starting grid.

---

## 3. Prerequisites

Before running the scene cloner, ensure:

1. **AutoDRIVE Simulator** is downloaded and extracted. The recommended location is:
   ```bash
   ~/Downloads/AutoDRIVE_Sim_2024_Practice
   ```
   Ensure the executable has execute permissions:
   ```bash
   chmod +x ~/Downloads/AutoDRIVE_Sim_2024_Practice/"AutoDRIVE Simulator.x86_64"
   ```

2. **Workspace Setup**: If you haven't run the installer yet:
   ```bash
   cd ~/autodrive_ws
   ./install.sh
   ```

---

## 4. Step-by-Step Procedure to Spawn the Second Car

### Step 1: Activate Environment

Open a terminal and source the workspace environment:

```bash
cd ~/autodrive_ws
source env.sh
```

> [!TIP]
> `source env.sh` activates `venv`, sources ROS 2 Humble, and checks `ROS_DOMAIN_ID`. Remember to export your own unique ID: `export ROS_DOMAIN_ID=<YOUR_UNIQUE_ID>`.

---

### Step 2: Run the Scene Cloner Tool

You can run the cloner via the master runner or directly via Python:

#### Option A: Using the Master Runner CLI (Easiest)
```bash
./run_multiagent.sh clone
```

#### Option B: Using the Python Tool Directly
```bash
python3 tools/clone_two_cars.py
```

#### Option C: Specifying a Custom Simulator Directory
If your simulator is located somewhere other than `~/Downloads/AutoDRIVE_Sim_2024_Practice`:
```bash
python3 tools/clone_two_cars.py --sim-dir /path/to/AutoDRIVE_Sim_2024_Practice
```

---

### Step 3: Verify Scene Configuration

Check the status of the simulator scene file:

```bash
python3 tools/clone_two_cars.py --status
```

**Expected Output:**
```
Simulator Data Dir : /home/.../Downloads/AutoDRIVE_Sim_2024_Practice/Data
Active Scene State : Dual-Car Multi-Agent (2 vehicles)
Original Backup    : Present
```

If it displays **`Dual-Car Multi-Agent (2 vehicles)`**, the second car is successfully configured!

---

## 5. How to Run the Multi-Agent System

Once the scene is cloned, launch both cars using any of the methods below.

> [!IMPORTANT]
> Always verify that your terminal has your unique `export ROS_DOMAIN_ID=<YOUR_UNIQUE_ID>` set before launching!

### Method A: 1-Command Master Launcher (Race Mode)

This is the recommended one-step command that automatically:
1. Validates and frees WebSocket port `4567`.
2. Starts the ROS 2 WebSocket bridge and optimal raceline controllers for both cars.
3. Launches the AutoDRIVE Simulator window with both vehicles on the grid.

```bash
source env.sh
./run_multiagent.sh race
```

To stop the race at any time, press **`Ctrl+C`** or run:
```bash
./run_multiagent.sh stop
```

---

### Method B: Interactive Keyboard Teleoperation

To manually drive either or both vehicles using your keyboard:

1. In Terminal 1, start the simulator:
   ```bash
   source env.sh
   ./run_multiagent.sh nodes
   ```
2. In Terminal 2, start the simulator window (if not launched):
   ```bash
   source env.sh
   ./run_multiagent.sh sim
   ```
3. In Terminal 3, launch teleoperation:
   ```bash
   source env.sh
   ./run_multiagent.sh teleop
   ```

**Keyboard Controls:**
- Press `[1]` : Drive **Vehicle 1** (`f1tenth_1`)
- Press `[2]` : Drive **Vehicle 2** (`f1tenth_2`)
- Press `[3]` : Drive **Both Vehicles** simultaneously (Synced)
- `W` / `S` : Throttle / Brake
- `A` / `D` : Steer Left / Steer Right
- `Q` : Center Steering
- `E` : Coast (Zero Throttle)
- `X` : Emergency Stop

---

### Method C: Manual Modular Launch (Multi-Terminal)

If debugging individual ROS 2 nodes:

#### Terminal 1: Multi-Agent Bridge & Controllers
```bash
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
source ~/autodrive_ws/venv/bin/activate
export ROS_DOMAIN_ID=42   # Use your chosen unique domain ID

ros2 launch autodrive_multiagent multiagent_racing.launch.py
```

#### Terminal 2: AutoDRIVE Simulator
```bash
cd ~/Downloads/AutoDRIVE_Sim_2024_Practice
DISPLAY=:0 ./'AutoDRIVE Simulator.x86_64' -screen-width 1280 -screen-height 720 -screen-fullscreen 0
```

---

## 6. Verifying Dual-Car Operation in ROS 2

Open a new terminal and verify that both vehicles are publishing telemetry:

```bash
source env.sh

# 1. Check active ROS 2 topics
ros2 topic list
```

You should see distinct topics for both cars:
```
/autodrive/f1tenth_1/camera
/autodrive/f1tenth_1/imu
/autodrive/f1tenth_1/lap_info
/autodrive/f1tenth_1/lidar
/autodrive/f1tenth_1/steering_command
/autodrive/f1tenth_1/throttle_command
/autodrive/f1tenth_2/camera
/autodrive/f1tenth_2/imu
/autodrive/f1tenth_2/lap_info
/autodrive/f1tenth_2/lidar
/autodrive/f1tenth_2/steering_command
/autodrive/f1tenth_2/throttle_command
/autodrive/race_status
```

#### Monitor Live Headway & Collisions:
```bash
ros2 topic echo /autodrive/race_status
```
Example JSON stream:
```json
{
  "f1tenth_1": {"speed_mps": 2.45, "pos": [-2.10, 0.85]},
  "f1tenth_2": {"speed_mps": 2.30, "pos": [-3.25, 0.78]},
  "headway_dist_m": 1.15,
  "collision": false
}
```

---

## 7. How to Restore Original Single-Car Mode

If you ever wish to return the simulator to the original single-car state for solo time trials:

```bash
source env.sh
python3 tools/clone_two_cars.py --restore
```
*(Or `./run_multiagent.sh clone --restore`)*

This restores `Data/level0` from `Data/level0.original_single_car`.

---

## 8. Troubleshooting & Common Questions

### 1. Second car does not appear on the track
- **Cause**: The scene binary modification was not applied to the correct simulator directory.
- **Fix**: Run `python3 tools/clone_two_cars.py --status` to inspect the active scene. Ensure the simulator path matches where you run the simulator binary from.

### 2. No telemetry received or nodes cannot see each other
- **Cause**: Mismatched or missing `ROS_DOMAIN_ID` between terminals, or colliding with someone else's default ID.
- **Fix**:
  ```bash
  export ROS_DOMAIN_ID=<YOUR_UNIQUE_ID>   # e.g. export ROS_DOMAIN_ID=42
  ```
  Check: `echo $ROS_DOMAIN_ID`. It must match across all running terminal tabs!

### 3. Port 4567 already in use error
- **Cause**: A previous WebSocket bridge process was not terminated cleanly.
- **Fix**:
  ```bash
  ./run_multiagent.sh stop
  # or manually:
  sudo fuser -k 4567/tcp || pkill -f multiagent_bridge
  ```

### 4. Simulator camera view flickers between cars
- **Cause**: Both car driver cameras are enabled.
- **Fix**: The cloner tool automatically disables Car 2's driver camera (PID 1426 + OFFSET). Re-run:
  ```bash
  python3 tools/clone_two_cars.py
  ```
