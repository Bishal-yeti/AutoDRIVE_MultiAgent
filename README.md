# 🏎️ AutoDRIVE Multi-Agent Autonomous Racing System (ROS 2 Humble)

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-HUMBLE-1e293b?style=for-the-badge&logo=ros&logoColor=white&labelColor=0f172a)](https://docs.ros.org/en/humble/)
[![Python 3.10](https://img.shields.io/badge/PYTHON-3.10-2563eb?style=for-the-badge&logo=python&logoColor=white&labelColor=1e293b)](https://www.python.org/)
[![Unity Engine](https://img.shields.io/badge/SIMULATOR-UNITY_3D-000000?style=for-the-badge&logo=unity&logoColor=white&labelColor=1e293b)](https://autodrive-ecosystem.github.io/)
[![License](https://img.shields.io/badge/LICENSE-MIT%20%2F%20BSD-16a34a?style=for-the-badge&labelColor=1e293b)](LICENSE)
[![Status](https://img.shields.io/badge/STATUS-PRODUCTION_READY-16a34a?style=for-the-badge&labelColor=1e293b)]()

A complete, high-performance **multi-agent autonomous racing stack** for the **AutoDRIVE Simulator** (Unity 3D Engine) built on **ROS 2 Humble**.

Both physical 1/10-scale vehicles operate in the exact same 3D environment, competing along a mathematically optimized global minimum-curvature racing line with speed-adaptive Pure Pursuit controllers and active vehicle-to-vehicle (V2V) headway safety.

---

> [!IMPORTANT]
> ### 🚨 CRITICAL REQUIREMENT: SET YOUR OWN UNIQUE `ROS_DOMAIN_ID`
> In ROS 2, `ROS_DOMAIN_ID` partitions the DDS network. **Do not use a default shared ID on a public/lab Wi-Fi network**, as multiple users will cross-talk and send steering/throttle commands to each other's vehicles!
> ```bash
> export ROS_DOMAIN_ID=<YOUR_UNIQUE_ID>   # Choose any integer between 0 and 101 (e.g. 42)
> ```
> **Every single terminal** that interacts with the race (launchers, controllers, teleop, or topic monitors) **MUST** have the same `ROS_DOMAIN_ID` set! Verify with `echo $ROS_DOMAIN_ID`.

---

## ⚡ 1-Command Automated Quick Start

### 1. Clone & Automated Install
```bash
# Clone the repository
git clone https://github.com/Bishal-yeti/AutoDRIVE_MultiAgent.git autodrive_ws
cd autodrive_ws

# Run the 1-click automated installer
chmod +x install.sh
./install.sh
```

`install.sh` automatically:
- Checks system dependencies and ROS 2 Humble.
- Creates a virtual environment with strictly pinned dependencies (`numpy==1.26.4`, `python-socketio==4.2.0`, `UnityPy`, etc.).
- Compiles the entire ROS 2 workspace (`colcon build --symlink-install`).
- Auto-detects the AutoDRIVE Simulator and configures the dual-car physics scene.

### 2. Launch Multi-Agent Racing
```bash
# Activate environment
source env.sh

# Launch both cars and the simulator together:
./run_multiagent.sh race
```

To stop all nodes and the simulator at any time:
```bash
./run_multiagent.sh stop
```

---

## 🎮 Command Reference (`./run_multiagent.sh`)

| Command | Action | Description |
| :--- | :--- | :--- |
| `./run_multiagent.sh race` | **Race (Default)** | Launches both ROS 2 multi-agent stack and AutoDRIVE Simulator together |
| `./run_multiagent.sh nodes` | **ROS Nodes Only** | Runs WebSocket bridge and dual Pure Pursuit controllers |
| `./run_multiagent.sh sim` | **Simulator Only** | Launches the AutoDRIVE Unity 3D simulator window |
| `./run_multiagent.sh teleop` | **Interactive Drive** | Drive Car 1 or Car 2 manually via keyboard (`1`, `2`, `3`, `WASD`) |
| `./run_multiagent.sh status` | **Live Telemetry** | Streams speeds, positions, headway distance, and collision status |
| `./run_multiagent.sh laps` | **Lap Times** | Monitors lap completion times and dynamic pace escalation |
| `./run_multiagent.sh clone` | **Scene Setup** | Prepares or restores the dual-car simulator scene |
| `./run_multiagent.sh stop` | **Clean Exit** | Terminates all running simulator and ROS 2 background processes |

---

## 🌟 Key Architecture & Highlights

```
                          ┌───────────────────────────┐
                          │ AutoDRIVE Simulator Unity │
                          │ (Single 3D Physics World) │
                          │  - f1tenth_1 (Pole Grid)  │
                          │  - f1tenth_2 (P2 Grid)    │
                          └─────────────▲─────────────┘
                                        │ WebSocket (Port 4567)
                                        │ Multiplexed Telemetry / Cmds
                          ┌─────────────▼─────────────┐
                          │   multiagent_bridge Node  │
                          └──────┬─────────────┬──────┘
             /autodrive/f1tenth_1│             │/autodrive/f1tenth_2
                                 ▼             ▼
       ┌───────────────────────────┐         ┌───────────────────────────┐
       │   controller_f1tenth_1    │         │   controller_f1tenth_2    │
       │ - Speed-Adaptive Pursuit  │         │ - Speed-Adaptive Pursuit  │
       │ - Dynamic Pace Scaling    │         │ - Dynamic Pace Scaling    │
       │ - V2V Safety Headway      │         │ - V2V Safety Headway      │
       └───────────────────────────┘         └───────────────────────────┘
```

1. **Single 3D World Multi-Vehicle Racing**:
   - Both `f1tenth_1` (Leader / Pole) and `f1tenth_2` (Follower / P2) spawn on the Porto track starting grid in the same simulation window.
   - Realistic tire physics, wheel collider dynamics, raycast LiDAR (1081 beams), and full vehicle-to-vehicle collision mechanics.

2. **Global Minimum-Curvature Racing Line (`porto_optimal_raceline.npz`)**:
   - Extracted 110,436 track vertices directly from Unity's 3D mesh (`sharedassets0.assets`).
   - Built a 2cm navigable corridor distance field and solved a convex Quadratic Program (QP) for the 30.95m Porto circuit.
   - Generates 619 uniform 5cm waypoints with friction-limited optimal velocity profiles.

3. **Smooth Pure Pursuit & Dynamic Headway**:
   - Lookahead distance scales adaptively with vehicle speed: $L_d = 0.25 + 0.35 \cdot v$.
   - Lap-by-lap dynamic pace escalation (+15% per clean lap).
   - Real-time V2V safety headway ($1.30\text{ m}$ threshold) prevents rear-end collisions.

4. **Multiplexed High-Performance Bridge**:
   - Single WebSocket server on port `4567` handling bidirectional telemetry and actuator commands for both cars simultaneously.

---

## 📁 Repository Structure

```
autodrive_ws/
├── install.sh                  # ⚡ 1-Click Automated Installer
├── env.sh                      # Standalone environment activator (source env.sh)
├── run_multiagent.sh           # Unified master runner CLI
├── requirements.txt            # Pinned Python dependencies
├── docs/
│   ├── HOW_TO_SPAWN_SECOND_CAR.md       # 🏎️ Step-by-step dual-car spawn guide
│   ├── AUTODRIVE_INSTALLATION_GUIDE.md  # Detailed manual setup guide
│   └── true_optimal_raceline.png        # Raceline verification visual
├── tools/
│   ├── clone_two_cars.py       # Portable Unity dual-car scene cloner
│   └── generate_true_porto_raceline.py  # 3D mesh extraction & QP solver
├── waypoints/
│   ├── raw_path.csv            # Raw planned waypoints
│   ├── smoothed_path.csv       # Douglas-Peucker + PCHIP smoothed waypoints
│   └── path_overlay.png        # Waypoint trajectory overlay
├── maps/
│   ├── F1tenth_Map.yaml        # Standard 2D occupancy grid
│   ├── F1tenth_Map.pgm
│   ├── F1tenth_Map_walled.yaml # Walled map with virtual barrier inflation
│   └── F1tenth_Map_walled.pgm
├── src/
│   ├── autodrive_multiagent/   # Multi-agent bridge & optimal raceline controllers
│   │   ├── autodrive_multiagent/
│   │   │   ├── multiagent_bridge.py
│   │   │   ├── agent_controller.py
│   │   │   ├── ftg_core.py
│   │   │   ├── race_manager.py
│   │   │   ├── teleop_multi.py
│   │   │   └── porto_optimal_raceline.npz
│   │   └── launch/
│   │       └── multiagent_racing.launch.py
│   ├── autodrive_ros2/         # Single-car AutoDRIVE Devkit package
│   │   └── autodrive_f1tenth/  # Standard incoming/outgoing bridges
│   ├── f1tenth-global-planner-autodrive/ # Dijkstra + PCHIP global planner
│   └── f1tenth-gap-follow-autodrive/     # Follow-the-Gap local obstacle avoidance
└── porto_optimal_raceline.npz  # Master raceline dataset
```

---

## 📊 Live Telemetry

To monitor real-time race telemetry in a separate terminal:
```bash
source env.sh
./run_multiagent.sh status
```

Streams speeds, positions, inter-vehicle distance, and collision status in JSON format:
```json
{
  "f1tenth_1": {"speed_mps": 2.45, "pos": [-2.10, 0.85]},
  "f1tenth_2": {"speed_mps": 2.30, "pos": [-3.25, 0.78]},
  "headway_dist_m": 1.15,
  "collision": false
}
```

---

## 📘 Comprehensive Documentation

- 🏎️ [**`docs/HOW_TO_SPAWN_SECOND_CAR.md`**](docs/HOW_TO_SPAWN_SECOND_CAR.md) — **Complete Step-by-Step Guide to Spawning the Second Car on the Map** (binary patch details, starting grid coordinates, verification, teleoperation, and restoration).
- 🛠️ [**`docs/AUTODRIVE_INSTALLATION_GUIDE.md`**](docs/AUTODRIVE_INSTALLATION_GUIDE.md) — **Zero-to-Racing Installation & Setup Manual** (OS dependencies, virtualenv setup, troubleshooting, and topic dictionary).

---

## 📜 License

This project is licensed under the MIT and BSD Licenses. See individual package directories for license details.
