# 🏎️ AutoDRIVE Multi-Agent Autonomous Racing System (ROS 2 Humble)

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-HUMBLE-1e293b?style=for-the-badge&logo=ros&logoColor=white&labelColor=0f172a)
![Python 3.10](https://img.shields.io/badge/PYTHON-3.10-2563eb?style=for-the-badge&logo=python&logoColor=white&labelColor=1e293b)
![Unity Engine](https://img.shields.io/badge/SIMULATOR-UNITY_3D-000000?style=for-the-badge&logo=unity&logoColor=white&labelColor=1e293b)
![Status](https://img.shields.io/badge/STATUS-PRODUCTION_READY-16a34a?style=for-the-badge&labelColor=1e293b)

A complete, high-performance **multi-agent autonomous racing stack** for the **AutoDRIVE Simulator** (Unity 3D Engine) built on **ROS 2 Humble**. 

Both physical 1/10-scale vehicles operate in the exact same 3D environment, competing along a mathematically optimized global minimum-curvature racing line with speed-adaptive Pure Pursuit controllers and active vehicle-to-vehicle (V2V) headway safety.

---

## ⚡ Quick Start (1 Command)

```bash
# 1. Clone workspace
git clone <YOUR_AUTODRIVE_REPO_URL> autodrive_ws
cd autodrive_ws

# 2. Build the workspace
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7
colcon build --symlink-install

# 3. Launch both vehicles and the simulator together:
./run_multiagent.sh race
```

To stop all nodes and the simulator at any time:
```bash
./run_multiagent.sh stop
```

---

## 🌟 Key Highlights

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
├── run_multiagent.sh           # Unified master runner script
├── docs/
│   └── AUTODRIVE_INSTALLATION_GUIDE.md  # Step-by-step setup manual
├── tools/
│   ├── clone_two_cars.py       # Unity binary scene level0 dual-car cloner
│   └── generate_true_porto_raceline.py  # 3D mesh extraction & QP raceline solver
├── src/
│   ├── autodrive_multiagent/   # Multi-agent bridge & optimal raceline controllers
│   │   ├── autodrive_multiagent/
│   │   │   ├── multiagent_bridge.py
│   │   │   ├── agent_controller.py
│   │   │   ├── ftg_core.py
│   │   │   ├── race_manager.py
│   │   │   ├── porto_optimal_raceline.npz
│   │   │   └── porto_optimal_raceline.csv
│   │   └── launch/
│   │       └── multiagent_racing.launch.py
│   └── autodrive_ros2/         # Official single-car AutoDRIVE package
│       └── autodrive_f1tenth/  # Normal incoming/outgoing bridges
└── porto_optimal_raceline.npz  # Master raceline dataset
```

---

## 📘 Documentation

For the full, zero-to-racing installation guide with pinned dependency requirements (`numpy 1.26.4`, `socketio 4.2.0`), scene cloning, and troubleshooting, see:
👉 [**`docs/AUTODRIVE_INSTALLATION_GUIDE.md`**](docs/AUTODRIVE_INSTALLATION_GUIDE.md)

---

## 📊 Live Telemetry

To monitor real-time race telemetry in a separate terminal:
```bash
export ROS_DOMAIN_ID=7
ros2 topic echo /autodrive/race_status
```
Streams speeds, positions, inter-vehicle distance, and collision status in JSON format.
