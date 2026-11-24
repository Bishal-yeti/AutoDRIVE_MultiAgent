#!/usr/bin/env bash
################################################################################
# AutoDRIVE Multi-Agent Autonomous Racing Execution Script
# Tracks: Porto Track (30.95m loop)
# Architecture: Single Simulator Window, Dual Physical F1TENTH Vehicles
# Control: Global Minimum Curvature Racing Line with Smooth Pure Pursuit & V2V
################################################################################

set -e

# 1. Environment Configuration
export ROS_DOMAIN_ID=7
source /opt/ros/humble/setup.bash
if [ -f "/home/ad/autodrive_ws/install/setup.bash" ]; then
    source /home/ad/autodrive_ws/install/setup.bash
fi
export PYTHONPATH="/home/ad/autodrive_ws/venv/lib/python3.10/site-packages:$PYTHONPATH"

SIM_DIR="/home/ad/Downloads/AutoDRIVE_Sim_2024_Practice"
SIM_BIN="./AutoDRIVE Simulator.x86_64"

print_header() {
    echo "======================================================================"
    echo "       🏁 AutoDRIVE Multi-Agent Autonomous Racing System 🏁           "
    echo "======================================================================"
    echo "  ROS_DOMAIN_ID : 7"
    echo "  WebSocket Port: 4567 (Single-Map Multiplexed)"
    echo "  Raceline      : Global Minimum Curvature QP (30.95m Porto Track)"
    echo "  Vehicles      : f1tenth_1 (Leader/Pole) & f1tenth_2 (Follower/P2)"
    echo "======================================================================"
}

cmd_start_nodes() {
    print_header
    echo "[INFO] Launching ROS 2 Multi-Agent Bridge & Controllers..."
    exec ros2 launch autodrive_multiagent multiagent_racing.launch.py
}

cmd_start_sim() {
    print_header
    echo "[INFO] Launching AutoDRIVE Simulator..."
    cd "$SIM_DIR"
    DISPLAY="${DISPLAY:-:0}" "$SIM_BIN" -screen-width 1280 -screen-height 720 -screen-fullscreen 0
}

cmd_race() {
    print_header
    echo "[INFO] Starting complete multi-agent racing session..."
    
    # Check if port 4567 is already in use
    if ss -tlpn | grep -q ":4567 "; then
        echo "[WARN] Port 4567 is already in use. Stopping previous bridge instances..."
        pkill -f "multiagent_bridge" || true
        sleep 1
    fi
    
    # 1. Start ROS 2 Multi-Agent Launch in background
    echo "[1/2] Starting ROS 2 Multi-Agent Stack (Bridge + 2x Optimal Raceline Controllers)..."
    ros2 launch autodrive_multiagent multiagent_racing.launch.py &
    ROS_PID=$!
    sleep 2

    # 2. Start Simulator
    echo "[2/2] Starting AutoDRIVE Simulator window..."
    cd "$SIM_DIR"
    DISPLAY="${DISPLAY:-:0}" "$SIM_BIN" -screen-width 1280 -screen-height 720 -screen-fullscreen 0 &
    SIM_PID=$!

    echo ""
    echo "✅ Multi-Agent system active!"
    echo "   - ROS Launch PID : $ROS_PID"
    echo "   - Simulator PID  : $SIM_PID"
    echo ""
    echo "Press [Ctrl+C] to stop the race."

    trap "echo '[INFO] Stopping all nodes...'; kill $ROS_PID $SIM_PID 2>/dev/null || true; exit 0" SIGINT SIGTERM
    wait
}

cmd_status() {
    echo "[INFO] Monitoring real-time race telemetry on ROS_DOMAIN_ID=7..."
    ros2 topic echo /autodrive/race_status
}

cmd_laps() {
    echo "[INFO] Monitoring lap completions..."
    ros2 topic echo /autodrive/f1tenth_1/lap_info &
    ros2 topic echo /autodrive/f1tenth_2/lap_info &
    wait
}

cmd_stop() {
    echo "[INFO] Stopping all AutoDRIVE Multi-Agent processes..."
    pkill -f "AutoDRIVE Simulator.x86_64" || true
    pkill -f "multiagent_bridge" || true
    pkill -f "agent_controller" || true
    pkill -f "multiagent_racing.launch.py" || true
    echo "✅ All processes stopped."
}

case "$1" in
    nodes)
        cmd_start_nodes
        ;;
    sim)
        cmd_start_sim
        ;;
    race|all|"")
        cmd_race
        ;;
    status)
        cmd_status
        ;;
    laps)
        cmd_laps
        ;;
    stop)
        cmd_stop
        ;;
    *)
        echo "Usage: $0 {race|nodes|sim|status|laps|stop}"
        echo "   race    : Start both the ROS nodes and the simulator together (Default)"
        echo "   nodes   : Start only ROS 2 multi-agent bridge and controllers"
        echo "   sim     : Start only the simulator window"
        echo "   status  : Echo real-time race status (/autodrive/race_status)"
        echo "   laps    : Echo lap info for both cars"
        echo "   stop    : Terminate all running simulator and ROS nodes"
        exit 1
        ;;
esac
