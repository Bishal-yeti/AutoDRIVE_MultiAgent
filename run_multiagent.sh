#!/usr/bin/env bash
################################################################################
# AutoDRIVE Multi-Agent Autonomous Racing Execution Script
# Tracks: Porto Track (30.95m loop)
# Architecture: Single Simulator Window, Dual Physical F1TENTH Vehicles
# Control: Global Minimum Curvature Racing Line with Smooth Pure Pursuit & V2V
################################################################################

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

# 1. Environment Setup
USER_SET_DOMAIN=false
if [ -n "$ROS_DOMAIN_ID" ]; then
    USER_SET_DOMAIN=true
fi

if [ -f "${SCRIPT_DIR}/env.sh" ]; then
    source "${SCRIPT_DIR}/env.sh" >/dev/null 2>&1
else
    if [ -z "$ROS_DOMAIN_ID" ]; then
        export ROS_DOMAIN_ID=7
    fi
    if [ -f "/opt/ros/humble/setup.bash" ]; then
        source /opt/ros/humble/setup.bash
    fi
    if [ -f "${SCRIPT_DIR}/install/setup.bash" ]; then
        source "${SCRIPT_DIR}/install/setup.bash"
    fi
    if [ -f "${SCRIPT_DIR}/venv/bin/activate" ]; then
        source "${SCRIPT_DIR}/venv/bin/activate"
    fi
fi

# Locate Simulator
find_sim_dir() {
    if [ -n "$AUTODRIVE_SIM_PATH" ] && [ -d "$AUTODRIVE_SIM_PATH" ]; then
        echo "$AUTODRIVE_SIM_PATH"
        return
    fi
    for candidate in \
        "${SCRIPT_DIR}/AutoDRIVE_Sim_2024_Practice" \
        "${HOME}/Downloads/AutoDRIVE_Sim_2024_Practice" \
        "/opt/AutoDRIVE_Sim_2024_Practice"; do
        if [ -d "$candidate" ]; then
            echo "$candidate"
            return
        fi
    done
    echo ""
}

SIM_DIR="$(find_sim_dir)"
SIM_BIN="./AutoDRIVE Simulator.x86_64"

print_header() {
    echo "======================================================================"
    echo "       🏁 AutoDRIVE Multi-Agent Autonomous Racing System 🏁           "
    echo "======================================================================"
    echo "  Workspace     : ${SCRIPT_DIR}"
    if [ "$USER_SET_DOMAIN" = true ]; then
        echo "  ROS_DOMAIN_ID : ${ROS_DOMAIN_ID} (Custom User ID)"
    else
        echo "  ROS_DOMAIN_ID : ${ROS_DOMAIN_ID} [DEFAULT FALLBACK]"
        echo "  ⚠️  TIP: Set your OWN unique ID to prevent shared lab network cross-talk:"
        echo "      export ROS_DOMAIN_ID=<YOUR_UNIQUE_ID>   (valid range: 0-101)"
    fi
    echo "  WebSocket Port: 4567 (Multiplexed dual-car telemetry & control)"
    echo "  Raceline      : Global Minimum Curvature QP (30.95m Porto Track)"
    echo "  Vehicles      : f1tenth_1 (Leader/Pole) & f1tenth_2 (Follower/P2)"
    if [ -n "$SIM_DIR" ]; then
        echo "  Simulator Path: ${SIM_DIR}"
    else
        echo "  Simulator Path: NOT FOUND (AutoDRIVE_Sim_2024_Practice)"
    fi
    echo "======================================================================"
}

ensure_sim_exists() {
    if [ -z "$SIM_DIR" ] || [ ! -d "$SIM_DIR" ]; then
        echo "❌ AutoDRIVE Simulator directory not found!"
        echo "Please make sure 'AutoDRIVE_Sim_2024_Practice' is downloaded and located in:"
        echo "  - ~/Downloads/AutoDRIVE_Sim_2024_Practice"
        echo "  - or set: export AUTODRIVE_SIM_PATH=/path/to/AutoDRIVE_Sim_2024_Practice"
        exit 1
    fi
    if [ ! -f "${SIM_DIR}/${SIM_BIN}" ]; then
        echo "❌ Simulator executable not found at ${SIM_DIR}/${SIM_BIN}"
        exit 1
    fi
    chmod +x "${SIM_DIR}/${SIM_BIN}" 2>/dev/null || true
}

free_port_4567() {
    if command -v ss >/dev/null 2>&1; then
        if ss -tlpn | grep -q ":4567 "; then
            echo "[WARN] Port 4567 is in use. Stopping previous bridge instances..."
            pkill -f "multiagent_bridge" 2>/dev/null || true
            sleep 1
        fi
    fi
}

cmd_start_nodes() {
    print_header
    free_port_4567
    echo "[INFO] Launching ROS 2 Multi-Agent Bridge & Controllers..."
    exec ros2 launch autodrive_multiagent multiagent_racing.launch.py
}

cmd_start_sim() {
    print_header
    ensure_sim_exists
    echo "[INFO] Launching AutoDRIVE Simulator..."
    cd "$SIM_DIR"
    DISPLAY="${DISPLAY:-:0}" "$SIM_BIN" -screen-width 1280 -screen-height 720 -screen-fullscreen 0
}

cmd_race() {
    print_header
    free_port_4567
    ensure_sim_exists

    echo "[INFO] Starting complete multi-agent racing session..."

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
    echo "Press [Ctrl+C] to stop the race session."

    trap "echo ''; echo '[INFO] Stopping all nodes...'; kill $ROS_PID $SIM_PID 2>/dev/null || true; exit 0" SIGINT SIGTERM
    wait
}

cmd_status() {
    echo "[INFO] Monitoring real-time race telemetry on ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-7}..."
    ros2 topic echo /autodrive/race_status
}

cmd_laps() {
    echo "[INFO] Monitoring lap completions..."
    ros2 topic echo /autodrive/f1tenth_1/lap_info &
    ros2 topic echo /autodrive/f1tenth_2/lap_info &
    wait
}

cmd_teleop() {
    echo "[INFO] Launching Multi-Agent Keyboard Teleoperation..."
    ros2 run autodrive_multiagent teleop_multi
}

cmd_clone() {
    python3 "${SCRIPT_DIR}/tools/clone_two_cars.py" "$@"
}

cmd_stop() {
    echo "[INFO] Stopping all AutoDRIVE Multi-Agent processes..."
    pkill -f "AutoDRIVE Simulator.x86_64" 2>/dev/null || true
    pkill -f "multiagent_bridge" 2>/dev/null || true
    pkill -f "agent_controller" 2>/dev/null || true
    pkill -f "race_manager" 2>/dev/null || true
    pkill -f "multiagent_racing.launch.py" 2>/dev/null || true
    echo "✅ All processes stopped."
}

cmd_help() {
    print_header
    echo "Usage: ./run_multiagent.sh {race|nodes|sim|status|laps|teleop|clone|stop|help}"
    echo ""
    echo "Commands:"
    echo "   race    : Start both the ROS nodes and the simulator together (Default)"
    echo "   nodes   : Start only ROS 2 multi-agent bridge and controllers"
    echo "   sim     : Start only the simulator window"
    echo "   status  : Echo real-time race status (/autodrive/race_status)"
    echo "   laps    : Echo lap info for both cars"
    echo "   teleop  : Drive vehicles manually with keyboard"
    echo "   clone   : Prepare simulator scene (tools/clone_two_cars.py)"
    echo "   stop    : Terminate all running simulator and ROS nodes"
    echo "   help    : Show this usage reference"
    echo ""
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
    teleop)
        cmd_teleop
        ;;
    clone)
        shift
        cmd_clone "$@"
        ;;
    stop)
        cmd_stop
        ;;
    help|--help|-h)
        cmd_help
        ;;
    *)
        cmd_help
        exit 1
        ;;
esac
