#!/usr/bin/env bash
################################################################################
# AutoDRIVE Multi-Agent Environment Setup Helper
# Usage: source env.sh
################################################################################

# Determine workspace root
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 1. Source ROS 2 Humble (or active ROS 2 distro)
if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
elif [ -n "$ROS_DISTRO" ] && [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
    source "/opt/ros/$ROS_DISTRO/setup.bash"
fi

# 2. Source Workspace Colcon Install
if [ -f "${SCRIPT_DIR}/install/setup.bash" ]; then
    source "${SCRIPT_DIR}/install/setup.bash"
fi

# 3. Activate Python Virtual Environment
if [ -f "${SCRIPT_DIR}/venv/bin/activate" ]; then
    source "${SCRIPT_DIR}/venv/bin/activate"
fi

# 4. Set ROS 2 Domain ID (Default: 7 for isolated multi-agent communication)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-7}

# 5. Auto-discover AutoDRIVE Simulator path
if [ -z "$AUTODRIVE_SIM_PATH" ]; then
    for candidate in \
        "${SCRIPT_DIR}/AutoDRIVE_Sim_2024_Practice" \
        "${HOME}/Downloads/AutoDRIVE_Sim_2024_Practice" \
        "/opt/AutoDRIVE_Sim_2024_Practice"; do
        if [ -d "$candidate" ]; then
            export AUTODRIVE_SIM_PATH="$candidate"
            break
        fi
    done
fi

echo "======================================================================"
echo "  🏎️  AutoDRIVE Multi-Agent Environment Activated"
echo "======================================================================"
echo "  Workspace      : ${SCRIPT_DIR}"
echo "  ROS_DOMAIN_ID  : ${ROS_DOMAIN_ID}"
if [ -n "$AUTODRIVE_SIM_PATH" ]; then
    echo "  Simulator Path : ${AUTODRIVE_SIM_PATH}"
else
    echo "  Simulator Path : Not detected (set AUTODRIVE_SIM_PATH if needed)"
fi
echo "======================================================================"
