#!/usr/bin/env bash
################################################################################
# AutoDRIVE Multi-Agent System - 1-Click Automated Installer
# Platform: Ubuntu 22.04 LTS with ROS 2 Humble Hawksbill
################################################################################

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

# Styling
BOLD='\033[1m'
GREEN='\033[0;32m'
BLUE='\033[0;34m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m' # No Color

print_step() {
    echo -e "\n${BLUE}${BOLD}[$1] $2${NC}"
}

print_success() {
    echo -e "${GREEN}✅ $1${NC}"
}

print_warning() {
    echo -e "${YELLOW}⚠️  $1${NC}"
}

print_error() {
    echo -e "${RED}❌ $1${NC}"
}

echo -e "${BOLD}"
echo "======================================================================"
echo "    🏎️  AutoDRIVE Multi-Agent Autonomous Racing Setup & Installer    "
echo "======================================================================"
echo -e "${NC}"
echo "Workspace Directory: ${SCRIPT_DIR}"

# ------------------------------------------------------------------------------
# Step 1: System Checks
# ------------------------------------------------------------------------------
print_step "1/6" "Checking System & ROS 2 Humble Environment..."

# Check OS
if [ -f /etc/os-release ]; then
    . /etc/os-release
    echo "Detected OS: $NAME $VERSION"
    if [[ "$VERSION_ID" != "22.04" ]]; then
        print_warning "Ubuntu 22.04 LTS is officially recommended for ROS 2 Humble. Continuing anyway..."
    fi
fi

# Check ROS 2 Humble
ROS_SETUP="/opt/ros/humble/setup.bash"
if [ ! -f "$ROS_SETUP" ]; then
    print_warning "ROS 2 Humble setup not found at ${ROS_SETUP}."
    echo "Please ensure ROS 2 Humble is installed on your system."
    echo "Guide: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html"
    echo ""
    if [ -t 0 ]; then
        read -p "Do you want to continue without sourcing ROS 2 Humble right now? [y/N] " -n 1 -r
        echo ""
        if [[ ! $REPLY =~ ^[Yy]$ ]]; then
            exit 1
        fi
    else
        print_warning "Non-interactive shell: continuing without sourcing ${ROS_SETUP}."
    fi
else
    print_success "ROS 2 Humble installation detected at ${ROS_SETUP}"
    source "$ROS_SETUP"
fi

# ------------------------------------------------------------------------------
# Step 2: System APT Dependencies
# ------------------------------------------------------------------------------
print_step "2/6" "Checking System Package Dependencies..."

SYSTEM_PKGS=(
    "python3-colcon-common-extensions"
    "python3-pip"
    "python3-venv"
    "git"
    "libgl1"
    "libgl1-mesa-dri"
    "ros-humble-ackermann-msgs"
    "ros-humble-cv-bridge"
    "ros-humble-tf-transformations"
)

MISSING_PKGS=()
for pkg in "${SYSTEM_PKGS[@]}"; do
    if ! dpkg -s "$pkg" >/dev/null 2>&1; then
        if [[ "$pkg" == "libgl1" ]] && dpkg -s "libgl1-mesa-glx" >/dev/null 2>&1; then
            continue
        fi
        MISSING_PKGS+=("$pkg")
    fi
done

if [ ${#MISSING_PKGS[@]} -gt 0 ]; then
    echo "Missing system packages: ${MISSING_PKGS[*]}"
    if [ "$EUID" -eq 0 ]; then
        apt-get update && apt-get install -y "${MISSING_PKGS[@]}"
    elif sudo -n true 2>/dev/null; then
        sudo apt-get update && sudo apt-get install -y "${MISSING_PKGS[@]}"
    else
        print_warning "Missing packages detected, but sudo password is required."
        echo "  Please run this command manually if any packages fail to load:"
        echo "    sudo apt-get update && sudo apt-get install -y ${MISSING_PKGS[*]}"
        echo "  Continuing installation with existing environment..."
    fi
else
    print_success "All required system dependencies are installed."
fi

# ------------------------------------------------------------------------------
# Step 3: Python Virtual Environment & Pinned Dependencies
# ------------------------------------------------------------------------------
print_step "3/6" "Configuring Python Virtual Environment & Pinned Libraries..."

VENV_DIR="${SCRIPT_DIR}/venv"
if [ ! -d "$VENV_DIR" ]; then
    echo "Creating virtual environment with --system-site-packages at ${VENV_DIR}..."
    python3 -m venv --system-site-packages "$VENV_DIR"
fi
touch "${VENV_DIR}/COLCON_IGNORE"

# Activate venv
source "${VENV_DIR}/bin/activate"
pip install --upgrade pip setuptools wheel --quiet

echo "Installing pinned dependencies from requirements.txt..."
pip install -r "${SCRIPT_DIR}/requirements.txt"

# Verify critical version pins
NUMPY_VER=$(python3 -c "import numpy; print(numpy.__version__)" 2>/dev/null || echo "not found")
SOCKETIO_VER=$(python3 -c "import socketio; print(socketio.__version__)" 2>/dev/null || echo "not found")

echo "  -> NumPy version: ${NUMPY_VER} (required: 1.26.4 for cv_bridge)"
echo "  -> Socket.IO version: ${SOCKETIO_VER} (required: 4.2.0 for Unity v2 protocol)"

if [[ "$NUMPY_VER" == 2* ]]; then
    print_error "NumPy 2.x detected! Re-pinning to 1.26.4 to prevent cv_bridge crash..."
    pip install --force-reinstall "numpy==1.26.4"
fi

print_success "Python environment configured successfully."

# ------------------------------------------------------------------------------
# Step 4: Build ROS 2 Workspace
# ------------------------------------------------------------------------------
print_step "4/6" "Building ROS 2 Workspace..."

if [ -f "$ROS_SETUP" ]; then
    source "$ROS_SETUP"
fi
source "${VENV_DIR}/bin/activate"

# Clean build of packages strictly from src/
echo "Running colcon build --base-paths src --symlink-install..."
colcon build --base-paths src --symlink-install

print_success "Workspace build complete!"

# ------------------------------------------------------------------------------
# Step 5: AutoDRIVE Simulator Setup & Scene Preparation
# ------------------------------------------------------------------------------
print_step "5/6" "Configuring AutoDRIVE Simulator..."

# Locate simulator
SIM_PATH=""
for candidate in \
    "$AUTODRIVE_SIM_PATH" \
    "${SCRIPT_DIR}/AutoDRIVE_Sim_2024_Practice" \
    "${HOME}/Downloads/AutoDRIVE_Sim_2024_Practice" \
    "/opt/AutoDRIVE_Sim_2024_Practice"; do
    if [ -n "$candidate" ] && [ -d "$candidate" ]; then
        SIM_PATH="$candidate"
        break
    fi
done

if [ -n "$SIM_PATH" ]; then
    print_success "Found AutoDRIVE Simulator at: ${SIM_PATH}"
    SIM_EXEC="${SIM_PATH}/AutoDRIVE Simulator.x86_64"
    if [ -f "$SIM_EXEC" ]; then
        chmod +x "$SIM_EXEC"
    fi

    # Check / run scene cloner
    echo "Configuring dual-car multi-agent scene (level0)..."
    python3 "${SCRIPT_DIR}/tools/clone_two_cars.py" --sim-dir "${SIM_PATH}" || print_warning "Could not auto-clone scene. You can run python3 tools/clone_two_cars.py manually."
else
    print_warning "AutoDRIVE Simulator directory not detected."
    echo "To set up the simulator:"
    echo "  1. Download 'AutoDRIVE Simulator 2024 Practice' for Linux (x86_64)"
    echo "  2. Extract it to ~/Downloads/AutoDRIVE_Sim_2024_Practice"
    echo "  3. Run: python3 tools/clone_two_cars.py"
fi

# ------------------------------------------------------------------------------
# Step 6: Final Permissions & Environment Scripts
# ------------------------------------------------------------------------------
print_step "6/6" "Finalizing Environment & Permissions..."

chmod +x "${SCRIPT_DIR}/run_multiagent.sh"
chmod +x "${SCRIPT_DIR}/env.sh"
chmod +x "${SCRIPT_DIR}/tools/"*.py 2>/dev/null || true

print_success "All scripts marked executable."

echo -e "\n${GREEN}${BOLD}======================================================================${NC}"
echo -e "${GREEN}${BOLD}    🎉 AutoDRIVE Multi-Agent System Installation Succeeded!          ${NC}"
echo -e "${GREEN}${BOLD}======================================================================${NC}"
echo ""
echo -e "${YELLOW}${BOLD}⚠️  IMPORTANT: SET YOUR OWN UNIQUE ROS_DOMAIN_ID${NC}"
echo -e "  To prevent network collisions with other users on a shared lab / Wi-Fi network,"
echo -e "  choose your OWN unique domain ID (range: 0-101):"
echo -e "    ${BOLD}export ROS_DOMAIN_ID=<YOUR_UNIQUE_ID>${NC}   (e.g., export ROS_DOMAIN_ID=42)"
echo -e "  Add this to your ${BOLD}~/.bashrc${NC} so it applies to every terminal automatically."
echo ""
echo -e "To activate the environment in any terminal:"
echo -e "  ${BOLD}source env.sh${NC}"
echo ""
echo -e "To start multi-agent autonomous racing with 1 command:"
echo -e "  ${BOLD}./run_multiagent.sh race${NC}"
echo ""
echo -e "Other useful commands:"
echo -e "  ${BOLD}./run_multiagent.sh status${NC}   # Monitor live telemetry (speeds, headway)"
echo -e "  ${BOLD}./run_multiagent.sh laps${NC}     # Monitor lap progress & lap times"
echo -e "  ${BOLD}./run_multiagent.sh stop${NC}     # Terminate all simulator & ROS nodes"
echo -e "  ${BOLD}./run_multiagent.sh help${NC}     # Show full CLI command manual"
echo ""
