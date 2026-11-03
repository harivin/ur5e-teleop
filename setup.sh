#!/usr/bin/env bash
# One-shot setup for the UR5e teleop on an Ubuntu 22.04 laptop (fresh or half set up).
# Safe to re-run: every step checks first and skips what's already done.
#
#   bash ~/ros2_ws/src/setup.sh
#
# The repo must live at <workspace>/src (e.g. ~/ros2_ws/src). Asks for your sudo password.
# ROBOT_NET_IP overrides this laptop's address on the robot network (default 192.168.0.100/24);
# use a different one (e.g. 192.168.0.102/24) if two laptops will be on the robot network at once.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$REPO_DIR")"
ROBOT_NET_IP="${ROBOT_NET_IP:-192.168.0.100/24}"

say()  { printf '\n\033[1m==> %s\033[0m\n' "$*"; }
skip() { printf '    skip: %s\n' "$*"; }
did()  { printf '    done: %s\n' "$*"; }
missing_pkgs() { for p in "$@"; do dpkg -s "$p" >/dev/null 2>&1 || printf '%s ' "$p"; done; }

say "Checking system"
. /etc/os-release
if [ "${VERSION_CODENAME:-}" != "jammy" ]; then
    echo "ROS2 Humble needs Ubuntu 22.04 (jammy); this is ${PRETTY_NAME:-unknown}. Stopping."
    exit 1
fi
if [ "$(basename "$REPO_DIR")" != "src" ]; then
    echo "Expected the repo at <workspace>/src (e.g. ~/ros2_ws/src), but it is at $REPO_DIR. Stopping."
    exit 1
fi
echo "    Ubuntu 22.04, workspace $WS_DIR"

# Ask for sudo once and keep it alive (the ROS install can outlast sudo's 15 min timeout)
sudo -v
while true; do sudo -n true; sleep 60; done 2>/dev/null &
SUDO_KEEPALIVE=$!
trap 'kill $SUDO_KEEPALIVE 2>/dev/null' EXIT

say "Base packages"
need=$(missing_pkgs git curl python3-pip build-essential software-properties-common locales)
if [ -n "$need" ]; then
    sudo apt-get update
    # shellcheck disable=SC2086
    sudo apt-get install -y $need
    did "$need"
else
    skip "already installed"
fi

say "GitHub CLI (for pulling updates later)"
if command -v gh >/dev/null; then
    skip "gh already installed"
else
    sudo mkdir -p -m 755 /etc/apt/keyrings
    curl -fsSL https://cli.github.com/packages/githubcli-archive-keyring.gpg \
        | sudo tee /etc/apt/keyrings/githubcli-archive-keyring.gpg >/dev/null
    sudo chmod go+r /etc/apt/keyrings/githubcli-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/githubcli-archive-keyring.gpg] https://cli.github.com/packages stable main" \
        | sudo tee /etc/apt/sources.list.d/github-cli.list >/dev/null
    sudo apt-get update
    sudo apt-get install -y gh
    did "gh installed (run 'gh auth login' once to pull from the private repo)"
fi

say "ROS2 apt source"
if grep -qs "packages.ros.org/ros2" /etc/apt/sources.list /etc/apt/sources.list.d/*; then
    skip "already configured (leaving the existing one alone)"
else
    sudo add-apt-repository -y universe
    ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F tag_name | awk -F'"' '{print $4}')
    curl -fsSL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.jammy_all.deb"
    sudo apt-get install -y /tmp/ros2-apt-source.deb
    did "ros2-apt-source $ver"
fi

say "ROS2 Humble + build tools"
need=$(missing_pkgs ros-humble-desktop ros-dev-tools python3-colcon-common-extensions python3-rosdep)
if [ -n "$need" ]; then
    sudo apt-get update
    # shellcheck disable=SC2086
    sudo apt-get install -y $need
    did "$need"
else
    skip "already installed"
fi

say "rosdep"
if [ -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    skip "rosdep already initialized"
else
    sudo rosdep init
    did "rosdep init"
fi
if [ -d "$HOME/.ros/rosdep/sources.cache" ]; then
    skip "rosdep cache present"
else
    rosdep update
    did "rosdep update"
fi

say "Python packages"
numpy_ver=$(python3 -c "import numpy; print(numpy.__version__)" 2>/dev/null || true)
if [ "$numpy_ver" = "1.24.4" ]; then
    skip "numpy 1.24.4"
elif [ -z "$numpy_ver" ] || [ "$numpy_ver" = "1.21.5" ]; then
    # absent, or only Ubuntu's system numpy: safe to add the pinned version for this user
    python3 -m pip install --user numpy==1.24.4 scipy==1.8.0
    did "numpy 1.24.4, scipy 1.8.0"
else
    read -r -p "    numpy $numpy_ver is installed; the teleop pins 1.24.4 for your user (may affect other projects). Change it? [y/N] " ans || ans=""
    if [[ "$ans" =~ ^[Yy] ]]; then
        python3 -m pip install --user numpy==1.24.4 scipy==1.8.0
        did "numpy 1.24.4, scipy 1.8.0"
    else
        skip "kept numpy $numpy_ver"
    fi
fi
if python3 -c "import rtde_control" 2>/dev/null; then
    skip "ur-rtde"
else
    python3 -m pip install --user ur-rtde
    did "ur-rtde"
fi
telemoma_dir=$(python3 -c "import telemoma, os; print(os.path.dirname(telemoma.__file__))" 2>/dev/null || true)
if [[ "$telemoma_dir" == "$REPO_DIR"/* ]]; then
    skip "telemoma (editable, from this repo)"
else
    python3 -m pip install --user -e "$REPO_DIR/teleop_mit/src/telemoma"
    did "telemoma (editable)"
fi

say "Building the workspace"
set +u   # ROS setup scripts use unset variables
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
cd "$WS_DIR"
rosdep install --from-paths src --ignore-src -r -y || true   # teleop_mit's 'ament_python' key is not a rosdep key
colcon build
did "colcon build"

say "Shell setup (~/.bashrc)"
if grep -qs "ros2_ws/install/setup.bash" "$HOME/.bashrc"; then
    skip "already sources ROS + workspace"
else
    printf '\n# ROS2 Humble + ur5e-teleop workspace\nsource /opt/ros/humble/setup.bash\nsource %s/install/setup.bash\n' \
        "$WS_DIR" >> "$HOME/.bashrc"
    did "added source lines"
fi

say "Robot network (wired, $ROBOT_NET_IP)"
if ! command -v nmcli >/dev/null; then
    skip "NetworkManager not found; set a static IP on the robot subnet by hand"
elif nmcli -t -f NAME connection show | grep -qx ur5e-robot; then
    skip "profile 'ur5e-robot' already exists"
else
    existing=""
    while IFS=: read -r name type; do
        [ "$type" = "802-3-ethernet" ] || continue
        if nmcli -g ipv4.addresses connection show "$name" 2>/dev/null | grep -q "192\.168\.0\."; then
            existing="$name"
        fi
    done < <(nmcli -t -f NAME,TYPE connection show)
    if [ -n "$existing" ]; then
        skip "'$existing' is already set up for 192.168.0.x"
    else
        sudo nmcli connection add type ethernet con-name ur5e-robot \
            ipv4.method manual ipv4.addresses "$ROBOT_NET_IP" ipv4.never-default yes \
            ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 10 >/dev/null
        did "profile 'ur5e-robot' (any USB/wired Ethernet adapter, keeps WiFi for internet)"
    fi
fi

say "All set"
echo "    1. Open a new terminal (or: source ~/.bashrc)"
echo "    2. Plug into the robot and run: ros2 launch teleop_mit teleop.launch.py"
echo "    3. In the iPhone app, set the IP to this laptop's WiFi address: $(hostname -I | awk '{print $1}')"
