#!/usr/bin/env bash
# Launch the teleop from the workspace this repo lives in (<workspace>/src), in a clean ROS
# environment so it never mixes with another workspace sourced in ~/.bashrc (e.g. on a shared
# lab laptop). Packet logs and replays go to <workspace>/logs.
#
#   ./run_teleop.sh                      (robot at 192.168.0.101)
#   ./run_teleop.sh robot_ip:=192.168.0.102
REPO_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"   # follows a `teleop` symlink
WS_DIR="$(dirname "$REPO_DIR")"

# PYTHONPATH puts this repo's telemoma first, ahead of any user-wide `pip install -e` of another copy
exec env -i HOME="$HOME" USER="${USER:-}" LANG="${LANG:-C.UTF-8}" TERM="${TERM:-xterm}" \
    DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" \
    XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-}" \
    FRANKA_BRIDGE="$REPO_DIR/teleop_mit/franka_bridge/build/franka_bridge" FRANKA_HOME_GRIPPER="${FRANKA_HOME_GRIPPER:-}" PATH=/usr/local/bin:/usr/bin:/bin TELEOP_LOG_ROOT="$WS_DIR/logs" WS_DIR="$WS_DIR" REPO_DIR="$REPO_DIR" \
    bash -c 'source /opt/ros/humble/setup.bash && source "$WS_DIR/install/setup.bash" \
             && export PYTHONPATH="$REPO_DIR/teleop_mit/src/telemoma:$PYTHONPATH" \
             && exec ros2 launch teleop_mit teleop.launch.py "$@"' run_teleop "$@"
