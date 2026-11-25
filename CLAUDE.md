# Notes for Claude sessions

iPhone ARKit teleop (ROS 2 Humble, Ubuntu 22.04) for a **UR5e** with a Robotiq Hand-E and a **Franka Panda** with a Franka Hand. Active branch: **`franka-port`**. Project plans and setup notes live in Harish's private `harivin/teleop-research` repo.

## Layout

| Path | What |
|---|---|
| `teleop_mit/src/UR/main_UR.py`, `teleop_controller.py` | ROS 2 node; picks the robot backend from the `robot` param (`ur5e` / `franka`) |
| `teleop_mit/src/UR/ur_core.py` | UR5e backend: ur-rtde `servoL` at 125 Hz, `[LOOP]` timing log |
| `teleop_mit/src/UR/franka_core.py` | Panda backend, same interface; starts `franka_bridge` and talks to it over localhost UDP 7100/7101 |
| `teleop_mit/franka_bridge/` | C++ libfranka 0.9.2 bridge: 1 kHz Cartesian impedance, gripper, joint-space home |
| `teleop_mit/src/telemoma/telemoma/human_interface/mobile_phone.py` | Phone UDP reader (port 6789) plus the adaptive playout/jitter buffer |
| `teleop_mit/src/telemoma/telemoma/configs/` | `only_mobile_phone.py` (UR), `only_mobile_phone_franka.py` (Panda) |
| `teleop_mit/launch/teleop.launch.py` | Args `robot` (default `ur5e`) and `robot_ip` |
| `teleop_mit/scripts/` | `packet_diag.py`, `replay.py`, `franka_test.py hold|nudge|sweep|home` |
| `run_teleop.sh` | The `teleop` launcher: clean environment, this repo's telemoma first on PYTHONPATH |
| `setup.sh` | Fresh Ubuntu 22.04 setup, idempotent |
| `ios_app/TeleoperationApp.swift` | iPhone app; built on a Mac with Xcode |

## Build and run

```bash
cd ~/ros2_ws && colcon build --packages-select teleop_mit   # after UR/*.py changes
cd ~/ros2_ws/src/teleop_mit/franka_bridge && cmake -S . -B build -DFranka_DIR=$HOME/libfranka/build && cmake --build build
teleop                  # UR5e at 192.168.0.101
teleop robot:=franka    # Panda control box at 192.168.1.1 (FCI must be active)
```

## Rules

- **Before anything that moves a robot:** say what will move and how far, make sure someone holds the e-stop or activation device with the area clear, and wait for an explicit "go".
- **Check nothing is running first:** `pgrep -af "main_ur|franka_bridge|packet_diag"`. Two teleops fight over RTDE.
- **Git:** commit as `harivin <harish2pravin@gmail.com>` (`git -c user.name=harivin -c user.email=harish2pravin@gmail.com commit …`), on a feature branch, not `master`. Push only when Harish asks. Note untested robot changes in commit messages.
- **Test buffer changes offline** by replaying the packet logs in `~/ros2_ws/logs/packets/` before robot tests.
