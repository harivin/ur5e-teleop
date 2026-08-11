# UR5e Teleoperation

ROS2 Humble teleoperation framework for the UR5e arm + Robotiq Hand-E gripper. Controlled via iPhone ARKit over UDP.

**Environment:** Ubuntu 22.04, ROS2 Humble

---

## Setup

### 1. System Prerequisites

```bash
sudo apt update && sudo apt install -y \
  locales curl software-properties-common apt-transport-https wget \
  git python3-pip build-essential \
  python3-colcon-common-extensions python3-rosdep
```

### 2. ROS2 Humble

```bash
sudo apt install -y ros-humble-desktop ros-dev-tools
```

### 3. Python Packages

```bash
pip install --user numpy==1.24.4 scipy==1.8.0
pip install --user ur-rtde
```

### 4. Workspace Setup

```bash
# Clone into a ROS2 workspace
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <repo-url> .

# Install telemoma as editable package
cd ~/ros2_ws/src/teleop_mit/src/telemoma
pip install --user -e .

# Build
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

---

## Running

```bash
ros2 launch teleop_mit teleop.launch.py
# or with a different IP:
ros2 launch teleop_mit teleop.launch.py robot_ip:=192.168.0.101
```

Robot must be powered on and in **Remote Control** mode on the teach pendant. The gripper node launches automatically.

> Add `source /opt/ros/humble/setup.bash` and `source ~/ros2_ws/install/setup.bash` to `~/.bashrc` so you don't need to run them each session.

---

## Rebuilding After Code Changes

```bash
cd ~/ros2_ws && colcon build --packages-select teleop_mit && source install/setup.bash
```

> `telemoma` is an editable pip install - changes there take effect immediately without a rebuild.

---

## Camera Streaming (optional)

Streams a camera attached to the robot PC to the iPhone app, so you can see the
workspace from the robot's viewpoint while teleoperating. Entirely optional —
teleop behaves identically if you never start it.

### One-time setup

```bash
cd ~/ros2_ws/src/teleop_mit/camera_server
npm install
```

The app also needs a one-time Xcode change: in the target's *Info* tab, add
`App Transport Security Settings` → `Allow Local Networking` = `YES`. Without
it the app cannot load the video page over the local network.

### Running

```bash
cd ~/ros2_ws/src/teleop_mit/camera_server
npm start
```

Then open **`http://localhost:3000`** in Chrome **on the robot PC**.

> The `localhost` part is not optional. Browsers only allow camera capture from
> a secure context, and `localhost` qualifies while a LAN IP such as
> `http://192.168.0.101:3000` does not — the camera will fail to open. View the
> page on the machine the camera is plugged into.

On the page: click **Detect cameras** to load real camera names, pick one,
click **Open camera**, then **Start streaming** once the phone has connected.

In the app: tap the video icon in the top bar. The camera server host is the
same as the robot IP; the port is set in Settings (default `3000`).

You can change camera, resolution, or frame rate while streaming — the phone
keeps playing without reconnecting.

### Notes

- Runs as a separate process on purpose: restarting video cannot disturb the
  60 Hz control loop, and it is not part of `ros2 launch`.
- Runs from the source tree, not `install/` — `colcon` skips this directory.
- The stream shares the WiFi link with the 60 Hz pose packets. If pose tracking
  degrades while streaming, lower the resolution or frame rate on the operator
  page.

---

## Notes

- Control runs at 60 Hz via `ur-rtde` `servoL` - the ROS2 UR driver is not used
- Robot IP default: `192.168.0.101`
- Gripper connects on TCP port `63352` at the robot IP
- To change input config, edit `teleop_mit/src/telemoma/telemoma/configs/only_mobile_phone.py`
- Camera server (optional) listens on TCP port `3000`
