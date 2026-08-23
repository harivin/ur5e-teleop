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

If another checkout on this machine already has `telemoma` pip-installed, do **not**
rerun `pip install -e .` here — it rewrites the shared `easy-install.pth` and
repoints that other checkout at this code. Prepend this copy instead, per shell:

```bash
export PYTHONPATH=/home/leap-ros2/ziling_ws/src/ur5e-teleop/teleop_mit/src/telemoma:$PYTHONPATH
```

> `telemoma` has no `__init__.py`, so it is a namespace package: the two copies
> **merge** rather than one replacing the other. This copy wins for every module
> it defines, but anything missing here silently falls back to the other install.
> Add an empty `telemoma/__init__.py` to shadow it completely.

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

> `telemoma` is loaded from the source tree (editable install or `PYTHONPATH`), so
> changes there take effect immediately without a rebuild. Confirm which copy is
> live with `python3 -c "import telemoma; print(telemoma.__path__)"`.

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

## Recording demonstrations

The **Record** button in the app sends `<ExpStart>`/`<ExpStop>` over the same UDP
port as pose, which starts and stops logging on the robot PC. Each episode writes
one `.npz` plus one `.avi` per camera to `~/ziling_ws/logs/replays/`, named
`experiment_<YYYYmmdd_HHMMSS>`.

| Key | Shape | Contents |
| --- | --- | --- |
| `t` | (N,) | seconds since recording start |
| `eef` | (N,7) | measured TCP pose, position + quaternion |
| `gripper` | (N,) | commanded gripper state, 0 open / 1 closed |
| `phone` | (N,7) | phone pose, position + quaternion |
| `joints` | (N,6) | joint angles |
| `cmd` | (N,6) | **action** - the pose passed to `servoL`, position + rotvec; NaN if no command was issued that step |
| `event_t`, `event_type` | (M,) | `collision`, `reconnect`, `gripper` |
| `meta` | scalar | JSON: task, robot IP, absolute start time, camera list |
| `<name>_t` | (F,) | frame timestamps per camera, same clock as `t` |

Index video frames by `<name>_t`, never by `frame_index / 30` - real capture rate
drifts and cameras need a moment to warm up. The `.npz` loads without
`allow_pickle`.

```bash
ros2 launch teleop_mit teleop.launch.py \
  cameras:='wrist=0,scene=2:10' task:=pick_yellow_block
```

Camera syntax is `name=source[:mirror]` over `/dev/videoN`. Only even-numbered
nodes capture; odd ones are metadata-only. `cameras:=''` disables video.

### Streaming and recording the same camera

V4L2 gives one process exclusive access to a capture node, so the browser
streaming to the phone and the recorder cannot both open the same camera. The
`:mirror` suffix solves this: the recorder owns the real camera and republishes
frames to a `v4l2loopback` device that the browser reads instead.

One-time setup:

```bash
sudo apt install v4l2loopback-dkms v4l-utils
sudo modprobe v4l2loopback devices=1 video_nr=10 card_label=brio_mirror exclusive_caps=1
```

To survive a reboot:

```bash
echo v4l2loopback | sudo tee /etc/modules-load.d/v4l2loopback.conf
echo 'options v4l2loopback devices=1 video_nr=10 card_label=brio_mirror exclusive_caps=1' \
  | sudo tee /etc/modprobe.d/v4l2loopback.conf
```

Then, **in this order**:

1. In the browser, stop the stream so it releases the real camera.
2. Start teleop with `cameras:='scene=2:10'`. Look for
   `[VIDEO] scene live 640x480 -> mirror /dev/video10`.
3. In the sender page, **Detect cameras**, pick **brio_mirror**, then
   **Open camera** and **Start streaming**.

The recorder holds the camera for the whole session, so the phone feed keeps
running between episodes.

> If a camera cannot be opened you get a `*** WARNING: no camera opened ***`
> banner at startup. Do not collect data past that point - the episodes will
> have state but no video. A busy node means another process still holds it.

---

## Notes

- Control runs at 60 Hz via `ur-rtde` `servoL` - the ROS2 UR driver is not used
- Robot IP default: `192.168.0.101`
- Phone pose packets arrive over UDP port `6789`, bound on `0.0.0.0` (all interfaces)
- Gripper connects on TCP port `63352` at the robot IP
- Recordings are written to `~/ziling_ws/logs/replays`
- To change input config, edit `teleop_mit/src/telemoma/telemoma/configs/only_mobile_phone.py`
- Camera server (optional) listens on TCP port `3000`
