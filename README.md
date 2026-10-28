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
source ~/ziling_ws/install/setup.bash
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

> **Source this workspace last.** `~/.bashrc` already sources
> `~/ros2_ws/install/setup.bash`, which contains an older build of the same
> package. Whichever is sourced last wins, so without the line below
> `ros2 launch teleop_mit` silently runs the old code and writes recordings to
> `~/bags/Akash` in the old schema - no actions, no phone packets, no video.
>
> ```bash
> source ~/ziling_ws/install/setup.bash
> export PYTHONPATH=/home/leap-ros2/ziling_ws/src/ur5e-teleop/teleop_mit/src/telemoma:$PYTHONPATH
> ```
>
> Both lines are needed: the first fixes `teleop_mit`, the second fixes
> `telemoma`, whose pip editable install reorders `sys.path` ahead of anything
> ROS sets. Confirm with `ros2 pkg prefix teleop_mit` - it must print the
> `ziling_ws` path.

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

Then open **`http://localhost:3000`** in a browser **on the robot PC**. Chrome
and Firefox both work; this machine has Firefox.

> The `localhost` part is not optional. Browsers only allow camera capture from
> a secure context, and `localhost` qualifies while a LAN IP such as
> `http://192.168.0.101:3000` does not — the camera will fail to open. View the
> page on the machine the camera is plugged into.

> **Grant camera permission once before you ever start teleop.** Until this
> origin has permission, `enumerateDevices()` returns blank device IDs, so the
> page cannot ask for the mirror by name and can only request the browser's
> default camera. If teleop is already holding that camera, **Detect cameras**
> fails and no amount of mirroring helps. With teleop stopped, click **Detect
> cameras** and allow access - the IDs persist for the origin afterwards.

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

**Robot stream** — one row per control step, 125 Hz, length `N`:

| Key | Shape | Contents |
| --- | --- | --- |
| `t` | (N,) | seconds since recording start |
| `eef` | (N,7) | measured TCP pose, position + quaternion |
| `joints` | (N,6) | joint angles |
| `joint_vel` | (N,6) | joint velocities |
| `joint_current` | (N,6) | joint currents, amperes |
| `tcp_speed` | (N,6) | TCP speed, linear + angular |
| `tcp_force` | (N,6) | TCP force-torque |
| `target_tcp` | (N,6) | the controller's own target pose, position + rotvec |
| `target_q` | (N,6) | the controller's own target joint angles |
| `target_pre_limit` | (N,6) | **target before the speed limiter**, position + rotvec |
| `cmd` | (N,6) | **action** - the pose passed to `servoL`, position + rotvec |
| `gripper` | (N,) | commanded gripper state, 0 open / 1 closed |
| `phone` | (N,7) | phone pose used for control that step, position + quaternion |
| `limiter_active` | (N,) | the speed limiter clipped this step |
| `jump_rejected` | (N,) | the target was refused as an unsafe jump |
| `stale_hold` | (N,) | no fresh target, holding the current pose |
| `*_valid` | (N,) | `eef`, `robot`, `cmd`, `target_pre_limit`, `phone` |

**Phone packet stream** — one row per datagram at the phone's native rate,
length `P`, **including packets that were rejected**:

| Key | Shape | Contents |
| --- | --- | --- |
| `pkt_t` | (P,) | arrival time on the PC, same clock as `t` |
| `pkt_phone_t` | (P,) | ARKit frame timestamp from the phone |
| `pkt_phone_wall` | (P,) | phone wall clock at send, unix seconds |
| `pkt_seq` | (P,) | sequence number, `-1` if absent |
| `pkt_command` | (P,) | `<Track>`, `<Start>`, `<ExpStart>`, ... |
| `pkt_pos`, `pkt_quat` | (P,3), (P,4) | pose as sent |
| `pkt_tracking` | (P,) | `normal`, `limited:excessiveMotion`, `notAvailable`, ... |
| `pkt_accepted` | (P,) | this packet reached the control path |
| `pkt_reject` | (P,) | `''`, `tracking`, `seq`, `parse` |
| `pkt_pose_valid` | (P,) | the packet carried a pose at all |

**Per episode:**

| Key | Shape | Contents |
| --- | --- | --- |
| `event_t`, `event_type` | (M,) | `collision`, `reconnect`, `gripper`, `tracking_lost`, `tracking_ok` |
| `<name>_t` | (F,) | frame timestamps per camera, same clock as `t` |
| `meta` | scalar | JSON, see below |

Index video frames by `<name>_t`, never by `frame_index / 30` - real capture rate
drifts and cameras need a moment to warm up. The `.npz` loads without
`allow_pickle`.

```bash
ros2 launch teleop_mit teleop.launch.py \
  cameras:='wrist=2:10,scene=0' task:=pick_yellow_block
```

Camera syntax is `name=source[:mirror]` over `/dev/videoN`. The name is only a
label - it picks the `.avi` filename and the `<name>_t` key, so make it match
where the camera is physically mounted. `cameras:=''` disables video.

Cameras on this machine:

| Device | Camera | Usual role |
| --- | --- | --- |
| `/dev/video2` | Logitech BRIO | wrist |
| `/dev/video0` | Integrated Camera | scene |
| `/dev/video10` | `brio_mirror` loopback | not a camera - see below |

Each entry needs a **distinct** source: `wrist=2,scene=2:10` names one physical
camera twice, and the second one fails to open. Only one entry may carry a
`:mirror` suffix, because the loopback module is loaded with `devices=1`.
Odd-numbered nodes (`/dev/video1`, `/dev/video3`) are metadata-only and never
capture.

### Conventions

- **Missing data is `NaN` with a matching `*_valid` flag**, never a zero
  placeholder. A dropped RTDE read and the arm sitting at the origin are
  different things, so filter on the flag rather than testing for zero.
- **All `t` arrays are monotonic seconds since the episode started.** They are
  immune to NTP steps, so they are safe to difference. `meta.clock` carries the
  one wall-clock anchor (`start_wall_unix`, `start_wall_iso`) if you need to line
  an episode up against something outside the recording.
- Quaternions are **xyzw** in the `.npz`; the UDP wire carries wxyz and is
  reordered on receipt. UR poses in `cmd`, `target_tcp` and `target_pre_limit`
  use rotation vectors, not quaternions. `meta.conventions` restates all of this
  inside every file.

### Tracking loss

The phone sends every ARKit frame with its tracking label attached. Frames ARKit
does not trust are recorded but refused for control, and show up as
`pkt_reject == 'tracking'` plus `tracking_lost` / `tracking_ok` events. Tracking
loss is therefore distinguishable from network loss - a gap in `pkt_seq` is the
network, a run of rejected packets is the phone.

### What is in `meta`

Task, robot IP, clock anchor, conventions, the per-key schema, and a `setup`
block recorded once per episode: git commit and dirty flag for the PC code, the
phone app version, the active control mode, the robot's TCP offset and payload,
the servo and limiter constants, and the camera inventory. Exposure, white
balance and focus are pinned to manual at camera open and the resulting values
are recorded per camera, so brightness cannot drift mid-episode.

### Recovering a crashed episode

The recorder streams to `<stem>_robot.bin`, `<stem>_phone.bin`,
`<stem>_events.jsonl` and `<stem>_meta.json` while the episode runs, and folds
them into the `.npz` at `<ExpStop>`. Nothing is held only in memory, so a crash
costs at most the last fraction of a second rather than the whole attempt.

If those files are still present, the node died mid-episode. Rebuild the `.npz`:

```bash
python3 ~/ros2_ws/install/teleop_mit/share/teleop_mit/scripts/recover.py
```

Recovered episodes are marked `meta.recovered` and their video timestamps are
reconstructed at the nominal frame rate, so treat frame timing in them as
approximate.

To check the pipeline without a robot or phone attached:

```bash
python3 ~/ros2_ws/src/teleop_mit/scripts/check_recording.py
```

### Streaming and recording the same camera

V4L2 gives one process exclusive access to a capture node, so the browser
streaming to the phone and the recorder cannot both open the same camera. The
`:mirror` suffix solves this: the recorder owns the real camera and republishes
frames to a `v4l2loopback` device that the browser reads instead.

One-time setup. The Ubuntu 22.04 package (`v4l2loopback-dkms`, 0.12.7) **does
not build on kernel 6.8** - it calls `strlcpy`, which the kernel removed, and
fails with `implicit declaration of function 'strlcpy'`. Build 0.15.4 from
source instead:

```bash
sudo apt install v4l-utils
git clone https://github.com/umlaeute/v4l2loopback.git ~/v4l2loopback
cd ~/v4l2loopback && make

sudo apt-get remove -y v4l2loopback-dkms          # drop the broken 0.12.7
sudo cp -r ~/v4l2loopback /usr/src/v4l2loopback-0.15.4
sudo dkms add -m v4l2loopback -v 0.15.4
sudo dkms build -m v4l2loopback -v 0.15.4
sudo dkms install -m v4l2loopback -v 0.15.4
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
2. Start teleop with `cameras:='wrist=2:10'`. Look for
   `[VIDEO] wrist live 640x480 -> mirror /dev/video10`.
3. In the sender page, **Detect cameras**, pick **brio_mirror**, then
   **Open camera** and **Start streaming**.

The recorder holds the camera for the whole session, so the phone feed keeps
running between episodes.

> **"Detect cameras" finds nothing while teleop is running.** The recorder owns
> every real camera it was given, so only the mirror is left for the browser.
> The page probes each device in turn and will find `brio_mirror` - **but only
> if this origin already has camera permission**. Without it the page can only
> ask for the default camera, which teleop is holding. Grant permission once
> with teleop stopped. Check who holds what with
> `fuser -v /dev/video0 /dev/video2 /dev/video10`.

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
