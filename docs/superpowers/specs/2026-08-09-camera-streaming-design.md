# Camera Streaming Integration — Design

**Date:** 2026-08-09
**Status:** Approved for planning
**Source:** Ports the WebRTC streaming implementation from `Target1.1` (`webrtc-camera/`) into `ur5e-teleop`

---

## 1. Goal

Let the iOS teleoperation app display live video from a camera attached to the robot PC, so the operator can see the workspace from the robot's viewpoint while teleoperating. The robot PC operator chooses which camera is streamed.

**Non-goal:** the app never sends video. It is a viewer only.

---

## 2. Constraints That Shaped The Design

These are verified facts, not preferences. Each one closes off an approach that would otherwise look reasonable.

**C1 — `RTCPeerConnection` works in any web view; `getUserMedia` does not.**
Per the [WebKit WebRTC announcement](https://webkit.org/blog/7763/): "RTCPeerConnection and RTCDataChannel are available in any web view, but access to the camera and microphone is currently limited to Safari." The app is receive-only, so a `WKWebView` over plain `http://` is sufficient — no HTTPS, no self-signed certificate.

**C2 — The operator page must be opened as `http://localhost:3000` on the robot PC.**
The corollary of C1: `getUserMedia` requires a secure context, and `localhost` qualifies as trustworthy while a LAN IP does not. Opening `sender.html` from another machine via `http://192.168.x.x:3000` will fail to capture. This is a documentation-critical constraint.

**C3 — `MediaDeviceInfo.label` is blank until permission is granted.**
Per [MDN](https://developer.mozilla.org/en-US/docs/Web/API/MediaDeviceInfo): "the label field is always blank unless an active media stream exists or the user has granted persistent permission for media device access" — a fingerprinting defense. A dropdown populated on page load therefore shows `Camera 1 / Camera 2`, which cannot distinguish a wrist camera from a scene camera. Enumeration must happen *after* a `getUserMedia` call.

**C4 — `replaceTrack()` usually avoids renegotiation, but can reject.**
Per [MDN](https://developer.mozilla.org/en-US/docs/Web/API/RTCRtpSender/replaceTrack), the promise rejects with `InvalidModificationError` when the change would require negotiation. Camera switching must therefore have a real failure branch, not fire-and-forget.

**C5 — App Transport Security governs WebKit and `URLSession`, not BSD sockets.**
The existing UDP pose socket uses `Darwin.socket` directly and is unaffected by ATS. The new web view does require an ATS exception for plain-HTTP local networking.

---

## 3. Decisions

| # | Decision | Rationale |
|---|---|---|
D1 | Node signaling server + browser sender page on the robot PC | Reuses proven Target1.1 code; no new Python dependency; camera enumeration and picking are native to the browser |
D2 | Camera chosen from a dropdown on the sender page, switchable live | Operator at the robot PC is in control; app stays a pure viewer |
D3 | iOS receiver is a `WKWebView` loading `receiver.html` | No dependency to re-add in Xcode on a fresh clone (the `.xcodeproj` is not version-controlled); WebKit provides hardware-decoded WebRTC |
D4 | Robot camera renders full-screen behind existing teleop controls | Operator looks through the robot's eyes while teleoperating |
D5 | Server runs as a separate manual process, not from `ros2 launch` | Restarting video cannot perturb the 60 Hz control loop; a Node crash cannot respawn-loop the teleop node; `node`/`npm` never becomes a launch dependency |
D6 | App reuses `robotIP`; camera port is a new editable setting (default `3000`) | Nothing extra to type in the common case, without hardcoding the port the way UDP `6789` currently is |
D7 | All ported Chinese text translated to English | Required by project convention that code and documentation be English |

### Rejected

**Headless Python sender (`aiortc`) with a terminal camera prompt.** Would launch from `ros2 launch` and need no browser, but adds `aiortc`/`av` dependencies and an encode path requiring latency tuning, replacing a working implementation.

**Native WebRTC SDK (`stasel/WebRTC` via SPM).** Would give Swift direct access to `RTCStats` and codec/jitter knobs — a genuine loss under D3, since latency tuning is active work on this project. Rejected for now because the large binary dependency plus manual Xcode setup is not captured in the repo. Reconsider if the loss of native stats blocks latency work; the server, protocol, and camera picker are reused unchanged if so.

**Launching the server from `teleop.launch.py`.** One command instead of two, at the cost of coupling video to the control launch.

---

## 4. Architecture

```
Robot PC                                        iPhone
────────────────────────────────────────        ──────────────────────────
Chrome @ http://localhost:3000  ← C2
  sender.html
    getUserMedia(deviceId)                      TeleoperationApp
    camera dropdown / res / fps                   ARSession ──UDP:6789──┐
    RTCPeerConnection ─────┐                      RobotCameraView       │
                           │                        WKWebView           │
Node server.js :3000       │                          receiver.html     │
  static files             │                            RTCPeerConn ─┐  │
  WS signaling relay ←─────┴────── ws://robotIP:3000 ───────────────┘  │
                                                                       │
ROS2 (separate process, untouched) ←───────────────────────────────────┘
  main_UR.py → teleop_controller.py → ur_core.py → UR5e @ 60 Hz
```

Video flows peer-to-peer over the LAN once ICE completes. The server relays signaling only; it never carries media.

### Isolation from the control path

The pose loop (iOS → UDP 6789 → `mobile_phone.py`) and gripper (TCP 63352) are untouched. Verified: grepping every port literal in the repo returns only `6789` and `63352`, so port `3000` conflicts with nothing.

Three properties make "camera streaming off" indistinguishable from today:

1. `teleop.launch.py` gains no node and no argument — `ros2 launch teleop_mit teleop.launch.py` behaves identically whether or not the camera server exists.
2. The app's camera toggle defaults off, and the `WKWebView` is **lazily instantiated on first enable**. Creating it hidden would retry-loop against a server that was never started, burning battery for no benefit.
3. No Python file is modified and no Python dependency is added.

`camera_server/` contains an empty `COLCON_IGNORE` so colcon skips the subtree — otherwise `node_modules/` (thousands of files) sits inside the colcon source tree, since the README has this repo cloned into `~/ros2_ws/src`. `setup.py` would not install it regardless (`find_packages` is scoped to `src/telemoma`; `data_files` globs only `launch/*.py` and `scripts/*.py`), but the discovery crawl cost is real.

Because `camera_server/` is not installed, it runs from the source tree:
`cd ~/ros2_ws/src/teleop_mit/camera_server && npm start`

---

## 5. Camera Enumeration And Switching

### Enumeration sequence

Forced by C3:

1. On load, populate the dropdown with `deviceId`s and placeholder labels; show a **Detect cameras** button.
2. On click (or on first *Open camera*), call `getUserMedia` once to trigger the permission prompt, then **re-enumerate** — labels are now real.
3. Re-populate with real labels; restore the saved camera if still present.
4. Listen for `devicechange` to re-enumerate on plug/unplug.

Choice persists in `localStorage`. Matching prefers `deviceId`, falling back to label, because `deviceId` can rotate across browser profiles while labels are stable for a fixed robot rig.

### Switching sequence

Forced by C4. This ordering is the one genuinely bug-prone part of the feature:

```
camera.js — switchCamera()               sender.html — caller
─────────────────────────────────        ────────────────────────────────
getUserMedia({deviceId: {exact}})
  → sender.replaceTrack(newTrack)
      ✓ → stop oldTrack (releases
          the camera)
          return {ok: true, track}  ──→  update preview, send camera_info
      ✗ → leave oldTrack running
          return {ok: false, error} ──→  revert dropdown, show error
```

The old track is stopped **only after** the swap resolves. Stopping first would blank the stream if the swap then failed. The split keeps `camera.js` DOM-free and therefore unit-testable, while `sender.html` owns every UI consequence.

Resolution and FPS changes while streaming take the same path, which is why those pickers stay live rather than locking once streaming starts.

---

## 6. Signaling Protocol

The four existing Target1.1 message types are unchanged, keeping the ported receiver wire-compatible: `register`, `offer`, `answer`, `ice`.

Three additions. The first two are sender → server → receiver and informational only — they do not
let the app control anything, consistent with D2. The third is server-originated:

| Message | Direction | Payload | Purpose |
|---|---|---|---|
`camera_info` | sender → receiver | `{label, width, height}` | App shows *which* camera it is watching |
`stream_stopped` | sender → receiver | — | Distinguishes a deliberate operator stop from a crash |
`receiver_disconnected` | server → sender | — | Added 2026-08-11. Without it the sender never learned the phone had left: `receiverReady` stayed true, "Start streaming" stayed enabled, and the offer was relayed to a null receiver and silently dropped, parking the operator on "Establishing WebRTC connection…" forever. The reverse direction (`sender_disconnected`) already existed; this restores the symmetry |

The server enforces direction rather than assuming it: `camera_info` and `stream_stopped` are
relayed only when they arrive on the registered sender's socket, so a receiver cannot spoof them.

`camera_info` is rendered as a small label overlay on the receiver page.

Kept because sessions are **sometimes two-person** — one operator at the PC picking the camera, another holding the phone and driving. The phone holder cannot see the sender page, so a mid-task camera switch would otherwise change their view with no explanation. For a solo operator the overlay is redundant (the sender page is already in view), but the redundant case costs nothing.

### Duplicate-role handling

Target1.1's `server.js` holds single `sender`/`receiver` globals; a second sender connecting silently overwrites the first, and the displaced socket is never told. Single-role semantics are correct (that is the real topology), but the duplicate is **rejected explicitly** with an error message rather than clobbering — silent clobbering is a confusing failure on a shared robot PC.

Both pages reconnect to the signaling server on a 3-second timer.

**Correction (2026-08-11):** an earlier version of this section said the receiver's reconnect
loop "ports as-is." That was wrong — the 3-second loop exists in Target1.1's *Flutter* receiver
(`webrtc_receiver/lib/player_screen.dart`), never in its `receiver.html`. So there was nothing
to port, and the receiver had to have one written. The app's `WKWebView` cannot substitute: it
only reacts to *page load* failures, and a socket that dies after the page loaded successfully
fires no navigation callback, leaving no retry affordance at all.

---

## 7. File Changes

### New — `teleop_mit/camera_server/`

| File | ~Lines | Contents |
|---|---|---|
`server.js` | 160 | Ported from `Target1.1/webrtc-camera/server.js`. Static serving + WS relay. Changes: English throughout; relays the 2 new message types; rejects duplicate senders |
`sender.html` | 380 | Ported from Target1.1. Adds camera `<select>`, *Detect cameras* button, `devicechange` listener, `localStorage` persistence, `replaceTrack` switching |
`camera.js` | 90 | Camera logic extracted from `sender.html` for testability. Touches no DOM: `pickCamera(devices, saved) → device`, and `switchCamera({getMedia, sender, oldTrack, newId}) → {ok: true, track}` or `{ok: false, error}` — on failure it leaves `oldTrack` running and does not stop it. `sender.html` owns all DOM updates, reverting the dropdown when `ok` is false. ESM, imported by both page and test |
`camera.test.js` | 50 | `node --test` with a stubbed `getMedia`/`sender`. Covers `switchCamera` only: resolve path (asserts old track stopped) and reject path (asserts old track *not* stopped, `ok: false` returned). `pickCamera` is deliberately untested — its fallback is visible the moment *Detect cameras* is clicked, whereas the reject branch is impractical to trigger on real hardware |
`receiver.html` | 110 | Ported from Target1.1. Adds `camera_info` overlay and `stream_stopped` handling; restyled for full-screen phone display |
`package.json` | 15 | `"type": "module"`, `start` script, deps `ws` + `qrcode-terminal` (both already in Target1.1 — nothing new) |
`COLCON_IGNORE` | 0 | Empty marker |

### New — iOS

**`ios_app/RobotCameraView.swift`** (~90 lines). `UIViewRepresentable` wrapping `WKWebView` → `http://<robotIP>:<port>/receiver.html`.

Three non-obvious but mandatory configuration details:

- `allowsInlineMediaPlayback = true` and `mediaTypesRequiringUserActionForPlayback = []` — without these, `<video autoplay>` silently refuses to start
- `websiteDataStore = .nonPersistent()` — so an edited receiver page is not served from cache
- `WKNavigationDelegate` catching `didFailProvisionalNavigation`, surfacing a native retry overlay — otherwise a stopped server looks like a broken app rather than a missing stream

### Modified

**`ios_app/TeleoperationApp.swift`** — 4 edits, ~45 lines added, nothing deleted:

1. `ARSessionManager`: add `cameraPortKey`/`defaultCameraPort` (`3000`) and `cameraEnabledKey`, following the existing `ipKey`/`controlModeKey` pattern
2. `ContentView`: `@State private var showCamera` (default from `UserDefaults`, off); overlay `RobotCameraView` on `ARViewContainer` when on
3. `ContentView`: camera toggle button beside the existing gear button
4. `SettingsSheet`: *Camera Server* section — port `TextField`, host shown as reusing `robotIP`

On the AR view: it stays **mounted but `isHidden`** when the camera view covers it. Tearing down `ARSCNView` risks pausing the shared `ARSession` and killing pose streaming; leaving it visible-but-covered wastes GPU rendering frames nobody sees. Mounted-and-hidden keeps the session and its delegate callbacks running while the view stops drawing.

**`README.md`** — Camera Streaming section: `npm install && npm start`; open `http://localhost:3000` **on the robot PC** (C2); the `Info.plist` step; that the server runs from the source tree because the directory is not installed.

**`.gitignore`** — add `node_modules/`.

### Manual, outside the repo

The `.xcodeproj` is not version-controlled, so these cannot be automated:

1. Add `RobotCameraView.swift` to the Xcode project
2. `Info.plist` → `NSAppTransportSecurity` → `NSAllowsLocalNetworking = true`

### Untouched

`main_UR.py`, `teleop_controller.py`, `ur_core.py`, `mobile_phone.py`, `only_mobile_phone.py`, `teleop.launch.py`, `setup.py`, `package.xml`, `packet_diag.py`, `replay.py`, `RobotiqHandeROS2Driver/`.

**Net: 8 new files (7 in `camera_server/` + `RobotCameraView.swift`), 3 modified (`TeleoperationApp.swift`, `README.md`, `.gitignore`), 0 Python touched.**

---

## 8. Error Handling

| Failure | Behavior |
|---|---|
Camera server not running | Web view load fails → native retry overlay; teleop unaffected |
Camera permission denied in Chrome | Sender page shows an explanatory message naming C2 (must be `localhost`) |
Selected camera unplugged | `devicechange` fires → re-enumerate → fall back to first available; error shown if none |
`replaceTrack` rejects | `switchCamera` returns `ok: false` leaving the old track running; `sender.html` reverts the dropdown and surfaces the error (§5) |
Second sender connects | Rejected with an error message; existing sender undisturbed (§6) |
Operator stops the stream | `stream_stopped` → app shows "stream stopped" rather than a hang |
Signaling socket drops (server restart) | Both pages retry every 3 seconds; the receiver tears down its dead PeerConnection first. Note the app's retry overlay does *not* cover this case — the page loaded fine, so no navigation callback fires |
Wrong IP or port in Settings | Web view load fails → retry overlay; UDP pose stream is independent and unaffected |

---

## 9. Testing

**Unit (`node --test`, no hardware):** `camera.test.js` per §7 — `switchCamera`'s resolve and reject branches.

This is the only test in the repo, which is a deliberate exception rather than the start of a convention. It exists because C4's reject branch cannot practically be triggered on real hardware — it requires a camera switch that genuinely forces codec renegotiation. Untested, that path would first execute by accident, in production, mid-teleop, blanking the stream while someone is driving the arm. Every other behavior here is cheaper to verify manually (§9 below), so nothing else gets a test.

**Manual, with hardware:**

1. Two cameras attached; verify both appear with real labels after *Detect cameras*
2. Stream camera A, switch to B mid-stream; app keeps playing without reconnecting, overlay label updates
3. Unplug the active camera mid-stream; verify graceful fallback
4. Kill the server mid-stream; verify the app's retry overlay, then restart and verify recovery
5. **Regression:** run teleop with the camera server never started; confirm behavior is identical to today
6. **Regression:** toggle the camera view on and off during active teleop; confirm pose tracking is uninterrupted
7. **Contention:** run `packet_diag.py` while streaming at 1080p60, then at 480p30, and compare pose packet gaps

Test 7 measures the one risk this design cannot eliminate: the stream and the 60 Hz pose packets share the Wi-Fi link. That contention is why the resolution and FPS pickers stay live.

---

## 10. Out Of Scope

Deferred deliberately, not oversights:

- ~~**`streamBtn` race bug**~~ — **retracted 2026-08-11. This bug does not exist.** The final
  review checked it and found both orderings already guarded: camera-first at `sender.html:308`
  (`receiver_ready` re-checks `localStream`) and receiver-first at `:403` (`startCamera` re-checks
  `receiverReady`). Both guards are present in the Target1.1 original too (lines 203 and 241), so
  there was never anything to port. The claim came from an unverified 2026-08-08 session note and
  was repeated here without reading the code.
- **MJPEG binary-frame relay** in `server.js` — dead code from the Target1.2 path. Ports as-is.
- **Public STUN servers** (Google/QQ/Xiaomi) in both endpoints — useless on an isolated robot LAN and a source of ICE-gathering delay. Port as-is.
- **App-side camera selection.** The app cannot request a camera; PC-side only, per D2.
- **Audio.** Video only.
- **Recording.** The existing `<ExpStart>`/`<ExpStop>` recording path does not capture video.

---

## 11. Open Risks

**Wi-Fi contention.** The stream competes with pose packets on the same link. Mitigated by live resolution/FPS pickers; quantified by test 7, not by design.

**Loss of native video stats.** Under D3, `RTCStats` is only reachable by injecting JS and bridging results back. Latency tuning is active work on this project (jitter buffer measured at 10.2 ms on 2026-08-08), so if this blocks that work, revisit the native SDK — the server, protocol, and camera picker carry over unchanged.

**Mixed-language UI.** Overlay label, status text, and retry states are HTML/CSS while the rest of the app is SwiftUI. Expect visual drift.