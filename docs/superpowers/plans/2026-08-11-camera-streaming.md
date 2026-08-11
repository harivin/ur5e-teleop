# Camera Streaming Integration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Let the iOS teleoperation app display live video from a camera on the robot PC, with the robot PC operator choosing which camera streams.

**Architecture:** A Node signaling server on the robot PC serves an operator page (`sender.html`) that captures a chosen camera via `getUserMedia` and streams it over WebRTC. The iOS app hosts a `WKWebView` loading `receiver.html` from that server; WebKit does the WebRTC handshake and hardware-decodes the video. The server relays signaling only — media flows peer-to-peer over the LAN. The whole addition is a separate Node process that colcon ignores, so ROS2 teleop is untouched.

**Tech Stack:** Node.js (ESM, `ws`, `qrcode-terminal`), browser WebRTC APIs, SwiftUI + WebKit (`WKWebView`), `node --test`.

**Spec:** [docs/superpowers/specs/2026-08-09-camera-streaming-design.md](../specs/2026-08-09-camera-streaming-design.md)

## Global Constraints

- **All code, comments, UI text, and console output in English.** The Target1.1 source is Chinese throughout; every ported string must be translated. No mixed-language files.
- **Zero changes to any Python file.** `main_UR.py`, `teleop_controller.py`, `ur_core.py`, `mobile_phone.py`, `only_mobile_phone.py`, `teleop.launch.py`, `setup.py`, `package.xml`, `packet_diag.py`, `replay.py` must not be modified. No new Python dependency.
- **Zero changes to `teleop.launch.py`.** No new node, no new launch argument.
- **No new npm dependencies.** Only `ws` and `qrcode-terminal`, both already used by Target1.1.
- **Node >= 18** required for `node --test` (verified available: v25.9.0).
- **Port 3000** for the camera server. UDP `6789` (pose) and TCP `63352` (gripper) are in use and must not be touched.
- **`camera.js` must not touch the DOM.** It is imported by both the browser page and the test runner. All DOM updates live in `sender.html`.
- **The operator page only works from `http://localhost:3000` on the robot PC.** `getUserMedia` requires a secure context; `localhost` qualifies, a LAN IP does not. This must appear in the README and in the page's own error text.
- **Use `Edit`, never `Write`, on existing files** (`TeleoperationApp.swift`, `README.md`, `.gitignore`).

## Source Material

Files being ported (read them before starting the relevant task):

| Source | Destination |
|---|---|
`/Users/archer.chen/codes/Target1.1/webrtc-camera/server.js` (157 lines) | `teleop_mit/camera_server/server.js` |
`/Users/archer.chen/codes/Target1.1/webrtc-camera/sender.html` (341 lines) | `teleop_mit/camera_server/sender.html` |
`/Users/archer.chen/codes/Target1.1/webrtc-camera/receiver.html` (85 lines) | `teleop_mit/camera_server/receiver.html` |

## Task Order Rationale

Tasks 1–2 build and test the pure camera logic first, because it is the only part with automated tests and the only genuinely bug-prone path. Task 3 builds the server it plugs into. Tasks 4–5 build the two pages. Task 6 adds the iOS view. Task 7 wires it into the existing app. Task 8 documents. Each task ends with something verifiable.

---

### Task 1: Scaffold `camera_server/` and write the failing `switchCamera` test

**Files:**
- Create: `teleop_mit/camera_server/package.json`
- Create: `teleop_mit/camera_server/COLCON_IGNORE`
- Create: `teleop_mit/camera_server/camera.test.js`
- Modify: `.gitignore`

**Interfaces:**
- Consumes: nothing (first task)
- Produces: `camera.js` module contract that Task 2 implements —
  - `pickCamera(devices, saved) → device | null` where `devices` is an array of `{deviceId, label, kind}` and `saved` is `{deviceId, label} | null`
  - `switchCamera({getMedia, sender, oldTrack, newId}) → Promise<{ok: true, track} | {ok: false, error}>`

- [ ] **Step 1: Create the package manifest**

Create `teleop_mit/camera_server/package.json`:

```json
{
  "name": "ur5e-teleop-camera-server",
  "version": "1.0.0",
  "description": "WebRTC signaling server streaming a robot PC camera to the teleoperation app",
  "type": "module",
  "main": "server.js",
  "scripts": {
    "start": "node server.js",
    "test": "node --test"
  },
  "dependencies": {
    "qrcode-terminal": "^0.12.0",
    "ws": "^8.20.0"
  }
}
```

`"type": "module"` is required so `camera.js` can be imported by both the browser (`<script type="module">`) and the test runner without a build step.

- [ ] **Step 2: Create the colcon marker**

```bash
touch teleop_mit/camera_server/COLCON_IGNORE
```

This is an empty file. Without it, `node_modules/` sits inside the colcon source tree (this repo is cloned into `~/ros2_ws/src`) and gets crawled on every build.

- [ ] **Step 3: Ignore `node_modules/`**

Modify `.gitignore` — append after the existing `log/` line:

```
node_modules/
```

- [ ] **Step 4: Write the failing test**

Create `teleop_mit/camera_server/camera.test.js`. This tests `switchCamera` only — `pickCamera` is deliberately untested per the spec, because its fallback is visible the moment *Detect cameras* is clicked, whereas the reject branch below is impractical to trigger on real hardware.

```javascript
import test from 'node:test';
import assert from 'node:assert/strict';
import { switchCamera } from './camera.js';

// Minimal stand-in for a MediaStreamTrack: records whether stop() was called.
function fakeTrack(label = 'track') {
  return { label, stopped: false, stop() { this.stopped = true; } };
}

// Minimal stand-in for RTCRtpSender.
function fakeSender(replaceResult) {
  return {
    calls: [],
    replaceTrack(track) {
      this.calls.push(track);
      return replaceResult instanceof Error
        ? Promise.reject(replaceResult)
        : Promise.resolve();
    },
  };
}

// Minimal stand-in for getUserMedia: resolves to a stream yielding newTrack.
function fakeGetMedia(newTrack) {
  return async () => ({ getVideoTracks: () => [newTrack] });
}

test('switchCamera stops the old track once the swap succeeds', async () => {
  const oldTrack = fakeTrack('old');
  const newTrack = fakeTrack('new');
  const sender = fakeSender(null);

  const result = await switchCamera({
    getMedia: fakeGetMedia(newTrack),
    sender,
    oldTrack,
    newId: 'device-b',
  });

  assert.equal(result.ok, true);
  assert.equal(result.track, newTrack);
  assert.equal(oldTrack.stopped, true, 'old track must be released after a successful swap');
  assert.equal(newTrack.stopped, false, 'new track must stay live');
  assert.deepEqual(sender.calls, [newTrack]);
});

test('switchCamera leaves the old track running when replaceTrack rejects', async () => {
  const oldTrack = fakeTrack('old');
  const newTrack = fakeTrack('new');
  const rejection = new Error('InvalidModificationError');
  const sender = fakeSender(rejection);

  const result = await switchCamera({
    getMedia: fakeGetMedia(newTrack),
    sender,
    oldTrack,
    newId: 'device-b',
  });

  assert.equal(result.ok, false);
  assert.equal(result.error, rejection);
  assert.equal(oldTrack.stopped, false, 'old track must keep streaming so the view does not blank');
  assert.equal(newTrack.stopped, true, 'the unused new track must be released');
});

test('switchCamera reports a getUserMedia failure without disturbing the old track', async () => {
  const oldTrack = fakeTrack('old');
  const failure = new Error('NotReadableError');
  const sender = fakeSender(null);

  const result = await switchCamera({
    getMedia: async () => { throw failure; },
    sender,
    oldTrack,
    newId: 'device-b',
  });

  assert.equal(result.ok, false);
  assert.equal(result.error, failure);
  assert.equal(oldTrack.stopped, false);
  assert.deepEqual(sender.calls, [], 'replaceTrack must not be called when capture fails');
});
```

- [ ] **Step 5: Install dependencies**

```bash
cd teleop_mit/camera_server && npm install
```

Needed now so Task 3 can run the server. The test itself has no dependencies. This generates `package-lock.json`.

- [ ] **Step 6: Run the test to verify it fails**

```bash
cd teleop_mit/camera_server && npm test
```

Expected: FAIL — `Cannot find module './camera.js'`.

- [ ] **Step 7: Commit**

```bash
git add teleop_mit/camera_server/package.json \
        teleop_mit/camera_server/COLCON_IGNORE \
        teleop_mit/camera_server/camera.test.js \
        .gitignore
git commit -m "test: add failing camera switch tests and camera_server scaffold"
```

Note `package-lock.json` is generated by `npm install` — commit it too if present.

---

### Task 2: Implement `camera.js`

**Files:**
- Create: `teleop_mit/camera_server/camera.js`
- Test: `teleop_mit/camera_server/camera.test.js` (from Task 1)

**Interfaces:**
- Consumes: nothing at runtime — pure functions with injected dependencies
- Produces: `pickCamera(devices, saved)` and `switchCamera({getMedia, sender, oldTrack, newId})`, imported by `sender.html` (Task 4) and the test

- [ ] **Step 1: Write the implementation**

Create `teleop_mit/camera_server/camera.js`:

```javascript
// Pure camera-selection logic, deliberately free of DOM access so it can be
// imported by both sender.html and the node --test runner.

/**
 * Choose which camera to use from an enumerateDevices() result.
 *
 * Matching prefers deviceId, then falls back to label: deviceId can rotate
 * across browser profiles, while labels are stable for a fixed robot rig.
 *
 * @param {Array<{deviceId: string, label: string, kind: string}>} devices
 * @param {{deviceId?: string, label?: string}|null} saved - previous choice
 * @returns {object|null} the chosen device, or null if there are no cameras
 */
export function pickCamera(devices, saved) {
  const cameras = devices.filter((d) => d.kind === 'videoinput');
  if (cameras.length === 0) return null;
  if (!saved) return cameras[0];

  const byId = cameras.find((d) => d.deviceId === saved.deviceId);
  if (byId) return byId;

  // Fall back to label, but only if it is non-empty: before permission is
  // granted every label is '', which would otherwise match arbitrarily.
  if (saved.label) {
    const byLabel = cameras.find((d) => d.label === saved.label);
    if (byLabel) return byLabel;
  }

  return cameras[0];
}

/**
 * Swap the streaming camera without renegotiating the peer connection.
 *
 * replaceTrack() can reject with InvalidModificationError when the change
 * would require negotiation, so the old track is stopped only after the swap
 * resolves. Stopping it first would blank the stream if the swap then failed.
 *
 * Returns a result object rather than throwing, and performs no UI work — the
 * caller owns every DOM consequence, including reverting the dropdown.
 *
 * @param {object} args
 * @param {function} args.getMedia - () => Promise<MediaStream>, already
 *   constrained to the desired device
 * @param {object} args.sender - RTCRtpSender for the outgoing video track
 * @param {object|null} args.oldTrack - currently streaming track, if any
 * @param {string} args.newId - deviceId being switched to (for error context)
 * @returns {Promise<{ok: true, track: object}|{ok: false, error: Error}>}
 */
export async function switchCamera({ getMedia, sender, oldTrack, newId }) {
  let newTrack;
  try {
    const stream = await getMedia();
    newTrack = stream.getVideoTracks()[0];
    if (!newTrack) {
      throw new Error(`No video track produced for device ${newId}`);
    }
  } catch (error) {
    return { ok: false, error };
  }

  try {
    await sender.replaceTrack(newTrack);
  } catch (error) {
    // The swap failed: release the track we captured but never used, and leave
    // the old one streaming so the viewer keeps seeing video.
    newTrack.stop();
    return { ok: false, error };
  }

  if (oldTrack) oldTrack.stop();
  return { ok: true, track: newTrack };
}
```

- [ ] **Step 2: Run the tests to verify they pass**

```bash
cd teleop_mit/camera_server && npm test
```

Expected: PASS — 3 tests.

- [ ] **Step 3: Commit**

```bash
git add teleop_mit/camera_server/camera.js
git commit -m "feat: add camera selection and swap-then-stop switching logic"
```

---

### Task 3: Port the signaling server

**Files:**
- Create: `teleop_mit/camera_server/server.js`
- Read first: `/Users/archer.chen/codes/Target1.1/webrtc-camera/server.js`

**Interfaces:**
- Consumes: `package.json` deps from Task 1
- Produces: HTTP server on port 3000 serving static files from its own directory, plus a WebSocket relay accepting these message types:
  - `{type: 'register', role: 'sender'|'receiver'}` → server replies `{type: 'receiver_ready'}` to the sender when both are present, or `{type: 'error', message}` on a duplicate role
  - `{type: 'offer', sdp}` sender → receiver
  - `{type: 'answer', sdp}` receiver → sender
  - `{type: 'ice', target: 'sender'|'receiver', candidate}` routed by `target`
  - `{type: 'camera_info', label, width, height}` sender → receiver
  - `{type: 'stream_stopped'}` sender → receiver
  - `{type: 'sender_disconnected'}` server → receiver on sender socket close

- [ ] **Step 1: Write the server**

Create `teleop_mit/camera_server/server.js`. This is a port of the Target1.1 original with three changes: English throughout, two new relayed message types, and explicit duplicate-role rejection instead of silently overwriting.

```javascript
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { networkInterfaces } from 'node:os';
import { WebSocketServer } from 'ws';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

// Optional terminal QR code for the server address.
let qrcode = null;
try {
  qrcode = (await import('qrcode-terminal')).default;
} catch {
  // Not installed; the address is still printed as text below.
}

const PORT = 3000;

// ── Static file serving ──────────────────────────────────────────────────────
const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
};

const httpServer = http.createServer((req, res) => {
  if (req.url === '/status') {
    res.writeHead(200, {
      'Content-Type': 'application/json',
      'Access-Control-Allow-Origin': '*',
    });
    res.end(JSON.stringify({ status: 'ok', version: '1.0-ur5e' }));
    return;
  }

  // Strip any query string, then resolve inside this directory only.
  const requested = (req.url === '/' ? '/sender.html' : req.url).split('?')[0];
  const filePath = path.join(__dirname, requested);
  // Compare including the separator: a bare startsWith(__dirname) would also
  // accept a sibling directory whose name merely begins with the same
  // characters. path.join already normalizes any '..' segments.
  if (!filePath.startsWith(__dirname + path.sep)) {
    res.writeHead(403);
    res.end('Forbidden');
    return;
  }

  fs.readFile(filePath, (err, data) => {
    if (err) {
      res.writeHead(404);
      res.end('Not found');
      return;
    }
    const ext = path.extname(filePath);
    res.writeHead(200, { 'Content-Type': MIME_TYPES[ext] || 'text/plain' });
    res.end(data);
  });
});

// ── WebSocket signaling relay ────────────────────────────────────────────────
const wss = new WebSocketServer({ server: httpServer });

let sender = null;
let receiver = null;

function safeSend(ws, data) {
  if (ws && ws.readyState === 1) {
    ws.send(typeof data === 'string' ? data : JSON.stringify(data));
  }
}

wss.on('connection', (ws) => {
  console.log('[server] New connection');

  ws.on('message', (raw, isBinary) => {
    if (isBinary) return; // No binary transport in this design.

    let msg;
    try {
      msg = JSON.parse(raw);
    } catch {
      return;
    }

    // ── Role registration ────────────────────────────────────────────────
    if (msg.type === 'register') {
      if (msg.role === 'sender') {
        // Reject rather than silently displacing an existing sender: silent
        // clobbering is a confusing failure on a shared robot PC.
        if (sender && sender.readyState === 1) {
          console.log('[signaling] Rejected duplicate sender');
          safeSend(ws, {
            type: 'error',
            message: 'A sender is already connected. Close the other operator page first.',
          });
          return;
        }
        sender = ws;
        console.log('[signaling] Sender registered');
        if (receiver) safeSend(ws, { type: 'receiver_ready' });
      } else if (msg.role === 'receiver') {
        receiver = ws;
        console.log('[signaling] Receiver registered');
        if (sender) safeSend(sender, { type: 'receiver_ready' });
      }
      return;
    }

    // ── WebRTC signaling ─────────────────────────────────────────────────
    if (msg.type === 'offer') {
      console.log('[signaling] Forwarding offer to receiver');
      safeSend(receiver, msg);
      return;
    }

    if (msg.type === 'answer') {
      console.log('[signaling] Forwarding answer to sender');
      safeSend(sender, msg);
      return;
    }

    if (msg.type === 'ice') {
      const target = msg.target === 'sender' ? sender : receiver;
      console.log(`[signaling] Forwarding ICE candidate to ${msg.target || 'receiver'}`);
      safeSend(target, msg);
      return;
    }

    // ── Informational, sender to receiver only ───────────────────────────
    // The sender-identity check enforces the direction rather than assuming
    // it: without it, a receiver could relay these back to itself.
    if (msg.type === 'camera_info' || msg.type === 'stream_stopped') {
      if (ws === sender) safeSend(receiver, msg);
      return;
    }
  });

  ws.on('close', () => {
    if (ws === sender) {
      sender = null;
      console.log('[signaling] Sender disconnected');
      safeSend(receiver, { type: 'sender_disconnected' });
    }
    if (ws === receiver) {
      receiver = null;
      console.log('[signaling] Receiver disconnected');
    }
  });

  ws.on('error', (err) => console.error('[server] WebSocket error:', err.message));
});

// ── Startup ──────────────────────────────────────────────────────────────────
httpServer.listen(PORT, '0.0.0.0', () => {
  const nets = networkInterfaces();
  const localIPs = [];
  for (const name of Object.keys(nets)) {
    for (const net of nets[name]) {
      if (net.family === 'IPv4' && !net.internal) {
        localIPs.push({ name, address: net.address });
      }
    }
  }

  console.log('\n=================================================');
  console.log('  UR5e Teleop Camera Server');
  console.log('=================================================\n');
  console.log(`  Operator page: http://localhost:${PORT}/sender.html`);
  console.log('  ^ Must be opened on THIS machine using "localhost".');
  console.log('    Camera capture requires a secure context, and a LAN IP');
  console.log('    does not qualify.\n');

  if (localIPs.length === 0) {
    console.log('  No LAN address detected. Check your network connection.');
  } else {
    for (const { name, address } of localIPs) {
      console.log('  -------------------------------------------------');
      console.log(`  Interface:   ${name}`);
      console.log(`  Enter in the app:  IP ${address}   Port ${PORT}`);
      if (qrcode) {
        console.log('');
        qrcode.generate(`ws://${address}:${PORT}`, { small: true });
      }
      console.log('');
    }
  }

  console.log('  The phone must be on the same WiFi network as this PC.');
  console.log(`  If the app cannot connect, allow TCP port ${PORT} through the firewall.\n`);
});
```

- [ ] **Step 2: Verify the server starts and serves `/status`**

```bash
cd teleop_mit/camera_server && npm start
```

In another terminal:

```bash
curl -s http://localhost:3000/status
```

Expected: `{"status":"ok","version":"1.0-ur5e"}` and the startup banner in the server terminal with no Chinese text. Stop the server with Ctrl-C.

- [ ] **Step 3: Verify duplicate-sender rejection**

```bash
cd teleop_mit/camera_server && npm start
```

In another terminal, register two senders:

```bash
node -e "
import('ws').then(async ({default: WebSocket}) => {
  const open = (n) => new Promise((res) => {
    const ws = new WebSocket('ws://localhost:3000');
    ws.on('open', () => ws.send(JSON.stringify({type:'register', role:'sender'})));
    ws.on('message', (d) => console.log(n, 'received:', d.toString()));
    ws.on('open', () => setTimeout(() => res(ws), 300));
  });
  await open('sender-1');
  await open('sender-2');
  setTimeout(() => process.exit(0), 600);
});
"
```

Expected: `sender-2 received: {"type":"error","message":"A sender is already connected..."}` and `[signaling] Rejected duplicate sender` in the server log. `sender-1` gets no error.

- [ ] **Step 4: Commit**

```bash
git add teleop_mit/camera_server/server.js
git commit -m "feat: add WebRTC signaling server with duplicate-sender rejection"
```

---

### Task 4: Port the operator page with a camera picker

**Files:**
- Create: `teleop_mit/camera_server/sender.html`
- Read first: `/Users/archer.chen/codes/Target1.1/webrtc-camera/sender.html`

**Interfaces:**
- Consumes: `pickCamera` and `switchCamera` from `camera.js` (Task 2); the server's WS protocol (Task 3)
- Produces: sends `camera_info` after every successful camera open or switch, and `stream_stopped` on stop

**Port instructions:** Start from the Target1.1 original and keep its structure, styling, and QR-code block. Translate all 37 Chinese strings to English. Then make the changes below. Keep the existing resolution and FPS `<select>` elements — they stay live during streaming, taking the same `replaceTrack` path as a camera switch.

- [ ] **Step 1: Add the camera picker markup**

Inside the existing `.controls-row` div, before the resolution `<label>`, add:

```html
<label>
  Camera
  <select id="cameraSelect">
    <option value="">Detecting...</option>
  </select>
</label>
<button id="detectBtn" class="small" onclick="detectCameras()">Detect cameras</button>
```

Add to the `<style>` block:

```css
button.small { padding: 4px 12px; font-size: 0.82rem; }
```

- [ ] **Step 2: Add the camera enumeration logic**

Add to the `<script type="module">` block (the script tag must gain `type="module"` so it can import `camera.js`):

```javascript
import { pickCamera, switchCamera } from './camera.js';

const CAMERA_STORAGE_KEY = 'ur5e_camera_choice';

function loadSavedCamera() {
  try {
    return JSON.parse(localStorage.getItem(CAMERA_STORAGE_KEY)) || null;
  } catch {
    return null;
  }
}

function saveCamera(device) {
  localStorage.setItem(CAMERA_STORAGE_KEY,
    JSON.stringify({ deviceId: device.deviceId, label: device.label }));
}

// MediaDeviceInfo.label is blank until permission is granted (a fingerprinting
// defense), so a list built before getUserMedia shows only "Camera 1/2" and
// cannot distinguish a wrist camera from a scene camera. detectCameras()
// therefore captures once, then re-enumerates to get real labels.
async function populateCameras() {
  const devices = await navigator.mediaDevices.enumerateDevices();
  const cameras = devices.filter((d) => d.kind === 'videoinput');
  const select = document.getElementById('cameraSelect');
  select.innerHTML = '';

  if (cameras.length === 0) {
    select.innerHTML = '<option value="">No cameras found</option>';
    return null;
  }

  cameras.forEach((cam, i) => {
    const option = document.createElement('option');
    option.value = cam.deviceId;
    option.textContent = cam.label || `Camera ${i + 1} (click Detect for name)`;
    select.appendChild(option);
  });

  const chosen = pickCamera(devices, loadSavedCamera());
  if (chosen) select.value = chosen.deviceId;
  return chosen;
}

async function detectCameras() {
  try {
    // One throwaway capture to unlock the labels, then release it immediately.
    const probe = await navigator.mediaDevices.getUserMedia({ video: true });
    probe.getTracks().forEach((t) => t.stop());
    await populateCameras();
    setStatus('Cameras detected. Choose one and open it.', 'waiting');
  } catch (e) {
    setStatus(
      `Camera permission denied (${e.name}). This page must be opened as ` +
      `http://localhost:3000 on this machine — capture does not work over a LAN address.`,
      'error');
  }
}
window.detectCameras = detectCameras;

navigator.mediaDevices.addEventListener('devicechange', async () => {
  const previous = document.getElementById('cameraSelect').value;
  await populateCameras();
  const select = document.getElementById('cameraSelect');
  if (select.value !== previous) {
    setStatus('Camera list changed. Verify the selected camera.', 'waiting');
  }
});

populateCameras();
```

- [ ] **Step 3: Rewrite `startCamera` to honour the selection**

Replace the original `startCamera()` with:

```javascript
function currentConstraints() {
  const [w, h] = document.getElementById('resSelect').value.split('x').map(Number);
  const fps = parseInt(document.getElementById('fpsSelect').value, 10);
  const deviceId = document.getElementById('cameraSelect').value;
  const video = {
    width: { ideal: w },
    height: { ideal: h },
    frameRate: { ideal: fps },
  };
  if (deviceId) video.deviceId = { exact: deviceId };
  return { video, audio: false };
}

function activeCameraLabel() {
  const select = document.getElementById('cameraSelect');
  return select.options[select.selectedIndex]?.textContent || 'Camera';
}

function sendCameraInfo() {
  if (!localStream) return;
  const settings = localStream.getVideoTracks()[0].getSettings();
  ws?.send(JSON.stringify({
    type: 'camera_info',
    label: activeCameraLabel(),
    width: settings.width,
    height: settings.height,
  }));
}

async function startCamera() {
  try {
    localStream = await navigator.mediaDevices.getUserMedia(currentConstraints());
    document.getElementById('localVideo').srcObject = localStream;
    document.getElementById('startBtn').disabled = true;

    // Labels may have been blank until this capture; refresh them now.
    // Take the id from the live track, NOT from the dropdown: populateCameras()
    // resets the dropdown to the previously saved camera, so reading it here
    // would persist the old choice instead of the one just opened.
    const activeId = localStream.getVideoTracks()[0].getSettings().deviceId;
    await populateCameras();
    if (activeId) {
      document.getElementById('cameraSelect').value = activeId;
      const devices = await navigator.mediaDevices.enumerateDevices();
      const active = devices.find((d) => d.deviceId === activeId);
      if (active) saveCamera(active);
    }

    if (receiverReady) {
      document.getElementById('streamBtn').disabled = false;
      setStatus('Phone is ready. Click "Start streaming".', 'waiting');
    } else {
      setStatus('Camera open. Waiting for the phone to connect...', 'waiting');
    }
  } catch (e) {
    setStatus(
      `Could not open the camera (${e.name}). If permission was denied, note ` +
      `that this page must be opened as http://localhost:3000 on this machine.`,
      'error');
  }
}
```

- [ ] **Step 4: Wire live camera, resolution, and FPS switching**

Add:

```javascript
// Camera, resolution, and FPS changes all take the same path: capture with the
// new constraints, then replaceTrack. camera.js owns the swap ordering; this
// function owns every UI consequence, including reverting the dropdown.
async function applyCameraChange() {
  if (!localStream) return; // Nothing open yet; the change applies on open.

  const oldTrack = localStream.getVideoTracks()[0];
  const newId = document.getElementById('cameraSelect').value;

  // Snapshot all three selects, not just the camera: a failed resolution or FPS
  // change must not leave a dropdown claiming a value the stream is not using.
  const previous = {
    camera: oldTrack.getSettings().deviceId,
    res: document.getElementById('resSelect').value,
    fps: document.getElementById('fpsSelect').value,
  };

  function revertSelects() {
    if (previous.camera) document.getElementById('cameraSelect').value = previous.camera;
    document.getElementById('resSelect').value = previous.res;
    document.getElementById('fpsSelect').value = previous.fps;
  }

  // Not streaming yet: just reopen locally, no peer connection involved.
  if (!pc) {
    oldTrack.stop();
    try {
      localStream = await navigator.mediaDevices.getUserMedia(currentConstraints());
      document.getElementById('localVideo').srcObject = localStream;
    } catch (e) {
      // The old track is already stopped and cannot be restarted, so the honest
      // outcome is a clear error rather than a silently black preview.
      revertSelects();
      setStatus(`Could not reopen the camera (${e.name}). Click "Open camera" to retry.`,
                'error');
    }
    return;
  }

  const sender = pc.getSenders().find((s) => s.track && s.track.kind === 'video');
  if (!sender) return;

  const result = await switchCamera({
    getMedia: () => navigator.mediaDevices.getUserMedia(currentConstraints()),
    sender,
    oldTrack,
    newId,
  });

  if (result.ok) {
    localStream = new MediaStream([result.track]);
    document.getElementById('localVideo').srcObject = localStream;
    const devices = await navigator.mediaDevices.enumerateDevices();
    const active = devices.find((d) => d.deviceId === newId);
    if (active) saveCamera(active);
    sendCameraInfo();
    setStatus('Streaming (camera switched).', 'connected');
  } else {
    // The old track is still streaming; put every dropdown back so they reflect
    // what the viewer is actually seeing.
    revertSelects();
    setStatus(`Could not switch camera: ${result.error.message}`, 'error');
  }
}

document.getElementById('cameraSelect').addEventListener('change', applyCameraChange);
document.getElementById('resSelect').addEventListener('change', applyCameraChange);
document.getElementById('fpsSelect').addEventListener('change', applyCameraChange);
```

- [ ] **Step 5: Send `camera_info` on connect and `stream_stopped` on stop**

In `pc.onconnectionstatechange`, inside the `connected` branch, after `startStats()`, add:

```javascript
sendCameraInfo();
```

In `stopStream()`, after `stopStats()`, add:

```javascript
ws?.send(JSON.stringify({ type: 'stream_stopped' }));
```

In the `ws.onmessage` handler, add a branch for the server's duplicate-role rejection:

```javascript
} else if (msg.type === 'error') {
  setStatus(msg.message, 'error');
```

- [ ] **Step 6: Verify manually**

```bash
cd teleop_mit/camera_server && npm start
```

Open `http://localhost:3000/sender.html` in Chrome **on this machine**. Check:
- No Chinese text anywhere on the page
- Dropdown initially shows placeholder names; after *Detect cameras* it shows real labels
- Selecting a camera and clicking *Open camera* shows that camera's preview
- Reloading the page restores the previously chosen camera
- With a second camera attached, changing the dropdown before streaming switches the preview

- [ ] **Step 7: Commit**

```bash
git add teleop_mit/camera_server/sender.html
git commit -m "feat: add operator page with live camera picker"
```

---

### Task 5: Port the receiver page

**Files:**
- Create: `teleop_mit/camera_server/receiver.html`
- Read first: `/Users/archer.chen/codes/Target1.1/webrtc-camera/receiver.html`

**Interfaces:**
- Consumes: the server's WS protocol (Task 3); `camera_info` and `stream_stopped` from `sender.html` (Task 4)
- Produces: the page `RobotCameraView` loads (Task 6). Must fill the viewport with no page scroll and no browser video controls.

**Port instructions:** Start from the Target1.1 original, translate all strings to English, then restyle for full-screen phone display (the original is a centered 480px box with `controls` on the video) and add the two new message handlers.

- [ ] **Step 1: Replace the layout and styles**

The video must fill the viewport and the page must not scroll. Replace the original `<style>` and `<body>` with:

```html
<style>
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }
  html, body { height: 100%; overflow: hidden; background: #000; }
  body { font-family: -apple-system, BlinkMacSystemFont, sans-serif; }

  #remoteVideo {
    position: fixed; inset: 0;
    width: 100%; height: 100%;
    object-fit: contain;
    background: #000;
  }

  #overlay {
    position: fixed; top: 0; left: 0; right: 0;
    padding: max(8px, env(safe-area-inset-top)) 12px 8px;
    background: linear-gradient(to bottom, rgba(0,0,0,0.6), transparent);
    color: #fff; font-size: 0.8rem;
    pointer-events: none;
    display: flex; justify-content: space-between; gap: 8px;
  }
  #cameraLabel { font-weight: 600; }
  #resLabel { color: #9cf; }

  #status {
    position: fixed; inset: 0;
    display: flex; align-items: center; justify-content: center;
    text-align: center; padding: 24px;
    color: #ccc; font-size: 0.95rem; line-height: 1.5;
    background: #000;
  }
  #status.hidden { display: none; }
</style>
```

```html
<body>
  <video id="remoteVideo" autoplay playsinline muted></video>
  <div id="overlay">
    <span id="cameraLabel"></span>
    <span id="resLabel"></span>
  </div>
  <div id="status">Connecting to the camera server...</div>
</body>
```

`playsinline` and `muted` are both required for reliable autoplay in a web view. `controls` is deliberately removed — the app supplies its own UI.

The viewport meta tag must also carry `viewport-fit=cover`:

```html
<meta name="viewport" content="width=device-width, initial-scale=1.0, viewport-fit=cover">
```

Without it `env(safe-area-inset-top)` resolves to `0px` and the overlay sits under the notch on every notched iPhone — the inset variables are only populated when the viewport opts into the full display area.

- [ ] **Step 2: Add the new message handlers**

In the `offer` handler, close any previous connection before building a new one, and capture
the connection each callback belongs to so a superseded connection cannot drive the UI or
send stale ICE. A second offer is a normal occurrence — the operator stops and restarts
streaming, or reconnects after a drop:

```javascript
if (pc) { pc.close(); pc = null; }
pc = new RTCPeerConnection(STUN);
const thisPc = pc;
// Every callback checks it still owns the current connection before acting.
thisPc.onconnectionstatechange = () => {
  if (thisPc !== pc) return;
  // ...
};
```

In the `ws.onmessage` handler, add:

```javascript
} else if (msg.type === 'camera_info') {
  // Shown because sessions are sometimes two-person: the phone holder cannot
  // see the operator page, so a mid-task camera switch would otherwise change
  // their view with no explanation.
  document.getElementById('cameraLabel').textContent = msg.label || '';
  document.getElementById('resLabel').textContent =
    msg.width && msg.height ? `${msg.width}x${msg.height}` : '';

} else if (msg.type === 'stream_stopped') {
  showStatus('The operator stopped the stream.');
  document.getElementById('cameraLabel').textContent = '';
  document.getElementById('resLabel').textContent = '';

} else if (msg.type === 'sender_disconnected') {
  showStatus('The operator page disconnected. Waiting for it to return...');
```

- [ ] **Step 3: Replace `setStatus` with show/hide helpers**

The original always shows a status bar; here the status covers the video only when there is nothing to play:

```javascript
function showStatus(text) {
  const el = document.getElementById('status');
  el.textContent = text;
  el.classList.remove('hidden');
}

function hideStatus() {
  document.getElementById('status').classList.add('hidden');
}
```

Call `hideStatus()` in `pc.ontrack` once `srcObject` is set, and `showStatus(...)` on every disconnect, error, and close path. Replace all original `setStatus(...)` calls accordingly.

- [ ] **Step 4: Verify manually in a desktop browser first**

With the server running and `sender.html` streaming from another tab, open `http://localhost:3000/receiver.html`. Check:
- Video fills the window with no page scroll and no video controls
- The camera label and resolution appear top-left/top-right
- Switching cameras in the sender tab updates the label without the video dropping
- Pressing *Stop streaming* shows "The operator stopped the stream."

- [ ] **Step 5: Commit**

```bash
git add teleop_mit/camera_server/receiver.html
git commit -m "feat: add full-screen receiver page with camera label overlay"
```

---

### Task 6: Create `RobotCameraView.swift`

**Files:**
- Create: `ios_app/RobotCameraView.swift`

**Interfaces:**
- Consumes: `receiver.html` served by the camera server (Task 5)
- Produces: `RobotCameraView(host: String, port: Int)` — a SwiftUI `View` that Task 7 places in `ContentView`

- [ ] **Step 1: Write the view**

Create `ios_app/RobotCameraView.swift`:

```swift
import SwiftUI
import WebKit

/// Displays the robot PC camera by hosting the server's receiver page in a
/// WKWebView. WebKit performs the WebRTC handshake and hardware-decodes the
/// video; this wrapper only supplies the URL and surfaces load failures.
///
/// Receiving over plain http:// is fine here: only camera *capture* requires a
/// secure context, and this side never captures.
struct RobotCameraView: View {
    let host: String
    let port: Int

    @State private var loadFailed = false
    @State private var reloadToken = 0

    private var url: URL? {
        URL(string: "http://\(host):\(port)/receiver.html")
    }

    var body: some View {
        ZStack {
            Color.black

            if let url {
                WebView(url: url, reloadToken: reloadToken, loadFailed: $loadFailed)
            } else {
                message("Invalid camera server address: \(host):\(port)")
            }

            if loadFailed {
                VStack(spacing: 16) {
                    Text("Cannot reach the camera server")
                        .font(.headline)
                        .foregroundColor(.white)
                    Text("Check that the server is running on \(host):\(port).")
                        .font(.caption)
                        .foregroundColor(.white.opacity(0.7))
                        .multilineTextAlignment(.center)
                    Button("Retry") {
                        loadFailed = false
                        reloadToken += 1
                    }
                    .padding(.horizontal, 24)
                    .padding(.vertical, 10)
                    .background(Color.blue)
                    .foregroundColor(.white)
                    .cornerRadius(8)
                }
                .padding(32)
                .background(Color.black.opacity(0.85))
            }
        }
    }

    private func message(_ text: String) -> some View {
        Text(text)
            .font(.caption)
            .foregroundColor(.white.opacity(0.7))
            .multilineTextAlignment(.center)
            .padding(32)
    }
}

private struct WebView: UIViewRepresentable {
    let url: URL
    let reloadToken: Int
    @Binding var loadFailed: Bool

    func makeCoordinator() -> Coordinator {
        Coordinator(loadFailed: $loadFailed)
    }

    func makeUIView(context: Context) -> WKWebView {
        let config = WKWebViewConfiguration()
        // Without these two, <video autoplay> silently refuses to start.
        config.allowsInlineMediaPlayback = true
        config.mediaTypesRequiringUserActionForPlayback = []
        // Non-persistent so an edited receiver page is never served from cache.
        config.websiteDataStore = .nonPersistent()

        let webView = WKWebView(frame: .zero, configuration: config)
        webView.navigationDelegate = context.coordinator
        webView.isOpaque = false
        webView.backgroundColor = .black
        webView.scrollView.isScrollEnabled = false
        // Record the URL alongside the initial load so the first updateUIView does
        // not see it as changed and load a second time.
        context.coordinator.lastLoadedURL = url
        webView.load(URLRequest(url: url))
        return webView
    }

    // Reload on either trigger: the user tapped Retry (reloadToken), or the address
    // changed in Settings (url). Without the url check, editing the port would leave
    // the view silently showing the old address with no failure state to retry from.
    func updateUIView(_ webView: WKWebView, context: Context) {
        let tokenChanged = context.coordinator.lastReloadToken != reloadToken
        let urlChanged = context.coordinator.lastLoadedURL != url
        guard tokenChanged || urlChanged else { return }
        context.coordinator.lastReloadToken = reloadToken
        context.coordinator.lastLoadedURL = url
        webView.load(URLRequest(url: url))
    }

    final class Coordinator: NSObject, WKNavigationDelegate {
        @Binding var loadFailed: Bool
        var lastReloadToken = 0
        var lastLoadedURL: URL?

        init(loadFailed: Binding<Bool>) {
            _loadFailed = loadFailed
        }

        func webView(_ webView: WKWebView,
                     didFailProvisionalNavigation navigation: WKNavigation!,
                     withError error: Error) {
            loadFailed = true
        }

        func webView(_ webView: WKWebView,
                     didFail navigation: WKNavigation!,
                     withError error: Error) {
            loadFailed = true
        }

        func webView(_ webView: WKWebView, didFinish navigation: WKNavigation!) {
            loadFailed = false
        }
    }
}
```

- [ ] **Step 2: Commit**

```bash
git add ios_app/RobotCameraView.swift
git commit -m "feat: add WKWebView-based robot camera view"
```

Compilation is verified in Task 7, once the view is actually referenced and added to the Xcode project.

---

### Task 7: Wire the camera view into the app

**Files:**
- Modify: `ios_app/TeleoperationApp.swift` (4 edits)

**Interfaces:**
- Consumes: `RobotCameraView(host:port:)` from Task 6
- Produces: the finished app UI. No new public API.

Use `Edit`, not `Write` — this file has 451 lines of working teleop logic that must not be disturbed. Nothing is deleted in this task.

**Expected intermediate compile failure.** Step 2 calls `ARViewContainer(session:isHidden:)` before step 3 adds the `isHidden` parameter. The file will not compile between those two steps. This is intentional — they are one logical edit split for reviewability. Apply steps 2 and 3 in order and do not restructure to avoid the gap; the build check is step 6.

- [ ] **Step 1: Add the camera settings keys**

In `ARSessionManager`, after line 28 (`static let controlModes = ...`), add:

```swift
    static let cameraPortKey = "camera_port"
    static let defaultCameraPort = 3000
    static let cameraEnabledKey = "camera_enabled"

    var cameraPort: Int {
        get {
            let stored = UserDefaults.standard.integer(forKey: Self.cameraPortKey)
            return stored > 0 ? stored : Self.defaultCameraPort
        }
        set { UserDefaults.standard.set(newValue, forKey: Self.cameraPortKey) }
    }
```

`UserDefaults.integer(forKey:)` returns 0 for a missing key, so the `> 0` check supplies the default. This mirrors the existing `robotIP` computed-property pattern at lines 30-33.

- [ ] **Step 2: Add the camera overlay and toggle to `ContentView`**

Replace the `ContentView` body's `ZStack` contents. The camera view is layered *over* `ARViewContainer` rather than replacing it: tearing down `ARSCNView` risks pausing the shared `ARSession` and killing pose streaming, so the AR view stays mounted and is hidden instead.

```swift
struct ContentView: View {
    @StateObject private var arSessionManager = ARSessionManager()
    @State private var showSettings = false
    @State private var showCamera = UserDefaults.standard.bool(
        forKey: ARSessionManager.cameraEnabledKey)

    var body: some View {
        ZStack {
            ARViewContainer(session: arSessionManager.session, isHidden: showCamera)
                .edgesIgnoringSafeArea(.all)

            // Instantiated only when enabled, so a device that never turns the
            // camera on never opens a web view or retries against a server
            // that was never started.
            if showCamera {
                RobotCameraView(host: arSessionManager.robotIP,
                                port: arSessionManager.cameraPort)
                    .edgesIgnoringSafeArea(.all)
            }

            VStack {
                HStack {
                    ExperimentButton()
                        .padding(.leading)
                    Spacer()
                    Button(action: {
                        showCamera.toggle()
                        UserDefaults.standard.set(
                            showCamera, forKey: ARSessionManager.cameraEnabledKey)
                    }) {
                        Image(systemName: showCamera
                              ? "video.fill" : "video.slash.fill")
                            .font(.title2)
                            // Full padding, matching the gear button: vertical-only
                            // leaves a ~22pt horizontal hit target, under the 44pt
                            // guideline, and two adjacent buttons with different hit
                            // areas invite mis-taps during teleoperation.
                            .padding()
                            .foregroundColor(showCamera ? .green : .white)
                    }
                    Button(action: { showSettings = true }) {
                        Image(systemName: "gearshape.fill")
                            .font(.title2)
                            .padding()
                            .foregroundColor(.white)
                    }
                }
                ControlButtons()
                    .padding(.top, 48)
                Spacer()
                StartTeleopButton()
                    .padding(.bottom, 384)
            }
        }
        .environmentObject(arSessionManager)
        .sheet(isPresented: $showSettings) {
            SettingsSheet()
                .environmentObject(arSessionManager)
        }
    }
}
```

- [ ] **Step 3: Teach `ARViewContainer` to hide itself**

Replace `ARViewContainer` (lines 306-316) with:

```swift
struct ARViewContainer: UIViewRepresentable {
    let session: ARSession
    var isHidden: Bool = false

    func makeUIView(context: Context) -> ARSCNView {
        let view = ARSCNView()
        view.session = session
        return view
    }

    // Hidden rather than removed: the ARSession must keep running so pose
    // packets continue, but a covered view should not waste GPU drawing frames
    // nobody sees.
    func updateUIView(_ uiView: ARSCNView, context: Context) {
        uiView.isHidden = isHidden
    }
}
```

- [ ] **Step 4: Add the Camera Server settings section**

In `SettingsSheet`, add a `@State` property after `controlModeInput` (line 204):

```swift
    @State private var cameraPortInput: String = ""
```

Insert a new `Section` immediately before the existing `Section(header: Text("Permissions"))` at line 238:

```swift
                Section(header: Text("Camera Server")) {
                    HStack {
                        Text("Host")
                        Spacer()
                        Text(arSessionManager.robotIP)
                            .foregroundColor(.secondary)
                    }
                    TextField("Port, e.g. 3000", text: $cameraPortInput)
                        .keyboardType(.numberPad)
                    Text("The camera server runs on the robot PC at the same IP address as the robot.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
```

In `.onAppear` (line 264), add:

```swift
            cameraPortInput = String(arSessionManager.cameraPort)
```

In the `Save` button action, before `dismiss()`:

```swift
                    if let port = Int(cameraPortInput.trimmingCharacters(in: .whitespaces)),
                       port > 0, port < 65536 {
                        arSessionManager.cameraPort = port
                    }
```

- [ ] **Step 5: Add both files to Xcode and set the ATS exception**

This cannot be scripted — the `.xcodeproj` is not version-controlled.

1. In Xcode, drag `RobotCameraView.swift` into the project (check *Copy items if needed* is unticked; the file lives in the repo).
2. Select the project → target → *Info* tab. Add:
   - `App Transport Security Settings` (`NSAppTransportSecurity`), a Dictionary
   - Inside it, `Allow Local Networking` (`NSAllowsLocalNetworking`) = `YES`

Without step 2, the web view is blocked from loading plain HTTP on the LAN. The existing UDP pose socket is unaffected either way — ATS governs `URLSession` and WebKit, not BSD sockets.

- [ ] **Step 6: Build and verify the regression cases**

Build and run on the device. Verify in this order — the first two are the regressions that matter most:

1. **Camera off (default on a fresh install):** the screen looks exactly as before, and teleop works. Run `python3 teleop_mit/scripts/packet_diag.py` on the robot PC and confirm the pose stream is unchanged.
2. **Toggle the camera on and off during active teleop:** pose tracking is uninterrupted; `packet_diag.py` shows no new gaps attributable to the toggle.
3. With the server running and streaming, tapping the camera button shows the robot camera full-screen with the teleop buttons still on top.
4. With the server stopped, tapping the camera button shows the "Cannot reach the camera server" overlay with a working *Retry*.
5. Changing the port in Settings to a wrong value and back shows the failure and then recovery.

- [ ] **Step 7: Commit**

```bash
git add ios_app/TeleoperationApp.swift
git commit -m "feat: add robot camera view toggle and camera server settings"
```

---

### Task 8: Document setup and run the full verification pass

**Files:**
- Modify: `README.md`

**Interfaces:**
- Consumes: everything above
- Produces: no code

- [ ] **Step 1: Add the camera streaming section**

In `README.md`, insert a new section between *Rebuilding After Code Changes* and *Notes*:

```markdown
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
```

- [ ] **Step 2: Note the port in the existing Notes section**

Append to the bullet list at the end of `README.md`:

```markdown
- Camera server (optional) listens on TCP port `3000`
```

- [ ] **Step 3: Run the full verification pass**

Unit tests:

```bash
cd teleop_mit/camera_server && npm test
```

Expected: PASS — 3 tests.

Confirm no Chinese characters survived the port:

```bash
grep -rn "[一-龥]" teleop_mit/camera_server/ --exclude-dir=node_modules || echo "Clean: no Chinese text"
```

Expected: `Clean: no Chinese text`.

Confirm no Python file was touched across the whole feature branch:

```bash
git diff --name-only $(git merge-base master HEAD) HEAD | grep '\.py$' \
  && echo "FAIL: Python files modified" \
  || echo "Clean: no Python changes"
```

Expected: `Clean: no Python changes`. Using `merge-base` rather than a fixed
`HEAD~N` so the range stays correct however many commits the branch ends up with.

Confirm colcon still builds:

```bash
cd ~/ros2_ws && colcon build --packages-select teleop_mit && source install/setup.bash
```

Expected: success, and `camera_server/` does not appear in the build output.

- [ ] **Step 4: Run the hardware verification checklist**

With two cameras attached to the robot PC:

1. Both cameras appear with real names after *Detect cameras*
2. Stream camera A, switch to B mid-stream: the phone keeps playing without reconnecting and the overlay label updates
3. Unplug the active camera mid-stream: the list refreshes and a warning appears
4. Kill the server mid-stream: the app shows the retry overlay; restart it and *Retry* recovers the stream
5. Press *Stop streaming*: the phone shows "The operator stopped the stream." rather than a frozen frame
6. **Regression:** teleop with the camera server never started behaves identically to before this feature
7. **Regression:** toggling the camera view during active teleop does not interrupt pose tracking
8. **Contention:** run `packet_diag.py` while streaming 1080p60, then 480p30, and compare pose packet gaps

Record the results of 8 — it quantifies the one risk this design cannot remove, and it is the evidence for whether a resolution cap is needed.

- [ ] **Step 5: Commit**

```bash
git add README.md
git commit -m "docs: document camera streaming setup and usage"
```

---

## Self-Review Results

**Spec coverage** — every section maps to a task:

| Spec section | Task |
|---|---|
§2 C1 (WebRTC in web view over http) | 6 (no HTTPS anywhere) |
§2 C2 (`localhost` required for capture) | 3 (banner), 4 (error text), 8 (README warning) |
§2 C3 (blank labels before permission) | 4 step 2 (`detectCameras`), 2 (`pickCamera` empty-label guard) |
§2 C4 (`replaceTrack` can reject) | 1 (tests), 2 (`switchCamera`), 4 step 4 (revert) |
§2 C5 (ATS scope) | 7 step 5 |
§3 D1 Node server + browser sender | 3, 4 |
§3 D2 PC-side live camera switching | 4 steps 1-4 |
§3 D3 WKWebView receiver | 5, 6 |
§3 D4 full-screen over AR controls | 7 steps 2-3 |
§3 D5 separate process | 1 (`COLCON_IGNORE`), 8 (README) |
§3 D6 reuse `robotIP`, editable port | 7 steps 1, 4 |
§3 D7 English throughout | 3, 4, 5; verified in 8 step 3 |
§4 isolation from control path | 7 step 6 cases 1-2, 8 step 3 |
§5 enumeration sequence | 4 step 2 |
§5 switching sequence | 2, 4 step 4 |
§6 protocol + 2 new types | 3 (relay), 4 step 5 (send), 5 step 2 (receive) |
§6 duplicate-role rejection | 3 steps 1, 3 |
§7 all file changes | 1-8 |
§8 error handling (8 rows) | 3 (dup sender), 4 (permission, unplug, reject), 5 (stopped, disconnect), 6 (unreachable, wrong port) |
§9 unit + manual tests | 1, 2, 8 step 4 |
§11 wifi contention risk | 8 step 4 case 8 |

**Placeholder scan:** one issue found and fixed inline — Task 4 step 1 had a corrupted CSS declaration and an unused `#cameraNote` rule, both now removed. No TBDs, no "add error handling", no "similar to Task N".

**Type consistency:** `switchCamera`'s signature `{getMedia, sender, oldTrack, newId}` and return `{ok, track|error}` are identical in Task 1's test, Task 2's implementation, and Task 4's call site. `pickCamera(devices, saved)` matches between Task 2 and Task 4. `RobotCameraView(host:port:)` matches between Tasks 6 and 7. `ARViewContainer(session:isHidden:)` gains its parameter in Task 7 step 3 and is used in step 2 of the same task — since step 2 lands first when read in order, the file will not compile between those two steps. That is intentional: they are one edit split for reviewability, and Task 7's build check is step 6.

**Deviation from spec §7 noted:** the spec estimates `camera.test.js` at ~50 lines covering two branches. The plan writes three tests (~75 lines), adding a `getUserMedia`-failure case — an unplugged or busy camera is a real scenario, and the assertion that `replaceTrack` is never reached costs two lines. Still `switchCamera`-only; `pickCamera` remains untested as specified.
