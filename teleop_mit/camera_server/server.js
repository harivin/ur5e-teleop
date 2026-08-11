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

// ── Network helpers ───────────────────────────────────────────────────────────
// Returns all non-loopback IPv4 addresses. Used by both the startup banner and
// the /status response so the two cannot drift apart.
function lanAddresses() {
  const nets = networkInterfaces();
  const result = [];
  for (const name of Object.keys(nets)) {
    for (const net of nets[name]) {
      if (net.family === 'IPv4' && !net.internal) {
        result.push({ name, address: net.address });
      }
    }
  }
  return result;
}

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
    res.end(JSON.stringify({
      status: 'ok',
      version: '1.0-ur5e',
      addresses: lanAddresses(),
      port: PORT,
    }));
    return;
  }

  // Strip any query string, then resolve inside this directory only.
  const requested = (req.url === '/' ? '/sender.html' : req.url).split('?')[0];
  const filePath = path.join(__dirname, requested);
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
          // Close the rejected socket so its ws.onclose reconnect path fires
          // automatically. Without this the page sits idle forever — it only
          // sends register from ws.onopen, which never fires again on an open
          // socket, so even after the first sender leaves this page can never
          // register without a manual reload.
          setTimeout(() => ws.close(), 100);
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
      safeSend(sender, { type: 'receiver_disconnected' });
    }
  });

  ws.on('error', (err) => console.error('[server] WebSocket error:', err.message));
});

// ── Startup ──────────────────────────────────────────────────────────────────
httpServer.listen(PORT, '0.0.0.0', () => {
  const localIPs = lanAddresses();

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
