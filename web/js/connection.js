// The connection to the server, independent of what is behind it.
//
// Backend (real one below, fake one in demo.js):
//   openSocket()           WebSocket or a look-alike
//   postStop(signal)       POST /api/stop -> Response-like {ok}
//   listSnapshots()        [{name, bytes, unix_ms}]
//   createVideo(camera, {onFrame, onEnd})  {node, close()}: a live picture element
//                          onFrame(note): one was shown, note as in docs/api.md or null;
//                          onEnd(reason): it stopped
//   snapshotImage(name)    element showing a saved image
//   snapshotLink(name)     <a> that downloads it
//
// Link events: "state" (new state or phase change), "log" (detail = entries).
// phase: connecting (nothing received yet) / live / lost.

import { openMjpeg } from './mjpeg.js';

const STALE_MS = 1000;       // state comes every 50 ms; older than this is not live
const DEAD_MS = 4000;        // give up on a silent socket and open a new one
const PING_MS = 500;
const REPLY_TIMEOUT_MS = 4000;

export class Link extends EventTarget {
  constructor(backend) {
    super();
    this.backend = backend;
    this.phase = 'connecting';
    this.state = null;
    this.client = 0;
    this.service = '';
    this.version = '';
    this.lastStateAt = 0;
    this.socket = null;
    this.pending = new Map();
    this.nextId = 1;
    this.retryMs = 500;
    this.retryTimer = 0;
    this.ping = { id: 0, at: 0 };
    this.rtt = 20;             // message there and answer back, ms, smoothed
    this.clock = [];           // page time minus server time, ms, of the last states
  }

  get live() { return this.phase === 'live'; }

  start() {
    this.#open();
    setInterval(() => {
      this.ping = { id: this.nextId++, at: performance.now() };
      this.send({ type: 'ping', id: this.ping.id });
    }, PING_MS);
    setInterval(() => this.#check(), 200);
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) return;
      // Timers were throttled: give the socket a moment before judging it.
      this.lastHeard = performance.now();
      if (!this.socket) this.#open();
    });
    window.addEventListener('online', () => { if (!this.socket) this.#open(); });
  }

  isOpen() { return this.socket !== null && this.socket.readyState === 1; }

  // False if it could not be handed to the socket. With the time, so that the
  // server can tell what was held up on the way and is out of date.
  send(message) {
    if (!this.isOpen()) return false;
    try { this.socket.send(JSON.stringify({ ...message, t: Math.round(performance.now()) })); return true; } catch { return false; }
  }

  // How long ago something happened that the server gives as `t`, ms. The state
  // that came fastest tells how the clocks differ.
  ageOf(t) { return this.clock.length ? performance.now() - t - Math.min(...this.clock) + this.rtt / 2 : null; }

  // Data waiting because the network is stuck.
  congested() { return this.isOpen() && this.socket.bufferedAmount > 1500; }

  request(message) {
    return new Promise((resolve) => {
      const id = this.nextId++;
      if (!this.send({ ...message, id })) {
        resolve({ ok: false, error: 'not connected' });
        return;
      }
      const timer = setTimeout(() => this.#settle(id, { ok: false, error: 'no answer from the turret' }),
        REPLY_TIMEOUT_MS);
      this.pending.set(id, { resolve, timer });
    });
  }

  #settle(id, result) {
    const p = this.pending.get(id);
    if (!p) return;
    clearTimeout(p.timer);
    this.pending.delete(id);
    p.resolve(result);
  }

  #open() {
    clearTimeout(this.retryTimer);
    let socket;
    try { socket = this.backend.openSocket(); } catch { this.#retry(); return; }
    this.socket = socket;
    this.lastHeard = performance.now();
    socket.onmessage = (e) => {
      if (socket !== this.socket) return;
      let m;
      try { m = JSON.parse(e.data); } catch { return; }
      this.#receive(m);
    };
    socket.onclose = () => { if (socket === this.socket) this.#drop(); };
  }

  #drop() {
    const old = this.socket;
    this.socket = null;
    if (old) {
      old.onmessage = old.onclose = null;
      try { old.close(); } catch { /* already closed */ }
    }
    for (const id of [...this.pending.keys()]) this.#settle(id, { ok: false, error: 'connection lost' });
    this.clock = [];           // the server may have been restarted
    if (this.state) this.#setPhase('lost');
    this.#retry();
  }

  #retry() {
    clearTimeout(this.retryTimer);
    this.retryTimer = setTimeout(() => this.#open(), this.retryMs);
    this.retryMs = Math.min(this.retryMs * 1.6, 4000);
  }

  #check() {
    if (document.hidden || !this.socket) return;
    const quiet = performance.now() - this.lastHeard;
    if (quiet > DEAD_MS) this.#drop();
    else if (this.live && performance.now() - this.lastStateAt > STALE_MS) this.#setPhase('lost');
  }

  #receive(m) {
    this.lastHeard = performance.now();
    if (m.type === 'state') {
      this.state = m;
      this.lastStateAt = performance.now();
      if (m.t) { this.clock.push(this.lastStateAt - m.t); if (this.clock.length > 100) this.clock.shift(); }
      this.retryMs = 500;
      this.phase = 'live';
      this.#changed();
    } else if (m.type === 'result') {
      if (m.id === this.ping.id) this.rtt += 0.3 * (Math.min(500, performance.now() - this.ping.at) - this.rtt);
      this.#settle(m.id, m);
    } else if (m.type === 'log') {
      this.dispatchEvent(new CustomEvent('log', { detail: m.entries || [] }));
    } else if (m.type === 'hello') {
      this.client = m.client;
      this.service = m.service || '';
      this.version = m.version || '';
    }
  }

  #setPhase(phase) {
    if (this.phase === phase) return;
    this.phase = phase;
    this.#changed();
  }

  #changed() { this.dispatchEvent(new Event('state')); }
}

export const realBackend = {
  openSocket() {
    const scheme = location.protocol === 'https:' ? 'wss' : 'ws';
    return new WebSocket(`${scheme}://${location.host}/ws`);
  },
  postStop(signal) { return fetch('/api/stop', { method: 'POST', signal, keepalive: true, cache: 'no-store' }); },
  async listSnapshots() {
    const r = await fetch('/api/snapshots', { cache: 'no-store' });
    if (!r.ok) throw new Error(`server answered ${r.status}`);
    return r.json();
  },
  createVideo: openMjpeg,
  snapshotImage(name) {
    const node = document.createElement('img');
    node.alt = name;
    node.src = `/snapshots/${encodeURIComponent(name)}`;
    return node;
  },
  snapshotLink(name) {
    const a = document.createElement('a');
    a.href = `/snapshots/${encodeURIComponent(name)}`;
    a.download = name;
    return a;
  },
};
