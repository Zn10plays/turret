// Built-in stand-in for the server: the messages of docs/api.md on simulated
// hardware, behind the same backend interface as the real thing.
//   ?demo            two cameras, safe
//   ?demo=confirm | nocam | onecam | twocam | armed | fault | unavailable | loan | other

const TICK_MS = 25;
const JOG_TIMEOUT_MS = 300;
const CLIENT_TIMEOUT_MS = 2000;
const SENSOR = { w: 2048, h: 1088 };
const ME = 7;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

function stick(v, gain, scale) {
  const m = Math.abs(v);
  if (m <= 0.08) return 0;
  const x = (m - 0.08) / 0.92;
  return Math.sign(v) * (0.5 * x + 0.5 * x ** 3) * gain * scale;
}

class Axis {
  constructor(start, gain, accel, goSpeed) {
    Object.assign(this, { pos: start, vel: 0, target: start, mode: 'hold', cmd: 0, gain, accel, goSpeed, min: -0.5, max: 0.5 });
  }
  step(dt, armed, jogVel) {
    if (!armed) { this.vel *= 0.8; this.cmd = 0; this.mode = 'hold'; this.target = this.pos; return; }
    let want = 0;
    if (jogVel) { this.mode = 'vel'; want = jogVel; }
    else if (this.mode === 'goto') {
      const d = this.target - this.pos;
      if (Math.abs(d) < 0.001) { this.mode = 'hold'; } else want = clamp(d * 4, -this.goSpeed, this.goSpeed);
    } else if (this.mode === 'vel' && Math.abs(this.vel) < 0.02) { this.mode = 'hold'; this.target = this.pos; }
    const room = want > 0 ? this.max - 0.01 - this.pos : this.pos - this.min - 0.01;
    const cap = Math.sqrt(2 * 0.8 * this.accel * Math.max(0, room));
    want = clamp(want, -cap, cap);
    this.cmd = want;
    this.vel += clamp(want - this.vel, -this.accel * dt, this.accel * dt);
    if (this.mode === 'hold') this.vel = 0;
    this.pos = clamp(this.pos + this.vel * dt, this.min, this.max);
    if (this.mode === 'vel') this.target = this.pos;
  }
  status(online, armed) {
    const n = () => (Math.random() - 0.5);
    return { online, position: this.pos + n() * 0.0002, velocity: this.vel, torque: armed ? 0.04 + this.vel * 0.3 + n() * 0.02 : 0,
      temperature: armed ? 36 : 31, voltage: 24.1 + n() * 0.1, command_velocity: this.cmd, target: this.target,
      min: this.min, max: this.max, control: this.mode, motor_mode: armed ? 10 : 0, motor_fault: 0 };
  }
}

class DemoCamera {
  constructor(name, present) {
    Object.assign(this, { name, present, roi: { width: 640, height: 480, x: 704, y: 304 }, exposure: 2000, gain: 0, auto: false, limit: 0, frames: 0, dropped: 0 });
  }
  maxFps() { return Math.min(1e6 / this.exposure, 1 / (this.roi.height * 5.4e-6 + 5e-5)); }
  fps() { return this.limit > 0 ? Math.min(this.limit, this.maxFps()) : this.maxFps(); }
  set(s) {
    const r = this.roi;
    if (s.width !== undefined) r.width = s.width ? clamp(s.width, 32, SENSOR.w) : SENSOR.w;
    if (s.height !== undefined) r.height = s.height ? clamp(s.height, 32, SENSOR.h) : SENSOR.h;
    if (s.offset_x !== undefined) r.x = s.offset_x < 0 ? (SENSOR.w - r.width) / 2 : s.offset_x;
    if (s.offset_y !== undefined) r.y = s.offset_y < 0 ? (SENSOR.h - r.height) / 2 : s.offset_y;
    r.x = clamp(Math.round(r.x / 2) * 2, 0, SENSOR.w - r.width);
    r.y = clamp(Math.round(r.y / 2) * 2, 0, SENSOR.h - r.height);
    if (s.exposure_us !== undefined) this.exposure = clamp(s.exposure_us, 28, 1e6);
    if (s.gain_db !== undefined) this.gain = clamp(s.gain_db, 0, 18);
    if (s.auto_exposure !== undefined) this.auto = s.auto_exposure;
    if (s.frame_rate_hz !== undefined) this.limit = Math.max(0, s.frame_rate_hz);
  }
  status(on) {
    const here = this.present;
    return { name: this.name, state: !here ? 'absent' : on ? 'streaming' : 'idle', error: '', model: here ? 'acA2000-165um' : '',
      serial: here ? (this.name === 'right' ? '21720592' : '21720593') : '', sensor_width: here ? SENSOR.w : 0, sensor_height: here ? SENSOR.h : 0,
      roi: here ? { ...this.roi } : { width: 0, height: 0, x: 0, y: 0 }, exposure_us: this.exposure, gain_db: this.gain,
      auto_exposure: this.auto, fps: here && on ? this.fps() - Math.random() * 0.4 : 0, max_fps: here ? this.maxFps() : 0,
      frame_rate_limit: this.limit, frames: Math.round(this.frames), dropped: this.dropped };
  }
}

export class DemoBackend {
  constructor(scenario) {
    this.scenario = scenario || 'twocam';
    const sc = this.scenario;
    this.received = [];                 // every message, for tests
    this.stops = 0;                     // POST /api/stop calls
    this.online = true;                 // false = network gone
    this.answersDisarm = true;          // false = WebSocket disarm is lost
    this.state = { fault: 'fault', unavailable: 'unavailable', loan: 'on_loan', armed: 'armed', other: 'armed' }[sc] || 'safe';
    this.fault = sc === 'fault' ? 'pitch: position 0.534 rev is past the limit 0.500' : sc === 'unavailable' ? 'yaw motor (id 2) not answering on CAN bus 1' : '';
    this.confirm = sc === 'confirm' ? 'Yaw was at 57.2° when last seen and reads 12.2° now' : '';
    this.source = { armed: 'web', other: 'web' }[sc] || 'none';
    this.holder = { armed: ME, other: 3 }[sc] || 0;
    this.yaw = new Axis(0.034, 1.0, 4, 0.5);
    this.pitch = new Axis(-0.021, 0.35, 1.5, 0.2);
    this.jog = { yaw: 0, pitch: 0, at: -1e9, fine: false };
    this.seenAt = performance.now();
    this.neutral = true;
    this.streaming = true;
    this.preset = 'fast';
    this.presets = { full: { width: 0, height: 0, offset_x: -1, offset_y: -1, exposure_us: 2000 }, fast: { width: 640, height: 480, offset_x: -1, offset_y: -1, exposure_us: 2000 } };
    this.cameras = [new DemoCamera('left', sc !== 'nocam' && sc !== 'onecam'), new DemoCamera('right', sc !== 'nocam')];
    this.network = { available: true, mode: 'wifi', ssid: 'Observatory', signal: 71 };
    this.snapshots = [0, 1].map((i) => ({ name: `20261220-21${40 + i}12-250_right_f${8120 + i * 977}.png`, bytes: 281000 + i * 9000, unix_ms: Date.now() - (i + 1) * 864e5 }));
    if (sc === 'nocam') this.snapshots = [];
    this.last = this.snapshots[0]?.name || '';
    this.logs = [];
    this.log('info', 'turretd', 'demo started, nothing here is real');
    if (this.fault) this.log('error', 'gimbal', this.fault);
    if (sc === 'loan') this.log('warn', 'loan', 'motors lent to balance_test');
    this.log('info', 'camera', `${this.cameras.filter((c) => c.present).length} camera(s) found`);
    this.lastTick = performance.now();
    setInterval(() => this.#tick(), TICK_MS);
    setInterval(() => this.#publish(), 100);
    setInterval(() => this.log(Math.random() < 0.8 ? 'info' : 'warn', 'gimbal', `loop ok, worst cycle ${(1 + Math.random()).toFixed(1)} ms`), 9000);
  }

  // --- backend interface
  openSocket() {
    const socket = { readyState: 0, bufferedAmount: 0, onmessage: null, onclose: null,
      send: (text) => { if (this.online) this.#receive(JSON.parse(text)); },
      close: () => { socket.readyState = 3; if (this.socket === socket) { this.socket = null; if (this.holder === ME) this.#abandoned(); } } };
    setTimeout(() => {
      if (!this.online) { socket.readyState = 3; socket.onclose?.(); return; }
      socket.readyState = 1;
      this.socket = socket;
      this.seenAt = performance.now();
      this.#emit({ type: 'hello', client: ME, service: 'turret', version: 'demo' });
      this.#emit({ type: 'log', entries: this.logs.slice(-200) });
    }, 60);
    return socket;
  }
  async postStop() {
    this.stops += 1;
    if (!this.online) throw new Error('offline');
    this.#disarm();
    return { ok: true };
  }
  async listSnapshots() { return this.snapshots.map((s) => ({ ...s })); }
  createVideo(name, { onFrame }) {
    const node = document.createElement('canvas');
    node.setAttribute('role', 'img');
    node.setAttribute('aria-label', `Simulated view, ${name} camera`);
    const cam = this.cameras.find((c) => c.name === name);
    const draw = () => { if (cam.present && this.streaming && this.online) { this.#paint(node, cam); onFrame(); } };
    setTimeout(draw);
    const timer = setInterval(draw, 100);
    return { node, close() { clearInterval(timer); node.remove(); } };
  }
  snapshotImage(name) {
    const node = document.createElement('canvas');
    this.#paint(node, this.cameras[name.includes('left') ? 0 : 1]);
    return node;
  }
  snapshotLink(name) {
    const a = document.createElement('a');
    a.href = '#';
    a.addEventListener('click', (e) => {
      e.preventDefault();
      this.snapshotImage(name).toBlob((blob) => {
        const url = URL.createObjectURL(blob);
        const save = document.createElement('a');
        save.href = url;
        save.download = name;
        save.click();
        setTimeout(() => URL.revokeObjectURL(url), 5000);
      });
    });
    return a;
  }

  // --- for tests and for trying things in the console
  drop(ms = 5000) {
    this.online = false;
    const s = this.socket;
    this.socket = null;
    if (this.holder === ME) this.#abandoned();
    if (s) { s.readyState = 3; s.onclose?.(); }
    setTimeout(() => { this.online = true; }, ms);
  }
  freeze(ms = 5000) { this.online = false; setTimeout(() => { this.online = true; }, ms); }
  takeover(client = 3) { this.holder = client; }
  drivePs4(on = true) { this.ps4 = on; if (on) this.source = 'ps4'; this.ps4At = performance.now(); }

  // --- server
  log(level, module, text) {
    const entry = { seq: (this.logs.at(-1)?.seq || 0) + 1, unix_ms: Date.now(), level, module, text };
    this.logs.push(entry);
    if (this.logs.length > 200) this.logs.shift();
    this.#emit({ type: 'log', entries: [entry] });
  }
  #emit(m) { const s = this.socket; if (s && this.online && s.readyState === 1) s.onmessage?.({ data: JSON.stringify(m) }); }
  #ps4Busy() { return Boolean(this.ps4) || performance.now() - (this.ps4At || -1e9) < 500; }
  // The browser in control is gone: brake, hold, disarm after 5 s.
  #abandoned() { this.holder = 0; this.goneAt = performance.now(); if (this.source === 'web') this.source = 'none'; }
  #disarm() {
    if (this.state === 'armed' || this.state === 'fault') { this.log('info', 'gimbal', this.state === 'fault' ? 'fault cleared' : 'disarmed'); this.state = 'safe'; }
    if (this.state === 'safe') this.fault = '';
    this.source = this.ps4 ? 'ps4' : 'none';
  }
  #receive(m) {
    this.received.push({ at: performance.now(), ...m });
    if (this.received.length > 5000) this.received.shift();
    this.seenAt = performance.now();
    const error = this.#handle(m);
    if (m.id !== undefined) setTimeout(() => this.#emit({ type: 'result', id: m.id, ok: !error, error: error || '' }), 15);
  }
  #handle(m) {
    const mine = this.holder === ME;
    const needArmed = () => (!mine ? 'you do not have control' : this.state !== 'armed' ? 'not armed' : null);
    switch (m.type) {
      case 'ping': return null;
      case 'disarm': if (this.answersDisarm) this.#disarm(); return null;
      case 'acquire':
        if (this.holder && !mine && !m.force) return 'another browser has control';
        if (!mine) this.neutral = false;
        this.holder = ME;
        return null;
      case 'release': if (mine) this.#abandoned(); return null;
      case 'jog':
        if (!mine) return 'you do not have control';
        this.jogSeen = performance.now();
        if (this.#ps4Busy()) { this.neutral = false; return null; }
        // Neutral gate: must be seen at rest before it counts.
        if (!this.neutral) { if (!m.yaw && !m.pitch) this.neutral = true; return null; }
        this.jog = { yaw: m.yaw, pitch: m.pitch, fine: m.fine, at: performance.now() };
        if (this.state === 'armed' && (m.yaw || m.pitch)) { this.source = 'web'; this.ps4 = false; }
        return null;
      case 'arm':
        if (!mine) return 'you do not have control';
        if (this.state === 'unavailable' || this.state === 'on_loan') return 'motors are not available';
        if (this.confirm) { this.fault = 'arm refused: check and confirm the position first'; return null; }
        if (this.#ps4Busy()) { this.fault = 'arm refused: the PS4 controller is in use'; return null; }
        this.state = 'armed';
        this.neutral = false;
        this.fault = '';
        this.source = 'web';
        this.log('info', 'gimbal', 'armed by web');
        return null;
      case 'confirm_position':
        if (!mine) return 'you do not have control';
        this.confirm = '';
        this.fault = '';
        this.log('info', 'motion', 'position confirmed');
        return null;
      case 'home': case 'goto': {
        const e = needArmed();
        if (e) return e;
        if (this.#ps4Busy()) { this.fault = `${m.type} refused: the PS4 controller is in use`; return null; }
        for (const a of ['yaw', 'pitch']) { this[a].mode = 'goto'; this[a].target = m.type === 'home' ? 0 : clamp(m[a], this[a].min, this[a].max); }
        this.source = 'web';
        return null;
      }
      case 'stream': this.streaming = Boolean(m.on); return null;
      case 'camera': {
        const cams = this.cameras.filter((c) => c.present && (!m.camera || c.name === m.camera));
        if (!cams.length) return 'no such camera';
        for (const c of cams) c.set(m.settings);
        const { width, height } = m.settings;
        if (width !== undefined || height !== undefined) for (const c of this.cameras) if (c.present) c.set({ width, height });
        this.preset = '';
        return null;
      }
      case 'preset':
        if (!Object.hasOwn(this.presets, m.name)) return 'no such preset';
        for (const c of this.cameras) c.set(this.presets[m.name]);
        this.preset = m.name;
        return null;
      case 'preset_save': {
        if (m.name === 'full' || m.name === 'fast') return 'presets from the configuration cannot be replaced';
        const c = this.cameras.find((x) => x.present);
        if (!c) return 'no camera';
        this.presets[m.name] = { width: c.roi.width, height: c.roi.height, offset_x: c.roi.x, offset_y: c.roi.y, exposure_us: c.exposure, gain_db: c.gain };
        this.preset = m.name;
        return null;
      }
      case 'preset_delete':
        if (m.name === 'full' || m.name === 'fast') return 'presets from the configuration cannot be deleted';
        delete this.presets[m.name];
        if (this.preset === m.name) this.preset = '';
        return null;
      case 'snapshot': {
        const cams = this.cameras.filter((c) => c.present);
        if (!cams.length || !this.streaming) return 'no camera is running';
        const d = new Date();
        const two = (n) => String(n).padStart(2, '0');
        const stamp = `${d.getFullYear()}${two(d.getMonth() + 1)}${two(d.getDate())}-${two(d.getHours())}${two(d.getMinutes())}${two(d.getSeconds())}-${String(d.getMilliseconds()).padStart(3, '0')}`;
        for (const c of cams) this.snapshots.unshift({ name: `${stamp}_${c.name}_f${Math.round(c.frames)}.png`, bytes: c.roi.width * c.roi.height * 0.8, unix_ms: d.getTime() });
        this.last = this.snapshots[0].name;
        this.log('info', 'snapshot', `saved ${this.last}`);
        return null;
      }
      case 'hotspot':
        this.network = m.on ? { available: true, mode: 'hotspot', ssid: 'turret', signal: 0 } : { available: true, mode: 'wifi', ssid: 'Observatory', signal: 71 };
        setTimeout(() => this.drop(4000), 300);
        return null;
      default: return 'unknown message';
    }
  }
  #tick() {
    const now = performance.now();
    const dt = Math.min(0.1, (now - this.lastTick) / 1000);
    this.lastTick = now;
    if (this.holder === ME && now - this.seenAt > CLIENT_TIMEOUT_MS) this.#abandoned();
    if (this.holder || this.ps4) this.goneAt = 0;
    // No input for a moment reads as zero, which opens the neutral gate.
    if (now - this.jog.at > JOG_TIMEOUT_MS && now - (this.jogSeen || 0) > JOG_TIMEOUT_MS && !this.#ps4Busy()) this.neutral = true;
    if (this.goneAt && this.state === 'armed' && now - this.goneAt > 5000) {
      this.#disarm();
      this.fault = 'was disarmed: the browser in control is gone';
      this.log('warn', 'gimbal', this.fault);
    }
    const armed = this.state === 'armed';
    let jy = 0;
    let jp = 0;
    if (this.scenario === 'other' && this.holder === 3) { jy = Math.sin(now / 2500) * 0.08; jp = Math.cos(now / 3100) * 0.03; }
    else if (this.ps4) { jy = Math.sin(now / 1500) * 0.1; }
    else if (this.holder === ME && now - this.jog.at < JOG_TIMEOUT_MS) {
      const scale = this.jog.fine ? 0.2 : 1;
      jy = stick(this.jog.yaw, this.yaw.gain, scale);
      jp = stick(this.jog.pitch, this.pitch.gain, scale);
    }
    this.yaw.step(dt, armed, jy);
    this.pitch.step(dt, armed, jp);
    if (this.streaming) for (const c of this.cameras) if (c.present) c.frames += c.fps() * dt;
  }
  #publish() {
    const there = this.state !== 'unavailable' && this.state !== 'on_loan';
    const armed = this.state === 'armed';
    const count = this.cameras.filter((c) => c.present).length;
    const stereo = count === 2;
    this.#emit({ type: 'state',
      motion: { state: this.state, fault: this.fault, loaned_to: this.state === 'on_loan' ? 'balance_test' : '', confirm_position: this.confirm, simulated: true, source: this.source,
        loop_hz: there ? 199.6 + Math.random() * 0.6 : 0, loop_worst_ms: there ? 1.1 + Math.random() * 0.4 : 0, overruns: 0,
        yaw: this.yaw.status(there, armed), pitch: this.pitch.status(there, armed) },
      ps4: { enabled: true, connected: Boolean(this.ps4), device: this.ps4 ? 'Wireless Controller' : '' },
      vision: { enabled: true, simulated: true, streaming: this.streaming, loaned_to: '', mode: ['none', 'mono', 'stereo'][count],
        sync: stereo ? 'not-synced' : 'none', pair_hz: stereo && this.streaming ? this.cameras[0].fps() : 0, skew_ms: stereo ? 1.4 : 0,
        preset: this.preset, presets: Object.keys(this.presets), last_snapshot: this.last, cameras: this.cameras.map((c) => c.status(this.streaming)) },
      control: { holder: this.holder, yours: this.holder === ME },
      network: { ...this.network, addresses: [{ interface: 'eth0', ip: '192.168.50.2' }, { interface: 'wlan0', ip: this.network.mode === 'hotspot' ? '10.42.0.1' : '192.168.1.164' }] } });
  }

  // The moon stays put in the sky; the gimbal and the region move over it.
  #paint(canvas, cam) {
    const r = cam.roi;
    const scale = Math.min(1, 640 / r.width);
    const w = Math.round(r.width * scale);
    const h = Math.round(r.height * scale);
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
    const g = canvas.getContext('2d');
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.fillStyle = '#050505';
    g.fillRect(0, 0, w, h);
    const light = clamp(Math.sqrt(cam.exposure / 2000) * 10 ** (cam.gain / 40), 0.12, 1.25);
    const shift = cam.name === 'left' ? 14 : -14;
    const cx = SENSOR.w / 2 + shift - this.yaw.pos * 9000 + 180;
    const cy = SENSOR.h / 2 + this.pitch.pos * 9000 + 150;
    g.setTransform(scale, 0, 0, scale, -r.x * scale, -r.y * scale);
    g.fillStyle = '#888';
    for (let i = 0; i < 90; i++) g.fillRect(((i * 7919) % 6000) - 2000 + cx - 1000, ((i * 4283) % 4000) - 1500 + cy - 500, 3, 3);
    const grey = (v) => { const n = Math.round(clamp(v * light, 0, 255)); return `rgb(${n},${n},${n})`; };
    g.fillStyle = grey(196);
    g.beginPath(); g.arc(cx, cy, 190, 0, 7); g.fill();
    for (const [x, y, s, v] of [[-60, -50, 62, 148], [40, -70, 44, 156], [70, 10, 50, 152], [-80, 50, 40, 160], [0, 110, 22, 214], [-20, 40, 16, 210], [110, 80, 14, 216]]) {
      g.fillStyle = grey(v);
      g.beginPath(); g.arc(cx + x, cy + y, s, 0, 7); g.fill();
    }
  }
}
