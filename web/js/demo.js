// Built-in stand-in for the server: the messages of docs/api.md on simulated
// hardware, behind the same backend interface as the real thing, including the
// delays of a network and of the video.
//   ?demo                one camera, safe
//   ?demo=armed | track | coast | reacquire | calibrate | confirm | fault
//        | unavailable | loan | other | ps4 | nocam | camoff | novideo | twocam
//        | notrigger | lost

import { Lens } from './aim.js';

const TICK_MS = 25;
const JOG_TIMEOUT_MS = 300;
const CLIENT_TIMEOUT_MS = 2000;
const SENSOR = { w: 2048, h: 1088 };
const FOCAL = 1455;            // the 8 mm lens, in sensor pixels
const WIRE_MS = 8;             // a message, one way
const VIDEO_LAG_MS = 60;
const VIDEO_FRAME_MS = 33;
const LEAD = 0.08;
const ME = 7;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

function stick(v, gain, scale) {
  const m = Math.abs(v);
  if (m <= 0.08) return 0;
  const x = (m - 0.08) / 0.92;
  return Math.sign(v) * (0.5 * x + 0.5 * x ** 3) * gain * scale;
}

class Axis {
  constructor(start, gain, accel, goSpeed, maxSpeed) {
    Object.assign(this, { pos: start, vel: 0, target: start, mode: 'hold', cmd: 0, gain, accel, goSpeed, maxSpeed, min: -0.5, max: 0.5 });
  }
  step(dt, armed, jogVel) {
    if (!armed) { this.vel *= 0.8; this.cmd = 0; this.mode = 'hold'; this.target = this.pos; return; }
    let want = 0;
    if (jogVel) { this.mode = 'vel'; want = jogVel; }
    else if (this.mode === 'aim') want = clamp((this.target - this.pos) * 12, -this.maxSpeed, this.maxSpeed);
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
  // The aim point runs ahead of the axis, but not far.
  aim(target) {
    this.mode = 'aim';
    this.target = clamp(clamp(target, this.pos - LEAD, this.pos + LEAD), this.min + 0.01, this.max - 0.01);
  }
  nudge(by) { if (by) this.aim((this.mode === 'aim' || this.mode === 'hold' ? this.target : this.pos) + by); }
  status(online, armed) {
    const n = () => (Math.random() - 0.5);
    return { online, position: this.pos + n() * 0.00006, velocity: this.vel, torque: armed ? 0.04 + this.vel * 0.3 + n() * 0.02 : 0,
      temperature: armed ? 36 : 31, voltage: 24.1 + n() * 0.1, command_velocity: this.cmd, target: this.target,
      min: this.min, max: this.max, control: this.mode, motor_mode: armed ? 10 : 0, motor_fault: 0 };
  }
}

class DemoCamera {
  constructor(name, present) {
    Object.assign(this, { name, present, roi: { width: 640, height: 480, x: 704, y: 304 }, exposure: 2000, gain: 0, auto: false, limit: 0, frames: 0, dropped: 0, turned: false });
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
    if (s.upside_down !== undefined) this.turned = s.upside_down;
    if (s.frame_rate_hz !== undefined) this.limit = Math.max(0, s.frame_rate_hz);
  }
  status(on) {
    const here = this.present;
    return { name: this.name, state: !here ? 'absent' : on ? 'streaming' : 'idle', error: '', model: here ? 'acA2000-165um' : '',
      serial: here ? (this.name === 'right' ? '21720592' : '21720593') : '', sensor_width: here ? SENSOR.w : 0, sensor_height: here ? SENSOR.h : 0,
      roi: here ? { ...this.roi } : { width: 0, height: 0, x: 0, y: 0 }, exposure_us: this.exposure, gain_db: this.gain,
      auto_exposure: this.auto, upside_down: this.turned, fps: here && on ? this.fps() - Math.random() * 0.4 : 0, max_fps: here ? this.maxFps() : 0,
      frame_rate_limit: this.limit, frames: Math.round(this.frames), dropped: this.dropped };
  }
}

export class DemoBackend {
  constructor(scenario) {
    this.scenario = scenario || 'onecam';
    const sc = this.scenario;
    this.received = [];                 // every message, for tests
    this.stops = 0;                     // POST /api/stop calls
    this.online = true;                 // false = network gone
    this.answersDisarm = true;          // false = WebSocket disarm is lost
    this.state = { fault: 'fault', unavailable: 'unavailable', loan: 'on_loan', armed: 'armed', other: 'armed', ps4: 'armed', track: 'armed', coast: 'armed', reacquire: 'armed', calibrate: 'armed', notrigger: 'armed' }[sc] || 'safe';
    this.fault = sc === 'fault' ? 'pitch: position 0.534 rev is past the limit 0.500' : sc === 'unavailable' ? 'yaw motor (id 2) not answering on CAN bus 1' : '';
    this.confirm = sc === 'confirm' ? 'Yaw was at 57.2° when last seen and reads 12.2° now' : '';
    this.holder = sc === 'other' ? 3 : this.state === 'armed' && sc !== 'ps4' ? ME : 0;
    this.source = this.holder ? 'web' : 'none';
    this.yaw = new Axis(sc === 'confirm' ? 0.034 : 0, 1.0, 4, 0.5, 1);
    this.pitch = new Axis(sc === 'confirm' ? -0.021 : 0.01, 0.35, 1.5, 0.2, 0.4);
    this.jog = { yaw: 0, pitch: 0, at: -1e9, fine: false };
    this.seenAt = performance.now();
    this.neutral = true;
    this.trigger = { value: 0, at: -1e9, ready: true };
    this.track = { state: 'off', steering: false, message: '', target: null, since: 0 };
    this.lens = { source: 'lens', fx: FOCAL, fy: FOCAL, x: 1031.5, y: 552.5, mount: false, error: 0 };
    this.calib = { running: false, samples: 0, low: null, high: null, message: '' };
    this.poses = [];
    this.streaming = sc !== 'camoff';
    this.preset = 'fast';
    this.presets = { full: { width: 0, height: 0, offset_x: -1, offset_y: -1, exposure_us: 2000 }, fast: { width: 640, height: 480, offset_x: -1, offset_y: -1, exposure_us: 2000 } };
    this.cameras = [new DemoCamera('left', sc === 'twocam'), new DemoCamera('right', sc !== 'nocam')];
    this.network = { available: true, mode: 'wifi', ssid: 'Workshop', signal: 71 };
    this.snapshots = [0, 1].map((i) => ({ name: `20261220-21${40 + i}12-250_right_f${8120 + i * 977}.png`, bytes: 281000 + i * 9000, unix_ms: Date.now() - (i + 1) * 864e5 }));
    if (sc === 'nocam') this.snapshots = [];
    this.last = this.snapshots[0]?.name || '';
    this.logs = [];
    this.log('info', 'turretd', 'demo started, nothing here is real');
    if (this.fault) this.log('error', 'gimbal', this.fault);
    if (sc === 'loan') this.log('warn', 'loan', 'motors lent to balance_test');
    this.log('info', 'camera', `${this.cameras.filter((c) => c.present).length} camera(s) found`);
    this.lastTick = performance.now();
    if (sc === 'ps4') this.drivePs4();
    if (['track', 'coast', 'reacquire', 'calibrate'].includes(sc)) {
      if (sc === 'calibrate') this.calib = { running: true, samples: 212, low: { yaw: -0.02, pitch: 0 }, high: { yaw: 0.024, pitch: 0.02 }, message: 'Move the object towards the lower corners.' };
      this.#lock(BALLOONS[0], true);
    }
    if (sc === 'lost') setTimeout(() => this.drop(1e9), 1500);
    setInterval(() => this.#tick(), TICK_MS);
    setInterval(() => this.#publish(), 50);
    setInterval(() => this.log(Math.random() < 0.8 ? 'info' : 'warn', 'gimbal', `loop ok, worst cycle ${(1 + Math.random()).toFixed(1)} ms`), 9000);
  }

  // --- backend interface
  openSocket() {
    const socket = { readyState: 0, bufferedAmount: 0, onmessage: null, onclose: null,
      send: (text) => { if (this.online) setTimeout(() => this.#receive(JSON.parse(text)), WIRE_MS); },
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
  createVideo(name, { onFrame, onEnd }) {
    const node = document.createElement('canvas');
    node.setAttribute('role', 'img');
    node.setAttribute('aria-label', `Simulated view, ${name} camera`);
    const cam = this.cameras.find((c) => c.name === name);
    const draw = () => {
      if (this.scenario === 'novideo') { onEnd('server answered 503'); return; }
      if (cam.present && this.streaming && this.online) {
        const at = performance.now() - VIDEO_LAG_MS;
        this.#paint(node, cam, at);
        onFrame(this.#note(cam, at));
      }
    };
    setTimeout(draw);
    const timer = setInterval(draw, VIDEO_FRAME_MS);
    return { node, close() { clearInterval(timer); node.remove(); } };
  }
  snapshotImage(name) {
    const node = document.createElement('canvas');
    this.#paint(node, this.cameras[name.includes('left') ? 0 : 1], performance.now());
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
  #emit(m) { const s = this.socket; const data = JSON.stringify(m); setTimeout(() => { if (s && s === this.socket && this.online && s.readyState === 1) s.onmessage?.({ data }); }, WIRE_MS); }
  #ps4Busy() { return Boolean(this.ps4) || performance.now() - (this.ps4At || -1e9) < 500; }
  // The browser in control is gone: brake, hold, disarm after 5 s.
  #abandoned() { this.holder = 0; this.goneAt = performance.now(); if (this.source === 'web') this.source = 'none'; }
  #disarm() {
    if (this.state === 'armed' || this.state === 'fault') { this.log('info', 'gimbal', this.state === 'fault' ? 'fault cleared' : 'disarmed'); this.state = 'safe'; }
    if (this.state === 'safe') this.fault = '';
    this.track.steering = false;
    this.source = this.ps4 ? 'ps4' : 'none';
  }
  #receive(m) {
    this.received.push({ at: performance.now(), ...m });
    if (this.received.length > 5000) this.received.shift();
    this.seenAt = performance.now();
    const error = this.#handle(m);
    if (m.id !== undefined) this.#emit({ type: 'result', id: m.id, ok: !error, error: error || '' });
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
        if (this.state === 'armed' && (m.yaw || m.pitch)) { this.source = 'web'; this.ps4 = false; this.track.steering = false; }
        return null;
      case 'aim':
        if (!mine) return 'you do not have control';
        if (this.state !== 'armed' || this.#ps4Busy() || this.jogging) return null;
        this.source = 'web';
        this.track.steering = false;
        this.yaw.nudge(m.yaw);
        this.pitch.nudge(m.pitch);
        return null;
      case 'trigger':
        if (!mine) return 'you do not have control';
        this.trigger.value = m.value;
        this.trigger.at = performance.now();
        if (!m.value) this.trigger.ready = true;
        return null;
      case 'track': {
        if (!mine) return 'you do not have control';
        const target = this.#balloonAt(m.x, m.y);
        if (!target) { this.track.message = 'nothing to follow there'; return this.track.message; }
        this.#lock(target, m.steer);
        return null;
      }
      case 'track_stop': this.track.state = 'off'; this.track.steering = false; return null;
      case 'crosshair':
        if (!mine) return 'you do not have control';
        this.lens.x = m.x;
        this.lens.y = m.y;
        return null;
      case 'calibrate': {
        if (!mine) return 'you do not have control';
        const c = this.calib;
        if (m.action === 'start') {
          this.track.state = 'off';
          this.calib = { running: true, samples: 0, low: null, high: null, message: 'Select an object that stands still.' };
        } else if (!c.running) return 'no calibration is running';
        else if (m.action === 'finish') {
          if (c.samples < 100) return 'too few measurements: keep moving';
          Object.assign(this.lens, { source: 'motion', fx: 1462.3, fy: 1461.8, mount: true, error: 0.42 });
          this.calib = { ...c, running: false, message: 'Done and saved.' };
          this.track.state = 'off';
        } else { this.calib = { ...c, running: false, message: 'Cancelled.' }; this.track.state = 'off'; }
        return null;
      }
      case 'arm':
        if (!mine) return 'you do not have control';
        if (this.state === 'unavailable' || this.state === 'on_loan') return 'motors are not available';
        if (this.confirm) { this.fault = 'arm refused: check and confirm the position first'; return null; }
        if (this.#ps4Busy()) { this.fault = 'arm refused: the PS4 controller is in use'; return null; }
        this.state = 'armed';
        this.neutral = false;
        this.trigger.ready = false;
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
        for (const a of ['yaw', 'pitch']) { this.track.steering = false; this[a].mode = 'goto'; this[a].target = m.type === 'home' ? 0 : clamp(m[a], this[a].min, this[a].max); }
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
        this.network = m.on ? { available: true, mode: 'hotspot', ssid: 'turret', signal: 0 } : { available: true, mode: 'wifi', ssid: 'Workshop', signal: 71 };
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
    if (this.scenario === 'other' && this.holder === 3) { jy = Math.sin(now / 2500) * 0.03; jp = Math.cos(now / 3100) * 0.01; }
    else if (this.ps4) { jy = Math.sin(now / 1500) * 0.03; }
    else if (this.holder === ME && now - this.jog.at < JOG_TIMEOUT_MS) {
      const scale = this.jog.fine ? 0.2 : 1;
      jy = stick(this.jog.yaw, this.yaw.gain, scale);
      jp = stick(this.jog.pitch, this.pitch.gain, scale);
    }
    if (now - this.trigger.at > JOG_TIMEOUT_MS) { this.trigger.value = 0; this.trigger.ready = true; }
    this.jogging = Boolean(jy || jp);
    this.#follow(now, armed);
    this.yaw.step(dt, armed, jy);
    this.pitch.step(dt, armed, jp);
    this.poses.push({ at: now, yaw: this.yaw.pos, pitch: this.pitch.pos });
    if (this.poses.length > 40) this.poses.shift();
    if (this.streaming) for (const c of this.cameras) if (c.present) c.frames += c.fps() * dt;
  }
  #publish() {
    const there = this.state !== 'unavailable' && this.state !== 'on_loan';
    const armed = this.state === 'armed';
    const count = this.cameras.filter((c) => c.present).length;
    const stereo = count === 2;
    this.#emit({ type: 'state', t: performance.now(),
      motion: { state: this.state, fault: this.fault, loaned_to: this.state === 'on_loan' ? 'balance_test' : '', confirm_position: this.confirm, simulated: true, source: this.source,
        loop_hz: there ? 199.6 + Math.random() * 0.6 : 0, loop_worst_ms: there ? 1.1 + Math.random() * 0.4 : 0, overruns: 0,
        yaw: this.yaw.status(there, armed), pitch: this.pitch.status(there, armed), trigger: this.#triggerStatus(armed) },
      ps4: { enabled: true, connected: Boolean(this.ps4), device: this.ps4 ? 'Wireless Controller' : '' },
      vision: { enabled: true, simulated: true, streaming: this.streaming, loaned_to: '', mode: ['none', 'mono', 'stereo'][count],
        sync: stereo ? 'not-synced' : 'none', pair_hz: stereo && this.streaming ? this.cameras[0].fps() : 0, skew_ms: stereo ? 1.4 : 0,
        preset: this.preset, presets: Object.keys(this.presets), last_snapshot: this.last, cameras: this.cameras.map((c) => c.status(this.streaming)) },
      track: this.#trackStatus(),
      calibration: { cameras: ['left', 'right'].map((camera) => ({ camera, source: this.lens.source, fx: this.lens.fx, fy: this.lens.fy, crosshair_x: this.lens.x, crosshair_y: this.lens.y, mount_known: this.lens.mount, error_px: this.lens.error })),
        running: this.calib.running ? 'right' : '', samples: this.calib.samples, message: this.calib.message,
        yaw_range: this.calib.low ? this.calib.high.yaw - this.calib.low.yaw : 0, pitch_range: this.calib.low ? this.calib.high.pitch - this.calib.low.pitch : 0 },
      control: { holder: this.holder, yours: this.holder === ME },
      network: { ...this.network, addresses: [{ interface: 'eth0', ip: '192.168.50.2' }, { interface: 'wlan0', ip: this.network.mode === 'hotspot' ? '10.42.0.1' : '192.168.1.164' }] } });
  }

  // --- trigger, target, picture
  #triggerStatus(armed) {
    const broken = this.scenario === 'notrigger';
    const value = armed && this.trigger.ready && !broken ? this.trigger.value : 0;
    return { driver: 'sim', available: !broken, error: broken ? 'cannot open /sys/class/pwm/pwmchip0' : '', value, duty: value ? 0.4 + 0.15 * value : 0, source: value ? 'web' : 'none' };
  }
  #lens() { return new Lens({ fx: FOCAL, fy: FOCAL, crosshair_x: this.lens.x, crosshair_y: this.lens.y }, SENSOR.w, SENSOR.h); }
  #poseAt(at) {
    let p = this.poses[0] || { yaw: this.yaw.pos, pitch: this.pitch.pos };
    for (const q of this.poses) if (q.at <= at) p = q;
    return p;
  }
  #seen(balloon, at) {
    const d = balloon.place(at / 1000);
    const lens = this.#lens();
    const c = lens.pixelOf(ray(d.yaw, d.pitch), this.#poseAt(at));
    return c && { ...c, r: balloon.size * FOCAL, yaw: d.yaw, pitch: d.pitch };
  }
  #balloonAt(x, y) {
    const at = performance.now() - VIDEO_LAG_MS;
    return BALLOONS.find((b) => { const c = this.#seen(b, at); return c && Math.hypot(c.x - x, c.y - y) < c.r * 1.4; });
  }
  #lock(target, steer) {
    this.track = { state: 'acquire', steering: Boolean(steer && this.state === 'armed' && !this.calib.running), message: '', target, since: performance.now() };
    if (this.track.steering) this.source = 'tracker';
  }
  #follow(now, armed) {
    const t = this.track;
    if (t.state === 'off') return;
    const forced = { coast: 'coast', reacquire: 'reacquire' }[this.scenario];
    if (now - t.since > 400) t.state = forced || 'track';
    if (!armed) t.steering = false;
    const c = this.#seen(t.target, now - 30);
    if (c && this.calib.running) {
      const k = this.calib;
      const p = { yaw: this.yaw.pos, pitch: this.pitch.pos };
      if (!k.low) { k.low = { ...p }; k.high = { ...p }; }
      for (const a of ['yaw', 'pitch']) { k.low[a] = Math.min(k.low[a], p[a]); k.high[a] = Math.max(k.high[a], p[a]); }
      if (Math.abs(this.yaw.vel) + Math.abs(this.pitch.vel) > 0.002) k.samples += 1;
      if (this.scenario !== 'calibrate') k.message = k.samples < 100 ? 'Keep moving the object around the picture.' : 'Enough measurements. Finish, or move on for more.';
    }
    if (!c || !t.steering) return;
    if (this.jogging) { t.steering = false; return; }
    const lens = this.#lens();
    this.yaw.aim(c.yaw - Math.atan(lens.ray[0]) / (2 * Math.PI));
    this.pitch.aim(c.pitch + Math.atan(lens.ray[1]) / (2 * Math.PI));
  }
  #note(cam, at) {
    const { roi } = cam;
    const pose = this.#poseAt(at);
    const t = this.track;
    const c = t.state === 'off' ? null : this.#seen(t.target, at);
    const wide = t.state === 'reacquire' ? 1.8 : 1;
    return { t: at, roi: [roi.x, roi.y, roi.width, roi.height], pose: [pose.yaw, pose.pitch],
      ...(c ? { box: [c.x, c.y, 2 * c.r * wide, 2.3 * c.r * wide] } : {}) };
  }
  #trackStatus() {
    const t = this.track;
    const out = { enabled: true, state: t.state, steering: t.steering, message: t.message, camera: 'right', x: 0, y: 0, width: 0, height: 0, confidence: 0, yaw: 0, pitch: 0, fps: 0, latency_ms: 0 };
    const c = t.state === 'off' ? null : this.#seen(t.target, performance.now() - 25);
    if (!c) return out;
    const wide = t.state === 'reacquire' ? 1.8 : 1;
    return { ...out, x: c.x, y: c.y, width: 2 * c.r * wide, height: 2.3 * c.r * wide, confidence: t.state === 'track' ? 0.9 : 0.3, yaw: c.yaw, pitch: c.pitch, fps: 60, latency_ms: 25 };
  }

  // A hall with balloons. It stands still; the gimbal and the region move over it.
  #paint(canvas, cam, at) {
    const r = cam.roi;
    const scale = Math.min(1, 640 / r.width);
    const w = Math.round(r.width * scale);
    const h = Math.round(r.height * scale);
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
    const g = canvas.getContext('2d');
    const lens = this.#lens();
    const pose = this.#poseAt(at);
    const light = clamp(Math.sqrt(cam.exposure / 2000) * 10 ** (cam.gain / 40), 0.12, 1.6);
    const grey = (v) => { const n = Math.round(clamp(v * light, 0, 255)); return `rgb(${n},${n},${n})`; };
    const shift = cam.name === 'left' ? 24 : 0;
    const see = (yaw, pitch) => lens.pixelOf(ray(yaw, pitch), pose);
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.fillStyle = grey(92);
    g.fillRect(0, 0, w, h);
    g.setTransform(scale, 0, 0, scale, (shift - r.x) * scale, -r.y * scale);
    const poly = (points, tone) => {
      const p = points.map(([y, q]) => see(y, q));
      if (p.some((v) => !v)) return;
      g.fillStyle = grey(tone);
      g.beginPath();
      p.forEach((v, i) => (i ? g.lineTo(v.x, v.y) : g.moveTo(v.x, v.y)));
      g.fill();
    };
    // floor, wall panels, windows
    const near = Math.round(pose.yaw * 36);
    for (let i = near - 3; i <= near + 3; i += 1) {
      const a = i / 36;
      const b = (i + 1) / 36;
      poly([[a, -0.015], [b, -0.015], [b, -0.24], [a, -0.24]], 54 + (i & 1) * 5);
      poly([[a, 0.09], [b, 0.09], [b, 0.24], [a, 0.24]], 44);
      poly([[a, -0.013], [a + 0.0012, -0.013], [a + 0.0012, 0.09], [a, 0.09]], 66);
      if (i % 3 === 0) poly([[a + 0.006, 0.035], [b - 0.006, 0.035], [b - 0.006, 0.07], [a + 0.006, 0.07]], 176);
      if (i % 3 === 1) poly([[a + 0.004, -0.015], [b - 0.01, -0.015], [b - 0.01, 0.012], [a + 0.004, 0.012]], 74);
    }
    for (const b of BALLOONS) {
      const c = this.#seen(b, at);
      if (!c || Math.abs(c.x - r.x - r.width / 2) > r.width || Math.abs(c.y - r.y - r.height / 2) > r.height) continue;
      g.strokeStyle = grey(150);
      g.lineWidth = 1.5;
      g.beginPath();
      g.moveTo(c.x, c.y + c.r * 1.15);
      g.quadraticCurveTo(c.x + c.r * 0.3, c.y + c.r * 2, c.x, c.y + c.r * 3);
      g.stroke();
      const shade = g.createRadialGradient(c.x - c.r * 0.35, c.y - c.r * 0.45, c.r * 0.1, c.x, c.y, c.r * 1.2);
      shade.addColorStop(0, grey(b.tone + 60));
      shade.addColorStop(1, grey(b.tone - 20));
      g.fillStyle = shade;
      g.beginPath();
      g.ellipse(c.x, c.y, c.r, c.r * 1.15, 0, 0, 7);
      g.fill();
    }
  }
}

function ray(yaw, pitch) {
  const y = yaw * 2 * Math.PI;
  const p = pitch * 2 * Math.PI;
  return [Math.sin(y) * Math.cos(p), -Math.sin(p), Math.cos(y) * Math.cos(p)];
}
// size: half the width, rad.
const balloon = (yaw, pitch, size, tone, swing) => ({ size, tone,
  place: (t) => ({ yaw: yaw + swing * Math.sin(t / 3 + yaw * 40), pitch: pitch + swing * 0.4 * Math.sin(t / 2.1 + yaw * 90) }) });
const BALLOONS = [
  balloon(0.018, 0.014, 0.026, 205, 0.004), balloon(-0.024, 0.021, 0.021, 30, 0.002), balloon(0.07, 0.03, 0.03, 190, 0.003),
  balloon(-0.09, 0.008, 0.024, 215, 0.006), balloon(0.16, 0.02, 0.026, 28, 0.004), balloon(-0.2, 0.03, 0.028, 200, 0.004), balloon(0.32, 0.015, 0.024, 210, 0.003), balloon(-0.36, 0.02, 0.026, 32, 0.004),
];
