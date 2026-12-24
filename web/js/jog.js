// Sticks and keyboard -> jog messages.
//
// Rule: whatever goes wrong, the last thing sent is a zero. zero() is the one
// way out and is called on release, cancel, lost capture, a second finger on
// the same stick, blur, a hidden tab, STOP and loss of control.

import { el } from './ui.js';

const SEND_MS = 50;                      // 20 Hz
const KEYS = {
  ArrowLeft: ['yaw', -1], KeyA: ['yaw', -1], ArrowRight: ['yaw', 1], KeyD: ['yaw', 1],
  ArrowDown: ['pitch', -1], KeyS: ['pitch', -1], ArrowUp: ['pitch', 1], KeyW: ['pitch', 1],
};
// A key is all or nothing, so it starts gently and builds up.
const KEY_START = 0.35;
const KEY_RAMP_S = 1.2;

const clamp = (v) => Math.max(-1, Math.min(1, v));

class Stick {
  constructor(axis, name, ends, jog) {
    this.axis = axis;
    this.jog = jog;
    this.value = 0;
    this.pointers = new Set();
    this.active = null;
    this.knob = el('span', { class: 'knob' });
    this.track = el('div', { class: `stick ${axis}`, role: 'group', 'aria-label': `${name} stick` },
      el('span', { class: 'end min', text: ends[0] }), el('span', { class: 'end max', text: ends[1] }),
      el('span', { class: 'rail' }), this.knob, el('span', { class: 'name', text: name }));
    const t = this.track;
    t.addEventListener('pointerdown', (e) => this.#down(e));
    t.addEventListener('pointermove', (e) => this.#move(e));
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      t.addEventListener(type, (e) => {
        this.pointers.delete(e.pointerId);
        if (e.pointerId === this.active) this.release();
      });
    }
    t.addEventListener('contextmenu', (e) => e.preventDefault());
  }

  #down(e) {
    if (e.pointerType === 'mouse' && e.button !== 0) return;
    e.preventDefault();
    // A finger that vanished without an event must not block the stick.
    if (e.isPrimary) this.pointers.clear();
    this.pointers.add(e.pointerId);
    if (this.pointers.size > 1) { this.release(); return; }  // ambiguous: stop
    if (!this.jog.enabled) return;
    this.active = e.pointerId;
    try { this.track.setPointerCapture(e.pointerId); } catch { /* pointer already gone */ }
    // Measured from where the finger lands, so touching never jumps.
    this.origin = this.axis === 'yaw' ? e.clientX : e.clientY;
    const box = this.track.getBoundingClientRect();
    this.travel = Math.max(40, Math.min(90, (this.axis === 'yaw' ? box.width : box.height) / 2 - 30));
    this.track.classList.add('held');
  }

  #move(e) {
    if (e.pointerId !== this.active) return;
    if (e.pointerType === 'mouse' && !(e.buttons & 1)) { this.release(); return; }  // missed the mouse-up
    const d = this.axis === 'yaw' ? e.clientX - this.origin : this.origin - e.clientY;
    this.value = clamp(d / this.travel);
    this.#draw();
  }

  // Back to the centre; tells the jog controller, which sends the zero.
  release() {
    const id = this.active;
    this.active = null;
    this.value = 0;
    this.track.classList.remove('held');
    this.#draw();
    if (id !== null) {
      try { this.track.releasePointerCapture(id); } catch { /* not captured */ }
      this.jog.tick();
    }
  }

  #draw() {
    const px = this.value * (this.travel || 0);
    this.knob.style.transform = this.axis === 'yaw' ? `translateX(${px}px)` : `translateY(${-px}px)`;
  }
}

export class Jog {
  constructor(link, host) {
    this.link = link;
    this.enabled = false;
    this.fine = false;
    this.onFineKey = null;
    this.keys = new Map();   // code -> time pressed
    this.down = new Set();   // drive keys physically down, counted or not
    this.moving = false;
    this.pitch = new Stick('pitch', 'Pitch', ['Down', 'Up'], this);
    this.yaw = new Stick('yaw', 'Yaw', ['Left', 'Right'], this);
    host.append(this.pitch.track, this.yaw.track);

    window.addEventListener('keydown', (e) => this.#keyDown(e));
    window.addEventListener('keyup', (e) => { this.down.delete(e.code); if (this.keys.delete(e.code)) this.tick(); });
    window.addEventListener('blur', () => { this.down.clear(); this.zero(); });
    window.addEventListener('pagehide', () => this.zero());
    window.addEventListener('turret-stop', () => this.zero());
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.zero(); });
    document.addEventListener('focusin', (e) => { if (takesKeys(e.target)) this.#dropKeys(); });
    setInterval(() => this.tick(), SEND_MS);
  }

  // Called for every state update.
  setEnabled(on) {
    if (this.enabled === on) return;
    this.enabled = on;
    if (!on) this.zero();
  }

  // Something is held that does not count, because it was pressed before
  // driving was possible (the server wants to see a zero first as well).
  get mustRelease() {
    return [this.yaw, this.pitch].some((s) => s.pointers.size && s.active === null)
      || [...this.down].some((code) => !this.keys.has(code));
  }

  zero() {
    this.keys.clear();
    this.yaw.release();
    this.pitch.release();
    this.tick();
  }

  #dropKeys() { if (this.keys.size) { this.keys.clear(); this.tick(); } }

  #keyDown(e) {
    // With a modifier it is a browser shortcut, and macOS swallows key-ups.
    if (e.ctrlKey || e.metaKey || e.altKey) { this.#dropKeys(); return; }
    if (takesKeys(e.target)) return;
    if (e.code === 'KeyF' && !e.repeat) { this.onFineKey?.(); return; }
    if (!KEYS[e.code]) return;
    e.preventDefault();       // no scrolling, also when driving is not possible
    this.down.add(e.code);
    // A repeat is the tail of a press that was cancelled: needs a fresh press.
    if (e.repeat || !this.enabled) return;
    this.keys.set(e.code, performance.now());
    this.tick();
  }

  #keyValue(axis) {
    let v = 0;
    const now = performance.now();
    for (const [code, since] of this.keys) {
      const [a, sign] = KEYS[code];
      if (a !== axis) continue;
      const t = Math.min(1, (now - since) / 1000 / KEY_RAMP_S);
      v += sign * (KEY_START + (1 - KEY_START) * t);
    }
    return v;
  }

  tick() {
    if (this.keys.size && !document.hasFocus()) this.keys.clear();
    const yaw = this.enabled ? clamp(this.yaw.value + this.#keyValue('yaw')) : 0;
    const pitch = this.enabled ? clamp(this.pitch.value + this.#keyValue('pitch')) : 0;
    if (yaw || pitch) {
      const now = performance.now();
      if (this.moving && now - this.sentAt < SEND_MS - 10) return;
      if (this.link.congested()) return;   // old positions would only pile up
      this.sentAt = now;
      this.moving = true;
      this.link.send({ type: 'jog', yaw: round(yaw), pitch: round(pitch), fine: this.fine });
    } else if (this.moving) {
      this.moving = false;
      this.link.send({ type: 'jog', yaw: 0, pitch: 0, fine: this.fine });
    }
  }
}

const round = (v) => Math.round(v * 1000) / 1000;

// Elements with their own use for arrows and letters.
function takesKeys(node) {
  return node instanceof Element && node.closest('input, select, textarea, [data-keys]') !== null;
}
