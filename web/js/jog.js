// Arrow keys and WASD -> jog messages.
//
// Rule: whatever goes wrong, the last thing sent is a zero. zero() is the one
// way out: on release, blur, a hidden tab, STOP and loss of control.

const SEND_MS = 50;                      // 20 Hz
const KEYS = {
  ArrowLeft: ['yaw', -1], KeyA: ['yaw', -1], ArrowRight: ['yaw', 1], KeyD: ['yaw', 1],
  ArrowDown: ['pitch', -1], KeyS: ['pitch', -1], ArrowUp: ['pitch', 1], KeyW: ['pitch', 1],
};
// A key is all or nothing, so it starts gently and builds up.
const KEY_START = 0.35;
const KEY_RAMP_S = 1.2;

const clamp = (v) => Math.max(-1, Math.min(1, v));
const round = (v) => Math.round(v * 1000) / 1000;

export class Jog {
  // onPress(): a drive key went down; returns whether driving is possible.
  constructor(link, { onPress }) {
    this.link = link;
    this.onPress = onPress;
    this.fine = false;
    this.keys = new Map();   // code -> time pressed
    this.moving = false;
    window.addEventListener('keydown', (e) => this.#keyDown(e));
    window.addEventListener('keyup', (e) => { if (this.keys.delete(e.code)) this.tick(); });
    for (const type of ['blur', 'pagehide', 'turret-stop']) window.addEventListener(type, () => this.zero());
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.zero(); });
    document.addEventListener('focusin', (e) => { if (takesKeys(e.target)) this.zero(); });
    setInterval(() => this.tick(), SEND_MS);
  }

  zero() { this.keys.clear(); this.tick(); }

  #keyDown(e) {
    // With a modifier it is a browser shortcut, and macOS swallows key-ups.
    if (e.ctrlKey || e.metaKey || e.altKey) { this.zero(); return; }
    if (takesKeys(e.target) || !KEYS[e.code]) return;
    e.preventDefault();
    // A repeat is the tail of a press that was cancelled: needs a fresh press.
    if (e.repeat || !this.onPress()) return;
    this.keys.set(e.code, performance.now());
    this.tick();
  }

  #value(axis) {
    let v = 0;
    const now = performance.now();
    for (const [code, since] of this.keys) {
      const [a, sign] = KEYS[code];
      if (a !== axis) continue;
      const t = Math.min(1, (now - since) / 1000 / KEY_RAMP_S);
      v += sign * (KEY_START + (1 - KEY_START) * t);
    }
    return clamp(v);
  }

  tick() {
    if (this.keys.size && !document.hasFocus()) this.keys.clear();
    const yaw = this.#value('yaw');
    const pitch = this.#value('pitch');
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

// Elements with their own use for arrows and letters.
export function takesKeys(node) {
  return node instanceof Element && node.closest('input, select, textarea, [data-keys]') !== null;
}
