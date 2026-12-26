// Form fields that follow the server without fighting the person using them:
// a field that is being edited, or was just sent, is left alone.

import { el, setText, setSwitch } from './ui.js';

const near = (a, b) => Math.abs(a - b) <= Math.max(1e-6, Math.abs(b) * 0.02);

// Holds back server values for a while after sending one, until the server
// reports it (or time is up: then the server is right).
export class Hold {
  until = 0;
  expected = null;
  start(expected, ms = 1500) { this.expected = expected; this.until = performance.now() + ms; }
  clear() { this.until = 0; }
  blocks(value) {
    if (performance.now() >= this.until) return false;
    if (this.expected !== null && near(value, this.expected)) { this.until = 0; return false; }
    return true;
  }
}

// Number box with a slider. `scale` maps value <-> slider position 0..1000.
export class NumberField {
  constructor({ label, unit, min, max, step, log = false, digits = 1, send, zero = '' }) {
    Object.assign(this, { min, max, log, digits, zero, sendValue: send });
    this.hold = new Hold();
    this.dirty = false;
    this.sliding = false;
    this.lastSent = 0;
    this.box = el('input', { type: 'number', min, step, inputmode: 'decimal' });
    this.slider = el('input', { type: 'range', min: 0, max: 1000, step: 1, 'aria-label': `${label} slider` });
    this.unitText = unit;
    this.unit = el('span', { class: 'unit', text: unit });
    this.node = el('div', { class: 'field' },
      el('label', {}, el('span', { text: label }), el('span', { class: 'boxed' }, this.box, this.unit)),
      this.slider);
    this.box.addEventListener('input', () => { this.dirty = true; });
    this.box.addEventListener('change', () => {
      this.dirty = false;
      const v = parseFloat(this.box.value);
      if (Number.isFinite(v) && v >= min) this.#commit(v);
      else this.value !== undefined && this.#draw(this.value);
    });
    this.slider.addEventListener('input', () => {
      this.sliding = true;
      const v = this.#fromSlider();
      this.box.value = this.#format(v);
      const now = performance.now();
      if (now - this.lastSent > 150) this.#commit(v);
    });
    this.slider.addEventListener('change', () => { this.sliding = false; this.#commit(this.#fromSlider()); });
    for (const type of ['pointercancel', 'blur']) this.slider.addEventListener(type, () => { this.sliding = false; });
  }

  #commit(v) {
    this.lastSent = performance.now();
    this.hold.start(v);
    this.sendValue(v).then((ok) => { if (!ok) this.hold.clear(); });
  }
  #fromSlider() {
    const t = Number(this.slider.value) / 1000;
    const { min, max } = this;
    const v = this.log ? min * (max / min) ** t : min + (max - min) * t;
    return this.log ? Number(v.toPrecision(3)) : Number(v.toFixed(this.digits));
  }
  #toSlider(v) {
    const { min, max } = this;
    const t = this.log ? Math.log(Math.max(v, min) / min) / Math.log(max / min) : (v - min) / (max - min);
    return Math.round(1000 * Math.max(0, Math.min(1, t)));
  }
  #format(v) { return String(Number(v.toFixed(this.digits))); }
  #draw(v) {
    const text = this.#format(v);
    if (this.box.value !== text) this.box.value = text;
    if (this.zero) setText(this.unit, v === 0 ? this.zero : this.unitText);
    const pos = String(this.#toSlider(v));
    if (this.slider.value !== pos) this.slider.value = pos;
    const spoken = `${text} ${this.unit.textContent}`;
    if (this.slider.getAttribute('aria-valuetext') !== spoken) this.slider.setAttribute('aria-valuetext', spoken);
  }
  // Server value.
  sync(v) {
    if (!Number.isFinite(v)) return;
    this.value = v;
    if (this.dirty || this.sliding || this.hold.blocks(v)) return;
    this.#draw(v);
  }
  // Forget edits: another camera is shown now.
  reset() { this.dirty = false; this.sliding = false; this.hold.clear(); }
  disable(off) { this.box.disabled = this.slider.disabled = off; }
}

export class Switch {
  constructor(label, send) {
    this.hold = new Hold();
    this.state = el('b', { text: 'off' });
    this.node = el('button', { type: 'button', role: 'switch', 'aria-checked': 'false' }, `${label} `, this.state);
    this.on = false;
    this.node.addEventListener('click', async () => {
      const next = !this.on;
      this.#draw(next);
      this.hold.start(next ? 1 : 0, 3000);
      if (!await send(next)) this.hold.clear();
    });
  }
  #draw(on) { this.on = on; setSwitch(this.node, on); setText(this.state, on ? 'on' : 'off'); }
  sync(on) { if (!this.hold.blocks(on ? 1 : 0)) this.#draw(Boolean(on)); }
  reset() { this.hold.clear(); }
}
