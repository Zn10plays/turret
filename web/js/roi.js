// Region of interest editor: the sensor outline with a rectangle to move and
// resize. Moving is sent live (throttled); a new size restarts the camera, so
// it is sent once, on release.

import { el, setText } from './ui.js';

const LIVE_MS = 100;
const GRAB_PX = 24;      // reach of a corner
const MIN = 32;
const STEP = { w: 8, h: 2, x: 2, y: 2 };

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const snap = (v, step) => Math.round(v / step) * step;

export class RoiEditor {
  // send(settings) -> Promise<boolean>
  constructor(send) {
    this.send = send;
    this.sensor = { w: 0, h: 0 };
    this.roi = null;         // shown
    this.server = null;      // last reported
    this.drag = null;
    this.dirty = false;
    this.holdUntil = 0;
    this.rect = el('div', { class: 'roi-rect', tabindex: '0', 'data-keys': true, role: 'application',
      'aria-label': 'Region of interest. Arrow keys move it, with Shift in larger steps.' },
      el('i', { class: 'nw' }), el('i', { class: 'ne' }), el('i', { class: 'sw' }), el('i', { class: 'se' }), el('span', { class: 'size' }));
    this.area = el('div', { class: 'roi-sensor' }, this.rect);
    this.inputs = {};
    const box = (key, label) => {
      const i = el('input', { type: 'number', min: 0, step: STEP[key], inputmode: 'numeric' });
      i.addEventListener('input', () => { this.dirty = true; this.#buttons(); });
      i.addEventListener('keydown', (e) => { if (e.key === 'Enter') this.#applyInputs(); });
      this.inputs[key] = i;
      return el('label', {}, label, i);
    };
    this.apply = el('button', { type: 'button', text: 'Apply numbers', onclick: () => this.#applyInputs() });
    this.centre = el('button', { type: 'button', text: 'Centre', onclick: () => {
      const { w, h } = this.roi;
      this.#show({ w, h, x: snap((this.sensor.w - w) / 2, 2), y: snap((this.sensor.h - h) / 2, 2) });
      this.#commit({ offset_x: -1, offset_y: -1 });
    } });
    this.full = el('button', { type: 'button', text: 'Full sensor', onclick: () => {
      this.#show({ w: this.sensor.w, h: this.sensor.h, x: 0, y: 0 });
      this.#commit({ width: 0, height: 0, offset_x: 0, offset_y: 0 }, 4000);
    } });
    this.caption = el('span', { class: 'hint' });
    this.node = el('div', { class: 'roi' },
      el('div', { class: 'roi-head' }, el('span', { text: 'Region of interest' }), this.caption), this.area,
      el('div', { class: 'roi-nums' }, box('w', 'Width'), box('h', 'Height'), box('x', 'Left'), box('y', 'Top')),
      el('div', { class: 'row' }, this.apply, this.centre, this.full));

    this.area.addEventListener('pointerdown', (e) => this.#down(e));
    this.area.addEventListener('pointermove', (e) => this.#move(e));
    this.area.addEventListener('pointerup', (e) => { if (e.pointerId === this.drag?.id) this.#finish(true); });
    for (const t of ['pointercancel', 'lostpointercapture']) {
      this.area.addEventListener(t, (e) => { if (e.pointerId === this.drag?.id) this.#finish(false); });
    }
    this.rect.addEventListener('keydown', (e) => this.#key(e));
    this.#buttons();
  }

  sync(sensorW, sensorH, roi) {
    if (!sensorW || !sensorH) return;
    if (sensorW !== this.sensor.w || sensorH !== this.sensor.h) {
      this.sensor = { w: sensorW, h: sensorH };
      this.area.style.aspectRatio = `${sensorW} / ${sensorH}`;
      setText(this.caption, `Sensor ${sensorW} × ${sensorH}`);
    }
    this.server = { w: roi.width, h: roi.height, x: roi.x, y: roi.y };
    if (this.drag) return;
    const same = this.roi && ['w', 'h', 'x', 'y'].every((k) => Math.abs(this.roi[k] - this.server[k]) < 1);
    if (same) { this.holdUntil = 0; return; }
    if (performance.now() < this.holdUntil) return;
    this.#show(this.server);
  }
  reset() { this.drag = null; this.dirty = false; this.holdUntil = 0; this.roi = null; this.#buttons(); }
  disable(off) {
    this.off = off;
    this.area.classList.toggle('disabled', off);
    this.rect.tabIndex = off ? -1 : 0;
    for (const i of Object.values(this.inputs)) i.disabled = off;
    this.#buttons();
    if (off && this.drag) this.#finish(false);
  }
  #buttons() {
    this.apply.disabled = Boolean(this.off) || !this.dirty;
    this.centre.disabled = this.full.disabled = Boolean(this.off);
  }

  #show(roi) {
    this.roi = roi;
    const { w, h } = this.sensor;
    const s = this.rect.style;
    s.left = `${(roi.x / w) * 100}%`;
    s.top = `${(roi.y / h) * 100}%`;
    s.width = `${(roi.w / w) * 100}%`;
    s.height = `${(roi.h / h) * 100}%`;
    setText(this.rect.lastElementChild, `${roi.w} × ${roi.h}`);
    if (this.dirty) return;
    for (const k of ['w', 'h', 'x', 'y']) {
      const text = String(Math.round(roi[k]));
      if (this.inputs[k].value !== text) this.inputs[k].value = text;
    }
  }

  async #commit(settings, holdMs = 1500) {
    this.dirty = false;
    this.holdUntil = performance.now() + holdMs;
    this.#buttons();
    if (!await this.send(settings)) this.holdUntil = 0;
  }

  #applyInputs() {
    if (this.off || !this.roi) return;
    const v = {};
    for (const k of ['w', 'h', 'x', 'y']) {
      const n = parseFloat(this.inputs[k].value);
      v[k] = Number.isFinite(n) ? n : this.roi[k];
    }
    const w = clamp(snap(v.w, STEP.w), MIN, this.sensor.w);
    const h = clamp(snap(v.h, STEP.h), MIN, this.sensor.h);
    const next = { w, h, x: clamp(snap(v.x, 2), 0, this.sensor.w - w), y: clamp(snap(v.y, 2), 0, this.sensor.h - h) };
    this.dirty = false;
    const resized = w !== this.roi.w || h !== this.roi.h;
    this.#show(next);
    this.#commit(resized ? { width: w, height: h, offset_x: next.x, offset_y: next.y } : { offset_x: next.x, offset_y: next.y },
      resized ? 4000 : 1500);
  }

  // --------------------------------------------------------------- pointer
  #down(e) {
    if (this.off || !this.roi || this.drag || (e.pointerType === 'mouse' && e.button !== 0)) return;
    const b = this.rect.getBoundingClientRect();
    const reach = (x, y) => Math.hypot(e.clientX - x, e.clientY - y);
    const corners = [['nw', b.left, b.top], ['ne', b.right, b.top], ['sw', b.left, b.bottom], ['se', b.right, b.bottom]]
      .map(([name, x, y]) => [name, reach(x, y)]).sort((p, q) => p[1] - q[1]);
    const inside = e.clientX >= b.left && e.clientX <= b.right && e.clientY >= b.top && e.clientY <= b.bottom;
    // On a small rectangle keep the middle free for moving.
    const grab = inside ? Math.min(GRAB_PX, Math.min(b.width, b.height) / 3) : GRAB_PX;
    const mode = corners[0][1] <= grab ? corners[0][0] : inside ? 'move' : null;
    if (!mode) return;
    e.preventDefault();
    this.rect.focus({ preventScroll: true });
    this.area.setPointerCapture(e.pointerId);
    const a = this.area.getBoundingClientRect();
    this.dirty = false;
    this.drag = { id: e.pointerId, mode, x: e.clientX, y: e.clientY, from: { ...this.roi }, scale: this.sensor.w / a.width, sentAt: 0 };
    this.area.classList.add('dragging');
  }

  #move(e) {
    const d = this.drag;
    if (!d || e.pointerId !== d.id) return;
    const dx = (e.clientX - d.x) * d.scale;
    const dy = (e.clientY - d.y) * d.scale;
    const f = d.from;
    const S = this.sensor;
    if (d.mode === 'move') {
      this.#show({ w: f.w, h: f.h, x: clamp(snap(f.x + dx, 2), 0, S.w - f.w), y: clamp(snap(f.y + dy, 2), 0, S.h - f.h) });
      const now = performance.now();
      if (now - d.sentAt >= LIVE_MS) { d.sentAt = now; this.#commit({ offset_x: this.roi.x, offset_y: this.roi.y }); }
      return;
    }
    let { x, y, w, h } = f;
    if (d.mode.includes('e')) w = clamp(snap(f.w + dx, STEP.w), MIN, S.w - f.x);
    else { w = clamp(snap(f.w - dx, STEP.w), MIN, f.x + f.w); x = f.x + f.w - w; }
    if (d.mode.includes('s')) h = clamp(snap(f.h + dy, STEP.h), MIN, S.h - f.y);
    else { h = clamp(snap(f.h - dy, STEP.h), MIN, f.y + f.h); y = f.y + f.h - h; }
    this.#show({ x, y, w, h });
  }

  #finish(apply) {
    const d = this.drag;
    this.drag = null;
    this.area.classList.remove('dragging');
    const r = this.roi;
    if (!apply) { this.holdUntil = 0; if (this.server) this.#show(this.server); return; }
    if (d.mode === 'move') {
      if (r.x !== d.from.x || r.y !== d.from.y) this.#commit({ offset_x: r.x, offset_y: r.y });
    } else if (r.w !== d.from.w || r.h !== d.from.h) {
      this.#commit({ width: r.w, height: r.h, offset_x: r.x, offset_y: r.y }, 4000);
    }
  }

  #key(e) {
    const dir = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] }[e.key];
    if (!dir || this.off || !this.roi || this.drag) return;
    e.preventDefault();
    const step = e.shiftKey ? 32 : 4;
    const r = this.roi;
    this.#show({ ...r, x: clamp(r.x + dir[0] * step, 0, this.sensor.w - r.w), y: clamp(r.y + dir[1] * step, 0, this.sensor.h - r.h) });
    // Key repeat can be faster than the camera wants it; the last one counts.
    this.holdUntil = performance.now() + 1500;
    if (this.keyTimer) return;
    this.keyTimer = setTimeout(() => {
      this.keyTimer = 0;
      this.#commit({ offset_x: this.roi.x, offset_y: this.roi.y });
    }, LIVE_MS);
  }
}
