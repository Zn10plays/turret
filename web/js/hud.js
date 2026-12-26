// What is drawn over the picture: launcher mark, aim reticle, target box, the
// two scales, and the state in the corner and on the frame. The marks move with every
// frame of the screen; the rest follows the state.

import { $, el, setText, setAttr, show } from './ui.js';
import { History, Metronome } from './aim.js';

const STATE_MS = 100;
const VIDEO_LAG_MS = 100;    // the picture is about this old when it is shown
const EDGE = { side: 72, top: 150, bottom: 72 };   // an aim point out of sight is shown this far from the window's edge
const PX_PER_DEG = 3;
const WORDS = { unavailable: 'No motors', safe: 'Safe', armed: 'Armed', fault: 'Fault', on_loan: 'Lent' };

function buildScale(node, vertical) {
  const strip = el('div', { class: 'strip' });
  const at = (deg) => (vertical ? 'top' : 'left') + `:${(vertical ? -deg : deg) * PX_PER_DEG}px`;
  for (let d = -180; d <= 180; d += 10) {
    const big = d % 30 === 0;
    strip.append(el('i', { class: d === 0 ? 'zero' : big ? 'big' : '', style: at(d) }));
    if (big) strip.append(el('b', { text: String(Math.abs(d)), style: at(d) }));
  }
  const walls = [el('u'), el('u')];
  const aim = el('i', { class: 'aim' });
  strip.append(...walls, aim);
  const value = el('span', { class: 'value' });
  node.append(el('div', { class: 'window' }, strip), value);
  return { node, strip, walls, aim, value, vertical };
}

function moveScale(s, position, target, axis) {
  const px = (rev) => (s.vertical ? -rev : rev) * 360 * PX_PER_DEG;
  const shift = (v) => (s.vertical ? `translateY(${v.toFixed(1)}px)` : `translateX(${v.toFixed(1)}px)`);
  const to = shift(-px(position));
  if (s.strip.style.transform !== to) s.strip.style.transform = to;
  s.aim.style.transform = shift(px(target));
  setText(s.value, `${Math.round(position * 360) || 0}°`);
  const [low, high] = s.walls;
  const key = `${axis.min}|${axis.max}`;
  if (s.key === key) return;
  s.key = key;
  // From each limit outwards.
  low.style.transform = shift(px(axis.min) - (s.vertical ? 0 : 400));
  high.style.transform = shift(px(axis.max) - (s.vertical ? 400 : 0));
}

export class Hud {
  constructor({ link, control, stage, aim, trigger }) {
    Object.assign(this, { link, control, stage, aim, trigger });
    this.poses = new History();
    this.boxes = new History();
    this.clock = new Metronome(STATE_MS);
    this.yaw = buildScale($('yaw'), false);
    this.pitch = buildScale($('pitch'), true);
    this.seen = null;            // pose of the gimbal in the picture on the screen
    this.active = false;         // the mouse is captured or a finger is down
    this.last = performance.now();
    trigger.addEventListener('change', () => this.#firing());
    const frame = (now) => { this.#draw(now); requestAnimationFrame(frame); };
    requestAnimationFrame(frame);
  }

  // A state arrived.
  update() {
    const { link, control } = this;
    const s = link.state;
    const known = link.live && WORDS[s.motion.state] !== undefined;
    const state = known ? s.motion.state : 'offline';
    this.#firing();
    setAttr(document.documentElement, 'data-state', state);
    setText($('state-word'), known ? (s.motion.trigger?.duty > 0 ? 'Firing' : WORDS[state]) : link.phase === 'connecting' ? 'Connecting' : 'Offline');
    const ready = known && (state === 'safe' || state === 'fault') && !control.other;
    setText($('state-hint'), !ready ? '' : s.motion.confirm_position ? 'check position' : 'hold to arm');
    show($('state-hint'), ready);
    show($('state-key'), ready && !s.motion.confirm_position);

    if (!link.live) { show($('yaw'), false); show($('pitch'), false); return; }
    const { yaw, pitch } = s.motion;
    const now = performance.now();
    const at = this.clock.tick(now);
    const online = yaw.online && pitch.online;
    show($('yaw'), yaw.online);
    show($('pitch'), pitch.online);
    if (online) this.poses.add(at, [yaw.position, pitch.position], [yaw.velocity, pitch.velocity]);
    else this.poses.clear();
    if (online && state === 'armed') this.aim.report(s.motion, now, link.rtt);
    else this.aim.reset();

    const t = s.track;
    if (!t || t.state === 'off' || t.camera !== this.stage.camera?.name) this.boxes.clear();
    else this.boxes.add(at - (t.latency_ms || 0), [t.x, t.y, t.width, t.height]);
  }

  #firing() {
    // The colour shows what the launcher does; the mark also what is pressed.
    const running = this.link.live && this.link.state.motion.trigger?.duty > 0;
    setAttr(document.documentElement, 'data-firing', running);
    setAttr($('launcher'), 'data-pressed', this.trigger.pressed || running);
  }

  // Where the aim reticle is, sensor pixels; the launcher mark if there is none.
  get reticle() {
    const { lens } = this.stage;
    if (!lens) return null;
    if (!this.control.armed || !this.seen) return lens.crosshair;
    return lens.markOf(this.aim, this.seen) || lens.crosshair;
  }

  #put(node, p, turned = '') {
    const to = `translate(${p.x.toFixed(1)}px, ${p.y.toFixed(1)}px)${turned}`;
    if (node.style.transform !== to) node.style.transform = to;
  }

  #draw(now) {
    const dt = Math.min(100, now - this.last);
    this.last = now;
    const { stage, link, control } = this;
    const { lens } = stage;
    const s = link.state;
    show($('marks'), Boolean(link.live && lens));
    if (!link.live || !lens) return;
    this.aim.ease(dt);

    const then = now - VIDEO_LAG_MS;
    const pose = this.poses.read(then);
    this.seen = pose ? { yaw: pose[0], pitch: pose[1] } : null;
    if (pose) {
      const ahead = control.armed;
      moveScale(this.yaw, pose[0], ahead ? this.aim.yaw : pose[0], s.motion.yaw);
      moveScale(this.pitch, pose[1], ahead ? this.aim.pitch : pose[1], s.motion.pitch);
    }

    const centre = stage.toScreen(this.mark || lens.crosshair);
    this.#put($('launcher'), centre);

    // While the tracker steers, the box says where it is going.
    const steered = s.track?.steering && link.live;
    const free = control.armed && this.seen && !steered && !control.other && !control.yielded && !this.mark;
    show($('reticle'), Boolean(free));
    show($('edge'), false);
    if (free) {
      const p = stage.toScreen(this.reticle);
      // Below a few pixels it is only noise in the readings.
      const dx = p.x - centre.x;
      const dy = p.y - centre.y;
      const part = Math.max(0, Math.min(1, (Math.hypot(dx, dy) - 1) / 3));
      p.x = centre.x + dx * part;
      p.y = centre.y + dy * part;
      const a = stage.area;
      const q = { x: Math.max(a.left + EDGE.side, Math.min(a.left + a.width - EDGE.side, p.x)), y: Math.max(a.top + EDGE.top, Math.min(a.top + a.height - EDGE.bottom, p.y)) };
      const out = p.x < a.left || p.y < a.top || p.x > a.left + a.width || p.y > a.top + a.height;
      show($('edge'), out);
      show($('reticle'), !out);
      if (out) this.#put($('edge'), q, ` rotate(${Math.atan2(p.y - q.y, p.x - q.x).toFixed(3)}rad)`);
      else this.#put($('reticle'), p);
    }
    this.#box(s, then);
  }

  #box(s, then) {
    const b = this.link.live && !this.mark ? this.boxes.read(then) : null;
    show($('box'), Boolean(b));
    if (!b) return;
    const [x, y, w, h] = b;
    const c = this.stage.toScreen({ x, y });
    const k = this.stage.place.scale;
    const node = $('box');
    const width = `${Math.max(28, w * k + 12).toFixed(1)}px`;
    const height = `${Math.max(28, h * k + 12).toFixed(1)}px`;
    if (node.style.width !== width) node.style.width = width;
    if (node.style.height !== height) node.style.height = height;
    this.#put(node, c, ' translate(-50%, -50%)');
    setAttr(node, 'data-look', s.track.state);
    setAttr(node, 'data-steering', s.track.steering);
    setText(node.lastElementChild, { coast: 'lost', reacquire: 'searching' }[s.track.state] || '');
  }
}
