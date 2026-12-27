// The view and what is drawn over it: crosshair, target box, the two scales, and
// the state in the corner and on the frame.
//
// As in a shooter the crosshair stays in the middle and the hand turns the view:
// see View in aim.js. That happens with every image of the screen; the rest
// follows the state.

import { $, el, setText, setAttr, show } from './ui.js';
import { View } from './aim.js';

const BEHIND_PX = 14;        // the turret's own mark is shown from this far beside the crosshair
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
    this.view = new View();
    this.yaw = buildScale($('yaw'), false);
    this.pitch = buildScale($('pitch'), true);
    this.handAt = -1e9;          // the hand last moved the aim
    this.tookOver = false;       // from the tracker, which doesn't know yet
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
    show($('yaw'), yaw.online);
    show($('pitch'), pitch.online);
    if (yaw.online && pitch.online && state === 'armed') this.aim.report(s.motion, performance.now(), link.rtt);
    else this.aim.reset();
  }

  #firing() {
    // The colour shows what the launcher does; the mark also what is pressed.
    const running = this.link.live && this.link.state.motion.trigger?.duty > 0;
    setAttr(document.documentElement, 'data-firing', running);
    setAttr($('launcher'), 'data-pressed', this.trigger.pressed || running);
  }

  // What the crosshair is on, sensor pixels in the picture on the screen.
  get aimed() {
    const { lens, anchor, rest } = this.stage;
    return lens && anchor ? { x: anchor.x + lens.crosshair.x - rest.x, y: anchor.y + lens.crosshair.y - rest.y } : null;
  }

  // The hand steers, not the keys, the tracker or somebody else.
  get #free() {
    const { control, link } = this;
    if (!control.armed || control.other || control.yielded || this.mark) return false;
    if (link.state.track?.steering && !this.tookOver) return false;
    return ['yaw', 'pitch'].every((k) => ['aim', 'hold'].includes(control.motion[k].control));
  }

  #put(node, p, more = '') {
    const to = `translate(${p.x.toFixed(1)}px, ${p.y.toFixed(1)}px)${more}`;
    if (node.style.transform !== to) node.style.transform = to;
  }

  #draw(now) {
    const dt = Math.min(100, now - this.last);
    this.last = now;
    const { stage, link, control, aim } = this;
    const { lens } = stage;
    const s = link.state;
    show($('marks'), Boolean(link.live && lens));
    if (!link.live || !lens) return;
    aim.ease(dt);

    const { seen, roi, rest } = stage;
    const { yaw, pitch } = s.motion;
    const free = this.#free;
    stage.layout(this.view.update({ lens, roi, rest, aim, seen, free, dtMs: dt, resting: now - this.handAt, speed: Math.hypot(yaw.velocity, pitch.velocity) }));
    const at = seen || { yaw: yaw.position, pitch: pitch.position };
    moveScale(this.yaw, free ? aim.yaw : at.yaw, at.yaw, yaw);
    moveScale(this.pitch, free ? aim.pitch : at.pitch, at.pitch, pitch);

    const middle = stage.toScreen(this.mark || this.aimed);
    this.#put($('launcher'), middle);
    // The turret needs a moment to turn: until then shots go here.
    const real = stage.toScreen(lens.crosshair);
    const behind = free && Boolean(seen) && Math.hypot(real.x - middle.x, real.y - middle.y) > BEHIND_PX;
    show($('behind'), behind);
    if (behind) this.#put($('behind'), real);
    this.#box(s);
  }

  #box(s) {
    const b = this.mark || !s.track || s.track.state === 'off' ? null : this.stage.video?.note?.box;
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
