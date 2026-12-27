// Aim panel: mouse speed, where the launcher points, calibration by motion.

import { takesKeys } from './jog.js';
import { el, icon, setIcon, setText, setAttr, setDisabled, show, store, notice, fixed } from './ui.js';

const GRAB_PX = 40;        // starting this near the mark drags it, elsewhere it jumps there
const SOURCES = {
  guess: 'Guess. Aiming works, but the view may not turn exactly with the hand.',
  lens: 'From the lens in the configuration.',
  board: 'Measured with the checkerboard.',
  motion: 'Measured by moving.',
};
const STEP = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] };

export function setupAiming({ link, control, stage, hud, input, settings, host }) {
  // ------------------------------------------------------------ mouse speed
  const speed = el('input', { type: 'range', min: -20, max: 20, step: 1, 'aria-label': 'Aim speed' });
  const speedText = el('output');
  const drawSpeed = () => {
    setText(speedText, `${settings.sensitivity.toFixed(2)}×`);
    speed.setAttribute('aria-valuetext', speedText.textContent);
  };
  speed.value = String(Math.round(Math.log2(settings.sensitivity) * 10));
  speed.addEventListener('input', () => {
    settings.sensitivity = 2 ** (Number(speed.value) / 10);
    store('sensitivity', settings.sensitivity);
    drawSpeed();
  });
  drawSpeed();

  // ----------------------------------------------------------- launcher mark
  const move = el('button', { type: 'button', text: 'Move the mark', onclick: (e) => { e.currentTarget.blur(); begin(); } });
  const where = el('span', { class: 'dim' });
  const arrow = (key, name, turn) => {
    const svg = icon('arrow');
    svg.style.transform = `rotate(${turn}deg)`;
    return el('button', { type: 'button', class: `nudge ${name}`, 'aria-label': `Move ${name}`, onclick: () => nudge(key, 1) }, svg);
  };
  const use = el('button', { type: 'button', class: 'primary', text: 'Use this point', onclick: () => save() });
  const placing = el('div', { class: 'placing', role: 'group', 'aria-label': 'Launcher mark', hidden: true },
    el('p', { text: 'Shoot at a wall, then drag the mark on the picture to where the dart hit. Arrow keys: one pixel, with Shift ten.' }),
    el('div', { class: 'cross' }, arrow('ArrowUp', 'up', 0), arrow('ArrowLeft', 'left', -90), arrow('ArrowRight', 'right', 90), arrow('ArrowDown', 'down', 180)),
    el('div', { class: 'row' }, use,
      el('button', { type: 'button', text: 'Middle of the sensor', onclick: () => { hud.mark = { x: stage.lens.cx, y: stage.lens.cy }; render(); } }),
      el('button', { type: 'button', class: 'quiet', text: 'Cancel', onclick: () => leave() })));

  function put(p) {
    const r = stage.roi;
    hud.mark = { x: Math.max(r.x, Math.min(r.x + r.width - 1, p.x)), y: Math.max(r.y, Math.min(r.y + r.height - 1, p.y)) };
    render();
  }
  function nudge(key, step) {
    const [dx, dy] = STEP[key];
    if (hud.mark) put({ x: hud.mark.x + dx * step, y: hud.mark.y + dy * step });
  }
  // Anywhere on the page: while the mark is moved, the arrows do not steer.
  window.addEventListener('keydown', (e) => {
    if (!hud.mark || !STEP[e.key] || takesKeys(e.target)) return;
    e.preventDefault();
    nudge(e.key, e.shiftKey ? 10 : 1);
  });
  function begin() {
    if (!stage.lens) return;
    input.release();
    hud.mark = { ...stage.lens.crosshair };
    let grip = null;
    input.picker = {
      down(x, y) {
        const m = stage.toScreen(hud.mark);
        grip = Math.hypot(x - m.x, y - m.y) <= GRAB_PX ? { x: m.x - x, y: m.y - y } : { x: 0, y: 0 };
        this.move(x, y);
      },
      move(x, y) { if (grip) put(stage.toSensor(x + grip.x, y + grip.y)); },
      up() { grip = null; },
    };
    setAttr(document.documentElement, 'data-placing', true);
    render();
    placing.scrollIntoView({ block: 'nearest' });
  }
  function leave() {
    if (!hud.mark) return;
    hud.mark = null;
    input.picker = null;
    setAttr(document.documentElement, 'data-placing', false);
    if (link.state) render();
  }
  async function save() {
    const { x, y } = hud.mark;
    if (await control.request({ type: 'crosshair', camera: stage.camera?.name || 'right', x: Math.round(x * 10) / 10, y: Math.round(y * 10) / 10 }, 'Launcher mark')) {
      notice('Launcher mark saved.');
      leave();
    }
  }

  // ------------------------------------------------------------- calibration
  const known = el('p');
  const numbers = el('p', { class: 'dim' });
  const message = el('p', { class: 'said' });
  const step = (text) => {
    const svg = icon('off');
    return { svg, node: el('li', {}, svg, el('span', { text })) };
  };
  const steps = {
    arm: step('Arm the turret.'),
    pick: step('Click an object that stands still, some metres away.'),
    move: step('Steer so that it visits every corner of the picture.'),
  };
  const bar = (name) => {
    const fill = el('i');
    const value = el('span');
    return { fill, value, node: el('div', { class: 'range' }, el('span', { text: name }), el('div', { class: 'meter' }, fill), value) };
  };
  const ranges = { yaw: bar('Sideways'), pitch: bar('Up, down') };
  const samples = el('p', { class: 'dim' });
  const start = el('button', { type: 'button', text: 'Calibrate by moving', onclick: () => control.request({ type: 'calibrate', action: 'start', camera: stage.camera.name }, 'Calibration') });
  const finish = el('button', { type: 'button', class: 'primary', text: 'Finish', onclick: () => control.request({ type: 'calibrate', action: 'finish' }, 'Calibration') });
  const running = el('div', { class: 'running', hidden: true },
    el('ol', { class: 'steps' }, ...Object.values(steps).map((s) => s.node)), ranges.yaw.node, ranges.pitch.node, samples,
    el('div', { class: 'row' }, finish,
      el('button', { type: 'button', class: 'quiet', text: 'Cancel', onclick: () => control.request({ type: 'calibrate', action: 'cancel' }, 'Calibration') })));

  host.append(
    el('div', { class: 'field' }, el('label', {}, el('span', { text: 'Aim speed' }), speedText), speed),
    el('h3', { text: 'Launcher mark' }), el('div', { class: 'row' }, move, where), placing,
    el('h3', { text: 'Calibration' }), known, numbers, message, start, running,
    el('p', { class: 'dim' }, 'Most exact: ', el('code', { text: 'turret_calibrate' }), ' with a printed checkerboard, on the Pi.'));

  const mark = (s, done) => { setIcon(s.svg, done ? 'ok' : 'off'); setAttr(s.node, 'data-done', done); };

  function render() {
    const { calibration: c, track, vision } = link.state;
    const name = stage.camera?.name;
    const g = c?.cameras?.find((x) => x.camera === (name || 'right'));
    const point = hud.mark || stage.lens?.crosshair;
    const why = !link.live ? 'No connection' : control.other ? 'Another browser has control' : null;
    show(move, !hud.mark);
    show(placing, Boolean(hud.mark));
    setText(where, point ? `${fixed(point.x, 1)}, ${fixed(point.y, 1)}` : '');
    setDisabled(move, stage.lens ? why : 'Not known yet');
    setDisabled(use, why);

    show(known, Boolean(g));
    if (g) {
      setText(known, SOURCES[g.source] || g.source);
      setText(numbers, `Focal length ${fixed(g.fx, 0)} px${g.error_px ? `, error ${fixed(g.error_px, 2)} px` : ''}${g.mount_known ? ', tilt known' : ''}`);
    }
    const on = Boolean(c?.running);
    setText(message, c?.message || '');
    show(message, Boolean(c?.message));
    show(start, !on);
    setDisabled(start, why || (!name || !vision.streaming ? 'No picture' : !track?.enabled ? 'Tracking is turned off' : null));
    show(running, on);
    if (!on) return;
    const watching = track.state !== 'off';
    mark(steps.arm, control.armed);
    mark(steps.pick, watching);
    mark(steps.move, false);
    for (const axis of ['yaw', 'pitch']) {
      // Full: the object went all the way across the picture.
      const across = axis === 'yaw' ? stage.roi.width / g.fx : stage.roi.height / g.fy;
      const range = c[`${axis}_range`];
      ranges[axis].fill.style.width = `${Math.min(100, ((range * 2 * Math.PI) / across) * 125).toFixed(0)}%`;
      setText(ranges[axis].value, `${fixed(range * 360, 0)}°`);
    }
    setText(samples, `${c.samples} measurements`);
    setDisabled(finish, why);
  }
  return { render, leave };
}
