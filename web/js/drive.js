// Drive section: control, arming, sticks, position and go-to.

import { $, el, setText, setDisabled, setSwitch, show, notice, report, confirmIn, deg, fixed } from './ui.js';
import { Jog } from './jog.js';
import { setupHold } from './hold.js';

const AXES = ['yaw', 'pitch'];
const ROWS = [
  ['Position', (a) => `${deg(a.position)}  (${fixed(a.position, 3)} rev)`],
  ['Target', (a) => deg(a.target)],
  ['Velocity', (a) => `${deg(a.velocity)}/s`],
  ['Commanded', (a) => `${deg(a.command_velocity)}/s`],
  ['Torque', (a) => `${fixed(a.torque, 2)} Nm`],
  ['Temperature', (a) => `${fixed(a.temperature, 0)} °C`],
  ['Voltage', (a) => `${fixed(a.voltage, 1)} V`],
  ['Doing', (a) => ({ hold: 'Holding', vel: 'Moving', goto: 'Going to target' })[a.control] || a.control],
  ['Motor', (a) => (!a.online ? 'No reply' : a.motor_fault ? `Fault ${a.motor_fault}` : `OK (mode ${a.motor_mode})`)],
];

export function setupDrive(link) {
  const jog = new Jog(link, $('sticks'));
  const readouts = {};
  const cells = {};
  // After "Drive from here" while the PS4 is the active source: lets the
  // sticks through, so that moving one makes the browser the source again.
  let override = false;
  let wasMine = false;
  let releasing = false;
  let lastSource = 'none';
  let pending = null;          // go-to position chosen but not sent, degrees

  for (const axis of AXES) {
    const r = {
      value: el('strong', { text: '-' }), speed: el('span', { class: 'speed', text: '' }),
      bar: el('div', { class: 'bar' }), min: el('span'), max: el('span'),
      mark: el('i', { class: 'mark' }), target: el('i', { class: 'target' }),
    };
    r.bar.append(r.target, r.mark);
    readouts[axis] = r;
    $('readouts').append(el('div', { class: 'readout' },
      el('div', { class: 'line' }, el('span', { class: 'name', text: axis === 'yaw' ? 'Yaw' : 'Pitch' }), r.value, r.speed),
      r.bar, el('div', { class: 'ends' }, r.min, r.max)));
  }

  $('axes').append(el('thead', {}, el('tr', {}, el('td'), el('th', { scope: 'col', text: 'Yaw' }), el('th', { scope: 'col', text: 'Pitch' }))));
  const body = el('tbody');
  for (const [name] of ROWS) {
    cells[name] = { yaw: el('td', { text: '-' }), pitch: el('td', { text: '-' }) };
    body.append(el('tr', {}, el('th', { scope: 'row', text: name }), cells[name].yaw, cells[name].pitch));
  }
  $('axes').append(body);

  // ---------------------------------------------------------------- reasons
  const mine = () => Boolean(link.live && link.state.control.yours);

  // Why the gimbal cannot be moved from here, most basic reason first.
  function blocked({ forArm = false } = {}) {
    if (!link.live) return 'No connection.';
    const m = link.state.motion;
    if (m.state === 'unavailable') return 'Motors unavailable. Still trying to reach them.';
    if (m.state === 'on_loan') return `Motors are on loan to ${m.loaned_to || 'another program'}.`;
    if (!link.state.control.yours) return link.state.control.holder ? 'Another browser has control.' : 'Take control first.';
    if (forArm && m.confirm_position) return 'Check the position first.';
    if (forArm) return m.state === 'armed' ? 'Already armed.' : null;
    if (m.state === 'fault') return 'Stopped by a fault. Clear it, or hold Arm to arm again.';
    if (m.confirm_position) return 'Check the position first.';
    if (m.state !== 'armed') return 'Not armed. Hold Arm for one second.';
    if (otherDriver(m) && !override) return `${m.source === 'ps4' ? 'The PS4 controller' : 'The tracker'} is driving.`;
    return null;
  }
  const otherDriver = (m) => m.source === 'ps4' || m.source === 'tracker';

  // ---------------------------------------------------------------- control
  $('control-btn').addEventListener('click', async () => {
    const c = link.state?.control;
    if (!c) return;
    if (c.yours && otherDriver(link.state.motion) && !override) {
      if (await report(link.request({ type: 'acquire', force: false }), 'Take control')) override = true;
    } else if (c.yours) {
      jog.zero();
      releasing = true;
      if (!await report(link.request({ type: 'release' }), 'Release')) releasing = false;
    } else if (!c.holder) {
      report(link.request({ type: 'acquire', force: false }), 'Take control');
    } else {
      const yes = await confirmIn($('control-confirm'), {
        lines: ['Another browser is in control. Taking over stops whatever it is doing.'], yes: 'Take over' });
      if (yes) report(link.request({ type: 'acquire', force: true }), 'Take over');
    }
  });

  setupHold($('arm'), {
    why: () => blocked({ forArm: true }),
    done: () => report(link.request({ type: 'arm' }), 'Arm'),
  });
  $('home').addEventListener('click', () => report(link.request({ type: 'home' }), 'Home'));

  // The values go along, so that what is confirmed is what was on the screen.
  $('position-ok').addEventListener('click', () => {
    const { yaw, pitch } = link.state.motion;
    report(link.request({ type: 'confirm_position', yaw: yaw.position, pitch: pitch.position }), 'Confirm position');
  });

  // Disarm is what clears a fault on the server; it needs no control.
  $('clear-fault').addEventListener('click', () => report(link.request({ type: 'disarm' }), 'Clear fault'));

  const setFine = (on) => {
    jog.fine = on;
    setSwitch($('fine'), on);
    $('fine').querySelector('b').textContent = on ? 'on' : 'off';
  };
  $('fine').addEventListener('click', () => setFine(!jog.fine));
  jog.onFineKey = () => setFine(!jog.fine);

  // ------------------------------------------------------------------ go to
  const pad = $('pad');
  const p = {
    zeroX: el('i', { class: 'zero x' }), zeroY: el('i', { class: 'zero y' }),
    target: el('i', { class: 'target' }), dot: el('i', { class: 'dot' }), pick: el('i', { class: 'pick', hidden: true }),
    top: el('span', { class: 'lab top' }), bottom: el('span', { class: 'lab bottom' }),
    left: el('span', { class: 'lab left' }), right: el('span', { class: 'lab right' }),
  };
  pad.append(...Object.values(p));
  const yawIn = $('goto-yaw');
  const pitchIn = $('goto-pitch');

  const limits = (axis) => {
    const a = link.state?.motion[axis];
    return a && Number.isFinite(a.min) && a.max > a.min ? [a.min, a.max] : [-0.5, 0.5];
  };
  const fraction = (axis, rev) => {
    const [lo, hi] = limits(axis);
    return Math.max(0, Math.min(1, (rev - lo) / (hi - lo)));
  };
  const place = (node, yaw, pitch) => {
    node.style.left = `${fraction('yaw', yaw) * 100}%`;
    node.style.top = `${(1 - fraction('pitch', pitch)) * 100}%`;
  };

  function readPending() {
    const y = parseFloat(yawIn.value);
    const q = parseFloat(pitchIn.value);
    pending = Number.isFinite(y) && Number.isFinite(q) ? { yaw: y, pitch: q } : null;
    renderGoto();
  }
  function setPending(value) {
    yawIn.value = value ? value.yaw.toFixed(1) : '';
    pitchIn.value = value ? value.pitch.toFixed(1) : '';
    readPending();
  }
  function outside() {
    if (!pending) return false;
    return AXES.some((a) => { const [lo, hi] = limits(a); return pending[a] < lo * 360 - 0.05 || pending[a] > hi * 360 + 0.05; });
  }
  function renderGoto() {
    show(p.pick, Boolean(pending));
    if (pending) place(p.pick, pending.yaw / 360, pending.pitch / 360);
    const why = blocked() || (!pending ? 'Choose a position first.' : outside() ? 'Outside the travel limits.' : null);
    setDisabled($('goto-btn'), why);
    setDisabled($('goto-clear'), yawIn.value || pitchIn.value ? null : 'Nothing to clear.');
    setText($('goto-hint'), !pending ? 'Click the square to choose a position, then press Go to.'
      : why || 'Not moving yet. Press Go to to move there.');
  }
  pad.addEventListener('click', (e) => {
    const b = pad.getBoundingClientRect();
    const [y0, y1] = limits('yaw');
    const [p0, p1] = limits('pitch');
    const fx = Math.max(0, Math.min(1, (e.clientX - b.left) / b.width));
    const fy = Math.max(0, Math.min(1, (e.clientY - b.top) / b.height));
    setPending({ yaw: (y0 + fx * (y1 - y0)) * 360, pitch: (p1 - fy * (p1 - p0)) * 360 });
  });
  yawIn.addEventListener('input', readPending);
  pitchIn.addEventListener('input', readPending);
  $('goto-clear').addEventListener('click', () => setPending(null));
  $('goto-form').addEventListener('submit', async (e) => {
    e.preventDefault();
    if (blocked() || !pending || outside()) return;
    const to = pending;
    if (await report(link.request({ type: 'goto', yaw: to.yaw / 360, pitch: to.pitch / 360 }), 'Go to') && pending === to) setPending(null);
  });

  // ----------------------------------------------------------------- render
  function render() {
    const s = link.state;
    const isMine = mine();
    if (wasMine && !isMine && link.live && !releasing) {
      notice(s.control.holder ? 'Another browser took control.' : 'This browser no longer has control.', 'error');
    }
    if (link.live) { if (!isMine) releasing = false; wasMine = isMine; }
    const source = s?.motion.source || 'none';
    // A stick on the PS4 always wins: forget the override as soon as it does.
    if (!isMine || (source !== lastSource && lastSource === 'web')) override = false;
    lastSource = source;

    const why = blocked();
    jog.setEnabled(!why);
    $('sticks').classList.toggle('disabled', Boolean(why));
    setText($('block'), why || (jog.mustRelease ? 'Release the stick or key first, then drive.' : '') || (override && otherDriver(s.motion) ? 'Move a stick to take over. The PS4 has priority while its sticks move.' : ''));
    const armWhy = blocked({ forArm: true });
    setDisabled($('arm'), armWhy);
    setText($('arm').querySelector('.label'), link.live && s.motion.state === 'armed' ? 'Armed' : 'Hold to arm');
    setDisabled($('home'), why);
    const fault = link.live && s.motion.state === 'fault';
    show($('clear-fault'), fault);
    show($('home'), !fault);
    renderGoto();
    const check = Boolean(link.live && s.motion.confirm_position && s.motion.yaw.online && s.motion.pitch.online);
    show($('position-check'), check);
    if (check) {
      setText($('position-why'), `${s.motion.confirm_position}.`);
      setText($('position-seen'), `yaw ${deg(s.motion.yaw.position)}, pitch ${deg(s.motion.pitch.position)}`);
      setDisabled($('position-ok'), isMine ? null : 'Take control first.');
    }

    const btn = $('control-btn');
    btn.disabled = !link.live;
    if (!s) return;
    const c = s.control;
    const other = otherDriver(s.motion) && !override;
    setText($('control-text'), !link.live ? 'Control unknown' : c.yours ? 'You have control'
      : c.holder ? 'Another browser has control' : 'No browser has control');
    setText(btn, c.yours ? (other ? 'Drive from here' : 'Release') : c.holder ? 'Take over' : 'Take control');
    btn.classList.toggle('primary', !c.yours);
    if (!link.live) return;     // readings stay frozen (and are greyed out)

    for (const axis of AXES) {
      const a = s.motion[axis];
      if (!a || a.position === undefined) continue;
      const r = readouts[axis];
      const known = a.online;
      setText(r.value, known ? deg(a.position) : 'No reply');
      setText(r.speed, known ? `${deg(a.velocity)}/s` : '');
      const [lo, hi] = limits(axis);
      setText(r.min, `${fixed(lo * 360, 0)}°`);
      setText(r.max, `${fixed(hi * 360, 0)}°`);
      r.mark.style.left = `${fraction(axis, a.position) * 100}%`;
      r.target.style.left = `${fraction(axis, a.target) * 100}%`;
      show(r.mark, known);
      show(r.target, known && s.motion.state === 'armed');
      for (const [name, f] of ROWS) setText(cells[name][axis], known || name === 'Motor' ? f(a) : '-');
    }
    const { yaw, pitch } = s.motion;
    const both = yaw.online && pitch.online;
    show(p.dot, both);
    show(p.target, both && s.motion.state === 'armed');
    place(p.dot, yaw.position, pitch.position);
    place(p.target, yaw.target, pitch.target);
    place(p.zeroX, 0, 0);
    place(p.zeroY, 0, 0);
    setText(p.left, `${fixed(limits('yaw')[0] * 360, 0)}°`);
    setText(p.right, `${fixed(limits('yaw')[1] * 360, 0)}°`);
    setText(p.bottom, `${fixed(limits('pitch')[0] * 360, 0)}°`);
    setText(p.top, `${fixed(limits('pitch')[1] * 360, 0)}°`);
  }
  render();
  return { render };
}
