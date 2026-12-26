// The one line that says what is wrong and offers the way out, and the check
// of the position before arming. Nothing is shown while all is well.

import { $, capital, el, setText, setAttr, show, report } from './ui.js';
import { setupHold } from './hold.js';

const SAY_MS = 3500;

export class Alerts {
  constructor({ link, control, stage, on }) {
    Object.assign(this, { link, control, stage, on });
    this.networkHint = '';
    this.said = '';
    this.sayTimer = 0;
    this.action = null;
    this.checking = false;
    $('line-action').addEventListener('click', () => this.action?.());
    setInterval(() => this.render(), 1000);       // the age of the last state

    $('check-later').addEventListener('click', () => { this.checking = false; this.render(); });
    // The values go along, so that what is confirmed is what was on the screen.
    this.hold = setupHold($('check-ok'), {
      why: () => (!this.#checkable() ? 'Not possible now.' : control.other ? 'Another browser has control.' : null),
      refused: (why) => this.say(why),
      done: () => {
        const { yaw, pitch } = link.state.motion;
        control.request({ type: 'confirm_position', yaw: yaw.position, pitch: pitch.position }, 'Confirm position');
      },
    });
  }

  // A short answer to something that was just tried.
  say(text) {
    this.said = capital(text);
    clearTimeout(this.sayTimer);
    this.sayTimer = setTimeout(() => { this.said = ''; this.render(); }, SAY_MS);
    this.render();
  }
  check() { this.checking = true; this.render(); }

  // [kind, text, button, what it does, whether it keeps the gimbal from being
  // moved], the most basic problem first.
  #problem() {
    const { link, control, stage } = this;
    if (link.phase === 'lost') {
      const age = Math.round((performance.now() - link.lastStateAt) / 1000);
      return ['bad', `Connection lost ${age} s ago. Trying again. ${this.networkHint}`.trim()];
    }
    if (!link.live) return this.networkHint ? ['bad', this.networkHint] : ['info', 'Waiting for the turret.'];
    const { motion: m, vision: v } = link.state;
    if (m.state === 'unavailable') return ['bad', `The motors do not answer${m.fault ? `: ${m.fault}` : ''}. Trying again.`];
    if (m.state === 'on_loan') return ['info', `The motors are lent to ${m.loaned_to || 'another program'} until it ends.`];
    if (m.state === 'fault') return ['bad', m.fault || 'Stopped by a fault', 'Clear', () => report(link.request({ type: 'disarm' }), 'Clear fault'), true];
    if (control.other) return ['info', 'Another browser has control.', 'Take over', () => control.takeOver(), true];
    if (m.confirm_position) return ['info', 'The position must be checked before arming.', 'Check', () => this.check(), true];
    if (control.yielded) return ['info', 'The PS4 controller is steering.', 'Steer from here', () => { control.resume(); this.render(); }, true];
    if (v.loaned_to) return ['info', `The cameras are lent to ${v.loaned_to} until it ends.`];
    if (!v.enabled) return ['info', 'Cameras are turned off in the configuration.'];
    const c = stage.camera;
    if (!c) return ['info', 'No camera connected.'];
    if (c.state === 'error') return ['bad', `Camera: ${c.error || 'error'}`];
    if (!v.streaming) return ['info', 'The camera is off.', 'Switch on', () => report(link.request({ type: 'stream', on: true }), 'Cameras')];
    if (c.state !== 'streaming') return ['info', 'The camera is starting.'];
    if (stage.video?.problem) return ['bad', stage.video.problem];
    if (m.fault) return ['info', m.fault, 'OK', () => report(link.request({ type: 'disarm' }), 'Clear')];
    return null;
  }

  #checkable() {
    const m = this.control.motion;
    return Boolean(this.link.live && m.confirm_position && m.yaw.online && m.pitch.online);
  }

  // The tracker tells why it refused or gave up a target.
  #tracker() {
    const message = this.link.state?.track?.message || '';
    if (message && this.trackMessage !== undefined && message !== this.trackMessage) this.say(message);
    this.trackMessage = message;
  }

  update() { this.#tracker(); this.render(); }

  render() {
    const checkable = this.#checkable();
    if (!checkable) this.checking = false;
    const problem = this.checking ? null : this.#problem();
    const shown = this.said && !problem?.[4] ? ['info', this.said] : problem;
    show($('line'), Boolean(shown));
    if (shown) {
      const [kind, text, button, action] = shown;
      setAttr($('line'), 'data-kind', kind);
      setText($('line-text'), text);
      this.action = action || null;
      show($('line-action'), Boolean(button));
      if (button) setText($('line-action'), button);
    }
    show($('check'), this.checking);
    if (this.checking) this.#renderCheck(this.control.motion);
  }

  #renderCheck(m) {
    setText($('check-why'), `${m.confirm_position.replace(/\.$/, '')}.`);
    for (const axis of ['yaw', 'pitch']) {
      const { position, min, max } = m[axis];
      setText($(`check-${axis}`), `${(position * 360).toFixed(1)}°`);
      // Yaw as seen from above with straight ahead at the top, pitch from the
      // side with straight ahead on the right.
      const zero = axis === 'yaw' ? 0 : 90;
      const sign = axis === 'yaw' ? 1 : -1;
      $(`dial-${axis}`).setAttribute('transform', `rotate(${(zero + sign * position * 360).toFixed(1)} 32 32)`);
      setAttr($(`check-${axis}`), 'title', `limits ${Math.round(min * 360)}° to ${Math.round(max * 360)}°`);
    }
  }
}

// Keys worth knowing right now; each goes away once it was used.
export class Hints {
  constructor(used, save) {
    this.used = new Set(used);
    this.save = save;
    this.key = '';
  }
  use(what) {
    if (this.used.has(what)) return;
    this.used.add(what);
    this.save([...this.used]);
  }
  render({ touch, captured, armed, live, quiet }) {
    const all = !live || quiet ? []
      : touch ? [armed && ['Drag', 'aim', 'move']]
      : captured && armed ? [['Left', 'fire', 'fire'], ['Right', 'follow a target', 'track'], ['Shift', 'precise', 'slow'], ['Esc', 'free the mouse', 'free']]
      : [!captured && ['Click', 'steer with the mouse', 'capture']];
    const list = all.filter((h) => h && !this.used.has(h[2]));
    const key = list.map((h) => h[2]).join();
    if (key === this.key) return;
    this.key = key;
    show($('hints'), list.length > 0);
    $('hints').replaceChildren(...list.map(([k, text]) => el('span', {}, el('kbd', { text: k }), text)),
      ...(touch ? [] : [el('span', {}, el('kbd', { text: '?' }), 'all keys')]));
  }
}
