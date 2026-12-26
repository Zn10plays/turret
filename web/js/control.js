// Who is in control, and why something cannot be done from here right now.
//
// Control is taken by itself with the first action. Only somebody else having
// it needs a decision: another browser, or the PS4 controller.

import { report } from './ui.js';

const ASKED_MS = 700;      // the state needs a moment to show what we asked for

export class Control {
  constructor(link) {
    this.link = link;
    this.askedAt = -1e9;
    this.yielded = false;   // the controller steers; wait until told otherwise
    this.source = 'none';
    document.addEventListener('visibilitychange', () => {
      // Out of sight and nothing running: leave it to others.
      if (document.hidden && this.mine && this.motion.state !== 'armed') link.send({ type: 'release' });
    });
  }

  get motion() { return this.link.state?.motion; }
  get mine() { return Boolean(this.link.live && this.link.state.control.yours); }
  get other() { return Boolean(this.link.live && this.link.state.control.holder && !this.mine && performance.now() - this.askedAt > ASKED_MS); }
  get armed() { return this.link.live && this.motion.state === 'armed'; }
  get calibrating() { return this.link.state?.calibration?.running || ''; }

  // Called for every state.
  update() {
    const source = this.motion?.source || 'none';
    if (source !== 'ps4') this.yielded = false;
    else if (this.source !== 'ps4') this.yielded = true;
    this.source = source;
  }
  resume() { this.yielded = false; }

  // Before sending something that needs control.
  take() {
    if (!this.link.live || this.other) return false;
    const now = performance.now();
    if (!this.mine && now - this.askedAt > ASKED_MS) {
      this.askedAt = now;
      this.link.send({ type: 'acquire', force: false });
    }
    return true;
  }
  async takeOver() {
    if (await report(this.link.request({ type: 'acquire', force: true }), 'Take over')) this.askedAt = performance.now();
  }
  request(message, what) {
    this.take();
    return report(this.link.request(message), what);
  }

  // Why the gimbal cannot be armed from here, or null.
  whyNotArm() {
    if (!this.link.live) return 'No connection.';
    const m = this.motion;
    if (m.state === 'unavailable') return 'The motors do not answer.';
    if (m.state === 'on_loan') return `The motors are lent to ${m.loaned_to || 'another program'}.`;
    if (this.other) return 'Another browser has control.';
    if (m.state === 'armed') return 'Already armed.';
    if (m.confirm_position) return 'Check the position first.';
    return null;
  }
  // Why it cannot be moved from here, or null.
  whyNotMove() {
    if (this.armed && !this.other) return this.yielded ? 'The controller is steering.' : null;
    const why = this.whyNotArm();
    return why || (this.motion.state === 'fault' ? 'Stopped by a fault.' : this.#armHint());
  }
  #armHint() {
    return document.documentElement.dataset.thumbs === undefined ? 'Not armed. Hold E for a second.' : 'Not armed. Hold the button at the top left.';
  }
}
