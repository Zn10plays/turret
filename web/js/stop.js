// STOP: works whatever else is going on. Sends the WebSocket disarm, and falls
// back to POST /api/stop until the turret is known to be out of "armed".

import { notice } from './ui.js';

const CONFIRM_MS = 300;
const RETRY_MS = 500;
const GIVE_UP_MS = 30000;

export class Stop {
  // captured(): the browser has the mouse, so Escape only gives it back.
  constructor(link, button, note, captured) {
    this.link = link;
    this.button = button;
    this.note = note;
    this.captured = captured;
    this.idleNote = note.textContent;
    this.pressedAt = 0;
    this.timer = 0;
    this.noteTimer = 0;

    // pointerdown, so it does not wait for the finger to lift; click covers
    // Enter, screen readers and scripts.
    button.addEventListener('pointerdown', () => { this.byPointer = performance.now(); this.press(); });
    button.addEventListener('click', () => {
      if (performance.now() - (this.byPointer || -1e9) > 1000) this.press();
      this.byPointer = 0;
    });
    // Capture phase on window: runs before anything on the page can swallow it.
    window.addEventListener('keydown', (e) => {
      if (!this.#isStopKey(e)) return;
      e.preventDefault();
      e.stopImmediatePropagation();
      if (!e.repeat) this.press(e.key);
    }, true);
    window.addEventListener('keyup', (e) => {
      // A button would otherwise be "clicked" when Space is let go.
      if (this.#isStopKey(e)) { e.preventDefault(); e.stopImmediatePropagation(); }
    }, true);
  }

  #isStopKey(e) {
    if (e.key === 'Escape') return !this.captured();
    if (e.code !== 'Space' && e.key !== ' ') return false;
    const t = e.target;
    const typing = t instanceof HTMLTextAreaElement || (t instanceof HTMLInputElement && t.type === 'text');
    return !typing;
  }

  press(key = '') {
    window.dispatchEvent(new CustomEvent('turret-stop', { detail: key }));  // keys, trigger and holds let go
    this.pressedAt = performance.now();
    this.accepted = false;
    this.warned = false;
    this.#say('Sending', 'busy');
    clearTimeout(this.timer);
    if (!this.link.send({ type: 'disarm' })) this.#post();
    this.timer = setTimeout(() => this.#check(), CONFIRM_MS);
  }

  #check() {
    const { link } = this;
    const fresh = link.live && link.lastStateAt > this.pressedAt;
    if (fresh ? link.state.motion.state !== 'armed' : this.accepted) {
      this.#say('Stopped', 'done', 2500);
      return;
    }
    const waited = performance.now() - this.pressedAt;
    if (waited > GIVE_UP_MS) {
      this.#say('Not confirmed', 'failed');
      return;
    }
    if (waited > 1200 && !this.warned) {
      this.warned = true;
      notice('STOP is not confirmed yet. Still trying.', 'error');
    }
    this.#say('Trying again', 'failed');
    this.#post();
    this.timer = setTimeout(() => this.#check(), RETRY_MS);
  }

  async #post() {
    if (this.posting) return;
    this.posting = true;
    const press = this.pressedAt;
    const abort = new AbortController();
    const timer = setTimeout(() => abort.abort(), 2000);
    try {
      const r = await this.link.backend.postStop(abort.signal);
      if (r.ok && press === this.pressedAt) this.accepted = true;
    } catch { /* #check tries again */ }
    clearTimeout(timer);
    this.posting = false;
  }

  #say(text, state, ms = 0) {
    this.note.textContent = text;
    this.button.dataset.state = state;
    clearTimeout(this.noteTimer);
    if (ms) this.noteTimer = setTimeout(() => {
      this.note.textContent = this.idleNote;
      delete this.button.dataset.state;
    }, ms);
  }
}
