// The trigger of the launcher. Pressed only while a person holds the button:
// every way of losing sight of that button lets go, and the server lets go by
// itself when the messages stop.

const REPEAT_MS = 100;

export class Trigger extends EventTarget {
  constructor(link, control) {
    super();
    this.link = link;
    this.control = control;
    this.timer = 0;
    for (const type of ['blur', 'pagehide', 'turret-stop']) window.addEventListener(type, () => this.release());
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.release(); });
    link.addEventListener('state', () => { if (this.pressed && this.why()) this.release(); });
  }

  get pressed() { return this.timer !== 0; }

  // Why it does nothing now, or null.
  why() {
    const move = this.control.whyNotMove();
    if (move) return move;
    if (this.control.calibrating) return 'No firing while calibrating.';
    const t = this.link.state.motion.trigger;
    if (!t?.available) return `The trigger is not available${t?.error ? `: ${t.error}` : '.'}`;
    return null;
  }

  // Returns why not, or null.
  press() {
    const why = this.why();
    if (why || this.pressed) return why;
    this.control.take();
    this.#send(1);
    this.timer = setInterval(() => this.#send(1), REPEAT_MS);
    this.dispatchEvent(new Event('change'));
    return null;
  }
  release() {
    if (!this.pressed) return;
    clearInterval(this.timer);
    this.timer = 0;
    this.#send(0);
    this.dispatchEvent(new Event('change'));
  }

  // A press that waits in a stuck connection must not fire later.
  #send(value) { if (!value || !this.link.congested()) this.link.send({ type: 'trigger', value }); }
}
