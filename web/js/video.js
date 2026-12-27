// One live picture. The stream is open only while the tile is on screen and
// the tab is visible, and is reopened when it ends or no picture comes.

const RETRY_MS = 1500;
const SILENT_MS = 8000;    // the longest exposure is 1 s
const PATIENCE_MS = 700;   // no message for a gap shorter than this

export class Video {
  constructor(backend, camera, host) {
    this.backend = backend;
    this.camera = camera;
    this.host = host;
    this.wanted = false;     // camera streaming and connected
    this.visible = false;
    this.current = null;
    this.reason = '';        // why the last stream ended
    this.gapSince = 0;       // no picture since; 0 = there is one
    this.note = null;        // about the picture on the screen: {t, roi, pose, box}
    this.notedAt = 0;
    this.observer = new IntersectionObserver((entries) => {
      this.visible = entries[entries.length - 1].isIntersecting;
      this.#update();
    });
    this.observer.observe(host);
    document.addEventListener('visibilitychange', () => this.#update());
    setInterval(() => {
      if (this.current && performance.now() - this.frameAt > SILENT_MS) this.#ended('no picture arrives');
    }, 1000);
  }

  setWanted(on) {
    if (on === this.wanted) return;
    this.wanted = on;
    this.reason = '';
    this.#update();
  }

  // From the exposure to the screen, ms, rounded; 0 = not known.
  lag(link) {
    if (!this.note?.t) return 0;
    const age = link.ageOf(this.note.t);
    if (age === null) return 0;
    const now = age - (performance.now() - this.notedAt);
    this.smooth = this.smooth ? this.smooth + 0.1 * (now - this.smooth) : now;
    return Math.max(1, Math.round(this.smooth / 5) * 5);
  }

  // Empty while there is a picture.
  get problem() {
    if (!this.wanted || !this.gapSince || performance.now() - this.gapSince < PATIENCE_MS) return '';
    return this.reason ? `No picture: ${this.reason}. Trying again.` : 'Waiting for the picture';
  }

  #update() {
    if (!this.wanted || document.hidden) { this.#close(); return; }
    if (this.visible) { clearTimeout(this.hideTimer); this.hideTimer = 0; if (!this.current && !this.retry) this.#open(); }
    // Scrolling past should not reopen the stream every time.
    else if (this.current && !this.hideTimer) this.hideTimer = setTimeout(() => { this.hideTimer = 0; if (!this.visible) this.#close(); }, 1000);
  }

  #open() {
    this.frameAt = performance.now();
    if (!this.gapSince) this.gapSince = this.frameAt;
    const v = this.backend.createVideo(this.camera, {
      onFrame: (note) => {
        if (this.current !== v) return;
        this.frameAt = this.notedAt = performance.now();
        this.note = note || null;
        this.gapSince = 0;
        this.reason = '';
      },
      onEnd: (reason) => { if (this.current === v) this.#ended(reason); },
    });
    this.current = v;
    this.host.prepend(v.node);
  }

  #ended(reason) {
    const since = this.gapSince || performance.now();
    this.#close();
    this.reason = reason;
    this.gapSince = since;
    this.retry = setTimeout(() => { this.retry = 0; this.#update(); }, RETRY_MS);
  }

  #close() {
    clearTimeout(this.retry);
    clearTimeout(this.hideTimer);
    this.retry = this.hideTimer = 0;
    this.gapSince = 0;
    const v = this.current;
    this.current = null;
    this.note = null;
    v?.close();
  }
}
