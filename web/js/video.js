// One live picture. The stream is open only while the tile is on screen and
// the tab is visible. MJPEG in an <img> gives no reliable "ended" event, so a
// picture that stops changing while the camera still delivers frames is
// reopened, with growing pauses in case the scene really is that still.

const RETRY_MS = 1500;
const STILL_MS = 8000;

export class Video {
  constructor(backend, camera, host) {
    this.backend = backend;
    this.camera = camera;
    this.host = host;
    this.wanted = false;     // camera streaming and connected
    this.visible = false;
    this.current = null;
    this.stillMs = STILL_MS;
    this.probe = document.createElement('canvas');
    this.probe.width = this.probe.height = 24;
    this.observer = new IntersectionObserver((entries) => {
      this.visible = entries[entries.length - 1].isIntersecting;
      this.#update();
    });
    this.observer.observe(host);
    document.addEventListener('visibilitychange', () => this.#update());
    this.timer = setInterval(() => this.#watch(), 1000);
  }

  setWanted(on) {
    if (on === this.wanted) return;
    this.wanted = on;
    this.#update();
  }

  #update() {
    const open = this.wanted && !document.hidden;
    if (!open) { this.#close(); return; }
    if (this.visible) { clearTimeout(this.hideTimer); this.hideTimer = 0; if (!this.current) this.#open(); }
    // Scrolling past should not reopen the stream every time.
    else if (this.current && !this.hideTimer) this.hideTimer = setTimeout(() => { this.hideTimer = 0; if (!this.visible) this.#close(); }, 1000);
  }

  #open() {
    clearTimeout(this.retry);
    const v = this.backend.createVideo(this.camera);
    this.current = v;
    this.seen = '';
    this.changedAt = performance.now();
    v.node.addEventListener('error', () => {
      if (this.current !== v) return;
      this.#close();
      this.retry = setTimeout(() => this.#update(), RETRY_MS);
    });
    this.host.prepend(v.node);
  }

  #close() {
    clearTimeout(this.retry);
    clearTimeout(this.hideTimer);
    this.hideTimer = 0;
    const v = this.current;
    this.current = null;
    v?.close();
  }

  #watch() {
    const v = this.current;
    if (!v || !(v.node instanceof HTMLImageElement)) return;
    const now = performance.now();
    if (v.node.naturalWidth) {
      try {
        const g = this.probe.getContext('2d', { willReadFrequently: true });
        g.drawImage(v.node, 0, 0, 24, 24);
        const sum = g.getImageData(0, 0, 24, 24).data.join();
        if (sum !== this.seen) {
          if (this.seen) this.stillMs = STILL_MS;
          this.seen = sum;
          this.changedAt = now;
        }
      } catch { this.changedAt = now; }
    }
    if (now - this.changedAt > this.stillMs) {
      this.stillMs = Math.min(this.stillMs * 2, 60000);
      this.#close();
      this.#update();
    }
  }
}
