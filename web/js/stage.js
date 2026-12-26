// The live picture behind everything: which camera, where on the screen, and
// the way between screen and sensor pixels.

import { $, show } from './ui.js';
import { Video } from './video.js';
import { Lens, placePicture } from './aim.js';

const SENSOR = { width: 2048, height: 1088 };       // until a camera has reported

export class Stage {
  constructor(link) {
    this.link = link;
    this.node = $('stage');
    this.picture = $('picture');
    this.videos = new Map();
    this.wish = 'right';         // camera to show if it is there
    this.camera = null;          // status of the one shown
    this.zoom = 1;
    this.place = null;           // {left, top, scale}
    this.lens = null;
    this.area = { left: 0, top: 0, width: innerWidth, height: innerHeight };
    // The free part of the window: panels at the side or bottom shrink it.
    new ResizeObserver(() => this.#measure()).observe($('hud'));
    window.addEventListener('resize', () => this.#measure());
  }

  #measure() {
    const b = $('hud').getBoundingClientRect();
    this.area = { left: b.left, top: b.top, width: Math.max(1, b.width), height: Math.max(1, b.height) };
    this.layout();
  }

  get cameras() { return (this.link.state?.vision.cameras || []).filter((c) => c.state !== 'absent'); }
  get video() { return this.camera ? this.videos.get(this.camera.name) : null; }

  render() {
    const s = this.link.state;
    if (!s) return;
    const usable = s.vision.enabled && !s.vision.loaned_to;
    const here = this.cameras;
    this.camera = here.find((c) => c.name === this.wish) || here[0] || null;
    if (this.camera && !this.videos.has(this.camera.name)) {
      this.videos.set(this.camera.name, new Video(this.link.backend, this.camera.name, this.picture));
    }
    for (const [name, video] of this.videos) {
      video.setWanted(Boolean(usable && this.link.live && name === this.camera?.name && this.camera.state === 'streaming'));
    }
    const geometry = s.calibration?.cameras?.find((g) => g.camera === (this.camera?.name || 'right'));
    const sensor = this.camera?.sensor_width ? { width: this.camera.sensor_width, height: this.camera.sensor_height } : SENSOR;
    this.lens = geometry?.fx > 0 ? new Lens(geometry, sensor.width, sensor.height) : null;
    this.layout();
  }

  layout() {
    const r = this.camera?.roi;
    this.roi = r?.width && r?.height ? r : { width: 640, height: 480, x: 704, y: 304 };
    const focus = this.lens?.crosshair || { x: this.roi.x + this.roi.width / 2, y: this.roi.y + this.roi.height / 2 };
    const p = placePicture(this.area, this.roi, focus, this.zoom);
    const old = this.place;
    this.zoom = p.zoom;
    this.place = p;
    if (old && ['left', 'top', 'scale'].every((k) => Math.abs(old[k] - p[k]) < 0.01) && this.shown === `${this.roi.width}x${this.roi.height}`) return;
    this.shown = `${this.roi.width}x${this.roi.height}`;
    const st = this.picture.style;
    st.left = `${p.left}px`;
    st.top = `${p.top}px`;
    st.width = `${this.roi.width * p.scale}px`;
    st.height = `${this.roi.height * p.scale}px`;
  }

  zoomBy(factor) {
    this.zoom *= factor;
    this.layout();
    return this.zoom;
  }

  // Sensor pixel <-> window position. The middle of pixel n is n + 0.5 wide.
  toScreen(p) {
    return { x: this.place.left + (p.x + 0.5 - this.roi.x) * this.place.scale, y: this.place.top + (p.y + 0.5 - this.roi.y) * this.place.scale };
  }
  toSensor(x, y) {
    return { x: (x - this.place.left) / this.place.scale + this.roi.x - 0.5, y: (y - this.place.top) / this.place.scale + this.roi.y - 0.5 };
  }
  inPicture(p) {
    return p.x >= this.roi.x && p.y >= this.roi.y && p.x < this.roi.x + this.roi.width && p.y < this.roi.y + this.roi.height;
  }
}
