// The live picture behind everything: which camera, where on the screen, and
// the way between screen and sensor pixels.

import { $, show } from './ui.js';
import { Video } from './video.js';
import { Lens, pictureScale } from './aim.js';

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
    this.place = null;           // {left, top, scale} of the picture in the window
    this.lens = null;
    this.anchor = null;          // sensor pixel in the middle of the free area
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

  // The part of the sensor that the picture on the screen shows.
  get roi() {
    const n = this.video?.note?.roi;
    if (n) return { x: n[0], y: n[1], width: n[2], height: n[3] };
    const r = this.camera?.roi;
    return r?.width && r?.height ? r : { width: 640, height: 480, x: 704, y: 304 };
  }
  // Where the turret looked when that picture was taken; null if not known.
  get seen() {
    const p = this.video?.note?.pose;
    return p ? { yaw: p[0], pitch: p[1] } : null;
  }

  // In the middle at rest: where the launcher points, unless that is outside or
  // near the edge of the picture.
  get rest() {
    const r = this.roi;
    const c = this.lens?.crosshair || { x: r.x + r.width / 2, y: r.y + r.height / 2 };
    const inside = (v, start, size) => Math.max(start + 0.2 * size, Math.min(start + 0.8 * size, v));
    return { x: inside(c.x, r.x, r.width), y: inside(c.y, r.y, r.height) };
  }

  // Puts the picture so that `anchor` is in the middle. Called for every image of
  // the screen, so it only moves (which costs nothing) unless the size changed.
  layout(anchor = this.anchor || this.rest) {
    const { area, roi, picture: { style } } = this;
    const p = pictureScale(area, roi, this.rest, this.zoom);
    this.zoom = p.zoom;
    this.anchor = anchor;
    this.place = { scale: p.scale, left: area.left + area.width / 2 - (anchor.x + 0.5 - roi.x) * p.scale, top: area.top + area.height / 2 - (anchor.y + 0.5 - roi.y) * p.scale };
    const size = `${(roi.width * p.scale).toFixed(1)}px ${(roi.height * p.scale).toFixed(1)}px`;
    if (this.size !== size) {
      this.size = size;
      [style.width, style.height] = size.split(' ');
    }
    const at = `translate(${this.place.left.toFixed(1)}px, ${this.place.top.toFixed(1)}px)`;
    if (this.at !== at) { this.at = at; style.transform = at; }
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
