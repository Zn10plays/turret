// Pixels, directions and the aim point that the mouse moves. No DOM in here.
//
// Pixels are full sensor pixels, angles are rev, right and up positive. The
// frames are those of CameraModel (calib/camera_model.h), without distortion
// and tilt, which the page is not told:
//   world = Ry(yaw) * Rx(pitch) * camera ray

const TAU = 2 * Math.PI;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

function turn([x, y, z], yaw, pitch) {
  const cp = Math.cos(pitch * TAU);
  const sp = Math.sin(pitch * TAU);
  const cy = Math.cos(yaw * TAU);
  const sy = Math.sin(yaw * TAU);
  const v = cp * y - sp * z;
  const w = sp * y + cp * z;
  return [cy * x + sy * w, v, -sy * x + cy * w];
}
function turnBack([x, y, z], yaw, pitch) {
  const cp = Math.cos(pitch * TAU);
  const sp = Math.sin(pitch * TAU);
  const cy = Math.cos(yaw * TAU);
  const sy = Math.sin(yaw * TAU);
  const u = cy * x - sy * z;
  const w = sy * x + cy * z;
  return [u, cp * y + sp * w, -sp * y + cp * w];
}

export class Lens {
  // geometry: one of calibration.cameras
  constructor(geometry, sensorWidth, sensorHeight) {
    this.fx = geometry.fx;
    this.fy = geometry.fy;
    this.cx = (sensorWidth - 1) / 2;
    this.cy = (sensorHeight - 1) / 2;
    this.crosshair = { x: geometry.crosshair_x, y: geometry.crosshair_y };
    this.ray = [(this.crosshair.x - this.cx) / this.fx, (this.crosshair.y - this.cy) / this.fy, 1];
  }

  // Where something in this direction appears; null if behind the camera.
  // `ray` is in the world frame, any length.
  pixelOf(ray, gimbal) {
    const [x, y, z] = turnBack(ray, gimbal.yaw, gimbal.pitch);
    if (z < 0.05 * Math.hypot(x, y, z)) return null;
    return { x: this.cx + (this.fx * x) / z, y: this.cy + (this.fy * y) / z };
  }

  // Where the launcher would point with the gimbal at `aim`, in a picture
  // taken with the gimbal at `seen`.
  markOf(aim, seen) { return this.pixelOf(turn(this.ray, aim.yaw, aim.pitch), seen); }

  // The change of `aim` that moves its mark in that picture by (dx, dy) pixels.
  shift(aim, seen, dx, dy) {
    const from = this.markOf(aim, seen);
    // Near the poles yaw hardly moves the picture: do not spin for it.
    const slope = Math.cos(aim.pitch * TAU);
    const most = 1 / Math.max(0.15, Math.abs(slope));
    const reach = { yaw: (Math.hypot(dx, dy) / this.fx / TAU) * most * 1.5, pitch: (Math.hypot(dx, dy) / this.fy / TAU) * 1.5 };
    const simple = { yaw: clamp((dx / this.fx / TAU) * Math.sign(slope || 1) * most, -reach.yaw, reach.yaw), pitch: -dy / this.fy / TAU };
    const far = 1.5 * this.fx;
    if (!from || Math.abs(from.x - this.cx) > far || Math.abs(from.y - this.cy) > far) return simple;
    const d = { yaw: 0, pitch: 0 };
    const eps = 1e-5;
    for (let i = 0; i < 3; i += 1) {
      const at = { yaw: aim.yaw + d.yaw, pitch: aim.pitch + d.pitch };
      const p = this.markOf(at, seen);
      const py = this.markOf({ yaw: at.yaw + eps, pitch: at.pitch }, seen);
      const pp = this.markOf({ yaw: at.yaw, pitch: at.pitch + eps }, seen);
      if (!p || !py || !pp) return simple;
      const a = (py.x - p.x) / eps;
      const b = (pp.x - p.x) / eps;
      const c = (py.y - p.y) / eps;
      const e = (pp.y - p.y) / eps;
      const det = a * e - b * c;
      if (Math.abs(det) < 0.05 * (this.fx * TAU) ** 2) return simple;
      const ex = from.x + dx - p.x;
      const ey = from.y + dy - p.y;
      d.yaw += (e * ex - b * ey) / det;
      d.pitch += (a * ey - c * ex) / det;
    }
    return { yaw: clamp(d.yaw, -reach.yaw, reach.yaw), pitch: clamp(d.pitch, -reach.pitch, reach.pitch) };
  }
}

// Numbers that arrive now and then, read back smoothly for any moment. With
// speeds the curve between two samples is cubic, otherwise straight.
export class History {
  #samples = [];
  add(at, values, speeds = null) {
    const last = this.#samples.at(-1);
    if (last && at <= last.at) return;
    this.#samples.push({ at, values, speeds });
    if (this.#samples.length > 12) this.#samples.shift();
  }
  clear() { this.#samples = []; }
  // After the newest sample: carried on for a moment, then it stands still.
  read(at) {
    const s = this.#samples;
    if (!s.length) return null;
    const last = s.at(-1);
    if (at >= last.at) {
      const t = Math.min(at - last.at, 120) / 1000;
      return last.speeds ? last.values.map((v, i) => v + last.speeds[i] * t) : last.values;
    }
    let i = s.length - 1;
    while (i > 0 && s[i - 1].at > at) i -= 1;
    if (i === 0) return s[0].values;
    const a = s[i - 1];
    const b = s[i];
    const span = b.at - a.at;
    const t = (at - a.at) / span;
    if (!a.speeds || !b.speeds) return a.values.map((v, k) => v + (b.values[k] - v) * t);
    const h = span / 1000;
    const t2 = t * t;
    const t3 = t2 * t;
    return a.values.map((v, k) => (2 * t3 - 3 * t2 + 1) * v + (t3 - 2 * t2 + t) * h * a.speeds[k]
      + (3 * t2 - 2 * t3) * b.values[k] + (t3 - t2) * h * b.speeds[k]);
  }
}

// States are made every 100 ms but arrive a little irregularly. Gives the time
// each was made, in arrival time, without most of the jitter.
export class Metronome {
  #at = 0;
  constructor(periodMs) { this.period = periodMs; }
  tick(arrival) {
    const expected = this.#at + this.period;
    const off = arrival - expected;
    this.#at = Math.abs(off) > 0.6 * this.period ? arrival : expected + 0.15 * off;
    return this.#at;
  }
}

const LEAD = 0.08;          // motion.aim_max_lead_rev; if it is set differently, the state corrects us
const EASE_MS = 90;         // time constant of corrections
const AXES = ['yaw', 'pitch'];

// The aim point as it must be on the server right now: what it last reported
// plus the movements it cannot have counted yet.
export class AimPoint {
  yaw = 0;
  pitch = 0;
  #known = false;
  #sent = [];                           // {at, yaw, pitch}
  #unsent = { yaw: 0, pitch: 0 };
  #fix = { yaw: 0, pitch: 0 };          // correction still to be eased in
  #axes = null;                         // {position, min, max} of each axis

  #limited(axis, from, by) {
    const a = this.#axes?.[axis];
    if (!a) return from + by;
    let to = clamp(from + by, a.min, a.max);
    // It may already be further ahead than allowed, but not go further still.
    if (by > 0) to = Math.min(to, Math.max(from, a.position + LEAD));
    if (by < 0) to = Math.max(to, Math.min(from, a.position - LEAD));
    return to;
  }

  // The hand moved; shown at once.
  move(by) {
    for (const k of AXES) {
      this[k] = this.#limited(k, this[k], by[k]);
      this.#unsent[k] += by[k];
    }
  }
  get waiting() { return this.#unsent.yaw !== 0 || this.#unsent.pitch !== 0; }
  // Everything since the last call, to be sent now.
  take(now) {
    const out = this.#unsent;
    this.#unsent = { yaw: 0, pitch: 0 };
    this.#sent.push({ at: now, ...out });
    return out;
  }
  // It could not be sent.
  forget() { this.#unsent = { yaw: 0, pitch: 0 }; }

  // A state arrived. rtt: message there and answer back, ms.
  report(motion, now, rtt) {
    this.#sent = this.#sent.filter((s) => s.at > now - rtt - 8);
    this.#axes = { yaw: motion.yaw, pitch: motion.pitch };
    for (const k of AXES) {
      const a = motion[k];
      // Driven by keys or on its way home there is no aim point.
      let to = a.control === 'aim' || a.control === 'hold' ? a.target : a.position;
      for (const s of this.#sent) to = this.#limited(k, to, s[k]);
      to = this.#limited(k, to, this.#unsent[k]);
      if (this.#known) this.#fix[k] = to - this[k];
      else this[k] = to;
    }
    this.#known = true;
  }
  // Once per picture drawn.
  ease(dtMs) {
    const part = 1 - Math.exp(-dtMs / EASE_MS);
    for (const k of AXES) {
      this[k] += this.#fix[k] * part;
      this.#fix[k] *= 1 - part;
    }
  }
  reset() { this.#known = false; this.#sent = []; this.forget(); this.#fix = { yaw: 0, pitch: 0 }; }
}

// Small movements in all directions cancel out and fade; only a deliberate one
// reaches the threshold.
export class Deliberate {
  #x = 0;
  #y = 0;
  #at = 0;
  constructor(threshold, fadeMs) { Object.assign(this, { threshold, fadeMs }); }
  push(dx, dy, now) {
    const keep = Math.exp(-(now - this.#at) / this.fadeMs);
    this.#at = now;
    this.#x = this.#x * keep + dx;
    this.#y = this.#y * keep + dy;
    if (Math.hypot(this.#x, this.#y) < this.threshold) return false;
    this.reset();
    return true;
  }
  reset() { this.#x = this.#y = 0; }
}

const FILL = 1.34;          // up to this much enlarged (4:3 on 16:9), to fill the window

// Where the picture goes in an area: {left, top, scale, zoom}, scale in screen
// pixels per sensor pixel. `focus` (sensor pixels) stays in sight.
export function placePicture(area, roi, focus, zoom) {
  const contain = Math.min(area.width / roi.width, area.height / roi.height);
  const cover = Math.max(area.width / roi.width, area.height / roi.height);
  const normal = Math.min(cover, contain * FILL);
  const z = clamp(zoom, contain / normal, 8);
  const scale = normal * z;
  const place = (start, room, size, at) => {
    const spare = room - size * scale;
    return start + (spare >= 0 ? spare / 2 : clamp(room / 2 - at * scale, spare, 0));
  };
  return { scale, zoom: z,
    left: place(area.left, area.width, roi.width, focus.x - roi.x),
    top: place(area.top, area.height, roi.height, focus.y - roi.y) };
}
