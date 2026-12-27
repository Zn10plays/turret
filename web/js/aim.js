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

  // How far the aim turns when the hand moves by this many sensor pixels: as if
  // it dragged the middle of the picture along. Always the same angle for the
  // same movement, wherever the turret is.
  turnBy(dx, dy, pitch) {
    // Beyond straight up everything hangs upside down.
    const side = Math.cos(pitch * TAU) < 0 ? -1 : 1;
    return { yaw: (side * dx) / this.fx / TAU, pitch: -dy / this.fy / TAU };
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
  #axes = null;                         // {position, velocity, min, max} of each axis
  #axesAt = 0;

  // `age`: ms since the axes were read.
  #limited(axis, from, by, age) {
    const a = this.#axes?.[axis];
    if (!a) return from + by;
    const position = a.position + (a.velocity || 0) * Math.min(age, 150) / 1000;
    let to = clamp(from + by, a.min, a.max);
    // It may already be further ahead than allowed, but not go further still.
    if (by > 0) to = Math.min(to, Math.max(from, position + LEAD));
    if (by < 0) to = Math.max(to, Math.min(from, position - LEAD));
    return to;
  }

  // The hand moved; shown at once.
  move(by, now) {
    for (const k of AXES) {
      this[k] = this.#limited(k, this[k], by[k], now - this.#axesAt);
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
    this.#axesAt = now - rtt / 2;
    for (const k of AXES) {
      const a = motion[k];
      // Driven by keys or on its way home there is no aim point.
      let to = a.control === 'aim' || a.control === 'hold' ? a.target : a.position;
      for (const s of this.#sent) to = this.#limited(k, to, s[k], rtt / 2);
      to = this.#limited(k, to, this.#unsent[k], rtt / 2);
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

// The view of someone who looks along the aim: which sensor pixel belongs in the
// middle of the screen, given the picture that is there.
//
// The picture is always a little old. Shifting it by what the aim has turned
// since makes the view follow the hand at once; the next pictures only fill in
// what was not in sight yet.
const SETTLE_MS = 250;      // how fast the last small difference is taken out at rest
const STILL = 0.004;        // rev/s
const MOST_OFF = 0.02;      // rev; more than this is not "at rest" but blocked
const BLEND_MS = 70;        // between following the hand and showing where the turret looks
const FREE = 0.5;           // of half the picture: up to here the shift is exact
export class View {
  #off = { yaw: 0, pitch: 0 };          // aim point minus where the turret comes to rest
  #blend = { x: 0, y: 0 };
  #free = false;
  #at = null;

  // rest: sensor pixel in the middle when nothing leads. free: the hand steers.
  // resting: ms since the hand moved.
  update({ lens, roi, rest, aim, seen, free, resting, speed, dtMs }) {
    let to = rest;
    if (free && seen) {
      // A motor stops a hair beside its target. The middle must be where the
      // launcher really points then, or shots go beside it.
      const lead = { yaw: aim.yaw - seen.yaw, pitch: aim.pitch - seen.pitch };
      if (!this.#free) this.#off = { yaw: 0, pitch: 0 };
      if (resting > 200 && speed < STILL && Math.hypot(lead.yaw, lead.pitch) < MOST_OFF) {
        const part = 1 - Math.exp(-dtMs / SETTLE_MS);
        for (const k of AXES) this.#off[k] += (lead[k] - this.#off[k]) * part;
      }
      const mark = lens.markOf({ yaw: aim.yaw - this.#off.yaw, pitch: aim.pitch - this.#off.pitch }, seen);
      const x = mark ? mark.x - lens.crosshair.x : 0;
      const y = mark ? mark.y - lens.crosshair.y : 0;
      to = { x: rest.x + soft(x, roi.width / 2), y: rest.y + soft(y, roi.height / 2) };
    }
    if (free !== this.#free && this.#at) this.#blend = { x: this.#at.x - to.x, y: this.#at.y - to.y };
    this.#free = free;
    const keep = Math.exp(-dtMs / BLEND_MS);
    this.#blend.x *= keep;
    this.#blend.y *= keep;
    this.#at = { x: to.x + this.#blend.x, y: to.y + this.#blend.y };
    return this.#at;
  }
}

// Unchanged up to half of `most`, then slower and never beyond it: in a fast
// turn some of the picture stays in sight.
function soft(v, most) {
  const u = Math.abs(v) / most;
  return u <= FREE ? v : Math.sign(v) * most * (FREE + (1 - FREE) * Math.tanh((u - FREE) / (1 - FREE)));
}

const FILL = 1.6;           // up to this much enlarged beyond all of it in sight, to fill the window

// Size of the picture in an area, {scale, zoom}: scale in screen pixels per
// sensor pixel. `rest` (sensor pixel) is in the middle of the area.
export function pictureScale(area, roi, rest, zoom) {
  // What can be filled around `rest`; not from a corner of the picture, though.
  const reach = (size, at) => Math.max(0.7 * size, 2 * Math.min(at, size - at));
  const contain = Math.min(area.width / roi.width, area.height / roi.height);
  const cover = Math.max(area.width / reach(roi.width, rest.x - roi.x), area.height / reach(roi.height, rest.y - roi.y));
  const normal = Math.min(cover, contain * FILL);
  const z = clamp(zoom, contain / normal, 8);
  return { scale: normal * z, zoom: z };
}
