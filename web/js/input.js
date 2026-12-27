// Mouse, fingers and keys on the picture.
//
// A click, or arming with E, gives the mouse to the page (Pointer Lock): there is
// no cursor any more, the mouse turns the view and with it the turret. Left locks
// on to a target, right fires. Where the browser cannot do that, and with a
// finger, dragging the picture turns it, and there are buttons for the rest.

import { $, setAttr, report } from './ui.js';
import { Deliberate } from './aim.js';
import { takesKeys } from './jog.js';

const SEND_MS = 1000 / 60;
const STUCK_MS = 250;       // connection busy for longer: these movements are too old to send
const SLOW = 0.25;
const TAKEOVER_PX = 45;     // hand movement that takes the gimbal from the tracker
const TAKEOVER_FADE_MS = 250;

export class Input {
  // on: {used(what), refused(why), panel(name), arm: {begin, cancel}}
  constructor({ link, control, stage, hud, aim, trigger, jog, settings, on }) {
    Object.assign(this, { link, control, stage, hud, aim, trigger, jog, settings, on });
    this.node = $('stage');
    this.captured = false;
    this.canLock = typeof this.node.requestPointerLock === 'function';
    this.everLocked = false;
    this.shift = false;
    this.slowSwitch = false;
    this.drag = null;          // {id, x, y} of the finger or button that drags
    this.picker = null;        // {down, move, up}: takes the pointer while a point is chosen
    this.sentAt = 0;
    this.sendTimer = 0;
    this.takeover = new Deliberate(TAKEOVER_PX, TAKEOVER_FADE_MS);
    this.#mouse();
    this.#touch();
    this.#keys();
    if (matchMedia('(pointer: coarse)').matches) this.#showThumbs();
    if (!this.canLock) this.#dragOnly();
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.#letGo(); });
    window.addEventListener('blur', () => { this.#letGo(); this.#setShift(false); });
    link.addEventListener('state', () => { if (!link.state?.track?.steering) hud.tookOver = false; });
  }

  // ------------------------------------------------------------ aim movement
  get slow() { return this.shift || this.slowSwitch; }

  // The hand moved by this many screen pixels.
  #hand(dx, dy) {
    if (!dx && !dy) return;
    const { control, hud, stage } = this;
    if (control.whyNotMove() || !stage.lens || hud.mark) return;
    const now = performance.now();
    if (this.link.state.track?.steering && !hud.tookOver) {
      if (!this.takeover.push(dx, dy, now)) return;
      hud.tookOver = true;
    }
    const k = (this.settings.sensitivity * (this.slow ? SLOW : 1)) / stage.place.scale;
    this.aim.move(stage.lens.turnBy(dx * k, dy * k, this.aim.pitch), now);
    hud.handAt = now;
    if (Math.abs(dx) + Math.abs(dy) > 2) this.on.used('move');
    this.#flush();
  }

  // At most 60 messages a second; what happens in between is added up.
  #flush() {
    if (this.sendTimer || !this.aim.waiting) return;
    const now = performance.now();
    const wait = this.sentAt + SEND_MS - now;
    if (wait > 0.5) { this.sendTimer = setTimeout(() => { this.sendTimer = 0; this.#flush(); }, wait); return; }
    if (this.link.congested()) {
      this.stuckSince ||= now;
      if (now - this.stuckSince > STUCK_MS) this.aim.forget();
      else this.sendTimer = setTimeout(() => { this.sendTimer = 0; this.#flush(); }, SEND_MS);
      return;
    }
    this.stuckSince = 0;
    if (this.control.whyNotMove() || !this.control.take()) { this.aim.forget(); return; }
    this.sentAt = now;
    const by = this.aim.take(now);
    this.link.send({ type: 'aim', yaw: Number(by.yaw.toFixed(7)), pitch: Number(by.pitch.toFixed(7)) });
  }

  // ------------------------------------------------------------------ target
  // Follow what is at this sensor pixel, or drop the target. One that is only
  // watched, for example after steering by hand, is locked on to again.
  toggleTarget(point) {
    const t = this.link.state?.track;
    const { armed, calibrating } = this.control;
    if (t && t.state !== 'off' && (t.steering || !(armed || calibrating))) report(this.link.request({ type: 'track_stop' }), 'Drop the target');
    else this.pick(point);
  }
  pick(point) {
    if (!this.link.live) { this.on.refused('No connection.'); return; }
    if (this.control.other) { this.on.refused('Another browser has control.'); return; }
    if (!this.link.state.track?.enabled) { this.on.refused('Tracking is turned off in the configuration.'); return; }
    if (!point || !this.stage.camera || !this.stage.inPicture(point)) { this.on.refused('Aim at something in the picture.'); return; }
    this.control.resume();
    this.on.used('track');
    this.control.take();
    const taken = this.stage.video?.note?.t;   // the turret has turned since
    this.link.request({ type: 'track', camera: this.stage.camera.name, x: Math.round(point.x * 10) / 10, y: Math.round(point.y * 10) / 10, steer: true, ...(taken ? { taken } : {}) })
      .then((r) => { if (!r.ok) this.on.refused(r.error); });
  }
  #pointFor(e) { return this.captured || !e ? this.hud.aimed : this.stage.toSensor(e.clientX, e.clientY); }

  // ------------------------------------------------------------------- mouse
  #mouse() {
    const { node } = this;
    node.addEventListener('contextmenu', (e) => e.preventDefault());
    // Mouse events, not pointer events: those report only the first button.
    node.addEventListener('mousedown', (e) => {
      e.preventDefault();
      document.activeElement?.blur?.();
      if (this.picker) { if (e.button === 0) { this.picker.down(e.clientX, e.clientY); this.picking = true; } return; }
      if (e.button === 2 && this.captured) {
        if (this.control.yielded) this.control.resume();
        else this.fire();
        return;
      }
      if (e.button !== 0) return;
      if (this.control.calibrating && this.link.state.track.state === 'off') { this.pick(this.#pointFor(e)); return; }
      if (this.control.yielded) { this.control.resume(); if (this.captured) return; }
      if (this.captured) this.toggleTarget(this.#pointFor(e));
      else this.capture(e);
    });
    window.addEventListener('mouseup', (e) => {
      if (e.button === 2 && this.firedByMouse) { this.firedByMouse = false; this.trigger.release(); }
      if (e.button !== 0) return;
      if (this.picking) { this.picking = false; this.picker?.up(); }
      if (this.drag?.id === 'mouse') this.#endDrag();
    });
    window.addEventListener('mousemove', (e) => {
      // Firefox puts the hidden cursor back to the middle with events like this,
      // which do not say which buttons are down.
      if (this.captured && !e.movementX && !e.movementY) return;
      const held = (e.buttons & 1) !== 0;
      // Missed the mouse-up, for example outside the window.
      if (!(e.buttons & 2) && this.firedByMouse) { this.firedByMouse = false; this.trigger.release(); }
      if (!held && this.drag?.id === 'mouse') this.#endDrag();
      if (this.picking) { this.picker?.move(e.clientX, e.clientY); return; }
      if (this.captured) {
        // Some browsers report a jump of the hidden cursor as a movement.
        if (Math.abs(e.movementX) < innerWidth / 2 && Math.abs(e.movementY) < innerHeight / 2) this.#hand(e.movementX, e.movementY);
      } else if (this.drag?.id === 'mouse') this.#dragTo(e.clientX, e.clientY);
    });
    node.addEventListener('wheel', (e) => {
      e.preventDefault();
      const lines = e.deltaMode === 0 ? e.deltaY / 100 : e.deltaY / 3;
      const zoom = this.stage.zoomBy(Math.exp(-0.18 * Math.max(-3, Math.min(3, lines))));
      this.on.zoomed(zoom);
    }, { passive: false });

    document.addEventListener('pointerlockchange', () => {
      this.captured = document.pointerLockElement === node;
      if (this.captured) { this.everLocked = true; this.on.used('capture'); } else this.#letGo();
    });
    // Chrome refuses for a moment after Escape: that is not "cannot".
    document.addEventListener('pointerlockerror', () => { if (!this.everLocked && this.clicked) this.#dragOnly(); });
  }

  // Does nothing else: the first click only takes the mouse. Without a click (after
  // arming with E) it is only tried.
  capture(e) {
    this.clicked = false;
    if (this.captured) return;
    if (!this.canLock) { if (e) this.#startDrag('mouse', e.clientX, e.clientY); return; }
    const plain = () => {
      this.clicked = Boolean(e);
      try { this.node.requestPointerLock()?.catch?.(() => {}); } catch { this.#dragOnly(); }     // pointerlockerror tells as well
    };
    // The movement as the mouse reports it: the acceleration that systems add for
    // a cursor makes the same movement of the hand turn the view differently.
    try {
      const asked = this.node.requestPointerLock({ unadjustedMovement: true });
      if (asked?.catch) asked.catch((why) => { if (why?.name === 'NotSupportedError') plain(); else this.clicked = Boolean(e); });
      else this.clicked = Boolean(e);
    } catch { plain(); }
  }
  release() { if (this.captured) document.exitPointerLock(); }

  fire() {
    const why = this.trigger.press();
    if (why) this.on.refused(why);
    else { this.firedByMouse = true; this.on.used('fire'); }
  }

  #dragOnly() {
    this.canLock = false;
    this.#showThumbs();
  }
  #showThumbs() { setAttr(document.documentElement, 'data-thumbs', true); }

  #letGo() {
    this.firedByMouse = false;
    this.trigger.release();
    if (this.drag) this.#endDrag();
    this.takeover.reset();
  }

  // ---------------------------------------------------------------- dragging
  #startDrag(id, x, y) { this.drag = { id, x, y }; }
  #dragTo(x, y) {
    const { drag } = this;
    this.#hand(x - drag.x, y - drag.y);
    drag.x = x;
    drag.y = y;
  }
  #endDrag() { this.drag = null; }

  #touch() {
    const { node } = this;
    const fingers = new Map();
    node.addEventListener('pointerdown', (e) => {
      if (e.pointerType === 'mouse') return;
      e.preventDefault();             // no mouse events made up from this touch
      document.activeElement?.blur?.();
      this.#showThumbs();
      if (this.drag || this.picking) return;
      node.setPointerCapture(e.pointerId);
      if (this.picker) { this.picking = true; this.pickId = e.pointerId; this.picker.down(e.clientX, e.clientY); return; }
      if (this.control.yielded) this.control.resume();
      if (this.control.calibrating && this.link.state.track.state === 'off') { this.pick(this.stage.toSensor(e.clientX, e.clientY)); return; }
      this.#startDrag(e.pointerId, e.clientX, e.clientY);
    });
    node.addEventListener('pointermove', (e) => {
      if (this.picking && e.pointerId === this.pickId) this.picker?.move(e.clientX, e.clientY);
      else if (this.drag?.id === e.pointerId) this.#dragTo(e.clientX, e.clientY);
    });
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      node.addEventListener(type, (e) => {
        if (this.picking && e.pointerId === this.pickId) { this.picking = false; this.pickId = null; this.picker?.up(); }
        if (this.drag?.id === e.pointerId) this.#endDrag();
      });
    }

    // The thumb that fires can aim as well.
    const fire = $('fire');
    fire.addEventListener('pointerdown', (e) => {
      if (e.pointerType === 'mouse' && e.button !== 0) return;
      e.preventDefault();
      fire.setPointerCapture(e.pointerId);
      const why = this.trigger.press();
      if (why) { this.on.refused(why); return; }
      this.on.used('fire');
      fingers.set(e.pointerId, { x: e.clientX, y: e.clientY });
    });
    fire.addEventListener('pointermove', (e) => {
      const f = fingers.get(e.pointerId);
      if (!f || !this.trigger.pressed) return;
      this.#hand(e.clientX - f.x, e.clientY - f.y);
      f.x = e.clientX;
      f.y = e.clientY;
    });
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      fire.addEventListener(type, (e) => { if (fingers.delete(e.pointerId)) this.trigger.release(); });
    }
    // In case the browser loses track of one of several fingers.
    fire.addEventListener('touchend', (e) => { if (!e.targetTouches.length) { fingers.clear(); this.trigger.release(); } });
    fire.addEventListener('contextmenu', (e) => e.preventDefault());
    $('lock').addEventListener('click', () => this.toggleTarget(this.hud.aimed));
    $('home').addEventListener('click', () => this.home());
    $('slow').addEventListener('click', () => {
      this.slowSwitch = !this.slowSwitch;
      setAttr($('slow'), 'aria-pressed', String(this.slowSwitch));
      this.jog.fine = this.slow;
    });
  }

  // -------------------------------------------------------------------- keys
  home() {
    const why = this.control.whyNotMove();
    if (why) { this.on.refused(why); return; }
    this.on.used('home');
    this.control.request({ type: 'home' }, 'Home');
  }
  #setShift(on) { this.shift = on; this.jog.fine = this.slow; }

  #keys() {
    const { arm } = this.on;
    window.addEventListener('keydown', (e) => {
      this.#setShift(e.shiftKey);
      if (e.key === 'Escape') this.release();   // browsers do it themselves; just in case one does not
      if (e.ctrlKey || e.metaKey || e.altKey || e.repeat || takesKeys(e.target)) return;
      if (e.key === '?') { this.on.panel('help'); return; }
      const does = {
        KeyE: () => arm.begin(),
        KeyT: () => this.toggleTarget(this.hud.aimed),
        KeyH: () => this.home(),
        Digit1: () => this.on.panel('camera'), Digit2: () => this.on.panel('aim'), Digit3: () => this.on.panel('system'),
      }[e.code];
      if (!does) return;
      e.preventDefault();
      does();
    });
    window.addEventListener('keyup', (e) => {
      this.#setShift(e.shiftKey);
      if (e.code === 'KeyE') arm.cancel();
    });
  }
}
