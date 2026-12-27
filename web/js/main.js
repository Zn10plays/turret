// Start-up: builds the parts and connects them.

import { $, setText, setAttr, show, stored, store } from './ui.js';
import { Link, realBackend } from './connection.js';
import { Stop } from './stop.js';
import { Control } from './control.js';
import { AimPoint } from './aim.js';
import { Stage } from './stage.js';
import { Trigger } from './trigger.js';
import { Hud } from './hud.js';
import { Input } from './input.js';
import { Jog } from './jog.js';
import { setupHold } from './hold.js';
import { Alerts, Hints } from './alerts.js';
import { Panels } from './panels.js';
import { setupCameras } from './cameras.js';
import { setupAiming } from './aiming.js';
import { setupSystem } from './system.js';

const params = new URLSearchParams(location.search);
const demo = params.has('demo');
let backend = realBackend;
if (demo) {
  const { DemoBackend } = await import('./demo.js');
  backend = new DemoBackend(params.get('demo'));
}

const link = new Link(backend);
const control = new Control(link);
const stage = new Stage(link);
const aim = new AimPoint();
const trigger = new Trigger(link, control);
const hud = new Hud({ link, control, stage, aim, trigger });
const settings = { sensitivity: stored('sensitivity', 1) };
const hints = new Hints(stored('used', []), (used) => store('used', used));

let zoomTimer = 0;
const on = {
  used: (what) => hints.use(what),
  refused: (why) => alerts.say(why),
  panel: (name) => panels.toggle(name),
  zoomed: (zoom) => {
    setText($('zoom'), `${zoom.toFixed(1)}×`);
    show($('zoom'), true);
    clearTimeout(zoomTimer);
    zoomTimer = setTimeout(() => show($('zoom'), false), 1200);
  },
};
const alerts = new Alerts({ link, control, stage, on });

on.arm = setupHold($('state'), {
  why: () => control.whyNotArm(),
  refused: (why) => {
    if (link.live && control.motion.confirm_position && !control.other && control.motion.state !== 'armed') alerts.check();
    else alerts.say(why);
  },
  done: () => {
    control.request({ type: 'arm' }, 'Arm');
    if (document.documentElement.dataset.thumbs === undefined) input.capture();   // counts as the click
  },
  changed: (holding) => setAttr($('launcher'), 'data-arming', holding),
});

const jog = new Jog(link, {
  onPress: () => {
    if (hud.mark) return false;
    if (control.yielded) control.resume();
    const why = control.whyNotMove();
    if (why) { alerts.say(why); return false; }
    return control.take();
  },
});
link.addEventListener('state', () => { if (jog.keys.size && control.whyNotMove()) jog.zero(); });

const input = new Input({ link, control, stage, hud, aim, trigger, jog, settings, on });
if (matchMedia('(pointer: coarse)').matches) setText($('stop-note'), 'Motors off');
new Stop(link, $('stop'), $('stop-note'), () => input.captured);

const panels = new Panels();
const cameras = setupCameras(link, stage, $('panel-camera'));
const aiming = setupAiming({ link, control, stage, hud, input, settings, host: $('panel-aim') });
const system = setupSystem(link, $('panel-system'), { onNetworkSwitch: (text) => { alerts.networkHint = text; } });
panels.addEventListener('change', () => {
  if (panels.open === 'system') system.scrollLog();
  if (panels.open !== 'aim') aiming.leave();
  if (panels.open) input.release();
  render();
});

if (demo) window.turret = { backend, link, control, stage, hud, aim, input, hints };   // for browser tests

let wasLost = false;
function render() {
  const s = link.state;
  control.update();
  stage.render();
  hud.update();
  const thumbs = document.documentElement.dataset.thumbs !== undefined;
  if (s) {
    show($('badge'), demo || s.motion.simulated);
    const word = $('state-word').textContent;
    if (document.title !== `${word} - ${link.service || 'Turret'}`) document.title = `${word} - ${link.service || 'Turret'}`;
    setAttr($('lock'), 'aria-pressed', String(s.track?.state !== 'off' && Boolean(s.track)));
    setAttr($('fire'), 'data-off', Boolean(trigger.why()));
    if (panels.open === 'camera') cameras.render();
    if (panels.open === 'aim') aiming.render();
    if (panels.open === 'system') system.render();
  }
  if (jog.fine) hints.use('slow');
  hints.render({ touch: thumbs, captured: input.captured, armed: control.armed, live: link.live && !control.other, quiet: Boolean(panels.open) || alerts.checking });
  alerts.update();
}
link.addEventListener('state', () => {
  if (link.phase === 'lost') wasLost = true;
  else if (wasLost && link.live) { wasLost = false; alerts.networkHint = ''; }
  render();
});
document.addEventListener('pointerlockchange', () => { if (!input.captured && link.live) hints.use('free'); render(); });

setText($('badge'), demo ? 'Demo' : 'Simulated');
render();
link.start();
