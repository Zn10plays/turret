// Start-up and the always-visible parts: header, STOP, connection, tabs.

import { $, setText, setIcon, setupTheme, show } from './ui.js';
import { Link, realBackend } from './connection.js';
import { Stop } from './stop.js';
import { setupDrive } from './drive.js';
import { setupCameras } from './cameras.js';
import { setupSystem } from './system.js';

const STATES = { unavailable: 'Unavailable', safe: 'Safe', armed: 'Armed', fault: 'Fault', on_loan: 'On loan' };

const params = new URLSearchParams(location.search);
const demo = params.has('demo');
let backend = realBackend;
if (demo) {
  const { DemoBackend } = await import('./demo.js');
  backend = new DemoBackend(params.get('demo'));
  window.turretDemo = backend;        // for the browser tests
}

setText($('demo-badge'), demo ? 'Demo' : 'Simulated');
show($('demo-badge'), demo);
if (matchMedia('(pointer: coarse)').matches) setText($('stop-note'), 'Motors off');
setupTheme($('theme'));
const link = new Link(backend);
new Stop(link, $('stop'), $('stop-note'));

let networkHint = '';
const drive = setupDrive(link);
const cameras = setupCameras(link);
const system = setupSystem(link, { onNetworkSwitch: (text) => { networkHint = text; } });

// -------------------------------------------------------------------- tabs
for (const b of $('tabs').children) {
  b.addEventListener('click', () => {
    document.body.dataset.tab = b.dataset.tab;
    $('main').scrollTop = 0;
    if (b.dataset.tab === 'system') system.scrollLog();
    renderTabs();
  });
}
function renderTabs() {
  for (const b of $('tabs').children) b.setAttribute('aria-current', String(b.dataset.tab === document.body.dataset.tab));
}
renderTabs();

// ------------------------------------------------------------------ header
function driverText(s) {
  const { source } = s.motion;
  if (source === 'ps4') return 'PS4 controller drives';
  if (source === 'tracker') return 'Tracker drives';
  if (source === 'web') return s.control.yours ? 'This browser drives' : 'Another browser drives';
  return 'Nobody drives';
}

function renderHeader() {
  const s = link.state;
  document.documentElement.dataset.link = link.phase;
  const [glyph, text] = { live: ['ok', 'Connected'], lost: ['fault', 'No connection'], connecting: ['off', 'Connecting'] }[link.phase];
  setIcon($('link').firstElementChild, glyph);
  setText($('link').lastElementChild, text);
  if (!s) return;
  if (link.service) setText($('service'), link.service);

  show($('demo-badge'), demo || s.motion.simulated);

  const chip = $('motion-chip');
  const m = s.motion;
  const known = link.live && STATES[m.state] !== undefined;
  const state = known ? m.state : 'unknown';
  if (chip.dataset.state !== state) chip.dataset.state = state;
  setIcon(chip.firstElementChild, state);
  setText(chip.lastElementChild, known ? STATES[m.state] : 'Unknown');
  setText($('motion-why'), !link.live ? `Was ${(STATES[m.state] || m.state).toLowerCase()} when last heard`
    : [m.state === 'on_loan' ? `Motors lent to ${m.loaned_to || 'another program'}` : '', m.fault].filter(Boolean).join('. '));
  $('top').classList.toggle('has-why', $('motion-why').textContent !== '');
  setText($('driver'), link.live ? driverText(s) : '');
  const title = `${link.live ? STATES[m.state] || m.state : 'No connection'} - ${link.service || 'Turret'}`;
  if (document.title !== title) document.title = title;
}

function renderLost() {
  const lost = link.phase === 'lost';
  show($('lost'), lost || (Boolean(networkHint) && link.phase !== 'live'));
  if (!lost) return;
  const age = Math.round((performance.now() - link.lastStateAt) / 1000);
  setText($('lost'), `Connection lost. Readings are ${age} s old. Trying to reconnect. ${networkHint}`.trim());
}

function render() {
  renderHeader();
  drive.render();
  cameras.render();
  system.render();
  renderLost();
}
let wasLost = false;
link.addEventListener('state', () => {
  if (link.phase === 'lost') wasLost = true;
  else if (wasLost && link.live) { wasLost = false; networkHint = ''; }
  render();
});
setInterval(renderLost, 1000);

// Keep STOP above the on-screen keyboard where the page is not resized for it (iOS).
const vv = window.visualViewport;
vv?.addEventListener('resize', () => {
  document.documentElement.style.setProperty('--vh', vv.scale > 1.01 ? '100dvh' : `${vv.height}px`);
  if (vv.scale <= 1.01) window.scrollTo(0, 0);
});

render();
link.start();
