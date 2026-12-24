// System section: health, network, log.

import { $, el, icon, setIcon, setText, show, setDisabled, report, confirmIn, capital, fixed } from './ui.js';

export const HOTSPOT_NAME = 'turret';
export const HOTSPOT_URL = 'http://10.42.0.1:8080';
const PI_NAME_URL = 'http://pi.local:8080';
const LOG_MAX = 1000;
const LEVELS = { info: 0, warn: 1, warning: 1, error: 2 };

export function setupSystem(link, { onNetworkSwitch }) {
  const host = $('system');

  // ----------------------------------------------------------------- health
  const list = el('ul', { class: 'health frozen' });
  const rows = {};
  for (const [key, name] of [['motors', 'Motors'], ['loop', 'Control loop'], ['ps4', 'PS4 controller'], ['cameras', 'Cameras'], ['loans', 'Loans']]) {
    rows[key] = { icon: icon('unknown'), text: el('span', { class: 'what', text: '-' }) };
    list.append(el('li', {}, rows[key].icon, el('strong', { text: name }), rows[key].text));
  }
  const version = el('p', { class: 'hint' });
  const row = (key, level, text) => {
    setIcon(rows[key].icon, { ok: 'ok', off: 'off', bad: 'fault' }[level]);
    rows[key].icon.parentElement.dataset.level = level;
    setText(rows[key].text, text);
  };

  function renderHealth(s) {
    const m = s.motion;
    const v = s.vision;
    const sim = m.simulated ? ' (simulated)' : '';
    const silent = ['yaw', 'pitch'].filter((a) => !m[a]?.online);
    if (m.state === 'on_loan') row('motors', 'off', `On loan to ${m.loaned_to}`);
    else if (m.state === 'unavailable') row('motors', 'bad', `${m.fault || 'Not reachable'}. Retrying.`);
    else if (m.state === 'fault') row('motors', 'bad', m.fault || 'Fault');
    else if (silent.length) row('motors', 'bad', `No reply from ${silent.join(' and ')}`);
    else row('motors', 'ok', `Both answering${sim}`);

    row('loop', m.state === 'on_loan' || m.state === 'unavailable' ? 'off' : 'ok',
      `${fixed(m.loop_hz, 0)} Hz, worst cycle ${fixed(m.loop_worst_ms, 1)} ms, ${m.overruns} overruns`);

    const p = s.ps4;
    row('ps4', p.connected ? 'ok' : 'off', !p.enabled ? 'Turned off in the configuration'
      : p.connected ? p.device || 'Connected' : 'Not connected. Pair or switch it on at any time.');

    const bad = (v.cameras || []).filter((c) => c.state === 'error');
    const here = (v.cameras || []).filter((c) => c.state !== 'absent');
    if (!v.enabled) row('cameras', 'off', 'Turned off in the configuration');
    else if (v.loaned_to) row('cameras', 'off', `On loan to ${v.loaned_to}`);
    else if (bad.length) row('cameras', 'bad', bad.map((c) => `${capital(c.name)}: ${c.error || 'error'}`).join('; '));
    else if (!here.length) row('cameras', 'off', 'None connected');
    else {
      const pair = v.mode === 'stereo' ? `; ${fixed(v.pair_hz, 0)} pairs/s, ${v.sync === 'not-synced' ? 'not synced' : `sync ${v.sync}`}, skew ${fixed(v.skew_ms, 2)} ms` : '';
      row('cameras', 'ok', here.map((c) => `${capital(c.name)} ${c.model || ''} ${c.serial ? `(${c.serial})` : ''}`.trim()).join(', ')
        + (v.simulated ? ' (simulated)' : '') + pair);
    }

    const loans = [];
    if (m.state === 'on_loan') loans.push(`motors to ${m.loaned_to}`);
    if (v.loaned_to) loans.push(`cameras to ${v.loaned_to}`);
    row('loans', 'off', loans.length ? capital(loans.join(', ')) : 'Nothing on loan');
    setText(version, link.version ? `Version ${link.version}` : '');
  }

  // ---------------------------------------------------------------- network
  const net = { mode: el('dd'), ssid: el('dd'), signal: el('dd'), addresses: el('dd') };
  const netList = el('dl', { class: 'frozen' }, el('dt', { text: 'Wi-Fi' }), net.mode, el('dt', { text: 'Network' }), net.ssid,
    el('dt', { text: 'Signal' }), net.signal, el('dt', { text: 'Addresses' }), net.addresses);
  const netBtn = el('button', { type: 'button' });
  const netConfirm = el('div', { class: 'slot' });
  const netNote = el('p', { class: 'hint' });
  const port = location.port ? `:${location.port}` : '';
  const isWired = (a) => /^(eth|en)/.test(a.interface);

  netBtn.addEventListener('click', async () => {
    const n = link.state.network;
    const on = n.mode !== 'hotspot';
    const wired = n.addresses.filter(isWired);
    const direct = wired.some((a) => a.ip === location.hostname);
    const where = on
      ? `Then join the Wi-Fi network "${HOTSPOT_NAME}" and open ${HOTSPOT_URL}`
      : `Then join the same Wi-Fi as the Pi and open ${PI_NAME_URL}`;
    const lines = [
      on ? `The Pi leaves ${n.ssid ? `"${n.ssid}"` : 'its Wi-Fi'} and starts its own network. It has no internet while the hotspot is on.`
        : `The hotspot "${HOTSPOT_NAME}" goes off and the Pi joins a Wi-Fi network it knows. If it finds none, the hotspot comes back.`,
      direct ? 'You are on the wired address, so this page should stay connected.' : `This page may disconnect. ${where}`,
    ];
    if (wired.length && !direct) lines.push(`By cable: http://${wired[0].ip}${port}`);
    if (link.state.motion.state === 'armed') lines.push('The turret is armed. If the connection drops it brakes, holds, then disarms.');
    if (!await confirmIn(netConfirm, { lines, yes: on ? 'Start hotspot' : 'Use known Wi-Fi' })) return;
    if (!direct) onNetworkSwitch(`The Pi is changing networks. ${where}`);
    const r = await link.request({ type: 'hotspot', on });
    // A lost connection is what was announced, not a failure.
    if (!r.ok && link.live) { onNetworkSwitch(''); report(Promise.resolve(r), 'Network'); }
  });

  let addressKey = '';
  function renderNetwork(s) {
    const n = s.network;
    setText(net.mode, { wifi: 'Connected to a network', hotspot: 'Own hotspot', offline: 'Not connected' }[n.mode] || n.mode);
    setText(net.ssid, n.ssid || (n.mode === 'hotspot' ? HOTSPOT_NAME : '-'));
    setText(net.signal, n.mode === 'wifi' ? `${n.signal}%` : '-');
    const key = JSON.stringify(n.addresses);
    if (key !== addressKey) {
      addressKey = key;
      net.addresses.replaceChildren(...((n.addresses || []).length ? n.addresses.map((a) => el('div', { text: `${a.ip} (${a.interface})` })) : ['-']));
    }
    setText(netBtn, n.mode === 'hotspot' ? 'Switch to known Wi-Fi' : 'Switch to hotspot');
    setDisabled(netBtn, !link.live ? 'No connection' : !n.available ? 'Network switching is not available' : null);
    setText(netNote, n.available ? '' : 'Network switching is not available on this turret.');
  }

  // -------------------------------------------------------------------- log
  const box = el('ol', { class: 'log', tabindex: '0', 'data-keys': true, 'aria-label': 'Log' });
  const pause = el('button', { type: 'button', text: 'Pause', 'aria-pressed': 'false' });
  const entries = [];
  const seen = new Set();
  let level = 0;
  let paused = false;
  let missed = 0;
  const filters = el('div', { class: 'segments', role: 'group', 'aria-label': 'Lowest level shown' },
    ...['All', 'Warnings', 'Errors'].map((text, i) => el('button', { type: 'button', text, 'aria-pressed': i === 0 ? 'true' : 'false', onclick: (e) => {
      level = i;
      for (const b of filters.children) b.setAttribute('aria-pressed', b === e.currentTarget ? 'true' : 'false');
      redraw();
    } })));
  const rank = (e) => LEVELS[e.level] ?? 0;
  const line = (e) => el('li', { class: ['info', 'warn', 'error'][rank(e)] },
    el('time', { text: new Date(e.unix_ms).toLocaleTimeString([], { hour12: false }) }),
    el('span', { class: 'level', text: ['', 'Warning', 'Error'][rank(e)] }),
    el('span', { class: 'mod', text: e.module }), el('span', { class: 'text', text: e.text }));
  const toEnd = () => { box.scrollTop = box.scrollHeight; };
  function redraw() {
    const visible = entries.filter((e) => rank(e) >= level);
    box.replaceChildren(...(visible.length ? visible.map(line) : [el('li', { class: 'info', text: 'Nothing to show.' })]));
    box.dataset.empty = visible.length ? '' : 'yes';
    toEnd();
  }
  pause.addEventListener('click', () => {
    paused = !paused;
    missed = 0;
    pause.setAttribute('aria-pressed', paused ? 'true' : 'false');
    setText(pause, paused ? 'Resume' : 'Pause');
    if (!paused) redraw();
  });
  link.addEventListener('log', (ev) => {
    // After a reconnect the server repeats lines; after a restart it counts from 1 again.
    const fresh = ev.detail.filter((e) => { const k = `${e.seq}:${e.unix_ms}`; if (seen.has(k)) return false; seen.add(k); return true; });
    if (!fresh.length) return;
    entries.push(...fresh);
    for (const e of entries.splice(0, Math.max(0, entries.length - LOG_MAX))) seen.delete(`${e.seq}:${e.unix_ms}`);
    if (paused) { missed += fresh.length; setText(pause, `Resume (${missed} new)`); return; }
    const visible = fresh.filter((e) => rank(e) >= level);
    if (!visible.length) return;
    if (box.dataset.empty === 'yes' || !box.children.length) { redraw(); return; }
    const following = box.scrollHeight - box.scrollTop - box.clientHeight < 30;
    box.append(...visible.map(line));
    while (box.children.length > LOG_MAX) box.firstElementChild.remove();
    if (following) toEnd();
  });

  host.append(
    el('div', { class: 'panel' }, el('h2', { text: 'Health' }), list, version),
    el('div', { class: 'panel' }, el('h2', { text: 'Network' }), netList, netBtn, netConfirm, netNote),
    el('div', { class: 'panel wide' }, el('h2', { text: 'Log' }), el('div', { class: 'row' }, filters, pause), box));
  redraw();

  return {
    scrollLog: toEnd,
    render() {
      if (!link.state) { netBtn.disabled = true; setText(netBtn, 'Switch to hotspot'); return; }
      if (link.live) renderHealth(link.state);
      renderNetwork(link.state);
    },
  };
}
