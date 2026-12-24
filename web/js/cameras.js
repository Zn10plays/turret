// Live tiles and the camera settings section.

import { $, el, icon, setIcon, setText, show, setDisabled, notice, report, confirmIn, bytes, capital, fixed } from './ui.js';
import { Video } from './video.js';
import { NumberField, Switch } from './fields.js';
import { RoiEditor } from './roi.js';

const SHOWN = 8;   // snapshots listed before "Show all"

export function setupCameras(link) {
  const tiles = new Map();
  const live = $('live');
  const emptyLine = el('p', { class: 'slim', hidden: true });
  const videos = el('div', { class: 'videos' });
  live.append(videos, emptyLine);

  function tile(name) {
    let t = tiles.get(name);
    if (t) return t;
    t = {
      frame: el('div', { class: 'video' }), overlay: el('p', { class: 'overlay' }),
      caption: el('span', { class: 'stats' }), extra: el('span', { class: 'stats extra' }), sync: el('span', { class: 'sync' }, icon('ok'), el('span')),
      slim: el('p', { class: 'slim absent' }),
    };
    t.frame.append(t.overlay);
    t.figure = el('figure', {}, t.frame, el('figcaption', {}, el('strong', { text: capital(name) }), t.caption, t.extra, t.sync));
    t.video = new Video(link.backend, name, t.frame);
    videos.append(t.figure);
    live.append(t.slim);
    tiles.set(name, t);
    return t;
  }

  // --------------------------------------------------------------- settings
  let target = '';          // camera name, or 'both'
  const present = () => (link.state?.vision.cameras || []).filter((c) => c.state !== 'absent');
  const shownCamera = () => present().find((c) => c.name === target) || present()[0];
  const apply = (settings) => report(
    link.request({ type: 'camera', camera: target === 'both' ? '' : shownCamera()?.name || '', settings }), 'Camera setting');

  const power = new Switch('Cameras', (on) => report(link.request({ type: 'stream', on }), 'Cameras'));
  const snap = el('button', { type: 'button', text: 'Snapshot', onclick: async () => {
    if (await report(link.request({ type: 'snapshot' }), 'Snapshot')) notice('Snapshot requested.');
  } });
  const why = el('p', { class: 'slim', hidden: true });
  const picker = el('div', { class: 'segments', role: 'group', 'aria-label': 'Camera to change' });
  const note = el('p', { class: 'hint' });

  const exposure = new NumberField({ label: 'Exposure', unit: 'µs', min: 10, max: 1e6, step: 'any', log: true, digits: 1,
    send: (v) => apply({ exposure_us: v }) });
  const gain = new NumberField({ label: 'Gain', unit: 'dB', min: 0, max: 24, step: 'any', digits: 1, send: (v) => apply({ gain_db: v }) });
  const auto = new Switch('Auto exposure', (on) => apply({ auto_exposure: on }));
  const fastest = el('button', { type: 'button', class: 'quiet', text: 'No limit', onclick: () => apply({ frame_rate_hz: 0 }) });
  const rate = new NumberField({ label: 'Frame rate limit', unit: 'fps', min: 0, max: 500, step: 'any', digits: 1,
    send: (v) => apply({ frame_rate_hz: v }), extra: el('div', { class: 'row tight' }, fastest, el('span', { class: 'hint', text: '0 means as fast as possible' })) });
  const roi = new RoiEditor(apply);
  const fields = [exposure, gain, rate, roi];

  // --------------------------------------------------------------- presets
  const presetList = el('ul', { class: 'presets' });
  const presetConfirm = el('div', { class: 'slot' });
  const presetName = el('input', { type: 'text', maxlength: 40, 'aria-label': 'Name for a new preset', placeholder: 'New preset name' });
  const presetForm = el('form', { class: 'row', autocomplete: 'off' }, presetName, el('button', { type: 'submit', text: 'Save current' }));
  presetForm.addEventListener('submit', async (e) => {
    e.preventDefault();
    const name = presetName.value.trim();
    if (!name) { presetName.focus(); return; }
    if (await report(link.request({ type: 'preset_save', name }), 'Save preset')) { presetName.value = ''; notice('Preset saved.'); }
  });
  let presetKey = '';
  function renderPresets(v) {
    const key = JSON.stringify([v.presets, v.preset]);
    if (key === presetKey) return;
    presetKey = key;
    presetList.replaceChildren(...(v.presets || []).map((name) => {
      const active = name === v.preset;
      return el('li', {},
        el('button', { type: 'button', class: active ? 'preset active' : 'preset', 'aria-pressed': active ? 'true' : 'false',
          onclick: () => report(link.request({ type: 'preset', name }), 'Preset') },
          active ? icon('ok') : null, el('span', { text: name })),
        el('button', { type: 'button', class: 'quiet', text: 'Delete', 'aria-label': `Delete preset ${name}`, onclick: async () => {
          if (await confirmIn(presetConfirm, { lines: [`Delete preset "${name}"?`], yes: 'Delete' })) {
            report(link.request({ type: 'preset_delete', name }), 'Delete preset');
          }
        } }));
    }));
  }

  // --------------------------------------------------------------- gallery
  const gallery = el('ul', { class: 'gallery' });
  const galleryNote = el('p', { class: 'hint' });
  const more = el('button', { type: 'button', class: 'quiet', hidden: true, onclick: () => { all = !all; renderGallery(); } });
  const viewer = el('div', { class: 'viewer', hidden: true });
  let files = [];
  let all = false;
  let open = '';
  let lastSnapshot = null;

  async function loadGallery() {
    try {
      files = await link.backend.listSnapshots();
      setText(galleryNote, files.length ? '' : 'No snapshots yet.');
    } catch (e) { setText(galleryNote, `Could not load the list: ${e.message}`); }
    renderGallery();
  }
  function view(name) {
    open = open === name ? '' : name;
    viewer.replaceChildren(...(open ? [link.backend.snapshotImage(open)] : []));
    show(viewer, Boolean(open));
    renderGallery();
  }
  function renderGallery() {
    gallery.replaceChildren(...files.slice(0, all ? files.length : SHOWN).map((f) => {
      const save = link.backend.snapshotLink(f.name);
      save.className = 'button quiet';
      save.textContent = 'Download';
      save.setAttribute('aria-label', `Download ${f.name}`);
      return el('li', {},
        el('span', { class: 'file' }, el('span', { class: 'fname', text: f.name }),
          el('span', { class: 'hint', text: `${new Date(f.unix_ms).toLocaleString()}, ${bytes(f.bytes)}` })),
        el('button', { type: 'button', class: 'quiet', text: open === f.name ? 'Hide' : 'View', onclick: () => view(f.name) }), save);
    }));
    show(more, files.length > SHOWN);
    setText(more, all ? 'Show fewer' : `Show all ${files.length}`);
  }

  const settings = el('div', { class: 'cam-settings' },
    el('div', { class: 'panel' }, el('h2', { text: 'Image' }), picker, note, exposure.node, el('div', { class: 'row' }, auto.node), gain.node, rate.node),
    el('div', { class: 'panel' }, el('h2', { text: 'Region' }), roi.node),
    el('div', { class: 'panel' }, el('h2', { text: 'Presets' }), presetList, presetConfirm, presetForm));
  const galleryPanel = el('div', { class: 'panel' }, el('h2', { text: 'Snapshots' }), galleryNote, viewer, gallery, more);
  $('cameras').append(el('div', { class: 'row cam-bar' }, power.node, snap), why, settings, galleryPanel);

  let pickerKey = '';
  function renderPicker(cams) {
    const names = cams.map((c) => c.name);
    const options = names.length > 1 ? [...names, 'both'] : names;
    if (!options.includes(target)) { target = options[0] || ''; }
    const key = `${options}|${target}`;
    if (key === pickerKey) return;
    pickerKey = key;
    for (const f of [...fields, auto]) f.reset();
    show(picker, options.length > 1);
    picker.replaceChildren(...options.map((name) => el('button', { type: 'button', text: capital(name),
      'aria-pressed': name === target ? 'true' : 'false', onclick: () => { target = name; render(); } })));
  }

  // ---------------------------------------------------------------- render
  function overlayText(c, v) {
    if (!link.live) return 'No connection';
    if (c.state === 'error') return c.error || 'Camera error';
    if (v.loaned_to) return `On loan to ${v.loaned_to}`;
    if (!v.streaming) return 'Cameras are off';
    if (c.state !== 'streaming') return 'Starting';
    return '';
  }

  function render() {
    const s = link.state;
    if (!s) { show(emptyLine, true); setText(emptyLine, 'Waiting for the turret.'); show(settings, false); show(galleryPanel, false); power.node.disabled = snap.disabled = true; return; }
    const v = s.vision;
    const cams = present();
    const lines = !v.enabled ? 'Cameras are turned off in the configuration.'
      : v.loaned_to ? `Cameras are on loan to ${v.loaned_to}.`
      : !cams.length ? 'No camera connected. One plugged in later appears here by itself.' : '';
    show(emptyLine, Boolean(lines));
    setText(emptyLine, lines);

    for (const c of v.cameras || []) {
      const t = tile(c.name);
      const here = c.state !== 'absent' && !lines;
      show(t.figure, here);
      show(t.slim, !here && !lines);
      setText(t.slim, `${capital(c.name)} camera: not connected`);
      t.video.setWanted(here && link.live && c.state === 'streaming');
      if (!here) continue;
      const over = overlayText(c, v);
      show(t.overlay, Boolean(over));
      setText(t.overlay, over);
      t.figure.classList.toggle('stale', !link.live);
      if (c.roi.width && c.roi.height) {
        const ratio = `${c.roi.width} / ${c.roi.height}`;
        if (t.ratio !== ratio) { t.ratio = ratio; t.figure.style.setProperty('--ratio', c.roi.width / c.roi.height); }
      }
      setText(t.caption, `${fixed(c.fps, 0)} fps`);
      setText(t.extra, `max ${fixed(c.max_fps, 0)}, ${c.roi.width} × ${c.roi.height}, ${c.dropped} dropped`);
      const stereo = v.mode === 'stereo';
      show(t.sync, stereo);
      if (stereo) {
        const ok = v.sync === 'cable' || v.sync === 'software';
        setIcon(t.sync.firstElementChild, ok ? 'ok' : 'fault');
        t.sync.classList.toggle('warn', !ok);
        setText(t.sync.lastElementChild, ok ? `Synced (${v.sync})` : 'Not synced');
      }
    }
    videos.dataset.count = lines ? 0 : cams.length;

    const usable = link.live && v.enabled && !v.loaned_to;
    power.sync(v.streaming);
    setDisabled(power.node, usable ? null : 'Not available now');
    setDisabled(snap, !usable ? 'Not available now' : !cams.some((c) => c.state === 'streaming') ? 'No camera is running' : null);
    show(why, Boolean(lines));
    setText(why, lines);
    show(settings, !lines);
    show(galleryPanel, true);
    if (!lines) {
      renderPicker(cams);
      const c = shownCamera();
      const stereo = cams.length > 1;
      show(note, stereo);
      setText(note, target === 'both' ? `Changes go to both cameras. Showing the values of the ${c.name} one.`
        : 'Region size always applies to both cameras.');
      if (link.live) {
        exposure.sync(c.exposure_us);
        gain.sync(c.gain_db);
        rate.sync(c.frame_rate_limit);
        auto.sync(c.auto_exposure);
        roi.sync(c.sensor_width, c.sensor_height, c.roi);
      }
      exposure.disable(!usable || auto.on);
      gain.disable(!usable);
      rate.disable(!usable);
      fastest.disabled = auto.node.disabled = !usable;
      roi.disable(!usable || !c.sensor_width);
      renderPresets(v);
      for (const b of presetList.querySelectorAll('button')) b.disabled = !usable;
      presetForm.lastElementChild.disabled = !usable;
    }
    if (link.live && v.last_snapshot !== lastSnapshot) { lastSnapshot = v.last_snapshot; loadGallery(); }
  }
  render();
  return { render };
}
