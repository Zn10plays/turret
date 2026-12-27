// Camera panel: on/off, presets, image settings, region, snapshots.

import { el, icon, setText, show, setDisabled, notice, report, confirmIn, bytes, capital, fixed } from './ui.js';
import { NumberField, Switch } from './fields.js';
import { RoiEditor } from './roi.js';

const SHOWN = 5;   // snapshots listed before "Show all"

export function setupCameras(link, stage, host) {
  let target = '';          // camera name, or 'both'
  const present = () => stage.cameras;
  const shownCamera = () => present().find((c) => c.name === target) || stage.camera;
  const apply = (settings) => report(
    link.request({ type: 'camera', camera: target === 'both' ? '' : shownCamera()?.name || '', settings }), 'Camera setting');

  const power = new Switch('Camera', (on) => report(link.request({ type: 'stream', on }), 'Camera'));
  const snap = el('button', { type: 'button', text: 'Snapshot', onclick: async () => {
    if (await report(link.request({ type: 'snapshot' }), 'Snapshot')) notice('Snapshot requested.');
  } });
  const stats = el('span', { class: 'dim' });
  const missing = el('p', { class: 'dim', hidden: true });
  const picker = el('div', { class: 'segments', role: 'group', 'aria-label': 'Camera to show and change' });

  const exposure = new NumberField({ label: 'Exposure', unit: 'µs', min: 10, max: 1e6, step: 'any', log: true, digits: 1,
    send: (v) => apply({ exposure_us: v }) });
  const auto = new Switch('Auto', (on) => apply({ auto_exposure: on }));
  auto.node.setAttribute('aria-label', 'Auto exposure');
  exposure.node.firstElementChild.append(auto.node);
  const gain = new NumberField({ label: 'Gain', unit: 'dB', min: 0, max: 24, step: 'any', digits: 1, send: (v) => apply({ gain_db: v }) });
  const rate = new NumberField({ label: 'Rate limit', unit: 'fps', min: 0, max: 500, step: 'any', digits: 1, zero: 'no limit',
    send: (v) => apply({ frame_rate_hz: v }) });
  const turned = new Switch('Mounted upside down', (on) => apply({ upside_down: on }));
  const roi = new RoiEditor(apply);
  const fields = [exposure, gain, rate, roi];

  // --------------------------------------------------------------- presets
  const presetList = el('div', { class: 'chips' });
  const presetConfirm = el('div', { class: 'slot' });
  const presetName = el('input', { type: 'text', maxlength: 40, 'aria-label': 'Name for a new preset', placeholder: 'Save as' });
  const presetSave = el('button', { type: 'submit', text: 'Save' });
  const presetDelete = el('button', { type: 'button', class: 'quiet', text: 'Delete', onclick: async () => {
    const name = link.state.vision.preset;
    if (await confirmIn(presetConfirm, { lines: [`Delete preset "${name}"?`], yes: 'Delete' })) {
      report(link.request({ type: 'preset_delete', name }), 'Delete preset');
    }
  } });
  const presetForm = el('form', { class: 'row', autocomplete: 'off' }, presetName, presetSave, presetDelete);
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
    presetList.replaceChildren(...(v.presets || []).map((name) => el('button', { type: 'button', 'aria-pressed': String(name === v.preset),
      onclick: () => report(link.request({ type: 'preset', name }), 'Preset') }, el('span', { text: name }))));
    setText(presetDelete, v.preset ? `Delete ${v.preset}` : 'Delete');
  }

  // --------------------------------------------------------------- gallery
  const gallery = el('ul', { class: 'gallery' });
  const galleryNote = el('p', { class: 'dim' });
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
      save.append(icon('save'));
      save.setAttribute('aria-label', `Download ${f.name}`);
      return el('li', {},
        el('button', { type: 'button', class: 'quiet file', 'aria-expanded': String(open === f.name), title: f.name, onclick: () => view(f.name) },
          el('span', { text: new Date(f.unix_ms).toLocaleString([], { dateStyle: 'short', timeStyle: 'medium' }) }), el('span', { class: 'dim', text: bytes(f.bytes) })),
        save);
    }));
    show(more, files.length > SHOWN);
    setText(more, all ? 'Show fewer' : `Show all ${files.length}`);
  }

  host.append(
    el('div', { class: 'row' }, power.node, snap, stats), missing, picker,
    el('h3', { text: 'Presets' }), presetList, presetConfirm, presetForm,
    el('h3', { text: 'Image' }), el('div', { class: 'row' }, turned.node), exposure.node, gain.node, rate.node,
    el('h3', { text: 'Region' }), roi.node,
    el('h3', { text: 'Snapshots' }), galleryNote, viewer, gallery, more);

  let pickerKey = '';
  function renderPicker(cams) {
    const names = cams.map((c) => c.name);
    const options = names.length > 1 ? [...names, 'both'] : names;
    if (!options.includes(target)) target = stage.camera?.name || '';
    const key = `${options}|${target}`;
    if (key === pickerKey) return;
    pickerKey = key;
    for (const f of [...fields, auto, turned]) f.reset();
    show(picker, options.length > 1);
    picker.replaceChildren(...options.map((name) => el('button', { type: 'button', text: capital(name),
      'aria-pressed': String(name === target), onclick: () => { target = name; if (name !== 'both') stage.wish = name; stage.render(); render(); } })));
  }

  function render() {
    const { live, state: { vision: v } } = link;
    const cams = present();
    const c = shownCamera();
    const none = !v.enabled ? 'Cameras are turned off in the configuration.' : v.loaned_to ? `Lent to ${v.loaned_to}.` : !c ? 'No camera connected.' : '';
    const usable = live && !none;
    show(missing, Boolean(none));
    setText(missing, none);
    power.sync(v.streaming);
    setDisabled(power.node, usable ? null : 'Not available now');
    setDisabled(snap, usable && cams.some((x) => x.state === 'streaming') ? null : 'No camera is running');
    const age = stage.video?.lag(link);
    setText(stats, c ? `${fixed(c.fps, 0)} of ${fixed(c.max_fps, 0)} fps${age ? `, delay ${age} ms` : ''}${c.dropped ? `, ${c.dropped} lost` : ''}${v.mode === 'stereo' && v.sync === 'not-synced' ? ', not synced' : ''}` : '');
    renderPicker(cams);
    if (c && live) {
      exposure.sync(c.exposure_us);
      gain.sync(c.gain_db);
      rate.sync(c.frame_rate_limit);
      auto.sync(c.auto_exposure);
      turned.sync(Boolean(c.upside_down));
      roi.sync(c.sensor_width, c.sensor_height, c.roi);
    }
    exposure.disable(!usable || auto.on);
    gain.disable(!usable);
    rate.disable(!usable);
    auto.node.disabled = !usable;
    turned.node.disabled = !usable;
    roi.disable(!usable || !c?.sensor_width);
    renderPresets(v);
    for (const b of presetList.children) b.disabled = !usable;
    presetSave.disabled = !usable;
    presetDelete.disabled = !usable || !v.preset;
    if (live && v.last_snapshot !== lastSnapshot) { lastSnapshot = v.last_snapshot; loadGallery(); }
  }
  return { render };
}
