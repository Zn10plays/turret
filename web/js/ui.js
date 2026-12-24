// Small DOM helpers, notices, inline confirmation and themes.
// Anything that came from the server or the user is set as text, never HTML.

const SVG = 'http://www.w3.org/2000/svg';

export const $ = (id) => document.getElementById(id);

export function el(tag, props = {}, ...children) {
  const node = document.createElement(tag);
  for (const [k, v] of Object.entries(props)) {
    if (v === undefined || v === null || v === false) continue;
    if (k === 'class') node.className = v;
    else if (k === 'text') node.textContent = v;
    else if (k.startsWith('on')) node.addEventListener(k.slice(2), v);
    else node.setAttribute(k, v === true ? '' : v);
  }
  node.append(...children.filter((c) => c !== null && c !== undefined));
  return node;
}

export function icon(name) {
  const svg = document.createElementNS(SVG, 'svg');
  svg.setAttribute('class', 'icon');
  svg.setAttribute('aria-hidden', 'true');
  const use = document.createElementNS(SVG, 'use');
  use.setAttribute('href', `#i-${name}`);
  svg.append(use);
  return svg;
}

export function setIcon(svg, name) {
  const use = svg.firstElementChild;
  const href = `#i-${name}`;
  if (use.getAttribute('href') !== href) use.setAttribute('href', href);
}

// State arrives 10 times a second: only touch the DOM when something changed.
export function setText(node, text) {
  const s = String(text);
  if (node.textContent !== s) node.textContent = s;
}
export function setAttr(node, name, value) {
  if (value === null || value === false) {
    if (node.hasAttribute(name)) node.removeAttribute(name);
  } else {
    const s = value === true ? '' : String(value);
    if (node.getAttribute(name) !== s) node.setAttribute(name, s);
  }
}
export function show(node, on) { if (node.hidden === on) node.hidden = !on; }
export function setDisabled(node, why) {
  const off = Boolean(why);
  if (node.disabled !== off) node.disabled = off;
  setAttr(node, 'title', why || null);
}
export function setSwitch(node, on) { setAttr(node, 'aria-checked', on ? 'true' : 'false'); }

export function notice(text, kind = 'info', ms = kind === 'error' ? 8000 : 4000) {
  const box = $('notices');
  for (const old of [...box.children]) if (old.dataset.text === text) old.remove();
  const n = el('div', { class: `notice ${kind}` }, icon(kind === 'error' ? 'fault' : 'ok'), el('span', { text }));
  n.dataset.text = text;
  n.addEventListener('click', () => n.remove());
  box.append(n);
  while (box.children.length > 3) box.firstElementChild.remove();
  setTimeout(() => n.remove(), ms);
}

// Report a refused request. Returns whether it worked.
export async function report(promise, what) {
  const r = await promise;
  if (!r.ok) notice(`${what}: ${r.error || 'refused'}`, 'error');
  return r.ok;
}

// Asks inside `slot`, in the page flow. Never an overlay: nothing may cover
// STOP. Resolves false when STOP is pressed or another question replaces it.
export function confirmIn(slot, { lines, yes, no = 'Cancel' }) {
  return new Promise((resolve) => {
    slot.dispatchEvent(new Event('replaced'));
    const done = (answer) => {
      window.removeEventListener('turret-stop', cancel);
      slot.removeEventListener('replaced', cancel);
      slot.replaceChildren();
      resolve(answer);
    };
    const cancel = () => done(false);
    window.addEventListener('turret-stop', cancel);
    slot.addEventListener('replaced', cancel);
    const noBtn = el('button', { type: 'button', text: no, onclick: cancel });
    slot.replaceChildren(el('div', { class: 'confirm', role: 'group' },
      ...lines.map((text) => el('p', { text })),
      el('div', { class: 'row' },
        el('button', { type: 'button', class: 'primary', text: yes, onclick: () => done(true) }), noBtn)));
    noBtn.focus({ preventScroll: true });
    slot.scrollIntoView({ block: 'nearest' });
  });
}

// ------------------------------------------------------------------ format
export const deg = (rev) => `${fixed(rev * 360, 1)}°`;
export function fixed(v, digits) {
  if (!Number.isFinite(v)) return '-';
  const s = v.toFixed(digits);
  return Number(s) === 0 ? (0).toFixed(digits) : s;  // no "-0.0"
}
export function bytes(n) {
  if (n >= 1e6) return `${(n / 1e6).toFixed(1)} MB`;
  return `${Math.max(1, Math.round(n / 1e3))} kB`;
}
export const capital = (s) => s.charAt(0).toUpperCase() + s.slice(1);

// ------------------------------------------------------------------ themes
const THEMES = { dark: 'Dark', red: 'Night red', light: 'Daylight' };
const BAR = { dark: '#0f1114', red: '#000000', light: '#f3f4f2' };

export function setupTheme(button) {
  const names = Object.keys(THEMES);
  let current = 'dark';
  try { current = localStorage.getItem('turret-theme') || 'dark'; } catch { /* storage blocked */ }
  if (!THEMES[current]) current = 'dark';
  const apply = () => {
    document.documentElement.dataset.theme = current;
    document.querySelector('meta[name=theme-color]').content = BAR[current];
    button.replaceChildren(icon('theme'), THEMES[current]);
    const next = names[(names.indexOf(current) + 1) % names.length];
    button.setAttribute('aria-label', `Theme: ${THEMES[current]}. Change to ${THEMES[next]}`);
  };
  button.addEventListener('click', () => {
    current = names[(names.indexOf(current) + 1) % names.length];
    try { localStorage.setItem('turret-theme', current); } catch { /* storage blocked */ }
    apply();
  });
  apply();
}
