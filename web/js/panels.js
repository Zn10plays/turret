// The views that open over the picture: one at a time, never over STOP.

import { $, setAttr, show } from './ui.js';

const NAMES = ['camera', 'aim', 'system', 'help'];

export class Panels extends EventTarget {
  constructor() {
    super();
    this.open = '';
    for (const b of document.querySelectorAll('#menu [data-panel]')) b.addEventListener('click', () => this.toggle(b.dataset.panel));
    $('menu-button').addEventListener('click', () => this.#menu($('menu').dataset.open === undefined));
    $('panel-close').addEventListener('click', () => this.toggle(''));
    // Escape stops the motors as well; see stop.js.
    window.addEventListener('turret-stop', (e) => { if (e.detail === 'Escape') this.toggle(''); });
  }

  toggle(name) {
    this.open = name === this.open ? '' : name;
    this.#menu(false);
    for (const n of NAMES) show($(`panel-${n}`), n === this.open);
    show($('panel'), Boolean(this.open));
    setAttr(document.documentElement, 'data-panel', this.open || null);
    for (const b of document.querySelectorAll('#menu [data-panel]')) setAttr(b, 'aria-pressed', String(b.dataset.panel === this.open));
    this.dispatchEvent(new Event('change'));
  }
  #menu(open) {
    setAttr($('menu'), 'data-open', open);
    setAttr($('menu-button'), 'aria-expanded', String(open));
  }
}
