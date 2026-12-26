// Something that needs a second of holding: a button (pointer or Enter) and
// optionally a key, wired up elsewhere through begin() and cancel(). `why()`
// returns the reason it cannot be used, or null. Letting go, sliding off, blur,
// a hidden tab or STOP before the time is up cancels it.

export const HOLD_MS = 1000;

export function setupHold(button, { why, done, refused = () => {}, changed = () => {} }) {
  let timer = 0;
  const set = (on) => { button.classList.toggle('holding', on); changed(on); };
  const cancel = () => {
    if (!timer) return;
    clearTimeout(timer);
    timer = 0;
    set(false);
  };
  const begin = () => {
    if (timer) return;
    const reason = why();
    if (reason) { refused(reason); return; }
    timer = setTimeout(() => {
      const ok = !why() && !document.hidden && document.hasFocus();
      cancel();
      if (ok) done();
    }, HOLD_MS);
    set(true);
  };
  button.style.setProperty('--hold-ms', `${HOLD_MS}ms`);
  button.addEventListener('pointerdown', (e) => {
    if (e.pointerType === 'mouse' && e.button !== 0) return;
    if (!e.isPrimary) { cancel(); return; }
    button.setPointerCapture(e.pointerId);
    begin();
  });
  button.addEventListener('pointermove', (e) => {
    if (!timer || !button.hasPointerCapture(e.pointerId)) return;
    const b = button.getBoundingClientRect();
    if (e.clientX < b.left || e.clientX > b.right || e.clientY < b.top || e.clientY > b.bottom) cancel();
  });
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture', 'blur']) button.addEventListener(type, cancel);
  button.addEventListener('contextmenu', (e) => e.preventDefault());
  button.addEventListener('keydown', (e) => {
    if (e.key !== 'Enter') return;
    e.preventDefault();
    if (!e.repeat) begin();
  });
  button.addEventListener('keyup', (e) => { if (e.key === 'Enter') cancel(); });
  window.addEventListener('blur', cancel);
  window.addEventListener('turret-stop', cancel);
  document.addEventListener('visibilitychange', cancel);
  return { begin, cancel };
}
