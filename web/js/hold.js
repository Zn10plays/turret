// Press-and-hold button (pointer or the Enter key). `why()` returns the reason
// it cannot be used, or null. Letting go, sliding off, blur, a hidden tab or
// STOP before the time is up cancels it.

const HOLD_MS = 1000;

export function setupHold(button, { why, done }) {
  let timer = 0;
  const cancel = () => {
    clearTimeout(timer);
    timer = 0;
    button.classList.remove('holding');
  };
  const begin = () => {
    if (timer || button.disabled || why()) return;
    button.classList.add('holding');
    timer = setTimeout(() => {
      const ok = timer && !why() && !document.hidden && document.hasFocus();
      cancel();
      if (ok) done();
    }, HOLD_MS);
  };
  button.style.setProperty('--hold-ms', `${HOLD_MS}ms`);
  button.addEventListener('pointerdown', (e) => {
    if (e.pointerType === 'mouse' && e.button !== 0) return;
    if (!e.isPrimary) { cancel(); return; }
    button.setPointerCapture(e.pointerId);
    begin();
  });
  button.addEventListener('pointermove', (e) => {
    if (!timer) return;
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
  return { cancel, get holding() { return timer !== 0; } };
}
