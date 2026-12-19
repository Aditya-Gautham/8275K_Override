// Input boundary: a controller adapter can supply the same normalized snapshot
// without knowing anything about Three.js, key codes, or autonomous playback.
export function createDriverInput() {
  const sources = new Map();
  const pressed = code => {
    for (const held of sources.values()) if (held === code) return true;
    return false;
  };
  return {
    press(source, code) { sources.set(source, code); },
    release(source) { sources.delete(source); },
    clear() { sources.clear(); },
    pressed,
    read() {
      const scale = pressed('ShiftLeft') || pressed('ShiftRight') ? .62 : 1;
      return {
        throttle: (pressed('KeyW') - pressed('KeyS')) * scale,
        turn: (pressed('KeyD') - pressed('KeyA')) * scale,
        raise: pressed('ArrowUp'), lower: pressed('ArrowDown'), home: pressed('KeyB'),
        close: pressed('KeyC'), open: pressed('KeyO'), toggle: pressed('KeyT'),
      };
    },
  };
}

// Sample on both edges so a quick tap between two animation frames isn't lost.
// An input may be active from a pointer and a physical key at the same time.
export function bindDriverControls({input, change, stop, reset}) {
  const bindings = new AbortController();
  const listen = (el, type, fn) => el.addEventListener(type, fn, {signal:bindings.signal});
  const keys = [...document.querySelectorAll('#driver [data-key]')];
  const supported = new Set([...keys.map(el => el.dataset.key), 'ShiftLeft', 'ShiftRight']);
  function down(source, code) { change(() => input.press(source, code)); }
  function up(source) { change(() => input.release(source)); }
  const fromKey = e => e.code === 'Enter' ? e.target.closest?.('[data-key]')?.dataset.key : e.code;
  listen(window,'keydown', e => {
    // On macOS, Command shortcuts can swallow keyup on a held movement key.
    if (e.key === 'Meta') { stop(); return; }
    if (e.ctrlKey || e.metaKey || e.altKey || e.target.closest?.('input,textarea,select,[contenteditable]')) return;
    const key = fromKey(e);
    if (!supported.has(key) && key !== 'Space' && key !== 'KeyR') return;
    e.preventDefault();
    if (e.repeat) return;
    if (key === 'Space') stop();
    else if (key === 'KeyR') reset();
    else down(e.code,key);
  });
  listen(window,'keyup', e => {
    if (supported.has(e.code) || e.code === 'Enter') up(e.code);
  });
  for (const button of keys) {
    listen(button,'pointerdown', e => {
      if (e.button !== 0) return;
      e.preventDefault();
      button.setPointerCapture(e.pointerId);
      down(e.pointerId,button.dataset.key);
    });
    listen(button,'pointerup', e => up(e.pointerId));
    listen(button,'pointercancel', e => up(e.pointerId));
    listen(button,'lostpointercapture', e => up(e.pointerId));
    listen(button,'contextmenu', e => e.preventDefault());
    // A non-pointer accessibility click has no preceding pointerdown.
    listen(button,'click', e => {
      if (e.detail !== 0) return;
      const source = Symbol();
      down(source,button.dataset.key);
      setTimeout(() => { if (!bindings.signal.aborted) up(source); }, 80);
    });
  }
  listen(window,'blur',stop);
  listen(window,'pagehide',stop);
  listen(document,'visibilitychange',() => { if (document.hidden) stop(); });
  listen(document.getElementById('driverStop'),'click',stop);
  listen(document.getElementById('driverReset'),'click',reset);
  return () => { bindings.abort(); input.clear(); };
}
