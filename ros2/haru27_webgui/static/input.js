// Commands use the robot frame: forward +x, left +y, counterclockwise +w.
const HOLD = 0, MANUAL = 1, AUTO = 2, RESET = 3;
const A = 1 << 0, B = 1 << 1, Y = 1 << 3, LB = 1 << 4;
const MOTION = ['KeyW', 'KeyS', 'KeyA', 'KeyD', 'KeyQ', 'KeyE'];
const SHORTCUTS = new Set([...MOTION, 'KeyM', 'KeyP', 'Space', 'ShiftLeft', 'ShiftRight']);
const EDITABLE = 'input, textarea, select, [contenteditable]:not([contenteditable=false]), '
  + '[role=textbox], [role=combobox], [role=slider]';

function clamp(value) {
  return Number.isFinite(value) ? Math.max(-1, Math.min(1, value)) : 0;
}

function axes(x, y, w) {
  const norm = Math.max(1, Math.hypot(x, y));
  return {x: x / norm || 0, y: y / norm || 0, w: clamp(w) || 0};
}

// Rescale the usable travel after a radial dead zone. Keep fine control near
// centre while allowing full speed at the edge, including on diagonals.
function response(radius) {
  const u = Math.max(0, Math.min(1, (radius - 0.14) / 0.86));
  return 0.45 * u + 0.55 * u ** 3;
}

function readPad(preferred) {
  let pads;
  try {
    pads = Array.from(navigator.getGamepads?.() ?? []).filter(p => p && p.connected !== false);
  } catch {
    return null; // The browser may revoke gamepad access.
  }
  const pad = preferred
    ? pads.find(p => p.index === preferred.index && p.id === preferred.id) : pads[0];
  if (!pad) return null;
  const x = -clamp(pad.axes[1]), y = -clamp(pad.axes[0]), w = -clamp(pad.axes[2]);
  const radius = Math.hypot(x, y);
  const gain = radius ? response(radius) / radius : 0;
  let buttons = 0;
  for (const i of [0, 1, 3, 4]) {
    if (pad.buttons[i]?.pressed) buttons |= 1 << i;
  }
  return {id: pad.id, index: pad.index, buttons,
    ...axes(x * gain, y * gain, Math.sign(w) * response(Math.abs(w)))};
}

export class Pilot {
  constructor() {
    this.mode = HOLD;
    this.source = 'screen';
    this.onStop = null;
    this.keys = new Set();
    this.touch = null;
    this.pad = null;
    this.blurred = false;
    this.blocked = false;

    window.addEventListener('keydown', event => this.keydown(event));
    window.addEventListener('keyup', event => this.keys.delete(event.code));
    window.addEventListener('blur', () => { this.blurred = true; this.suspend(); });
    window.addEventListener('focus', () => { this.blurred = false; });
    window.addEventListener('pagehide', () => this.suspend());
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) this.suspend();
    });
    window.addEventListener('gamepaddisconnected', event => {
      if (event.gamepad.index === this.pad?.index) this.losePad();
    });
  }

  keydown(event) {
    const key = event.code;
    if (!SHORTCUTS.has(key) || event.defaultPrevented || event.isComposing ||
        event.ctrlKey || event.altKey || event.metaKey || document.hidden || this.blurred) return;
    // Keep text entry, selection and native Space activation available.
    if (event.target?.closest?.(EDITABLE)) return;
    if (key === 'Space' && event.target?.closest?.('button, a, summary, [role=button]')) return;
    if (!key.startsWith('Shift')) event.preventDefault();
    if (event.repeat || this.keys.has(key)) return;
    this.keys.add(key);
    if (key === 'Space') this.stop();
    if (key === 'KeyM') this.setMode(MANUAL, 'keyboard');
    if (key === 'KeyP') this.setMode(AUTO, 'keyboard');
  }

  suspend() {
    this.keys.clear();
    this.pad = null;
    this.stop();
  }

  losePad() {
    this.pad = null;
    if (this.source === 'gamepad') this.stop();
  }

  stop() {
    this.mode = HOLD;
    this.touch = null;
    // Discard button edges that happened between the last poll and this stop.
    if (this.pad) this.pad = readPad(this.pad);
    this.onStop?.();
  }

  shift() {
    return this.keys.has('ShiftLeft') || this.keys.has('ShiftRight');
  }

  setMode(mode, source = 'screen') {
    if (mode === HOLD) {
      this.stop();
      return true;
    }
    const pad = readPad(this.pad);
    if (pad) this.pad = pad;
    const held = this.shift() || this.touch || (pad?.buttons & LB);
    const moving = MOTION.some(key => this.keys.has(key)) || pad?.x || pad?.y || pad?.w;
    if (![MANUAL, AUTO, RESET].includes(mode) || this.blurred || document.hidden ||
        this.keys.has('Space') || (pad?.buttons & B) || (mode === AUTO && (held || moving))) {
      this.stop();
      return false;
    }
    this.mode = mode;
    this.source = source;
    // Arming while a deadman is already held needs a release and a new press.
    this.blocked = Boolean(held);
    this.touch = null;
    return true;
  }

  setTouch(x, y, w, enabled) {
    this.touch = enabled && this.mode === MANUAL ? axes(clamp(x), clamp(y), w) : null;
  }

  sample() {
    if ((document.hidden || this.blurred) && this.mode !== HOLD) this.suspend();
    const previous = this.pad;
    const pad = document.hidden || this.blurred ? null : readPad(previous);
    this.pad = pad;
    if (previous && !pad) this.losePad();
    if (pad) {
      // A held mode button on first connection or refocus is not a new edge.
      const edges = pad.buttons & ~(previous?.buttons ?? pad.buttons);
      if (!previous && (pad.buttons & LB)) this.blocked = true;
      if (pad.buttons & B) {
        if (this.mode !== HOLD || !(previous?.buttons & B)) this.stop();
      } else if (this.mode !== RESET) {
        if ((edges & (A | Y)) === (A | Y)) this.stop();
        else if (edges & A) this.setMode(MANUAL, 'gamepad');
        else if (edges & Y) this.setMode(AUTO, 'gamepad');
      }
    }

    const mode = this.mode;
    if (mode === RESET) this.mode = HOLD; // Only the screen can request a single reset.
    let motion = null;
    if (mode === MANUAL) {
      const shift = this.shift(), lb = Boolean(pad?.buttons & LB);
      const held = Number(shift) + Number(lb) + Number(Boolean(this.touch));
      if (!held) this.blocked = false;
      if (held > 1) this.blocked = true;
      if (!this.blocked && held === 1) {
        if (shift) {
          const key = code => Number(this.keys.has('Key' + code));
          motion = axes(key('W') - key('S'), key('A') - key('D'), key('Q') - key('E'));
          this.source = 'keyboard';
        } else if (lb) {
          motion = pad;
          this.source = 'gamepad';
        } else {
          motion = this.touch;
          this.source = 'screen';
        }
      }
    }
    return {mode, x: motion?.x ?? 0, y: motion?.y ?? 0, w: motion?.w ?? 0,
      enabled: Boolean(motion), gamepad: pad?.id ?? '', source: this.source};
  }
}
