// Run with node --test ros2/haru27_webgui/test/test_input.mjs (Node 22.7+).
import assert from 'node:assert/strict';
import test from 'node:test';
import {Pilot} from '../static/input.js';

function setup() {
  globalThis.window = new EventTarget();
  globalThis.document = Object.assign(new EventTarget(), {hidden: false});
  const pads = [];
  Object.defineProperty(globalThis, 'navigator', {
    configurable: true, value: {getGamepads: () => pads},
  });
  const pad = {
    id: 'Test pad', index: 0, connected: true, axes: [0, 0, 0, 0],
    buttons: Array.from({length: 16}, () => ({pressed: false})),
  };
  const pilot = new Pilot();
  const stops = [];
  pilot.onStop = () => stops.push(pilot.mode);
  const key = (code, down = true, extra = {}) => {
    const e = new Event(down ? 'keydown' : 'keyup', {cancelable: true});
    Object.assign(e, {code}, extra);
    window.dispatchEvent(e);
    return e.defaultPrevented;
  };
  const tap = code => { key(code); key(code, false); };
  const button = (index, pressed = true) => {
    pad.buttons[index].pressed = pressed;
    return pilot.sample();
  };
  return {pilot, stops, pads, pad, key, tap, button};
}

function idle(state, mode = 0) {
  assert.deepEqual([state.mode, state.enabled, state.x, state.y, state.w], [mode, false, 0, 0, 0]);
}

test('manual keyboard axes, deadman, diagonal limit and emergency stop', () => {
  const {pilot, key, tap, stops} = setup();
  idle(pilot.sample());
  tap('KeyM');
  key('KeyW'); key('KeyA'); key('KeyQ');
  idle(pilot.sample(), 1);
  key('ShiftRight');
  const cmd = pilot.sample();
  assert.equal(cmd.source, 'keyboard');
  assert.ok(cmd.enabled && cmd.x > 0 && cmd.y > 0 && cmd.w === 1);
  assert.ok(Math.abs(Math.hypot(cmd.x, cmd.y) - 1) < 1e-10);
  key('ShiftRight', false);
  idle(pilot.sample(), 1);
  key('ShiftLeft');
  tap('Space');
  assert.deepEqual(stops, [0]);
  key('KeyM', true, {repeat: true});
  idle(pilot.sample());
  tap('KeyP');
  idle(pilot.sample());
});

test('pad uses radial dead zone, shaped response and body-frame signs', () => {
  const {pilot, pads, pad, button} = setup();
  pads.push(pad);
  assert.equal(pilot.sample().gamepad, pad.id);
  idle(button(0), 1);
  pad.axes = [0.09, -0.09, 0.1, 0];
  const atCentre = button(4);
  assert.ok(atCentre.enabled);
  assert.deepEqual([atCentre.x, atCentre.y, atCentre.w], [0, 0, 0]);
  pad.axes = [0, -0.57, 0.57, 0];
  const fine = pilot.sample();
  assert.ok(fine.x > 0.25 && fine.x < 0.35 && fine.w === -fine.x);
  pad.axes = [-1, -1, -1, 0];
  const cmd = pilot.sample();
  assert.ok(cmd.x > 0 && cmd.y > 0 && cmd.w === 1 && cmd.source === 'gamepad');
  assert.ok(Math.abs(Math.hypot(cmd.x, cmd.y) - 1) < 1e-10);
  idle(button(4, false), 1);
  idle(button(3)); // Deflected stick blocks automatic mode.
  pad.axes.fill(0);
  idle(pilot.sample()); // Keeping Y held cannot retry the rejected request.
  button(3, false);
  idle(button(3), 2);
  idle(button(1));
  idle(button(1, false));
  idle(pilot.sample());
});

test('pad loss by event or polling cancels motion with no restart on reconnect', () => {
  const {pilot, pad, pads, button, stops} = setup();
  pads.push(pad);
  pilot.sample();
  idle(button(3), 2);
  window.dispatchEvent(Object.assign(new Event('gamepaddisconnected'), {gamepad: pad}));
  assert.deepEqual(stops, [0]);
  idle(pilot.sample()); // Y remains held on first sight of the pad.
  button(3, false);
  button(0);
  pad.axes[1] = -1;
  assert.equal(button(4).x, 1);
  pads.length = 0;
  idle(pilot.sample());
  assert.deepEqual(stops, [0, 0]);
  pads.push(pad);
  idle(pilot.sample());
});

test('stop consumes pending button edges and manual selection requires a fresh deadman', () => {
  const {pilot, pads, pad, button, tap} = setup();
  pads.push(pad);
  pilot.sample();
  pad.buttons[3].pressed = true; // Arrived after the last poll, before Space.
  tap('Space');
  idle(pilot.sample());
  button(3, false);
  button(4);
  pad.axes[1] = -1;
  idle(button(0), 1);
  idle(button(4, false), 1);
  assert.equal(button(4).x, 1);
});

test('blur and hidden tabs cancel both manual and automatic operation', () => {
  const {pilot, key, tap, stops} = setup();
  tap('KeyM');
  key('ShiftLeft'); key('KeyW');
  assert.equal(pilot.sample().x, 1);
  window.dispatchEvent(new Event('blur'));
  assert.deepEqual(stops, [0]);
  window.dispatchEvent(new Event('focus'));
  idle(pilot.sample());
  tap('KeyP');
  idle(pilot.sample(), 2);
  document.hidden = true;
  document.dispatchEvent(new Event('visibilitychange'));
  assert.deepEqual(stops, [0, 0]);
  document.hidden = false;
  document.dispatchEvent(new Event('visibilitychange'));
  idle(pilot.sample());
});

test('screen control, conflicting deadmen, and explicit one-sample reset', () => {
  const {pilot, key} = setup();
  pilot.setMode(1);
  pilot.setTouch(-0.5, 0.2, 3, true);
  const cmd = pilot.sample();
  assert.deepEqual([cmd.source, cmd.x, cmd.y, cmd.w], ['screen', -0.5, 0.2, 1]);
  key('ShiftLeft');
  idle(pilot.sample(), 1);
  key('ShiftLeft', false);
  idle(pilot.sample(), 1); // Stale screen demand must not take over.
  pilot.setTouch(0, 0, 0, false);
  idle(pilot.sample(), 1);
  pilot.setMode(3);
  idle(pilot.sample(), 3);
  idle(pilot.sample());
  idle(pilot.sample());
});

test('editing, platform shortcuts and focused buttons retain their native keys', () => {
  const {pilot, key, tap, stops} = setup();
  const native = (code, type) => pilot.keydown({
    code, target: {closest: selector => selector.includes(type)},
    preventDefault: () => assert.fail('unexpected shortcut'),
  });
  native('KeyP', 'textarea');
  assert.equal(key('KeyP', true, {ctrlKey: true}), false);
  idle(pilot.sample());
  tap('KeyM');
  native('Space', 'button');
  assert.deepEqual(stops, []);
  idle(pilot.sample(), 1);
});
