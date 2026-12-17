import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import test from 'node:test';
import {command, decode, stages} from '../static/protocol.js';

test('idle, disabled manual and auto never send stale stick values', () => {
  const sticks = {enabled: true, x: -2, y: .5, w: 1};
  for (const mode of [0, 2, 3])
    assert.deepEqual([...command({...sticks, mode}, 32)], [mode, 0, 0, 0]);
  assert.deepEqual([...command({...sticks, mode: 1, enabled: false}, 33)], [9, 0, 0, 0]);
  assert.deepEqual([...command({...sticks, mode: 1}, 31)], [253, 129, 64, 127]);
});

test('pose uses signed yaw, 4 mm units and three bits for the mode', () => {
  const b = new ArrayBuffer(4);
  new DataView(b).setUint32(0, (96 << 25) | (1774 << 14) | (246 << 3) | 2, true);
  assert.deepEqual(decode(b), {pose: [-3.112, 3, -Math.PI/2], mode: 2});
  assert.equal(decode(new ArrayBuffer(5)), null);
  assert.equal(decode(Uint8Array.of(6, 0, 0, 0).buffer), null);
});

test('one status word encodes phase, both objectives, lane and the clock', () => {
  const packet = Uint8Array.of(7 | 14 << 3, 4 | 2 << 3 | 3 << 6, 0xaa, 0x0e);
  assert.deepEqual(decode(packet.buffer), {stage: 14, camp: 4, fronts: 2, lane: 3, time: 37.54});
});

test('the operator dictionary matches the simulator and the BT XML', () => {
  const read = path => readFileSync(new URL(path, import.meta.url), 'utf8');
  const names = stages.map(s => s[0]);
  const table = read('../../haru27_sim/src/live_match.cpp').split(' stages{')[1].split('};')[0];
  assert.deepEqual([...table.matchAll(/"(\w+)"/g)].map(m => m[1]), names);
  for (const m of read('../../haru27_bt/trees/deliver_front.xml').matchAll(/<(\w+)\/>/g)) {
    assert.ok(names.includes(m[1]), m[1]);
  }
});
