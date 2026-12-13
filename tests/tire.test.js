import { test } from 'node:test';
import assert from 'node:assert/strict';
import { fialaLateral, lateralCapacity } from '../src/tire.js';

const close = (a, b, tol) => assert.ok(Math.abs(a - b) <= tol, `${a} vs ${b}`);

test('linear slope near zero slip', () => {
  const C = 4e5, muFz = 5e4;
  close(fialaLateral(1e-4, C, muFz) / 1e-4, C, C * 0.01);
});
test('saturates at mu*Fz', () => {
  close(fialaLateral(0.5, 4e5, 5e4), 5e4, 1e-6);
  close(fialaLateral(1.4, 4e5, 5e4), 5e4, 1e-6);
  assert.ok(fialaLateral(0.05, 4e5, 5e4) <= 5e4);
});
test('odd symmetric and finite with zero capacity', () => {
  close(fialaLateral(-0.03, 4e5, 5e4), -fialaLateral(0.03, 4e5, 5e4), 1e-9);
  assert.equal(fialaLateral(0.1, 4e5, 0), 0);
});
test('friction ellipse', () => {
  close(lateralCapacity(5e4, 0), 5e4, 1e-9);
  close(lateralCapacity(5e4, 3e4), 4e4, 1e-6);
  assert.equal(lateralCapacity(5e4, 6e4), 0);
});
