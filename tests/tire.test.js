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

import { fialaWithSlide, pneumaticTrail, contactHalfLength } from '../src/tire.js';

test('past the slide limit force falls toward sliding friction', () => {
  const C = 4e5, peak = 5e4, slide = 3.75e4;
  const atPeak = fialaWithSlide(Math.atan(3 * peak / C * 1.0001), C, peak, slide);
  const deep = fialaWithSlide(0.8, C, peak, slide);
  close(atPeak, peak, peak * 0.01);
  assert.ok(deep < peak && deep >= slide - 1e-6, `${deep}`);
  close(fialaWithSlide(-0.8, C, peak, slide), -deep, 1e-6);
  close(fialaWithSlide(0.01, C, peak, slide), fialaLateral(0.01, C, peak), 1e-9);
});

test('pneumatic trail: a/3 at small slip, zero at full slide', () => {
  const a = 0.12, C = 4e5, muFz = 5e4;
  close(pneumaticTrail(1e-5, C, muFz, a), a / 3, 1e-4);
  close(pneumaticTrail(0.5, C, muFz, a), 0, 1e-12);
  const mid = pneumaticTrail(0.05, C, muFz, a);
  assert.ok(mid > 0 && mid < a / 3);
});

test('contact patch grows with load', () => {
  assert.ok(contactHalfLength(26870, 26870) > contactHalfLength(5000, 26870));
  close(contactHalfLength(26870, 26870), 0.12, 1e-9);
});
