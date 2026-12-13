import { test } from 'node:test';
import assert from 'node:assert/strict';
import { airDensity, SURFACES, tireFriction, hydroplaneSpeedMph } from '../src/environment.js';
import { mphToMs } from '../src/units.js';

const close = (a, b, tol) => assert.ok(Math.abs(a - b) <= tol, `${a} vs ${b}`);
const RATED = 26870;

test('air density: sea level 59F is 1.225; 7,000 ft about 20% lower', () => {
  close(airDensity(0, 59), 1.225, 0.003);
  const hi = airDensity(7000, 50);
  assert.ok(hi / 1.225 > 0.75 && hi / 1.225 < 0.83, `${hi}`);
  for (const [a, t] of [[10000, -20], [0, 110], [-500, 59]]) assert.ok(airDensity(a, t) > 0.7 && airDensity(a, t) < 1.6);
});

test('all surfaces defined with peak > slide', () => {
  for (const [k, s] of Object.entries(SURFACES)) {
    const f = tireFriction(k, mphToMs(50), RATED / 2, RATED, 105);
    assert.ok(f.peak > 0 && f.slide > 0 && f.slide <= f.peak, k);
    assert.ok(typeof s.label === 'string');
  }
});

test('wet friction falls with speed; dry barely changes', () => {
  const w30 = tireFriction('wet', mphToMs(30), RATED, RATED, 105).peak;
  const w70 = tireFriction('wet', mphToMs(70), RATED, RATED, 105).peak;
  assert.ok(w70 < w30 * 0.9, `${w30} ${w70}`);
  const d30 = tireFriction('dryAsphalt', mphToMs(30), RATED, RATED, 105).peak;
  const d70 = tireFriction('dryAsphalt', mphToMs(70), RATED, RATED, 105).peak;
  assert.ok(d70 > d30 * 0.95);
});

test('lightly loaded tires have more friction per unit load', () => {
  const light = tireFriction('dryAsphalt', 20, RATED * 0.2, RATED, 105).peak;
  const full = tireFriction('dryAsphalt', 20, RATED, RATED, 105).peak;
  assert.ok(light > full);
});

test('hydroplaning: light tires plane at lower speed; ~100 mph at rated load', () => {
  const full = hydroplaneSpeedMph(105, RATED, RATED);
  const light = hydroplaneSpeedMph(105, RATED * 0.15, RATED);
  assert.ok(full > 90 && full < 115, `${full}`);
  assert.ok(light < full - 15, `${light}`);
  const f = tireFriction('standingWater', mphToMs(light), RATED * 0.15, RATED, 105);
  assert.ok(f.peak < 0.1 && f.peak > 0, `${f.peak}`);
  assert.ok(f.hydroplaning);
});
