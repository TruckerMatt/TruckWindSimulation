import { test } from 'node:test';
import assert from 'node:assert/strict';
import { makeRng } from '../src/rng.js';
import { WindField, heightFactor, windVector } from '../src/wind.js';
import { apparentWind, aeroForces, sideForceCoef, liftCoef, rollArmFactor } from '../src/aero.js';
import { mphToMs, DEG } from '../src/units.js';

const close = (a, b, tol) => assert.ok(Math.abs(a - b) <= tol, `${a} vs ${b}`);
const body = { sideArea: 48, frontalArea: 10, csFactor: 1, length: 16, width: 2.6, frontX: 8, planArea: 42 };

test('height factor at 2.6 m open terrain is about 0.83', () => {
  close(heightFactor(2.6, 'open'), 0.83, 0.01);
  assert.ok(heightFactor(2.6, 'bridge') > 1);
  assert.ok(heightFactor(2.6, 'trees') < heightFactor(2.6, 'open'));
});

test('crosswind from right pushes the truck left (+y)', () => {
  const w = windVector(20, 90);            // from the right of a truck heading +x
  const ra = apparentWind({ x: 25, y: 0 }, 0, w);
  assert.ok(ra.beta > 0);
  const f = aeroForces(body, ra);
  assert.ok(f.Fy > 0, `Fy ${f.Fy}`);
  assert.ok(f.Fx < 0);
});

test('headwind and tailwind give no side force and no NaN', () => {
  for (const dir of [0, 180]) {
    const ra = apparentWind({ x: 25, y: 0 }, 0, windVector(20, dir));
    const f = aeroForces(body, ra);
    close(f.Fy, 0, 1e-6);
    assert.ok(Number.isFinite(f.Fx) && Number.isFinite(f.Mz));
  }
  // tailwind equal to truck speed: zero apparent wind
  const ra = apparentWind({ x: 20, y: 0 }, 0, windVector(20, 180));
  const f = aeroForces(body, ra);
  assert.ok([f.Fx, f.Fy, f.Mz, f.lift, ra.beta].every(Number.isFinite));
});

test('side force coefficient follows the measured trailer curve', () => {
  close(sideForceCoef(0), 0, 1e-9);
  const c90 = sideForceCoef(90 * DEG);
  assert.ok(c90 > 1.3 && c90 < 1.55, `${c90}`);                     // ≈1.42 on side area
  close(sideForceCoef(30 * DEG) / c90, 6.066 / 14.323, 1e-6);       // 30°: 0.42 of the 90° value
  assert.ok(sideForceCoef(100 * DEG) > 0.98 * c90);                 // plateau past 90°
  assert.ok(sideForceCoef(60 * DEG, 'tractor') > sideForceCoef(90 * DEG, 'tractor'));   // tractor peaks near 55°
});

test('lift peaks near 30–35° yaw and the side force acts higher there than at 90°', () => {
  assert.ok(liftCoef(32 * DEG) > 3 * liftCoef(90 * DEG));
  assert.ok(rollArmFactor(25 * DEG) > 1.05 && rollArmFactor(90 * DEG) === 1);
});

test('triggered gust peaks within 5% of gust speed', () => {
  const wf = new WindField({ windMph: 30, gustMph: 55, windDirDeg: 90, gustsPerMin: 0,
    turbulence: 0 }, makeRng(1), 25);
  wf.triggerGust(16);
  let peak = 0;
  for (let t = 0; t < 24; t += 0.01) peak = Math.max(peak, wf.sample(t).speed);
  close(peak, mphToMs(55), 0.05 * mphToMs(55));
});

test('same seed gives same wind series; different seeds differ', () => {
  const inp = { windMph: 30, gustMph: 50, windDirDeg: 90, gustsPerMin: 4, turbulence: 0.2 };
  const series = (seed) => { const wf = new WindField(inp, makeRng(seed), 25);
    const out = []; for (let t = 0; t < 30; t += 0.1) out.push(wf.sample(t).speed); return out; };
  assert.deepEqual(series(7), series(7));
  assert.notDeepEqual(series(7), series(8));
});

test('wind speed never negative', () => {
  const wf = new WindField({ windMph: 2, gustMph: 4, windDirDeg: 90, gustsPerMin: 6,
    turbulence: 0.6 }, makeRng(3), 25);
  for (let t = 0; t < 60; t += 0.05) assert.ok(wf.sample(t).speed >= 0);
});

test('wind never exceeds the gust setting, even with overlapping gusts and turbulence', () => {
  const wf = new WindField({ windMph: 40, gustMph: 60, windDirDeg: 90, gustsPerMin: 8,
    turbulence: 0.3 }, makeRng(5), 29);
  let peak = 0;
  for (let t = 0; t < 600; t += 0.05) peak = Math.max(peak, wf.sample(t).speed);
  assert.ok(peak <= mphToMs(60) + 1e-6, `peak ${peak} vs ${mphToMs(60)}`);
  assert.ok(peak > mphToMs(55), 'gusts should still reach near the setting');
});

test('no random gusts or turbulence before gustStart', () => {
  const wf = new WindField({ windMph: 40, gustMph: 60, windDirDeg: 90, gustsPerMin: 12,
    turbulence: 0.3 }, makeRng(5), 29, { gustStart: 30 });
  for (let t = 15; t < 30; t += 0.05) close(wf.sample(t).speed, mphToMs(40), 1e-6);
});

test('gust rise time: a triggered gust peaks exactly one rise time after it starts', () => {
  const f = new WindField({ windMph: 20, gustMph: 40, gustsPerMin: 0, gustRiseS: 0.5 }, makeRng(1), 25);
  f.triggerGust(30);
  // 1-cosine of length 2×rise peaks at 1×rise and is gone by 2×rise.
  close(f.sample(30 + 0.5).gust, mphToMs(20), 0.6);
  assert.ok(f.sample(30 + 0.25).gust < 0.6 * mphToMs(20));
  assert.ok(f.sample(30 + 1.05).gust < 0.05);
});

test('centre of pressure mirrors to the rear half for rear-quarter wind', () => {
  const body = { sideArea: 40, frontalArea: 10, planArea: 40, length: 16, frontX: 8 };
  const fwd = aeroForces(body, { speed: 20, beta: 30 * DEG });
  const aft = aeroForces(body, { speed: 20, beta: 150 * DEG });
  assert.ok(fwd.xcp > 0 && aft.xcp < 0);
  close(fwd.xcp, -aft.xcp, 1e-9);
});
