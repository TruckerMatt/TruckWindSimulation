import { test } from 'node:test';
import assert from 'node:assert/strict';
import { buildVehicle, defaultInputs, MAX_GROSS_KG, staticRolloverThreshold, TRAILER_TYPES } from '../src/vehicle-config.js';
import { G } from '../src/units.js';

const close = (a, b, tol) => assert.ok(Math.abs(a - b) <= tol, `${a} vs ${b}`);
const sumAxles = (v) => v.axles.reduce((s, a) => s + a.Fz0, 0);

test('five axles whose static loads sum to total weight', () => {
  for (const cargoLb of [0, 20000, 45000]) for (const trailerType of Object.keys(TRAILER_TYPES)) {
    const v = buildVehicle({ ...defaultInputs(), cargoLb, trailerType });
    assert.equal(v.axles.length, 5);
    close(sumAxles(v), (v.tractor.mass + v.trailer.mass) * G, 1);
    assert.ok(v.axles.every((a) => a.Fz0 > 0));
  }
});

test('tandem axles share load equally (equalising suspension)', () => {
  const v = buildVehicle({ ...defaultInputs(), cargoLb: 30000 });
  close(v.axles[1].Fz0, v.axles[2].Fz0, 1e-6);
  close(v.axles[3].Fz0, v.axles[4].Fz0, 1e-6);
});

test('sliding the trailer tandem back moves weight onto the drives', () => {
  const fwd = buildVehicle({ ...defaultInputs(), cargoLb: 40000, tandemFt: 33 });
  const back = buildVehicle({ ...defaultInputs(), cargoLb: 40000, tandemFt: 41 });
  assert.ok(back.scale.driveLb > fwd.scale.driveLb + 1000);
  assert.ok(back.scale.trailerLb < fwd.scale.trailerLb - 1000);
});

test('moving the fifth wheel forward moves weight onto the steer axle', () => {
  const a = buildVehicle({ ...defaultInputs(), cargoLb: 40000, fifthWheelIn: 0 });
  const b = buildVehicle({ ...defaultInputs(), cargoLb: 40000, fifthWheelIn: 24 });
  assert.ok(b.scale.steerLb > a.scale.steerLb + 500);
});

test('cargo placed at the nose loads the kingpin', () => {
  const nose = buildVehicle({ ...defaultInputs(), cargoLb: 30000, cargoPosFt: 12 });
  const tail = buildVehicle({ ...defaultInputs(), cargoLb: 30000, cargoPosFt: 40 });
  assert.ok(nose.scale.driveLb > tail.scale.driveLb + 5000);
});

test('scale ticket flags overweight axle groups', () => {
  const v = buildVehicle({ ...defaultInputs(), cargoLb: 45000, cargoPosFt: 8 });
  assert.ok(v.scale.over.drive, `drive ${v.scale.driveLb}`);
  const ok = buildVehicle({ ...defaultInputs(), cargoLb: 20000 });
  assert.ok(!ok.scale.over.drive && !ok.scale.over.trailer && !ok.scale.over.steer && !ok.scale.over.gross);
});

test('cargo clamped to gross weight limit', () => {
  const v = buildVehicle({ ...defaultInputs(), cargoLb: 200000 });
  assert.ok(v.tractor.mass + v.trailer.mass <= MAX_GROSS_KG + 1);
  assert.ok(v.cargoClamped);
});

test('static rollover threshold: loaded van 0.28-0.42 g, empty higher', () => {
  const loaded = staticRolloverThreshold(buildVehicle({ ...defaultInputs(), cargoLb: 44000, cargoCgFt: 4 }));
  const empty = staticRolloverThreshold(buildVehicle({ ...defaultInputs(), cargoLb: 0 }));
  assert.ok(loaded.g > 0.28 && loaded.g < 0.42, `loaded ${loaded.g}`);
  assert.ok(empty.g > loaded.g + 0.05, `empty ${empty.g}`);
});

test('flatbed side area small when empty; van ~48 m^2', () => {
  assert.ok(buildVehicle({ ...defaultInputs(), trailerType: 'flatbed', cargoLb: 0 }).trailer.sideArea < 15);
  const a = buildVehicle(defaultInputs()).trailer.sideArea;
  assert.ok(a > 44 && a < 52);
});

test('flatbed cargo CG input is clamped and reported', () => {
  const v = buildVehicle({ ...defaultInputs(), trailerType: 'flatbed', cargoLb: 10000, cargoCgFt: 8 });
  assert.ok(v.cargoCgClampedFt < 8);
});
