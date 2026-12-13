import { test } from 'node:test';
import assert from 'node:assert/strict';
import { buildVehicle, defaultInputs, MAX_GROSS_KG } from '../src/vehicle-config.js';
import { G } from '../src/units.js';

const close = (a, b, tol) => assert.ok(Math.abs(a - b) <= tol, `${a} vs ${b}`);

test('axle loads sum to total weight', () => {
  for (const cargoLb of [0, 20000, 45000]) {
    const v = buildVehicle({ ...defaultInputs(), cargoLb });
    const sum = v.staticLoads.steer + v.staticLoads.drive + v.staticLoads.trailer;
    close(sum, (v.tractor.mass + v.trailer.mass) * G, 1);
  }
});

test('empty van CG lower than loaded high-CG van', () => {
  const empty = buildVehicle({ ...defaultInputs(), cargoLb: 0 });
  const loaded = buildVehicle({ ...defaultInputs(), cargoLb: 40000, cargoCgFt: 4 });
  assert.ok(empty.trailer.cgHeight < loaded.trailer.cgHeight);
});

test('flatbed with no cargo has small side area', () => {
  const v = buildVehicle({ ...defaultInputs(), trailerType: 'flatbed', cargoLb: 0 });
  assert.ok(v.trailer.sideArea < 15, `area ${v.trailer.sideArea}`);
});

test('cargo clamped to gross weight limit', () => {
  const v = buildVehicle({ ...defaultInputs(), cargoLb: 200000 });
  close(v.tractor.mass + v.trailer.mass, MAX_GROSS_KG, 1);
  assert.ok(v.cargoClamped);
});

test('van side area roughly 45-50 m^2', () => {
  const v = buildVehicle(defaultInputs());
  assert.ok(v.trailer.sideArea > 44 && v.trailer.sideArea < 52, `area ${v.trailer.sideArea}`);
});
