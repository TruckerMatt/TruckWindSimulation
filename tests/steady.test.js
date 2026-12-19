import { test } from 'node:test';
import assert from 'node:assert/strict';
import { steadyState, criticalWind } from '../src/steady.js';
import { Simulation } from '../src/simulation.js';
import { defaultInputs } from '../src/vehicle-config.js';

const base = { ...defaultInputs(), gustsPerMin: 0, turbulence: 0, crossSlopePct: 0 };

test('no wind: no counter-steer, no crab, no roll', () => {
  const r = steadyState({ ...base, windMph: 0 });
  assert.ok(r.solved);
  for (const k of ['handWheelDeg', 'crabTractorDeg', 'crabTrailerDeg', 'rollTrailerDeg']) assert.ok(Math.abs(r[k]) < 1e-6, k);
});

test('crosswind: tires aimed upwind, rig crabs, and both grow with wind', () => {
  const a = steadyState({ ...base, windMph: 20 }), b = steadyState({ ...base, windMph: 35 });
  assert.ok(a.wheelsToRoadDeg < 0 && b.wheelsToRoadDeg < a.wheelsToRoadDeg);
  assert.ok(b.crabTrailerDeg < a.crabTrailerDeg && a.crabTrailerDeg < 0);
  assert.ok(Math.abs(b.handWheelDeg) > Math.abs(a.handWheelDeg));
});

test('steady solution matches a long simulation within 10%', () => {
  const inputs = { ...base, windMph: 30, gustMph: 30 };
  const sim = new Simulation(inputs, 1);
  while (sim.elapsed < 8) sim.step();
  const r = steadyState(inputs);
  const rel = (a, b) => Math.abs(a - b) / Math.abs(b);
  assert.ok(rel(r.handWheelDeg, sim.metrics.handWheelDeg) < 0.1, `${r.handWheelDeg} vs ${sim.metrics.handWheelDeg}`);
  assert.ok(rel(r.rollTrailerDeg, sim.metrics.rollDeg) < 0.1, `${r.rollTrailerDeg} vs ${sim.metrics.rollDeg}`);
});

// First wheel lift (not rollover) in steady wind. Met Office overturning thresholds for
// an unladen HGV are ≈51 mph gusts; lift comes before overturning.
test('critical crosswind: empty van at 60 mph lifts a wheel at 38–55 mph; heavier is higher', () => {
  const empty = criticalWind({ ...base, cargoLb: 0 });
  assert.ok(empty.mph > 38 && empty.mph < 55, `${empty.mph}`);
  assert.match(empty.limit, /lift/);
  assert.ok(criticalWind({ ...base, cargoLb: 30000 }).mph > empty.mph);
});

test('on ice the limit is grip, not lift', () => {
  const r = criticalWind({ ...base, road: 'ice' });
  assert.match(r.limit, /grip/);
  assert.ok(r.mph < 30);
});

test('wet ice at 60 mph: reports that the rig cannot hold speed, not a 0 mph wind limit', () => {
  const r = criticalWind({ ...base, road: 'wetIce', cargoLb: 0 });
  assert.equal(r.mph, 0);
  assert.match(r.limit, /cannot hold this speed/);
});
