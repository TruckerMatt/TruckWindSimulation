import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Simulation, runScenario } from '../src/simulation.js';
import { defaultInputs } from '../src/vehicle-config.js';
import { msToMph } from '../src/units.js';

const steady = (over) => ({ ...defaultInputs(), gustsPerMin: 0, turbulence: 0, ...over,
  gustMph: over.gustMph ?? over.windMph ?? 0 });

function run(inputs, seconds, seed = 1) {
  const sim = new Simulation(inputs, seed);
  let maxHitchErr = 0;
  while (sim.elapsed < seconds && !sim.failure) {
    sim.step();
    maxHitchErr = Math.max(maxHitchErr, sim.hitchError());
  }
  return { sim, maxHitchErr };
}

test('no wind: holds lane centre and speed', () => {
  const { sim, maxHitchErr } = run(steady({ windMph: 0 }), 20);
  assert.equal(sim.failure, null);
  assert.ok(Math.abs(sim.metrics.laneOffset) < 0.05, `offset ${sim.metrics.laneOffset}`);
  assert.ok(Math.abs(msToMph(sim.metrics.speed) - 60) < 1, `speed ${msToMph(sim.metrics.speed)}`);
  assert.ok(maxHitchErr < 1e-3, `hitch err ${maxHitchErr}`);
});

test('empty dry van, 60 mph, 70 mph crosswind rolls over', () => {
  const { sim } = run(steady({ windMph: 70, cargoLb: 0 }), 20);
  assert.equal(sim.failure?.type, 'rollover');
});

test('fully loaded van in the same wind stays upright', () => {
  const { sim } = run(steady({ windMph: 70, cargoLb: 45000 }), 20);
  assert.notEqual(sim.failure?.type, 'rollover');
  assert.ok(sim.metrics.ltrTrailer < 0.8, `ltr ${sim.metrics.ltrTrailer}`);
});

test('empty van, 40 mph steady crosswind on dry road: no failure, in lane', () => {
  const { sim, maxHitchErr } = run(steady({ windMph: 40, cargoLb: 0 }), 20);
  assert.equal(sim.failure, null);
  assert.ok(sim.metrics.ltrTrailer > 0.4 && sim.metrics.ltrTrailer < 1);
  assert.ok(sim.peaks.laneExcess < 0, `over the line by ${sim.peaks.laneExcess}`);
  assert.ok(maxHitchErr < 1e-3);
});

test('empty van on ice, 35 mph crosswind: slides instead of tipping', () => {
  const { sim } = run(steady({ windMph: 35, cargoLb: 0, road: 'ice' }), 30);
  assert.ok(sim.failure, 'expected a failure');
  assert.notEqual(sim.failure.type, 'rollover');
  assert.ok(sim.peaks.ltrTrailer < 1);
});

test('headwind and tailwind run without failure or NaN', () => {
  for (const windDirDeg of [0, 180]) {
    const { sim } = run(steady({ windMph: 50, windDirDeg }), 10);
    assert.equal(sim.failure, null, `dir ${windDirDeg}: ${sim.failure?.type}`);
  }
});

test('slowest speed and empty flatbed stay finite', () => {
  const { sim } = run(steady({ windMph: 30, speedMph: 10, trailerType: 'flatbed', cargoLb: 0 }), 10);
  assert.notEqual(sim.failure?.type, 'numerical');
  assert.ok(Object.values(sim.metrics).every((v) => typeof v !== 'number' || Number.isFinite(v)));
});

test('NaN in state is reported as numerical failure', () => {
  const sim = new Simulation(steady({ windMph: 10 }), 1, { warmup: 0 });
  sim.step();
  sim.s[7] = NaN;
  sim.step();
  assert.equal(sim.failure?.type, 'numerical');
});

test('runScenario summarises a run', () => {
  const r = runScenario(steady({ windMph: 20 }), 8);
  assert.equal(r.failure, null);
  assert.ok(r.worstLtr >= 0 && r.worstLtr < 1);
  assert.ok(r.worstTireUse >= 0 && r.worstTireUse < 1);
});

test('default gusty preset never fails during warm-up (steady wind alone is survivable)', () => {
  const inp = { ...defaultInputs(), cargoLb: 0, speedMph: 65, windMph: 40, gustMph: 60, gustsPerMin: 6, turbulence: 0.2 };
  for (let seed = 1; seed <= 10; seed++) {
    const sim = new Simulation(inp, seed);
    assert.equal(sim.failure, null, `seed ${seed}: ${sim.failure?.message}`);
  }
});
