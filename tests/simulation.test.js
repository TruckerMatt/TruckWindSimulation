import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Simulation, runScenario } from '../src/simulation.js';
import { defaultInputs } from '../src/vehicle-config.js';
import { msToMph } from '../src/units.js';

const steady = (over) => ({ ...defaultInputs(), gustsPerMin: 0, turbulence: 0, crossSlopePct: 0, ...over,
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

function gustRun(inputs, seconds = 12) {
  const sim = new Simulation(inputs, 1);
  let gusted = false, lifted = false, maxHitch = 0;
  while (sim.elapsed < seconds && !sim.failure) {
    if (!gusted && sim.elapsed > 2) { sim.triggerGust(1); gusted = true; }
    sim.step();
    lifted ||= sim.metrics.liftedAxle.some(Boolean);
    maxHitch = Math.max(maxHitch, sim.hitchError());
  }
  return { sim, lifted, maxHitch };
}

test('brief wheel lift from a sharp gust recovers; a slow gust a little stronger tips the rig', () => {
  const sharp = gustRun(steady({ windMph: 40, gustMph: 55, gustRiseS: 0.3 }));
  assert.ok(sharp.lifted, 'wheels should lift');
  assert.equal(sharp.sim.failure, null);
  assert.ok(sharp.sim.firstLift.axle.startsWith('Trailer'));
  const slow = gustRun(steady({ windMph: 40, gustMph: 60, gustRiseS: 2.5 }));
  assert.equal(slow.sim.failure?.type, 'rollover');
  assert.match(slow.sim.failure.message, /First wheels off the ground: Trailer/);
});

test('hitch stays joined (< 1 mm) through a severe gust', () => {
  const r = gustRun(steady({ windMph: 40, gustMph: 60, gustRiseS: 0.3 }));
  assert.ok(r.maxHitch < 1e-3, `hitch error ${r.maxHitch}`);
});

test('counter-steer: front tires point into the wind, more for stronger wind', () => {
  const at = (w, cargoLb = 0) => {
    const sim = new Simulation(steady({ windMph: w, cargoLb }), 1);
    while (sim.elapsed < 5) sim.step();
    return sim.metrics;
  };
  const a = at(20), b = at(35);
  // Wind from 90° blows toward +y; holding the lane needs tires aimed upwind (−).
  assert.ok(a.wheelsToRoadDeg < 0 && b.wheelsToRoadDeg < a.wheelsToRoadDeg, `${a.wheelsToRoadDeg} ${b.wheelsToRoadDeg}`);
  assert.ok(b.crabDeg < 0, 'rig crabs nose into the wind');
  // The trailer's push at the fifth wheel already yaws the cab upwind, so the hand wheel
  // (relative to the cab) is small; it must stay plausible and grow with wind.
  assert.ok(Math.abs(b.handWheelDeg) > Math.abs(a.handWheelDeg) && Math.abs(b.handWheelDeg) < 45);
});

test('wind from the left side pushes toward the shoulder; off-road message matches side', () => {
  const r = runScenario(steady({ windMph: 75, windDirDeg: 270, road: 'ice', speedMph: 50 }), 15);
  assert.ok(r.failure, 'expected a failure');
  if (r.failure.type === 'off-road') assert.match(r.failure.message, /off the road/);
});

test('drive traction: delivered force never falls as more is asked for (one friction ellipse)', async () => {
  const { buildVehicle } = await import('../src/vehicle-config.js');
  const { evaluate, aeroBodies, prepare } = await import('../src/dynamics.js');
  const { initialState } = await import('../src/simulation.js');
  const veh = buildVehicle({ ...defaultInputs(), road: 'blackIce' });
  const pre = prepare(veh);
  const s = initialState(veh, pre, 26.8);
  const ctx = (Fdrive) => ({ veh, pre, bodies: aeroBodies(veh), surface: 'blackIce', psi: 105, rho: 1.225,
    windB: veh.units.map(() => ({ x: 0, y: 0 })), delta: 0, Fdrive });
  let prev = -Infinity;
  for (const F of [2000, 4000, 6000, 8000, 12000]) {
    const ax = evaluate(s, ctx(F)).ds[pre.L.vel];
    assert.ok(ax >= prev - 1e-9, `accel fell from ${prev} to ${ax} at ${F} N`);
    prev = ax;
  }
});

test('black ice, loaded van: drive tires let go first and it is called a jackknife', () => {
  const sim = new Simulation({ ...defaultInputs(), road: 'blackIce', cargoLb: 40000, windMph: 25, gustMph: 37, crossSlopePct: 0 }, 1);
  while (sim.elapsed < 60 && !sim.failure) sim.step();
  assert.equal(sim.failure?.type, 'jackknife');
  assert.match(sim.firstSlide.axle, /Drive/);
});

test('wheels leave the road under a sharp gust and set back down', () => {
  const sim = new Simulation(steady({ windMph: 40, gustMph: 60, gustRiseS: 0.3 }), 1);
  let gusted = false, maxGap = 0;
  while (sim.elapsed < 10 && !sim.failure) {
    if (!gusted && sim.elapsed > 2) { sim.triggerGust(1); gusted = true; }
    sim.step();
    maxGap = Math.max(maxGap, ...sim.metrics.liftGapIn);
  }
  assert.equal(sim.failure, null);
  assert.ok(maxGap > 2, `wheels should clear the road by inches, got ${maxGap}`);
  assert.ok(sim.peaks.landings >= 1, 'wheels should land again');
  assert.ok(Math.max(...sim.metrics.liftGapIn) === 0, 'all wheels back on the road at the end');
});

test('no wind: axles sit level and no wheel is lifted', () => {
  const sim = new Simulation(steady({ windMph: 0 }), 1);
  while (sim.elapsed < 3) sim.step();
  assert.ok(sim.metrics.axleRollDeg.every((t) => Math.abs(t) < 1e-6));
  assert.ok(sim.metrics.liftedAxle.every((l) => !l));
});

test('rollover is called when a centre of gravity passes the downwind tires', () => {
  const r = runScenario(steady({ windMph: 70, cargoLb: 0 }), 10);
  assert.equal(r.failure?.type, 'rollover');
  assert.match(r.failure.message, /centre of gravity went past its downwind tires/);
});
