// Rearward amplification, road slope and curves, staggered gusts, shelter, skirts, tractors.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Simulation } from '../src/simulation.js';
import { steadyState, criticalWind } from '../src/steady.js';
import { buildVehicle, defaultInputs } from '../src/vehicle-config.js';

const G = 9.80665;
const calm = (o) => ({ ...defaultInputs(), gustsPerMin: 0, turbulence: 0, crossSlopePct: 0, ...o });

// ISO 14791 / SAE J2179 single sine: one 0.4 Hz steer cycle at 88 km/h, 0.15 g at the tractor.
function rearwardAmplification(combo) {
  const run = (amp) => {
    const sim = new Simulation(calm({ combo, speedMph: 55, windMph: 0, gustMph: 0 }), 1, { warmup: 3 });
    const t0 = sim.t + 0.5;
    sim.driver.update = (t) => (t >= t0 && t < t0 + 2.5 ? amp * Math.sin(2 * Math.PI * 0.4 * (t - t0)) : 0);
    const pk = sim.veh.units.map(() => 0);
    while (sim.t < t0 + 8 && !sim.failure) { sim.step(); sim.aux.ayb.forEach((a, b) => { pk[b] = Math.max(pk[b], Math.abs(a)); }); }
    return pk;
  };
  let amp = 0.02, pk;
  for (let k = 0; k < 3; k++) { pk = run(amp); amp *= 0.15 * G / pk[0]; }
  pk = run(amp);
  return pk[pk.length - 1] / pk[0];
}

test('lane change: rearward amplification close to measured values', () => {
  const d = rearwardAmplification('doubles'), t = rearwardAmplification('triples'), s = rearwardAmplification('single');
  assert.ok(s < 1.1, `single ${s}`);
  assert.ok(d > 1.7 && d < 2.2, `doubles ${d}`);
  assert.ok(t > 2.9 && t < 3.9, `triples ${t}`);
});

test('doubles and triples use a 4x2 day cab with one 20,000 lb drive axle; pups weigh ~7,000 lb', () => {
  const v = buildVehicle(calm({ combo: 'doubles', cargoLb: 24000 }));
  assert.equal(v.axles.filter((a) => a.kind === 'drive').length, 1);
  const drive = v.scale.groups.find((g) => g.name === 'Drive axle');
  assert.equal(drive.limit, 20000);
  assert.ok(v.scale.grossLb <= 80001 && v.scale.grossLb > 79000, v.scale.grossLb);
  assert.ok(Math.abs(v.trailers[1].tare * 2.2046 - 6945) < 10);
  assert.equal(buildVehicle(calm({ combo: 'rmd' })).axles.filter((a) => a.kind === 'drive').length, 2);
  assert.equal(buildVehicle(calm({ combo: 'doubles', tractorType: 'sleeper6x4' })).axles.filter((a) => a.kind === 'drive').length, 2);
});

test('empty doubles lift a wheel in less wind than an empty 53 ft single', () => {
  const s = criticalWind(calm({ speedMph: 65 })), d = criticalWind(calm({ combo: 'doubles', speedMph: 65 }));
  assert.ok(d.mph < s.mph - 2, `${d.mph} vs ${s.mph}`);
});

test('road crown: calm needs a little steer uphill; it leans against wind from the right', () => {
  const r = steadyState(calm({ windMph: 0, crossSlopePct: 2 }));
  assert.ok(r.solved && r.handWheelDeg > 0.05, r.handWheelDeg);
  const flat = criticalWind(calm({ speedMph: 65, cargoLb: 30000 })), crown = criticalWind(calm({ speedMph: 65, cargoLb: 30000, crossSlopePct: 2 }));
  assert.ok(crown.mph > flat.mph, `${crown.mph} vs ${flat.mph}`);
});

test('side skirts add about 10% side force: the critical wind drops a few percent', () => {
  const a = criticalWind(calm({ speedMph: 65 })), b = criticalWind(calm({ speedMph: 65, skirts: 'side' }));
  const drop = 1 - b.mph / a.mph;
  assert.ok(drop > 0.02 && drop < 0.08, `${a.mph} → ${b.mph}`);
  assert.equal(buildVehicle(calm({ trailerType: 'flatbed', skirts: 'side' })).trailer.skirts, false);
});

test('curve: steady turn matches a long run; wind from the inside of the curve is worse', () => {
  const inp = calm({ combo: 'doubles', speedMph: 60, windMph: 25, gustMph: 25, curve: 'right', curveRadiusFt: 1640, crossSlopePct: 6 });
  const st = steadyState(inp);
  const sim = new Simulation(inp, 1);
  while (sim.elapsed < 10) sim.step();
  assert.equal(sim.failure, null);
  assert.ok(Math.abs(st.handWheelDeg - sim.metrics.handWheelDeg) < 0.05 * Math.abs(st.handWheelDeg) + 0.1);
  assert.ok(Math.abs(sim.metrics.laneOffset) < 0.5);
  const straight = criticalWind(calm({ speedMph: 60 }));
  const right = criticalWind(calm({ speedMph: 60, curve: 'right', curveRadiusFt: 1640, crossSlopePct: 6 }));
  const left = criticalWind(calm({ speedMph: 60, curve: 'left', curveRadiusFt: 1640, crossSlopePct: -6 }));
  assert.ok(right.mph < straight.mph && straight.mph < left.mph, `${right.mph} ${straight.mph} ${left.mph}`);
});

test('a gust reaches the last trailer later than the tractor, by its distance / speed', () => {
  const sim = new Simulation(calm({ combo: 'doubles', speedMph: 60, windMph: 20, gustMph: 40, gustRiseS: 0.5 }), 1);
  sim.triggerGust(1);
  const t0 = sim.t, last = sim.veh.units.length - 1;
  const peak = [0, last].map(() => ({ f: 0, t: 0 }));
  while (sim.t < t0 + 4) {
    sim.step();
    [0, last].forEach((b, k) => { const f = Math.abs(sim.aux.sideForce[b]); if (f > peak[k].f) peak[k] = { f, t: sim.t }; });
  }
  const expected = sim.lag[last];
  assert.ok(expected > 0.6 && expected < 1.0, expected);
  assert.ok(Math.abs(peak[1].t - peak[0].t - expected) < 0.15, `${peak[1].t - peak[0].t} vs ${expected}`);
});

test('driving out of shelter swings the rear trailers more than open road', () => {
  const swing = (shelter) => {
    const sim = new Simulation(calm({ combo: 'triples', speedMph: 65, windMph: 25, gustMph: 25, shelter }), 1);
    while (sim.elapsed < 12 && !sim.failure) sim.step();
    return sim.peaks.rearSwingDeg;
  };
  const open = swing('none'), gaps = swing('gaps');
  assert.ok(gaps > 3 * open && gaps > 2, `${open} → ${gaps}`);
});

test('pintle eye stays within a couple of centimetres of the hook; fifth wheels stay closed', () => {
  const sim = new Simulation({ ...defaultInputs(), combo: 'triples', windMph: 35, gustMph: 50, gustsPerMin: 4 }, 2);
  let pin = 0, err = 0;
  while (sim.elapsed < 15 && !sim.failure) {
    sim.step();
    sim.aux.pintle.forEach((p) => { if (p) pin = Math.max(pin, Math.hypot(p.long, p.lat)); });
    err = Math.max(err, sim.aux.hitchErr);
  }
  assert.ok(pin < 0.02, pin);
  assert.ok(err < 1e-3, err);
});

test('Kaimal spectrum carries the set variance', async () => {
  const { kaimal } = await import('../src/wind.js');
  // ∫ S df over all f = σ² (integrate in log f)
  let sum = 0; const L = 22.7, V = 30, n = 4000, a = Math.log(1e-6), b = Math.log(1e4);
  for (let i = 0; i < n; i++) { const f = Math.exp(a + (i + 0.5) * (b - a) / n); sum += kaimal(f, 2, L, V) * f * (b - a) / n; }
  assert.ok(Math.abs(sum / 4 - 1) < 0.01, `variance ratio ${sum / 4}`);
});
