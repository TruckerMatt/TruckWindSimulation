import { test } from 'node:test';
import assert from 'node:assert/strict';
import { buildVehicle, defaultInputs, COMBOS } from '../src/vehicle-config.js';
import { Simulation } from '../src/simulation.js';
import { steadyState } from '../src/steady.js';
import { G } from '../src/units.js';

const calm = (o) => ({ ...defaultInputs(), gustsPerMin: 0, turbulence: 0, crossSlopePct: 0, ...o });
const close = (a, b, tol) => assert.ok(Math.abs(a - b) <= tol, `${a} vs ${b}`);

function gustRun(inputs, seconds = 8) {
  const sim = new Simulation(inputs, 1);
  let gusted = false, maxHitch = 0;
  while (sim.elapsed < seconds && !sim.failure) {
    if (!gusted && sim.elapsed >= 1) { sim.triggerGust(1); gusted = true; }
    sim.step();
    maxHitch = Math.max(maxHitch, sim.hitchError());
  }
  return { sim, maxHitch };
}

test('every combination: units chain tractor → trailer (→ dolly → trailer)…, loads sum to weight', () => {
  const kinds = { single: 'tt', doubles: 'ttdt', rmd: 'ttdt', triples: 'ttdtdt' };
  for (const combo of Object.keys(COMBOS)) for (const cargoLb of [0, 15000]) {
    const v = buildVehicle({ ...defaultInputs(), combo, cargoLb });
    assert.equal(v.units.map((u) => u.kind[0]).join(''), kinds[combo]);
    assert.equal(v.couplings.length, v.units.length - 1);
    close(v.axles.reduce((s, a) => s + a.Fz0, 0), v.units.reduce((s, u) => s + u.mass * G, 0), 1);
    assert.ok(v.axles.every((a) => a.Fz0 > 0));
  }
});

test('doubles at 80,000 lb: each pup and the dolly carry a legal single-axle load', () => {
  const v = buildVehicle({ ...defaultInputs(), combo: 'doubles', cargoLb: 30000 });
  assert.ok(v.scale.grossLb <= 80001, `${v.scale.grossLb}`);
  assert.ok(v.cargoClamped);
  for (const g of v.scale.groups.slice(2, -1)) assert.ok(g.lb < 20500, `${g.name} ${g.lb}`);
});

test('rear trailer load setting: an empty rear pup carries only its tare', () => {
  const v = buildVehicle({ ...defaultInputs(), combo: 'doubles', cargoLb: 15000, rearLoadPct: 0 });
  assert.ok(v.trailers[0].cargo > 6000);
  assert.equal(v.trailers[1].cargo, 0);
});

test('couplings stay joined (< 1 mm) through a severe gust, triples', () => {
  const r = gustRun(calm({ combo: 'triples', windMph: 40, gustMph: 60, gustRiseS: 0.3 }));
  assert.ok(r.maxHitch < 1e-3, `coupling error ${r.maxHitch}`);
});

test('a dolly rolls with the trailer it carries; the pintle lets that pair roll apart from the trailer ahead', () => {
  const { sim } = gustRun(calm({ combo: 'doubles', windMph: 40, gustMph: 55, gustRiseS: 0.6 }), 3);
  const [, lead, dolly, rear] = sim.metrics.bodyRollDeg;
  assert.equal(dolly, rear);
  assert.notEqual(rear, lead);
});

test('rearward amplification: the last trailer of triples swings more than the rear of doubles', () => {
  const swing = (combo) => gustRun(calm({ combo, windMph: 40, gustMph: 60, gustRiseS: 0.3 })).sim.peaks.rearSwingDeg;
  const d = swing('doubles'), t = swing('triples');
  assert.ok(d > 0.2 && t > 1.5 * d, `doubles ${d}, triples ${t}`);
});

test('steady solver handles doubles: calm is straight, and it matches a long run', () => {
  const r0 = steadyState(calm({ combo: 'doubles', windMph: 0 }));
  assert.ok(r0.solved && Math.abs(r0.handWheelDeg) < 1e-6);
  const inputs = calm({ combo: 'doubles', windMph: 30, gustMph: 30 });
  const r = steadyState(inputs);
  const sim = new Simulation(inputs, 1);
  while (sim.elapsed < 8) sim.step();
  const rel = (a, b) => Math.abs(a - b) / Math.abs(b);
  assert.ok(rel(r.handWheelDeg, sim.metrics.handWheelDeg) < 0.1, `${r.handWheelDeg} vs ${sim.metrics.handWheelDeg}`);
  assert.ok(rel(r.rollTrailersDeg[1], sim.metrics.bodyRollDeg[3]) < 0.1);
});

test('fifth-wheel lash: in a slow wind ramp the trailer lifts first, then the drives, and only then rollover', () => {
  const sim = new Simulation(calm({ windMph: 0, gustMph: 0, speedMph: 65 }), 1, { warmup: 0 });
  sim.wind.sample = (t) => ({ speed: 0.5 * t * 0.44704, dirDeg: 90, gust: 0 });
  const order = [];
  while (sim.t < 200 && !sim.failure) {
    sim.step();
    sim.metrics.liftedAxle.forEach((l, i) => { const k = sim.veh.axles[i].kind; if (l && !order.includes(k)) order.push(k); });
  }
  assert.equal(sim.failure?.type, 'rollover');
  assert.deepEqual(order.slice(0, 2), ['trailer', 'drive']);
  // the jaws keep the trailer from rolling off the tractor on its own
  assert.ok(Math.abs(sim.metrics.rollDeg - sim.metrics.tractorRollDeg) < 10);
});
