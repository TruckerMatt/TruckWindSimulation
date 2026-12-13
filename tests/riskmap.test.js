import { test } from 'node:test';
import assert from 'node:assert/strict';
import { classify, reason, createRiskMapJob, cellInputs } from '../src/riskmap.js';
import { defaultInputs } from '../src/vehicle-config.js';

test('classification thresholds', () => {
  const ok = { failure: null, worstLtr: 0.3, worstTireUse: 0.3, laneDeparted: false };
  assert.equal(classify(ok), 'safe');
  assert.equal(classify({ ...ok, worstLtr: 0.65 }), 'caution');
  assert.equal(classify({ ...ok, worstTireUse: 0.75 }), 'caution');
  assert.equal(classify({ ...ok, laneDeparted: true }), 'caution');
  assert.equal(classify({ ...ok, failure: { type: 'rollover' } }), 'danger');
  assert.equal(classify({ ...ok, peakHandWheelDeg: 20 }), 'caution');
  assert.equal(reason({ ...ok, peakHandWheelDeg: 20 }), 'steering');
  assert.equal(reason(ok), '');
});

test('cell inputs keep the user gust ratio', () => {
  const c = cellInputs({ ...defaultInputs(), windMph: 30, gustMph: 45 }, 50, 40);
  assert.equal(c.speedMph, 50);
  assert.equal(c.windMph, 40);
  assert.equal(c.gustMph, 60);
  const z = cellInputs({ ...defaultInputs(), windMph: 0, gustMph: 0 }, 50, 40);
  assert.ok(z.gustMph >= 40);
});

test('empty van: risk never decreases as wind rises at a fixed speed', () => {
  const rank = { safe: 0, caution: 1, danger: 2 };
  const winds = [0, 20, 40, 60, 80];
  const job = createRiskMapJob({ ...defaultInputs(), cargoLb: 0 }, [60], winds);
  while (!job.step(1e9));
  const levels = job.cells.map((c) => rank[c.level]);
  for (let i = 1; i < levels.length; i++) assert.ok(levels[i] >= levels[i - 1], levels.join(','));
  assert.equal(job.cells[0].level, 'safe');
  assert.equal(job.cells.at(-1).level, 'danger');
});
