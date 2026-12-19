// Speed-vs-wind risk map. Each cell runs a short deterministic scenario for the
// current rig and road: steady wind with the user's turbulence (after warm-up), plus one
// full gust at the user's rise time. Random gusts are left out so every cell sees the same test.
import { runScenario, SWING_WARN_DEG } from './simulation.js';

export const DEFAULT_SPEEDS = [20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80];
export const DEFAULT_WINDS = [0, 10, 20, 30, 40, 50, 60, 70, 80];
const SCENARIO = { seconds: 10, gustAt: 2, warmup: 20, dt: 0.01 };

export const WORKLOAD_DEG = 15;   // peak hand-wheel angle that counts as heavy steering work

// Why a cell is not safe, most serious first ('' when safe).
export function reason(r) {
  if (r.failure) return r.failure.type;
  if (r.worstLtr > 0.6) return 'wheel load';
  if (r.worstTireUse > 0.7) return 'grip';
  if ((r.rearSwingDeg ?? 0) > SWING_WARN_DEG) return 'swing';
  if (r.laneDeparted) return 'lane';
  if ((r.peakHandWheelDeg ?? 0) > WORKLOAD_DEG) return 'steering';
  return '';
}

export function classify(r) {
  if (r.failure) return 'danger';
  return reason(r) ? 'caution' : 'safe';
}

// Gusts scale with the wind using the user's gust factor (1.4 if no wind is set).
export function cellInputs(inputs, speedMph, windMph) {
  const ratio = inputs.windMph > 0 ? Math.max(1, inputs.gustMph / inputs.windMph) : 1.4;
  return { ...inputs, speedMph, windMph, gustMph: Math.round(windMph * ratio) };
}

// Chunked so a page can compute it between animation frames.
// step(budgetMs) computes cells until the budget is spent; returns true when done.
export function createRiskMapJob(inputs, speeds = DEFAULT_SPEEDS, winds = DEFAULT_WINDS) {
  const queue = [];
  for (const w of winds) for (const s of speeds) queue.push([s, w]);
  const job = {
    speeds, winds, cells: [], total: queue.length,
    step(budgetMs = 12) {
      const t0 = Date.now();
      while (queue.length && Date.now() - t0 < budgetMs) {
        const [speedMph, windMph] = queue.shift();
        const r = runScenario(cellInputs(inputs, speedMph, windMph), SCENARIO.seconds,
          { gustAt: SCENARIO.gustAt, warmup: SCENARIO.warmup, dt: SCENARIO.dt,
            turbulence: inputs.turbulence ?? 0, seed: 1 });
        job.cells.push({ speedMph, windMph, level: classify(r), reason: reason(r), result: r });
      }
      return queue.length === 0;
    },
  };
  return job;
}
