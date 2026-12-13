// Speed-vs-wind risk map. Each cell runs a short deterministic scenario for the
// current rig and road: steady wind (after warm-up) plus one full gust.
import { runScenario } from './simulation.js';

export const DEFAULT_SPEEDS = [20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80];
export const DEFAULT_WINDS = [0, 10, 20, 30, 40, 50, 60, 70, 80];
const SCENARIO = { seconds: 10, gustAt: 2, warmup: 20, dt: 0.01 };

export function classify(r) {
  if (r.failure) return 'danger';
  if (r.worstLtr > 0.6 || r.worstTireUse > 0.7 || r.laneDeparted) return 'caution';
  return 'safe';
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
          { gustAt: SCENARIO.gustAt, warmup: SCENARIO.warmup, dt: SCENARIO.dt });
        job.cells.push({ speedMph, windMph, level: classify(r), result: r });
      }
      return queue.length === 0;
    },
  };
  return job;
}
