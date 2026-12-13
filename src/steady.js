// Steady-state equilibrium in a constant crosswind: the rig travels straight down the
// road at speed U with no drift and no yaw rate. We solve for the headings (crab) of
// tractor and trailer, the road-wheel steer, both body roll angles and the drive force
// such that every acceleration in evaluate() is zero. That steer is the counter-steer a
// driver must hold just to keep going straight.
import { buildVehicle } from './vehicle-config.js';
import { airDensity, surfaceKey } from './environment.js';
import { evaluate, aeroBodies, prepare, NSTATE, STEER_RATIO } from './dynamics.js';
import { heightFactor, windVector } from './wind.js';
import { mphToMs, DEG } from './units.js';

const N = 11; // unknowns: psi1, psi2, delta, phi1, phi2, Fdrive/1e4, and the five axle roll angles

function setup(inputs) {
  const veh = buildVehicle(inputs);
  const exp = inputs.exposure ?? 'open';
  return {
    veh, pre: prepare(veh), bodies: aeroBodies(veh),
    surface: surfaceKey(inputs.road), psi: veh.tirePsi,
    rho: airDensity(inputs.altitudeFt ?? 0, inputs.tempF ?? 59),
    hf: { tractor: heightFactor(veh.tractor.cpHeight, exp), trailer: heightFactor(veh.trailer.cpHeight, exp) },
    U: mphToMs(Math.max(1, inputs.speedMph)),
    dir: inputs.windDirDeg ?? 90,
  };
}

function stateFor(S, x) {
  const T = S.veh.tractor, R = S.veh.trailer;
  const [p1, p2, delta, f1, f2] = x;
  const s = new Array(NSTATE).fill(0);
  s[2] = p1; s[5] = p2;
  // hitch closed: tractor hitch point equals trailer kingpin
  s[3] = -T.hitch * Math.cos(p1) - R.hitch * Math.cos(p2);
  s[4] = -T.hitch * Math.sin(p1) - R.hitch * Math.sin(p2);
  s[6] = S.U; s[9] = S.U;
  s[12] = f1; s[14] = f2;
  for (let k = 0; k < 5; k++) s[21 + k] = x[6 + k];
  // relaxed slip angles equal the kinematic ones in steady state
  const A = S.veh.axles;
  for (let i = 0; i < 5; i++) {
    const psi = A[i].body === 0 ? p1 : p2;
    const v = -Math.sin(psi) * S.U, u = Math.cos(psi) * S.U;
    s[16 + i] = (i === 0 ? delta : 0) - Math.atan2(v, u);
  }
  return s;
}

function residual(S, x, windMs) {
  const s = stateFor(S, x);
  const ctx = { veh: S.veh, pre: S.pre, bodies: S.bodies, surface: S.surface, psi: S.psi, rho: S.rho,
    hf: S.hf, wind: windVector(windMs, S.dir), delta: x[2], Fdrive: x[5] * 1e4 };
  const { ds, aux } = evaluate(s, ctx);
  // world lateral accel (tractor; hitch makes the trailer's equal), both yaw accels,
  // both roll accels, and longitudinal accel.
  return { r: [ds[7], ds[8], ds[11], ds[13], ds[15], ds[6], ds[26], ds[27], ds[28], ds[29], ds[30]], aux };
}

function solveAt(S, windMs, x0) {
  let x = x0.slice();
  for (let it = 0; it < 40; it++) {
    const { r } = residual(S, x, windMs);
    const norm = Math.hypot(...r);
    if (!Number.isFinite(norm)) return null;
    if (norm < 1e-7) return x;
    const J = [];
    for (let j = 0; j < N; j++) {
      const h = 1e-6 * Math.max(1, Math.abs(x[j]));
      const xp = x.slice(); xp[j] += h;
      const rp = residual(S, xp, windMs).r;
      for (let i = 0; i < N; i++) (J[i] ||= [])[j] = (rp[i] - r[i]) / h;
    }
    const dx = gauss(J, r.map((v) => -v));
    if (!dx) return null;
    // damped step: keep angle updates small so Newton stays in the basin
    const big = Math.max(...dx.slice(0, 5).map(Math.abs), ...dx.slice(6).map(Math.abs));
    const k = big > 0.05 ? 0.05 / big : 1;
    x = x.map((v, i) => v + k * dx[i]);
  }
  return Math.hypot(...residual(S, x, windMs).r) < 1e-4 ? x : null;
}

function gauss(A, b) {
  const n = b.length, M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-14) return null;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  return M.map((row, i) => row[n] / row[i]);
}

// Continuation from calm up to the target wind keeps Newton on the physical branch.
function solveFrom(S, windMs, steps = 8) {
  let x = new Array(N).fill(0);
  for (let k = 1; k <= steps; k++) {
    x = solveAt(S, windMs * k / steps, x);
    if (!x) return null;
  }
  return x;
}

function summarise(S, x, windMs) {
  const { aux } = residual(S, x, windMs);
  const ltr = aux.ltr.map(Math.abs);
  const maxLtr = Math.max(...ltr);
  const maxUse = Math.max(...aux.use);
  return {
    ok: !aux.lifted.some(Boolean) && maxUse < 1,
    roadWheelDeg: x[2] / DEG,
    handWheelDeg: x[2] * STEER_RATIO / DEG,
    wheelsToRoadDeg: (x[0] + x[2]) / DEG,
    crabTractorDeg: x[0] / DEG,
    crabTrailerDeg: x[1] / DEG,
    rollTractorDeg: x[3] / DEG,
    rollTrailerDeg: x[4] / DEG,
    rimForceLb: aux.rimForce / 4.44822,
    ltr, maxLtr, use: aux.use, maxUse,
    hydroplaning: aux.hydroplaning,
  };
}

// Steady counter-steer for the given inputs at their mean wind speed.
export function steadyState(inputs, windMph = inputs.windMph) {
  const S = setup(inputs);
  const W = mphToMs(Math.max(0, windMph));
  const x = solveFrom(S, W);
  if (!x) return { ok: false, solved: false };
  return { solved: true, ...summarise(S, x, W) };
}

// Lowest steady wind (mph, from the input direction) at which an axle lifts a wheel
// or a tire runs out of grip. Bisection over continuation-solved equilibria.
export function criticalWind(inputs, maxMph = 120) {
  const S = setup(inputs);
  const holds = (mph) => {
    const W = mphToMs(mph), x = solveFrom(S, W);
    return x ? summarise(S, x, W).ok : false;
  };
  if (!holds(0)) {
    const x0 = solveFrom(S, 0);
    return { mph: 0, windMs: 0, limit: x0 ? 'grip at this speed even in calm air' : 'cannot hold this speed: not enough traction' };
  }
  if (holds(maxMph)) return { mph: Infinity };
  let lo = 0, hi = maxMph;
  while (hi - lo > 0.5) {
    const mid = (lo + hi) / 2;
    if (holds(mid)) lo = mid; else hi = mid;
  }
  const x = solveFrom(S, mphToMs(lo));
  const lim = x ? summarise(S, x, mphToMs(lo)) : null;
  const A = S.veh.axles;
  let limit = 'grip';
  if (lim) {
    const iL = lim.ltr.indexOf(Math.max(...lim.ltr)), iU = lim.use.indexOf(lim.maxUse);
    limit = lim.maxLtr >= lim.maxUse ? `lift: ${A[iL].name}` : `grip: ${A[iU].name}`;
  }
  return { mph: (lo + hi) / 2, limit, windMs: mphToMs((lo + hi) / 2) };
}
