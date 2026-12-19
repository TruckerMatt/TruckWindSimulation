// Steady-state equilibrium in a constant crosswind: the rig travels straight down the
// road at speed U with no drift and no yaw rate. We solve for the headings (crab) of
// tractor and trailer, the road-wheel steer, both body roll angles and the drive force
// such that every acceleration in evaluate() is zero. That steer is the counter-steer a
// driver must hold just to keep going straight.
import { buildVehicle } from './vehicle-config.js';
import { airDensity, surfaceKey } from './environment.js';
import { evaluate, aeroBodies, prepare, axleSteer, STEER_RATIO } from './dynamics.js';
import { Road, toWorld } from './road.js';
import { heightFactor, windVector } from './wind.js';
import { mphToMs, DEG } from './units.js';

// Unknowns: every unit's heading and body roll, the road-wheel steer, the drive force
// (/1e4), every axle's roll angle and, for each pintle hook, the drawbar eye's position in
// the hook (fore-aft and sideways). On a curve the whole rig turns steadily about the
// curve's centre (yaw rate U κ) with the tractor on the lane centre; headings are measured
// from the road at the tractor.
function setup(inputs) {
  const veh = buildVehicle(inputs);
  const exp = inputs.exposure ?? 'open';
  const pre = prepare(veh), bodies = aeroBodies(veh);
  const N = veh.units.length, nA = veh.axles.length;
  const pins = veh.couplings.map((c, j) => (c.kind === 'pintle' ? j : -1)).filter((j) => j >= 0);
  const U = mphToMs(Math.max(1, inputs.speedMph));
  const road = new Road(veh.road);
  return {
    veh, pre, bodies, pins, road,
    surface: surfaceKey(inputs.road), psi: veh.tirePsi,
    rho: airDensity(inputs.altitudeFt ?? 0, inputs.tempF ?? 59),
    hf: bodies.map((b) => (b ? heightFactor(b.cpHeight, exp) : 0)),
    U, omega: U * road.kappa,
    dir: inputs.windDirDeg ?? 90,
    N, nA, n: 2 * N + 2 + nA + 2 * pins.length,
    ix: { psi: 0, delta: N, phi: N + 1, drive: 2 * N + 1, theta: 2 * N + 2, pin: 2 * N + 2 + nA },
  };
}

// Where each body is, how it moves, and the road's heading there.
function kinematics(S, x) {
  const { veh, ix, road } = S;
  const p = [{ x: 0, y: 0 }];
  veh.couplings.forEach((c, j) => {
    const pl = x[ix.psi + c.lead], pf = x[ix.psi + c.follow];
    const k = S.pins.indexOf(j);
    // pintle: the eye sits (dl, dt) from the hook, in the hook body's axes
    const dl = k >= 0 ? x[ix.pin + 2 * k] : 0, dt = k >= 0 ? x[ix.pin + 2 * k + 1] : 0;
    const cl = Math.cos(pl), sl = Math.sin(pl);
    p[c.follow] = {
      x: p[c.lead].x + c.xLead * cl - c.xFollow * Math.cos(pf) - (cl * dl - sl * dt),
      y: p[c.lead].y + c.xLead * sl - c.xFollow * Math.sin(pf) - (sl * dl + cl * dt),
    };
  });
  const k = road.kappa, w = S.omega;
  const cy = k ? 1 / k : 0;
  return p.map((q) => {
    if (!k) return { p: q, v: { x: S.U, y: 0 }, a: { x: 0, y: 0 }, th: 0 };
    const rx = q.x, ry = q.y - cy;   // from the centre of the turn
    return { p: q, v: { x: -w * ry, y: w * rx }, a: { x: -w * w * rx, y: -w * w * ry },
      th: Math.atan2(rx * Math.sign(k), -ry * Math.sign(k)) };
  });
}

function stateFor(S, x, K = kinematics(S, x)) {
  const { veh, pre, ix } = S, L = pre.L;
  const s = new Array(L.size).fill(0);
  for (let b = 0; b < S.N; b++) {
    s[L.pos + 3 * b] = K[b].p.x; s[L.pos + 3 * b + 1] = K[b].p.y; s[L.pos + 3 * b + 2] = x[ix.psi + b];
    s[L.vel + 3 * b] = K[b].v.x; s[L.vel + 3 * b + 1] = K[b].v.y; s[L.vel + 3 * b + 2] = S.omega;
    s[L.roll + 2 * b] = x[ix.phi + b];
  }
  // relaxed slip angles equal the kinematic ones in steady state
  veh.axles.forEach((a, i) => {
    const b = a.body, psi = x[ix.psi + b], c = Math.cos(psi), sn = Math.sin(psi);
    const u = c * K[b].v.x + sn * K[b].v.y, v = -sn * K[b].v.x + c * K[b].v.y;
    s[L.theta + i] = x[ix.theta + i];
    s[L.alpha + i] = axleSteer(a, x[ix.delta], x[ix.phi + pre.rollOf[b]], x[ix.theta + i])
      - Math.atan2(v + S.omega * a.x, u);
  });
  return s;
}

function residual(S, x, windMs) {
  const K = kinematics(S, x);
  const s = stateFor(S, x, K), L = S.pre.L;
  const ctx = { veh: S.veh, pre: S.pre, bodies: S.bodies, surface: S.surface, psi: S.psi, rho: S.rho,
    windB: S.hf.map((h, b) => toWorld(windVector(windMs * h, S.dir), K[b].th)),
    gLat: K.map((k) => S.road.gravity(k.th)),
    delta: x[S.ix.delta], Fdrive: x[S.ix.drive] * 1e4 };
  const { ds, aux } = evaluate(s, ctx);
  // tractor sideways and fore-aft acceleration (the turn's centripetal one, if curved), every
  // yaw accel, every roll accel, every axle roll accel, and each unit behind a pintle
  const r = [ds[L.vel + 1] - K[0].a.y];
  for (let b = 0; b < S.N; b++) r.push(ds[L.vel + 3 * b + 2]);
  // a unit that rolls with another has no roll of its own: pin its unknown at zero
  for (let b = 0; b < S.N; b++) r.push(S.pre.rollOf[b] === b ? ds[L.roll + 2 * b + 1] : x[S.ix.phi + b]);
  r.push(ds[L.vel] - K[0].a.x);
  for (let i = 0; i < S.nA; i++) r.push(ds[L.thetad + i]);
  for (const j of S.pins) {
    const f = S.veh.couplings[j].follow;
    r.push(ds[L.vel + 3 * f] - K[f].a.x, ds[L.vel + 3 * f + 1] - K[f].a.y);
  }
  return { r, aux };
}

function solveAt(S, windMs, x0) {
  let x = x0.slice();
  for (let it = 0; it < 20; it++) {
    const { r } = residual(S, x, windMs);
    const norm = Math.hypot(...r);
    if (!Number.isFinite(norm)) return null;
    if (norm < 1e-7) return x;
    const J = [];
    const n = S.n;
    for (let j = 0; j < n; j++) {
      const h = 1e-6 * Math.max(1, Math.abs(x[j]));
      const xp = x.slice(); xp[j] += h;
      const rp = residual(S, xp, windMs).r;
      for (let i = 0; i < n; i++) (J[i] ||= [])[j] = (rp[i] - r[i]) / h;
    }
    const dx = gauss(J, r.map((v) => -v));
    if (!dx) return null;
    // damped step: keep angle updates small so Newton stays in the basin
    const big = Math.max(...dx.filter((_, i) => i !== S.ix.drive && i < S.ix.pin).map(Math.abs));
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

// Continuation from calm up to the target wind keeps Newton on the physical branch. Steps
// that fail (e.g. across the kink where the fifth-wheel jaws start to bear) are halved.
function solveFrom(S, windMs, steps = 8, start = null, stopIf = null) {
  let x = start ? start.x.slice() : new Array(S.n).fill(0), w = start ? start.w : 0;
  const span = windMs - w;
  if (span <= 1e-9) return solveAt(S, windMs, x);
  let h = span / steps;
  while (w < windMs - 1e-9) {
    const next = Math.min(windMs, w + h);
    const y = solveAt(S, next, x);
    if (y) {
      x = y; w = next; h = Math.min(span / steps, h * 2);
      if (stopIf && w < windMs - 1e-9 && stopIf(x, w)) return null;   // already past the limit
    }
    else if (h < span / 32) return null;
    else h /= 2;
  }
  return x;
}

function summarise(S, x, windMs) {
  const { aux } = residual(S, x, windMs);
  const ltr = aux.ltr.map(Math.abs);
  const maxLtr = Math.max(...ltr);
  const maxUse = Math.max(...aux.use);
  const { ix } = S, d = x[ix.delta];
  const tIdx = S.veh.units.map((u, b) => (u.kind === 'trailer' ? b : -1)).filter((b) => b >= 0);
  return {
    ok: !aux.lifted.some(Boolean) && maxUse < 1,
    roadWheelDeg: d / DEG,
    handWheelDeg: d * STEER_RATIO / DEG,
    wheelsToRoadDeg: (x[ix.psi] + d) / DEG,
    crabTractorDeg: x[ix.psi] / DEG,
    crabTrailerDeg: x[ix.psi + 1] / DEG,
    crabTrailersDeg: tIdx.map((b) => x[ix.psi + b] / DEG),
    rollTractorDeg: x[ix.phi] / DEG,
    rollTrailerDeg: x[ix.phi + 1] / DEG,
    rollTrailersDeg: tIdx.map((b) => x[ix.phi + b] / DEG),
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
  // Bisection; each trial continues from the highest wind known to hold.
  let best = { w: 0, x: null };
  const holds = (mph) => {
    const W = mphToMs(mph);
    const past = (y, w) => !summarise(S, y, w).ok;
    const x = best.x ? solveFrom(S, W, 3, best, past) : solveFrom(S, W, 8, null, past);
    if (!x || !summarise(S, x, W).ok) return false;
    best = { w: W, x };
    return true;
  };
  if (!holds(0)) {
    const x0 = solveFrom(S, 0);
    return { mph: 0, windMs: 0, limit: x0 ? 'grip at this speed even in calm air' : 'cannot hold this speed: not enough traction' };
  }
  let lo = 0, hi = maxMph;
  // coarse scan upward first: cheap continuation, and the bracket stays on the physical branch
  for (let m = 20; m <= maxMph; m += 20) {
    if (holds(m)) lo = m; else { hi = m; break; }
  }
  if (lo >= maxMph) return { mph: Infinity };
  while (hi - lo > 0.5) {
    const mid = (lo + hi) / 2;
    if (holds(mid)) lo = mid; else hi = mid;
  }
  const lim = summarise(S, best.x, best.w);
  const A = S.veh.axles;
  const iL = lim.ltr.indexOf(Math.max(...lim.ltr)), iU = lim.use.indexOf(lim.maxUse);
  const limit = lim.maxLtr >= lim.maxUse ? `lift: ${A[iL].name}` : `grip: ${A[iU].name}`;
  return { mph: (lo + hi) / 2, limit, windMs: mphToMs((lo + hi) / 2) };
}
