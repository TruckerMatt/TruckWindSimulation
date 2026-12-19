// Articulated-vehicle dynamics: a tractor and one or more trailers, with converter dollies
// between trailers (A-train doubles and triples).
//
// Planar motion: each unit is a rigid body (x, y, yaw). Coupling j joins unit j (lead) to
// unit j+1 (follow) at a point: the fifth wheel / kingpin, or a dolly's pintle eye on the
// hook behind a trailer. Fifth wheels are 2-D point constraints solved together each
// evaluation with Lagrange multipliers λ_j (the coupling forces) plus Baumgarte
// stabilisation, so large articulation (jackknife) needs no small-angle assumption:
//     M q̈ = F(q, q̇) + Jᵀλ,    J q̈ = −J̇ q̇ − 2ω_b J q̇ − ω_b² C(q)
// A pintle hook has free play: the drawbar eye moves a little inside the hook before it
// bears, so the pintle is a stiff spring with a dead band (smooth at the edges):
//     F = −K e(d) − C ḋ,   e(d) = ½(z₊ + √(z₊² + ε²)) − ½(z₋ + √(z₋² + ε²)),  z± = ±d − gap
// Road slope adds a sideways share of gravity, g sin(bank), to every body.
// Trailer and dolly axles steer a little as the body rolls on its springs (roll steer,
// understeer): δ_k = ε (φ − θ_k).
// Roll: each unit's sprung mass rolls about its own roll axis. Fifth wheels pass roll
// moment between the units they join; pintle hitches turn and roll freely. A dolly's frame
// rolls with the trailer it carries.
//     I_x φ̈ = m_s g h′ sin φ − m_s a_y h′ + F_aero (h_cp − h_r) + Σ F_coupling (h_c − h_r)
//              + Σ_axles F_rc (h_rc − h_r) − Σ_axles M_s,k ± M_fw
// Fifth wheel in roll: the plates pass moment up to kingpin load × plate half-width; past
// that the plate lifts, the kingpin is free through its vertical lash, then the jaws bear:
//     M_fw = clamp(K Δφ, ±W_kp b) + K_jaw (|Δφ| − Δφ_lift − lash)⁺ sgn Δφ + C Δφ̇
// Each axle is its own unsprung body that rolls (angle θ_k) between the suspension and the
// tires:
//     M_s,k = K_s (φ − θ_k) + C_s (φ̇ − θ̇_k) [+ bump stops past 6°]   suspension, body ↔ axle
//     ΔF_k  = clamp((2/T)(K_t θ_k + C_t θ̇_k), −F_z, F_z)            tire pair, push only
//     I_u θ̈_k = −ΔF_k T/2 + (m_u a_y − F_y,k) h_rc − m_u a_y h_u + m_u g h_u θ_k
//               + (F_z,k − m_u g) h_rc θ_k + M_s,k
// (the last gravity term: as the axle tilts, the load it carries at the roll centre shifts
// sideways). Tire loads are F_z/2 ± ΔF/2. When ΔF reaches F_z the light-side tires carry
// nothing and leave the road: the wheel gap is T(|θ| − θ_lift), θ_lift = F_z T / (2 K_t).
// A rollover is a body leaning past the point of no return (checked in simulation.js).
// Tires: per side of each axle, brush model with peak/slide friction from environment.js,
// load-dependent cornering stiffness, friction ellipse on drive axles, and first-order
// relaxation of slip angle (relaxation length σ).
import { G, RHO_AIR } from './units.js';
import { fialaWithSlide, lateralCapacity, pneumaticTrail, contactHalfLength } from './tire.js';
import { apparentWind, aeroForces } from './aero.js';
import { tireFriction } from './environment.js';
import { loadInfluence, SKIRTS } from './vehicle-config.js';

const SUSP_DAMP_TAU = 0.1;   // s: shock-absorber roll damping C_s = τ K_s, estimate
const TIRE_ZETA = 0.05;      // tire's own damping ratio in axle roll, estimate
const UNSPRUNG_H = 0.52;     // m, axle centre height
const BUMP_STOP = 6 * Math.PI / 180;   // body-to-axle roll travel before the bump stops, estimate
const BUMP_GAIN = 8;                   // bump-stop stiffness as a multiple of the spring rate
const DUAL_EDGE = 0.30;      // m from dual centre-line to the outer sidewall (11R22.5 duals)

const BAUMGARTE_W = 20;      // rad/s
// Pintle hook and drawbar eye: free play before the hook bears, then the stiffness of the
// hook, eye and drawbar together. Estimates (typical worn-in hooks: ~10 mm fore-aft,
// a few mm sideways).
export const PINTLE = { gapLong: 0.010, gapLat: 0.004, K: 3e6, C: 1.5e4, eps: 0.001 };
// Roll steer of spring-suspended trailer and dolly axles, rad of axle steer per rad of body
// roll on the springs. Typical 0.1–0.2 (UMTRI); understeer.
export const ROLL_STEER = 0.15;
// Trailers behind another trailer sit in its wake: less side force at small yaw angles
// (≈0.75 of an isolated trailer, rising to 1 near 90°, as for the downstream cars of a
// train in crosswind) and much less drag. Estimate.
export const shieldFactor = (beta) => 0.75 + 0.25 * Math.abs(Math.sin(beta));
const SHIELD_DRAG = 0.4;

// Smooth dead band: zero slope inside ±gap, slope 1 outside, odd.
const softplus = (z, eps) => 0.5 * (z + Math.sqrt(z * z + eps * eps));
export const deadBand = (d, gap, eps = PINTLE.eps) => softplus(d - gap, eps) - softplus(-d - gap, eps);

// Steer angle of axle a (rad, + to the left) from the driver's steer and roll steer.
export function axleSteer(a, delta, phiBody, theta) {
  if (a.kind === 'steer') return delta;
  if (a.kind === 'trailer' || a.kind === 'dolly') return ROLL_STEER * (phiBody - theta);
  return 0;
}
const ROLLING_RES = 0.006;   // low-rolling-resistance truck tires, ~0.005–0.007
export const RELAX_LEN = 0.75;      // m, truck tire relaxation length (UMTRI ~0.6–1.0), estimate
export const STEER_RATIO = 22;      // hand-wheel : road-wheel, typical Class 8 (gear ~20:1 + linkage)
export const CASTER_TRAIL = 0.035;  // m, ≈4° caster × 0.5 m rolling radius, estimate
export const STEER_EFFICIENCY = 0.85;
export const POWER_ASSIST = 6;      // driver supplies 1/(1+6) of the manual torque, estimate
export const RIM_RADIUS = 0.254;    // m, 20 in wheel

// Cornering stiffness of one truck tire (N/rad), load dependent:
// C_α = F_z (9.8 − 3.4 F_z/F_rated)  → ≈0.11 /deg at rated load, ≈0.14 /deg at half load,
// typical of radial truck tires in service (new tires run ~15% stiffer). With this the
// rearward amplification in the standard lane change (ISO 14791 / SAE J2179, 0.4 Hz,
// 88 km/h) comes out ≈1.9 for A-train doubles and ≈3.4 for triples, in line with UMTRI
// and FHWA measurements (≈2 and ≈3–3.5).
export const tireCornering = (Fz, rated) => Math.max(0, Fz) * Math.max(1.7, 9.8 - 3.4 * Math.max(0, Fz) / rated);

const rot = (c, s, x, y) => ({ x: c * x - s * y, y: s * x + c * y });

// Where each part of the state vector lives, for N bodies and nA axles.
export function stateLayout(N, nA) {
  return { N, nA, pos: 0, vel: 3 * N, roll: 6 * N, alpha: 8 * N, theta: 8 * N + nA, thetad: 8 * N + 2 * nA,
    size: 8 * N + 3 * nA };
}
export const nState = (veh) => stateLayout(veh.units.length, veh.axles.length).size;

// Aerodynamic description of each body (null: none, e.g. a dolly).
export function aeroBodies(veh) {
  return veh.units.map((u, b) => {
    if (u.kind === 'tractor') {
      return { kind: 'tractor', sideArea: u.sideArea, frontalArea: u.frontalArea * 0.65, csFactor: 1,
        planArea: u.length * u.width, length: u.length, frontX: u.frontX, cpHeight: u.cpHeight };
    }
    if (u.kind === 'trailer') {
      const shielded = veh.units.slice(0, b).some((x) => x.kind === 'trailer');
      return { kind: 'trailer', sideArea: u.sideArea, frontalArea: u.frontalArea * 0.35, csFactor: u.csFactor,
        planArea: u.length * u.width, length: u.length, frontX: u.frontX, cpHeight: u.cpHeight, index: b,
        shielded, sideK: u.skirts ? SKIRTS.sideForce : 1,
        dragK: (u.skirts ? SKIRTS.drag : 1) * (shielded ? SHIELD_DRAG : 1) };
    }
    return null;
  });
}

// Precompute per-vehicle constants used every evaluation.
export function prepare(veh) {
  const U = veh.units, A = veh.axles;
  const hr = U.map((u, b) => {
    const ax = A.filter((a) => a.body === b);
    const w = ax.reduce((s, a) => s + a.Fz0, 0);
    return ax.reduce((s, a) => s + a.rollCentre * a.Fz0, 0) / (w || 1);
  });
  const hp = U.map((u, b) => u.sprungCgHeight - hr[b]);
  const Iu = A.map((a) => a.unsprung * ((0.42 * a.track) ** 2 + UNSPRUNG_H ** 2));
  const Ix = U.map((u, b) => u.rollInertiaCg + u.sprungMass * hp[b] * hp[b]);
  // units that roll with another (a dolly with the trailer it carries)
  const rollOf = U.map((u, b) => u.rollWith ?? b);
  const IxRoll = Ix.map((I0, b) => (rollOf[b] !== b ? 0 : U.reduce((acc, _, k) => acc + (rollOf[k] === b ? Ix[k] : 0), 0)));
  const fw = veh.fifthWheel;
  return {
    L: stateLayout(U.length, A.length),
    hr, hp, Ix, rollOf, IxRoll,
    ms: U.map((u) => u.sprungMass), m: U.map((u) => u.mass), I: U.map((u) => u.yawInertia),
    axesOf: U.map((u, b) => A.map((a, i) => (a.body === b ? i : -1)).filter((i) => i >= 0)),
    liftInf: U.map((u, b) => loadInfluence(veh, b, 0)),
    // share of a trailer's own lift taken off its kingpin
    kpShare: U.map((u) => (u.kind === 'trailer' ? u.axle / (u.hitch + u.axle) : 0)),
    fwDamp: veh.couplings.map((c) => (c.roll
      ? 2 * fw.dampingRatio * Math.sqrt(fw.rollStiffness * Math.min(Ix[c.lead], Ix[c.follow])) : 0)),
    Iu,
    Cs: A.map((a) => SUSP_DAMP_TAU * a.suspRoll),
    Ct: A.map((a, i) => 2 * TIRE_ZETA * Math.sqrt(a.tireRoll * Iu[i])),
    nDrive: A.filter((a) => a.kind === 'drive').length,
    driveIdx: A.map((a, i) => (a.kind === 'drive' ? i : -1)).filter((i) => i >= 0),
    rigid: veh.couplings.map((c, j) => (c.kind === 'pintle' ? -1 : j)).filter((j) => j >= 0),
    Amat: Array.from({ length: 2 * veh.couplings.length }, () => new Float64Array(2 * veh.couplings.length + 1)),
  };
}

// Fifth-wheel roll moment passed from lead to follow (sign: + rolls the follow toward +φ).
export function fifthWheelMoment(fw, d, dd, kingpinLoad, damp = 0) {
  const cap = Math.max(0, kingpinLoad) * fw.plateHalfWidth;
  const plate = Math.max(-cap, Math.min(cap, fw.rollStiffness * d));
  const free = cap / fw.rollStiffness + fw.lash;
  const jaw = Math.abs(d) > free ? fw.jawStiffness * (Math.abs(d) - free) * Math.sign(d) : 0;
  return { M: plate + jaw + damp * dd, cap, jaws: jaw !== 0 };
}

// ctx: { veh, pre, bodies, surface, psi, rho, windB: [{x,y}] per body, delta, Fdrive }
export function evaluate(s, ctx) {
  const { veh, pre, bodies } = ctx;
  const U = veh.units, AX = veh.axles, CP = veh.couplings, L = pre.L;
  const N = U.length, nA = AX.length;
  const rho = ctx.rho ?? RHO_AIR;
  const rhoScale = rho / RHO_AIR;

  const cs = [], sn = [], u = [], v = [], r = [], phi = [], phid = [];
  for (let b = 0; b < N; b++) {
    const psi = s[L.pos + 3 * b + 2], vx = s[L.vel + 3 * b], vy = s[L.vel + 3 * b + 1];
    cs.push(Math.cos(psi)); sn.push(Math.sin(psi));
    u.push(cs[b] * vx + sn[b] * vy); v.push(-sn[b] * vx + cs[b] * vy);
    r.push(s[L.vel + 3 * b + 2]);
  }
  for (let b = 0; b < N; b++) {
    const k = pre.rollOf[b];
    phi.push(s[L.roll + 2 * k]); phid.push(s[L.roll + 2 * k + 1]);
  }

  // ---- aerodynamics (density from altitude/temperature)
  const NO_AERO = { Fx: 0, Fy: 0, Mz: 0, lift: 0, q: 0, xcp: 0, armFactor: 1 };
  const ra = [], aero = [];
  for (let b = 0; b < N; b++) {
    if (!bodies[b]) { ra.push({ beta: 0, speed: 0 }); aero.push(NO_AERO); continue; }
    const rr = apparentWind({ x: s[L.vel + 3 * b], y: s[L.vel + 3 * b + 1] }, s[L.pos + 3 * b + 2], ctx.windB[b]);
    ra.push(rr);
    const f = scaleAero(aeroForces(bodies[b], rr), rhoScale);
    if (bodies[b].kind === 'trailer') {
      const k = (bodies[b].shielded ? shieldFactor(rr.beta) : 1);
      const ks = k * bodies[b].sideK;
      f.Fy *= ks; f.Mz *= ks; f.lift *= k; f.Fx *= bodies[b].dragK;
    }
    aero.push(f);
  }

  // ---- vertical axle loads: static minus aero lift (lift taken along each unit's load path)
  const Fz = AX.map((a, i) => {
    let f = a.Fz0;
    for (let b = 0; b < N; b++) if (aero[b].lift) f -= aero[b].lift * pre.liftInf[b][i];
    return Math.max(0, f);
  });

  // ---- kinematic slip angles → relaxed (lagged) slip angles
  const delta = ctx.delta;
  const alphaKin = AX.map((a, i) => {
    const b = a.body;
    const uu = Math.max(Math.abs(u[b]), 1) * Math.sign(u[b] || 1);
    return axleSteer(a, delta, phi[b], s[L.theta + i]) - Math.atan2(v[b] + r[b] * a.x, uu);
  });
  const alpha = AX.map((_, i) => s[L.alpha + i]);

  // ---- drive force split over the drive axles (traction-limited)
  const FxD = ctx.Fdrive / pre.nDrive;

  // ---- tire pair load difference from each axle's own roll (tires push, never pull)
  const theta = AX.map((_, i) => s[L.theta + i]), thetad = AX.map((_, i) => s[L.thetad + i]);
  const dFraw = AX.map((a, i) => (2 / a.track) * (a.tireRoll * theta[i] + pre.Ct[i] * thetad[i]));
  const dF = dFraw.map((d, i) => Math.max(-Fz[i], Math.min(Fz[i], d)));

  const Fy = [], Fxt = [], use = [], cap = [], slid = [], hyd = [], ltr = [], fzSide = [], mz = [];
  for (let i = 0; i < nA; i++) {
    const a = AX[i];
    ltr.push(Fz[i] > 1 ? Math.max(-1, Math.min(1, dFraw[i] / Fz[i])) : Math.sign(dFraw[i]));
    const sides = [(Fz[i] + dF[i]) / 2, (Fz[i] - dF[i]) / 2];   // left(+y), right
    const nSide = a.tires / 2;
    let fy = 0, fxAx = 0, capAx = 0, peakAx = 0, mzAx = 0, hp = false, sliding = false;
    for (const fs of sides) {
      if (fs <= 1) continue;
      const ft = fs / nSide;
      const mu = tireFriction(ctx.surface, u[a.body], ft, a.tireRated, ctx.psi);
      if (mu.hydroplaning) hp = true;
      const C = nSide * tireCornering(ft, a.tireRated);
      let peak = nSide * mu.peak * ft, slide = nSide * mu.slide * ft;
      peakAx += peak;
      if (a.kind === 'drive') {
        // traction share of this side, limited by its own grip; the rest of the
        // friction ellipse is what is left for cornering
        const fx = Math.max(-0.95 * peak, Math.min(0.95 * peak, FxD * fs / Fz[i]));
        fxAx += fx;
        const k = lateralCapacity(peak, fx) / peak;
        peak *= k; slide *= k;
      }
      if (Math.abs(Math.tan(alpha[i])) >= 3 * peak / C) sliding = true;
      const f = fialaWithSlide(alpha[i], C, peak, slide);
      fy += f; capAx += peak;
      if (a.kind === 'steer') {
        const tp = pneumaticTrail(alpha[i], C, peak, contactHalfLength(ft, a.tireRated));
        mzAx += (tp + CASTER_TRAIL) * f;
      }
    }
    // grip used: combined (traction + cornering) force over full friction; a tire past
    // its peak slip angle is sliding and counts as fully used
    Fy.push(fy); Fxt.push(fxAx); cap.push(capAx); slid.push(sliding);
    use.push(sliding || !(peakAx > 0) ? 1 : Math.min(1, Math.hypot(fy, fxAx) / peakAx));
    fzSide.push(sides); mz.push(mzAx); hyd.push(hp);
  }

  // ---- body-frame forces and yaw moments
  const cd = Math.cos(delta), sd = Math.sin(delta);
  const Fx = aero.map((a) => a.Fx), Fyb = aero.map((a) => a.Fy), Mz = aero.map((a) => a.Mz);
  for (let i = 0; i < nA; i++) {
    const a = AX[i], b = a.body, f = Fy[i];
    const rr = -ROLLING_RES * Fz[i] * Math.sign(u[b]);
    if (a.kind === 'steer') { Fx[b] += -f * sd + rr; Fyb[b] += f * cd; Mz[b] += a.x * f * cd; }
    else { Fx[b] += rr + Fxt[i]; Fyb[b] += f; Mz[b] += a.x * f; }
  }
  const Fw = Fx.map((fx, b) => rot(cs[b], sn[b], fx, Fyb[b]));
  // sideways share of gravity on a sloped road (world vector per body, m/s²)
  const gW = ctx.gLat;
  const gLatB = U.map((_, b) => (gW ? -sn[b] * gW[b].x + cs[b] * gW[b].y : 0));
  if (gW) for (let b = 0; b < N; b++) { Fw[b].x += pre.m[b] * gW[b].x; Fw[b].y += pre.m[b] * gW[b].y; }

  // ---- coupling constraints
  const m = pre.m, I = pre.I;
  const nc = CP.length;
  const hL = CP.map((c) => rot(cs[c.lead], sn[c.lead], c.xLead, 0));
  const hF = CP.map((c) => rot(cs[c.follow], sn[c.follow], c.xFollow, 0));
  const kb = BAUMGARTE_W;
  // separation of each coupling's two points (world) and its rate
  const sep = CP.map((c, j) => {
    const a = c.lead, f = c.follow;
    return {
      px: s[L.pos + 3 * a] + hL[j].x - s[L.pos + 3 * f] - hF[j].x,
      py: s[L.pos + 3 * a + 1] + hL[j].y - s[L.pos + 3 * f + 1] - hF[j].y,
      vx: s[L.vel + 3 * a] - r[a] * hL[j].y - s[L.vel + 3 * f] + r[f] * hF[j].y,
      vy: s[L.vel + 3 * a + 1] + r[a] * hL[j].x - s[L.vel + 3 * f + 1] - r[f] * hF[j].x,
    };
  });
  // force on the lead body at each coupling (world); the follow body gets the opposite
  const cf = CP.map(() => ({ x: 0, y: 0 }));
  // pintle hooks: spring with free play, in the lead (hook) body's axes
  const pinDefl = CP.map(() => null);
  for (let j = 0; j < nc; j++) {
    if (CP[j].kind !== 'pintle') continue;
    const a = CP[j].lead, e = sep[j], c = cs[a], sa = sn[a];
    const dl = c * e.px + sa * e.py, dt = -sa * e.px + c * e.py;
    const vl = c * e.vx + sa * e.vy, vt = -sa * e.vx + c * e.vy;
    const fl = -PINTLE.K * deadBand(dl, PINTLE.gapLong) - PINTLE.C * vl;
    const ft = -PINTLE.K * deadBand(dt, PINTLE.gapLat) - PINTLE.C * vt;
    cf[j] = rot(c, sa, fl, ft);
    pinDefl[j] = { long: dl, lat: dt };
    const f = CP[j].follow;
    Fw[a].x += cf[j].x; Fw[a].y += cf[j].y; Mz[a] += hL[j].x * cf[j].y - hL[j].y * cf[j].x;
    Fw[f].x -= cf[j].x; Fw[f].y -= cf[j].y; Mz[f] -= hF[j].x * cf[j].y - hF[j].y * cf[j].x;
  }
  const free = Fw.map((F, b) => ({ x: F.x / m[b], y: F.y / m[b], al: Mz[b] / I[b] }));
  const pointAcc = (b, h) => ({ x: free[b].x - free[b].al * h.y - r[b] * r[b] * h.x,
    y: free[b].y + free[b].al * h.x - r[b] * r[b] * h.y });
  // rigid couplings (fifth wheels): Lagrange multipliers
  const RG = pre.rigid, n2 = 2 * RG.length;
  const Amat = pre.Amat;
  for (let i = 0; i < n2; i++) Amat[i].fill(0);
  let posErrMax = 0;
  // 2×2 block coupling two points p, q on the same body b: I/m + perp(p) perp(q)ᵀ / I_b
  const block = (row, col, b, p, q, w) => {
    const im = 1 / m[b], iI = 1 / I[b];
    Amat[row][col] += w * (im + p.y * q.y * iI);
    Amat[row][col + 1] -= w * p.y * q.x * iI;
    Amat[row + 1][col] -= w * p.x * q.y * iI;
    Amat[row + 1][col + 1] += w * (im + p.x * q.x * iI);
  };
  // the coupling's point on body b, and its sign (+ lead, − follow), or null
  const ends = (j, b) => (CP[j].lead === b ? [hL[j], 1] : CP[j].follow === b ? [hF[j], -1] : null);
  RG.forEach((j, row) => {
    const c = CP[j], a = c.lead, f = c.follow, e = sep[j];
    const pa = pointAcc(a, hL[j]), pf = pointAcc(f, hF[j]);
    posErrMax = Math.max(posErrMax, Math.hypot(e.px, e.py));
    Amat[2 * row][n2] = -(pa.x - pf.x) - 2 * kb * e.vx - kb * kb * e.px;
    Amat[2 * row + 1][n2] = -(pa.y - pf.y) - 2 * kb * e.vy - kb * kb * e.py;
    RG.forEach((k, col) => {
      for (const b of [a, f]) {
        const p = ends(j, b), q = ends(k, b);
        if (p && q) block(2 * row, 2 * col, b, p[0], q[0], p[1] * q[1]);
      }
    });
  });
  const lam = n2 ? solveInPlace(Amat, n2) : [];
  RG.forEach((j, row) => { cf[j] = { x: lam[2 * row], y: lam[2 * row + 1] }; });

  // constraint force and moment on each body; lateral (body-frame) force at each coupling
  const Fc = U.map(() => ({ x: 0, y: 0, mz: 0 }));
  const latAt = CP.map(() => [0, 0]);   // [on lead, on follow] body-frame lateral
  for (let j = 0; j < nc; j++) {
    for (let side = 0; side < 2; side++) {
      const b = side ? CP[j].follow : CP[j].lead, h = side ? hF[j] : hL[j], sg = side ? -1 : 1;
      const fx = sg * cf[j].x, fy = sg * cf[j].y;
      if (CP[j].kind !== 'pintle') { Fc[b].x += fx; Fc[b].y += fy; Fc[b].mz += h.x * fy - h.y * fx; }
      latAt[j][side] = -sn[b] * fx + cs[b] * fy;
    }
  }
  const acc = Fw.map((F, b) => ({ x: (F.x + Fc[b].x) / m[b], y: (F.y + Fc[b].y) / m[b], al: (Mz[b] + Fc[b].mz) / I[b] }));
  const ayb = acc.map((a, b) => -sn[b] * a.x + cs[b] * a.y);
  // what the suspension feels: acceleration less the sideways share of gravity
  const ayE = ayb.map((a, b) => a - gLatB[b]);

  // ---- axle roll: suspension moment from the body, tire pair moment, roll-centre jacking
  const lifted = [], gap = [], Ms = [], thetaAcc = [];
  for (let i = 0; i < nA; i++) {
    const a = AX[i], b = a.body, mu = a.unsprung;
    const rel = phi[b] - theta[i];
    const bump = Math.abs(rel) > BUMP_STOP ? BUMP_GAIN * a.suspRoll * (rel - Math.sign(rel) * BUMP_STOP) : 0;
    Ms.push(a.suspRoll * rel + bump + pre.Cs[i] * (phid[b] - thetad[i]));
    const isLifted = Math.abs(dFraw[i]) >= Fz[i];
    lifted.push(isLifted);
    const thLift = Fz[i] * a.track / (2 * a.tireRoll);
    gap.push(isLifted ? Math.max(0, a.track * (Math.abs(theta[i]) - thLift)) : 0);
    const sth = Math.sin(theta[i]);
    const M = -dF[i] * a.track / 2 + (mu * ayE[b] - Fy[i]) * a.rollCentre
      - mu * ayE[b] * UNSPRUNG_H + mu * G * UNSPRUNG_H * sth
      + Math.max(0, Fz[i] - mu * G) * a.rollCentre * sth + Ms[i];
    thetaAcc.push(M / pre.Iu[i]);
  }

  // ---- roll equations
  const Mroll = U.map((_, b) => pre.ms[b] * G * pre.hp[b] * Math.sin(phi[b]) - pre.ms[b] * ayE[b] * pre.hp[b]
    + (bodies[b] ? aero[b].Fy * (bodies[b].cpHeight * aero[b].armFactor - pre.hr[b]) : 0));
  for (let i = 0; i < nA; i++) {
    const a = AX[i], b = a.body;
    Mroll[b] += -Ms[i] + (Fy[i] - a.unsprung * ayE[b]) * (a.rollCentre - pre.hr[b]);
  }
  const fwInfo = CP.map((c, j) => {
    Mroll[c.lead] += latAt[j][0] * (c.height - pre.hr[c.lead]);
    Mroll[c.follow] += latAt[j][1] * (c.height - pre.hr[c.follow]);
    if (!c.roll) return null;
    const kp = c.staticLoad - aero[c.follow].lift * pre.kpShare[c.follow];
    const fwM = fifthWheelMoment(veh.fifthWheel, phi[c.lead] - phi[c.follow], phid[c.lead] - phid[c.follow], kp, pre.fwDamp[j]);
    Mroll[c.lead] -= fwM.M;
    Mroll[c.follow] += fwM.M;
    return fwM;
  });
  for (let b = 0; b < N; b++) if (pre.rollOf[b] !== b) { Mroll[pre.rollOf[b]] += Mroll[b]; Mroll[b] = 0; }
  const phiAcc = Mroll.map((M, b) => (pre.rollOf[b] === b ? M / pre.IxRoll[b] : 0));

  // ---- tire relaxation: dα/dt = (|u|/σ)(α_kin − α)
  const alphaDot = AX.map((a, i) => (Math.max(Math.abs(u[a.body]), 1) / RELAX_LEN) * (alphaKin[i] - alpha[i]));

  // ---- steering torque felt by the driver
  const kingpinTorque = mz.reduce((s2, x) => s2 + x, 0);   // aligning torque about the kingpins
  const manual = kingpinTorque / (STEER_RATIO * STEER_EFFICIENCY);
  const driverTorque = manual / (1 + POWER_ASSIST);

  const ds = new Array(L.size);
  for (let b = 0; b < N; b++) {
    ds[L.pos + 3 * b] = s[L.vel + 3 * b]; ds[L.pos + 3 * b + 1] = s[L.vel + 3 * b + 1]; ds[L.pos + 3 * b + 2] = r[b];
    ds[L.vel + 3 * b] = acc[b].x; ds[L.vel + 3 * b + 1] = acc[b].y; ds[L.vel + 3 * b + 2] = acc[b].al;
    ds[L.roll + 2 * b] = pre.rollOf[b] === b ? phid[b] : 0; ds[L.roll + 2 * b + 1] = phiAcc[b];
  }
  for (let i = 0; i < nA; i++) {
    ds[L.alpha + i] = alphaDot[i]; ds[L.theta + i] = thetad[i]; ds[L.thetad + i] = thetaAcc[i];
  }

  if (ctx.dsOnly) return { ds };

  // ---- how far each body's CG has moved toward the downwind tire edge (1 = over the edge)
  const tipRatio = U.map((_, b) => {
    const ax = pre.axesOf[b];
    if (!ax.length) return 0;
    const th = ax.reduce((acc2, i) => acc2 + theta[i], 0) / ax.length;
    const half = Math.max(...ax.map((i) => AX[i].track)) / 2 + DUAL_EDGE;
    // on a sloped road gravity's line moves toward the low side by h·g_lat/g
    return (pre.hr[b] * Math.sin(th) + pre.hp[b] * Math.sin(phi[b]) + U[b].sprungCgHeight * gLatB[b] / G) / half;
  });

  const trailerAx = AX.map((a, i) => (a.kind === 'trailer' || a.kind === 'dolly' ? i : -1)).filter((i) => i >= 0);
  const maxBy = (idx, arr) => idx.reduce((best, i) => (Math.abs(arr[i]) > Math.abs(best) ? arr[i] : best), 0);
  const lead = U.findIndex((x) => x.kind === 'trailer');
  const sideForce = aero.map((a) => a.Fy);
  const aux = {
    u, v, ayb, u1: u[0], v1: v[0], u2: u[lead], ay1b: ayb[0], ay2b: ayb[lead],
    Fz, Fy, FxTire: Fxt, xcp: aero.map((a) => a.xcp), use, sliding: slid, cap, ltr,
    lifted, gap, theta, tipRatio, alpha, alphaKin, phi,
    hydroplaning: hyd.some(Boolean), kingpinTorque, driverTorque, rimForce: driverTorque / RIM_RADIUS,
    sideForce, sideForce1: sideForce[0], sideForce2: sideForce[lead],
    sideForceTotal: sideForce.reduce((s2, x) => s2 + x, 0),
    beta: ra.map((x) => x.beta), beta2: ra[lead].beta, apparent2: ra[lead].speed, q2: aero[lead].q,
    lift: aero.reduce((s2, a) => s2 + a.lift, 0),
    couplingForce: cf, hitchForce: cf[0], pintle: pinDefl, gLat: gLatB,
    fifthWheel: fwInfo, Mfw: fwInfo[0].M, fwCap: fwInfo[0].cap, jaws: fwInfo.some((f) => f && f.jaws),
    hitchErr: posErrMax,
    // summary fields
    useSteer: use[0], useDrive: Math.max(...pre.driveIdx.map((i) => use[i])),
    useTrailer: Math.max(...trailerAx.map((i) => use[i])),
    ltrSteer: ltr[0], ltrDrive: maxBy(pre.driveIdx, ltr), ltrTrailer: maxBy(trailerAx, ltr),
    fzSteer: Fz[0], fzDrive: pre.driveIdx.reduce((s2, i) => s2 + Fz[i], 0), fzTrailer: trailerAx.reduce((s2, i) => s2 + Fz[i], 0),
  };
  return { ds, aux };
}

// Gaussian elimination with partial pivoting on an augmented n×(n+1) matrix.
function solveInPlace(M, n) {
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let rr = c + 1; rr < n; rr++) if (Math.abs(M[rr][c]) > Math.abs(M[p][c])) p = rr;
    if (p !== c) { const t = M[c]; M[c] = M[p]; M[p] = t; }
    const d = M[c][c];
    for (let rr = c + 1; rr < n; rr++) {
      const f = M[rr][c] / d;
      if (f === 0) continue;
      for (let k = c; k <= n; k++) M[rr][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let rr = n - 1; rr >= 0; rr--) {
    let acc2 = M[rr][n];
    for (let k = rr + 1; k < n; k++) acc2 -= M[rr][k] * x[k];
    x[rr] = acc2 / M[rr][rr];
  }
  return x;
}

function scaleAero(f, k) {
  return { ...f, Fx: f.Fx * k, Fy: f.Fy * k, Mz: f.Mz * k, lift: f.lift * k, q: f.q * k };
}
