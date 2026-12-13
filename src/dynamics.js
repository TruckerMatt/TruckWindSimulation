// Tractor-semitrailer dynamics.
//
// Planar motion: tractor and trailer are rigid bodies (x, y, yaw each) joined at the fifth
// wheel by a 2-D constraint, solved each evaluation with a Lagrange multiplier λ (the hitch
// force) plus Baumgarte stabilisation, so large articulation (jackknife) needs no small-angle
// assumption:
//     M q̈ = F(q, q̇) + Jᵀλ,    J q̈ = −J̇ q̇ − 2ω_b J q̇ − ω_b² C(q)
// Roll: tractor and trailer sprung masses each roll about their own roll axis, coupled by the
// fifth wheel's roll stiffness (limited by kingpin load × plate half-width):
//     I_x φ̈ = m_s g h′ sin φ − m_s a_y h′ + F_aero (h_cp − h_r) + F_hitch (h_fw − h_r)
//              − Σ_axles (K_i φ + C_i φ̇) ∓ M_fw
// Each of the five axles carries a lateral load transfer
//     ΔM_i = K_i φ + C_i φ̇ + (m_u a_y − F_y,i) h_rc,i − m_u a_y h_u ,   LTR_i = 2ΔM_i / (F_z,i T_i)
// When |LTR_i| reaches 1 the inner wheels lift: the axle cannot supply more restoring moment,
// so the excess is removed from the suspension moment and roll can diverge (rollover).
// Tires: per side of each axle, brush model with peak/slide friction from environment.js,
// load-dependent cornering stiffness, friction ellipse on drive axles, and first-order
// relaxation of slip angle (relaxation length σ).
import { G, RHO_AIR } from './units.js';
import { fialaWithSlide, lateralCapacity, pneumaticTrail, contactHalfLength } from './tire.js';
import { apparentWind, aeroForces } from './aero.js';
import { tireFriction } from './environment.js';

export const IDX = { x1: 0, y1: 1, psi1: 2, x2: 3, y2: 4, psi2: 5,
  vx1: 6, vy1: 7, r1: 8, vx2: 9, vy2: 10, r2: 11, phi1: 12, phi1d: 13, phi2: 14, phi2d: 15, alpha0: 16 };
export const NSTATE = 21;

const BAUMGARTE_W = 20;      // rad/s
const ROLLING_RES = 0.006;   // low-rolling-resistance truck tires, ~0.005–0.007
export const RELAX_LEN = 0.75;      // m, truck tire relaxation length (UMTRI ~0.6–1.0), estimate
export const STEER_RATIO = 22;      // hand-wheel : road-wheel, typical Class 8 (gear ~20:1 + linkage)
export const CASTER_TRAIL = 0.035;  // m, ≈4° caster × 0.5 m rolling radius, estimate
export const STEER_EFFICIENCY = 0.85;
export const POWER_ASSIST = 6;      // driver supplies 1/(1+6) of the manual torque, estimate
export const RIM_RADIUS = 0.254;    // m, 20 in wheel

// Cornering stiffness of one truck tire (N/rad), load dependent:
// C_α = F_z (11.5 − 4 F_z/F_rated)  → ≈0.13 /deg at rated load, ≈0.17 /deg at half load.
export const tireCornering = (Fz, rated) => Math.max(0, Fz) * Math.max(2, 11.5 - 4 * Math.max(0, Fz) / rated);

const rot = (c, s, x, y) => ({ x: c * x - s * y, y: s * x + c * y });

export function aeroBodies(veh) {
  const tr = veh.tractor, tl = veh.trailer;
  return {
    tractor: { sideArea: tr.sideArea, frontalArea: tr.frontalArea * 0.65, csFactor: 1,
      planArea: tr.length * tr.width, length: tr.length, frontX: tr.steer + 1.0 },
    trailer: { sideArea: tl.sideArea, frontalArea: tl.frontalArea * 0.35, csFactor: tl.csFactor,
      planArea: tl.length * tl.width, length: tl.length, frontX: tl.hitch + tl.kingpinFromFront },
  };
}

// Precompute per-vehicle constants used every evaluation.
export function prepare(veh) {
  const T = veh.tractor, R = veh.trailer, A = veh.axles;
  const steerLoad = A[0].Fz0, driveLoad = A[1].Fz0 + A[2].Fz0;
  const hr1 = (A[0].rollCentre * steerLoad + A[1].rollCentre * driveLoad) / (steerLoad + driveLoad);
  const hr2 = A[3].rollCentre;
  const hp1 = T.sprungCgHeight - hr1, hp2 = R.sprungCgHeight - hr2;
  return {
    hr: [hr1, hr2], hp: [hp1, hp2],
    Ix: [T.rollInertiaCg + T.sprungMass * hp1 * hp1, R.rollInertiaCg + R.sprungMass * hp2 * hp2],
    ms: [T.sprungMass, R.sprungMass], m: [T.mass, R.mass],
    tandemShare: R.hitch / R.wheelbase,
  };
}

// ctx: { veh, pre, bodies, surface, psi, rho, hf:{tractor,trailer}, wind:{x,y}, delta, Fdrive }
export function evaluate(s, ctx) {
  const { veh, pre, bodies } = ctx;
  const T = veh.tractor, R = veh.trailer, AX = veh.axles;
  const rho = ctx.rho ?? RHO_AIR;
  const c1 = Math.cos(s[2]), s1 = Math.sin(s[2]);
  const c2 = Math.cos(s[5]), s2 = Math.sin(s[5]);
  const u = [c1 * s[6] + s1 * s[7], c2 * s[9] + s2 * s[10]];
  const v = [-s1 * s[6] + c1 * s[7], -s2 * s[9] + c2 * s[10]];
  const r = [s[8], s[11]];
  const phi = [s[12], s[14]], phid = [s[13], s[15]];

  // ---- aerodynamics (density from altitude/temperature)
  const rhoScale = rho / RHO_AIR;
  const w1 = { x: ctx.wind.x * ctx.hf.tractor, y: ctx.wind.y * ctx.hf.tractor };
  const w2 = { x: ctx.wind.x * ctx.hf.trailer, y: ctx.wind.y * ctx.hf.trailer };
  const ra1 = apparentWind({ x: s[6], y: s[7] }, s[2], w1);
  const ra2 = apparentWind({ x: s[9], y: s[10] }, s[5], w2);
  const A1 = scaleAero(aeroForces(bodies.tractor, ra1), rhoScale);
  const A2 = scaleAero(aeroForces(bodies.trailer, ra2), rhoScale);

  // ---- vertical axle loads: static minus aero lift (lift split by static lever arms)
  const kingpinLift = A2.lift * (1 - pre.tandemShare);
  const fwShare = T.fifthWheelAhead / T.wheelbase;
  const liftS = A1.lift * T.drive / T.wheelbase + kingpinLift * fwShare;
  const liftD = A1.lift * T.steer / T.wheelbase + kingpinLift * (1 - fwShare);
  const liftT = A2.lift * pre.tandemShare;
  const Fz = [AX[0].Fz0 - liftS, AX[1].Fz0 - liftD / 2, AX[2].Fz0 - liftD / 2,
    AX[3].Fz0 - liftT / 2, AX[4].Fz0 - liftT / 2].map((f) => Math.max(0, f));
  const kingpinLoad = Math.max(0, veh.staticLoads.kingpin - kingpinLift);

  // ---- kinematic slip angles → relaxed (lagged) slip angles are states 16..20
  const delta = ctx.delta;
  const alphaKin = AX.map((a, i) => {
    const b = a.body;
    const uu = Math.max(Math.abs(u[b]), 1) * Math.sign(u[b] || 1);
    return (i === 0 ? delta : 0) - Math.atan2(v[b] + r[b] * a.x, uu);
  });
  const alpha = AX.map((_, i) => s[16 + i]);

  // ---- drive force split over the two drive axles (traction-limited)
  const FxD = ctx.Fdrive / 2;

  // ---- lateral accelerations from the previous pass are needed for load transfer; we
  //      iterate tire forces twice: first with suspension-only transfer, then full.
  const suspM = AX.map((a) => a.K * phi[a.body] + a.C * phid[a.body]);
  let dM = suspM.slice();
  let tires = tireForces(dM);
  // second pass with full transfer (roll-centre lateral force term), unsprung inertia
  // approximated by the axle's share of the body's lateral acceleration from pass 1
  dM = AX.map((a, i) => suspM[i] - tires.Fy[i] * a.rollCentre);
  tires = tireForces(dM);

  function tireForces(moments) {
    const Fy = [], Fxt = [], use = [], cap = [], slid = [], hyd = [], ltr = [], fzSide = [], mz = [];
    for (let i = 0; i < 5; i++) {
      const a = AX[i];
      const mcap = Fz[i] * a.track / 2;
      const l = mcap > 1 ? moments[i] / mcap : Math.sign(moments[i]) * 9;
      ltr.push(l);
      const lc = Math.max(-1, Math.min(1, l));
      const sides = [Fz[i] / 2 * (1 + lc), Fz[i] / 2 * (1 - lc)];   // left(+y), right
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
        if (i === 0) {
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
    return { Fy, Fx: Fxt, use, cap, sliding: slid, ltr, fzSide, mz, hyd };
  }

  // ---- body-frame forces and yaw moments
  const cd = Math.cos(delta), sd = Math.sin(delta);
  const Fx = [A1.Fx, A2.Fx], Fyb = [A1.Fy, A2.Fy], Mz = [A1.Mz, A2.Mz];
  for (let i = 0; i < 5; i++) {
    const a = AX[i], b = a.body, f = tires.Fy[i];
    const rr = -ROLLING_RES * Fz[i] * Math.sign(u[b]);
    if (i === 0) { Fx[b] += -f * sd + rr; Fyb[b] += f * cd; Mz[b] += a.x * f * cd; }
    else {
      Fx[b] += rr + tires.Fx[i]; Fyb[b] += f; Mz[b] += a.x * f;
    }
  }
  const F1 = rot(c1, s1, Fx[0], Fyb[0]), F2 = rot(c2, s2, Fx[1], Fyb[1]);

  // ---- hitch constraint
  const h1 = rot(c1, s1, -T.hitch, 0), h2 = rot(c2, s2, R.hitch, 0);
  const m1 = T.mass, m2 = R.mass, I1 = T.yawInertia, I2 = R.yawInertia;
  const p1 = { x: -h1.y, y: h1.x }, p2 = { x: -h2.y, y: h2.x };
  const b1 = { x: F1.x / m1 + (Mz[0] / I1) * p1.x - r[0] * r[0] * h1.x,
    y: F1.y / m1 + (Mz[0] / I1) * p1.y - r[0] * r[0] * h1.y };
  const b2 = { x: F2.x / m2 + (Mz[1] / I2) * p2.x - r[1] * r[1] * h2.x,
    y: F2.y / m2 + (Mz[1] / I2) * p2.y - r[1] * r[1] * h2.y };
  const pos = { x: s[0] + h1.x - s[3] - h2.x, y: s[1] + h1.y - s[4] - h2.y };
  const vel = { x: s[6] + r[0] * p1.x - s[9] - r[1] * p2.x, y: s[7] + r[0] * p1.y - s[10] - r[1] * p2.y };
  const kb = BAUMGARTE_W;
  const rhs = { x: -(b1.x - b2.x) - 2 * kb * vel.x - kb * kb * pos.x,
    y: -(b1.y - b2.y) - 2 * kb * vel.y - kb * kb * pos.y };
  const im = 1 / m1 + 1 / m2;
  const a11 = im + p1.x * p1.x / I1 + p2.x * p2.x / I2;
  const a12 = p1.x * p1.y / I1 + p2.x * p2.y / I2;
  const a22 = im + p1.y * p1.y / I1 + p2.y * p2.y / I2;
  const det = a11 * a22 - a12 * a12;
  const lx = (a22 * rhs.x - a12 * rhs.y) / det;
  const ly = (a11 * rhs.y - a12 * rhs.x) / det;
  const cross1 = h1.x * ly - h1.y * lx, cross2 = h2.x * ly - h2.y * lx;

  const ax1 = (F1.x + lx) / m1, ay1 = (F1.y + ly) / m1, al1 = (Mz[0] + cross1) / I1;
  const ax2 = (F2.x - lx) / m2, ay2 = (F2.y - ly) / m2, al2 = (Mz[1] - cross2) / I2;
  const ayb = [-s1 * ax1 + c1 * ay1, -s2 * ax2 + c2 * ay2];
  const hitchY = [-s1 * lx + c1 * ly, -(-s2 * lx + c2 * ly)];   // lateral hitch force on each body

  // ---- per-axle load transfer with unsprung inertia; lift saturation
  const ltr = [], lifted = [], suspEff = [];
  for (let i = 0; i < 5; i++) {
    const a = AX[i], b = a.body;
    const mu = a.unsprung;
    const M = suspM[i] + (mu * ayb[b] - tires.Fy[i]) * a.rollCentre - mu * ayb[b] * 0.52;
    const mcap = Fz[i] * a.track / 2;
    ltr.push(mcap > 1 ? M / mcap : Math.sign(M) * 9);
    const excess = Math.abs(M) - mcap;
    lifted.push(excess > 0);
    suspEff.push(excess > 0 ? suspM[i] - Math.sign(M) * excess : suspM[i]);
  }

  // ---- roll equations
  const fwH = veh.fifthWheel.height;
  const fwCap = kingpinLoad * veh.fifthWheel.plateHalfWidth;
  const Mfw = Math.max(-fwCap, Math.min(fwCap, veh.fifthWheel.rollStiffness * (phi[0] - phi[1])));
  const aero = [A1, A2], cp = [T.cpHeight, R.cpHeight];
  const phiAcc = [0, 1].map((b) => {
    let M = pre.ms[b] * G * pre.hp[b] * Math.sin(phi[b]) - pre.ms[b] * ayb[b] * pre.hp[b]
      + aero[b].Fy * (cp[b] - pre.hr[b]) + hitchY[b] * (fwH - pre.hr[b]);
    for (let i = 0; i < 5; i++) if (AX[i].body === b) M -= suspEff[i];
    M += b === 0 ? -Mfw : Mfw;
    return M / pre.Ix[b];
  });

  // ---- tire relaxation: dα/dt = (|u|/σ)(α_kin − α)
  const alphaDot = AX.map((a, i) => (Math.max(Math.abs(u[a.body]), 1) / RELAX_LEN) * (alphaKin[i] - alpha[i]));

  // ---- steering torque felt by the driver
  const kingpinTorque = tires.mz[0];                       // aligning torque about the kingpins
  const manual = kingpinTorque / (STEER_RATIO * STEER_EFFICIENCY);
  const driverTorque = manual / (1 + POWER_ASSIST);

  const ds = [s[6], s[7], r[0], s[9], s[10], r[1], ax1, ay1, al1, ax2, ay2, al2,
    phid[0], phiAcc[0], phid[1], phiAcc[1], ...alphaDot];
  const aux = {
    u1: u[0], v1: v[0], u2: u[1], ay1b: ayb[0], ay2b: ayb[1],
    Fz, Fy: tires.Fy, FxTire: tires.Fx, xcp: [A1.xcp, A2.xcp], use: tires.use, sliding: tires.sliding, cap: tires.cap, ltr, lifted, alpha, alphaKin,
    hydroplaning: tires.hyd.some(Boolean), kingpinTorque, driverTorque, rimForce: driverTorque / RIM_RADIUS,
    sideForce1: A1.Fy, sideForce2: A2.Fy, beta2: ra2.beta, apparent2: ra2.speed, q2: A2.q,
    lift: A1.lift + A2.lift, hitchForce: { x: lx, y: ly }, Mfw, fwCap,
    hitchPos: pos,
    // legacy summary fields
    useSteer: tires.use[0], useDrive: Math.max(tires.use[1], tires.use[2]),
    useTrailer: Math.max(tires.use[3], tires.use[4]),
    ltrSteer: ltr[0], ltrDrive: maxAbs(ltr[1], ltr[2]), ltrTrailer: maxAbs(ltr[3], ltr[4]),
    fzSteer: Fz[0], fzDrive: Fz[1] + Fz[2], fzTrailer: Fz[3] + Fz[4],
  };
  return { ds, aux };
}

const maxAbs = (a, b) => (Math.abs(a) >= Math.abs(b) ? a : b);
function scaleAero(f, k) {
  return { ...f, Fx: f.Fx * k, Fy: f.Fy * k, Mz: f.Mz * k, lift: f.lift * k, q: f.q * k };
}
