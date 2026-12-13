// Planar two-body tractor-semitrailer dynamics with a trailer roll degree of freedom.
// Bodies are joined at the fifth wheel by a 2-D constraint solved with a Lagrange
// multiplier each evaluation (plus Baumgarte stabilisation), so large articulation
// angles (jackknife, trailer swing) are handled without small-angle assumptions.
import { G } from './units.js';
import { fialaLateral, lateralCapacity } from './tire.js';
import { apparentWind, aeroForces } from './aero.js';

export const IDX = { x1: 0, y1: 1, psi1: 2, x2: 3, y2: 4, psi2: 5,
  vx1: 6, vy1: 7, r1: 8, vx2: 9, vy2: 10, r2: 11, phi: 12, phiDot: 13 };
export const NSTATE = 14;

const BAUMGARTE_W = 20;     // rad/s
const ROLLING_RES = 0.006;
const TIRES = { steer: 2, drive: 8, trailer: 8 };

// Load-sensitive cornering stiffness per axle group (N/rad).
// ~1.8 kN/deg per tire at 15 kN, falling off at heavy load.
export function corneringStiffness(Fz, nTires) {
  const per = Math.max(500, Fz / nTires);
  return nTires * per * Math.max(3, 8.5 - 3.0 * per / 30000);
}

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

// ctx: { veh, bodies, mu, windAt(height) -> {x,y}, hf: {tractor, trailer}, wind: {x,y} at 10 m,
//        delta, Fdrive }
export function evaluate(s, ctx) {
  const { veh, bodies, mu } = ctx;
  const T = veh.tractor, R = veh.trailer, SL = veh.staticLoads;
  const c1 = Math.cos(s[2]), s1 = Math.sin(s[2]);
  const c2 = Math.cos(s[5]), s2 = Math.sin(s[5]);

  // body-frame velocities
  const u1 = c1 * s[6] + s1 * s[7], v1 = -s1 * s[6] + c1 * s[7], r1 = s[8];
  const u2 = c2 * s[9] + s2 * s[10], v2 = -s2 * s[9] + c2 * s[10], r2 = s[11];

  // --- aerodynamics
  const w1 = { x: ctx.wind.x * ctx.hf.tractor, y: ctx.wind.y * ctx.hf.tractor };
  const w2 = { x: ctx.wind.x * ctx.hf.trailer, y: ctx.wind.y * ctx.hf.trailer };
  const ra1 = apparentWind({ x: s[6], y: s[7] }, s[2], w1);
  const ra2 = apparentWind({ x: s[9], y: s[10] }, s[5], w2);
  const A1 = aeroForces(bodies.tractor, ra1);
  const A2 = aeroForces(bodies.trailer, ra2);

  // --- vertical loads (static minus aero lift, split by CG position)
  const tandemShare = R.hitch / R.wheelbase;
  const kingpinLift = A2.lift * (1 - tandemShare);
  const fzSteer = Math.max(0, SL.steer - A1.lift * T.drive / T.wheelbase
    - kingpinLift * 0.3 / T.wheelbase);
  const fzDrive = Math.max(0, SL.drive - A1.lift * T.steer / T.wheelbase
    - kingpinLift * (1 - 0.3 / T.wheelbase));
  const fzTrailer = Math.max(0, SL.trailer - A2.lift * tandemShare);

  // --- tires
  const uS1 = Math.max(Math.abs(u1), 1) * Math.sign(u1 || 1);
  const uS2 = Math.max(Math.abs(u2), 1) * Math.sign(u2 || 1);
  const delta = ctx.delta;
  const aSteer = delta - Math.atan2(v1 + r1 * T.steer, uS1);
  const aDrive = -Math.atan2(v1 - r1 * T.drive, uS1);
  const aTrail = -Math.atan2(v2 - r2 * R.axle, uS2);

  const capSteer = mu * fzSteer;
  const fxDrive = Math.max(-0.9 * mu * fzDrive, Math.min(0.9 * mu * fzDrive, ctx.Fdrive));
  const capDrive = lateralCapacity(mu * fzDrive, fxDrive);
  const capTrail = mu * fzTrailer;
  const FySteer = fialaLateral(aSteer, corneringStiffness(fzSteer, TIRES.steer), capSteer);
  const FyDrive = fialaLateral(aDrive, corneringStiffness(fzDrive, TIRES.drive), capDrive);
  const FyTrail = fialaLateral(aTrail, corneringStiffness(fzTrailer, TIRES.trailer), capTrail);

  const rr1 = -ROLLING_RES * (fzSteer + fzDrive) * Math.sign(u1);
  const rr2 = -ROLLING_RES * fzTrailer * Math.sign(u2);

  // body-frame external forces and yaw moments
  const cd = Math.cos(delta), sd = Math.sin(delta);
  const fx1 = A1.Fx + rr1 + fxDrive - FySteer * sd;
  const fy1 = A1.Fy + FySteer * cd + FyDrive;
  const m1z = A1.Mz + T.steer * FySteer * cd - T.drive * FyDrive;
  const fx2 = A2.Fx + rr2;
  const fy2 = A2.Fy + FyTrail;
  const m2z = A2.Mz - R.axle * FyTrail;

  const F1 = rot(c1, s1, fx1, fy1), F2 = rot(c2, s2, fx2, fy2);

  // --- hitch constraint
  const h1 = rot(c1, s1, -T.hitch, 0), h2 = rot(c2, s2, R.hitch, 0);
  const m1 = T.mass, m2 = R.mass, I1 = T.yawInertia, I2 = R.yawInertia;
  const p1 = { x: -h1.y, y: h1.x }, p2 = { x: -h2.y, y: h2.x };      // perp vectors
  const b1 = { x: F1.x / m1 + (m1z / I1) * p1.x - r1 * r1 * h1.x,
    y: F1.y / m1 + (m1z / I1) * p1.y - r1 * r1 * h1.y };
  const b2 = { x: F2.x / m2 + (m2z / I2) * p2.x - r2 * r2 * h2.x,
    y: F2.y / m2 + (m2z / I2) * p2.y - r2 * r2 * h2.y };
  const pos = { x: s[0] + h1.x - s[3] - h2.x, y: s[1] + h1.y - s[4] - h2.y };
  const vel = { x: s[6] + r1 * p1.x - s[9] - r2 * p2.x, y: s[7] + r1 * p1.y - s[10] - r2 * p2.y };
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

  const ax1 = (F1.x + lx) / m1, ay1 = (F1.y + ly) / m1, al1 = (m1z + cross1) / I1;
  const ax2 = (F2.x - lx) / m2, ay2 = (F2.y - ly) / m2, al2 = (m2z - cross2) / I2;

  // --- trailer roll (sprung mass about roll axis)
  const ay2b = -s2 * ax2 + c2 * ay2;                       // lateral accel, trailer axes
  const ay1b = -s1 * ax1 + c1 * ay1;
  const hp = R.cgHeight - R.rollCenterH;
  const phi = s[12], phiDot = s[13];
  const rollMoment = A2.Fy * (R.cpHeight - R.rollCenterH) - m2 * ay2b * hp
    + m2 * G * hp * Math.sin(phi) - R.rollStiffness * phi - R.rollDamping * phiDot;
  const phiAcc = rollMoment / R.rollInertia;

  // --- load transfer ratios (positive: load moves to the left/+y wheels)
  // Trailer unit: moment carried by suspension + lateral ground reaction below roll centre.
  const Mtr = R.rollStiffness * phi + R.rollDamping * phiDot + (A2.Fy - m2 * ay2b) * R.rollCenterH;
  const aeroGround = A2.Fy * R.cpHeight;
  const xcpFromKingpin = R.hitch - A2.xcp;
  const fa = Math.min(1, Math.max(0, xcpFromKingpin / R.wheelbase));
  const Mt = fa * aeroGround + tandemShare * (Mtr - aeroGround);
  const Mk = Mtr - Mt;
  // Tractor (rigid in roll), split between steer and drive by position.
  const shareDrive1 = T.steer / T.wheelbase;
  const aCpDrive = Math.min(1, Math.max(0, (T.steer - A1.xcp) / T.wheelbase));
  const Mtr1Aero = A1.Fy * T.cpHeight, Mtr1Inert = -m1 * ay1b * T.cgHeight;
  const Md = Mk + aCpDrive * Mtr1Aero + shareDrive1 * Mtr1Inert;
  const Ms = (1 - aCpDrive) * Mtr1Aero + (1 - shareDrive1) * Mtr1Inert;
  const ltr = (M, Fz, track) => (Fz > 1 ? 2 * M / (track * Fz) : Math.sign(M) * 9);
  const ltrTrailer = ltr(Mt, fzTrailer, R.track);
  const ltrDrive = ltr(Md, fzDrive, T.trackDrive);
  const ltrSteer = ltr(Ms, fzSteer, T.trackSteer);

  const ds = [s[6], s[7], r1, s[9], s[10], r2, ax1, ay1, al1, ax2, ay2, al2, phiDot, phiAcc];
  const aux = {
    u1, v1, u2, ay2b, ay1b, fzSteer, fzDrive, fzTrailer,
    useSteer: capSteer > 0 ? Math.abs(FySteer) / capSteer : 1,
    useDrive: capDrive > 0 ? Math.abs(FyDrive) / capDrive : 1,
    useTrailer: capTrail > 0 ? Math.abs(FyTrail) / capTrail : 1,
    ltrTrailer, ltrDrive, ltrSteer,
    sideForce1: A1.Fy, sideForce2: A2.Fy, beta2: ra2.beta, apparent2: ra2.speed,
    hitchPos: pos,
  };
  return { ds, aux };
}
