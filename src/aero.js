// Aerodynamic loads on a body from the apparent (relative) wind.
// Coefficient shapes follow published high-sided lorry wind-tunnel trends
// (Baker; Coleman & Baker): side force rises steeply to ~30 deg yaw and peaks near 60 deg.
import { RHO_AIR } from './units.js';

const CS90 = 1.0;   // side-force coefficient at 90 deg, on side area
const CD0 = 0.6;    // drag coefficient at zero yaw, on frontal area
const CL90 = 0.3;   // lift coefficient at 90 deg, on plan area

export function sideForceCoef(beta) {
  let b = Math.abs(beta);
  if (b > Math.PI / 2) b = Math.PI - b;           // symmetric front/back
  return CS90 * Math.sin(b) * (1 + 0.4 * Math.sin(2 * b));
}

// Air velocity relative to the body, in body axes, and the aerodynamic yaw angle.
// beta > 0: apparent wind comes from the body's right, pushing it left (+y).
export function apparentWind(vehVel, heading, wind) {
  const rx = wind.x - vehVel.x, ry = wind.y - vehVel.y;
  const c = Math.cos(heading), s = Math.sin(heading);
  const u = c * rx + s * ry, v = -s * rx + c * ry;
  const speed = Math.hypot(u, v);
  const beta = speed > 1e-9 ? Math.atan2(v, -u) : 0;
  return { u, v, speed, beta };
}

// body: { sideArea, frontalArea, planArea, csFactor, length, frontX }
// Returns body-axis forces (N), yaw moment about CG (N m) and lift (N, upward).
export function aeroForces(body, ra) {
  const q = 0.5 * RHO_AIR * ra.speed * ra.speed;
  const b = ra.beta;
  const sb = Math.sin(Math.abs(b));
  const Fy = q * body.sideArea * (body.csFactor ?? 1) * sideForceCoef(b) * Math.sign(b);
  const Fx = -q * body.frontalArea * CD0 * (1 + 2 * sb) * Math.cos(b);
  const lift = q * (body.planArea ?? body.length * body.width) * CL90 * sb * sb;
  // Centre of pressure moves from ~0.35 length (from the leading end) at small yaw toward
  // mid-length at 90 deg. With wind from a rear quarter the leading end is the back.
  const frac = 0.35 + 0.15 * sb;
  const xcp = Math.abs(b) <= Math.PI / 2
    ? body.frontX - body.length * frac
    : body.frontX - body.length * (1 - frac);
  return { Fx, Fy, Mz: xcp * Fy, lift, q, xcp };
}
