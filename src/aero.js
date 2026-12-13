// Aerodynamic loads on a body from the apparent (relative) wind.
//
// Side force, lift and the height at which the side force overturns the body follow
// wind-tunnel measurements on a 1:8 articulated lorry, with tractor and trailer measured
// separately while coupled [Araya Reyes, Brambilla, Tomasini et al. 2026, J. Wind Eng. Ind.
// Aerodyn. 277:106578, Tables A.9 and A.10; mean coefficients, reference area 5 m²,
// reference length 2.5 m, moments about the road surface under the vehicle's centre].
// The measured curves are used for their shape (versus yaw angle) and, for the trailer,
// their size, converted to the side area of the box:
//   - trailer side force keeps rising to a plateau at 85–110°;
//   - lift peaks near 30–35° yaw, where flow separates over the roof edge;
//   - the side force acts lower at 90° (0.55 of the height) than at 20–30° (0.6).
import { RHO_AIR } from './units.js';

// yaw 0, 5, … 180 deg. |C_Fy|, C_Fz, C_Mx. (Side force set to exactly 0 at 0° and 180°: the
// measured ±0.02 there is balance offset.)
const TRAILER = {
  fy: [0, 0.962, 2.022, 3.225, 4.224, 5.086, 6.066, 7.565, 8.971, 10.377, 10.885, 11.558, 12.184,
    12.719, 13.178, 13.540, 13.993, 14.284, 14.323, 14.294, 14.112, 14.132, 14.064, 13.771, 13.315,
    12.888, 12.231, 11.240, 9.934, 8.383, 6.965, 5.807, 4.764, 3.531, 2.134, 0.898, 0],
  fz: [-0.409, -0.325, 0.143, 0.787, 1.533, 2.572, 3.443, 3.529, 2.807, 1.716, 1.612, 1.522, 1.469,
    1.388, 1.192, 1.101, 1.179, 1.064, 1.111, 0.986, 1.057, 1.367, 1.891, 2.222, 2.191, 2.249, 2.467,
    3.204, 3.521, 4.171, 3.853, 2.989, 2.111, 1.315, 0.559, 0.072, -0.112],
  mx: [0.016, 0.879, 1.979, 3.192, 4.119, 4.916, 5.807, 7.118, 8.198, 9.139, 9.550, 10.126, 10.655,
    11.110, 11.520, 11.847, 12.244, 12.542, 12.616, 12.642, 12.444, 12.421, 12.402, 12.143, 11.733,
    11.399, 10.829, 10.181, 9.177, 7.864, 6.591, 5.504, 4.546, 3.428, 2.078, 0.861, -0.015],
};
const TRACTOR = {
  fy: [0, 0.273, 0.619, 1.040, 1.522, 2.005, 2.396, 2.943, 3.382, 3.664, 3.742, 3.816, 3.808,
    3.751, 3.680, 3.656, 3.594, 3.461, 3.310, 3.185, 3.005, 2.932, 2.849, 2.672, 2.430, 2.288, 2.105,
    1.901, 1.650, 1.398, 1.172, 1.008, 0.786, 0.501, 0.346, 0.192, 0],
  fz: [0.277, 0.329, 0.402, 0.454, 0.614, 0.746, 0.837, 0.897, 0.914, 0.720, 0.674, 0.598, 0.472, 0.366,
    0.280, 0.349, 0.336, 0.330, 0.378, 0.393, 0.395, 0.182, 0.003, 0.066, 0.332, 0.338, 0.342, 0.378,
    0.378, 0.361, 0.369, 0.389, 0.398, 0.315, 0.212, 0.087, 0.174],
  mx: [0.004, 0.215, 0.435, 0.666, 0.992, 1.306, 1.531, 1.871, 2.151, 2.321, 2.375, 2.431, 2.440, 2.387,
    2.314, 2.301, 2.239, 2.099, 1.970, 1.860, 1.772, 1.744, 1.675, 1.568, 1.410, 1.311, 1.201, 1.086,
    0.946, 0.812, 0.703, 0.630, 0.503, 0.352, 0.239, 0.125, 0.015],
};
const A_REF = 5, L_REF = 2.5;
// Full-scale trailer unit in the tests: ≈13.6 m long, 4.0 m overall height, 2.55 m wide.
const EU_TRAILER_SIDE = 13.6 * 3.7;   // m², box plus running gear in side view, estimate
const EU_TRAILER_PLAN = 13.6 * 2.55;  // m²
const EU_TRACTOR_PLAN = 5.9 * 2.55;   // m²

const CS90_TRAILER = TRAILER.fy[18] * A_REF / EU_TRAILER_SIDE;   // ≈ 1.42 on side area
const CS90_TRACTOR = 1.0;   // tractor on its own side area: estimate, shielded by the trailer
const CD0 = 0.6;            // drag coefficient at zero yaw, on frontal area

function lookup(table, deg) {
  const d = Math.min(180, Math.max(0, deg)) / 5;
  const i = Math.min(35, Math.floor(d)), f = d - i;
  return table[i] + f * (table[i + 1] - table[i]);
}
const deg = (beta) => Math.abs(beta) * 180 / Math.PI;

// Side-force coefficient on the body's own side area (sign-free).
export function sideForceCoef(beta, kind = 'trailer') {
  const T = kind === 'tractor' ? TRACTOR : TRAILER;
  const cs90 = kind === 'tractor' ? CS90_TRACTOR : CS90_TRAILER;
  return cs90 * lookup(T.fy, deg(beta)) / T.fy[18];
}

// Lift coefficient on plan area.
export function liftCoef(beta, kind = 'trailer') {
  const T = kind === 'tractor' ? TRACTOR : TRAILER;
  const plan = kind === 'tractor' ? EU_TRACTOR_PLAN : EU_TRAILER_PLAN;
  return Math.max(0, lookup(T.fz, deg(beta))) * A_REF / plan;
}

// Height of the side force's line of action relative to its height at 90° yaw.
export function rollArmFactor(beta, kind = 'trailer') {
  const T = kind === 'tractor' ? TRACTOR : TRAILER;
  const d = Math.max(10, Math.min(170, deg(beta)));   // tiny forces near 0 / 180° make the ratio noisy
  const arm = lookup(T.mx, d) / lookup(T.fy, d), arm90 = T.mx[18] / T.fy[18];
  return Math.max(0.85, Math.min(1.2, arm / arm90));
}

export const MEASURED_ARM90 = TRAILER.mx[18] / TRAILER.fy[18] * L_REF;   // m, ≈2.2 on a 4.0 m vehicle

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

// body: { kind, sideArea, frontalArea, planArea, csFactor, length, frontX }
// Returns body-axis forces (N), yaw moment about CG (N m), lift (N, upward) and
// armFactor: how high the side force acts, relative to its height at 90° yaw.
export function aeroForces(body, ra) {
  const q = 0.5 * RHO_AIR * ra.speed * ra.speed;
  const b = ra.beta;
  const kind = body.kind === 'tractor' ? 'tractor' : 'trailer';
  const sb = Math.sin(Math.abs(b));
  const Fy = q * body.sideArea * (body.csFactor ?? 1) * sideForceCoef(b, kind) * Math.sign(b);
  const Fx = -q * body.frontalArea * CD0 * (1 + 2 * sb) * Math.cos(b);
  const lift = q * (body.planArea ?? body.length * body.width) * liftCoef(b, kind) * (body.csFactor ?? 1);
  // Centre of pressure moves from ~0.35 length (from the leading end) at small yaw toward
  // mid-length at 90 deg. With wind from a rear quarter the leading end is the back.
  const frac = 0.35 + 0.15 * sb;
  const xcp = Math.abs(b) <= Math.PI / 2
    ? body.frontX - body.length * frac
    : body.frontX - body.length * (1 - frac);
  return { Fx, Fy, Mz: xcp * Fy, lift, q, xcp, armFactor: rollArmFactor(b, kind) };
}
