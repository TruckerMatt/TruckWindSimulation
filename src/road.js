// Road geometry: straight until station x0, then a constant-radius arc (kappa > 0 bends
// left). project() maps a world point to road coordinates: station s along the centre of
// the lane, offset n (+ left of it) and the road's heading th there. The road falls toward
// its right edge by the cross slope (bank); on a curve that is the superelevation.
import { G } from './units.js';

const TWO_PI = 2 * Math.PI;

export class Road {
  constructor(geom = {}, x0 = 0) {
    this.kappa = geom.kappa ?? 0;
    this.bank = geom.bank ?? 0;
    this.x0 = x0;
  }

  get curved() { return this.kappa !== 0; }

  // hint: a road heading near the answer (keeps the angle continuous past ±180°)
  project(x, y, hint = 0) {
    const k = this.kappa;
    if (!k) return { s: x, n: y, th: 0 };
    const R = 1 / k, sg = Math.sign(R), aR = Math.abs(R);
    const dx = x - this.x0, dy = y - R;
    let phi = Math.atan2(dx, -dy * sg);
    const h = hint * sg;
    phi += TWO_PI * Math.round((h - phi) / TWO_PI);
    if (phi <= 0) return { s: x, n: y, th: 0 };
    const rho = Math.hypot(dx, dy);
    return { s: this.x0 + aR * phi, n: sg * (aR - rho), th: sg * phi };
  }

  curvatureAt(s) { return s >= this.x0 ? this.kappa : 0; }

  // mean curvature over the stretch [s, s + ahead] (what a driver looking ahead sees)
  curvatureAhead(s, ahead) {
    if (!this.kappa) return 0;
    const into = Math.min(ahead, Math.max(0, s + ahead - this.x0));
    return this.kappa * into / Math.max(1e-6, ahead);
  }

  // Sideways share of gravity (world vector, m/s²) for a body where the road heads th:
  // toward the low (right) edge for a positive bank.
  gravity(th) {
    const g = G * Math.sin(this.bank);
    // −g sin(bank) × the road's left normal (−sin th, cos th)
    return { x: g * Math.sin(th), y: -g * Math.cos(th) };
  }
}

// Rotate a road-frame vector into the world frame where the road heads th.
export const toWorld = (v, th) => {
  const c = Math.cos(th), s = Math.sin(th);
  return { x: c * v.x - s * v.y, y: s * v.x + c * v.y };
};
