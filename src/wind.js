// Wind field: steady wind + continuous turbulence + discrete gusts.
// Speeds are at the 10 m reference height (what weather reports give);
// the aero model scales them to vehicle height with heightFactor().
import { mphToMs, DEG } from './units.js';

const ALPHA = { open: 0.14, trees: 0.22, bridge: 0.14 };
const BRIDGE_ELEVATION = 15; // m above surrounding terrain

// Gust speeds vary less with height than the mean wind: a 3 s gust profile is flatter
// (ASCE 7 open terrain: exponent ≈ 1/9.5 for gusts against ≈ 1/7 for the mean).
const GUST_ALPHA_RATIO = 0.75;

export function heightFactor(h, exposure = 'open', gust = false) {
  const alpha = (ALPHA[exposure] ?? ALPHA.open) * (gust ? GUST_ALPHA_RATIO : 1);
  const z = Math.max(0.5, h) + (exposure === 'bridge' ? BRIDGE_ELEVATION : 0);
  return Math.pow(z / 10, alpha);
}

// Speed at height h for a 10 m speed s, given the 10 m mean and gust peak: the mean part
// scales with the mean-wind profile and the excess over it blends to the gust profile,
// so the reported peak arrives at the vehicle as peak × (gust factor).
export function speedAtHeight(s, mean, peak, h, exposure = 'open', cache = null) {
  if (cache && cache.h !== h) Object.assign(cache, { h, fm: heightFactor(h, exposure), fg: heightFactor(h, exposure, true) });
  const fm = cache ? cache.fm : heightFactor(h, exposure), fg = cache ? cache.fg : heightFactor(h, exposure, true);
  if (!(peak > mean + 1e-6)) return s * fm;
  const k = (peak * fg - mean * fm) / (peak - mean);
  return Math.max(0, mean * fm + (s - mean) * k);
}

// World/road frame: +x is direction of travel, +y is left.
// dirDeg is where the wind comes FROM relative to travel: 0 head, 90 from right, 180 tail.
export function windVector(speed, dirDeg) {
  const th = dirDeg * DEG;
  return { x: -speed * Math.cos(th), y: speed * Math.sin(th) };
}

const STEP = 0.05;           // internal update interval, s
const TURB_LENGTH = 40;      // m, turbulence length scale near the ground
export const RAMP_S = 15;    // s, wind eases in at start so the rig begins already settled in it

export class WindField {
  // opts.gustStart: random gusts and turbulence begin at this time (after a warm-up).
  constructor(inputs, rng, vehicleSpeed = 25, { gustStart = 0 } = {}) {
    this.rng = rng;
    this.mean = mphToMs(Math.max(0, inputs.windMph));
    this.gustExcess = Math.max(0, mphToMs(inputs.gustMph ?? inputs.windMph) - this.mean);
    this.dirDeg = inputs.windDirDeg ?? 90;
    this.rate = Math.max(0, inputs.gustsPerMin ?? 0) / 60;
    // Rise time: calm-to-peak time of a 1-cosine gust (half its duration).
    this.rise = Math.max(0.2, inputs.gustRiseS ?? 2.5);
    this.sigmaU = Math.max(0, inputs.turbulence ?? 0) * this.mean;
    this.sigmaV = 0.8 * this.sigmaU;
    this.tau = TURB_LENGTH / Math.max(5, vehicleSpeed);
    this.gusts = [];
    this.gustStart = gustStart;
    this.tNext = this.rate > 0 ? gustStart + rng.exponential(this.rate) : Infinity;
    this.t = 0; this.u = 0; this.v = 0;
    this.prev = this._value(0); this.cur = this.prev;
  }

  triggerGust(t, scale = 1, rise = this.rise) {
    this.gusts.push({ t0: t, dur: 2 * rise, amp: this.gustExcess * scale });
  }

  _gustAt(t) {
    // Overlapping gusts don't stack: the strongest envelope wins.
    let g = 0;
    for (const q of this.gusts) {
      const s = (t - q.t0) / q.dur;
      if (s > 0 && s < 1) g = Math.max(g, q.amp * 0.5 * (1 - Math.cos(2 * Math.PI * s)));
    }
    return g;
  }

  _value(t) {
    const along = Math.max(0, this.mean + this.u + this._gustAt(t));
    const across = this.v;
    const speed = Math.hypot(along, across);
    const dirDeg = this.dirDeg + (speed > 1e-6 ? Math.atan2(across, Math.max(along, 1e-6)) / DEG : 0);
    return { speed, dirDeg, gust: this._gustAt(t) };
  }

  _advance() {
    const t = this.t + STEP;
    const a = Math.exp(-STEP / this.tau);
    const b = Math.sqrt(1 - a * a);
    const on = t >= this.gustStart ? 1 : 0;
    this.u = a * this.u + b * this.sigmaU * this.rng.normal() * on;
    this.v = a * this.v + b * this.sigmaV * this.rng.normal() * on;
    while (this.tNext <= t) {
      // Most gusts reach 60-100% of the reported peak; natural gusts vary: rise 0.6-1.6x the setting
      // (3-8 s long at the default 2.5 s rise).
      this.gusts.push({ t0: this.tNext, dur: 2 * this.rise * this.rng.range(0.6, 1.6),
        amp: this.gustExcess * this.rng.range(0.6, 1.0) });
      this.tNext += this.rng.exponential(this.rate);
    }
    this.gusts = this.gusts.filter((q) => q.t0 + q.dur > t - 1);
    this.t = t;
    this.prev = this.cur;
    this.cur = this._value(t);
  }

  // t must be non-decreasing between calls (RK4 sub-steps are).
  sample(t) {
    while (this.t < t) this._advance();
    // Recompute gust exactly at t (smooth), blend turbulence linearly.
    const f = STEP > 0 ? 1 - (this.t - t) / STEP : 1;
    const g = this._gustAt(t);
    const ramp = t >= RAMP_S ? 1 : 0.5 * (1 - Math.cos(Math.PI * Math.max(0, t) / RAMP_S));
    // "Gusts up to" is the peak: turbulence and gusts together never exceed it.
    const along = Math.min(this.mean + this.gustExcess, Math.max(0, ramp * (this.mean + this.u) + g));
    const cross = ramp * this.v;
    const speed = Math.min(this.mean + this.gustExcess, Math.hypot(along, cross));
    const dir = this.prev.dirDeg + (this.cur.dirDeg - this.prev.dirDeg) * Math.min(1, Math.max(0, f));
    return { speed, dirDeg: dir, gust: g };
  }
}
