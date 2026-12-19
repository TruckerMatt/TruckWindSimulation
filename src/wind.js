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
const HISTORY_S = 6;         // s of turbulence kept for bodies further back
// Turbulence: the Kaimal spectrum of the atmospheric surface layer (Kaimal et al. 1972, in the
// IEC 61400-1 form), at truck-body height:
//     f S_k(f) / σ_k² = 4 f L_k/V / (1 + 6 f L_k/V)^{5/3},   L_u = 5.67 z, L_v = 1.89 z
// V is the speed the truck moves through the air (the eddies are carried crosswise by the
// mean wind while the truck drives along the road). The series is a sum of sinusoids with
// random phases (Shinozuka), so it is Gaussian with exactly this spectrum. Eddies faster than
// TURB_FMAX are left out: they are smaller than the truck and average out over its side.
const TURB_Z = 4;            // m, reference height (middle of a trailer's side)
const TURB_LU = 5.67 * TURB_Z, TURB_LV = 1.89 * TURB_Z;
const TURB_N = 100;          // sinusoids per component
const TURB_FMAX = 4;         // Hz
const TURB_ONSET = 3;        // s, turbulence fades in after gustStart
export function kaimal(f, sigma, L, V) {
  const x = f * L / V;
  return 4 * sigma * sigma * (L / V) / Math.pow(1 + 6 * x, 5 / 3);
}
function turbulenceModes(rng, sigma, L, V) {
  const fMin = 1e-3 * V / L, fMax = Math.min(TURB_FMAX, 30 * V / L);
  const dl = Math.log(fMax / fMin) / TURB_N;
  const w = new Float64Array(TURB_N), a = new Float64Array(TURB_N), ph = new Float64Array(TURB_N);
  for (let i = 0; i < TURB_N; i++) {
    const f = fMin * Math.exp((i + 0.5) * dl);
    w[i] = 2 * Math.PI * f;
    a[i] = Math.sqrt(2 * kaimal(f, sigma, L, V) * f * dl);
    ph[i] = 2 * Math.PI * rng.uniform();
  }
  return { w, a, ph };
}
const sumModes = (m, t) => { let x = 0; for (let i = 0; i < TURB_N; i++) x += m.a[i] * Math.cos(m.w[i] * t + m.ph[i]); return x; };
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
    this.gusts = [];
    this.gustStart = gustStart;
    this.tNext = this.rate > 0 ? gustStart + rng.exponential(this.rate) : Infinity;
    // speed of the truck through the air (mean wind), which sets the frequencies it meets
    const wv = windVector(this.mean, this.dirDeg);
    this.airSpeed = Math.max(5, Math.hypot(wv.x - vehicleSpeed, wv.y));
    this.modesU = this.sigmaU > 0 ? turbulenceModes(rng, this.sigmaU, TURB_LU, this.airSpeed) : null;
    this.modesV = this.sigmaV > 0 ? turbulenceModes(rng, this.sigmaV, TURB_LV, this.airSpeed) : null;
    this.t = 0; this.u = 0; this.v = 0;
    // recent turbulence, so a body further back can see what the tractor saw a moment ago
    this.hist = [{ t: 0, u: 0, v: 0 }];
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

  _advance() {
    const t = this.t + STEP;
    const x = (t - this.gustStart) / TURB_ONSET;
    const on = x <= 0 ? 0 : x >= 1 ? 1 : x * x * (3 - 2 * x);
    this.u = on && this.modesU ? on * sumModes(this.modesU, t) : 0;
    this.v = on && this.modesV ? on * sumModes(this.modesV, t) : 0;
    while (this.tNext <= t) {
      // Most gusts reach 60-100% of the reported peak; natural gusts vary: rise 0.6-1.6x the setting
      // (3-8 s long at the default 2.5 s rise).
      this.gusts.push({ t0: this.tNext, dur: 2 * this.rise * this.rng.range(0.6, 1.6),
        amp: this.gustExcess * this.rng.range(0.6, 1.0) });
      this.tNext += this.rng.exponential(this.rate);
    }
    this.gusts = this.gusts.filter((q) => q.t0 + q.dur > t - HISTORY_S);
    this.t = t;
    this.hist.push({ t, u: this.u, v: this.v });
    if (this.hist.length > HISTORY_S / STEP + 2) this.hist.shift();
  }

  _turbAt(t) {
    const h = this.hist;
    if (t <= h[0].t) return h[0];
    const i = Math.min(h.length - 1, Math.max(1, Math.ceil((t - h[0].t) / STEP)));
    const a = h[i - 1], b = h[i], f = Math.min(1, Math.max(0, (t - a.t) / (b.t - a.t)));
    return { u: a.u + (b.u - a.u) * f, v: a.v + (b.v - a.v) * f };
  }

  // Wind at time t as felt `lag` seconds behind the front of the truck: the truck drives
  // through gusts and eddies that are (nearly) fixed to the ground, so a body further back
  // meets them later. t must be non-decreasing between calls (RK4 sub-steps are).
  sample(t, lag = 0) {
    while (this.t < t) this._advance();
    const tt = t - lag;
    const g = this._gustAt(tt);
    const { u, v } = this._turbAt(tt);
    const ramp = tt >= RAMP_S ? 1 : 0.5 * (1 - Math.cos(Math.PI * Math.max(0, tt) / RAMP_S));
    // "Gusts up to" is the peak: turbulence and gusts together never exceed it.
    const along = Math.min(this.mean + this.gustExcess, Math.max(0, ramp * (this.mean + u) + g));
    const cross = ramp * v;
    const speed = Math.min(this.mean + this.gustExcess, Math.hypot(along, cross));
    const dirDeg = this.dirDeg + (speed > 1e-6 ? Math.atan2(cross, Math.max(along, 1e-6)) / DEG : 0);
    return { speed, dirDeg, gust: g };
  }
}

// Shelter along the road: stretches where a windbreak, cut or overpass blocks most of the
// wind, with sharp edges where the truck drives back into it. Returns the share of the
// wind that gets through at station s; s0 is the station where the visible run starts.
export const SHELTER = {
  none: null,
  // trees / cut: 300 m sheltered to 35%, then 150 m open; edges over 8 m
  gaps: { period: 450, len: 300, factor: 0.35, edge: 8, phase: 240 },
  // overpass every 800 m, 30 m of shelter to 30%; edges over 5 m
  overpass: { period: 800, len: 30, factor: 0.3, edge: 5, phase: -100 },
};
const smooth = (x) => (x <= 0 ? 0 : x >= 1 ? 1 : x * x * (3 - 2 * x));
export function shelterFactor(kind, s, s0 = 0) {
  const p = SHELTER[kind];
  if (!p) return 1;
  const pos = ((s - s0 + p.phase) % p.period + p.period) % p.period;
  // 1 inside the sheltered stretch [0, len), easing over `edge` at both ends
  const inside = Math.min(smooth((pos + p.edge / 2) / p.edge), smooth((p.len + p.edge / 2 - pos) / p.edge),
    pos > p.period - p.edge / 2 ? smooth((pos - p.period + p.edge / 2) / p.edge) : 1);
  return 1 - (1 - p.factor) * inside;
}
