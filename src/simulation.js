// Simulation: ties vehicle, wind, aero, tires and driver together and watches for failures.
import { buildVehicle } from './vehicle-config.js';
import { airDensity, surfaceKey } from './environment.js';
import { WindField, heightFactor, windVector } from './wind.js';
import { makeRng } from './rng.js';
import { evaluate, aeroBodies, prepare, NSTATE, STEER_RATIO } from './dynamics.js';
import { Driver } from './driver.js';
import { mphToMs, DEG } from './units.js';

export const DT = 0.005;
export const LANE_HALF = 1.83;        // 12 ft lane
export const SHOULDER = 3.0;          // right side: beyond this past the lane edge = off the road
export const NEXT_LANE = 3.66;        // left side: a full adjacent lane, then the median
const ROLLOVER_HARD_DEG = 40;         // safety stop: the roll model is not meant for bigger angles
const JACKKNIFE_DEG = 25;
const ENGINE_POWER = 330e3;           // W
export const WARMUP_S = 30;           // hidden lead-in: wind builds while the driver settles

export class Simulation {
  constructor(inputs, seed = 1, { warmup = WARMUP_S } = {}) {
    this.inputs = { ...inputs };
    this.veh = buildVehicle(inputs);
    this.bodies = aeroBodies(this.veh);
    this.pre = prepare(this.veh);
    this.surface = surfaceKey(inputs.road);
    this.rho = airDensity(inputs.altitudeFt ?? 0, inputs.tempF ?? 59);
    this.U = mphToMs(Math.max(1, inputs.speedMph));
    this.rng = makeRng(seed);
    // Random gusts and turbulence start when the visible run starts, so a warm-up
    // failure means the steady wind alone was too much.
    this.wind = new WindField(inputs, this.rng, this.U, { gustStart: warmup });
    const exp = inputs.exposure ?? 'open';
    this.hf = { tractor: heightFactor(this.veh.tractor.cpHeight, exp),
      trailer: heightFactor(this.veh.trailer.cpHeight, exp) };
    this.driver = new Driver({ reactionS: inputs.reactionS ?? 0.6, wheelbase: this.veh.tractor.wheelbase });
    this.dt = DT;
    this.t = 0;
    this.cruiseI = 0;
    this.delta = 0;
    this.Fdrive = 0;
    this.firstLift = null;
    this.firstSlide = null;
    this.failure = null;
    this.laneTime = 0;
    this.laneDeparted = false;
    this.windNow = this.wind.sample(0);

    const T = this.veh.tractor, R = this.veh.trailer;
    const s = new Array(NSTATE).fill(0);
    s[3] = -(T.hitch + R.hitch);
    s[6] = this.U; s[9] = this.U;
    this.s = s;
    this.tStart = 0;
    this._resetPeaks();
    this._refresh();
    if (warmup > 0) this._warmup(warmup);
  }

  _resetPeaks() {
    this.peaks = { ltrTrailer: 0, ltrDrive: 0, ltrSteer: 0, tireUse: 0, laneExcess: -Infinity,
      handWheelDeg: 0, rimForceLb: 0, ltrAxle: [0, 0, 0, 0, 0], liftGapIn: 0, landings: 0 };
    this.wasLifted = false;
    this.firstLift = null;
    this.firstSlide = null;
    this.laneTime = 0;
    this.laneDeparted = false;
  }

  // Drive in while the wind builds, so the visible run starts settled in steady wind.
  // A failure here is kept: the rig could not cope even before any extra gusts.
  _warmup(seconds) {
    while (this.t < seconds && !this.failure) this.step(0.01);
    this.tStart = this.t;
    if (!this.failure) this._resetPeaks();
    else this.failure.duringWarmup = true;
  }

  get elapsed() { return this.t - this.tStart; }

  _ctx(t) {
    const w = this.wind.sample(t);
    return { veh: this.veh, pre: this.pre, bodies: this.bodies, surface: this.surface,
      psi: this.veh.tirePsi, rho: this.rho, hf: this.hf,
      wind: windVector(w.speed, w.dirDeg), delta: this.delta, Fdrive: this.Fdrive, _w: w };
  }

  triggerGust(scale = 1) { this.wind.triggerGust(this.t, scale); }

  hitchError() { return Math.hypot(this.aux.hitchPos.x, this.aux.hitchPos.y); }

  // World-frame outline corners of tractor and trailer.
  outlines() {
    const T = this.veh.tractor, R = this.veh.trailer, s = this.s;
    const box = (x, y, psi, front, len, w) => {
      const c = Math.cos(psi), sn = Math.sin(psi), hw = w / 2;
      return [[front, hw], [front, -hw], [front - len, -hw], [front - len, hw]]
        .map(([bx, by]) => ({ x: x + c * bx - sn * by, y: y + sn * bx + c * by }));
    };
    return {
      tractor: box(s[0], s[1], s[2], T.steer + 1.0, T.length, T.width),
      trailer: box(s[3], s[4], s[5], R.hitch + R.kingpinFromFront, R.length, R.width),
    };
  }

  step(dt = this.dt) {
    if (this.failure) return;
    const s = this.s, t = this.t;
    const u = Math.cos(s[2]) * s[6] + Math.sin(s[2]) * s[7];

    // Drivers judge drift by where the rig is going (course), not where the nose points.
    // They also watch the trailer in the mirrors: aim to centre the whole rig
    // (midpoint of tractor and trailer tandem), riding upwind when the trailer crabs.
    const R = this.veh.trailer;
    const yTandem = s[4] - Math.sin(s[5]) * R.axle;
    this.driver.observe(t, 0.5 * (s[1] + yTandem), Math.atan2(s[7], s[6]), s[8]);
    this.delta = this.driver.update(t, dt, Math.max(u, 1));

    // Cruise control on tractor speed (PI), limited by engine power and traction.
    const e = this.U - u;
    this.cruiseI = Math.max(-50, Math.min(50, this.cruiseI + e * dt));
    const mTot = this.veh.tractor.mass + this.veh.trailer.mass;
    this.Fdrive = Math.min(ENGINE_POWER / Math.max(u, 2), mTot * (0.8 * e + 0.15 * this.cruiseI));

    const add = (a, b, k) => a.map((v, i) => v + k * b[i]);
    const k1 = evaluate(s, this._ctx(t)).ds;
    const k2 = evaluate(add(s, k1, dt / 2), this._ctx(t + dt / 2)).ds;
    const k3 = evaluate(add(s, k2, dt / 2), this._ctx(t + dt / 2)).ds;
    const k4 = evaluate(add(s, k3, dt), this._ctx(t + dt)).ds;
    this.s = s.map((v, i) => v + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
    this.t = t + dt;

    if (!this.s.every(Number.isFinite)) {
      this.failure = { type: 'numerical', t: this.t, message: 'Numerical error: simulation stopped.' };
      return;
    }
    this._refresh();
    this._checkFailures(dt);
  }

  _refresh() {
    const ctx = this._ctx(this.t);
    this.windNow = ctx._w;
    const { aux } = evaluate(this.s, ctx);
    this.aux = aux;
    const s = this.s;
    const ol = this.outlines();
    let far = 0;
    for (const p of [...ol.tractor, ...ol.trailer]) if (Math.abs(p.y) > Math.abs(far)) far = p.y;
    let art = (s[2] - s[5]) / DEG;
    art = ((art + 180) % 360 + 360) % 360 - 180;
    this.metrics = {
      t: this.t - (this.tStart ?? 0),
      speed: aux.u1,
      laneOffset: s[1],
      farCornerY: far,
      laneExcess: Math.abs(far) - LANE_HALF,      // > 0 means over the lane line
      ltrTrailer: Math.abs(aux.ltrTrailer),
      ltrDrive: Math.abs(aux.ltrDrive),
      ltrSteer: Math.abs(aux.ltrSteer),
      useSteer: aux.useSteer, useDrive: aux.useDrive, useTrailer: aux.useTrailer,
      articulationDeg: art,
      rollDeg: s[14] / DEG,               // trailer body roll
      tractorRollDeg: s[12] / DEG,
      steerDeg: this.delta / DEG,
      handWheelDeg: this.delta * STEER_RATIO / DEG,   // steering wheel vs straight-ahead in the cab
      wheelsToRoadDeg: (s[2] + this.delta) / DEG,     // where the front tires point vs the road
      crabDeg: s[2] / DEG,
      rimForceLb: aux.rimForce / 4.44822,
      ltrAxle: aux.ltr.map(Math.abs),
      useAxle: aux.use,
      liftedAxle: aux.lifted,
      liftGapIn: aux.gap.map((g) => g / 0.0254),
      axleRollDeg: aux.theta.map((t) => t / DEG),
      slidingAxle: aux.sliding,
      hydroplaning: aux.hydroplaning,
      apparentYawDeg: aux.beta2 / DEG,
      apparentSpeed: aux.apparent2,
      sideForceN: aux.sideForce2 + aux.sideForce1,
      windSpeed: this.windNow.speed,
      windDirDeg: this.windNow.dirDeg,
      gust: this.windNow.gust,
      liftUpwind: aux.ltrTrailer,
    };
    const p = this.peaks, m = this.metrics;
    if (this.t > this.tStart + 0.5) {
      p.ltrTrailer = Math.max(p.ltrTrailer, m.ltrTrailer);
      p.ltrDrive = Math.max(p.ltrDrive, m.ltrDrive);
      p.ltrSteer = Math.max(p.ltrSteer, m.ltrSteer);
      p.tireUse = Math.max(p.tireUse, m.useSteer, m.useDrive, m.useTrailer);
      p.laneExcess = Math.max(p.laneExcess, m.laneExcess);
      p.handWheelDeg = Math.max(p.handWheelDeg, Math.abs(m.handWheelDeg));
      p.rimForceLb = Math.max(p.rimForceLb, Math.abs(m.rimForceLb));
      for (let i = 0; i < 5; i++) p.ltrAxle[i] = Math.max(p.ltrAxle[i], m.ltrAxle[i]);
      p.liftGapIn = Math.max(p.liftGapIn, ...m.liftGapIn);
      const up = m.liftedAxle.some(Boolean);
      if (this.wasLifted && !up) { p.landings++; this.lastLanding = m.t; }   // wheels set back down
      this.wasLifted = up;
      if (!this.firstSlide) {
        const i = m.slidingAxle.indexOf(true);
        if (i >= 0) this.firstSlide = { axle: this.veh.axles[i].name, kind: this.veh.axles[i].kind, t: m.t };
      }
      if (!this.firstLift) {
        const i = m.liftedAxle.indexOf(true);
        if (i >= 0) this.firstLift = { axle: this.veh.axles[i].name, t: m.t };
      }
    }
  }

  _checkFailures(dt) {
    const m = this.metrics;
    if (m.laneExcess > 0) { this.laneTime += dt; this.laneDeparted = true; }
    const fail = (type, message) => { this.failure = { type, t: this.t, message }; };
    // Point of no return: a body's centre of gravity has moved past its downwind tire edge,
    // so gravity now helps tip it over.
    const tip = this.aux.tipRatio.map(Math.abs);
    const rollMax = Math.max(Math.abs(m.rollDeg), Math.abs(m.tractorRollDeg));
    // Off-road limits differ by side: to the right (−y) a 10 ft shoulder; to the left (+y)
    // a whole adjacent lane, then the median edge.
    const edge = m.farCornerY > 0 ? NEXT_LANE : SHOULDER;
    if (tip[0] >= 1 || tip[1] >= 1 || rollMax > ROLLOVER_HARD_DEG) {
      const which = tip[1] >= tip[0] ? 'trailer' : 'tractor';
      const first = this.firstLift ? ` First wheels off the ground: ${this.firstLift.axle}.` : '';
      fail('rollover', `Rollover: the ${which}’s centre of gravity went past its downwind tires.${first}`);
    } else if (Math.abs(m.articulationDeg) > JACKKNIFE_DEG) {
      // Which tires let go first decides the mode: drive tires sliding lets the tractor
      // spin into the trailer (jackknife); trailer tires sliding swings the trailer out.
      const kind = this.firstSlide?.kind ?? (m.slidingAxle.slice(1, 3).some(Boolean) ? 'drive' : 'trailer');
      if (kind === 'drive') {
        fail('jackknife', 'Jackknife: tractor drive tires lost grip and the tractor swung around.');
      } else {
        fail('trailer-swing', 'Trailer swing: trailer tires lost grip and the trailer slid out.');
      }
    } else if (m.laneExcess > edge) {
      fail('off-road', m.farCornerY > 0
        ? 'Blown across the next lane: the wind pushed the rig all the way to the median.'
        : 'Blown off the road: tires could not hold the rig against the wind.');
    }
  }
}

// Run a short deterministic scenario and summarise it. opts.gustAt: time of a full gust.
export function runScenario(inputs, seconds = 12, opts = {}) {
  const sim = new Simulation({ ...inputs, gustsPerMin: 0, turbulence: opts.turbulence ?? 0 },
    opts.seed ?? 1, { warmup: opts.warmup ?? WARMUP_S });
  if (opts.dt) sim.dt = opts.dt;
  let gusted = opts.gustAt == null;
  while (sim.elapsed < seconds && !sim.failure) {
    if (!gusted && sim.elapsed >= opts.gustAt) { sim.triggerGust(1); gusted = true; }
    sim.step();
  }
  const p = sim.peaks;
  return {
    failure: sim.failure,
    worstLtr: Math.max(p.ltrTrailer, p.ltrDrive, p.ltrSteer),
    worstTireUse: p.tireUse,
    worstLane: p.laneExcess,
    laneDeparted: sim.laneDeparted,
    peakHandWheelDeg: p.handWheelDeg,
    peakRimForceLb: p.rimForceLb,
    firstLift: sim.firstLift,
  };
}
