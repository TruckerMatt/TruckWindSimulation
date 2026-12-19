// Simulation: ties vehicle, wind, aero, tires and driver together and watches for failures.
import { buildVehicle } from './vehicle-config.js';
import { airDensity, surfaceKey } from './environment.js';
import { WindField, speedAtHeight, heightFactor, windVector, shelterFactor } from './wind.js';
import { Road, toWorld } from './road.js';
import { makeRng } from './rng.js';
import { evaluate, aeroBodies, prepare, STEER_RATIO } from './dynamics.js';
import { Driver } from './driver.js';
import { mphToMs, DEG } from './units.js';

export const DT = 0.005;
export const LANE_HALF = 1.83;        // 12 ft lane
export const SHOULDER = 3.0;          // right side: beyond this past the lane edge = off the road
export const NEXT_LANE = 3.66;        // left side: a full adjacent lane, then the median
const ROLLOVER_HARD_DEG = 40;         // safety stop: the roll model is not meant for bigger angles
const JACKKNIFE_DEG = 25;
// A rear trailer swung this far off the trailer ahead: a 28 ft pup's tail is ~7 ft out of
// line, across the lane line. From SWING_WARN_DEG (~2 ft) it is visibly whipping.
const TRAILER_SWING_DEG = 15;
export const SWING_WARN_DEG = 5;
const FOLDING_DEG = 15;               // leaving the road while this folded is a jackknife / swing
const PREVIEW_S = 1.2;                // drivers steer for the curve they see this far ahead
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
    this.exposure = inputs.exposure ?? 'open';
    // The road: straight, then (if curved) the curve starts during the warm-up so the visible
    // run begins settled in it. Shelter edges are placed relative to the visible start.
    this.road = new Road(this.veh.road, this.U * 0.3 * warmup);
    this.shelter = inputs.shelter ?? 'none';
    this.s0 = this.U * warmup;
    this.thHint = 0;
    // mean-wind height factors, for readouts and drawing
    this.hf = { tractor: heightFactor(this.veh.tractor.cpHeight, this.exposure),
      trailer: heightFactor(this.veh.trailer.cpHeight, this.exposure) };
    this.L = this.pre.L;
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

    this.s = initialState(this.veh, this.pre, this.U);
    // how long after the tractor each body meets the same patch of air
    this.lag = this.veh.units.map((_, b) => Math.max(0, -this.s[this.L.pos + 3 * b]) / this.U);
    this._roadInfo();
    this.tStart = 0;
    this._resetPeaks();
    this._refresh();
    if (warmup > 0) this._warmup(warmup);
  }

  _resetPeaks() {
    this.peaks = { ltrTrailer: 0, ltrDrive: 0, ltrSteer: 0, tireUse: 0, laneExcess: -Infinity,
      handWheelDeg: 0, rimForceLb: 0, ltrAxle: this.veh.axles.map(() => 0), liftGapIn: 0, landings: 0,
      rearSwingDeg: 0 };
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

  // Road coordinates of every body (station, offset, road heading), from the current state.
  _roadInfo() {
    const L = this.L, s = this.s;
    this.ri = this.veh.units.map((_, b) => this.road.project(s[L.pos + 3 * b], s[L.pos + 3 * b + 1], this.thHint));
    this.thHint = this.ri[0].th;
  }

  _ctx(t) {
    const w = this.wind.sample(t);
    const mean = this.wind.mean, peak = mean + this.wind.gustExcess;
    const windB = this.bodies.map((b, k) => {
      if (!b) return null;
      const wk = this.lag[k] > 0 ? this.wind.sample(t, this.lag[k]) : w;
      const spd = speedAtHeight(wk.speed, mean, peak, b.cpHeight, this.exposure, b.hfCache ||= {})
        * shelterFactor(this.shelter, this.ri[k].s, this.s0);
      // the wind's direction is held relative to the road, also through a curve
      return toWorld(windVector(spd, wk.dirDeg), this.ri[k].th);
    });
    const gLat = this.ri.map((q) => this.road.gravity(q.th));
    return { veh: this.veh, pre: this.pre, bodies: this.bodies, surface: this.surface,
      psi: this.veh.tirePsi, rho: this.rho, windB, gLat, delta: this.delta, Fdrive: this.Fdrive, _w: w };
  }

  // Position, heading and body roll of unit b in road coordinates (x along the road, y to the
  // left of the lane centre, heading from the road): a curve is drawn straightened.
  pose(b) {
    const L = this.L, s = this.s, q = this.ri[b];
    return { x: q.s, y: q.n, psi: s[L.pos + 3 * b + 2] - q.th, phi: s[L.roll + 2 * this.pre.rollOf[b]] };
  }

  // World heading of unit b (for angles between units).
  heading(b) { return this.s[this.L.pos + 3 * b + 2]; }

  triggerGust(scale = 1) { this.wind.triggerGust(this.t, scale); }

  hitchError() { return this.aux.hitchErr; }

  // World-frame outline corners of every unit (index = unit).
  outlines() {
    return this.veh.units.map((u, b) => {
      const p = this.pose(b);
      const c = Math.cos(p.psi), sn = Math.sin(p.psi), hw = u.width / 2, front = u.frontX;
      return [[front, hw], [front, -hw], [front - u.length, -hw], [front - u.length, hw]]
        .map(([bx, by]) => ({ x: p.x + c * bx - sn * by, y: p.y + sn * bx + c * by }));
    });
  }

  step(dt = this.dt) {
    if (this.failure) return;
    const s = this.s, t = this.t, L = this.L;
    const u = Math.cos(s[2]) * s[L.vel] + Math.sin(s[2]) * s[L.vel + 1];

    // Drivers judge drift by where the rig is going (course), not where the nose points.
    // They also watch the trailer in the mirrors: aim to centre the whole rig
    // (midpoint of tractor and lead trailer axles), riding upwind when the trailer crabs.
    const R = this.veh.trailer, pT = this.pose(1), p0 = this.pose(0), q0 = this.ri[0];
    const yTandem = pT.y - Math.sin(pT.psi) * R.axle;
    // On a curve they steer for the bend they see ahead, and feel only yaw beyond the bend's.
    const kHere = this.road.curvatureAt(q0.s);
    this.driver.observe(t, 0.5 * (p0.y + yTandem), Math.atan2(s[L.vel + 1], s[L.vel]) - q0.th, s[L.vel + 2] - u * kHere);
    this.delta = this.driver.update(t, dt, Math.max(u, 1), this.road.curvatureAhead(q0.s, u * PREVIEW_S));

    // Cruise control on tractor speed (PI), limited by engine power and traction.
    const e = this.U - u;
    this.cruiseI = Math.max(-50, Math.min(50, this.cruiseI + e * dt));
    const mTot = this.veh.units.reduce((acc, x) => acc + x.mass, 0);
    this.Fdrive = Math.min(ENGINE_POWER / Math.max(u, 2), mTot * (0.8 * e + 0.15 * this.cruiseI));

    const add = (a, b, k) => a.map((v, i) => v + k * b[i]);
    const c = (tt) => { const x = this._ctx(tt); x.dsOnly = true; return x; };
    const k1 = evaluate(s, c(t)).ds;
    const k2 = evaluate(add(s, k1, dt / 2), c(t + dt / 2)).ds;
    const k3 = evaluate(add(s, k2, dt / 2), c(t + dt / 2)).ds;
    const k4 = evaluate(add(s, k3, dt), c(t + dt)).ds;
    this.s = s.map((v, i) => v + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
    this.t = t + dt;
    this._roadInfo();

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
    for (const p of ol.flat()) if (Math.abs(p.y) > Math.abs(far)) far = p.y;
    const wrap = (a) => ((a / DEG + 180) % 360 + 360) % 360 - 180;
    const art = wrap(s[2] - this.heading(1));
    // swing of each later trailer against the trailer ahead of it
    const tIdx = this.veh.units.map((x, b) => (x.kind === 'trailer' ? b : -1)).filter((b) => b >= 0);
    const rearSwing = tIdx.slice(1).map((b, k) => wrap(this.heading(b) - this.heading(tIdx[k])));
    const rearSwingMax = rearSwing.reduce((m2, x) => (Math.abs(x) > Math.abs(m2) ? x : m2), 0);
    const lastT = tIdx[tIdx.length - 1];
    this.metrics = {
      t: this.t - (this.tStart ?? 0),
      speed: aux.u1,
      laneOffset: this.pose(0).y,
      farCornerY: far,
      laneExcess: Math.abs(far) - LANE_HALF,      // > 0 means over the lane line
      ltrTrailer: Math.abs(aux.ltrTrailer),
      ltrDrive: Math.abs(aux.ltrDrive),
      ltrSteer: Math.abs(aux.ltrSteer),
      useSteer: aux.useSteer, useDrive: aux.useDrive, useTrailer: aux.useTrailer,
      articulationDeg: art,
      rearSwingDeg: rearSwingMax,
      rearOffset: this.pose(lastT).y,
      rollDeg: this.pose(1).phi / DEG,    // lead trailer body roll
      tractorRollDeg: this.pose(0).phi / DEG,
      bodyRollDeg: this.veh.units.map((_, b) => this.pose(b).phi / DEG),
      steerDeg: this.delta / DEG,
      handWheelDeg: this.delta * STEER_RATIO / DEG,   // steering wheel vs straight-ahead in the cab
      wheelsToRoadDeg: (this.pose(0).psi + this.delta) / DEG,   // where the front tires point vs the road
      crabDeg: this.pose(0).psi / DEG,
      shelter: shelterFactor(this.shelter, this.ri[0].s, this.s0),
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
      sideForceN: aux.sideForceTotal,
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
      for (let i = 0; i < p.ltrAxle.length; i++) p.ltrAxle[i] = Math.max(p.ltrAxle[i], m.ltrAxle[i]);
      p.rearSwingDeg = Math.max(p.rearSwingDeg, Math.abs(m.rearSwingDeg));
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
    const units = this.veh.units;
    const tip = this.aux.tipRatio.map((x, b) => (units[b].kind === 'dolly' ? 0 : Math.abs(x)));
    const rollMax = Math.max(...m.bodyRollDeg.map(Math.abs));
    const worst = tip.indexOf(Math.max(...tip));
    // Off-road limits differ by side: to the right (−y) a 10 ft shoulder; to the left (+y)
    // a whole adjacent lane, then the median edge.
    const edge = m.farCornerY > 0 ? NEXT_LANE : SHOULDER;
    if (tip[worst] >= 1 || rollMax > ROLLOVER_HARD_DEG) {
      const u = units[worst];
      const which = u.kind === 'tractor' ? 'tractor' : units.length > 2 ? u.name.toLowerCase() : 'trailer';
      const first = this.firstLift ? ` First wheels off the ground: ${this.firstLift.axle}.` : '';
      fail('rollover', `Rollover: the ${which}’s centre of gravity went past its downwind tires.${first}`);
    } else if (Math.abs(m.articulationDeg) > JACKKNIFE_DEG
      || (m.laneExcess > edge && Math.abs(m.articulationDeg) > FOLDING_DEG)) {
      // Which tires let go first decides the mode: drive tires sliding lets the tractor
      // spin into the trailer (jackknife); trailer tires sliding swings the trailer out.
      const kind = this.firstSlide?.kind ?? (m.slidingAxle.some((x, i) => x && this.veh.axles[i].kind === 'drive') ? 'drive' : 'trailer');
      const off = m.laneExcess > edge ? ' The rig slid off the road while folding.' : '';
      if (kind === 'drive') {
        fail('jackknife', `Jackknife: tractor drive tires lost grip and the tractor swung around.${off}`);
      } else {
        fail('trailer-swing', `Trailer swing: trailer tires lost grip and the trailer slid out.${off}`);
      }
    } else if (Math.abs(m.rearSwingDeg) > TRAILER_SWING_DEG) {
      fail('trailer-swing', 'Trailer swing: a rear trailer slid out behind the one ahead of it.');
    } else if (m.laneExcess > edge) {
      fail('off-road', m.farCornerY > 0
        ? 'Blown across the next lane: the wind pushed the rig all the way to the median.'
        : 'Blown off the road: tires could not hold the rig against the wind.');
    }
  }
}

// Straight-ahead start: every unit in line, coupled, moving at speed U.
export function initialState(veh, pre, U) {
  const L = pre.L, s = new Array(L.size).fill(0);
  let x = 0;
  veh.couplings.forEach((c) => { x += c.xLead - c.xFollow; s[L.pos + 3 * c.follow] = x; });
  veh.units.forEach((_, b) => { s[L.vel + 3 * b] = U; });
  return s;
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
    rearSwingDeg: p.rearSwingDeg,
  };
}
