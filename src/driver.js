// Lane-keeping driver.
// The driver perceives lateral position and drift (course) after a reaction delay,
// extrapolates through that delay, and asks for a lateral acceleration with
// PD + slow integral action ("leaning on the wheel" against a steady crosswind).
// Aggressiveness falls with longer reaction time, as it must for the loop to stay
// stable: a slow driver corrects gently and lets the rig drift further.
// Output passes through neuromuscular lag and steering rate/angle limits.
const MAX_STEER = 0.5;          // rad at road wheels
const MAX_RATE = 0.25;          // rad/s at road wheels (~ 1 turn/s at the hand wheel)
const NEURO_LAG = 0.2;          // s

export const TUNING = {
  vehicleLag: 0.4,   // s, lumped yaw/lateral response lag of the rig
  bandwidth: 0.7,    // rad: wn * (delay + vehicleLag)
  zeta: 0.9,
  integ: 0.2,        // integral gain relative to wn^3
  understeer: 1.5,   // effective wheelbase multiplier (rig understeers)
  yawFeel: 1.0,      // loop gain of the vestibular yaw-rate correction
  feelDelay: 0.2,    // s, drivers feel yaw through the seat much faster than they see drift
};

export class Driver {
  constructor({ reactionS = 1.0, wheelbase = 5.8 } = {}) {
    this.delay = Math.max(0, reactionS);
    this.wheelbase = wheelbase;
    this.buffer = [];          // {t, y, chi}
    this.cmd = 0;
    this.delta = 0;
    this.integ = 0;
  }

  // y: lateral position (m, +left); chi: course angle relative to the road (rad).
  // r: tractor yaw rate (rad/s).
  observe(t, y, chi, r = 0) {
    this.buffer.push({ t, y, chi, r });
    const keep = Math.max(this.delay, TUNING.feelDelay);
    while (this.buffer.length > 2 && this.buffer[1].t <= t - keep) this.buffer.shift();
  }

  perceived(t, delay = this.delay) {
    const target = t - delay;
    for (let i = this.buffer.length - 1; i >= 0; i--) if (this.buffer[i].t <= target) return this.buffer[i];
    return this.buffer[0];
  }

  // kappa: road curvature the driver is steering for (from looking ahead), 1/m.
  update(t, dt, speed, kappa = 0) {
    const p = this.perceived(t);
    if (!p) return this.delta;
    const k = TUNING;
    const wn = k.bandwidth / (this.delay + k.vehicleLag);
    const vy = speed * Math.sin(p.chi);
    const yHat = p.y + vy * this.delay;
    // Integrate the predicted error (position plus drift), like a driver adapting their
    // hold on the wheel over a few seconds.
    this.integ += (yHat + vy / wn) * dt;
    const iMax = 0.05 * speed * speed / (k.integ * wn ** 3 * k.understeer * this.wheelbase + 1e-9);
    this.integ = Math.max(-iMax, Math.min(iMax, this.integ));
    const aCmd = -(wn * wn * yHat + 2 * k.zeta * wn * vy + k.integ * wn ** 3 * this.integ);
    const felt = this.perceived(t, k.feelDelay);
    const yawCorr = -k.yawFeel * felt.r * k.understeer * this.wheelbase / speed;
    const want = (aCmd / (speed * speed) + kappa) * k.understeer * this.wheelbase + yawCorr;
    this.cmd += (want - this.cmd) * Math.min(1, dt / NEURO_LAG);
    const step = Math.max(-MAX_RATE * dt, Math.min(MAX_RATE * dt, this.cmd - this.delta));
    this.delta = Math.max(-MAX_STEER, Math.min(MAX_STEER, this.delta + step));
    return this.delta;
  }
}
