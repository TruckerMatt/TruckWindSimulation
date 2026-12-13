// Vehicle construction: a US 5-axle tractor-semitrailer (6x4 sleeper + tandem trailer).
// Positions along a body are measured from that body's CG, +x forward. SI units.
//
// Sources for typical values (numbers marked "estimate" are engineering judgement
// within the ranges these give):
//  [UMTRI-83] Ervin, Nisonger, Mallikarjunarao, Gillespie, "The Yaw Stability of
//             Tractor-Semitrailers during Cornering", UMTRI-79-21 / DOT HS 805 141 (roll
//             stiffness, roll centres, tire data for US heavy trucks).
//  [Winkler-00] Winkler & Ervin, "Rollover of Heavy Commercial Vehicles", UMTRI-99-19 (2000)
//             (static rollover thresholds 0.30–0.40 g for loaded vans).
//  [FMCSA]    23 CFR 658.17: 12,000 lb steer (common practice), 34,000 lb tandem, 80,000 lb gross.
//  [TMC]      TMC/ATA tire load tables, 11R22.5 / 295/75R22.5 load range G: ~6,040 lb dual.
import { G, lbToKg, kgToLb, ftToM, mToFt, clamp } from './units.js';

export const MAX_GROSS_KG = lbToKg(80000);
export const LIMITS_LB = { steer: 12000, drive: 34000, trailer: 34000, gross: 80000 };

// Kept for older imports; the full surface model lives in environment.js.
export const ROAD_MU = { dry: 0.8, wet: 0.5, snow: 0.3, ice: 0.1 };

const IN = 0.0254;

// ---- tractor: typical 6x4 sleeper, unloaded ~19,000 lb (11,000 steer / 8,000 drives)
export const TRACTOR = {
  mass: 8600,
  wheelbase: 5.8,            // steer axle to drive tandem centre (228 in)
  steerShare: 5000 / 8600,   // static share of tractor weight on the steer axle
  driveSpread: 52 * IN,      // drive tandem axle spacing
  yawInertia: 42000,         // kg m^2, estimate
  sprungCgHeight: 1.25,      // m, estimate
  sideArea: 10.0, cpHeight: 1.9, frontalArea: 10.0,
  length: 6.6, width: 2.59,
  fifthWheelHeight: 1.22,    // 48 in coupling height
};

// ---- axle hardware (per axle)
export const AXLE_HW = {
  steer: { unsprung: 680, track: 2.05, tires: 2, tireRated: lbToKg(6600) * G,
    suspRoll: 194e3,      // N m/rad, multi-leaf steer axle ≈ 30,000 in-lb/deg [UMTRI-83]
    rollCentre: 0.60 },   // m, leaf spring axle [UMTRI-83] estimate
  drive: { unsprung: 1150, track: 1.83, tires: 4, tireRated: lbToKg(6040) * G,
    suspRoll: 585e3,      // air ride ≈ 90,000 in-lb/deg per axle [UMTRI-83] estimate
    rollCentre: 0.75 },
  trailer: { unsprung: 700, track: 1.83, tires: 4, tireRated: lbToKg(6040) * G,
    suspRoll: 450e3,      // trailer air ride ≈ 70,000 in-lb/deg per axle, estimate
    rollCentre: 0.65 },
};
export const UNSPRUNG_CG_H = 0.52;       // wheel centre of a 22.5 in wheel / 11R22.5 tire
export const TIRE_VERT_STIFF_100PSI = 788e3; // N/m per tire ≈ 4,500 lb/in [UMTRI-83]
export const ROLL_DAMPING_TAU = 0.1;     // s: per-axle roll damping C = tau * K, estimate
export const FIFTH_WHEEL = { rollStiffness: 6e6, plateHalfWidth: 0.45 }; // estimate; 36 in plate

// ---- trailers. Lengths m, masses kg. tandem = kingpin to tandem centre range/default in ft.
export const TRAILER_TYPES = {
  dryvan: { label: '53 ft dry van', length: 16.15, tare: 6800, floorH: 1.22, topH: 4.11,
    kingpinFromFront: 0.9, tandemFt: [30, 41.5, 40], spread: 49 * IN, tareCgFromKingpin: 7.5,
    tareSprungCgH: 1.75, csFactor: 1.0, capacityKg: 24000 },
  reefer: { label: '53 ft reefer', length: 16.15, tare: 7500, floorH: 1.25, topH: 4.11,
    kingpinFromFront: 0.9, tandemFt: [30, 41.5, 40], spread: 49 * IN, tareCgFromKingpin: 7.0,
    tareSprungCgH: 1.85, csFactor: 1.0, capacityKg: 23000 },
  flatbed: { label: '48 ft flatbed', length: 14.63, tare: 5000, floorH: 1.5, topH: 1.5,
    kingpinFromFront: 0.9, tandemFt: [28, 38, 36], spread: 49 * IN, tareCgFromKingpin: 6.5,
    tareSprungCgH: 1.25, csFactor: 0.9, capacityKg: 26000, maxCargoCgFt: 4.25 },
  tanker: { label: '42 ft liquid tanker', length: 12.8, tare: 5900, floorH: 1.2, topH: 3.2,
    kingpinFromFront: 0.9, tandemFt: [29, 34, 32.8], spread: 49 * IN, tareCgFromKingpin: 5.8,
    tareSprungCgH: 1.85, csFactor: 0.65, capacityKg: 25000 },
};

export const TRAILER_WIDTH = 2.59;
export const UNDERCARRIAGE_AREA = 2.0;

export function defaultInputs() {
  return {
    speedMph: 60, windMph: 35, gustMph: 50, windDirDeg: 90,
    gustsPerMin: 3, gustRiseS: 2.5, turbulence: 0.15,
    trailerType: 'dryvan', cargoLb: 0, cargoCgFt: 4, cargoPosFt: null,
    tandemFt: null, fifthWheelIn: 12,
    road: 'dry', exposure: 'open', reactionS: 0.6,
    tirePsi: 105, altitudeFt: 0, tempF: 59,
  };
}

// Tire vertical stiffness rises roughly linearly with inflation (estimate).
export const tireVertStiffness = (psi) => TIRE_VERT_STIFF_100PSI * (0.4 + 0.6 * psi / 100);

export function buildVehicle(inputs) {
  const typeKey = TRAILER_TYPES[inputs.trailerType] ? inputs.trailerType : 'dryvan';
  const t = TRAILER_TYPES[typeKey];
  const tr = TRACTOR;
  const psi = clamp(inputs.tirePsi ?? 105, 60, 130);

  // --- cargo, clamped to legal gross and trailer capacity
  const maxCargo = Math.max(0, Math.min(t.capacityKg, MAX_GROSS_KG - tr.mass - t.tare));
  const requested = Math.max(0, lbToKg(inputs.cargoLb ?? 0));
  const cargo = Math.min(requested, maxCargo);
  const cargoClamped = requested > maxCargo + 1e-6;

  // --- cargo placement along the deck (centre from trailer nose)
  const deckEnd = 0.3;
  const posDefault = t.length / 2;
  let xc = inputs.cargoPosFt == null ? posDefault : ftToM(inputs.cargoPosFt);
  if (typeKey === 'tanker') xc = posDefault;
  xc = clamp(xc, deckEnd + 1.0, t.length - deckEnd - 1.0);
  const cargoLen = Math.min(t.length - 2 * deckEnd, 2 * Math.min(xc - deckEnd, t.length - deckEnd - xc));

  // --- cargo height, side area, centre of pressure
  let cargoCgH, cargoHeight, sideArea, cpHeight, cargoCgClampedFt = inputs.cargoCgFt ?? 4;
  if (typeKey === 'tanker') {
    const dia = t.topH - t.floorH;
    const fill = clamp(cargo / t.capacityKg, 0, 1);
    cargoCgH = t.floorH + fill * dia / 2;   // liquid settles low in the barrel
    cargoHeight = fill * dia;
    sideArea = t.length * dia + UNDERCARRIAGE_AREA;
    cpHeight = t.floorH + dia / 2;
  } else if (typeKey === 'flatbed') {
    cargoCgClampedFt = clamp(inputs.cargoCgFt ?? 3, 0.5, t.maxCargoCgFt);
    const above = ftToM(cargoCgClampedFt);
    cargoCgH = t.floorH + above;
    cargoHeight = cargo > 0 ? 2 * above : 0;
    const deckSide = t.length * 0.45;
    const cargoSide = cargoLen * cargoHeight * 0.8; // gaps between pieces
    sideArea = deckSide + cargoSide + UNDERCARRIAGE_AREA;
    cpHeight = (deckSide * (t.floorH - 0.2) + cargoSide * (t.floorH + cargoHeight / 2)
      + UNDERCARRIAGE_AREA * 0.8) / sideArea;
  } else {
    const boxH = t.topH - t.floorH;
    cargoCgClampedFt = clamp(inputs.cargoCgFt ?? 4, 0.3, mToFt(boxH * 0.9));
    const above = ftToM(cargoCgClampedFt);
    cargoCgH = t.floorH + above;
    cargoHeight = 2 * above;
    sideArea = t.length * boxH + UNDERCARRIAGE_AREA;
    cpHeight = (t.length * boxH * (t.floorH + boxH / 2) + UNDERCARRIAGE_AREA * 0.8) / sideArea;
  }

  // --- trailer geometry (x measured rearward from kingpin)
  const tandemM = ftToM(clamp(inputs.tandemFt ?? t.tandemFt[2], t.tandemFt[0], t.tandemFt[1]));
  const m2 = t.tare + cargo;
  const xCargo = xc - t.kingpinFromFront;
  const xCg = (t.tare * t.tareCgFromKingpin + cargo * xCargo) / m2;
  const un2 = 2 * AXLE_HW.trailer.unsprung;
  const tareSprung = t.tare - un2;
  const m2s = tareSprung + cargo;
  const h2s = (tareSprung * t.tareSprungCgH + cargo * cargoCgH) / m2s;
  const cgH = (m2s * h2s + un2 * UNSPRUNG_CG_H) / m2;
  const izz = t.tare * (t.length ** 2 / 12 + (t.tareCgFromKingpin - xCg) ** 2)
    + cargo * (cargoLen ** 2 / 12 + (xCargo - xCg) ** 2);
  const boxH = Math.max(0.5, t.topH - t.floorH);
  const ixxSprung = tareSprung * ((TRAILER_WIDTH ** 2 + boxH ** 2) / 12 + (t.tareSprungCgH - h2s) ** 2)
    + cargo * ((TRAILER_WIDTH ** 2 + cargoHeight ** 2) / 12 + (cargoCgH - h2s) ** 2);

  // --- tractor geometry
  const fwAhead = clamp((inputs.fifthWheelIn ?? 12) * IN, 0, 0.75);
  const a1 = tr.wheelbase * (1 - tr.steerShare);
  const b1 = tr.wheelbase - a1;
  const un1 = AXLE_HW.steer.unsprung + 2 * AXLE_HW.drive.unsprung;
  const m1s = tr.mass - un1;
  const h1 = (m1s * tr.sprungCgHeight + un1 * UNSPRUNG_CG_H) / tr.mass;
  const ixx1 = m1s * (tr.width ** 2 + 2.6 ** 2) / 12;   // cab + frame box, estimate

  // --- static loads
  const W1 = tr.mass * G, W2 = m2 * G;
  const trailerTandem = W2 * xCg / tandemM;
  const kingpin = W2 - trailerTandem;
  const steer = W1 * b1 / tr.wheelbase + kingpin * fwAhead / tr.wheelbase;
  const drive = W1 + kingpin - steer;

  // --- axles (x from own body CG)
  const kt = tireVertStiffness(psi);
  const axle = (name, body, x, hwKey, Fz0) => {
    const hw = AXLE_HW[hwKey];
    const perSide = hw.tires / 2;
    const tireRoll = perSide * kt * hw.track ** 2 / 2;
    const K = hw.suspRoll * tireRoll / (hw.suspRoll + tireRoll);
    return { name, body, x, kind: hwKey, Fz0, tires: hw.tires, track: hw.track,
      tireRated: hw.tireRated, unsprung: hw.unsprung, rollCentre: hw.rollCentre,
      suspRoll: hw.suspRoll, tireRoll, K, C: ROLL_DAMPING_TAU * K };
  };
  const ds = tr.driveSpread / 2, ts = t.spread / 2;
  const e2 = tandemM - xCg;
  const axles = [
    axle('Steer', 0, a1, 'steer', steer),
    axle('Drive 1', 0, -b1 + ds, 'drive', drive / 2),
    axle('Drive 2', 0, -b1 - ds, 'drive', drive / 2),
    axle('Trailer 1', 1, -e2 + ts, 'trailer', trailerTandem / 2),
    axle('Trailer 2', 1, -e2 - ts, 'trailer', trailerTandem / 2),
  ];

  const trailerK = axles[3].K + axles[4].K;
  const trailer = {
    type: typeKey, label: t.label,
    mass: m2, cargo, tare: t.tare, sprungMass: m2s, sprungCgHeight: h2s,
    length: t.length, width: TRAILER_WIDTH, floorH: t.floorH, topH: t.topH,
    kingpinFromFront: t.kingpinFromFront,
    hitch: xCg,                       // kingpin is this far ahead of trailer CG
    axle: e2,                         // tandem centre this far behind trailer CG
    wheelbase: tandemM, tandemRangeFt: t.tandemFt, spread: t.spread,
    yawInertia: izz, rollInertiaCg: ixxSprung,
    cgHeight: cgH, sideArea, cpHeight, csFactor: t.csFactor,
    frontalArea: typeKey === 'flatbed' ? 3 + cargoHeight * 2.4 : 10.5,
    cargoPos: xc, cargoLen, cargoHeight,
    // legacy lumped roll values (v1 dynamics)
    track: AXLE_HW.trailer.track, rollCenterH: AXLE_HW.trailer.rollCentre,
    rollStiffness: trailerK,
  };
  trailer.rollInertia = ixxSprung + m2s * (h2s - trailer.rollCenterH) ** 2;
  trailer.rollDamping = 2 * 0.25 * Math.sqrt(trailer.rollStiffness * trailer.rollInertia);

  const tractor = {
    mass: tr.mass, sprungMass: m1s, sprungCgHeight: tr.sprungCgHeight, yawInertia: tr.yawInertia,
    rollInertiaCg: ixx1,
    steer: a1, drive: b1, hitch: b1 - fwAhead, fifthWheelAhead: fwAhead,
    wheelbase: tr.wheelbase, cgHeight: h1,
    sideArea: tr.sideArea, cpHeight: tr.cpHeight, frontalArea: tr.frontalArea,
    length: tr.length, width: tr.width, fifthWheelHeight: tr.fifthWheelHeight,
    trackSteer: AXLE_HW.steer.track, trackDrive: AXLE_HW.drive.track,
  };

  const lb = (N) => kgToLb(N / G);
  const scale = {
    steerLb: lb(steer), driveLb: lb(drive), trailerLb: lb(trailerTandem), grossLb: lb(W1 + W2),
  };
  scale.over = { steer: scale.steerLb > LIMITS_LB.steer, drive: scale.driveLb > LIMITS_LB.drive,
    trailer: scale.trailerLb > LIMITS_LB.trailer, gross: scale.grossLb > LIMITS_LB.gross + 1 };

  return {
    tractor, trailer, axles, scale, cargoClamped, maxCargoKg: maxCargo, cargoCgClampedFt,
    tirePsi: psi, fifthWheel: { ...FIFTH_WHEEL, height: tr.fifthWheelHeight },
    staticLoads: { steer, drive, trailer: trailerTandem, kingpin },
  };
}

// Quasi-static rollover threshold (lateral acceleration in g at which an axle group's
// inner wheels lift), for each end of the rig. Classic compliant-suspension form:
//   lift when  m_s a h_s + m_s g h' φ + m_u a h_u = Fz T / 2,   φ = m_s a h' / (K − m_s g h')
// Sprung mass is apportioned to each axle group by its static load share.
export function staticRolloverThreshold(veh) {
  const { tractor: T, trailer: R, axles } = veh;
  // Sprung mass carried by each axle group, by static lever arms.
  const trailerUns = axles[3].unsprung + axles[4].unsprung;
  const trailerSprungTandem = R.sprungMass * (veh.staticLoads.trailer / G - trailerUns) / (R.mass - trailerUns);
  const trailerSprungKp = R.sprungMass - trailerSprungTandem;
  const driveShare1 = T.steer / T.wheelbase;            // tractor CG lever
  const steerShareKp = T.fifthWheelAhead / T.wheelbase; // kingpin load reaching the steer axle
  const mix = (parts) => {
    const ms = parts.reduce((s, [m]) => s + m, 0);
    return { ms, hs: parts.reduce((s, [m, h]) => s + m * h, 0) / ms };
  };
  const groups = [
    { name: 'Trailer tandem', ax: [axles[3], axles[4]], ...mix([[trailerSprungTandem, R.sprungCgHeight]]) },
    { name: 'Drive tandem', ax: [axles[1], axles[2]], ...mix([[T.sprungMass * driveShare1, T.sprungCgHeight],
      [trailerSprungKp * (1 - steerShareKp), R.sprungCgHeight]]) },
    { name: 'Steer axle', ax: [axles[0]], ...mix([[T.sprungMass * (1 - driveShare1), T.sprungCgHeight],
      [trailerSprungKp * steerShareKp, R.sprungCgHeight]]) },
  ];
  let best = null;
  for (const g of groups) {
    const K = g.ax.reduce((s, a) => s + a.K, 0);
    const Fz = g.ax.reduce((s, a) => s + a.Fz0, 0);
    const mu = g.ax.reduce((s, a) => s + a.unsprung, 0);
    const track = g.ax[0].track, hr = g.ax[0].rollCentre;
    const hp = g.hs - hr;
    const denom = K - g.ms * G * hp;
    // a * [ms hs + mu hu + ms^2 g h'^2/(K - ms g h')] = Fz T/2
    const coef = g.ms * g.hs + mu * UNSPRUNG_CG_H + (denom > 0 ? g.ms * g.ms * G * hp * hp / denom : 1e9);
    const a = (Fz * track / 2) / coef;
    const res = { name: g.name, g: a / G };
    if (!best || res.g < best.g) best = res;
  }
  return best;
}
