// Vehicle construction: a US 6x4 tractor pulling one semitrailer, or doubles / triples
// joined by A-train converter dollies. The rig is a chain of units (tractor, trailer,
// dolly, trailer, ...); coupling j joins unit j to unit j+1. Positions along a body are
// measured from that body's CG, +x forward. SI units.
//
// Sources for typical values (numbers marked "estimate" are engineering judgement
// within the ranges these give):
//  [UMTRI-83] Ervin, Nisonger, Mallikarjunarao, Gillespie, "The Yaw Stability of
//             Tractor-Semitrailers during Cornering", UMTRI-79-21 / DOT HS 805 141 (roll
//             stiffness, roll centres, tire data for US heavy trucks).
//  [Winkler-00] Winkler & Ervin, "Rollover of Heavy Commercial Vehicles", UMTRI-99-19 (2000)
//             (static rollover thresholds 0.30–0.40 g for loaded vans).
//  [FMCSA]    23 CFR 658.17: 20,000 lb single axle, 34,000 lb tandem, 80,000 lb gross on the
//             Interstate. The 12,000 lb steer figure is tire rating and common practice, not law.
//             Longer combination vehicles (Rocky Mountain doubles, triples) run heavier only
//             under state permits; the gross figures used here are typical, not federal.
//  [TMC]      TMC/ATA tire load tables, 11R22.5 / 295/75R22.5 load range G: ~6,040 lb dual.
import { G, lbToKg, kgToLb, ftToM, mToFt, clamp } from './units.js';

export const MAX_GROSS_KG = lbToKg(80000);
export const LIMITS_LB = { steer: 12000, drive: 34000, trailer: 34000, single: 20000, gross: 80000 };

// Kept for older imports; the full surface model lives in environment.js.
export const ROAD_MU = { dry: 0.8, wet: 0.5, snow: 0.3, ice: 0.1 };

const IN = 0.0254;

// ---- tractors. A typical 6x4 sleeper, unloaded ~19,000 lb (11,000 steer / 8,000 drives),
// pulls singles and Rocky Mountain doubles; doubles and triples usually run behind a 4x2
// day cab, ~15,000 lb on a short wheelbase with one 20,000 lb drive axle (the 5-axle
// "2S1-2" doubles). Day-cab figures are typical spec-sheet values, estimate.
export const TRACTOR = {
  label: '6x4 sleeper', driveAxles: 2,
  mass: 8600,
  wheelbase: 5.8,            // steer axle to drive tandem centre (228 in)
  steerShare: 5000 / 8600,   // static share of tractor weight on the steer axle
  driveSpread: 52 * IN,      // drive tandem axle spacing
  yawInertia: 42000,         // kg m^2, estimate
  sprungCgHeight: 1.25,      // m, estimate
  sideArea: 10.0, cpHeight: 1.9, frontalArea: 10.0,
  length: 6.6, width: 2.59,
  fifthWheelHeight: 1.22,    // 48 in coupling height
  sleeper: true,
};
export const DAYCAB_4X2 = {
  label: '4x2 day cab', driveAxles: 1,
  mass: 6900,                // ~15,200 lb
  wheelbase: 4.32,           // 170 in
  steerShare: 4250 / 6900,   // ~9,400 lb steer / 5,800 lb drive
  driveSpread: 0,
  yawInertia: 20000,         // kg m^2, scaled from the 6x4, estimate
  sprungCgHeight: 1.2,
  sideArea: 7.5, cpHeight: 1.85, frontalArea: 10.0,
  length: 5.4, width: 2.59,
  fifthWheelHeight: 1.22,
  sleeper: false,
};
export const TRACTORS = { sleeper6x4: TRACTOR, daycab4x2: DAYCAB_4X2 };

// Trailer side skirts close the underbody to a crosswind: side force about 10% higher, the
// rolling moment similar (uncertain), drag at small yaw 4–7% lower (CFD, SAE 2023-01-0919;
// Ngo et al., UniSQ). Applied to box trailers only.
export const SKIRTS = { sideForce: 1.10, drag: 0.94 };

// ---- axle hardware (per axle)
export const AXLE_HW = {
  steer: { unsprung: 680, track: 2.05, tires: 2, tireRated: lbToKg(6600) * G,
    suspRoll: 194e3,      // N m/rad, multi-leaf steer axle ≈ 30,000 in-lb/deg [UMTRI-83]
    rollCentre: 0.60 },   // m, leaf spring axle [UMTRI-83] estimate
  drive: { unsprung: 1150, track: 1.83, tires: 4, tireRated: lbToKg(6040) * G,
    suspRoll: 485e3,      // air ride ≈ 75,000 in-lb/deg per axle, estimate
    rollCentre: 0.75 },
  // Trailer suspensions are the stiffest in roll, then the drives, then the steer axle
  // [Winkler-00, fig. 15]. Absolute values are estimates.
  trailer: { unsprung: 700, track: 1.83, tires: 4, tireRated: lbToKg(6040) * G,
    suspRoll: 647e3,      // trailer spring / air ride ≈ 100,000 in-lb/deg per axle, estimate
    rollCentre: 0.65 },
  dolly: { unsprung: 700, track: 1.83, tires: 4, tireRated: lbToKg(6040) * G,
    suspRoll: 647e3,      // converter dolly leaf springs, estimate
    rollCentre: 0.65 },
};
// The tractor frame twists between the steer axle and the fifth wheel (over the drives),
// so the steer suspension's roll stiffness acts in series with the frame's.
export const FRAME_TORSION = 344e3;      // N m/rad ≈ 6 kN·m/deg, ladder frame, estimate
const STEER_SERIES = (k) => k * FRAME_TORSION / (k + FRAME_TORSION);
export const UNSPRUNG_CG_H = 0.52;       // wheel centre of a 22.5 in wheel / 11R22.5 tire
export const TIRE_VERT_STIFF_100PSI = 788e3; // N/m per tire ≈ 4,500 lb/in [UMTRI-83]
export const ROLL_DAMPING_TAU = 0.1;     // s: per-axle roll damping C = tau * K, estimate
// Fifth wheel in roll: the trailer's upper plate rests on the fifth-wheel plate, which passes
// roll moment up to kingpin load × plate half-width. Past that the plate lifts on one side
// and the coupling is free through the kingpin's vertical lash until the locking jaws take
// up the load on the kingpin collar [Winkler-00, "lash in the fifth-wheel coupler"].
export const FIFTH_WHEEL = { rollStiffness: 6e6, plateHalfWidth: 0.45,   // estimate; 36 in plate
  lash: 1.5 * Math.PI / 180,          // rad of free roll once the plate lifts, estimate
  jawStiffness: 6e6,                  // N m/rad once the jaws bear, estimate
  dampingRatio: 0.2 };                // estimate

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
    combo: 'single', rearLoadPct: 100, tractorType: 'auto', skirts: 'none',
    crossSlopePct: 2, curve: 'straight', curveRadiusFt: 2000, shelter: 'none',
    trailerType: 'dryvan', cargoLb: 0, cargoCgFt: 4, cargoPosFt: null,
    tandemFt: null, fifthWheelIn: 12,
    road: 'dry', exposure: 'open', reactionS: 0.6,
    tirePsi: 105, altitudeFt: 0, tempF: 59,
  };
}

// Trailers used in multi-trailer combinations (vans only). A 28 ft "pup" has one axle
// near the rear and a pintle hook on its tail for the next dolly.
export const COMBO_TRAILERS = {
  // ~6,950 lb: aluminium 28 ft pups weigh about 6,000–7,500 lb empty
  pup28: { label: '28 ft pup van', length: 8.69, tare: 3150, floorH: 1.17, topH: 4.11,
    kingpinFromFront: 0.9, tandemFt: [21.5, 21.5, 21.5], axles: 1, spread: 0, tareCgFromKingpin: 3.9,
    tareSprungCgH: 1.7, csFactor: 1.0, capacityKg: 11300 },
  van48: { label: '48 ft dry van', length: 14.63, tare: 6300, floorH: 1.22, topH: 4.11,
    kingpinFromFront: 0.9, tandemFt: [28, 38, 36], spread: 49 * IN, tareCgFromKingpin: 6.8,
    tareSprungCgH: 1.75, csFactor: 1.0, capacityKg: 22000 },
};

// A-train converter dolly: drawbar to a pintle hook on the trailer ahead, fifth wheel over
// a single dual-tire axle. The pintle eye turns and rolls freely, so each trailer-and-dolly
// unit rolls on its own.
export const DOLLY = { mass: 1350, sprungCgH: 0.95, drawbar: 2.1, fwAhead: 0.1, fwHeight: 1.2,
  length: 3.0, width: 2.44, yawInertia: 1300, rollInertiaCg: 150 };   // estimates
const PINTLE_OVERHANG = 0.3;   // m behind the trailer's rear wall
const PINTLE_HEIGHT = 0.9;     // m

export const COMBOS = {
  single: { label: 'Single trailer', trailers: null, grossLb: 80000, tractor: 'sleeper6x4' },
  doubles: { label: 'Doubles (two 28 ft)', trailers: ['pup28', 'pup28'], grossLb: 80000, tractor: 'daycab4x2' },
  rmd: { label: 'Rocky Mountain double (48 + 28 ft)', trailers: ['van48', 'pup28'], grossLb: 105500, tractor: 'sleeper6x4' },
  triples: { label: 'Triples (three 28 ft)', trailers: ['pup28', 'pup28', 'pup28'], grossLb: 110000, tractor: 'daycab4x2' },
};

// Tire vertical stiffness rises roughly linearly with inflation (estimate).
export const tireVertStiffness = (psi) => TIRE_VERT_STIFF_100PSI * (0.4 + 0.6 * psi / 100);

// One trailer as a body. Its own x runs from its CG (+ forward).
function trailerUnit(t, typeKey, cargo, inputs, { usePos, useTandem }) {
  const nAx = t.axles ?? 2;
  const deckEnd = 0.3;
  const posDefault = t.length / 2;
  let xc = !usePos || inputs.cargoPosFt == null ? posDefault : ftToM(inputs.cargoPosFt);
  if (typeKey === 'tanker') xc = posDefault;
  xc = clamp(xc, deckEnd + 1.0, t.length - deckEnd - 1.0);
  const cargoLen = Math.min(t.length - 2 * deckEnd, 2 * Math.min(xc - deckEnd, t.length - deckEnd - xc));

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
    const under = UNDERCARRIAGE_AREA * t.length / 16.15;
    sideArea = t.length * boxH + under;
    cpHeight = (t.length * boxH * (t.floorH + boxH / 2) + under * 0.8) / sideArea;
  }

  // x measured rearward from the kingpin
  const tandemM = ftToM(useTandem ? clamp(inputs.tandemFt ?? t.tandemFt[2], t.tandemFt[0], t.tandemFt[1]) : t.tandemFt[2]);
  const m = t.tare + cargo;
  const xCargo = xc - t.kingpinFromFront;
  const xCg = (t.tare * t.tareCgFromKingpin + cargo * xCargo) / m;
  const un = nAx * AXLE_HW.trailer.unsprung;
  const tareSprung = t.tare - un;
  const ms = tareSprung + cargo;
  const hs = (tareSprung * t.tareSprungCgH + cargo * cargoCgH) / ms;
  const cgH = (ms * hs + un * UNSPRUNG_CG_H) / m;
  const izz = t.tare * (t.length ** 2 / 12 + (t.tareCgFromKingpin - xCg) ** 2)
    + cargo * (cargoLen ** 2 / 12 + (xCargo - xCg) ** 2);
  const boxH = Math.max(0.5, t.topH - t.floorH);
  const ixxSprung = tareSprung * ((TRAILER_WIDTH ** 2 + boxH ** 2) / 12 + (t.tareSprungCgH - hs) ** 2)
    + cargo * ((TRAILER_WIDTH ** 2 + cargoHeight ** 2) / 12 + (cargoCgH - hs) ** 2);
  const e = tandemM - xCg;   // axle group centre this far behind the CG
  const half = (t.spread ?? 0) / 2;
  const axleXs = nAx === 1 ? [-e] : [-e + half, -e - half];
  return {
    kind: 'trailer', type: typeKey, label: t.label,
    mass: m, cargo, tare: t.tare, sprungMass: ms, sprungCgHeight: hs,
    length: t.length, width: TRAILER_WIDTH, floorH: t.floorH, topH: t.topH,
    kingpinFromFront: t.kingpinFromFront,
    hitch: xCg,                       // kingpin is this far ahead of the CG
    axle: e, axleXs, nAxles: nAx,
    wheelbase: tandemM, tandemRangeFt: t.tandemFt, spread: t.spread ?? 0,
    yawInertia: izz, rollInertiaCg: ixxSprung,
    cgHeight: cgH, sideArea, cpHeight, csFactor: t.csFactor,
    skirts: (inputs.skirts === 'side' || inputs.skirts === true) && typeKey !== 'flatbed' && typeKey !== 'tanker',
    frontalArea: typeKey === 'flatbed' ? 3 + cargoHeight * 2.4 : 10.5,
    cargoPos: xc, cargoLen, cargoHeight, cargoCgClampedFt,
    frontX: xCg + t.kingpinFromFront,
    rearHitchX: -(t.length - t.kingpinFromFront - xCg) - PINTLE_OVERHANG,
    capacityKg: t.capacityKg,
  };
}

function dollyUnit() {
  const D = DOLLY, un = AXLE_HW.dolly.unsprung, ms = D.mass - un;
  return {
    kind: 'dolly', label: 'Converter dolly', mass: D.mass, sprungMass: ms, sprungCgHeight: D.sprungCgH,
    cgHeight: (ms * D.sprungCgH + un * UNSPRUNG_CG_H) / D.mass,
    yawInertia: D.yawInertia, rollInertiaCg: D.rollInertiaCg,
    length: D.length, width: D.width, frontX: D.drawbar, fwX: D.fwAhead, fwHeight: D.fwHeight,
    axleXs: [0], nAxles: 1,
  };
}

// Share of a downward force at x (from unit b's CG) that each axle carries, following the
// load path: a trailer rests on its kingpin and its own axles; a dolly and the tractor carry
// whatever sits on their fifth wheel. Pintle hitches carry no vertical load (A-train).
export function loadInfluence(veh, b, x) {
  const out = new Array(veh.axles.length).fill(0);
  const stack = [{ b, x, f: 1 }];
  while (stack.length) {
    const { b: k, x: xk, f } = stack.pop();
    const u = veh.units[k];
    const own = veh.axles.map((a, i) => (a.body === k ? i : -1)).filter((i) => i >= 0);
    if (u.kind === 'tractor') {
      const sSteer = (xk + u.drive) / u.wheelbase;
      for (const i of own) {
        if (veh.axles[i].kind === 'steer') out[i] += f * sSteer;
        else out[i] += f * (1 - sSteer) / (own.length - 1);
      }
    } else if (u.kind === 'trailer') {
      const sKp = (xk + u.axle) / (u.hitch + u.axle);
      for (const i of own) out[i] += f * (1 - sKp) / own.length;
      const c = veh.couplings[k - 1];
      stack.push({ b: k - 1, x: c.xLead, f: f * sKp });
    } else {
      for (const i of own) out[i] += f / own.length;
    }
  }
  return out;
}

// Road: cross slope (positive falls toward the right shoulder, the usual crown on a right
// lane; on a curve it is the superelevation, falling toward the inside) and curvature
// (positive bends left).
export function roadGeometry(inputs) {
  const slope = clamp(inputs.crossSlopePct ?? 0, -10, 10) / 100;
  const R = ftToM(clamp(inputs.curveRadiusFt ?? 2000, 300, 20000));
  const kappa = inputs.curve === 'left' ? 1 / R : inputs.curve === 'right' ? -1 / R : 0;
  return { slope, bank: Math.atan(slope), kappa, radius: kappa ? R : Infinity };
}

export function buildVehicle(inputs) {
  const comboKey = COMBOS[inputs.combo] ? inputs.combo : 'single';
  const combo = COMBOS[comboKey];
  const multi = !!combo.trailers;
  const typeKey = TRAILER_TYPES[inputs.trailerType] ? inputs.trailerType : 'dryvan';
  const specs = multi ? combo.trailers.map((k) => [k, COMBO_TRAILERS[k]]) : [[typeKey, TRAILER_TYPES[typeKey]]];
  const tr = TRACTORS[inputs.tractorType] ?? TRACTORS[combo.tractor];
  const psi = clamp(inputs.tirePsi ?? 105, 60, 130);

  // --- cargo: per trailer in a combination (rear trailers can carry less), clamped to each
  // trailer's capacity and to the combination's gross weight
  const grossKg = lbToKg(combo.grossLb);
  const dollies = specs.length - 1;
  const emptyKg = tr.mass + specs.reduce((s, [, t]) => s + t.tare, 0) + dollies * DOLLY.mass;
  const requested = Math.max(0, lbToKg(inputs.cargoLb ?? 0));
  const rearPct = clamp(inputs.rearLoadPct ?? 100, 0, 150) / 100;
  let cargos = specs.map(([, t], i) => Math.min(t.capacityKg, requested * (i === 0 ? 1 : rearPct)));
  const room = Math.max(0, grossKg - emptyKg);
  const total = cargos.reduce((s, c) => s + c, 0);
  if (total > room) cargos = cargos.map((c) => c * room / total);
  const wanted = specs.map((_, i) => requested * (i === 0 ? 1 : rearPct));
  const cargoClamped = cargos.some((c, i) => wanted[i] > c + 1e-6);
  const maxCargo = Math.min(specs[0][1].capacityKg, room / specs.reduce((s, _, i) => s + (i === 0 ? 1 : rearPct), 0));

  const trailers = specs.map(([k, t], i) => trailerUnit(t, k, cargos[i], inputs, { usePos: !multi, useTandem: !multi }));

  // --- tractor
  const fwAhead = clamp((inputs.fifthWheelIn ?? 12) * IN, 0, 0.75);
  const a1 = tr.wheelbase * (1 - tr.steerShare);
  const b1 = tr.wheelbase - a1;
  const nDrive = tr.driveAxles;
  const un1 = AXLE_HW.steer.unsprung + nDrive * AXLE_HW.drive.unsprung;
  const m1s = tr.mass - un1;
  const h1 = (m1s * tr.sprungCgHeight + un1 * UNSPRUNG_CG_H) / tr.mass;
  const ixx1 = m1s * (tr.width ** 2 + 2.6 ** 2) / 12;   // cab + frame box, estimate
  const tractor = {
    kind: 'tractor', label: 'Tractor', type: tr.label, sleeper: tr.sleeper, driveAxles: nDrive,
    mass: tr.mass, sprungMass: m1s, sprungCgHeight: tr.sprungCgHeight, yawInertia: tr.yawInertia,
    rollInertiaCg: ixx1,
    steer: a1, drive: b1, hitch: b1 - fwAhead, fifthWheelAhead: fwAhead,
    wheelbase: tr.wheelbase, cgHeight: h1,
    sideArea: tr.sideArea, cpHeight: tr.cpHeight, frontalArea: tr.frontalArea,
    length: tr.length, width: tr.width, fifthWheelHeight: tr.fifthWheelHeight,
    trackSteer: AXLE_HW.steer.track, trackDrive: AXLE_HW.drive.track,
    frontX: a1 + 1.0,
  };

  // --- the chain of units and couplings
  const units = [tractor];
  const couplings = [];
  const fw = (lead, follow, xLead, height) => ({ lead, follow, kind: 'fifth', xLead,
    xFollow: units[follow].hitch, height, roll: true });
  trailers.forEach((t, i) => {
    if (i === 0) {
      units.push(t);
      couplings.push(fw(0, 1, -tractor.hitch, tr.fifthWheelHeight));
    } else {
      const lead = units.length - 1;
      const d = dollyUnit();
      units.push(d);
      couplings.push({ lead, follow: lead + 1, kind: 'pintle', xLead: units[lead].rearHitchX,
        xFollow: d.frontX, height: PINTLE_HEIGHT, roll: false });
      units.push(t);
      // The dolly frame sits flat under the trailer's coupler plate: it rolls with the trailer
      // it carries (its own roll would be a ~30 Hz mode of a 200 kg·m² frame).
      d.rollWith = lead + 2;
      couplings.push({ ...fw(lead + 1, lead + 2, d.fwX, d.fwHeight), roll: false, rigidRoll: true });
    }
  });

  // --- axles (x from own body CG)
  const kt = tireVertStiffness(psi);
  const axle = (name, body, x, hwKey) => {
    const hw = AXLE_HW[hwKey];
    const perSide = hw.tires / 2;
    const tireRoll = perSide * kt * hw.track ** 2 / 2;
    const suspRoll = hwKey === 'steer' ? STEER_SERIES(hw.suspRoll) : hw.suspRoll;
    const K = suspRoll * tireRoll / (suspRoll + tireRoll);
    return { name, body, x, kind: hwKey, Fz0: 0, tires: hw.tires, track: hw.track,
      tireRated: hw.tireRated, unsprung: hw.unsprung, rollCentre: hw.rollCentre,
      suspRoll, tireRoll, K, C: ROLL_DAMPING_TAU * K };
  };
  const ds = tr.driveSpread / 2;
  const axles = nDrive === 1 ? [axle('Steer', 0, a1, 'steer'), axle('Drive', 0, -b1, 'drive')]
    : [axle('Steer', 0, a1, 'steer'), axle('Drive 1', 0, -b1 + ds, 'drive'), axle('Drive 2', 0, -b1 - ds, 'drive')];
  const tNames = trailers.length === 1 ? ['Trailer'] : trailers.length === 2 ? ['Lead trailer', 'Rear trailer']
    : ['Lead trailer', 'Middle trailer', 'Rear trailer'];
  let ti = 0, di = 0;
  units.forEach((u, b) => {
    if (u.kind === 'trailer') {
      const nm = tNames[ti++];
      u.name = nm;
      u.axleXs.forEach((x, k) => axles.push(axle(u.axleXs.length > 1 ? `${nm} ${k + 1}` : nm, b, x, 'trailer')));
    } else if (u.kind === 'dolly') {
      u.name = dollies > 1 ? `Dolly ${++di}` : 'Dolly';
      axles.push(axle(u.name, b, 0, 'dolly'));
    }
  });

  const veh = { combo: comboKey, comboLabel: combo.label, units, couplings, axles, tractor,
    road: roadGeometry(inputs),
    trailer: trailers[0], trailers, tirePsi: psi, cargoClamped, maxCargoKg: maxCargo,
    cargoCgClampedFt: trailers[0].cargoCgClampedFt,
    fifthWheel: { ...FIFTH_WHEEL, height: tr.fifthWheelHeight } };

  // --- static loads: every unit's weight along its load path
  units.forEach((u, b) => {
    const inf = loadInfluence(veh, b, 0);
    axles.forEach((a, i) => { a.Fz0 += u.mass * G * inf[i]; });
  });
  couplings.forEach((c) => {
    const f = units[c.follow];
    c.staticLoad = c.kind === 'fifth' ? f.mass * G * f.axle / (f.hitch + f.axle) : 0;
  });

  // --- scale ticket
  const lb = (N) => kgToLb(N / G);
  const sumKind = (k) => axles.filter((a) => a.kind === k).reduce((s, a) => s + a.Fz0, 0);
  const groups = [
    { name: 'Steer axle', lb: lb(sumKind('steer')), limit: LIMITS_LB.steer },
    nDrive === 1 ? { name: 'Drive axle', lb: lb(sumKind('drive')), limit: LIMITS_LB.single }
      : { name: 'Drive tandem', lb: lb(sumKind('drive')), limit: LIMITS_LB.drive },
  ];
  units.forEach((u, b) => {
    if (u.kind === 'tractor') return;
    const ax = axles.filter((a) => a.body === b);
    const single = ax.length === 1;
    groups.push({ name: u.kind === 'dolly' ? `${u.name} axle` : `${u.name} ${single ? 'axle' : 'tandem'}`,
      lb: lb(ax.reduce((s, a) => s + a.Fz0, 0)), limit: single ? LIMITS_LB.single : LIMITS_LB.trailer });
  });
  const grossN = units.reduce((s, u) => s + u.mass * G, 0);
  groups.push({ name: 'Gross', lb: lb(grossN), limit: combo.grossLb });
  groups.forEach((g) => { g.over = g.lb > g.limit + 1; });
  const trailerGroup = groups[2];
  const scale = {
    steerLb: groups[0].lb, driveLb: groups[1].lb, trailerLb: trailerGroup.lb, grossLb: lb(grossN), groups,
  };
  scale.over = { steer: groups[0].over, drive: groups[1].over, trailer: trailerGroup.over,
    gross: groups[groups.length - 1].over };
  veh.scale = scale;
  veh.staticLoads = { steer: sumKind('steer'), drive: sumKind('drive'),
    trailer: axles.filter((a) => a.body === 1).reduce((s, a) => s + a.Fz0, 0), kingpin: couplings[0].staticLoad };
  return veh;
}

// Quasi-static rollover threshold (lateral acceleration in g at which an axle group's
// inner wheels lift), for each axle group. Classic compliant-suspension form:
//   lift when  m_s a h_s + m_s g h' φ + m_u a h_u = Fz T / 2,   φ = m_s a h' / (K − m_s g h')
// Each unit's sprung mass is apportioned to the axles along its load path.
export function staticRolloverThreshold(veh) {
  const groups = new Map();
  const key = (a) => `${a.body}:${a.kind}`;
  veh.axles.forEach((a) => {
    if (!groups.has(key(a))) groups.set(key(a), { ax: [], parts: [] });
    groups.get(key(a)).ax.push(a);
  });
  veh.units.forEach((u, b) => {
    const inf = loadInfluence(veh, b, 0);
    veh.axles.forEach((a, i) => { if (inf[i] > 0) groups.get(key(a)).parts.push([u.sprungMass * inf[i], u.sprungCgHeight]); });
  });
  let best = null;
  for (const g of groups.values()) {
    const ms = g.parts.reduce((s, [m]) => s + m, 0);
    if (!(ms > 0)) continue;
    const hs = g.parts.reduce((s, [m, h]) => s + m * h, 0) / ms;
    const K = g.ax.reduce((s, a) => s + a.K, 0);
    const Fz = g.ax.reduce((s, a) => s + a.Fz0, 0);
    const mu = g.ax.reduce((s, a) => s + a.unsprung, 0);
    const track = g.ax[0].track, hr = g.ax[0].rollCentre;
    const hp = hs - hr;
    const denom = K - ms * G * hp;
    // a * [ms hs + mu hu + ms^2 g h'^2/(K - ms g h')] = Fz T/2
    const coef = ms * hs + mu * UNSPRUNG_CG_H + (denom > 0 ? ms * ms * G * hp * hp / denom : 1e9);
    const a = (Fz * track / 2) / coef;
    const kind = g.ax[0].kind;
    const name = kind === 'steer' ? 'Steer axle' : kind === 'drive' ? (g.ax.length > 1 ? 'Drive tandem' : 'Drive axle')
      : g.ax.length > 1 ? `${veh.units[g.ax[0].body].name} tandem` : g.ax[0].name;
    const res = { name, g: a / G };
    if (!best || res.g < best.g) best = res;
  }
  return best;
}
