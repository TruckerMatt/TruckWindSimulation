// Vehicle geometry, masses and derived properties for a US 5-axle tractor-semitrailer.
// Positions along a body are measured from that body's CG, +x forward.
import { G, lbToKg, ftToM, clamp } from './units.js';

export const MAX_GROSS_KG = 36287; // 80,000 lb

export const ROAD_MU = { dry: 0.8, wet: 0.5, snow: 0.3, ice: 0.1 };

// Tractor: typical 6x4 sleeper, unloaded 8,600 kg (5,000 steer / 3,600 drive).
export const TRACTOR = {
  mass: 8600,
  wheelbase: 5.8,          // steer axle to drive tandem centre, m
  steerShare: 5000 / 8600, // static share of tractor weight on steer axle
  hitchAheadOfDrive: 0.3,  // fifth wheel ahead of drive tandem centre, m
  yawInertia: 42000,       // kg m^2
  cgHeight: 1.1,
  sideArea: 10.0,          // m^2
  cpHeight: 1.9,
  frontalArea: 10.0,
  length: 6.6, width: 2.59,
  trackSteer: 2.05, trackDrive: 1.85,
};

// Trailer types. Lengths in m, masses in kg.
export const TRAILER_TYPES = {
  dryvan: { label: '53 ft dry van', length: 16.15, tare: 6800, floorH: 1.22, topH: 4.11,
    kingpinFromFront: 0.9, tandemFromKingpin: 12.2, tareCgFromKingpin: 7.5, tareCgH: 1.45,
    csFactor: 1.0, capacityKg: 24000 },
  reefer: { label: '53 ft reefer', length: 16.15, tare: 7500, floorH: 1.25, topH: 4.11,
    kingpinFromFront: 0.9, tandemFromKingpin: 12.2, tareCgFromKingpin: 7.0, tareCgH: 1.55,
    csFactor: 1.0, capacityKg: 23000 },
  flatbed: { label: '48 ft flatbed', length: 14.63, tare: 5000, floorH: 1.5, topH: 1.5,
    kingpinFromFront: 0.9, tandemFromKingpin: 11.0, tareCgFromKingpin: 6.5, tareCgH: 1.1,
    csFactor: 0.9, capacityKg: 26000 },
  tanker: { label: '42 ft liquid tanker', length: 12.8, tare: 5900, floorH: 1.2, topH: 3.2,
    kingpinFromFront: 0.9, tandemFromKingpin: 10.0, tareCgFromKingpin: 5.8, tareCgH: 1.6,
    csFactor: 0.65, capacityKg: 25000 },
};

export const TRAILER_WIDTH = 2.59;
export const TRAILER_TRACK = 1.85;       // effective dual-tire track, m
export const TRAILER_ROLL_CENTER_H = 0.75;
export const TRAILER_ROLL_STIFFNESS = 2.5e6; // N m/rad, tandem + fifth-wheel coupling + tires
export const TRAILER_ROLL_DAMPING_RATIO = 0.25;
export const UNDERCARRIAGE_AREA = 2.0;   // m^2, tandem, landing gear, frame

export function defaultInputs() {
  return {
    speedMph: 60, windMph: 35, gustMph: 50, windDirDeg: 90,
    gustsPerMin: 3, turbulence: 0.15,
    trailerType: 'dryvan', cargoLb: 0, cargoCgFt: 4,
    road: 'dry', exposure: 'open', reactionS: 0.6,
  };
}

export function buildVehicle(inputs) {
  const t = TRAILER_TYPES[inputs.trailerType] ?? TRAILER_TYPES.dryvan;
  const tr = TRACTOR;

  // --- cargo, clamped to legal gross
  const maxCargo = Math.max(0, Math.min(t.capacityKg, MAX_GROSS_KG - tr.mass - t.tare));
  const requested = Math.max(0, lbToKg(inputs.cargoLb ?? 0));
  const cargo = Math.min(requested, maxCargo);
  const cargoClamped = requested > maxCargo + 1e-6;

  // --- cargo geometry
  let cargoCgH, cargoLen, cargoHeight, sideArea, cpHeight;
  const boxLen = t.length;
  if (inputs.trailerType === 'tanker') {
    const dia = t.topH - t.floorH;
    const fill = clamp(cargo / t.capacityKg, 0, 1);
    cargoCgH = t.floorH + fill * dia / 2;           // liquid settles low in the barrel
    cargoLen = boxLen - 1.0; cargoHeight = fill * dia;
    sideArea = boxLen * dia + UNDERCARRIAGE_AREA;
    cpHeight = t.floorH + dia / 2;
  } else if (inputs.trailerType === 'flatbed') {
    const above = clamp(ftToM(inputs.cargoCgFt ?? 3), 0.1, 1.3);
    cargoCgH = t.floorH + above;
    cargoHeight = cargo > 0 ? 2 * above : 0;
    cargoLen = 0.85 * boxLen;
    const deckSide = boxLen * 0.45;
    const cargoSide = cargoLen * cargoHeight * 0.8; // gaps between pieces
    sideArea = deckSide + cargoSide + UNDERCARRIAGE_AREA;
    cpHeight = (deckSide * (t.floorH - 0.2) + cargoSide * (t.floorH + cargoHeight / 2)
      + UNDERCARRIAGE_AREA * 0.8) / sideArea;
  } else {
    const boxH = t.topH - t.floorH;
    const above = clamp(ftToM(inputs.cargoCgFt ?? 4), 0.1, boxH * 0.9);
    cargoCgH = t.floorH + above;
    cargoHeight = 2 * above; cargoLen = boxLen - 0.4;
    sideArea = boxLen * boxH + UNDERCARRIAGE_AREA;
    cpHeight = (boxLen * boxH * (t.floorH + boxH / 2) + UNDERCARRIAGE_AREA * 0.8) / sideArea;
  }

  // --- trailer mass properties (x measured rearward from kingpin)
  const m2 = t.tare + cargo;
  const xCargo = (t.length / 2) - t.kingpinFromFront;
  const xCg = (t.tare * t.tareCgFromKingpin + cargo * xCargo) / m2;
  const cgH = (t.tare * t.tareCgH + cargo * cargoCgH) / m2;
  const izz = t.tare * (t.length ** 2 / 12 + (t.tareCgFromKingpin - xCg) ** 2)
    + cargo * (cargoLen ** 2 / 12 + (xCargo - xCg) ** 2);
  const ixx = t.tare * ((TRAILER_WIDTH ** 2 + (t.topH - t.floorH) ** 2) / 12 + (t.tareCgH - cgH) ** 2)
    + cargo * ((TRAILER_WIDTH ** 2 + cargoHeight ** 2) / 12 + (cargoCgH - cgH) ** 2);

  const trailer = {
    type: inputs.trailerType, label: t.label,
    mass: m2, cargo, tare: t.tare,
    length: t.length, width: TRAILER_WIDTH, floorH: t.floorH, topH: t.topH,
    kingpinFromFront: t.kingpinFromFront,
    hitch: xCg,                       // kingpin is this far ahead of trailer CG
    axle: t.tandemFromKingpin - xCg,  // tandem centre this far behind trailer CG
    wheelbase: t.tandemFromKingpin,
    yawInertia: izz, rollInertiaCg: ixx,
    cgHeight: cgH, sideArea, cpHeight, csFactor: t.csFactor,
    frontalArea: inputs.trailerType === 'flatbed' ? 3 + cargoHeight * 2.4 : 10.5,
    track: TRAILER_TRACK, rollCenterH: TRAILER_ROLL_CENTER_H,
    rollStiffness: TRAILER_ROLL_STIFFNESS,
  };
  const iRoll = ixx + m2 * (cgH - trailer.rollCenterH) ** 2;
  trailer.rollDamping = 2 * TRAILER_ROLL_DAMPING_RATIO * Math.sqrt(trailer.rollStiffness * iRoll);
  trailer.rollInertia = iRoll;

  const a1 = tr.wheelbase * (1 - tr.steerShare);
  const b1 = tr.wheelbase - a1;
  const tractor = {
    mass: tr.mass, yawInertia: tr.yawInertia,
    steer: a1, drive: b1, hitch: b1 - tr.hitchAheadOfDrive,
    wheelbase: tr.wheelbase, cgHeight: tr.cgHeight,
    sideArea: tr.sideArea, cpHeight: tr.cpHeight, frontalArea: tr.frontalArea,
    length: tr.length, width: tr.width,
    trackSteer: tr.trackSteer, trackDrive: tr.trackDrive,
  };

  // --- static axle loads (N)
  const W1 = tr.mass * G, W2 = m2 * G;
  const trailerTandem = W2 * xCg / t.tandemFromKingpin;
  const kingpin = W2 - trailerTandem;
  const steer = W1 * b1 / tr.wheelbase + kingpin * tr.hitchAheadOfDrive / tr.wheelbase;
  const drive = W1 + kingpin - steer;

  return {
    tractor, trailer, cargoClamped, maxCargoKg: maxCargo,
    staticLoads: { steer, drive, trailer: trailerTandem, kingpin },
  };
}
