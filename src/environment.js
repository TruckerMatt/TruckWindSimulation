// Environment: air density, road surfaces, tire-road friction and hydroplaning.
//
// Sources:
//  [ISA]     International Standard Atmosphere, troposphere: p = p0 (1 − 2.25577e-5 h)^5.25588.
//  [VTI-01]  Wallman & Åström, "Friction measurement methods and the correlation between road
//            friction and traffic safety", VTI Meddelande 911A (2001): typical μ ranges —
//            dry 0.8–1.0, wet 0.5–0.8, packed snow 0.2–0.3, loose snow 0.2–0.4, black ice 0.1–0.2,
//            wet ice 0.05–0.1 (passenger-car tires).
//  [UMTRI]   Fancher et al., truck tire traction data: heavy-truck tires reach roughly 75–85 % of
//            car-tire friction; peak-to-slide ratio ≈ 0.7–0.8; μ falls slowly with load.
//  [PIARC]   PIARC wet-friction / speed gradient: wet μ drops roughly 4–8 % per 10 mph.
//  [Horne]   Horne, Yager & Ivey (1986), ASTM STP 929: truck hydroplaning speed
//            V_p [mph] = 7.95 √(p · 1.4 / FAR), FAR = tire footprint aspect ratio (width/length).
// Values below are for truck tires and are estimates within these ranges.
import { clamp } from './units.js';

export const R_AIR = 287.05; // J/(kg K)

export function airDensity(altitudeFt = 0, tempF = 59) {
  const h = Math.max(-500, altitudeFt) * 0.3048;
  const p = 101325 * Math.pow(1 - 2.25577e-5 * h, 5.25588);
  const T = (tempF - 32) * 5 / 9 + 273.15;
  return p / (R_AIR * T);
}

// mu: peak lateral friction at 20 mph; slide: fully sliding / peak;
// grad: fractional loss of peak per 10 mph above 20 mph; planing: susceptible to hydroplaning.
export const SURFACES = {
  dryAsphalt: { label: 'Dry asphalt', mu: 0.80, slide: 0.75, grad: 0.005 },
  dryConcrete: { label: 'Dry concrete', mu: 0.85, slide: 0.75, grad: 0.005 },
  wet: { label: 'Wet pavement', mu: 0.55, slide: 0.70, grad: 0.05 },
  standingWater: { label: 'Standing water', mu: 0.45, slide: 0.70, grad: 0.07, planing: true },
  slush: { label: 'Slush', mu: 0.20, slide: 0.85, grad: 0.04, planing: true },
  packedSnow: { label: 'Packed snow', mu: 0.25, slide: 0.80, grad: 0.01 },
  looseSnow: { label: 'Loose snow', mu: 0.20, slide: 0.85, grad: 0.015 },
  blackIce: { label: 'Black ice', mu: 0.10, slide: 0.80, grad: 0.01 },
  wetIce: { label: 'Wet ice (near 32 °F)', mu: 0.05, slide: 0.80, grad: 0.01 },
};
const LEGACY = { dry: 'dryAsphalt', wet: 'wet', snow: 'packedSnow', ice: 'blackIce' };
export const surfaceKey = (k) => (SURFACES[k] ? k : LEGACY[k] ?? 'dryAsphalt');

// Footprint aspect ratio grows as a tire is unloaded (shorter footprint). Estimate.
export const footprintAspect = (FzTire, rated) => 0.9 * Math.pow(Math.max(0.05, FzTire / rated), -0.35);

export function hydroplaneSpeedMph(psi, FzTire, rated) {
  return 7.95 * Math.sqrt(psi * 1.4 / footprintAspect(FzTire, rated));
}

// Friction available to one tire. speed in m/s.
export function tireFriction(surface, speed, FzTire, rated, psi = 105) {
  const s = SURFACES[surfaceKey(surface)];
  const mph = Math.abs(speed) / 0.44704;
  let peak = s.mu * Math.max(0.3, 1 - s.grad * Math.max(0, mph - 20) / 10);
  // load sensitivity: about −8 % per doubling of load
  peak *= clamp(Math.pow(Math.max(0.05, FzTire / rated), -0.12), 0.9, 1.2);
  let vHydro = Infinity, hydroplaning = false;
  if (s.planing) {
    vHydro = hydroplaneSpeedMph(psi, FzTire, rated) * (surface === 'slush' ? 0.85 : 1);
    const r = mph / vHydro;
    const f = Math.max(0.05, 1 - r ** 4);
    peak *= f;
    hydroplaning = r >= 0.97;
  }
  return { peak, slide: peak * s.slide, vHydroMph: vHydro, hydroplaning };
}
