// Unit conversions and physical constants. Physics runs in SI.
export const G = 9.81;            // m/s^2
export const RHO_AIR = 1.225;     // kg/m^3, sea level, 15 C
export const MPH = 0.44704;       // m/s per mph
export const LB = 0.45359237;     // kg per lb
export const FT = 0.3048;         // m per ft
export const DEG = Math.PI / 180; // rad per degree

export const mphToMs = (v) => v * MPH;
export const msToMph = (v) => v / MPH;
export const lbToKg = (m) => m * LB;
export const kgToLb = (m) => m / LB;
export const ftToM = (x) => x * FT;
export const mToFt = (x) => x / FT;
export const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));
