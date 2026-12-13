// Fiala brush tire model (lateral). alpha is the slip angle in rad, defined so the
// returned force has the same sign as alpha. Calpha: cornering stiffness (N/rad),
// muFz: available lateral friction force (N).
export function fialaLateral(alpha, Calpha, muFz) {
  if (!(muFz > 0)) return 0;
  const z = Math.tan(Math.max(-1.5, Math.min(1.5, alpha)));
  const zSlide = 3 * muFz / Calpha;
  if (Math.abs(z) >= zSlide) return Math.sign(z) * muFz;
  const a = Calpha * z;
  return a - (a * Math.abs(a)) / (3 * muFz) + (a * a * a) / (27 * muFz * muFz);
}

// Lateral friction left after longitudinal force Fx is used (friction ellipse).
export function lateralCapacity(muFz, Fx) {
  const r = muFz * muFz - Fx * Fx;
  return r > 0 ? Math.sqrt(r) : 0;
}

// Fiala up to the peak, then decaying toward sliding friction as slip grows further.
export function fialaWithSlide(alpha, Calpha, peakFz, slideFz) {
  if (!(peakFz > 0)) return 0;
  const z = Math.tan(Math.max(-1.5, Math.min(1.5, alpha)));
  const zSlide = 3 * peakFz / Calpha;
  if (Math.abs(z) < zSlide) return fialaLateral(alpha, Calpha, peakFz);
  const over = (Math.abs(z) - zSlide) / zSlide;
  return Math.sign(z) * (slideFz + (peakFz - slideFz) * Math.exp(-2 * over));
}

// Pneumatic trail of the brush model: t = a · s(1−s)^3 / (1 − (1−s)^3), s = |tan α|/tan α_sl.
// a = half contact length. Self-aligning moment = t · Fy.
export function pneumaticTrail(alpha, Calpha, muFz, a) {
  if (!(muFz > 0)) return 0;
  const s = Math.min(1, Math.abs(Math.tan(alpha)) * Calpha / (3 * muFz));
  if (s >= 1) return 0;
  if (s < 1e-6) return a / 3;
  const q = (1 - s) ** 3;
  return a * s * q / (1 - q);
}

// Contact half-length of a truck tire: ~0.12 m (≈ 9.5 in patch) at rated load. Estimate.
export const contactHalfLength = (FzTire, rated) => 0.12 * Math.pow(Math.max(0.02, FzTire / rated), 0.7);
