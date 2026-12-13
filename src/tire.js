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
