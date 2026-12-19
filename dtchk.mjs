import { Simulation } from '/home/user/TruckWindSimulation/src/simulation.js';
import { defaultInputs } from '/home/user/TruckWindSimulation/src/vehicle-config.js';
for (const dt of [0.01, 0.005, 0.0025]) {
  const sim = new Simulation({ ...defaultInputs(), combo: 'triples', cargoLb: 0, windMph: 40, gustMph: 55, gustsPerMin: 4, turbulence: 0.2, speedMph: 65 }, 3, { warmup: 20 });
  sim.dt = dt;
  let pin = 0, sw = 0;
  while (sim.elapsed < 20 && !sim.failure) { sim.step(); sim.aux.pintle.forEach(p => p && (pin = Math.max(pin, Math.abs(p.lat)))); sw = Math.max(sw, Math.abs(sim.metrics.rearSwingDeg)); }
  console.log('dt', dt, sim.failure?.type ?? 'ok', 'max pintle lat mm', (pin*1000).toFixed(2), 'swing', sw.toFixed(2), 'hand', sim.metrics.handWheelDeg.toFixed(2));
}
