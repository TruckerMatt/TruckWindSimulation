# Truck crosswind simulator

A browser physics experiment: how wind speed, gusts, truck speed, load, road surface
and driver reaction affect a tractor-semitrailer. Sliders change everything live; the
page shows the rig in its lane, a rear view of the trailer leaning, gauges for
tip-over / tire grip / lane position, 30-second strip charts, and a speed-vs-wind
risk map for the current setup.

## Run it

No build step. Serve the folder and open `index.html`:

```bash
python3 -m http.server 8000
# then open http://localhost:8000
```

(ES modules don't load from `file://`.)

## Tests

```bash
npm test
```

## Model in brief

- `src/vehicle-config.js` – rig geometry, masses, trailer types (dry van, reefer, flatbed, tanker), static axle loads.
- `src/wind.js` – reported wind (33 ft) scaled to trailer height, turbulence, discrete 1-cosine gusts.
- `src/aero.js` – apparent wind, side force / drag / lift coefficients from high-sided-lorry wind-tunnel trends.
- `src/tire.js` – Fiala brush tire with friction ellipse.
- `src/dynamics.js` – tractor and trailer as two rigid bodies joined at the fifth wheel (Lagrange-multiplier constraint), trailer roll on its suspension, load-transfer ratios per axle group.
- `src/driver.js` – lane-keeping driver with reaction delay, yaw feel, and steering limits.
- `src/simulation.js` – RK4 integration, warm-up, failure detection (rollover, jackknife, trailer swing, blown off the road).
- `src/riskmap.js` – grid of short scenarios classified safe / caution / danger.

This is an experiment, not a safety tool. Design notes are in `docs/superpowers/specs/`.
