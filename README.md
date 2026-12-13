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

## v2 model additions

- **Axles:** five individual axles with tandem slide, fifth-wheel position and cargo placement. A scale ticket checks them against the 12k / 34k / 34k / 80k lb limits.
- **Roll:** separate tractor and trailer roll, coupled at the fifth wheel. Each axle has suspension and tire roll stiffness, a roll centre and unsprung mass. Lift saturation names the first axle to lift, and a rig counts as rolled over once a body leans past 12°.
- **Tires and road:** tire relaxation length; nine surfaces with peak and sliding grip, speed and load sensitivity; Horne hydroplaning from tire pressure.
- **Air:** air density from elevation and temperature.
- **Steering:** hand-wheel angle and rim pull from the tires' aligning moment, plus a steady-state counter-steer solver and a critical-crosswind bisection (`src/steady.js`).
- **Gusts:** a rise-time control. The risk map uses the turbulence setting and adds a steering-workload caution.
- **Page:** a math section with KaTeX equations and live values.
