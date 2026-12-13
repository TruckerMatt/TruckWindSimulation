# Truck Wind Simulator — Design

## Intent
A personal experiment: see how wind speed, gusts, truck speed, load and road
conditions affect a tractor-semitrailer, and get a feel for when it is time to
slow down or park. Accuracy matters: "simplified but honest", erring toward
more realistic, not toy physics.

## Goals
- Sliders for every input; results update live.
- Animated top view (rig in its lane) and rear view (trailer roll / wheel lift).
- Gauges: rollover margin, tire-slide margin, lane drift.
- Risk map: truck speed vs wind speed, colored safe / caution / danger for the
  current setup.
- Stated assumptions and parameter values visible on the page.

## Non-goals
- Not a certified safety tool or an engineering design code.
- No 3D, no CFD, no multi-vehicle traffic.

## Anti-goals
- Physics that "looks right" but would mislead (e.g. a loaded trailer tipping at
  40 mph wind, or ice behaving like dry pavement).

## Approach (chosen)
Single static web page, no build step: `index.html` + ES modules in `src/`.
Physics in a pure module (`src/physics.js`) testable with `node --test`;
UI/rendering separate. Alternatives considered: a Python notebook (more
accurate tooling but no live sliders/animation for casual use) and a game
engine (overkill). Web page picked for live interactivity.

## Model
- **Vehicle:** articulated single-track ("bicycle") model, tractor + trailer
  joined at the fifth wheel. States: lateral velocity, tractor yaw rate,
  articulation angle and rate, lateral position/heading in lane, plus a trailer
  roll degree of freedom (suspension roll stiffness/damping, CG height).
- **Tires:** per-axle-group lateral force with load-dependent cornering
  stiffness, saturating at μ·Fz (brush/Fiala-style), μ from road surface
  (dry ≈ 0.8, wet ≈ 0.5, snow ≈ 0.25, ice ≈ 0.1).
- **Aero:** relative wind = vehicle velocity + wind vector; aerodynamic yaw
  angle β. Side force and rolling moment from coefficient curves C_Y(β),
  C_RM(β) shaped from published tractor-trailer wind-tunnel data, applied at
  the trailer's (and tractor's) center of pressure. Wind speed scaled from
  10 m reference height to trailer mid-height with a power-law profile.
- **Gusts:** steady wind + continuous turbulence (Dryden-style filtered noise)
  + discrete "1-cosine" gusts with adjustable peak and rise time.
- **Driver:** lane-keeping steering controller with reaction delay and
  limited steer rate, so sudden gusts produce realistic drift.
- **Failure detection:** trailer wheel lift-off (rollover), tire saturation /
  large articulation (slide/jackknife), leaving the lane.

## Inputs (sliders/selects)
Truck speed, wind speed, wind direction, gust strength, gust frequency,
turbulence, trailer type (dry van / reefer / flatbed / tanker), cargo weight,
cargo CG height, road surface, driver reaction time.

## Defaults
53 ft dry van, 13.5 ft tall, tractor ~ 8,600 kg, empty trailer ~ 6,800 kg,
max gross 36,300 kg (80,000 lb). Units shown in mph / lb / ft.

## Left to the builder
Exact coefficient curves, integrator (RK4 at fixed step), visual styling,
risk-map resolution (risk map uses fast short simulations or quasi-static
margins — builder's call, documented on page).

---

## Addendum (v2, approved 2026-12-13): deeper math and counter-steer

User asked for "the actual math, as much as possible": truck/trailer construction,
weight distribution, tire grip by condition, and the counter-steer needed to hold the lane.

- **Steering / counter-steer:** hand-wheel angle = road-wheel angle × overall ratio (22:1).
  Live "holding X° into the wind", hand-wheel strip chart, steady-state counter-steer
  from a separate equilibrium solve (vs what the driver is doing now), rim pull from
  aligning torque (pneumatic + caster trail) through ratio, efficiency and power assist.
  Risk map adds a steering-workload limit.
- **Construction:** five axles modelled individually (steer, 2 drive, 2 trailer) with real
  spreads; tandem scrub emerges. Sliders: tandem position (kingpin→tandem), fifth-wheel
  offset, cargo position. Axle scale ticket vs 12k/34k/34k/80k lb. Tractor and trailer
  roll separately, coupled through the fifth wheel; per-axle suspension + tire roll
  stiffness, roll-centre heights, unsprung masses; axle lift saturates the restoring
  moment so rollover emerges dynamically; warning names the first axle to lift.
- **Tires:** surfaces dry asphalt, dry concrete, wet, standing water, packed snow, loose
  snow, slush, black ice, wet ice. Peak vs sliding friction, speed dependence on wet,
  load sensitivity, load-dependent cornering stiffness, relaxation length, hydroplaning
  speed from inflation pressure (Horne/NASA, truck footprint form).
- **Air:** density from altitude and temperature.
- **Math on the page:** equations rendered with KaTeX, each with current values; static
  rollover threshold and critical steady crosswind for the current rig.
- Also: gust build-up time control; reviewer minors M2–M5, M9, M10.
