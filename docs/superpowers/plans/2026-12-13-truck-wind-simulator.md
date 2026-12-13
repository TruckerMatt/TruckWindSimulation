# Truck Wind Simulator Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A browser page with sliders that simulates a tractor-semitrailer in crosswind and gusts, showing rollover / slide / lane-drift margins and a speed-vs-wind risk map.

**Architecture:** Pure physics ES modules in `src/` (no DOM), tested with `node --test`. A `Simulation` class integrates a constrained two-body planar model (tractor + trailer joined at the fifth wheel) with Fiala tires, a trailer roll DOF, aero forces from apparent wind, a gust generator and a delayed driver. UI modules render canvases and wire sliders.

**Tech Stack:** Vanilla JS (ES modules), HTML canvas, Node 22 built-in test runner. No dependencies, no build.

**Spec:** `docs/superpowers/specs/2026-12-13-truck-wind-simulator-design.md`

## Global Constraints
- SI units internally; UI shows mph / lb / ft. 1 mph = 0.44704 m/s, 1 lb = 0.45359 kg, 1 ft = 0.3048 m.
- Physics modules must not touch the DOM; all randomness via a seeded RNG passed in.
- Defaults: 53 ft dry van, 13.5 ft tall, tractor 8,600 kg, empty van 6,800 kg, gross ≤ 36,300 kg.
- Road μ: dry 0.8, wet 0.5, snow 0.3, ice 0.1.
- Reported wind is at 10 m height; scale to vehicle height with power law (open α=0.14, trees α=0.22; bridge = open plus 15 m elevation).

## Review Focus
1. Wind straight ahead (0°) or straight behind (180°): no lateral force, no NaN.
2. Zero cargo on a flatbed: tiny side area, sim stays stable.
3. Truck speed at slider minimum (10 mph): tire slip math stays finite.
4. A failure (rollover/slide) freezes the sim with a clear message; Reset restores a clean state.
5. NaN anywhere in state stops the sim and reports "numerical error" instead of drawing garbage.

---

### Task 1: Units, presets, vehicle configuration
**Files:** Create `src/units.js`, `src/vehicle-config.js`, `tests/vehicle-config.test.js`, `package.json` (`"type":"module"`, `"test":"node --test tests/*.test.js"`).
**Produces:** `buildVehicle(inputs) -> Vehicle` with tractor/trailer masses, yaw/roll inertias, axle positions, static axle loads `{steer, drive, trailer}` (N), side areas, CP heights, CG heights, track widths; `TRAILER_TYPES` (dryvan, reefer, flatbed, tanker); `ROAD_MU`.
- [ ] Tests: axle loads sum to total weight; empty van trailer CG height < loaded high-CG; flatbed with 0 cargo has side area < 15 m²; cargo clamped so gross ≤ 36,300 kg.
- [ ] Implement, run `npm test`, commit.

### Task 2: Wind field and aerodynamics
**Files:** Create `src/rng.js`, `src/wind.js`, `src/aero.js`, tests.
**Produces:** `heightFactor(h, exposure)`, `class WindField(inputs, rng)` with `.sample(t) -> {speed, dirDeg}` (steady + Dryden-style turbulence + Poisson 1-cosine gusts peaking at the gust speed, `triggerGust(t)`); `aeroForces(body, vx, vy, heading, windVec) -> {Fx, Fy, Mz, lift, beta}` with C_S(β)=C_S90·sinβ·(1+0.4 sin2β), drag C_D rising with yaw.
- [ ] Tests: crosswind from right pushes +y (left); headwind gives zero side force; height factor at 2.6 m open ≈ 0.83; gust peaks within 5% of gust speed; same seed → same series.
- [ ] Implement, test, commit.

### Task 3: Tires
**Files:** Create `src/tire.js`, test.
**Produces:** `fialaLateral(alpha, Calpha, muFz) -> Fy`, saturates at muFz, linear slope Calpha near 0, odd symmetric; `lateralCapacity(muFz, Fx)` friction ellipse.
- [ ] Tests for slope, saturation, symmetry, ellipse. Implement, commit.

### Task 4: Dynamics, roll, driver, Simulation
**Files:** Create `src/dynamics.js`, `src/driver.js`, `src/simulation.js`, tests.
**Produces:** `class Simulation(inputs, seed)` with `.step(dt)`, `.state`, `.metrics` (`ltrTrailer, ltrDrive, ltrSteer, tireUse[3], laneOffset, articulationDeg, rollDeg, apparentYawDeg, sideForceN`), `.failure` (`null | {type:'rollover'|'jackknife'|'trailer-swing'|'off-road'|'numerical', t}`), `.laneDepartures`; `runScenario(inputs, seconds) -> {worstLtr, worstTireUse, worstLane, failure}`.
Model: constrained Newton–Euler for 2 bodies with Lagrange multiplier at hitch + Baumgarte; RK4 fixed dt 5 ms; cruise PI holds speed via drive axle Fx; trailer roll DOF; LTR per axle group from roll moment about ground; driver = preview lane-keeper with reaction delay, rate limit and integral trim.
- [ ] Tests: no wind → stays within 5 cm of lane center, speed within 1 mph after 20 s; hitch constraint error < 1 mm; empty dry van, 60 mph truck, 70 mph crosswind → rollover; fully loaded same → no rollover; loaded on ice with 45 mph crosswind → slide or off-road failure; dry, 40 mph wind → no failure; NaN injection → 'numerical'.
- [ ] Implement, tune driver, commit.

### Task 5: Risk map
**Files:** Create `src/riskmap.js`, test.
**Produces:** `classify(result) -> 'safe'|'caution'|'danger'`; `computeRiskMap(inputs, speeds[], winds[], onCell)` running a deterministic scenario (steady wind + one gust to gust ratio) per cell, chunked so UI can stay responsive.
- [ ] Tests: classification thresholds (danger on failure; caution LTR>0.6 or tire use>0.7 or lane departure); for empty van, risk never decreases as wind increases at fixed speed.
- [ ] Implement, commit.

### Task 6: Page and rendering
**Files:** Create `index.html`, `style.css`, `src/ui.js`, `src/render.js`, `README.md`.
Sliders: truck speed (10–80 mph), wind (0–90), gust peak (≥ wind), direction (0–180°), gusts/min, turbulence, trailer type, cargo (lb), cargo CG height (ft above floor), road, exposure, reaction time. Views: top-down scrolling road with wind streaks; rear view with roll and wheel lift; gauges; 20 s strip charts; risk map with current-point marker; assumptions panel; failure banner with Reset; "Gust now" button.
- [ ] Smoke test with Playwright: page loads with no console errors, sliders change values, failure banner appears for empty van in 80 mph wind. Commit.
