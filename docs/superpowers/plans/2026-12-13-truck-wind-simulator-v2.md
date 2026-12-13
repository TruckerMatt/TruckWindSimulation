# Truck Wind Simulator v2 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:executing-plans. Checkbox steps.

**Goal:** Per-axle construction, detailed tires, two-body roll, steering/counter-steer, air density and an on-page math section.
**Architecture:** Same module layout; `vehicle-config`, `tire`, `dynamics` deepen; new `environment.js` (air, surfaces, hydroplaning) and `steady.js` (equilibrium solver, SRT, critical wind); UI adds controls, scale ticket, steering gauge/chart and a KaTeX math section.
**Tech Stack:** Vanilla JS ES modules, canvas, KaTeX 0.16.9 (cdnjs), node --test.
**Spec:** docs/superpowers/specs/2026-12-13-truck-wind-simulator-design.md (Addendum v2)

## Global Constraints
- SI internally. Steering ratio 22:1, rim radius 0.254 m. Legal: steer 12,000 / tandem 34,000 / gross 80,000 lb.
- Every new parameter value carries a source comment or "estimate".

## Review Focus
1. Light axle (empty trailer) on standing water at highway speed: grip collapses smoothly, no NaN.
2. Axle lift: brief lift recovers; sustained overturning diverges into rollover.
3. Tandem slid fully forward/back and fifth wheel extremes: axle loads stay positive.
4. Altitude 10,000 ft and -20 °F / 110 °F: density sensible.
5. Steady solver with no wind or headwind: zero counter-steer, converges.

### Task 1: Vehicle construction (per-axle, sliders, scale ticket, roll properties)
Tests: axle loads sum to weight; sliding tandem back shifts load off drives; legal flags; loaded van SRT 0.28–0.42 g; empty SRT higher.
### Task 2: Environment (air density, surfaces, speed/load friction, hydroplaning)
Tests: density at sea level 15 °C = 1.225; 7,000 ft ≈ 20% lower; wet μ falls with speed; hydroplaning speed lower for lightly loaded tires.
### Task 3: Tires v2 (peak/slide friction, aligning moment)
Tests: slide force < peak; pneumatic trail falls to 0 at full slide; aligning moment sign.
### Task 4: Dynamics v2 (5 axles, relaxation, two roll DOFs, fifth-wheel coupling, lift saturation, steering torque)
Tests: existing simulation tests still hold (recalibrated if physics moved, with ruling); brief wheel lift recovers; hitch error < 1 mm.
### Task 5: Steady-state solver (counter-steer, critical wind)
Tests: no wind → 0 steer; crosswind from right → steer right (into wind) and grows with wind; matches long sim within 10%; critical wind for empty van at 60 mph within 45–70 mph.
### Task 6: Gust rise control, risk map v2, reviewer minors
Tests: gust rise time sets duration; map uses turbulence; steering criterion; stored inputs validated.
### Task 7: UI v2 and math section; Playwright smoke; publish.
