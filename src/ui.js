// Page wiring: controls, animation loop, gauges, counter-steer, axles, scale ticket,
// charts, risk map and the live math section.
import { Simulation, LANE_HALF, SWING_WARN_DEG } from './simulation.js';
import { createRiskMapJob, WORKLOAD_DEG } from './riskmap.js';
import { defaultInputs, buildVehicle, TRAILER_TYPES, TRACTOR, DAYCAB_4X2, COMBOS, staticRolloverThreshold } from './vehicle-config.js';
import { SURFACES, surfaceKey, airDensity, tireFriction, hydroplaneSpeedMph } from './environment.js';
import { steadyState, criticalWind } from './steady.js';
import { STEER_RATIO, STEER_EFFICIENCY, POWER_ASSIST, RIM_RADIUS, CASTER_TRAIL } from './dynamics.js';
import { TopView, drawRear, drawCharts, drawMap, drawWheel, palette, levelColor, STEER_DRAW_X, LEAN_DRAW_X } from './render.js';
import { msToMph, mphToMs, kgToLb, mToFt } from './units.js';

{
  const $ = (id) => document.getElementById(id);
  const STORE = 'truckwind.inputs.v2', OLD_STORE = 'truckwind.inputs.v1';
  const typeOf = (inp) => TRAILER_TYPES[inp.trailerType] ?? TRAILER_TYPES.dryvan;
  const ft = (v, d = 1) => `${Number(v).toFixed(d)} ft`;
  const lr = (deg) => (deg >= 0 ? 'left' : 'right');

  const CONTROLS = [
    { group: 'Truck', items: [
      { id: 'speedMph', label: 'Truck speed', min: 10, max: 80, step: 1, fmt: (v) => `${v} mph` },
      { id: 'combo', label: 'Combination', options: Object.entries(COMBOS).map(([k, c]) => [k, c.label]),
        hint: 'Doubles and triples run 28 ft pups on converter dollies. Longer combinations need state permits.' },
      { id: 'tractorType', label: 'Tractor', options: [['auto', 'Usual for the combination'], ['sleeper6x4', '6x4 sleeper (tandem drive)'], ['daycab4x2', '4x2 day cab (single drive)']],
        hint: 'Singles and Rocky Mountain doubles usually run a 6x4 sleeper; doubles and triples a lighter 4x2 day cab.' },
      { id: 'trailerType', label: 'Trailer', options: Object.entries(TRAILER_TYPES).map(([k, t]) => [k, t.label]) },
      { id: 'skirts', label: 'Trailer side skirts', options: [['none', 'No skirts'], ['side', 'Side skirts']],
        hint: 'Skirts save fuel but close off the underbody: about 10% more side force in a crosswind. Box trailers only.' },
      { id: 'cargoLb', label: 'Cargo weight', min: 0, max: 50000, step: 500, fmt: (v) => `${Number(v).toLocaleString()} lb`, hint: 'hint-cargo' },
      { id: 'rearLoadPct', label: 'Rear trailers loaded to', min: 0, max: 100, step: 5, fmt: (v) => `${v}% of the lead`,
        hint: 'Doubles and triples only. Running the heavy trailer up front is the rule; a light rear pup swings and tips first.' },
      { id: 'cargoCgFt', label: 'Cargo centre of gravity above floor', min: 0.5, max: 8, step: 0.25, fmt: (v) => ft(v, 2), hint: 'hint-cg' },
      { id: 'cargoPosFt', label: 'Cargo centre, from trailer nose', step: 0.5, fmt: (v) => ft(v),
        range: (inp) => [4, Math.floor(mToFt(typeOf(inp).length) - 4)], dflt: (inp) => Math.round(mToFt(typeOf(inp).length)) / 2,
        hint: 'Forward puts weight on the drive axles; rearward on the trailer tandem.' },
      { id: 'tandemFt', label: 'Trailer tandem slide (kingpin to tandem centre)', step: 0.5, fmt: (v) => ft(v),
        range: (inp) => typeOf(inp).tandemFt.slice(0, 2), dflt: (inp) => typeOf(inp).tandemFt[2],
        hint: 'Sliding the tandem forward moves load off the drives and onto the trailer axles.' },
      { id: 'fifthWheelIn', label: 'Fifth wheel ahead of drive-axle centre', min: 0, max: 24, step: 1, fmt: (v) => `${v} in`,
        hint: 'Forward shifts kingpin load from the drives to the steer axle.' },
      { id: 'tirePsi', label: 'Tire pressure (cold)', min: 70, max: 125, step: 1, fmt: (v) => `${v} psi`,
        hint: 'Lower pressure lengthens the footprint: earlier hydroplaning on standing water.' },
    ] },
    { group: 'Wind', items: [
      { id: 'windMph', label: 'Sustained wind', min: 0, max: 90, step: 1, fmt: (v) => `${v} mph`, hint: 'Measured at 33 ft, as weather reports give it.' },
      { id: 'gustMph', label: 'Gusts up to', min: 0, max: 110, step: 1, fmt: (v) => `${v} mph` },
      { id: 'windDirDeg', label: 'Wind from', min: 0, max: 180, step: 5, fmt: dirText },
      { id: 'shelter', label: 'Shelter along the road', options: [['none', 'Open road'], ['gaps', 'Tree line or cuts, with gaps'], ['overpass', 'Overpasses every half mile']],
        hint: 'Driving out of shelter is a sudden gust that reaches the tractor first and the last trailer a moment later.' },
      { id: 'gustsPerMin', label: 'Gusts per minute', min: 0, max: 12, step: 0.5, fmt: (v) => `${v}` },
      { id: 'gustRiseS', label: 'Gust rise time', min: 0.3, max: 6, step: 0.1, fmt: (v) => `${Number(v).toFixed(1)} s`,
        hint: 'Calm to peak. Sharp gusts can lift a wheel and let it drop back; slow ones finish the job.' },
      { id: 'turbulence', label: 'Turbulence', min: 0, max: 0.4, step: 0.01, fmt: (v) => `${Math.round(v * 100)}%`, hint: 'Constant buffeting (standard deviation as a share of the wind speed), shaped like measured wind near the ground. About 20% in open country at truck height, 30–40% among trees and buildings.' },
    ] },
    { group: 'Road, air and driver', items: [
      { id: 'road', label: 'Road surface', options: Object.entries(SURFACES).map(([k, s]) => [k, `${s.label} (grip ${s.mu})`]) },
      { id: 'curve', label: 'Road', options: [['straight', 'Straight'], ['left', 'Curve to the left'], ['right', 'Curve to the right']],
        hint: 'The wind always comes from the right, so a right-hand curve has it blowing from the inside, adding to the push outward.' },
      { id: 'curveRadiusFt', label: 'Curve radius', min: 500, max: 6000, step: 100, fmt: (v) => `${Number(v).toLocaleString()} ft`,
        hint: 'Interstate curves are usually 1,500–3,000 ft or wider at 60–70 mph.' },
      { id: 'crossSlopePct', label: 'Road cross slope', min: -8, max: 8, step: 0.5,
        fmt: (v) => (Number(v) === 0 ? 'Flat' : `${Math.abs(v)}% down to the ${v > 0 ? 'right' : 'left'}`),
        hint: 'A right lane is crowned about 2% down to the shoulder. On a curve this is the banking: 4–8% down to the inside.' },
      { id: 'exposure', label: 'Exposure', options: [['open', 'Open country'], ['trees', 'Trees and buildings'], ['bridge', 'Bridge, 50 ft up']] },
      { id: 'altitudeFt', label: 'Elevation', min: 0, max: 11000, step: 100, fmt: (v) => `${Number(v).toLocaleString()} ft` },
      { id: 'tempF', label: 'Air temperature', min: -20, max: 110, step: 1, fmt: (v) => `${v} °F`, hint: 'hint-air' },
      { id: 'reactionS', label: 'Driver reaction delay', min: 0.2, max: 1.5, step: 0.05, fmt: (v) => `${Number(v).toFixed(2)} s`, hint: 'Alert ≈ 0.4 s, tired or distracted ≈ 1 s.' },
    ] },
  ];
  const ALL = CONTROLS.flatMap((g) => g.items);
  const NULLABLE = new Set(['cargoPosFt', 'tandemFt']);
  // The risk map uses its own speed/wind grid and no random gusts, so these don't change it.
  const MAP_FREE = new Set(['speedMph', 'windMph', 'gustMph', 'gustsPerMin']);

  const PRESETS = [
    { name: 'Empty van, gusty day (near the edge)', v: { trailerType: 'dryvan', cargoLb: 0, speedMph: 65, windMph: 30, gustMph: 45, windDirDeg: 90, road: 'dryAsphalt', exposure: 'open' } },
    { name: 'Empty van, high plains wind', v: { trailerType: 'dryvan', cargoLb: 0, speedMph: 65, windMph: 40, gustMph: 60, windDirDeg: 90, road: 'dryAsphalt', exposure: 'open' } },
    { name: 'Loaded van, gusty day', v: { trailerType: 'dryvan', cargoLb: 40000, cargoCgFt: 4, speedMph: 65, windMph: 35, gustMph: 55, windDirDeg: 80, road: 'dryAsphalt', exposure: 'open' } },
    { name: 'Black ice with a crosswind', v: { trailerType: 'dryvan', cargoLb: 40000, cargoCgFt: 4, speedMph: 55, windMph: 25, gustMph: 40, windDirDeg: 90, road: 'blackIce', exposure: 'open', tempF: 28 } },
    { name: 'Empty reefer on a high bridge', v: { trailerType: 'reefer', cargoLb: 0, speedMph: 60, windMph: 30, gustMph: 45, windDirDeg: 100, road: 'wet', exposure: 'bridge' } },
    { name: 'Flatbed with a light load', v: { trailerType: 'flatbed', cargoLb: 10000, cargoCgFt: 2, speedMph: 65, windMph: 40, gustMph: 60, windDirDeg: 90, road: 'dryAsphalt', exposure: 'open' } },
    { name: 'Half-full tanker, wet road', v: { trailerType: 'tanker', cargoLb: 25000, speedMph: 60, windMph: 35, gustMph: 55, windDirDeg: 90, road: 'wet', exposure: 'open' } },
    { name: 'Standing water, soft tires', v: { trailerType: 'dryvan', cargoLb: 8000, speedMph: 70, windMph: 30, gustMph: 45, windDirDeg: 90, road: 'standingWater', tirePsi: 75, exposure: 'open' } },
    { name: 'Empty doubles, high plains wind', v: { combo: 'doubles', cargoLb: 0, speedMph: 65, windMph: 40, gustMph: 55, windDirDeg: 90, road: 'dryAsphalt', exposure: 'open' } },
    { name: 'Doubles, light rear pup, gusty', v: { combo: 'doubles', cargoLb: 20000, rearLoadPct: 25, cargoCgFt: 4, speedMph: 65, windMph: 45, gustMph: 65, windDirDeg: 90, road: 'dryAsphalt', exposure: 'open' } },
    { name: 'Empty triples, crosswind', v: { combo: 'triples', cargoLb: 0, speedMph: 65, windMph: 40, gustMph: 55, windDirDeg: 90, road: 'dryAsphalt', exposure: 'open' } },
    { name: 'Rocky Mountain double, wet', v: { combo: 'rmd', cargoLb: 20000, cargoCgFt: 4, speedMph: 60, windMph: 45, gustMph: 65, windDirDeg: 90, road: 'wet', exposure: 'open' } },
    { name: 'Right-hand curve, wind from the inside', v: { cargoLb: 0, speedMph: 60, windMph: 30, gustMph: 45, windDirDeg: 90, road: 'dryAsphalt', exposure: 'open', curve: 'right', curveRadiusFt: 1600, crossSlopePct: 6 } },
    { name: 'Doubles driving out of a cut', v: { combo: 'doubles', cargoLb: 0, speedMph: 65, windMph: 35, gustMph: 45, gustsPerMin: 1, windDirDeg: 90, road: 'dryAsphalt', exposure: 'open', shelter: 'gaps' } },
    { name: 'Triples under overpasses', v: { combo: 'triples', cargoLb: 10000, speedMph: 55, windMph: 30, gustMph: 45, gustsPerMin: 1, windDirDeg: 90, road: 'dryAsphalt', exposure: 'open', shelter: 'overpass' } },
    { name: 'Mountain pass, thin cold air', v: { trailerType: 'dryvan', cargoLb: 0, speedMph: 55, windMph: 45, gustMph: 65, windDirDeg: 90, road: 'packedSnow', altitudeFt: 10000, tempF: 15, exposure: 'open' } },
  ];

  function dirText(v) {
    v = Number(v);
    if (v <= 10) return `${v}° (headwind)`;
    if (v >= 170) return `${v}° (tailwind)`;
    if (v >= 80 && v <= 100) return `${v}° (right side)`;
    return v < 90 ? `${v}° (ahead right)` : `${v}° (behind right)`;
  }

  // ---------- state ----------
  let initialPreset = null;
  let inputs = loadInputs();
  let sim = null, hist = [], running = true, timescale = 1, tip = 0, lastFrame = 0, acc = 0, histT = -1;
  let job = null, mapGeom = null, pal = null, steady = null, crit = null, lastMath = 0;
  const top = new TopView($('top'));
  let view3d = null;
  import('./render3d.js').then((m) => {
    view3d = new m.ChaseView($('chase'));
    view3d.forces = $('forces').getAttribute('aria-pressed') === 'true';
    view3d.leanX = $('leanx').checked ? 3 : 1;
    if (sim) view3d.reset(sim, pal ?? palette(), inputs);
  }).catch(() => {
    $('chaseMsg').textContent = 'The 3D view could not load (it needs WebGL and the three.js library). The lane view below shows the same run.';
    $('chaseMsg').hidden = false;
    $('legend').hidden = true;
  });
  document.querySelectorAll('[data-view]').forEach((b) => b.addEventListener('click', () => {
    document.querySelectorAll('[data-view]').forEach((o) => o.setAttribute('aria-pressed', String(o === b)));
    view3d?.setView(b.dataset.view);
  }));
  $('forces').addEventListener('click', () => {
    const on = $('forces').getAttribute('aria-pressed') !== 'true';
    $('forces').setAttribute('aria-pressed', String(on));
    $('legend').hidden = !on;
    if (view3d) view3d.forces = on;
  });
  $('leanx').addEventListener('change', () => { if (view3d) view3d.leanX = $('leanx').checked ? 3 : 1; });

  // Stored values are checked against what the controls accept: unknown trailer types or
  // surfaces, and non-numbers, fall back to defaults; numbers are clamped to slider range.
  function sanitize(saved, base) {
    const out = { ...base };
    if (!saved || typeof saved !== 'object') return out;
    for (const c of ALL) {
      if (!(c.id in saved)) continue;
      const v = saved[c.id];
      if (c.options) {
        const key = c.id === 'road' ? surfaceKey(v) : v;
        if (c.options.some(([k]) => k === key)) out[c.id] = key;
      } else if (v === null && NULLABLE.has(c.id)) {
        out[c.id] = null;
      } else if (typeof v === 'number' && Number.isFinite(v)) {
        const [lo, hi] = c.range ? c.range(out) : [c.min, c.max];
        out[c.id] = Math.min(hi, Math.max(lo, v));
      }
    }
    if (out.gustMph < out.windMph) out.gustMph = out.windMph;
    return out;
  }
  function loadInputs() {
    const base = { ...defaultInputs(), road: 'dryAsphalt', ...PRESETS[0].v };
    try {
      const raw = localStorage.getItem(STORE) || localStorage.getItem(OLD_STORE);
      if (!raw) { initialPreset = 0; return base; }
      return sanitize(JSON.parse(raw), base);
    } catch { return base; }
  }
  function saveInputs() { try { localStorage.setItem(STORE, JSON.stringify(inputs)); } catch { /* ignore */ } }

  // ---------- controls ----------
  function buildControls() {
    $('preset').innerHTML = ['<option value="">Custom</option>', ...PRESETS.map((p, i) => `<option value="${i}">${p.name}</option>`)].join('');
    $('sliders').innerHTML = CONTROLS.map((g, gi) => `<fieldset><legend>${g.group}</legend>${g.items.map((c) => {
      const hint = c.hint ? `<div class="hint" id="${c.hint.startsWith('hint-') ? c.hint : `h-${c.id}`}">${c.hint.startsWith('hint-') ? '' : c.hint}</div>` : '';
      if (c.options) {
        return `<div class="ctl"><label class="lab" for="${c.id}">${c.label}</label><select id="${c.id}">${c.options.map(([v, t]) => `<option value="${v}">${t}</option>`).join('')}</select>${hint}</div>`;
      }
      return `<div class="ctl"><div class="lab"><label for="${c.id}">${c.label}</label><output id="o-${c.id}" for="${c.id}"></output></div><input type="range" id="${c.id}" min="${c.min ?? 0}" max="${c.max ?? 1}" step="${c.step}">${hint}</div>`;
    }).join('')}${gi === 0 ? '<div id="ticket" class="ticket"></div>' : ''}</fieldset>`).join('');
    for (const c of ALL) $(c.id).addEventListener('input', () => onInput(c));
    $('preset').addEventListener('change', () => {
      const p = PRESETS[Number($('preset').value)];
      if (!p) return;
      inputs = { ...defaultInputs(), road: 'dryAsphalt', reactionS: inputs.reactionS, ...p.v };
      syncControls(); changed(true);
      $('preset').value = String(PRESETS.indexOf(p));
    });
  }

  const valueOf = (c) => (inputs[c.id] == null && c.dflt ? c.dflt(inputs) : inputs[c.id]);

  function syncControls() {
    for (const c of ALL) {
      const el = $(c.id);
      if (c.range) { const [lo, hi] = c.range(inputs); el.min = lo; el.max = hi; }
      el.value = String(valueOf(c));
      if (!c.options) $(`o-${c.id}`).textContent = c.fmt(valueOf(c));
    }
    const v = buildVehicle(inputs), t = typeOf(inputs), multi = v.trailers.length > 1;
    const maxLb = Math.floor(kgToLb(v.maxCargoKg) / 500) * 500;
    $('hint-cargo').textContent = v.cargoClamped
      ? `Limited to ${Math.round(kgToLb(v.maxCargoKg)).toLocaleString()} lb${multi ? ' per trailer' : ''} by ${COMBOS[v.combo].grossLb.toLocaleString()} lb gross / trailer capacity.`
      : `Max cargo ${maxLb.toLocaleString()} lb${multi ? ' per trailer' : ''} for this ${multi ? 'combination' : 'trailer'}.`;
    const tank = !multi && inputs.trailerType === 'tanker';
    $('cargoCgFt').disabled = tank; $('cargoPosFt').disabled = tank || multi;
    $('trailerType').disabled = multi; $('tandemFt').disabled = multi; $('rearLoadPct').disabled = !multi;
    $('curveRadiusFt').disabled = (inputs.curve ?? 'straight') === 'straight';
    $('skirts').disabled = !multi && (inputs.trailerType === 'flatbed' || inputs.trailerType === 'tanker');
    document.querySelector('label[for="cargoLb"]').textContent = multi ? 'Cargo per trailer' : 'Cargo weight';
    $('hint-cg').textContent = tank ? 'A tanker’s liquid centre is set by the tank shape.'
      : t.maxCargoCgFt && Number(inputs.cargoCgFt) > t.maxCargoCgFt
        ? `A flatbed load this tall would break the 13 ft 6 in height limit; using ${v.cargoCgClampedFt.toFixed(2)} ft.`
        : 'Typical freight 3–5 ft; dense loads near the floor are lower.';
    const rho = airDensity(inputs.altitudeFt, inputs.tempF);
    $('hint-air').textContent = `Air density ${rho.toFixed(3)} kg/m³: wind pushes ${Math.round(rho / 1.225 * 100)}% as hard as at sea level, 59 °F.`;
    drawTicket(v);
  }

  function drawTicket(v) {
    const sc = v.scale, row = (g) =>
      `<tr class="${g.over ? 'over' : ''}"><th>${g.name}</th><td>${Math.round(g.lb).toLocaleString()}</td><td>${g.limit.toLocaleString()}</td></tr>`;
    const srt = staticRolloverThreshold(v), multi = v.trailers.length > 1;
    $('ticket').innerHTML = `<h3>Scale ticket</h3><table><thead><tr><th></th><th>lb</th><th>limit</th></tr></thead><tbody>
      ${sc.groups.map(row).join('')}</tbody></table>
      <p class="hint">Static rollover threshold ${srt.g.toFixed(2)} g (${srt.name.toLowerCase()} lifts first).
      ${sc.groups.some((g) => g.over) ? `<b class="warnt">Over a limit: ${multi ? 'lighten the load' : 'slide the tandem or move the load'}. (12,000 lb steer is the usual tire and axle rating; the federal limits are 20,000 per single axle, 34,000 per tandem and 80,000 gross${multi && v.combo !== 'doubles' ? `; ${COMBOS[v.combo].grossLb.toLocaleString()} gross assumes a state permit` : ''}.)</b>` : ''}</p>`;
  }

  function onInput(c) {
    const el = $(c.id);
    inputs[c.id] = c.options ? el.value : Number(el.value);
    if (c.id === 'trailerType') { inputs.tandemFt = null; inputs.cargoPosFt = null; }
    if (c.id === 'windMph' && inputs.gustMph < inputs.windMph) inputs.gustMph = inputs.windMph;
    if (c.id === 'gustMph' && inputs.gustMph < inputs.windMph) inputs.windMph = inputs.gustMph;
    $('preset').value = '';
    syncControls();
    changed(!MAP_FREE.has(c.id) || !job);
  }

  let restartTimer = 0, mapTimer = 0, steadyTimer = 0, lastRatio = null;
  function changed(remap) {
    saveInputs();
    clearTimeout(restartTimer);
    restartTimer = setTimeout(restart, 120);
    clearTimeout(steadyTimer);
    steadyTimer = setTimeout(computeSteady, 150);
    const ratio = inputs.windMph > 0 ? inputs.gustMph / inputs.windMph : 1.4;
    if (remap || Math.abs(ratio - (lastRatio ?? ratio)) > 0.02) {
      clearTimeout(mapTimer);
      mapTimer = setTimeout(startMap, 500);
    }
    lastRatio = ratio;
    if (job) drawMapNow();
  }

  function computeSteady() {
    steady = steadyState(inputs);
    crit = criticalWind(inputs);
    hist.steady = steady.solved ? steady.handWheelDeg : null;
    lastMath = 0;
  }

  function restart() {
    sim = new Simulation(inputs, (Math.random() * 1e9) >>> 0);
    hist = []; hist.steady = steady?.solved ? steady.handWheelDeg : null;
    tip = 0; acc = 0; histT = -1;
    top.reset();
    buildAxles(sim.veh);
    roadNote();
    view3d?.reset(sim, pal ?? palette(), inputs);
    $('banner').hidden = true;
    if (sim.failure) showFailure();
  }

  function showFailure() {
    const f = sim.failure;
    $('bannerMsg').textContent = f.duringWarmup && f.type !== 'numerical'
      ? `${f.message} The steady wind alone was too much, before any gusts arrived.`
      : `${f.message} (${(f.t - sim.tStart).toFixed(1)} s)`;
    $('banner').hidden = false;
  }

  // ---------- gauges and readouts ----------
  const GAUGES = [
    { id: 'g-tip', label: 'Tip-over', sub: 'Worst axle: load shifted off the upwind wheels. 100% = wheels lift.' },
    { id: 'g-grip', label: 'Tire grip used', sub: 'Worst axle. 100% = tires sliding.' },
    { id: 'g-lane', label: 'Lane position', sub: 'Farthest corner of the rig. Bar ends are the lane lines.' },
  ];
  $('gauges').innerHTML = GAUGES.map((g) => `<div class="gauge"><div class="top"><span>${g.label}</span><b id="${g.id}-v">–</b></div><div class="bar${g.id === 'g-lane' ? ' mid' : ''}"><i id="${g.id}-b"></i></div><div class="sub" id="${g.id}-s">${g.sub}</div></div>`).join('');
  const READ = [
    ['r-app', 'Wind on trailer'], ['r-yaw', 'Wind angle to trailer'], ['r-force', 'Side force'],
    ['r-crab', 'Rig crab angle'], ['r-art', 'Trailer angle'], ['r-roll', 'Trailer lean'], ['r-swing', 'Last trailer swing'],
    ['r-shel', 'Wind getting through'],
  ];
  $('readouts').innerHTML = READ.map(([id, l]) => `<div>${l}<b id="${id}">–</b></div>`).join('');
  // one row per axle, rebuilt whenever the combination changes
  let axleKey = '';
  function buildAxles(veh) {
    const key = veh.axles.map((a) => a.name).join('|');
    if (key === axleKey) return;
    axleKey = key;
    $('axles').innerHTML = veh.axles.map((a, i) => `<div class="axle" id="ax${i}"><span class="an">${a.name}</span><b class="al" id="axl${i}">–</b><div class="bar"><i id="axb${i}"></i></div><span class="ag" id="axg${i}">–</span></div>`).join('');
    $('r-swing').parentElement.hidden = veh.trailers.length < 2;
  }
  function roadNote() {
    $('r-shel').parentElement.hidden = (inputs.shelter ?? 'none') === 'none';
    const n = $('curveNote');
    n.hidden = (inputs.curve ?? 'straight') === 'straight';
    n.textContent = n.hidden ? '' : `The road curves ${inputs.curve} on a ${Number(inputs.curveRadiusFt).toLocaleString()} ft radius, banked ${Math.abs(inputs.crossSlopePct)}%. The views draw it straightened, so the lane and the rig's position in it read directly; the wind keeps its angle to the road through the curve.`;
  }

  function updateGauges() {
    const m = sim.metrics;
    const tipV = Math.max(...m.ltrAxle);
    const grip = Math.max(...m.useAxle);
    const setBar = (el, frac, color) => { el.style.width = `${Math.min(100, Math.max(0, frac) * 100)}%`; el.style.background = color; };
    $('g-tip-v').textContent = tipV >= 1 ? 'Wheels up' : `${Math.round(tipV * 100)}%`;
    setBar($('g-tip-b'), tipV, levelColor(pal, tipV, 0.6, 0.9));
    $('g-grip-v').textContent = `${Math.round(grip * 100)}%`;
    setBar($('g-grip-b'), grip, levelColor(pal, grip, 0.7, 0.95));
    const far = m.farCornerY;
    const over = Math.abs(far) - LANE_HALF;
    $('g-lane-v').textContent = over > 0 ? `${mToFt(over).toFixed(1)} ft over ${far > 0 ? 'left' : 'right'} line`
      : `${mToFt(-over).toFixed(1)} ft to ${far > 0 ? 'left' : 'right'} line`;
    const b = $('g-lane-b'); const frac = Math.max(-1, Math.min(1, far / LANE_HALF));
    b.style.width = `${Math.abs(frac) * 50}%`;
    b.style.left = frac >= 0 ? '50%' : `${50 + frac * 50}%`;
    b.style.background = over > 0 ? pal.danger : Math.abs(frac) > 0.85 ? pal.caution : pal.safe;
    b.parentElement.style.transform = 'scaleX(-1)';

    // per-axle: share of the axle's load still on its lighter (upwind) wheels, and grip used
    for (let i = 0; i < sim.veh.axles.length; i++) {
      const share = Math.max(0, (1 - m.ltrAxle[i]) / 2);
      $(`axl${i}`).textContent = m.liftedAxle[i] ? `Up ${m.liftGapIn[i].toFixed(1)} in` : `${Math.round(share * 100)}%`;
      $(`ax${i}`).classList.toggle('lift', m.liftedAxle[i]);
      setBar($(`axb${i}`), share * 2, levelColor(pal, 1 - share * 2, 0.6, 0.9));
      $(`axg${i}`).textContent = `grip ${Math.round(m.useAxle[i] * 100)}%`;
    }
    $('hydro').hidden = !m.hydroplaning;

    // counter-steer (wind comes from the right for every slider setting)
    drawWheel($('wheel'), m.handWheelDeg, steady?.solved ? steady.handWheelDeg : null, pal);
    $('cs-hand').textContent = `${Math.abs(m.handWheelDeg).toFixed(1)}° ${lr(m.handWheelDeg)}`;
    $('cs-tires').textContent = `${Math.abs(m.wheelsToRoadDeg).toFixed(2)}° ${m.wheelsToRoadDeg <= 0 ? 'into' : 'with'} the wind`;
    $('cs-rim').textContent = `${Math.abs(m.rimForceLb).toFixed(1)} lb`;
    $('cs-peak').textContent = `${sim.peaks.handWheelDeg.toFixed(0)}°`;
    $('cs-steady').textContent = steady?.solved ? `${Math.abs(steady.handWheelDeg).toFixed(1)}° ${lr(steady.handWheelDeg)}` : 'none';

    $('r-app').textContent = `${msToMph(m.apparentSpeed).toFixed(0)} mph`;
    $('r-yaw').textContent = `${Math.abs(m.apparentYawDeg).toFixed(0)}° from ${m.apparentYawDeg >= 0 ? 'right' : 'left'}`;
    $('r-force').textContent = `${Math.round(Math.abs(m.sideForceN) / 4.448).toLocaleString()} lb`;
    $('r-crab').textContent = `${Math.abs(m.crabDeg).toFixed(2)}°`;
    $('r-art').textContent = `${Math.abs(m.articulationDeg).toFixed(1)}°`;
    $('r-roll').textContent = `${Math.abs(m.rollDeg).toFixed(1)}°`;
    $('r-swing').textContent = `${Math.abs(m.rearSwingDeg).toFixed(1)}° (peak ${sim.peaks.rearSwingDeg.toFixed(1)}°)`;
    $('r-shel').textContent = `${Math.round(m.shelter * 100)}% at the cab`;

    const st = $('status');
    let txt = 'Holding the lane', cls = '';
    const liftI = m.liftedAxle.indexOf(true);
    if (sim.failure) { txt = { rollover: 'Rolled over', jackknife: 'Jackknifed', 'trailer-swing': 'Trailer swung out', 'off-road': 'Blown out of the lane', numerical: 'Simulation error' }[sim.failure.type]; cls = 'bad'; }
    else if (liftI >= 0) { txt = `Wheels off the road: ${sim.veh.axles[liftI].name.toLowerCase()} axle, ${Math.max(...m.liftGapIn).toFixed(1)} in`; cls = 'bad'; }
    else if (sim.peaks.landings > 0 && sim.elapsed - (sim.lastLanding ?? -9) < 3) { txt = 'Wheels set back down'; cls = 'warn'; }
    else if (grip > 0.95) { txt = 'Tires sliding'; cls = 'bad'; }
    else if (m.hydroplaning) { txt = 'Hydroplaning'; cls = 'bad'; }
    else if (Math.abs(m.rearSwingDeg) > SWING_WARN_DEG) { txt = `Rear trailer swinging ${Math.abs(m.rearSwingDeg).toFixed(0)}°`; cls = 'warn'; }
    else if (over > 0) { txt = 'Pushed over the line'; cls = 'warn'; }
    else if (tipV > 0.6 || grip > 0.7) { txt = 'Fighting the wind'; cls = 'warn'; }
    else if (Math.abs(m.handWheelDeg) > WORKLOAD_DEG) { txt = 'Working the wheel hard'; cls = 'warn'; }
    st.textContent = txt; st.className = `status ${cls}`;
  }

  // ---------- animation ----------
  function frame(now) {
    const dtReal = Math.min(0.1, lastFrame ? (now - lastFrame) / 1000 : 0);
    lastFrame = now;
    if (!pal) pal = palette();
    if (sim) {
      if (running && !sim.failure) {
        acc += dtReal * timescale;
        let n = 0;
        while (acc >= sim.dt && n < 200 && !sim.failure) { sim.step(); acc -= sim.dt; n++; }
        if (sim.failure) showFailure();
      }
      if (sim.failure?.type === 'rollover') tip = Math.min(Math.PI / 2, tip + dtReal * 1.6 * (0.3 + tip));
      if (sim.elapsed - histT >= 0.05) {
        const m = sim.metrics; histT = sim.elapsed;
        hist.push({ t: sim.elapsed, ltr: Math.max(...m.ltrAxle), use: Math.max(...m.useAxle),
          lane: mToFt(m.farCornerY), hw: m.handWheelDeg, gap: Math.max(...m.liftGapIn) });
        if (hist.length > 700) hist.shift();
      }
      top.draw(sim, pal, running && !sim.failure ? dtReal * timescale : 0);
      view3d?.draw(sim, pal, tip, running && !sim.failure ? dtReal * timescale : 0, inputs);
      drawRear($('rear'), sim, pal, tip);
      drawCharts($('charts'), hist, pal);
      updateGauges();
      $('clock').textContent = `${sim.elapsed.toFixed(1)} s`;
      if (now - lastMath > 400) { lastMath = now; updateMath(); }
    }
    requestAnimationFrame(frame);
  }

  // ---------- risk map ----------
  function startMap() {
    job = createRiskMapJob({ ...inputs });
    $('mapStatus').textContent = 'Computing…';
    const tick = () => {
      if (!job) return;
      const mine = job;
      const done = mine.step(14);
      if (mine !== job) return;
      drawMapNow();
      $('mapStatus').textContent = done
        ? `For: ${COMBOS[inputs.combo]?.trailers ? `${COMBOS[inputs.combo].label}, ${Number(inputs.cargoLb).toLocaleString()} lb per trailer (rear ${inputs.rearLoadPct}%)` : `${typeOf(inputs).label}, ${Number(inputs.cargoLb).toLocaleString()} lb cargo`}, ${SURFACES[surfaceKey(inputs.road)].label.toLowerCase()}, gusts rising in ${Number(inputs.gustRiseS).toFixed(1)} s, ${inputs.reactionS} s driver.`
        : `Computing… ${Math.round(mine.cells.length / mine.total * 100)}%`;
      if (!done) setTimeout(tick, 0);
    };
    tick();
  }
  function drawMapNow() { if (job && pal) mapGeom = drawMap($('map'), job, inputs, pal); }

  $('map').addEventListener('click', (e) => {
    if (!job || !mapGeom) return;
    const r = $('map').getBoundingClientRect();
    const i = Math.floor((e.clientX - r.left - mapGeom.padL) / mapGeom.cw);
    const j = job.winds.length - 1 - Math.floor((e.clientY - r.top - mapGeom.padT) / mapGeom.ch);
    if (i < 0 || i >= job.speeds.length || j < 0 || j >= job.winds.length) return;
    const ratio = inputs.windMph > 0 ? inputs.gustMph / inputs.windMph : 1.4;
    inputs.speedMph = job.speeds[i];
    inputs.windMph = job.winds[j];
    inputs.gustMph = Math.min(110, Math.round(job.winds[j] * ratio));
    $('preset').value = '';
    syncControls(); changed(false);
    $('top').scrollIntoView({ behavior: matchMedia('(prefers-reduced-motion: reduce)').matches ? 'auto' : 'smooth', block: 'center' });
  });

  // ---------- transport ----------
  $('play').addEventListener('click', () => { running = !running; $('play').textContent = running ? 'Pause' : 'Play'; });
  $('restart').addEventListener('click', restart);
  $('bannerRestart').addEventListener('click', restart);
  $('gust').addEventListener('click', () => { if (sim && !sim.failure) sim.triggerGust(1); });
  $('timescale').addEventListener('change', () => { timescale = Number($('timescale').value); });

  const refreshPal = () => { pal = palette(); drawMapNow(); if (sim) view3d?.reset(sim, pal, inputs); };
  new MutationObserver(refreshPal).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', refreshPal);
  new ResizeObserver(() => drawMapNow()).observe($('map'));

  // ---------- the math, with live values ----------
  const EQ = [
    { h: 'Air density', tex: String.raw`\rho = \frac{p_0\,(1 - 2.256\times10^{-5}\,h)^{5.256}}{R\,T}`,
      p: 'International Standard Atmosphere pressure at your elevation, ideal gas at your temperature. Every aerodynamic force scales with ρ.', live: 'rho' },
    { h: 'Wind at trailer height', tex: String.raw`V(z) = V_{10}\left(\frac{z}{10\,\mathrm{m}}\right)^{\alpha}`,
      p: 'Power-law boundary layer: α = 0.14 in open country, 0.22 among trees and buildings; a bridge adds 15 m of height. Gusts are flatter with height than the mean wind (α_gust = 0.75 α), so a gust hits the trailer nearly as hard as the 33 ft reading. The truck drives through gusts and eddies that are nearly fixed to the ground, so a body x behind the tractor meets them x/U later: V_b(t) = V(t − x_b/U), and past shelter, V × S(station) with S ≈ 0.3–0.35 in the lee of a tree line, cut or overpass. Turbulence follows the Kaimal spectrum, f S(f)/σ² = 4n/(1 + 6n)^{5/3} with n = f L/V, L_u ≈ 23 m and L_v ≈ 8 m at truck height and V the truck’s speed through the air, built as a sum of 100 random-phase sinusoids up to 4 Hz.', live: 'hf' },
    { h: 'Apparent wind and yaw angle', tex: String.raw`\vec V_a = \vec V_w - \vec V_{truck},\qquad \beta = \operatorname{atan2}(v_a,\,-u_a)`,
      p: 'The trailer feels the wind plus its own motion: driving faster raises the airspeed and swings the angle forward.', live: 'app' },
    { h: 'Side force and lift', tex: String.raw`F_y = \tfrac12\rho V_a^2 A_s\, C_S(\beta),\qquad L = \tfrac12\rho V_a^2 A_p\, C_L(\beta),\qquad M_x = F_y\,h_{cp}\,k_M(\beta)`,
      p: 'C_S, C_L and the roll-moment arm are interpolated from measured tractor and trailer coefficients at every 5° of yaw (Araya Reyes et al. 2026, J. Wind Eng. Ind. Aerodyn. 277:106578). The side force peaks near 60–90° of yaw; lift is largest at 30–50°, where it unloads the tires before the side force is fully built. The push acts 35–50% back from the leading end. A trailer behind another sits in its wake: side force × (0.75 + 0.25 sin β), drag × 0.4 (estimate, from train crosswind data). Side skirts close the underbody: side force × 1.10, drag × 0.94 (CFD, SAE 2023-01-0919).', live: 'force' },
    { h: 'Tire friction and hydroplaning', tex: String.raw`\mu = \mu_0\,(1 - g\,\Delta V)\left(\frac{F_z}{F_{rated}}\right)^{-0.12},\qquad V_p = 7.95\sqrt{\frac{1.4\,p}{\mathrm{FAR}}}`,
      p: 'Grip falls with speed on wet roads and rises slightly on lightly loaded tires. Horne’s hydroplaning speed uses tire pressure and footprint aspect ratio. On water or slush, grip is scaled by 1 − (V/V_p)⁴: a little at moderate speed, nearly all of it near V_p.', live: 'mu' },
    { h: 'Brush tire (Fiala) with slide-down and lag', tex: String.raw`F_y = C_\alpha\tan\alpha - \frac{C_\alpha^2\tan\alpha|\tan\alpha|}{3\mu F_z} + \frac{C_\alpha^3\tan^3\alpha}{27\mu^2F_z^2},\qquad \dot\alpha = \frac{u}{\sigma}(\alpha_{kin}-\alpha)`,
      p: 'Cornering stiffness grows with load and saturates at μF_z; past that the force decays toward sliding friction. The slip angle lags its kinematic value over a 0.75 m relaxation length. Cornering stiffness C_α = F_z(9.8 − 3.4 F_z/F_rated) per radian: about 0.11 /deg at rated load and 0.14 /deg at half, typical of truck tires in service.', live: 'tire' },
    { h: 'Roll: each body, coupled at the fifth wheels', tex: String.raw`I_{x,i}\ddot\phi_i = m_{s,i} g h'_i\sin\phi_i - m_{s,i} a_y h'_i + M^{aero}_{x,i} + \sum_k\big[(F_{y,k}-m_u a_y)(h_{rc,k}-h_r) - K_k(\phi_i-\theta_k) - C_k(\dot\phi_i-\dot\theta_k)\big] \pm M_{5w}`,
      p: 'M_5w: the plate carries roll moment up to kingpin load × 0.45 m; past that the trailer rocks through 1.5° of lash until the jaws catch it (6 MN·m/rad). The tractor frame twists (344 kN·m/rad) between the steer axle and the cab. A converter dolly’s fifth wheel is rigid, so the dolly leans with the trailer it carries, while the pintle hook ahead of it is free: each rear unit leans on its own.', live: 'roll' },
    { h: 'Axle roll, wheel lift and touchdown', tex: String.raw`I_u\ddot\theta_k = -\Delta F_k\tfrac{T}{2} + (m_u a_y - F_{y,k})h_{rc} - m_u a_y h_u + (F_z - m_u g)h_{rc}\sin\theta_k + K_s(\phi-\theta_k) + C_s(\dot\phi-\dot\theta_k),\quad \Delta F_k = \operatorname{clamp}\!\Big(\tfrac{2}{T}(K_t\theta_k + C_t\dot\theta_k),\,\pm F_z\Big)`,
      p: 'Each axle is its own mass rolling between the suspension (springs, shocks, bump stops at 6°) and the tires. Tires push but never pull: when ΔF reaches F_z the light-side tires leave the road, and the gap is T(|θ| − θ_lift) with θ_lift = F_z T/2K_t. When the push eases the axle rolls back and the wheels land on their tire springs. A rollover is a centre of gravity moving past the downwind tires.', live: 'ltr' },
    { h: 'Static rollover threshold', tex: String.raw`\frac{a_y}{g} = \frac{F_z T/2}{g\left[m_s h_s + m_u h_u + \dfrac{m_s^2 g\, h'^2}{K - m_s g h'}\right]}`,
      p: 'The steady cornering acceleration that lifts the weakest axle group, counting the CG moving outward as the body leans.', live: 'srt' },
    { h: 'Steering effort', tex: String.raw`M_{kp} = (t_p + t_c)\,F_{y,steer},\qquad F_{rim} = \frac{M_{kp}}{i_s\,\eta\,(1+k_a)\,r_w}`,
      p: `Aligning moment from pneumatic trail (it falls to zero as the tires slide) plus ${(CASTER_TRAIL * 1000).toFixed(0)} mm caster trail, through a ${STEER_RATIO}:1 gear at ${Math.round(STEER_EFFICIENCY * 100)}% efficiency with ×${1 + POWER_ASSIST} power assist, felt on a ${Math.round(RIM_RADIUS / 0.0254 * 2)} in wheel.`, live: 'rim' },
    { h: 'Counter-steer to hold the lane', tex: String.raw`\dot{\mathbf x}(\psi_1,\psi_2,\delta,\phi_1,\phi_2,F_x)=\mathbf 0 \;\Rightarrow\; \delta_{hw} = i_s\,\delta`,
      p: 'A Newton solve of the full model with no drift and no yaw (every body’s crab and lean, every axle’s roll and slip): the steer and crab the rig needs just to go straight in the mean wind. Continuation in wind speed, then bisection, finds the steady crosswind that first lifts a wheel or saturates a tire.', live: 'steady' },
    { h: 'Couplings and dollies', tex: String.raw`\mathbf r_j + R(\psi_j)\mathbf c_j = \mathbf r_{j+1} + R(\psi_{j+1})\mathbf c'_{j+1},\qquad J M^{-1} J^{T}\boldsymbol\lambda = -J M^{-1}\mathbf F - \dot J\dot{\mathbf q} - 2\zeta\omega\dot{\mathbf e} - \omega^2\mathbf e,\qquad \mathbf F_{pintle} = -K\,e(\mathbf d) - C\dot{\mathbf d},\qquad \delta_k = \varepsilon(\phi - \theta_k)`,
      p: 'Each fifth wheel is a pin joint in the road plane, and all of their forces λ are solved together each step, so a jerk at the tail travels up the chain. A pintle hook has free play (about 10 mm fore and aft, 4 mm sideways) before it bears through a stiff spring (3 MN/m). Trailer and dolly axles steer slightly as the body rolls on its springs (roll steer ε = 0.15, understeer). With these, the standard lane change (ISO 14791 / SAE J2179: one 0.4 Hz steer, 55 mph, 0.15 g at the tractor) gives rearward amplification ≈1.9 for doubles, ≈1.6 for a Rocky Mountain double and ≈3.4 for triples, close to measured values (≈2, ≈1.7, ≈3–3.5). Static load goes through kingpins only; a pintle hook carries none.', live: 'couple' },
    { h: 'Road slope and curves', tex: String.raw`a_{y,\text{felt}} = a_y - g\sin e,\qquad a_y = \frac{U^2}{R}\ \text{(steady in a curve)},\qquad \delta \approx k_{us}\frac{L}{R} + \delta_{wind}`,
      p: 'The road tilts across by its cross slope e: a 2% crown down to the right shoulder, or a curve’s banking down to the inside. Gravity’s share along the road surface pushes every body toward the low side, and the suspensions and tires feel the cornering acceleration less that share. In a curve the rig turns steadily at yaw rate U/R; the driver steers for the curve they see about 1.2 s ahead, and the steady solver finds the turn’s equilibrium in the curve’s rotating frame.', live: 'curve' },
  ];
  $('math').innerHTML = EQ.map((e, i) => `<div class="eq"><h3>${e.h}</h3><div class="tex" data-tex="${i}"><code>${e.tex.replace(/&/g, '&amp;').replace(/</g, '&lt;')}</code></div><p>${e.p}</p><p class="live" id="live-${e.live}"></p></div>`).join('');
  function renderTex() {
    if (!window.katex) return false;
    document.querySelectorAll('.tex[data-tex]').forEach((el) => {
      try { window.katex.render(EQ[Number(el.dataset.tex)].tex, el, { displayMode: true, throwOnError: false }); } catch { /* keep source */ }
    });
    return true;
  }
  if (!renderTex()) $('katexjs')?.addEventListener('load', renderTex);

  function updateMath() {
    const m = sim.metrics, v = sim.veh, aux = sim.aux;
    const set = (k, html) => { const el = $(`live-${k}`); if (el) el.innerHTML = `Now: ${html}`; };
    set('rho', `ρ = ${sim.rho.toFixed(3)} kg/m³, ${Math.round(sim.rho / 1.225 * 100)}% of sea level`);
    set('hf', `trailer centre of pressure ${mToFt(v.trailer.cpHeight).toFixed(1)} ft up, where the mean wind is ${Math.round(sim.hf.trailer * 100)}% of the reported ${msToMph(m.windSpeed).toFixed(0)} mph`);
    set('app', `V<sub>a</sub> = ${msToMph(m.apparentSpeed).toFixed(0)} mph at β = ${Math.abs(m.apparentYawDeg).toFixed(1)}°`);
    const lb = (n) => Math.round(Math.abs(n) / 4.448).toLocaleString();
    set('force', `${v.units.map((u, b) => (u.kind === 'dolly' ? null : `${(u.name ?? u.label).toLowerCase()} ${lb(aux.sideForce[b])} lb`)).filter(Boolean).join(', ')}; total ${lb(aux.sideForceTotal)} lb side force, ${lb(aux.lift)} lb lift`);
    const ta = v.axles.find((a) => a.kind === 'trailer') ?? v.axles[3];
    const fz = ta.Fz0 / ta.tires, rated = ta.tireRated;
    const fr = tireFriction(sim.surface, mphToMs(inputs.speedMph), fz, rated, v.tirePsi);
    const vp = hydroplaneSpeedMph(v.tirePsi, fz, rated);
    set('mu', `trailer tire μ = ${fr.peak.toFixed(2)} peak, ${fr.slide.toFixed(2)} sliding; hydroplaning from ${vp.toFixed(0)} mph at ${v.tirePsi} psi${SURFACES[sim.surface].planing ? '' : ' (only on standing water or slush)'}`);
    set('tire', `slip angles ${aux.alpha.map((a) => (a * 180 / Math.PI).toFixed(2)).join(', ')}° (${v.axles[0].name.toLowerCase()} → ${v.axles[v.axles.length - 1].name.toLowerCase()})`);
    set('roll', `${v.units.map((u, b) => (u.kind === 'dolly' ? null : `${(u.name ?? u.label).toLowerCase()} ${m.bodyRollDeg[b].toFixed(2)}°`)).filter(Boolean).join(', ')}; fifth-wheel moment ${(Math.abs(aux.Mfw) / 1356).toFixed(1)} kft·lb, plate limit ${(aux.fwCap / 1356).toFixed(1)}${aux.jaws ? ', jaws engaged' : ''}`);
    const rd = v.road, Ums = mphToMs(inputs.speedMph);
    set('curve', `${rd.kappa ? `${Math.round(mToFt(rd.radius)).toLocaleString()} ft curve to the ${rd.kappa > 0 ? 'left' : 'right'}: U²/R = ${(Ums * Ums / rd.radius / 9.81).toFixed(3)} g` : 'straight road'}; cross slope ${(rd.slope * 100).toFixed(1)}% → ${Math.sin(rd.bank).toFixed(3)} g toward the ${rd.slope >= 0 ? 'right' : 'left'} edge`);
    set('couple', v.couplings.map((c, j) => `${c.kind === 'pintle' ? 'pintle' : c.lead === 0 ? 'fifth wheel' : 'dolly fifth wheel'}: ${lb(Math.hypot(aux.couplingForce[j].x, aux.couplingForce[j].y))} lb${aux.pintle[j] ? ` (eye ${(Math.abs(aux.pintle[j].lat) * 1000).toFixed(1)} mm off centre)` : ''}`).join(', ') + (v.trailers.length > 1 ? `; last trailer swing ${Math.abs(m.rearSwingDeg).toFixed(1)}°, peak ${sim.peaks.rearSwingDeg.toFixed(1)}°` : ''));
    set('ltr', `axle roll ${m.axleRollDeg.map((t) => t.toFixed(2)).join(', ')}°; wheel gap ${m.liftGapIn.map((g) => g.toFixed(1)).join(', ')} in; CG ${Math.round(Math.max(...sim.aux.tipRatio.map(Math.abs)) * 100)}% of the way to the tire edge${sim.peaks.landings ? `; wheels have set back down ${sim.peaks.landings}×` : ''}${sim.firstLift ? `; first lift: ${sim.firstLift.axle}` : ''}`);
    const srt = staticRolloverThreshold(v);
    set('srt', `${srt.g.toFixed(2)} g, ${srt.name.toLowerCase()} first`);
    set('rim', `M<sub>kp</sub> = ${Math.round(Math.abs(aux.kingpinTorque))} N·m → ${Math.abs(m.rimForceLb).toFixed(1)} lb at the rim`);
    if (steady && crit) {
      const lim = crit.mph === 0 ? `At ${inputs.speedMph} mph on this surface: ${crit.limit}.` : Number.isFinite(crit.mph) ? `Steady crosswind limit at ${inputs.speedMph} mph: <b>${crit.mph.toFixed(0)} mph</b> (${crit.limit}).` : 'No steady limit below 120 mph.';
      set('steady', steady.solved
        ? `hold ${Math.abs(steady.handWheelDeg).toFixed(1)}° ${lr(steady.handWheelDeg)} on the wheel (${Math.abs(steady.roadWheelDeg).toFixed(2)}° at the road wheels); tires ${Math.abs(steady.wheelsToRoadDeg).toFixed(2)}° into the wind; trailer crab ${Math.abs(steady.crabTrailerDeg).toFixed(2)}°. ${lim}`
        : `no steady balance: this wind alone is more than the rig can hold. ${lim}`);
    }
  }

  // ---------- model notes ----------
  const MODEL = [
    ['Rig', `Singles and Rocky Mountain doubles: a ${Math.round(kgToLb(TRACTOR.mass)).toLocaleString()} lb 6x4 sleeper on a ${mToFt(TRACTOR.wheelbase).toFixed(0)} ft wheelbase. Doubles and triples: a ${Math.round(kgToLb(DAYCAB_4X2.mass)).toLocaleString()} lb 4x2 day cab on ${mToFt(DAYCAB_4X2.wheelbase).toFixed(0)} ft with one drive axle. A single trailer rides on the fifth wheel and a two-axle tandem. Doubles and triples pull 28 ft single-axle pups (about 7,000 lb empty), each extra one on a converter dolly hooked to the trailer ahead by a pintle; the Rocky Mountain double leads with a 48 ft tandem trailer. Every axle has its own load, tires, track, suspension and roll centre; the scale ticket follows the load through each kingpin.`],
    ['Wind', 'Reported wind at 33 ft is scaled to each body’s height. The truck feels the wind plus its own motion. Gusts are 1-cosine pulses with your rise time. Turbulence adds constant buffeting with the Kaimal spectrum measured near the ground, scaled to how fast the truck moves through the air. Each gust reaches the tractor first and the last trailer up to a second later. Shelter (a tree line or cut with gaps, or overpasses) blocks most of the wind over stretches of road, with sharp edges where the rig drives back into it. Trailers behind the first are partly in its wake. Thin air at altitude or in heat pushes less.'],
    ['Road', 'The road slopes across: a crowned right lane drains to the shoulder, a curve is banked toward its inside. Curves are constant-radius arcs with no transition spiral; the wind keeps its angle to the road through the curve, as on a long sweeping bend. The views draw a curve straightened.'],
    ['Tires and road', 'Nine surfaces with peak and sliding grip, speed sensitivity on wet roads, more grip per pound on lightly loaded tires, and hydroplaning that depends on tire pressure. Tires take about 0.75 m of rolling to build force.'],
    ['Lean and lift', 'Every body leans on its suspension. The fifth wheel passes roll moment through the plate, then through the jaws after 1.5° of lash; a dolly leans with its trailer; a pintle passes none, so a rear trailer can go over alone. Each axle rolls on its own tires. Tires can push but not pull, so a strong enough push lifts an axle’s upwind wheels off the road; when it eases they drop back and bounce on the tires. A body whose centre of gravity passes its downwind tires goes over.'],
    ['Steering', 'The driver steers to keep the rig centred, after a reaction delay, feeling the cab yaw sooner through the seat. Steering-wheel angle is road-wheel angle × 22. Rim pull comes from the tires’ aligning moment through the steering gear and power assist.'],
    ['Drawn larger', `In the lane view the front-wheel steer is drawn ${STEER_DRAW_X}× actual and in the rear view the lean ${LEAN_DRAW_X}× actual. The 3D view shows true angles unless you tick Lean ×3; wheel lift comes straight from each axle’s roll in the model. The steering-wheel dial shows the true angle.`],
    ['3D forces', 'Arrows are drawn from the model each frame at one scale (1 m = 2 kN): wind force at each body’s centre of pressure, each axle’s tire side force at the ground, drive-tire pull, and the force the fifth wheel passes between trailer and tractor. Arcs on the ground fill as each axle uses its grip.'],
    ['Left out', 'Cargo shifting and tank slosh, trailer frame twist (the tractor frame’s is modelled), dolly roll on its own springs, braking, hills, curve entry spirals, other traffic, sideways variation of turbulence along the rig (each body meets the same eddies in turn), and the aerodynamic admittance of eddies near the truck’s own size. Many parameters are typical values, not measurements of one specific truck.'],
  ];
  $('model').innerHTML = MODEL.map(([h, p]) => `<div><h3>${h}</h3><p>${p}</p></div>`).join('');

  buildControls();
  if (initialPreset != null) $('preset').value = String(initialPreset);
  syncControls();
  pal = palette();
  computeSteady();
  restart();
  startMap();
  requestAnimationFrame(frame);
}
