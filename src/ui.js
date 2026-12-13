// Page wiring: controls, animation loop, gauges, charts and risk map.
import { Simulation, LANE_HALF } from './simulation.js';
import { createRiskMapJob } from './riskmap.js';
import { defaultInputs, buildVehicle, TRAILER_TYPES, ROAD_MU, MAX_GROSS_KG, TRACTOR } from './vehicle-config.js';
import { TopView, drawRear, drawCharts, drawMap, palette, levelColor } from './render.js';
import { msToMph, kgToLb, mToFt, DEG } from './units.js';

{
  const $ = (id) => document.getElementById(id);
  const STORE = 'truckwind.inputs.v1';

  const CONTROLS = [
    { group: 'Truck', items: [
      { id: 'speedMph', label: 'Truck speed', min: 10, max: 80, step: 1, fmt: (v) => `${v} mph` },
      { id: 'trailerType', label: 'Trailer', options: Object.entries(TRAILER_TYPES).map(([k, t]) => [k, t.label]) },
      { id: 'cargoLb', label: 'Cargo weight', min: 0, max: 50000, step: 500, fmt: (v) => `${Number(v).toLocaleString()} lb`, hint: 'hint-cargo' },
      { id: 'cargoCgFt', label: 'Cargo centre of gravity above floor', min: 0.5, max: 8, step: 0.25, fmt: (v) => `${v} ft` },
    ] },
    { group: 'Wind', items: [
      { id: 'windMph', label: 'Sustained wind', min: 0, max: 90, step: 1, fmt: (v) => `${v} mph`, hint: 'Measured at 33 ft, as weather reports give it.' },
      { id: 'gustMph', label: 'Gusts up to', min: 0, max: 110, step: 1, fmt: (v) => `${v} mph` },
      { id: 'windDirDeg', label: 'Wind from', min: 0, max: 180, step: 5, fmt: dirText },
      { id: 'gustsPerMin', label: 'Gusts per minute', min: 0, max: 12, step: 0.5, fmt: (v) => `${v}` },
      { id: 'turbulence', label: 'Turbulence', min: 0, max: 0.4, step: 0.01, fmt: (v) => `${Math.round(v * 100)}%`, hint: 'Constant buffeting, as a share of the wind speed.' },
    ] },
    { group: 'Road and driver', items: [
      { id: 'road', label: 'Road surface', options: Object.keys(ROAD_MU).map((k) => [k, `${k[0].toUpperCase()}${k.slice(1)} (grip ${ROAD_MU[k]})`]) },
      { id: 'exposure', label: 'Exposure', options: [['open', 'Open country'], ['trees', 'Trees and buildings'], ['bridge', 'Bridge, 50 ft up']] },
      { id: 'reactionS', label: 'Driver reaction delay', min: 0.2, max: 1.5, step: 0.05, fmt: (v) => `${Number(v).toFixed(2)} s`, hint: 'Alert ≈ 0.4 s, tired or distracted ≈ 1 s.' },
    ] },
  ];

  const PRESETS = [
    { name: 'Empty van, high plains wind', v: { trailerType: 'dryvan', cargoLb: 0, speedMph: 65, windMph: 40, gustMph: 60, windDirDeg: 90, road: 'dry', exposure: 'open' } },
    { name: 'Loaded van, gusty day', v: { trailerType: 'dryvan', cargoLb: 40000, cargoCgFt: 4, speedMph: 65, windMph: 35, gustMph: 55, windDirDeg: 80, road: 'dry', exposure: 'open' } },
    { name: 'Black ice with a crosswind', v: { trailerType: 'dryvan', cargoLb: 40000, cargoCgFt: 4, speedMph: 55, windMph: 25, gustMph: 40, windDirDeg: 90, road: 'ice', exposure: 'open' } },
    { name: 'Empty reefer on a high bridge', v: { trailerType: 'reefer', cargoLb: 0, speedMph: 60, windMph: 30, gustMph: 45, windDirDeg: 100, road: 'wet', exposure: 'bridge' } },
    { name: 'Flatbed with a light load', v: { trailerType: 'flatbed', cargoLb: 10000, cargoCgFt: 2, speedMph: 65, windMph: 40, gustMph: 60, windDirDeg: 90, road: 'dry', exposure: 'open' } },
    { name: 'Half-full tanker, wet road', v: { trailerType: 'tanker', cargoLb: 25000, speedMph: 60, windMph: 35, gustMph: 55, windDirDeg: 90, road: 'wet', exposure: 'open' } },
  ];

  function dirText(v) {
    v = Number(v);
    if (v <= 10) return `${v}° (headwind)`;
    if (v >= 170) return `${v}° (tailwind)`;
    if (v >= 80 && v <= 100) return `${v}° (right side)`;
    return v < 90 ? `${v}° (ahead right)` : `${v}° (behind right)`;
  }

  // ---------- state ----------
  let inputs = loadInputs();
  let sim = null, hist = [], running = true, timescale = 1, tip = 0, lastFrame = 0, acc = 0, histT = -1;
  let job = null, mapGeom = null, pal = null;
  const top = new TopView($('top'));

  function loadInputs() {
    const base = { ...defaultInputs(), ...PRESETS[0].v };
    try {
      const saved = JSON.parse(localStorage.getItem(STORE) || 'null');
      if (saved && typeof saved === 'object') {
        for (const k of Object.keys(base)) if (k in saved) base[k] = saved[k];
      }
    } catch { /* storage unavailable */ }
    return base;
  }
  function saveInputs() { try { localStorage.setItem(STORE, JSON.stringify(inputs)); } catch { /* ignore */ } }

  // ---------- controls ----------
  function buildControls() {
    $('preset').innerHTML = ['<option value="">Custom</option>', ...PRESETS.map((p, i) => `<option value="${i}">${p.name}</option>`)].join('');
    $('sliders').innerHTML = CONTROLS.map((g) => `<fieldset><legend>${g.group}</legend>${g.items.map((c) => {
      const hint = c.hint ? `<div class="hint" id="${c.hint.startsWith('hint-') ? c.hint : `h-${c.id}`}">${c.hint.startsWith('hint-') ? '' : c.hint}</div>` : '';
      if (c.options) {
        return `<div class="ctl"><label class="lab" for="${c.id}">${c.label}</label><select id="${c.id}">${c.options.map(([v, t]) => `<option value="${v}">${t}</option>`).join('')}</select>${hint}</div>`;
      }
      return `<div class="ctl"><div class="lab"><label for="${c.id}">${c.label}</label><output id="o-${c.id}" for="${c.id}"></output></div><input type="range" id="${c.id}" min="${c.min}" max="${c.max}" step="${c.step}">${hint}</div>`;
    }).join('')}</fieldset>`).join('');
    for (const g of CONTROLS) for (const c of g.items) {
      $(c.id).addEventListener('input', () => onInput(c));
    }
    $('preset').addEventListener('change', () => {
      const p = PRESETS[Number($('preset').value)];
      if (!p) return;
      inputs = { ...inputs, ...p.v };
      syncControls(); changed(true);
      $('preset').value = String(PRESETS.indexOf(p));
    });
  }

  function syncControls() {
    for (const g of CONTROLS) for (const c of g.items) {
      $(c.id).value = String(inputs[c.id]);
      if (!c.options) $(`o-${c.id}`).textContent = c.fmt(inputs[c.id]);
    }
    const v = buildVehicle(inputs);
    const maxLb = Math.floor(kgToLb(v.maxCargoKg) / 500) * 500;
    $('hint-cargo').textContent = v.cargoClamped
      ? `Limited to ${Math.round(kgToLb(v.maxCargoKg)).toLocaleString()} lb by 80,000 lb gross / trailer capacity.`
      : `Gross ${Math.round(kgToLb(TRACTOR.mass + v.trailer.mass)).toLocaleString()} lb (max cargo ${maxLb.toLocaleString()} lb).`;
    $('cargoCgFt').disabled = inputs.trailerType === 'tanker';
  }

  function onInput(c) {
    const el = $(c.id);
    inputs[c.id] = c.options ? el.value : Number(el.value);
    if (c.id === 'windMph' && inputs.gustMph < inputs.windMph) inputs.gustMph = inputs.windMph;
    if (c.id === 'gustMph' && inputs.gustMph < inputs.windMph) inputs.windMph = inputs.gustMph;
    $('preset').value = '';
    syncControls();
    changed(c.id !== 'speedMph' && c.id !== 'windMph' || !job);
  }

  let restartTimer = 0, mapTimer = 0, lastRatio = null;
  function changed(remap) {
    saveInputs();
    clearTimeout(restartTimer);
    restartTimer = setTimeout(restart, 120);
    const ratio = inputs.windMph > 0 ? inputs.gustMph / inputs.windMph : 1.4;
    if (remap || Math.abs(ratio - (lastRatio ?? ratio)) > 0.02) {
      clearTimeout(mapTimer);
      mapTimer = setTimeout(startMap, 500);
    }
    lastRatio = ratio;
    if (job) drawMapNow();
  }

  function restart() {
    sim = new Simulation(inputs, (Math.random() * 1e9) >>> 0);
    hist = []; tip = 0; acc = 0; histT = -1;
    top.reset();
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
    { id: 'g-tip', label: 'Tip-over', sub: 'Load shifted off the upwind wheels. 100% = wheels lift.' },
    { id: 'g-grip', label: 'Tire grip used', sub: 'Worst axle. 100% = tires sliding.' },
    { id: 'g-lane', label: 'Lane position', sub: 'Farthest corner of the rig. Bar ends are the lane lines.' },
  ];
  $('gauges').innerHTML = GAUGES.map((g) => `<div class="gauge"><div class="top"><span>${g.label}</span><b id="${g.id}-v">–</b></div><div class="bar${g.id === 'g-lane' ? ' mid' : ''}"><i id="${g.id}-b"></i></div><div class="sub" id="${g.id}-s">${g.sub}</div></div>`).join('');
  const READ = [
    ['r-app', 'Wind on trailer'], ['r-yaw', 'Wind angle to trailer'], ['r-force', 'Side force'],
    ['r-steer', 'Steering (road wheels)'], ['r-art', 'Trailer angle'], ['r-roll', 'Trailer lean'],
  ];
  $('readouts').innerHTML = READ.map(([id, l]) => `<div>${l}<b id="${id}">–</b></div>`).join('');

  function updateGauges() {
    const m = sim.metrics;
    const tipV = Math.max(m.ltrTrailer, m.ltrDrive, m.ltrSteer);
    const grip = Math.max(m.useSteer, m.useDrive, m.useTrailer);
    const setBar = (id, frac, color) => { const b = $(`${id}-b`); b.style.width = `${Math.min(100, frac * 100)}%`; b.style.background = color; };
    $('g-tip-v').textContent = `${Math.round(tipV * 100)}%`;
    setBar('g-tip', tipV, levelColor(pal, tipV, 0.6, 0.9));
    $('g-grip-v').textContent = `${Math.round(grip * 100)}%`;
    setBar('g-grip', grip, levelColor(pal, grip, 0.7, 0.95));
    const far = m.farCornerY;
    const over = Math.abs(far) - LANE_HALF;
    $('g-lane-v').textContent = over > 0 ? `${mToFt(over).toFixed(1)} ft over ${far > 0 ? 'left' : 'right'} line`
      : `${mToFt(-over).toFixed(1)} ft to ${far > 0 ? 'left' : 'right'} line`;
    const b = $('g-lane-b'); const frac = Math.max(-1, Math.min(1, far / LANE_HALF));
    b.style.width = `${Math.abs(frac) * 50}%`;
    b.style.left = frac >= 0 ? '50%' : `${50 + frac * 50}%`;
    b.style.background = over > 0 ? pal.danger : Math.abs(frac) > 0.85 ? pal.caution : pal.safe;
    // left of the road is screen-left: mirror so the bar reads like the windshield view
    b.parentElement.style.transform = 'scaleX(-1)';

    $('r-app').textContent = `${msToMph(m.apparentSpeed).toFixed(0)} mph`;
    $('r-yaw').textContent = `${Math.abs(m.apparentYawDeg).toFixed(0)}° from ${m.apparentYawDeg >= 0 ? 'right' : 'left'}`;
    $('r-force').textContent = `${Math.round(Math.abs(m.sideForceN) / 4.448).toLocaleString()} lb`;
    $('r-steer').textContent = `${Math.abs(m.steerDeg).toFixed(2)}° ${m.steerDeg >= 0 ? 'left' : 'right'}`;
    $('r-art').textContent = `${Math.abs(m.articulationDeg).toFixed(1)}°`;
    $('r-roll').textContent = `${Math.abs(m.rollDeg).toFixed(1)}°`;

    const st = $('status');
    let txt = 'Holding the lane', cls = '';
    if (sim.failure) { txt = { rollover: 'Rolled over', jackknife: 'Jackknifed', 'trailer-swing': 'Trailer swung out', 'off-road': 'Blown off the road', numerical: 'Simulation error' }[sim.failure.type]; cls = 'bad'; }
    else if (tipV >= 1) { txt = 'Wheels lifting!'; cls = 'bad'; }
    else if (grip > 0.95) { txt = 'Tires sliding'; cls = 'bad'; }
    else if (over > 0) { txt = 'Pushed over the line'; cls = 'warn'; }
    else if (tipV > 0.6 || grip > 0.7) { txt = 'Fighting the wind'; cls = 'warn'; }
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
        hist.push({ t: sim.elapsed, ltr: Math.max(m.ltrTrailer, m.ltrDrive, m.ltrSteer),
          use: Math.max(m.useSteer, m.useDrive, m.useTrailer), lane: mToFt(m.farCornerY) });
        if (hist.length > 700) hist.shift();
      }
      top.draw(sim, pal, running && !sim.failure ? dtReal * timescale : 0);
      drawRear($('rear'), sim, pal, tip);
      drawCharts($('charts'), hist, pal);
      updateGauges();
      $('clock').textContent = `${sim.elapsed.toFixed(1)} s`;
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
        ? `For: ${TRAILER_TYPES[inputs.trailerType].label}, ${Number(inputs.cargoLb).toLocaleString()} lb cargo, ${inputs.road} road, ${inputs.reactionS} s driver.`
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

  // theme changes
  const refreshPal = () => { pal = palette(); drawMapNow(); };
  new MutationObserver(refreshPal).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', refreshPal);
  const resizeObs = new ResizeObserver(() => drawMapNow());
  resizeObs.observe($('map'));

  // ---------- model notes ----------
  const v0 = buildVehicle(inputs);
  const MODEL = [
    ['Rig', `Tractor ${Math.round(kgToLb(TRACTOR.mass)).toLocaleString()} lb, ${mToFt(TRACTOR.wheelbase).toFixed(0)} ft wheelbase, joined to the trailer at the fifth wheel. Tractor and trailer each move and turn freely, so the trailer can swing and jackknife. Trailer side area ${Math.round(v0.trailer.sideArea / 0.0929)} sq ft for the ${v0.trailer.label}.`],
    ['Wind', 'Reported wind is at 33 ft and is scaled down to trailer height (open country loses about 17%). The truck feels the wind plus its own motion, so speed raises the force and swings the wind angle forward. Gusts rise and fall over 3–8 s; turbulence adds constant buffeting.'],
    ['Aerodynamics', 'Side force uses wind-tunnel trends for high-sided trucks: it climbs steeply up to about 30° and peaks near 60°. Lift at high angles lightens the tires. The push acts ahead of the trailer middle at small angles, which is why the trailer shoves the back of the tractor.'],
    ['Tires', 'Each axle group uses a brush tire model: grip builds with slip, then saturates at road grip × load. Drive tires share grip between pulling and holding the road.'],
    ['Tip-over', 'The trailer leans on its suspension. Load moves from the upwind to the downwind tires as the wind pushes high on the box and the body leans. When the upwind tires carry nothing for a quarter-second, the rig is counted as rolled over.'],
    ['Driver', 'The driver steers to keep the rig centred in the lane, judging drift after their reaction delay and feeling the cab yaw sooner through the seat. Slower drivers have to correct more gently or they over-correct.'],
    ['Left out', 'Cargo shifting and tank slosh, the tractor’s own lean, braking, hills and curves, other traffic, and wind shadows from cuts and overpasses. Real trailers, loads and roads vary.'],
  ];
  $('model').innerHTML = MODEL.map(([h, p]) => `<div><h3>${h}</h3><p>${p}</p></div>`).join('');
  void DEG; void MAX_GROSS_KG;

  buildControls();
  syncControls();
  pal = palette();
  restart();
  startMap();
  requestAnimationFrame(frame);
}
