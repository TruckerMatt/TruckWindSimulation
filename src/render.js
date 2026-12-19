// Canvas drawing for the simulator page. Pure drawing: reads simulation state, never changes it.
import { LANE_HALF, SHOULDER } from './simulation.js';
import { windVector } from './wind.js';
import { msToMph } from './units.js';

const LANE_W = 2 * LANE_HALF;

const NAMES = ['bg', 'panel', 'ink', 'muted', 'rule', 'sign', 'accent', 'safe', 'caution', 'danger',
  'asphalt', 'shoulder', 'grass', 'line', 'yellow', 'trailer', 'cab', 'tire', 'sky'];

// Resolve CSS custom colours (including light-dark()) for canvas use.
export function palette() {
  let el = palette.el;
  if (!el) {
    el = palette.el = document.createElement('span');
    el.style.display = 'none';
    document.body.appendChild(el);
  }
  return Object.fromEntries(NAMES.map((n) => { el.style.color = `var(--${n})`; return [n, getComputedStyle(el).color]; }));
}

// Size a canvas backing store to its CSS box; returns a context in CSS pixels.
export function fit(canvas) {
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

const lerp = (a, b, t) => a + (b - a) * t;
export const levelColor = (pal, v, warn, bad) => (v >= bad ? pal.danger : v >= warn ? pal.caution : pal.safe);

// ---------- top-down highway view ----------
export class TopView {
  constructor(canvas) { this.canvas = canvas; this.particles = []; this.trail = []; this.lastTrail = -1; }

  reset() { this.particles = []; this.trail = []; this.lastTrail = -1; }

  draw(sim, pal, dtReal) {
    const { ctx, w, h } = fit(this.canvas);
    const units = sim.veh.units, last = units.length - 1;
    const yTop = LANE_HALF + LANE_W + 1.2, yBot = -LANE_HALF - SHOULDER - 2.5;
    const ol = sim.outlines();
    // frame the whole rig: from the tractor's nose to the last trailer's tail
    const p0 = sim.pose(0);
    const nose = p0.x + units[0].frontX, tail = Math.min(...ol[last].map((p) => p.x));
    const span = Math.max(w < 600 ? 28 : 42, nose - tail + 10);
    const k = Math.min(w / span, h / (yTop - yBot));
    const camX = (nose + tail) / 2;
    const midY = (yTop + yBot) / 2;
    const X = (x) => (x - camX) * k + w / 2;
    const Y = (y) => h / 2 - (y - midY) * k;

    // ground and road
    ctx.fillStyle = pal.grass; ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = pal.shoulder; ctx.fillRect(0, Y(-LANE_HALF), w, Y(-LANE_HALF - SHOULDER) - Y(-LANE_HALF));
    ctx.fillStyle = pal.asphalt; ctx.fillRect(0, Y(LANE_HALF + LANE_W + 0.6), w, Y(-LANE_HALF) - Y(LANE_HALF + LANE_W + 0.6));
    const x0 = camX - w / 2 / k - 20, x1 = camX + w / 2 / k + 20;
    // rumble strip on shoulder
    ctx.fillStyle = pal.asphalt;
    for (let x = Math.floor(x0 / 0.6) * 0.6; x < x1; x += 0.6) ctx.fillRect(X(x), Y(-LANE_HALF - 0.25), 0.25 * k, 0.4 * k);
    // edge lines
    ctx.fillStyle = pal.line; ctx.fillRect(0, Y(-LANE_HALF) - 0.08 * k, w, 0.15 * k);
    ctx.fillStyle = pal.yellow; ctx.fillRect(0, Y(LANE_HALF + LANE_W + 0.3) - 0.08 * k, w, 0.15 * k);
    // dashed divider: 10 ft dash, 30 ft gap
    ctx.fillStyle = pal.line;
    const period = 12.19, dash = 3.05;
    for (let x = Math.floor(x0 / period) * period; x < x1; x += period) ctx.fillRect(X(x), Y(LANE_HALF) - 0.07 * k, dash * k, 0.14 * k);
    // mile markers along shoulder for sense of speed
    for (let x = Math.floor(x0 / 50) * 50; x < x1; x += 50) {
      ctx.fillStyle = pal.line; ctx.fillRect(X(x), Y(-LANE_HALF - SHOULDER - 0.6), 0.15 * k, 0.6 * k);
    }

    // trail of the last trailer's rear
    const rear = { x: (ol[last][2].x + ol[last][3].x) / 2, y: (ol[last][2].y + ol[last][3].y) / 2 };
    if (sim.t - this.lastTrail > 0.1) { this.trail.push(rear); this.lastTrail = sim.t; if (this.trail.length > 200) this.trail.shift(); }
    ctx.strokeStyle = pal.accent; ctx.globalAlpha = 0.5; ctx.lineWidth = 2; ctx.beginPath();
    this.trail.forEach((p, i) => (i ? ctx.lineTo(X(p.x), Y(p.y)) : ctx.moveTo(X(p.x), Y(p.y))));
    ctx.stroke(); ctx.globalAlpha = 1;

    // rig
    const m = sim.metrics;
    const poly = (pts, fill, stroke) => {
      ctx.beginPath(); pts.forEach((p, i) => (i ? ctx.lineTo(X(p.x), Y(p.y)) : ctx.moveTo(X(p.x), Y(p.y))));
      ctx.closePath(); ctx.fillStyle = fill; ctx.fill(); if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1; ctx.stroke(); }
    };
    const T = sim.veh.tractor;
    const wheel = (b, ox, oy, len, wid, steer, color) => {
      const p = sim.pose(b), c = Math.cos(p.psi), sn = Math.sin(p.psi);
      const cx = p.x + c * ox - sn * oy, cy = p.y + sn * ox + c * oy;
      const a = p.psi + steer, ca = Math.cos(a), sa = Math.sin(a);
      const pts = [[len / 2, wid / 2], [len / 2, -wid / 2], [-len / 2, -wid / 2], [-len / 2, wid / 2]]
        .map(([u, v]) => ({ x: cx + ca * u - sa * v, y: cy + sa * u + ca * v }));
      poly(pts, color);
    };
    const local = (b, u, v) => {
      const p = sim.pose(b), c = Math.cos(p.psi), sn = Math.sin(p.psi);
      return { x: p.x + c * u - sn * v, y: p.y + sn * u + c * v };
    };
    const part = (b, fx, len, hw, fill) => poly([[fx, hw], [fx, -hw], [fx - len, -hw], [fx - len, hw]].map(([u, v]) => local(b, u, v)), fill);
    const tireCol = (use) => (use > 0.95 ? pal.danger : use > 0.7 ? pal.caution : pal.tire);
    // wheels of every axle (duals drawn as one wide tire)
    sim.veh.axles.forEach((a, i) => {
      for (const side of [1, -1]) {
        if (a.kind === 'steer') wheel(a.body, a.x, side * 1.0, 1.0, 0.35, sim.delta * STEER_DRAW_X, tireCol(m.useAxle[i]));
        else wheel(a.body, a.x, side * 0.95, 1.0, 0.55, 0, tireCol(m.useAxle[i]));
      }
    });
    // tractor frame; dollies as drawbar and frame
    part(0, T.steer + 1.0 - 2.2, T.length - 2.2, 0.55, pal.tire);
    units.forEach((u, b) => {
      if (u.kind !== 'dolly') return;
      const a = local(b, u.frontX, 0), c = local(b, 0.4, 0);
      ctx.strokeStyle = pal.tire; ctx.lineWidth = Math.max(2, 0.15 * k);
      ctx.beginPath(); ctx.moveTo(X(a.x), Y(a.y)); ctx.lineTo(X(c.x), Y(c.y)); ctx.stroke();
      part(b, 0.5, 1.0, 0.9, pal.tire);
    });
    // trailer boxes with roof ribs, rear first so overlaps look right
    for (let b = last; b >= 1; b--) {
      const u = units[b];
      if (u.kind !== 'trailer') continue;
      poly(ol[b], pal.trailer, pal.muted);
      ctx.strokeStyle = pal.rule; ctx.lineWidth = 1;
      for (let d = 1.2; d < u.length; d += 1.2) {
        const p = local(b, u.frontX - d, u.width / 2), q = local(b, u.frontX - d, -u.width / 2);
        ctx.beginPath(); ctx.moveTo(X(p.x), Y(p.y)); ctx.lineTo(X(q.x), Y(q.y)); ctx.stroke();
      }
    }
    const front1 = T.steer + 1.0;
    part(0, front1, 2.0, 1.05, pal.cab);
    part(0, front1 - 2.0, 2.4, T.width / 2, pal.cab);

    // wind streaks: particles move with the wind over the ground
    const ws = sim.windNow;
    const wv = windVector(ws.speed * sim.hf.trailer, ws.dirDeg);
    const want = Math.round(lerp(0, 90, Math.min(1, ws.speed / 25)));
    const left = camX - w / 2 / k, right = camX + w / 2 / k;
    while (this.particles.length < want) {
      this.particles.push({ x: lerp(left, right, Math.random()), y: lerp(yBot, yTop, Math.random()), age: Math.random() * 2 });
    }
    if (this.particles.length > want) this.particles.length = want;
    const sp = Math.hypot(wv.x, wv.y) || 1;
    ctx.strokeStyle = pal.line; ctx.lineWidth = 1.5;
    for (const p of this.particles) {
      p.x += wv.x * dtReal; p.y += wv.y * dtReal; p.age += dtReal;
      if (p.age > 2.5 || p.x < left - 10 || p.x > right + 10 || p.y < yBot - 2 || p.y > yTop + 2) {
        // respawn on the upwind side
        p.age = 0;
        if (Math.abs(wv.y) > Math.abs(wv.x)) { p.y = wv.y > 0 ? yBot : yTop; p.x = lerp(left, right, Math.random()); }
        else { p.x = wv.x > 0 ? left : right; p.y = lerp(yBot, yTop, Math.random()); }
      }
      const L = Math.min(3, 0.12 * sp);
      ctx.globalAlpha = 0.25 + 0.5 * Math.sin(Math.PI * Math.min(1, p.age / 2.5));
      ctx.beginPath(); ctx.moveTo(X(p.x), Y(p.y)); ctx.lineTo(X(p.x - wv.x / sp * L), Y(p.y - wv.y / sp * L)); ctx.stroke();
    }
    ctx.globalAlpha = 1;

    // labels in place
    ctx.font = '600 13px Overpass, sans-serif';
    ctx.fillStyle = pal.line; ctx.textBaseline = 'middle';
    ctx.fillText('Shoulder', 8, Y(-LANE_HALF - SHOULDER / 2));
    ctx.fillText('Your lane', 8, Y(0));
    ctx.fillText('Passing lane', 8, Y(LANE_HALF + LANE_W / 2));
    // wind arrow badge
    const dirTxt = `Wind ${msToMph(ws.speed).toFixed(0)} mph${ws.gust > 0.5 ? ' (gust)' : ''}`;
    const bw = ctx.measureText(dirTxt).width + 56;
    ctx.fillStyle = 'rgba(0,0,0,0.55)'; ctx.fillRect(w - bw - 8, 8, bw, 30);
    ctx.fillStyle = '#fff'; ctx.fillText(dirTxt, w - bw + 36, 23);
    const ax = w - bw + 18, ay = 23, ang = Math.atan2(-wv.y, wv.x);
    ctx.save(); ctx.translate(ax, ay); ctx.rotate(ang);
    ctx.strokeStyle = pal.accent; ctx.fillStyle = pal.accent; ctx.lineWidth = 3;
    ctx.beginPath(); ctx.moveTo(-10, 0); ctx.lineTo(6, 0); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(11, 0); ctx.lineTo(3, -6); ctx.lineTo(3, 6); ctx.closePath(); ctx.fill();
    ctx.restore();
  }
}

export const STEER_DRAW_X = 4;   // road-wheel steer is drawn this many times actual
export const LEAN_DRAW_X = 3;    // rear-view lean is drawn this many times actual

// ---------- rear view ----------
export function drawRear(canvas, sim, pal, tip) {
  const { ctx, w, h } = fit(canvas);
  // the last trailer: what a driver behind the rig sees
  const units = sim.veh.units;
  let bR = units.length - 1;
  while (units[bR].kind !== 'trailer') bR--;
  const R = units[bR], m = sim.metrics;
  const axI = sim.veh.axles.map((a, i) => (a.body === bR ? i : -1)).filter((i) => i >= 0);
  const ax0 = sim.veh.axles[axI[0]];
  const k = Math.min(w / 6.5, (h - 30) / 4.6);
  const cx = w / 2, gy = h - 34;
  ctx.fillStyle = pal.sky; ctx.fillRect(0, 0, w, h);
  ctx.fillStyle = pal.asphalt; ctx.fillRect(0, gy, w, h - gy);
  const phi = Math.max(-0.7, Math.min(0.7, sim.pose(bR).phi * LEAN_DRAW_X));   // trailer body roll
  const ltrR = axI.reduce((acc, i) => (Math.abs(sim.aux.ltr[i]) > Math.abs(acc) ? sim.aux.ltr[i] : acc), 0);
  // Viewer behind the trailer: the rig's left (+y) is screen-left.
  const toScreen = (l, z) => ({ x: cx - l * k, y: gy - z * k });
  const half = ax0.track / 2;
  // Tip-over animation pivots about the downwind tire line.
  const pivotL = Math.sign(ltrR || 1) * (half + 0.3);
  const rot = (l, z, a, pl, pz) => {
    const c = Math.cos(a), s = Math.sin(a), dl = l - pl, dz = z - pz;
    return { l: pl + dl * c + dz * s, z: pz + dz * c - dl * s };
  };
  const body = (l, z) => {
    let p = rot(l, z, phi, 0, ax0.rollCentre);
    if (tip) p = rot(p.l, p.z, tip * Math.sign(pivotL), pivotL, 0);
    return toScreen(p.l, p.z);
  };
  const wheelPt = (l, z) => {
    const p = tip ? rot(l, z, tip * Math.sign(pivotL), pivotL, 0) : { l, z };
    return toScreen(p.l, p.z);
  };
  // wheels (duals); a lifted side is raised by the model's wheel gap, drawn at the lean scale
  const gapT = Math.max(...axI.map((i) => sim.aux.gap[i])) * LEAN_DRAW_X;
  const lightSide = ltrR >= 0 ? -1 : 1;
  for (const side of [1, -1]) {
    const up = side === lightSide ? Math.min(1.2, gapT) : 0;
    const pts = [[side * (half + 0.3), up], [side * (half - 0.3), up], [side * (half - 0.3), 1.0 + up], [side * (half + 0.3), 1.0 + up]].map(([l, z]) => wheelPt(l, z));
    ctx.fillStyle = pal.tire; ctx.beginPath(); pts.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y))); ctx.closePath(); ctx.fill();
  }
  // box
  const hw = R.width / 2;
  const boxTop = R.topH > R.floorH + 0.2 ? R.topH : R.floorH + 0.15;
  const box = [[hw, R.floorH], [-hw, R.floorH], [-hw, boxTop], [hw, boxTop]].map(([l, z]) => body(l, z));
  ctx.fillStyle = pal.trailer; ctx.strokeStyle = pal.muted; ctx.lineWidth = 1.5;
  ctx.beginPath(); box.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y))); ctx.closePath(); ctx.fill(); ctx.stroke();
  if (R.topH > R.floorH + 0.2 && R.type !== 'tanker') {
    // rear doors
    const a = body(0, R.floorH + 0.1), b = body(0, boxTop - 0.1);
    ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
  }
  // CG marker
  const cg = body(0, R.cgHeight);
  ctx.fillStyle = pal.accent; ctx.beginPath(); ctx.arc(cg.x, cg.y, 5, 0, 7); ctx.fill();
  ctx.font = '600 13px Overpass, sans-serif'; ctx.textBaseline = 'middle';
  ctx.fillStyle = pal.ink; ctx.fillText('CG', cg.x + 8, cg.y);

  // tire load bars
  const ltr = Math.max(-1, Math.min(1, ltrR));
  const loads = [{ side: 1, v: (1 + ltr) / 2 }, { side: -1, v: (1 - ltr) / 2 }];
  for (const L of loads) {
    const p = toScreen(L.side * half, 0);
    const bh = 22 * L.v * 2;
    ctx.fillStyle = L.v < 0.1 ? pal.danger : L.v < 0.25 ? pal.caution : pal.safe;
    ctx.fillRect(p.x - 18, gy + 6, 36 * Math.min(1, L.v * 2), 8);
    ctx.fillStyle = pal.line;
    ctx.fillText(`${Math.round(L.v * 100)}%`, p.x - 14, gy + 24);
    void bh;
  }
  // wind force arrow from upwind side
  const F = sim.aux.sideForce[bR];
  if (Math.abs(F) > 50) {
    const dir = Math.sign(F);            // +: pushes toward screen-left
    const len = Math.min(w * 0.3, 20 + Math.abs(F) / 1000 * 2.5);
    const y0 = gy - R.cpHeight * k;
    const xStart = dir > 0 ? cx + hw * k + 12 + len : cx - hw * k - 12 - len;
    const xEnd = dir > 0 ? cx + hw * k + 12 : cx - hw * k - 12;
    ctx.strokeStyle = pal.accent; ctx.fillStyle = pal.accent; ctx.lineWidth = 5;
    ctx.beginPath(); ctx.moveTo(xStart, y0); ctx.lineTo(xEnd + dir * 10, y0); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(xEnd, y0); ctx.lineTo(xEnd + dir * 14, y0 - 9); ctx.lineTo(xEnd + dir * 14, y0 + 9); ctx.closePath(); ctx.fill();
    ctx.fillStyle = pal.ink;
    ctx.textAlign = dir > 0 ? 'right' : 'left';
    ctx.fillText(`${Math.round(Math.abs(F) / 4.448).toLocaleString()} lb`, xStart + (dir > 0 ? -0 : 0), y0 - 16);
    ctx.textAlign = 'left';
  }
  ctx.fillStyle = pal.line;
  ctx.fillText('Tire load', 8, gy + 16);
  void m;
}

// ---------- strip charts ----------
export function drawCharts(canvas, hist, pal) {
  const { ctx, w, h } = fit(canvas);
  ctx.clearRect(0, 0, w, h);
  const rows = [
    { key: 'ltr', label: 'Tip-over (100% = wheels lift)', min: 0, max: 1.2, cap: true, lines: [{ v: 1, c: pal.danger }, { v: 0.6, c: pal.caution }], fmt: (v) => `${Math.round(v * 100)}%` },
    { key: 'gap', label: 'Highest wheel off the road (in)', min: 0, max: 12, lines: [], fmt: (v) => `${v.toFixed(1)} in` },
    { key: 'use', label: 'Tire grip used', min: 0, max: 1.05, lines: [{ v: 1, c: pal.danger }, { v: 0.7, c: pal.caution }], fmt: (v) => `${Math.round(v * 100)}%` },
    { key: 'lane', label: 'Farthest corner from lane centre (ft, + = left)', min: -12, max: 12, lines: [{ v: LANE_HALF / 0.3048, c: pal.caution }, { v: -LANE_HALF / 0.3048, c: pal.caution }, { v: 0, c: pal.rule }], fmt: (v) => `${v.toFixed(1)} ft` },
    { key: 'hw', label: 'Steering wheel (degrees, + = left; dashed = steady hold)', min: -30, max: 30, lines: [{ v: 0, c: pal.rule }, ...(hist.steady != null ? [{ v: hist.steady, c: pal.accent }] : [])], fmt: (v) => `${v.toFixed(0)}°` },
  ];
  const rh = h / rows.length, padL = 8, padR = 64;
  ctx.font = '600 13px Overpass, sans-serif'; ctx.textBaseline = 'top';
  const span = 30;
  const tNow = hist.length ? hist[hist.length - 1].t : 0;
  rows.forEach((r, i) => {
    const y0 = i * rh + 18, y1 = (i + 1) * rh - 6;
    const Y = (v) => y1 - (Math.max(r.min, Math.min(r.max, v)) - r.min) / (r.max - r.min) * (y1 - y0);
    const X = (t) => padL + (1 - (tNow - t) / span) * (w - padL - padR);
    ctx.fillStyle = pal.muted; ctx.fillText(r.label, padL, i * rh + 2);
    for (const L of r.lines) { ctx.strokeStyle = L.c; ctx.globalAlpha = 0.7; ctx.lineWidth = 1; ctx.setLineDash([4, 4]);
      ctx.beginPath(); ctx.moveTo(padL, Y(L.v)); ctx.lineTo(w - padR, Y(L.v)); ctx.stroke(); }
    ctx.setLineDash([]); ctx.globalAlpha = 1;
    ctx.strokeStyle = pal.ink; ctx.lineWidth = 2; ctx.beginPath();
    let started = false;
    for (const p of hist) { if (tNow - p.t > span) continue; const x = X(p.t), y = Y(p[r.key]);
      if (started) ctx.lineTo(x, y); else { ctx.moveTo(x, y); started = true; } }
    ctx.stroke();
    if (hist.length) { const v = hist[hist.length - 1][r.key]; ctx.fillStyle = pal.ink; ctx.textBaseline = 'middle';
      ctx.fillText(r.cap && v >= 1 ? 'lift' : r.fmt(v), w - padR + 8, Y(v)); ctx.textBaseline = 'top'; }
  });
}

// ---------- risk map ----------
export function drawMap(canvas, job, inputs, pal) {
  const { ctx, w, h } = fit(canvas);
  ctx.clearRect(0, 0, w, h);
  const padL = 56, padB = 44, padT = 8, padR = 8;
  const S = job.speeds, W = job.winds;
  const cw = (w - padL - padR) / S.length, ch = (h - padT - padB) / W.length;
  const col = { safe: pal.safe, caution: pal.caution, danger: pal.danger };
  ctx.font = '600 13px Overpass, sans-serif';
  for (const c of job.cells) {
    const i = S.indexOf(c.speedMph), j = W.indexOf(c.windMph);
    const x = padL + i * cw, y = padT + (W.length - 1 - j) * ch;
    ctx.fillStyle = col[c.level]; ctx.fillRect(x + 1, y + 1, cw - 2, ch - 2);
    if (c.level === 'caution' && cw > 22 && c.reason) {
      ctx.fillStyle = '#3a2c00'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
      ctx.fillText({ 'wheel load': 'T', grip: 'G', swing: 'S', lane: 'L', steering: 'W' }[c.reason] ?? '', x + cw / 2, y + ch / 2);
    }
    if (c.level === 'danger' && cw > 22) {
      ctx.fillStyle = '#fff'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
      ctx.fillText({ rollover: 'R', jackknife: 'J', 'trailer-swing': 'S', 'off-road': 'O', numerical: '?' }[c.result.failure.type] ?? '!', x + cw / 2, y + ch / 2);
    }
  }
  // pending cells
  ctx.fillStyle = pal.rule;
  for (let i = 0; i < S.length; i++) for (let j = 0; j < W.length; j++) {
    if (!job.cells.some((c) => c.speedMph === S[i] && c.windMph === W[j])) ctx.fillRect(padL + i * cw + 1, padT + (W.length - 1 - j) * ch + 1, cw - 2, ch - 2);
  }
  ctx.fillStyle = pal.muted; ctx.textAlign = 'center'; ctx.textBaseline = 'top';
  S.forEach((s, i) => { if (cw > 28 || i % 2 === 0) ctx.fillText(String(s), padL + (i + 0.5) * cw, h - padB + 6); });
  ctx.fillText('Truck speed (mph)', padL + (w - padL - padR) / 2, h - padB + 24);
  ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
  W.forEach((v, j) => ctx.fillText(String(v), padL - 8, padT + (W.length - 1 - j + 0.5) * ch));
  ctx.save(); ctx.translate(14, padT + (h - padT - padB) / 2); ctx.rotate(-Math.PI / 2); ctx.textAlign = 'center';
  ctx.fillText('Sustained wind (mph)', 0, 0); ctx.restore();
  // marker at current inputs
  const fx = (inputs.speedMph - S[0]) / (S[S.length - 1] - S[0]);
  const fy = (inputs.windMph - W[0]) / (W[W.length - 1] - W[0]);
  const mx = padL + cw / 2 + fx * (S.length - 1) * cw;
  const my = padT + ch / 2 + (1 - fy) * (W.length - 1) * ch;
  if (fx >= -0.05 && fx <= 1.05 && fy >= -0.05 && fy <= 1.05 && Math.min(cw, ch) > 8) {
    ctx.strokeStyle = pal.ink; ctx.lineWidth = 3; ctx.beginPath(); ctx.arc(mx, my, Math.min(cw, ch) * 0.42, 0, 7); ctx.stroke();
    ctx.strokeStyle = pal.panel; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(mx, my, Math.min(cw, ch) * 0.42 - 2.5, 0, 7); ctx.stroke();
  }
  ctx.textAlign = 'left';
  return { padL, padT, cw, ch };
}

// ---------- steering wheel dial ----------
// Drawn at true angle (no exaggeration). steadyDeg: hold angle from the equilibrium solve.
export function drawWheel(canvas, handDeg, steadyDeg, pal) {
  const { ctx, w, h } = fit(canvas);
  ctx.clearRect(0, 0, w, h);
  const cx = w / 2, cy = h / 2, R = Math.min(w, h) / 2 - 10;
  if (R < 24) return;   // canvas not laid out yet
  // + = left = counter-clockwise on screen
  const ang = (d) => -d * Math.PI / 180;
  if (steadyDeg != null && Number.isFinite(steadyDeg)) {
    const a = ang(steadyDeg) - Math.PI / 2;
    ctx.strokeStyle = pal.accent; ctx.lineWidth = 3; ctx.setLineDash([4, 3]);
    ctx.beginPath(); ctx.moveTo(cx + Math.cos(a) * (R - 16), cy + Math.sin(a) * (R - 16));
    ctx.lineTo(cx + Math.cos(a) * (R + 8), cy + Math.sin(a) * (R + 8)); ctx.stroke(); ctx.setLineDash([]);
  }
  ctx.save(); ctx.translate(cx, cy); ctx.rotate(ang(handDeg));
  ctx.strokeStyle = pal.ink; ctx.lineWidth = 9;
  ctx.beginPath(); ctx.arc(0, 0, R - 6, 0, 7); ctx.stroke();
  ctx.lineWidth = 7;
  for (const a of [Math.PI / 2, Math.PI * 7 / 6, -Math.PI / 6]) {
    ctx.beginPath(); ctx.moveTo(Math.cos(a) * 12, Math.sin(a) * 12); ctx.lineTo(Math.cos(a) * (R - 8), Math.sin(a) * (R - 8)); ctx.stroke();
  }
  ctx.fillStyle = pal.ink; ctx.beginPath(); ctx.arc(0, 0, 14, 0, 7); ctx.fill();
  ctx.fillStyle = pal.accent; ctx.fillRect(-4, -R - 1, 8, 12);   // top-centre mark
  ctx.restore();
}
