// 3D chase view of the rig with an optional force overlay. Loaded on demand; if three.js
// can't load, the page keeps its 2D views.
// Sim axes: x along the road, y to the left, z up. three.js axes: x along the road, y up,
// z = −(sim y), i.e. to the right. A sim point (x, y, z) maps to (x − ox, z, −y), where ox is
// a moving origin that keeps coordinates small for float precision.
import * as THREE from 'https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js';
import { LANE_HALF, SHOULDER } from './simulation.js';
import { windVector } from './wind.js';

const LANE_W = 2 * LANE_HALF;
const WHEEL_R = 0.52, WHEEL_W = 0.28;
export const FORCE_SCALE = 2000;          // N per metre of arrow
const ARROW_MAX = 18;                     // m
const MAX_UNITS = 6, MAX_AXLES = 8;
const N_STREAKS = 150;

// CSS colour (any syntax the browser understands) → THREE.Color
const swatch = document.createElement('canvas').getContext('2d', { willReadFrequently: true });
function col(css) {
  swatch.clearRect(0, 0, 1, 1);
  swatch.fillStyle = '#000'; swatch.fillStyle = css; swatch.fillRect(0, 0, 1, 1);
  const [r, g, b] = swatch.getImageData(0, 0, 1, 1).data;
  return new THREE.Color(r / 255, g / 255, b / 255).convertSRGBToLinear();
}

const VIEWS = {
  chase: { az: Math.PI - 0.42, el: 0.3, dist: 36 },
  side: { az: -Math.PI / 2, el: 0.12, dist: 30 },
  above: { az: Math.PI, el: 1.38, dist: 40 },
  front: { az: 0.35, el: 0.16, dist: 26 },
};

export class ChaseView {
  constructor(canvas) {
    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(42, 2, 2, 900);
    this.view = { ...VIEWS.chase };
    this.target = new THREE.Vector3();
    this.forces = true;
    this.leanX = 1;
    this.mats = {};
    this._lights();
    this._road();
    this._streaks();
    this._overlay();
    this._drag();
    this.ro = new ResizeObserver(() => this._resize());
    this.ro.observe(canvas);
    this._resize();
  }

  setView(name) { if (VIEWS[name]) this.view = { ...VIEWS[name] }; }

  _resize() {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  _drag() {
    let last = null;
    const c = this.canvas;
    c.addEventListener('pointerdown', (e) => { last = { x: e.clientX, y: e.clientY }; c.setPointerCapture(e.pointerId); });
    c.addEventListener('pointermove', (e) => {
      if (!last) return;
      this.view.az -= (e.clientX - last.x) * 0.008;
      if (e.pointerType === 'mouse') this.view.el = Math.max(0.03, Math.min(1.45, this.view.el + (e.clientY - last.y) * 0.006));
      last = { x: e.clientX, y: e.clientY };
    });
    const end = () => { last = null; };
    c.addEventListener('pointerup', end); c.addEventListener('pointercancel', end);
  }

  _lights() {
    this.hemi = new THREE.HemisphereLight(0xdde8f0, 0x556644, 1.1);
    this.scene.add(this.hemi);
    const sun = this.sun = new THREE.DirectionalLight(0xffffff, 2.2);
    sun.position.set(-30, 60, 40);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -40, right: 40, top: 40, bottom: -40, near: 1, far: 200 });
    this.scene.add(sun, sun.target);
  }

  _mat(key, color, opts = {}) {
    const m = this.mats[key] ??= new THREE.MeshStandardMaterial({ roughness: 0.8, metalness: 0, ...opts });
    if (color) m.color.copy(color);
    return m;
  }

  _road() {
    const g = this.roadGroup = new THREE.Group();
    this.scene.add(g);
    const yR = -LANE_HALF - SHOULDER, yL = LANE_HALF + LANE_W + 1.2;
    // Layers are kept apart with polygon offset so road, shoulder and paint never
    // z-fight, even on GPUs with a 16-bit depth buffer.
    const layer = (mat, n) => { mat.polygonOffset = true; mat.polygonOffsetFactor = -n; mat.polygonOffsetUnits = -4 * n; return mat; };
    const strip = (y0, y1, mat, h = 0) => {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(900, y1 - y0), mat);
      m.rotation.x = -Math.PI / 2; m.position.set(0, h, -(y0 + y1) / 2); m.receiveShadow = true;
      g.add(m); return m;
    };
    this.ground = strip(-200, 200, this._mat('grass'), -0.25);
    this.asphalt = strip(yR, yL, this._mat('asphalt'), 0);
    this.shoulderMesh = strip(yR, -LANE_HALF, layer(this._mat('shoulder'), 1), 0.01);
    const line = (y, w, mat) => strip(y - w / 2, y + w / 2, mat, 0.02);
    line(-LANE_HALF, 0.15, layer(this._mat('line', null, { roughness: 0.6 }), 2));
    line(LANE_HALF + LANE_W, 0.15, layer(this._mat('yellow', null, { roughness: 0.6 }), 2));
    // lane dashes: 10 ft painted, 30 ft gap
    this.dashPeriod = 12.2;
    const nd = Math.ceil(900 / this.dashPeriod);
    this.dashes = new THREE.InstancedMesh(new THREE.PlaneGeometry(3.05, 0.15), this._mat('line'), nd);
    g.add(this.dashes);
    // roadside: delineators, flag poles, trees, guard rail (bridge)
    this.posts = new THREE.InstancedMesh(new THREE.BoxGeometry(0.1, 1.2, 0.1), this._mat('post', new THREE.Color(0xeeeeee)), 20);
    this.posts.castShadow = true;
    g.add(this.posts);
    this.flags = [];
    for (let i = 0; i < 6; i++) {
      const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 6), this._mat('pole', new THREE.Color(0x999999), { metalness: 0.6, roughness: 0.4 }));
      pole.position.y = 3; pole.castShadow = true;
      const flag = new THREE.Mesh(new THREE.PlaneGeometry(1.6, 0.9, 8, 1), this._mat('flag', new THREE.Color(0xff6a13), { side: THREE.DoubleSide }));
      flag.geometry.translate(0.8, 0, 0);
      const pivot = new THREE.Group(); pivot.position.y = 5.5; pivot.add(flag);
      const holder = new THREE.Group(); holder.add(pole, pivot);
      g.add(holder);
      this.flags.push({ holder, pivot, flag, base: flag.geometry.attributes.position.array.slice() });
    }
    const trunk = new THREE.CylinderGeometry(0.25, 0.35, 3), crown = new THREE.ConeGeometry(2.2, 6, 7);
    trunk.translate(0, 1.5, 0); crown.translate(0, 5.5, 0);
    this.trunks = new THREE.InstancedMesh(trunk, this._mat('trunk', new THREE.Color(0x5a4630)), 60);
    this.crowns = new THREE.InstancedMesh(crown, this._mat('crown', new THREE.Color(0x2f5a2a)), 60);
    this.trunks.castShadow = this.crowns.castShadow = true;
    g.add(this.trunks, this.crowns);
    this.rails = new THREE.Group();
    for (const y of [yR - 0.2, yL + 0.2]) {
      const r = new THREE.Mesh(new THREE.BoxGeometry(900, 0.35, 0.12), this._mat('rail', new THREE.Color(0xb8bcc0), { metalness: 0.7, roughness: 0.35 }));
      r.position.set(0, 0.75, -y); r.castShadow = true; this.rails.add(r);
    }
    g.add(this.rails);
  }

  _streaks() {
    const pos = new Float32Array(N_STREAKS * 6);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    this.streakMat = new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.55 });
    this.streakLines = new THREE.LineSegments(geo, this.streakMat);
    this.streakLines.frustumCulled = false;
    this.scene.add(this.streakLines);
    this.streakP = [];
  }

  _overlay() {
    const g = this.overlay = new THREE.Group();
    this.scene.add(g);
    const arrow = (c) => { const a = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, c, 0.9, 0.55); g.add(a); return a; };
    // sized for the largest rig (triples: 6 units, 8 axles, 5 couplings); extras stay hidden
    this.aeroArrows = Array.from({ length: MAX_UNITS }, () => arrow(0xff6a13));
    this.tireArrows = Array.from({ length: MAX_AXLES }, () => arrow(0x2f9e5b));
    this.driveArrows = [1, 2].map(() => arrow(0x3d8bfd));
    this.hitchArrows = Array.from({ length: MAX_UNITS - 1 }, () => arrow(0xa25cf6));
    this.gripBg = []; this.gripArc = [];
    for (let i = 0; i < MAX_AXLES; i++) {
      const bg = new THREE.Mesh(new THREE.RingGeometry(1.75, 1.95, 48), new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.25, depthWrite: false }));
      const arc = new THREE.Mesh(new THREE.RingGeometry(1.7, 2.0, 48, 1, 0, Math.PI * 2), new THREE.MeshBasicMaterial({ color: 0x2f9e5b, depthWrite: false }));
      bg.rotation.x = arc.rotation.x = -Math.PI / 2;
      g.add(bg, arc); this.gripBg.push(bg); this.gripArc.push(arc);
    }
  }

  // Build the rig meshes for this vehicle. Called on every restart.
  reset(sim, pal, inputs) {
    if (this.rig) { this.scene.remove(...this.rig.b.map((x) => x.root)); this.rig.dispose.forEach((d) => d.dispose()); }
    this.inputs = inputs;
    this.streakP = [];
    this.ox = null;
    this._theme(pal, inputs);
    const veh = sim.veh, T = veh.tractor, disp = [];
    const box = (parent, x0, x1, y0, y1, w, mat, z = 0) => {
      const geo = new THREE.BoxGeometry(x1 - x0, y1 - y0, w); disp.push(geo);
      const m = new THREE.Mesh(geo, mat);
      m.position.set((x0 + x1) / 2, (y0 + y1) / 2, z); m.castShadow = m.receiveShadow = true;
      parent.add(m); return m;
    };
    const body = (hr) => {
      const root = new THREE.Group(), tip = new THREE.Group(), off = new THREE.Group();
      const roll = new THREE.Group(), sprung = new THREE.Group(), uns = new THREE.Group();
      roll.position.y = hr; sprung.position.y = -hr;
      root.add(tip); tip.add(off); off.add(uns, roll); roll.add(sprung);
      this.scene.add(root);
      return { root, tip, off, roll, sprung, uns };
    };
    const bs = veh.units.map((u, i) => body(sim.pre.hr[i]));
    const b1 = bs[0];
    // pull the camera back for long combinations
    const ol = sim.outlines();
    const rigLen = Math.max(...ol.flat().map((p) => p.x)) - Math.min(...ol.flat().map((p) => p.x));
    this.distScale = Math.max(1, rigLen / 24);
    const M = this.mats;
    const cab = this._mat('cab', col(pal.cab), { roughness: 0.45, metalness: 0.3 });
    const glass = this._mat('glass', new THREE.Color(0x10161d), { roughness: 0.15, metalness: 0.5 });
    const dark = this._mat('dark', new THREE.Color(0x26282b), { roughness: 0.7 });
    const chrome = this._mat('chrome', new THREE.Color(0xd8dadc), { roughness: 0.2, metalness: 0.9 });
    const white = this._mat('trailer', col(pal.trailer), { roughness: 0.55 });
    const red = this._mat('tail', new THREE.Color(0xd7262b), { emissive: new THREE.Color(0x550000) });
    void M;

    // ---- tractor (local x forward from CG)
    const fx = T.steer + 1.0, back = fx - T.length, s1 = b1.sprung;
    box(s1, fx - 1.7, fx, 0.85, 2.05, 2.15, cab);                 // hood
    box(s1, fx - 0.08, fx + 0.12, 0.45, 0.85, 2.45, chrome);       // bumper
    box(s1, fx - 0.06, fx + 0.02, 1.05, 1.85, 1.3, chrome);        // grille
    box(s1, fx - 3.7, fx - 1.7, 0.95, 3.25, T.width - 0.05, cab);  // cab
    box(s1, fx - 1.92, fx - 1.68, 2.15, 3.05, T.width - 0.2, glass); // windshield
    box(s1, fx - 3.2, fx - 2.0, 2.2, 2.95, T.width + 0.01, glass); // side windows
    box(s1, fx - 3.7, fx - 2.3, 3.25, 3.85, T.width - 0.15, cab);  // roof fairing
    if (T.sleeper) box(s1, fx - 5.2, fx - 3.7, 0.95, 3.85, T.width - 0.05, cab);  // sleeper
    box(s1, back - 0.2, fx - 1.7, 0.75, 1.05, 0.95, dark);         // frame rails
    if (T.sleeper) box(s1, fx - 4.9, fx - 3.6, 0.45, 1.0, T.width + 0.1, chrome); // fuel tanks
    else box(s1, fx - 3.5, fx - 2.5, 0.45, 1.0, T.width + 0.1, chrome);
    const fw = new THREE.Mesh(new THREE.CylinderGeometry(0.75, 0.75, 0.12, 24), dark); disp.push(fw.geometry);
    fw.position.set(-T.hitch, veh.fifthWheel.height - 0.06, 0); s1.add(fw);

    // ---- trailers (local x forward from CG) and dollies
    veh.units.forEach((R, bi) => {
    if (R.kind === 'dolly') {
      const sd = bs[bi].sprung;
      box(sd, -0.6, 0.6, 0.75, 0.95, 1.9, dark);                                         // frame
      box(sd, 0.4, R.frontX, 0.62, 0.74, 0.12, dark).rotation.z = 0;                    // drawbar
      const dfw = new THREE.Mesh(new THREE.CylinderGeometry(0.7, 0.7, 0.1, 24), dark); disp.push(dfw.geometry);
      dfw.position.set(R.fwX, R.fwHeight - 0.05, 0); sd.add(dfw);
      return;
    }
    if (R.kind !== 'trailer') return;
    const F = R.hitch + R.kingpinFromFront, B = F - R.length, s2 = bs[bi].sprung;
    if (R.type === 'tanker') {
      const rad = (R.topH - R.floorH) / 2;
      const tank = new THREE.Mesh(new THREE.CapsuleGeometry(rad, R.length - 2 * rad, 8, 24), this._mat('tank', new THREE.Color(0xd5d8db), { roughness: 0.25, metalness: 0.85 }));
      disp.push(tank.geometry);
      tank.rotation.z = Math.PI / 2; tank.position.set((F + B) / 2, R.floorH + rad, 0); tank.castShadow = true; s2.add(tank);
      box(s2, B + 0.5, F - 0.5, R.floorH - 0.25, R.floorH + 0.1, 1.0, dark);
    } else if (R.type === 'flatbed') {
      box(s2, B, F, R.floorH - 0.25, R.floorH, R.width, this._mat('deck', new THREE.Color(0x6b5a45)));
      if (R.cargo > 0 && R.cargoHeight > 0.05) {
        const xc = F - R.cargoPos;
        box(s2, xc - R.cargoLen / 2, xc + R.cargoLen / 2, R.floorH, R.floorH + R.cargoHeight, R.width - 0.15, this._mat('cargo', new THREE.Color(0x8c6d46)));
      }
    } else {
      box(s2, B, F, R.floorH, R.topH, R.width, white);
      box(s2, B - 0.02, B + 0.01, R.floorH + 0.1, R.topH - 0.1, 0.04, dark);        // door seam
      if (R.type === 'reefer') box(s2, F, F + 0.45, R.topH - 1.5, R.topH - 0.2, 1.9, this._mat('reefer', new THREE.Color(0x9aa1a8)));
      box(s2, B + 1, F - 0.5, R.floorH - 0.3, R.floorH, 1.0, dark);                  // crossmembers
    }
    box(s2, B - 0.03, B + 0.02, R.floorH - 0.15, R.floorH + 0.1, R.width - 0.2, red);    // tail lights bar
    box(s2, F - 4.2, F - 3.9, 0.25, R.floorH, R.width - 0.6, dark);                      // landing gear
    if (bi < veh.units.length - 1) box(s2, R.rearHitchX - 0.1, B, 0.82, 0.98, 0.3, dark);  // pintle hook
    if (R.skirts) box(s2, Math.max(...R.axleXs) + 0.85, F - 4.4, R.floorH - 0.75, R.floorH - 0.02, R.width - 0.04,
      this._mat('skirt', new THREE.Color(0x4a4f55)));                                   // side skirts
    });

    // ---- wheels: per axle, left/right groups so upwind wheels can lift
    const tireGeo = new THREE.CylinderGeometry(WHEEL_R, WHEEL_R, WHEEL_W, 20); disp.push(tireGeo);
    tireGeo.rotateX(Math.PI / 2);
    const tireMat = this._mat('tire', col(pal.tire), { roughness: 0.9 });
    const hubMat = this._mat('hub', new THREE.Color(0xb0b4b8), { metalness: 0.8, roughness: 0.3 });
    const hubGeo = new THREE.CylinderGeometry(0.28, 0.28, WHEEL_W + 0.02, 12); disp.push(hubGeo); hubGeo.rotateX(Math.PI / 2);
    const axles = veh.axles.map((a, i) => {
      const parent = bs[a.body].uns;
      const ax = new THREE.Group(); ax.position.set(a.x, 0, 0); parent.add(ax);
      const sides = [1, -1].map((sy) => {
        const sg = new THREE.Group(); ax.add(sg);
        const steerG = new THREE.Group(); steerG.position.z = -sy * a.track / 2; sg.add(steerG);
        const offs = a.tires / 2 === 2 ? [-0.16, 0.16] : [0];
        for (const o of offs) {
          const t = new THREE.Mesh(tireGeo, tireMat); t.position.set(0, WHEEL_R, -sy * o); t.castShadow = true; steerG.add(t);
          const h = new THREE.Mesh(hubGeo, hubMat); h.position.copy(t.position); steerG.add(h);
        }
        return { sg, steerG };
      });
      const axleBar = box(ax, -0.08, 0.08, WHEEL_R - 0.08, WHEEL_R + 0.08, a.track - 0.3, dark);
      void axleBar; void i;
      return { sides, group: ax };
    });
    this.rig = { b: bs, axles, dispose: disp };
  }

  _theme(pal, inputs) {
    const surf = inputs.road;
    const snowy = ['packedSnow', 'looseSnow', 'slush'].includes(surf);
    const icy = ['blackIce', 'wetIce'].includes(surf);
    const wet = ['wet', 'standingWater', 'slush', 'wetIce'].includes(surf);
    const asphalt = col(pal.asphalt);
    if (snowy) asphalt.lerp(new THREE.Color(0xe8edf2), surf === 'slush' ? 0.45 : 0.75);
    if (icy) asphalt.lerp(new THREE.Color(0x8fb3c9), 0.25);
    this._mat('asphalt', asphalt, { roughness: wet || icy ? 0.18 : 0.92, metalness: wet || icy ? 0.25 : 0 });
    this._mat('shoulder', snowy ? new THREE.Color(0xf2f5f8) : col(pal.shoulder));
    const grass = snowy || ['blackIce', 'wetIce'].includes(surf) && inputs.tempF < 32 ? new THREE.Color(0xeef2f5)
      : inputs.exposure === 'bridge' ? new THREE.Color(0x2a5675) : col(pal.grass);
    this._mat('grass', grass, { roughness: inputs.exposure === 'bridge' ? 0.3 : 1 });
    this.ground.position.y = inputs.exposure === 'bridge' ? -15 : -0.25;
    this._mat('line', col(pal.line)); this._mat('yellow', col(pal.yellow));
    const sky = col(pal.sky);
    this.scene.background = sky;
    this.scene.fog = new THREE.Fog(sky, 140, 420);
    this.rails.visible = inputs.exposure === 'bridge';
    this.treeCount = inputs.exposure === 'trees' ? 60 : inputs.exposure === 'bridge' ? 0 : 12;
  }

  draw(sim, pal, tip, dtReal, inputs) {
    if (!this.rig) return;
    const veh = sim.veh, aux = sim.aux;
    const poses = veh.units.map((_, b) => { const p = sim.pose(b); return [p.x, p.y, p.psi, p.phi]; });
    const lastP = poses[poses.length - 1];
    const tgtX = (poses[0][0] + lastP[0]) / 2, tgtY = (poses[0][1] + lastP[1]) / 2;
    if (this.ox == null) { this.ox = tgtX; this.camY = tgtY; }
    this.ox = tgtX;
    this.camY += (tgtY - this.camY) * Math.min(1, dtReal * 3);
    const P = (x, y, z = 0) => new THREE.Vector3(x - this.ox, z, -y);

    // ---- road scenery positioned relative to the moving origin
    const m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), one = new THREE.Vector3(1, 1, 1);
    const flat = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);
    const nd = this.dashes.count, per = this.dashPeriod;
    const d0 = Math.floor((this.ox - 450) / per) * per;
    for (let i = 0; i < nd; i++) {
      m4.compose(P(d0 + i * per, LANE_HALF, 0.02), flat, one); this.dashes.setMatrixAt(i, m4);
    }
    this.dashes.instanceMatrix.needsUpdate = true;
    const pp = 50, p0 = Math.floor((this.ox - 200) / pp) * pp;
    for (let i = 0; i < this.posts.count; i++) {
      m4.compose(P(p0 + i * pp, -LANE_HALF - SHOULDER - 0.4, 0.6), q, one); this.posts.setMatrixAt(i, m4);
    }
    this.posts.instanceMatrix.needsUpdate = true;
    const hash = (n) => { const x = Math.sin(n * 127.1) * 43758.5453; return x - Math.floor(x); };
    const tp = 23, t0 = Math.floor((this.ox - 250) / tp);
    let k = 0;
    for (let i = 0; i < 60; i++) {
      const n = t0 + i, side = hash(n) > 0.5 ? 1 : -1;
      const visible = hash(n * 3.1) < this.treeCount / 60;
      const y = side > 0 ? LANE_HALF + LANE_W + 6 + hash(n * 7.7) * 40 : -LANE_HALF - SHOULDER - 6 - hash(n * 5.3) * 40;
      const sc = visible ? 0.7 + hash(n * 9.1) * 0.6 : 0;
      m4.compose(P(n * tp, y), q, new THREE.Vector3(sc, sc, sc));
      this.trunks.setMatrixAt(k, m4); this.crowns.setMatrixAt(k, m4); k++;
    }
    this.trunks.instanceMatrix.needsUpdate = this.crowns.instanceMatrix.needsUpdate = true;

    // flags show the wind direction and strength
    const ws = sim.windNow, wv = windVector(ws.speed, ws.dirDeg);
    const wAng = Math.atan2(wv.y, wv.x), wSpd = ws.speed;
    const fp = 70, f0 = Math.floor((this.ox - 140) / fp) * fp, tNow = sim.t;
    this.flags.forEach((f, i) => {
      f.holder.position.copy(P(f0 + i * fp, -LANE_HALF - SHOULDER - 3));
      f.pivot.rotation.y = wAng;
      const pos = f.flag.geometry.attributes.position, droop = Math.max(0, 1 - wSpd / 8);
      for (let j = 0; j < pos.count; j++) {
        const bx = f.base[j * 3], by = f.base[j * 3 + 1];
        const wave = Math.sin(bx * 3 - tNow * (4 + wSpd * 0.6) + i) * 0.12 * (bx / 1.6) * Math.min(1, wSpd / 6);
        pos.setXYZ(j, bx * (1 - droop * 0.6), by - droop * bx * 0.8, wave);
      }
      pos.needsUpdate = true;
    });

    // ---- wind streaks drift with the wind at about 2–6 m height
    const hfT = sim.hf.trailer;
    const wx = wv.x * hfT, wy = wv.y * hfT;
    const arr = this.streakLines.geometry.attributes.position.array;
    const dt = Math.min(0.05, dtReal);
    const spawn = (p) => {
      p.x = this.ox + (Math.random() - 0.5) * 120; p.y = this.camY + (Math.random() - 0.5) * 44; p.z = 0.4 + Math.random() * 6;
      p.age = Math.random() * 2;
    };
    while (this.streakP.length < N_STREAKS) { const p = {}; spawn(p); this.streakP.push(p); }
    const len = Math.min(6, 0.12 * wSpd + 0.3);
    const vmag = Math.hypot(wx, wy) || 1;
    this.streakLines.visible = wSpd > 1.5;
    this.streakMat.opacity = Math.min(0.45, 0.1 + wSpd / 60);
    this.streakP.forEach((p, i) => {
      p.x += wx * dt; p.y += wy * dt; p.age += dt;
      if (Math.abs(p.x - this.ox) > 62 || Math.abs(p.y - this.camY) > 24 || p.age > 6) spawn(p);
      const a = P(p.x, p.y, p.z), b = P(p.x - wx / vmag * len, p.y - wy / vmag * len, p.z);
      arr.set([a.x, a.y, a.z, b.x, b.y, b.z], i * 6);
    });
    this.streakLines.geometry.attributes.position.needsUpdate = true;

    // ---- rig pose
    this.rig.b.forEach((b, i) => {
      const [x, y, psi, phi] = poses[i];
      b.root.position.copy(P(x, y));
      b.root.rotation.y = psi;
      const own = sim.pre.axesOf[sim.pre.rollOf[i]];
      const ltrSign = own.reduce((acc, j) => acc + aux.ltr[j], 0) >= 0 ? 1 : -1;   // + : load moved left (+y)
      const half = Math.max(...own.map((j) => veh.axles[j].track)) / 2 + 0.3;
      const zp = -ltrSign * half;
      b.tip.position.z = zp; b.off.position.z = -zp;
      b.tip.rotation.x = -ltrSign * tip;
      b.roll.rotation.x = -phi * this.leanX;
    });
    // Each axle rolls by its own angle θ (from the model). With the light-side tires off the
    // road it pivots about the loaded tires, so its centre rises.
    veh.axles.forEach((a, i) => {
      const ax = this.rig.axles[i], th = aux.theta[i] * this.leanX;
      const thLift = aux.Fz[i] * a.track / (2 * a.tireRoll);
      ax.group.rotation.x = -th;
      ax.group.position.y = aux.lifted[i] ? (a.track / 2) * Math.max(0, Math.abs(aux.theta[i]) - thLift) * this.leanX : 0;
      if (a.kind === 'steer') ax.sides.forEach((sd) => { sd.steerG.rotation.y = sim.delta; });
    });

    // ---- force overlay
    this.overlay.visible = this.forces;
    if (this.forces) {
      const setArrow = (arrow, origin, dir2, mag) => {
        const L = Math.min(ARROW_MAX, Math.abs(mag) / FORCE_SCALE);
        arrow.visible = L > 0.15;
        if (!arrow.visible) return;
        const sg = Math.sign(mag);
        arrow.position.copy(origin);
        arrow.setDirection(new THREE.Vector3(dir2.x * sg, 0, -dir2.y * sg).normalize());
        arrow.setLength(L, Math.min(1.2, 0.25 + L * 0.3), Math.min(0.7, 0.15 + L * 0.18));
      };
      const world = (b, lx, ly = 0) => {
        const [x, y, psi] = poses[b], c = Math.cos(psi), sn = Math.sin(psi);
        return { x: x + c * lx - sn * ly, y: y + sn * lx + c * ly, c, s: sn };
      };
      this.aeroArrows.forEach((arw, b) => {
        const u = veh.units[b];
        if (!u || !u.cpHeight) { arw.visible = false; return; }
        const w = world(b, aux.xcp[b]);
        setArrow(arw, P(w.x, w.y, u.cpHeight), { x: -w.s, y: w.c }, aux.sideForce[b]);
        arw.setColor(col(pal.accent));
      });
      this.tireArrows.forEach((arw, i) => { if (i >= veh.axles.length) arw.visible = false; });
      this.gripArc.forEach((r, i) => { r.visible = this.gripBg[i].visible = i < veh.axles.length; });
      veh.axles.forEach((a, i) => {
        const w = world(a.body, a.x), ang = poses[a.body][2] + (a.kind === 'steer' ? sim.delta : 0);
        const use = aux.use[i], c = col(use >= 0.95 ? pal.danger : use >= 0.7 ? pal.caution : pal.safe);
        setArrow(this.tireArrows[i], P(w.x, w.y, 0.12), { x: -Math.sin(ang), y: Math.cos(ang) }, aux.Fy[i]);
        this.tireArrows[i].setColor(c);
        const ring = this.gripArc[i], bg = this.gripBg[i];
        ring.position.copy(P(w.x, w.y, 0.05)); bg.position.copy(ring.position);
        ring.material.color.copy(c);
        ring.geometry.dispose();
        ring.geometry = new THREE.RingGeometry(1.7, 2.0, 48, 1, Math.PI / 2, Math.max(0.001, Math.min(1, use)) * Math.PI * 2);
        ring.rotation.z = ang;
      });
      [1, 2].forEach((ai, k2) => {
        const a = veh.axles[ai], w = world(0, a.x);
        setArrow(this.driveArrows[k2], P(w.x, w.y, WHEEL_R), { x: w.c, y: w.s }, aux.FxTire?.[ai] ?? 0);
      });
      // force each coupling passes forward to the unit ahead
      this.hitchArrows.forEach((arw, j) => {
        const c = veh.couplings[j];
        if (!c) { arw.visible = false; return; }
        const h = world(c.lead, c.xLead);
        const hf = aux.couplingForce[j], hm = Math.hypot(hf.x, hf.y);
        setArrow(arw, P(h.x, h.y, c.height + 0.3), { x: hf.x / (hm || 1), y: hf.y / (hm || 1) }, hm);
      });
    }

    // ---- camera: orbit around the rig, following along the road
    const v = this.view;
    this.target.copy(P(tgtX, this.camY, 1.6));
    const cp = new THREE.Vector3(Math.cos(v.el) * Math.cos(v.az), Math.sin(v.el), Math.cos(v.el) * Math.sin(v.az)).multiplyScalar(v.dist * (this.distScale ?? 1));
    this.camera.position.copy(this.target).add(cp);
    this.camera.lookAt(this.target);
    this.sun.target.position.copy(this.target);
    this.sun.position.copy(this.target).add(new THREE.Vector3(-25, 60, 35));
    this.renderer.render(this.scene, this.camera);
  }
}
