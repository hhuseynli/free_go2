// Neo and everything around him as one 3D scene. Neo is the official Go2 model, moved by his real joint angles.
// Data: /api/scene.json (scene.py). Map metres: x, y, up -> here: x, up, -y.
import * as T from "three";
const FR = 0, FL = 3, RR = 6, RL = 9, EL = new T.Color("#02FF02"), WA = new T.Color("#2AFFFF"), UP = new T.Vector3(0, 1, 0);
const POSE = {        // hip, thigh, calf
  stand: () => [0, .72, -1.42, 0, .72, -1.42, 0, .72, -1.42, 0, .72, -1.42],
  lie: () => [-.05, 1.28, -2.7, .05, 1.28, -2.7, -.32, 1.3, -2.7, .32, 1.3, -2.7],
  sit: () => [0, .52, -1.1, 0, .52, -1.1, -.1, 2.02, -2.62, .1, 2.02, -2.62],
  hello: t => [-.1, -.75 + .16 * Math.sin(7 * t), -1.05 + .35 * Math.sin(7 * t), 0, .52, -1.1, -.1, 2.02, -2.62, .1, 2.02, -2.62],
  trot: (t, v, turn) => { const q = [], w = 2 * Math.PI * 2.1 * t, A = Math.min(.34, .1 + .45 * v) * Math.sign(1), H = .3 + .25 * Math.min(1, v + turn);
    for (const [k, side] of [[0, -1], [Math.PI, 1], [Math.PI, -1], [0, 1]]) { const s = Math.sin(w + k), c = Math.cos(w + k); q.push(side * .02, .74 + (v > .04 ? A : .05) * -s, -1.44 - H * Math.max(0, -c)); } return q; }
};
const std = (color, rough = .6, metal = 0, more) => new T.MeshStandardMaterial({ color, roughness: rough, metalness: metal, ...more });

function env(renderer) {                                  // soft boxes to reflect: makes plastic and metal look like it
  const s = new T.Scene(), p = new T.PMREMGenerator(renderer), box = (x, y, z, w, h, d, c, k) => { const m = new T.Mesh(new T.BoxGeometry(w, h, d), new T.MeshBasicMaterial({ color: new T.Color(c).multiplyScalar(k) })); m.position.set(x, y, z); s.add(m); };
  s.background = new T.Color("#15171a"); box(0, 6, 2, 5, .1, 4, "#ffffff", 7); box(6, 3, 5, .1, 3, 3, "#ffffff", 4); box(-6, 2.5, 3, .1, 3, 4, "#eaf2ff", 3); box(-5, 3, -5, 3, 4, .1, "#02ff60", 1.6); box(5, 3, -5, 3, 4, .1, "#2affff", 1.8);
  const t = p.fromScene(s, .03).texture; p.dispose(); return t;
}

class Neo {
  constructor(parts) {
    const M = { black: std("#0d0e10", .45, .2), white: std("#d8dbde", .5, .05), gray: std("#959da6", .5, .1), metal: std("#c9ced2", .36, .4) }, G = {};
    for (const p of parts) { const g = new T.BufferGeometry(); g.setAttribute("position", new T.BufferAttribute(p.pos, 3)); g.setAttribute("normal", new T.BufferAttribute(p.nor, 4, true)); g.setIndex(new T.BufferAttribute(p.idx, 1)); G[p.n] = [g, M[p.m]]; }
    const mesh = n => { const m = new T.Mesh(...G[n]); m.castShadow = true; m.receiveShadow = true; return m; }, add = (o, ...n) => n.forEach(k => o.add(mesh(k)));
    this.root = new T.Group(); this.tilt = new T.Group(); this.base = new T.Group(); this.root.add(this.tilt); this.tilt.add(this.base); this.base.rotation.x = -Math.PI / 2; add(this.base, "base_0", "base_1", "base_2", "base_3", "base_4");
    this.lamp = new T.Mesh(new T.CircleGeometry(.0085, 20), new T.MeshBasicMaterial({ color: "#eaffd0" })); this.lamp.position.set(.3275, 0, .026); this.lamp.rotation.set(Math.PI / 2, Math.PI / 2, 0); this.base.add(this.lamp);
    this.legs = [[.1934, -.0465, 1], [.1934, .0465, 1], [-.1934, -.0465, -1], [-.1934, .0465, -1]].map(([x, y, f]) => {
      const hip = new T.Group(), th = new T.Group(), ca = new T.Group(), s = Math.sign(y), look = new T.Group(), mir = s < 0 ? "_mirror" : "";
      hip.position.set(x, y, 0); add(look, "hip_0", "hip_1"); if (f > 0 && s < 0) look.rotation.x = Math.PI; if (f < 0 && s > 0) look.rotation.y = Math.PI; if (f < 0 && s < 0) look.rotation.z = Math.PI;
      th.position.set(0, s * .0955, 0); add(th, "thigh" + mir + "_0", "thigh" + mir + "_1"); ca.position.set(0, 0, -.213); add(ca, "calf" + mir + "_0", "calf" + mir + "_1"); const foot = mesh("foot"); foot.position.z = -.213; ca.add(foot);
      hip.add(look, th); th.add(ca); this.base.add(hip); return { hip, th, ca, x, y, s };
    });
    this.q = POSE.stand(); this.h = .3; this.p = 0; this.apply();
  }
  static async load() {
    const b = await (await fetch("/go2.bin")).arrayBuffer(), n = new DataView(b).getUint32(0, true), head = JSON.parse(new TextDecoder().decode(new Uint8Array(b, 4, n))); let o = 4 + n;
    return new Neo(head.map(h => { const u = new Uint16Array(b, o, h.v * 4), pos = new Float32Array(h.v * 3); for (let i = 0; i < h.v; i++) for (let k = 0; k < 3; k++) pos[3 * i + k] = u[4 * i + k] * h.s + h.o[k];
      o += h.v * 8; const nor = new Int8Array(b, o, h.v * 4); o += h.v * 4; const idx = new Uint16Array(b, o, h.f * 3); o += h.f * 6; o += -(h.v * 12 + h.f * 6) & 3; return { n: h.n, m: h.m, pos, nor, idx }; }));
  }
  foot(k) { const [a, b, c] = this.q.slice(3 * k, 3 * k + 3), l = this.legs[k], u = -.213 * Math.cos(b) - .213 * Math.cos(b + c), x = -.213 * Math.sin(b) - .213 * Math.sin(b + c), y = l.s * .0955; return [l.x + x, y * Math.sin(a) + u * Math.cos(a)]; }
  apply() {               // he stands on his feet: height and pitch come from the legs
    this.legs.forEach((l, k) => { l.hip.rotation.x = this.q[3 * k]; l.th.rotation.y = this.q[3 * k + 1]; l.ca.rotation.y = this.q[3 * k + 2]; });
    const F = [0, 1, 2, 3].map(k => this.foot(k)), low = (a, b) => F[a][1] < F[b][1] ? F[a] : F[b], f = low(0, 1), r = low(2, 3), P = Math.max(-.7, Math.min(.7, Math.atan2(r[1] - f[1], f[0] - r[0])));
    // pitch up is positive here; the belly cannot go below the floor
    const z = Math.max(-(f[1] * Math.cos(P) + f[0] * Math.sin(P)) + .022, .082 + Math.abs(Math.sin(P)) * .12); this.h += (z - this.h) * .5; this.p += (P - this.p) * .5; this.tilt.position.y = this.h; this.tilt.rotation.z = this.p;
  }
  to(q, dt, speed = 11) { const g = 1 - Math.exp(-speed * dt); for (let i = 0; i < 12; i++) this.q[i] += (q[i] - this.q[i]) * g; this.apply(); }
}

// ---------------------------------------------------------------- things in the room
const rr = (l, w, r) => { const s = new T.Shape(), x = l / 2, y = w / 2; r = Math.min(r, x * .98, y * .98); s.moveTo(-x + r, -y); s.lineTo(x - r, -y); s.quadraticCurveTo(x, -y, x, -y + r); s.lineTo(x, y - r); s.quadraticCurveTo(x, y, x - r, y); s.lineTo(-x + r, y); s.quadraticCurveTo(-x, y, -x, y - r); s.lineTo(-x, -y + r); s.quadraticCurveTo(-x, -y, -x + r, -y); return s; };
const slab = (l, w, h, r = .05, b = .012) => { b = Math.min(b, h / 3, l / 5, w / 5); const g = new T.ExtrudeGeometry(rr(l - 2 * b, w - 2 * b, r), { depth: h - 2 * b, bevelEnabled: true, bevelThickness: b, bevelSize: b, bevelSegments: 3, curveSegments: 8 }); g.rotateX(-Math.PI / 2); g.translate(0, b, 0); return g; };
const C = { body: std("#8d959c", .75), light: std("#b4babf", .7), dark: std("#5b6167", .75), leaf: std("#4f8f63", .8), screen: std("#101215", .25, .1), glass: std("#c9d1d6", .3, 0, { transparent: true, opacity: .5 }) };
const NAME = { table: "Table", chair: "Chair", sofa: "Sofa", plant: "Plant", screen: "Screen", bag: "Bag", animal: "Animal", fridge: "Fridge", object: "", post: "" };
function build(t) {
  const g = new T.Group(), put = (geo, mat, x, y, z, ry = 0) => { const m = new T.Mesh(geo, mat); m.position.set(x, y, z); m.rotation.y = ry; m.castShadow = m.receiveShadow = true; g.add(m); return m; }, { l, w } = t, cyl = (r, h, r2 = r) => new T.CylinderGeometry(r2, r, h, 20);
  if (t.k === "table") { put(slab(l + .12, w + .12, .035, .09), C.light, 0, .72, 0); for (const i of [-1, 1]) for (const j of [-1, 1]) put(cyl(.02, .72, .026), C.dark, i * (l / 2 - .03), .36, j * (w / 2 - .03)); }
  else if (t.k === "chair") { const a = Math.min(l, .6), b = Math.min(w, .6); put(slab(a, b, .05, .1, .02), C.body, 0, .43, 0); const k = put(slab(b * .92, .42, .045, .1, .018), C.body, -a / 2 + .03, .7, 0); k.rotation.set(0, 0, Math.PI / 2 + .12); k.rotation.order = "YXZ"; k.geometry = slab(.42, b * .92, .045, .1, .018); for (const i of [-1, 1]) for (const j of [-1, 1]) put(cyl(.014, .44, .018), C.dark, i * (a / 2 - .04), .22, j * (b / 2 - .04)); }
  else if (t.k === "sofa") { put(slab(l - .06, w - .06, .4, .1, .05), C.body, 0, .03, 0); put(slab(l, .22, .74, .1, .05), C.light, 0, .04, w / 2 - .11); for (const i of [-1, 1]) put(slab(.18, w, .56, .08, .04), C.light, i * (l / 2 - .09), .04, 0); }
  else if (t.k === "plant") { put(cyl(.13, .3, .17), C.light, 0, .15, 0); for (let i = 0; i < 11; i++) { const a = i * 2.4, r = .06 + .017 * i, m = put(new T.SphereGeometry(.13, 12, 8), C.leaf, r * Math.cos(a), .48 + .06 * i * .9, r * Math.sin(a), a); m.scale.set(1.5, .35, .7); m.rotation.z = .5; } }
  else if (t.k === "screen") { put(new T.BoxGeometry(Math.max(l, .7), .56, .04), C.screen, 0, 1.05, 0); put(cyl(.02, .8), C.dark, 0, .4, 0); put(cyl(.18, .02), C.dark, 0, .01, 0); }
  else if (t.k === "bag") put(slab(l, w, .42, .1, .05), C.dark, 0, 0, 0);
  else if (t.k === "animal") { const m = put(new T.CapsuleGeometry(.1, .3, 6, 14), C.light, 0, .26, 0); m.rotation.z = Math.PI / 2; put(new T.SphereGeometry(.09, 16, 12), C.light, .24, .36, 0); for (const i of [-1, 1]) for (const j of [-1, 1]) put(cyl(.02, .22), C.light, i * .13, .11, j * .05); }
  else if (t.k === "fridge") put(slab(l, w, 1.6, .05, .02), C.light, 0, 0, 0);
  else if (t.k === "post") put(cyl(.03, .75), C.light, 0, .375, 0);
  else put(slab(l, w, Math.min(.72, .34 + .22 * Math.min(l, w)), .06, .025), C.body, 0, 0, 0);
  g.position.set(t.x, 0, -t.y); g.rotation.y = t.a; g.userData = { t, name: NAME[t.k] || "", h: { table: .95, chair: 1.1, plant: 1.35, sofa: 1, screen: 1.5, fridge: 1.8 }[t.k] || .7 }; return g;
}
// A person: a calm human figure (MakeHuman, CC0) with its own small skeleton. All bones are straight in the file,
// so a turn is always meant in the directions of the body: x to the left, y up, z forward.
const V = (x, y, z) => new T.Vector3(x, y, z), Q = () => new T.Quaternion(), X = V(1, 0, 0), Y = V(0, 1, 0), Z = V(0, 0, 1), rad = Math.PI / 180;
const turn = (axis, deg) => Q().setFromAxisAngle(axis, deg * rad), bump = (p, c, w) => { let d = Math.abs(((p - c) % 1 + 1.5) % 1 - .5); return Math.exp(-d * d / (2 * w * w)); };
class Person {
  static async load() {
    const b = await (await fetch("/human.bin")).arrayBuffer(), n = new DataView(b).getUint32(0, true), h = JSON.parse(new TextDecoder().decode(new Uint8Array(b, 4, n))); let o = 4 + n;
    const u = new Uint16Array(b, o, h.v * 4); o += h.v * 8; const nor = new Int8Array(b, o, h.v * 4); o += h.v * 4; const ji = new Uint8Array(b, o, h.v * 4); o += h.v * 4; const jw = new Uint8Array(b, o, h.v * 4); o += h.v * 4;
    const pos = new Float32Array(h.v * 3), col = new Float32Array(h.v * 3), TONE = [[.78, .74, .7], [.035, .036, .04], [.5, .54, .58], [.03, .032, .036]];      // skin, hair, clothes, shoes
    for (let i = 0; i < h.v; i++) for (let k = 0; k < 3; k++) { pos[3 * i + k] = u[4 * i + k] * h.s + h.o[k]; const c = TONE[u[4 * i + 3]]; col[3 * i + k] = c[k] * (u[4 * i + 3] === 2 && pos[3 * i + 1] < .98 ? .26 : 1); }
    const g = new T.BufferGeometry(); g.setAttribute("position", new T.BufferAttribute(pos, 3)); g.setAttribute("normal", new T.BufferAttribute(nor, 4, true)); g.setAttribute("color", new T.BufferAttribute(col, 3)); g.setAttribute("skinIndex", new T.BufferAttribute(ji, 4)); g.setAttribute("skinWeight", new T.BufferAttribute(jw, 4, true)); g.setIndex(new T.BufferAttribute(new Uint16Array(b, o, h.f * 3), 1));
    Person.g = g; Person.b = h.b;
  }
  constructor(key, o) {
    if (o) { this.key = key; this.o = o; this.stand(o); return; }
    const B = this.b = {}, L = [], at = {}; for (const [n, p, x, y, z] of Person.b) { const q = new T.Bone(), a = Person.b[p]; q.position.set(x - (a ? a[2] : 0), y - (a ? a[3] : 0), z - (a ? a[4] : 0)); if (a) L[p].add(q); L.push(q); B[n] = q; at[n] = V(x, y, z); }
    this.mat = new T.MeshStandardMaterial({ vertexColors: true, roughness: .82, metalness: 0, emissive: WA, emissiveIntensity: .012 }); const m = new T.SkinnedMesh(Person.g, this.mat); m.add(L[0]); m.bind(new T.Skeleton(L)); m.castShadow = true; m.receiveShadow = true; m.frustumCulled = false;
    this.stand(m);
    const to = (a, b, d) => Q().setFromUnitVectors(at[b].clone().sub(at[a]).normalize(), d.normalize()); this.rest = {};      // from the pose in the file to standing relaxed
    for (const [s, k] of [["Left", 1], ["Right", -1]]) { const R = this.rest; R[s + "Arm"] = to(s + "Arm", s + "ForeArm", V(.13 * k, -1, -.02)); R[s + "ForeArm"] = to(s + "ForeArm", s + "Hand", V(.03 * k, -1, .2)); R[s + "UpLeg"] = to(s + "UpLeg", s + "Leg", V(-.012 * k, -1, .02)); R[s + "Leg"] = to(s + "Leg", s + "Foot", V(.0, -1, -.05)); }
    this.up1 = to("RightArm", "RightForeArm", V(-.62, .72, .3)); this.up2 = to("RightForeArm", "RightHand", V(-.02, 1, .16)); this.at = at; this.pose(0);
  }
  stand(m) {                                              // on the floor with a ring round the feet
    const g = this.g = new T.Group(); g.add(m); const r = this.ring = new T.Mesh(new T.RingGeometry(.31, .34, 56), new T.MeshBasicMaterial({ color: WA, transparent: true, opacity: .55, depthWrite: false })); r.rotation.x = -Math.PI / 2; r.position.y = .012; g.add(r); g.scale.setScalar(.01); g.userData = { name: "Person", h: 1.86, who: true };
    this.k = 0; this.ph = Math.random(); this.t = Math.random() * 9; this.vx = this.vz = this.w = 0; this.amp = 0; this.up = 0; this.gone = false;
  }
  pose() {
    const B = this.b, k = this.amp, t = this.t, R = this.rest, c = Math.cos(2 * Math.PI * this.ph), s = Math.sin(2 * Math.PI * this.ph), idle = 1 - k, set = (n, q, up) => { B[n].quaternion.copy(up).invert().multiply(q); return q; }, one = Q();
    const hip = turn(Y, -5 * k * c).multiply(turn(Z, 1.6 * k * s + .7 * idle * Math.sin(.5 * t))), chest = turn(Y, 6 * k * c + 1.2 * idle * Math.sin(.31 * t)).multiply(turn(X, 2.5 * k + .5 * idle * Math.sin(1.5 * t))), mid = hip.clone().slerp(chest, .5);
    B.Hips.quaternion.copy(hip); set("Spine", mid, hip); set("Spine1", chest, mid); B.Spine2.quaternion.identity(); const head = turn(Y, 1.5 * k * c + 5 * idle * Math.sin(.23 * t)).multiply(turn(X, .8 * Math.sin(.7 * t))), neck = chest.clone().slerp(head, .5); set("Neck", neck, chest); set("Head", head, neck);
    let low = 9; for (const [side, o] of [["Left", 0], ["Right", .5]]) {
      const p = this.ph + o, C = Math.cos(2 * Math.PI * (p - .08 * Math.sin(2 * Math.PI * p))), th = k * (22 * C + 3), kn = k * (5 + 13 * bump(p, .12, .07) + 50 * bump(p, .73, .115)) + 2, ft = k * (24 * bump(p, .6, .07) - 13 * bump(p, .98, .06));
      const a = turn(X, -th).multiply(R[side + "UpLeg"]), b = turn(X, -th + kn).multiply(R[side + "Leg"]), f = turn(X, ft); set(side + "UpLeg", a, hip); set(side + "Leg", b, a); set(side + "Foot", f, b);
      const A = this.at, y = V(0, 0, 0).copy(A[side + "Leg"]).sub(A[side + "UpLeg"]).applyQuaternion(a).y + V(0, 0, 0).copy(A[side + "Foot"]).sub(A[side + "Leg"]).applyQuaternion(b).y; low = Math.min(low, y + V(0, -.093, -.05).applyQuaternion(f).y, y + V(0, -.093, .14).applyQuaternion(f).y);
      const S = -C, sw = k * 17 * S; let u = turn(X, -sw).multiply(R[side + "Arm"]), v = turn(X, -sw - k * (9 + 9 * Math.max(0, S))).multiply(R[side + "ForeArm"]);
      if (side === "Right" && this.up > .002) { const e = this.up * this.up * (3 - 2 * this.up); u.slerp(this.up1, e); v.slerp(turn(Z, 7 * Math.sin(3.2 * t)).multiply(this.up2), e); }
      u.premultiply(one.clone().slerp(chest, .8)); v.premultiply(one.clone().slerp(chest, .8)); B[side + "Shoulder"].quaternion.identity(); if (side === "Right") B.RightShoulder.quaternion.copy(turn(Z, -14 * this.up)); const sh = chest.clone().multiply(B[side + "Shoulder"].quaternion); set(side + "Arm", u, sh); set(side + "ForeArm", v, u);
    }
    const y = -low + (Person.b[0][3] - this.at.LeftUpLeg.y); this.hy = this.hy === undefined ? y : this.hy + (y - this.hy) * .6; B.Hips.position.y = this.hy;
  }
  glide(p, dt) {
    const g = this.g; this.k += ((this.gone ? 0 : 1) - this.k) * Math.min(1, dt * 5); g.scale.setScalar(Math.max(.01, this.k)); this.t += dt;
    if (p) {                                              // like a weight on a spring without bounce: no jumps, whatever arrives
      const o = 3.6, ax = o * o * (p.x - g.position.x) - 2 * o * this.vx, az = o * o * (-p.y - g.position.z) - 2 * o * this.vz; this.vx += ax * dt; this.vz += az * dt; g.position.x += this.vx * dt; g.position.z += this.vz * dt;
      let d = p.a + Math.PI / 2 - g.rotation.y; d = Math.atan2(Math.sin(d), Math.cos(d)); const c = 4; this.w += (c * c * d - 2 * c * this.w) * dt; this.w = Math.max(-3, Math.min(3, this.w)); g.rotation.y += this.w * dt; this.hand = p.hand;
    }
    const v = Math.hypot(this.vx, this.vz), k = Math.max(0, Math.min(1, (v - .12) / .55)); this.amp += (k - this.amp) * Math.min(1, dt * 4); this.ph += v * dt / (.75 + .6 * Math.min(1, v)); this.up += ((this.hand ? 1 : 0) - this.up) * Math.min(1, dt * 3.5);
    const on = this.up > .5; this.ring.material.color = on ? EL : WA; this.ring.material.opacity = .5 + .45 * this.up;
  }
  step(p, dt) { this.glide(p, dt); this.pose(); this.mat.emissiveIntensity = .012 + .1 * this.up; }
  drop() { this.mat.dispose(); this.ring.geometry.dispose(); this.ring.material.dispose(); }
}
// The own figure of somebody he knows (figure.js). Loaded when it is needed, one copy, let go a minute after it was last seen.
const own = new Map();                                     // key -> { o: the figure, bad, t: last used }
function ownFigure(key) {                                  // -> the figure, false: there is none that works, undefined: on its way
  if (!key) return false; let f = own.get(key); if (f) { if (f.bad && performance.now() - f.t > 60000) own.delete(key); else if (!f.bad) f.t = performance.now(); return f.bad ? false : f.o; }
  own.set(key, f = { t: performance.now() });
  Promise.all([import("/figure.js"), fetch("/api/figure?of=" + key, { cache: "no-store" }).then(r => { if (!r.ok) throw new Error(r.status); return r.arrayBuffer(); })]).then(([m, b]) => { f.o = m.figure(b); }).catch(() => { f.bad = true; }).finally(() => { f.t = performance.now(); });
}
function badFigure(key) { const f = own.get(key); if (f && f.o) try { f.o.userData.drop(); } catch (_) { } own.set(key, { bad: true, t: performance.now() }); }
function tidyFigures(used) { for (const [key, f] of own) if (f.o && !used.has(key) && performance.now() - f.t > 60000) { f.o.userData.drop(); own.delete(key); } }
const shades = (o, all) => o.traverse(q => { if (q.isMesh) q.castShadow = all || !!q.isSkinnedMesh; });      // on the map hair and buttons cast no shadow of their own: half the work
class Friend extends Person {                              // moves like everybody else, looks like himself
  constructor(key, o) { super(key, o); }
  step(p, dt) { this.glide(p, dt); const o = this.o, u = o.userData; if (o.parent !== this.g) { this.g.add(o); shades(o, false); o.position.set(0, 0, 0); o.rotation.set(0, 0, 0); } u.hold = this.up > .002 ? this.up * this.up * (3 - 2 * this.up) : undefined; u.walk(this.amp, this.ph); u.step(dt); }
  drop() { this.g.remove(this.o); this.ring.geometry.dispose(); this.ring.material.dispose(); }
}
// A humanoid robot: hard shells, a dark visor, joints. Not a person, and that must be clear at a glance.
class Bot {
  constructor() {
    const g = this.g = new T.Group(), shell = std("#c9ced2", .38, .35), dark = std("#17191c", .35, .3), put = (geo, mat, x, y, z) => { const m = new T.Mesh(geo, mat); m.position.set(x, y, z); m.castShadow = m.receiveShadow = true; g.add(m); return m; }, rod = (r, h) => new T.CapsuleGeometry(r, h, 6, 16), ball = r => new T.SphereGeometry(r, 20, 14);
    put(slab(.3, .19, .36, .07, .03), shell, 0, .8, 0); put(slab(.2, .15, .12, .05, .02), dark, 0, .69, 0); put(rod(.035, .05), dark, 0, 1.18, 0);
    const head = put(ball(.095), shell, 0, 1.3, 0); head.scale.set(.86, 1.15, 1); const face = put(ball(.088), dark, 0, 1.3, .022); face.scale.set(.86, 1.02, 1);
    for (const k of [-1, 1]) { put(ball(.06), dark, k * .185, 1.09, 0); put(rod(.042, .17), shell, k * .2, .95, 0); put(ball(.042), dark, k * .2, .82, 0); put(rod(.034, .15), shell, k * .2, .71, .03); put(ball(.036), dark, k * .2, .59, .05);
      put(rod(.062, .2), shell, k * .085, .56, 0); put(ball(.056), dark, k * .085, .39, 0); put(rod(.045, .2), shell, k * .085, .23, 0); put(slab(.085, .2, .055, .035, .012), dark, k * .085, 0, .03); }
    const r = new T.Mesh(new T.RingGeometry(.31, .34, 56), new T.MeshBasicMaterial({ color: "#8d959c", transparent: true, opacity: .55, depthWrite: false })); r.rotation.x = -Math.PI / 2; r.position.y = .012; g.add(r);
    g.scale.setScalar(.01); g.userData = { name: "Robot", h: 1.45 }; this.k = 0; this.gone = false; this.bot = true;
  }
  step(p, dt) {
    const g = this.g, e = 1 - Math.exp(-4 * dt); this.k += ((this.gone ? 0 : 1) - this.k) * Math.min(1, dt * 5); g.scale.setScalar(Math.max(.01, this.k)); if (!p) return;
    g.position.x += (p.x - g.position.x) * e; g.position.z += (-p.y - g.position.z) * e; const d = p.a + Math.PI / 2 - g.rotation.y; g.rotation.y += Math.atan2(Math.sin(d), Math.cos(d)) * e;
  }
}
const ribbon = (P, w, y, col) => {                         // a flat band on the floor
  const n = P.length, pos = [], c = [], ix = []; for (let i = 0; i < n; i++) { const a = P[Math.max(0, i - 1)], b = P[Math.min(n - 1, i + 1)], L = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1, nx = -(b[1] - a[1]) / L * w / 2, ny = (b[0] - a[0]) / L * w / 2, k = col(i / Math.max(1, n - 1));
    pos.push(P[i][0] + nx, y, -(P[i][1] + ny), P[i][0] - nx, y, -(P[i][1] - ny)); c.push(...k, ...k); if (i) { const o = 2 * i; ix.push(o - 2, o - 1, o, o, o - 1, o + 1); } }
  const g = new T.BufferGeometry(); g.setAttribute("position", new T.Float32BufferAttribute(pos, 3)); g.setAttribute("color", new T.Float32BufferAttribute(c, 4)); g.setIndex(ix); return g;
};
const soft = P => { const o = [P[0]]; for (let i = 0; i + 1 < P.length; i++) { const [a, b] = [P[i], P[i + 1]]; o.push([.75 * a[0] + .25 * b[0], .75 * a[1] + .25 * b[1]], [.25 * a[0] + .75 * b[0], .25 * a[1] + .75 * b[1]]); } o.push(P[P.length - 1]); return o; };
function wallGeo(L, h, col) { const pos = [], c = [], ix = []; for (let i = 0; i + 1 < L.length; i++) { const [a, b] = [L[i], L[i + 1]], o = pos.length / 3; pos.push(a[0], 0, -a[1], b[0], 0, -b[1], b[0], h, -b[1], a[0], h, -a[1]); c.push(...col[0], ...col[0], ...col[1], ...col[1]); ix.push(o, o + 1, o + 2, o, o + 2, o + 3); }
  const g = new T.BufferGeometry(); g.setAttribute("position", new T.Float32BufferAttribute(pos, 3)); g.setAttribute("color", new T.Float32BufferAttribute(c, 4)); g.setIndex(ix); return g; }
const glowTex = (() => { const c = document.createElement("canvas"); c.width = c.height = 256; const x = c.getContext("2d"), g = x.createRadialGradient(128, 128, 0, 128, 128, 128); g.addColorStop(0, "rgba(255,255,255,1)"); g.addColorStop(.4, "rgba(255,255,255,.32)"); g.addColorStop(1, "rgba(255,255,255,0)"); x.fillStyle = g; x.fillRect(0, 0, 256, 256); return new T.CanvasTexture(c); })();
const pinTex = (() => { const c = document.createElement("canvas"); c.width = 192; c.height = 256; const x = c.getContext("2d"), g = x.createLinearGradient(20, 0, 172, 0); g.addColorStop(0, "#02FF02"); g.addColorStop(1, "#2AFFFF"); x.beginPath(); x.moveTo(96, 248); x.bezierCurveTo(84, 196, 20, 152, 20, 86); x.arc(96, 86, 76, Math.PI, 0); x.bezierCurveTo(172, 152, 108, 196, 96, 248); x.closePath();
  x.fillStyle = g; x.fill(); x.lineWidth = 8; x.strokeStyle = "#17181A"; x.stroke(); x.beginPath(); x.arc(96, 86, 30, 0, 7); x.fillStyle = "#17181A"; x.fill(); const t = new T.CanvasTexture(c); t.colorSpace = T.SRGBColorSpace; return t; })();
const carShape = c => {                                    // a car, no make: body, cabin, four wheels
  const g = new T.Group(), o = c.sure ? {} : { transparent: true, opacity: .35 }, tall = c.kind === "car" ? 1 : 1.35, add = (geo, col, x, y, z) => { const m = new T.Mesh(geo, new T.MeshStandardMaterial({ color: col, roughness: .5, metalness: .2, ...o })); m.position.set(x, y, z); m.castShadow = c.sure; g.add(m); return m; };
  add(new T.BoxGeometry(c.l, .55 * tall, c.w * .96), "#8a939b", 0, .22 + .275 * tall, 0); const top = add(new T.BoxGeometry(c.l * .52, .5 * tall, c.w * .8), "#3a4046", 0, .22 + .78 * tall, 0); top.scale.z = .95;
  for (const x of [-.3, .3]) for (const z of [-.45, .45]) add(new T.CylinderGeometry(.32, .32, .2, 20), "#15171a", x * c.l, .32, z * c.w).rotation.x = Math.PI / 2;
  g.position.set(c.x, 0, -c.y); g.rotation.y = c.a; return g; };
const flat = (geo, o) => { const m = new T.Mesh(geo, new T.MeshBasicMaterial({ transparent: true, depthWrite: false, side: T.DoubleSide, vertexColors: true, ...o })); m.frustumCulled = false; return m; };
const oShape = (h, w) => { const s = rr(2 * h, 2 * h, h * .47), i = rr(2 * (h - w), 2 * (h - w), (h - w) * .45); s.holes.push(i); const g = new T.ShapeGeometry(s, 24); g.rotateX(-Math.PI / 2); return g; };

class Twin {
  constructor(parts) {
    const r = this.r = new T.WebGLRenderer({ antialias: true, alpha: true, powerPreference: "low-power" }); r.toneMapping = T.ACESFilmicToneMapping; r.toneMappingExposure = 1.12; r.shadowMap.enabled = true; r.shadowMap.type = T.PCFSoftShadowMap; this.el = r.domElement; this.el.className = "gl";
    this.neo = parts; const E = env(r);
    // Home: Neo alone, lit by the O behind him
    const h = this.home = new T.Scene(); h.environment = E; h.environmentIntensity = .5; const L = (c, k, x, y, z, s = h) => { const l = new T.DirectionalLight(c, k); l.position.set(x, y, z); s.add(l, l.target); return l; };
    L("#ffffff", 2.1, .9, 2.2, 3.2); L("#19ff4a", 4.6, -2.6, 1.6, -1.8); L("#2affff", 5, 2.6, 1.4, -1.9); this.hcam = new T.PerspectiveCamera(20, 1, .1, 20);
    const sh = this.shade = new T.Mesh(new T.PlaneGeometry(1.25, .95), new T.MeshBasicMaterial({ map: glowTex, color: "#000", transparent: true, opacity: .85, depthWrite: false })); sh.rotation.x = -Math.PI / 2; sh.position.y = .002; h.add(sh);
    // Around him
    const s = this.live = new T.Scene(); s.environment = E; s.environmentIntensity = .5; s.fog = new T.Fog("#17181A", 7, 17); this.cam = new T.PerspectiveCamera(42, 1, .05, 60); s.add(new T.HemisphereLight("#e8f1f5", "#1c1e20", .75));
    const sun = this.sun = L("#ffffff", 2.1, 2, 5, 2.5, s); sun.castShadow = true; sun.shadow.mapSize.set(1024, 1024); Object.assign(sun.shadow.camera, { left: -5, right: 5, top: 5, bottom: -5, near: .5, far: 14 }); sun.shadow.bias = -.0008; sun.shadow.normalBias = .02; sun.shadow.radius = 5;
    this.room = new T.Group(); this.way = flat(new T.BufferGeometry(), {}); this.fences = new T.Group(); this.cars = new T.Group(); s.add(this.room, this.way, this.fences, this.cars);
    const glow = (c, k, o) => { const m = new T.Mesh(new T.PlaneGeometry(k, k), new T.MeshBasicMaterial({ map: glowTex, color: c, transparent: true, opacity: o, depthWrite: false, blending: T.AdditiveBlending })); m.rotation.x = -Math.PI / 2; return m; };
    this.mark = new T.Group(); const og = oShape(.52, .022), cc = [], p = og.attributes.position; for (let i = 0; i < p.count; i++) { const q = EL.clone().lerp(WA, Math.max(0, Math.min(1, (p.getX(i) + p.getZ(i)) / 1.4 + .5))); cc.push(q.r, q.g, q.b, 1); } og.setAttribute("color", new T.Float32BufferAttribute(cc, 4)); const o = flat(og, {}); o.position.y = .012; const gl = glow("#1fdcc0", 3.4, .34); gl.position.y = .008; this.mark.add(o, gl); s.add(this.mark);
    const pad = this.pad = new T.Group(), pm = new T.Mesh(slab(.8, .5, .03, .08, .01), std("#1c1e20", .5)); pm.receiveShadow = true; const po = flat(oShape(.42, .018), { vertexColors: false, color: EL }); po.scale.z = .72; po.position.y = .034; const pg = glow("#02ff02", 1.9, .3); pg.position.y = .006; pad.add(pm, po, pg); pad.visible = false; pad.userData = { name: "Charger", h: .4 }; s.add(pad);
    const fl = this.goal = new T.Group(), at = (m, y) => { m.rotation.x = -Math.PI / 2; m.position.y = y; m.renderOrder = 8; fl.add(m); return m; }, over = { color: "#F1F3F4", transparent: true, depthWrite: false, depthTest: false, fog: false, toneMapped: false };      // where he is sent: a pin that nothing hides
    at(new T.Mesh(new T.CircleGeometry(.05, 24), new T.MeshBasicMaterial(over)), .02); this.wave = at(new T.Mesh(new T.RingGeometry(.2, .235, 48), new T.MeshBasicMaterial(over)), .02);
    const pin = new T.Sprite(new T.SpriteMaterial({ ...over, color: "#ffffff", map: pinTex })); pin.center.set(.5, .03); pin.scale.set(.48, .64, 1); pin.position.y = .02; pin.renderOrder = 9; fl.add(pin); fl.visible = false; s.add(fl);
    this.people = new Map(); this.key = 0; this.d = null; this.pose = null; this.mode = null; this.follow = true; this.yaw = 0; this.off = 0; this.tilt = 0; this.zoom = 1; this.t = 0; this.last = 0; this.kick = 0; this.view = null; this.labels = [];
    this.touch();
  }
  // ------------------------------------------------------------ data
  set(d) {
    const t = performance.now(); if (this.d && this.d.pose && d.pose && this.dt0) { const q = Math.max(.08, (t - this.dt0) / 1000), v = Math.hypot(d.pose[0] - this.d.pose[0], d.pose[1] - this.d.pose[1]) / q, w = Math.abs(Math.atan2(Math.sin(d.pose[2] - this.d.pose[2]), Math.cos(d.pose[2] - this.d.pose[2]))) / q; this.v = .6 * (this.v || 0) + .4 * Math.min(1, v); this.w = .6 * (this.w || 0) + .4 * Math.min(2, w); }
    this.dt0 = t; this.d = d; if (d.room) { this.key = d.key; this.build(d.room); }
    if (d.pose && (!this.pose || Math.hypot(d.pose[0] - this.pose[0], d.pose[1] - this.pose[1]) > 1.5)) this.pose = d.pose.slice();
    let P = (d.path || []).slice(0, 120); if (d.pose && P.length) { let k = 0, m = 9e9; P.forEach((q, i) => { const e = Math.hypot(q[0] - d.pose[0], q[1] - d.pose[1]); if (e < m) { m = e; k = i; } }); P = [d.pose.slice(0, 2), ...P.slice(k + 1).filter(q => Math.hypot(q[0] - d.pose[0], q[1] - d.pose[1]) > .25)]; }
    const w = JSON.stringify(P); if (w !== this.wk) { this.wk = w; this.way.geometry.dispose(); this.way.geometry = P.length > 2 ? ribbon(soft(soft(soft(P))), .17, .016, k => { const c = EL.clone().lerp(WA, k); return [c.r, c.g, c.b, .8 * Math.min(1, k * 6) * (1 - .8 * k)]; }) : new T.BufferGeometry(); }
    const f = JSON.stringify(d.lines); if (f !== this.fk) { this.fk = f; this.drop(this.fences); for (const [a, b, c, e] of d.lines || []) { this.fences.add(flat(wallGeo([[a, b], [c, e]], .6, [[1, .25, .3, .5], [1, .25, .3, .04]]), {})); this.fences.add(flat(ribbon([[a, b], [c, e]], .035, .018, () => [1, .25, .3, 1]), {})); } }
    const g = JSON.stringify(d.cars || []); if (g !== this.gk) { this.gk = g; this.drop(this.cars); for (const c of d.cars || []) { this.cars.add(flat(ribbon([...c.line, c.line[0]], .04, .02, () => c.sure ? [1, .7, .2, .9] : [1, .7, .2, .4]), {}), carShape(c)); } }
    this.pad.visible = !!d.charger; if (d.charger) { this.pad.position.set(d.charger[0], 0, -d.charger[1]); this.pad.rotation.y = d.charger[2]; }
    const seen = new Set((d.people || []).map(p => p.id)); for (const p of d.people || []) { const old = this.people.get(p.id), f = !p.robot && ownFigure(p.fig), key = f && ![...this.people.values()].some(q => q !== old && q.key === p.fig) ? p.fig : undefined; if (old && !p.robot && !old.bot) old.g.userData.name = p.name || "Person"; if (old && !!old.bot === !!p.robot && old.key === key) continue; if (old) { this.live.remove(old.g); if (old.bot) this.drop(old.g); else old.drop(); }
      const q = p.robot ? new Bot() : key ? new Friend(key, f) : new Person(); if (old) { q.k = old.k; if (!p.robot && !old.bot) for (const n of ["vx", "vz", "w", "amp", "ph", "up"]) q[n] = old[n]; q.g.position.copy(old.g.position); q.g.rotation.y = old.g.rotation.y; } else { q.g.position.set(p.x, 0, -p.y); q.g.rotation.y = p.a + Math.PI / 2; } if (!p.robot && p.name) q.g.userData.name = p.name; this.live.add(q.g); this.people.set(p.id, q); } for (const [id, q] of this.people) q.gone = !seen.has(id);
  }
  drop(g) { for (const o of [...g.children]) { o.traverse(q => { if (q.geometry) q.geometry.dispose(); }); g.remove(o); } }
  build(r) {
    this.drop(this.room); const s = new T.Shape(); r.floor.forEach(([x, y], i) => i ? s.lineTo(x, y) : s.moveTo(x, y)); const fg = new T.ShapeGeometry(s); fg.rotateX(-Math.PI / 2);
    const X = r.floor.map(p => p[0]), Yy = r.floor.map(p => p[1]), x0 = Math.min(...X) - .2, y0 = Math.min(...Yy) - .2, w = Math.max(...X) + .2 - x0, h = Math.max(...Yy) + .2 - y0, k = 512 / Math.max(w, h), cv = document.createElement("canvas"); cv.width = Math.ceil(w * k); cv.height = Math.ceil(h * k); const c = cv.getContext("2d"), P = (x, y) => [(x - x0) * k, cv.height - (y - y0) * k];
    c.fillStyle = "#000"; c.fillRect(0, 0, cv.width, cv.height); c.beginPath(); r.floor.forEach((p, i) => c[i ? "lineTo" : "moveTo"](...P(...p))); c.closePath(); c.fillStyle = "#fff"; c.fill();
    const near = (x, y) => r.walls.some(q => q.some((a, i) => { const b = q[i + 1]; if (!b) return false; const dx = b[0] - a[0], dy = b[1] - a[1], t = Math.max(0, Math.min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy || 1))); return Math.hypot(a[0] + t * dx - x, a[1] + t * dy - y) < .3; }));
    c.lineCap = "round"; c.strokeStyle = "rgba(0,0,0,.16)"; for (let i = 0; i < r.floor.length; i++) { const a = r.floor[i], b = r.floor[(i + 1) % r.floor.length], n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / .25)); for (let j = 0; j < n; j++) { const p = [a[0] + (b[0] - a[0]) * j / n, a[1] + (b[1] - a[1]) * j / n], q = [a[0] + (b[0] - a[0]) * (j + 1) / n, a[1] + (b[1] - a[1]) * (j + 1) / n]; if (near((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)) continue; for (let e = 1; e < 13; e++) { c.lineWidth = e * .11 * k; c.beginPath(); c.moveTo(...P(...p)); c.lineTo(...P(...q)); c.stroke(); } } }
    const uv = fg.attributes.uv, fp = fg.attributes.position; for (let i = 0; i < uv.count; i++) uv.setXY(i, (fp.getX(i) - x0) / w, (-fp.getZ(i) - y0) / h); if (this.fm) { this.fm.alphaMap.dispose(); this.fm.dispose(); } this.fm = std("#34383c", .62, .1, { transparent: true, alphaMap: new T.CanvasTexture(cv) });
    const f = new T.Mesh(fg, this.fm); f.receiveShadow = true; f.renderOrder = -2; this.room.add(f); this.edge = r.floor;
    for (const w of r.walls) { this.room.add(flat(wallGeo(w, .62, [[.5, .56, .6, .5], [.62, .68, .72, .03]]), {})); this.room.add(flat(ribbon(w, .05, .02, () => [.93, .96, .97, .95]), {})); }
    for (const t of r.things) this.room.add(build(t)); this.box = new T.Box3().setFromObject(f);
  }
  // ------------------------------------------------------------ where it is shown
  show(mode, el) { if (mode !== "home") this.meet(); this.mode = mode; if (el && this.el.parentNode !== el) el.prepend(this.el); this.size(); if (mode && !this.raf) { this.last = 0; this.raf = requestAnimationFrame(t => this.frame(t)); } }
  size() { const e = this.el.parentNode; if (!e || !this.mode) return; const w = e.clientWidth, h = e.clientHeight; if (!w || !h) return; const k = Math.min(devicePixelRatio || 1, w < 200 ? 2 : 1.75); if (this.W !== w || this.H !== h || this.K !== k) { this.W = w; this.H = h; this.K = k; this.r.setPixelRatio(k); this.r.setSize(w, h, false); } }
  touch() {
    const P = new Map(), e = this.el; let d0 = 0, tap = null; e.addEventListener("pointerdown", a => { if (this.mode !== "map") return; tap = P.size || a.button ? null : { x: a.clientX, y: a.clientY, t: a.timeStamp, off: this.off, tilt: this.tilt }; P.set(a.pointerId, [a.clientX, a.clientY]); e.setPointerCapture(a.pointerId); d0 = 0; });
    e.addEventListener("pointermove", a => { const o = P.get(a.pointerId); if (!o) return; if (tap && Math.hypot(a.clientX - tap.x, a.clientY - tap.y) > 8) tap = null; if (P.size === 1) { this.off -= (a.clientX - o[0]) * .007; this.tilt = Math.max(-.5, Math.min(.62, this.tilt + (a.clientY - o[1]) * .005)); } P.set(a.pointerId, [a.clientX, a.clientY]); if (P.size === 2) { const [p, q] = [...P.values()], d = Math.hypot(p[0] - q[0], p[1] - q[1]); if (d0) this.zoom = Math.max(.4, Math.min(2.2, this.zoom * d0 / d)); d0 = d; } });
    for (const n of ["pointerup", "pointercancel"]) e.addEventListener(n, a => { P.delete(a.pointerId); d0 = 0; const q = tap; tap = null; if (!q || n !== "pointerup" || a.timeStamp - q.t > 400 || this.mode !== "map") return;
      this.off = q.off; this.tilt = q.tilt; const p = this.floor(a.clientX, a.clientY); if (p && this.onTap) this.onTap(...p); });      // a short touch without moving: a place on the floor
  }
  floor(px, py) {                                         // a point on the screen -> map metres, or null: no map yet, or not on the floor of it
    const E = this.edge; if (!E || !this.view || !this.d || !this.d.pose || this.d.key !== this.key) return null; const b = this.el.getBoundingClientRect(), r = new T.Raycaster(); r.setFromCamera(new T.Vector2((px - b.left) / b.width * 2 - 1, 1 - (py - b.top) / b.height * 2), this.cam);
    const q = r.ray.intersectPlane(new T.Plane(UP, 0), new T.Vector3()); if (!q) return null; const x = q.x, y = -q.z; let on = false;
    E.forEach((p, i) => { const o = E[(i || E.length) - 1], dx = o[0] - p[0], dy = o[1] - p[1]; if (p[1] > y !== o[1] > y && x < p[0] + (y - p[1]) * dx / dy) on = !on; }); return on ? [x, y] : null;
  }
  flag(p) { this.goal.visible = !!p; if (p) this.goal.position.set(p.x, 0, -p.y); }
  turnBack() { if (this.off || this.tilt || this.zoom !== 1) { this.off = this.tilt = 0; this.zoom = 1; } else this.follow = !this.follow; return this.follow; }
  joints(dt) {
    const d = this.d, st = this.st || {}, live = d && d.q, s = d ? d.state : "", t = this.t, moving = (this.v || 0) > .06 || (this.w || 0) > .25; let q;
    if (live) q = d.q; else if (st.lying) q = POSE.lie(); else if (st.info === "Sitting") q = POSE.sit(); else if (s === "GREET" && !moving || /hello/i.test(st.info || "")) q = POSE.hello(t); else if (moving) q = POSE.trot(t, this.v || 0, this.w || 0); else { q = POSE.stand(); const b = .012 * Math.sin(1.6 * t); for (let i = 1; i < 12; i += 3) { q[i] += b; q[i + 1] -= 2 * b; } }
    this.neo.to(q, dt, live ? 14 : moving ? 22 : 6); this.neo.lamp.visible = !st.lying;
  }
  frame(ms) {
    this.raf = 0; if (!this.mode || document.hidden) return; this.raf = requestAnimationFrame(t => this.frame(t));
    if (ms - this.last < (this.mode === "home" ? 30 : 22)) return; const dt = Math.min(.1, (ms - this.last) / 1000 || .03); this.last = ms; this.t += dt; this.size(); if (!this.W) return; const n = this.neo; this.joints(dt);
    if (this.mode === "home") {
      if (this.guest) return this.portrait(dt); tidyFigures(new Set());
      if (n.root.parent !== this.home) { this.home.add(n.root); n.root.position.set(0, 0, 0); n.root.rotation.y = -1.02; }
      const c = this.hcam; c.aspect = this.W / this.H; const lie = this.st && this.st.lying ? 1 : 0; this.l = (this.l === undefined ? lie : this.l + (lie - this.l) * Math.min(1, dt * 2.5)); const a = .22 + .1 * this.l, D = 2.2 - .08 * this.l; c.position.set(0, .2 + D * Math.sin(a), D * Math.cos(a)); c.lookAt(0, .2 - .07 * this.l + this.shift, 0); c.updateProjectionMatrix(); this.r.render(this.home, c); return;
    }
    if (n.root.parent !== this.live) this.live.add(n.root);
    if (this.d && this.d.pose) { const p = this.pose || (this.pose = this.d.pose.slice()), e = 1 - Math.exp(-6 * dt); p[0] += (this.d.pose[0] - p[0]) * e; p[1] += (this.d.pose[1] - p[1]) * e; const w = Math.atan2(Math.sin(this.d.pose[2] - p[2]), Math.cos(this.d.pose[2] - p[2])); p[2] += w * e; n.root.position.set(p[0], 0, -p[1]); n.root.rotation.y = p[2]; this.mark.position.set(p[0], 0, -p[1]); this.mark.rotation.y = p[2]; }
    const by = new Map((this.d && this.d.people || []).map(p => [p.id, p])); for (const [id, q] of this.people) { try { q.step(by.get(id), dt); } catch (e) { if (!q.key) throw e; badFigure(q.key); q.key = null; q.step = () => { }; } if (q.gone && q.k < .03) { this.live.remove(q.g); if (!q.bot) q.drop(); this.people.delete(id); } }
    tidyFigures(new Set([...this.people.values()].map(q => q.key)));
    this.fly(dt); this.clear(dt); if (this.goal.visible) { const k = (this.t * .7) % 1; this.goal.scale.setScalar(Math.max(1, this.cam.position.distanceTo(this.goal.position) / 6)); this.wave.scale.setScalar(.5 + k); this.wave.material.opacity = 1 - k; } this.r.render(this.live, this.cam); if (this.mode === "map") this.tags(); 
  }
  // Whom he greets by name: large on the home screen for a few seconds, in the light the figures were made for. d: { name, fig } or nothing. -> is somebody shown?
  meet(d) {
    if (!d) { if (this.guest) { this.guest.o.removeFromParent(); if (!this.guest.key) this.guest.drop(); this.guest = null; this.r.toneMappingExposure = 1.12; } this.wait = null; return false; }
    if (this.guest && this.guest.id === d.name + d.fig) return true; if (this.guest) this.meet(); const id = d.name + d.fig, f = ownFigure(d.fig), t = performance.now(); if (!this.wait || this.wait.id !== id) this.wait = { id, t };
    if (f === undefined && t - this.wait.t < 2500) return false;                            // it is on its way
    if (!this.stage) this.stage = this.light(); const q = f ? { key: d.fig, o: f } : new Person(); if (!f) { q.o = q.g; q.k = 1; q.ring.visible = false; q.mat.emissive.set(0); } else shades(f, true); Object.assign(q, { id, t: 0 }); q.o.position.set(0, 0, 0); q.o.rotation.set(0, 0, 0); this.stage.add(q.o);
    if (f) { f.userData.hold = undefined; f.userData.walk(0, 0); f.userData.wave(); } this.guest = q; return true;
  }
  light() {
    const s = new T.Scene(), e = new T.Scene(), box = (c, i, b, p) => { const m = new T.Mesh(new T.BoxGeometry(...b), new T.MeshBasicMaterial({ color: new T.Color(c).multiplyScalar(i) })); m.position.set(...p); e.add(m); }; e.background = new T.Color("#5d6672");
    box("#fff4e6", 9, [4, 3, .1], [-4, 4, 5]); box("#dce9ff", 5, [2, 4, .1], [6, 2, 2]); box("#ffffff", 4, [6, .1, 6], [0, 7, 0]); box("#ffd9b8", 3, [2, 3, .1], [-5, 2, -5]); box("#3a3634", 1, [20, .1, 20], [0, -3, 0]); const p = new T.PMREMGenerator(this.r); s.environment = p.fromScene(e, .03).texture; s.environmentIntensity = .62; p.dispose(); this.drop(e);
    const L = (c, k, x, y, z) => { const l = new T.DirectionalLight(c, k); l.position.set(x, y, z); s.add(l, l.target); return l; }, k = L("#fff0e0", 2.3, -2.2, 4.2, 4.2); L("#bcd4ff", 2, 3, 3, -3.5); L("#ffe6d6", .5, 3, 1.2, 4);
    k.target.position.set(0, .9, 0); k.castShadow = true; k.shadow.mapSize.set(1024, 1024); Object.assign(k.shadow.camera, { left: -.9, right: .9, top: 1.1, bottom: -1.1, near: 1, far: 10 }); k.shadow.bias = -.0004; k.shadow.normalBias = .006; k.shadow.radius = 5; this.gcam = new T.PerspectiveCamera(20, 1, .1, 20); return s;
  }
  portrait(dt) {
    const q = this.guest, c = this.gcam; q.t += dt; try { if (q.key) q.o.userData.step(dt); else q.step({ x: 0, y: 0, a: -Math.PI / 2, hand: q.t > .3 && q.t < 4 }, dt); } catch (e) { if (!q.key) throw e; badFigure(q.key); this.meet(); return; }
    c.aspect = this.W / this.H; const up = q.key ? 0 : .16, far = 3.5 / Math.min(1, c.aspect / .92); c.position.set(0, 1.46 + up, far + .9 * Math.exp(-5 * q.t)); c.lookAt(0, 1.34 + up, 0); c.updateProjectionMatrix(); this.r.toneMappingExposure = 1; this.r.render(this.stage, c);
  }
  fly(dt) {                                               // the camera glides after Neo, or looks at the whole room
    const p = this.pose, c = this.cam, all = this.mode === "map" && !this.follow && this.box; if (!p) return; c.aspect = this.W / this.H; let x, z, y, th, ph, D;
    if (all) { const s = this.box.getSize(new T.Vector3()), m = this.box.getCenter(new T.Vector3()); x = m.x; z = m.z; y = 0; th = (this.th0 ?? (this.th0 = Math.PI * .22)) + this.off; ph = .95 + this.tilt; D = Math.max(s.x, s.z) * 1.02 / Math.tan(c.fov * Math.PI / 360) / 2 / Math.min(1, c.aspect) * 1.22 * this.zoom; }
    else { const w = Math.atan2(Math.sin(p[2] - this.yaw), Math.cos(p[2] - this.yaw)); this.yaw += w * (1 - Math.exp(-1.7 * dt)); const tall = c.aspect < .8, f = this.mode === "drive" ? (tall ? .1 : .55) : .6; x = p[0] + f * Math.cos(this.yaw); z = -(p[1] + f * Math.sin(this.yaw)); y = this.mode === "drive" && tall ? -.12 : .25; th = this.yaw + Math.PI + this.off; ph = (this.mode === "drive" ? (tall ? .62 : .5) : .74) + this.tilt; D = (this.mode === "pip" ? 3 : this.mode === "drive" ? (tall ? 5 : 4) : c.aspect < 1 ? 5.4 : 4.4) * this.zoom;
      if (this.mode === "map") {                           // step back until the people he is with fit, heads and all
        const P = [...this.people.values()].filter(q => !q.gone).map(q => [(q.g.position.x - p[0]) * Math.cos(this.yaw) - (q.g.position.z + p[1]) * Math.sin(this.yaw), q.g.position]).filter(q => q[0] > 0 && q[1].distanceTo(this.neo.root.position) < 3.8);
        const fits = (D, m) => P.every(([s]) => { const A = D * Math.cos(ph) + s - f - m, H = y + D * Math.sin(ph) - 1.85; return (A * Math.sin(ph) - H * Math.cos(ph)) / (A * Math.cos(ph) + H * Math.sin(ph)) < .8 * Math.tan(c.fov * Math.PI / 360); });
        let k = 0; while (k < 1 && !fits(D + 4 * k, .8 * k)) k += .05; D += 4 * k; x += .8 * k * Math.cos(this.yaw); z -= .8 * k * Math.sin(this.yaw);
      } }
    ph = Math.max(.12, Math.min(1.5, ph)); const v = [x, y, z, D, ph]; if (!this.view) { this.view = v; this.vt = th; if (!all) { this.yaw = p[2]; this.vt = p[2] + Math.PI + this.off; } } const e = 1 - Math.exp(-5 * dt); for (let i = 0; i < 5; i++) this.view[i] += (v[i] - this.view[i]) * e; this.vt += Math.atan2(Math.sin(th - this.vt), Math.cos(th - this.vt)) * e;
    const [X, Y, Z, d, h] = this.view; c.position.set(X + d * Math.cos(h) * Math.cos(this.vt), Y + d * Math.sin(h), Z - d * Math.cos(h) * Math.sin(this.vt)); c.lookAt(X, Y, Z); c.updateProjectionMatrix(); this.live.fog.near = d + 4; this.live.fog.far = d + (all ? 30 : 11); this.sun.position.set(X + 2, 6, Z + 2.5); this.sun.target.position.set(X, 0, Z);
  }
  clear(dt) {                                             // what stands between the camera and Neo sinks into the floor
    const c = this.cam.position, n = this.neo.root.position, dx = n.x - c.x, dz = n.z - c.z, L = Math.hypot(dx, dz) || 1;
    for (const o of this.room.children) { const t = o.userData.t; if (!t) continue; const a = ((o.position.x - c.x) * dx + (o.position.z - c.z) * dz) / L, b = Math.abs((o.position.x - c.x) * dz - (o.position.z - c.z) * dx) / L, r = Math.max(t.l, t.w) / 2;
      const hide = a > -r - .3 && a < L - .35 && b < r + .28 + .12 * a && (o.userData.h > .5 || a < 1.5) && !(this.mode === "map" && !this.follow), k = o.userData.k ?? 1; o.userData.k = k + ((hide ? .03 : 1) - k) * Math.min(1, dt * 7); o.scale.y = o.userData.k; o.userData.low = hide; }
  }
  tags() {                                                // names of what is near, for people who do not know robots
    const box = this.tagBox; if (!box) return; const L = [], v = new T.Vector3(), me = this.neo.root.position; for (const o of [...this.room.children, this.pad, ...[...this.people.values()].filter(q => !q.gone).map(q => q.g)]) { const u = o.userData; if (!u.name || !o.visible || u.low) continue; const d = o.position.distanceTo(me); if (d > (this.follow ? 4.5 : 30)) continue; const feet = u.who && this.follow; v.set(o.position.x, feet ? 0 : u.h, o.position.z).project(this.cam); if (v.z > 1) continue; const y = (1 - v.y) / 2 * this.H; L.push([u.who ? d - 9 : d, u.name, (v.x + 1) / 2 * this.W, feet ? y + 42 : y, u.who]); }
    L.sort((a, b) => a[0] - b[0]); const put = []; for (const q of L) { if (put.length > 7) break; if (q[2] < 34 || q[2] > this.W - 34 || q[3] < 56 || q[3] > this.H - 8 || put.some(r => Math.abs(r[2] - q[2]) < 66 && Math.abs(r[3] - q[3]) < 26)) continue; put.push(q); }
    while (box.childElementCount < put.length) box.append(document.createElement("span")); [...box.children].forEach((e, i) => { const q = put[i]; e.hidden = !q; if (q) { if (e.textContent !== q[1]) e.textContent = q[1]; e.className = q[4] ? "p" : ""; e.style.transform = `translate(${q[2].toFixed(1)}px,${q[3].toFixed(1)}px) translate(-50%,-100%)`; } });
  }
  shift = 0;
}
try { const [n] = await Promise.all([Neo.load(), Person.load()]), t = new Twin(n); window.twin = t; dispatchEvent(new Event("twin")); } catch (e) { console.warn("No 3D here:", e); dispatchEvent(new Event("twin")); }      // the rest of the app goes on without it
