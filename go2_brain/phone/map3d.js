// The room as a small lit model, drawn from Neo's own map (/api/map.json). Drag turns it, two fingers zoom.
"use strict";
class Map3D {
  constructor(cv, touch) {
    this.cv = cv; this.m = null; this.reset();
    if (!touch) return;
    const P = new Map(); let d0 = 0;
    cv.onpointerdown = e => { P.set(e.pointerId, [e.clientX, e.clientY]); cv.setPointerCapture(e.pointerId); d0 = 0; };
    cv.onpointermove = e => {
      const o = P.get(e.pointerId); if (!o) return;
      if (P.size === 1) { this.a -= (e.clientX - o[0]) * .008; this.t = Math.max(.45, Math.min(1.5, this.t + (e.clientY - o[1]) * .005)); this.order = null; }
      P.set(e.pointerId, [e.clientX, e.clientY]);
      if (P.size === 2) { const [p, q] = [...P.values()], d = Math.hypot(p[0] - q[0], p[1] - q[1]); if (d0) this.z = Math.max(1, Math.min(5, this.z * d / d0)); d0 = d; }
      if (!this.raf) this.raf = requestAnimationFrame(() => { this.raf = 0; this.draw(); });
    };
    cv.onpointerup = cv.onpointercancel = e => { P.delete(e.pointerId); d0 = 0; };
  }
  reset() { this.a = -.47; this.t = .87; this.z = 1; this.order = null; if (this.m) this.draw(); }
  set(m) {
    if (!m || !m.w) { this.m = m; this.draw(); return; }
    if (!this.m || m.v !== this.m.v || m.w !== this.m.w || m.h !== this.m.h || m.x0 !== this.m.x0) {
      const s = atob(m.cells), W = m.w, H = m.h, c = new Uint8Array(W * H);
      for (let j = 0; j < H; j++) for (let i = 0; i < W; i++) c[(H - 1 - j) * W + i] = s.charCodeAt(j * W + i);     // row 0 is now the far (+y) side
      const f = document.createElement("canvas"); f.width = W; f.height = H; const x = f.getContext("2d"), d = x.createImageData(W, H);
      for (let k = 0; k < W * H; k++) if (c[k]) d.data.set([46, 50, 54, 255], 4 * k);
      x.putImageData(d, 0, 0); this.c = c; this.f = f; this.order = null;
    } else { m.cells = null; }
    this.m = m; this.draw();
  }
  draw() {
    const cv = this.cv, m = this.m, g = cv.getContext("2d"), k = Math.min(devicePixelRatio || 1, 2), CW = cv.clientWidth, CH = cv.clientHeight;
    if (!CW || !CH) return;
    if (cv.width !== Math.round(CW * k) || cv.height !== Math.round(CH * k)) { cv.width = Math.round(CW * k); cv.height = Math.round(CH * k); }
    g.setTransform(k, 0, 0, k, 0, 0); g.clearRect(0, 0, CW, CH);
    if (!m || !m.w) return;
    const { w: W, h: H, res } = m, c = this.c, ca = Math.cos(this.a), sa = Math.sin(this.a), ST = Math.sin(this.t), CT = Math.cos(this.t);
    const bw = (W * Math.abs(ca) + H * Math.abs(sa)), bh = (W * Math.abs(sa) + H * Math.abs(ca)) * ST + 9 * CT;
    const S = Math.min(CW * .97 / bw, CH * .94 / bh) * this.z;
    const pose = m.pose, cell = (x, y) => [(x - m.x0) / res, H - (y - m.y0) / res], u = v => v / res;
    let fx = W / 2, fy = H / 2; if (pose && this.z > 1) { const n = cell(pose[0], pose[1]), q = Math.min(1, (this.z - 1) / 1.5); fx += (n[0] - fx) * q; fy += (n[1] - fy) * q; }   // zoom goes to Neo
    const dep = (x, y) => (x - W / 2) * sa + (y - H / 2) * ca;
    const P = (x, y, z = 0) => [CW / 2 + ((x - fx) * ca - (y - fy) * sa) * S, CH / 2 + ((x - fx) * sa + (y - fy) * ca) * S * ST - z * S * CT];
    const poly = (L, fill) => { g.beginPath(); L.forEach((p, i) => i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1])); g.closePath(); if (fill) { g.fillStyle = fill; g.fill(); } };
    const ew = (x0, x1) => { const q = g.createLinearGradient(x0, 0, x1, 0); q.addColorStop(0, "#02FF02"); q.addColorStop(1, "#2AFFFF"); return q; };
    const neo = pose && cell(pose[0], pose[1]), na = pose ? -pose[2] : 0;

    // floor with Neo's light on it
    const q = 5, F = this.F || (this.F = document.createElement("canvas")), G = F.getContext("2d");
    if (F.width !== W * q || F.height !== H * q) { F.width = W * q; F.height = H * q; }
    G.setTransform(q, 0, 0, q, 0, 0); G.globalCompositeOperation = "source-over"; G.clearRect(0, 0, W, H); G.imageSmoothingEnabled = true; G.drawImage(this.f, 0, 0); G.globalCompositeOperation = "source-atop";
    G.fillStyle = "rgba(241,243,244,.17)"; const step = u(.5); for (let y = step / 2; y < H; y += step) for (let x = step / 2; x < W; x += step) { G.beginPath(); G.arc(x, y, u(.018), 0, 7); G.fill(); }
    if (neo) {
      let r = G.createRadialGradient(neo[0], neo[1], 0, neo[0], neo[1], u(3.2)); r.addColorStop(0, "rgba(42,255,255,.42)"); r.addColorStop(.45, "rgba(42,255,255,.12)"); r.addColorStop(1, "rgba(42,255,255,0)");
      G.fillStyle = r; G.fillRect(0, 0, W, H);
      r = G.createRadialGradient(neo[0], neo[1], 0, neo[0], neo[1], u(2.4)); r.addColorStop(0, "rgba(2,255,2,.6)"); r.addColorStop(1, "rgba(2,255,2,0)");
      G.fillStyle = r; G.beginPath(); G.moveTo(neo[0], neo[1]); G.arc(neo[0], neo[1], u(2.4), na - .5, na + .5); G.closePath(); G.fill();
    }
    const o = P(0, 0); g.save(); g.shadowColor = "rgba(0,0,0,.7)"; g.shadowBlur = 40 * k; g.shadowOffsetY = 22 * k;
    g.transform(ca * S / q, sa * S * ST / q, -sa * S / q, ca * S * ST / q, o[0], o[1]); g.drawImage(F, 0, 0); g.restore();

    // on the floor: its way, the charger, the O around Neo
    const O = (cx, cy, h, ang) => { const r = h * .4, L = []; for (const [sx, sy, a0] of [[1, -1, -90], [1, 1, 0], [-1, 1, 90], [-1, -1, 180]]) for (let i = 0; i <= 90; i += 15) {
      const t = (a0 + i) * Math.PI / 180, x = sx * (h - r) + r * Math.cos(t), y = sy * (h - r) + r * Math.sin(t); L.push(P(cx + x * Math.cos(ang) - y * Math.sin(ang), cy + x * Math.sin(ang) + y * Math.cos(ang))); } return L; };
    const neon = (L, col, lw, glow) => { g.save(); poly(L); g.lineWidth = lw; g.strokeStyle = col; g.shadowColor = glow; g.shadowBlur = 14 * k; g.stroke(); g.shadowBlur = 5 * k; g.stroke(); g.restore(); };
    if (m.path && m.path.length > 1) {
      const L = m.path.map(p => P(...cell(p[0], p[1]))); g.save(); g.beginPath(); L.forEach((p, i) => i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1]));
      g.lineCap = "round"; g.lineJoin = "round"; g.lineWidth = 3.5; g.setLineDash([.5, 8]); g.strokeStyle = "#2AFFFF"; g.shadowColor = "#2AFFFF"; g.shadowBlur = 8 * k; g.stroke(); g.restore();
    }
    let ch = null; if (m.charger) { ch = cell(m.charger[0], m.charger[1]); const L = O(ch[0], ch[1], u(.36), -m.charger[2]); poly(L, "#17181A"); neon(L, "#02FF02", 3, "#02FF02"); }
    if (neo) { const L = O(neo[0], neo[1], u(.72), na), n = P(neo[0], neo[1]); neon(L, ew(n[0] - u(.7) * S, n[0] + u(.7) * S), 3.5, "#2AFFFF"); }

    // what stands on it, far to near
    const box = (cx, cy, ang, dx, dy, l, w, z0, z1, top, side) => {
      const ux = Math.cos(ang), uy = Math.sin(ang), X = cx + dx * ux - dy * uy, Y = cy + dx * uy + dy * ux, C = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([i, j]) => [X + i * l / 2 * ux - j * w / 2 * uy, Y + i * l / 2 * uy + j * w / 2 * ux]);
      for (const [i, j, nx, ny] of [[0, 1, -uy, ux], [1, 2, -ux, -uy], [2, 3, uy, -ux], [3, 0, ux, uy]]) { const b = nx * sa + ny * ca; if (b > 0) poly([P(...C[i], z0), P(...C[j], z0), P(...C[j], z1), P(...C[i], z1)], side[b > .7 ? 0 : 1]); }
      poly(C.map(p => P(...p, z1)), top);
    };
    const things = [];
    if (neo) things.push([dep(neo[0], neo[1]), () => {
      const s = u(1.25), leg = ["#A9AEB3", "#7E848A"], bod = ["#C2C7CB", "#989EA4"], blk = ["#25282B", "#1B1D1F"], b = (dx, dy, l, w, z0, z1, t, q) => box(neo[0], neo[1], na, dx * s, dy * s, l * s, w * s, z0 * s, z1 * s, t, q);
      const L = [[.24, .16], [.24, -.16], [-.24, .16], [-.24, -.16]].sort((p, q) => (p[0] * Math.sin(na) + p[1] * Math.cos(na)) * ca + (p[0] * Math.cos(na) - p[1] * Math.sin(na)) * sa - (q[0] * Math.sin(na) + q[1] * Math.cos(na)) * ca - (q[0] * Math.cos(na) - q[1] * Math.sin(na)) * sa);
      for (const p of L) b(p[0], p[1], .09, .07, 0, .28, "#C9CDD1", leg);
      const head = () => { b(.38, 0, .16, .18, .22, .42, "#FFFFFF", bod); b(.38, 0, .16, .06, .42, .425, "#25282B", blk); }, body = () => { b(0, 0, .58, .22, .2, .35, "#FFFFFF", bod); b(-.03, 0, .28, .13, .35, .39, "#3A3E42", blk); };
      if (Math.cos(na) * sa + Math.sin(na) * ca > 0) { body(); head(); } else { head(); body(); }
    }]);
    for (const l of m.lines || []) { const A = cell(l[0], l[1]), B = cell(l[2], l[3]), h = u(.5); things.push([dep((A[0] + B[0]) / 2, (A[1] + B[1]) / 2), () => {
      const t = P(...A, h), b = P(...A), f = g.createLinearGradient(0, t[1], 0, b[1]); f.addColorStop(0, "rgba(241,243,244,.62)"); f.addColorStop(1, "rgba(241,243,244,.08)");
      poly([P(...A), P(...B), P(...B, h), t], f); g.beginPath(); g.moveTo(...t); g.lineTo(...P(...B, h)); g.strokeStyle = "#F1F3F4"; g.lineWidth = 2; g.stroke(); }]); }
    things.sort((p, r) => p[0] - r[0]);
    if (!this.order) { const L = []; for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) if (c[y * W + x] === 2) L.push([dep(x + .5, y + .5), x, y]); L.sort((p, r) => p[0] - r[0]); this.order = L; }
    const at = (x, y) => x >= 0 && y >= 0 && x < W && y < H && c[y * W + x] === 2, z = u(.38), sx = sa > 0 ? 1 : -1, sy = ca > 0 ? 1 : -1; let n = 0;
    g.lineWidth = .6;
    for (const [d, x, y] of this.order) {
      while (n < things.length && things[n][0] < d) things[n++][1]();
      if (!at(x + sx, y)) { const e = x + (sx > 0); poly([P(e, y - .04), P(e, y + 1.04), P(e, y + 1.04, z), P(e, y - .04, z)], "#43474B"); }
      if (!at(x, y + sy)) { const e = y + (sy > 0); poly([P(x - .04, e), P(x + 1.04, e), P(x + 1.04, e, z), P(x - .04, e, z)], "#5B5F64"); }
      poly([P(x, y, z), P(x + 1, y, z), P(x + 1, y + 1, z), P(x, y + 1, z)], "#E4E7E9"); g.strokeStyle = "#E4E7E9"; g.stroke();
    }
    while (n < things.length) things[n++][1]();
    if (ch && CW > 200) { const p = P(...ch, u(.45)); g.font = '500 14px "Space Grotesk",system-ui'; const w = g.measureText("Charger").width + 22, x = Math.max(6, Math.min(CW - w - 6, p[0] - w / 2)), y = p[1] - 34; g.fillStyle = "rgba(23,24,26,.82)"; g.beginPath(); if (g.roundRect) g.roundRect(x, y, w, 28, 10); else g.rect(x, y, w, 28); g.fill(); g.fillStyle = "#F1F3F4"; g.textBaseline = "middle"; g.fillText("Charger", x + 11, y + 15); }
  }
}
