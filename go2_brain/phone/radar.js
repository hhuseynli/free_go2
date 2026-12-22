// The LiDAR picture, the same drawing as in the old panel (wander_ui.html)
function drawRadar(s, cv) {
  const ctx = cv.getContext("2d"), S = cv.width, c = S / 2, ppm = S / 2 / 4.2;
  ctx.clearRect(0, 0, S, S);
  ctx.strokeStyle = "#2a313b"; ctx.lineWidth = 1; ctx.fillStyle = "#56606d"; ctx.font = "12px system-ui";
  for (let m = 1; m <= 4; m++) { ctx.beginPath(); ctx.arc(c, c, m * ppm, 0, 2 * Math.PI); ctx.stroke(); ctx.fillText(m + " m", c + 4, c - m * ppm + 14); }
  const P = (x, y) => [c - y * ppm, c - x * ppm];          // body: X forward (up), Y left
  const g = s.grid;
  if (g) {
    // free area: from the centre to the first obstacle on the map (the edge lies right on the obstacle)
    ctx.beginPath();
    g.free.forEach((d, i) => { const a = i * 5 * Math.PI / 180, [u, v] = P(Math.cos(a) * d, Math.sin(a) * d); i ? ctx.lineTo(u, v) : ctx.moveTo(u, v); });
    ctx.closePath(); ctx.fillStyle = "rgba(34,197,94,.10)"; ctx.fill(); ctx.strokeStyle = "rgba(34,197,94,.55)"; ctx.stroke();
    const cs = Math.max(2, 0.05 * ppm);
    ctx.fillStyle = "#ff5a5a";
    for (const [x, y] of g.occ) { const [u, v] = P(x, y); ctx.fillRect(u - cs / 2, v - cs / 2, cs, cs); }
    if (g.path) {
      ctx.strokeStyle = "rgba(34,211,238,.8)"; ctx.lineWidth = 2; ctx.setLineDash([6, 5]); ctx.beginPath();
      g.path.forEach(([x, y], i) => { const [u, v] = P(x, y); i ? ctx.lineTo(u, v) : ctx.moveTo(u, v); }); ctx.stroke(); ctx.setLineDash([]);
    }
    if (g.arc && g.arc.length > 1) {
      ctx.strokeStyle = "#e879f9"; ctx.lineWidth = 3; ctx.beginPath();
      g.arc.forEach(([x, y], i) => { const [u, v] = P(x, y); i ? ctx.lineTo(u, v) : ctx.moveTo(u, v); }); ctx.stroke();
    }
    if (g.goal) { const [u, v] = P(g.goal[0], g.goal[1]); ctx.fillStyle = "#22c55e"; ctx.beginPath(); ctx.arc(u, v, 8, 0, 7); ctx.fill(); }
    ctx.fillStyle = "#f5c400"; ctx.strokeStyle = "#111"; ctx.lineWidth = 1; ctx.beginPath();
    g.fp.forEach(([x, y], i) => { const [u, v] = P(x, y); i ? ctx.lineTo(u, v) : ctx.moveTo(u, v); });
    ctx.closePath(); ctx.fill(); ctx.stroke();
    ctx.fillStyle = "#111"; ctx.beginPath(); const [h1, h2] = P(0.3, 0), [h3, h4] = P(0.16, 0.07), [h5, h6] = P(0.16, -0.07);
    ctx.moveTo(h1, h2); ctx.lineTo(h3, h4); ctx.lineTo(h5, h6); ctx.fill();
  }
  // old view (without a map): free area along a robot-wide corridor
  if (!g && s.lidar && s.clr && s.clr.length) {
    ctx.beginPath();
    s.clr.forEach((d, i) => {
      const a = i * 5 * Math.PI / 180, r = (d + 0.3) * ppm;
      const u = c - Math.sin(a) * r, v = c - Math.cos(a) * r;
      i ? ctx.lineTo(u, v) : ctx.moveTo(u, v);
    });
    ctx.closePath(); ctx.fillStyle = "rgba(34,197,94,.10)"; ctx.fill(); ctx.strokeStyle = "rgba(34,197,94,.55)"; ctx.stroke();
  }
  // raw LiDAR points (pale when there is a map - only to compare)
  ctx.fillStyle = g ? "rgba(255,255,255,.18)" : "#ff5a5a";
  for (const [x, y] of s.pts || []) ctx.fillRect(c - y * ppm - 1, c - x * ppm - 1, 2, 2);
  // obstacle points the camera sees (orange)
  ctx.fillStyle = s.cam_obs ? "rgba(251,146,60,.85)" : "rgba(251,146,60,.3)";
  for (const [x, y] of s.cpts || []) ctx.fillRect(c - y * ppm - 1.5, c - x * ppm - 1.5, 3, 3);
  if (!g) {
    ctx.fillStyle = "#f5c400"; ctx.strokeStyle = "#111";
    ctx.fillRect(c - 0.2 * ppm, c - 0.38 * ppm, 0.4 * ppm, 0.76 * ppm);
    ctx.beginPath(); ctx.moveTo(c, c - 0.5 * ppm); ctx.lineTo(c - 8, c - 0.38 * ppm + 2); ctx.lineTo(c + 8, c - 0.38 * ppm + 2); ctx.fill();
  }
  // command
  const [vx, vy, wz] = s.cmd;
  if (Math.abs(vx) + Math.abs(vy) > 0.01) {
    const tx = c - vy * 2 * ppm, ty = c - vx * 2 * ppm;
    ctx.strokeStyle = "#22d3ee"; ctx.lineWidth = 4; ctx.beginPath(); ctx.moveTo(c, c); ctx.lineTo(tx, ty); ctx.stroke();
    const ang = Math.atan2(ty - c, tx - c);
    ctx.beginPath(); ctx.moveTo(tx, ty);
    ctx.lineTo(tx - 14 * Math.cos(ang - .45), ty - 14 * Math.sin(ang - .45));
    ctx.lineTo(tx - 14 * Math.cos(ang + .45), ty - 14 * Math.sin(ang + .45)); ctx.closePath(); ctx.fillStyle = "#22d3ee"; ctx.fill();
  }
  if (Math.abs(wz) > 0.05) {
    ctx.strokeStyle = "#e879f9"; ctx.lineWidth = 3; ctx.beginPath();
    const st0 = -Math.PI / 2, sweep = -wz * 1.0;
    ctx.arc(c, c, 0.65 * ppm, Math.min(st0, st0 + sweep), Math.max(st0, st0 + sweep)); ctx.stroke();
  }
  ctx.lineWidth = 1;
}
