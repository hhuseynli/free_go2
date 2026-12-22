"use strict";
const $ = id => document.getElementById(id), body = document.body;
const COLORS = { WANDER: "#16a34a", LIFE: "#16a34a", REST: "#6366f1", SHOW: "#a21caf", GREET: "#db2777", COME: "#db2777", FOLLOW: "#0d9488", DOCK: "#d97706",
  HOME: "#d97706", MANUAL: "#0284c7", REMOTE: "#2563eb", ACTION: "#0891b2", MEASURE: "#64748b", WAITING: "#b45309", STOPPED: "#475569" };
const SAY = { WANDER: "Exploring the room", LIFE: "Out and about", REST: "Having a rest", SHOW: "Showing off", GREET: "Meeting somebody", COME: "Coming to you",
  FOLLOW: "Following somebody", DOCK: "Getting onto the charger", HOME: "Going back to the charger", MANUAL: "You are driving", REMOTE: "The remote is driving",
  ACTION: "Doing a trick", MEASURE: "Measuring", WAITING: "Waiting", STOPPED: "Standing still" };
let st = null, okT = 0, sheetFor = null, seenAlert = +(store("alert") || 0), wake = null;

function store(k, v) { try { if (v === undefined) return localStorage.getItem("neo." + k); localStorage.setItem("neo." + k, v); } catch (_) { return null; } }
function toast(t) { const e = $("toast"); e.textContent = t; e.hidden = false; clearTimeout(toast.h); toast.h = setTimeout(() => e.hidden = true, 3200); }
function buzz(ms) { if (navigator.vibrate) navigator.vibrate(ms); }
function text(e, t) { if (e.textContent !== t) e.textContent = t; }
const online = () => performance.now() - okT < 1200;

async function call(path, data, ms = 4000) {           // -> answer, or null without connection
  const c = new AbortController(), h = setTimeout(() => c.abort(), ms);
  try {
    const r = await fetch(path, data === undefined ? { cache: "no-store", signal: c.signal }
      : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data), signal: c.signal });
    return await r.json();
  } catch (_) { return null; } finally { clearTimeout(h); }
}
async function post(path, data) {
  const j = await call(path, data || {});
  if (!j) toast("No answer from Neo"); else if (!j.ok) toast(j.error || "That did not work");
  if (j && j.status) render(j.status);
  return j;
}

// ---------------------------------------------------------------- status
async function poll() {
  const j = document.hidden ? null : await call("/api/status", undefined, 1000);
  if (j && j.status && j.status.state) { okT = performance.now(); render(j.status); }
  if (!document.hidden) connection();
  setTimeout(poll, 200);
}
function connection() {
  const on = online();
  if (body.classList.contains("lost") === on) {
    body.classList.toggle("lost", !on); $("conn").classList.toggle("on", on); text($("conn"), on ? "Connected" : "Disconnected");
    if (!on) release();
    else if (page() === "control") views();
  }
  if (!stopping) { $("lost").hidden = on; text($("lost"), "Disconnected. Use the remote to stop Neo."); }
  sticksOff();
}
const page = () => body.dataset.page;
function sentence(s) {
  if (s.charging) return "Charging";
  if (s.state === "WAITING" && s.listening) return "Listening";
  if (s.dock && s.dock.run && s.dock.run.phase === "docked") return "On the charger";
  return SAY[s.state] || s.state;
}
function render(s) {
  st = s;
  const low = s.battery != null && s.battery <= 25 && !s.charging, bat = (s.battery == null ? "--" : s.battery + "%") + (s.charging ? " charging" : "");
  for (const id of ["bat", "cBat"]) { text($(id), bat); $(id).classList.toggle("low", low); }
  const busy = !!(s.home && s.home.active || s.dock && s.dock.run && s.dock.run.active);
  if (page() === "home") {
    text($("say"), sentence(s));
    text($("sub"), (s.dry_run ? "Test mode, it does not move. " : "") + (s.sim ? "Simulation. " : "") + (s.lidar ? "" : "No LiDAR data. ") + (s.info || "") + (s.mood && s.mood !== "calm" ? " · " + s.mood : ""));
    tile("tWander", s.auto || s.roam, s.auto ? "on" : s.roam ? "on, after charging" : "off", false);
    tile("tHome", busy, busy ? "tap to cancel" : s.charging ? "charging" : s.home && s.home.known ? "" : "dock once first", !busy && (!s.home || !s.home.known || s.charging !== false));
    const c = s.card, d = c && c.device || {};
    tile("tCard", false, !c ? "not connected" : !c.online ? "offline" : d.cards_available === false ? "empty" : c.phase === "idle" ? "ready" : c.phase === "waiting_take" ? "take the card" : "working", !c || !c.online || c.phase !== "idle");
    text($("heard"), s.heard ? "Heard: " + s.heard : "");
    renderAlerts(s);
  }
  if (page() === "more") renderMore(s, busy);
  if (page() === "control") {
    text($("cState"), s.state); $("cState").style.background = COLORS[s.state] || "#444";
    text($("cInfo"), (s.state === "MANUAL" ? Math.hypot(s.cmd[0], s.cmd[1]).toFixed(2) + " m/s " + (s.notes || []).join(" ") : s.info) || "");
    const back = (s.auto || s.track) && s.resume_in > 0 && (s.state === "WAITING" || s.state === "MANUAL");
    $("chip").hidden = !back; if (back) text($("chip").firstElementChild, "Goes on in " + Math.ceil(s.resume_in) + " s");
    $("noguard").hidden = s.guard;
    if (main === "lidar" || pip === "lidar") drawRadar(s, document.querySelector("#v-lidar canvas"));
    maps(s);
  }
  if (page() === "map") { maps(s); $("wUndo").disabled = !s.walls; text($("wUndo"), "Remove the last line" + (s.walls ? " (" + s.walls + " now)" : "")); $("mHome").disabled = !busy && (!s.home || !s.home.known || s.charging !== false); text($("mHome"), busy ? "Cancel going back" : "Go back and charge"); }
  const last = (s.alerts || []).slice(-1)[0];
  if (last && last.id !== seenAlert) { if (last.id > seenAlert) { toast(last.text); buzz([80, 60, 80]); } seenAlert = last.id; store("alert", seenAlert); }
  if (sheetFor) fillSheet();
}
function tile(id, on, sub, off) { const e = $(id); e.classList.toggle("on", !!on); e.disabled = !!off; text(e.lastElementChild, sub); }
function renderAlerts(s) {
  const a = (s.alerts || []).slice(-5).reverse(), key = a.map(q => q.id).join() + (s.push_key ? 1 : 0), box = $("alerts");
  if (box.dataset.key === key) return;
  box.dataset.key = key; box.textContent = a.length ? "" : "Nothing to report";
  for (const q of a) { const d = document.createElement("div"), t = document.createElement("time"); d.className = "alert" + (q.urgent ? " urgent" : ""); d.textContent = q.text + " ";
    t.textContent = new Date(q.t * 1000).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit" }); d.append(t); box.append(d); }
  $("push").hidden = !(s.push_key && window.isSecureContext && "PushManager" in window) || store("push") === s.push_key;
}
let sliding = 0;
function renderMore(s, busy) {
  if (performance.now() - sliding > 1500) for (const [r, v, k] of [["sAuto", "vAuto", "auto_speed"], ["sMan", "vMan", "manual_speed"]]) { $(r).max = s.max_speed; $(r).value = s[k]; text($(v), s[k].toFixed(2) + " m/s"); }
  $("guard").checked = s.guard; $("camobs").checked = s.cam_obs;
  const c = s.cam, run = s.dock && s.dock.run, docking = !!(run && run.active);
  $("track").disabled = !(c && c.detector); $("track").classList.toggle("on", s.track); text($("track"), "Follow a person: " + (s.track ? "on" : "off") + (c && c.detector ? "" : " (no camera model)"));
  text($("dockInfo"), (run ? docking ? run.info : run.result || run.phase : "Place Neo about 1.5 m in front of the tag, with room to turn.") + (s.battery_ma == null ? "" : " · " + (s.battery_ma / 1000).toFixed(1) + " A"));
  $("dock").disabled = !docking && (busy || s.charging !== false || !!s.sim); text($("dock"), docking ? "Abort docking" : "Dock from here");
  $("shadow").disabled = docking || !!s.sim; text($("shadow"), "Show the dock tag: " + (s.dock && s.dock.shadow ? "on" : "off"));
  text($("measure"), s.measure && s.measure.active ? "Stop measuring: " + s.measure.text : "Measure how it moves (4 min)");
  const L = s.links || {}, yn = v => v == null ? "unknown" : v ? "yes" : "no";
  const rows = [["State", s.state], ["LiDAR points", s.lidar || "none"], ["Free ahead", s.front == null ? "unknown" : s.front + " m"], ["Depth camera", !c ? "none" : c.fps + " fps, " + (c.people || 0) + " people"],
    ["Internet", yn(L.internet)], ["Speech server", L.stt == null ? "not set up" : yn(L.stt)], ["Card dispenser", s.card ? (s.card.online ? "online" : "offline") : "none"], ["Command", s.cmd.map(v => v.toFixed(2)).join(" / ")],
    ["Motion service", s.motion_mode || "unknown"], ["Loop", s.loop_ms + " ms"]];
  const dl = $("diag"); if (dl.childElementCount !== rows.length * 2) { dl.textContent = ""; for (const r of rows) dl.append(document.createElement("dt"), document.createElement("dd")); }
  rows.forEach((r, i) => { text(dl.children[2 * i], r[0]); text(dl.children[2 * i + 1], String(r[1])); });
  text($("events"), (s.events || []).slice().reverse().join("\n"));
}

// ---------------------------------------------------------------- pages and views
function show(p) {
  release(); closeSheet(); body.dataset.page = p; if (p !== "control") store("page", p);
  document.querySelectorAll("#tabs button").forEach(b => b.classList.toggle("on", b.dataset.p === p));
  views(); keepAwake(); scrollTo(0, 0); if (st) render(st);
}
let main = store("view") || "front", pip = store("pip") || "lidar";
if (main === pip) pip = main === "lidar" ? "front" : "lidar";
function views() {                                       // only the pictures on screen are streamed
  const live = page() === "control" && !document.hidden;
  for (const v of ["front", "depth", "lidar", "map"]) {
    const e = $("v-" + v); e.classList.toggle("main", v === main); e.classList.toggle("pip", v === pip);
    if (v === "front" || v === "depth") {
      const img = e.querySelector("img"), want = live && (v === main || v === pip);
      if (want && !img.dataset.on) { img.dataset.on = 1; img.src = (v === "front" ? "/front" : "/stream") + "?t=" + Date.now(); }
      if (!want && img.dataset.on) { delete img.dataset.on; img.src = "data:,"; e.classList.remove("none"); }
    }
  }
  document.querySelectorAll("#seg button").forEach(b => b.classList.toggle("on", b.dataset.v === main));
  crop();
}
function pick(v) { if (v === main) return; if (v === pip) pip = main; main = v; store("view", main); store("pip", pip); views(); if (st) render(st); }
for (const v of ["front", "depth"]) {
  const e = $("v-" + v), img = e.querySelector("img");
  img.onload = () => { if (img.dataset.on) { e.classList.remove("none"); crop(); } };
  img.onerror = () => { if (!img.dataset.on) return; e.classList.add("none"); delete img.dataset.on; setTimeout(views, 3000); };
}
function crop() {                                        // /stream is colour | depth side by side: show the colour half, filling the view
  const e = $("v-depth"), img = e.querySelector("img"), W = e.clientWidth, H = e.clientHeight, w = (img.naturalWidth || 1280) / 2, h = img.naturalHeight || 480;
  if (!W || w < 8) return;
  const k = Math.max(W / w, H / h); Object.assign(img.style, { width: 2 * w * k + "px", height: h * k + "px", left: (W - w * k) / 2 + "px", top: (H - h * k) / 2 + "px" });
}
document.querySelectorAll("#seg button").forEach(b => b.onclick = () => pick(b.dataset.v));
document.querySelectorAll(".view").forEach(e => e.onclick = () => { if (e.classList.contains("pip")) pick(e.id.slice(2)); });
let mapT = 0, mapBusy = false;
function maps(s) {
  const img = page() === "map" ? $("bigmap") : main === "map" || pip === "map" ? document.querySelector("#v-map img") : null, now = performance.now();
  if (!img || mapBusy || now - mapT < 1000 || s.map_v == null) return;
  mapBusy = true; mapT = now; img.onload = img.onerror = () => mapBusy = false; img.src = "/api/map.png?v=" + s.map_v + "-" + Math.round(now);
}
{ // pinch and drag on the big map
  const w = document.querySelector(".mapwrap"), img = $("bigmap"), P = new Map(); let z = 1, x = 0, y = 0, d0 = 0;
  const put = () => { const m = w.clientWidth * (z - 1) / 2; x = Math.max(-m, Math.min(m, x)); y = Math.max(-m, Math.min(m, y)); img.style.transform = `translate(${x}px,${y}px) scale(${z})`; };
  w.onpointerdown = e => { P.set(e.pointerId, [e.clientX, e.clientY]); w.setPointerCapture(e.pointerId); d0 = 0; };
  w.onpointermove = e => { const o = P.get(e.pointerId); if (!o) return; if (P.size === 1) { x += e.clientX - o[0]; y += e.clientY - o[1]; } P.set(e.pointerId, [e.clientX, e.clientY]);
    if (P.size === 2) { const [a, b] = [...P.values()], d = Math.hypot(a[0] - b[0], a[1] - b[1]); if (d0) z = Math.max(1, Math.min(6, z * d / d0)); d0 = d; } put(); };
  w.onpointerup = w.onpointercancel = e => { P.delete(e.pointerId); d0 = 0; };
}
async function keepAwake() {
  try { if (page() === "control" && !document.hidden) { if (!wake && navigator.wakeLock) { wake = await navigator.wakeLock.request("screen"); wake.onrelease = () => wake = null; } } else if (wake) wake.release(); } catch (_) { }
}

// ---------------------------------------------------------------- joysticks
const joy = { x: 0, y: 0, t: 0 }, sticks = []; let moved = false, sending = false;
function stick(el, turn) {
  const knob = el.firstElementChild; let id = null;
  const set = e => { const r = el.getBoundingClientRect(), R = r.width / 2 - 24; let dx = (e.clientX - r.left - r.width / 2) / R, dy = turn ? 0 : (e.clientY - r.top - r.height / 2) / R;
    const n = Math.hypot(dx, dy); if (n > 1) { dx /= n; dy /= n; } knob.style.transform = `translate(${dx * R}px,${dy * R}px)`;
    const z = v => Math.abs(v) < 0.12 ? 0 : v; if (turn) joy.t = z(dx); else { joy.x = z(dx); joy.y = z(-dy); } };
  const end = () => { id = null; el.classList.remove("on"); knob.style.transform = ""; if (turn) joy.t = 0; else joy.x = joy.y = 0; };
  el.onpointerdown = e => { e.preventDefault(); if (id !== null || el.classList.contains("off")) return; id = e.pointerId; el.setPointerCapture(id); el.classList.add("on"); set(e); };
  el.onpointermove = e => { if (e.pointerId === id) set(e); };
  el.onpointerup = el.onpointercancel = el.onlostpointercapture = e => { if (e.pointerId === id) end(); };
  sticks.push({ el, end });
}
stick($("move"), false); stick($("turn"), true);
function release() { sticks.forEach(s => s.end()); }     // a finger that is still down counts again only after it was lifted
function sticksOff() { const off = !online() || !!(st && st.remote); for (const s of sticks) { if (off && !s.el.classList.contains("off")) s.end(); s.el.classList.toggle("off", off); } }
setInterval(async () => {
  const on = page() === "control" && (joy.x || joy.y || joy.t);
  if (!on && !moved || sending) return;                  // never more than one on the way: old ones must not pile up
  moved = !!on; sending = true;
  await call("/api/joy", { vx: on ? joy.y : 0, vy: on ? -joy.x : 0, wz: on ? -joy.t : 0 }, 400);
  sending = false;
}, 100);

// ---------------------------------------------------------------- STOP
let stopping = false;
async function stop() {
  release(); moved = false; buzz(120); closeSheet();
  if (stopping) return;
  stopping = true;
  for (let k = 0; k < 8; k++) {
    const j = await call("/api/stop", {}, 700);
    if (j && j.ok) { stopping = false; toast("Stopped"); if (j.status) render(j.status); return; }
    $("lost").hidden = false; text($("lost"), "STOP not confirmed. Use the remote.");
    await new Promise(r => setTimeout(r, 250));
  }
  setTimeout(() => stopping = false, 4000);
}
$("stop").addEventListener("pointerdown", e => { e.preventDefault(); stop(); });
$("stop").onclick = e => { if (e.detail === 0) stop(); };          // keyboard and screen reader

// ---------------------------------------------------------------- sheets
const busyNow = () => st && (st.home && st.home.active || st.dock && st.dock.run && st.dock.run.active);
const act = n => () => post("/api/action", { name: n });
const MENU = {
  Mode: () => [["Drive yourself", () => post("/api/auto", { on: false }), !st.auto && !st.track], ["Let it live", () => post("/api/auto", { on: true }), st.auto],
    ["Follow", follow, st.track, !(st.cam && st.cam.detector)], [busyNow() ? "Cancel charging" : "Go charge", goHome, busyNow(), !busyNow() && (!st.home || !st.home.known)]],
  Actions: () => [["Stand up", act("stand")], ["Lie down", act("sit")], ["Hello", act("hello")], ["Stretch", act("stretch")], ["Heart", act("heart")],
    ...(st.demo_gestures ? [["Dance", () => confirm("Is there 1 m of free space all around Neo?") && act("dance")()]] : []), ["Party", party], ["Give card", card, false, !(st.card && st.card.online)],
    ...((st.audio && st.audio.names) || []).map(n => ["Sound: " + n, () => post("/api/sound", { name: n })])] };
function fillSheet() {
  const items = MENU[sheetFor](), blocked = busyNow() && sheetFor === "Actions", key = sheetFor + blocked + JSON.stringify(items.map(i => [i[0], !!i[2], !!i[3]])), e = $("sheet");
  if (e.dataset.key === key) return;
  e.dataset.key = key; e.textContent = ""; const h = document.createElement("h3"); h.textContent = blocked ? "Busy with the charger: cancel that first" : sheetFor; e.append(h);
  for (const [n, f, on, off] of items) { const b = document.createElement("button"); b.textContent = n; b.className = on ? "on" : ""; b.disabled = !!off || blocked; b.onclick = () => { closeSheet(); f(); }; e.append(b); }
}
function openSheet(n) { if (!st) return; release(); sheetFor = n; $("sheet").dataset.key = ""; fillSheet(); $("sheet").hidden = $("shade").hidden = false; }
function closeSheet() { sheetFor = null; $("sheet").hidden = $("shade").hidden = true; }
$("shade").onclick = closeSheet; $("bMode").onclick = () => openSheet("Mode"); $("bAct").onclick = () => openSheet("Actions");

// ---------------------------------------------------------------- buttons
function goHome() {
  if (busyNow()) return post("/api/home", { on: false });
  if (confirm("Go back to the charger and dock? Neo walks there by itself. STOP, the joystick or the remote cancels.")) post("/api/home", { on: true });
}
function follow() { const on = !st.track; if (!on || confirm("Follow: Neo walks after the person who raises a hand. STOP, the joystick or the remote ends it. Turn on?")) post("/api/track", { on }); }
function party() { if (confirm("Party: hello, stretch, heart and more, about a minute. Is there 1 m of free space all around Neo?")) post("/api/party", { on: true }); }
async function card() { buzz(40); const j = await post("/api/card"); if (j && j.ok) toast("Card is coming"); }
$("tWander").onclick = () => post("/api/auto", { on: !(st && (st.auto || st.roam)) });
$("tHome").onclick = $("mHome").onclick = goHome; $("tCard").onclick = card; $("tParty").onclick = party;
$("go").onclick = () => show("control"); $("back").onclick = () => show("home");
document.querySelectorAll("#tabs button").forEach(b => b.onclick = () => show(b.dataset.p));
$("chip").lastElementChild.onclick = () => post("/api/auto", { on: false }).then(() => st && st.track && post("/api/track", { on: false }));
$("wAdd").onclick = async () => { const r = await post("/api/wall", {}); if (r && r.ok) toast("Neo will not go past here"); };
$("wUndo").onclick = () => post("/api/wall", { undo: true });
$("mClear").onclick = () => { if (confirm("Clear the map? Neo has to learn the room and the charger again.")) post("/api/map/reset"); };
$("guard").onchange = e => { const on = e.target.checked; if (on || confirm("Without the guard you can drive Neo into people and things. Switch it off?")) post("/api/guard", { on }); else e.target.checked = true; };
$("camobs").onchange = e => post("/api/camobs", { on: e.target.checked });
for (const [r, v, k] of [["sAuto", "vAuto", "auto"], ["sMan", "vMan", "manual"]]) { $(r).oninput = e => { sliding = performance.now(); text($(v), (+e.target.value).toFixed(2) + " m/s"); }; $(r).onchange = e => post("/api/speed", { [k]: +e.target.value }); }
$("track").onclick = follow;
$("dock").onclick = () => { const on = !(st.dock.run && st.dock.run.active);
  if (!on || confirm("Start docking? Neo may turn a full circle and move up to 25 cm to make room, then it sidesteps up to 90 cm, walks straight in and lies down. Keep the area clear. It carries on if the app closes. STOP, the joystick or the remote cancels.")) post("/api/dock", { on, target_cm: 40 }); };
$("shadow").onclick = () => post("/api/dock_shadow", { on: !(st.dock && st.dock.shadow) });
$("measure").onclick = () => { const on = !(st.measure && st.measure.active);
  if (!on || confirm("Walk Neo to about 1.6 m in front of the tag, facing it, with 60 cm free on both sides. It makes short moves for about 4 minutes. STOP or the remote ends it. Start?")) post("/api/measure", { on }); };
$("type").onsubmit = async e => { e.preventDefault(); const t = $("typed").value.trim(); if (!t) return; $("typed").value = ""; $("typed").blur();
  const j = await post("/api/voice", { text: /neo|нео/i.test(t) ? t : "Neo, " + t }); if (j && j.ok && !j.command) toast("Neo does not know that"); };

// ---------------------------------------------------------------- hold to talk
let rec = null, wantRec = false;
async function talkStart(b) {
  if (!window.isSecureContext || !navigator.mediaDevices || !window.MediaRecorder) { if (page() === "control") show("home"); $("typed").focus(); toast("Talking needs the https address. Type it, or use the microphone on your keyboard."); return; }
  wantRec = true; b.classList.add("rec"); buzz(30);
  try {
    const s = await navigator.mediaDevices.getUserMedia({ audio: { echoCancellation: true, noiseSuppression: true } });
    if (!wantRec) { s.getTracks().forEach(t => t.stop()); return; }
    const parts = []; rec = new MediaRecorder(s); const type = rec.mimeType, r = rec, t0 = performance.now();
    r.ondataavailable = e => parts.push(e.data);
    r.onstop = async () => { s.getTracks().forEach(t => t.stop()); if (performance.now() - t0 < 350) return toast("Hold the button while you talk");
      const c = new AbortController(), h = setTimeout(() => c.abort(), 12000);
      try { const j = await (await fetch("/api/talk", { method: "POST", headers: { "Content-Type": type || "audio/webm" }, body: new Blob(parts), signal: c.signal })).json(); toast(j.ok ? "“" + j.text + "”" : j.error); }
      catch (_) { toast("No answer from Neo"); } finally { clearTimeout(h); } };
    r.start(); setTimeout(() => r.state === "recording" && talkEnd(), 8000);
  } catch (_) { toast("The microphone is not allowed"); talkEnd(); }
}
function talkEnd() { wantRec = false; document.querySelectorAll(".talk").forEach(b => b.classList.remove("rec")); if (rec && rec.state === "recording") rec.stop(); rec = null; }
document.querySelectorAll(".talk").forEach(b => { b.onpointerdown = e => { e.preventDefault(); talkStart(b); }; b.onpointerup = b.onpointercancel = talkEnd; });

// ---------------------------------------------------------------- phone things
$("push").onclick = async () => {
  try {
    if (await Notification.requestPermission() !== "granted") return toast("Notifications are not allowed for this app");
    const w = await navigator.serviceWorker.ready, k = atob(st.push_key.replace(/-/g, "+").replace(/_/g, "/")), old = await w.pushManager.getSubscription(); if (old) await old.unsubscribe();
    const sub = await w.pushManager.subscribe({ userVisibleOnly: true, applicationServerKey: Uint8Array.from(k, c => c.charCodeAt(0)) });
    const j = await post("/api/push", sub.toJSON()); if (j && j.ok) { store("push", st.push_key); $("push").hidden = true; toast("This phone gets alerts now"); }
  } catch (_) { toast("Could not switch on alerts. Add the app to the home screen first."); }
};
document.addEventListener("visibilitychange", () => { release(); talkEnd(); views(); keepAwake(); if (!document.hidden) okT = 0; });
addEventListener("blur", release); addEventListener("resize", () => { release(); crop(); }); addEventListener("contextmenu", e => { if (e.target.tagName !== "INPUT") e.preventDefault(); });
if ("serviceWorker" in navigator && window.isSecureContext) navigator.serviceWorker.register("/sw.js").catch(() => { });
show(["home", "map", "more"].includes(store("page")) ? store("page") : "home");
poll();
