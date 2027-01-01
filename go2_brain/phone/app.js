"use strict";
const $ = id => document.getElementById(id), body = document.body;
const SAY = { WANDER: "Exploring the room", LIFE: "Out and about", REST: "Having a rest", SHOW: "Showing off", GREET: "Meeting somebody", PLAY: "Playing", COME: "Coming to you",
  FOLLOW: "Following somebody", DOCK: "Getting onto the charger", HOME: "Going back to the charger", MANUAL: "You are driving", REMOTE: "The remote is driving",
  ACTION: "Doing a trick", MEASURE: "Measuring", WAITING: "Waiting", STOPPED: "Standing still" };
let st = null, okT = 0, sheetFor = null, seenAlert = +(store("alert") || 0), readAlert = +(store("read") || 0), wake = null;

function store(k, v) { try { if (v === undefined) return localStorage.getItem("neo." + k); localStorage.setItem("neo." + k, v); } catch (_) { return null; } }
function toast(t) { const e = $("toast"); e.textContent = t; e.hidden = false; clearTimeout(toast.h); toast.h = setTimeout(() => e.hidden = true, Math.max(3200, 60 * t.length)); }
function buzz(ms) { if (navigator.vibrate) navigator.vibrate(ms); }
function text(e, t) { if (window.tr) t = tr(t); if (e.textContent !== t) e.textContent = t; }
const online = () => performance.now() - okT < 1200, near = () => performance.now() - okT < 3000;      // online: he may be driven. near: one lost packet is not "lost"

async function call(path, data, ms = 4000) {           // -> answer, or null without connection
  const c = new AbortController(), h = setTimeout(() => c.abort(), ms);
  try {
    const r = await fetch(path, data === undefined ? { cache: "no-store", signal: c.signal }
      : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data), signal: c.signal });
    if (r.status === 401 && !leaving) { leaving = true; location.href = "/login"; return null; }        // STOP never needs a login
    return await r.json();
  } catch (_) { return null; } finally { clearTimeout(h); }
}
let leaving = false;
async function post(path, data) {
  const j = await call(path, data || {});
  if (!j) toast("No answer from Neo"); else if (!j.ok) toast(j.error || "That did not work");
  if (j && j.status) render(j.status);
  return j;
}

// ---------------------------------------------------------------- status
async function poll() {
  const j = document.hidden ? null : await call("/api/status?app=1", undefined, 1000);
  if (j && j.status && j.status.state) { okT = performance.now(); clk = j.clk - okT / 1000; if (far !== !!j.far) { far = !!j.far; delete $("v-front").querySelector("img").dataset.on; views(); } render(j.status); }
  if (!document.hidden) connection();
  setTimeout(poll, 200);
}
const T0 = performance.now();
function connection() {
  const on = near(), weak = on && !online() && page() === "control"; if (!online()) release();
  if (body.classList.contains("lost") === on) {
    body.classList.toggle("lost", !on);
    if (on) { body.classList.remove("start"); if (page() === "control") views(); }
  }
  if (!on && page() === "home") {
    const start = body.classList.contains("start") && performance.now() - T0 < 4000;
    text($("say"), start ? "Looking for Neo" : "I lost Neo"); $("say").classList.remove("long"); $("live").hidden = true;
    text($("sub"), start ? "" : "Trying again. STOP can’t reach him from this phone now. Use the remote if you need to stop him.");
  }
  if (!stopping) { $("lost").hidden = on && !weak; $("lost").classList.remove("unsure"); text($("lost"), weak ? "Weak connection. STOP may not arrive." : "Disconnected. Use the remote to stop Neo."); }
  sticksOff();
}
const page = () => body.dataset.page;
function sentence(s) {
  if (s.charging) return "Charging";
  if (s.state === "WAITING" && s.listening) return "Listening";
  if (s.pad) return "On the charger";
  if (s.state === "WAITING" && blind(s)) return "He cannot see";
  if (going(s) && !["MANUAL", "REMOTE", "WAITING", "STOPPED"].includes(s.state)) return "On his way";
  if (["REST", "SHOW", "PLAY", "TRICK"].includes(s.state) && s.info) return s.info;
  const q = window.twin && twin.d && twin.d.q;                        // his real knees: all four folded = he lies
  if (["STOPPED", "WAITING", "ACTION"].includes(s.state) && (s.lying || q && [2, 5, 8, 11].every(k => q[k] < -2.45))) return "Lying down";
  return SAY[s.state] || s.state;
}
const own = s => ["WANDER", "LIFE", "MANUAL"].includes(s.state) || s.pad || blind(s) || s.info === "Cooling down" || /^Wandering is off/.test(s.info || "") ? "" : s.info;      // how the planner walks is for the old panel
const blind = s => !s.lidar && !s.pad;                                 // on the charger the LiDAR is off on purpose
const next = w => w.from + (w.now >= w.from ? " tomorrow" : "");
function why(s) {                                                      // why he stands, and what gets him going
  const w = s.work && s.work.mode === "auto" ? s.work : null, active = !!(s.dock && s.dock.run && s.dock.run.active);
  if (s.remote || active) return "";
  if (s.motors && s.motors.state === "hot") return "Cooling his legs. He needs at least 5 minutes";
  if (s.pad) {
    if (s.roam && !s.stay) return s.battery >= s.undock_soc ? "Gets up in a moment" : "Gets up by himself at " + s.undock_soc + "%";
    return w && !w.inside ? "Off work until " + next(w) : w && (w.paused || w.parked) ? "Stays here until " + next(w) : "Stays here until you tap Let him live";
  }
  if (blind(s)) return s.state === "WAITING" ? "He stands still to be safe" : "He cannot see around him";
  if (!w || s.state !== "STOPPED") return "";
  return w.paused ? "Stopped until " + next(w) : !w.inside ? "Off work until " + next(w) : "Tap Let him live to start him";
}
function render(s) {
  st = s; walked(s); trickNote(s.tricks || {});
  const low = s.battery != null && s.battery <= 25 && !s.charging, busy = !!(s.home && s.home.active || s.dock && s.dock.run && s.dock.run.active), say = sentence(s);
  const lying = !!(s.charging || s.state === "REST" && s.info === "Taking a nap" || say === "On the charger" || say === "Lying down");
  if (window.twin) twin.st = { lying, info: s.info || "" };
  if (page() === "home" && online()) {
    const h = $("home");
    text($("say"), say); $("say").classList.toggle("long", say.length > 15);
    const bad = (s.alerts || []).filter(a => a.urgent && !a.over && a.id > readAlert).pop(); $("sub").classList.toggle("warn", !!bad);
    const bits = bad ? [bad.text] : [s.dry_run && "Test mode, he does not move", s.sim && "Simulation", why(s), low && "Battery is low", say === "Taking a nap" && "Wakes up when you say “Neo”", s.info !== say && own(s), !s.excited && s.mood && s.mood !== "calm" && "Feels " + s.mood].filter(Boolean);
    text($("sub"), bits.slice(0, 2).join(". ") || (s.auto && !s.pad ? "Press GO to drive him yourself" : "")); $("live").hidden = !!(s.auto || s.roam && !s.stay || s.track || busy || s.remote || going(s));
    const x = s.excited, md = $("mood"); md.hidden = !x; if (x) { md.style.setProperty("--lv", x[0] + "%"); md.setAttribute("aria-valuenow", x[0]); md.setAttribute("aria-valuetext", x[1]); text(md.lastElementChild, x[1]); }
    h.classList.toggle("low", low); h.classList.toggle("charging", !!s.charging); h.style.setProperty("--soc", s.battery == null ? 0 : s.battery);
    text($("bat"), s.battery == null ? "" : s.battery + "%"); $("bat").setAttribute("aria-label", "Battery " + (s.battery == null ? "unknown" : s.battery + "%"));
    $("tHome").classList.toggle("on", busy); text($("tHome").lastElementChild, busy ? "Cancel" : parked(s) ? "Undock" : "Charge"); $("tHome").classList.toggle("why", !busy && !!noCharge(s));
  }
  if (page() === "card") renderCard(s);
  if (page() === "more") renderMore(s, busy);
  if (page() === "control") {
    text($("cState"), say); const v = Math.hypot(s.cmd[0], s.cmd[1]);
    text($("cInfo"), [s.battery != null && s.battery + "%", s.state === "MANUAL" ? v.toFixed(1) + " m/s" : s.info !== say && own(s), s.state === "MANUAL" && (s.notes || []).join(" ")].filter(Boolean).join(", "));
    const back = (s.auto || s.track) && s.resume_in > 0 && (s.state === "WAITING" || s.state === "MANUAL");
    $("chip").hidden = !back; if (back) text($("chip").firstElementChild, "Goes on in " + Math.ceil(s.resume_in) + " s");
    $("noguard").hidden = s.guard;
  }
  if (page() === "map") { text($("mSay"), say); $("mEnd").hidden = !going(s); if (going(s)) text($("mSub"), s.goto.info || ""); $("wUndo").disabled = !s.walls; $("mHome").classList.toggle("on", busy); $("mHome").classList.toggle("why", !busy && !!noCharge(s)); text($("mHome").lastElementChild, busy ? "Cancel" : parked(s) ? "Undock" : "Go charge"); }
  const last = (s.alerts || []).slice(-1)[0];
  if (last && last.id < readAlert) { readAlert = 0; store("read", 0); }      // he was restarted: his alerts count from 1 again
  if (last && last.id !== seenAlert) { const fresh = s.alerts.filter(a => a.id > seenAlert); if (fresh.length) { toast((fresh.filter(a => a.urgent && !a.over).pop() || last).text + (fresh.length > 1 ? " (and " + (fresh.length - 1) + " more)" : "")); buzz([80, 60, 80]); if (page() !== "more") news(true); } seenAlert = last.id; store("alert", seenAlert); }
  if (sheetFor) fillSheet();
}
function news(on) { $("toMore").classList.toggle("news", on); $("toMore").setAttribute("aria-label", on ? "More, new alert" : "More"); }
const FAIL = { empty: "The dispenser is empty", exit_blocked: "Something is in front of the slot", unreachable: "The dispenser does not answer", timeout: "The dispenser did not finish", busy: "The dispenser is busy", restarted: "The dispenser had no power for a moment. Check its cable", no_card_out: "A card is stuck. Open the dispenser and take it out" };
function renderCard(s) {
  const c = s.card, p = c && c.phase, d = c && c.device || {}, L = c && c.last, on = !!(c && c.online), empty = d.cards_available === false;
  const [t, u, out] = !c ? ["No dispenser", "No card dispenser is connected", 105] : !on ? ["Dispenser is offline", "Is it switched on and in the Wi-Fi?", 105]
    : p === "waiting_take" ? ["Take a card", "He waits until somebody takes it", 0] : c.wifi ? ["One moment", "The dispenser changes its Wi-Fi", 105] : p !== "idle" ? ["Here it comes", "One moment", 45]
    : L && L.result && L.result !== "success" ? ["That did not work", FAIL[L.result] || "The dispenser has a problem (" + L.result + ")", 105] : empty ? ["No cards left", "Fill the dispenser", 105]
    : L && L.taken === true ? ["Card taken", "Ready for the next one", 60] : L && L.taken === false ? ["Nobody took it", "The card may still be in the slot", 0] : ["Give a card", "Ready", 60];
  text($("cSay"), t); $("cSay").classList.toggle("long", t.length > 15); text($("cSub"), u); $("card").classList.toggle("off", !on || empty); $("card").style.setProperty("--out", out + "%"); $("cMore").disabled = !on || p !== "idle" || empty || !!(c && c.wifi);
}
function renderAlerts(s) {
  const rank = q => q.over ? 2 : q.urgent ? 0 : 1, a = (s.alerts || []).slice(-15).reverse().sort((x, y) => rank(x) - rank(y)), key = a.map(q => q.id + (q.over ? "o" : "")).join() + (s.push_key ? 1 : 0), box = $("alerts");
  if (box.dataset.key !== key) {
    box.dataset.key = key; box.textContent = "";
    if (!a.length) { const p = document.createElement("p"); p.className = "mut"; p.textContent = "Nothing to report"; box.append(p); }
    for (const q of a) { const d = document.createElement("div"), b = document.createElement("span"), t = document.createElement("time"); d.className = "alert" + (q.over ? " over" : q.urgent ? " urgent" : ""); b.textContent = q.text;
      t.textContent = new Date(q.t * 1000).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit" }) + (q.over ? ", solved" : ""); d.append(b, t); box.append(d); }
  }
  const on = !!s.push_key && store("push") === s.push_key; $("push").hidden = !s.push_key || on; $("pushTest").hidden = !on;
}
function placeAlerts() {                                               // on top while something is wrong. Only when the page opens: nothing jumps under a finger
  const a = st && st.alerts || []; if (a.some(q => !q.over)) $("more").querySelector("h1").after($("news")); else $("work").after($("news"));
  if (a.length) { readAlert = a[a.length - 1].id; store("read", readAlert); }
}
const line = (id, name, sub) => { const t = $(id).querySelector(".tx"); text(t.firstElementChild, name); if (sub !== undefined) text(t.lastElementChild, sub); };
let sliding = 0;
function renderWork(s) {
  const w = s.work;
  $("work").hidden = !w; if (!w) return;
  document.querySelectorAll("#wMode button").forEach(b => { const on = b.dataset.m === w.mode; b.classList.toggle("on", on); b.setAttribute("aria-checked", on); });
  $("wHours").hidden = w.mode !== "auto";
  for (const [id, k] of [["wFrom", "from"], ["wTo", "to"]]) if ($("wSave").hidden) $(id).value = w[k];
  text($("wInfo"), w.mode !== "auto" ? "He only walks when somebody tells him to" : w.parked && w.inside ? "Sent to the charger. He starts again at " + next(w) + ", or when you tap Let him live"
    : w.paused ? s.pad ? "Paused by STOP. He starts again at " + next(w) + ", or when you tap Let him live" : "Paused by STOP. Tap Let him live to go on. By himself he only starts from the charger, at " + next(w)
    : w.inside && !s.roam && !s.pad ? "Working hours are on, but by himself he only starts from the charger. Tap Let him live to start him here" : w.inside ? "Working until " + w.to + ". He charges in between when the battery is low" : "Off work until " + next(w));
}
const work = b => post("/api/work", { tz: -new Date().getTimezoneOffset(), ...b });       // the robot's own clock is set to another country
document.querySelectorAll("#wMode button").forEach(b => b.onclick = () => {
  if (b.dataset.m !== "auto") return work({ mode: "manual" });
  ask("Switch to Automatic? Neo gets off the charger and walks around by himself during working hours, every day, also when nobody is next to him. Is his area free of cars, stairs and cables?", "Switch on", () => work({ mode: "auto" }));
});
$("wFrom").oninput = $("wTo").oninput = () => { $("wSave").hidden = false; };              // both times together: one alone can mean "now"
$("wSave").onclick = async () => { const from = $("wFrom").value, to = $("wTo").value; if (!from || !to) return; const j = await work({ from, to }); if (j && j.ok) $("wSave").hidden = true; };
function renderMore(s, busy) {
  renderAlerts(s); renderWork(s); $("sLive").checked = !!(s.auto || s.roam && !s.stay);
  if (performance.now() - sliding > 1500) for (const [r, v, k] of [["sAuto", "vAuto", "auto_speed"], ["sMan", "vMan", "manual_speed"]]) { $(r).max = s.max_speed; $(r).value = s[k]; text($(v), s[k].toFixed(2) + " m/s"); }
  $("guard").checked = s.guard; $("sPlay").checked = !!s.play; bigMoves(s.tricks || {}); $("camobs").checked = s.cam_obs;
  const k = s.cars || {}; $("cars").checked = !!k.on; $("carGo").hidden = !k.on || !(k.n || k.maybe);
  text($("carInfo"), !k.on ? "Off: he does not look for cars" : k.why || (k.n ? k.n + (k.n > 1 ? " cars" : " car") : "No car") + " on the map" + (k.maybe ? ", " + k.maybe + " not sure" : "") + (k.near == null ? "" : ". The nearest is " + k.near + " m away"));
  const c = s.cam, run = s.dock && s.dock.run, docking = !!(run && run.active);
  $("track").disabled = !(c && c.detector); $("track").classList.toggle("on", s.track); line("track", s.track ? "Stop following" : "Follow a person", s.track ? "He walks after somebody now" : c && c.detector ? "Whoever raises a hand" : "His camera is off");
  $("undock").hidden = !parked(s);
  text($("dockInfo"), (run ? docking ? run.info : run.result || run.phase : "Place Neo about 1.5 m in front of the tag, with room to turn."));
  $("dock").disabled = !docking && (busy || s.charging !== false || !!s.sim); line("dock", docking ? "Cancel docking" : "Dock from here", docking ? "" : s.pad ? "He is on the charger already" : busy ? "He is busy with the charger" : s.charging == null ? "No battery data yet" : "");
  $("shadow").disabled = docking || !!s.sim; line("shadow", s.dock && s.dock.shadow ? "Hide the dock tag" : "Show the dock tag");
  line("measure", s.measure && s.measure.active ? "Stop measuring" : "Measure how he moves", s.measure && s.measure.active ? s.measure.text : "Takes about 4 minutes");
  const L = s.links || {}, yn = v => v == null ? "unknown" : v ? "yes" : "no";
  const rows = [["State", s.state], ["LiDAR points", s.lidar || "none"], ["Free ahead", s.front == null ? "unknown" : s.front + " m"], ["Depth camera", !c ? "none" : c.fps + " fps, " + (c.people || 0) + " people"],
    ["Warmest leg motor", s.motors && s.motors.max != null ? s.motors.name + ", " + s.motors.max + " °C" : "unknown"], ["Battery current", s.battery_ma == null ? "unknown" : (s.battery_ma / 1000).toFixed(1) + " A"],
    ["Internet", yn(L.internet)], ["Speech server", L.stt == null ? "not set up" : yn(L.stt)], ["Card dispenser", s.card ? (s.card.online ? "online" : "offline") : "none"], ["Command", s.cmd.map(v => v.toFixed(2)).join(" / ")],
    ["Motion service", s.motion_mode || "unknown"], ["Loop", s.loop_ms + " ms"]];
  const dl = $("diag"); if (dl.childElementCount !== rows.length * 2) { dl.textContent = ""; for (const r of rows) dl.append(document.createElement("dt"), document.createElement("dd")); }
  rows.forEach((r, i) => { text(dl.children[2 * i], r[0]); text(dl.children[2 * i + 1], String(r[1])); });
  text($("events"), (s.events || []).slice().reverse().join("\n"));
}

// ---------------------------------------------------------------- pages and views
function show(p) {
  release(); talkEnd(); closeSheet(); body.dataset.page = p; $("control").style.display = "";
  if (p === "more") { $("eng").open = false; placeAlerts(); news(false); $("more").scrollTop = 0; }
  if (p === "more" || p === "faces") people();              // faces.js
  if (p === "talk") talkPage();
  views(); keepAwake(); if (st) render(st); connection();
}
let main = store("view") === "front" ? "front" : "scene";
const pip = () => main === "front" ? "scene" : "front";
function views() {                                       // only the picture on screen is streamed
  const live = page() === "control" && !document.hidden;
  for (const v of ["scene", "front"]) { const e = $("v-" + v); e.classList.toggle("main", v === main); e.classList.toggle("pip", v !== main); }
  const e = $("v-front"), img = e.querySelector("img");
  const src = innerHeight > innerWidth ? "/both?tall" : "/both?wide";         // both cameras as one picture, tall or wide
  if (live && img.dataset.on !== src) { img.dataset.on = src; eye.map = null; if (far) shots(img, src); else img.src = src + "&t=" + Date.now(); }
  if (!live && img.dataset.on) { delete img.dataset.on; img.src = "data:,"; e.classList.remove("none"); }
  document.querySelectorAll("#seg button").forEach(b => b.classList.toggle("on", b.dataset.v === main));
  $("fit").hidden = main !== "front"; stage(); place();
}
// The camera picture: fills the screen, or shows its full width. A finger moves it, two fingers make it bigger.
let far = false, shotRun = 0;
async function shots(img, src) {                         // over the internet: one picture after the other, always the newest. A stream would pile up on the way
  const run = ++shotRun; let n = -1, old = "", bad = 0;
  while (run === shotRun && far && img.dataset.on === src) {
    const c = new AbortController(), h = setTimeout(() => c.abort(), 5000); let b = null;
    try { const r = await fetch("/shot?" + src.split("?")[1] + "&n=" + n, { cache: "no-store", signal: c.signal }); if (r.ok) { n = r.headers.get("X-N") || -1; b = await r.blob(); } } catch (_) { } finally { clearTimeout(h); }
    if (run !== shotRun || img.dataset.on !== src) break;
    if (b) { const u = URL.createObjectURL(b); bad = 0; img.src = u; if (old) URL.revokeObjectURL(old); old = u; }
    else { if (++bad === 3) $("v-front").classList.add("none"); await new Promise(r => setTimeout(r, 700)); }      // no picture is better than an old one
  }
  if (old) setTimeout(() => URL.revokeObjectURL(old), 1000);
}
const eye = { full: store("full") === "1", x: .5, y: .35, z: 1, map: null, busy: false, r: null };
function place() {
  const e = $("v-front"), img = e.querySelector("img"), w = e.clientWidth, h = e.clientHeight, a = img.naturalWidth, b = img.naturalHeight, big = main === "front";
  text($("fit"), eye.full ? "Fill screen" : "Full width"); if (!w || !a || !img.dataset.on) return;
  const s = (big && eye.full ? Math.min(w / a, h / b) : Math.max(w / a, h / b)) * (big ? eye.z : 1), iw = a * s, ih = b * s;
  const at = (room, k) => room >= 0 ? room / 2 : room * k, l = at(w - iw, big ? eye.x : .5), t = at(h - ih, big ? eye.y : .5);
  Object.assign(img.style, { width: iw + "px", height: ih + "px", left: l + "px", top: t + "px" }); eye.r = { l, t, w: iw, h: ih, mx: iw - w, my: ih - h };
  if (eye.d) named(eye.d);
}
function spot(m, az, el) {                               // a direction -> where in the picture, 0..1
  const v = (m.top - el) / (m.top - m.bottom); if (v > .99) return null;
  const y = Math.max(.02, v), L = az < 0 ? m.left : m.right, half = L[Math.min(L.length - 1, Math.max(0, Math.round(y * (L.length - 1))))], a = Math.abs(az); if (a > half) return null;
  let lo = 0, hi = 1; for (let i = 0; i < 14; i++) { const u = (lo + hi) / 2; m.middle * u + (half - m.middle) * u * u * u < a ? lo = u : hi = u; }
  return [.5 + (az < 0 ? -lo : lo) / 2, y];
}
const CALL = { person: "Person", robot: "Robot", table: "Table", chair: "Chair", sofa: "Sofa", plant: "Plant", screen: "Screen", bag: "Bag", fridge: "Fridge", animal: "Animal", car: "Car" };
async function named(d) {                                // names in the picture: the same list as in the map
  const box = $("names"), img = $("v-front").querySelector("img"); eye.d = d; const on = main === "front" && page() === "control" && img.dataset.on && img.naturalWidth && !$("v-front").classList.contains("none");
  if (on && !eye.map && !eye.busy) { eye.busy = true; const src = img.dataset.on; const m = await call("/api/view.json?" + src.split("?")[1], undefined, 1500); if (m && m.left && img.dataset.on === src) eye.map = m; setTimeout(() => eye.busy = false, 1000); }
  const put = [], L = on ? ["seg", "fit", "v-scene", "move", "turn", "stop"].map(i => $(i).getBoundingClientRect()) : [];     // not under a button
  if (on && eye.map && eye.r) for (const [k, n, az, el] of [...(d.names || [])].sort((a, b) => (b[0] === "person") - (a[0] === "person"))) {
    const p = spot(eye.map, az, el); if (!p || put.length > 7 || !CALL[k]) continue; const x = eye.r.l + p[0] * eye.r.w; let y = Math.max(eye.r.t + p[1] * eye.r.h, 30);
    const under = L.find(q => x > q.left - 34 && x < q.right + 34 && y > q.top && y < q.bottom + 28); if (under) { if (k !== "person" || under.top > innerHeight / 2) continue; y = under.bottom + 32; }
    if (x < 30 || x > innerWidth - 30 || y > innerHeight - 20 || put.some(q => Math.abs(q[1] - x) < 74 && Math.abs(q[2] - y) < 28)) continue; put.push([n || CALL[k], x, y, k]); }
  while (box.childElementCount < put.length) box.append(document.createElement("span"));
  [...box.children].forEach((e, i) => { const q = put[i]; e.hidden = !q; if (q) { text(e, q[0]); e.className = q[3] === "person" ? "p" : ""; e.style.transform = `translate(${q[1].toFixed(1)}px,${q[2].toFixed(1)}px) translate(-50%,-100%)`; } });
}
$("fit").onclick = () => { eye.full = !eye.full; eye.x = .5; eye.y = .35; eye.z = 1; store("full", eye.full ? "1" : "0"); place(); };
{ const e = $("v-front"), P = new Map(), in01 = v => Math.max(0, Math.min(1, v)), gap = () => { const [a, b] = [...P.values()]; return Math.hypot(a[0] - b[0], a[1] - b[1]); };
  e.addEventListener("pointerdown", q => { if (main !== "front") return; P.set(q.pointerId, [q.clientX, q.clientY]); try { e.setPointerCapture(q.pointerId); } catch (_) { } });
  e.addEventListener("pointermove", q => { const o = P.get(q.pointerId); if (!o || !eye.r) return; const was = P.size === 2 ? gap() : 0; P.set(q.pointerId, [q.clientX, q.clientY]);
    if (P.size === 2) eye.z = Math.max(1, Math.min(4, eye.z * gap() / Math.max(was, 1)));
    else { if (eye.r.mx > 0) eye.x = in01(eye.x - (q.clientX - o[0]) / eye.r.mx); if (eye.r.my > 0) eye.y = in01(eye.y - (q.clientY - o[1]) / eye.r.my); } place(); });
  for (const n of ["pointerup", "pointercancel"]) e.addEventListener(n, q => P.delete(q.pointerId));
  e.addEventListener("wheel", q => { if (main !== "front") return; eye.z = Math.max(1, Math.min(4, eye.z * (q.deltaY < 0 ? 1.12 : 1 / 1.12))); place(); }, { passive: true }); }
function pick(v) { if (v === main) return; main = v; store("view", main); views(); if (st) render(st); }
{ const e = $("v-front"), img = e.querySelector("img");
  img.onload = () => { if (img.dataset.on) { e.classList.remove("none"); place(); } };
  img.onerror = () => { if (!img.dataset.on) return; e.classList.add("none"); delete img.dataset.on; setTimeout(views, 3000); }; }
document.querySelectorAll("#seg button").forEach(b => b.onclick = () => pick(b.dataset.v));
document.querySelectorAll(".view").forEach(e => e.onclick = () => { if (e.classList.contains("pip")) pick(e.id.slice(2)); });

// ---------------------------------------------------------------- Neo in 3D (twin.js)
function stage() {
  const t = window.twin, p = page(); $("v-scene").classList.toggle("none", !t); body.classList.toggle("three", !!t); if (!t) return;
  t.tagBox = $("tags"); t.onTap = tapped; flag();
  if (document.hidden) t.show(null); else if (p === "home") t.show("home", $("gHome")); else if (p === "map") t.show("map", $("gMap")); else if (p === "control") t.show(main === "scene" ? "drive" : "pip", $("v-scene")); else t.show(null);
}
addEventListener("twin", () => { stage(); if (st) render(st); around(); });
function greeted(hi) {                                   // whom he greets by name, for the few seconds that he tells about it
  lastHi = hi; const on = window.twin ? window.twin.meet(hi) : false; $("home").classList.toggle("meets", on); $("hi").hidden = !on; if (on || !hi) text($("hi"), on ? hi.name : "");
}
let lastHi = null;
async function around() {
  const t = window.twin, p = page(), all = p === "map" || p === "control";
  if ((all || p === "home") && !document.hidden) {
    const d = await call("/api/scene.json?" + (all ? "have=" + (t ? t.key : 0) : "me=1"), undefined, 1500);
    if (d && all) { if (t) t.set(d); named(d); } else if (d && t) t.d = { ...t.d, q: d.q, state: d.state }, t.v = st ? Math.hypot(st.cmd[0], st.cmd[1]) : 0, t.w = st ? Math.abs(st.cmd[2]) : 0;
    if (p === "home" && page() === "home") greeted(d ? d.hi : online() ? lastHi : null);
    if (d && p === "map" && page() === "map") {
      $("nomap").hidden = !!(t && t.key); const c = d.charger, n = (d.people || []).filter(p => !p.robot).length, m = c && d.pose ? Math.hypot(c[0] - d.pose[0], c[1] - d.pose[1]) : null;
      if (t && t.key && !store("tapmap")) { store("tapmap", 1); toast("Tap the floor to send Neo there"); }
      text($("mSub"), going(st) ? st.goto.info || "" : n ? n === 1 ? "He sees 1 person" : "He sees " + n + " people" : m == null ? t && t.key ? "He has not found his charger yet" : "" : st && st.charging || m < .5 ? "At his charger" : m < 1.5 ? "About 1 metre from his charger" : Math.round(m) + " metres from his charger");
    }
  }
  setTimeout(around, all ? 130 : 200);
}
async function keepAwake() {
  try { if (page() === "control" && !document.hidden) { if (!wake && navigator.wakeLock) { wake = await navigator.wakeLock.request("screen"); wake.onrelease = () => wake = null; } } else if (wake) wake.release(); } catch (_) { }
}

// ---------------------------------------------------------------- joysticks
const joy = { x: 0, y: 0, t: 0 }, sticks = []; let moved = false, sending = false, clk = NaN, joyN = 0, lateT = -1e9;
const joyPage = Math.random().toString(36).slice(2) + Date.now().toString(36);      // he refuses commands of this page that come late or in the wrong order
function stick(el, turn) {
  const knob = el.firstElementChild; let id = null;
  const set = e => { const r = el.getBoundingClientRect(), R = r.width / 2 - 24; let dx = (e.clientX - r.left - r.width / 2) / R, dy = turn ? 0 : (e.clientY - r.top - r.height / 2) / R;
    const n = Math.hypot(dx, dy); if (n > 1) { dx /= n; dy /= n; } knob.style.transform = `translate(${dx * R}px,${dy * R}px)`;
    el.style.setProperty("--dir", Math.atan2(dx, -dy) * 57.3 + "deg"); el.classList.toggle("go", Math.hypot(dx, dy) > .12);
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
  const a = await call("/api/joy", { vx: on ? joy.y : 0, vy: on ? -joy.x : 0, wz: on ? -joy.t : 0, at: clk + performance.now() / 1000 || 0, n: ++joyN, page: joyPage }, 400);
  if (a && a.late && on && performance.now() - lateT > 5000) { lateT = performance.now(); toast("The connection is too slow to drive"); }
  sending = false;
}, 100);

// ---------------------------------------------------------------- STOP
let stopping = false;
async function stop() {
  release(); moved = false; buzz(120); closeSheet(); if (sent) { sent.off = true; sent = null; flag(); }
  if (stopping) return;
  stopping = true;
  for (let k = 0; k < 8; k++) {
    const j = await call("/api/stop", {}, 700);
    if (j && j.ok) { stopping = false; toast("Stopped"); if (j.status) render(j.status); return; }
    $("lost").hidden = false; $("lost").classList.add("unsure"); text($("lost"), "STOP not confirmed. Use the remote.");
    await new Promise(r => setTimeout(r, 250));
  }
  setTimeout(() => stopping = false, 4000);
}
$("stop").addEventListener("pointerdown", e => { e.preventDefault(); stop(); });
$("stop").onclick = e => { if (e.detail === 0) stop(); };          // keyboard and screen reader

// ---------------------------------------------------------------- sheets
const busyNow = () => st && (st.home && st.home.active || st.dock && st.dock.run && st.dock.run.active);
const act = n => () => post("/api/action", { name: n });
const ges = n => () => { if (!lies()) post("/api/gesture", { name: n }); };
const untried = (n, q) => () => { if (!lies()) ask(q + " Nobody has tried this one on Neo. Stand beside him with the remote. He needs 0.8 m of free space, measured from his middle. STOP may not end it at once: it can run on for up to 17 seconds.", "Start", act(n)); };      // STOP: see HALT_S in wander.py
const TRY = {                                            // moves he has never made: once, with the owner beside him, before he may do them by himself
  rear: ["Rear legs", "He stands up on his rear legs for 4 seconds. The dispenser pulls him backwards, and if he falls he reaches 1.1 m from where his middle was: clear what can break. He starts with 0.8 m free, and everybody 3 m away."],
  front: ["Front legs", "He stands on his front legs for 3 seconds, upside down: cards can fall out, and he can fall on the dispenser. It is hard work for his front right leg. Try this one last. If he falls he reaches about 1.1 m: clear what can break. He starts with 0.8 m free, and everybody 3 m away."],
  pounce: ["Leap", "He leaps forward. STOP cannot end it once he has begun, and nobody has measured how far he goes. He starts with only 0.8 m free, and can land in what stands ahead: clear more than that. Everybody 3 m away."],
  classic: ["Classic walk", "He walks forward for 4 seconds in another way. He starts with 0.8 m free. You beside him, not in front."],
  bound: ["Bound", "He bounds forward for 4 seconds. He starts with 0.8 m free. You beside him, not in front."],
  jump: ["Jump", "He jumps forward for 4 seconds, hard on his front legs. He starts with 0.8 m free. You beside him, not in front."] };
const attempt = (k, t) => () => { if (!lies()) ask(t[1] + " Soft floor that does not slip. Press STOP first, and keep the remote in your hand.", "Start", () => post("/api/tricks", { try: k })); };
let noted;
function trickNote(t) {                                  // on every page, and each time: why he did not do it, or how it went
  const k = (t.n || 0) + (t.note || ""); if (noted !== undefined && t.note && k !== noted) toast(t.note); noted = k;
}
function bigMoves(t) {
  for (const [i, [n, ...need]] of Object.entries(SWITCH)) { const e = $(i), ok = !need.length || need.some(k => (t.tried || []).includes(k)); e.checked = !!t[n]; e.disabled = !ok && !t[n];
    const m = e.parentElement.querySelector("small"); if (!m.dataset.t) m.dataset.t = m.textContent; text(m, ok ? m.dataset.t : "First try it: Drive, the paw button, Big moves"); }
}
const PARTY = { classic: "Hello, a wild dance on the spot, cross step and heart, with changing lights.", disco: "His first ready dance with flashing lights. Not tried on Neo yet: stand beside him with the remote.", show: "Hello, his second ready dance and a heart. Not tried on Neo yet: stand beside him with the remote.", chill: "Slow leaning, a stretch and a heart, with blue light." };
const MENU = {
  Party: () => [["Party"], ...(st.party || []).map(([k, name, secs, room]) => [name, () => ask(PARTY[k] + " About " + secs + " seconds. He needs " + room + " m of free space all around him.", "Start", () => post("/api/party", { on: true, mode: k }))])],
  Neo: () => [["Tricks"], ["Hello", act("hello")], ["Stretch", act("stretch")], ["Heart", act("heart")], ["Party", party], ["Play a game", () => { if (!lies()) ask("Play with him? Stand 1 to 2 m in front of him, so that he sees you from the knees up. Raise one hand, or both: he leans the same way. After a few of those he shows poses, and you copy them. Wave, and he waves back.", "Play", () => post("/api/play", { now: true })); }], ["Gestures"], ["Nod", ges("nod")], ["Shake head", ges("shake")], ["Tilt head", ges("tilt")], ["Look around", ges("look")], ["Wiggle", ges("wiggle")], ["Bow", ges("bow")], ["Sit like a dog", ges("sitdog")],
    ["Ready moves, not tried yet"], ["Dance 1", untried("dance", "Dance 1?")], ["Dance 2", untried("dance2", "Dance 2?")], ["Happy", untried("content", "Happy?")], ["Paws together", untried("scrape", "Paws together? He may lift his front legs.")], ["Big moves, first beside him"], ...Object.entries(TRY).map(([k, t]) => [t[0], attempt(k, t)]), ["Neo"], ["Lie down", act("sit")], ["Stand up", act("stand")], ...(parked(st) ? [["Get off the charger", getOff]] : []),
    ["Give card", card, false, st.card && st.card.online ? "" : "The card dispenser does not answer"],
    ["Who leads"], ["You drive", () => post("/api/auto", { on: false }), !st.auto && !st.track], ["Let him live", () => post("/api/auto", { on: true }), st.auto], ["Follow", follow, st.track, st.cam && st.cam.detector ? "" : "His camera is off, so he cannot follow"],
    ...(parked(st) ? [] : [[busyNow() ? "Cancel charging" : "Go charge", goHome, busyNow(), busyNow() ? "" : noCharge(st)]])] };
const MOVES = ["Tricks", "Party", "Gestures", "Ready moves, not tried yet", "Big moves, first beside him"];
function fillSheet() {
  const items = MENU[sheetFor](), blocked = busyNow(), key = sheetFor + blocked + JSON.stringify(items.map(i => [i[0], !!i[2], !!i[3]])), e = $("sheet");
  if (e.dataset.key === key) return;
  e.dataset.key = key; e.textContent = ""; let part = "";
  for (const [n, f, on, off] of items) {
    if (!f) { part = n; const h = document.createElement("h3"); h.textContent = (n === "Tricks" || n === "Party") && blocked ? "Busy with the charger: cancel that first" : n; e.append(h); continue; }
    const b = document.createElement("button"); b.textContent = n; b.className = on ? "on" : off ? "why" : ""; b.disabled = blocked && MOVES.includes(part); b.onclick = () => { closeSheet(); if (off) toast(off); else f(); }; e.append(b); }
}
function openSheet(n) { if (!st) return; release(); closeSheet(); sheetFor = n; $("sheet").dataset.key = ""; fillSheet(); $("sheet").hidden = $("shade").hidden = false; }
// A question instead of confirm(): that one freezes the page, and STOP with it. STOP, another page or a tap beside it: the answer is no, and yes does nothing any more.
let asking = null, askedFrom = null;
function ask(q, yes, f, no, not) {                       // no: what to do when the answer is not yes
  release(); closeSheet();
  const me = asking = { t: performance.now(), no }, e = $("sheet"), p = document.createElement("p"), n = document.createElement("button"), y = document.createElement("button");
  askedFrom = document.activeElement; e.dataset.key = ""; e.textContent = ""; e.className = "q"; p.id = "q"; p.textContent = q; e.setAttribute("aria-labelledby", "q");
  n.textContent = not || "Not now"; n.onclick = beside; y.textContent = yes; y.className = "on"; y.onclick = () => { if (asking !== me || performance.now() - me.t < 500) return; me.no = null; closeSheet(); f(); };        // it comes up under the finger: a double tap is no answer
  e.append(p, n, y); e.hidden = $("shade").hidden = false; n.focus();
}
function closeSheet() {
  sheetFor = null; const e = $("sheet"); e.hidden = $("shade").hidden = true;
  if (asking) { const no = asking.no; asking = null; if (no) no(); e.className = ""; e.textContent = ""; e.removeAttribute("aria-labelledby"); if (askedFrom && askedFrom.focus) askedFrom.focus({ preventScroll: true }); askedFrom = null; }
}
addEventListener("keydown", e => { if (e.key === "Escape") closeSheet(); });
const beside = () => { if (!asking || performance.now() - asking.t > 500) closeSheet(); };      // nor is the tap that opened it
$("shade").onclick = beside; $("bAct").onclick = () => openSheet("Neo");

// ---------------------------------------------------------------- tap the map, he walks there
let picked = null, sent = null, walking = false;         // tapped, not answered yet; on its way to him; he was walking there a moment ago
function going(s) { return !!(s && s.goto && !["there", "failed"].includes(s.goto.phase)); }
function flag() { if (window.twin && twin.flag) twin.flag(picked || sent || (going(st) ? st.goto : null)); }
function tapped(x, y) {
  if (!st || !online()) return;
  ask((going(st) ? "Walk here instead?" : "Walk here?") + " He goes by himself. STOP, the joystick or the remote ends it.", "Go", () => walk(x, y), () => { picked = null; $("shade").className = ""; flag(); }, "Cancel");
  picked = { x, y }; $("shade").className = "map"; flag();
}
async function walk(x, y) {
  picked = null; $("shade").className = ""; const me = sent = { x: +x.toFixed(2), y: +y.toFixed(2), was: JSON.stringify(st.goto || null), t: performance.now() + 4000 }; flag();
  const j = await post("/api/goto", { x: me.x, y: me.y }); me.t = performance.now();
  if (me.off) call("/api/goto", { on: false });           // STOP came while it was on its way: it must not start him afterwards
  if (sent === me && !(j && j.ok)) sent = null; flag();
}
function walked(s) {                                     // did he arrive? An answer from before he was sent does not count
  const g = s.goto || null; if (sent) { if (JSON.stringify(g) === sent.was && performance.now() - sent.t < 1500) return; sent = null; walking = true; }
  const on = going(s); if (walking && !on && g) toast(g.phase === "there" ? "He is there" : g.info || "He could not get there"); walking = on; flag();
}
$("mEnd").onclick = () => post("/api/goto", { on: false });

// ---------------------------------------------------------------- buttons
const parked = s => !!(s.pad || s.charging) && !busyNow();
const noCharge = s => parked(s) ? "" : s.charging || s.pad ? "He is on the charger already" : s.charging == null ? "No battery data yet. Try again in a moment"
  : !s.home || !s.home.known ? "He does not know where his charger is yet. Drive him in front of it, then More, Dock from here" : "";
function lies() {                                                      // true: it cannot be done lying, and he offers to stand up
  if (!st.lying) return false;
  if (st.pad) toast("He is on the charger. Get him off first: More, Get off the charger"); else ask("He is lying down. Stand him up first?", "Stand him up", act("stand"));
  return true;
}
function goHome() {
  if (busyNow()) return post("/api/home", { on: false });
  if (parked(st)) return getOff();
  if (noCharge(st)) return toast(noCharge(st));
  if (lies()) return;
  ask("Send him to the charger? He walks there by himself. STOP, the joystick or the remote cancels.", "Go charge", () => post("/api/home", { on: true }));
}
function follow() { if (st.track) return post("/api/track", { on: false }); ask("Follow somebody? He walks after the person who raises a hand. STOP, the joystick or the remote ends it.", "Follow", () => post("/api/track", { on: true })); }
function party() { if (!lies()) openSheet("Party"); }
async function card() { buzz(40); const j = await post("/api/card"); if (j && j.ok && page() !== "card") toast("Card is coming"); }
$("live").onclick = () => post("/api/auto", { on: true });
$("sLive").onchange = e => post("/api/auto", { on: e.target.checked });
$("tHome").onclick = $("mHome").onclick = goHome; $("tParty").onclick = party; $("cMore").onclick = card;
$("tCard").onclick = () => { show("card"); const c = st && st.card; if (c && c.online && c.phase === "idle" && (c.device || {}).cards_available !== false) card(); };
$("tTalk").onclick = () => show("talk"); $("toMap").onclick = () => show("map"); $("toMore").onclick = () => show("more"); $("mView").onclick = () => window.twin && twin.turnBack();
$("go").onclick = () => show("control"); $("again").onclick = () => { buzz(20); call("/api/status", undefined, 3000).then(j => { if (j && j.status && j.status.state) { okT = performance.now(); render(j.status); connection(); } else toast("Still no answer"); }); };
document.querySelectorAll(".back").forEach(b => b.onclick = () => show("home"));
$("qHello").onclick = $("cHello").onclick = act("hello"); $("qLie").onclick = act("sit"); $("qStretch").onclick = act("stretch"); $("qCome").onclick = () => voice("come here");
$("chip").lastElementChild.onclick = () => post("/api/auto", { on: false }).then(() => st && st.track && post("/api/track", { on: false }));
$("wAdd").onclick = async () => { const r = await post("/api/wall", {}); if (r && r.ok) toast("Neo will not go past here"); };
$("wUndo").onclick = () => post("/api/wall", { undo: true });
$("mClear").onclick = () => { ask("Clear the map? Neo has to learn the room and the charger again.", "Clear map", () => post("/api/map/reset")); };
$("guard").onchange = e => { if (e.target.checked) return post("/api/guard", { on: true }); e.target.checked = true; ask("Switch the guard off? Then you can drive Neo into people and things.", "Switch off", () => post("/api/guard", { on: false })); };
const SWITCH = { tOn: ["on"], tSit: ["sit"], tLegs: ["legs", "rear", "front"], tPounce: ["pounce", "pounce"], tGaits: ["gaits", "classic", "bound", "jump"] };
for (const [i, [n]] of Object.entries(SWITCH)) $(i).onchange = e => post("/api/tricks", { [n]: e.target.checked });
$("cars").onchange = e => { if (e.target.checked) return post("/api/cars", { on: true }); e.target.checked = true; ask("Are there really no cars here? Neo stops looking for them and may walk into one.", "No cars here", () => post("/api/cars", { on: false })); };
$("carGo").onclick = () => ask("Forget the cars? Neo knows about none until he has seen them again. Stay next to him.", "Forget", () => post("/api/cars", { forget: true }));
$("sPlay").onchange = e => post("/api/play", { on: e.target.checked });
$("camobs").onchange = e => post("/api/camobs", { on: e.target.checked });
for (const [r, v, k] of [["sAuto", "vAuto", "auto"], ["sMan", "vMan", "manual"]]) { $(r).oninput = e => { sliding = performance.now(); text($(v), (+e.target.value).toFixed(2) + " m/s"); }; $(r).onchange = e => post("/api/speed", { [k]: +e.target.value }); }
$("track").onclick = follow;
$("dock").onclick = () => { if (st.dock.run && st.dock.run.active) return post("/api/dock", { on: false });
  ask("Start docking? Neo may turn a full circle and move up to 25 cm to make room, then it sidesteps up to 90 cm, walks straight in and lies down. Keep the area clear. It carries on if the app closes. STOP, the joystick or the remote cancels.", "Dock", () => post("/api/dock", { on: true, target_cm: 40 })); };
function getOff() { ask("Get off the charger? Neo stands up and walks 1 m straight back. He cannot see that floor well: is 1.5 m behind him free? STOP or the remote ends it.", "It is free", () => post("/api/undock", { sure: true })); }
$("undock").onclick = getOff;
$("shadow").onclick = () => post("/api/dock_shadow", { on: !(st.dock && st.dock.shadow) });
$("measure").onclick = () => { if (st.measure && st.measure.active) return post("/api/measure", { on: false });
  ask("Walk Neo to about 1.6 m in front of the tag, facing it, with 60 cm free on both sides. It makes short moves for about 4 minutes. STOP or the remote ends it.", "Start", () => post("/api/measure", { on: true })); };
async function voice(t) {
  said(t); tell("One moment");
  const j = await post("/api/voice", { text: /neo|нео/i.test(t) ? t : "Neo, " + t }); if (!j) return tell("No answer");
  tell(j.ok ? j.command ? "On it" : "He doesn’t know that" : "That did not work", j.ok && !j.command ? "Try: stretch, come here, sit" : j.error || "");
}
$("type").onsubmit = e => { e.preventDefault(); const t = $("typed").value.trim(); if (!t) return; $("typed").value = ""; $("typed").blur(); voice(t); };

// ---------------------------------------------------------------- hold to talk
const canTalk = () => !!(window.isSecureContext && navigator.mediaDevices && window.MediaRecorder);
const said = t => text($("heard"), t ? "“" + t + "”" : ""), tell = (t, u) => { text($("tSay"), t); $("tSay").classList.toggle("long", t.length > 15); if (u !== undefined) text($("tSub"), u); };
function typing(on) { $("type").hidden = !on; $("heard").hidden = on; }
function talkPage() { said(""); typing(!canTalk()); $("mic").style.opacity = canTalk() ? "" : ".4"; tell(canTalk() ? "Announce" : "Tell Neo", canTalk() ? "Hold the microphone and speak. Neo plays your voice as loud as he can" : "Type a command for him"); wave(); }
$("keys").onclick = () => { typing($("type").hidden); if (!$("type").hidden) $("typed").focus(); };
async function wav16(blob) {          // whatever the phone records -> WAV, 16 kHz, mono, what the speech-to-text wants
  const o = new (window.OfflineAudioContext || window.webkitOfflineAudioContext)(1, 1, 16000), b = await new Promise(async (ok, no) => { const p = o.decodeAudioData(await blob.arrayBuffer(), ok, no); if (p) p.catch(no); });
  const n = b.length, v = new DataView(new ArrayBuffer(44 + n * 2)), ch = Array.from({ length: b.numberOfChannels }, (_, i) => b.getChannelData(i));
  [[0, "RIFF"], [8, "WAVEfmt "], [36, "data"]].forEach(([i, t]) => [...t].forEach((c, k) => v.setUint8(i + k, c.charCodeAt(0))));
  v.setUint32(4, 36 + n * 2, true); v.setUint32(16, 16, true); v.setUint16(20, 1, true); v.setUint16(22, 1, true); v.setUint32(24, 16000, true); v.setUint32(28, 32000, true); v.setUint16(32, 2, true); v.setUint16(34, 16, true); v.setUint32(40, n * 2, true);
  for (let i = 0; i < n; i++) v.setInt16(44 + i * 2, Math.max(-1, Math.min(1, ch.reduce((a, c) => a + c[i], 0) / ch.length)) * 32767, true);
  return v.buffer;
}
let rec = null, wantRec = false, ear = null, level = 0;
async function talkStart(b) {
  if (!canTalk()) {
    show("talk");
    if (!window.isSecureContext && st && st.https) ask("Phones only allow the microphone on the secure address. Open it? The first time the browser warns: choose Show details, then visit this website.", "Open it", () => { location.href = "https://" + location.hostname + ":" + st.https; });
    else toast("Talking needs the https address");
    return;
  }
  const onPage = page() === "talk"; wantRec = true; b.classList.add("rec"); buzz(30); if (onPage) { typing(false); said(""); tell("Listening", ""); }
  try {
    const s = await navigator.mediaDevices.getUserMedia({ audio: { echoCancellation: true, noiseSuppression: true } });
    if (!wantRec) { s.getTracks().forEach(t => t.stop()); return; }
    const parts = []; rec = new MediaRecorder(s); const type = rec.mimeType, r = rec, t0 = performance.now();
    try { const c = new (window.AudioContext || window.webkitAudioContext)(), a = c.createAnalyser(); a.fftSize = 512; c.createMediaStreamSource(s).connect(a); ear = { c, a, d: new Uint8Array(512) }; } catch (_) { ear = null; }
    r.ondataavailable = e => parts.push(e.data);
    r.onstop = async () => { s.getTracks().forEach(t => t.stop()); if (ear) { ear.c.close(); ear = null; } if (performance.now() - t0 < 350) { if (onPage) tell("Announce"); return toast("Hold the button while you talk"); }
      if (onPage) tell("One moment", "");
      const c = new AbortController(), h = setTimeout(() => c.abort(), 20000);
      try { const j = await (await fetch("/api/talk", { method: "POST", headers: { "Content-Type": "audio/wav" }, body: await wav16(new Blob(parts, { type })), signal: c.signal })).json();
        if (onPage) tell(j.ok ? "Neo says it" : "That did not work", j.ok ? "STOP ends it" : j.error); else toast(j.ok ? "Neo says it" : j.error); }
      catch (_) { if (onPage) tell("No answer from Neo"); else toast("No answer from Neo"); } finally { clearTimeout(h); } };
    r.start(); setTimeout(() => r.state === "recording" && talkEnd(), 30000);
  } catch (_) { toast("The microphone is not allowed"); if (onPage) tell("Announce"); talkEnd(); }
}
function talkEnd() { wantRec = false; document.querySelectorAll(".talk").forEach(b => b.classList.remove("rec")); if (rec && rec.state === "recording") rec.stop(); rec = null; }
document.querySelectorAll(".talk").forEach(b => { b.onpointerdown = e => { e.preventDefault(); talkStart(b); }; b.onpointerup = b.onpointercancel = talkEnd; });
let waveOn = false;
function wave(t = 0) {                                    // the O moves with the voice
  if (t === 0) { if (waveOn) return; waveOn = true; }
  if (page() !== "talk" || document.hidden) { waveOn = false; return; }
  const cv = $("voice"), g = cv.getContext("2d"), W = cv.clientWidth, k = Math.min(devicePixelRatio || 1, 2); if (cv.width !== Math.round(W * k)) cv.width = cv.height = Math.round(W * k);
  let v = 0; if (ear) { ear.a.getByteTimeDomainData(ear.d); for (const q of ear.d) v += (q - 128) ** 2; v = Math.min(1, Math.sqrt(v / 512) / 28); }
  level += (Math.max(v, wantRec ? .25 : .06) - level) * .18;
  const still = matchMedia("(prefers-reduced-motion:reduce)").matches, T = still ? 0 : t / 1000; g.setTransform(W * k / 300, 0, 0, W * k / 300, 0, 0); g.clearRect(0, 0, 300, 300);
  const c = g.createLinearGradient(30, 0, 270, 0); c.addColorStop(0, "#02FF02"); c.addColorStop(1, "#2AFFFF"); g.strokeStyle = c;
  for (const [amp, ph, n, w, o, glow] of [[11, 1.9, 7, 1.6, .55, 0], [9, 3.1, 6, 1.6, .75, 0], [6, .4, 5, 5, 1, 22]]) {
    g.beginPath();
    for (let i = 0; i < 240; i++) { const a = i / 120 * Math.PI, C = Math.cos(a), S = Math.sin(a), e = .35 + .65 * Math.abs(Math.sin(a * 1.5 + ph + T * .6));
      const r = 112 / Math.pow(Math.pow(Math.abs(C), 4.2) + Math.pow(Math.abs(S), 4.2), 1 / 4.2) + amp * 1.5 * level * e * (Math.sin(n * a + ph * 3 + T * 3) + .55 * Math.sin((n * 2 + 3) * a - ph * 2 - T * 4)); g.lineTo(150 + r * C, 150 + r * S); }
    g.closePath(); g.globalAlpha = o; g.lineWidth = w; g.shadowColor = "#17ffa0"; g.shadowBlur = glow * k; g.stroke(); if (glow) g.stroke();
  }
  g.globalAlpha = 1; g.shadowBlur = 0; requestAnimationFrame(wave);
}

// ---------------------------------------------------------------- phone things
$("pushTest").onclick = async () => { const j = await post("/api/push", { test: true }); toast(j && j.ok ? "Close the app now. The alert comes in 10 seconds." : (j && j.error) || "Neo does not answer"); };
$("push").onclick = async () => {
  if (!window.isSecureContext || !("PushManager" in window)) { location.href = "/setup"; return; }
  try {
    if (await Notification.requestPermission() !== "granted") return toast("Notifications are not allowed for this app");
    const w = await navigator.serviceWorker.ready, k = atob(st.push_key.replace(/-/g, "+").replace(/_/g, "/")), old = await w.pushManager.getSubscription(); if (old) await old.unsubscribe();
    const sub = await w.pushManager.subscribe({ userVisibleOnly: true, applicationServerKey: Uint8Array.from(k, c => c.charCodeAt(0)) });
    const j = await post("/api/push", sub.toJSON()); if (j && j.ok) { store("push", st.push_key); $("push").hidden = true; toast("This phone gets alerts now"); }
  } catch (_) { toast("Could not switch on alerts. Add the app to the home screen first."); }
};
document.addEventListener("visibilitychange", () => { release(); talkEnd(); views(); keepAwake(); if (!document.hidden) { okT = Math.max(okT, performance.now() - 1300); if (page() === "talk") wave(); } });
addEventListener("blur", release); addEventListener("resize", () => { release(); views(); }); addEventListener("contextmenu", e => { if (e.target.tagName !== "INPUT") e.preventDefault(); });
if ("serviceWorker" in navigator && window.isSecureContext) navigator.serviceWorker.register("/sw.js").catch(() => { });
show("home");
poll();
$("logout").onclick = async () => { const j = await call("/api/login", { out: true }); if (j && j.ok) { leaving = true; location.href = "/login"; } else toast("No answer from Neo"); };
