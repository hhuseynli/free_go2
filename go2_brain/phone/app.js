"use strict";
const $ = id => document.getElementById(id), body = document.body;
const SAY = { WANDER: "Exploring the room", LIFE: "Out and about", REST: "Having a rest", SHOW: "Showing off", GREET: "Meeting somebody", COME: "Coming to you",
  FOLLOW: "Following somebody", DOCK: "Getting onto the charger", HOME: "Going back to the charger", MANUAL: "You are driving", REMOTE: "The remote is driving",
  ACTION: "Doing a trick", MEASURE: "Measuring", WAITING: "Waiting", STOPPED: "Standing still" };
let st = null, okT = 0, sheetFor = null, seenAlert = +(store("alert") || 0), readAlert = +(store("read") || 0), wake = null;

function store(k, v) { try { if (v === undefined) return localStorage.getItem("neo." + k); localStorage.setItem("neo." + k, v); } catch (_) { return null; } }
function toast(t) { const e = $("toast"); e.textContent = t; e.hidden = false; clearTimeout(toast.h); toast.h = setTimeout(() => e.hidden = true, Math.max(3200, 60 * t.length)); }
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
  const j = document.hidden ? null : await call("/api/status?app=1", undefined, 1000);
  if (j && j.status && j.status.state) { okT = performance.now(); render(j.status); }
  if (!document.hidden) connection();
  setTimeout(poll, 200);
}
const T0 = performance.now();
function connection() {
  const on = online();
  if (body.classList.contains("lost") === on) {
    body.classList.toggle("lost", !on);
    if (!on) release();
    else { body.classList.remove("start"); if (page() === "control") views(); }
  }
  if (!on && page() === "home") {
    const start = body.classList.contains("start") && performance.now() - T0 < 4000;
    text($("say"), start ? "Looking for Neo" : "I lost Neo"); $("say").classList.remove("long"); $("live").hidden = true;
    text($("sub"), start ? "" : "Trying again. STOP can’t reach him from this phone now. Use the remote if you need to stop him.");
  }
  if (!stopping) { $("lost").hidden = on; $("lost").classList.remove("unsure"); text($("lost"), performance.now() - okT < 3000 ? "Weak connection. STOP may not arrive." : "Disconnected. Use the remote to stop Neo."); }
  sticksOff();
}
const page = () => body.dataset.page;
function sentence(s) {
  if (s.charging) return "Charging";
  if (s.state === "WAITING" && s.listening) return "Listening";
  if (s.pad) return "On the charger";
  if (s.state === "WAITING" && blind(s)) return "He cannot see";
  if ((s.state === "REST" || s.state === "SHOW") && s.info) return s.info;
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
  st = s;
  const low = s.battery != null && s.battery <= 25 && !s.charging, busy = !!(s.home && s.home.active || s.dock && s.dock.run && s.dock.run.active), say = sentence(s);
  const lying = !!(s.charging || s.state === "REST" && s.info === "Taking a nap" || say === "On the charger" || say === "Lying down");
  if (window.twin) twin.st = { lying, info: s.info || "" };
  if (page() === "home" && online()) {
    const h = $("home");
    text($("say"), say); $("say").classList.toggle("long", say.length > 15);
    const bad = (s.alerts || []).filter(a => a.urgent && !a.over && a.id > readAlert).pop(); $("sub").classList.toggle("warn", !!bad);
    const bits = bad ? [bad.text] : [s.dry_run && "Test mode, he does not move", s.sim && "Simulation", why(s), low && "Battery is low", say === "Taking a nap" && "Wakes up when you say “Neo”", s.info !== say && own(s), s.mood && s.mood !== "calm" && "Feels " + s.mood].filter(Boolean);
    text($("sub"), bits.slice(0, 2).join(". ") || (s.auto && !s.pad ? "Press GO to drive him yourself" : "")); $("live").hidden = !!(s.auto || s.roam && !s.stay || s.track || busy || s.remote);
    h.classList.toggle("low", low); h.classList.toggle("charging", !!s.charging); h.style.setProperty("--soc", s.battery == null ? 0 : s.battery);
    text($("bat"), s.battery == null ? "" : s.battery + "%"); $("bat").setAttribute("aria-label", "Battery " + (s.battery == null ? "unknown" : s.battery + "%"));
    $("tHome").classList.toggle("on", busy); text($("tHome").lastElementChild, busy ? "Cancel" : "Charge"); $("tHome").classList.toggle("why", !busy && !!noCharge(s));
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
  if (page() === "map") { text($("mSay"), say); $("wUndo").disabled = !s.walls; $("mHome").classList.toggle("on", busy); $("mHome").classList.toggle("why", !busy && !!noCharge(s)); text($("mHome").lastElementChild, busy ? "Cancel" : "Go charge"); }
  const last = (s.alerts || []).slice(-1)[0];
  if (last && last.id < readAlert) { readAlert = 0; store("read", 0); }      // he was restarted: his alerts count from 1 again
  if (last && last.id !== seenAlert) { const fresh = s.alerts.filter(a => a.id > seenAlert); if (fresh.length) { toast((fresh.filter(a => a.urgent && !a.over).pop() || last).text + (fresh.length > 1 ? " (and " + (fresh.length - 1) + " more)" : "")); buzz([80, 60, 80]); if (page() !== "more") news(true); } seenAlert = last.id; store("alert", seenAlert); }
  if (sheetFor) fillSheet();
}
function news(on) { $("toMore").classList.toggle("news", on); $("toMore").setAttribute("aria-label", on ? "More, new alert" : "More"); }
const FAIL = { empty: "The dispenser is empty", exit_blocked: "Something is in front of the slot", unreachable: "The dispenser does not answer", timeout: "The dispenser did not finish", busy: "The dispenser is busy", no_card_out: "A card is stuck. Open the dispenser and take it out" };
function renderCard(s) {
  const c = s.card, p = c && c.phase, d = c && c.device || {}, L = c && c.last, on = !!(c && c.online), empty = d.cards_available === false;
  const [t, u, out] = !c ? ["No dispenser", "No card dispenser is connected", 105] : !on ? ["Dispenser is offline", "Is it switched on and in the Wi-Fi?", 105]
    : p === "waiting_take" ? ["Take a card", "He waits until somebody takes it", 0] : p !== "idle" ? ["Here it comes", "One moment", 45]
    : L && L.result && L.result !== "success" ? ["That did not work", FAIL[L.result] || "The dispenser has a problem (" + L.result + ")", 105] : empty ? ["No cards left", "Fill the dispenser", 105]
    : L && L.taken === true ? ["Card taken", "Ready for the next one", 60] : L && L.taken === false ? ["Nobody took it", "The card may still be in the slot", 0] : ["Give a card", "Ready", 60];
  text($("cSay"), t); $("cSay").classList.toggle("long", t.length > 15); text($("cSub"), u); $("card").classList.toggle("off", !on || empty); $("card").style.setProperty("--out", out + "%"); $("cMore").disabled = !on || p !== "idle" || empty;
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
  $("guard").checked = s.guard; $("camobs").checked = s.cam_obs;
  const c = s.cam, run = s.dock && s.dock.run, docking = !!(run && run.active);
  $("track").disabled = !(c && c.detector); $("track").classList.toggle("on", s.track); line("track", s.track ? "Stop following" : "Follow a person", s.track ? "He walks after somebody now" : c && c.detector ? "Whoever raises a hand" : "His camera is off");
  $("undock").hidden = !(s.charging || run && run.phase === "docked");
  text($("dockInfo"), (run ? docking ? run.info : run.result || run.phase : "Place Neo about 1.5 m in front of the tag, with room to turn.") + (s.battery_ma == null ? "" : " · " + (s.battery_ma / 1000).toFixed(1) + " A"));
  $("dock").disabled = !docking && (busy || s.charging !== false || !!s.sim); line("dock", docking ? "Cancel docking" : "Dock from here", docking ? "" : s.pad ? "He is on the charger already" : busy ? "He is busy with the charger" : s.charging == null ? "No battery data yet" : "");
  $("shadow").disabled = docking || !!s.sim; line("shadow", s.dock && s.dock.shadow ? "Hide the dock tag" : "Show the dock tag");
  line("measure", s.measure && s.measure.active ? "Stop measuring" : "Measure how he moves", s.measure && s.measure.active ? s.measure.text : "Takes about 4 minutes");
  const L = s.links || {}, yn = v => v == null ? "unknown" : v ? "yes" : "no";
  const rows = [["State", s.state], ["LiDAR points", s.lidar || "none"], ["Free ahead", s.front == null ? "unknown" : s.front + " m"], ["Depth camera", !c ? "none" : c.fps + " fps, " + (c.people || 0) + " people"],
    ["Internet", yn(L.internet)], ["Speech server", L.stt == null ? "not set up" : yn(L.stt)], ["Card dispenser", s.card ? (s.card.online ? "online" : "offline") : "none"], ["Command", s.cmd.map(v => v.toFixed(2)).join(" / ")],
    ["Motion service", s.motion_mode || "unknown"], ["Loop", s.loop_ms + " ms"]];
  const dl = $("diag"); if (dl.childElementCount !== rows.length * 2) { dl.textContent = ""; for (const r of rows) dl.append(document.createElement("dt"), document.createElement("dd")); }
  rows.forEach((r, i) => { text(dl.children[2 * i], r[0]); text(dl.children[2 * i + 1], String(r[1])); });
  text($("events"), (s.events || []).slice().reverse().join("\n"));
}

// ---------------------------------------------------------------- people he knows
let folk = null, editing = null, folkT = 0;
async function people() {
  clearTimeout(folkT);
  if (page() !== "more" || document.hidden) return;
  const j = await call("/api/people"); if (j) { folk = j; drawPeople(); }
  folkT = setTimeout(people, folk && folk.job && folk.job.state === "look" ? 500 : 4000);
}
function drawPeople() {
  const list = $("pList"), job = folk.job, busy = !!job && job.state === "look", key = JSON.stringify([folk.on, folk.people]);
  if (list.dataset.key !== key) {
    list.dataset.key = key; list.textContent = "";
    for (const p of folk.people) {
      const r = document.createElement("div"), t = document.createElement("span"), b = document.createElement("b"), s = document.createElement("small"), e = document.createElement("button"), x = document.createElement("button");
      r.className = "row"; t.className = "tx"; b.textContent = p.name; s.textContent = [p.note, "agreed " + p.consent].filter(Boolean).join(", ");
      e.textContent = "Edit"; e.setAttribute("aria-label", "Edit " + p.name); e.onclick = () => personForm(p);
      x.textContent = "Remove"; x.setAttribute("aria-label", "Remove " + p.name);
      x.onclick = async () => { if (confirm("Remove " + p.name + "? Neo forgets the face.")) { await post("/api/people", { do: "remove", name: p.name }); people(); } };
      t.append(b, s); if (p.photo) { const i = document.createElement("img"); i.src = "data:image/jpeg;base64," + p.photo; i.alt = ""; r.append(i); } r.append(t, e, x); list.append(r);
    }
  }
  text($("pInfo"), !folk.on ? "Face recognition is not set up on the robot" : busy ? "Look at Neo and turn your head a little, " + job.name + ": " + job.got + " of " + job.of
    : job ? job.text : folk.people.length ? "" : "Nobody yet");
  const form = !$("pForm").hidden; $("pAdd").hidden = !folk.on || form && !busy;
  line("pAdd", busy ? "Stop" : "Add somebody", busy ? "Nothing is stored then" : "They stand 1 to 1.5 m in front of his nose");
}
function personForm(p) {                                 // null: somebody new
  editing = p; $("pForm").hidden = false; $("pName").value = p ? p.name : ""; $("pNote").value = p ? p.note : ""; $("pOk").checked = $("pPhoto").checked = false; $("pAgree").hidden = $("pPhotoRow").hidden = !!p; $("pAdd").hidden = true; $("pName").focus();
}
$("pAdd").onclick = async () => { if (folk && folk.job && folk.job.state === "look") { await post("/api/people", { do: "cancel" }); people(); } else personForm(null); };
$("pCancel").onclick = () => { $("pForm").hidden = true; if (folk) drawPeople(); };
$("pForm").onsubmit = async e => {
  e.preventDefault();
  const name = $("pName").value, note = $("pNote").value, j = await post("/api/people", editing ? { do: "edit", name: editing.name, new: name, note } : { do: "add", name, note, consent: $("pOk").checked, photo: $("pPhoto").checked });
  if (j && j.ok) { $("pForm").hidden = true; document.activeElement.blur(); }
  people();
};

// ---------------------------------------------------------------- pages and views
function show(p) {
  release(); talkEnd(); closeSheet(); body.dataset.page = p; $("control").style.display = "";
  if (p === "more") { placeAlerts(); news(false); $("more").scrollTop = 0; people(); }
  if (p === "talk") talkPage();
  views(); keepAwake(); if (st) render(st); connection();
}
let main = store("view") === "front" ? "front" : "scene";
const pip = () => main === "front" ? "scene" : "front";
function views() {                                       // only the picture on screen is streamed
  const live = page() === "control" && !document.hidden;
  for (const v of ["scene", "front"]) { const e = $("v-" + v); e.classList.toggle("main", v === main); e.classList.toggle("pip", v !== main); }
  const e = $("v-front"), img = e.querySelector("img");
  const src = innerHeight > innerWidth ? "/both" : "/front";         // upright: both cameras as one tall picture
  if (live && img.dataset.on !== src) { img.dataset.on = src; img.src = src + "?t=" + Date.now(); }
  if (!live && img.dataset.on) { delete img.dataset.on; img.src = "data:,"; e.classList.remove("none"); }
  document.querySelectorAll("#seg button").forEach(b => b.classList.toggle("on", b.dataset.v === main));
  stage();
}
function pick(v) { if (v === main) return; main = v; store("view", main); views(); if (st) render(st); }
{ const e = $("v-front"), img = e.querySelector("img");
  img.onload = () => { if (img.dataset.on) e.classList.remove("none"); };
  img.onerror = () => { if (!img.dataset.on) return; e.classList.add("none"); delete img.dataset.on; setTimeout(views, 3000); }; }
document.querySelectorAll("#seg button").forEach(b => b.onclick = () => pick(b.dataset.v));
document.querySelectorAll(".view").forEach(e => e.onclick = () => { if (e.classList.contains("pip")) pick(e.id.slice(2)); });

// ---------------------------------------------------------------- Neo in 3D (twin.js)
function stage() {
  const t = window.twin, p = page(); $("v-scene").classList.toggle("none", !t); body.classList.toggle("three", !!t); if (!t) return;
  t.tagBox = $("tags");
  if (document.hidden) t.show(null); else if (p === "home") t.show("home", $("gHome")); else if (p === "map") t.show("map", $("gMap")); else if (p === "control") t.show(main === "scene" ? "drive" : "pip", $("v-scene")); else t.show(null);
}
addEventListener("twin", () => { stage(); if (st) render(st); around(); });
async function around() {
  const t = window.twin, p = page(), all = p === "map" || p === "control";
  if ((all || p === "home") && !document.hidden) {
    const d = await call("/api/scene.json?" + (all ? "have=" + t.key : "me=1"), undefined, 1500);
    if (d && all) t.set(d); else if (d) t.d = { ...t.d, q: d.q, state: d.state }, t.v = st ? Math.hypot(st.cmd[0], st.cmd[1]) : 0, t.w = st ? Math.abs(st.cmd[2]) : 0;
    if (d && p === "map" && page() === "map") {
      $("nomap").hidden = !!t.key; const c = d.charger, n = (d.people || []).length, m = c && d.pose ? Math.hypot(c[0] - d.pose[0], c[1] - d.pose[1]) : null;
      text($("mSub"), n ? n === 1 ? "He sees 1 person" : "He sees " + n + " people" : m == null ? t.key ? "He has not found his charger yet" : "" : st && st.charging || m < .5 ? "At his charger" : m < 1.5 ? "About 1 metre from his charger" : Math.round(m) + " metres from his charger");
    }
  }
  setTimeout(around, all ? 130 : 200);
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
const MENU = {
  Neo: () => [["Tricks"], ["Hello", act("hello")], ["Stretch", act("stretch")], ["Heart", act("heart")], ...(st.demo_gestures ? [["Dance", () => ask("Dance? He needs 1 m of free space all around him.", "Dance", act("dance"))]] : []), ["Party", party], ["Lie down", act("sit")], ["Stand up", act("stand")], ...(st.charging ? [["Get off the charger", getOff]] : []),
    ["Give card", card, false, st.card && st.card.online ? "" : "The card dispenser does not answer"],
    ["Who leads"], ["You drive", () => post("/api/auto", { on: false }), !st.auto && !st.track], ["Let him live", () => post("/api/auto", { on: true }), st.auto], ["Follow", follow, st.track, st.cam && st.cam.detector ? "" : "His camera is off, so he cannot follow"],
    [busyNow() ? "Cancel charging" : "Go charge", goHome, busyNow(), busyNow() ? "" : noCharge(st)],
    ...(st.audio && st.audio.names && st.audio.names.length ? [["Sounds"]] : []), ...((st.audio && st.audio.names) || []).map(n => [n[0].toUpperCase() + n.slice(1).replace(/_/g, " "), () => post("/api/sound", { name: n })])] };
function fillSheet() {
  const items = MENU[sheetFor](), blocked = busyNow(), key = sheetFor + blocked + JSON.stringify(items.map(i => [i[0], !!i[2], !!i[3]])), e = $("sheet");
  if (e.dataset.key === key) return;
  e.dataset.key = key; e.textContent = ""; let part = "";
  for (const [n, f, on, off] of items) {
    if (!f) { part = n; const h = document.createElement("h3"); h.textContent = n === "Tricks" && blocked ? "Busy with the charger: cancel that first" : n; e.append(h); continue; }
    const b = document.createElement("button"); b.textContent = n; b.className = on ? "on" : off ? "why" : ""; b.disabled = blocked && part === "Tricks"; b.onclick = () => { closeSheet(); if (off) toast(off); else f(); }; e.append(b); }
}
function openSheet(n) { if (!st) return; release(); closeSheet(); sheetFor = n; $("sheet").dataset.key = ""; fillSheet(); $("sheet").hidden = $("shade").hidden = false; }
// A question instead of confirm(): that one freezes the page, and STOP with it. STOP, another page or a tap beside it: the answer is no, and yes does nothing any more.
let asking = null, askedFrom = null;
function ask(q, yes, f) {
  release(); closeSheet();
  const me = asking = { t: performance.now() }, e = $("sheet"), p = document.createElement("p"), n = document.createElement("button"), y = document.createElement("button");
  askedFrom = document.activeElement; e.dataset.key = ""; e.textContent = ""; e.className = "q"; p.id = "q"; p.textContent = q; e.setAttribute("aria-labelledby", "q");
  n.textContent = "Not now"; n.onclick = closeSheet; y.textContent = yes; y.className = "on"; y.onclick = () => { if (asking !== me || performance.now() - me.t < 500) return; closeSheet(); f(); };        // it comes up under the finger: a double tap is no answer
  e.append(p, n, y); e.hidden = $("shade").hidden = false; n.focus();
}
function closeSheet() {
  sheetFor = null; const e = $("sheet"); e.hidden = $("shade").hidden = true;
  if (asking) { asking = null; e.className = ""; e.textContent = ""; e.removeAttribute("aria-labelledby"); if (askedFrom && askedFrom.focus) askedFrom.focus({ preventScroll: true }); askedFrom = null; }
}
addEventListener("keydown", e => { if (e.key === "Escape") closeSheet(); });
$("shade").onclick = closeSheet; $("bAct").onclick = () => openSheet("Neo");

// ---------------------------------------------------------------- buttons
const noCharge = s => s.charging || s.pad ? "He is on the charger already" : s.charging == null ? "No battery data yet. Try again in a moment"
  : !s.home || !s.home.known ? "He does not know where his charger is yet. Drive him in front of it, then More, Dock from here" : "";
function lies() {                                                      // true: it cannot be done lying, and he offers to stand up
  if (!st.lying) return false;
  if (st.pad) toast("He is on the charger. Get him off first: More, Get off the charger"); else ask("He is lying down. Stand him up first?", "Stand him up", act("stand"));
  return true;
}
function goHome() {
  if (busyNow()) return post("/api/home", { on: false });
  if (noCharge(st)) return toast(noCharge(st));
  if (lies()) return;
  ask("Send him to the charger? He walks there by himself. STOP, the joystick or the remote cancels.", "Go charge", () => post("/api/home", { on: true }));
}
function follow() { if (st.track) return post("/api/track", { on: false }); ask("Follow somebody? He walks after the person who raises a hand. STOP, the joystick or the remote ends it.", "Follow", () => post("/api/track", { on: true })); }
function party() { if (lies()) return; ask("Party? A hello, a wild dance on the spot, cross step and heart, about 35 seconds. He needs 1 m of free space all around him.", "Party", () => post("/api/party", { on: true })); }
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
function talkPage() { said(""); typing(!canTalk()); $("mic").style.opacity = canTalk() ? "" : ".4"; tell("Talk to Neo", canTalk() ? "Hold the microphone and speak" : "Type it, or use the microphone on your keyboard"); wave(); }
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
    r.onstop = async () => { s.getTracks().forEach(t => t.stop()); if (ear) { ear.c.close(); ear = null; } if (performance.now() - t0 < 350) { if (onPage) tell("Talk to Neo"); return toast("Hold the button while you talk"); }
      if (onPage) tell("One moment");
      const c = new AbortController(), h = setTimeout(() => c.abort(), 20000);
      try { const j = await (await fetch("/api/talk", { method: "POST", headers: { "Content-Type": "audio/wav" }, body: await wav16(new Blob(parts, { type })), signal: c.signal })).json();
        if (onPage) { said(j.text); tell(!j.ok ? "That did not work" : j.command ? "On it" : "He heard you", j.ok ? "" : j.error); } else toast(j.ok ? "“" + j.text + "”" : j.error); }
      catch (_) { if (onPage) tell("No answer from Neo"); else toast("No answer from Neo"); } finally { clearTimeout(h); } };
    r.start(); setTimeout(() => r.state === "recording" && talkEnd(), 8000);
  } catch (_) { toast("The microphone is not allowed"); if (onPage) tell("Talk to Neo"); talkEnd(); }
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
document.addEventListener("visibilitychange", () => { release(); talkEnd(); views(); keepAwake(); if (!document.hidden) { okT = 0; if (page() === "talk") wave(); } });
addEventListener("blur", release); addEventListener("resize", () => { release(); views(); }); addEventListener("contextmenu", e => { if (e.target.tagName !== "INPUT") e.preventDefault(); });
if ("serviceWorker" in navigator && window.isSecureContext) navigator.serviceWorker.register("/sw.js").catch(() => { });
show("home");
poll();
