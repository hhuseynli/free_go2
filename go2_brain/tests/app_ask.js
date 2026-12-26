// Runs the phone app's app.js in node with a pretend page. Called by test_phone.py: every question must be harmless until "yes", and dead after STOP.
"use strict";
const fs = require("fs"), vm = require("vm"), assert = require("assert"), posts = [], made = {};
function el(id) {
  const e = { id, dataset: {}, style: { setProperty() { } }, children: [], hidden: true, textContent: "", value: "", clientWidth: 0, files: [], childElementCount: 0,
    classList: { add() { }, remove() { }, toggle() { }, contains: () => false }, append(...c) { e.children.push(...c); }, addEventListener(k, f) { e["on" + k] = f; }, setAttribute() { }, removeAttribute() { }, focus() { }, blur() { }, after() { },
    querySelector: () => el(), querySelectorAll: () => [], getBoundingClientRect: () => ({ left: 0, top: 0, width: 100, height: 100 }), getContext: () => new Proxy({}, { get: () => () => ({ addColorStop() { } }) }) };
  let text = ""; Object.defineProperty(e, "textContent", { get: () => text, set: t => { text = t; e.children = []; } });
  Object.defineProperty(e, "firstElementChild", { get: () => e.children[0] || (e.first = e.first || el()) }); Object.defineProperty(e, "lastElementChild", { get: () => e.children[e.children.length - 1] || (e.last = e.last || el()) });
  return e;
}
const get = id => made[id] = made[id] || el(id), modes = ["manual", "auto"].map(m => Object.assign(el(), { dataset: { m } }));
const g = { console, performance, setTimeout: () => 0, clearTimeout() { }, setInterval() { }, requestAnimationFrame() { }, AbortController, URL, Date, Math, JSON, navigator: {}, location: { hostname: "neo" }, localStorage: { getItem: () => null, setItem() { } }, matchMedia: () => ({ matches: false }), innerHeight: 844, innerWidth: 390, addEventListener() { },
  confirm() { throw new Error("confirm() freezes the page, and STOP with it"); }, alert() { throw new Error("alert() freezes the page"); },
  document: { hidden: false, body: Object.assign(el("body"), { dataset: { page: "home" } }), activeElement: null, getElementById: get, createElement: () => el(), addEventListener() { }, querySelector: () => el(), querySelectorAll: q => q === "#wMode button" ? modes : [] },
  fetch: async (path, o) => { if (o && o.method === "POST") { posts.push(path); g.last = o.body; } return { json: async () => ({ ok: true }) }; } };
g.window = g; vm.createContext(g);
vm.runInContext(process.argv.slice(2).map(f => fs.readFileSync(f, "utf8")).join("\n") + `
;st = { state: "LIFE", cmd: [0, 0, 0], auto: true, roam: true, battery: 80, charging: false, guard: true, demo_gestures: true, party: [["classic", "Classic", 35, 0.8]], https: 1, home: { known: true }, dock: {}, cam: { detector: true }, alerts: [], work: { mode: "manual" } };
net = { on: true, right: true, no: "", port: 8080, name: "", now: { uuid: "a", ssid: "HUAWEI" }, saved: [], networks: [], job: null, disp: null };
okT = performance.now();`, g);
const wait = () => new Promise(r => setImmediate(() => setImmediate(r)));
(async () => {
  const sheet = get("sheet"), sent = () => posts.filter(p => p !== "/api/stop"), run = c => vm.runInContext(c, g);
  const all = { charge: () => get("tHome").onclick(), mapcharge: () => get("mHome").onclick(), party: () => run(`MENU.Party().find(i => i[0] === "Classic")[1]()`), paws: () => run(`MENU.Neo().find(i => i[0] === "Paws together")[1]()`), follow: () => get("track").onclick(), dock: () => get("dock").onclick(), measure: () => get("measure").onclick(),
    clear: () => get("mClear").onclick(), getoff: () => get("undock").onclick(), guard: () => get("guard").onchange({ target: { checked: false } }), automatic: () => modes[1].onclick(), wifi: () => run(`target = null; following = null; goTo({ uuid: "b", ssid: "<b>NEO</b>", last: "" })`), dance: () => run(`MENU.Neo().find(i => i[0] === "Dance 1")[1]()`),
    join: () => { run(`folk = { on: true, rev: "r", people: [{ name: "<b>Leyla</b>", call: "", note: "", photos: [] }] }; personForm(null, { id: "c1", photos: [] })`); assert.strictEqual(get("fJoin").hidden, false); get("fJoin").onclick(); assert.strictEqual(get("fWho").hidden, false); assert.strictEqual(get("fForm").hidden, true); get("fWhoGrid").children[0].onclick(); assert.ok(sheet.children[0].textContent.includes("Is this <b>Leyla</b>?")); },
    unlearn: () => { run(`personForm({ name: "Leyla", call: "", note: "", consent: "", photos: [], learned: true })`); assert.strictEqual(get("fUnlearn").hidden, false); get("fUnlearn").onclick(); } };
  for (const [name, open] of Object.entries(all)) {
    for (const how of ["stop", "not now", "beside", "page", "yes"]) {
      posts.length = 0; open(); await wait();
      assert.strictEqual(sheet.hidden, false, name + ": no question"); assert.deepStrictEqual(sent(), [], name + ": sent before the answer");
      const [, no, yes] = sheet.children;
      yes.onclick(); await wait(); assert.deepStrictEqual(sent(), [], name + ": a double tap must not answer"); run("asking.t -= 1000");
      if (how === "yes") { yes.onclick(); await wait(); assert.strictEqual(sent().length, 1, name + ": yes must send once"); yes.onclick(); await wait(); assert.strictEqual(sent().length, 1, name + ": sent twice"); continue; }
      if (how === "stop") get("stop").onpointerdown({ preventDefault() { } }); else if (how === "not now") no.onclick(); else if (how === "beside") get("shade").onclick(); else run(`show("home")`);
      await wait(); assert.strictEqual(sheet.hidden, true, name + ": still open after " + how); if (how === "stop") assert.ok(posts.includes("/api/stop"));
      yes.onclick(); await wait(); assert.deepStrictEqual(sent(), [], name + ": sent after " + how);
    }
  }
  run(`personForm({ name: "Leyla", call: "", note: "", consent: "", photos: [], learned: false })`); assert.ok(get("fUnlearn").hidden && get("fJoin").hidden);
  run(`folk.people = []; personForm(null, { id: "c1", photos: [] })`); assert.ok(get("fJoin").hidden, "nobody to choose from");
  run(`folk.people = [{ name: "Leyla", call: "", note: "", photos: [] }]; folk.rev = "s"; personForm(null, { id: "c1", photos: [] })`); get("fJoin").onclick(); get("fBack").onclick(); assert.ok(get("fWho").hidden && !get("fForm").hidden, "back goes to the form");
  get("fJoin").onclick(); get("fWhoGrid").children[0].onclick(); run("asking.t -= 1000"); sheet.children[2].onclick(); await wait(); assert.deepStrictEqual(JSON.parse(g.last), { do: "join", id: "c1", name: "Leyla" }); assert.ok(get("fWho").hidden && get("fForm").hidden);
  const L = { looks: 0, learned: 0, blurred: 0, same: 0, unsure: 0, full: 0, best: null, needed: 40 }; run(`learning(${JSON.stringify(L)})`); assert.ok(get("fLearn").hidden);
  run(`learning(${JSON.stringify({ ...L, looks: 12, learned: 1, blurred: 20, best: 31.7, same: 5 })})`); assert.strictEqual(get("fLearn").textContent, "Since his last start he looked at people he knows 12 times and learned 1 new view. Pictures not used: 20 not sharp (best 31, needs 40), 5 nothing new.");
  console.log("ok");
})().catch(e => { console.error(e); process.exit(1); });
