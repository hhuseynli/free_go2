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
  fetch: async (path, o) => { if (o && o.method === "POST") posts.push(path); return { json: async () => ({ ok: true }) }; } };
g.window = g; vm.createContext(g);
vm.runInContext(process.argv.slice(2).map(f => fs.readFileSync(f, "utf8")).join("\n") + `
;st = { state: "LIFE", cmd: [0, 0, 0], auto: true, roam: true, battery: 80, charging: false, guard: true, demo_gestures: true, https: 1, home: { known: true }, dock: {}, cam: { detector: true }, alerts: [], work: { mode: "manual" } };
net = { on: true, right: true, no: "", port: 8080, name: "", now: { uuid: "a", ssid: "HUAWEI" }, saved: [], networks: [], job: null, disp: null };
okT = performance.now();`, g);
const wait = () => new Promise(r => setImmediate(() => setImmediate(r)));
(async () => {
  const sheet = get("sheet"), sent = () => posts.filter(p => p !== "/api/stop"), run = c => vm.runInContext(c, g);
  const all = { charge: () => get("tHome").onclick(), mapcharge: () => get("mHome").onclick(), party: () => get("tParty").onclick(), follow: () => get("track").onclick(), dock: () => get("dock").onclick(), measure: () => get("measure").onclick(),
    clear: () => get("mClear").onclick(), getoff: () => get("undock").onclick(), guard: () => get("guard").onchange({ target: { checked: false } }), automatic: () => modes[1].onclick(), wifi: () => run(`target = null; following = null; goTo({ uuid: "b", ssid: "<b>NEO</b>", last: "" })`), dance: () => run(`MENU.Neo().find(i => i[0] === "Dance")[1]()`) };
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
  console.log("ok");
})().catch(e => { console.error(e); process.exit(1); });
