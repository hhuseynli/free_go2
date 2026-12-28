// By hand, needs Chromium: node tests/app_map.js [folder for pictures]. The real app in a real browser with real touches, and a pretend Neo behind it.
// A spot is painted on the floor at known metres, looked for in the screenshot, touched there: the metres that the app sends must be the same.
"use strict";
const http = require("http"), fs = require("fs"), path = require("path"), os = require("os"), assert = require("assert"), { spawn } = require("child_process");
const PHONE = path.join(__dirname, "..", "phone"), OUT = process.argv[2], TYPE = { js: "text/javascript", css: "text/css", html: "text/html" }, sleep = ms => new Promise(r => setTimeout(r, ms));
const CHROME = process.env.CHROME || os.homedir() + "/.cache/ms-playwright/chromium-1255/chrome-linux64/chrome", LIBS = os.homedir() + "/.local/opt/lo-libs/root/usr/lib/x86_64-linux-gnu";
const room = { floor: [[-3, -3], [5, -3], [5, 3], [-3, 3]], walls: [[[-3, -3], [5, -3], [5, 3]], [[-3, 3], [-3, -3]]], things: [{ k: "table", x: 3.5, y: 1.8, a: 0, l: 1.2, w: .7 }, { k: "chair", x: 1, y: -2, a: 1, l: .5, w: .5 }] };
const neo = { key: 1, pose: [0, 0, .4], goto: null, posts: [], no: "", slow: 0, path: [] };
const server = http.createServer((q, r) => {
  const p = q.url.split("?")[0], json = o => { r.setHeader("Content-Type", "application/json"); r.end(JSON.stringify(o)); };
  const status = () => ({ state: neo.goto && neo.goto.phase === "go" ? "WANDER" : "STOPPED", info: "", cmd: [0, 0, 0], battery: 80, charging: false, lidar: 900, guard: true, alerts: [], home: { known: true }, dock: {}, tricks: {}, notes: [], goto: neo.goto });
  if (q.method === "POST") { let b = ""; q.on("data", c => b += c); q.on("end", async () => { const d = JSON.parse(b || "{}"); neo.posts.push([p, d]); await sleep(p === "/api/goto" ? neo.slow : 0);
    if (p === "/api/stop") neo.goto = null; if (p === "/api/goto") { if (d.on === false) neo.goto = null; else if (neo.no) return json({ ok: false, error: neo.no }); else neo.goto = { x: d.x, y: d.y, phase: "go", info: "3 metres to go" }; } json({ ok: true }); }); return; }
  if (p === "/api/status") return json({ ok: true, status: status() });
  if (p === "/api/scene.json") return json({ key: neo.key, people: [], pose: neo.pose, q: null, state: "STOPPED", charger: [-2, 1, 0], path: neo.path, lines: [], ...(neo.key && !q.url.includes("have=" + neo.key) ? { room } : {}) });
  const f = path.join(PHONE, p === "/" ? "index.html" : path.basename(p)); if (!fs.existsSync(f)) { r.statusCode = 404; return r.end(); } r.setHeader("Content-Type", TYPE[f.split(".").pop()] || "application/octet-stream"); fs.createReadStream(f).pipe(r);
});
(async () => {
  await new Promise(r => server.listen(0, "127.0.0.1", r)); const url = "http://127.0.0.1:" + server.address().port + "/", dir = fs.mkdtempSync(path.join(os.tmpdir(), "neo-map-"));
  const c = spawn(CHROME, ["--headless=new", "--no-sandbox", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist", "--remote-debugging-port=0", "--user-data-dir=" + dir, "about:blank"], { stdio: "ignore", env: { ...process.env, LD_LIBRARY_PATH: LIBS } }); let bad = 0;
  try {
    let port; for (let i = 0; i < 60 && !port; i++) { await sleep(200); try { port = fs.readFileSync(dir + "/DevToolsActivePort", "utf8").split("\n")[0]; } catch (_) { } }
    const t = (await (await fetch(`http://127.0.0.1:${port}/json`)).json()).find(q => q.type === "page"), ws = new WebSocket(t.webSocketDebuggerUrl), w = {}, errors = []; await new Promise(r => ws.onopen = r); let n = 0;
    ws.onmessage = e => { const m = JSON.parse(e.data); if (m.id) w[m.id](m); else if (m.method === "Runtime.exceptionThrown") errors.push(JSON.stringify(m.params.exceptionDetails).slice(0, 400)); };
    const s = (method, params = {}) => new Promise((ok, no) => { const id = ++n; w[id] = m => m.error ? no(new Error(method + ": " + m.error.message)) : ok(m.result); ws.send(JSON.stringify({ id, method, params })); });
    const ev = async x => { const r = await s("Runtime.evaluate", { expression: x, awaitPromise: true, returnByValue: true }); if (r.exceptionDetails) throw new Error(x.slice(0, 80) + ": " + r.exceptionDetails.exception.description); return r.result.value; };
    const until = async (x, ms = 8000) => { for (const t0 = Date.now(); Date.now() - t0 < ms; await sleep(50)) if (await ev(x)) return; throw new Error("never: " + x); };
    const size = (a, b, k = 2) => s("Emulation.setDeviceMetricsOverride", { width: a, height: b, deviceScaleFactor: k, mobile: true }), touch = (type, ...p) => s("Input.dispatchTouchEvent", { type, touchPoints: p.map(([x, y], id) => ({ x, y, id })) });
    const tap = async (x, y) => { await touch("touchStart", [x, y]); await touch("touchEnd"); await sleep(150); }, shot = async f => { const r = await s("Page.captureScreenshot", { format: "png" }); if (OUT && f) fs.writeFileSync(path.join(OUT, f + ".png"), Buffer.from(r.data, "base64")); return r.data; };
    const press = async q => { const [x, y] = await ev(`(() => { const b = ${q}.getBoundingClientRect(); return [b.left + b.width / 2, b.top + b.height / 2]; })()`); await tap(x, y); }, steady = () => until(`(() => { const v = JSON.stringify([twin.cam.position, twin.yaw].map(q => JSON.stringify(q, (k, n) => typeof n === "number" ? +n.toFixed(4) : n))), o = window.vv; window.vv = v; return v === o; })()`);
    const YES = `$("sheet").children[2]`, open = () => ev(`!$("sheet").hidden`), moves = () => neo.posts.filter(p => p[0] === "/api/goto").map(p => p[1]), flag = () => ev(`twin.goal.visible && [twin.goal.position.x, -twin.goal.position.z]`);
    const ok = async (name, f) => { neo.posts.length = 0; try { const m = await f(); console.log("ok   " + name + (m ? ": " + m : "")); } catch (e) { bad++; console.log("FAIL " + name + ": " + e.message); await shot("fail" + bad); } await ev("closeSheet()"); neo.goto = null; neo.no = ""; neo.slow = 0; await sleep(500); await ev(`$("toast").hidden = true`); };
    await s("Runtime.enable"); await s("Page.enable"); await s("Emulation.setTouchEmulationEnabled", { enabled: true, maxTouchPoints: 2 }); await size(390, 844);
    neo.key = 0; await s("Page.navigate", { url }); await until(`window.twin && typeof st !== "undefined" && !!st`, 25000); await ev(`show("map")`); await sleep(800);
    await ok("no map yet: a tap does nothing", async () => { await tap(195, 350); assert.ok(!await open()); });
    neo.key = 1; await until("!!twin.key && !!twin.view"); await steady(); await sleep(500);
    // ---- the metres
    await ev(`import("/three.js").then(T => { window.dot = new T.Mesh(new T.CircleGeometry(.05, 32), new T.MeshBasicMaterial({ color: "#ff00ff", transparent: true, depthTest: false, fog: false, toneMapped: false })); dot.rotation.x = -Math.PI / 2; dot.renderOrder = 20; twin.live.add(dot); })`);
    const find = async () => { const d = await shot(); return ev(`(async () => { const i = new Image(); i.src = "data:image/png;base64,${d}"; await i.decode(); const c = document.createElement("canvas"); c.width = i.width; c.height = i.height; const g = c.getContext("2d"); g.drawImage(i, 0, 0); const p = g.getImageData(0, 0, c.width, c.height).data; let n = 0, X = 0, Y = 0; for (let k = 0; k < p.length; k += 4) if (p[k] > 90 && p[k + 2] > 90 && p[k + 1] < .45 * p[k] && Math.abs(p[k] - p[k + 2]) < 40) { n++; X += k / 4 % c.width; Y += Math.floor(k / 4 / c.width); } return n > 3 ? [(X / n + .5) * innerWidth / c.width, (Y / n + .5) * innerHeight / c.height] : null; })()`); };
    const metres = (name, pts, set) => ok(name, async () => {
      await set(); await sleep(300); await steady(); const err = []; for (const [x, y] of pts) {
        await ev(`dot.visible = true; dot.position.set(${x}, .001, ${-y})`); await sleep(200); const at = await find(); assert.ok(at, "not on the screen: " + [x, y]); neo.posts.length = 0; await tap(...at); assert.ok(await open(), "no question at " + [x, y]); assert.deepStrictEqual(moves(), []);
        const p = await flag(); err.push(Math.hypot(p[0] - x, p[1] - y)); await sleep(500); await press(YES); await sleep(100); await until(`!$("mEnd").hidden`); await shot(name.replace(/\W+/g, "-")); const [m] = moves(); assert.ok(m && Math.hypot(m.x - p[0], m.y - p[1]) < .01, "sent something else " + JSON.stringify(m)); err.push(Math.hypot(m.x - x, m.y - y)); neo.goto = null; await sleep(300); await steady(); }
      const top = Math.max(...err); assert.ok(top < .1, "off by " + top.toFixed(3) + " m"); return pts.length + " places, worst " + (100 * top).toFixed(1) + " cm"; });
    await metres("metres, behind Neo", [[.8, .9], [1.8, .2], [.6, -.5]], async () => { });
    await metres("metres, turned, tilted, zoomed", [[-.8, .5], [.7, .8], [0, -1]], () => ev("twin.off = 1.1; twin.tilt = .25; twin.zoom = 1.4"));
    await metres("metres, the whole room", [[-2, -2], [4, 2], [4, -2], [1, 0]], () => ev("twin.off = twin.tilt = 0; twin.zoom = 1; twin.follow = false"));
    await metres("metres, phone on its side", [[-2, -2], [4, 2], [1, 0]], () => size(844, 390, 3));
    await size(390, 844); await ev("dot.visible = false; twin.follow = true"); await sleep(900); await steady();
    // ---- the gestures stay
    await ok("one finger turns, no question", async () => { const a = await ev("twin.off"); await touch("touchStart", [120, 330]); for (let i = 1; i < 8; i++) await touch("touchMove", [120 + 12 * i, 330]); await touch("touchEnd"); await sleep(150); assert.ok(!await open()); assert.ok(Math.abs(await ev("twin.off") - a) > .3); });
    await ok("two fingers zoom, no question", async () => { const a = await ev("twin.zoom"); await touch("touchStart", [150, 330]); await touch("touchStart", [150, 330], [240, 330]); for (let i = 1; i < 6; i++) await touch("touchMove", [150 - 8 * i, 330], [240 + 8 * i, 330]); await touch("touchEnd"); await sleep(150); assert.ok(!await open()); assert.ok(await ev("twin.zoom") < a - .1); });
    await ok("two quick fingers, no question", async () => { await touch("touchStart", [150, 330]); await touch("touchStart", [150, 330], [240, 330]); await touch("touchEnd"); await sleep(150); assert.ok(!await open()); });
    await ok("a long touch, no question", async () => { await touch("touchStart", [195, 330]); await sleep(550); await touch("touchEnd"); await sleep(150); assert.ok(!await open()); });
    await ev("twin.off = twin.tilt = 0; twin.zoom = 1"); await sleep(900); await steady();
    await ok("beside the floor, no question", async () => { const p = await ev(`(() => { for (let y = 90; y < 500; y += 10) for (let x = 5; x < 390; x += 10) if (!twin.floor(x, y) && document.elementFromPoint(x, y) === twin.el) return [x, y]; })()`); assert.ok(p, "all of it is floor"); await tap(...p); assert.ok(!await open()); });
    // ---- the way
    const P = [235, 300];
    await ok("Cancel sends nothing", async () => { await tap(...P); await shot("ask"); assert.ok(await flag()); await sleep(500); await press(`$("sheet").children[1]`); assert.ok(!await open() && !await flag()); assert.deepStrictEqual(moves(), []); });
    await ok("a double tap sends nothing", async () => { for (const t of ["touchStart", "touchEnd", "touchStart", "touchEnd"]) await touch(t, ...(t === "touchStart" ? [P] : [])); await sleep(700); assert.ok(await open(), "the second tap closed it"); assert.deepStrictEqual(moves(), []); });
    await ok("STOP closes it, sends nothing", async () => { await tap(...P); await press(`$("stop")`); assert.ok(!await open() && !await flag()); assert.deepStrictEqual(moves(), []); assert.strictEqual(neo.posts[0][0], "/api/stop"); });
    const go = async () => { await tap(...P); await sleep(500); await press(YES); await until(`!$("mEnd").hidden`); assert.ok(await flag()); };
    await ok("he goes, arrives", async () => { neo.path = [[0, 0], [.4, .2], [.8, .3], [1.2, .3]]; await go(); await sleep(400); await shot("way"); assert.strictEqual(await ev(`$("mSub").textContent`), "3 metres to go"); assert.strictEqual(await ev(`$("mSay").textContent`), "On his way"); neo.path = []; neo.goto = { ...neo.goto, phase: "explore", info: "Looking for a way" }; await until(`$("mSub").textContent === "Looking for a way"`); assert.ok(await flag());
      neo.goto = { ...neo.goto, phase: "there" }; await until(`$("toast").textContent === "He is there" && !$("toast").hidden`); assert.ok(!await flag() && await ev(`$("mEnd").hidden`)); });
    await ok("he fails, says why", async () => { await go(); neo.goto = { ...neo.goto, phase: "failed", info: "Something is in the way" }; await until(`$("toast").textContent === "Something is in the way" && !$("toast").hidden`); assert.ok(!await flag()); });
    await ok("Stop walking there", async () => { await go(); await press(`$("mEnd")`); await until(`$("mEnd").hidden`); assert.ok(!await flag()); assert.deepStrictEqual(moves()[1], { on: false }); });
    await ok("STOP on the way", async () => { await go(); await press(`$("stop")`); await until(`$("mEnd").hidden`); assert.ok(!await flag()); });
    await ok("the error as it is", async () => { neo.no = "I do not know the way there"; await tap(...P); await sleep(500); await press(YES); await until(`$("toast").textContent === "I do not know the way there" && !$("toast").hidden`); await until("!twin.goal.visible"); });
    await ok("STOP while Go is still on its way", async () => { neo.slow = 700; await tap(...P); await sleep(500); await press(YES); await press(`$("stop")`); await sleep(1700); assert.deepStrictEqual(moves()[1], { on: false }); assert.strictEqual(neo.goto, null); assert.ok(!await flag()); });
    await size(375, 667); await sleep(900); await ok("a small phone", async () => { await tap(190, 230); assert.ok(await flag()); await shot("small"); await sleep(500); await press(YES); await until(`!$("mEnd").hidden`); await sleep(300); await shot("smallway"); });
    if (errors.length) { bad++; console.log("FAIL errors in the page", errors); } ws.close();
  } finally { c.kill(); server.close(); await sleep(300); fs.rmSync(dir, { recursive: true, force: true, maxRetries: 5 }); }
  process.exit(bad ? 1 : 0);
})().catch(e => { console.error(e); process.exit(1); });
