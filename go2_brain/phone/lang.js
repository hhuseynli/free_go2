"use strict";
// Azerbaijani for the whole app. The programs and pages are written in English; what appears on the screen is exchanged here, also what Neo sends.
// A text that is not in az.js stays English. {} stands for a name or another text, {#} for a number or a time. Not touched: everything inside translate="no".
(() => {
  const kept = (() => { try { return localStorage.getItem("neo.lang"); } catch (_) { return null; } })();
  const lang = kept === "az" || kept === "en" ? kept : /^az/i.test(navigator.language || "") ? "az" : "en";
  const exact = new Map(), forms = [], done = new Map();
  if (lang === "az") for (const l of (window.AZ || "").split("\n")) {
    const i = l.indexOf(" | "); if (i < 1) continue; const en = l.slice(0, i).trim(), az = l.slice(i + 3).trim();
    if (!/\{#?\}/.test(en)) exact.set(en, az);
    else forms.push([new RegExp("^" + en.split(/(\{#?\})/).map(q => q === "{}" ? "(.+?)" : q === "{#}" ? "([-+\\d.,:%]+)" : q.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")).join("") + "$"), az, en.replace(/\{#?\}/g, "").length]);
  }
  forms.sort((a, b) => b[2] - a[2]);                        // the most exact one first
  function one(t) {                                         // with the full stop or without it: sentences are put together in both ways
    const bare = t.replace(/\.$/, ""), stop = bare !== t;
    if (exact.has(t)) return exact.get(t); if (exact.has(bare)) return exact.get(bare) + "."; if (exact.has(t + ".")) return exact.get(t + ".").replace(/\.$/, "");
    const r = form(t); if (r !== null) return r; const q = stop ? form(bare) : form(t + "."); return q === null ? null : stop ? q + "." : q.replace(/\.$/, "");
  }
  function form(t) {
    for (const [r, az] of forms) { const m = r.exec(t); if (m) { let k = 0; return az.replace(/\{\}/g, () => { const w = m[++k]; return exact.has(w) ? exact.get(w) : tr(w); }); } }
    return null;
  }
  function tr(t) {
    if (lang !== "az" || typeof t !== "string" || !/[A-Za-z]{2}/.test(t)) return t;
    if (done.has(t)) return done.get(t);
    const s = t.trim().replace(/\s+/g, " "); let r = one(s);
    if (r === null) {                                        // several sentences: one by one
      const p = s.split(/(?<=[.?!])\s+/); if (p.length > 1) { const q = []; for (let i = 0; i < p.length;) { let j = p.length, v = null; for (; j > i; j--) { v = one(p.slice(i, j).join(" ")); if (v !== null) break; } q.push(v ?? p[i]); i = Math.max(j, i + 1); } r = q.join(" "); }
      else { const c = s.split(", "); r = c.length > 1 ? c.map(x => one(x) ?? x).join(", ") : s; }
    }
    if (done.size > 2000) done.clear();
    r = r === s ? t : r; done.set(t, r); return r;
  }
  const NAMES = ["aria-label", "placeholder", "alt", "aria-valuetext"], off = n => !!(n && n.closest && n.closest('[translate="no"],script,style'));
  function put(n) {
    if (n.nodeType === 3) { if (off(n.parentElement)) return; const v = tr(n.data); if (v !== n.data) n.data = v; return; }
    if (n.nodeType !== 1 || off(n)) return;
    for (const a of NAMES) if (n.hasAttribute(a)) { const v = n.getAttribute(a), w = tr(v); if (w !== v) n.setAttribute(a, w); }
    for (const c of n.childNodes) put(c);
  }
  window.tr = tr; window.lang = lang;
  window.setLang = l => { try { localStorage.setItem("neo.lang", l); } catch (_) { } try { caches.open("neo-lang").then(c => c.put("/lang", new Response(l))).catch(() => { }).then(() => location.reload()); } catch (_) { location.reload(); } };
  const b = document.getElementById && document.getElementById("lang");
  if (b) { b.textContent = lang === "az" ? "EN" : "AZ"; b.setAttribute("aria-label", lang === "az" ? "English" : "Azərbaycanca"); b.onclick = () => window.setLang(lang === "az" ? "en" : "az"); }
  if (lang !== "az" || typeof MutationObserver === "undefined") return;
  document.documentElement.lang = "az"; put(document.body);
  new MutationObserver(l => { for (const m of l) if (m.type === "childList") m.addedNodes.forEach(put); else if (m.type === "attributes") { if (!off(m.target)) { const v = m.target.getAttribute(m.attributeName); if (v !== null) { const w = tr(v); if (w !== v) m.target.setAttribute(m.attributeName, w); } } } else put(m.target); })
    .observe(document.body, { childList: true, subtree: true, characterData: true, attributes: true, attributeFilter: NAMES });
  try { caches.open("neo-lang").then(c => c.put("/lang", new Response(lang))).catch(() => { }); } catch (_) { }        // for the alerts, see sw.js
})();
