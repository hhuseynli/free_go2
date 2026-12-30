"use strict";
// The Wi-Fi page: which network Neo and the card dispenser are in, and changing it. Names of networks are written by strangers: only ever textContent. Uses app.js, and el() of faces.js.
let net = null, netT = 0, netBusy = false, target = null, following = null, dispWait = false;      // target: the network the form is about; following: a change this phone asked for, kept while Neo cannot be reached
const wlSee = (id, on) => { $(id).hidden = !on; };
const bars = q => q == null ? "Not in reach now" : q >= 65 ? "Strong signal" : q >= 40 ? "Good signal" : "Weak signal";
const rssi = r => Math.max(0, Math.min(100, 2 * (r + 100)));
const at = (ip, port) => "http://" + ip + ":" + port;

async function wifiPage() {
  clearTimeout(netT);
  if (page() !== "wifi" || document.hidden) return;
  if (!netBusy) {
    netBusy = true; const j = await call("/api/wifi", undefined, 2500); netBusy = false;
    if (j) { net = j; drawWifi(); }
  }
  clearTimeout(netT); netT = setTimeout(wifiPage, 1500);
}

const WHY = { password: "The password seems wrong", "not found": "This network is not here now", "no address": "The network gave him no address", timeout: "He got no connection in time. Is the password right?",
  "same numbers": "This network uses the same addresses as the cable to his legs (192.168.123). Change that in the router first", unknown: "He does not know this network any more", busy: "He is changing his Wi-Fi already", right: "He may not change networks yet",
  lost: "He does not know how it went", "bad password": "The password cannot be right: it has 8 to 63 letters" };
const DISP = { password: "The dispenser does not take this password", name: "The dispenser does not take this name", old: "It needs the new program first", unreachable: "The dispenser does not answer", busy: "A card is under way",
  network: "It could not join. Is the password right, and is it a 2.4 GHz network?" };
function outcome(j) {
  if (j.state === "ok") return "He is in " + j.ssid + " now" + (j.take ? ", and the card dispenser was sent there too" : "");
  const [a, b] = j.why.split(":");
  if (a !== "disp") return "Changing to " + j.ssid + " did not work. " + (WHY[a] || "He could not join it") + ". " + (net.now ? "He is in " + net.now.ssid : net.hotspot ? "His own network is open again" : "He is in no network");
  return b === "alone" ? "He is in " + j.ssid + ", but he could not go back for the card dispenser. It is still in the old network"
    : b === "ahead" ? "The card dispenser went to " + j.ssid + ", but Neo could not follow. Try to send him there again" : "Neo and the dispenser stay where they are. " + (DISP[b] || "The dispenser could not join") + ". " + j.ssid + " is saved on Neo";
}
const STEP = { test: "1 of 4: he tries the new network himself", home: "2 of 4: he comes back for the dispenser", disp: "3 of 4: he sends the dispenser there", go: "He changes to the new network" };

function drawWifi() {
  const n = net, d = n.disp, w = d && d.net, job = n.job, dj = d && d.job;
  if (!n.on) { text($("wlNow"), "Not available here"); text($("wlSub"), ""); for (const i of ["wlMine", "wlDisp", "wlNeed"]) wlSee(i, false); return; }
  const now = n.now, going = !!(job && job.state === "trying"), sending = !!(dj && dj.state === "trying" && !going);
  if (going && !following) following = { ssid: job.ssid, take: job.take, last: "" };
  if (!going && following && (!following.t || performance.now() - following.t > 3000)) following = null;
  if (dispWait && !sending) dispWait = false;
  // Neo
  text($("wlNow"), now ? now.ssid : n.hotspot || "No network"); text($("wlSub"), !now && n.hotspot ? "His own network, without internet. Choose one below. The list is from before he opened it" : now ? [now.signal != null && bars(now.signal), now.ip].filter(Boolean).join(", ") : "");
  wlSee("wlNeed", !n.right);
  text($("wlInfo"), job && !going ? outcome(job) : ""); $("wlInfo").classList.toggle("bad", !!(job && job.state !== "ok"));
  const known = new Set(n.saved.map(q => q.ssid)), back = n.saved.find(q => q.uuid === n.prev);
  wlSee("wlBack", !!back); if (back) line("wlBack", "Go back to " + back.ssid, "The network before this one"); $("wlBack").onclick = () => back && goTo(back);
  rowsOf("wlSaved", n.saved.filter(q => (!now || q.uuid !== now.uuid) && q !== back), q => [q.ssid, bars(q.signal) + (q.last ? ", his address was " + q.last : ""), () => goTo(q)], "No other saved networks");
  rowsOf("wlNets", n.networks.filter(q => !q.now && !known.has(q.ssid)), q => [q.ssid, bars(q.signal) + (NEEDS[q.kind] || "") + (q.slow ? "" : ", 5 GHz"), () => openForm({ who: "neo", ...q })], n.scanning ? "Searching" : "Nothing new found");
  $("wlScan").disabled = n.scanning || !n.right; text($("wlScan"), n.scanning ? "Searching" : "Search");
  $("wlOther").disabled = !n.right;
  // the dispenser
  wlSee("wlDisp", !!d);
  if (d) {
    const lost = !d.online || !w && !d.old;
    text($("wlDnow"), sending ? dj.ssid : w && w.ssid || (d.online ? "Connected" : "No answer"));
    text($("wlDsub"), sending ? "It changes its network" : d.busy ? "It gives a card" : d.old && d.online ? "It answers, but it needs the new program to change its network" : w ? "It answers. " + [bars(rssi(w.rssi)), w.ip].join(", ")
      : d.online ? "One moment" : "Is it switched on and in the same network as Neo? Without a network it opens its own after 2 minutes, KartVerici and four signs. Join that with this phone and open http://192.168.4.1");
    text($("wlDinfo"), sending || going || !dj ? "" : dj.state === "ok" ? "It is in " + dj.ssid + " now" : dj.state === "left" ? "Sent to " + dj.ssid + ". It did not come back, so it is most likely there. Neo can only check that from the same network" : "Changing to " + dj.ssid + " did not work. " + (DISP[dj.why] || ""));
    $("wlDinfo").classList.toggle("bad", !!(dj && dj.state !== "ok"));
    const can = !!w && !d.busy && !sending, same = !!(w && now && w.ssid === now.ssid);
    wlSee("wlSame", can && !!now && !same); if (now) line("wlSame", "Use Neo’s network for the dispenser too", now.ssid); $("wlSame").onclick = () => openForm({ who: "disp", ssid: now.ssid, kind: "wpa" });
    for (const i of ["wlDnets", "wlDscan", "wlDother"]) wlSee(i, !!w);
    if (w) rowsOf("wlDnets", w.networks.filter(q => q.ssid !== w.ssid), q => [q.ssid, bars(rssi(q.rssi)) + (q.lock ? "" : NEEDS.open), () => openForm({ who: "disp", ssid: q.ssid, kind: q.lock ? "wpa" : "open" })], w.scanning ? "Searching" : "Tap Search to see networks");
    $("wlDscan").disabled = !can || !!(w && w.scanning); $("wlDother").disabled = !can; text($("wlDscan"), w && w.scanning ? "Searching" : "Search");
    if (lost) { wlSee("wlSame", false); }
  }
  if (following && going) following.step = job.take && job.step === "go" ? "4 of 4: he goes to the new network" : STEP[job.step] || "";
  wifiParts();
}
const NEEDS = { open: ", no password", enterprise: ", needs a user name", wpa3: ", WPA3 only", wep: ", too old", other: "" };
function rowsOf(id, list, f, none) {
  const box = $(id), all = list.map(f), key = JSON.stringify([all, none]);
  if (box.dataset.key === key) return;                    // nothing jumps under a finger while nothing changed
  box.dataset.key = key; box.textContent = "";
  if (!all.length) box.append(el("p", none, "mut"));
  for (const [name, sub, go] of all) { const b = el("button", "", "row"), t = el("span", "", "tx"); t.append(el("b", name), el("small", sub)); b.append(t); b.onclick = go; box.append(b); }
}
function wifiParts() {
  const away = !!following;
  wlSee("wlBusy", away); wlSee("wlForm", !away && !!target); wlSee("wlList", !away && !target);
  text($("wlTitle"), !away && target ? target.other ? "Another network" : target.ssid : "Wi-Fi");
  if (away) { text($("wlStep"), "Neo changes to " + following.ssid); text($("wlHint"), (following.step ? following.step + ". " : "") + (following.take ? "This takes up to 4 minutes, and this phone loses him in between." : "This takes up to a minute.")); findHim(following); }
}

// ---------------------------------------------------------------- how to find him again: his address is another one in every network
function places(f) {
  const l = []; if (f.last) l.push(at(f.last, net.port)); if (net && net.name) l.push(at(net.name, net.port)); return l;
}
function findHim(f) {
  const box = $("wlFind"), l = places(f), key = f.ssid + l.join();
  if (box.dataset.key === key) return;
  box.dataset.key = key; box.textContent = "";
  box.append(el("p", "1. Join " + f.ssid + " with this phone."), el("p", l.length ? "2. Then open:" : "2. His new address is in the list of devices in the router."));
  l.forEach((u, i) => { const a = el("a", u, "wide"); a.href = u; box.append(a, el("p", i || !f.last ? "Many phones find this name." : "His address there the last time. It can change.", "mut")); });
  box.append(el("p", "Phones that get his alerts are told the new address. If it does not work he comes back by himself, and this page goes on. The app icon and holding to talk stay at the old address, until somebody runs ./make_cert.sh on the robot and /setup on the phone again.", "mut"));
}
const lead = (f, l) => {
  const d = net.disp, stays = !f.take && d && d.online && d.net && d.net.ssid !== f.ssid;
  return "Neo leaves " + (net.now ? net.now.ssid : "his network") + " for " + f.ssid + ". This phone loses him, and STOP: keep the remote near. Then join " + f.ssid + " with this phone and open " + (l.length ? l.map(u => u.slice(7)).join(" or ") : "his new address (see the router)")
    + ". If it does not work, he comes back within 2 minutes." + (f.take ? " In between he comes back once, for the dispenser." : stays ? " The card dispenser stays behind: no cards until it is there too." : "");
};
async function sendWifi(data) {
  const j = await call("/api/wifi", data, 5000);
  if (j && j.ok) return true;
  const t = j ? j.error || "That did not work" : "No answer from Neo. Look here again in a minute";
  if (target) { text($("wlErr"), t); $("wlErr").scrollIntoView({ block: "center" }); } else toast(t);
  return false;
}
function change(f, data) {
  if (net.no) return target ? text($("wlErr"), net.no) : toast(net.no);
  ask(lead(f, places(f)), "Change", async () => {
    const ok = await sendWifi(data()); $("wlPass").value = ""; if (!ok) return;
    target = null; following = { ...f, t: performance.now(), step: "" }; wifiParts(); $("wifi").scrollTop = 0; wifiPage();
  });
}
function goTo(q) {
  if (!net.right) return toast("He may not change networks yet");
  change({ ssid: q.ssid, last: q.last }, () => ({ do: "use", uuid: q.uuid }));
}

// ---------------------------------------------------------------- the form
const hex = t => [...new TextEncoder().encode(t)].map(b => b.toString(16).padStart(2, "0")).join("");
const canTake = t => { const d = net.disp; return !!(t.who === "neo" && t.kind !== "open" && d && d.online && d.net && !d.old && !d.busy && net.now && (t.other || t.slow)); };
function openForm(t) {
  if (t.who === "neo" && !net.right) return toast("He may not change networks yet");
  if (NEEDS[t.kind] && t.kind !== "open") return toast({ enterprise: "This network wants a user name as well. He cannot do that", wpa3: "This network only takes WPA3. He needs WPA2" }[t.kind] || "This network is too old for him");
  target = t; const neo = t.who === "neo";
  $("wlName").value = ""; $("wlPass").value = ""; $("wlPass").type = "password"; $("wlShow").checked = false; text($("wlErr"), "");
  text($("wlFor"), neo ? "For Neo" : "For the card dispenser. It only hears 2.4 GHz networks"); wlSee("wlNameRow", !!t.other); wlSee("wlPassRow", t.kind !== "open"); wlSee("wlShowRow", t.kind !== "open"); wlSee("wlTakeRow", canTake(t)); $("wlTake").checked = canTake(t) && !t.other;
  text($("wlOpenNote"), t.kind === "open" ? "No password: everybody can join this network and listen" : t.other ? "Leave the password empty if there is none" : "");
  const plain = !window.isSecureContext && t.kind !== "open";
  text($("wlPlain"), t.kind === "open" ? "" : plain ? "This page is not encrypted: others in this Wi-Fi could read the password." : neo ? "" : "Between Neo and the dispenser the password is not encrypted."); wlSee("wlSafe", plain && !!(st && st.https));
  wifiParts(); $("wifi").scrollTop = 0;
}
$("wlSafe").onclick = () => { location.href = "https://" + location.hostname + ":" + st.https; };
$("wlShow").onchange = e => { $("wlPass").type = e.target.checked ? "text" : "password"; };
$("wlForm").onsubmit = e => {
  e.preventDefault(); const t = target, name = t.other ? $("wlName").value : t.ssid, password = $("wlPass").value, open = t.kind === "open" || t.other && !password;
  if (document.activeElement) document.activeElement.blur();
  text($("wlErr"), !name ? "Write the name first" : hex(name).length > 64 ? "The name is too long" : !open && password.length < 8 ? "The password has at least 8 letters" : "");
  if ($("wlErr").textContent) return;
  if (t.who === "neo") { const take = !$("wlTakeRow").hidden && $("wlTake").checked; return change({ ssid: name, take, last: "" }, () => ({ do: "join", net: t.other ? hex(name) : t.id, password: open ? "" : password, hidden: !!t.other, take })); }
  if (net.no) return text($("wlErr"), net.no);
  ask("Send the card dispenser to " + name + "? " + (net.now && net.now.ssid === name ? "Neo is there already." : "Neo is not in that network: he cannot reach the dispenser there, and gives no cards until he is there too.") + " If it does not work, it goes back to the network it is in now.", "Send",
    async () => { const ok = await sendWifi({ do: "disp", name, password: open ? "" : password }); $("wlPass").value = ""; if (ok) { target = null; wifiParts(); toast("Sent to the dispenser. This takes up to a minute"); wifiPage(); } });
};
$("wlOther").onclick = () => openForm({ who: "neo", other: true, kind: "wpa", ssid: "" }); $("wlDother").onclick = () => openForm({ who: "disp", other: true, kind: "wpa", ssid: "" });
$("wlScan").onclick = async () => { if (await sendWifi({ do: "scan" })) wifiPage(); }; $("wlDscan").onclick = async () => { if (await sendWifi({ do: "disp_scan" })) wifiPage(); };
$("wlLeave").onclick = () => { if (target) { target = null; $("wlPass").value = ""; wifiParts(); } else show("more"); };
$("toWifi").onclick = () => { target = null; show("wifi"); $("wifi").scrollTop = 0; if (net) wifiParts(); wifiPage(); };
document.addEventListener("visibilitychange", wifiPage);
