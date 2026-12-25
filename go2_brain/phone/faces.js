"use strict";
// The Faces page: who Neo knows. Pictures are made small on the phone, turned upright and lose their hidden data (place, time) before they are sent. Uses app.js.
let fresh = null, guest = null;                          // people he met and does not know: on this phone only while the page is open. guest: the one in the form
let folk = null, editing = null, folkT = 0, form = false, picking = false, mine = "", folkBusy = false, extra = "";       // mine: "" nothing started here, "wait" under way, "send" still on this phone
const PICS = 6, LONGEST = 1280;

async function people() {
  clearTimeout(folkT);
  if (page() !== "faces" || document.hidden) dropNew();
  if (page() !== "more" && page() !== "faces" || document.hidden) return;
  if (!folkBusy) {
    folkBusy = true;
    let j = await call("/api/people" + (folk ? "?short=1" : ""));
    if (j && folk && j.rev !== folk.rev) j = await call("/api/people");             // photos are sent only when something changed
    if (j && j.on && page() === "faces" && !document.hidden && (!fresh || fresh.rev !== j.new_rev)) {
      const n = await call("/api/people/new");
      if (n && n.new && page() === "faces" && !document.hidden) fresh = { ...n, at: Date.now() };
    }
    folkBusy = false;
    if (j) { folk = { people: folk ? folk.people : [], ...j }; drawPeople(); }
  }
  clearTimeout(folkT); folkT = setTimeout(people, looking() ? 400 : 3000);
}
function dropNew() { fresh = null; $("fNewGrid").textContent = $("fNewGrid").dataset.key = ""; if (guest) { guest = { id: guest.id }; $("fPics").textContent = $("fWhoPics").textContent = ""; if (page() !== "faces") { form = picking = false; guest = null; pageParts(); } } }
const ago = p => { const m = Math.floor((p.ago + (Date.now() - fresh.at) / 1000) / 60); return m < 1 ? "just now" : m + " min ago"; };
const often = p => p.times === 1 ? "once" : p.times + " times";
function drawNew() {
  const list = fresh ? fresh.new : [], box = $("fNewGrid"), key = fresh ? fresh.rev : "";
  $("fNew").hidden = !folk.on;
  if (box.dataset.key !== key) {
    box.dataset.key = key; box.textContent = "";
    for (const p of list) {
      const b = el("button"); b.onclick = () => personForm(null, p);
      b.append(p.photos.length ? face(p.photos[0]) : el("i", "?"), el("b"), el("small", "Seen " + often(p))); box.append(b);
    }
  }
  list.forEach((p, k) => { const b = box.children[k]; text(b.children[1], ago(p)); b.setAttribute("aria-label", "New face, seen " + ago(p) + ", " + often(p) + ". Give a name"); });
  const g = guest && list.find(p => p.id === guest.id);
  if (g && !guest.photos) { guest = g; $("fPics").append(...g.photos.map(face)); $("fWhoPics").append(...g.photos.map(face)); }    // the phone was in a pocket meanwhile
  if (guest && fresh && !g) {                         // forgotten, or named on another phone
    guest = null; form = picking = false; $("fPics").textContent = $("fWhoPics").textContent = ""; text($("fInfo"), "Neo does not keep this face any more");
  }
}
function drawWho() {                                     // to say who a new face is: the people he knows, or (picking "new") the other new faces
  const box = $("fWhoGrid"), key = picking === "new" ? "new " + guest?.id + fresh?.rev : String(folk.rev);
  if (!picking || !guest || box.dataset.key === key) return;
  box.dataset.key = key; box.textContent = "";
  text($("fWhoHow"), picking === "new" ? "Choose the same person. Neo then keeps both as one new face." : "Choose the person. Neo adds this face, so that he recognises them better.");
  if (picking === "new") {
    for (const p of fresh ? fresh.new.filter(p => p.id !== guest.id) : []) {
      const b = el("button"); b.type = "button"; b.setAttribute("aria-label", "The same person as the face seen " + ago(p)); b.onclick = () => same(p.id);
      b.append(p.photos.length ? face(p.photos[0]) : el("i", "?"), el("b", ago(p)), el("small", "Seen " + often(p))); box.append(b);
    }
    return;
  }
  for (const p of folk.people) {
    const b = el("button"), n = p.name; b.type = "button"; b.setAttribute("aria-label", "This is " + n); b.onclick = () => join(n);
    b.append(p.photos.length ? face(p.photos[0]) : el("i", [...n][0]), el("b", n), el("small", p.note)); box.append(b);
  }
}
async function same(id) {
  const g = guest; if (!g) return;
  picking = false; pageParts();
  if (await send({ do: "same", id: g.id, with: id })) { guest = null; form = false; $("fPics").textContent = ""; text($("fInfo"), "Now one new face"); buzz(40); pageParts(); people(); }
}
function join(n) {
  const g = guest; if (!g) return;
  ask("Is this " + n + "? Neo will greet this face as " + n + ".", "Yes, add it", async () => {
    picking = false; pageParts();                        // what went wrong is shown in the form
    if (await send({ do: "join", id: g.id, name: n })) { guest = null; form = false; $("fPics").textContent = ""; text($("fInfo"), "Added to " + n + ". Was it somebody else? Open " + n + " and press Forget what he learned"); buzz(40); pageParts(); people(); }
  });
}
function learning(n) {                                   // why he learns nothing new, to judge how sharp a picture has to be
  const e = $("fLearn"); e.hidden = !folk.on || !n || !n.looks; if (e.hidden) return;
  const no = [[n.blurred, "not sharp" + (n.best == null ? "" : " (best " + Math.floor(n.best) + ", needs " + n.needed + ")")], [n.same, "nothing new"], [n.unsure, "not sure enough"], [n.full, "no room"]].filter(q => q[0]).map(q => q[0] + " " + q[1]);
  text(e, "Since his last start he looked at people he knows " + often({ times: n.looks }) + " and learned " + n.learned + (n.learned === 1 ? " new view" : " new views") + "." + (no.length ? " Pictures not used: " + no.join(", ") + "." : ""));
}
const looking = () => !!(folk && folk.job && folk.job.state === "look");
const el = (tag, t, cls) => { const e = document.createElement(tag); if (t) e.textContent = t; if (cls) e.className = cls; return e; };
const face = p => { const i = el("img"); i.src = "data:image/jpeg;base64," + p; i.alt = ""; return i; };
function problem(t) { text($("fErr"), t); if (t) $("fErr").scrollIntoView({ block: "center" }); }

const few = p => p.views >= 3 ? "" : p.views === 1 ? "Only one photo" : "Only " + p.views + " different photos";      // the same photo twice, or mirrored, is one
function drawPeople() {
  const job = folk.job, n = folk.people.length;
  line("toFaces", "Faces", !folk.on ? "Not set up on the robot" : n ? n === 1 ? "He greets 1 person by name" : "He greets " + n + " people by name" : "The people he greets by name");
  const box = $("fGrid"), key = JSON.stringify([folk.on, folk.rev, n]);
  if (box.dataset.key !== key) {
    box.dataset.key = key; box.textContent = "";
    for (const p of folk.people) {
      const b = el("button"); b.setAttribute("aria-label", "Edit " + p.name); b.onclick = () => personForm(p);
      b.append(p.photos.length ? face(p.photos[0]) : el("i", [...p.name][0]), el("b", p.name), el("small", few(p) || p.call || "Usual greeting", few(p) ? "few" : "")); box.append(b);
    }
    if (folk.on) { const b = el("button", "", "add"); b.onclick = () => personForm(null); b.append(el("i", "+"), el("b", "Add")); box.append(b); }
  }
  drawNew(); drawWho(); learning(folk.learning);
  if (!folk.on) text($("fInfo"), "Face recognition is not set up on the robot");
  if (looking()) {
    if (!mine) mine = "wait";                                                       // started on another phone, or before the app was closed
    if (mine === "wait") busy(job.upload ? "Looking at the pictures of " + job.name : job.name + ", look at Neo", job.got / job.of,
      job.upload ? job.got + " of " + job.of + " pictures" : "Turn your head a little to the left and to the right. " + job.got + " of " + job.of);
  } else if (mine === "wait") {
    mine = "";
    if (job && job.state === "ask") { odd(job); }
    else if (job && job.state === "done") { form = false; text($("fInfo"), job.text + extra); buzz(40); } else problem(job ? job.text : "Neo was restarted. Please try again");
    if (job && job.state === "failed" && !form) text($("fInfo"), job.text);
  }
  pageParts();
}
function odd(job) {                                      // he looked at somebody he knows, but it does not look like them
  problem(job.text + ". Nothing was stored yet.");
  ask(job.text + ". Is it really " + job.name + "?", "Yes, it is", async () => { if (await send({ do: "sure", name: job.name })) { form = false; text($("fInfo"), "He knows " + job.name + " better now"); buzz(40); pageParts(); people(); } });
}
function pageParts() {
  $("fBusy").hidden = !mine; $("fForm").hidden = !!mine || !form || picking; $("fWho").hidden = !!mine || !picking; if (!picking) $("fWhoPics").textContent = ""; $("fList").hidden = !!mine || form;
  text($("fTitle"), !form ? "Faces" : picking ? "Who is it?" : guest ? "New face" : editing ? editing.name : "Add a person");
}
function busy(what, part, hint) { text($("fWhat"), what); $("fBar").value = part; text($("fHint"), hint); $("fStop").hidden = mine === "send"; }

function personForm(p, g = null) {                       // null: somebody new. g: somebody he met
  editing = p; guest = g; form = true; picking = false; problem(""); text($("fInfo"), "");
  $("fName").value = p ? p.name : ""; $("fCall").value = p ? p.call : ""; $("fNote").value = p ? p.note : ""; $("fOk").checked = $("fPhoto").checked = false;
  $("fPics").textContent = ""; if (p || g) $("fPics").append(...(p || g).photos.map(face));
  $("fOkRow").hidden = !!p; $("fStand").hidden = !!g; text($("fStand"), p ? "Let him look at " + p.name : "Stand in front of Neo"); $("fPick").hidden = !!g; $("fSave").hidden = $("fRemove").hidden = !(p || g); text($("fRemove"), g ? "Forget" : "Remove"); $("fPhotoRow").hidden = !!(p && p.photos.length); $("fJoin").hidden = !g || !folk.people.length; $("fSame").hidden = !g || !fresh || fresh.new.length < 2; $("fUnlearn").hidden = !(p && p.learned);
  $("fPick").classList.toggle("main", !p); text($("fPick"), p ? "Add photos" : "Choose photos");
  text($("fHow"), g ? "Without a name and a yes in writing he forgets this face." : (p ? "Agreed " + p.consent + ". " + (few(p) ? few(p) + ". Add 3 to 5, or let him look at them. " : "") : "") + "Best are 3 to " + PICS + " photos from different days and in different light, with only this person, the face from the front. Or the person stands 1 to 1.5 m in front of Neo’s nose" + (p ? ": he sees faces from below, so this helps most." : "."));
  pageParts(); $("faces").scrollTop = 0;
}
function ready() {                                       // before pictures are chosen, Neo looks or somebody he met is stored
  const e = !$("fName").value.trim() ? "Write the name first" : !editing && !$("fOk").checked ? "First this person has to agree in writing" : !guest && st && (st.auto || st.track) ? "Press STOP first, so that he stands still" : "";
  problem(e); return !e;
}
const fields = () => ({ name: $("fName").value, call: $("fCall").value, note: $("fNote").value, consent: $("fOk").checked, photo: $("fPhoto").checked });
async function send(data, ms) {                          // like post(), but what went wrong stays on the page
  const j = await call("/api/people", data, ms);
  if (j && j.ok) { problem(""); return true; }
  problem(j ? j.error || "That did not work" : "No answer from Neo. Nothing may have been stored"); return false;
}

async function small(file) {                             // -> base64 JPEG. The browser turns it the way it was taken
  const url = URL.createObjectURL(file), img = new Image();
  try {
    img.src = url; await img.decode();
    const k = Math.min(1, LONGEST / Math.max(img.naturalWidth, img.naturalHeight)), c = document.createElement("canvas"), g = c.getContext("2d");
    c.width = Math.round(img.naturalWidth * k); c.height = Math.round(img.naturalHeight * k);
    g.fillStyle = "#fff"; g.fillRect(0, 0, c.width, c.height); g.imageSmoothingQuality = "high"; g.drawImage(img, 0, 0, c.width, c.height);
    const d = c.toDataURL("image/jpeg", .86); c.width = c.height = 0;
    if (!d.startsWith("data:image/jpeg")) throw 0;
    return d.slice(d.indexOf(",") + 1);
  } finally { URL.revokeObjectURL(url); }
}
$("fPick").onclick = () => { if (ready()) { $("fFile").value = ""; $("fFile").click(); } };
$("fFile").onchange = async () => {
  const files = [...$("fFile").files], data = editing ? { ...fields(), name: editing.name, more: true } : fields(), pictures = [];
  if (!files.length) return;
  const over = files.splice(PICS).length;                // the rest are sent, he says what became of each
  mine = "send"; problem(""); extra = "";
  for (const f of files) {
    busy("Preparing the photos", pictures.length / files.length, pictures.length + " of " + files.length); pageParts();
    try { pictures.push(await small(f)); } catch (_) { pictures.push(null); }                    // null: he counts it, so that the numbers fit
  }
  if (over) extra = ". Only the first " + PICS + " photos were used: add the others after this";
  busy("Sending the photos", 1, "Keep the app open. On a weak network this takes a few minutes");
  const ok = await send({ do: "upload", ...data, pictures }, 240000);
  mine = ok ? "wait" : ""; pageParts();
  if (ok) busy("Neo looks at the photos", 0, ""); people();
};
$("fStand").onclick = async () => { if (ready() && await send({ do: "add", ...fields(), ...(editing ? { name: editing.name, more: true } : {}) })) { mine = "wait"; people(); } };
$("fStop").onclick = async () => { await send({ do: "cancel" }); people(); };
$("fForm").onsubmit = async e => {
  e.preventDefault(); if (!editing && !guest) return;     // the return key in the form for somebody new
  const f = fields(), g = guest; document.activeElement.blur();
  if (g) {
    if (ready() && await send({ do: "name", id: g.id, ...f })) { guest = null; form = false; text($("fInfo"), "He knows " + f.name.trim() + " now"); buzz(40); pageParts(); people(); }
    return;
  }
  if (await send({ do: "edit", name: editing.name, new: f.name, call: f.call, note: f.note })) { form = false; text($("fInfo"), "Saved"); pageParts(); people(); }
};
$("fRemove").onclick = async () => {
  if (guest) { if (await send({ do: "forget", id: guest.id })) { guest = null; form = false; $("fPics").textContent = ""; text($("fInfo"), "Forgotten"); pageParts(); people(); } return; }
  const n = editing.name;
  ask("Remove " + n + "? Neo forgets the face, the photos and the greeting.", "Remove", async () => { if (await send({ do: "remove", name: n })) { form = false; text($("fInfo"), n + " was removed"); pageParts(); people(); } });
};
const choose = what => { problem(""); picking = what; $("fWhoPics").textContent = ""; $("fWhoPics").append(...(guest.photos || []).map(face)); drawWho(); pageParts(); $("faces").scrollTop = 0; };
$("fJoin").onclick = () => choose(true); $("fSame").onclick = () => choose("new");
$("fUnlearn").onclick = () => {
  const n = editing.name;
  ask("Forget what Neo learned about " + n + "? What was given at the start stays. What he learned by himself and new faces added to " + n + " go.", "Forget", async () => { if (await send({ do: "unlearn", name: n })) { form = false; text($("fInfo"), "Neo knows " + n + " only from the start again"); pageParts(); people(); } });
};
$("fBack").onclick = () => { if (picking && !mine) { picking = false; pageParts(); } else if (form && !mine) { form = false; guest = null; pageParts(); } else show("more"); };
$("toFaces").onclick = () => { if (!mine) { form = picking = false; guest = null; } text($("fInfo"), ""); pageParts(); $("faces").scrollTop = 0; show("faces"); };
document.addEventListener("visibilitychange", people);
