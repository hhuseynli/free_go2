"use strict";
// The Faces page: who Neo knows. Pictures are made small on the phone, turned upright and lose their hidden data (place, time) before they are sent. Uses app.js.
let folk = null, editing = null, folkT = 0, form = false, mine = "", folkBusy = false;       // mine: "" nothing started here, "wait" under way, "send" still on this phone
const PICS = 6, LONGEST = 1280;

async function people() {
  clearTimeout(folkT);
  if (page() !== "more" && page() !== "faces" || document.hidden) return;
  if (!folkBusy) {
    folkBusy = true;
    let j = await call("/api/people" + (folk ? "?short=1" : ""));
    if (j && folk && j.rev !== folk.rev) j = await call("/api/people");             // photos are sent only when something changed
    folkBusy = false;
    if (j) { folk = { people: folk ? folk.people : [], ...j }; drawPeople(); }
  }
  clearTimeout(folkT); folkT = setTimeout(people, looking() ? 400 : 3000);
}
const looking = () => !!(folk && folk.job && folk.job.state === "look");
const el = (tag, t, cls) => { const e = document.createElement(tag); if (t) e.textContent = t; if (cls) e.className = cls; return e; };
const face = p => { const i = el("img"); i.src = "data:image/jpeg;base64," + p; i.alt = ""; return i; };
function problem(t) { text($("fErr"), t); if (t) $("fErr").scrollIntoView({ block: "center" }); }

function drawPeople() {
  const job = folk.job, n = folk.people.length;
  line("toFaces", "Faces", !folk.on ? "Not set up on the robot" : n ? n === 1 ? "He greets 1 person by name" : "He greets " + n + " people by name" : "The people he greets by name");
  const box = $("fGrid"), key = JSON.stringify([folk.on, folk.rev, n]);
  if (box.dataset.key !== key) {
    box.dataset.key = key; box.textContent = "";
    for (const p of folk.people) {
      const b = el("button"); b.setAttribute("aria-label", "Edit " + p.name); b.onclick = () => personForm(p);
      b.append(p.photos.length ? face(p.photos[0]) : el("i", [...p.name][0]), el("b", p.name), el("small", p.call || "Usual greeting")); box.append(b);
    }
    if (folk.on) { const b = el("button", "", "add"); b.onclick = () => personForm(null); b.append(el("i", "+"), el("b", "Add")); box.append(b); }
  }
  if (!folk.on) text($("fInfo"), "Face recognition is not set up on the robot");
  if (looking()) {
    if (!mine) mine = "wait";                                                       // started on another phone, or before the app was closed
    if (mine === "wait") busy(job.upload ? "Looking at the pictures of " + job.name : job.name + ", look at Neo", job.got / job.of,
      job.upload ? job.got + " of " + job.of + " pictures" : "Turn your head a little. " + job.got + " of " + job.of);
  } else if (mine === "wait") {
    mine = "";
    if (job && job.state === "done") { form = false; text($("fInfo"), job.text); buzz(40); } else problem(job ? job.text : "Neo was restarted. Please try again");
    if (job && job.state !== "done" && !form) text($("fInfo"), job.text);
  }
  pageParts();
}
function pageParts() {
  $("fBusy").hidden = !mine; $("fForm").hidden = !!mine || !form; $("fList").hidden = !!mine || form;
  text($("fTitle"), !form ? "Faces" : editing ? editing.name : "Add a person");
}
function busy(what, part, hint) { text($("fWhat"), what); $("fBar").value = part; text($("fHint"), hint); $("fStop").hidden = mine === "send"; }

function personForm(p) {                                 // null: somebody new
  editing = p; form = true; problem(""); text($("fInfo"), "");
  $("fName").value = p ? p.name : ""; $("fCall").value = p ? p.call : ""; $("fNote").value = p ? p.note : ""; $("fOk").checked = $("fPhoto").checked = false;
  $("fPics").textContent = ""; if (p) $("fPics").append(...p.photos.map(face));
  $("fOkRow").hidden = $("fStand").hidden = !!p; $("fSave").hidden = $("fRemove").hidden = !p; $("fPhotoRow").hidden = !!(p && p.photos.length);
  $("fPick").classList.toggle("main", !p); text($("fPick"), p ? "Add photos" : "Choose photos");
  text($("fHow"), (p ? "Agreed " + p.consent + ". " : "") + "Best are 3 to " + PICS + " photos with only this person, the face from the front." + (p ? "" : " Or the person stands 1 to 1.5 m in front of Neo’s nose."));
  pageParts(); $("faces").scrollTop = 0;
}
function ready() {                                       // before pictures are chosen or Neo looks
  const e = !$("fName").value.trim() ? "Write the name first" : !editing && !$("fOk").checked ? "First this person has to agree in writing" : st && (st.auto || st.track) ? "Press STOP first, so that he stands still" : "";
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
  if (files.length > PICS) return problem("Choose up to " + PICS + " photos at a time");
  mine = "send"; problem("");
  let bad = "";
  for (const f of files) {
    busy("Preparing the photos", pictures.length / files.length, pictures.length + " of " + files.length); pageParts();
    try { pictures.push(await small(f)); } catch (_) { bad = "This phone cannot open " + (f.name || "one of the pictures") + ". Choose another one"; break; }
  }
  if (!bad) busy("Sending the photos", 1, "Keep the app open");
  const ok = !bad && await send({ do: "upload", ...data, pictures }, 45000);
  mine = ok ? "wait" : ""; pageParts(); if (bad) problem(bad);
  if (ok) busy("Neo looks at the photos", 0, ""); people();
};
$("fStand").onclick = async () => { if (ready() && await send({ do: "add", ...fields() })) { mine = "wait"; people(); } };
$("fStop").onclick = async () => { await send({ do: "cancel" }); people(); };
$("fForm").onsubmit = async e => {
  e.preventDefault(); if (!editing) return;               // the return key in the form for somebody new
  const f = fields(); document.activeElement.blur();
  if (await send({ do: "edit", name: editing.name, new: f.name, call: f.call, note: f.note })) { form = false; text($("fInfo"), "Saved"); pageParts(); people(); }
};
$("fRemove").onclick = () => {
  const n = editing.name;
  ask("Remove " + n + "? Neo forgets the face, the photos and the greeting.", "Remove", async () => { if (await send({ do: "remove", name: n })) { form = false; text($("fInfo"), n + " was removed"); pageParts(); people(); } });
};
$("fBack").onclick = () => { if (form && !mine) { form = false; pageParts(); } else show("more"); };
$("toFaces").onclick = () => { if (!mine) form = false; text($("fInfo"), ""); pageParts(); $("faces").scrollTop = 0; show("faces"); };
document.addEventListener("visibilitychange", people);
