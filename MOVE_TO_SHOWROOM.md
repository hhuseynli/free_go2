# Moving Neo from the office to the showroom

For the day of the move. Phases 1 to 7 need no programming. **[SSH]** marks a step for the person with computer access; the
commands are in the technical part at the end. How he is used and tested once he is there: [SHOWROOM.md](SHOWROOM.md) (same folder in the code repository, `~/free_go2` on Neo).

Taken from the code and the notes on 2026-12-24. **The move itself has never been done.** "Not tried" means exactly that.

## Four rules

1. **Neo moves only with a person beside him who holds the remote.** STOP in the app needs Wi-Fi, the remote does not.
2. **Only in an area without cars.** He cannot protect cars yet.
3. **Do not trust a saved charger position.** It is a point on the map, and the map drifts. The printed tag decides. In a new place, or
   after the charger was moved, always dock once with "Dock from here" before anybody presses "Go charge".
4. **No face is stored before that person has agreed in writing.** A photo needs its own yes.

## Decide first: which Wi-Fi?

**The card dispenser is the open problem.** It only knows the office Wi-Fi. Its page shows the Wi-Fi name but has no place to change it, and
we do not have the source of its program. On another Wi-Fi: no cards.

| | Way A: take the office Wi-Fi along (recommended, not tried) | Way B: use the showroom's Wi-Fi |
|---|---|---|
| What | A router in the showroom with the **same name, password, security type and address range** as the office, and the same fixed addresses for Neo and the dispenser | Neo and the phones join the showroom's Wi-Fi |
| Dispenser | should join by itself | needs new settings from whoever programmed it |
| Neo | should join by himself | already stored on him since 2026-12-24 (most probably `NEO_Motors`, ask to be sure); joining it was not tried yet |
| Phones | app, certificate and alerts should stay as they are | new address, new certificate, alerts again, on every phone |

For both: devices on the Wi-Fi must be able to reach each other (often blocked on guest networks), and there must be no login page. Use a
staff-only Wi-Fi: whoever is on it can drive Neo. The router needs internet for alerts to phones; driving, greeting and cards do not.

## What depends on the place

| Thing | Saved where (Jetson) | In the new place |
|---|---|---|
| Neo's Wi-Fi address | given by the router | way A: the same; way B: new. The cable address 192.168.123.18 never changes |
| Certificate for the phones | `~/cert`, made for **one address** | way B: make again, install on every phone |
| App on the home screen, alerts | on the phone; the list in `push/` | way B: add again from the new address |
| Dispenser's Wi-Fi | inside the dispenser | see above. Neo looks for the name `carddispenser.local` |
| Map, charger position, lines | `maps/` | **make again**. Put the office one aside, do not delete it |
| Charger tag | paper on the charger's frame | travels with the charger. Same tag, same size, nothing to teach |
| Working hours, time zone | `work.json` | set in the app. The time zone comes from the phone that sets them |
| Volume | `VOLUME` in `showroom.env`, 0 to 10, now 10 if not set | not in the app [SSH] |
| Settings | `showroom.env`: `MIC`, `CAM_UP`, `VOLUME`, `TLS_CERT`, `TLS_KEY` | normally unchanged |
| Known people | `faces/` | travel with him. Ask whether their consent covers the showroom |
| Sounds, models, program | on the Jetson | travel with him |
| Allowed area | nowhere: **there is no area limit in the program**, only lines on the map | tape, real barriers, lines |

---

## Phase 1. Days before, in the office

- [ ] Way A or B is decided, and somebody is responsible for the dispenser. **Check for A:** switch the office router off and the other on, in the
      office: the app opens at the usual address, More, For engineers shows "Card dispenser: online".
- [ ] Way B: the showroom's Wi-Fi is stored on the Jetson. Most probably it is `NEO_Motors`: stored since 2026-12-24 together with `NEO` and `NEO SERVICE`, used only where the office Wi-Fi is not in reach. **Check:** ask the showroom for the name; another one: [SSH, T1].
- [ ] Look at the showroom. **Check with a tape measure:**
  - a wall for the charger, a socket near it, **2 m free in front of it**, and room on both sides (he sidesteps up to 90 cm to line up)
  - an area without cars; no stairs or edges without a real barrier
  - passages: he needs about 84 cm to turn round
  - glass, mirrors, shiny or very dark surfaces, low things: write each down, it gets a line and tape
  - lamps or sun that would shine on the tag
  - a flat, dry, hard floor for the charging pad. Carpet: not tried
- [ ] Print a spare tag: `tag36h11_id0_100mm_A4.pdf`, at **100 % / actual size**. **Check:** the black square measures exactly **100 mm**.
      Not the 150 mm file: he would misjudge every distance.
- [ ] Photograph charger, frame and tag from the front and from the side. Mark the charger's place in the office with tape.
- [ ] Consent forms: one per person in "People he knows". Remove who does not agree.
- [ ] A sign for the entrance: a robot with cameras is walking here.
- [ ] Everything works in the office: he docks and charges, a card comes, the test alert arrives. A fault from here is hard to find there.
- [ ] Backup made and `check.py` ends with "Ready." [SSH, T1].

## Phase 2. Packing

**On the last day, in this order**
- [ ] App: More, Working mode, **Manual**. Important: in Automatic he gets off the charger **by himself** during working hours, also after a
      restart. **Check:** it says "He only walks when somebody tells him to".
- [ ] "Go charge". **Check:** the app says he is on the charger; wait for 90 % or more.
- [ ] Office map put aside, program stopped [SSH, T2].
- [ ] Nobody has SSH? Leave the map. See "Without SSH" in phase 3; the way back gets longer.
- [ ] Neo is **lying down**. Switch him off as in the Unitree manual, then unplug the charger.

**Take along**
- [ ] Neo, the remote **and its charger**
- [ ] charging pad with its frame and the tag on it, power supply, cable, extension lead
- [ ] card dispenser, its cable, enough cards
- [ ] router (way A), network cable for a laptop (reaches Neo without Wi-Fi)
- [ ] laptop with SSH access, a phone with the app
- [ ] spare tag, tape for the floor, tape for glass, barriers, tape measure, the sign
- [ ] consent forms, this page and SHOWROOM.md on paper

Carry him by the body. Do not push or turn the camera on his back: its angle is measured, and if it moves the double picture has to be fitted again.

## Phase 3. Arriving. He does not walk yet

**Charger**
- [ ] Pad flat against the wall, frame behind it as in the photos, 2 m free in front. **Check:** it does not slide or rock.
- [ ] Tag flat, clean, not covered, no lamp or sun on it. **Check:** in a phone photo from 1.5 m, at his height, black and white are clear.

**Network**
- [ ] Router on, then dispenser on, then Neo on, lying **on the floor beside the pad**. His program should start by itself in a few minutes (switched on in
      the office, not tried with a real restart). If not: [SSH, T3].
- [ ] Way B: find the address, make the certificate [SSH, T3].
- [ ] Phone on the **same Wi-Fi**, open `http://<address>:8080`. **Check:** it finds Neo, not "Looking for Neo".
- [ ] More, For engineers. **Check:** LiDAR points a number, Depth camera with fps, Card dispenser online, Internet yes, Speech server yes.
- [ ] Way B, on each phone: delete the old Neo icon, open `http://<address>:8080/setup`, follow the steps. **Check:** "Send a test alert", close the app, it
      arrives in 10 seconds. "Sent" is not "arrived".
- [ ] More, Working mode still says **Manual**.
- [ ] "Give card". **Check:** a card comes out and the app says "Card taken".

**Map**
- [ ] Open Map. **Check:** no office walls. If there are any: [SSH, T2].
- [ ] Do not start with `--fresh-map` here: lines drawn in such a session are **not saved**, and office lines may come back at the next start.

*Without SSH:* let him lie or stand with the program running for a minute, then Map, "Clear map". This also deletes the office lines. "Clear map" does
**not** forget the charger's position, so do not press "Go charge" before he has charged here once.

## Phase 4. First walk, remote in hand

One person holds the remote, nobody else is in the area. Stop at the first step that fails.

- [ ] **The remote works.** Stand him up with it, move him a little, let go: he stops.
- [ ] **STOP works.** SHOWROOM.md, tests 1 and 2 (STOP in the app; phone loses the Wi-Fi).
- [ ] **Docking.** Drive him to about 1.5 m in front of the tag, facing it. More, Charger, "Dock from here". **Check:** he lies down, the app says
      "On the charger", and the current in amperes is **positive** (about +8 A). Lying there without a positive current is not charging.
- [ ] **Leaving.** 1.5 m behind him free? "Get off the charger". **Check:** backs out about 1 m and stands.
- [ ] Dock twice more. **Check:** three out of three charged.
- [ ] **The room.** Drive slowly once round the whole area. **Check:** Map shows the walls where they are.
- [ ] **Lines.** At each glass, step or low thing: half a metre away, facing it, Map, "Add a line". Each line is 1.2 m wide: a long window needs several.
      **Check:** drive slowly at each one, he stops. Stairs need a real barrier as well.
- [ ] **Way home.** From a place he has walked: "Go charge". **Check:** he charges.
- [ ] **Map survives.** With him lying on the charger, restart the program [SSH, T3]. **Check:** Map still shows the room and **the lines**.
- [ ] **On his own.** "Let him live", a person with the remote beside him all the time. On the charger he waits until 90 %. Then the rest of the table in SHOWROOM.md.
- [ ] **Loudness.** Listen from the other end of the room. Change: [SSH, T4].
- [ ] New known people: consent signed first, then More, "Add somebody", standing 1 to 1.5 m in front of his nose.

## Phase 5. Opening day

- [ ] "Every morning, 2 minutes" in SHOWROOM.md.
- [ ] Sign at the entrance, tape and barriers in place, no car in his area.
- [ ] It is agreed **by name** who holds the remote, and when they are relieved. Nobody free: he stays on the charger, Working mode Manual.
- [ ] More, Alerts: nothing new. The test alert arrives on the phone of whoever is responsible.
- [ ] One card given and taken.
- [ ] Look at the tag again when the light has changed (sun, evening, showroom lamps), and dock once in that light.
- [ ] Automatic mode only if the owner has allowed it, and only while somebody with the remote is there. Set the hours with a phone that shows the local time.
      **Check:** the app says "Working until ..." or "Off work until ..." correctly.
- [ ] Evening: "Go charge". **Check:** charging.

## Phase 6. If something goes wrong

**Danger: remote first, then STOP in the app.** More cases are in SHOWROOM.md, "When something is wrong".

| What you see | Likely reason | Do |
|---|---|---|
| App does not open | phone on another Wi-Fi, new address, or devices may not reach each other | check the Wi-Fi of the phone; [SSH, T3] over the cable |
| Opens with 8080, not with https / no microphone | certificate is for the old address | make it again, then `/setup` on the phone |
| Test alert does not come | no internet, or alerts still belong to the old address | More, For engineers, Internet; switch alerts on again on that phone |
| "Dispenser is offline" for some seconds | its Wi-Fi has gaps of 2 to 15 s, known | wait. Always offline: wrong Wi-Fi, see "Decide first" |
| "Tag 0 not found" | light on the tag, covered, too far, wrong size | more even light, clean it, start at 1.5 m |
| Lies down, does not charge | pad unplugged, pad moved, or he lies beside its middle | check the plug, push the pad to its marks, dock again |
| "Charger not on the map yet" | he has not charged here yet | "Dock from here" |
| Walks to a wrong place for charging | old charger position | STOP. Drive him to the tag, "Dock from here" |
| "Neo does not know where it is yet" when adding a line | he is still looking for his place on an old map | let him walk with the remote beside him; else Clear map, dock, draw the lines again |
| Office walls or lines on the map | the office map was not put aside | [SSH, T2] |
| Gets off the charger by himself | Working mode Automatic, or "Let him live" is on and he is charged | STOP, then Working mode Manual |
| Works at wrong hours | hours set with a phone in another time zone, or the Jetson's clock is wrong | set the hours again; [SSH, T3] `date -u` |

Nothing helps: let him lie, switch him off, unplug the charger, call the technical person. Photograph the app (More, Events) first.

## Phase 7. Back to the office

- [ ] Working mode **Manual**, "Go charge", then pack as in phase 2.
- [ ] Put the **showroom** map aside in the same way, for the next visit, and bring the office one back [SSH, T5].
- [ ] Charger on its tape marks.
- [ ] Way B: the dispenser needs the office Wi-Fi again. Phones need the old certificate; if it was kept on them, the old address should work as before (not tried).
- [ ] Neo's zero point is new after a restart, so the old map does not fit at once. He looks for his place on it while he walks.
      **Check:** More, Events: "Found my place on the old map".
- [ ] "Dock from here" once, before "Go charge". **Check:** positive current. Then check one office line by driving at it slowly.
- [ ] Test alert, one card.

---

# Technical part (SSH)

`ssh unitree@<address>`; by cable always `192.168.123.18`, laptop set to `192.168.123.100/24`. Details: `connect.md` in the office project folder (not in git).
Another robot has used the same Wi-Fi address: the right Jetson is the one with `~/free_go2`. Stop the program only while Neo is **lying down**.

**T1. Days before**
```bash
cd ~/free_go2/go2_brain && python3 check.py            # must end with "Ready."; also read the lines with "--"
crontab -l | grep start_at_boot                        # there: starts after power-on. Else ./start_at_boot.sh on
# Way B, now, while there is still a connection (not tried on Neo). It joins when that Wi-Fi is there:
sudo nmcli con add type wifi ifname wlan0 con-name showroom ssid "<name>"
sudo nmcli con modify showroom wifi-sec.key-mgmt wpa-psk
sudo nmcli con edit showroom                           # set wifi-sec.psk <password> / save / quit : not in the shell history
```
If the Jetson's code is to be updated, do it now and not on the day of the move. Compare it with git first: installs are copied, it is not always a clean checkout.

**T2. Put the office aside** (after "Go charge", Manual, lying)
```bash
cd ~/free_go2/go2_brain && ./run_showroom.sh stop      # first: the running program writes the map every 30 s
umask 077; P=~/places/office; [ -e $P ] && mv $P ${P}_$(date +%Y%m%d_%H%M%S); mkdir -p $P
for f in showroom.env work.json; do [ -f $f ] && cp -p $f $P/; done
[ -d ~/cert ] && cp -a ~/cert $P/cert
[ -d maps ] && mv maps $P/maps
ls -la $P $P/maps                                      # last.npz, dock.json, and walls.json if there were lines
```
With no `maps/` the next start begins an empty map; the program makes the folder itself. `$P` holds a private key: it stays on the Jetson.
Leave `faces/` and `push/` where they are: a copy of `faces/` would survive when somebody withdraws consent.

**T3. In the showroom**
```bash
ip -4 addr show wlan0                                  # Neo's Wi-Fi address; reserve it in the router
date -u                                                # right? the working hours depend on it
cd ~/free_go2/go2_brain
./make_cert.sh                                         # way B only. It must print the Wi-Fi address, NOT 192.168.123.x
./run_showroom.sh stop; ./run_showroom.sh              # Neo lying. Loads the certificate
python3 check.py
python3 dispenser.py --status                          # not found although it is on this Wi-Fi? Name lookup may be blocked:
./run_showroom.sh --dispenser-host <its address>       # works until the next start only, there is no setting for it
tail -50 wander.log
```
`192.168.123.x` from `make_cert.sh` means the Wi-Fi was not connected: connect it and run it again.
A new certificate has a new authority: every phone must install and trust it again, even if the address stayed the same.

**T4. Volume:** `VOLUME=<0-10>` in `showroom.env`, then restart. He chimes when the value changes.

**T5. Back to the office**
```bash
cd ~/free_go2/go2_brain                                # first T2 again, with P=~/places/showroom
P=~/places/office; cp -a $P/maps maps
for f in showroom.env work.json; do [ -f $P/$f ] && cp -p $P/$f .; done
grep mode work.json                                    # must say manual
cp -p $P/cert/* ~/cert/                                # only if Neo has the office address again
./run_showroom.sh; tail -f wander.log                  # "The saved map does not fit here ... looking around" is normal
```
`work.json` brings the old mode back. If it says auto, do not start: he may leave the charger by himself. Change it to manual in the file first.

---

# What in SHOWROOM.md is out of date (2026-12-24)

- **"Setting up the room", step 2 (`--fresh-map`) with step 4 (lines):** lines are not saved in a `--fresh-map` session, and the lines of the last place come back at the next
  start. Put `maps/` aside instead (T2), or restart normally before drawing.
- **"Clear map, dock once":** Clear map keeps the old charger position. Right order: Clear map, "Dock from here", only then "Go charge".
- **`pip3 install --user pywebpush`:** `alerts.py` now asks for `pip3 install --target ~/push_lib "pywebpush<2" "py-vapid<1.9"`, so that nothing else on the robot changes.
  `check.py` does not look in that folder and may call pywebpush missing although alerts work: the test alert decides.
- **`git checkout neo-next` on the Jetson:** installs are copied there now; compare first (T1).
- **`MIC=plughw:2,0`:** only for an extra USB microphone. Without a setting the one in his head is used.
- **Test 3 ("then `--life` for a few minutes" for lying and sitting):** he no longer sits or naps by himself. Use "Lie down" and "Stand up".
- **Missing:** working mode and hours in the app, the `/setup` page with the certificate and alerts, start after power-on.

# Proposals (not built)

| Proposal | Benefit | Effort |
|---|---|---|
| **One profile per place**: `place.sh save / use office / showroom` for `maps/`, `work.json`, `showroom.env`, `~/cert`; sets Manual, refuses unless he lies still | replaces T2 and T5, no forgotten step | small |
| **Save lines with `--fresh-map` too**, and start with none of the old ones | a safety gap closed | very small, plus exam |
| **"Clear map" also forgets the charger** | "Go charge" cannot lead to the old place | very small, plus exam |
| `DISPENSER_HOST` in `showroom.env` | cards when the name is not found, also after a restart | very small |
| Certificate for a **name** instead of an address | phones keep working when the address changes | medium; every phone must be able to look the name up |
| Wi-Fi setting on the dispenser's own page | dispenser moves without its programmer | medium, needs its source code |
| Working mode falls back to Manual when he does not know the place | no walk by himself in a new place | small, plus exam |
| Show place name, volume and Neo's clock in the app | mistakes are seen without SSH | small |
