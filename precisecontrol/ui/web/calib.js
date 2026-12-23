// Calibration page: shows the snapshot, sends requests. It decides nothing itself.
import * as THREE from "three";
import { applyPoses, axisLines, geomObjs, loadModel, realDot, scene, targetDot } from "./view3d.js";

const $ = (id) => document.getElementById(id);
for (const o of [realDot, targetDot, ...axisLines]) o.visible = false;
const send = (kind, args = {}) => fetch("/api/command", {
  method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ kind, args }),
}).catch(() => {});
const signed = (v) => (v > 0 ? "+" : "") + v;

// the see-through arm: same parts, drawn where the simulated arm really is
const ghostMat = new THREE.MeshStandardMaterial({ color: 0x5aa9ff, transparent: true, opacity: 0.35, depthWrite: false });
const ghosts = [];
function addGhost() {
  for (const g of geomObjs) {
    const m = new THREE.Mesh(g.geometry, ghostMat);
    m.matrixAutoUpdate = false;
    scene.add(m);
    ghosts.push(m);
  }
}

let latest = null, rows = [];
$("go").onclick = () => send(latest.step >= 5 ? "restart" : latest.moving ? "check" : "start", { fault: latest.fault });

function build(s) {
  for (const [k, text] of Object.entries(s.faults)) {
    const b = document.createElement("button");
    b.textContent = text; b.dataset.k = k; b.onclick = () => send("restart", { fault: k });
    $("faults").append(b);
  }
  $("steps").replaceChildren(...s.steps.map(() => document.createElement("li")));
  rows = s.motors.map((m, i) => {
    const r = document.querySelector("#motors tbody").insertRow();
    r.innerHTML = `<td>${m.id}</td><td>${m.label}</td><td class="c"></td><td><div class="cbar"><div class="range"></div><div class="now"></div></div></td>
      <td class="a"></td><td class="s"></td><td class="d"></td><td><input type="range" step="0.1" min="${m.lo}" max="${m.hi}" aria-label="${m.label}"></td>`;
    const slider = r.querySelector("input");
    slider.oninput = () => send("hand", { joint: i, deg: +slider.value });
    return { r, slider };
  });
}

function render(s) {
  latest = s;
  if (!rows.length) build(s);
  const done = s.step >= 5;
  for (const b of $("faults").children) b.className = b.dataset.k === s.fault ? "on" : "";
  s.steps.forEach((t, i) => {
    const li = $("steps").children[i];
    li.textContent = t.label + (t.sign ? `  ✓ sign ${signed(t.sign)}` : "");
    li.className = t.sign ? "done" : i === s.step ? "now" : "";
  });
  $("ask-label").textContent = done ? "Done" : `Step ${s.step + 1} of 5 · ${s.steps[s.step].label}`;
  $("instruction").textContent = s.instruction;
  $("message").textContent = s.message;
  $("message").className = s.ok ? "" : "bad";
  $("go").textContent = done ? "Start again" : s.moving ? "Check" : "Start";
  $("match").className = "card " + (s.match ? "yes" : "no");
  $("match").textContent = s.match ? "The program's arm matches the real one." : "The program's arm does NOT match the real one.";
  s.motors.forEach((m, i) => {
    const { r, slider } = rows[i], q = (c) => r.querySelector(c);
    r.className = m.wrong ? "wrong" : m.asked ? "asked" : "";
    q(".c").textContent = m.counts;
    q(".range").style.left = m.min / 40.95 + "%";
    q(".range").style.width = (m.max - m.min) / 40.95 + "%";
    q(".now").style.left = m.counts / 40.95 + "%";
    q(".a").textContent = signed(m.angle) + "°";
    q(".s").textContent = signed(m.sign);
    q(".d").textContent = s.moving ? signed(m.since) : "";
    if (document.activeElement !== slider) slider.value = m.hand;
  });
  applyPoses(s.poses);
  // move the see-through arm with the same function, on its own parts
  applyPoses(s.real_poses, ghosts);
}

async function poll() {
  try {
    const s = await (await fetch("/api/state", { cache: "no-store" })).json();
    $("nolink").hidden = !!s.motors;
    if (s.motors) render(s);
  } catch { $("nolink").hidden = false; }
  setTimeout(poll, 50);
}
loadModel().then(() => { addGhost(); poll(); });
