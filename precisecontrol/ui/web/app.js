// PreciseControl dashboard: polls /api/state and fills the panels. The 3D view is view3d.js.
import { applyPoses, axisLines, loadModel, realDot, targetDot } from "./view3d.js";

const $ = (id) => document.getElementById(id);
const fmt = (v, d = 1) => (v === null || v === undefined ? "–" : (v >= 0 ? "+" : "") + v.toFixed(d));

// ---------------------------------------------------------------- panels
const jointRows = [];
function buildJoints(joints) {
  const box = $("joints");
  box.innerHTML = "";
  for (const j of joints) {
    const row = document.createElement("div");
    row.className = "joint";
    row.innerHTML = `<span class="name">${j.label}</span>
      <div class="bar"><div class="z"></div><div class="t"></div><div class="m"></div></div>
      <span class="deg"></span>`;
    box.appendChild(row);
    jointRows.push(row);
  }
}

function pct(v, lo, hi) { return Math.max(0, Math.min(100, (100 * (v - lo)) / (hi - lo))); }

function render(s) {
  const st = s.jog;
  $("robot").textContent = { sim: "SIMULATION", mirror: "REAL · mirror (read-only)", armed: "REAL ARM" }[s.source];
  $("robot").className = "pill" + (s.source === "armed" ? " real" : "");
  $("control").textContent = "control: " + (s.control || "gamepad");
  $("pad").textContent = s.pad.connected ? "🎮 " + s.pad.name : "controller disconnected";
  $("pad").className = "pill" + (s.pad.connected ? "" : " bad");
  $("clock").textContent = s.t.toFixed(1) + " s";

  const big = $("state");
  if (st.estop) { big.textContent = "E-STOP"; big.className = "big estop"; }
  else if (st.position_lock) { big.textContent = "POSITION LOCKED"; big.className = "big locked"; }
  else if (st.deadman) { big.textContent = st.homing ? "HOMING" : "ENABLED"; big.className = "big enabled"; }
  else { big.textContent = "IDLE · hold R1"; big.className = "big idle"; }

  const cart = st.mode === "cartesian";
  $("mode").textContent = cart ? "CARTESIAN" : "JOINT";
  $("speed").textContent = st.speed;
  $("selected").textContent = cart ? "Tool point X · Y · Z · pitch, roll on J5" : st.joint_name;
  $("lockcard").style.opacity = cart ? 1 : 0.4;
  document.querySelectorAll("#axes span").forEach((el) => {
    const free = s.free_axes[+el.dataset.ax];
    el.className = !cart ? "" : free ? "free" : "locked";
  });
  $("lockname").textContent = cart ? st.lock + (st.at_limit ? " · REACH LIMIT" : "") : "(Cartesian mode only)";

  const rows = $("tcp").rows;
  rows[2].cells[0].textContent = s.source === "sim" ? "sim" : "real";
  for (const [r, p] of [[1, s.tcp_target], [2, s.tcp_measured]]) {
    const v = p ? [p.x, p.y, p.z, p.pitch] : [null, null, null, null];
    v.forEach((x, k) => (rows[r].cells[k + 1].textContent = fmt(x)));
  }

  if (!jointRows.length) buildJoints(s.joints);
  s.joints.forEach((j, i) => {
    const row = jointRows[i];
    row.className = "joint" + (j.selected ? " sel" : "");
    row.querySelector(".t").style.left = pct(j.target, j.lo, j.hi) + "%";
    const m = row.querySelector(".m");
    m.style.display = j.measured === null ? "none" : "";
    if (j.measured !== null) m.style.left = pct(j.measured, j.lo, j.hi) + "%";
    row.querySelector(".deg").textContent = fmt(j.measured ?? j.target, 2) + "°";
  });

  $("message").textContent = st.message;
  const ev = $("events");
  ev.innerHTML = s.events.slice().reverse()
    .map((e) => `<li class="${/FAULT|E-STOP|HANDOFF/.test(e.text) ? "fault" : ""}">${e.t.toFixed(2)}  ${e.text}</li>`).join("");

  if (s.poses) applyPoses(s.poses);
  if (s.tcp_target) {
    const p = s.tcp_target;
    targetDot.position.set(p.x / 1000, p.y / 1000, p.z / 1000);
    axisLines.forEach((l, k) => { l.position.copy(targetDot.position); l.visible = cart && s.free_axes[k]; });
  }
  realDot.visible = s.source !== "sim" && !!s.tcp_measured;
  if (s.tcp_measured) realDot.position.set(s.tcp_measured.x / 1000, s.tcp_measured.y / 1000, s.tcp_measured.z / 1000);
}

// ---------------------------------------------------------------- polling
async function poll() {
  try {
    const r = await fetch("/api/state", { cache: "no-store" });
    const s = await r.json();
    $("nolink").hidden = !!s.jog;
    if (s.jog) render(s);
  } catch (e) {
    $("nolink").hidden = false;
  }
  setTimeout(poll, 50);
}

loadModel().then(poll).catch((e) => { $("nolink").textContent = "Could not load the model: " + e; $("nolink").hidden = false; });
