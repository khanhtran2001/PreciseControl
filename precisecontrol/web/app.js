// PreciseControl dashboard: polls /api/state and draws the MuJoCo twin with three.js.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const $ = (id) => document.getElementById(id);
const fmt = (v, d = 1) => (v === null || v === undefined ? "–" : (v >= 0 ? "+" : "") + v.toFixed(d));

// ---------------------------------------------------------------- 3D view
const view = $("view");
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
view.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0a0e11);
const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 10);
camera.up.set(0, 0, 1); // MuJoCo is z-up
camera.position.set(-0.35, -0.5, 0.45);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0.15, 0, 0.1);
controls.update();
scene.add(new THREE.HemisphereLight(0xffffff, 0x334455, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 1.4);
sun.position.set(0.5, -0.6, 1.2);
scene.add(sun);
const grid = new THREE.GridHelper(1.0, 20, 0x3a4a56, 0x1d262d);
grid.rotation.x = Math.PI / 2;
scene.add(grid);
scene.add(new THREE.AxesHelper(0.08));

function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
window.addEventListener("resize", resize);
resize();

const armMat = new THREE.MeshStandardMaterial({ color: 0xf2c230, metalness: 0.1, roughness: 0.6 });
const geomObjs = [];

async function loadModel() {
  const model = await (await fetch("/api/model")).json();
  const geoms = {};
  await Promise.all(model.meshes.map(async (mesh) => {
    const buf = await (await fetch(`/api/mesh/${mesh.id}`)).arrayBuffer();
    const [nv, nf] = new Uint32Array(buf, 0, 2);
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(buf, 8, nv * 3), 3));
    g.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, 8 + nv * 12, nf * 3), 1));
    g.computeVertexNormals();
    geoms[mesh.id] = g;
  }));
  for (const gd of model.geoms) {
    const obj = new THREE.Mesh(geoms[gd.mesh], armMat);
    obj.matrixAutoUpdate = false;
    scene.add(obj);
    geomObjs.push(obj);
  }
}

function sphere(color, r) {
  const s = new THREE.Mesh(new THREE.SphereGeometry(r, 16, 12),
    new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.9 }));
  s.renderOrder = 10;
  scene.add(s);
  return s;
}
const targetDot = sphere(0x3ccf6e, 0.007);
const realDot = sphere(0xff8c1a, 0.006);
const axisColors = [0xff4d4d, 0x4dff4d, 0x4d80ff];
const axisLines = axisColors.map((c) => {
  const g = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(-0.08, 0, 0), new THREE.Vector3(0.08, 0, 0)]);
  const l = new THREE.Line(g, new THREE.LineDashedMaterial({ color: c, dashSize: 0.006, gapSize: 0.004, depthTest: false }));
  l.computeLineDistances();
  l.renderOrder = 9;
  scene.add(l);
  return l;
});
axisLines[1].rotation.z = Math.PI / 2;
axisLines[2].rotation.y = -Math.PI / 2;

const m4 = new THREE.Matrix4();
function applyPoses(poses) {
  poses.forEach((p, i) => {
    const o = geomObjs[i];
    if (!o) return;
    // MuJoCo xmat is row-major 3x3
    m4.set(p[3], p[4], p[5], p[0], p[6], p[7], p[8], p[1], p[9], p[10], p[11], p[2], 0, 0, 0, 1);
    o.matrix.copy(m4);
  });
}

function animate() {
  requestAnimationFrame(animate);
  renderer.render(scene, camera);
}
animate();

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
