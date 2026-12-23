// Live screen trial: shows the snapshot, sends requests. It decides nothing about the robot itself.
// One canvas, three views of one scene: the arm, and two close-ups of the tool with a 1 mm grid.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const $ = (id) => document.getElementById(id);
const V = (a) => new THREE.Vector3(...a);
const sign = (v, d = 1) => { const t = Math.abs(v).toFixed(d); return (v < 0 && +t ? "−" : "+") + t; };
const send = (kind, args = {}) => fetch("/api/command", {
  method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ kind, args }),
}).catch(() => {});
const GREEN = 0x46d17f, AXIS = { X: 0xff6b5e, Y: 0x7ddc5a, Z: 0x5b9bff }, GREY = 0x6b7780;

// --- scene ------------------------------------------------------------------------------------
const renderer = new THREE.WebGLRenderer({ canvas: $("gl"), antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setScissorTest(true);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x161c21);
scene.add(new THREE.HemisphereLight(0xffffff, 0x53626e, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.8);
sun.position.set(0.4, -0.7, 1.2);
scene.add(sun);
const table = new THREE.GridHelper(1.0, 20, 0x4a5963, 0x2a343b);   // 5 cm squares
table.rotation.x = Math.PI / 2;
scene.add(table);

const camera = new THREE.PerspectiveCamera(35, 1, 0.01, 10);
camera.up.set(0, 0, 1);                                            // MuJoCo is z-up
const orbit = new OrbitControls(camera, $("p-main"));
const VIEWS = { "3D": [0.4, -0.7, 0.36], Side: [0, -0.9, 0.03], Top: [0, -0.001, 0.95], Front: [0.95, 0, 0.1] };
const LOOK = new THREE.Vector3(0.18, 0, 0.13);
function look(name) { camera.position.copy(LOOK).add(V(VIEWS[name])); orbit.target.copy(LOOK); orbit.update(); }
look("3D");

const HALF = 0.02;                                                 // a close-up shows 40 mm, chosen by eye
const closeup = (dir, up, layer) => {
  const c = new THREE.OrthographicCamera(-HALF, HALF, HALF, -HALF, 0.001, 1);
  c.up.copy(up); c.userData = { dir }; c.layers.enable(layer);
  return c;
};
const sideCam = closeup(new THREE.Vector3(0, -0.06, 0), new THREE.Vector3(0, 0, 1), 1);
const topCam = closeup(new THREE.Vector3(0, 0, 0.06), new THREE.Vector3(0, 1, 0), 2);

const onTop = (o, order = 10) => { o.material.depthTest = false; o.material.transparent = true; o.renderOrder = order; scene.add(o); return o; };
function mmGrid(layer, major) {   // lines every 1 mm (or 10 mm), drawn over the arm
  const p = [], n = 60;
  for (let i = -n; i <= n; i++) if ((i % 10 === 0) === major) p.push(i, -n, 0, i, n, 0, -n, i, 0, n, i, 0);
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(p.map((x) => x / 1000), 3));
  const l = onTop(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: 0xc8d6e0, opacity: major ? 0.3 : 0.1 })), 5);
  l.layers.set(layer);
  if (layer === 1) l.rotation.x = Math.PI / 2;
  return l;
}
const grids = [mmGrid(1, false), mmGrid(1, true), mmGrid(2, false), mmGrid(2, true)];

function label(text, color) {
  const c = document.createElement("canvas"); c.width = c.height = 64;
  const g = c.getContext("2d");
  g.font = "bold 46px system-ui"; g.textAlign = "center"; g.textBaseline = "middle";
  g.lineWidth = 9; g.strokeStyle = "#12171b"; g.strokeText(text, 32, 34);
  g.fillStyle = "#" + new THREE.Color(color).getHexString(); g.fillText(text, 32, 34);
  return new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), depthTest: false }));
}
const flat = (color, opacity = 1) => new THREE.MeshBasicMaterial({ color, opacity, transparent: true, depthTest: false });

// Marks at the tool. Drawn at unit size, then scaled per view, so they look the same in all three.
const tool = new THREE.Group(), target = new THREE.Group(), zero = new THREE.Group();
scene.add(tool, target, zero);
const axes = {};
for (const [name, d] of Object.entries({ X: [1, 0, 0], Y: [0, 1, 0], Z: [0, 0, 1] })) {
  const g = new THREE.Group(), mat = flat(AXIS[name]);
  const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 1.7, 8), mat);
  const tip = new THREE.Mesh(new THREE.ConeGeometry(0.06, 0.18, 14), mat); tip.position.y = 0.93;
  const back = tip.clone(); back.position.y = -0.93; back.rotation.x = Math.PI;
  const text = label(name, 0xffffff); text.scale.setScalar(0.32); text.position.y = 1.2; text.renderOrder = 13;
  g.add(rod, tip, back, text); g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), V(d));
  g.traverse((o) => (o.renderOrder ||= 11));
  axes[name] = { g, mat, text, heads: [tip, back] }; tool.add(g);
}
const hold = new THREE.Mesh(new THREE.TorusGeometry(0.42, 0.035, 10, 48), flat(0xf5b83d)); hold.renderOrder = 12; tool.add(hold);
const realDot = new THREE.Mesh(new THREE.SphereGeometry(0.075, 18, 12), flat(0xffd166)); realDot.renderOrder = 13; tool.add(realDot);
const targetDot = new THREE.Mesh(new THREE.TorusGeometry(0.15, 0.03, 10, 36), flat(GREEN)); targetDot.renderOrder = 14; target.add(targetDot);
for (const r of [0, Math.PI / 2]) {
  const bar = new THREE.Mesh(new THREE.PlaneGeometry(0.36, 0.03), flat(0xffffff, 0.8)); bar.rotation.z = r; bar.renderOrder = 12; zero.add(bar);
}
const line = (color, opacity) => onTop(new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
  new THREE.LineBasicMaterial({ color, opacity })), 9);
const gapLine = line(GREEN, 1), drop = line(0xffffff, 0.35);
const foot = onTop(new THREE.Mesh(new THREE.RingGeometry(0.006, 0.008, 28), flat(0xffffff, 0.45)), 9);
const setLine = (l, a, b) => { l.geometry.setFromPoints([a, b]); l.geometry.computeBoundingSphere(); };

// The turn arrow around the selected joint: the head shows the + direction.
const turn = new THREE.Group();
{
  const arc = 4.6, r = 0.055, mat = flat(0xffffff, 0.95);
  const ring = new THREE.Mesh(new THREE.TorusGeometry(r, 0.0022, 8, 60, arc), mat);
  const head = new THREE.Mesh(new THREE.ConeGeometry(0.0085, 0.022, 14), mat);
  head.position.set(r * Math.cos(arc), r * Math.sin(arc), 0); head.rotation.z = arc;
  const plus = label("+", 0xffffff); plus.scale.setScalar(0.034); plus.position.set(1.4 * r * Math.cos(arc + 0.25), 1.4 * r * Math.sin(arc + 0.25), 0);
  turn.add(ring, head, plus); turn.traverse((o) => (o.renderOrder = 12)); scene.add(turn);
}

// The path the tool really took, so a crooked move is visible.
const TRAIL = 1500, trailPos = new Float32Array(TRAIL * 3);
const trail = onTop(new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0xffd166, opacity: 0.9 })), 8);
trail.geometry.setAttribute("position", new THREE.BufferAttribute(trailPos, 3));
trail.frustumCulled = false;
let trailN = 0;
function addTrail(p) {
  const k = trailN * 3;
  if (trailN && Math.hypot(trailPos[k - 3] - p.x, trailPos[k - 2] - p.y, trailPos[k - 1] - p.z) < 2e-4) return;
  if (trailN === TRAIL) { trailPos.copyWithin(0, 3); trailN--; }
  p.toArray(trailPos, trailN++ * 3);
  trail.geometry.attributes.position.needsUpdate = true;
  trail.geometry.setDrawRange(0, trailN);
}

// --- the arm ----------------------------------------------------------------------------------
const parts = [], ghosts = [];
const ghostMat = new THREE.MeshStandardMaterial({ color: GREEN, transparent: true, opacity: 0.34, depthWrite: false });
async function loadArm() {
  const model = await (await fetch("/api/model")).json(), geo = {};
  await Promise.all(model.meshes.map(async (mesh) => {
    const buf = await (await fetch(`/api/mesh/${mesh.id}`)).arrayBuffer(), [nv, nf] = new Uint32Array(buf, 0, 2);
    let g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(buf, 8, nv * 3), 3));
    g.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, 8 + nv * 12, nf * 3), 1));
    g = g.toNonIndexed(); g.computeVertexNormals();                 // flat faces: crisp printed edges
    geo[mesh.id] = { g, motor: mesh.name.startsWith("sts3215") };
  }));
  for (const gd of model.geoms) {
    const { g, motor } = geo[gd.mesh];
    const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ roughness: 0.65 }));
    m.userData = { body: gd.body, base: new THREE.Color(motor ? 0x39434b : 0xd9dee2) };
    const ghost = new THREE.Mesh(g, ghostMat); ghost.renderOrder = 4;
    for (const o of [m, ghost]) { o.matrixAutoUpdate = false; scene.add(o); }
    parts.push(m); ghosts.push(ghost);
  }
}
function place(objs, poses) {     // MuJoCo gives position, then a row-major 3x3
  poses.forEach((p, i) => objs[i]?.matrix.set(p[3], p[4], p[5], p[0], p[6], p[7], p[8], p[1], p[9], p[10], p[11], p[2], 0, 0, 0, 1));
}
const TINT = { "E-STOP": [0xd62f2f, 0.75], IDLE: [0x161c21, 0.5] };   // [colour, how much]
const glow = new THREE.Color(0x2f7dff), tint = new THREE.Color();

// --- controls: a block of buttons is rebuilt only when it changes, so a click is never lost ------
const cache = {};
function block(id, key, build) {
  const k = JSON.stringify(key);
  if (cache[id] !== k) { cache[id] = k; $(id).replaceChildren(...build()); }
}
function button(text, onclick, on = false, off = false) {
  const b = document.createElement("button");
  b.textContent = text; b.onclick = onclick; b.disabled = off; b.className = on ? "on" : "";
  return b;
}
function el(cls, text = "") { const e = document.createElement("div"); e.className = cls; e.textContent = text; return e; }
const ui = { layout: "full", target: "Auto" };
const LAYOUTS = { arm: "Arm only", close: "Arm + close-ups", full: "Everything" };
function choices() {
  document.body.dataset.layout = ui.layout;
  block("layouts", ui.layout, () => Object.entries(LAYOUTS).map(([k, t]) => button(t, () => { ui.layout = k; choices(); }, ui.layout === k)));
  block("targets", ui.target, () => ["Auto", "Ghost arm", "Ring"].map((t) => button(t, () => { ui.target = t; choices(); }, ui.target === t)));
}
choices();
$("cams").append(...Object.keys(VIEWS).map((n) => button(n, () => look(n))));
$("cams").addEventListener("pointerdown", (e) => e.stopPropagation());
let last = null;
$("estop").onclick = () => send(last?.jog.estop ? "clear_estop" : "estop");
$("poslock").onclick = () => send("position_lock", { on: !last?.jog.position_lock });
$("block").onclick = () => send("sim_block");

// --- one snapshot -> the whole screen ------------------------------------------------------------
let anchor = null;                 // centre of the close-ups. It stays put, or small moves would be invisible
const goal = new THREE.Vector3();
function render(s) {
  last = s;
  const j = s.jog, L = s.live, joint = j.coord === "JOINT", tcp = s.tcp_measured;
  document.body.dataset.state = L.status;
  $("mode").textContent = j.coord;
  $("what").textContent = joint ? s.joints[j.joint].label : "Tool point";
  $("speed").textContent = `${j.override}`;
  $("lockfact").hidden = $("lockbox").hidden = joint;
  $("lock").textContent = j.lock;
  $("s-name").textContent = L.status; $("s-text").textContent = L.text;
  $("estop").textContent = j.estop ? "Clear E-STOP" : "E-STOP"; $("estop").className = j.estop ? "on" : "";
  $("pad").textContent = s.inputs.Pad ? "Gamepad connected" : "No gamepad, use the buttons";
  $("block").textContent = L.blocked ? "Free the arm" : "Pretend the arm is blocked"; $("block").className = L.blocked ? "on" : "";

  if (!$("dro").children.length) {
    $("dro").append(el("h"), el("h", "mm from base"), el("h", "moved"));
    for (const a of "XYZ") $("dro").append(el("n", a), el("v"), el("d"));
    const b = button("Zero", () => { send("zero"); trailN = 0; });
    b.title = "Start counting “moved” from here"; b.addEventListener("pointerdown", (e) => e.stopPropagation());
    $("dro").append(b);
  }
  [..."xyz"].forEach((a, i) => {
    const row = $("dro").children, v = L.moved[a];
    row[4 + 3 * i].textContent = sign(tcp[a]);
    row[5 + 3 * i].textContent = sign(v); row[5 + 3 * i].className = Math.abs(v) >= 0.05 ? "d moved" : "d";
  });
  const bad = L.status === "NOT FOLLOWING";
  $("gap").className = bad ? "bad" : "";
  $("gap").innerHTML = `<b>${L.gap.mm.toFixed(1)} mm</b>from target`;

  // right column
  block("coords", [s.coords, j.coord], () => s.coords.map((c) => button(c.name, () => send("set_coord", { to: c.name }), c.name === j.coord, !c.built)));
  block("overrides", j.override, () => s.overrides.map((o) => button(o, () => send("set_override", { to: o }), o === j.override)));
  block("locks", j.lock, () => s.locks.map((l) => button(l, () => send("set_lock", { to: l }), l === j.lock)));
  $("step").textContent = `one step = ${joint ? "" : s.step.mm + " mm or "}${s.step.deg}°`;
  block("axes", [s.axes, joint], () => [...s.axes, { name: "Gripper" }].map((a, i) => {
    const row = el("axis" + (a.selected ? " sel" : "") + (a.locked ? " locked" : "")), grip = a.name === "Gripper";
    const go = (v) => () => (grip ? send("gripper", { value: v }) : send("jog", { axis: a.name, value: v }));
    const pick = joint && !grip;
    const name = pick ? button(s.joints[i].label, () => send("select_joint", { to: i })) : el("", { P: "Pitch", R: "Roll" }[a.name] ?? a.name);
    name.classList.add("name");
    // pressing a joint's step also selects it, so the picture always shows the joint that moves
    const press = (v) => () => { if (pick && !a.selected) send("select_joint", { to: i }).then(go(v)); else go(v)(); };
    row.append(button(grip ? "Close" : "−", press(-1), false, a.locked), name, button(grip ? "Open" : "+", press(1), false, a.locked));
    return row;
  }));
  $("poslock").textContent = j.position_lock ? "Position locked, press to unlock" : "Lock position";
  $("poslock").className = "wide" + (j.position_lock ? " on" : "");
  if (!$("joints").children.length) for (const q of s.joints) {
    const r = el("joint"); r.innerHTML = '<span></span><div class="rail"><i class="t"></i><i class="m"></i></div><span class="deg"></span>';
    r.firstChild.textContent = q.label; $("joints").append(r);
  }
  s.joints.forEach((q, i) => {
    const r = $("joints").children[i], pct = (v) => Math.max(0, Math.min(100, (100 * (v - q.lo)) / (q.hi - q.lo))) + "%";
    r.className = "joint" + (q.selected ? " sel" : "");
    r.querySelector(".t").style.left = pct(q.target); r.querySelector(".m").style.left = pct(q.measured);
    r.querySelector(".deg").textContent = sign(q.measured) + "°";
  });

  // 3D
  place(parts, s.poses); place(ghosts, L.ghost);
  const [tc, tk] = TINT[L.status] ?? [0, 0];
  for (const p of parts) {
    const sel = L.joint && p.userData.body === L.joint.body && L.status !== "E-STOP";
    p.material.color.copy(p.userData.base).lerp(tint.set(tc), tk);
    if (sel) p.material.color.lerp(glow, 0.65);
    p.material.emissive.copy(glow).multiplyScalar(sel ? 0.35 : 0);
  }
  const at = V([tcp.x, tcp.y, tcp.z]).divideScalar(1000), t = s.tcp_target, want = V([t.x, t.y, t.z]).divideScalar(1000);
  const apart = L.gap.mm > 1 || Math.abs(L.gap.deg) > 0.6;          // closer than this, the ghost only flickers
  const asGhost = ui.target === "Ghost arm" || (ui.target === "Auto" && joint);
  ghosts.forEach((g, i) => {                                        // only the parts that are really off
    const a = s.poses[i], b = L.ghost[i];
    g.visible = asGhost && apart && b.some((v, k) => Math.abs(v - a[k]) > (k < 3 ? 5e-4 : 5e-3));
  });
  target.visible = !asGhost; target.position.copy(want);
  gapLine.visible = apart; setLine(gapLine, at, want);
  tool.position.copy(at); zero.position.copy(V(L.zero));
  setLine(drop, at, new THREE.Vector3(at.x, at.y, 0)); foot.position.set(at.x, at.y, 0);
  hold.visible = j.position_lock;
  "XYZ".split("").forEach((a, i) => {
    const x = axes[a], free = s.free_axes[i];
    x.g.visible = !joint; x.mat.color.set(free ? AXIS[a] : GREY); x.mat.opacity = free ? 1 : 0.35;
    x.heads.forEach((h) => (h.visible = free)); x.text.material.opacity = free ? 1 : 0.45;
  });
  turn.visible = !!L.joint;
  if (L.joint) { turn.position.copy(V(L.joint.pos)); turn.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), V(L.joint.axis)); }
  addTrail(at);
  if (!anchor) { anchor = at.clone(); goal.copy(at); }
  if (Math.max(...at.clone().sub(goal).toArray().map(Math.abs)) > 0.014) goal.copy(at);   // near the edge: re-centre
}

// --- drawing ----------------------------------------------------------------------------------
let W = 0, H = 0;
function view(id, cam, size) {
  const r = $(id).getBoundingClientRect(), o = $("stage").getBoundingClientRect();
  if (!r.width) return;
  const y = o.bottom - r.bottom, x = r.left - o.left;
  renderer.setViewport(x, y, r.width, r.height); renderer.setScissor(x, y, r.width, r.height);
  const main = cam === camera, aspect = r.width / r.height;
  if (main) cam.aspect = aspect; else { cam.left = -HALF * aspect; cam.right = HALF * aspect; }
  cam.updateProjectionMatrix();
  for (const g of [tool, target, zero]) g.scale.setScalar(size);
  for (const o of [hold, targetDot]) o.quaternion.copy(cam.quaternion);        // rings face the viewer
  zero.quaternion.copy(cam.quaternion);
  drop.visible = foot.visible = table.visible = main;
  const across = cam === sideCam ? "Y" : cam === topCam ? "Z" : "";  // this axis points at you: it would only hide the tool
  const t = turn.visible, was = across && axes[across].g.visible;
  if (!main) { turn.visible = false; axes[across].g.visible = false; }
  renderer.render(scene, cam);
  turn.visible = t; if (across) axes[across].g.visible = was;
}
export function draw() {
  const w = $("stage").clientWidth, h = $("stage").clientHeight;
  if (w !== W || h !== H) renderer.setSize((W = w), (H = h), false);
  if (!anchor) return;
  anchor.lerp(goal, 0.2);
  for (const c of [sideCam, topCam]) { c.position.copy(anchor).add(c.userData.dir); c.lookAt(anchor); }
  // the grid sits on whole millimetres of the base frame
  const mm = anchor.clone().multiplyScalar(100).round().divideScalar(100);
  for (const g of grids) g.position.copy(mm);
  view("p-main", camera, 0.075); view("p-side", sideCam, 0.013); view("p-top", topCam, 0.013);
}
function loop() { requestAnimationFrame(loop); draw(); }

async function poll() {
  try {
    const s = await (await fetch("/api/state", { cache: "no-store" })).json();
    $("nolink").hidden = !!s.live;
    if (s.live) render(s);
  } catch { $("nolink").hidden = false; $("nolink").textContent = "The program stopped. This picture is old."; }
  setTimeout(poll, 40);
}
loadArm().then(() => { poll(); loop(); });
