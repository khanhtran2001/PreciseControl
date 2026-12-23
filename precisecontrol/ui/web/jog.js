// Jog page: shows the snapshot, sends requests. It decides nothing itself.
import { applyPoses, axisLines, loadModel, realDot, targetDot } from "./view3d.js";

const $ = (id) => document.getElementById(id);
const fmt = (v, d = 1) => (v >= 0 ? "+" : "") + v.toFixed(d);
realDot.visible = false;

const send = (kind, args = {}) => fetch("/api/command", {
  method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ kind, args }),
}).catch(() => {});

// Rebuild a block of buttons only when its content changes, so a click is never lost in a redraw.
const cache = {};
function block(id, key, build) {
  const k = JSON.stringify(key);
  if (cache[id] === k) return;
  cache[id] = k;
  $(id).replaceChildren(...build());
}
function button(text, onclick, { on = false, off = false } = {}) {
  const b = document.createElement("button");
  b.textContent = text; b.onclick = onclick; b.disabled = off; b.className = on ? "on" : "";
  return b;
}
function el(tag, cls, text) { const e = document.createElement(tag); e.className = cls; e.textContent = text ?? ""; return e; }

let latest = null;
$("estop").onclick = () => send(latest?.jog.estop ? "clear_estop" : "estop");
$("poslock").onclick = () => send("position_lock", { on: !latest?.jog.position_lock });

function render(s) {
  latest = s;
  const j = s.jog, joint = j.coord === "JOINT";
  block("inputs", s.inputs, () => Object.entries(s.inputs).map(([n, ok]) => el("span", "pill", `${n} ${ok ? "✓" : "not connected"}`)));
  $("estop").textContent = j.estop ? "Clear E-STOP" : "E-STOP";
  $("estop").className = j.estop ? "on" : "";
  $("status").className = j.estop ? "stop" : "";
  $("s-coord").textContent = j.coord;
  $("s-what").textContent = joint ? s.joints[j.joint].label : "tool point";
  $("s-speed").textContent = j.override;
  $("s-lock").textContent = joint ? "" : j.lock;
  $("s-why").textContent = s.why_idle;

  block("coords", [s.coords, j.coord], () => s.coords.map((c) =>
    button(c.name, () => send("set_coord", { to: c.name }), { on: c.name === j.coord, off: !c.built })));
  block("overrides", j.override, () => s.overrides.map((o) =>
    button(o, () => send("set_override", { to: o }), { on: o === j.override })));
  block("locks", [j.lock, joint], () => s.locks.map((l) =>
    button(l, () => send("set_lock", { to: l }), { on: l === j.lock && !joint, off: joint })));
  $("step").textContent = `· one step = ${joint ? "" : s.step.mm + " mm, "}${s.step.deg}°`;

  const rows = [...s.axes, { name: "Gripper", unit: "" }];
  block("axes-pad", [rows, s.step], () => rows.map((a, i) => {
    const row = el("div", "axis" + (a.selected ? " sel" : "") + (a.locked ? " locked" : ""));
    const go = (v) => () => (a.name === "Gripper" ? send("gripper", { value: v }) : send("jog", { axis: a.name, value: v }));
    const name = el("span", "name", joint && i < 5 ? s.joints[i].label : { P: "Pitch", R: "Roll" }[a.name] ?? a.name);
    if (joint && i < 5) { name.style.cursor = "pointer"; name.title = "select for the pad"; name.onclick = () => send("select_joint", { to: i }); }
    row.append(button(a.name === "Gripper" ? "close" : "−", go(-1), { off: a.locked }), name,
      button(a.name === "Gripper" ? "open" : "+", go(1), { off: a.locked }));
    return row;
  }));
  $("poslock").textContent = j.position_lock ? "Position LOCKED · press to unlock" : "Lock position (gripper still works)";
  $("poslock").className = "wide" + (j.position_lock ? " on" : "");

  const p = s.tcp_measured;
  $("tcp-line").textContent = `X ${fmt(p.x)}   Y ${fmt(p.y)}   Z ${fmt(p.z)}   pitch ${fmt(p.pitch)}`;
  const pct = (v, q) => Math.max(0, Math.min(100, (100 * (v - q.lo)) / (q.hi - q.lo))) + "%";
  if (!$("joints").children.length) for (const q of s.joints) {
    const r = el("div", "joint"); r.innerHTML = '<span class="name"></span><div class="bar"><div class="t"></div><div class="m"></div></div><span class="deg"></span>';
    r.firstChild.textContent = q.label; $("joints").append(r);
  }
  s.joints.forEach((q, i) => {
    const r = $("joints").children[i];
    r.className = "joint" + (q.selected ? " sel" : "");
    r.querySelector(".t").style.left = pct(q.target, q);
    r.querySelector(".m").style.left = pct(q.measured, q);
    r.querySelector(".deg").textContent = fmt(q.measured, 2) + "°";
  });
  $("last").innerHTML = "";
  $("last").append(el("div", "label", "Last command"), el("div", "", s.last_command || "none yet"), el("div", "no", s.refused && "Refused: " + s.refused));
  block("events", s.events, () => s.events.slice().reverse().map((e) => el("li", /REFUSED|estop/.test(e.text) ? "fault" : "", `${e.t.toFixed(1)}  ${e.text}`)));

  if (s.poses) applyPoses(s.poses);
  const t = s.tcp_target;
  targetDot.position.set(t.x / 1000, t.y / 1000, t.z / 1000);
  axisLines.forEach((l, k) => { l.position.copy(targetDot.position); l.visible = s.free_axes[k]; });
}

async function poll() {
  try {
    const s = await (await fetch("/api/state", { cache: "no-store" })).json();
    $("nolink").hidden = !!s.jog;
    if (s.jog) render(s);
  } catch { $("nolink").hidden = false; }
  setTimeout(poll, 50);
}
loadModel().then(poll);
