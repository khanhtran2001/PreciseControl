// The 3D view of the arm (three.js), shared by every page. Needs a <div id="view">.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const view = document.getElementById("view");
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
view.appendChild(renderer.domElement);
export const scene = new THREE.Scene();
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

export const armMat = new THREE.MeshStandardMaterial({ color: 0xf2c230, metalness: 0.1, roughness: 0.6 });
export const geomObjs = [];

export async function loadModel() {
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

export function sphere(color, r) {
  const s = new THREE.Mesh(new THREE.SphereGeometry(r, 16, 12),
    new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.9 }));
  s.renderOrder = 10;
  scene.add(s);
  return s;
}
export const targetDot = sphere(0x3ccf6e, 0.007);
export const realDot = sphere(0xff8c1a, 0.006);
const axisColors = [0xff4d4d, 0x4dff4d, 0x4d80ff];
export const axisLines = axisColors.map((c) => {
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
export function applyPoses(poses, objs = geomObjs) {
  poses.forEach((p, i) => {
    const o = objs[i];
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
