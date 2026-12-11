import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { ROBOTS, buildSceneXml, World, KIT, STATION } from './core.js';

const $ = (id) => document.getElementById(id);
const SCENARIOS = {
  normal: { label: 'Same goal, both robots', goal: { skill: 'transfer_object', dest: 'bin-1' }, opts: {} },
  far: { label: 'Farther bin (only one robot offers it)', goal: { skill: 'transfer_object', dest: 'bin-far' }, opts: {} },
  slippery: { label: 'Slippery crate', goal: { skill: 'transfer_object', dest: 'bin-1' }, opts: { blockFriction: 0.06 } },
  missing: { label: 'Crate is not there', goal: { skill: 'transfer_object', dest: 'bin-1' }, opts: { hide: true } },
  vendor: { label: 'A vendor skill (unitree/wave)', goal: { skill: 'unitree/wave' }, opts: {} },
};
const STATIONS = [{ key: 'z1', offset: [0, 0.5, 0] }, { key: 'panda', offset: [0, -0.5, 0] }];

let mj, three, seq = 0, scenario = 'normal', lastId = null, running = false;
const xml = {};
const hook = window.__arp = { ready: false, error: null };

const T = (s) => (window.__arpT ? window.__arpT(s) : s);   // interface text only; protocol fields stay as the adapter sent them

export async function boot() {
  say(() => T('Loading physics engine') + '…');
  mj = await (await import('./mujoco_wasm.js')).default();
  for (const st of STATIONS) {
    const r = ROBOTS[st.key], base = `./assets/${r.dir}/`;
    say(() => `${T('Loading')} ${r.vendor} ${r.model}…`);
    const [x, meshes] = await Promise.all([fetch(base + r.xml).then(ok).then((v) => v.text()), fetch(base + 'meshes.json').then(ok).then((v) => v.json())]);
    xml[st.key] = x;
    mj.FS.mkdir('/' + st.key); mj.FS.mkdir(`/${st.key}/assets`);
    for (const [f, b64] of Object.entries(meshes)) {
      const bin = atob(b64), u8 = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
      mj.FS.writeFile(`/${st.key}/assets/${f}`, u8);
    }
  }
  initThree();
  load();
  $('loading').remove();
  for (const id of ['discover', 'reset']) $(id).disabled = false;   // controls come alive only once both worlds exist
  hook.ready = true;
  requestAnimationFrame(frame);
}
const ok = (r) => { if (!r.ok) throw new Error(`${r.status} for ${r.url.split('/').pop()}`); return r; };
// Loading text is kept as a function so a language switch can render it again (index.html listens for arp-lang).
function say(f) { const e = $('loading'); if (e) { e.__say = f; e.textContent = f(); } }

function load() {
  const sc = SCENARIOS[scenario];
  for (const st of STATIONS) {
    const r = ROBOTS[st.key];
    if (st.adapter) st.adapter.retire();   // settle any motion in flight; a retired adapter sends no more commands or updates
    if (st.world) st.world.dispose();
    mj.FS.writeFile(`/${st.key}/scene.xml`, buildSceneXml(r, xml[st.key], sc.opts));
    const w = st.world = new World(mj, mj.MjModel.loadFromXML(`/${st.key}/scene.xml`), r);
    st.sdk = new KIT[st.key].Sdk(w);
    const perception = { locate: (id) => { const o = STATION.objects[id]; if (!o || sc.opts.hide) return null; const v = w.observe(o.body); v.onSupport = (geomName) => v.supports.includes(w.id('mjOBJ_GEOM', geomName)); return v; } };
    st.adapter = new KIT[st.key].Adapter(st.sdk, perception);
    st.sdk.onCall = (c) => log(`sdk-${st.key}`, c);
    st.adapter.onState = (s) => showStatus(st, s);
    buildMeshes(st, sc);
    clearLog(st);
    setResult(st, '', 'Waiting for a goal', true);
  }
  delete $('arp-in').dataset.en; $('arp-in').textContent = JSON.stringify(goalFor(sc, 'task-····'), null, 2);
  running = false; setBusy();
}

// ---- rendering -------------------------------------------------------------
function initThree() {
  const canvas = $('view');
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
  const scene = new THREE.Scene();
  const cam = new THREE.PerspectiveCamera(36, 1, 0.01, 30);
  cam.up.set(0, 0, 1);
  const ctl = new OrbitControls(cam, canvas);
  ctl.target.set(0.3, 0, 0.22); ctl.enableDamping = true; ctl.minDistance = 0.6; ctl.maxDistance = 6; ctl.maxPolarAngle = Math.PI / 2 - 0.03; ctl.enablePan = false;
  scene.add(new THREE.HemisphereLight(0xdfe9ff, 0x1a2230, 1.15));
  const sun = new THREE.DirectionalLight(0xffffff, 1.7); sun.position.set(1.2, -0.6, 2); scene.add(sun);
  const fill = new THREE.DirectionalLight(0x9fd6ff, 0.5); fill.position.set(-1, 0.8, 0.6); scene.add(fill);
  const grid = new THREE.GridHelper(6, 60, 0x2b3a4d, 0x18222e); grid.rotation.x = Math.PI / 2; grid.position.z = 0.0005; scene.add(grid);
  three = { renderer, scene, cam, ctl };
  const fit = () => {
    const r = canvas.parentElement.getBoundingClientRect(); if (!r.width || !r.height) return;
    renderer.setSize(r.width, r.height, false); cam.aspect = r.width / r.height;
    const d = cam.aspect < 1 ? 3.6 : cam.aspect < 1.5 ? 2.7 : 2.25;   // step back on narrow screens so both robots fit
    if (!three.moved) cam.position.set(0.3 + d * 0.86, -d * 0.12, 0.22 + d * 0.42);
    cam.updateProjectionMatrix(); ctl.update();
  };
  ctl.addEventListener('start', () => { three.moved = true; });
  new ResizeObserver(fit).observe(canvas.parentElement); fit();
}

function buildMeshes(st, sc) {
  const { scene } = three, w = st.world, m = w.m;
  if (st.group) { scene.remove(st.group); st.group.traverse((o) => { if (o.geometry) o.geometry.dispose(); if (o.material) o.material.dispose(); }); }
  const group = st.group = new THREE.Group(); group.position.set(...st.offset); scene.add(group); st.items = [];
  const objBody = w.id('mjOBJ_BODY', 'obj1');
  for (let g = 0; g < m.ngeom; g++) {
    const type = m.geom_type[g], grp = m.geom_group[g];
    if (grp === 3 || type === 0) continue;       // collision shapes stay hidden; the grid stands in for the floor
    const s = m.geom_size.subarray(3 * g, 3 * g + 3);
    let c = m.geom_rgba.subarray(4 * g, 4 * g + 4);
    const mat = m.geom_matid[g]; if (mat >= 0) c = m.mat_rgba.subarray(4 * mat, 4 * mat + 4);
    let geo;
    if (type === 7) {
      const id = m.geom_dataid[g], va = m.mesh_vertadr[id], vn = m.mesh_vertnum[id], fa = m.mesh_faceadr[id], fn = m.mesh_facenum[id];
      geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(m.mesh_vert.subarray(3 * va, 3 * (va + vn))), 3));
      geo.setIndex(new THREE.BufferAttribute(new Uint32Array(m.mesh_face.subarray(3 * fa, 3 * (fa + fn))), 1));
      geo.computeVertexNormals();
    } else if (type === 6) geo = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]);
    else if (type === 5) { geo = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 32); geo.rotateX(Math.PI / 2); }
    else if (type === 2) geo = new THREE.SphereGeometry(s[0], 32, 16);
    else continue;
    const robot = grp === 2;
    const material = robot && st.key === 'z1' ? new THREE.MeshStandardMaterial({ color: 0xc9d1dc, metalness: 0.55, roughness: 0.42 })
      : new THREE.MeshStandardMaterial({ color: new THREE.Color(c[0], c[1], c[2]), roughness: robot ? 0.45 : 0.6, metalness: robot ? 0.2 : 0.05, transparent: c[3] < 1, opacity: c[3] });
    const mesh = new THREE.Mesh(geo, material); mesh.matrixAutoUpdate = false;
    if (sc.opts.hide && m.geom_bodyid[g] === objBody) mesh.visible = false;
    group.add(mesh); st.items.push([g, mesh]);
  }
}

const M = new THREE.Matrix4(), V = new THREE.Vector3();
function draw() {
  for (const st of STATIONS) {
    const d = st.world.d, p = d.geom_xpos, r = d.geom_xmat;
    for (const [g, mesh] of st.items) {
      const i = 3 * g, k = 9 * g;
      M.set(r[k], r[k + 1], r[k + 2], p[i], r[k + 3], r[k + 4], r[k + 5], p[i + 1], r[k + 6], r[k + 7], r[k + 8], p[i + 2], 0, 0, 0, 1);
      mesh.matrix.copy(M);
    }
    // name tag above each robot
    const tag = $(`tag-${st.key}`), c = $('view');
    V.set(st.offset[0] - 0.05, st.offset[1], st.key === 'z1' ? 0.62 : 0.98).project(three.cam);
    const tx = Math.min(c.clientWidth - 60, Math.max(60, (V.x + 1) / 2 * c.clientWidth)), ty = Math.max(34, (1 - V.y) / 2 * c.clientHeight);
    tag.style.transform = `translate(-50%,-100%) translate(${tx.toFixed(1)}px,${ty.toFixed(1)}px)`;
    tag.style.visibility = V.z < 1 ? 'visible' : 'hidden';
  }
  three.ctl.update(); three.renderer.render(three.scene, three.cam);
}

let acc = 0, last = 0, visible = true;
function frame(t) {
  requestAnimationFrame(frame);
  if (!visible) { last = t; return; }
  const dt = Math.min(0.05, (t - last) / 1000 || 0); last = t;
  acc += dt * (Number($('speed').value) || 1);
  const h = STATIONS[0].world.dt; let n = 0;
  while (acc >= h && n < 60) { for (const st of STATIONS) st.world.step(); acc -= h; n++; }
  if (n === 60) acc = 0;
  draw();
}
if ('IntersectionObserver' in window) new IntersectionObserver((e) => { visible = e[0].isIntersecting; }).observe($('view'));
document.addEventListener('visibilitychange', () => { last = performance.now(); });

// Tests step the simulation without waiting for animation frames.
hook.advance = async (seconds) => { const N = Math.round(seconds / STATIONS[0].world.dt); for (let i = 0; i < N; i++) { for (const st of STATIONS) st.world.step(); if (i % 25 === 0) await null; } draw(); };
hook.busy = () => STATIONS.some((st) => !!st.adapter.busy);
hook.obj = () => Object.fromEntries(STATIONS.map((st) => [st.key, st.world.bodyPos('obj1').map((v) => +v.toFixed(3))]));
hook.result = () => Object.fromEntries(STATIONS.map((st) => [st.key, $(`res-${st.key}`).textContent]));

// ---- the program: the only part a user of ARP writes ------------------------
function goalFor(sc, id) {
  return sc.goal.skill === 'transfer_object'
    ? { skill: 'transfer_object', version: '0.1', invocation_id: id, parameters: { object_id: 'block-1', destination_id: sc.goal.dest } }
    : { skill: sc.goal.skill, version: '0.1', invocation_id: id, parameters: {} };
}
function send() {
  const goal = goalFor(SCENARIOS[scenario], `task-${String(++seq).padStart(4, '0')}`);
  lastId = goal.invocation_id;
  delete $('arp-in').dataset.en; $('arp-in').textContent = JSON.stringify(goal, null, 2);
  running = true;
  for (const st of STATIONS) { clearLog(st); showStatus(st, st.adapter.arp_invoke(goal)); }   // the same goal, unchanged, to every robot
}
function showStatus(st, s) {
  const terminal = ['completed', 'failed', 'rejected', 'cancelled'].includes(s.state);
  setResult(st, s.state, s.state + (s.reason ? ` · ${s.reason}` : '') + (s.feedback && !terminal ? ` · ${s.feedback.phase}` : '') + (s.detail ? ` — ${s.detail}` : ''));
  if (terminal && s.state === 'rejected' && !$(`sdk-${st.key}`).dataset.note) { log(`sdk-${st.key}`, T(NOTE)); $(`sdk-${st.key}`).dataset.note = '1'; }
  setBusy(); setTimeout(setBusy, 0); setTimeout(setBusy, 50);
}
// `ui` marks interface text, which follows the page language; adapter status lines are shown as sent.
function setResult(st, cls, text, ui) { const e = $(`res-${st.key}`); e.className = 'result ' + cls; if (ui) e.dataset.en = text; else delete e.dataset.en; e.textContent = ui ? T(text) : text; }
function setBusy() { const b = STATIONS.some((st) => st.adapter && st.adapter.busy); $('run').disabled = b; $('cancel').disabled = !b; $('scenario').disabled = b; }
function clearLog(st) { const e = $(`sdk-${st.key}`); delete e.dataset.note; e.textContent = ''; }
const NOTE = '(no SDK calls: the adapter declined before moving)';
function log(id, line) { const e = $(id); e.textContent += (e.textContent ? '\n' : '') + line; e.scrollTop = e.scrollHeight; }

$('run').onclick = () => { if (running) load(); send(); };
$('cancel').onclick = () => { for (const st of STATIONS) st.adapter.arp_cancel({ invocation_id: lastId }); };
$('reset').onclick = () => load();
$('discover').onclick = () => {
  $('arp-in').dataset.en = MANIFEST; $('arp-in').textContent = T(MANIFEST);
  for (const st of STATIONS) { delete $(`sdk-${st.key}`).dataset.note; $(`sdk-${st.key}`).textContent = JSON.stringify(st.adapter.arp_manifest(), null, 1); $(`sdk-${st.key}`).scrollTop = 0; setResult(st, '', 'Manifest: what this robot declares', true); }
};
const MANIFEST = 'arp_manifest()   // ask each robot what it offers';
const sel = $('scenario');
for (const [k, v] of Object.entries(SCENARIOS)) sel.add(new Option(T(v.label), k));
window.addEventListener('arp-lang', () => {
  for (const o of sel.options) o.text = T(SCENARIOS[o.value].label);
  for (const st of STATIONS) {
    const e = $(`res-${st.key}`); if (e.dataset.en) e.textContent = T(e.dataset.en);
    const b = $(`sdk-${st.key}`); if (b.dataset.note) { const lines = b.textContent.split('\n'); lines[lines.length - 1] = T(NOTE); b.textContent = lines.join('\n'); }
  }
  if ($('arp-in').dataset.en) $('arp-in').textContent = T($('arp-in').dataset.en);
});
sel.onchange = () => { scenario = sel.value; load(); };

boot().catch((e) => { hook.error = String(e && e.message || e); const l = $('loading'); if (l) { l.__say = () => T('The 3D demo could not start here: ') + hook.error; l.textContent = l.__say(); l.classList.add('err'); } console.error(e); });
