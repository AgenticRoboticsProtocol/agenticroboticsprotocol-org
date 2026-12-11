// Shared by the browser page and the Node tests.
//
//   program  ->  ARP adapter  ->  vendor SDK stand-in  ->  MuJoCo model of the robot
//
// The ARP part (ArpAdapter) is the same for every robot. Each vendor adds a small subclass that
// declares what the robot offers and carries out a skill with that vendor's own SDK calls.
// The SDK stand-ins use the vendors' call names and argument order. They are our code, not the vendors'.

// One station layout, used in front of every robot.
export const STATION = {
  objects: { 'block-1': { body: 'obj1', klass: 'crate', mass_kg: 0.4 } },
  locations: {
    'table-a': { xy: [0.36, 0.14], z: 0.0, support: 'floor' },
    'bin-1': { xy: [0.36, -0.16], z: 0.012, support: 'bin1_floor' },
    'bin-far': { xy: [0.64, 0.0], z: 0.012, support: 'binfar_floor' },
  },
};
const GRIP_Z = 0.03;   // handle centre above the crate's centre

export const ROBOTS = {
  z1: {
    key: 'z1', vendor: 'Unitree', model: 'Z1', sdkName: 'z1_sdk', dir: 'z1', xml: 'z1_gripper.xml',
    n: 6, home: [0, 0.9, -0.9, 0, 0, 0],
    patch(x, opts) {
      x = x.replace('<joint name="joint6" axis="1 0 0" range="-2.79253 2.79253"/>',
        '<joint name="joint6" axis="1 0 0" range="-2.79253 2.79253"/>\n<site name="tcp" pos="0.176 0 -0.0045" size="0.004" rgba="1 0.7 0.2 0"/>');
      // Pinch torque is capped for the light demo object (the stock model allows 30 N·m).
      const g = opts.gripTorque ?? 3;
      return x.replace('name="motorGripper" joint="jointGripper"', `name="motorGripper" joint="jointGripper" forcerange="-${g} ${g}"`);
    },
    initGripper(d) { d.qpos[6] = 0; d.ctrl[6] = 0; },
  },
  panda: {
    key: 'panda', vendor: 'Franka Robotics', model: 'Panda', sdkName: 'panda-py', dir: 'panda', xml: 'panda.xml',
    n: 7, home: [0, 0, 0, -1.57079, 0, 1.57079, -0.7853],
    patch(x) {
      // The stock gripper actuator is a soft position servo (100 N/m). Stiffen it so a grasp reaches the force asked for.
      x = x.replace('gainprm="0.01568627451 0 0" biasprm="0 -100 -10"', 'gainprm="0.6274509804 0 0" biasprm="0 -4000 -60"');
      return x.replace('<inertial mass="0.73" pos="-0.01 0 0.03" diaginertia="0.001 0.0025 0.0017"/>',
        '<inertial mass="0.73" pos="-0.01 0 0.03" diaginertia="0.001 0.0025 0.0017"/>\n<site name="tcp" pos="0 0 0.1029" size="0.004" rgba="1 0.7 0.2 0"/>');
    },
    initGripper(d) { d.qpos[7] = 0.04; d.qpos[8] = 0.04; d.ctrl[7] = 255; },
  },
};

export function buildSceneXml(robot, robotXml, opts = {}) {
  const fr = opts.blockFriction ?? 1.6, L = STATION.locations;
  const [bx, by] = opts.moveBlock ?? L['table-a'].xy;
  let x = robotXml.replace(/<keyframe>[\s\S]*?<\/keyframe>/, '');
  x = robot.patch(x, opts);
  // A higher impratio stops the slow slip MuJoCo's default friction allows in a pinch grasp.
  x = x.replace('<option integrator="implicitfast"/>', '<option integrator="implicitfast" ' + (opts.option ?? 'impratio="10"') + '/>');
  const bin = (name, [cx, cy], rgb) => {
    const w = 0.07, t = 0.004, h = 0.025;
    return `<body name="${name}" pos="${cx} ${cy} 0">
      <geom name="${name}_floor" type="box" size="${w} ${w} 0.006" pos="0 0 0.006" rgba="${rgb} 1"/>
      <geom type="box" size="${w} ${t} ${h}" pos="0 ${w} ${h}" rgba="${rgb} 0.55"/>
      <geom type="box" size="${w} ${t} ${h}" pos="0 ${-w} ${h}" rgba="${rgb} 0.55"/>
      <geom type="box" size="${t} ${w} ${h}" pos="${w} 0 ${h}" rgba="${rgb} 0.55"/>
      <geom type="box" size="${t} ${w} ${h}" pos="${-w} 0 ${h}" rgba="${rgb} 0.55"/>
    </body>`;
  };
  const contact = `friction="${fr} 0.01 0.0005" condim="4" priority="1" solref="-40000 -400"`;
  const world = `
    <light pos="0.3 0 1.6" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="3 3 0.05" rgba="0.13 0.16 0.2 1" friction="1 0.005 0.0001"/>
    <body name="obj1" pos="${opts.hide ? 30 : bx} ${by} 0.0102" euler="0 0 ${Math.atan2(L['table-a'].xy[1], L['table-a'].xy[0])}">
      <freejoint name="obj1_free"/>
      <geom name="obj1_geom" type="box" size="0.016 0.016 0.01" mass="0.3" rgba="1 0.72 0.3 1" ${contact}/>
      <geom name="obj1_tab" type="box" size="0.003 0.014 0.02" pos="0 0 0.03" mass="0.1" rgba="1 0.82 0.5 1" ${contact}/>
    </body>
    ${bin('bin1', L['bin-1'].xy, '0.2 0.55 0.75')}
    ${bin('binfar', L['bin-far'].xy, '0.45 0.4 0.75')}`;
  const k = x.lastIndexOf('</worldbody>');
  return x.slice(0, k) + world + x.slice(k);
}

export class World {
  constructor(mj, model, robot) {
    this.mj = mj; this.m = model; this.robot = robot; this.n = robot.n;
    this.d = new mj.MjData(model);
    this.dIK = new mj.MjData(model);
    const O = mj.mjtObj;
    this.id = (type, name) => mj.mj_name2id(model, O[type].value, name);
    this.tcp = this.id('mjOBJ_SITE', 'tcp');
    this.fixtures = new Set(['bin1', 'binfar'].map((n) => this.id('mjOBJ_BODY', n)));
    this.jacp = new mj.DoubleBuffer(3 * model.nv);
    this.jacr = new mj.DoubleBuffer(3 * model.nv);
    this.dt = model.opt.timestep;
    this.tickers = new Set();
    this.reset();
  }
  dispose() { this.d.delete(); this.dIK.delete(); this.jacp.delete(); this.jacr.delete(); this.m.delete(); }
  reset() {
    const { mj, m, d, n } = this;
    for (let i = 0; i < n; i++) { d.qpos[i] = this.robot.home[i]; d.ctrl[i] = this.robot.home[i]; }
    this.robot.initGripper(d);
    mj.mj_forward(m, d);
    this.time = 0;
  }
  step() {
    for (const t of this.tickers) t(this.dt);
    this.mj.mj_step(this.m, this.d);
    this.time += this.dt;
  }
  bodyPos(name) { const b = this.id('mjOBJ_BODY', name); return Array.from(this.d.xpos.subarray(3 * b, 3 * b + 3)); }
  bodySpeed(name) { const b = this.id('mjOBJ_BODY', name), a = this.m.jnt_dofadr[this.m.body_jntadr[b]]; return Math.hypot(this.d.qvel[a], this.d.qvel[a + 1], this.d.qvel[a + 2]); }
  // What a perception system would report about an object: pose, speed, what it rests on, whether the robot is touching it.
  observe(name) {
    const { m, d } = this, b = this.id('mjOBJ_BODY', name), supports = [];
    let held = false;
    for (let c = 0; c < d.ncon; c++) {
      const ct = d.contact.get(c), g1 = ct.geom1, g2 = ct.geom2;
      if (ct.delete) ct.delete();
      const mine = m.geom_bodyid[g1] === b ? g2 : m.geom_bodyid[g2] === b ? g1 : -1;
      if (mine < 0) continue;
      const other = m.geom_bodyid[mine];
      if (other === 0 || this.fixtures.has(other)) supports.push(mine); else held = true;
    }
    return { pos: this.bodyPos(name), yaw: this.bodyYaw(name), speed: this.bodySpeed(name), supports, held };
  }
  bodyYaw(name) { const b = this.id('mjOBJ_BODY', name); return Math.atan2(this.d.xmat[9 * b + 3], this.d.xmat[9 * b]); }
  tcpPos(d = this.d) { const s = this.tcp; return Array.from(d.site_xpos.subarray(3 * s, 3 * s + 3)); }
  tcpMat(d = this.d) { const s = this.tcp; return Array.from(d.site_xmat.subarray(9 * s, 9 * s + 9)); }
  armQ() { return Array.from(this.d.qpos.subarray(0, this.n)); }
  armCtrl() { return Array.from(this.d.ctrl.subarray(0, this.n)); }

  // Damped least squares IK on a scratch copy; the live simulation is not touched.
  ik(targetPos, targetR, seed) {
    const yaw = Math.atan2(targetPos[1], targetPos[0]), h = this.robot.home;
    return this._ik(targetPos, targetR, seed) || this._ik(targetPos, targetR, [yaw, ...h.slice(1)])
      || (this.n === 6 && (this._ik(targetPos, targetR, [yaw, 1.2, -1.2, 1.2, 0, 0]) || this._ik(targetPos, targetR, [yaw, 0.6, -1.4, 1.5, 0, 0]))) || null;
  }
  _ik(targetPos, targetR, seed) {
    const { mj, m, dIK, n } = this;
    const q = seed.slice(0, n), lo = [], hi = [];
    for (let j = 0; j < n; j++) { lo.push(m.jnt_range[2 * j]); hi.push(m.jnt_range[2 * j + 1]); }
    for (let j = 0; j < m.nq; j++) dIK.qpos[j] = this.d.qpos[j];
    for (let it = 0; it < 300; it++) {
      for (let j = 0; j < n; j++) dIK.qpos[j] = q[j];
      mj.mj_kinematics(m, dIK); mj.mj_comPos(m, dIK);
      const p = this.tcpPos(dIK), R = this.tcpMat(dIK);
      const e = [targetPos[0] - p[0], targetPos[1] - p[1], targetPos[2] - p[2], 0, 0, 0];
      for (let c = 0; c < 3; c++) {   // orientation error: 0.5 * sum(col_i(R) x col_i(Rt))
        const a = [R[c], R[3 + c], R[6 + c]], b = [targetR[c], targetR[3 + c], targetR[6 + c]];
        e[3] += 0.5 * (a[1] * b[2] - a[2] * b[1]); e[4] += 0.5 * (a[2] * b[0] - a[0] * b[2]); e[5] += 0.5 * (a[0] * b[1] - a[1] * b[0]);
      }
      if (Math.hypot(e[0], e[1], e[2]) < 4e-4 && Math.hypot(e[3], e[4], e[5]) < 4e-3) return q;
      mj.mj_jacSite(m, dIK, this.jacp, this.jacr, this.tcp);
      const Jp = this.jacp.GetView(), Jr = this.jacr.GetView(), nv = m.nv, J = [];
      for (let r = 0; r < 3; r++) J.push(Array.from({ length: n }, (_, c) => Jp[r * nv + c]));
      for (let r = 0; r < 3; r++) J.push(Array.from({ length: n }, (_, c) => Jr[r * nv + c]));
      const A = [];   // dq = J^T (J J^T + l I)^-1 e
      for (let r = 0; r < 6; r++) { A.push([]); for (let c = 0; c < 6; c++) { let s = 0; for (let k = 0; k < n; k++) s += J[r][k] * J[c][k]; A[r].push(s + (r === c ? 1e-3 : 0)); } }
      const y = solve(A, e);
      if (!y) return null;
      for (let j = 0; j < n; j++) {
        let s = 0; for (let r = 0; r < 6; r++) s += J[r][j] * y[r];
        q[j] = Math.min(hi[j], Math.max(lo[j], q[j] + Math.max(-0.2, Math.min(0.2, s))));
      }
    }
    return null;
  }
}

function solve(A, b) {
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let i = 0; i < n; i++) {
    let p = i; for (let r = i + 1; r < n; r++) if (Math.abs(M[r][i]) > Math.abs(M[p][i])) p = r;
    if (Math.abs(M[p][i]) < 1e-12) return null;
    [M[i], M[p]] = [M[p], M[i]];
    for (let r = i + 1; r < n; r++) { const f = M[r][i] / M[i][i]; for (let c = i; c <= n; c++) M[r][c] -= f * M[i][c]; }
  }
  const x = new Array(n).fill(0);
  for (let i = n - 1; i >= 0; i--) { let s = M[i][n]; for (let c = i + 1; c < n; c++) s -= M[i][c] * x[c]; x[i] = s / M[i][i]; }
  return x;
}

export function rpyToMat([r, p, y]) {
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
  return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr];
}
export function matToRpy(R) { return [Math.atan2(R[7], R[8]), -Math.asin(Math.max(-1, Math.min(1, R[6]))), Math.atan2(R[3], R[0])]; }
export function quatToMat([x, y, z, w]) {   // scalar last, as panda-py returns it
  return [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)];
}
export function matToQuat(R) {
  const t = R[0] + R[4] + R[8]; let x, y, z, w;
  if (t > 0) { const s = Math.sqrt(t + 1) * 2; w = s / 4; x = (R[7] - R[5]) / s; y = (R[2] - R[6]) / s; z = (R[3] - R[1]) / s; }
  else if (R[0] > R[4] && R[0] > R[8]) { const s = Math.sqrt(1 + R[0] - R[4] - R[8]) * 2; w = (R[7] - R[5]) / s; x = s / 4; y = (R[1] + R[3]) / s; z = (R[2] + R[6]) / s; }
  else if (R[4] > R[8]) { const s = Math.sqrt(1 + R[4] - R[0] - R[8]) * 2; w = (R[2] - R[6]) / s; x = (R[1] + R[3]) / s; y = s / 4; z = (R[5] + R[7]) / s; }
  else { const s = Math.sqrt(1 + R[8] - R[0] - R[4]) * 2; w = (R[3] - R[1]) / s; x = (R[2] + R[6]) / s; y = (R[5] + R[7]) / s; z = s / 4; }
  return [x, y, z, w];
}
const smooth = (s) => s * s * (3 - 2 * s);
const f3 = (v) => (v == null ? 'null' : (Math.round(v * 1000) / 1000).toString());
const arr = (a) => '[' + a.map(f3).join(', ') + ']';

// Simulation plumbing both stand-ins share: timed motions driven by the physics step.
class Driver {
  constructor(world) {
    this.w = world; this.motion = null; this.calls = []; this.onCall = null; this.stopped = false;
    this._tick = (dt) => { if (this.motion && this.motion(dt)) this.motion = null; };
    world.tickers.add(this._tick);
  }
  _log(s) { this.calls.push(s); if (this.onCall) this.onCall(s); }
  _run(fn) {
    if (this.dead) return Promise.resolve('stopped');
    return new Promise((res) => { this._settle = res; this.motion = (dt) => { const done = fn(dt); if (done !== false) { this._settle = null; res(done); return true; } return false; }; });
  }
  // A pause on the simulation clock. A stop request does not cut it short; retiring the driver does.
  sleep(sec) { let t = 0; return this._run((dt) => { t += dt; return t >= sec ? true : false; }); }
  // Retire this driver: settle the motion in flight and refuse any further command.
  abort() { this.dead = true; this.stopped = true; this.motion = null; const r = this._settle; this._settle = null; if (r) r('stopped'); }
  _joints(qTarget, maxSpeed, also) {
    if (this.dead) return Promise.resolve('stopped');
    const w = this.w, n = w.n, q0 = w.armCtrl();
    let T = 0.3; for (let j = 0; j < n; j++) T = Math.max(T, Math.abs(qTarget[j] - q0[j]) / maxSpeed);
    if (also) T = Math.max(T, also.minT);
    let t = 0;
    return this._run((dt) => {
      if (this.stopped) return 'stopped';
      t += dt; const s = smooth(Math.min(1, t / T));
      for (let j = 0; j < n; j++) w.d.ctrl[j] = q0[j] + (qTarget[j] - q0[j]) * s;
      if (also) also.apply(s);
      return t >= T + 0.15 ? true : false;
    });
  }
  _linear(p1, R, maxSpeed, also) {
    if (this.dead) return Promise.resolve('stopped');
    const w = this.w, n = w.n, q0 = w.armCtrl();
    for (let j = 0; j < w.m.nq; j++) w.dIK.qpos[j] = j < n ? q0[j] : w.d.qpos[j];
    w.mj.mj_kinematics(w.m, w.dIK);
    const p0 = w.tcpPos(w.dIK), dist = Math.hypot(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]);
    const N = Math.max(2, Math.ceil(dist / 0.01)), path = []; let seed = q0;
    for (let i = 1; i <= N; i++) {
      const s = i / N, q = w._ik([0, 1, 2].map((k) => p0[k] + (p1[k] - p0[k]) * s), R, seed);
      if (!q) return null;
      path.push(q); seed = q;
    }
    let T = Math.max(0.4, dist / maxSpeed); if (also) T = Math.max(T, also.minT);
    let t = 0;
    return this._run((dt) => {
      if (this.stopped) return 'stopped';
      t += dt; const s = smooth(Math.min(1, t / T)), f = s * (N - 1e-9), i = Math.floor(f), a = f - i;
      const qa = i === 0 ? q0 : path[i - 1], qb = path[Math.min(N - 1, i)];
      for (let j = 0; j < n; j++) w.d.ctrl[j] = qa[j] + (qb[j] - qa[j]) * a;
      if (also) also.apply(s);
      return t >= T + 0.15 ? true : false;
    });
  }
  _ramp(idx, target, rate, hold) {
    if (this.dead) return Promise.resolve('stopped');
    const w = this.w, g0 = w.d.ctrl[idx], T = Math.max(0.25, Math.abs(target - g0) / rate); let t = 0;
    return this._run((dt) => { if (this.stopped) return 'stopped'; t += dt; w.d.ctrl[idx] = g0 + (target - g0) * smooth(Math.min(1, t / T)); return t >= T + hold ? true : false; });
  }
}

// ---------------------------------------------------------------------------
// Stand-in for unitree_arm_interface.ArmInterface (Unitree z1_sdk).
// posture = [roll, pitch, yaw, x, y, z]; gripperPos in radians within [-pi/2, 0];
// MoveJ speed in rad/s, MoveL speed in m/s.
// ---------------------------------------------------------------------------
export class Z1Sdk extends Driver {
  constructor(world) {
    super(world);
    const w = world;
    this.lowstate = {
      getQ: () => w.armQ(), getQd: () => Array.from(w.d.qvel.subarray(0, 6)), getTau: () => Array.from(w.d.actuator_force.subarray(0, 6)),
      getGripperQ: () => w.d.qpos[6], getGripperTau: () => w.d.actuator_force[6],
      get endPosture() { return [...matToRpy(w.tcpMat()), ...w.tcpPos()]; },   // [roll, pitch, yaw, x, y, z], as in z1_sdk
    };
  }
  loopOn() { this._log('arm.loopOn()'); }
  _grip(pos) { if (pos == null) return undefined; const w = this.w, g0 = w.d.ctrl[6]; return { minT: Math.abs(pos - g0) / 2.0, apply: (s) => { w.d.ctrl[6] = g0 + (pos - g0) * s; } }; }
  async backToStart() { this._log('arm.backToStart()'); return (await this._joints(this.w.robot.home, 1.5, this._grip(0))) === true; }
  async MoveJ(posture, gripperPos, maxSpeed) {
    this._log(`arm.MoveJ(${arr(posture)}, ${f3(gripperPos)}, ${f3(maxSpeed)})`);
    const q = this.w.ik(posture.slice(3), rpyToMat(posture.slice(0, 3)), this.w.armCtrl());
    if (this.dead || !q) return false;
    return (await this._joints(q, maxSpeed, this._grip(gripperPos))) === true;
  }
  async MoveL(posture, gripperPos, maxSpeed) {
    this._log(`arm.MoveL(${arr(posture)}, ${f3(gripperPos)}, ${f3(maxSpeed)})`);
    const m = this._linear(posture.slice(3), rpyToMat(posture.slice(0, 3)), maxSpeed, this._grip(gripperPos));
    return m ? (await m) === true : false;
  }
  // Same name and argument order as z1_sdk: (gripperPos, gripperW, gripperTau).
  async setGripperCmd(pos, w = 0, tau = 0, hold = 0.5) { this._log(`arm.setGripperCmd(${f3(pos)}, ${f3(w)}, ${f3(tau)})`); return (await this._ramp(6, pos, 2.0, hold)) === true; }
}

// ---------------------------------------------------------------------------
// Stand-in for panda_py.Panda and panda_py.libfranka.Gripper (Franka).
// Positions in metres, orientation as a quaternion [x, y, z, w]; gripper widths in metres, force in newtons.
// ---------------------------------------------------------------------------
export class PandaSdk extends Driver {
  constructor(world) {
    super(world);
    const w = world, self = this;
    const width = () => w.d.qpos[7] + w.d.qpos[8];
    let grasped = null;   // { width, eIn, eOut } while a grasp is being held
    this.gripper = {
      async move(widthM, speed) {
        self._log(`gripper.move(${f3(widthM)}, ${f3(speed)})`);
        grasped = null; w.m.actuator_forcerange[14] = -100; w.m.actuator_forcerange[15] = 100;
        return (await self._ramp(7, Math.min(255, widthM / 0.08 * 255), speed / 0.08 * 255, 0.25)) === true;
      },
      async grasp(widthM, speed, force, epsilon_inner = 0.005, epsilon_outer = 0.005) {
        self._log(`gripper.grasp(${f3(widthM)}, ${f3(speed)}, ${f3(force)}, ${f3(epsilon_inner)}, ${f3(epsilon_outer)})`);
        w.m.actuator_forcerange[14] = -force; w.m.actuator_forcerange[15] = force;
        if ((await self._ramp(7, 0, speed / 0.08 * 255, 0.5)) !== true) return false;
        grasped = { width: widthM, eIn: epsilon_inner, eOut: epsilon_outer };
        return this.read_once().is_grasped;
      },
      read_once() {
        const wd = width();
        return { width: wd, max_width: 0.08, is_grasped: !!grasped && wd > grasped.width - grasped.eIn && wd < grasped.width + grasped.eOut };
      },
    };
  }
  get_position() { return this.w.tcpPos(); }
  get_orientation() { return matToQuat(this.w.tcpMat()); }
  async move_to_start() { this._log('panda.move_to_start()'); return (await this._joints(this.w.robot.home, 1.2)) === true; }
  async move_to_joint_position(q) { this._log(`panda.move_to_joint_position(${arr(q)})`); return (await this._joints(q, 1.2)) === true; }
  async move_to_pose(position, orientation) {
    this._log(`panda.move_to_pose(${arr(position)}, ${arr(orientation)})`);
    const m = this._linear(position, quatToMat(orientation), 0.3);
    return m ? (await m) === true : false;
  }
}

// ---------------------------------------------------------------------------
// The ARP side of an adapter. Identical for every robot.
// A vendor subclass supplies describe() and one method per skill.
// ---------------------------------------------------------------------------
class Fail extends Error { constructor(reason, detail) { super(detail); this.reason = reason; this.detail = detail; } }

export class ArpAdapter {
  constructor(sdk, perception) { this.sdk = sdk; this.perception = perception; this.inv = new Map(); this.busy = null; this.onState = null; this.retired = false; }
  // Take this adapter out of service: no more status updates, no more SDK commands.
  retire() { this.retired = true; this.onState = null; this.sdk.onCall = null; this.sdk.abort(); }
  arp_manifest() { const d = this.describe(); return { arp_version: '0.1', robot: d.robot, site: 'demo-site', skills: d.skills.map(({ run, ...s }) => s) }; }
  _view(r) {
    const v = { kind: 'status', invocation_id: r.id, state: r.state };
    for (const k of ['reason', 'detail', 'feedback']) if (r[k]) v[k] = r[k];
    return v;
  }
  _set(rec, state, extra = {}) { Object.assign(rec, { state }, extra); if (this.onState) this.onState(this._view(rec)); }
  arp_status({ invocation_id }) { const r = this.inv.get(invocation_id); return r ? this._view(r) : { kind: 'unknown_invocation', invocation_id }; }
  arp_cancel({ invocation_id }) {
    const r = this.inv.get(invocation_id);
    if (!r) return { kind: 'unknown_invocation', invocation_id };
    if (['accepted', 'running'].includes(r.state)) { r.cancel = true; this.sdk.stopped = true; return { kind: 'cancel_requested', invocation_id, state: r.state }; }
    return this._view(r);
  }
  arp_invoke(req) {
    const id = req.invocation_id;
    if (this.inv.has(id)) return this._view(this.inv.get(id));
    const rec = { id, req, state: 'accepted' };
    this.inv.set(id, rec);
    const reject = (reason, detail) => { this._set(rec, 'rejected', { reason, detail }); return this._view(rec); };
    if (this.busy) return reject('busy');
    const skill = this.describe().skills.find((s) => s.name === req.skill);
    if (!skill) return reject('unsupported_skill', `this robot does not offer ${req.skill}`);
    if (req.version !== skill.version) return reject('unsupported_skill_version', `this robot offers ${skill.name} ${skill.version}`);
    const p = req.parameters || {}, ctx = {};
    if (skill.name === 'transfer_object') {   // checks every adapter makes for this standard skill, before anything moves
      const meta = STATION.objects[p.object_id], c = skill.constraints;
      ctx.object = meta && this.perception.locate(p.object_id);
      if (!ctx.object) return reject('unknown_object');
      ctx.dest = STATION.locations[p.destination_id];
      if (!ctx.dest) return reject('unknown_destination');
      if (!c.object_classes.includes(meta.klass)) return reject('infeasible', `object class ${meta.klass} is not one this robot declares`);
      if (meta.mass_kg > c.max_payload_kg) return reject('infeasible', 'object is heavier than the declared payload');
      if (!c.reachable_locations.includes(p.destination_id)) return reject('infeasible', 'destination is outside the reachable locations this robot declares');
      if (Math.hypot(ctx.object.pos[0], ctx.object.pos[1]) > c.max_reach_m) return reject('infeasible', 'object is out of reach');
    }
    this.busy = rec.id; this.sdk.stopped = false;
    if (this.onState) this.onState(this._view(rec));
    const api = {
      feedback: (phase) => this._set(rec, 'running', { feedback: { phase } }),
      check: () => { if (this.retired || rec.cancel) throw { cancel: true }; },
      fail: (reason, detail) => { throw new Fail(reason, detail); },
      // a motion that did not finish is a cancel if one was asked for, otherwise a fault
      must: (okay, what) => { if (this.retired || rec.cancel) throw { cancel: true }; if (!okay) throw new Fail('controller_fault', what); },
      cancelRequested: () => !!rec.cancel || this.retired,
      locate: () => this.perception.locate(p.object_id),
      // the adapter's own look at where the object ended up, with the same perception it used to find it
      alive: () => { if (this.retired) throw { cancel: true }; },
      // Released, inside the destination's footprint, in contact with its floor and at rest, on four looks over 0.3 s.
      // Bounded settling window: up to 2 s to see four consecutive good looks, so an object still falling after release is not misjudged.
      atDestination: async () => {
        const d = ctx.dest;
        for (let i = 0, good = 0; i < 20; i++) {
          if (i && (await this.sdk.sleep(0.1)) !== true) throw { cancel: true };
          if (this.retired) throw { cancel: true };
          const o = this.perception.locate(p.object_id);
          const ok = !!o && !o.held && o.onSupport(d.support) && o.speed < 0.02
            && Math.abs(o.pos[0] - d.xy[0]) < 0.055 && Math.abs(o.pos[1] - d.xy[1]) < 0.055 && o.pos[2] > d.z + 0.004 && o.pos[2] < d.z + 0.03;
          good = ok ? good + 1 : 0;
          if (good === 4) return true;
        }
        return false;
      },
      effectDone: () => { ctx.effect = true; },
    };
    this._set(rec, 'running');
    const cancelled = () => this._set(rec, 'cancelled', { feedback: undefined, detail: 'stopped in place' });   // a cancel stops; it does not start new motion
    skill.run.call(this, api, ctx, p)
      .then((detail) => { if (this.retired) return; return rec.cancel && !ctx.effect ? cancelled() : this._set(rec, 'completed', { feedback: undefined, detail }); })
      .catch(async (e) => {
        if (this.retired) return;
        if ((e && e.cancel) || (rec.cancel && !ctx.effect)) return cancelled();
        const failure = e instanceof Fail ? { reason: e.reason, detail: e.detail } : { reason: 'controller_fault', detail: String(e && e.message || e) };
        try { this.sdk.stopped = false; await this.recover(); } catch (e2) { failure.detail += '; recovery also failed'; }
        this._set(rec, 'failed', failure);
      })
      .finally(() => { this.busy = null; this.sdk.stopped = false; });
    return this._view(rec);
  }
}

// ---- Unitree Z1 ------------------------------------------------------------
export class Z1Adapter extends ArpAdapter {
  describe() {
    return {
      robot: { id: 'demo-site/z1-01', embodiment: 'arm', vendor: 'Unitree', model: 'Z1', dof: 6 },
      skills: [{
        name: 'transfer_object', version: '0.1', source: 'standard',
        description: 'Pick one object and place it at a named location.',
        constraints: { object_classes: ['crate'], max_payload_kg: 2, max_reach_m: 0.5, reachable_locations: ['table-a', 'bin-1'] },
        failure_reasons: ['grasp_fault', 'object_lost', 'placement_fault', 'controller_fault'], run: this.transfer,
      }, {
        name: 'unitree/wave', version: '0.1', source: 'vendor',
        description: 'Wave the gripper. An adapter-defined skill made up for this demo, declared in the same format.',
        constraints: {}, failure_reasons: ['controller_fault'], run: this.wave,
      }],
    };
  }
  // After a failure: let go and return to start. A stop request ends it early.
  async recover() { if (await this.sdk.setGripperCmd(-0.6, 0, 0, 0.1)) await this.sdk.backToStart(); }
  async wave(api) {   // a demo-defined vendor skill, built from the same SDK calls
    const s = this.sdk, [, , , x, y, z] = s.lowstate.endPosture, r = Math.hypot(x, y);
    const at = (a) => [0, 0, a, r * Math.cos(a), r * Math.sin(a), z];
    for (let i = 0; i < 2; i++) { api.must(await s.MoveJ(at(0.5), -0.8, 2.5), 'wave motion did not complete'); api.must(await s.MoveJ(at(-0.5), 0, 2.5), 'wave motion did not complete'); }
    api.effectDone();
    return (await s.backToStart()) ? 'waved twice' : 'waved twice; the return to start was interrupted';
  }
  async transfer(api, { dest }) {
    const s = this.sdk, OPEN = -0.6, HOLD_MIN = -0.03;
    // Tool points down; the jaws close across the handle.
    const jaw = (yaw, xy) => { let a = yaw - Math.atan2(xy[1], xy[0]); while (a > Math.PI / 2) a -= Math.PI; while (a < -Math.PI / 2) a += Math.PI; return Math.atan2(xy[1], xy[0]) + a; };
    const down = (xy, z, yaw) => [0, Math.PI / 2, yaw, xy[0], xy[1], z];
    const holding = () => s.lowstate.getGripperQ() < HOLD_MIN;   // a gripper that closed all the way holds nothing
    api.feedback('approach');
    const o = api.locate(), p = o.pos, y0 = jaw(o.yaw, p), zg = p[2] + GRIP_Z + 0.01;
    api.must(await s.MoveJ(down(p, zg + 0.08, y0), OPEN, 1.6), 'no motion to the approach pose');
    api.must(await s.MoveL(down(p, zg, y0), OPEN, 0.18), 'no motion to the grasp pose');
    api.feedback('grasp');
    api.must(await s.setGripperCmd(0, 0, 0), 'gripper did not close');
    if (!holding()) api.fail('grasp_fault', 'gripper closed fully; nothing held');
    api.feedback('carry');
    api.must(await s.MoveL(down(p, zg + 0.08, y0), null, 0.25), 'lift did not complete');
    if (!holding()) api.fail('object_lost', 'gripper closed during lift');
    const y1 = jaw(o.yaw, dest.xy), zd = dest.z + 0.02 + GRIP_Z + 0.01, above = down(dest.xy, zd + 0.06, y1);
    api.must(await s.MoveJ(above, null, 1.2), 'no motion to above the destination');
    if (!holding()) api.fail('object_lost', 'gripper closed during carry');
    api.feedback('place');
    api.must(await s.MoveL(down(dest.xy, zd, y1), null, 0.18), 'lowering did not complete');
    // From the moment the gripper starts to open, the outcome is decided by where the object rests,
    // not by whether the opening or the retract was interrupted.
    const opened = await s.setGripperCmd(OPEN, 0, 0, 0.3);
    const retracted = opened && await s.MoveL(above, OPEN, 0.3);
    api.alive();
    if (!(await api.atDestination())) { api.check(); api.fail(opened ? 'placement_fault' : 'controller_fault', opened ? 'object was released but is not resting at the destination' : 'gripper did not open'); }
    api.effectDone();
    if (!retracted || api.cancelRequested()) return 'object observed at rest at the destination; the arm stopped before returning to start';
    api.feedback('retreat');
    return 'object observed at rest at the destination' + ((await s.backToStart()) ? '' : '; the return to start was interrupted');
  }
}

// ---- Franka Panda ----------------------------------------------------------
export class PandaAdapter extends ArpAdapter {
  describe() {
    return {
      robot: { id: 'demo-site/panda-01', embodiment: 'arm', vendor: 'Franka Robotics', model: 'Panda', dof: 7 },
      skills: [{
        name: 'transfer_object', version: '0.1', source: 'standard',
        description: 'Pick one object and place it at a named location.',
        constraints: { object_classes: ['crate'], max_payload_kg: 3, max_reach_m: 0.75, reachable_locations: ['table-a', 'bin-1', 'bin-far'] },
        failure_reasons: ['grasp_fault', 'object_lost', 'placement_fault', 'controller_fault'], run: this.transfer,
      }],
    };
  }
  // After a failure: let go and return to start. A stop request ends it early.
  async recover() { if (await this.sdk.gripper.move(0.05, 0.1)) await this.sdk.move_to_start(); }
  async transfer(api, { dest }) {
    const s = this.sdk, g = s.gripper, HANDLE = 0.006;
    // Hand points down; the fingers close across the handle. Quaternion is [x, y, z, w].
    const down = (yaw) => { const c = Math.cos(yaw), sn = Math.sin(yaw); return matToQuat([-sn, c, 0, c, sn, 0, 0, 0, -1]); };
    api.feedback('approach');
    const o = api.locate(), p = o.pos, q0 = down(o.yaw), zg = p[2] + GRIP_Z;
    api.must(await g.move(0.05, 0.1), 'gripper did not open');
    api.must(await s.move_to_pose([p[0], p[1], zg + 0.1], q0), 'no motion to the approach pose');
    api.must(await s.move_to_pose([p[0], p[1], zg], q0), 'no motion to the grasp pose');
    api.feedback('grasp');
    // libfranka's own check: the fingers must stop at the expected width.
    const grasped = await g.grasp(HANDLE, 0.05, 20, 0.004, 0.004); api.check();
    if (!grasped) api.fail('grasp_fault', 'fingers did not stop at the expected width; nothing held');
    api.feedback('carry');
    api.must(await s.move_to_pose([p[0], p[1], zg + 0.1], q0), 'lift did not complete');
    if (!g.read_once().is_grasped) api.fail('object_lost', 'grasp lost during lift');
    const zd = dest.z + 0.02 + GRIP_Z;
    api.must(await s.move_to_pose([dest.xy[0], dest.xy[1], zd + 0.09], q0), 'no motion to above the destination');
    if (!g.read_once().is_grasped) api.fail('object_lost', 'grasp lost during carry');
    api.feedback('place');
    api.must(await s.move_to_pose([dest.xy[0], dest.xy[1], zd], q0), 'lowering did not complete');
    // From the moment the gripper starts to open, the outcome is decided by where the object rests,
    // not by whether the opening or the retract was interrupted.
    const opened = await g.move(0.05, 0.1);
    const retracted = opened && await s.move_to_pose([dest.xy[0], dest.xy[1], zd + 0.09], q0);
    api.alive();
    if (!(await api.atDestination())) { api.check(); api.fail(opened ? 'placement_fault' : 'controller_fault', opened ? 'object was released but is not resting at the destination' : 'gripper did not open'); }
    api.effectDone();
    if (!retracted || api.cancelRequested()) return 'object observed at rest at the destination; the arm stopped before returning to start';
    api.feedback('retreat');
    return 'object observed at rest at the destination' + ((await s.move_to_start()) ? '' : '; the return to start was interrupted');
  }
}

export const KIT = { z1: { Sdk: Z1Sdk, Adapter: Z1Adapter }, panda: { Sdk: PandaSdk, Adapter: PandaAdapter } };
