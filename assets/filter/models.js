// Prediction models for the browser's Kalman filter. JavaScript twin of python/models.py.
//
// step(S, N, u, dt): S is a flat 9 x N array, one column per sigma point, rows
//   v, w, wr, wl           forward speed, yaw rate, right and left wheel speeds (positive = forward)
//   torque, kr, kl         stall torque, right and left no-load speeds at a 100% command
//   bearing, tyre          bearing friction torque, tyre friction coefficient
// u = [right, left] command in -1..1. Returns a flat 7 x N array: the new v, w, wr, wl and the
// displacement dx, dy, dyaw in the robot's starting frame.
import { G } from "./robot.js";

const MUJOCO = "https://cdn.jsdelivr.net/npm/@mujoco/mujoco@4.2.0/mujoco.js";    // 6 MB, fetched when first chosen
const clamp = (x, m) => Math.max(-m, Math.min(m, x));

export class EquationModel {
  name = "equations";
  constructor(robot) { this.r = robot; }

  step(S, N, u, dt) {
    const r = this.r, R = r.wheelRadius, b = r.halfTrack, out = new Float64Array(7 * N), { exp, cos, sin, sign } = Math;
    const Jm = r.mass * R * R / 2 + r.wheelInertia, Jd = r.yawInertia * R * R / (2 * b * b) + r.wheelInertia;
    for (let i = 0; i < N; i++) {
      const [v, w, wr, wl, torque, kr, kl, bearing, tyre] = [0, 1, 2, 3, 4, 5, 6, 7, 8].map((q) => S[q * N + i]);
      // Tail ball dragged sideways in a turn: torque it asks of each wheel
      const scrub = tyre * r.tailLoad * r.tailX * R / (2 * b) * Math.tanh(w / 0.05);
      const damping = torque / (0.5 * (kr + kl));
      const settle = (k, cmd, turn) => {            // speed where motor torque balances friction; no command = stopped
        if (cmd === 0) return 0;
        const s = k * cmd - (bearing * sign(cmd) + turn * scrub) * k / torque;
        return cmd > 0 ? Math.max(s, 0) : Math.min(s, 0);
      };
      const tr = settle(kr, u[0], 1), tl = settle(kl, u[1], -1), tm = (tr + tl) / 2, td = (tr - tl) / 2;
      const m = tm + ((wr + wl) / 2 - tm) * exp(-damping / Jm * dt), d = td + ((wr - wl) / 2 - td) * exp(-damping / Jd * dt);
      const grip = tyre * (r.mass * G - r.tailLoad);                   // the body follows as fast as the tyres can push
      const v1 = v + clamp(R * m - v, grip / r.mass * dt), w1 = w + clamp(R * d / b - w, grip * b / r.yawInertia * dt);
      const s = (v + v1) / 2 * dt, yaw = (w + w1) / 2 * dt;
      [v1, w1, m + d, m - d, s * cos(yaw / 2), s * sin(yaw / 2), yaw].forEach((x, q) => { out[q * N + i] = x; });
    }
    return out;
  }
}

export class MuJoCoModel {
  name = "mujoco";

  static async load(robot, urdfText, meshUrl, rotorInertia) {
    const [mj, mesh] = await Promise.all([
      import(MUJOCO).then((m) => m.default()),
      fetch(meshUrl).then((r) => { if (!r.ok) throw new Error(`${meshUrl}: ${r.status}`); return r.arrayBuffer(); }),
    ]);
    return new MuJoCoModel(mj, robot, urdfText, new Uint8Array(mesh), rotorInertia);
  }

  constructor(mj, robot, urdfText, mesh, rotorInertia, timestep = 0.002) {
    this.mj = mj; this.h = timestep;
    const xml = urdfText.replace(/\s*<visual>[\s\S]*?<\/visual>/g, "")            // MuJoCo doesn't read GLB
      .replaceAll("package://roborana/meshes/", "")
      .replace('<robot name="roborana">', '<robot name="roborana"><mujoco><compiler fusestatic="true"/></mujoco>' +
        '<link name="world"/><joint name="base" type="floating"><parent link="world"/><child link="chassis"/></joint>');
    const files = new mj.MjVFS();
    files.addBuffer("body_collision.stl", mesh);
    const spec = mj.parseXMLString(xml, files);
    const defaults = mj.mjs_getSpecDefault(spec), floor = mj.mjs_addGeom(mj.mjs_findBody(spec, "world"), defaults);
    floor.type = mj.mjtGeom.mjGEOM_PLANE;
    floor.size.set([50, 50, 0.1]); floor.friction.set([0.8, 0.005, 0.0001]); floor.priority = 1;
    spec.option.timestep = timestep;
    spec.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST.value;
    spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC.value;
    spec.option.impratio = 10;
    for (const [joint, forward] of [["wheel_right_joint", 1], ["wheel_left_joint", -1]]) {
      const a = mj.mjs_addActuator(spec, defaults);
      mj.mjs_setName(a.element, joint);
      a.target = joint; a.trntype = mj.mjtTrn.mjTRN_JOINT;
      a.gaintype = mj.mjtGain.mjGAIN_FIXED; a.biastype = mj.mjtBias.mjBIAS_AFFINE;
      a.gear.set([forward, 0, 0, 0, 0, 0]);
      mj.mjs_asJoint(mj.mjs_findElement(spec, mj.mjtObj.mjOBJ_JOINT, joint)).armature = rotorInertia;
    }
    const m = this.m = mj.mj_compile(spec, files);
    this.d = new mj.MjData(m);
    spec.delete(); files.delete();
    const dof = (name) => m.jnt_dofadr[mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT.value, name)];
    this.jr = dof("wheel_right_joint"); this.jl = dof("wheel_left_joint");
    this.floor = Array.from(m.geom_bodyid).indexOf(0);
    this.views();
    this.set(0.22, 4.36, 4.36, 0.005, 0.8);
    this.qpos[2] = robot.wheelRadius;
    for (let i = 0; i < 1500; i++) mj.mj_step(m, this.d);                         // let it settle on its wheels once
    this.rest = Float64Array.from(this.d.qpos);
    this.rest[0] = this.rest[1] = 0;
    this.rest.set([1, 0, 0, 0], 3);
  }

  views() {                                         // live views of MuJoCo's memory; renewed in case it has moved
    const { m, d } = this;
    this.qpos = d.qpos; this.qvel = d.qvel; this.ctrl = d.ctrl;
    this.gain = m.actuator_gainprm; this.bias = m.actuator_biasprm; this.loss = m.dof_frictionloss; this.friction = m.geom_friction;
  }

  set(torque, kr, kl, bearing, tyre) {
    const width = this.gain.length / 2, bw = this.bias.length / 2;
    this.gain[0] = this.gain[width] = torque;
    this.bias[2] = -torque / kr; this.bias[bw + 2] = -torque / kl;
    this.loss[this.jr] = this.loss[this.jl] = bearing;
    this.friction[3 * this.floor] = tyre;
  }

  roll(s, u, dt) {
    const { mj, m, d } = this;
    this.set(s[4], s[5], s[6], s[7], s[8]);
    mj.mj_resetData(m, d);
    const q = this.qpos, v = this.qvel;
    q.set(this.rest);
    v[0] = s[0]; v[5] = s[1]; v[this.jr] = s[2]; v[this.jl] = -s[3];
    this.ctrl[0] = u[0]; this.ctrl[1] = u[1];
    for (let i = 0; i < this.n; i++) mj.mj_step(m, d);
    const yaw = 2 * Math.atan2(q[6], q[3]), c = Math.cos(yaw), sn = Math.sin(yaw);
    return [v[0] * c + v[1] * sn, v[5], v[this.jr], -v[this.jl], q[0], q[1], yaw];
  }

  step(S, N, u, dt) {
    this.views();
    this.n = Math.max(1, Math.round(dt / this.h));
    this.m.opt.timestep = dt / this.n;
    const out = new Float64Array(7 * N), seen = new Map(), s = new Float64Array(9);
    for (let i = 0; i < N; i++) {                   // points that only differ in position, tilt or bias share a rollout
      for (let q = 0; q < 9; q++) s[q] = S[q * N + i];
      const key = s.join();
      if (!seen.has(key)) seen.set(key, this.roll(s, u, dt));
      seen.get(key).forEach((x, q) => { out[q * N + i] = x; });
    }
    return out;
  }
}
