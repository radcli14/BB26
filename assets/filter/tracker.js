// Runs the Kalman filter in the browser on the raw readings the board forwards. Twin of python/tracker.py.
import { readRobot } from "./robot.js";
import { EquationModel, MuJoCoModel } from "./models.js";
import { KalmanFilter } from "./kalman.js";

const ACCEL = 1 / 100, GYRO = Math.PI / 180 / 16, MAG = 1 / 16;      // the sketch's units -> m/s^2, rad/s, uT
const AVERAGE = 2, BEHIND = 6, CATCH_UP = 5;

// Take the next few samples and average them. Never averages across a change of command or a gap.
export function take(samples) {
  const first = samples.shift(), most = samples.length < BEHIND ? AVERAGE : CATCH_UP, group = [first];
  while (samples.length && group.length < most && samples[0][1][0] === first[1][0] && samples[0][1][1] === first[1][1] &&
         samples[0][0] - first[0] > 0 && samples[0][0] - first[0] < 0.05) group.push(samples.shift());
  const mean = (i) => [0, 1, 2].map((a) => group.reduce((s, g) => s + g[i][a], 0) / group.length);
  return [group.at(-1)[0], first[1], mean(2), mean(3), mean(4)];
}

export class Tracker {
  static async create(base = new URL("..", import.meta.url)) {
    const get = async (path) => { const r = await fetch(new URL(path, base)); if (!r.ok) throw new Error(`${path}: ${r.status}`); return r; };
    const [settings, urdf] = await Promise.all([get("filter/settings.json").then((r) => r.json()), get("roborana/urdf/roborana.urdf").then((r) => r.text())]);
    return new Tracker(settings, urdf, new URL("roborana/meshes/body_collision.stl", base));
  }

  constructor(settings, urdf, mesh) {
    Object.assign(this, { settings, urdf, mesh });
    this.robot = readRobot(urdf, settings.motor.rotor_inertia);
    this.models = { equations: new EquationModel(this.robot) };
    this.filter = new KalmanFilter(this.models.equations, this.robot.sensor, settings);
    this.epoch = 0;
    this.restart();
  }

  restart() { this.filter.restart(); this.samples = []; this.frame = null; this.heading = null; this.ms = 0; this.epoch++; }
  resetPosition() { this.filter.resetPosition(); this.frame = this.heading; this.epoch++; }

  async setModel(name) {
    this.models[name] ??= await MuJoCoModel.load(this.robot, this.urdf, this.mesh, this.settings.motor.rotor_inertia);
    this.filter.model = this.models[name];
  }

  // rows: [ms, left, right, accel x3, gyro x3, mag x3] on the shield's axes (Y forward, X to the right)
  add(rows, quat) {
    const [w, x, y, z] = quat, n = w * w + x * x + y * y + z * z;
    if (n) this.heading = Math.atan2(1 - 2 * (x * x + z * z) / n, 2 * (x * y - w * z) / n);     // only lines up the 3D view
    const turn = (r, i, k) => [r[i + 1] * k, -r[i] * k, r[i + 2] * k];
    for (const r of rows) this.samples.push([r[0] / 1000, [r[2] / 100, r[1] / 100], turn(r, 3, ACCEL), turn(r, 6, GYRO), turn(r, 9, MAG)]);
    if (this.samples.length > 200) this.samples.splice(0, this.samples.length - 200);
    while (this.samples.length >= AVERAGE) {
      const s = take(this.samples), t0 = performance.now();
      try { this.filter.update(...s); if (!this.filter.finite) throw new Error("filter diverged"); }
      catch (e) { console.warn("Kalman filter restarted:", e); this.restart(); return this.message(); }
      this.ms += 0.02 * (performance.now() - t0 - this.ms);
    }
    return this.message();
  }

  message() {
    const s = this.filter.state();
    if (this.frame === null && this.heading !== null) this.frame = this.heading - s.yaw;
    return { x: s.x, y: s.y, yaw: s.yaw, speed: s.speed, wheels: s.wheels, frame: this.frame ?? 0, epoch: this.epoch,
             model: this.filter.model.name, models: ["equations", "mujoco"], ms: this.ms, learned: this.filter.values() };
  }
}
