// Unscented Kalman filter for RoboRana's position and speed, for the browser.
// JavaScript twin of python/kalman.py, which explains the states and the method. Both read settings.json,
// so tune there. tests/compare.py checks that the two give the same answers.
import { G } from "./robot.js";

const NAMES = "v w wr wl torque kr kl bearing tyre x y yaw roll pitch bax bay bgx bgy bgz north".split(" ");
const I = Object.fromEntries(NAMES.map((k, i) => [k, i]));
const NX = NAMES.length, ND = 9, N = 2 * NX;        // N sigma points
const { cos, sin, sqrt, abs, max, min, PI } = Math;
const wrap = (a) => { const b = (a + PI) % (2 * PI); return (b < 0 ? b + 2 * PI : b) - PI; };
const rad = PI / 180;

export function startValues(motor) {
  const s = motor.supply / 6;
  return [motor.stall_torque * s, motor.no_load_rpm * 2 * PI / 60 * s, motor.no_load_rpm * 2 * PI / 60 * s, motor.bearing_friction, motor.tyre_friction];
}

export class KalmanFilter {
  constructor(model, sensor, settings) {
    this.model = model; this.sensor = sensor; this.s = settings;
    this.start = startValues(settings.motor);
    this.q = NAMES.map((k) => settings.walk[k] ** 2);
    this.restart();
  }

  restart() {                                       // forget everything, including the learned values
    this.x = new Float64Array(NX);
    this.P = new Float64Array(NX * NX);
    NAMES.forEach((k, i) => { this.P[i * NX + i] = this.s.prior[k] ** 2; });
    this.t = null;
    this.commands = [[-1e9, [0, 0]]];
    this.idle = 0; this.still = false;
    this.magT = -1e9; this.magNorm = null; this.magBad = 0; this.magOk = false;
  }

  resetPosition() {                                 // this place and heading become zero; learned values are kept
    const { x, P } = this, i = I.north, j = I.yaw, north = wrap(x[i] - x[j]);
    const spread = P[i * NX + i] + P[j * NX + j] - 2 * P[i * NX + j];
    for (const k of ["x", "y", "yaw", "north"]) {
      const a = I[k];
      x[a] = 0;
      for (let c = 0; c < NX; c++) P[a * NX + c] = P[c * NX + a] = 0;
      P[a * NX + a] = this.s.prior[k] ** 2;
    }
    x[i] = north; P[i * NX + i] = max(spread, 1e-6);
  }

  // t in s, command [right, left] in -1..1, accel m/s^2, gyro rad/s, mag in any unit; robot frame
  update(t, command, accel, gyro, mag) {
    if (this.t === null || !(t - this.t > 0 && t - this.t < 1)) {      // first sample, or the microcontroller restarted
      if (this.t !== null) this.commands = [[-1e9, [0, 0]]];
      this.t = t; this.commands.push([t, command]);
      return;
    }
    const last = this.commands.at(-1)[1];
    if (command[0] !== last[0] || command[1] !== last[1]) { this.commands.push([t, command]); if (this.commands.length > 200) this.commands.shift(); }
    while (t - this.t > 0.06) { this.t += 0.02; this.predict(0.02, this.command(this.t), gyro, null); }    // lost samples: model alone
    const dt = t - this.t;
    this.t = t;
    const u = this.command(t);
    this.predict(dt, u, gyro, accel);

    this.idle = u[0] === 0 && u[1] === 0 ? this.idle + dt : 0;
    this.still = this.idle > this.s.still_after && max(...[0, 1, 2].map((i) => abs(gyro[i] - this.x[I.bgx + i]))) < this.s.still_gyro;
    if (this.still) {
      for (const k of ["v", "w", "wr", "wl"]) this.linear([I[k]], [1], 0, 1e-3);
      this.linear([I.bgx], [1], gyro[0], this.s.gyro_noise);
      this.linear([I.bgy], [1], gyro[1], this.s.gyro_noise);
    }
    if (mag && t - this.magT >= this.s.mag_every) { this.compass(mag, t - this.magT); this.magT = t; }
  }

  command(t) {
    for (let i = this.commands.length - 1; i >= 0; i--) if (this.commands[i][0] <= t - this.s.command_delay + 1e-6) return this.commands[i][1];
    return [0, 0];
  }

  // One step: move the sigma points with the model, then compare with the accelerometer and gyro
  predict(dt, u, gyro, accel) {
    const { x, start } = this, L = this.root(this.P), spread = sqrt(NX);
    const S = new Float64Array(NX * N);             // row = state, column = point
    for (let r = 0; r < NX; r++) for (let c = 0; c < NX; c++) {
      S[r * N + c] = x[r] + spread * L[r * NX + c];
      S[r * N + NX + c] = x[r] - spread * L[r * NX + c];
    }
    const dyn = S.slice(0, ND * N);
    for (let r = 4; r < ND; r++) for (let c = 0; c < N; c++) dyn[r * N + c] = start[r - 4] * Math.exp(max(-1.6, min(1.6, S[r * N + c])));
    const out = this.model.step(dyn, N, u, dt), M = S.slice();
    M.set(out.subarray(0, 4 * N));
    for (let c = 0; c < N; c++) {
      const g = (k) => S[I[k] * N + c], add = (k, d) => { M[I[k] * N + c] += d; };
      const cy = cos(g("yaw")), sy = sin(g("yaw")), dx = out[4 * N + c], dy = out[5 * N + c], w = (S[N + c] + M[N + c]) / 2;
      add("x", cy * dx - sy * dy); add("y", sy * dx + cy * dy); add("yaw", out[6 * N + c]);
      add("roll", (gyro[0] - g("bgx") + g("pitch") * w) * dt);
      add("pitch", (gyro[1] - g("bgy") - g("roll") * w) * dt);
    }
    const q = this.q.map((v) => v * dt), mean = new Float64Array(NX), P = new Float64Array(NX * NX);
    const center = (A, rows, m) => { for (let r = 0; r < rows; r++) { let s = 0; for (let c = 0; c < N; c++) s += A[r * N + c]; m[r] = s / N; } };
    center(M, NX, mean);
    const D = M.slice();
    for (let r = 0; r < NX; r++) for (let c = 0; c < N; c++) D[r * N + c] -= mean[r];
    for (let a = 0; a < NX; a++) for (let b = 0; b <= a; b++) {
      let s = 0;
      for (let c = 0; c < N; c++) s += D[a * N + c] * D[b * N + c];
      P[a * NX + b] = P[b * NX + a] = s / N;
    }
    for (let a = 0; a < NX; a++) P[a * NX + a] += q[a];
    this.x = mean; this.P = P;
    if (!accel) return;

    // What the accelerometer and gyro should read at the shield, which is off the axle midpoint
    const [rx, ry] = this.sensor, Z = new Float64Array(4 * N), zm = new Float64Array(4);
    for (let c = 0; c < N; c++) {
      const g = (k) => M[I[k] * N + c], v = M[c], w = M[N + c], a = (v - S[c]) / dt, alpha = (w - S[N + c]) / dt;
      Z[c] = a - alpha * ry - w * w * rx - G * sin(g("pitch")) + g("bax");
      Z[N + c] = v * w + alpha * rx - w * w * ry + G * sin(g("roll")) * cos(g("pitch")) + g("bay");
      Z[2 * N + c] = G * cos(g("roll")) * cos(g("pitch"));
      Z[3 * N + c] = w + g("bgz");
    }
    center(Z, 4, zm);
    for (let r = 0; r < 4; r++) for (let c = 0; c < N; c++) Z[r * N + c] -= zm[r];
    const innov = [accel[0] - zm[0], accel[1] - zm[1], accel[2] - zm[2], gyro[2] - zm[3]];
    // The model's own error in speed and turn rate shows up in these readings too: E[reading][state]
    const E = [[1 / dt, -ry / dt], [0, rx / dt], [0, 0], [0, 1]];
    const Szz = [0, 1, 2, 3].map((a) => [0, 1, 2, 3].map((b) => {
      let s = 0;
      for (let c = 0; c < N; c++) s += Z[a * N + c] * Z[b * N + c];
      return s / N + E[a][0] * q[0] * E[b][0] + E[a][1] * q[1] * E[b][1];
    }));
    [...this.s.accel_noise, this.s.gyro_noise].forEach((n, i) => {
      const soft = i === 3 ? 1 : max(1, innov[i] ** 2 / (Szz[i][i] + n * n) / this.s.soften ** 2);         // knocks and bumps; always believe the gyro
      Szz[i][i] += n * n * soft;
    });
    const C = new Float64Array(NX * 4);
    for (let r = 0; r < NX; r++) for (let a = 0; a < 4; a++) {
      let s = 0;
      for (let c = 0; c < N; c++) s += D[r * N + c] * Z[a * N + c];
      C[r * 4 + a] = s / N + (r < 2 ? E[a][r] * q[r] : 0);
    }
    const Si = inverse(Szz), K = new Float64Array(NX * 4);
    for (let r = 0; r < NX; r++) for (let a = 0; a < 4; a++) for (let b = 0; b < 4; b++) K[r * 4 + a] += C[r * 4 + b] * Si[b][a];
    for (let r = 0; r < NX; r++) for (let a = 0; a < 4; a++) this.x[r] += K[r * 4 + a] * innov[a];
    for (let a = 0; a < NX; a++) for (let b = 0; b <= a; b++) {                    // P - K S K' = P - K C'
      let s = 0;
      for (let c = 0; c < 4; c++) s += K[a * 4 + c] * C[b * 4 + c] + K[b * 4 + c] * C[a * 4 + c];
      P[a * NX + b] = P[b * NX + a] = P[a * NX + b] - s / 2;
    }
  }

  compass(mag, dt) {
    const x = this.x, r = x[I.roll], p = x[I.pitch], norm = Math.hypot(...mag);
    const bx = mag[0] * cos(p) + sin(p) * (mag[1] * sin(r) + mag[2] * cos(r)), by = mag[1] * cos(r) - mag[2] * sin(r);
    this.magOk = false;
    if (norm < 1e-6 || Math.hypot(bx, by) < 0.1 * norm) return;
    const seen = Math.atan2(by, bx);                // = north - yaw
    if (this.magNorm === null) {
      if (!this.still) return;                      // take the reference with the motors off
      this.pointNorth(seen, norm);
    }
    const off = wrap(seen - (this.x[I.north] - this.x[I.yaw]));
    if (abs(norm / this.magNorm - 1) > this.s.mag_field_tolerance || abs(off) > 45 * rad) {
      this.magBad += min(dt, 1);
      if (this.magBad > 10 && this.still) this.pointNorth(seen, norm);             // the surroundings changed
      return;
    }
    this.magBad = 0; this.magOk = true;
    this.magNorm += 0.002 * (norm - this.magNorm);
    this.linear([I.north, I.yaw], [1, -1], this.x[I.north] - this.x[I.yaw] + off, rad * (this.still ? this.s.mag_noise_deg.still : this.s.mag_noise_deg.moving));
  }

  pointNorth(seen, norm) {
    const i = I.north;
    this.x[i] = wrap(seen + this.x[I.yaw]);
    for (let c = 0; c < NX; c++) this.P[i * NX + c] = this.P[c * NX + i] = 0;
    this.P[i * NX + i] = (5 * rad) ** 2;
    this.magNorm = norm; this.magBad = 0;
  }

  linear(idx, c, z, sd) {                           // one reading that is a weighted sum of states
    const { x, P } = this, PH = new Float64Array(NX);
    for (let r = 0; r < NX; r++) idx.forEach((i, n) => { PH[r] += P[r * NX + i] * c[n]; });
    let S = sd * sd, e = z;
    idx.forEach((i, n) => { S += c[n] * PH[i]; e -= c[n] * x[i]; });
    for (let a = 0; a < NX; a++) { x[a] += PH[a] / S * e; for (let b = 0; b < NX; b++) P[a * NX + b] -= PH[a] * PH[b] / S; }
  }

  root(P) {                                         // Cholesky; adds a little if rounding made P slightly indefinite
    for (let extra = 1e-13; extra < 1e-3; extra *= 10) {
      const L = new Float64Array(NX * NX);
      let ok = true;
      for (let a = 0; a < NX && ok; a++) for (let b = 0; b <= a; b++) {
        let s = P[a * NX + b] + (a === b ? extra : 0);
        for (let c = 0; c < b; c++) s -= L[a * NX + c] * L[b * NX + c];
        if (a !== b) L[a * NX + b] = s / L[b * NX + b];
        else if (s > 0) L[a * NX + a] = sqrt(s);
        else { ok = false; break; }
      }
      if (ok) return L;
    }
    throw new Error("filter diverged");
  }

  get finite() { return this.x.every(Number.isFinite) && this.P.every(Number.isFinite); }

  values() {
    return Object.fromEntries(["torque", "kr", "kl", "bearing", "tyre"].map((k, i) => [k, this.start[i] * Math.exp(this.x[4 + i])]));
  }

  state() {
    const x = this.x;
    return { x: x[I.x], y: x[I.y], yaw: x[I.yaw], speed: x[0], turn: x[1], wheels: [x[I.wl], x[I.wr]], still: this.still, compass: this.magOk };
  }
}

function inverse(A) {                               // small Gauss-Jordan with pivoting
  const n = A.length, M = A.map((r, i) => [...r, ...r.map((_, j) => +(i === j))]);
  for (let i = 0; i < n; i++) {
    let p = i;
    for (let r = i + 1; r < n; r++) if (abs(M[r][i]) > abs(M[p][i])) p = r;
    [M[i], M[p]] = [M[p], M[i]];
    const d = M[i][i];
    M[i] = M[i].map((v) => v / d);
    for (let r = 0; r < n; r++) if (r !== i) { const f = M[r][i]; M[r] = M[r].map((v, c) => v - f * M[i][c]); }
  }
  return M.map((r) => r.slice(n));
}
