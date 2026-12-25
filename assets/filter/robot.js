// Numbers the Kalman filter needs from the RoboRana URDF. JavaScript twin of python/roborana.py.
// Robot frame: origin at the middle of the drive axle, X forward, Y left, Z up. SI units.
export const G = 9.81;

const vec = (el, key) => (el?.getAttribute(key) ?? "0 0 0").trim().split(/\s+/).map(Number);
const mul = (A, B) => A.map((r) => B[0].map((_, j) => r.reduce((s, a, i) => s + a * B[i][j], 0)));
const transpose = (A) => A[0].map((_, j) => A.map((r) => r[j]));
const child = (el, name) => [...el.children].find((c) => c.tagName === name);

function pose(el) {                                 // {R, p} from an <origin>
  const [r, p, y] = vec(el, "rpy"), { cos, sin } = Math;
  const [cr, sr, cp, sp, cy, sy] = [cos(r), sin(r), cos(p), sin(p), cos(y), sin(y)];
  return { p: vec(el, "xyz"), R: [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                                  [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                                  [-sp, cp * sr, cp * cr]] };
}
const then = (A, B) => ({ R: mul(A.R, B.R), p: A.R.map((r, i) => A.p[i] + r[0] * B.p[0] + r[1] * B.p[1] + r[2] * B.p[2]) });

export function readRobot(urdfText, rotorInertia) {
  const root = new DOMParser().parseFromString(urdfText, "text/xml").documentElement;
  const links = Object.fromEntries([...root.children].filter((c) => c.tagName === "link").map((l) => [l.getAttribute("name"), l]));
  const joints = [...root.children].filter((c) => c.tagName === "joint");
  const T = { chassis: pose(null) };
  while (Object.keys(T).length < Object.keys(links).length) {     // walk out from the base link
    for (const j of joints) {
      const from = child(j, "parent").getAttribute("link"), to = child(j, "child").getAttribute("link");
      if (T[from] && !T[to]) T[to] = then(T[from], pose(child(j, "origin")));
    }
  }
  let mass = 0, mx = 0, yawInertia = 0;
  for (const [name, l] of Object.entries(links)) {
    const i = child(l, "inertial"), P = then(T[name], pose(child(i, "origin"))), m = +child(i, "mass").getAttribute("value");
    const t = Object.fromEntries([...child(i, "inertia").attributes].map((a) => [a.name, +a.value]));
    const I = mul(mul(P.R, [[t.ixx, t.ixy, t.ixz], [t.ixy, t.iyy, t.iyz], [t.ixz, t.iyz, t.izz]]), transpose(P.R));
    mass += m; mx += m * P.p[0];
    yawInertia += I[2][2] + m * (P.p[0] ** 2 + P.p[1] ** 2);      // about the axle midpoint
  }
  const contact = (name) => { const c = child(links[name], "collision"); return { p: then(T[name], pose(child(c, "origin"))).p, shape: child(c, "geometry").children[0] }; };
  const right = contact("wheel_right"), left = contact("wheel_left"), tailX = -contact("wheel_rear").p[0];
  return {
    mass, yawInertia, tailX,
    tailLoad: mass * G * (-mx / mass) / tailX,
    wheelRadius: +right.shape.getAttribute("radius"),
    halfTrack: (left.p[1] - right.p[1]) / 2,
    wheelInertia: +child(child(links.wheel_right, "inertial"), "inertia").getAttribute("iyy") + rotorInertia,
    sensor: T.motion_shield.p,                      // middle of the shield, close enough to the BNO055
  };
}
