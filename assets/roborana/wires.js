// Servo leads, routed as on the real robot: servo -> center hole in the chassis -> fixture opening ->
// under the UNO Q -> up between the left posts -> over the shield -> OUT5 / OUT6.
import * as THREE from "three";
import { RoundedBoxGeometry } from "three/addons/geometries/RoundedBoxGeometry.js";
const wire = c => new THREE.MeshPhysicalMaterial({ color: c, roughness: .42, clearcoat: .3, clearcoatRoughness: .35 });
const COLORS = [wire(0xe9e5dd), wire(0xb3120e), wire(0x121214)];          // white signal, red 5V, black ground
const PLUG = new THREE.MeshPhysicalMaterial({ color: 0x0e0e10, roughness: .5 });
const R = .62, PITCH = 1.36;                                              // mm: wire radius, spacing in the ribbon

// The routes below were measured in the original Onshape root frame. This is the robot zero (drive axle midpoint) in that frame.
const ZERO = new THREE.Vector3(-58.9211, 33.6382, -63.1512);
// Each row: point (mm, Onshape frame), direction the three wires fan out in, group the point moves with when exploded.
const S = "Servos", C = "Chassis", F = "Fixture", U = "Arduino UNO Q", M = "Motion shield";
const LEADS = [
  { name: "servo_wires_left_out5", plug: [-40.6, 32.85], path: [          // left servo (+Y) to OUT5
    [-68.6, 50, -62, 0, 0, 1, S], [-74, 50, -62, 0, 0, 1, S], [-79, 46.5, -60, 0, 0, 1, S], [-76, 41, -57, 0, .2, 1, S],
    [-67, 37, -55, .3, -.6, .8, C], [-59.5, 35.2, -51.5, .8, -.5, .4, C], [-56.8, 34.9, -47, 1, 0, 0, C], [-55.2, 37.5, -40.5, 1, 0, 0, F],
    [-54.6, 46, -36.6, 1, 0, 0, F], [-54.2, 55, -34.5, 1, 0, 0, U], [-54, 60.5, -27, 1, 0, 0, U], [-53.5, 62, -12, 1, 0, 0, U],
    [-53.5, 59.5, 1, 1, 0, 0, U], [-53, 53, 9.3, 1, 0, 0, M], [-48.3, 43, 12.2, 1, .3, 0, M], [-42, 35.5, 8, .5, .9, 0, M], [-40.6, 32.85, 2, 0, 1, 0, M], [-40.6, 32.85, -2.5, 0, 1, 0, M]] },
  { name: "servo_wires_right_out6", plug: [-48.15, 32.85], path: [        // right servo (-Y) to OUT6
    [-68.6, 17, -62, 0, 0, 1, S], [-74, 17, -62, 0, 0, 1, S], [-79, 20.5, -60, 0, 0, 1, S], [-76, 26, -57, 0, -.2, 1, S],
    [-67, 30, -55, .3, .6, .8, C], [-59.5, 31.9, -51.5, .8, .5, .4, C], [-57, 32.6, -47, 1, 0, 0, C], [-57.6, 35.5, -39.6, 1, 0, 0, F],
    [-59.3, 46, -36.6, 1, 0, 0, F], [-59.5, 55, -34.5, 1, 0, 0, U], [-59.6, 59, -27, 1, 0, 0, U], [-59.4, 60.4, -12, 1, 0, 0, U],
    [-59.3, 58, 2, 1, 0, 0, U], [-58.6, 50.5, 10, 1, 0, 0, M], [-54.8, 41.5, 11.6, 1, .3, 0, M], [-49.3, 35, 7.5, .5, .9, 0, M], [-48.15, 32.85, 2, 0, 1, 0, M], [-48.15, 32.85, -2.5, 0, 1, 0, M]] },
];

export function addWires(robot) {
  const leads = LEADS.map(L => {
    const group = new THREE.Group(); group.name = L.name; robot.add(group);
    const wires = COLORS.map(m => { const o = new THREE.Mesh(new THREE.BufferGeometry(), m); group.add(o); return o; });
    const plug = new THREE.Mesh(new RoundedBoxGeometry(.0025, .0077, .014, 2, .0003), PLUG); group.add(plug);
    return { ...L, at: L.plug, group, wires, plug, meshes: [...wires, plug] };
  });
  // offset(groupName) gives how far that group has moved, in metres
  const update = offset => leads.forEach(L => {
    const pts = L.path.map(p => new THREE.Vector3(p[0], p[1], p[2]).sub(ZERO).divideScalar(1000).add(offset(p[6])));
    const mid = new THREE.CatmullRomCurve3(pts, false, "centripetal"), n = 110, rail = [[], [], []];
    const t = new THREE.Vector3(), d = new THREE.Vector3(), e = new THREE.Vector3(), last = pts.length - 1;
    for (let i = 0; i <= n; i++) {
      const u = i / n * last, k = Math.min(last - 1, Math.floor(u)), f = THREE.MathUtils.smoothstep(u - k, 0, 1);
      d.fromArray(L.path[k], 3).lerp(e.fromArray(L.path[k + 1], 3), f);
      const p = mid.getPoint(i / n); mid.getTangent(i / n, t); d.addScaledVector(t, -d.dot(t)).normalize(); e.crossVectors(t, d);
      const loose = Math.sin(Math.PI * i / n) ** .5;                       // wires part a little away from the ends
      for (let w = 0; w < 3; w++) rail[w].push(p.clone()
        .addScaledVector(d, ((w - 1) * PITCH + .16 * loose * Math.sin(i * .19 + w * 2.4)) / 1000)
        .addScaledVector(e, .3 * loose * Math.sin(i * .14 + w * 1.9) / 1000));
    }
    L.wires.forEach((m, w) => { m.geometry.dispose(); m.geometry = new THREE.TubeGeometry(new THREE.CatmullRomCurve3(rail[w]), 220, R / 1000, 10); });
    L.plug.position.set(L.at[0], L.at[1], -8.2).sub(ZERO).divideScalar(1000).add(offset(M));
    L.rail = rail;
  });
  return { leads, update };
}
