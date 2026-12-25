// PBR finishes for RoboRana, matched to photos of the real robot.
import * as THREE from "three";
const phys = o => new THREE.MeshPhysicalMaterial({ side: THREE.DoubleSide, ...o });

// Shared materials
const M = {
  blackPlastic: phys({ color: 0x151517, roughness: .36, specularIntensity: .8 }),        // wheels
  servo:        phys({ color: 0x0e0e10, roughness: .5 }),
  ball:         phys({ color: 0x050506, roughness: .16, clearcoat: 1, clearcoatRoughness: .05 }),
  zinc:         phys({ color: 0xc3c5c6, metalness: 1, roughness: .27 }),
  battery:      phys({ color: 0xf1f0ee, roughness: .3, clearcoat: 1, clearcoatRoughness: .04 }),
  chrome:       phys({ color: 0xe6e7ea, metalness: 1, roughness: .06 }),
  shieldPcb:    phys({ color: 0x00453f, roughness: .45, clearcoat: 1, clearcoatRoughness: .07 }),
  unoPcb:       phys({ color: 0x07204a, roughness: .45, clearcoat: 1, clearcoatRoughness: .07 }),
  modulePcb:    phys({ color: 0x0a3b2a, roughness: .45, clearcoat: 1, clearcoatRoughness: .1 }),
  header:       phys({ color: 0x0d0d0e, roughness: .42 }),
  chip:         phys({ color: 0x141416, roughness: .62 }),
  can:          phys({ color: 0xc9c9c5, metalness: 1, roughness: .33 }),                // shield cans, USB-C shell
  gold:         phys({ color: 0xe0b45c, metalness: 1, roughness: .24 }),
  tin:          phys({ color: 0xd3d4d2, metalness: 1, roughness: .22 }),
  nylon:        phys({ color: 0xe9e5da, roughness: .45 }),
  orange:       phys({ color: 0xc94a08, roughness: .42 }),
  teal:         phys({ color: 0x00536a, roughness: .42 }),
  button:       phys({ color: 0xb9ae98, roughness: .5 }),
  silk:         phys({ color: 0xe6e8e6, roughness: .6 }),
  led:          phys({ color: 0xe9e0c4, roughness: .28, clearcoat: .6 }),
};

// Home transform of a mesh into the robot's root frame, so surface detail follows the real print / brush axes.
const home = m => { m.updateWorldMatrix(true, false); return m.matrixWorld.clone(); };
function inject(mat, H, key, vert, frag) {
  mat.onBeforeCompile = sh => {
    sh.uniforms.uHome = { value: H };
    sh.vertexShader = sh.vertexShader.replace("#include <common>", `#include <common>
uniform mat4 uHome; varying vec3 vMM, vUp, vDiag;`).replace("#include <begin_vertex>", `#include <begin_vertex>
vMM = (uHome * vec4(position, 1.)).xyz * 1000.;            // millimetres, root frame
mat3 toObj = transpose(mat3(uHome));
vUp = normalMatrix * (toObj * vec3(0., 0., 1.)); vDiag = normalMatrix * (toObj * vec3(.7071, .7071, 0.));`);
    sh.fragmentShader = sh.fragmentShader.replace("#include <common>", `#include <common>
varying vec3 vMM, vUp, vDiag;
float h1(float n) { return fract(sin(n * 91.345) * 47453.5453); }
float n1(float x) { float i = floor(x); return mix(h1(i), h1(i + 1.), smoothstep(0., 1., fract(x))); }`)
      .replace("#include <normal_fragment_maps>", "#include <normal_fragment_maps>\n" + frag);
  };
  mat.customProgramCacheKey = () => key;
  return mat;
}

// FDM print: horizontal layers on walls and slopes, diagonal raster on flat tops.
const petg = (H, color) => inject(phys({ color, metalness: .22, roughness: .36, clearcoat: .35, clearcoatRoughness: .28 }), H, "petg", "", `{
  vec3 up = normalize(vUp); float d = dot(normal, up);
  bool flat_ = abs(d) > .992;
  float q = flat_ ? (vMM.x + vMM.y) * .7071 / .5 : vMM.z / .36;
  float k = 1. - smoothstep(.22, .6, fwidth(q));              // fade before the lines alias
  vec3 dir = flat_ ? normalize(vDiag) : normalize(up - normal * d);
  normal = normalize(normal + dir * cos(q * 6.2832) * (flat_ ? .16 : .3) * k);
  float tone = (h1(floor(q)) - .5) * .1 - .14 * (.5 - .5 * sin(q * 6.2832));
  diffuseColor.rgb *= 1. + tone * k;
  roughnessFactor = mix(.4, .32, k);
}`);

// Brushed sheet: the grain runs front to back and carries on down the end flanges.
const brushed = H => inject(phys({ color: 0xc6c8ca, metalness: 1, roughness: .3, anisotropy: .8 }), H, "brushed", "", `{
  vec3 up = normalize(vUp);
  vec3 across = normalize(cross(up, normalize(vDiag)));       // helper axis in the sheet plane
  vec3 dx = dFdx(vMM), dy = dFdy(vMM); vec3 gn = normalize(cross(dx, dy));
  float s = abs(gn.y) > .7 ? vMM.z : vMM.y, l = abs(gn.x) > .7 ? vMM.z : vMM.x;
  float w = fwidth(s), a = 0.;
  a += (n1(s * 14. + floor(l / 23.) * 7.) - .5) * (1. - smoothstep(.03, .1, w));
  a += (n1(s * 4.5 + 31.) - .5) * (1. - smoothstep(.1, .3, w));
  a += (n1(s * 1.1 + 77.) - .5) * .4;
  normal = normalize(normal + across * a * .1);
  roughnessFactor = clamp(roughnessFactor + a * .14, .15, .7);
  diffuseColor.rgb *= 1. + a * .2;
}`);
function brushTangents(m, H) {
  const g = m.geometry = m.geometry.clone(), N = g.attributes.normal, t = new Float32Array(N.count * 4);
  const inv = new THREE.Matrix3().setFromMatrix4(H).transpose(), n = new THREE.Vector3(), v = new THREE.Vector3();
  const X = new THREE.Vector3(1, 0, 0).applyMatrix3(inv).normalize(), Z = new THREE.Vector3(0, 0, 1).applyMatrix3(inv).normalize();
  for (let i = 0; i < N.count; i++) {
    n.fromBufferAttribute(N, i); v.copy(Math.abs(n.dot(X)) > .7 ? Z : X); v.addScaledVector(n, -v.dot(n)).normalize();
    t.set([v.x, v.y, v.z, 1], i * 4);
  }
  g.setAttribute("tangent", new THREE.BufferAttribute(t, 4));
}

// Every GLB material is named by its role, so the finish follows from the name.
export function finish(mesh) {
  const k = mesh.material.name, H = home(mesh);
  if (k === "petg_frog") return petg(H, 0x67696b);
  if (k === "petg") return petg(H, 0x5f6163);
  if (k === "brushed") { brushTangents(mesh, H); return brushed(H); }
  if (k === "screen") return screenMat(mesh, H);
  return M[k] || mesh.material;
}
for (const k in M) M[k].name = k;
// White room with one big window, as in the photos. Built Z-up like the robot.
export function studio() {
  const s = new THREE.Scene();
  const add = (geo, v, tint, x, y, z) => {
    const m = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color: new THREE.Color(tint).multiplyScalar(v), side: THREE.DoubleSide }));
    m.position.set(x, y, z); m.lookAt(0, 0, 0); s.add(m); return m;
  };
  add(new THREE.SphereGeometry(20, 32, 16), .26, 0xf4f1ec, 0, 0, 0);
  add(new THREE.PlaneGeometry(40, 40), .5, 0xffffff, 0, 0, -6);                       // white table
  add(new THREE.PlaneGeometry(9, 7), 8.5, 0xf2f6ff, 4, -9, 7);                           // window
  add(new THREE.PlaneGeometry(3, 6), 6, 0xffffff, -7, 5, 9);                          // skylight
  add(new THREE.PlaneGeometry(2, 9), 3.2, 0xfff3e2, 11, 7, 3);                         // far window
  add(new THREE.PlaneGeometry(9, 6), .06, 0x5a2a18, -11, -7, 1);                       // dark furniture for contrast
  add(new THREE.PlaneGeometry(7, 5), .08, 0x40352e, 6, 12, 0);
  return s;
}

const canvas = (w, h, paint) => {
  const c = document.createElement("canvas"); c.width = w; c.height = h; paint(c.getContext("2d"), w, h);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t;
};

// Drape a patch over a surface by casting rays at it. Returns the patch and its outline, in `host` space.
function drape(host, aim, out, w, h, power, lift) {
  const right = new THREE.Vector3().crossVectors(out.clone().negate(), new THREE.Vector3(0, 0, 1)).normalize();
  const up = new THREE.Vector3().crossVectors(out, right).normalize(), ray = new THREE.Raycaster();
  const hit = (u, v) => {
    const o = aim.clone().addScaledVector(out, .1).addScaledVector(right, u * w / 2).addScaledVector(up, v * h / 2);
    ray.set(o, out.clone().negate()); const i = ray.intersectObject(host, true)[0];
    return i && host.worldToLocal(i.point.addScaledVector(i.face.normal.clone().transformDirection(i.object.matrixWorld).multiplyScalar(i.face.normal.clone().transformDirection(i.object.matrixWorld).dot(out) < 0 ? -1 : 1), lift));
  };
  const R = 12, A = 72, pos = [], uv = [], idx = [], edge = [];
  for (let r = 0; r <= R; r++) for (let a = 0; a <= A; a++) {
    const t = a / A * Math.PI * 2, c = Math.cos(t), s = Math.sin(t), k = r / R * (Math.abs(c) ** power + Math.abs(s) ** power) ** (-1 / power);
    const p = hit(k * c, k * s); if (!p) return null;
    pos.push(p.x, p.y, p.z); uv.push(.5 + k * c / 2, .5 + k * s / 2); if (r === R && a < A) edge.push(p);
    if (r < R && a < A) { const i = r * (A + 1) + a; idx.push(i, i + A + 1, i + 1, i + 1, i + A + 1, i + A + 2); }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute("uv", new THREE.Float32BufferAttribute(uv, 2));
  g.setIndex(idx); g.computeVertexNormals(); return { g, edge };
}

const SEG = { 0: "abcdef", 1: "bc", 2: "abged", 3: "abgcd", 4: "fgbc", 5: "afgcd", 6: "afgedc", 7: "abc", 8: "abcdefg", 9: "abcdfg" };
const CHARGE = "98";                                             // number lit on the battery screen
function screenMat(m, H) {
  // UVs from the root frame: u runs to the viewer's right seen from the front, v up the sloping face
  const g = m.geometry = m.geometry.clone(), P = g.attributes.position, v = new THREE.Vector3(), q = [];
  for (let i = 0; i < P.count; i++) { v.fromBufferAttribute(P, i).applyMatrix4(H); q.push([v.y, v.z - v.x]); }
  const lo = [0, 1].map(k => Math.min(...q.map(p => p[k]))), hi = [0, 1].map(k => Math.max(...q.map(p => p[k])));
  g.setAttribute("uv", new THREE.Float32BufferAttribute(q.flatMap(p => p.map((n, k) => (n - lo[k]) / (hi[k] - lo[k]))), 2));
  const lit = canvas(560, 270, (x, w, h) => {
    x.fillStyle = "#000"; x.fillRect(0, 0, w, h); x.lineCap = "round"; x.lineWidth = 17; x.strokeStyle = "#fbeaff";
    const W = 62, T = 53, K = 82, D = 118, at = { a: [0, 0, 1, 0], b: [1, 0, 1, 1], c: [1, 1, 1, 2], d: [0, 2, 1, 2], e: [0, 1, 0, 2], f: [0, 0, 0, 1], g: [0, 1, 1, 1] };
    [...CHARGE].forEach((ch, i) => {
      const L = w / 2 - (CHARGE.length * D - (D - W)) / 2 + i * D;
      for (const s of SEG[ch]) { const [a, b, c, d] = at[s], v = a === c, e = 13; x.beginPath(); x.moveTo(L + a * W + (v ? 0 : e), T + b * K + (v ? e : 0)); x.lineTo(L + c * W - (v ? 0 : e), T + d * K - (v ? e : 0)); x.stroke(); }
    });
  });
  return phys({ color: 0x020203, roughness: .1, clearcoat: 1, clearcoatRoughness: .02, emissive: 0xffffff, emissiveMap: lit, emissiveIntensity: 1.6 });
}
export function addBattery(host) {
  host.updateWorldMatrix(true, true);
  const box = new THREE.Box3().setFromObject(host, true), c = box.getCenter(new THREE.Vector3()), made = [];
  const put = (g, m) => { const o = new THREE.Mesh(g, m); host.add(o); made.push(o); return o; };
  // Rating text on the rear face
  const txt = canvas(1024, 380, (x, w, h) => {
    x.fillStyle = "#77787a"; x.font = "500 44px 'Instrument Sans',Arial,sans-serif";
    ["Input Type-C port: 5V DC 2.1A (10W)", "Output Type-C port: 5V DC 2A (10W)", "Total output: 10W", "", "Li-ion battery: 5000mAh (3.7V/18.5Wh)"].forEach((l, i) => x.fillText(l, 150, 80 + i * 60));
  });
  const back = drape(host, new THREE.Vector3(box.min.x, c.y - .006, c.z), new THREE.Vector3(-1, 0, 0), .036, .0134, 8, .00006);
  if (back) put(back.g, phys({ map: txt, transparent: true, roughness: .4, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2 }));
  return made;
}

// Shield labels, traces, prototyping pads and the two lit LEDs. Local frame in mm: x -34 (front) to 34, y -26.5 (digital side) to 26.5.
export function addShield(host) {
  const made = [], S = 24, W = 68, D = 53;
  // Canvas: right = -y, down = -x, so labels read correctly from the front of the robot
  const tex = canvas(D * S, W * S, (g, w, h) => {
    const P = (x, y) => [(26.5 - y) * S, (34 - x) * S];
    const text = (t, x, y, s, al = "center") => { const [a, b] = P(x, y); g.font = `600 ${s * S}px "Instrument Sans",Arial,sans-serif`; g.textAlign = al; g.textBaseline = "middle"; g.fillText(t, a, b); };
    const line = pts => { g.beginPath(); pts.forEach((p, i) => g[i ? "lineTo" : "moveTo"](...P(...p))); g.stroke(); };
    g.strokeStyle = "rgba(20,120,105,.55)"; g.lineWidth = .28 * S;                      // copper under the mask
    for (let i = 0; i < 8; i++) line([[-27 + i * 2.54, -17.2 + i * .3], [-24 + i * 1.6, -14 + i * .4], [-24 + i * 1.6, -12]]);
    for (let i = 0; i < 6; i++) line([[-26 + i * 1.9, 18.6 - i * .5], [-24 + i * 1.4, 15.5]]);
    for (let i = 0; i < 5; i++) line([[-14 + i * 3, 2.5], [-13 + i * 2.6, 0], [-12 + i * 2.6, -3.5]]);
    g.strokeStyle = "#d9b566"; g.lineWidth = .32 * S;                                    // gold pads
    for (let i = 0; i < 4; i++) for (let j = 0; j < 7; j++) { const [a, b] = P(17 + i * 2.2, -17 + j * 2.54); g.beginPath(); g.arc(a, b, .62 * S, 0, 7); g.stroke(); }
    g.fillStyle = "#e9ece8";
    ["RX 0", "TX 1", "2", "~3", "4", "~5", "~6", "7", "8", "~9", "~10", "~11", "12", "13"].forEach((t, i) => text(t, -27.9 + i * 2.54 + (i > 7 ? 1 : 0), -21.8, 1.35, "right"));
    ["A5", "A4", "A3", "A2", "A1", "A0"].forEach((t, i) => text(t, -27.9 + i * 2.54, 21.8, 1.35, "left"));
    text("INT", -28.3, 9.2, 1.1); text("3.3V", -28.3, 2.6, 1.1);
    text("IN3", -28.9, -7.7, 1.1); text("IN2", -21.15, -7.7, 1); text("OUT5", -9.9, -2, 1.1); text("OUT6", -2.4, -2, 1.1);
  });
  // Board-plane quad with explicit UVs so the text faces the front of the robot
  const g = new THREE.BufferGeometry(), z = .00103;
  g.setAttribute("position", new THREE.Float32BufferAttribute([-.034, -.0265, z, .034, -.0265, z, .034, .0265, z, -.034, .0265, z], 3));
  g.setAttribute("normal", new THREE.Float32BufferAttribute([0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1], 3));
  g.setAttribute("uv", new THREE.Float32BufferAttribute([1, 0, 1, 1, 0, 1, 0, 0], 2)); g.setIndex([0, 1, 2, 0, 2, 3]);
  const put = (geo, m) => { const o = new THREE.Mesh(geo, m); host.add(o); made.push(o); return o; };
  put(g, phys({ map: tex, transparent: true, depthWrite: false, roughness: .5, clearcoat: .8, clearcoatRoughness: .08, polygonOffset: true, polygonOffsetFactor: -2 }));
  for (const [x, y, col] of [[-31.2, 9.2, 0xff6a00], [-31.2, 2.6, 0x86e000]]) {
    const o = put(new THREE.BoxGeometry(.0009, .0017, .0007), phys({ color: col, emissive: col, emissiveIntensity: .75 })); o.position.set(x / 1000, y / 1000, .00135);
  }
  return made;
}
