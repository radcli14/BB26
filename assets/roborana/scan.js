// Swaps the CAD boards (UNO Q + motion shield) for the photogrammetry scan of the real pair.
import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

// Scan -> shield link frame, registered in plan on the two header rows; height set by eye against the real robot.
const SCALE = 0.86, POSITION = [-0.0020, -0.0008, 0.0015], YAW = Math.PI / 2;

// Call after finishes and added details are in place. Returns { set(on), on, mesh }.
export function boardScan(robot, url, onMesh = () => {}) {
  const visual = link => robot.links[link].children.find(c => c.isURDFVisual), shield = visual("motion_shield");
  const cad = [];                                                  // everything the scan replaces; the mounting screws stay
  shield.traverse(m => { if (m.isMesh) cad.push(m); });
  visual("uno_q").traverse(m => { if (m.isMesh && m.material.name !== "zinc") cad.push(m); });
  let loading = null;
  const api = {
    on: false, mesh: null,
    async set(on) {
      api.on = on;
      if (on && !api.mesh) {
        loading ??= new GLTFLoader().loadAsync(url).catch(e => { loading = null; throw e; });
        const scene = (await loading).scene;
        if (!api.mesh) {
          scene.scale.setScalar(SCALE); scene.position.set(...POSITION); scene.rotation.set(0, 0, YAW);
          scene.traverse(m => { if (m.isMesh) { api.mesh = m; m.material.roughness = .55; onMesh(m); } });
          api.root = scene; shield.add(scene);
        }
      }
      if (api.root) api.root.visible = api.on;                     // api.on, in case it was switched back while loading
      cad.forEach(m => { m.visible = !(api.on && api.mesh) && !m.userData.hidden; });
    },
  };
  return api;
}
