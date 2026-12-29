// Minimal URDF loader for Orion: builds a three.js kinematic tree from
// orion-v2.urdf and the real STL meshes. URDF is Z-up; the caller rotates the
// returned root into three.js' Y-up world.
import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

export const JOINT_ORDER = [
  'base_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint', 'head_pitch_joint', 'head_roll_joint',
];

const num = (s, d = [0, 0, 0]) => (s ? s.trim().split(/\s+/).map(Number) : d);

export async function parseURDF(url) {
  const xml = new DOMParser().parseFromString(await (await fetch(url)).text(), 'text/xml');
  const links = {};
  for (const l of xml.querySelectorAll('robot > link')) {
    const visuals = [];
    for (const v of l.querySelectorAll(':scope > visual')) {
      const o = v.querySelector('origin');
      const m = v.querySelector('geometry > mesh');
      if (!m) continue;
      visuals.push({
        name: v.getAttribute('name'),
        file: m.getAttribute('filename'),
        xyz: num(o?.getAttribute('xyz')),
        rpy: num(o?.getAttribute('rpy')),
      });
    }
    links[l.getAttribute('name')] = { name: l.getAttribute('name'), visuals };
  }
  const joints = [];
  for (const j of xml.querySelectorAll('robot > joint')) {
    const o = j.querySelector('origin');
    const lim = j.querySelector('limit');
    joints.push({
      name: j.getAttribute('name'),
      type: j.getAttribute('type'),
      parent: j.querySelector('parent').getAttribute('link'),
      child: j.querySelector('child').getAttribute('link'),
      xyz: num(o?.getAttribute('xyz')),
      rpy: num(o?.getAttribute('rpy')),
      axis: num(j.querySelector('axis')?.getAttribute('xyz'), [1, 0, 0]),
      lower: lim ? +lim.getAttribute('lower') : 0,
      upper: lim ? +lim.getAttribute('upper') : 0,
    });
  }
  const childOf = new Set(joints.map((j) => j.child));
  const root = Object.keys(links).find((n) => !childOf.has(n));
  return { links, joints, root };
}

// URDF rpy = fixed-axis roll/pitch/yaw = intrinsic ZYX
const setOrigin = (obj, xyz, rpy) => {
  obj.position.set(...xyz);
  obj.quaternion.setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX'));
};

const geomCache = new Map();
export function loadGeometry(base, file) {
  const url = base + file;
  if (!geomCache.has(url)) {
    geomCache.set(url, new Promise((res) => {
      new STLLoader().load(url, (g) => { g.computeVertexNormals(); res(g); }, undefined, () => res(null));
    }));
  }
  return geomCache.get(url);
}

/**
 * Build a robot instance.
 * materialFor(visualFile) -> THREE.Material, or null to skip visuals (pure kinematic chain).
 * Returns { root, joints: {name: {joint, rot, axis, lower, upper, angle}}, links: {name: Object3D}, ready }
 */
export function buildRobot(desc, base, materialFor, onMeshProgress) {
  const linkObjs = {};
  const jointObjs = {};
  const pending = [];
  for (const [name, l] of Object.entries(desc.links)) {
    const obj = new THREE.Group();
    obj.name = name;
    linkObjs[name] = obj;
    if (!materialFor) continue;
    for (const v of l.visuals) {
      const mat = materialFor(v.file);
      if (!mat) continue;
      const holder = new THREE.Group();
      setOrigin(holder, v.xyz, v.rpy);
      obj.add(holder);
      pending.push(loadGeometry(base, v.file).then((g) => {
        if (g) {
          const mesh = new THREE.Mesh(g, mat);
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          mesh.userData.file = v.file;
          holder.add(mesh);
        }
        onMeshProgress?.();
      }));
    }
  }
  for (const j of desc.joints) {
    const origin = new THREE.Group();
    origin.name = j.name + '_origin';
    setOrigin(origin, j.xyz, j.rpy);
    const rot = new THREE.Group();
    rot.name = j.name;
    origin.add(rot);
    rot.add(linkObjs[j.child]);
    linkObjs[j.parent].add(origin);
    if (j.type !== 'fixed') {
      jointObjs[j.name] = {
        rot, axis: new THREE.Vector3(...j.axis).normalize(), lower: j.lower, upper: j.upper, angle: 0,
      };
    }
  }
  const root = new THREE.Group();
  root.add(linkObjs[desc.root]);
  return {
    root, joints: jointObjs, links: linkObjs, visualCount: pending.length, ready: Promise.all(pending),
    set(angles) {
      for (const [n, a] of Object.entries(angles)) {
        const j = jointObjs[n];
        if (!j || a == null || !Number.isFinite(a)) continue;
        j.angle = a;
        j.rot.quaternion.setFromAxisAngle(j.axis, a);
      }
    },
    get() {
      const o = {};
      for (const [n, j] of Object.entries(jointObjs)) o[n] = j.angle;
      return o;
    },
  };
}
