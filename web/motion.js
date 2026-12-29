// Trajectories (Orion motion files, user timelines, recorded performances) and look-at IK.
import * as THREE from 'three';
import { JOINT_ORDER } from './robot.js';

/**
 * Compile an Orion-format motion into waypoints.
 * motion: { space: 'absolute'|'anchor_relative', keyframes:[{pose?, positions?, offsets?, duration, arrival, hold}] }
 * start: current joint angles; anchor: pose angles that offsets are relative to.
 * Returns [{t, q:{joint:rad}, settle:bool}]
 */
export function compileMotion(motion, start, anchor, poses, speed = 1) {
  const pts = [{ t: 0, q: { ...start }, settle: true }];
  let t = 0;
  for (const kf of motion.keyframes) {
    let q;
    if (kf.pose) q = { ...anchor, ...(poses[kf.pose]?.positions || {}) };
    else if (kf.positions) q = { ...anchor, ...kf.positions };
    else {
      q = {};
      for (const j of JOINT_ORDER) q[j] = (anchor[j] ?? 0) + (kf.offsets?.[j] ?? 0);
    }
    t += Math.max(0.05, (kf.duration ?? 1) / speed);
    const settle = kf.arrival !== 'through';
    pts.push({ t, q, settle, marker: kf.marker });
    if (settle && kf.hold > 0) {
      t += kf.hold / speed;
      pts.push({ t, q: { ...q }, settle: true });
    }
  }
  pts[pts.length - 1].settle = true;
  return pts;
}

/** Cubic Hermite sampler: zero velocity at settle points, Catmull-Rom tangents at through points. */
export class Trajectory {
  constructor(points, name = '') {
    this.p = points;
    this.name = name;
    this.duration = points[points.length - 1].t;
    this.joints = Object.keys(points[0].q);
    this.v = points.map((pt, i) => {
      const v = {};
      for (const j of this.joints) {
        if (pt.settle || i === 0 || i === points.length - 1) { v[j] = 0; continue; }
        const a = points[i - 1], b = points[i + 1];
        v[j] = ((b.q[j] ?? 0) - (a.q[j] ?? 0)) / Math.max(1e-3, b.t - a.t);
      }
      return v;
    });
  }

  sample(t) {
    const p = this.p;
    if (t <= 0) return { ...p[0].q };
    if (t >= this.duration) return { ...p[p.length - 1].q };
    let i = 1;
    while (p[i].t < t) i++;
    const a = p[i - 1], b = p[i], h = b.t - a.t;
    const s = h > 0 ? (t - a.t) / h : 1;
    const s2 = s * s, s3 = s2 * s;
    const h00 = 2 * s3 - 3 * s2 + 1, h10 = s3 - 2 * s2 + s, h01 = -2 * s3 + 3 * s2, h11 = s3 - s2;
    const q = {};
    for (const j of this.joints) {
      const qa = a.q[j] ?? 0, qb = b.q[j] ?? qa;
      q[j] = h00 * qa + h10 * h * this.v[i - 1][j] + h01 * qb + h11 * h * this.v[i][j];
    }
    return q;
  }

  markerAt(t0, t1) {
    return this.p.filter((pt) => pt.marker && pt.t > t0 && pt.t <= t1).map((pt) => pt.marker);
  }
}

/** Simple ease between two poses (used for pose buttons). Duration scales with distance. */
export function moveTo(from, to, maxVel = 1.2, minDur = 0.6) {
  let d = 0;
  for (const j of Object.keys(to)) d = Math.max(d, Math.abs((to[j] ?? 0) - (from[j] ?? 0)));
  const dur = Math.max(minDur, (1.6 * d) / maxVel);
  return new Trajectory([
    { t: 0, q: { ...from }, settle: true },
    { t: dur, q: { ...from, ...to }, settle: true },
  ]);
}

/** Recorded performance -> trajectory (linear between dense samples). */
export class Recording {
  constructor(samples, name = 'recording') {
    this.s = samples; // [{t, q}]
    this.name = name;
    this.duration = samples.length ? samples[samples.length - 1].t : 0;
  }
  sample(t) {
    const s = this.s;
    if (!s.length) return {};
    if (t <= s[0].t) return { ...s[0].q };
    if (t >= this.duration) return { ...s[s.length - 1].q };
    let lo = 0, hi = s.length - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (s[m].t <= t) lo = m; else hi = m; }
    const a = s[lo], b = s[hi], k = (t - a.t) / Math.max(1e-6, b.t - a.t);
    const q = {};
    for (const j of Object.keys(a.q)) q[j] = a.q[j] + ((b.q[j] ?? a.q[j]) - a.q[j]) * k;
    return q;
  }
  markerAt() { return []; }
}

/**
 * Look-at IK: rotate joints so the light frame's +Z axis points at `target` (world).
 * Uses a mesh-less kinematic copy of the robot. Numeric gradient descent with a
 * pull toward `rest` so the arm keeps a natural lamp posture.
 */
export class LookAtIK {
  constructor(chain, lightFrame, limits) {
    this.chain = chain;      // buildRobot() result without meshes, placed in the same world transform
    this.frame = lightFrame; // Object3D (light_frame)
    this.limits = limits;    // {joint:[min,max]}
    this.weights = { base_yaw_joint: 0.02, shoulder_pitch_joint: 0.6, elbow_pitch_joint: 0.6, head_pitch_joint: 0.08, head_roll_joint: 0.15 };
    this._p = new THREE.Vector3(); this._d = new THREE.Vector3(); this._t = new THREE.Vector3();
  }

  // mode 'look': point the light (+Z of light_frame) at target.
  // mode 'reach': bring the light_frame origin (centre of the shade) to target.
  cost(q, target, rest, active, mode = 'look') {
    this.chain.set(q);
    this.chain.root.updateMatrixWorld(true);
    this.frame.getWorldPosition(this._p);
    let c, reg = 0.02;
    if (mode === 'reach') {
      const d = this._p.distanceTo(target) / 0.05; // 5 cm = 1 unit
      c = 0.5 * d * d;
      reg = 0.005;
    } else {
      this._d.set(0, 0, 1).transformDirection(this.frame.matrixWorld);
      this._t.copy(target).sub(this._p).normalize();
      c = 1 - this._d.dot(this._t);
    }
    for (const j of active) {
      const dq = q[j] - (rest[j] ?? q[j]);
      c += reg * (this.weights[j] ?? 0.1) * dq * dq;
    }
    return c;
  }

  /** Distance (m) from the light_frame origin to target for joint values q. */
  reachError(q, target) {
    this.chain.set(q);
    this.chain.root.updateMatrixWorld(true);
    return this.frame.getWorldPosition(this._p).distanceTo(target);
  }

  solve(q0, target, rest, active = Object.keys(this.limits), iters = 40, mode = 'look') {
    const q = { ...q0 };
    let c = this.cost(q, target, rest, active, mode);
    let step = 0.15;
    const eps = 1e-4;
    for (let it = 0; it < iters && step > 1e-4; it++) {
      const g = {};
      for (const j of active) {
        const s = q[j];
        q[j] = s + eps;
        g[j] = (this.cost(q, target, rest, active, mode) - c) / eps;
        q[j] = s;
      }
      let n = 0;
      for (const j of active) n += g[j] * g[j];
      n = Math.sqrt(n) || 1;
      const trial = { ...q };
      for (const j of active) {
        const [lo, hi] = this.limits[j];
        trial[j] = Math.min(hi, Math.max(lo, q[j] - (step * g[j]) / n));
      }
      const ct = this.cost(trial, target, rest, active, mode);
      if (ct < c) { Object.assign(q, trial); c = ct; step *= 1.3; } else step *= 0.5;
    }
    return { q, error: c };
  }
}
