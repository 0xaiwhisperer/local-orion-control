// Cinematic mode: a directed sequence of shots. Each shot pairs a camera move (dolly, orbit,
// close-up, POV, crane) with an arm performance (look-around, whip pan, reveal, look-to-camera)
// and lighting cues. The middle of the sequence is shuffled each loop so it never plays the same.
import * as THREE from 'three';

const V = (x, y, z) => new THREE.Vector3(x, y, z);
const ease = (u) => (u < 0.5 ? 4 * u * u * u : 1 - Math.pow(-2 * u + 2, 3) / 2); // ease-in-out cubic
const easeOut = (u) => 1 - Math.pow(1 - u, 3);
const lerp = (a, b, u) => a + (b - a) * u;
const shuffle = (a) => { for (let i = a.length - 1; i > 0; i--) { const j = (Math.random() * (i + 1)) | 0; [a[i], a[j]] = [a[j], a[i]]; } return a; };

export const SPOTS = {
  mug: V(0.24, 0.07, 0.2), books: V(-0.25, 0.05, 0.22), plant: V(0.05, 0.14, -0.33),
  paper: V(0.02, 0.0, 0.3), floorL: V(-0.38, 0, 0.05), floorR: V(0.4, 0, -0.05),
};

/**
 * aim(point, from, mode) -> joint angles that point the light at (or reach) a world point.
 * poses: Orion pose library (positions in rad).
 */
export class Director {
  constructor({ aim, poses, camera }) {
    this.aim = aim;
    this.P = poses;
    this.camera = camera;
    this.shot = null;
    this.t0 = 0;
    this.n = 0;
    this.order = [];
    this.light = 1;   // lamp light multiplier
    this.room = 1;    // room light multiplier
    this.shake = 0;
    this._look = V(0, 0.2, 0);
    this._head = V();
  }

  // ------------------------------------------------------------------ shot list
  nextShot() {
    if (!this.order.length) {
      this.order = ['awaken', ...shuffle(['scan', 'startle', 'pov', 'hero', 'tilt']), 'hello', 'goodnight'];
      if (this.n > 0) this.order.shift(); // later loops skip the slow wake-up... and wake from goodnight
    }
    const name = this.order.shift();
    this.n++;
    return this[name]();
  }

  /** Build arm keyframes (absolute positions) padded to the shot length. */
  arm(steps, dur) {
    const kfs = steps.map(([q, d, arrival = 'settle', hold = 0]) => ({ positions: q, duration: d, arrival, hold }));
    const used = kfs.reduce((a, k) => a + k.duration + (k.hold || 0), 0);
    if (used < dur) kfs[kfs.length - 1].hold = (kfs[kfs.length - 1].hold || 0) + (dur - used);
    return kfs;
  }
  look(point, from) { return this.aim(point, from || this.P.home.positions); }
  pose(name, over = {}) { return { ...this.P.home.positions, ...(this.P[name]?.positions || {}), ...over }; }

  awaken() {
    const low = this.pose('home_low', { head_pitch_joint: 0.55, shoulder_pitch_joint: 0.62, elbow_pitch_joint: -1.25 });
    const up = this.pose('attentive');
    return {
      name: 'awaken', title: 'I · AWAKENING', dur: 8,
      arm: this.arm([[low, 1.2, 'settle', 1.6], [up, 3.2, 'settle', 0.6], [this.look(SPOTS.paper, up), 1.4]], 8),
      light: (u) => (u < 0.25 ? 0.02 : Math.min(1, (u - 0.25) / 0.35)), room: () => 0.45,
      cam: (u, c) => ({ pos: V(lerp(0.62, 0.36, ease(u)), lerp(0.035, 0.1, ease(u)), lerp(0.78, 0.46, ease(u))), look: c.head, fov: 30 }),
    };
  }

  scan() {
    const [a, b] = Math.random() < 0.5 ? [SPOTS.books, SPOTS.mug] : [SPOTS.mug, SPOTS.books];
    const qa = this.look(a), qb = this.look(b, qa), mid = this.look(SPOTS.paper, qa);
    const dip = { ...mid, head_pitch_joint: mid.head_pitch_joint + 0.12 };
    return {
      name: 'scan', title: 'II · THE SCAN', dur: 9,
      arm: this.arm([[qa, 1.4, 'settle', 1.2], [dip, 1.6, 'through'], [qb, 1.6, 'settle', 1.4], [mid, 1.2]], 9),
      light: () => 1, room: () => 0.4,
      // over-the-shoulder, drifting across behind the lamp; frame where the light lands
      cam: (u, c) => ({ pos: V(lerp(-0.2, 0.2, ease(u)), 0.44, lerp(-0.36, -0.4, u)), look: c.spotOnDesk.clone().lerp(c.head, 0.25), fov: 40 }),
    };
  }

  startle() {
    const calm = this.look(SPOTS.paper);
    const whip = this.look(SPOTS.plant, calm);
    const over = { ...whip, base_yaw_joint: whip.base_yaw_joint * 1.12, head_pitch_joint: whip.head_pitch_joint - 0.12 };
    const recoil = { ...calm, shoulder_pitch_joint: calm.shoulder_pitch_joint - 0.12, head_pitch_joint: calm.head_pitch_joint + 0.15 };
    return {
      name: 'startle', title: 'III · SOMETHING MOVED', dur: 6,
      arm: this.arm([[calm, 0.6, 'settle', 1.1], [recoil, 0.22, 'through'], [over, 0.45, 'through'], [whip, 0.5, 'settle', 1.2], [this.look(SPOTS.plant, whip), 0.6]], 6),
      light: (u) => (u > 0.28 && u < 0.34 ? 1.6 : 1), room: () => 0.3,
      shake: (u) => (u > 0.28 && u < 0.42 ? 0.012 : 0.001),
      // tight profile close-up on the head, slow push
      cam: (u, c) => {
        const side = V(0.2, 0.03, 0.08).multiplyScalar(lerp(1.15, 0.85, ease(u)));
        return { pos: c.head.clone().add(side), look: c.head, fov: 34 };
      },
    };
  }

  pov() {
    const from = this.look(SPOTS.books), to = this.look(SPOTS.mug, from);
    const up = { ...to, head_pitch_joint: to.head_pitch_joint - 0.35 };
    return {
      name: 'pov', title: 'IV · THROUGH ITS EYES', dur: 6,
      arm: this.arm([[from, 0.8, 'settle', 0.6], [to, 2.6, 'through'], [up, 1.4]], 6),
      light: () => 1.15, room: () => 0.35,
      cam: (u, c) => ({ pov: true, fov: 62 }),
    };
  }

  hero() {
    const tall = this.pose('attentive', { shoulder_pitch_joint: 1.35, elbow_pitch_joint: -1.6, head_pitch_joint: -0.45 });
    const left = { ...tall, base_yaw_joint: -0.5, head_roll_joint: 0.12 };
    const right = { ...tall, base_yaw_joint: 0.5, head_roll_joint: -0.12 };
    return {
      name: 'hero', title: 'V · HERO', dur: 9,
      arm: this.arm([[tall, 1.8, 'settle', 0.8], [left, 2, 'through'], [right, 2.6, 'through'], [tall, 1.6]], 9),
      light: () => 1.25, room: () => 0.55,
      // low-angle orbit, ~140 degrees
      cam: (u, c) => {
        const a = lerp(-1.1, 1.35, ease(u)), r = 0.52;
        return { pos: V(Math.sin(a) * r, 0.045, Math.cos(a) * r), look: V(0, 0.24, 0).lerp(c.head, 0.5), fov: 36 };
      },
    };
  }

  tilt() {
    const q = this.look(SPOTS.mug);
    const t1 = { ...q, head_roll_joint: 0.32, head_pitch_joint: q.head_pitch_joint - 0.08 };
    const t2 = { ...q, head_roll_joint: -0.22 };
    return {
      name: 'tilt', title: 'VI · CURIOUS', dur: 6,
      arm: this.arm([[q, 1, 'settle', 0.8], [t1, 0.7, 'settle', 1.0], [t2, 0.6, 'settle', 0.7], [q, 0.8]], 6),
      light: () => 1, room: () => 0.4,
      // from behind the mug: the lamp examines us
      cam: (u, c) => ({ pos: V(0.34, lerp(0.09, 0.11, u), lerp(0.36, 0.3, ease(u))), look: c.head, fov: 32 }),
    };
  }

  hello() {
    // turn to the audience: aim at the final camera spot
    const camPos = V(0.02, 0.26, 0.62);
    const q = this.look(camPos);
    const lean = { ...q, shoulder_pitch_joint: q.shoulder_pitch_joint + 0.06, head_roll_joint: 0.1 };
    return {
      name: 'hello', title: 'VII · HELLO', dur: 6,
      arm: this.arm([[this.look(SPOTS.floorR), 1, 'settle', 0.9], [q, 1.2, 'settle', 1.1], [lean, 1.2]], 6),
      light: (u) => (u > 0.3 ? 1.1 : 0.8), room: () => 0.5,
      cam: (u) => ({ pos: camPos.clone().lerp(V(0.01, 0.3, 0.5), ease(u)), look: V(0, 0.27, 0), fov: lerp(34, 28, ease(u)) }),
    };
  }

  goodnight() {
    const low = this.pose('home_low', { head_pitch_joint: 0.5, shoulder_pitch_joint: 0.6, elbow_pitch_joint: -1.2 });
    return {
      name: 'goodnight', title: 'VIII · GOODNIGHT', dur: 8,
      arm: this.arm([[this.pose('home'), 1.4, 'settle', 0.8], [low, 3.4, 'settle']], 8),
      light: (u) => Math.max(0.05, 1 - ease(Math.min(1, u * 1.2))), room: (u) => lerp(0.5, 0.25, u),
      // crane up and away to a high wide
      cam: (u) => ({ pos: V(lerp(0.3, 0.05, ease(u)), lerp(0.3, 1.05, ease(u)), lerp(0.55, 0.42, ease(u))), look: V(0, 0.1, 0), fov: lerp(34, 40, u) }),
    };
  }

  // ------------------------------------------------------------------ per frame
  /** ctx: {head, spotOnDesk, povCam}. Returns progress u. */
  tick(shotTime, now, ctx) {
    const s = this.shot;
    if (!s) return 0;
    this.time = shotTime;
    const u = Math.min(1, shotTime / s.dur); // shot clock = the arm trajectory clock, so they never drift
    const c = s.cam(u, ctx);
    if (c.pov && ctx.povCam) {
      ctx.povCam.getWorldPosition(this.camera.position);
      ctx.povCam.getWorldQuaternion(this.camera.quaternion);
    } else {
      // cut on the first frame of a shot, then smooth framing
      const first = this.frames++ === 0;
      this.camera.position.copy(c.pos);
      if (first) this._look.copy(c.look); else this._look.lerp(c.look, 0.12);
      this.camera.lookAt(this._look);
    }
    // handheld feel + shake cues
    const amp = (s.shake ? s.shake(u) : 0.0012);
    const t = now / 1000;
    this.camera.position.x += Math.sin(t * 1.7) * amp + Math.sin(t * 13.1) * amp * 0.3;
    this.camera.position.y += Math.sin(t * 2.3 + 1) * amp * 0.7;
    if (this.camera.fov !== c.fov) { this.camera.fov = c.fov; this.camera.updateProjectionMatrix(); }
    this.light = s.light ? s.light(u) : 1;
    this.room = 0.5 + 0.6 * (s.room ? s.room(u) : 1); // moody but the desk still reads
    return u;
  }

  begin(shot, now) { this.shot = shot; this.t0 = now; this.frames = 0; }
}
