// Character mode: an endless, self-directed performance. It chains Orion's library motions with
// procedural dance moves, picks what to do next from personality parameters, and layers a small
// "alive" motion (breathing, drifting gaze, bounce on the beat) on top of everything.
import { compileMotion, Trajectory } from './motion.js';
import { JOINT_ORDER } from './robot.js';

const SH = 'shoulder_pitch_joint', EL = 'elbow_pitch_joint', HP = 'head_pitch_joint', HR = 'head_roll_joint', BY = 'base_yaw_joint';

// library motions grouped by mood (anchor-relative ones only, so they work at any heading)
const MOODS = {
  happy: ['speak_react_happy', 'speak_react_laugh', 'wave_back', 'mutual_gaze_hi', 'speak_react_agree', 'speak_emphasis_nod'],
  curious: ['idle_head_curiosity', 'peek_new_object', 'speak_react_curious', 'listen_lean_in', 'mutual_gaze_notice', 'arrival_notice', 'speak_reflective_tilt', 'think_beat_a', 'think_beat_b'],
  idle: ['idle_breathe', 'idle_micro_glance', 'idle_weight_shift', 'idle_shoulder_adjust', 'idle_attentive_hold', 'idle_directional_hold', 'speak_calm_sway'],
  shy: ['speak_react_shy', 'mutual_gaze_away', 'speak_react_surprised'],
  sleepy: ['yawn', 'sleep_settle', 'wake_stretch'],
};

export const PRESETS = {
  chill:   { energy: 0.25, bubbly: 0.25, curiosity: 0.5, dance: 0.2, wander: 0.3, tempo: 84 },
  bubbly:  { energy: 0.7, bubbly: 0.95, curiosity: 0.55, dance: 0.55, wander: 0.5, tempo: 112 },
  party:   { energy: 0.95, bubbly: 0.8, curiosity: 0.2, dance: 0.95, wander: 0.6, tempo: 124 },
  curious: { energy: 0.5, bubbly: 0.4, curiosity: 0.95, dance: 0.15, wander: 0.75, tempo: 96 },
  sleepy:  { energy: 0.05, bubbly: 0.1, curiosity: 0.2, dance: 0.05, wander: 0.15, tempo: 70 },
};

const rnd = (a, b) => a + Math.random() * (b - a);
const pick = (arr) => arr[Math.floor(Math.random() * arr.length)];
function weighted(entries) {
  const total = entries.reduce((a, [, w]) => a + Math.max(0, w), 0);
  let r = Math.random() * total;
  for (const [k, w] of entries) if ((r -= Math.max(0, w)) <= 0) return k;
  return entries[0][0];
}

export class Character {
  /** lib: {poses, motions}; limits(): {joint:[min,max]} */
  constructor(lib, limits) {
    this.lib = lib;
    this.limits = limits;
    this.p = { ...PRESETS.bubbly };
    this.heading = 0;
    this.last = '';
    this.activity = '';
    this.dancing = false;
  }

  get beat() { return 60 / this.p.tempo; }

  /** The posture everything is relative to: home (or a livelier/lower variant) turned to the current heading. */
  anchor() {
    const P = this.lib.poses;
    const base = this.p.energy < 0.15 ? P.home_low : this.p.energy > 0.6 ? (P.attentive || P.home) : P.home;
    return { ...P.home.positions, ...base.positions, [BY]: this.heading };
  }

  /** Smooth move with a bubbly overshoot, so arrivals have a little spring. */
  glide(from, to, dur) {
    const b = this.p.bubbly;
    const pts = [{ t: 0, q: { ...from }, settle: true }];
    if (b > 0.2) {
      const over = {};
      for (const j of JOINT_ORDER) over[j] = to[j] + (to[j] - from[j]) * 0.18 * b;
      pts.push({ t: dur * 0.72, q: over, settle: false });
    }
    pts.push({ t: dur, q: { ...to }, settle: true });
    return new Trajectory(pts, 'glide');
  }

  hold(q, s) {
    return new Trajectory([{ t: 0, q: { ...q }, settle: true }, { t: s, q: { ...q }, settle: true }], 'hold');
  }

  speed() { return 0.65 + this.p.energy * 0.95; }

  /** Next chunk of the performance, starting from joint angles q. Returns {label, queue:[Trajectory]}. */
  next(q) {
    const p = this.p, e = p.energy, b = p.bubbly;
    const kind = weighted([
      ['dance', p.dance * (0.35 + e) * 1.4],
      ['happy', 0.12 + b * 0.8],
      ['curious', p.curiosity * 0.9],
      ['wander', p.wander * 0.55],
      ['idle', 0.15 + (1 - e) * 0.55],
      ['sleepy', Math.pow(1 - e, 3) * 0.6],
    ].filter(([k]) => k !== this.last || k === 'dance' && p.dance > 0.8));
    this.last = kind;
    this.mood = kind;
    this.move = kind;
    this.anchorPitch = this.anchor()[HP];
    this.dancing = kind === 'dance';
    const queue = [];
    let start = { ...q };

    if (kind === 'wander') {
      // turn to a new spot on the desk and give it a look
      const reach = 0.25 + p.wander * 1.15;
      let h = this.heading + rnd(0.5, 1.0) * reach * (Math.random() < 0.5 ? -1 : 1);
      const [lo, hi] = this.limits()[BY];
      h = Math.max(lo + 0.1, Math.min(hi - 0.1, h));
      if (Math.abs(h - this.heading) < 0.2) h = -h * 0.8 || 0.6;
      this.heading = h;
      const to = this.anchor();
      const d = Math.max(...JOINT_ORDER.map((j) => Math.abs(to[j] - start[j])));
      queue.push(this.glide(start, to, Math.max(0.5, (1.4 * d) / this.speed())));
      start = to;
      const m = this.lib.motions[pick(['idle_micro_glance', 'idle_head_curiosity', 'arrival_notice', 'speak_react_curious'])];
      if (m) queue.push(new Trajectory(compileMotion(m, start, to, this.lib.poses, this.speed()), m.name));
      this.activity = `wandering to ${Math.round((h * 180) / Math.PI)}°`;
      return { label: this.activity, queue };
    }

    // everything else happens at the current heading: settle onto the anchor first if we drifted
    const anchor = this.anchor();
    const d = Math.max(...JOINT_ORDER.map((j) => Math.abs(anchor[j] - start[j])));
    if (d > 0.05) { queue.push(this.glide(start, anchor, Math.max(0.35, (1.3 * d) / this.speed()))); start = anchor; }

    if (kind === 'dance') {
      const name = this.danceName();
      this.move = name;
      const kfs = this.danceMove(name);
      queue.push(new Trajectory(compileMotion({ keyframes: kfs }, start, anchor, this.lib.poses, 1), name));
      this.activity = `dancing: ${name}`;
    } else {
      const m = this.lib.motions[pick(MOODS[kind].filter((n) => this.lib.motions[n]))];
      this.move = m.name;
      queue.push(new Trajectory(compileMotion(m, start, anchor, this.lib.poses, this.speed()), m.name));
      this.activity = `${kind}: ${m.name.replaceAll('_', ' ')}`;
      // bubbly characters sometimes giggle straight after a reaction
      if (kind !== 'happy' && Math.random() < b * 0.35) {
        const g = this.lib.motions.speak_react_laugh;
        if (g) queue.push(new Trajectory(compileMotion(g, anchor, anchor, this.lib.poses, this.speed()), 'giggle'));
      }
    }
    // a pause before the next idea; calm characters linger longer (the alive layer keeps it moving)
    const pause = (1 - e) * rnd(0.3, 2.2) + (kind === 'sleepy' ? 1.5 : 0);
    if (pause > 0.15) queue.push(this.hold(anchor, pause));
    return { label: this.activity, queue };
  }

  danceName() {
    const moves = ['bob', 'sway', 'nod', 'wiggle', 'twist', 'peekaboo', 'spin', 'bounce'];
    let n;
    do n = pick(moves); while (n === this.lastDance && Math.random() < 0.8);
    this.lastDance = n;
    return n;
  }

  /** Procedural dance moves as anchor-relative keyframes on the beat. */
  danceMove(name) {
    const B = this.beat, A = 0.55 + this.p.bubbly * 0.75, bars = this.p.energy > 0.6 ? 2 : 1;
    const k = [];
    const kf = (offsets, beats, arrival = 'through', hold = 0) => k.push({ offsets, duration: beats * B, arrival, hold });
    switch (name) {
      case 'bob':
        for (let i = 0; i < 4 * bars; i++) {
          kf({ [SH]: 0.08 * A, [EL]: 0.06 * A, [HP]: 0.16 * A }, 0.5);
          kf({ [SH]: -0.05 * A, [EL]: -0.04 * A, [HP]: -0.14 * A }, 0.5);
        }
        break;
      case 'sway':
        for (let i = 0; i < 4 * bars; i++) {
          const s = i % 2 ? 1 : -1;
          kf({ [BY]: 0.32 * A * s, [HR]: -0.22 * A * s, [HP]: -0.05 * A }, 1);
        }
        break;
      case 'nod':
        for (let i = 0; i < 8 * bars; i++) kf({ [HP]: (i % 2 ? -0.12 : 0.22) * A, [SH]: (i % 2 ? 0 : 0.03) * A }, 0.5);
        break;
      case 'wiggle':
        for (let i = 0; i < 8 * bars; i++) kf({ [HR]: (i % 2 ? 0.28 : -0.28) * A, [HP]: -0.1 * A }, 0.25);
        kf({ [HP]: -0.2 * A }, 1, 'settle', B * 0.5);
        break;
      case 'twist':
        for (let i = 0; i < 4 * bars; i++) {
          const s = i % 2 ? 1 : -1;
          kf({ [BY]: 0.45 * A * s, [HR]: 0.3 * A * s, [SH]: 0.06 * A, [HP]: 0.1 * A }, 0.5);
          kf({ [BY]: 0.2 * A * s, [HR]: 0.1 * A * s, [SH]: -0.04 * A, [HP]: -0.1 * A }, 0.5);
        }
        break;
      case 'peekaboo':
        kf({ [SH]: 0.22 * A, [EL]: 0.15 * A, [HP]: 0.45 * A }, 1.5, 'settle', B);
        kf({ [SH]: -0.1 * A, [EL]: -0.08 * A, [HP]: -0.32 * A, [HR]: 0.2 * A }, 0.5);
        kf({ [HP]: -0.25 * A, [HR]: -0.2 * A }, 0.5);
        kf({ [HP]: -0.3 * A, [HR]: 0.15 * A }, 0.5);
        break;
      case 'spin':
        kf({ [BY]: -0.8 * A, [HP]: -0.15 * A, [HR]: 0.2 * A }, 1.5);
        kf({ [BY]: 0.8 * A, [HP]: -0.25 * A, [HR]: -0.2 * A }, 3);
        kf({ [BY]: 0, [HP]: -0.1 * A }, 1.5);
        break;
      case 'bounce':
        for (let i = 0; i < 4 * bars; i++) {
          kf({ [SH]: 0.12 * A, [EL]: 0.12 * A, [HP]: 0.08 * A }, 0.35);
          kf({ [SH]: -0.1 * A, [EL]: -0.1 * A, [HP]: -0.2 * A, [HR]: (i % 2 ? 0.12 : -0.12) * A }, 0.65);
        }
        break;
    }
    kf({}, 1, 'settle');
    return k;
  }

  /** The "alive" layer added on top of whatever is playing, t in seconds. */
  overlay(t) {
    // parameters glide toward the sliders, and phases accumulate, so personality changes never jump
    const dt = Math.min(0.1, Math.max(0, t - (this._t ?? t)));
    this._t = t;
    const s = (this._s ??= { ...this.p, danceAmt: 0 });
    const k = 1 - Math.exp(-dt / 0.8);
    for (const key of ["energy", "bubbly", "curiosity", "tempo"]) s[key] += (this.p[key] - s[key]) * k;
    s.danceAmt += ((this.dancing ? 1 : 0) - s.danceAmt) * k;
    const e = s.energy, b = s.bubbly, p = s;
    this._breathPh = ((this._breathPh ?? 0) + dt / (4.2 - 2.4 * e)) % 1;
    this._beatPh = ((this._beatPh ?? 0) + (dt * s.tempo) / 60) % 1;
    const breath = Math.sin(2 * Math.PI * this._breathPh);
    const drift = (f) => Math.sin(t * f) * 0.6 + Math.sin(t * f * 2.37 + 1.3) * 0.4;
    const beatPh = this._beatPh;
    // bubbly bounce on the beat (stronger while dancing)
    const bounce = (Math.abs(Math.sin(Math.PI * beatPh)) - 0.64) * b * (0.02 + 0.03 * s.danceAmt);
    return {
      [SH]: breath * 0.012 * (1 + b) + bounce * 0.6,
      [EL]: -breath * 0.008 * (1 + b),
      [HP]: drift(0.31) * 0.035 * (0.4 + p.curiosity) - bounce,
      [HR]: drift(0.23) * 0.03 * (0.3 + b),
      [BY]: drift(0.13) * 0.025 * p.curiosity,
    };
  }
}
