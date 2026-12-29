// "Alive" layer for head tracking. Instead of copying your head rigidly, the lamp:
// - follows with a springy, slightly overshooting motion (it has mass and eagerness)
// - breathes and makes tiny eye-darts while it watches you
// - reacts to your face: smile -> happy bounce, raised brows -> surprised jolt back,
//   talking -> listening nods, blink -> its light blinks with you
// - when you leave, it searches for you; when you come back, it greets you
const J = ['base_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint', 'head_pitch_joint', 'head_roll_joint'];
const SH = 'shoulder_pitch_joint', EL = 'elbow_pitch_joint', HP = 'head_pitch_joint', HR = 'head_roll_joint', BY = 'base_yaw_joint';
const env = (u) => (u <= 0 || u >= 1 ? 0 : Math.sin(Math.PI * u)); // 0 -> 1 -> 0

export class HeadLife {
  constructor() {
    this.q = null; this.v = {};
    this.t = 0;
    this.lost = 0;
    this.searching = false;
    this.reactions = [];   // {name, t, dur, fn(u) -> offsets}
    this.cool = {};        // cooldowns per reaction
    this.hold = {};        // how long each expression has been held
    this.light = 1;
    this.mood = 'idle'; this.move = 'watch';
    this.liveliness = 0.7;
    this.events = [];
  }

  react(name, dur, fn, cooldown = 2.5) {
    if ((this.cool[name] || 0) > this.t) return false;
    this.cool[name] = this.t + cooldown;
    this.reactions.push({ name, t0: this.t, dur, fn });
    this.events.push(name);
    return true;
  }

  /** dt seconds; face = tracker result or null; goal = joint angles from tracking (or null); home = rest posture. */
  update(dt, face, goal, home) {
    this.t += dt;
    this.events = [];
    const L = this.liveliness;
    if (!this.q) { this.q = { ...(goal || home) }; for (const j of J) this.v[j] = 0; }

    // ---------------- where to look: you, or searching for you
    let target = goal;
    if (!face) {
      this.lost += dt;
      if (this.lost > 1.2) {
        if (!this.searching) { this.searching = true; this.searchT = 0; this.events.push('lost'); }
        this.searchT += dt;
        const s = this.searchT;
        target = {
          ...home,
          [BY]: Math.sin(s * 0.55) * 0.75,
          [HP]: home[HP] - 0.15 + Math.sin(s * 0.9) * 0.08,
          [HR]: Math.sin(s * 0.37) * 0.22,
          [SH]: home[SH] + 0.08 + Math.sin(s * 0.45) * 0.05, // leans out a bit to look
        };
        this.mood = 'curious'; this.move = 'searching';
      } else target = this.q; // brief dropout: just hold
    } else {
      if (this.searching && this.searchT > 1.5) this.greet();
      this.searching = false;
      this.lost = 0;
      this.mood = 'idle'; this.move = this.reactions.length ? this.move : 'watch';
      this.expressions(dt, face.blend || {});
    }

    // ---------------- springy follow (2nd-order: lively overshoot, scaled by liveliness)
    const f = 1.3 + 1.7 * L, zeta = 0.85 - 0.45 * L, w = 2 * Math.PI * f;
    for (const j of J) {
      const a = w * w * ((target[j] ?? this.q[j]) - this.q[j]) - 2 * zeta * w * this.v[j];
      this.v[j] += a * dt;
      this.q[j] += this.v[j] * dt;
    }

    // ---------------- alive overlay: breathing + micro eye-darts
    const out = { ...this.q };
    const breath = Math.sin(this.t * (2 * Math.PI / 3.6));
    out[SH] += breath * 0.012 * (0.5 + L);
    out[EL] -= breath * 0.008 * (0.5 + L);
    if (!this._dartT || this.t > this._dartT) { this._dart = (Math.random() - 0.5) * 0.05 * L; this._dartT = this.t + 0.6 + Math.random() * 2.2; }
    this._dartS = (this._dartS ?? 0) + (this._dart - (this._dartS ?? 0)) * Math.min(1, dt * 18);
    out[HR] += this._dartS * 0.6; out[HP] += this._dartS * 0.4;

    // ---------------- reactions (additive, enveloped)
    this.light = 1;
    this.reactions = this.reactions.filter((r) => {
      const u = (this.t - r.t0) / r.dur;
      if (u >= 1) return false;
      const o = r.fn(u, this);
      for (const j in o) if (j in out) out[j] += o[j] * (0.6 + 0.6 * L);
      if (o.light != null) this.light = Math.min(this.light, o.light);
      return true;
    });
    return out;
  }

  expressions(dt, b) {
    const held = (key, v, thr) => { this.hold[key] = v > thr ? (this.hold[key] || 0) + dt : 0; return this.hold[key]; };
    const smile = ((b.mouthSmileLeft || 0) + (b.mouthSmileRight || 0)) / 2;
    const brows = b.browInnerUp || 0;
    const jaw = b.jawOpen || 0;
    const blink = Math.min(b.eyeBlinkLeft || 0, b.eyeBlinkRight || 0);

    if (held('smile', smile, 0.45) > 0.35 && this.react('happy', 1.4, (u) => ({
      [HP]: -0.22 * env(u) - 0.1 * Math.sin(u * Math.PI * 4) * env(u),
      [HR]: 0.18 * Math.sin(u * Math.PI * 3) * env(u),
      [SH]: -0.06 * env(u),
    }), 3)) { this.mood = 'happy'; this.move = 'smile back'; }

    if (held('brows', brows, 0.55) > 0.2 && this.react('surprised', 1.1, (u) => {
      const k = u < 0.2 ? u / 0.2 : 1 - (u - 0.2) / 0.8; // fast jolt, slow recovery
      return { [SH]: -0.14 * k, [HP]: -0.25 * k, [EL]: -0.05 * k };
    }, 3)) { this.mood = 'shy'; this.move = 'surprised'; }

    // talking: little listening nods while your mouth moves
    if (held('talk', jaw, 0.25) > 0.15 && this.react('listen', 0.9, (u) => ({ [HP]: 0.09 * env(u), [HR]: 0.05 * env(u) }), 1.6)) {
      this.mood = 'curious'; this.move = 'listening';
    }

    // you blink, the lamp blinks its light
    if (blink > 0.55 && !this._blinked) {
      this._blinked = true;
      this.react('blink', 0.22, (u) => ({ light: 0.15 + 0.85 * (1 - env(u)) }), 0.25);
    } else if (blink < 0.3) this._blinked = false;
  }

  greet() {
    this.react('greet', 1.8, (u) => ({
      [SH]: -0.1 * env(u),
      [HP]: -0.25 * env(u) + 0.08 * Math.sin(u * Math.PI * 6) * env(u),
      [HR]: 0.15 * Math.sin(u * Math.PI * 2),
    }), 5);
    this.mood = 'happy'; this.move = 'welcome back';
  }

  /** a stand-in "character" so the existing LED and sound engines can follow this mood */
  charLike() {
    const c = (this._c ??= { p: { energy: 0.6, bubbly: 0.75, curiosity: 0.7, dance: 0, wander: 0, tempo: 100 }, heading: 0 });
    c.mood = this.mood; c.move = this.move;
    return c;
  }
}
