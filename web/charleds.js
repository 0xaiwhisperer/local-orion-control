// Character lights: turns what the character is doing (mood, dance move, beat, how fast it moves)
// into LED strip frames. Bubbliness adds floating "bubbles" that drift and pop; energy sets pace
// and brightness. Output: array of [r,g,b] 0-255, streamed to the bridge and drawn in the preview.

const TAU = Math.PI * 2;
const frac = (x) => x - Math.floor(x);
const clamp01 = (x) => Math.max(0, Math.min(1, x));
function hsv(h, s, v) {
  h = frac(h) * 6;
  const i = Math.floor(h), f = h - i, p = v * (1 - s), q = v * (1 - s * f), t = v * (1 - s * (1 - f));
  return [[v, t, p], [q, v, p], [p, v, t], [p, q, v], [t, p, v], [v, p, q]][i % 6];
}
// warm pastel palette that reads "bubbly": peach, pink, lilac, mint, sky, lemon
const BUBBLY = [0.04, 0.93, 0.8, 0.42, 0.55, 0.14];

export class CharacterLights {
  constructor(character, count = 28) {
    this.c = character;
    this.n = count;
    this.buf = [];
    this.bubbles = [];  // {u, v, hue, life, size}
    this.pops = [];     // {u, life, hue}
    this.lastBeat = 0;
    this.beatPh = 0;
    this.beats = 0;
    this.hue = Math.random();
    this.blink = 0;
    this.flash = 0;
    this.prevQ = null;
    this.motion = 0;    // smoothed joint speed (rad/s)
    this.lastMove = '';
  }

  setCount(n) { this.n = Math.max(1, Math.min(60, n | 0)); }

  /** t: seconds, dt: frame step, q: current joint angles. Returns [[r,g,b],...] (0-255). */
  render(t, dt, q) {
    const n = this.n, c = this.c, p = c._s || c.p, e = p.energy, b = p.bubbly;
    const mood = c.mood || 'idle', move = c.move || '';
    // beat clock (shared tempo with the dance)
    this.beatPh += (dt * (c.p.tempo || 100)) / 60;
    const onBeat = Math.floor(this.beatPh) !== this.beats;
    if (onBeat) this.beats = Math.floor(this.beatPh);
    const ph = frac(this.beatPh);
    // how much the body is moving drives sparkle and brightness
    if (this.prevQ && dt > 0) {
      let v = 0;
      for (const j in q) v = Math.max(v, Math.abs(q[j] - (this.prevQ[j] ?? q[j])) / dt);
      this.motion += (Math.min(4, v) - this.motion) * Math.min(1, dt * 6);
    }
    this.prevQ = { ...q };
    if (move !== this.lastMove) { this.lastMove = move; this.flash = 0.6 + 0.4 * b; this.hue = frac(this.hue + 0.17 + Math.random() * 0.2); }
    this.flash = Math.max(0, this.flash - dt * 2.5);

    const px = Array.from({ length: n }, () => [0, 0, 0]);
    const add = (i, rgb, k = 1) => { if (i < 0 || i >= n) return; const o = px[i]; o[0] += rgb[0] * k; o[1] += rgb[1] * k; o[2] += rgb[2] * k; };
    const blob = (u, width, rgb, k = 1) => { // soft spot at u (0..1) along the strip
      const centre = u * (n - 1);
      for (let i = 0; i < n; i++) { const d = (i - centre) / Math.max(0.6, width * n); add(i, rgb, k * Math.exp(-d * d)); }
    };
    const all = (rgb, k = 1) => { for (let i = 0; i < n; i++) add(i, rgb, k); };
    const sat = 0.75 - 0.35 * b; // bubblier = more pastel
    const level = 0.35 + 0.65 * e;
    const by = (q.base_yaw_joint ?? 0) - (c.heading ?? 0), hr = q.head_roll_joint ?? 0;
    const gaze = clamp01(0.5 + by * 0.55 - hr * 0.45);
    const pastel = (k) => BUBBLY[((k % BUBBLY.length) + BUBBLY.length) % BUBBLY.length];

    if (mood === 'dance') {
      const hue = this.hue + this.beats * 0.13;
      switch (move) {
        case 'bob': { const k = Math.pow(1 - ph, 2.2); all(hsv(hue, sat, 1), 0.15 + 0.85 * k); break; }
        case 'sway': { blob(gaze, 0.22, hsv(hue, sat, 1), 1); blob(1 - gaze, 0.12, hsv(hue + 0.5, sat, 1), 0.45); break; }
        case 'nod': { const r = ph * 0.6; blob(0.5 - r, 0.07, hsv(hue, sat, 1), 1 - ph); blob(0.5 + r, 0.07, hsv(hue, sat, 1), 1 - ph); all(hsv(hue + 0.5, sat, 1), 0.08); break; }
        case 'wiggle': { const odd = Math.floor(this.beatPh * 4) % 2; for (let i = 0; i < n; i++) add(i, hsv(hue + (i % 2) * 0.33, sat, 1), (i % 2) === odd ? 1 : 0.06); break; }
        case 'twist': { const a = frac(t * (0.4 + e)); blob(a, 0.1, hsv(hue, sat, 1)); blob(1 - a, 0.1, hsv(hue + 0.45, sat, 1)); break; }
        case 'peekaboo': { const up = clamp01(-((q.head_pitch_joint ?? 0) - (c.anchorPitch ?? -0.36)) * 3); all(hsv(hue, sat * 0.5, 1), 0.04 + up * 0.5); if (up > 0.5 && Math.random() < dt * 30) this.pop(Math.random(), pastel(this.beats + (Math.random() * 6) | 0)); break; }
        case 'spin': { const rate = (q.base_yaw_joint ?? 0) * 0.8; for (let i = 0; i < n; i++) add(i, hsv(hue + i / n + rate, sat, 1), 0.85); break; }
        case 'bounce': default: { all(hsv(hue, sat, 1), 0.12); if (onBeat) for (let k = 0; k < 2 + 3 * b; k++) this.spawn(Math.random() * 0.25, pastel(this.beats + k), 0.3 + e * 0.7); }
      }
      if (onBeat && b > 0.4) this.pop(Math.random(), pastel(this.beats));
    } else if (mood === 'happy') {
      // warm glow with pastel confetti; laughs flicker
      all(hsv(0.06, 0.55 * sat + 0.1, 1), 0.35 + 0.25 * Math.sin(t * 9));
      const rate = (move.includes('laugh') || move === 'giggle' ? 40 : 14) * (0.4 + b);
      if (Math.random() < dt * rate) this.pop(Math.random(), pastel((Math.random() * 6) | 0));
    } else if (mood === 'curious') {
      // one soft "eye" that follows where the head looks, with blinks
      if (Math.random() < dt * 0.35) this.blink = 1;
      this.blink = Math.max(0, this.blink - dt * 7);
      const open = 1 - Math.sin(Math.PI * this.blink);
      all(hsv(0.5, 0.6, 1), 0.06);
      blob(gaze, 0.08, hsv(0.48 + 0.05 * Math.sin(t), 0.45 * sat + 0.2, 1), open);
    } else if (mood === 'wander') {
      // comet trailing behind the turn
      const dir = Math.sign(by) || 1, head = gaze;
      for (let i = 0; i < n; i++) {
        const u = i / Math.max(1, n - 1), d = (head - u) * dir;
        if (d >= 0) add(i, hsv(this.hue + d * 0.4, sat, 1), Math.exp(-d * 6));
      }
    } else if (mood === 'sleepy') {
      const k = 0.5 - 0.5 * Math.cos(t * 0.9);
      all(hsv(0.7, 0.6, 1), 0.03 + 0.12 * k);
    } else if (mood === 'shy') {
      all(hsv(0.95, 0.45, 1), 0.08 + 0.12 * Math.max(0, Math.sin(t * 2)));
      blob(gaze, 0.06, hsv(0.97, 0.5, 1), 0.5);
    } else {
      // idle: a slow pastel gradient that breathes
      const k = 0.55 + 0.45 * Math.sin(t * (0.8 + e));
      for (let i = 0; i < n; i++) add(i, hsv(this.hue + 0.25 * (i / n) + t * 0.02, sat * 0.8, 1), 0.18 + 0.3 * k);
    }

    // bubbles: spawn with bubbliness, drift up the strip, pop at the end
    if (Math.random() < dt * b * b * (1.5 + 3 * e + this.motion)) this.spawn(Math.random() * 0.3, pastel((Math.random() * 6) | 0), 0.15 + e * 0.35);
    for (const bu of this.bubbles) {
      bu.u += bu.v * dt; bu.life -= dt;
      blob(bu.u, bu.size, hsv(bu.hue, 0.35, 1), 0.9 * Math.min(1, bu.life * 3));
      if (bu.u > 1 || bu.life <= 0) { bu.dead = true; if (bu.u <= 1.02) this.pop(bu.u, bu.hue); }
    }
    this.bubbles = this.bubbles.filter((x) => !x.dead);
    for (const po of this.pops) { po.life -= dt * 3; blob(po.u, 0.04 + (1 - po.life) * 0.05, hsv(po.hue, 0.2, 1), po.life * 1.3); }
    this.pops = this.pops.filter((x) => x.life > 0);
    // a quick white sparkle when a new move starts, plus motion-driven twinkle
    if (this.flash > 0) all([1, 1, 1], this.flash * 0.35);
    const tw = this.motion * 0.25 * (0.3 + b);
    for (let i = 0; i < n; i++) if (Math.random() < dt * tw * 8) add(i, [1, 1, 1], 0.6);

    return px.map((o) => o.map((v) => Math.round(255 * clamp01(v * level))));
  }

  spawn(u, hue, v) { if (this.bubbles.length < 10) this.bubbles.push({ u, v, hue, life: 1.2 / Math.max(0.1, v), size: 0.03 + Math.random() * 0.03 }); }
  pop(u, hue) { if (this.pops.length < 12) { this.pops.push({ u, hue, life: 1 }); this.onPop?.(u); } }
}

export function toHex(px) { return px.map(([r, g, b]) => ((1 << 24) | (r << 16) | (g << 8) | b).toString(16).slice(1)).join(''); }
