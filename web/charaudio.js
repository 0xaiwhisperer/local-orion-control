// Character voice + music, synthesized live with Web Audio (no audio files).
// - chirps when the character starts something new (happy trill, curious "hm?", sleepy yawn...)
// - bubble pops that match the LED pops
// - a little generated groove at the character's tempo while it dances
// Bubbliness raises the pitch and the chattiness; energy makes the groove busier.

const PENTA = [0, 2, 4, 7, 9]; // major pentatonic: always sounds happy
const midi = (m) => 440 * Math.pow(2, (m - 69) / 12);

export class CharacterAudio {
  constructor(character) {
    this.c = character;
    this.ctx = null;
    this.vol = 0.6;
    this.muted = false;
    this.music = true;
    this.lastMove = '';
    this.nextBeat = 0;
    this.step = 0;
    this.root = 60 + Math.floor(Math.random() * 5);
  }

  /** Must be called from a click (browsers only allow audio after a user gesture). */
  start() {
    if (!this.ctx) {
      this.ctx = new (window.AudioContext || window.webkitAudioContext)();
      this.master = this.ctx.createGain();
      this.comp = this.ctx.createDynamicsCompressor();
      this.master.connect(this.comp).connect(this.ctx.destination);
      // a short room echo makes the chirps feel less dry
      this.echo = this.ctx.createDelay(0.5); this.echo.delayTime.value = 0.16;
      const fb = this.ctx.createGain(); fb.gain.value = 0.25;
      const wet = this.ctx.createGain(); wet.gain.value = 0.22;
      this.echo.connect(fb).connect(this.echo); this.echo.connect(wet).connect(this.master);
    }
    this.ctx.resume();
    this.setVolume(this.vol);
    this.nextBeat = this.ctx.currentTime + 0.1;
  }
  stop() { if (this.ctx) this.master.gain.setTargetAtTime(0, this.ctx.currentTime, 0.05); }
  setVolume(v) { this.vol = v; if (this.ctx) this.master.gain.setTargetAtTime(this.muted ? 0 : v * 0.5, this.ctx.currentTime, 0.05); }
  setMuted(m) { this.muted = m; this.setVolume(this.vol); }

  // ---------------------------------------------------------------- building blocks
  tone(freq, t, dur, { type = 'sine', gain = 0.3, glideTo = null, attack = 0.005, echo = true, vibrato = 0 } = {}) {
    const a = this.ctx, o = a.createOscillator(), g = a.createGain();
    o.type = type;
    o.frequency.setValueAtTime(freq, t);
    if (glideTo) o.frequency.exponentialRampToValueAtTime(glideTo, t + dur);
    if (vibrato) {
      const l = a.createOscillator(), lg = a.createGain();
      l.frequency.value = 14; lg.gain.value = freq * vibrato;
      l.connect(lg).connect(o.frequency); l.start(t); l.stop(t + dur + 0.05);
    }
    g.gain.setValueAtTime(0, t);
    g.gain.linearRampToValueAtTime(gain, t + attack);
    g.gain.exponentialRampToValueAtTime(0.0008, t + dur);
    o.connect(g).connect(this.master);
    if (echo) g.connect(this.echo);
    o.start(t); o.stop(t + dur + 0.05);
  }
  noise(t, dur, { gain = 0.2, freq = 8000, q = 1, type = 'highpass' } = {}) {
    const a = this.ctx;
    if (!this.noiseBuf) {
      this.noiseBuf = a.createBuffer(1, a.sampleRate, a.sampleRate);
      const d = this.noiseBuf.getChannelData(0);
      for (let i = 0; i < d.length; i++) d[i] = Math.random() * 2 - 1;
    }
    const s = a.createBufferSource(), f = a.createBiquadFilter(), g = a.createGain();
    s.buffer = this.noiseBuf; f.type = type; f.frequency.value = freq; f.Q.value = q;
    g.gain.setValueAtTime(gain, t); g.gain.exponentialRampToValueAtTime(0.0008, t + dur);
    s.connect(f).connect(g).connect(this.master);
    s.start(t, Math.random() * 0.5); s.stop(t + dur + 0.02);
  }

  // ---------------------------------------------------------------- voice
  get pitch() { return 1 + 0.5 * (this.c._s || this.c.p).bubbly; } // bubblier = squeakier

  chirp(kind, move) {
    if (!this.ctx || this.muted) return;
    const t = this.ctx.currentTime + 0.02, P = this.pitch, b = (this.c._s || this.c.p).bubbly;
    const n = (st) => midi(this.root + 12 + st) * P / 1.25;
    switch (kind) {
      case 'happy': {
        const laugh = move.includes('laugh');
        const notes = laugh ? [7, 4, 7, 4, 9, 7] : [0, 4, 7, 12];
        notes.forEach((s, i) => this.tone(n(s), t + i * (laugh ? 0.085 : 0.07), 0.12, { type: 'triangle', gain: 0.22, vibrato: 0.02 }));
        break;
      }
      case 'curious': // "hm?": a rising question
        this.tone(n(0), t, 0.32, { type: 'sine', gain: 0.25, glideTo: n(7), vibrato: 0.01 });
        this.tone(n(9), t + 0.3, 0.14, { type: 'sine', gain: 0.16 });
        break;
      case 'shy':
        this.tone(n(7), t, 0.25, { type: 'sine', gain: 0.16, glideTo: n(0) });
        break;
      case 'sleepy': // a yawn: long slide down
        this.tone(n(5), t, 1.2, { type: 'sine', gain: 0.18, glideTo: n(-12), attack: 0.2, vibrato: 0.006 });
        break;
      case 'wander': // whoosh plus a tiny "doo-dee"
        this.noise(t, 0.4, { gain: 0.07, freq: 1200, type: 'bandpass', q: 0.7 });
        this.tone(n(0), t + 0.15, 0.1, { type: 'triangle', gain: 0.15 });
        this.tone(n(4), t + 0.26, 0.12, { type: 'triangle', gain: 0.15 });
        break;
      case 'dance': // "let's go!" stab
        [0, 7, 12].forEach((s, i) => this.tone(n(s), t + i * 0.05, 0.16, { type: 'square', gain: 0.07 }));
        this.tone(n(12) * 2, t + 0.15, 0.25, { type: 'triangle', gain: 0.12, glideTo: n(12) * 2.6 });
        break;
      case 'idle':
        if (Math.random() < 0.3 + b * 0.5) this.tone(n(PENTA[(Math.random() * 5) | 0]), t, 0.15, { type: 'sine', gain: 0.12 });
        break;
    }
  }

  pop(u = 0.5) {
    if (!this.ctx || this.muted || this.ctx.state !== 'running') return;
    const now = performance.now();
    if (now - (this._lastPop || 0) < 70) return; // at most ~14 pops a second
    this._lastPop = now;
    const t = this.ctx.currentTime + 0.005, f = (700 + 900 * u) * this.pitch;
    this.tone(f, t, 0.07, { type: 'sine', gain: 0.18, glideTo: f * 2.2, echo: false });
    this.noise(t, 0.02, { gain: 0.04, freq: 5000 });
  }

  // ---------------------------------------------------------------- per-frame
  tick() {
    if (!this.ctx || this.ctx.state !== 'running') return;
    const c = this.c;
    if (c.move !== this.lastMove) { this.lastMove = c.move; this.chirp(c.mood, c.move || ''); }
    if (!this.music || c.mood !== 'dance') { this.nextBeat = Math.max(this.nextBeat, this.ctx.currentTime + 0.05); return; }
    // schedule the groove 150 ms ahead in 8th notes
    const eighth = 30 / (c.p.tempo || 110), e = (c._s || c.p).energy;
    while (this.nextBeat < this.ctx.currentTime + 0.15) {
      const t = this.nextBeat, s = this.step % 16;
      if (s % 4 === 0) this.kick(t);
      if (s % 8 === 4) this.snare(t);
      if (s % 2 === 1 || e > 0.7) this.noise(t, 0.04, { gain: s % 2 ? 0.05 : 0.025, freq: 9000 });
      const bass = [0, 0, 7, 0, 5, 5, 7, 9][(s >> 1) % 8];
      if (s % 2 === 0) this.tone(midi(this.root - 24 + bass), t, eighth * 0.9, { type: 'triangle', gain: 0.22, echo: false });
      if (Math.random() < 0.25 + e * 0.45) {
        const st = PENTA[(Math.random() * 5) | 0] + 12 * ((Math.random() * 2) | 0);
        this.tone(midi(this.root + st) * this.pitch / 1.2, t, eighth * 0.8, { type: 'square', gain: 0.045 });
      }
      this.nextBeat += eighth;
      this.step++;
    }
  }
  kick(t) {
    const a = this.ctx, o = a.createOscillator(), g = a.createGain();
    o.frequency.setValueAtTime(140, t); o.frequency.exponentialRampToValueAtTime(42, t + 0.12);
    g.gain.setValueAtTime(0.55, t); g.gain.exponentialRampToValueAtTime(0.001, t + 0.25);
    o.connect(g).connect(this.master); o.start(t); o.stop(t + 0.3);
  }
  snare(t) {
    this.noise(t, 0.14, { gain: 0.16, freq: 1800, type: 'bandpass', q: 0.8 });
    this.tone(220, t, 0.08, { type: 'triangle', gain: 0.08, echo: false });
  }
}
