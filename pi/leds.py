"""WS2812B (NeoPixel) strip driver for Orion's bridge, pure Python, no extra packages.

A Pi Zero 2 W can only produce WS2812 timing from a hardware peripheral, so the data wire
goes on GPIO10 (SPI0 MOSI, header pin 19) and we write an encoded bit stream to /dev/spidev0.0:
at 2.4 MHz every WS2812 bit becomes 3 SPI bits (0 -> 100, 1 -> 110), so 1 SPI bit = 0.42 us.

Needs `dtparam=spi=on` and `core_freq_min=500` (keeps the SPI clock steady) in
/boot/firmware/config.txt. Without the device the strip runs "virtually": settings,
effects and the dashboard preview all work, nothing is sent.
"""

import colorsys
import fcntl
import json
import math
import os
import random
import struct
import threading
import time
from pathlib import Path

SPI_DEV = "/dev/spidev0.0"
SPI_HZ = 2_400_000
SPI_IOC_WR_MODE = 0x40016B01
SPI_IOC_WR_MAX_SPEED_HZ = 0x40046B04
RESET_BYTES = 100            # ~330 us low: long enough for every WS2812B revision to latch
MAX_COUNT = 300
REAL_FX = ["ambulance", "beacon", "railroad", "traffic", "runway", "candle", "lightning", "sunrise", "aurora",
           "underwater", "tv", "neon", "paparazzi", "welding", "heartbeat"]
EFFECTS = ["solid", "breathe", "rainbow", "rainbow_cycle", "chase", "comet", "sparkle", "fire", "police"] + REAL_FX


def _bulb(on, st, key, dt, tau=0.06):
    """Incandescent lamp: glows up and fades rather than snapping."""
    k = st.get(key, 0.0)
    k += ((1.0 if on else 0.0) - k) * (1 - math.exp(-dt / tau)) if dt > 0 else 0
    st[key] = k
    return k

# 3 SPI bits per WS bit; precompute the 3-byte pattern for every byte value
_ENC = []
for v in range(256):
    bits = 0
    for i in range(7, -1, -1):
        bits = (bits << 3) | (0b110 if v >> i & 1 else 0b100)
    _ENC.append(bits.to_bytes(3, "big"))

# perceptual brightness: LEDs look far too bright at low values without this
_GAMMA = [int(round(255 * (i / 255) ** 2.2)) for i in range(256)]


def _hex(c):
    c = str(c).lstrip("#")
    if len(c) != 6:
        raise ValueError("colour must be like ff8800")
    return [int(c[i:i + 2], 16) for i in (0, 2, 4)]


class LedStrip:
    def __init__(self, state_file, sim=False, log=print):
        self.state_file = Path(state_file)
        self.log = log
        self.lock = threading.Lock()
        self.fd = None
        self.status = "not started"
        self.sim = sim
        self.s = {"on": True, "color": "ff8a2a", "color2": "2a6bff", "brightness": 35, "effect": "solid",
                  "speed": 50, "count": 30, "order": "GRB"}
        try:
            self.s.update(json.loads(self.state_file.read_text()))
        except FileNotFoundError:
            pass
        except Exception as e:
            log("leds: settings file unreadable, using defaults:", e)
        self.pixels = [[0, 0, 0]] * self.s["count"]
        self._heat = []
        self._sparks = {}
        self._fx = {}
        self.fps = 0.0
        self.live_px = None      # frames streamed by the dashboard (character mode), RGB lists
        self.live_until = 0.0    # live frames win until this time, then the saved effect resumes
        self.frames_sent = 0
        self.errors = 0

    # ------------------------------------------------------------- device
    def open(self):
        if self.sim:
            self.status = "simulated (no strip)"
            return
        if not os.path.exists(SPI_DEV):
            self.status = ("SPI is off: enable it (dtparam=spi=on, core_freq_min=500) and reboot, "
                           "with the strip's data wire on GPIO10 / pin 19")
            return
        try:
            self.fd = os.open(SPI_DEV, os.O_WRONLY)
            fcntl.ioctl(self.fd, SPI_IOC_WR_MODE, struct.pack("B", 0))
            fcntl.ioctl(self.fd, SPI_IOC_WR_MAX_SPEED_HZ, struct.pack("I", SPI_HZ))
            self.status = f"driving {SPI_DEV} (GPIO10 / pin 19)"
        except OSError as e:
            self.fd = None
            self.status = f"cannot open {SPI_DEV}: {e}"
        self.log("leds:", self.status)

    @property
    def available(self):
        return self.fd is not None

    def _send(self, pixels):
        if self.fd is None:
            return
        order = self.s.get("order", "GRB")
        idx = {"R": 0, "G": 1, "B": 2}
        out = bytearray(b"\x00")  # MOSI may glitch on the first bit: start low
        for p in pixels:
            for ch in order:
                out += _ENC[p[idx[ch]]]
        out += bytes(RESET_BYTES)
        try:
            os.write(self.fd, out)
            self.frames_sent += 1
        except OSError as e:
            self.errors += 1
            if self.errors < 5:
                self.log("leds: write failed:", e)

    # ------------------------------------------------------------- settings
    def update(self, **kw):
        with self.lock:
            s = dict(self.s)
            if "on" in kw:
                s["on"] = str(kw["on"]).lower() in ("1", "true", "on", "yes")
            for k in ("color", "color2"):
                if k in kw:
                    s[k] = "".join(f"{v:02x}" for v in _hex(kw[k]))
            if "brightness" in kw:
                s["brightness"] = max(0, min(100, int(float(kw["brightness"]))))
            if "speed" in kw:
                s["speed"] = max(1, min(100, int(float(kw["speed"]))))
            if "count" in kw:
                s["count"] = max(1, min(MAX_COUNT, int(kw["count"])))
            if "effect" in kw:
                if kw["effect"] not in EFFECTS:
                    raise ValueError(f"unknown effect {kw['effect']}")
                s["effect"] = kw["effect"]
            if "order" in kw:
                if sorted(kw["order"].upper()) != ["B", "G", "R"]:
                    raise ValueError("order must be a mix of R, G, B like GRB")
                s["order"] = kw["order"].upper()
            if s["count"] != self.s["count"] and self.fd is not None:
                self._send([[0, 0, 0]] * max(s["count"], self.s["count"]))  # clear pixels that drop off the end
            self.s = s
        try:
            tmp = self.state_file.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.s, indent=2))
            tmp.replace(self.state_file)
        except OSError as e:
            self.log("leds: could not save settings:", e)

    def snapshot(self):
        with self.lock:
            return {**self.s, "available": self.available, "status": self.status, "effects": EFFECTS,
                    "pixels": "".join(f"{r:02x}{g:02x}{b:02x}" for r, g, b in self.pixels),
                    "fps": round(self.fps, 1), "live": time.monotonic() < self.live_until}

    def set_live(self, hexstr, hold_s=0.6):
        """Show a frame streamed by the dashboard ("rrggbb" per pixel). Resampled to the strip length.
        Not saved: if frames stop arriving, the strip falls back to its saved effect."""
        hexstr = str(hexstr)[: 6 * MAX_COUNT * 2]
        src = [_hex(hexstr[i:i + 6]) for i in range(0, len(hexstr) - 5, 6)]
        if not src:
            return
        with self.lock:
            n = self.s["count"]
            self.live_px = [src[min(len(src) - 1, (i * len(src)) // n)] for i in range(n)]
            self.live_until = time.monotonic() + max(0.1, min(3.0, float(hold_s)))

    def off_now(self):
        """Blank the strip immediately (on shutdown)."""
        self._send([[0, 0, 0]] * self.s["count"])

    # ------------------------------------------------------------- effects
    def frame(self, t):
        s, n = self.s, self.s["count"]
        if not s["on"]:
            return [[0, 0, 0]] * n
        c1, c2 = _hex(s["color"]), _hex(s["color2"])
        sp = s["speed"] / 50.0          # 1.0 = default pace
        e = s["effect"]
        if e == "solid":
            px = [c1] * n
        elif e == "breathe":
            k = 0.12 + 0.88 * (0.5 - 0.5 * math.cos(t * sp * 1.6))
            px = [[v * k for v in c1]] * n
        elif e == "rainbow":
            h = (t * sp * 0.08) % 1
            px = [[v * 255 for v in colorsys.hsv_to_rgb(h, 1, 1)]] * n
        elif e == "rainbow_cycle":
            px = [[v * 255 for v in colorsys.hsv_to_rgb((i / n + t * sp * 0.15) % 1, 1, 1)] for i in range(n)]
        elif e == "chase":
            pos = t * sp * 8
            px = [c1 if int(i - pos) % 6 < 2 else c2 for i in range(n)]
        elif e == "comet":
            head = (t * sp * 12) % (n + 8)
            px = []
            for i in range(n):
                d = head - i
                k = 0 if d < 0 else math.exp(-d / 2.5)
                px.append([a * k + b * 0.04 for a, b in zip(c1, c2)])
        elif e == "sparkle":
            base = [v * 0.15 for v in c1]
            if random.random() < 0.35 * sp:
                self._sparks[random.randrange(n)] = 1.0
            px = []
            for i in range(n):
                k = self._sparks.get(i, 0)
                px.append([b + (255 - b) * k for b in base])
            self._sparks = {i: k * 0.82 for i, k in self._sparks.items() if k > 0.03}
        elif e == "fire":
            if len(self._heat) != n:
                self._heat = [0.0] * n
            h = self._heat
            for i in range(n):
                h[i] = max(0.0, h[i] - random.uniform(0, 0.09 * sp))
            for i in range(n - 1, 1, -1):
                h[i] = (h[i - 1] + 2 * h[i - 2]) / 3
            if random.random() < 0.6:
                j = random.randrange(min(4, n))
                h[j] = min(1.0, h[j] + random.uniform(0.4, 0.8))
            px = [[255 * min(1, x * 3), 255 * max(0, min(1, x * 3 - 1)), 255 * max(0, x * 3 - 2)] for x in h]
        elif e == "police":
            phase = int(t * sp * 6) % 4
            half = n // 2
            on_left = phase in (0, 1)
            blink = phase % 2 == 0
            px = [([255, 0, 0] if i < half else [0, 0, 255]) if (i < half) == on_left and blink else [0, 0, 0]
                  for i in range(n)]
        # ---------------- real-world lights
        elif e in REAL_FX:
            px = self._real(e, t, n, sp, c1)
        else:
            px = [c1] * n
        k = s["brightness"] / 100.0
        return [[_GAMMA[max(0, min(255, int(v * k)))] for v in p] for p in px]

    # ------------------------------------------------------------- real-world lights
    def _real(self, e, t, n, sp, c1):
        st = self._fx.setdefault(e, {})
        dt = max(0.0, min(0.1, t - st.get("t", t)))
        st["t"] = t
        tt = t * sp
        black = [0, 0, 0]
        half = n // 2

        if e == "ambulance":
            # red / white, fast triple flash per side, then swap
            ph = (tt * 2.2) % 2
            side = int(ph)
            u = ph - side
            flash = u < 0.6 and int(u / 0.1) % 2 == 0
            col = [255, 0, 0] if side == 0 else [255, 255, 255]
            return [col if flash and ((i < half) == (side == 0)) else black for i in range(n)]

        if e == "beacon":
            # rotating amber beacon: bright beam sweeps round, soft trail behind it
            pos = (tt * 1.4 * n) % n
            px = []
            for i in range(n):
                d = (pos - i) % n
                k = max(math.exp(-d / (n * 0.07)), math.exp(-(n - d) / (n * 0.025)))
                px.append([255 * k, 120 * k, 0])
            return px

        if e == "railroad":
            # two red lamps alternating, ~1 s period, with incandescent fade
            ph = (tt * 1.0) % 1
            k_l = _bulb(ph < 0.5, st, "l", dt)
            k_r = _bulb(ph >= 0.5, st, "r", dt)
            return [[255 * (k_l if i < half else k_r), 0, 0] for i in range(n)]

        if e == "traffic":
            # green 6 s, amber 2 s, red 6 s
            c = (tt * 1.0) % 14
            col = [0, 255, 60] if c < 6 else [255, 140, 0] if c < 8 else [255, 0, 0]
            third = n // 3
            idx = 2 if c < 6 else 1 if c < 8 else 0          # red at the start of the strip
            return [col if i // max(1, third) == idx or (idx == 2 and i >= 2 * third) else [8, 8, 8] for i in range(n)]

        if e == "runway":
            # sequenced flashers: a white pulse runs along the strip twice a second
            u = (tt * 2) % 1
            head = u * (n + 6)
            dim = [6, 6, 10]
            return [[255, 255, 255] if 0 <= head - i < 2 else dim for i in range(n)]

        if e == "candle":
            # warm flame: layered flicker, occasional draft gutter
            if random.random() < 0.004 * sp:
                st["gust"] = 1.0
            g = st.get("gust", 0.0)
            st["gust"] = g * 0.93
            base = 0.72 + 0.12 * math.sin(tt * 7.3) * math.sin(tt * 2.1) + random.uniform(-0.08, 0.08)
            k = max(0.15, base - 0.5 * g * (0.5 + 0.5 * math.sin(tt * 40)))
            px = []
            for i in range(n):
                w = k * (0.85 + 0.15 * math.sin(i * 0.7 + tt * 5))
                px.append([255 * w, 120 * w * w + 20 * w, 18 * w * w])
            return px

        if e == "lightning":
            # dark stormy blue, sudden double/triple strikes, sometimes distant
            if st.get("next", 0) <= t:
                st["strikes"] = [(t + d, random.uniform(0.5, 1.0)) for d in (0, 0.09, 0.22)[: random.randint(1, 3)]]
                st["far"] = random.random() < 0.4
                a = random.randrange(n)
                st["seg"] = (a, a + random.randint(n // 4, n)) if st["far"] else (0, n)
                st["next"] = t + random.uniform(1.5, 7) / sp
            k = 0.0
            for s0, amp in st.get("strikes", []):
                if t >= s0:
                    k = max(k, amp * math.exp(-(t - s0) / 0.05))
            if st.get("far"):
                k *= 0.35
            a, b = st.get("seg", (0, n))
            base = [3, 4, 14]
            return [[base[0] + 240 * k, base[1] + 240 * k, base[2] + 255 * k] if a <= i < b or a <= i + n < b else base
                    for i in range(n)]

        if e == "sunrise":
            # 60 s dawn -> day -> dusk loop
            u = (tt / 60.0) % 1
            v = math.sin(math.pi * u)                         # 0 night .. 1 noon
            stops = [(0, (10, 0, 20)), (0.25, (120, 10, 0)), (0.5, (255, 90, 10)), (0.75, (255, 180, 90)), (1, (255, 240, 220))]
            for (a, ca), (b, cb) in zip(stops, stops[1:]):
                if v <= b:
                    w = (v - a) / (b - a)
                    col = [x + (y - x) * w for x, y in zip(ca, cb)]
                    break
            # the low end of the strip lights first, like the horizon
            return [[x * min(1, v * 1.6 + (1 - i / n) * 0.4) for x in col] for i in range(n)]

        if e == "aurora":
            px = []
            for i in range(n):
                x = i / n
                w1 = 0.5 + 0.5 * math.sin(x * 9 + tt * 0.7 + math.sin(tt * 0.31) * 3)
                w2 = 0.5 + 0.5 * math.sin(x * 5 - tt * 0.43 + 1.7)
                curtain = w1 ** 2
                px.append([90 * w2 * curtain, 255 * curtain * (1 - 0.4 * w2), 120 * w2 * curtain + 40 * curtain])
            return px

        if e == "underwater":
            px = []
            for i in range(n):
                x = i * 0.45
                c = (math.sin(x + tt * 1.9) + math.sin(x * 1.7 - tt * 1.3) + math.sin(x * 0.6 + tt * 2.7)) / 3
                k = max(0, c) ** 3
                px.append([20 + 200 * k, 90 + 165 * k, 140 + 115 * k])
            return px

        if e == "tv":
            # someone watching TV in the dark: scene cuts, flicker, mostly cool tones
            if st.get("cut", 0) <= t:
                st["cut"] = t + random.uniform(0.3, 3.0) / sp
                st["col"] = random.choice([[90, 130, 255], [200, 210, 255], [120, 160, 255], [255, 200, 160], [60, 80, 200]])
                st["lvl"] = random.uniform(0.25, 1.0)
            lvl = st["lvl"] * (0.85 + 0.15 * random.random())
            return [[v * lvl for v in st["col"]]] * n

        if e == "neon":
            # buzzing tube in the chosen colour, stutters and drops out
            if st.get("glitch_until", 0) < t and random.random() < 0.006 * sp:
                st["glitch_until"] = t + random.uniform(0.15, 0.9)
            if st.get("glitch_until", 0) > t:
                k = random.choice([0.0, 0.05, 0.6, 1.0, 0.0])
            else:
                k = 0.92 + 0.08 * math.sin(t * 2 * math.pi * 50)  # mains hum shimmer
            return [[v * k for v in c1]] * n

        if e == "paparazzi":
            fl = st.setdefault("f", {})
            if random.random() < 0.18 * sp:
                c = random.randrange(n)
                for j in range(max(0, c - 2), min(n, c + 3)):
                    fl[j] = 1.0
            px = [[255 * fl.get(i, 0), 255 * fl.get(i, 0), 255 * fl.get(i, 0)] for i in range(n)]
            st["f"] = {i: k * 0.55 for i, k in fl.items() if k > 0.02}
            return px

        if e == "welding":
            # arc bursts of crackling blue-white, orange sparks that cool, pauses between
            if st.get("until", 0) < t and st.get("rest", 0) < t:
                st["until"] = t + random.uniform(0.8, 3.0)
                st["rest"] = st["until"] + random.uniform(0.5, 2.0)
            arc = st.get("until", 0) > t
            sp_ = st.setdefault("s", {})
            c = n // 2
            if arc and random.random() < 0.7:
                j = max(0, min(n - 1, c + int(random.gauss(0, n / 6))))
                sp_[j] = 1.0
            px = []
            for i in range(n):
                d = abs(i - c)
                a = (random.uniform(0.6, 1.0) * math.exp(-d / 3)) if arc else 0
                s = sp_.get(i, 0)
                px.append([min(255, 200 * a + 255 * s), min(255, 220 * a + 110 * s * s), min(255, 255 * a)])
            st["s"] = {i: k * 0.86 for i, k in sp_.items() if k > 0.03}
            return px

        if e == "heartbeat":
            # lub-dub at ~62 bpm
            u = (tt * 62 / 60) % 1
            k = 0.05 + 0.95 * max(math.exp(-((u - 0.05) / 0.035) ** 2), 0.7 * math.exp(-((u - 0.22) / 0.04) ** 2))
            return [[255 * k, 10 * k, 25 * k]] * n

        return [c1] * n

    # ------------------------------------------------------------- loop
    def run_forever(self, stop):
        """Render at ~40 fps in its own thread (never touches the servo bus)."""
        last_sent, t_sent, t_fps, n_fps = None, 0.0, time.monotonic(), 0
        while not stop.is_set():
            t0 = time.monotonic()
            with self.lock:
                if self.live_px is not None and t0 < self.live_until and self.s["on"]:
                    k = self.s["brightness"] / 100.0  # the LED page brightness stays the master limit
                    px = [[_GAMMA[max(0, min(255, int(v * k)))] for v in p] for p in self.live_px]
                else:
                    px = self.frame(t0)
                self.pixels = px
            # static scenes: still resend once a second, in case the strip was replugged
            if px != last_sent or t0 - t_sent > 1.0:
                self._send(px)
                last_sent, t_sent = px, t0
            n_fps += 1
            if t0 - t_fps >= 1.0:
                self.fps, t_fps, n_fps = n_fps / (t0 - t_fps), t0, 0
            stop.wait(max(0.0, 0.025 - (time.monotonic() - t0)))
