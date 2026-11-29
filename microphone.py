# =====================================================================
#  microphone.py  -  MAX9814 mic read through the MCP3008 ADC (spidev).
#
#  It reacts to only TWO things:
#    CLAP   - a sudden, short, sharp sound (like hands clapping)
#    ALARM  - a steady high beeping tone (like a smoke alarm, 1.5-4.5 kHz)
#  Everything else is ignored: talking, music, motor noise, knocks, bumps.
#
#  How it tells them apart:
#   * It keeps learning the background noise, so the motors do not trigger it.
#   * CLAP = jumps up very fast, is loud, is "sharp" (not a low thump) and is
#            finished within 0.15 s. Speech and music last longer.
#   * ALARM = one pure pitch between ALARM_FREQ_MIN and ALARM_FREQ_MAX that
#            keeps going for ALARM_MIN_SECONDS (a spectrum check, not volume).
#
#  Run this file on its own to TEST it. It prints every sound and says WHY
#  it was accepted or ignored, so you can tune the numbers in config.py.
# =====================================================================
import collections
import threading
import time

import numpy as np

import config

FRAME_S = 0.005        # one analysis frame = 5 ms
WINDOW = 512           # samples for the alarm (spectrum) check
WARMUP_S = 1.0         # learn the background noise at start (stay quiet)


class SoundDetector:
    """The decision logic. No hardware in here, so it can be tested alone."""

    def __init__(self, on_event=None, verbose=False, motion=None):
        self.on_event = on_event          # on_event(level, "clap" or "alarm")
        self.motion = motion              # function -> (left, right) motor speeds
        self.moving = False
        self._last_motion = (0, 0)
        self._mute_until = 0.0
        self.verbose = verbose
        self.level = 0                    # loudest recent frame (0-1023)
        self.floor = None                 # background noise level
        self.fs = 0.0                     # real sampling speed (samples/s)
        self.tone_hz = 0.0
        self.tone_ratio = 0.0
        self.msg = "calibrating background noise - stay quiet"
        self.last_kind = None

        self._warm = []
        self._t_start = None
        self._prev = collections.deque(maxlen=8)
        self._state = "idle"
        self._t_on = 0.0
        self._peak = 0
        self._peak_rough = 0.0
        self._quiet = 0
        self._ref_until = 0.0
        self._claps = []
        self._tonal = collections.deque()
        self._last_event = -99.0

    # ---------- helpers ----------
    def _say(self, text):
        self.msg = text
        if self.verbose:
            print("   " + text)

    def _fire(self, level, kind, t):
        if t - self._last_event < config.MIC_COOLDOWN:
            return
        self._last_event = t
        self.last_kind = kind
        self._say("*** %s accepted (level %d)" % (kind.upper(), level))
        if self.on_event:
            self.on_event(level, kind)

    # ---------- every 5 ms ----------
    def process_frame(self, frame, t):
        n = len(frame)
        if n < 4:
            return
        lo, hi = min(frame), max(frame)
        p2p = hi - lo
        rough = 0.0
        if p2p > 0 and n >= 8:
            rough = sum(abs(frame[i + 1] - frame[i]) for i in range(n - 1)) / float(n - 1) / p2p

        if self._t_start is None:
            self._t_start = t
        if self.floor is None:                       # still learning the background
            self._warm.append(p2p)
            if t - self._t_start >= WARMUP_S and len(self._warm) > 20:
                self.floor = max(2.0, float(np.median(self._warm)))
                self._say("background noise level = %.0f. Ready." % self.floor)
            self._prev.append(p2p)
            return

        # background noise follows slowly
        if p2p < self.floor * 2:
            self.floor += (p2p - self.floor) * 0.002
        else:
            self.floor += (p2p - self.floor) * 0.0002   # loud noise that stays = new normal
        self.floor = max(2.0, self.floor)

        recent = list(self._prev)[-5:] + [p2p]
        self.level = max(recent)

        # the car's own motor noise must not count as a clap or alarm
        if self.motion:
            mo = self.motion()
            if mo != self._last_motion:
                self._last_motion = mo
                self._mute_until = t + config.MIC_MUTE_AFTER
            self.moving = any(mo)
        if t < self._mute_until:
            self._state, self._quiet, self._claps = "sustained", 0, []
            self._prev.append(p2p)
            return
        thr = min(900.0, max(config.CLAP_THRESHOLD, self.floor * config.CLAP_FLOOR_RATIO))   # 900 = a clap can always reach it

        st = self._state
        if st == "idle":
            if p2p >= thr:
                before = list(self._prev)[:-1][-4:]          # skip the frame just before
                quiet = (sum(before) / len(before)) if before else 0.0
                if p2p >= config.CLAP_RISE_RATIO * max(quiet, self.floor):
                    self._state = "burst"
                    self._t_on, self._peak, self._peak_rough = t, p2p, rough
                else:
                    self._state, self._quiet = "sustained", 0
                    self._say("ignored: loud but not sudden (speech / music / motor)")
        elif st == "burst":
            if p2p > self._peak:
                self._peak, self._peak_rough = p2p, rough
            if p2p < 0.4 * self._peak:                      # the sound has died away
                dur = t - self._t_on
                if dur > config.CLAP_MAX_SECONDS:
                    self._say("ignored: too long (%.0f ms) - not a clap" % (dur * 1000))
                elif self._peak_rough < config.CLAP_MIN_ROUGH:
                    self._say("ignored: low thump / knock, not sharp enough (%.2f)" % self._peak_rough)
                else:
                    self._clap(t)
                self._state, self._ref_until = "refractory", t + 0.10
            elif t - self._t_on > config.CLAP_MAX_SECONDS:
                self._say("ignored: too long - not a clap (speech / music / motor)")
                self._state, self._quiet = "sustained", 0
        elif st == "refractory":
            if t >= self._ref_until and p2p < thr:
                self._state = "idle"
        elif st == "sustained":
            self._quiet = self._quiet + 1 if p2p < 0.5 * thr else 0
            if self._quiet >= 3:
                self._state = "idle"

        self._prev.append(p2p)

    def _clap(self, t):
        self._claps = [c for c in self._claps if t - c < config.CLAP_WINDOW] + [t]
        if len(self._claps) >= config.CLAP_COUNT:
            self._claps = []
            self._fire(self._peak, "clap", t)
        else:
            self._say("clap %d of %d - waiting for the next one"
                      % (len(self._claps), config.CLAP_COUNT))

    # ---------- every 512 samples ----------
    def process_window(self, samples, fs, t):
        self.fs = fs
        if not config.ALARM_ON or self.floor is None:
            return
        if t < self._mute_until or (self.moving and not config.MIC_ALARM_WHILE_DRIVING):
            self._tonal.clear()
            return
        x = np.asarray(samples, dtype=float)
        fmax = min(config.ALARM_FREQ_MAX, 0.45 * fs)          # stay under Nyquist
        if fmax <= config.ALARM_FREQ_MIN:
            return                                            # sampling too slow for the alarm
        level = float(x.max() - x.min())
        tonal = False
        if level >= max(config.ALARM_MIN_LEVEL, self.floor * 2.5):
            x = (x - x.mean()) * np.hanning(len(x))
            p = np.abs(np.fft.rfft(x)) ** 2
            f = np.fft.rfftfreq(len(x), 1.0 / fs)
            total = p[f >= 100].sum()
            band = np.where((f >= config.ALARM_FREQ_MIN) & (f <= fmax))[0]
            if total > 0 and len(band):
                k = band[int(np.argmax(p[band]))]
                ratio = p[max(0, k - 2):k + 3].sum() / total
                self.tone_hz, self.tone_ratio = float(f[k]), float(ratio)
                tonal = ratio >= config.ALARM_TONE_RATIO
        else:
            self.tone_ratio = 0.0
        dur = len(samples) / float(fs)
        while self._tonal and t - self._tonal[0][0] > 2.0:
            self._tonal.popleft()
        if tonal:
            self._tonal.append((t, dur))
            if sum(d for _, d in self._tonal) >= config.ALARM_MIN_SECONDS:
                self._tonal.clear()
                self._fire(int(level), "alarm", t)


class Microphone(threading.Thread):
    def __init__(self, on_clap=None, verbose=False, motion=None):
        """on_clap(level, kind) is called with kind = "clap" or "alarm".
        motion() returns (left, right) so the car's own noise can be ignored."""
        super().__init__(daemon=True)
        import spidev
        self.spi = spidev.SpiDev()
        self.spi.open(config.MIC_SPI_BUS, config.MIC_SPI_DEV)
        self.spi.max_speed_hz = 1350000
        self.det = SoundDetector(on_clap, verbose, motion)
        self.connected = True         # False if the ADC stops answering
        self.running = True

    # values the rest of the program (and the web page) use
    @property
    def level(self):
        return self.det.level

    @property
    def floor(self):
        return self.det.floor

    @property
    def last_kind(self):
        return self.det.last_kind

    def read_adc(self):
        ch = config.MIC_CHANNEL
        r = self.spi.xfer2([1, (8 + ch) << 4, 0])
        return ((r[1] & 3) << 8) | r[2]

    def run(self):
        buf = []
        t_buf = time.perf_counter()
        while self.running:
            frame = []
            end = time.perf_counter() + FRAME_S
            try:
                while time.perf_counter() < end:
                    frame.append(self.read_adc())
                self.connected = True
            except OSError:
                self.connected = False
                time.sleep(0.5)
                buf, t_buf = [], time.perf_counter()
                continue
            now = time.time()
            self.det.process_frame(frame, now)
            buf.extend(frame)
            if len(buf) >= WINDOW:
                fs = len(buf) / max(1e-6, time.perf_counter() - t_buf)   # real sampling speed
                self.det.process_window(buf[:WINDOW], fs, now)
                buf, t_buf = [], time.perf_counter()

    def stop(self):
        self.running = False
        time.sleep(0.05)
        try:
            self.spi.close()
        except Exception:
            pass


# ------------------------- TEST -------------------------------------
if __name__ == "__main__":
    print("1. Stay QUIET for 1 second (it learns the background noise).")
    print("2. Then clap, talk, play music, knock the table, sound an alarm.")
    print("   Every sound says if it was ACCEPTED or IGNORED, and why.")
    print("   Too many false alarms?  Raise CLAP_THRESHOLD / ALARM_MIN_LEVEL,")
    print("   or set CLAP_COUNT = 2 (double clap) in config.py.\n")
    mic = Microphone(on_clap=lambda lv, kind: None, verbose=True)
    mic.start()
    try:
        while True:
            d = mic.det
            lv = d.level
            floor = d.floor if d.floor is not None else 0
            print("level %4d  floor %4.0f  rate %5.0f/s  tone %4.0f Hz (%.2f)  %s"
                  % (lv, floor, d.fs, d.tone_hz, d.tone_ratio, "#" * min(60, lv // 12)))
            time.sleep(0.2)
    except KeyboardInterrupt:
        mic.stop()
