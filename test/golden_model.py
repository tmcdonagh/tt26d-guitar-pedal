# SPDX-FileCopyrightText: © 2026 Thomas McDonagh
# SPDX-License-Identifier: Apache-2.0
"""Independent golden model of the effect chain (written from the spec/plan
formulas, not by executing the RTL). One output per input frame, signed
16-bit ints. wav_tool.py `check` compares the Verilator sim against it
bit-exactly; `model` renders listening WAVs from it.

Chain order: comp -> dist -> tone -> gate -> phaser -> trem -> delay;
tone + gate act only when dist is on. Rev B3 final (2026-11-26): fuzz is
removed; the switches are ui[5:0] in chain order, en bits EN_COMP ..
EN_FREEZE below.
"""
import math

# en bits = debounced ui_in[5:0] (Rev B3 final, switches in chain order)
EN_COMP, EN_DIST, EN_PHASER, EN_TREM, EN_DELAY, EN_FREEZE = 1, 2, 4, 8, 16, 32
# Rev B7: ui[6] = K3 sets the repeats, ui[7] = tape wobble
EN_REPEATS, EN_WOBBLE = 64, 128

def sat16(v):
    return max(-32768, min(32767, v))


def smag(x):
    """Saturating |x|."""
    return 32767 if x == -32768 else abs(x)


class KnobRC:
    """RC knob reader smoothing (RTL knob_rc4.v), one call per measurement.
    A completed measurement of raw (0..255) while not present loads
    acc = raw << 2 and value = raw directly (fast startup); later ones run
    the IIR acc <= acc - (acc >> 2) + raw, s = acc >> 2, and move value to
    s only if |s - value| >= 2 (hysteresis). A timeout clears present
    (value holds)."""

    def __init__(self):
        self.acc = 0
        self.value = 0
        self.present = 0

    def measure(self, raw):
        if not self.present:
            self.acc, self.value = raw << 2, raw
        else:
            self.acc = self.acc - (self.acc >> 2) + raw
            s = self.acc >> 2
            if abs(s - self.value) >= 2:
                self.value = s
        self.present = 1
        return self.value

    def timeout(self):
        self.present = 0


def knob_steady(v):
    """Steady knob value after repeated measurements of raw v from reset,
    simulated exactly (fast startup + IIR + hysteresis). With the fast
    startup the IIR starts at its fixed point, so this is v."""
    k = KnobRC()
    prev = None
    while prev != k.value:
        prev = k.value
        for _ in range(64):
            k.measure(v)
    return k.value


TREM_INC_ABSENT = 437   # K3 absent: ~5 Hz (2^22 / 437 = 9598 frames)


def trem_inc(k3):
    """Per-frame phase increment from the K3 (speed) knob value (None =
    absent; Rev B5: was K1)."""
    if k3 is None:
        return TREM_INC_ABSENT
    v = knob_steady(k3)
    return (64 + (v & 63)) << (v >> 6)


def trem_gain(p, k2v=None):
    """22-bit phase -> triangle tri (8-bit) -> gain. Rev B5: with the
    steady K2 value k2v, gain = 256 - ((tri * k2v) >> 8) (depth 0..~100%,
    2..256; the RTL's chain-step-2 multiply); K2 absent (None) keeps
    256 - tri/2 - tri/4 (75% depth, 66..256)."""
    t = (p >> 13) & 0xFF
    if (p >> 21) & 1:
        t ^= 0xFF
    if k2v is not None:
        return 256 - ((t * k2v) >> 8)
    return 256 - (t >> 1) - (t >> 2)


# Compressor (v3 task 10): a smoothed 16.8 envelope cenv on the pre-chain
# magnitude, a log-ish level lvl_q (4 steps per octave), a 1.5 dB-step gain
# table above the knee and a slewed gain g applied through the multiplier.
COMP_MANT = (256, 304, 362, 431)   # 2^(k/4) in 8.8, k = 0..3
COMP_KNEE = 44                     # lvl_q of L = 2048 (e = 11, m2 = 0)
COMP_G_RESET = 256                 # unity


def comp_level(cenv):
    """lvl_q = 4*e + m2 of L = cenv >> 8: e = index of L's MSB, m2 = the
    two bits below it (zero-filled when e < 2); 0 for L == 0."""
    L = cenv >> 8
    if L == 0:
        return 0
    e = L.bit_length() - 1
    m2 = (L >> (e - 2)) & 3 if e >= 2 else (L << (2 - e)) & 3
    return 4 * e + m2


def comp_target(cenv):
    """Gain target from the level: 1.5 dB per lvl_q step, ratio 8/5 above
    the knee (red = 5/8 of the overshoot), floored at gq = -8."""
    over = max(0, comp_level(cenv) - COMP_KNEE)
    gq = max(-8, 6 - ((over * 5) >> 3))
    m, sh = COMP_MANT[gq & 3], gq >> 2
    return m << sh if sh >= 0 else m >> -sh


def cenv_release(c):
    """cenv release with the 1-LSB floor: terminates at exactly 0."""
    return c - (c >> 12) - (1 if c else 0)


class Comp:
    """Compressor state, one step per frame on the sample_valid edge from
    the pre-edge values (g slews toward the target of the pre-edge cenv);
    runs whether or not comp is enabled. step() returns the post-edge g,
    the gain the chain applies to this frame's sample."""

    def __init__(self):
        self.cenv = 0
        self.g = COMP_G_RESET

    def step(self, x):
        t = comp_target(self.cenv)
        self.g += (t - self.g) >> 3
        m = smag(x) << 8
        if m > self.cenv:
            self.cenv += (m - self.cenv) >> 5
        else:
            self.cenv = cenv_release(self.cenv)
        return self.g


def comp(s, g):
    """sat16((s * g) >>> 8) — the shared multiplier at step 1."""
    return sat16((s * g) >> 8)


DRIVE = 2041   # Rev B5: fixed drive x7.97 (Q4.8; the old K3 knob maximum)


def dist(s, drive_q8=DRIVE):
    """Diode-knee PWL on w = (sat_mag(s) * drive_q8) >> 8 (Q4.8 drive, no
    intermediate saturation; w < 2^18): slope 1 to 8192, 1/4 to 32768, 1/16
    above (max 28.6k at the fixed drive x7.97)."""
    w = (smag(s) * drive_q8) >> 8
    if w <= 8192:
        o = w
    elif w <= 32768:
        o = 8192 + ((w - 8192) >> 2)
    else:
        o = 14336 + ((w - 32768) >> 4)
    return -o if s < 0 else o


# Post-dirt tone + noise gate (v3 task 11). Tone: ytone (16.4) one-pole
# low-pass of the dist-stage output s3, every frame whatever the enables
# are: ytone += ((s3 << 4) - ytone) >> kt, kt = 4 - value2[7:6] (K2 max =
# bright, kt 1), 2 with K2 absent. Gate: frame state on the sample_valid
# edge from pre-edge values, keyed by L = cenv >> 8 of the compressor's
# pre-edge cenv: open needs L >= 256 to open, L < 128 to close (hysteresis);
# gg ramps 0..256 (open: gg + ((256 - gg) >> 2) + 1 capped at 256, closed:
# gg - 1 down to 0). With dist on, out = (tone * gg) >> 8.
GATE_OPEN_L, GATE_CLOSE_L, GATE_MAX = 256, 128, 256
TONE_KT_ABSENT = 2


def tone_kt(k1):
    """Tone shift from the K1 (tone) knob value (None = absent; Rev B5:
    was K2)."""
    if k1 is None:
        return TONE_KT_ABSENT
    return 4 - (knob_steady(k1) >> 6)


class ToneGate:
    """Tone filter + gate state. gate() runs on the valid edge with the
    pre-edge cenv (call it before Comp.step); tone() is the chain's step 4
    (every frame), apply() step 5."""

    def __init__(self, kt=TONE_KT_ABSENT):
        self.kt = kt
        self.y = 0
        self.open = 0
        self.gg = 0

    def gate(self, cenv):
        L = cenv >> 8
        if self.open:
            self.gg = min(GATE_MAX, self.gg + ((GATE_MAX - self.gg) >> 2) + 1)
            if L < GATE_CLOSE_L:
                self.open = 0
        else:
            self.gg -= 1 if self.gg else 0
            if L >= GATE_OPEN_L:
                self.open = 1

    def tone(self, s3):
        self.y += ((s3 << 4) - self.y) >> self.kt
        return self.y >> 4

    def apply(self, t):
        return (t * self.gg) >> 8


# Phaser (Rev B1, Task 16): Phase 90-style, 4 first-order allpass stages,
# no feedback, 50/50 dry mix. Its own 22-bit phase pp steps on the
# sample_valid edge while en[3] is on (else held at 0), at the trem rate
# from K1 (shared knob) or PHASER_INC_ABSENT (~1.0 Hz) with K1 absent.
# The stage states run every frame whatever en[3] is (warm on switch-on).
PHASER_INC_ABSENT = 87   # prov: 2^22 / 87 = 48210 frames ~ 1.0 Hz


def phaser_inc(k3):
    """Phaser phase increment: trem_inc(k3) with K3 present, else 87."""
    return PHASER_INC_ABSENT if k3 is None else trem_inc(k3)


def phaser_coef(p):
    """22-bit phase -> allpass coefficient c (Q12, 2049..3840): 12-bit
    triangle t = p[20:9] (inverted when p[21]), v = (3 t) >> 2 (0..3071),
    d = ((1024 + v[9:0]) << v[11:10]) >> 2 (256..2047, exponential in v),
    c = 4096 - d."""
    t = (p >> 9) & 0xFFF
    if (p >> 21) & 1:
        t ^= 0xFFF
    v = (t * 3) >> 2
    d = ((1024 + (v & 1023)) << (v >> 10)) >> 2
    return 4096 - d


class Phaser:
    """Four allpass stages y = sat16(x1 + (((y1 - s) * c) >>> 12)) with
    16-bit states x1[k] (last input) and y1[k] (last output), reset 0;
    the shared multiplier forms (y1 - s) * c at chain steps 6..9."""

    def __init__(self):
        self.x1 = [0] * 4
        self.y1 = [0] * 4

    def step(self, s4, p):
        """One frame on input s4 at phase p: updates every stage state and
        returns the mix (s4 + y3) >> 1 (17-bit sum, floor)."""
        c = phaser_coef(p)
        s = s4
        for k in range(4):
            y = sat16(self.x1[k] + (((self.y1[k] - s) * c) >> 12))
            self.x1[k], self.y1[k] = s, y
            s = y
        return (s4 + s) >> 1


def trem(s, p, k2v=None):
    """(s * gain) >>> 8 (the shared multiplier); |out| <= |s|, no clamp."""
    return (s * trem_gain(p, k2v)) >> 8


# Delay (Rev B3, Task 22): PT2399-style echo in the external PSRAM. One
# quantized write + one read per frame, both issued by the engine after
# chain_done (go = chain_done & ok). Per frame N (golden order):
#   dly slews +/-1 toward the K4 target, applied from EN_SETTLE (the
#   settled knob, like every other knob consumer; absent = 16800 = 350 ms
#   *prov*; target = ((64 + (v & 63)) << (v >> 6)) * 28 for v = the steady
#   K4 value, 1792..28448 frames)
#   rd   = (ok && filled) ? the previous frame's read : 0
#   lp  += (rd - lp) >>> 2                                  (16-bit state)
#   mixv = (lp >>> 2) + (lp >>> 3) + (lp >>> 6)              (*prov* ~0.39)
#   (x = the trem-stage output s6)
#   wv   = en5 ? sat16(x + mixv) : x   (the feedback: fixed ~0.39 repeats)
#   out  = en5 ? sat16(x + ((lp * k2v) >> 8)) : x with K2 (Rev B5 level;
#          K2 absent: out = wv, the B4 mix)
#   w    = quant12(wv): sign-magnitude, |wv| with the low 4 bits cleared,
#          sign reapplied (magnitude-symmetric)
#   SPI: write w at word widx; read (widx + 1 - dly) mod 32768; widx += 1
# filled: 1 after FILL_FRAMES writes since ok rose. ok timing (the
# engine's): the probe completes mid-frame 16 (pu 8192 clk + ~436 clk),
# so ok is high for every frame >= 17: the first write is frame 17's
# (at that frame's chain_done), rd_N = the read issued at frame N-1
# (it completes at lr ~56 of frame N, before the sample edge ~lr 135).
# The ring models the testbench PSRAM's LFSR fill (word = bytes 2a, 2a+1)
# so unwritten addresses are bit-exact under the FILL_FRAMES test
# override; on real silicon pre-fill content is undefined.
DELAY_ABSENT = 16800   # *prov* 350 ms


def delay_target(k4):
    """Delay length in frames from the K4 knob value (None = absent)."""
    if k4 is None:
        return DELAY_ABSENT
    v = knob_steady(k4)
    return ((64 + (v & 63)) << (v >> 6)) * 28


def quant12(w):
    """12-magnitude-bit sign-magnitude quantization (low 4 bits cleared)."""
    m = smag(w) & ~0xF
    return -m if w < 0 else m


def echo_level(lp, k2v):
    """Rev B6 echo level heard at K2 = k2v: (lp * k2v) >> 7, 0 .. ~1.99x
    (K2 128 = unity, B5's full-up level). 17-bit signed (|lp * 255| < 2^23)."""
    return (lp * k2v) >> 7


RUN_CLAMP = 16384   # Rev B7: ring write magnitude ceiling while self-oscillating (-6 dBFS)


def repeats_mix(lp, k3v, rep_on):
    """Rev B7 ring feedback mix. rep_on = ui[6] and K3 present (k3v not
    None): n = k3v[7:5]; n < 7 -> n/8 of lp from shifts (n[2] lp>>1, n[1]
    lp>>2, n[0] lp>>3: 0 .. 0.75); n == 7 (k3v >= 224) -> runaway, lp +
    (lp >> 3) = 1.125. Otherwise B4's fixed ~0.39 mixv. Returns (mix, run)."""
    if not rep_on or k3v is None:
        return (lp >> 2) + (lp >> 3) + (lp >> 6), False
    n = k3v >> 5
    if n == 7:
        return lp + (lp >> 3), True
    return ((lp >> 1) if n & 4 else 0) + ((lp >> 2) if n & 2 else 0) + ((lp >> 3) if n & 1 else 0), False


class Delay:
    """The delay stage's per-frame state (dly, lp, the ring write index,
    the fill counter). step() is one frame in the golden order above."""

    def __init__(self, k4=None, fill=32768, psram=True):
        # Rev B3 final: the delay-enable rising edge reprobes the PSRAM only
        # while NO chip is detected (ok = 0) — a working chip keeps its ring
        # and `filled` across delay toggles. With a chip fitted, ok is high
        # from frame 17 on, so no reprobe ever happens here; without one,
        # every probe fails (ok stays 0).
        self.dly = DELAY_ABSENT
        self.lp = 0
        self.widx = 0
        self.fill_cnt = 0
        self.filled = False
        self.rd_prev = 0
        self.w = None
        self.f = 0
        self.fill = fill
        self.psram = psram
        self.tgt = delay_target(k4)
        self.ring = None
        if psram:
            lfsr = 0xACE1
            mem = bytearray(131072)
            for i in range(131072):
                mem[i] = lfsr & 0xFF
                lfsr = ((lfsr >> 1) ^ 0xB400) if (lfsr & 1) else (lfsr >> 1)
            # the engine's rdata is a SIGNED 16-bit word (the audio and the
            # model's LFSR fill alike) — the unwritten addresses must be
            # sign-interpreted to match the RTL
            self.ring = [(((mem[2 * a] << 8) | mem[2 * a + 1]) + 32768) % 65536 - 32768
                         for a in range(32768)]

    def step(self, x, en5, freeze=False, k2v=None, k3v=None, rep=False, wob_off=0):
        """One frame. freeze (Rev B3 final, ui[5]): the ring write word is
        quant12(rd) — the word just read, the loop recirculates unchanged
        and no new audio enters — instead of quant12(out). Independent of
        the delay enable en5 (a loop frozen while bypassed plays when the
        delay comes back on); rd is 0 before `filled`, so freezing an
        unfilled ring holds silence. k2v (the steady K2 value or None =
        absent) sets only what is heard: out = sat16(x + echo_level(lp,
        k2v)) (Rev B6: 0 .. ~2x; absent = unity, lp); the ring still takes B4's sat16(x +
        mixv), so the repeats stay fixed at ~0.39. self.w = the ring write
        word (None on a frame with no write). Rev B7: rep (ui[6]) with K3
        present swaps mixv for repeats_mix (K3 steps, runaway at the top);
        while runaway the write magnitude is clamped to RUN_CLAMP (not when
        frozen). wob_off (ui[7] wobble) = extra read delay in frames."""
        f = self.f
        self.f += 1
        ok = self.psram and f >= 17
        tgt = self.tgt if f >= EN_SETTLE else DELAY_ABSENT
        # the delay time HOLDS while frozen (a K4 move would otherwise
        # re-slew the read pointer through a ring that only recirculates)
        if not freeze:
            if self.dly < tgt:
                self.dly += 1
            elif self.dly > tgt:
                self.dly -= 1
        rd = self.rd_prev if (ok and self.filled) else 0
        self.lp += (rd - self.lp) >> 1      # Rev B6: alpha 1/2 (corner ~5.3 kHz at 48 kHz)
        mixv, run = repeats_mix(self.lp, k3v, rep)
        fb = sat16(x + mixv) if en5 else x
        # Rev B6: K2 absent -> unity level (lp), the same as K2 = 128
        lvl = self.lp if k2v is None else echo_level(self.lp, k2v)
        out = sat16(x + lvl) if en5 else x
        self.w = None
        if ok:
            a = self.widx
            w = quant12(rd if freeze else fb)
            if run and not freeze and abs(w) > RUN_CLAMP:
                w = RUN_CLAMP if w > 0 else -RUN_CLAMP
            self.w = self.ring[a] = w
            self.rd_prev = self.ring[(a + 1 - self.dly - wob_off) % 32768]
            self.widx = (a + 1) % 32768
            self.fill_cnt += 1
            if self.fill_cnt >= self.fill:
                self.filled = True
        return out



# Switch-debounce settle (RTL: 2-flop sync -> deb_div, an 8-bit counter on
# sample_strobe; every 256th strobe is a tick that samples the switches,
# and sw updates when two consecutive ticks agree, from reset-0 state).
# Strobe n (n = 1, 2, ...) latches input frame n-1, so tick 1 is strobe 256
# (frame 255, sample differs from the reset-0 previous tick, sw unchanged)
# and tick 2 is strobe 512 (frame 511): sw updates on that strobe's clock
# edge, the same edge that latches frame 511's sample, so frame 511 is the
# first output computed with the switch values. Frames before it render
# with en = 0 (switches held constant from reset).
EN_SETTLE = 511


class Chain:
    """Whole-chain frame state (env, comp, tone/gate, trem phase) with a
    per-frame step(); render() is this driven by the settled switches.
    Tests that change the enables mid-run drive it directly: silent
    frames leave every stage's output 0, so the enable split inside a
    settle run does not matter.
    Rev B3 final: no fuzz stage; no tuner/595 display."""

    def __init__(self, k1=None, k2=None, k3=None, tgb=False, k4=None,
                 fill=32768, psram=True, reprobe=False):
        self.cst = Comp()
        self.tg = ToneGate(tone_kt(k1))       # Rev B5 knob map: K1 tone,
        self.inc = trem_inc(k3)               # K3 speed (trem + phaser),
        self.pinc = phaser_inc(k3)            # K2 level + depth, K4 time
        self.ph = Phaser()
        self.pp = 0
        self.dq = DRIVE
        self.k2v = None if k2 is None else knob_steady(k2)   # K2 level + depth
        self.k3v = None if k3 is None else knob_steady(k3)   # Rev B7: K3 repeats (ui[6])
        self.tgb = tgb
        self.p = 0
        self.frame = 0
        self.s3 = 0
        self.dly = Delay(k4, fill, psram)   # reprobe: unused since Rev B3 final (see Delay)

    def step(self, x, en_i):
        """One frame with switches en_i in force. Returns
        (out, s3): the output word and the dist-stage output s3."""
        i = self.frame
        self.frame += 1
        self.tg.gate(self.cst.cenv)          # from the pre-edge cenv
        g = self.cst.step(x)
        s = x
        # trem phase: steps on sample_valid while enabled, else held at 0
        self.p = (self.p + self.inc) & 0x3FFFFF if en_i & EN_TREM else 0
        # phaser phase: the same rule on its own enable
        self.pp = (self.pp + self.pinc) & 0x3FFFFF if en_i & EN_PHASER else 0
        if en_i & EN_COMP:
            s = comp(s, g)
        if en_i & EN_DIST:
            s = dist(s, self.dq)
        s3 = self.s3 = s
        t = self.tg.tone(s)                  # every frame, dirt or not
        if (en_i & EN_DIST) and not self.tgb:
            s = self.tg.apply(t)
        ph = self.ph.step(s, self.pp)        # every frame, warm when off
        if en_i & EN_PHASER:
            s = ph
        if en_i & EN_TREM:
            s = trem(s, self.p, self.k2v)
        # step 12: the delay (Rev B3); the ring write + read are part of
        # the same frame (the engine issues them after chain_done)
        s = self.dly.step(s, en_i & EN_DELAY, bool(en_i & EN_FREEZE), self.k2v,
                          self.k3v, bool(en_i & EN_REPEATS))
        return s, s3


def switch_frame(at):
    """The first frame processed with switches the tb sets at the start of
    input frame `at` (> 0): the debounce ticks at strobes 256*j (strobe n
    latches frame n-1) and updates sw on the second agreeing tick."""
    m = -(-(at + 1) // 256) * 256
    return m + 255


def render(xs, en, k1=None, k2=None, k3=None, tgb=False, tap=None, k4=None,
           psram=True, fill=32768, sched=(), wtap=None):
    """Rev B5 knob map (each 0..255 or None = absent): k1 the tone shift;
    k2 the echo level + trem depth; k3 the trem and phaser rate (speed);
    k4 the delay time (the PSRAM echo, delay_target). The dist drive is
    fixed (DRIVE, x7.97). psram False
    models an absent PSRAM chip (ok = 0: dry output, no ring writes);
    fill = FILL_FRAMES (the tb parameter override in the short-horizon
    tests); tgb (tone/gate bypass, model-only; unused since fuzz was removed).
    en is the switch value held from reset: it takes effect at
    frame EN_SETTLE (debounce). Each knob value is knob_steady(k) from
    frame 0: valid for k2/k3/k4 because their consumers only act from
    EN_SETTLE on, long after the reader's first measurement (fast
    startup, ~34 frames).
    K1 timing approximation: golden applies K1's tone shift from frame 0,
    while the RTL uses the absent default (kt 2) until the reader's first
    measurement of K1. ytone is a state, but the two trajectories merge
    quickly on the excerpt, and `check` is bit-exact, so a future
    non-merge would fail loudly.
    tap (a list) collects each frame's dist-stage output s3, the value
    the tone filter sees (the RTL cs value held at step 4, sampled by test.py _s3_monitor)."""
    ch = Chain(k1, k2, k3, tgb, k4, fill, psram)
    out = []
    # sched: ((at, en_new), ...) switch changes the tb makes at input frame at
    chg = sorted((switch_frame(at), e) for at, e in sched)
    for i, x in enumerate(xs):
        en_i = en if i >= EN_SETTLE else 0
        for f0, e in chg:
            if i >= f0:
                en_i = e
        s, s3 = ch.step(x, en_i)
        if tap is not None:
            tap.append(s3)
        if wtap is not None:             # Rev B7: each frame's ring write word (None = no write)
            wtap.append(ch.dly.w)
        out.append(s)
    return out


def selftest():
    """cenv release from full scale reaches exactly 0 (the 1-LSB floor;
    the plain c - (c >> 12) stalls below 4096). Returns the frame count."""
    c = (32767 << 8) - 31          # attack fixed point at full scale
    n = 0
    while c:
        c = cenv_release(c)
        n += 1
        assert n < 100000, "cenv release does not terminate"
    return n


if __name__ == "__main__":
    import sys
    if sys.argv[1:] == ["--selftest"]:
        print(f"selftest: cenv release full scale -> 0 in {selftest()} frames: PASS")
    else:
        raise SystemExit("usage: golden_model.py --selftest")
