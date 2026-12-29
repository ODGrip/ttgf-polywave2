# SPDX-FileCopyrightText: © 2026 Riccardo Pellegrini
# SPDX-License-Identifier: Apache-2.0
"""cocotb tests for PolyWave 2 (tt_um_odgrip_polywave2), digital part.

Every test runs a cycle-accurate Python reference model of pw2_core next to
the design. After every rising clock edge the bench compares:
  - the 4 x 38 DAC driver bits (user_project.u_dacK.b) with the model,
  - the code decoded by each DAC model, and its valid_therm flag (must be 1),
  - uo_out (update counter), uio_out and uio_oe (always 0).
On top of that, each test checks its own property against values computed
directly from the stimulus, not from the reference model.

Clock: 200 ns (5 MHz) = a 2.5 MS/s complex stream, two words per sample.
Inputs change on the falling edge, as the RP2350 PIO does.
Random seeds: PW2_SEED (default 20261221), mixed with the test name.

Post-reset state: the shadows reset to 0. RTL and gate-level netlists are
checked against the same values.
"""

import bisect
import math
import os
import random
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.simtime import get_sim_time
from cocotb.triggers import FallingEdge, RisingEdge, Timer, ValueChange

CLK_PERIOD_NS = 200
HALF_NS = CLK_PERIOD_NS // 2

NOP, WRITE, UPDATE, CONFIG = 0, 1, 2, 3
FULL = 4095
SEED = int(os.environ.get("PW2_SEED", "20261221"))
NETLIST = os.environ.get("PW2_NETLIST", "RTL")

# Streaming test: 200 kHz complex sine at 2.5 MS/s, 12 bits
F_TONE = 200e3
FS = 2.5e6
N_STREAM = 2000  # 160 periods, coherent (12.5 samples per period)
AMPL = 0.95  # fraction of half scale


def decode(code):
    """Decode: 12-bit code -> 38 DAC bits, as an int.
    b[k] = (code[11:7] > k) for k = 0..30; b[31+j] = code[j] for j = 0..6."""
    m = code >> 7
    return ((code & 0x7F) << 31) | ((1 << m) - 1)


def decode_slow(code):
    """Same as decode(), bit by bit, written from the definition."""
    m = code >> 7
    bits = 0
    for k in range(31):
        if m > k:
            bits |= 1 << k
    for j in range(7):
        if (code >> j) & 1:
            bits |= 1 << (31 + j)
    return bits


def word(cmd, addr, data):
    """16-bit bus word {cmd[1:0], addr[1:0], data[11:0]} = {uio_in, ui_in}."""
    return ((cmd & 3) << 14) | ((addr & 3) << 12) | (data & 0xFFF)


NOPW = word(NOP, 0, 0)
POWER_DOWN = (0xC000, 0x4000, 0x5000, 0x6000, 0xB000)  # docs/info.md: diff off, four codes 0, update

# ---- Post-reset state
# Shadows = 0 and diff = 1, so DAC0/DAC2 = decode(0) (all 38 bits 0) and
# DAC1/DAC3 = decode(4095) (all 38 bits 1). The DACs draw almost no current
# after reset.
# RESET_BITS: written out by hand (not with decode()) as a cross-check of
# decode(); each value is {ladder b[37:31], thermometer b[30:0]}.
SHADOW_RESET = 0x000
RESET_CODES = (0x000, 0xFFF, 0x000, 0xFFF)
RESET_BITS = (0x00_0000_0000, 0x3F_FFFF_FFFF, 0x00_0000_0000, 0x3F_FFFF_FFFF)
RESET_NOTE = "expected reset: shadows 0x000"


def sine_samples(n, phase0=0):
    """Complex sine: list of (I, Q) 12-bit codes."""
    out = []
    for k in range(n):
        ph = 2 * math.pi * F_TONE * (k + phase0) / FS
        i = int(math.floor(2047.5 + AMPL * 2047.5 * math.cos(ph) + 0.5))
        q = int(math.floor(2047.5 + AMPL * 2047.5 * math.sin(ph) + 0.5))
        out.append((min(max(i, 0), FULL), min(max(q, 0), FULL)))
    return out


def stream_words(samples):
    """Diff-mode streaming: {01, 0, I} then {10, 2, Q} for each sample."""
    words = []
    for i, q in samples:
        words.append(word(WRITE, 0, i))
        words.append(word(UPDATE, 2, q))
    return words


class RefModel:
    """Cycle-accurate model of pw2_core."""

    def __init__(self):
        self.din = None  # input register, not reset: unknown at start
        self.rst_sync = 0
        self._core_reset()

    def _core_reset(self):
        self.sh = [SHADOW_RESET] * 4
        self.diff = 1
        self.codes = list(RESET_CODES)
        self.act = [decode(c) for c in self.codes]
        self.cnt = 0

    def assert_reset(self):
        """rst_n low: asynchronous clear of the synchroniser and the core."""
        self.rst_sync = 0
        self._core_reset()

    def edge(self, rst_n, w):
        """One rising edge with rst_n level rst_n and word w on the pins.
        Returns True when the active registers are loaded on this edge."""
        updated = False
        if not rst_n:
            self.assert_reset()
        else:
            running = (self.rst_sync >> 1) & 1  # rst_core_n before the edge
            self.rst_sync = ((self.rst_sync << 1) | 1) & 3
            if running:
                assert self.din is not None, "model: core executes an unknown word"
                cmd = self.din >> 14
                addr = (self.din >> 12) & 3
                data = self.din & 0xFFF
                if cmd in (WRITE, UPDATE):
                    self.sh[addr] = data
                if cmd == CONFIG:
                    self.diff = data & 1
                if cmd == UPDATE:
                    s = self.sh  # includes the word just written
                    if self.diff:
                        self.codes = [s[0], FULL - s[0], s[2], FULL - s[2]]
                    else:
                        self.codes = list(s)
                    self.act = [decode(c) for c in self.codes]
                    self.cnt = (self.cnt + 1) & 0xFF
                    updated = True
        self.din = w
        return updated


class Bench:
    """Drives the bus one word per clock and checks the DUT on every edge."""

    def __init__(self, dut, name):
        self.dut = dut
        top = dut.user_project
        dacs = [getattr(top, f"u_dac{k}") for k in range(4)]
        self.b = [d.b for d in dacs]
        self.code = [d.code for d in dacs]
        self.valid = [d.valid_therm for d in dacs]
        self.model = RefModel()
        self.rng = random.Random(SEED ^ zlib.crc32(name.encode()))
        self.rst_level = None
        self.edges = 0  # rising edges seen through send()
        self.edge_time = {}  # edge index -> sim time (ns)
        # per edge: (edge, word, rst_n at edge, model updated, uo_out, codes), DUT values
        self.trace = []
        self.changes = None
        self.clock = None
        dut._log.info(f"{name}: seed {SEED}, netlist {NETLIST}, {RESET_NOTE}")

    # ---- low-level helpers

    def dut_codes(self):
        return tuple(int(c.value) for c in self.code)

    def dut_cnt(self):
        return int(self.dut.uo_out.value)

    def check(self, where=""):
        m = self.model
        errs = []
        for k in range(4):
            bv = self.b[k].value
            if not bv.is_resolvable:
                errs.append(f"DAC{k} bits not resolvable: {bv}")
                continue
            if int(bv) != m.act[k]:
                errs.append(f"DAC{k} bits {int(bv):010x}, model {m.act[k]:010x}")
            if str(self.valid[k].value) != "1":
                errs.append(f"DAC{k} valid_therm = {self.valid[k].value}")
            cv = self.code[k].value
            if not cv.is_resolvable or int(cv) != m.codes[k]:
                errs.append(f"DAC{k} code {cv}, model {m.codes[k]}")
        uo = self.dut.uo_out.value
        if not uo.is_resolvable or int(uo) != m.cnt:
            errs.append(f"uo_out {uo}, model {m.cnt}")
        if str(self.dut.uio_out.value) != "00000000":
            errs.append(f"uio_out {self.dut.uio_out.value}")
        if str(self.dut.uio_oe.value) != "00000000":
            errs.append(f"uio_oe {self.dut.uio_oe.value}")
        if errs:
            raise AssertionError(
                f"t = {get_sim_time('ns')} ns, edge {self.edges} {where}: " + "; ".join(errs)
            )

    async def set_rst(self, level):
        """Change rst_n now (between clock edges). Asserting it must reset the
        outputs at once, without a clock edge."""
        self.dut.rst_n.value = level
        self.rst_level = level
        if level == 0:
            self.model.assert_reset()
            await Timer(1, "ns")
            self.check("1 ns after rst_n fell")

    def start_clock(self):
        assert self.clock is None, "clock already running"
        self.clock = Clock(self.dut.clk, CLK_PERIOD_NS, "ns")
        cocotb.start_soon(self.clock.start(start_high=False))

    async def power_on_reset(self, nop_in_reset=3, nop_after=3):
        """First call: reset with the clock stopped, then start the clock.
        Later calls: reset with the clock running. Then release rst_n.
        Ends just after a falling edge, with the core running."""
        dut = self.dut
        dut.ena.value = 1
        dut.ui_in.value = 0
        dut.uio_in.value = 0
        if self.clock is None:
            dut.clk.value = 0
            await Timer(1, "ns")
            await self.set_rst(0)
            self.start_clock()
            await FallingEdge(dut.clk)
        else:
            await self.set_rst(0)  # we are just after a falling edge
        for _ in range(nop_in_reset):
            await self.send(NOPW)
        await self.set_rst(1)  # at a falling edge: between rising edges
        for _ in range(nop_after):
            await self.send(NOPW)

    async def send(self, w, rst_event=None):
        """Drive word w for one clock cycle. Call just after a falling edge;
        returns just after the next falling edge, with the DUT checked.
        rst_event = (t_ns, level): set rst_n to level t_ns after the start
        (low phase: 0 < t < 100; high phase: 100 < t < 199)."""
        dut = self.dut
        dut.ui_in.value = w & 0xFF
        dut.uio_in.value = (w >> 8) & 0xFF
        if rst_event is not None and rst_event[0] < HALF_NS:
            await Timer(rst_event[0], "ns")
            await self.set_rst(rst_event[1])
        await RisingEdge(dut.clk)
        self.edges += 1
        self.edge_time[self.edges] = get_sim_time("ns")
        rst_at_edge = self.rst_level
        updated = self.model.edge(rst_at_edge, w)
        if rst_event is not None and rst_event[0] > HALF_NS:
            await Timer(rst_event[0] - HALF_NS, "ns")
            await self.set_rst(rst_event[1])
        await FallingEdge(dut.clk)
        self.check()
        self.trace.append((self.edges, w, rst_at_edge, updated, self.dut_cnt(), self.dut_codes()))
        return updated

    async def send_all(self, words):
        for w in words:
            await self.send(w)

    # ---- DAC bit change monitor (sub-cycle resolution)

    def start_change_watch(self):
        self.changes = [[] for _ in range(4)]
        for k in range(4):
            cocotb.start_soon(self._watch(k))

    async def _watch(self, k):
        sig = self.b[k]
        while True:
            await ValueChange(sig)
            self.changes[k].append(get_sim_time("ns"))

    def change_edges(self, k):
        """Map each recorded change of DAC k to the rising edge it follows.
        Returns (sorted list of edge indices, max delay after the edge in ns)."""
        times = sorted(self.edge_time.items(), key=lambda et: et[1])
        tlist = [te for _e, te in times]
        out, max_delay = [], 0.0
        for t in sorted(set(self.changes[k])):
            i = bisect.bisect_right(tlist, t) - 1
            e_found = times[i][0] if (i >= 0 and t < tlist[i] + HALF_NS) else None
            assert e_found is not None, f"DAC{k} bits changed at {t} ns, not right after a rising edge"
            out.append(e_found)
            max_delay = max(max_delay, t - self.edge_time[e_found])
        return out, max_delay

    def updates_seen(self, since=0):
        """Edges where the DUT counter changed, from the trace (DUT values)."""
        edges = []
        prev = None
        for e, _w, _r, _u, cnt, _c in self.trace:
            if prev is not None and cnt != prev and e > since:
                edges.append(e)
            prev = cnt
        return edges


def tone_analysis(x):
    """Single-bin DFT of a coherent record at F_TONE and its harmonics 2-5.
    Returns (fundamental amplitude, {h: level in dBc})."""
    n = len(x)
    mean = sum(x) / n

    def amp(f):
        re = im = 0.0
        for k, v in enumerate(x):
            ph = 2 * math.pi * f * k / FS
            re += (v - mean) * math.cos(ph)
            im -= (v - mean) * math.sin(ph)
        return 2 * math.hypot(re, im) / n

    a1 = amp(F_TONE)
    hd = {}
    for h in range(2, 6):
        f = (h * F_TONE) % FS
        if f > FS / 2:
            f = FS - f
        hd[h] = 20 * math.log10(max(amp(f), 1e-12) / a1)
    return a1, hd


# ----------------------------------------------------------------------------
# 1. Reset state


@cocotb.test()
async def test_reset_state(dut):
    """Reset values with no clock (asynchronous assert), after release, the
    shadow and diff reset values, and the release latency of two edges."""
    for c in range(4096):
        assert decode(c) == decode_slow(c)
    assert tuple(decode(c) for c in RESET_CODES) == RESET_BITS

    tb = Bench(dut, "reset_state")
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.clk.value = 0
    await Timer(5, "ns")
    await tb.set_rst(0)  # no clock running at all
    for k in range(4):
        assert int(tb.b[k].value) == RESET_BITS[k], f"DAC{k} reset bits"
        assert int(tb.code[k].value) == RESET_CODES[k], f"DAC{k} reset code"
        assert str(tb.valid[k].value) == "1"
    assert tb.dut_cnt() == 0
    assert str(dut.uio_oe.value) == "00000000" and str(dut.uio_out.value) == "00000000"

    tb.start_clock()
    await FallingEdge(dut.clk)
    # clock running with rst_n low and commands on the bus: nothing moves
    for w in (word(UPDATE, 0, 0x123), word(CONFIG, 0, 0), word(WRITE, 2, 0xFFF), word(UPDATE, 3, 0)):
        await tb.send(w)
        assert tb.dut_codes() == RESET_CODES and tb.dut_cnt() == 0

    # Release latency: rst_n rises 40 ns into the low phase. The word sampled
    # at the first edge after the release is ignored; the one sampled at the
    # second edge is executed on the third.
    await tb.send(NOPW, rst_event=(40, 1))  # E0 samples this NOP
    e0 = tb.edges
    await tb.send(word(UPDATE, 0, 0x111))  # E1 samples this word: executed at E2
    await tb.send(word(UPDATE, 0, 0x222))  # executed at E3
    assert tb.updates_seen() == [e0 + 2], f"first update must be on edge E0+2, saw {tb.updates_seen()}"
    await tb.send(NOPW)
    assert tb.dut_cnt() == 2
    assert tb.dut_codes() == (0x222, FULL - 0x222, SHADOW_RESET, FULL - SHADOW_RESET)

    # Now the same with the very first command right at E0: it must be ignored
    await tb.set_rst(0)
    await tb.send(word(UPDATE, 0, 0x333), rst_event=(150, 1))  # released in the high phase
    await tb.send(word(UPDATE, 0, 0x444))  # E0: ignored
    e0 = tb.edges
    await tb.send(word(UPDATE, 0, 0x555))  # E1: executed at E2
    await tb.send(NOPW)
    assert tb.dut_cnt() == 1 and tb.dut_codes()[0] == 0x555
    assert tb.updates_seen(since=e0) == [e0 + 2]

    # Shadow and diff reset values (three short resets; (a) and (b) write
    # shadow[1] and shadow[0], so the next reset must clear them)
    s = SHADOW_RESET
    # (a) diff = 1 and shadow[0], shadow[2] at their reset value: update writing shadow[1]
    await tb.power_on_reset()
    await tb.send(word(UPDATE, 1, 0x5A5))
    await tb.send(NOPW)
    assert tb.dut_codes() == RESET_CODES and tb.dut_cnt() == 1
    # (b) four-channel update writing shadow[0]: shows shadow[1..3] reset values
    await tb.power_on_reset()
    await tb.send(word(CONFIG, 0, 0))
    await tb.send(word(UPDATE, 0, 0x001))
    await tb.send(NOPW)
    assert tb.dut_codes() == (0x001, s, s, s)
    # (c) four-channel update writing shadow[3]: shows shadow[0] reset value
    await tb.power_on_reset()
    await tb.send(word(CONFIG, 0, 0))
    await tb.send(word(UPDATE, 3, 0x001))
    await tb.send(NOPW)
    assert tb.dut_codes() == (s, s, s, 0x001)
    dut._log.info("reset state: bits, codes, counter, shadows, diff and release latency OK")


# ----------------------------------------------------------------------------
# 2. Double buffer


@cocotb.test()
async def test_double_buffer(dut):
    """Writes without update change no active register; an update changes all
    four on the same clock edge (checked per edge and per sim time step)."""
    tb = Bench(dut, "double_buffer")
    rng = tb.rng
    await tb.power_on_reset()
    tb.start_change_watch()
    expected_update_edges = []

    # Four-channel mode, so that all four shadows are visible
    await tb.send(word(CONFIG, 0, 0))
    cur = list(tb.dut_codes())
    for _trial in range(60):
        new = []
        for k in range(4):
            v = rng.randrange(4096)
            while v == cur[k]:
                v = rng.randrange(4096)
            new.append(v)
        order = [0, 1, 2, 3]
        rng.shuffle(order)
        last = order[-1]
        # shadow writes, some of them twice (the last write wins), random gaps
        for a in order[:-1]:
            for _ in range(rng.randint(0, 2)):
                await tb.send(NOPW)
            if rng.random() < 0.3:
                await tb.send(word(WRITE, a, rng.randrange(4096)))
            await tb.send(word(WRITE, a, new[a]))
            assert list(tb.dut_codes()) == cur, "a shadow write changed an active register"
        # a stray write to the shadow that the update word writes again
        if rng.random() < 0.5:
            await tb.send(word(WRITE, last, rng.randrange(4096)))
        for _ in range(rng.randint(0, 3)):
            await tb.send(NOPW)
            assert list(tb.dut_codes()) == cur
        await tb.send(word(UPDATE, last, new[last]))  # sampled on edge e
        e = tb.edges
        assert list(tb.dut_codes()) == cur, "DACs changed before the update edge"
        await tb.send(NOPW)  # executed on edge e + 1
        assert list(tb.dut_codes()) == new, "update did not load all four shadows"
        expected_update_edges.append(e + 1)
        cur = new

    # Diff mode: I write, gap, Q write with update
    await tb.send(word(CONFIG, 0, 1))
    for _trial in range(40):
        while True:
            i, q = rng.randrange(4096), rng.randrange(4096)
            if i != cur[0] and q != cur[2]:
                break
        await tb.send(word(WRITE, 0, i))
        for _ in range(rng.randint(0, 3)):
            await tb.send(NOPW)
            assert list(tb.dut_codes()) == cur
        await tb.send(word(UPDATE, 2, q))
        e = tb.edges
        assert list(tb.dut_codes()) == cur
        await tb.send(NOPW)
        cur = [i, FULL - i, q, FULL - q]
        assert list(tb.dut_codes()) == cur
        expected_update_edges.append(e + 1)

    # Same-edge check at sim-time resolution: each DAC changes exactly on the
    # update edges (every trial changes all four codes), and nowhere else.
    max_delay = 0.0
    for k in range(4):
        edges_k, d = tb.change_edges(k)
        max_delay = max(max_delay, d)
        assert edges_k == expected_update_edges, f"DAC{k} changed on edges {edges_k[:8]}..."
    times = [sorted(set(tb.changes[k])) for k in range(4)]
    assert times[0] == times[1] == times[2] == times[3], "DACs changed at different times"
    assert tb.updates_seen() == expected_update_edges
    dut._log.info(
        f"double buffer: {len(expected_update_edges)} updates, all four DACs changed in the same "
        f"time step, {max_delay:.3f} ns after the clock edge; no change on shadow writes"
    )


# ----------------------------------------------------------------------------
# 3. Differential mode


@cocotb.test()
async def test_diff_mode(dut):
    """diff = 1: DAC1 = 4095 - DAC0 and DAC3 = 4095 - DAC2 for many codes,
    including the major transitions; writes to shadow[1]/[3] have no effect."""
    tb = Bench(dut, "diff_mode")
    rng = tb.rng
    await tb.power_on_reset()  # diff = 1 after reset
    special = [0, 1, 2, 4094, 4095, 2047, 2048]
    for m in range(1, 32):
        special += [128 * m - 1, 128 * m]
    pairs = [(s, special[-1 - j]) for j, s in enumerate(special)]
    pairs += [(rng.randrange(4096), rng.randrange(4096)) for _ in range(1500)]
    for i, q in pairs:
        if rng.random() < 0.2:
            await tb.send(word(WRITE, rng.choice((1, 3)), rng.randrange(4096)))
        await tb.send(word(WRITE, 0, i))
        if rng.random() < 0.2:
            await tb.send(NOPW)
        await tb.send(word(UPDATE, 2, q))
        await tb.send(NOPW)
        c = tb.dut_codes()
        assert c == (i, FULL - i, q, FULL - q), f"diff codes {c} for I={i} Q={q}"
        assert c[0] + c[1] == FULL and c[2] + c[3] == FULL
        for k in range(4):
            assert int(tb.b[k].value) == decode(c[k])
    dut._log.info(f"diff mode: {len(pairs)} I/Q pairs, complements exact, all thermometer codes valid")


# ----------------------------------------------------------------------------
# 4. Four-channel mode and back


@cocotb.test()
async def test_four_channel_mode(dut):
    """cfg[0] = 0: DAC k = shadow[k]. Switching mode changes nothing until the
    next update; shadows keep their values across mode changes."""
    tb = Bench(dut, "four_channel")
    rng = tb.rng
    await tb.power_on_reset()
    await tb.send(word(CONFIG, 0, 0))
    await tb.send(NOPW)
    assert tb.dut_codes() == RESET_CODES, "a config write must not touch the DACs"
    sh = [SHADOW_RESET] * 4
    for _ in range(400):
        vals = [rng.randrange(4096) for _ in range(4)]
        order = [0, 1, 2, 3]
        rng.shuffle(order)
        for a in order[:-1]:
            await tb.send(word(WRITE, a, vals[a]))
        await tb.send(word(UPDATE, order[-1], vals[order[-1]]))
        await tb.send(NOPW)
        sh = vals
        assert list(tb.dut_codes()) == vals, f"four-channel codes {tb.dut_codes()} != {vals}"

    # back to diff: the config write alone changes nothing
    before = tb.dut_codes()
    await tb.send(word(CONFIG, 0, 1))
    await tb.send(NOPW)
    assert tb.dut_codes() == before
    # update writing shadow[1]: diff mapping from the four-channel shadow[0], [2]
    x = rng.randrange(4096)
    await tb.send(word(UPDATE, 1, x))
    await tb.send(NOPW)
    assert tb.dut_codes() == (sh[0], FULL - sh[0], sh[2], FULL - sh[2])
    sh[1] = x
    # diff streaming
    for _ in range(100):
        i, q = rng.randrange(4096), rng.randrange(4096)
        await tb.send_all([word(WRITE, 0, i), word(UPDATE, 2, q), NOPW])
        sh[0], sh[2] = i, q
        assert tb.dut_codes() == (i, FULL - i, q, FULL - q)
    # back to four-channel: shadow[1] (written in diff mode) and shadow[3]
    # (untouched since the four-channel phase) come back
    await tb.send(word(CONFIG, 0, 0))
    y = rng.randrange(4096)
    await tb.send(word(UPDATE, 0, y))
    await tb.send(NOPW)
    sh[0] = y
    assert list(tb.dut_codes()) == sh, f"{tb.dut_codes()} != {sh}"
    # random mode changes mixed with traffic (reference model checks every edge)
    for _ in range(300):
        r = rng.random()
        if r < 0.1:
            await tb.send(word(CONFIG, 0, rng.randrange(2)))
        elif r < 0.6:
            await tb.send(word(WRITE, rng.randrange(4), rng.randrange(4096)))
        elif r < 0.9:
            await tb.send(word(UPDATE, rng.randrange(4), rng.randrange(4096)))
        else:
            await tb.send(NOPW)
    dut._log.info("four-channel mode and mode switching OK")


# ----------------------------------------------------------------------------
# 5. All 4096 codes through the DAC model


@cocotb.test()
async def test_all_codes(dut):
    """Every DAC receives all 4096 codes, in diff and in four-channel mode;
    each decodes back through the model with valid_therm = 1."""
    tb = Bench(dut, "all_codes")
    await tb.power_on_reset()
    seen = [[set(), set()] for _ in range(4)]  # [diff, four-channel]

    def verify(expected, mode):
        for k in range(4):
            bv = int(tb.b[k].value)
            assert bv == decode_slow(expected[k]), f"DAC{k} bits for code {expected[k]}"
            assert int(tb.code[k].value) == expected[k]
            assert str(tb.valid[k].value) == "1"
            m = expected[k] >> 7
            assert bin(bv & 0x7FFFFFFF).count("1") == m
            seen[k][mode].add(expected[k])

    for c in range(4096):  # diff mode
        q = (c + 2048) % 4096
        await tb.send_all([word(WRITE, 0, c), word(UPDATE, 2, q), NOPW])
        verify((c, FULL - c, q, FULL - q), 0)

    await tb.send(word(CONFIG, 0, 0))  # four-channel mode
    for c in range(4096):
        v = [(c + 1024 * k) % 4096 for k in range(4)]
        await tb.send_all(
            [word(WRITE, 0, v[0]), word(WRITE, 1, v[1]), word(WRITE, 2, v[2]), word(UPDATE, 3, v[3]), NOPW]
        )
        verify(v, 1)
    for k in range(4):
        for mode in (0, 1):
            assert len(seen[k][mode]) == 4096, f"DAC{k} mode {mode}: {len(seen[k][mode])} codes"
    dut._log.info("all codes: 4 DACs x 4096 codes x 2 modes decode back exactly, valid_therm = 1")


# ----------------------------------------------------------------------------
# 6. Full-rate streaming


@cocotb.test()
async def test_streaming_sine(dut):
    """Back-to-back words on every clock: 2000 complex samples of a 200 kHz
    sine at 2.5 MS/s (5 MHz clock). Every update gives exactly the expected
    four codes, on the expected edge; no update lost or duplicated; the
    counter is right across its wraps."""
    tb = Bench(dut, "streaming")
    await tb.power_on_reset()
    tb.start_change_watch()
    samples = sine_samples(N_STREAM)
    words = stream_words(samples)
    first = tb.edges + 1  # edge that samples the first word
    cnt0 = tb.dut_cnt()
    assert cnt0 == 0
    await tb.send_all(words)
    await tb.send(NOPW)
    await tb.send(NOPW)

    ups = tb.updates_seen(since=first)
    assert len(ups) == N_STREAM, f"{len(ups)} updates seen for {N_STREAM} samples"
    # the Q word of sample n is sampled on edge first + 2n + 1, the DACs load on the next edge
    expected_edges = [first + 2 * n + 2 for n in range(N_STREAM)]
    assert ups == expected_edges, "updates not on the expected edges"
    by_edge = {t[0]: t for t in tb.trace}
    for n, e in enumerate(ups):
        i, q = samples[n]
        _e, _w, _r, _u, cnt, codes = by_edge[e]
        assert codes == (i, FULL - i, q, FULL - q), f"sample {n}: {codes} != {(i, FULL - i, q, FULL - q)}"
        assert cnt == (n + 1) % 256, f"sample {n}: counter {cnt}"
        # nothing changes on the edge between two updates
        assert by_edge[e + 1][5] == codes and by_edge[e + 1][4] == cnt
    wraps = N_STREAM // 256
    # DAC bits change only on update edges, and on every update edge where the code changes
    max_delay = 0.0
    for k in range(4):
        edges_k, d = tb.change_edges(k)
        max_delay = max(max_delay, d)
        exp_k = []
        prev = RESET_CODES[k]
        for n, e in enumerate(ups):
            ck = by_edge[e][5][k]
            if ck != prev:
                exp_k.append(e)
            prev = ck
        assert edges_k == exp_k, f"DAC{k}: changes on unexpected edges"

    # what the ideal DACs would play (differential, in LSB of one DAC)
    vi = [by_edge[e][5][0] - by_edge[e][5][1] for e in ups]
    vq = [by_edge[e][5][2] - by_edge[e][5][3] for e in ups]
    a_i, hd_i = tone_analysis(vi)
    a_q, hd_q = tone_analysis(vq)
    worst = max(max(hd_i.values()), max(hd_q.values()))
    dut._log.info(
        f"streaming: {N_STREAM} samples, {len(ups)} updates, every 2nd edge, counter wrapped {wraps} times; "
        f"DAC bits change {max_delay:.3f} ns after the edge ({NETLIST})"
    )
    dut._log.info(
        f"simulated ({NETLIST}, ideal DAC levels, 12-bit codes): differential fundamental "
        f"I {a_i:.1f} LSB, Q {a_q:.1f} LSB peak; HD2..HD5 I "
        + ", ".join(f"{hd_i[h]:.1f}" for h in range(2, 6))
        + " dBc; Q "
        + ", ".join(f"{hd_q[h]:.1f}" for h in range(2, 6))
        + f" dBc; worst {worst:.1f} dBc"
    )
    assert worst < -70, "harmonics above the 12-bit quantisation level: wrong sample stream"


# ----------------------------------------------------------------------------
# 7. NOP and reserved configuration bits


@cocotb.test()
async def test_nop_and_reserved_cfg(dut):
    """cmd 00 does nothing whatever its payload; the reserved bits of a config
    word (addr, data[11:1]) have no effect."""
    tb = Bench(dut, "nop_reserved")
    rng = tb.rng
    await tb.power_on_reset()

    # (a) NOPs with random payload, in four-channel mode and in diff mode
    for mode in (0, 1):
        await tb.send(word(CONFIG, 0, mode))
        sh = [rng.randrange(4096) for _ in range(4)]
        await tb.send_all([word(WRITE, 0, sh[0]), word(WRITE, 1, sh[1]), word(WRITE, 2, sh[2])])
        await tb.send(word(UPDATE, 3, sh[3]))
        await tb.send(NOPW)
        codes, cnt = tb.dut_codes(), tb.dut_cnt()
        for _ in range(600):
            await tb.send(rng.randrange(1 << 14))  # cmd = 00, random addr and data
            assert tb.dut_codes() == codes and tb.dut_cnt() == cnt, "a NOP changed the outputs"
        # shadows untouched by the NOPs: an update rewriting shadow[3] with
        # its own value shows the four stored shadows
        await tb.send(word(UPDATE, 3, sh[3]))
        await tb.send(NOPW)
        if mode == 0:
            assert list(tb.dut_codes()) == sh
        else:
            assert tb.dut_codes() == (sh[0], FULL - sh[0], sh[2], FULL - sh[2])
        assert tb.dut_cnt() == (cnt + 1) % 256

    # (b) the same random traffic twice from reset: once with clean config
    # words, once with random reserved bits. The output traces must match.
    seq = []
    for _ in range(1500):
        r = rng.random()
        if r < 0.08:
            seq.append(("cfg", rng.randrange(2)))
        elif r < 0.55:
            seq.append(("w", word(WRITE, rng.randrange(4), rng.randrange(4096))))
        elif r < 0.9:
            seq.append(("w", word(UPDATE, rng.randrange(4), rng.randrange(4096))))
        else:
            seq.append(("w", NOPW))
    traces = []
    for dirty in (False, True):
        await tb.power_on_reset()
        start = len(tb.trace)
        for kind, v in seq:
            if kind == "cfg":
                if dirty:
                    junk_addr = rng.randrange(4)
                    junk_data = (rng.randrange(1 << 11) << 1) | v
                    await tb.send(word(CONFIG, junk_addr, junk_data))
                else:
                    await tb.send(word(CONFIG, 0, v))
            else:
                await tb.send(v)
        await tb.send(NOPW)
        traces.append([(t[4], t[5]) for t in tb.trace[start:]])
    assert traces[0] == traces[1], "reserved config bits changed the behaviour"
    n_cfg = sum(1 for kind, _ in seq if kind == "cfg")
    dut._log.info(f"NOP and reserved bits: 1200 random NOPs, {n_cfg} config words with random reserved bits: no effect")


# ----------------------------------------------------------------------------
# 8. Reset in the middle of streaming


@cocotb.test()
async def test_reset_mid_stream(dut):
    """rst_n asserted at a random point of a full-rate stream: the outputs go
    to the reset state at once and stay there while words keep coming; after
    the release (also at a random point) the first word executed is the one
    sampled on the second edge, the counter restarts from 0, and the stream
    plays correctly again."""
    tb = Bench(dut, "reset_mid")
    rng = tb.rng
    await tb.power_on_reset()
    samples = sine_samples(12000, phase0=3)
    words = stream_words(samples)
    p = 0  # next word index

    def t_event():
        return rng.randint(10, 90) if rng.random() < 0.5 else rng.randint(110, 190)

    for trial in range(10):
        # stream for a while
        for _ in range(2 * rng.randint(30, 300) + rng.randint(0, 1)):
            await tb.send(words[p])
            p += 1
        # assert rst_n during the next word (low or high phase)
        await tb.send(words[p], rst_event=(t_event(), 0))
        p += 1
        assert tb.dut_codes() == RESET_CODES and tb.dut_cnt() == 0
        for k in range(4):
            assert int(tb.b[k].value) == RESET_BITS[k]
        # words keep coming while reset is held
        for _ in range(rng.randint(1, 8)):
            await tb.send(words[p])
            p += 1
            assert tb.dut_codes() == RESET_CODES and tb.dut_cnt() == 0
        # release during the next word
        t_rel = t_event()
        await tb.send(words[p], rst_event=(t_rel, 1))
        p += 1
        # E0 = first rising edge with rst_n high
        e0 = tb.edges + 1 if t_rel > HALF_NS else tb.edges
        for _ in range(2 * rng.randint(40, 200)):
            await tb.send(words[p])
            p += 1
        # independent prediction of the first update after the release:
        # edge e >= E0 + 2 executes the word sampled on edge e - 1
        by_edge = {t[0]: t for t in tb.trace}
        e = e0 + 2
        while by_edge[e - 1][1] >> 14 != UPDATE:
            e += 1
        first_up = e
        ups = tb.updates_seen(since=e0 - 1)
        assert ups and ups[0] == first_up, f"trial {trial}: first update on edge {ups[:1]}, expected {first_up}"
        # the I word before it counts only if it was sampled on E1 or later
        w_i = by_edge[first_up - 2][1]
        i_exp = (w_i & 0xFFF) if (first_up - 2 >= e0 + 1 and w_i >> 14 == WRITE) else SHADOW_RESET
        q_exp = by_edge[first_up - 1][1] & 0xFFF
        assert by_edge[first_up][5] == (i_exp, FULL - i_exp, q_exp, FULL - q_exp)
        assert by_edge[first_up][4] == 1
        # later updates: every second edge, counter +1, codes from the stream
        for n, u in enumerate(ups):
            assert u == first_up + 2 * n
            assert by_edge[u][4] == (n + 1) % 256
            if n > 0:
                wi, wq = by_edge[u - 2][1], by_edge[u - 1][1]
                ii, qq = wi & 0xFFF, wq & 0xFFF
                assert by_edge[u][5] == (ii, FULL - ii, qq, FULL - qq)
    dut._log.info("reset mid-stream: 10 random assert/release points, behaviour exact every edge")


# ----------------------------------------------------------------------------
# 9. DAC bits right after reset


@cocotb.test()
async def test_reset_dac_bits(dut):
    """The four 38-bit DAC inputs right after a reset, against values written
    out by hand. Before the reset, traffic leaves other codes on all four DACs
    and in all four shadows, with diff = 0. Then the bits are read: at once
    when rst_n falls; while rst_n is held with commands on the bus; after the
    release and two NOPs; after a diff-mode update that rewrites the unused
    shadow[3] with its reset value (shows diff = 1); after a configuration
    write to four-channel mode with no update (the bits stay); after a
    four-channel update that rewrites shadow[1] with its reset value (all four
    DACs = decode(shadow reset value)). Last, after a second reset, the
    power-down words of docs/info.md bring all four DACs to code 0."""
    tb = Bench(dut, "reset_dac_bits")
    s = SHADOW_RESET
    # By hand, {ladder b[37:31], thermometer b[30:0]}:
    four_channel_bits = (0x00_0000_0000,) * 4  # decode(0): no bit set
    zero_bits = (0x00_0000_0000,) * 4

    def expect(exp, codes, where):
        got = tuple(int(tb.b[k].value) for k in range(4))
        assert got == exp, (
            f"{where}: DAC bits {', '.join(f'{g:010x}' for g in got)}, "
            f"expected {', '.join(f'{e:010x}' for e in exp)}"
        )
        assert tb.dut_codes() == codes, f"{where}: DAC codes {tb.dut_codes()}, expected {codes}"
        for k in range(4):
            assert str(tb.valid[k].value) == "1", f"{where}: DAC{k} valid_therm"

    await tb.power_on_reset()
    # traffic: other codes on all four DACs and in all four shadows, diff = 0
    others = (0x9A5, 0x35A, 0x6C3, 0xC3C)
    await tb.send_all(
        [word(CONFIG, 0, 0), word(WRITE, 0, others[0]), word(WRITE, 1, others[1]),
         word(WRITE, 2, others[2]), word(UPDATE, 3, others[3]), NOPW]
    )
    expect(tuple(decode(c) for c in others), others, "before the reset")

    # (1) rst_n falls between two clock edges: the reset bits at once
    await tb.set_rst(0)
    expect(RESET_BITS, RESET_CODES, "1 ns after rst_n fell")
    assert tb.dut_cnt() == 0
    # (2) rst_n held, commands on the bus: nothing moves
    for w in (word(UPDATE, 0, 0x123), word(CONFIG, 0, 0), word(UPDATE, 2, 0xFFF)):
        await tb.send(w)
        expect(RESET_BITS, RESET_CODES, "rst_n held")
    # (3) release, then two NOPs (the word sampled at the first edge is ignored)
    await tb.set_rst(1)
    await tb.send_all([NOPW, NOPW])
    expect(RESET_BITS, RESET_CODES, "after the release and two NOPs")
    # (4) diff = 1 after reset: an update that rewrites shadow[3] (unused in
    # diff mode) with its reset value reloads the same bits. With diff = 0 it
    # would load (s, s, s, s) instead.
    await tb.send_all([word(UPDATE, 3, s), NOPW])
    expect(RESET_BITS, RESET_CODES, "after a diff-mode update")
    assert tb.dut_cnt() == 1
    # (5) four-channel mode without loading new values: the config write alone
    # changes no DAC bit
    await tb.send_all([word(CONFIG, 0, 0), NOPW, NOPW])
    expect(RESET_BITS, RESET_CODES, "after switching to four-channel mode")
    # (6) a four-channel update that rewrites shadow[1] with its reset value:
    # all four DACs show the shadow reset value
    await tb.send_all([word(UPDATE, 1, s), NOPW])
    expect(four_channel_bits, (s, s, s, s), "after a four-channel update")
    assert tb.dut_cnt() == 2

    # (7) second reset (clock running), then the power-down words of docs/info.md
    await tb.power_on_reset()
    expect(RESET_BITS, RESET_CODES, "after the second reset")
    await tb.send_all(list(POWER_DOWN) + [NOPW])
    expect(zero_bits, (0, 0, 0, 0), "after the power-down words")
    assert tb.dut_cnt() == 1
    dut._log.info(
        f"reset DAC bits ({RESET_NOTE}): DAC0..3 = "
        + ", ".join(f"{b:010x}" for b in RESET_BITS)
        + f" (codes {', '.join(str(c) for c in RESET_CODES)}) at once on rst_n, while held, after the "
        f"release, after a diff-mode update and after a config write to four-channel mode; "
        f"four-channel update: {s:#05x} on all four; power-down words: all four at code 0"
    )
