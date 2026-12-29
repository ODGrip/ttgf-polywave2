# SPDX-FileCopyrightText: © 2026 Riccardo Pellegrini
# SPDX-License-Identifier: Apache-2.0
"""Independent verification tests for PolyWave 2 (tt_um_odgrip_polywave2).

Written independently of test.py: own reference
model (from the bus protocol), own bench, own clock.

The bench drives the clock by hand, so a test can change the period, stop
the clock, put random junk on ui_in/uio_in everywhere except a short window
around the rising edge, toggle ena, and move rst_n at any point that is at
least 2 ns away from a clock edge. In every clock period it compares the
four 38-bit DAC inputs (user_project.u_dacK.b), uo_out, uio_out and uio_oe
with the model three times: just before the rising edge, 1 ns after it and
1 ns before the falling edge; and 1 ns after every rst_n fall. A value-change
monitor on the four DAC buses and uo_out checks that they change only on
rising edges or on a reset assertion, and that no bit toggles twice in one
time step (no glitch).

Model of the reset release (see docs/info.md): after rst_n
rises, the first rising edge only sets the synchroniser and the core runs
from the second edge on; the first word executed is the one sampled on that
second edge.

Run (inside the GF180 container, from test/):
  PATH=../.venv/bin:$PATH make ICARUS_BIN_DIR=/usr/local/bin \
    COCOTB_TEST_MODULES=test_verify SIM_BUILD=sim_build/verify \
    COCOTB_RESULTS_FILE=sim_build/verify/results.xml
Environment: PW2_SEED (random seed), PW2V_SCALE (scales the random run
lengths, default 1).

Reset values: shadows 0, the same for the RTL
and for every netlist. See SHADOW_RST below.
"""

import os
import random
import zlib

import cocotb
from cocotb.simtime import get_sim_time
from cocotb.triggers import Timer, ValueChange

SEED = int(os.environ.get("PW2_SEED", "20261221"))
SCALE = float(os.environ.get("PW2V_SCALE", "1"))
NETLIST = os.environ.get("PW2_NETLIST", "RTL")

NOP, WR, UPD, CFG = 0, 1, 2, 3
FULL = 0xFFF


def scaled(n):
    return max(1, int(n * SCALE))


def w16(cmd, addr, data):
    """Bus word {cmd[1:0], addr[1:0], data[11:0]} = {uio_in, ui_in}."""
    return ((cmd & 3) << 14) | ((addr & 3) << 12) | (data & 0xFFF)


NOPW = w16(NOP, 0, 0)


# ---------------------------------------------------------------------------
# Reference model, written from the definition


def contract_bits(code):
    """Bit by bit: m = c[11:7]; b[k] = (m > k) for k = 0..30;
    b[31+j] = c[j] for j = 0..6."""
    m = (code >> 7) & 0x1F
    v = 0
    for k in range(31):
        if m > k:
            v |= 1 << k
    for j in range(7):
        if (code >> j) & 1:
            v |= 1 << (31 + j)
    return v


BITS = [contract_bits(c) for c in range(4096)]

# Reset values: shadows 0, diff 1. By hand: decode(0) = no bit
# set; decode(0xFFF) = 31 thermometer bits, ladder 127.
SHADOW_RST = 0x000
RST_EVEN, RST_ODD = 0x0, (0x7F << 31) | 0x7FFFFFFF
RST_CODES = (SHADOW_RST, FULL - SHADOW_RST, SHADOW_RST, FULL - SHADOW_RST)
RST_BITS = [RST_EVEN, RST_ODD, RST_EVEN, RST_ODD]  # DAC0, DAC1, DAC2, DAC3
assert BITS[RST_CODES[0]] == RST_EVEN and BITS[RST_CODES[1]] == RST_ODD
RST_NOTE = "reset values: shadows 0"


def bits_to_code(v):
    """Inverse of contract_bits. Fails if b[30:0] is not 0..01..1."""
    t = v & 0x7FFFFFFF
    m = bin(t).count("1")
    if t != (1 << m) - 1:
        raise AssertionError(f"b[30:0] = {t:031b} is not a thermometer code")
    return (m << 7) | ((v >> 31) & 0x7F)


class Core:
    """Bus protocol: shadows, diff (cfg[0]), active registers, update counter."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.shadow = [SHADOW_RST] * 4
        self.diff = 1
        self.act = list(RST_BITS)
        self.count = 0

    def execute(self, word):
        """Execute one registered word. Returns True on an update."""
        cmd, addr, data = (word >> 14) & 3, (word >> 12) & 3, word & 0xFFF
        if cmd == WR:
            self.shadow[addr] = data
        elif cmd == UPD:
            self.shadow[addr] = data  # the update sees the word just written
            s = self.shadow
            if self.diff:
                codes = (s[0], FULL - s[0], s[2], FULL - s[2])
            else:
                codes = (s[0], s[1], s[2], s[3])
            self.act = [BITS[c] for c in codes]  # all four on the same edge
            self.count = (self.count + 1) & 0xFF
            return True
        elif cmd == CFG:
            self.diff = data & 1  # cfg[7:1] reserved, no function
        return False


class Pipe:
    """Input register (loads on every edge, also in reset) and the reset
    release synchroniser around Core."""

    def __init__(self):
        self.core = Core()
        self.din = None
        self.edges_since_release = 0

    def assert_reset(self):
        self.edges_since_release = 0
        self.core.reset()

    def edge(self, rst_n, pins):
        upd = False
        if rst_n == 0:
            self.assert_reset()
        else:
            if self.edges_since_release >= 2:
                assert self.din is not None, "model would execute an unknown word"
                upd = self.core.execute(self.din)
            self.edges_since_release = min(self.edges_since_release + 1, 2)
        self.din = pins
        return upd


# ---------------------------------------------------------------------------
# Bench


class Rig:
    def __init__(self, dut, name):
        self.dut = dut
        self.name = name
        u = dut.user_project
        self.bsig = [getattr(u, f"u_dac{k}").b for k in range(4)]
        self.pipe = Pipe()
        self.rng = random.Random(SEED ^ zlib.crc32(("verify/" + name).encode()))
        self.rst = None
        self.pins = None
        self.random_ena = False
        self.edge_t = []
        self.rst_fall_t = []
        self.upd_edges = []  # (time, [DAC k changed])
        self.upd_modes = [0, 0]  # updates in four-channel / diff mode
        self.n_checks = 0
        self.n_resets = 0
        self.mon = None
        dut._log.info(f"{name}: seed {SEED}, scale {SCALE}, netlist {NETLIST}, {RST_NOTE}")

    @property
    def core(self):
        return self.pipe.core

    # ---- pins

    def set_pins(self, w):
        self.pins = w & 0xFFFF
        self.dut.ui_in.value = w & 0xFF
        self.dut.uio_in.value = (w >> 8) & 0xFF
        if self.random_ena:
            self.dut.ena.value = self.rng.getrandbits(1)

    def drive_rst(self, level):
        self.dut.rst_n.value = level
        self.rst = level
        if level == 0:
            self.pipe.assert_reset()
            self.rst_fall_t.append(get_sim_time("ns"))
            self.n_resets += 1

    # ---- observation

    def read_bits(self):
        out = []
        for k, s in enumerate(self.bsig):
            v = s.value
            if not v.is_resolvable:
                raise AssertionError(f"[{self.name}] t = {get_sim_time('ns')} ns: DAC{k} bits = {v}")
            out.append(int(v))
        return out

    def codes(self):
        return tuple(bits_to_code(b) for b in self.read_bits())

    def check(self, tag):
        bits = self.read_bits()
        c = self.core
        errs = []
        for k in range(4):
            try:
                code = bits_to_code(bits[k])
            except AssertionError as e:
                errs.append(f"DAC{k}: {e}")
                continue
            if bits[k] != c.act[k]:
                errs.append(f"DAC{k} code {code} (bits {bits[k]:010x}), model {bits_to_code(c.act[k])}")
        uo = self.dut.uo_out.value
        if not uo.is_resolvable or int(uo) != c.count:
            errs.append(f"uo_out {uo}, model {c.count}")
        for nm in ("uio_out", "uio_oe"):
            if str(getattr(self.dut, nm).value) != "00000000":
                errs.append(f"{nm} = {getattr(self.dut, nm).value}")
        if errs:
            raise AssertionError(f"[{self.name}] t = {get_sim_time('ns')} ns ({tag}): " + "; ".join(errs))
        self.n_checks += 1

    # ---- timing

    async def _run_events(self, ev, t_end):
        ev.sort(key=lambda e: (e[0], e[1]))
        now = 0
        upd = False
        for t, _prio, kind, arg in ev:
            if t > now:
                await Timer(t - now, "ns")
                now = t
            if kind == "pins":
                self.set_pins(arg)
            elif kind == "rst":
                self.drive_rst(arg)
            elif kind == "check":
                self.check(arg)
            elif kind == "rise":
                self.check("just before the rising edge")
                self.dut.clk.value = 1
                t_edge = get_sim_time("ns")
                self.edge_t.append(t_edge)
                before = list(self.core.act)
                upd = self.pipe.edge(self.rst, self.pins)
                if upd:
                    self.upd_edges.append((t_edge, [before[k] != self.core.act[k] for k in range(4)]))
                    self.upd_modes[self.core.diff] += 1
            elif kind == "fall":
                self.dut.clk.value = 0
        if t_end > now:
            await Timer(t_end - now, "ns")
        return upd

    def _rst_events(self, rst, ok):
        ev = []
        for t, level in rst:
            assert ok(t), f"rst_n event at {t} ns is too close to a clock edge"
            ev.append((t, 0, "rst", level))
            if level == 0:
                ev.append((t + 1, 5, "check", "1 ns after rst_n fell"))
        return ev

    async def cycle(self, w, t_low=100, t_high=100, junk=False, setup=None, hold=None, rst=()):
        """One clock period, from just after a falling edge to the next one.
        Word w is on the pins at the rising edge (t_low). With junk=True the
        pins carry random values except from (edge - setup) to (edge + hold).
        rst: (offset_ns, level) pairs, at least 2 ns from both clock edges."""
        T = t_low + t_high
        ev = []
        if junk:
            s = setup if setup is not None else self.rng.randint(1, t_low - 2)
            h = hold if hold is not None else self.rng.randint(1, t_high - 2)
            ev.append((1, 0, "pins", self.rng.getrandbits(16)))
            ev.append((t_low - s, 1, "pins", w))
            ev.append((t_low + h, 3, "pins", self.rng.getrandbits(16)))
        else:
            ev.append((1, 1, "pins", w))
        ev.append((t_low, 2, "rise", None))
        ev.append((t_low + 1, 4, "check", "1 ns after the rising edge"))
        ev.append((T - 1, 4, "check", "1 ns before the falling edge"))
        ev.append((T, 9, "fall", None))
        ev += self._rst_events(rst, lambda t: 2 <= t <= t_low - 2 or t_low + 2 <= t <= T - 2)
        return await self._run_events(ev, T)

    async def pause(self, t_total, rst=()):
        """Clock stopped (low) for t_total ns, random junk on the pins."""
        ev = [(self.rng.randint(1, t_total - 1), 1, "pins", self.rng.getrandbits(16)) for _ in range(3)]
        ev.append((t_total, 8, "check", "end of a clock pause"))
        ev += self._rst_events(rst, lambda t: 2 <= t <= t_total - 2)
        await self._run_events(ev, t_total)

    async def run(self, words, **kw):
        n = 0
        for w in words:
            n += bool(await self.cycle(w, **kw))
        return n

    # ---- reset helpers

    async def start(self):
        """Reset with the clock stopped (async assert), a few junk cycles in
        reset, release in the low phase; then NOPs until the core runs."""
        d = self.dut
        d.clk.value = 0
        d.ena.value = 1
        self.set_pins(self.rng.getrandbits(16))
        self.drive_rst(0)
        await Timer(5, "ns")
        self.check("rst_n low, clock stopped")
        assert self.read_bits() == RST_BITS
        for _ in range(3):
            await self.cycle(self.rng.getrandbits(16), junk=True)
        await self.cycle(w16(UPD, 0, 0x5A5), rst=[(40, 1)])  # E0: sampled word ignored
        await self.run([NOPW, NOPW])

    async def reset_pulse(self, held=2):
        """rst_n low during the next cycle (random phase), held for `held`
        more cycles of junk commands, released in the low phase of the cycle
        after. The edge of that last cycle is E0: its word (an update with
        junk data) must be ignored. The next cycle's word is executed."""
        t_as = self.rng.choice([self.rng.randint(2, 98), self.rng.randint(102, 198)])
        await self.cycle(self.rng.getrandbits(16), rst=[(t_as, 0)])
        for _ in range(held):
            await self.cycle(self.rng.getrandbits(16), junk=True)
        await self.cycle(w16(UPD, self.rng.randrange(4), self.rng.getrandbits(12)),
                         rst=[(self.rng.randint(2, 98), 1)])
        assert self.read_bits() == RST_BITS and int(self.dut.uo_out.value) == 0

    # ---- value-change monitor

    def start_monitor(self):
        self.mon = {}
        self.mon_t0 = get_sim_time("ns")
        sigs = [(f"DAC{k}", self.bsig[k]) for k in range(4)] + [("uo_out", self.dut.uo_out)]
        for nm, s in sigs:
            self.mon[nm] = []
            cocotb.start_soon(self._watch(nm, s))

    async def _watch(self, nm, sig):
        last = int(sig.value)
        while True:
            await ValueChange(sig)
            v = sig.value
            new = int(v) if v.is_resolvable else None
            self.mon[nm].append((get_sim_time("ns"), last, new))
            if new is not None:
                last = new

    def check_monitor(self):
        allowed = set(self.edge_t) | set(self.rst_fall_t)
        bad, n_steps = [], 0
        times = {}
        for nm, evs in self.mon.items():
            by_t = {}
            for t, old, new in evs:
                by_t.setdefault(t, []).append((old, new))
            times[nm] = set(by_t)
            for t, seq in by_t.items():
                n_steps += 1
                if t not in allowed:
                    bad.append(f"{nm} changed at {t} ns: not a rising edge, not a reset assertion")
                acc = 0
                for old, new in seq:
                    if new is None:
                        bad.append(f"{nm} went X/Z at {t} ns")
                        break
                    flips = old ^ new
                    if acc & flips:
                        bad.append(f"{nm}: a bit toggled twice at {t} ns (glitch)")
                    acc |= flips
        for t, changed in self.upd_edges:
            if t <= self.mon_t0:
                continue  # before the monitor started
            for k in range(4):
                if changed[k] and t not in times[f"DAC{k}"]:
                    bad.append(f"DAC{k} did not change on the update edge at {t} ns")
        assert not bad, f"[{self.name}] " + "; ".join(bad[:8])
        return n_steps


def random_word(rng, weights):
    cmd = rng.choices((NOP, WR, UPD, CFG), weights=weights)[0]
    return w16(cmd, rng.getrandbits(2), rng.getrandbits(12))


# ---------------------------------------------------------------------------
# 1. Reset values, and the first update after a reset with no prior writes


@cocotb.test()
async def test_v_reset_and_first_update(dut):
    """Exact reset bits (clock stopped); nothing moves while rst_n is held;
    first command after the release is an update with no prior writes, in
    diff and in four-channel mode (expected values worked out by hand)."""
    r = Rig(dut, "reset_first_update")
    d = dut
    d.clk.value = 0
    d.ena.value = 0
    r.set_pins(0xFFFF)
    r.drive_rst(0)
    await Timer(3, "ns")
    assert r.read_bits() == RST_BITS, [hex(b) for b in r.read_bits()]
    assert r.codes() == RST_CODES
    assert int(d.uo_out.value) == 0
    assert str(d.uio_out.value) == "00000000" and str(d.uio_oe.value) == "00000000"
    for _ in range(25):  # clock running, rst_n low, random commands
        await r.cycle(r.rng.getrandbits(16), junk=True)
        assert r.read_bits() == RST_BITS and int(d.uo_out.value) == 0

    a = r.rng.getrandbits(12)
    s, c = SHADOW_RST, FULL - SHADOW_RST  # shadow reset value and its complement
    scenarios = [
        # (words executed right after the release, expected codes, expected count)
        ([w16(UPD, 1, a)], (s, c, s, c), 1),
        ([w16(UPD, 3, a)], (s, c, s, c), 1),
        ([w16(UPD, 0, 0x123)], (0x123, 0xEDC, s, c), 1),
        ([w16(UPD, 2, 0xABC)], (s, c, 0xABC, 0x543), 1),
        ([w16(UPD, 0, 0x000)], (0x000, 0xFFF, s, c), 1),
        ([w16(UPD, 0, 0xFFF)], (0xFFF, 0x000, s, c), 1),
        ([w16(CFG, 2, 0x0FE), w16(UPD, 1, 0x321)], (s, 0x321, s, s), 1),
        ([w16(CFG, 1, 0x000), w16(UPD, 3, 0x001)], (s, s, s, 0x001), 1),
        ([w16(CFG, 0, 0xF00), w16(UPD, 0, 0xFFF)], (0xFFF, s, s, s), 1),
        ([w16(CFG, 3, 0xFFF), w16(UPD, 0, 0x000)], (0x000, 0xFFF, s, c), 1),
        ([w16(UPD, 0, 0x001), w16(UPD, 2, 0xFFE)], (0x001, 0xFFE, 0xFFE, 0x001), 2),
        ([w16(WR, 1, 0x111), w16(WR, 3, 0x333), w16(UPD, 2, 0x222)], (s, c, 0x222, 0xDDD), 1),
        ([w16(CFG, 0, 0), w16(UPD, 0, 1), w16(UPD, 1, 2), w16(UPD, 2, 3), w16(UPD, 3, 4)], (1, 2, 3, 4), 4),
        # power-down words of docs/info.md: four-channel mode, all four codes 0
        ([0xC000, 0x4000, 0x5000, 0x6000, 0xB000], (0, 0, 0, 0), 1),
    ]
    for words, expect, n_upd in scenarios:
        await r.reset_pulse(held=r.rng.randint(0, 3))
        await r.run(words + [NOPW])
        got = r.codes()
        assert got == expect, f"after {[hex(w) for w in words]}: codes {got}, expected {expect}"
        assert int(d.uo_out.value) == n_upd
    dut._log.info(f"reset values exact; {len(scenarios)} first-update scenarios OK; {r.n_checks} checks")


# ---------------------------------------------------------------------------
# 2. Random command streams against the model


@cocotb.test()
async def test_v_random_streams(dut):
    """Long random command streams (all four commands, random addr and data,
    random reserved bits in config words, so diff toggles mid-stream), one
    word on every clock, junk on the pins between sampling windows, random
    ena. Model-checked three times per clock; value-change monitor."""
    r = Rig(dut, "random_streams")
    r.random_ena = True
    rng = r.rng
    await r.start()
    r.start_monitor()
    segments = [
        ("uniform", (1, 1, 1, 1), scaled(6000)),
        ("update-heavy", (1, 2, 6, 1), scaled(4000)),
        ("write-heavy", (1, 6, 2, 1), scaled(4000)),
        ("streaming + random config/addr 1,3", None, scaled(6000)),
    ]
    total = 0
    for name, weights, n in segments:
        if weights is not None:
            words = [random_word(rng, weights) for _ in range(n)]
        else:
            words = []
            while len(words) < n:
                if rng.random() < 0.8:
                    words += [w16(WR, 0, rng.getrandbits(12)), w16(UPD, 2, rng.getrandbits(12))]
                else:
                    words.append(random_word(rng, (1, 2, 1, 2)))
        for w in words:
            await r.cycle(w, junk=rng.random() < 0.5)
        total += len(words)
    await r.run([NOPW, NOPW])
    steps = r.check_monitor()
    dut._log.info(
        f"random streams: {total} words, {len(r.upd_edges)} updates "
        f"({r.upd_modes[1]} diff, {r.upd_modes[0]} four-channel), {r.n_checks} checks, "
        f"{steps} output change steps, all on clock edges, no glitch"
    )
    assert r.upd_modes[0] > scaled(100) and r.upd_modes[1] > scaled(100)


# ---------------------------------------------------------------------------
# 3. Consecutive updates


@cocotb.test()
async def test_v_consecutive_updates(dut):
    """Back-to-back updates on every clock (random addresses), in diff and in
    four-channel mode: every edge loads all four DACs, the counter steps on
    every edge and wraps; final codes worked out by hand from the stream."""
    r = Rig(dut, "consecutive_updates")
    rng = r.rng
    await r.start()
    r.start_monitor()
    n = scaled(300) if SCALE < 1 else 300
    sh = [SHADOW_RST] * 4  # shadows after reset
    cnt = 0
    for mode in (1, 0, 1):
        if mode == 0:
            await r.cycle(w16(CFG, rng.randrange(4), 0xFFE))  # diff = 0, reserved bits set
        elif cnt:
            await r.cycle(w16(CFG, rng.randrange(4), 0x001))
        words = [w16(UPD, rng.randrange(4), rng.getrandbits(12)) for _ in range(n)]
        e_first = len(r.edge_t) + 2  # index of the edge executing words[0]
        await r.run(words + [NOPW])
        for w in words:
            sh[(w >> 12) & 3] = w & 0xFFF
        cnt = (cnt + n) & 0xFF
        exp = (sh[0], FULL - sh[0], sh[2], FULL - sh[2]) if mode else tuple(sh)
        assert r.codes() == exp, f"mode {mode}: {r.codes()} != {exp}"
        assert int(dut.uo_out.value) == cnt
        # the counter changed on each of the n consecutive edges
        up_t = r.edge_t[e_first - 1:e_first - 1 + n]
        uo_t = {t for t, _o, _n in r.mon["uo_out"]}
        assert all(t in uo_t for t in up_t), "uo_out did not step on every update edge"
    # same address, updates on every clock: the last data wins on each edge
    await r.cycle(w16(CFG, 0, 0))
    for _ in range(scaled(50)):
        x = rng.getrandbits(12)
        await r.run([w16(UPD, 3, x), w16(UPD, 3, x ^ 0xFFF)])
    await r.run([NOPW])
    assert r.codes()[3] == x ^ 0xFFF
    steps = r.check_monitor()
    dut._log.info(f"consecutive updates: 3 x {n} back-to-back updates + 100 on one address OK; "
                  f"counter {int(dut.uo_out.value)}; {steps} change steps on edges only")


# ---------------------------------------------------------------------------
# 4. Configuration changed in the middle of a stream


@cocotb.test()
async def test_v_cfg_toggle_mid_stream(dut):
    """Config words between the I and Q words, right before and right after
    an update: the mode used is the one in force when the update executes;
    a config write alone never moves a DAC (hand-computed cases), then a
    stream with config words at random places (model)."""
    r = Rig(dut, "cfg_toggle")
    rng = r.rng
    await r.start()
    A, B = 0x0AA, 0x0BB
    await r.run([w16(WR, 1, A), w16(WR, 3, B)])  # diff = 1: no effect on the DACs
    await r.run([w16(WR, 0, 0x100), w16(UPD, 2, 0x200), NOPW])
    assert r.codes() == (0x100, 0xEFF, 0x200, 0xDFF)
    # S1: I, cfg 0, Q+update: four-channel update with shadow[1] = A, shadow[3] = B
    await r.run([w16(WR, 0, 0x300), w16(CFG, 2, 0x7F0), w16(UPD, 2, 0x400), NOPW])
    assert r.codes() == (0x300, A, 0x400, B), r.codes()
    # S2: I, cfg 1, Q+update: diff again
    await r.run([w16(WR, 0, 0x500), w16(CFG, 1, 0xFF1), w16(UPD, 2, 0x600), NOPW])
    assert r.codes() == (0x500, 0xAFF, 0x600, 0x9FF), r.codes()
    # S3: update, then cfg 0 on the very next clock: no DAC moves until the next update
    await r.run([w16(WR, 0, 0x700), w16(UPD, 2, 0x800), w16(CFG, 0, 0x000)])
    for _ in range(5):
        await r.cycle(NOPW)
        assert r.codes() == (0x700, 0x8FF, 0x800, 0x7FF)
    await r.run([w16(UPD, 1, 0x0C1), NOPW])
    assert r.codes() == (0x700, 0x0C1, 0x800, B), r.codes()
    # S4: cfg 1 then update with nothing else: complements of shadow[0] and shadow[2]
    await r.run([w16(CFG, 3, 0x001), NOPW])
    assert r.codes() == (0x700, 0x0C1, 0x800, B), "a config write moved a DAC"
    await r.run([w16(UPD, 3, 0x0D3), NOPW])
    assert r.codes() == (0x700, 0x8FF, 0x800, 0x7FF), r.codes()
    # S5: alternate config words and updates on every clock
    await r.run([w16(UPD, 0, 0x010), w16(CFG, 0, 0), w16(UPD, 1, 0x020), w16(CFG, 0, 1),
                 w16(UPD, 2, 0x030), w16(CFG, 0, 0), w16(UPD, 3, 0x040), NOPW])
    assert r.codes() == (0x010, 0x020, 0x030, 0x040), r.codes()
    # S6: stream with config words at random places (model-checked every clock)
    r.start_monitor()
    toggles = 0
    for _ in range(scaled(1500)):
        seq = [w16(WR, 0, rng.getrandbits(12)), w16(UPD, 2, rng.getrandbits(12))]
        if rng.random() < 0.3:
            seq.insert(rng.randrange(3), w16(CFG, rng.randrange(4), rng.getrandbits(12)))
            toggles += 1
        if rng.random() < 0.1:
            seq.insert(rng.randrange(len(seq) + 1), w16(rng.choice((WR, UPD)), rng.choice((1, 3)),
                                                         rng.getrandbits(12)))
        await r.run(seq, junk=rng.random() < 0.3)
    await r.run([NOPW])
    steps = r.check_monitor()
    dut._log.info(f"cfg toggles: 6 hand-computed cases OK; stream with {toggles} random config words, "
                  f"{r.upd_modes[1]} diff and {r.upd_modes[0]} four-channel updates; {steps} change steps")


# ---------------------------------------------------------------------------
# 5. Diff mode ignores shadow[1] and shadow[3]


@cocotb.test()
async def test_v_diff_ignores_addr13(dut):
    """diff = 1: writes and updates to addr 1 and 3 never affect DAC1/DAC3:
    DAC1 = 4095 - DAC0 and DAC3 = 4095 - DAC2 after every clock. The values
    written to shadow[1]/[3] in diff mode come back in four-channel mode."""
    r = Rig(dut, "diff_addr13")
    rng = r.rng
    await r.start()
    last = {1: SHADOW_RST, 3: SHADOW_RST}
    i = q = None

    def addr13_words(n):
        out = []
        for _ in range(n):
            a, x = rng.choice((1, 3)), rng.getrandbits(12)
            out.append(w16(rng.choice((WR, UPD)), a, x))
            last[a] = x  # generation order = execution order
        return out

    for _ in range(scaled(600)):
        i, q = rng.getrandbits(12), rng.getrandbits(12)
        # addr 1/3 words before the I word and between I and Q (also updates)
        block = addr13_words(rng.randint(1, 3)) + [w16(WR, 0, i)]
        block += addr13_words(rng.randint(0, 2)) + [w16(UPD, 2, q), NOPW]
        for w in block:
            await r.cycle(w, junk=rng.random() < 0.3)
            c = r.codes()
            assert c[1] == FULL - c[0] and c[3] == FULL - c[2], f"diff complement broken: {c}"
        assert r.codes() == (i, FULL - i, q, FULL - q)
    await r.run([w16(CFG, 0, 0), w16(UPD, 0, 0x5A5), NOPW])
    assert r.codes() == (0x5A5, last[1], q, last[3]), (r.codes(), last)
    dut._log.info(f"diff mode: addr 1/3 traffic never reached DAC1/DAC3; four-channel shows "
                  f"shadow[1] = {last[1]:#05x}, shadow[3] = {last[3]:#05x} written in diff mode")


# ---------------------------------------------------------------------------
# 6. Reset in the middle of a stream


@cocotb.test()
async def test_v_reset_mid_stream(dut):
    """Random reset patterns during streaming and random traffic: short
    pulses with no clock edge inside (low or high phase), pulses over one or
    many edges, release 2 ns before or after an edge, reset while the clock
    is stopped. Model-checked; reset values 1 ns after every rst_n fall;
    after a release diff = 1 and all shadows at their reset value
    (hand-computed)."""
    r = Rig(dut, "reset_mid")
    rng = r.rng
    await r.start()
    r.start_monitor()
    patterns = ["pulse_low", "pulse_high", "low_to_high", "multi", "near_edge_before",
                "near_edge_after", "paused"]
    used = {p: 0 for p in patterns}
    for trial in range(scaled(56)):
        # traffic: stream pairs, config words (so diff may be 0), random words
        for _ in range(rng.randint(5, 120)):
            x = rng.random()
            if x < 0.6:
                await r.run([w16(WR, 0, rng.getrandbits(12)), w16(UPD, 2, rng.getrandbits(12))])
            elif x < 0.75:
                await r.cycle(w16(CFG, rng.randrange(4), rng.getrandbits(12)))
            else:
                await r.cycle(random_word(rng, (1, 2, 2, 0)), junk=True)
        p = patterns[trial % len(patterns)]
        used[p] += 1
        w = random_word(rng, (1, 1, 3, 1))
        if p == "pulse_low":
            t1 = rng.randint(2, 90)
            await r.cycle(w, rst=[(t1, 0), (rng.randint(t1 + 2, 98), 1)])
        elif p == "pulse_high":
            t1 = rng.randint(102, 190)
            await r.cycle(w, rst=[(t1, 0), (rng.randint(t1 + 2, 198), 1)])
        elif p == "low_to_high":
            await r.cycle(w, rst=[(rng.randint(2, 98), 0), (rng.randint(102, 198), 1)])
        elif p == "multi":
            await r.cycle(w, rst=[(rng.choice((rng.randint(2, 98), rng.randint(102, 198))), 0)])
            for _ in range(rng.randint(0, 6)):
                await r.cycle(random_word(rng, (1, 1, 3, 1)), junk=True)
            await r.cycle(random_word(rng, (1, 1, 3, 1)), rst=[(rng.choice((rng.randint(2, 98),
                                                                            rng.randint(102, 198))), 1)])
        elif p == "near_edge_before":
            await r.cycle(w, rst=[(50, 0)])
            await r.cycle(random_word(rng, (1, 1, 3, 1)), rst=[(98, 1)])  # 2 ns before the edge
        elif p == "near_edge_after":
            await r.cycle(w, rst=[(50, 0)])
            await r.cycle(random_word(rng, (1, 1, 3, 1)), rst=[(102, 1)])  # 2 ns after the edge
        elif p == "paused":
            await r.pause(rng.randint(500, 3000), rst=[(100, 0), (rng.randint(200, 400), 1)])
        # every pattern ends with rst_n high; diff = 1 and shadows at their reset value again
        if trial % 2 == 0:
            i, q = rng.getrandbits(12), rng.getrandbits(12)
            await r.run([NOPW, NOPW, w16(WR, 0, i), w16(UPD, 2, q), NOPW])
            assert r.codes() == (i, FULL - i, q, FULL - q), f"{p}: diff not 1 after reset"
        else:
            x = rng.getrandbits(12)
            await r.run([NOPW, NOPW, w16(CFG, 0, 0), w16(UPD, 3, x), NOPW])
            s = SHADOW_RST
            assert r.codes() == (s, s, s, x), f"{p}: shadows not {s:#05x} after reset"
        assert int(dut.uo_out.value) == 1
    steps = r.check_monitor()
    dut._log.info(f"reset mid-stream: {r.n_resets} resets, patterns {used}; {r.n_checks} checks; "
                  f"{steps} change steps, all on edges or reset assertions")


# ---------------------------------------------------------------------------
# 7. Inputs sampled only at the rising edge; irregular clock with pauses


@cocotb.test()
async def test_v_edge_sampling_irregular_clock(dut):
    """Junk on the pins everywhere except 1-3 ns around the rising edge; the
    clock period changes every cycle (8 ns to 600 ns) and sometimes stops
    for microseconds. Outputs follow the model and change only on edges."""
    r = Rig(dut, "edge_sampling")
    r.random_ena = True
    rng = r.rng
    await r.start()
    r.start_monitor()
    n_pause = 0
    for _ in range(scaled(5000)):
        t_low = rng.choice((rng.randint(4, 12), rng.randint(13, 300)))
        t_high = rng.choice((rng.randint(4, 12), rng.randint(13, 300)))
        tight = rng.random() < 0.5
        await r.cycle(random_word(rng, (1, 2, 2, 1)), t_low=t_low, t_high=t_high, junk=True,
                      setup=rng.randint(1, min(3, t_low - 2)) if tight else None,
                      hold=rng.randint(1, min(3, t_high - 2)) if tight else None)
        if rng.random() < 0.01:
            await r.pause(rng.randint(1000, 5000))
            n_pause += 1
    await r.run([NOPW, NOPW])
    steps = r.check_monitor()
    dut._log.info(f"edge sampling: {len(r.edge_t)} edges, {n_pause} clock pauses, "
                  f"{len(r.upd_edges)} updates, {r.n_checks} checks, {steps} change steps on edges only")
