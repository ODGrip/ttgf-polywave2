![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg)

# PolyWave 2

A quadrature baseband source for [Tiny Tapeout](https://tinytapeout.com) on
GF180MCU, shuttle TTGF27a, analog 1x2 tile, top module
`tt_um_odgrip_polywave2`. Four 12-bit DACs drive `ua[0..3]` as I+, I-, Q+ and
Q-. A microcontroller loads them over a 16-bit bus, up to 2.5 MS/s of I/Q
samples at a 5 MHz clock (calculated).

**[Read the datasheet page](docs/info.md)**: how it works, how to test it,
external hardware, results and limits.

## Before you use it

- After reset send at least one NOP: the first bus word is ignored.
- Every `ua` pin in use needs a high-impedance buffer. At most 0.67 mA of
  continuous current per pin (estimated), no 1 kohm load, no short.
- No capacitor on the `ua` pins. Filter after the buffer.

## Status

The layout is finished. **All numbers are simulated or estimated; nothing has
been measured on silicon.**

| Item | Simulated result |
| ---- | ---------------- |
| INL, 0 to 85 C, ideal supply, no mismatch | up to 1.26 LSB for one DAC, 0.16 LSB of the pair for a complementary pair |
| SINAD of a 200 kHz I/Q tone, I channel, supply path included | 75.7 dB typical, 73.8 dB in the worst case |
| SINAD of a real tone on a single channel, supply path included | 61.5 dB typical |
| Every code step goes up, one DAC | 97.8 % of the DACs or more |
| The same, all four DACs of a chip | 91.6 to 93.6 % of the chips |
| The same, complementary pair | 99.99 % or more |

The last three rows assume a resistor mismatch A_R of 2 %um, which has not
been measured.

## Files

| Folder | Content |
| ------ | ------- |
| `src/` | Verilog of the logic, black box and simulation model of the DAC |
| `gds/`, `lef/` | final layout and its abstract |
| `test/` | cocotb tests and the gate-level netlist of the final layout |
| `docs/` | datasheet page and its images |

## Run the tests

You need Icarus Verilog and the packages in `test/requirements.txt`.

```bash
cd test
make
make COCOTB_TEST_MODULES=test_verify SIM_BUILD=sim_build/verify
```

For the gate-level netlist, set `PDK_ROOT` to an installed GF180MCU PDK and
add `GATES=yes`:

```bash
make GATES=yes
make GATES=yes COCOTB_TEST_MODULES=test_verify SIM_BUILD=sim_build/gl_verify
```

The tests cover the logic only. The DACs are replaced by a simple model.

## License

[Apache-2.0](LICENSE). Copyright 2026 Riccardo Pellegrini.
