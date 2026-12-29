<!---
PolyWave 2 datasheet page for Tiny Tapeout.
-->

## How it works

PolyWave 2 is a quadrature baseband source. Four 12-bit DACs drive `ua[0..3]`
as I+, I-, Q+ and Q-. A microcontroller, for example the RP2350 on the Tiny
Tapeout demo board, loads them over a 16-bit bus. The outputs are meant for an
external quadrature modulator. The chip makes no waveform of its own: every
sample comes from the bus.

**All results on this page are simulated or estimated. Nothing has been
measured on silicon.**

![PolyWave 2 tile](pw2_tile_r40.png)

*The 1x2 tile, 346.64 x 325.36 um: logic at the top, the four DACs below.*

Each DAC switches 31 equal resistors with its top 5 bits and an R-2R ladder
with its low 7 bits. The output is `VDPWR x code / 4096`, so VDPWR (3.3 V) is
the reference. The output resistance is about 643 ohm (simulated).

On every rising edge of `clk` the chip samples the bus word
`{uio_in[7:0], ui_in[7:0]} = {CMD[1:0], ADDR[1:0], D[11:0]}`. It executes the
word on the next rising edge.

| CMD | Action |
| --- | ------ |
| 00 | No operation (NOP) |
| 01 | `shadow[ADDR] <= D` |
| 10 | `shadow[ADDR] <= D`, then all four DACs load together. `uo_out` counts up by one |
| 11 | `diff <= D[0]`, used from the next update on |

| `diff` | `ua[0]` | `ua[1]` | `ua[2]` | `ua[3]` |
| ------ | ------- | ------- | ------- | ------- |
| 1 (after reset) | shadow0 | 4095 - shadow0 | shadow2 | 4095 - shadow2 |
| 0 | shadow0 | shadow1 | shadow2 | shadow3 |

In differential mode one I/Q sample takes two words: `0x4000 + I`, then
`0xA000 + Q`. At a 5 MHz clock that is 2.5 MS/s (calculated).

**Reset.** `rst_n` low sets all shadows to 0 and `diff` to 1, so `ua[0]` and
`ua[2]` go to 0 V, `ua[1]` and `ua[3]` to full scale. **After releasing
`rst_n`, send at least one NOP, better two: the first word is ignored.**

## How to test

You need the demo board and a voltmeter. For tones you also need the buffers
described below and a spectrum analyser or a good ADC.

1. Select the project, let the RP2350 drive all `uio` pins, and start `clk`
   (1 kHz is enough for DC tests; 5 MHz is nominal). Change the bus pins on
   the falling edge of `clk`.
2. Pulse `rst_n` low, then send two NOPs (`0x0000`). `uo_out` reads 0.
3. **DC levels.** Send `0xC000`, `0x4000`, `0x5555`, `0x6AAA`, `0xBFFF`, then
   a NOP. This turns `diff` off and sets codes 0, 1365, 2730 and 4095. Expect
   about 0, 1.100, 2.199 and 3.299 V at VDPWR = 3.300 V (calculated, ideal).
4. **Differential mode.** Send `0xC001`, `0x4000 + c`, `0xA000 + c`, NOP.
   `ua[0] + ua[1]` stays at about VDPWR for any code c.
5. **Tone.** Stream cosine codes to I and sine codes to Q, two words per
   sample, with DMA and PIO. End every burst with a NOP: the last word is
   executed one clock later.
6. **Power down.** Send `0xC000`, `0x4000`, `0x5000`, `0x6000`, `0xB000`, NOP:
   all outputs go to 0 V.

The clock may stop at any time; the outputs keep their values.

## External hardware

- **A high-impedance buffer on every `ua` pin in use is mandatory**, for
  example a rail-to-rail op-amp follower close to the pin.
- **At most 0.67 mA of continuous current per `ua` pin** (estimated:
  electromigration margin of 3 at 125 C). 1 kohm loads, and shorts to ground
  or to a supply, are forbidden.
- **No capacitor on the `ua` pin.** The analog switch of the Tiny Tapeout chip
  is in series, and its resistance changes with the signal. A filter capacitor
  there causes distortion. Put the reconstruction filter after the buffer.
- The first image of a 200 kHz tone at 2.5 MS/s is at 2.3 MHz, 21 dB below the
  tone (simulated), so the filter must cut well below 2.5 MHz.
- Noise on the 3.3 V supply appears at the outputs.

### Main results

All simulated on netlists extracted from the layout, without load. "Ideal
supply" means no resistance in the supply path. The ranges cover 0 to 85 C,
3.0 to 3.6 V, five process corners and three metal corners, without resistor
mismatch. LSB of the pair: 1 LSB of the pair is 2 LSB of one DAC.

| Item | Result | Supply |
| ---- | ------ | ------ |
| DNL, one DAC | -0.04 to +0.04 LSB | ideal |
| INL, one DAC | -0.93 to +1.26 LSB | ideal |
| INL, complementary pair | within 0.16 LSB of the pair | ideal |
| SINAD of a 200 kHz I/Q tone, 0.9 of full scale | I 75.8 dB or more, Q 72.3 dB or more | ideal |
| The same tone on I, supply path included | 75.7 dB typical, 73.8 dB in the worst case | real, partly estimated |
| Supply current, worst case | about 8.2 mA (logic part estimated) | ideal |

**Yield: chance that every code step goes up.** Monte Carlo simulation, ideal
supply, -40 to 125 C: 225 cases for one DAC, 16 for four DACs and for the
pair. It **assumes** a resistor mismatch A_R of 2 %um: the PDK
gives no value and it has not been measured.

| Use | Monotonic |
| --- | --------- |
| One DAC | 97.8 % or more |
| **All four DACs of a chip, each used alone** | **91.6 to 93.6 %** |
| **Complementary pair (differential mode)** | **99.99 % or more** |

![Simulated spectra of the 200 kHz tone](pw2_sine_spectra.png)

*Simulated I/Q tone, 27 C, 3.3 V, 10 pF per pin, ideal supply. Top: I and Q at
the sample instants. Bottom: the I waveform with its images. Black marks:
ideal 12-bit codes.*

### Known limits

- **Signals on a single channel.** The four DACs share the supply path. A real
  200 kHz tone on I alone, with Q constant, reaches a SINAD of only **61.5 dB**
  (simulated, typical), 55 dB in the worst case. With I and Q in quadrature
  the total current is almost constant and this limit disappears. So drive Q
  with the quadrature tone even if you do not use it.
- **One DAC used alone** has step errors up to +0.24 LSB with the real supply
  path (simulated, typical), against 0.014 LSB with an ideal one.
- **Resistor mismatch is an assumption.** With A_R at 2 %um, 12 simulated chips
  gave an I SINAD of 70 to 76 dB. If A_R is above about 2.2 %um, the worst
  case yield of one DAC falls below 95 % (simulated).
- The supply path was modelled on an earlier Tiny Tapeout GF180 chip. The tile
  position on this shuttle is not known yet.
