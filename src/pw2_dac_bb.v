/*
 * Copyright (c) 2026 Riccardo Pellegrini
 * SPDX-License-Identifier: Apache-2.0
 *
 * pw2_dac black box: the port list of the analog DAC macro, for synthesis
 * and place and route. The macro itself is custom layout (GDS/LEF).
 *
 *   b[30:0]   thermometer elements 0..30 (active high)
 *   b[37:31]  ladder bits 0..6 (b[31] = LSB, b[37] = MSB)
 *   out       analog output (design Rout = R/32, about 625 ohm, estimated)
 *   VDD, VSS  3.3 V supply (= VDPWR) and ground (= VGND)
 *
 * Do not compile this file together with pw2_dac_model.v (same module name).
 */

`default_nettype none

/* verilator lint_off UNUSEDSIGNAL */
(* blackbox *)
module pw2_dac (
    input  wire [37:0] b,
    inout  wire        out,
    input  wire        VDD,
    input  wire        VSS
);
endmodule
/* verilator lint_on UNUSEDSIGNAL */

`default_nettype wire
