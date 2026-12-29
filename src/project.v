/*
 * Copyright (c) 2026 Riccardo Pellegrini
 * SPDX-License-Identifier: Apache-2.0
 *
 * PolyWave 2: quadrature baseband source for an external QSE.
 * Four 12-bit segmented DACs (5 thermometer MSBs + 7-bit R-2R ladder) on
 * ua[0..3], loaded over a 16-bit double-buffered bus on ui_in/uio_in.
 *
 *   ui_in[7:0]   data[7:0]
 *   uio_in[3:0]  data[11:8]
 *   uio_in[5:4]  addr[1:0]
 *   uio_in[7:6]  cmd[1:0]   (00 nop, 01 write, 10 write + update, 11 config)
 *   uo_out[7:0]  update counter
 *   ua[0..3]     DAC0..DAC3 = I+, I-, Q+, Q- in differential mode
 *   ua[7:4]      not connected
 *
 * pw2_core holds all the digital logic (see pw2_core.v). pw2_dac is the
 * analog DAC macro: a black box for synthesis (pw2_dac_bb.v) and a
 * behavioural model for simulation only (pw2_dac_model.v).
 */

`default_nettype none

module tt_um_odgrip_polywave2 (
    input  wire       VDPWR,    // 3.3 V digital supply, also the DAC full scale
    input  wire       VGND,
    input  wire [7:0] ui_in,    // dedicated inputs
    output wire [7:0] uo_out,   // dedicated outputs
    input  wire [7:0] uio_in,   // IOs: input path
    output wire [7:0] uio_out,  // IOs: output path
    output wire [7:0] uio_oe,   // IOs: enable path (active high: 0 = input, 1 = output)
    inout  wire [7:0] ua,       // analog pins
    input  wire       ena,      // goes high when the design is selected (ignored)
    input  wire       clk,
    input  wire       rst_n     // active low
);

    wire [37:0] dac0_b;
    wire [37:0] dac1_b;
    wire [37:0] dac2_b;
    wire [37:0] dac3_b;

    pw2_core u_core (
        .clk    (clk),
        .rst_n  (rst_n),
        .ui_in  (ui_in),
        .uio_in (uio_in),
        .uo_out (uo_out),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .dac0_b (dac0_b),
        .dac1_b (dac1_b),
        .dac2_b (dac2_b),
        .dac3_b (dac3_b)
    );

    pw2_dac u_dac0 (.b(dac0_b), .out(ua[0]), .VDD(VDPWR), .VSS(VGND));
    pw2_dac u_dac1 (.b(dac1_b), .out(ua[1]), .VDD(VDPWR), .VSS(VGND));
    pw2_dac u_dac2 (.b(dac2_b), .out(ua[2]), .VDD(VDPWR), .VSS(VGND));
    pw2_dac u_dac3 (.b(dac3_b), .out(ua[3]), .VDD(VDPWR), .VSS(VGND));

    // ena is not used; ua[7:4] are left unconnected.
    wire _unused = &{ena, 1'b0};

endmodule

`default_nettype wire
