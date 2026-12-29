`default_nettype none
`timescale 1ns / 1ps

/*
 * cocotb testbench wrapper for PolyWave 2 (Tiny Tapeout style).
 * It instantiates the top level; the four pw2_dac instances inside it are
 * the behavioural models from src/pw2_dac_model.v (simulation only).
 * test.py reads user_project.u_dacK.{b, code, valid_therm} for K = 0..3.
 *
 * Waveforms: run "make WAVES=1" (cocotb writes sim_build/rtl/tb.fst).
 */
module tb ();

  // Inputs driven by test.py
  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_in;

  // Outputs
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] ua;  // analog pins: the DAC models leave them at 'z

  // Supplies (plain ports on this analog top, in RTL and at gate level)
  wire VDPWR = 1'b1;
  wire VGND  = 1'b0;

  tt_um_odgrip_polywave2 user_project (
      .VDPWR  (VDPWR),
      .VGND   (VGND),
      .ui_in  (ui_in),    // dedicated inputs
      .uo_out (uo_out),   // dedicated outputs
      .uio_in (uio_in),   // IOs: input path
      .uio_out(uio_out),  // IOs: output path
      .uio_oe (uio_oe),   // IOs: enable path (active high: 0 = input, 1 = output)
      .ua     (ua),       // analog pins
      .ena    (ena),      // enable: goes high when the design is selected
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // not reset
  );

endmodule

`default_nettype wire
