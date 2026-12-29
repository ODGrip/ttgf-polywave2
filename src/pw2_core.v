/*
 * Copyright (c) 2026 Riccardo Pellegrini
 * SPDX-License-Identifier: Apache-2.0
 *
 * pw2_core: all the digital logic of PolyWave 2 (tt_um_odgrip_polywave2).
 *
 * Load bus. On every rising edge of clk the 16 input pins are registered:
 *
 *     din <= {uio_in[7:0], ui_in[7:0]} = {cmd[1:0], addr[1:0], data[11:0]}
 *
 * and the word captured on the previous edge is executed:
 *
 *     cmd 00  no operation (addr and data ignored)
 *     cmd 01  shadow[addr] <= data
 *     cmd 10  shadow[addr] <= data and update: the four active registers load
 *             together on this same edge, from the shadows including the word
 *             just written
 *     cmd 11  configuration write: diff <= data[0]
 *             (addr and data[11:1] are reserved and ignored)
 *
 * Channel mapping, applied when an update loads the active registers:
 *
 *     diff = 1 (after reset):  DAC0 = shadow[0]   DAC1 = 4095 - shadow[0]
 *                              DAC2 = shadow[2]   DAC3 = 4095 - shadow[2]
 *     diff = 0:                DAC k = shadow[k], k = 0..3
 *
 * A configuration write does not touch the DACs. The new mode is used from
 * the next update on.
 *
 * Active registers. Each DAC has one 38-bit register that holds its decoded
 * bits. For a 12-bit code c:
 *
 *     m = c[11:7]
 *     b[k]    = (m > k)  for k = 0..30   (31 thermometer elements)
 *     b[31+j] = c[j]     for j = 0..6    (7-bit ladder, b[31] = LSB)
 *
 * The DAC driver inputs come straight from these flops, so no decoder glitch
 * reaches the DACs, and all 152 bits change on the same clock edge.
 *
 * Note: in diff mode DAC1 gets decode(4095 - c). Its thermometer bits are
 * the DAC0 bits inverted AND reversed (b1[k] = ~b0[30-k]); its ladder bits
 * are the DAC0 ladder bits inverted. Both DACs always hold a valid
 * thermometer code.
 *
 * Streaming (diff mode): one complex sample = two back-to-back words,
 * {01, 0, I} then {10, 2, Q}. With words W1, W2 on the pins at rising edges
 * E1, E2, the DACs and uo_out change on edge E3.
 *
 * uo_out counts updates (8 bits, wraps at 256). uio is input only.
 *
 * Reset. rst_n is active low. Asserting it clears the core at once, without
 * a clock (asynchronous assert). The release is synchronised to clk by two
 * flops: the word sampled at the first rising edge after rst_n goes high is
 * ignored, the word sampled at the second edge is the first one executed.
 * After reset: shadows = 12'h000, diff = 1, DAC0/DAC2 = decode(12'h000)
 * (all 38 bits 0), DAC1/DAC3 = decode(12'hFFF) (all 38 bits 1), uo_out = 0.
 * So after reset the four DACs draw almost no current.
 */

`default_nettype none

module pw2_core (
    input  wire        clk,
    input  wire        rst_n,    // active low: asynchronous assert, synchronised release
    input  wire [7:0]  ui_in,    // word bits  7:0 = data[7:0]
    input  wire [7:0]  uio_in,   // word bits 15:8 = {cmd[1:0], addr[1:0], data[11:8]}
    output wire [7:0]  uo_out,   // update counter
    output wire [7:0]  uio_out,  // unused, driven low
    output wire [7:0]  uio_oe,   // all uio pins are inputs
    output reg  [37:0] dac0_b,   // active registers, straight to the DAC drivers
    output reg  [37:0] dac1_b,
    output reg  [37:0] dac2_b,
    output reg  [37:0] dac3_b
);

    // ------------------------------------------------------------------
    // Constants

    localparam [1:0]  CMD_WRITE  = 2'b01;   // shadow write
    localparam [1:0]  CMD_UPDATE = 2'b10;   // shadow write and update
    localparam [1:0]  CMD_CONFIG = 2'b11;   // configuration write

    localparam [11:0] SHADOW_RESET = 12'h000;
    // Reset values of the active registers, {ladder b[37:31], thermometer b[30:0]}:
    // decode(12'h000): m = 0, ladder 0 (DAC0/DAC2 after reset)
    localparam [37:0] BITS_000 = {7'h00, 31'h0000_0000};
    // decode(12'hFFF) = decode(4095 - 0): m = 31, ladder 127 (DAC1/DAC3 after reset)
    localparam [37:0] BITS_FFF = {7'h7F, 31'h7FFF_FFFF};

    // Decode: 12-bit code -> 38 DAC bits.
    function [37:0] dac_bits;
        input [11:0] code;
        integer k;
        begin
            for (k = 0; k < 31; k = k + 1)
                dac_bits[k] = ({27'd0, code[11:7]} > k);
            dac_bits[37:31] = code[6:0];
        end
    endfunction

    // ------------------------------------------------------------------
    // Reset synchroniser: asynchronous assert, release on the second edge.

    reg [1:0] rst_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rst_sync <= 2'b00;
        else
            rst_sync <= {rst_sync[0], 1'b1};
    end

    wire rst_core_n = rst_sync[1];

    // ------------------------------------------------------------------
    // Input register (every rising edge, no reset needed)

    reg [15:0] din;
    always @(posedge clk)
        din <= {uio_in, ui_in};

    wire [1:0]  cmd  = din[15:14];
    wire [1:0]  addr = din[13:12];
    wire [11:0] data = din[11:0];

    wire wr  = (cmd == CMD_WRITE) || (cmd == CMD_UPDATE);
    wire upd = (cmd == CMD_UPDATE);
    wire cfg = (cmd == CMD_CONFIG);

    // ------------------------------------------------------------------
    // Shadow registers. shK_nx is the value shadow[K] holds after this edge;
    // an update uses it, so the word written on the update edge is included.

    reg [11:0] sh0, sh1, sh2, sh3;
    reg        diff;
    reg [7:0]  cnt;

    wire [11:0] sh0_nx = (wr && addr == 2'd0) ? data : sh0;
    wire [11:0] sh1_nx = (wr && addr == 2'd1) ? data : sh1;
    wire [11:0] sh2_nx = (wr && addr == 2'd2) ? data : sh2;
    wire [11:0] sh3_nx = (wr && addr == 2'd3) ? data : sh3;

    // Codes loaded by an update (~x = 4095 - x for 12-bit x)
    wire [11:0] code0 = sh0_nx;
    wire [11:0] code1 = diff ? ~sh0_nx : sh1_nx;
    wire [11:0] code2 = sh2_nx;
    wire [11:0] code3 = diff ? ~sh2_nx : sh3_nx;

    always @(posedge clk or negedge rst_core_n) begin
        if (!rst_core_n) begin
            sh0    <= SHADOW_RESET;
            sh1    <= SHADOW_RESET;
            sh2    <= SHADOW_RESET;
            sh3    <= SHADOW_RESET;
            diff   <= 1'b1;
            dac0_b <= BITS_000;
            dac1_b <= BITS_FFF;
            dac2_b <= BITS_000;
            dac3_b <= BITS_FFF;
            cnt    <= 8'd0;
        end else begin
            sh0 <= sh0_nx;
            sh1 <= sh1_nx;
            sh2 <= sh2_nx;
            sh3 <= sh3_nx;
            if (cfg)
                diff <= data[0];
            if (upd) begin
                dac0_b <= dac_bits(code0);
                dac1_b <= dac_bits(code1);
                dac2_b <= dac_bits(code2);
                dac3_b <= dac_bits(code3);
                cnt    <= cnt + 8'd1;
            end
        end
    end

    // ------------------------------------------------------------------
    // Outputs

    assign uo_out  = cnt;
    assign uio_out = 8'h00;
    assign uio_oe  = 8'h00;

endmodule

`default_nettype wire
