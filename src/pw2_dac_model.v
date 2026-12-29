/*
 * Copyright (c) 2026 Riccardo Pellegrini
 * SPDX-License-Identifier: Apache-2.0
 *
 * pw2_dac behavioural model. SIMULATION ONLY: never synthesize this file.
 * The real pw2_dac is an analog macro; pw2_dac_bb.v is its synthesis view.
 *
 * The model checks the 38 driver bits and decodes them back to a code:
 *   valid_therm = 1 when b[30:0] is a valid thermometer code, that is
 *                 b[k] = 1 for k < m and b[k] = 0 for k >= m, with no x/z
 *   code        = {m[4:0], b[37:31]}  (m = number of thermometer bits set)
 * The ideal output would be VDD * code / 4096. The model does not drive
 * the analog pin: out is left at 'z.
 */

`default_nettype none

module pw2_dac (
    input  wire [37:0] b,
    inout  wire        out,
    input  wire        VDD,
    input  wire        VSS
);

    reg [11:0] code;
    reg        valid_therm;
    reg [5:0]  m;
    integer    k;

    always @* begin
        m           = 6'd0;
        valid_therm = 1'b1;
        for (k = 0; k < 31; k = k + 1) begin
            if (b[k] === 1'b1)
                m = m + 6'd1;
            else if (b[k] !== 1'b0)
                valid_therm = 1'b0;          // x or z on a thermometer bit
        end
        for (k = 0; k < 31; k = k + 1)
            if (b[k] !== ((k < m) ? 1'b1 : 1'b0))
                valid_therm = 1'b0;          // not of the form 0..01..1
        code = {m[4:0], b[37:31]};
    end

    assign out = 1'bz;

endmodule

`default_nettype wire
