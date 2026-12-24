// This file is part of rmRam, the dual-port block RAM of the rm cores.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmRam is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.
//============================================================================
// rmRam_dp -- true dual-port RAM, 2^AW words of DW bits, one block of M10K.
//
//   - two independent ports, A and B, each with its own clock, address, write
//     enable, write data and read data (clk_a and clk_b may be the same clock);
//   - writes on the rising edge when we_x is high;
//   - read data is registered: dout_x is the word at the address presented on
//     the previous edge, one clock of latency, on every edge (no read enable);
//   - same port, write and read of the same address on the same edge: undefined.
//     The simulation gives the word as it was before the write; Quartus 17.0 Lite
//     builds the M10K with NEW_DATA_NO_NBE_READ, so the FPGA gives the new word.
//     A client does not rely on it (README, Known issue);
//   - one port writes and the other reads the same address on the same edge:
//     undefined in hardware (no_rw_check lets Quartus pick the M10K mode); the
//     simulation gives the old word. A client that needs a defined value does
//     not read an address while the other port writes it;
//   - both ports write the same address on the same edge: undefined;
//   - no initial content: the RAM powers up as the FPGA leaves it (all zero).
//
// Cyclone V and Quartus 17.0 Lite: one array, one always block per port, no
// multiplexer in front of the address, no reset on the array. These are the
// conditions under which Quartus infers M10K instead of registers and logic.
// For a wider word with byte writes (for example a CPU that writes 8 bits of a
// 16-bit word) the client uses one rmRam_dp per byte lane, so that every array
// keeps this simple form.
//============================================================================

module rmRam_dp #(
    parameter int AW = 10,
    parameter int DW = 8
) (
    input  logic          clk_a,
    input  logic [AW-1:0] addr_a,
    input  logic [DW-1:0] din_a,
    input  logic          we_a,
    output logic [DW-1:0] dout_a,

    input  logic          clk_b,
    input  logic [AW-1:0] addr_b,
    input  logic [DW-1:0] din_b,
    input  logic          we_b,
    output logic [DW-1:0] dout_b
);

    (* ramstyle = "M10K,no_rw_check" *) logic [DW-1:0] mem [0:(1<<AW)-1];

    // port A
    always @(posedge clk_a) begin
        if (we_a) mem[addr_a] <= din_a;
        dout_a <= mem[addr_a];
    end

    // port B
    always @(posedge clk_b) begin
        if (we_b) mem[addr_b] <= din_b;
        dout_b <= mem[addr_b];
    end

endmodule
