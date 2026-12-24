// SPDX-License-Identifier: GPL-3.0-or-later
// Original: Martin Donlon (wickerwaka) - Arcade-TaitoF2 savestate. Modified by Umberto Parisi.
//
/*  This file is part of KanekoPandora_MiSTer.
    GPL-3.
    Original author: Martin Donlon (wickerwaka) — Arcade-TaitoF2 savestate system.
    Modified/adapted by: Umberto Parisi (rmonic79)
*/

//============================================================================
//  Savestate — adaptors for the inline-inferred RAMs
//
//  The core's RAMs are `reg [7:0] mem[0:N]` with the CPU port split into
//  bytes (lo/hi). The adaptor sits IN SERIES on the port lines:
//  in normal mode it passes the game signals through; when the ssbus accesses SS_IDX,
//  it redirects the port to the savestate bus (read/write).
//  It adds NO BRAM.
//
//  Reference: _reference/taitof2_ss/ram.sv (ram_ss_adaptor / m68k_ram_ss_adaptor)
//
//  "Byte-pair" variant (16-bit lo+hi, word address) for 16-bit CPU RAMs:
//  main and sub work RAM, shared RAM, spriteram, text, bg/fg,
//  palette.
//============================================================================

`timescale 1ns / 1ps

// Adaptor for a pair of word-addressed byte BRAMs (lo+hi).
// WIDTHAD = word address bits (e.g. 15 for 32K words, 12 for 4K words).
// Exposes a 16-bit WR port on the ssbus; reads use the BRAM q (= {q_hi,q_lo}).
//
// Usage: connect the game's we_lo/we_hi/addr/wdata to the _in ports; the _out ports go to the BRAM.
// q_in = data read from the BRAM at address addr_out (1 ck latency → read_delay).
module ss_ram16_adaptor #(
    parameter WIDTHAD = 15,
    parameter SS_IDX  = -1
) (
    input                    clk,

    // game side (in)
    input                    we_lo_in,
    input                    we_hi_in,
    input      [WIDTHAD-1:0] addr_in,
    input      [15:0]        wdata_in,

    // BRAM side (out)
    output                   we_lo_out,
    output                   we_hi_out,
    output     [WIDTHAD-1:0] addr_out,
    output     [15:0]        wdata_out,

    // data read from the BRAM (q_hi,q_lo) at address addr_out
    input      [15:0]        q_in,

    ssbus_if.slave           ssbus
);

wire sel = ssbus.access(SS_IDX);

assign addr_out  = sel ? ssbus.addr[WIDTHAD-1:0] : addr_in;
assign wdata_out = sel ? ssbus.data[15:0]        : wdata_in;
assign we_lo_out = sel ? ssbus.write             : we_lo_in;
assign we_hi_out = sel ? ssbus.write             : we_hi_in;

wire [31:0] SIZE = 32'd1 << WIDTHAD;

reg read_delay;
always @(posedge clk) begin
    ssbus.setup(SS_IDX, SIZE, 1);  // width 1 = 16 bit

    if (ssbus.access(SS_IDX)) begin
        if (ssbus.write) begin
            ssbus.write_ack(SS_IDX);
        end else if (ssbus.read) begin
            if (read_delay) begin
                ssbus.read_response(SS_IDX, {48'd0, q_in});
            end
            read_delay <= 1;
        end
    end else begin
        read_delay <= 0;
    end
end

endmodule


// Adaptor for a single WIDTH-bit BRAM (in this core: 8-bit RAMs and framebuffers). A single wren line.
module ss_ram_adaptor #(
    parameter WIDTH   = 8,
    parameter WIDTHAD = 13,
    parameter SS_IDX  = -1
) (
    input                    clk,

    input                    wren_in,
    input      [WIDTHAD-1:0] addr_in,
    input      [WIDTH-1:0]   wdata_in,

    output                   wren_out,
    output     [WIDTHAD-1:0] addr_out,
    output     [WIDTH-1:0]   wdata_out,

    input      [WIDTH-1:0]   q_in,

    ssbus_if.slave           ssbus
);

wire sel = ssbus.access(SS_IDX);

assign addr_out  = sel ? ssbus.addr[WIDTHAD-1:0] : addr_in;
assign wdata_out = sel ? ssbus.data[WIDTH-1:0]   : wdata_in;
assign wren_out  = sel ? ssbus.write             : wren_in;

wire [31:0] SIZE = 32'd1 << WIDTHAD;

reg read_delay;
always @(posedge clk) begin
    ssbus.setup(SS_IDX, SIZE, ((WIDTH + 7) / 8) - 1);

    if (ssbus.access(SS_IDX)) begin
        if (ssbus.write) begin
            ssbus.write_ack(SS_IDX);
        end else if (ssbus.read) begin
            if (read_delay) begin
                ssbus.read_response(SS_IDX, { {(64-WIDTH){1'b0}}, q_in });
            end
            read_delay <= 1;
        end
    end else begin
        read_delay <= 0;
    end
end

endmodule
