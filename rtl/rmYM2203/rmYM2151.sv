// This file is part of rmYamahaFM, the Yamaha FM sound chips (OPN, OPM and OPL) in SystemVerilog.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmYamahaFM is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

// rtl/rmYM2151.sv - the YM2151 to instantiate in a design: rmYM2203 with MODEL "YM2151" plus the internal reset (1.1).
//
// Why it exists: in the YM2151 model the operator state goes to rest only if the reset is seen for 40 ticks (80 cen)
// with cen running, and at power-on it is not at rest ([MEASURED] docs/07-opm-2151.md, section 15: with no reset, or
// with a reset that is short or given while cen is stopped, the chip stays dirty and plays at full scale as soon as the
// channels are routed to the outputs). Here the chip is held in reset until it has seen RSTX_N cen from the start of
// the reset, and from power-on. With a reset of at least RSTX_N cen while cen runs the count ends inside the reset and
// the release is the one of the pin: outputs identical to rmYM2203 at every clock. rmYM2203.sv is unchanged: the other
// models are the same files as before.
//
// Save state: same map as rmYM2203; the count is in bits 10-4 of word 4 of the top (address 0x224), which are zero in
// rmYM2203 (earlier save states load with the count at 0). A load ends the internal reset of the instance that receives
// it (it may have just powered on) and during the writes the internal reset does not act, so no word is lost; rstx_ld =
// word 4 has already arrived in this load (the other writes do not touch the count any more), back to 0 at the first
// cen. The read follows the same timing as rmYM2203: the count is captured together with the word.
//
// Parameters and ports: the same as rmYM2203 (MODEL must be "YM2151", HAS_SSG 0), so only the module name changes in a
// design that already used the chip.
`default_nettype none
module rmYM2151 #(parameter string MODEL = "YM2151", parameter bit HAS_SSG = 0, parameter bit HAS_SS = 1, parameter bit HAS_VOL = 0) (
    input  wire         clk,
    input  wire         rst,
    input  wire         cen,
    input  wire  [7:0]  din,
    input  wire  [1:0]  addr,          // A0 (address/data) and A1 (second part of the registers on the six-channel models)
    input  wire         cs_n,
    input  wire         wr_n,
    output logic [7:0]  dout,
    output logic        irq_n,
    output logic        ct1,           // YM2151: $1B bit 6 (CT1) and bit 7 (CT2), docs/07 section 4; zero in the other models
    output logic        ct2,
    input  wire  [7:0]  ioa_in,
    input  wire  [7:0]  iob_in,
    output logic [7:0]  ioa_out,
    output logic [7:0]  iob_out,
    output logic        ioa_oe,
    output logic        iob_oe,
    output logic [9:0]  psg_a,         // SSG: channel voltage (10 bits, PROVISIONAL table from the datasheet: rmYM2149, DAC_W)
    output logic [9:0]  psg_b,
    output logic [9:0]  psg_c,
    output logic [4:0]  psg_lvl_a,     // SSG: D/A step of the channel, exact (0..31; 0 = mixer low; fixed L -> 2L + 1)
    output logic [4:0]  psg_lvl_b,
    output logic [4:0]  psg_lvl_c,
    output logic [11:0] psg_snd,       // SSG: a + b + c
    output logic [15:0] fm_snd,
    output logic [15:0] snd,
    output logic [15:0] snd_left,      // stereo outputs: on the mono models both equal snd
    output logic [15:0] snd_right,
    output logic        snd_sample,
    // external ADPCM memories (YM2610/2610B/2608): ROM A with a bank, ROM/RAM B; on the models without ADPCM the outputs
    // stay at zero and roe_n at 1 (no logic)
    output logic [19:0] adpcma_addr,
    output logic [3:0]  adpcma_bank,
    output logic        adpcma_roe_n,
    input  wire  [7:0]  adpcma_data,
    // 2608: table of the six instruments in the rhythm ROM (first and last byte, instrument v at [24*v +: 24]: BD, SD, TOP, HH, TOM, RIM),
    // supplied by the integrator together with the ROM (docs/03 §6, docs/05 §10); unused on the other models
    input  wire  [143:0] rhy_start,
    input  wire  [143:0] rhy_end,
    output logic [23:0] adpcmb_addr,
    output logic        adpcmb_roe_n,
    input  wire  [7:0]  adpcmb_data,
    // save state: [9] = 0 FM section ([8:3] bank word or register group, [2:0] 32-bit piece);
    // [9] = 1: [8:4] = 0 SSG ([3:0] word), [8:4] = 2 registers of the top ([1:0] word). Map in docs/06-save-state.md.
    // Reads: ss_rdata is valid 2 clocks after ss_addr (SSG, top), at the bank window for the FM (with cen at 0, within
    // 8 clocks). Writes: one every 12 clocks with the chip stopped.
    input  wire  [9:0]  ss_addr,
    input  wire  [31:0] ss_wdata,
    input  wire         ss_we,
    output wire  [31:0] ss_rdata,
    // OPL models with HAS_VOL = 1: per-voice volume, 8 bits unsigned, 8'h10 = 1 (docs/10-opl-design.md); [8*c +: 8] channel c
    // (0..8), then the rhythm voices: [72 +: 8] bass drum, [80 +: 8] snare drum, [88 +: 8] tom, [96 +: 8] cymbal, [104 +: 8]
    // hi-hat. With HAS_VOL = 0 (the default) and in the other models the port is not read
    input  wire  [111:0] ch_vol
);
    localparam logic [6:0] RSTX_N = 7'd127;
    generate if (MODEL != "YM2151" || HAS_SSG) begin : g_err_model
        // GUARD: rmYM2151 is only for MODEL "YM2151" without the SSG
        RM_PARAMETRO_NON_AMMESSO guardia ();
    end endgenerate

    wire        ss_we_i = HAS_SS ? ss_we : 1'b0;
    wire        ss_w4   = ss_we_i & (ss_addr == 10'h224);
    logic [6:0] rstx_cnt;
    logic       rstx_p, rstx_ld;
    initial begin rstx_cnt = RSTX_N; rstx_p = 1'b0; rstx_ld = 1'b0; end
    always_ff @(posedge clk) begin
        rstx_p <= rst;
        if (ss_w4) rstx_ld <= 1'b1; else if (cen) rstx_ld <= 1'b0;
        if (ss_w4) rstx_cnt <= ss_wdata[10:4];
        else if (ss_we_i) begin if (!rstx_ld) rstx_cnt <= 7'd0; end
        else if (rst && !rstx_p) rstx_cnt <= RSTX_N;
        else if (cen && rstx_cnt != 7'd0) rstx_cnt <= rstx_cnt - 7'd1;
    end
    wire rst_x = rst | ((rstx_cnt != 7'd0) & ~ss_we_i);

    logic [31:0] ss_rd_i;
    rmYM2203 #(.MODEL("YM2151"), .HAS_SSG(1'b0), .HAS_SS(HAS_SS), .HAS_VOL(HAS_VOL)) u_chip (
        .clk(clk), .rst(rst_x), .cen(cen), .din(din), .addr(addr), .cs_n(cs_n), .wr_n(wr_n), .dout(dout),
        .irq_n(irq_n), .ct1(ct1), .ct2(ct2), .ioa_in(ioa_in), .iob_in(iob_in), .ioa_out(ioa_out), .iob_out(iob_out),
        .ioa_oe(ioa_oe), .iob_oe(iob_oe), .psg_a(psg_a), .psg_b(psg_b), .psg_c(psg_c), .psg_lvl_a(psg_lvl_a),
        .psg_lvl_b(psg_lvl_b), .psg_lvl_c(psg_lvl_c), .psg_snd(psg_snd), .fm_snd(fm_snd), .snd(snd),
        .snd_left(snd_left), .snd_right(snd_right), .snd_sample(snd_sample), .adpcma_addr(adpcma_addr),
        .adpcma_bank(adpcma_bank), .adpcma_roe_n(adpcma_roe_n), .adpcma_data(adpcma_data), .rhy_start(rhy_start),
        .rhy_end(rhy_end), .adpcmb_addr(adpcmb_addr), .adpcmb_roe_n(adpcmb_roe_n), .adpcmb_data(adpcmb_data),
        .ss_addr(ss_addr), .ss_wdata(ss_wdata), .ss_we(ss_we), .ss_rdata(ss_rd_i), .ch_vol(ch_vol));

    // read of the count: same capture and same timing as word 4 of the top of rmYM2203
    logic       sel_q, sel_q2, sel_q3;
    logic [6:0] cnt_q, cnt_q2;
    initial begin sel_q = 1'b0; sel_q2 = 1'b0; sel_q3 = 1'b0; cnt_q = '0; cnt_q2 = '0; end
    always_ff @(posedge clk) begin
        sel_q <= (ss_addr == 10'h224); sel_q2 <= sel_q; sel_q3 <= sel_q2;
        cnt_q <= rstx_cnt; cnt_q2 <= cnt_q;
    end
    assign ss_rdata = (HAS_SS && sel_q3) ? (ss_rd_i | {21'd0, cnt_q2, 4'd0}) : ss_rd_i;
endmodule
`default_nettype wire
