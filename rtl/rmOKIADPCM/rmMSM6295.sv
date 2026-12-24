// This file is part of rmOKI_MSM_ADPCM, the OKI MSM5205 / MSM5218 / MSM6258 / MSM6295 / MSM6585 ADPCM speech chips in SystemVerilog.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmOKI_MSM_ADPCM is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

// ---------------------------------------------------------------------------
// rtl/rmMSM6295.sv  -  MSM6295 shell (docs/13 section 4.3.5, docs/12 PART 2): four
// channels on ONE core (P_NCH = 4, seven micro-steps per channel in turn), 4 bits
// only (M4), WRAP overflow [UNKNOWN], phrase reader from an external ROM, mix
// recentred on 14 bits with clipping, output snd[11:0] towards the 12-bit DAC.
//
// res_pin is the inverted RESET pin: active LOW ([READ] [94] p. 70).
// rom_ok is not a pin: it is the "data ready" of the host (docs/13 section 4.3.5),
// whoever does not need it ties it to 1.
// ---------------------------------------------------------------------------
module rmMSM6295
    import rmOKIADPCM_pkg::*;
#(
    parameter bit            P_SS                   = 1'b1,
    parameter bit            P_VER_TAPS             = 1'b0,
    parameter tbl_src_e      P_TBL_SRC              = TBL_MEAS,
    // [NO MANUFACTURER SOURCE] the data book does not say what the 6295 does when the predictor overflows (dflt_ovf gives
    // WRAP, as the 5205 that prints it). SAT is the author's choice (2026-11-17): it is the behaviour of the two black-box
    // references (bench ovf6295: 0 wraps), and with WRAP phrase 0x19 of a commercial arcade program wrapped 53 times
    // (distorted snare). Only here: the core and the package stay identical (the host core that embeds the 5205 has a
    // copy, 5205 = WRAP).
    parameter ovf_e          P_OVF                  = SAT,
    parameter bit            P_RST_FREEZE           = 1'b0,
    parameter out_rst_e      P_OUT_RST              = MIDSCALE,
    parameter logic [11:0]   P_RST_PRED             = P_RST_PRED_DFLT,
    parameter phrase_reset_e P6295_PHRASE_RESET     = CENTRO_E_INDICE,     // [ASSUMED]
    parameter int            P6295_SMP_MUL          = 33,
    parameter int            P6295_BUSY_MUL         = 15,
    parameter int            P6295_N_SS_H           = 4,
    parameter int            P6295_N_SS_L           = 5,
    parameter att_tbl_t      P6295_ATT_NUM          = P6295_ATT_NUM_DFLT,
    parameter int            P6295_ATT_SHIFT        = 8,
    parameter bit            P6295_ATT_ROUND        = 1'b0,
    parameter int            P6295_MIX_LAW          = 0,
    parameter int            P6295_MIX_W            = 14,
    parameter int            P6295_MIX_CLIP_HI      = 2047,
    parameter int            P6295_MIX_CLIP_LO      = -2048,
    parameter int            P6295_DEC_T0           = 30,
    parameter bit            P6295_BUSY_BIT0_IS_CH1 = 1'b1,
    parameter bit            P6295_EA_INCLUSIVE     = 1'b1,
    parameter bit            P6295_END_STOPS_BUSY   = 1'b1,
    parameter bit            P6295_RESTART_ACTIVE   = 1'b1,     // 1 = a start on a busy channel is ignored (the two 6295 references differ: the one observed through a recorded program ignores, the one measured at the pins reloads; docs/12 I32) [NO MANUFACTURER SOURCE]
    parameter int            P6295_SECOND_BYTE_LAW  = 0,
    parameter bit            P6295_RESET_CLEARS_SEQ = 1'b1,
    parameter int            P6295_MULTI_START      = 0,
    parameter bit            P6295_PRE_SILENCE      = 1'b0,
    parameter int            P6295_RESET_CYCLES     = 0,
    parameter int            P6295_ROM_LAT          = 5,
    parameter slot_t         P6295_SLOT_OFS         = P6295_SLOT_OFS_DFLT,
    parameter bit            P6295_SLOT_ORDER       = 1'b0,
    parameter  ss_w_t SS_W     = ss_build(V6295, 4, w_acc_of(M4), 0, 1'b0, 1'b0, 1'b0),
    parameter  int    SS_WORDS = ss_nwords(SS_W),
    parameter  int    SS_AW    = ss_aw(SS_WORDS),
    parameter  int    SSW      = ss_nuseful(SS_W)
)(
    input  logic              clk,
    input  logic              cen,          // one pulse per period of fosc (1-5 MHz)
    input  logic              rst,
    input  logic              ss,           // SS: 1 -> 33 x 4, 0 -> 33 x 5
    input  logic [7:0]        ibus_in,      // I0..I7
    output logic [3:0]        ibus_out,     // I0..I3: busy
    output logic              ibus_oe,
    input  logic              cs_n,
    input  logic              wr_n,
    input  logic              rd_n,
    input  logic              res_pin,      // inverted RESET, active LOW
    output logic [17:0]       rom_addr,     // A0..A17
    input  logic [7:0]        rom_data,     // D0..D7
    input  logic              rom_ok,
    output logic [11:0]       snd,          // DAO
    output logic signed [13:0] snd_mix,     // sum of the four voices before the 12-bit limit, signed, 0 = rest (1.1)
    output logic              snd_sample,
    input  logic [SS_AW-1:0]  ss_addr,
    input  logic [31:0]       ss_wdata,
    input  logic              ss_we,
    output logic [31:0]       ss_rdata,
    output logic [11:0]       tap_pred,
    output logic [5:0]        tap_idx,
    output logic [10:0]       tap_scur,
    output logic [3:0]        tap_nib,
    output logic              tap_stb
);
    localparam int F_CORE  = 0;
    localparam int F_VOICE = ssf_core_n(4);

    logic [SS_WORDS-1:0]    ss_wsel;
    logic [SS_WORDS*32-1:0] ss_core, ss_voice, ss_all;
    always_comb ss_wsel = (P_SS && ss_we) ? (SS_WORDS'(1) << ss_addr) : '0;

    logic ld_stb, out_stb, core_rst, ch_init_stb;
    logic [3:0]  ln_w; logic [1:0] ch_w;
    logic [11:0] pred_w; logic [10:0] scur_w; logic [5:0] idx_w;
    logic [47:0] pcm_ch; logic [11:0] pcm_unused; logic busy_unused;

    rmOKI_6295_voice #(
        .P6295_SMP_MUL(P6295_SMP_MUL), .P6295_BUSY_MUL(P6295_BUSY_MUL), .P6295_N_SS_H(P6295_N_SS_H), .P6295_N_SS_L(P6295_N_SS_L),
        .P6295_ATT_NUM(P6295_ATT_NUM), .P6295_ATT_SHIFT(P6295_ATT_SHIFT), .P6295_ATT_ROUND(P6295_ATT_ROUND),
        .P6295_MIX_LAW(P6295_MIX_LAW), .P6295_MIX_W(P6295_MIX_W), .P6295_MIX_CLIP_HI(P6295_MIX_CLIP_HI), .P6295_MIX_CLIP_LO(P6295_MIX_CLIP_LO),
        .P6295_DEC_T0(P6295_DEC_T0), .P6295_BUSY_BIT0_IS_CH1(P6295_BUSY_BIT0_IS_CH1), .P6295_EA_INCLUSIVE(P6295_EA_INCLUSIVE),
        .P6295_END_STOPS_BUSY(P6295_END_STOPS_BUSY), .P6295_RESTART_ACTIVE(P6295_RESTART_ACTIVE),
        .P6295_SECOND_BYTE_LAW(P6295_SECOND_BYTE_LAW), .P6295_RESET_CLEARS_SEQ(P6295_RESET_CLEARS_SEQ),
        .P6295_MULTI_START(P6295_MULTI_START), .P6295_PRE_SILENCE(P6295_PRE_SILENCE), .P6295_RESET_CYCLES(P6295_RESET_CYCLES),
        .P6295_ROM_LAT(P6295_ROM_LAT), .P6295_SLOT_OFS(P6295_SLOT_OFS), .P6295_SLOT_ORDER(P6295_SLOT_ORDER),
        .P_NIB_HI_FIRST(dflt_nib_hi_first(V6295)),
        .P_SS(P_SS), .P_SS_W(SS_W), .P_SS_F0(F_VOICE), .P_SS_NW(SS_WORDS)
    ) u_voice (
        .clk, .cen, .rst, .res_pin, .ss,
        .ibus_in, .ibus_out, .ibus_oe, .cs_n, .wr_n, .rd_n,
        .rom_addr, .rom_data, .rom_ok,
        .snd, .snd_mix, .snd_sample,
        .ld_stb, .ln_o(ln_w), .ch_o(ch_w), .out_stb, .core_rst, .ch_init_stb, .pcm_ch_i(pcm_ch),
        .ss_do(ss_voice), .ss_di(ss_wdata), .ss_wsel
    );

    rmOKIADPCM_core #(
        .P_VARIANT(V6295), .P_MODE(M4), .P_OVF(P_OVF), .P_NCH(4), .P_SS(P_SS),
        .P_CH_INIT(1'b1), .P_CH_INIT_LAW(P6295_PHRASE_RESET), .P_CH_INIT_IDX_PORT(1'b0),
        .P_RST_PRED(P_RST_PRED), .P_RST_FREEZE(P_RST_FREEZE), .P_OUT_RST(P_OUT_RST), .P_TBL_SRC(P_TBL_SRC),
        .P_SS_W(SS_W), .P_SS_F0(F_CORE), .P_SS_NW(SS_WORDS)
    ) u_core (
        .clk, .rst, .core_rst, .ld_stb, .ln_i(ln_w), .ch_i(ch_w), .mode3_i(1'b0),
        .out_stb, .ch_init_stb, .init_idx_i(6'd0),
        .pcm_o(pcm_unused), .pcm_ch_o(pcm_ch), .busy_o(busy_unused),
        .pred_o(pred_w), .s_cur_o(scur_w), .idx_o(idx_w),
        .ss_do(ss_core), .ss_di(ss_wdata), .ss_wsel
    );

    assign ss_all = ss_core | ss_voice;
    always_comb begin
        ss_rdata = '0;
        for (int i = 0; i < SS_WORDS; i++) if (ss_addr == SS_AW'(i)) ss_rdata = ss_all[i*32 +: 32];
    end

    generate
        if (P_VER_TAPS) begin : g_taps
            assign tap_pred = pred_w; assign tap_idx = idx_w; assign tap_scur = scur_w;
            assign tap_nib = ln_w; assign tap_stb = ld_stb;
        end else begin : g_notaps
            assign tap_pred = '0; assign tap_idx = '0; assign tap_scur = '0; assign tap_nib = '0; assign tap_stb = 1'b0;
        end
    endgenerate
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_ok = (^pcm_unused) ^ busy_unused ^ (^idx_w) ^ (^pred_w) ^ (^scur_w);
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
