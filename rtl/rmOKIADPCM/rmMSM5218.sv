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
// rtl/rmMSM5218.sv  -  MSM5218 shell (docs/13 section 4.3.3, [READ] [94] p. 421-424):
// synthesis as the 5205 (same dividers, mode from the 4B/3B pin, HIGH map) with its own
// timing grid (docs/11 section 3.3: reset latch at 3 T, SCON at 5 T, output at 5 T, SOCK
// from 10 T, capture at 19 T, analysis code at 22 T), the latched reset machine (docs/11
// section 3.4), the ANALYSIS (P_ENC_EN: quantiser on the shared predictor and step) and
// the serial paths (P_SER_EN: ADSI/SICK in, MSB-SO/SOCK out, inverted SCON).
//
// D0..D3 is bidirectional: din / dout / dout_oe = ana_syn (docs/11 section 3.1).
// With ANA/SYN high the produced code goes to D0..D3 at 22 T (d_out_nib) and is
// consumed by the synthesis at the same instant (P5218_ANA_SYNTH_T). BIN/TOC: an XOR
// on the high bit of the serial word (docs/11 section 3.6). MSB/SO: with DAS = 0 it is
// bit 11 of the predictor ([READ] [94] p. 423), with DAS = 1 the serial train.
// MSB_INJECT overflow protection [INTERPRETATION].
// ---------------------------------------------------------------------------
module rmMSM5218
    import rmOKIADPCM_pkg::*;
#(
    parameter bit            P_SS               = 1'b1,
    parameter bit            P_VER_TAPS         = 1'b0,
    parameter tbl_src_e      P_TBL_SRC          = TBL_MEAS,
    parameter bit            P_ENC_EN           = dflt_enc_en(V5218),   // 1
    parameter bit            P_SER_EN           = dflt_ser_en(V5218),   // 1
    parameter ovf_e          P_OVF              = dflt_ovf(V5218),      // MSB_INJECT [INTERPRETATION]
    parameter mode3_map_e    P_MODE3_MAP        = dflt_mode3_map(V5218),// HIGH [ASSUMED as the 5205]
    parameter int            P_MODE3_SHIFT      = -1,
    parameter bit            P_RST_FREEZE       = 1'b0,
    parameter out_rst_e      P_OUT_RST          = MIDSCALE,
    parameter logic [11:0]   P_RST_PRED         = P_RST_PRED_DFLT,
    parameter sel_hh_e       P_SEL_HH           = STOP,
    parameter rst_reassert_e P5218_RST_REASSERT = LATCH_SYM,
    parameter int            P5218_CAP_T        = 19,
    parameter int            P5218_OUT_T        = 5,
    parameter int            P5218_LATCH_T      = 3,
    parameter int            P5218_ANA_SYNTH_T  = 22,
    parameter int            P5218_SCON_T       = 5,
    parameter int            P5218_SCON_W       = 1,
    parameter edge_e         P5218_SICK_EDGE    = RISING,
    parameter order_e        P5218_ADSI_ORDER   = MSB_FIRST,
    parameter bintoc_pol_e   P5218_BINTOC_POL   = H_IS_BIN,
    parameter logic [11:0]   P5218_SR_RST       = 12'd0,
    parameter int            P5218_SOCK_DIV     = 2,
    parameter int            P5218_SOCK_START   = 10,
    parameter sock_phase_e   P5218_SOCK_PHASE   = LOW_FIRST,
    parameter bit            P5218_SOCK_IDLE    = 1'b0,
    parameter bit            P5218_SO_INV       = 1'b0,
    parameter d0_out_e       P5218_D0_OUT_3B    = D0_ZERO,
    parameter q_rule_e       P_Q_RULE           = Q_FLOOR,
    parameter q_sat_e        P_Q_SAT            = Q_CLIP7,
    parameter q_zero_e       P_Q_ZERO           = CODE_0000,
    parameter int            P_CEN_MULT         = 1,
    parameter  int    TW       = $clog2(96 * P_CEN_MULT),
    parameter  ss_w_t SS_W     = ss_build(V5218, 1, w_acc_of(M_PIN), TW, P_SER_EN, P_ENC_EN, 1'b0),
    parameter  int    SS_WORDS = ss_nwords(SS_W),
    parameter  int    SS_AW    = ss_aw(SS_WORDS),
    parameter  int    SSW      = ss_nuseful(SS_W)
)(
    input  logic              clk,
    input  logic              cen,
    input  logic              rst,
    input  logic [1:0]        sel,          // {S1, S2}
    input  logic              mode4b,       // 4B/3B
    input  logic              ana_syn,      // ANA/SYN: 1 = analysis + synthesis, D0..D3 outputs
    input  logic [3:0]        din,
    output logic [3:0]        dout,
    output logic              dout_oe,
    input  logic              adsi,
    input  logic              sick,
    output logic              scon_n,       // inverted SCON
    output logic              sock,
    output logic              so,           // MSB/SO
    input  logic              das,
    input  logic              bin_toc,      // inverted BIN/TOC
    input  logic              res_pin,      // RESET, active high
    output logic              vck,
    output logic [11:0]       snd,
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
    localparam int F_CORE = 0;
    localparam int F_TICK = ssf_core_n(1);
    localparam int F_SER  = F_TICK + SSF_TICK5218_N;
    localparam int F_ENC  = F_SER + (P_SER_EN ? SSF_SER_N : 0);
    localparam int F_SH   = F_ENC + (P_ENC_EN ? SSF_ENC_N : 0);

    logic [SS_WORDS-1:0]    ss_wsel;
    logic [SS_WORDS*32-1:0] ss_core, ss_tick, ss_ser, ss_enc, ss_sh, ss_all;
    always_comb ss_wsel = (P_SS && ss_we) ? (SS_WORDS'(1) << ss_addr) : '0;
    wire ss_any = P_SS & ss_we;

    // ------------------------------------------------------------------ registers of the shell
    logic       ana_syn_r;     // the pin, registered (static level)
    logic [3:0] d_out_nib;     // analysis code presented on D0..D3
    localparam int P_ANA = ss_pos(SS_W, F_SH + 0), P_DON = ss_pos(SS_W, F_SH + 1);

    logic ld_stb, out_stb, core_rst, ana_stb, ana_out_stb, ev_rise;
    logic [TW-1:0] t_w, tend_w;
    logic [11:0] pred_w; logic [10:0] scur_w; logic [5:0] idx_w;
    logic [11:0] pcm_ch_unused; logic busy_unused;
    logic [3:0]  q_code, q_pins;
    logic [11:0] sr_in, pcm_in_unused;
    logic        ser_sock, ser_so, ser_scon;
    wire         ana_on = P_ENC_EN ? ana_syn_r : 1'b0;

    rmOKIADPCM_tick #(
        .P_VARIANT(V5218), .P_CEN_MULT(P_CEN_MULT), .P_SEL_HH(P_SEL_HH),
        .P5218_RST_REASSERT(P5218_RST_REASSERT), .P5218_CAP_T(P5218_CAP_T), .P5218_OUT_T(P5218_OUT_T),
        .P5218_LATCH_T(P5218_LATCH_T), .P5218_ANA_SYNTH_T(P5218_ANA_SYNTH_T),
        .P_SS(P_SS), .P_SS_W(SS_W), .P_SS_F0(F_TICK), .P_SS_NW(SS_WORDS)
    ) u_tick (
        .clk, .cen, .rst, .res_pin, .sel, .ana_syn(ana_on),
        .vck, .ld_stb, .out_stb, .core_rst, .ana_stb, .ana_out_stb,
        .t_o(t_w), .t_end_o(tend_w),
        .ss_do(ss_tick), .ss_di(ss_wdata), .ss_wsel
    );
    assign ev_rise = cen & (t_w == tend_w);

    wire [3:0] ln_w = ana_on ? q_pins : din;
    rmOKIADPCM_core #(
        .P_VARIANT(V5218), .P_MODE(M_PIN), .P_MODE3_MAP(P_MODE3_MAP), .P_MODE3_SHIFT(P_MODE3_SHIFT),
        .P_OVF(P_OVF), .P_NCH(1), .P_SS(P_SS), .P_CH_INIT(1'b0),
        .P_RST_PRED(P_RST_PRED), .P_RST_FREEZE(P_RST_FREEZE), .P_OUT_RST(P_OUT_RST), .P_TBL_SRC(P_TBL_SRC),
        .P_SS_W(SS_W), .P_SS_F0(F_CORE), .P_SS_NW(SS_WORDS)
    ) u_core (
        .clk, .rst, .core_rst, .ld_stb, .ln_i(ln_w), .ch_i(1'b0), .mode3_i(~mode4b),
        .out_stb, .ch_init_stb(1'b0), .init_idx_i(6'd0),
        .pcm_o(snd), .pcm_ch_o(pcm_ch_unused), .busy_o(busy_unused),
        .pred_o(pred_w), .s_cur_o(scur_w), .idx_o(idx_w),
        .ss_do(ss_core), .ss_di(ss_wdata), .ss_wsel
    );
    assign snd_sample = out_stb;

    // ------------------------------------------------------------------ serial paths
    generate
        if (P_SER_EN) begin : g_ser
            rmOKI_ser #(
                .P_TW(TW), .P_SOCK_DIV(P5218_SOCK_DIV), .P_SOCK_START(P5218_SOCK_START), .P_SOCK_IDLE(P5218_SOCK_IDLE),
                .P_SOCK_PHASE(P5218_SOCK_PHASE), .P_DASO_EDGE(1'b1), .P_SO_INV(P5218_SO_INV),
                .P_SICK_EDGE(P5218_SICK_EDGE), .P_ADSI_ORDER(P5218_ADSI_ORDER), .P_SR_RST(P5218_SR_RST),
                .P_SCON_EN(1'b1), .P_SCON_T(P5218_SCON_T), .P_SCON_W(P5218_SCON_W), .P_PCM_IN_REG(1'b0),
                .P_SS(P_SS), .P_SS_W(SS_W), .P_SS_F0(F_SER), .P_SS_NW(SS_WORDS)
            ) u_ser (
                .clk, .cen, .rst, .t_i(t_w), .t_end_i(tend_w), .ev_rise_i(ev_rise), .tx_en(das),
                .pcm_i(snd), .sick, .adsi, .sr_in_o(sr_in), .pcm_in_o(pcm_in_unused),
                .sock(ser_sock), .so(ser_so), .scon_n(ser_scon),
                .ss_do(ss_ser), .ss_di(ss_wdata), .ss_wsel
            );
        end else begin : g_noser
            assign sr_in = P5218_SR_RST; assign pcm_in_unused = '0;
            assign ser_sock = P5218_SOCK_IDLE; assign ser_so = 1'b0; assign ser_scon = 1'b1;
            assign ss_ser = '0;
        end
    endgenerate
    assign sock   = ser_sock;
    assign so     = das ? ser_so : snd[11];          // [READ] [94] p. 423
    assign scon_n = ser_scon;

    // ------------------------------------------------------------------ analysis
    // BIN/TOC: two's complement -> offset binary = inversion of the high bit (docs/11 section 3.6)
    wire        tc_mode = (P5218_BINTOC_POL == H_IS_BIN) ? ~bin_toc : bin_toc;
    wire [11:0] x_in    = tc_mode ? {~sr_in[11], sr_in[10:0]} : sr_in;
    generate
        if (P_ENC_EN) begin : g_enc
            rmOKIADPCM_enc #(
                .P_MODE(M_PIN), .P_MODE3_MAP(P_MODE3_MAP), .P_MODE3_SHIFT(P_MODE3_SHIFT),
                .P_Q_RULE(P_Q_RULE), .P_Q_SAT(P_Q_SAT), .P_Q_ZERO(P_Q_ZERO), .P_D0_OUT_3B(P5218_D0_OUT_3B),
                .P_SS(P_SS), .P_SS_W(SS_W), .P_SS_F0(F_ENC), .P_SS_NW(SS_WORDS)
            ) u_enc (
                .clk, .rst, .core_rst, .mode3_i(~mode4b), .ld_x(ana_stb), .x_i(x_in), .ana_stb,
                .pred_i(pred_w), .s_cur_i(scur_w), .q_code_o(q_code), .q_pins_o(q_pins),
                .ss_do(ss_enc), .ss_di(ss_wdata), .ss_wsel
            );
        end else begin : g_noenc
            assign q_code = '0; assign q_pins = '0; assign ss_enc = '0;
        end
    endgenerate

    always_ff @(posedge clk) begin
        if (rst) begin
            ana_syn_r <= 1'b0; d_out_nib <= '0;
        end else if (ss_any) begin
            if (ss_wsel[P_ANA / 32]) ana_syn_r <= ss_wdata[(P_ANA % 32) +: 1];
            if (ss_wsel[P_DON / 32]) d_out_nib <= ss_wdata[(P_DON % 32) +: 4];
        end else begin
            ana_syn_r <= ana_syn;
            if (ana_out_stb) d_out_nib <= q_pins;
        end
    end
    assign dout    = d_out_nib;
    assign dout_oe = ana_syn_r;

    always_comb begin
        ss_sh = '0;
        ss_sh[P_ANA +: 1] = ana_syn_r;
        ss_sh[P_DON +: 4] = d_out_nib;
    end

    // ------------------------------------------------------------------ save state: the only read point
    assign ss_all = ss_core | ss_tick | ss_ser | ss_enc | (P_SS ? ss_sh : '0);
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
    wire unused_ok = (^pcm_ch_unused) ^ busy_unused ^ (^idx_w) ^ (^pcm_in_unused) ^ (^q_code) ^ adsi ^ sick ^ ana_stb ^ ev_rise ^ (^pred_w) ^ (^scur_w) ^ (^x_in);
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
