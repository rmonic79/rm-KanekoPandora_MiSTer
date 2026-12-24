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
// rtl/rmMSM6258.sv  -  MSM6258 / MSM6258V shell (docs/13 section 4.3.4, docs/12 PART 1).
// Two versions on the same silicon, chosen by the mpu pin; the stand-alone surrounding
// logic is synthesised only with P6258_SA = 1 (default 0: the CPU version, the one the
// X68000 needs). Mode from the 4B/3B pin with the LOW map ({B2,B1,B0} in the low bits,
// [READ] [94] p. 467), ONE nibble per VCK period (D0-D3 first), MSB_INJECT protection
// [INTERPRETATION], return to the centre at the start (P6258_CENTER = P_RST_PRED, port
// ch_init_stb), initial index from the pointers P0-P4 of the command (P6258_PTR_LAW).
// Serial paths: SOCK = fosc/16, first edge 32 periods after the rising edge of VCK;
// IAD/EAD = 1 switches SICK/ADSI off (internal ADC, outside the boundary). The quantiser
// (P_ENC_EN, default 0) serves recording only, which cannot be closed against the printed
// data (docs/12 I14).
//
// res_pin is the AC pin (active HIGH). The stand-alone ports always exist in the list;
// with P6258_SA = 0 the outputs are constant and the inputs are not read.
// ---------------------------------------------------------------------------
module rmMSM6258
    import rmOKIADPCM_pkg::*;
#(
    parameter bit            P_SS                 = 1'b1,
    parameter bit            P_VER_TAPS           = 1'b0,
    parameter tbl_src_e      P_TBL_SRC            = TBL_MEAS,
    parameter bit            P6258_SA             = 1'b0,
    parameter bit            P_SER_EN             = dflt_ser_en(V6258),    // 1
    parameter bit            P_ENC_EN             = dflt_enc_en(V6258),    // 0
    parameter ovf_e          P_OVF                = dflt_ovf(V6258),       // MSB_INJECT
    parameter mode3_map_e    P_MODE3_MAP          = dflt_mode3_map(V6258), // LOW [READ]
    parameter int            P_MODE3_SHIFT        = -1,
    parameter bit            P_RST_FREEZE         = 1'b0,
    parameter out_rst_e      P_OUT_RST            = MIDSCALE,
    parameter logic [11:0]   P6258_CENTER         = 12'h800,               // [ASSUMED] "1/2 VDD"
    parameter int            P6258_TVM            = 80,
    parameter int            P6258_TMH            = 160,
    parameter int            P6258_CAP_T          = -1,                    // DIV/2
    parameter int            P6258_OUT_T          = 0,
    parameter int            P6258_MCK_PHASE_PLAY = 2,
    parameter int            P6258_MCK_PHASE_REC  = 4,
    parameter bit            P6258_VCK_POL        = 1'b0,
    parameter int            P6258_SAM_HH         = 0,
    parameter int            P6258_STATUS_MAP     = 94,
    parameter ptr_law_e      P6258_PTR_LAW        = PTR_DIRECT,
    parameter ptr_map_t      P6258_PTR_MAP        = P6258_PTR_MAP_DFLT,
    parameter int            P6258_CMD_PRIORITY   = 0,
    parameter bit            P6258_CS_GATES_WR    = 1'b1,
    parameter int            P6258_STARVE_LAW     = 0,
    parameter bit            P6258_FIRST_NIBBLE   = 1'b0,
    parameter bit            P6258_SP_IN_PAUSE    = 1'b0,
    parameter int            P6258_SOCK_DIV       = 16,
    parameter int            P6258_SOCK_START     = 32,
    parameter bit            P6258_SOCK_IDLE      = 1'b1,                  // [ASSUMED] the first edge at 32 is a falling one
    parameter edge_e         P6258_SICK_EDGE      = RISING,                // [READ] "at the rise of SICK"
    parameter bit            P6258_DASO_EDGE      = 1'b0,                  // changes on the RISING edge of SOCK (majority)
    parameter int            P6258_ADC8_ALIGN     = 0,                     // the internal ADC does not exist in RTL
    parameter q_rule_e       P_Q_RULE             = Q_FLOOR,
    parameter q_sat_e        P_Q_SAT              = Q_CLIP7,
    parameter q_zero_e       P_Q_ZERO             = CODE_0000,
    // stand-alone
    parameter mem_e          P6258_MEM            = MEM_NONE,
    parameter int            P6258_MEM_ADDR_AT    = 240,
    parameter int            P6258_MEM_WE_AT      = 192,
    parameter int            P6258_MEM_WE_W       = 32,
    parameter int            P6258_MEM_RD_AT      = 208,
    parameter int            P6258_SFR_W          = 18,
    parameter int            P6258_SFR_USED       = 13,
    parameter int            P6258_CHATTER        = 0,
    parameter int            P6258_2HZ_SOURCE     = 0,
    parameter bit            P6258_VDS            = 1'b0,
    parameter bit            P6258_PTR_PER_CHANNEL = 1'b0,
    parameter bit            P6258_ADDR_RAM_MLAB  = 1'b1,
    parameter  int    TW       = 10,
    parameter  ss_w_t SS_W     = ss_build(V6258, 1, w_acc_of(M_PIN), TW, P_SER_EN, P_ENC_EN, P6258_SA),
    parameter  int    SS_WORDS = ss_nwords(SS_W),
    parameter  int    SS_AW    = ss_aw(SS_WORDS),
    parameter  int    SSW      = ss_nuseful(SS_W)
)(
    input  logic              clk,
    input  logic              cen,          // one pulse per period of fosc (4-8 MHz)
    input  logic              rst,
    input  logic [1:0]        sel,          // {SAM1, SAM2}
    input  logic              mode4b,       // 4B/3B
    input  logic [7:0]        din,          // D0..D7
    output logic [7:0]        dout,
    output logic              dout_oe,
    input  logic              cs_n,
    input  logic              rd_n,
    input  logic              wr_n,
    input  logic              dc,           // D/C
    input  logic              res_pin,      // AC, active high
    output logic              vck,
    output logic              mck,
    output logic              playm,
    output logic              recm,
    output logic              ovf,
    output logic [11:0]       snd,
    output logic              snd_sample,
    output logic              sock,
    output logic              daso,
    input  logic              sick,
    input  logic              adsi,
    input  logic              iad_ead,      // 1 = internal ADC (outside the boundary), 0 = serial path active
    // stand-alone (P6258_SA = 1)
    input  logic              mpu,          // 1 = CPU interface
    input  logic              rec_play,
    input  logic              st_sp,
    input  logic              pause,
    input  logic              vds,
    input  logic              frst,
    input  logic [2:0]        ca,
    output logic              ovf_fst,
    output logic [18:0]       a_out,
    input  logic              d_sram,
    input  logic [1:0]        rams,
    output logic              ras_oe_n,
    output logic              cas_n,
    output logic              we_n,
    // save state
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
    localparam int F_BUS  = ssf_core_n(1);
    localparam int F_SER  = F_BUS + SSF_6258BUS_N;
    localparam int F_MEM  = F_SER + (P_SER_EN ? SSF_SER_N : 0);
    localparam int F_ENC  = F_MEM + (P6258_SA ? SSF_6258MEM_N : 0);
    generate
        if (P6258_ADC8_ALIGN != 0) begin : g_err_adc
            // GUARD: rmMSM6258: P6258_ADC8_ALIGN: the internal ADC does not exist in RTL, only 0 is admitted
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
    endgenerate

    logic [SS_WORDS-1:0]    ss_wsel;
    logic [SS_WORDS*32-1:0] ss_core, ss_bus, ss_ser, ss_mem, ss_enc, ss_all;
    always_comb ss_wsel = (P_SS && ss_we) ? (SS_WORDS'(1) << ss_addr) : '0;

    // ------------------------------------------------------------------ wires
    logic ld_stb, out_stb, core_rst, ch_init_stb, ana_stb, ev_rise, tx_en;
    logic [3:0]  ln_w, q_code, q_pins_unused;
    logic [5:0]  init_idx;
    logic [TW-1:0] t_w, tend_w, div_half;
    logic [11:0] pred_w; logic [10:0] scur_w; logic [5:0] idx_w;
    logic [11:0] pcm_ch_unused; logic busy_unused;
    logic [11:0] sr_in_unused, pcm_in;
    logic        ser_sock, ser_so, ser_scon_unused;
    logic        recm_bus, byte_period; logic [1:0] mode_w;
    logic        sa_en, sa_start_play, sa_start_rec, sa_stop, sa_hold, sa_rd_stb, fst_sel, recm_ovr, hz2;

    assign sa_en = P6258_SA ? ~mpu : 1'b0;

    rmOKI_6258_bus #(
        .P6258_TVM(P6258_TVM), .P6258_TMH(P6258_TMH), .P6258_CAP_T(P6258_CAP_T), .P6258_OUT_T(P6258_OUT_T),
        .P6258_MCK_PHASE_PLAY(P6258_MCK_PHASE_PLAY), .P6258_MCK_PHASE_REC(P6258_MCK_PHASE_REC),
        .P6258_VCK_POL(P6258_VCK_POL), .P6258_SAM_HH(P6258_SAM_HH), .P6258_STATUS_MAP(P6258_STATUS_MAP),
        .P6258_PTR_LAW(P6258_PTR_LAW), .P6258_PTR_MAP(P6258_PTR_MAP), .P6258_CMD_PRIORITY(P6258_CMD_PRIORITY),
        .P6258_CS_GATES_WR(P6258_CS_GATES_WR), .P6258_STARVE_LAW(P6258_STARVE_LAW),
        .P6258_FIRST_NIBBLE(P6258_FIRST_NIBBLE), .P6258_SP_IN_PAUSE(P6258_SP_IN_PAUSE),
        .P_SS(P_SS), .P_SS_W(SS_W), .P_SS_F0(F_BUS), .P_SS_NW(SS_WORDS)
    ) u_bus (
        .clk, .cen, .rst, .sel, .res_pin,
        .cs_n, .rd_n, .wr_n, .dc, .d_i(din), .d_o(dout), .d_oe(dout_oe),
        .vck, .mck, .playm, .recm(recm_bus), .ovf,
        .pred_i(pred_w), .ld_stb, .ln_o(ln_w), .out_stb, .core_rst, .ch_init_stb, .init_idx_o(init_idx),
        .ana_stb, .q_code_i(q_code),
        .t_o(t_w), .t_end_o(tend_w), .ev_rise_o(ev_rise), .tx_en,
        .sa_en, .sa_start_play, .sa_start_rec, .sa_stop, .sa_hold, .sa_rd_stb,
        .byte_period_o(byte_period), .mode_o(mode_w), .div_half_o(div_half),
        .ss_do(ss_bus), .ss_di(ss_wdata), .ss_wsel
    );

    rmOKIADPCM_core #(
        .P_VARIANT(V6258), .P_MODE(M_PIN), .P_MODE3_MAP(P_MODE3_MAP), .P_MODE3_SHIFT(P_MODE3_SHIFT),
        .P_OVF(P_OVF), .P_NCH(1), .P_SS(P_SS), .P_CH_INIT(1'b1), .P_CH_INIT_LAW(CENTRO_E_INDICE),
        .P_CH_INIT_IDX_PORT(P6258_PTR_LAW != PTR_ZERO),
        .P_RST_PRED(P6258_CENTER), .P_RST_FREEZE(P_RST_FREEZE), .P_OUT_RST(P_OUT_RST), .P_TBL_SRC(P_TBL_SRC),
        .P_SS_W(SS_W), .P_SS_F0(F_CORE), .P_SS_NW(SS_WORDS)
    ) u_core (
        .clk, .rst, .core_rst, .ld_stb, .ln_i(ln_w), .ch_i(1'b0), .mode3_i(~mode4b),
        .out_stb, .ch_init_stb, .init_idx_i(init_idx),
        .pcm_o(snd), .pcm_ch_o(pcm_ch_unused), .busy_o(busy_unused),
        .pred_o(pred_w), .s_cur_o(scur_w), .idx_o(idx_w),
        .ss_do(ss_core), .ss_di(ss_wdata), .ss_wsel
    );
    assign snd_sample = out_stb;

    // ------------------------------------------------------------------ serial paths
    generate
        if (P_SER_EN) begin : g_ser
            rmOKI_ser #(
                .P_TW(TW), .P_SOCK_DIV(P6258_SOCK_DIV), .P_SOCK_START(P6258_SOCK_START), .P_SOCK_IDLE(P6258_SOCK_IDLE),
                .P_SOCK_PHASE(LOW_FIRST), .P_DASO_EDGE(P6258_DASO_EDGE), .P_SO_INV(1'b0),
                .P_SICK_EDGE(P6258_SICK_EDGE), .P_ADSI_ORDER(MSB_FIRST), .P_SR_RST(12'd0),
                .P_SCON_EN(1'b0), .P_PCM_IN_REG(1'b1),
                .P_SS(P_SS), .P_SS_W(SS_W), .P_SS_F0(F_SER), .P_SS_NW(SS_WORDS)
            ) u_ser (
                .clk, .cen, .rst, .t_i(t_w), .t_end_i(tend_w), .ev_rise_i(ev_rise), .tx_en,
                .pcm_i(snd), .sick(sick & ~iad_ead), .adsi(adsi & ~iad_ead),
                .sr_in_o(sr_in_unused), .pcm_in_o(pcm_in),
                .sock(ser_sock), .so(ser_so), .scon_n(ser_scon_unused),
                .ss_do(ss_ser), .ss_di(ss_wdata), .ss_wsel
            );
        end else begin : g_noser
            assign sr_in_unused = '0; assign pcm_in = 12'd2048; assign ser_sock = P6258_SOCK_IDLE; assign ser_so = 1'b0;
            assign ser_scon_unused = 1'b1; assign ss_ser = '0;
        end
    endgenerate
    assign sock = ser_sock;
    assign daso = ser_so;

    // ------------------------------------------------------------------ quantiser (recording)
    generate
        if (P_ENC_EN) begin : g_enc
            rmOKIADPCM_enc #(
                .P_MODE(M_PIN), .P_MODE3_MAP(P_MODE3_MAP), .P_MODE3_SHIFT(P_MODE3_SHIFT),
                .P_Q_RULE(P_Q_RULE), .P_Q_SAT(P_Q_SAT), .P_Q_ZERO(P_Q_ZERO), .P_D0_OUT_3B(D0_ZERO),
                .P_SS(P_SS), .P_SS_W(SS_W), .P_SS_F0(F_ENC), .P_SS_NW(SS_WORDS)
            ) u_enc (
                .clk, .rst, .core_rst, .mode3_i(~mode4b), .ld_x(ana_stb), .x_i(pcm_in), .ana_stb,
                .pred_i(pred_w), .s_cur_i(scur_w), .q_code_o(q_code), .q_pins_o(q_pins_unused),
                .ss_do(ss_enc), .ss_di(ss_wdata), .ss_wsel
            );
        end else begin : g_noenc
            assign q_code = '0; assign q_pins_unused = '0; assign ss_enc = '0;
        end
    endgenerate

    // ------------------------------------------------------------------ stand-alone
    generate
        if (P6258_SA) begin : g_sa
            rmOKI_6258_mem #(
                .P6258_MEM(P6258_MEM), .P6258_MEM_ADDR_AT(P6258_MEM_ADDR_AT), .P6258_MEM_WE_AT(P6258_MEM_WE_AT),
                .P6258_MEM_WE_W(P6258_MEM_WE_W), .P6258_MEM_RD_AT(P6258_MEM_RD_AT),
                .P6258_SFR_W(P6258_SFR_W), .P6258_SFR_USED(P6258_SFR_USED), .P6258_CHATTER(P6258_CHATTER),
                .P6258_2HZ_SOURCE(P6258_2HZ_SOURCE), .P6258_VDS(P6258_VDS), .P6258_PTR_PER_CHANNEL(P6258_PTR_PER_CHANNEL),
                .P6258_ADDR_RAM_MLAB(P6258_ADDR_RAM_MLAB),
                .P_SS(P_SS), .P_SS_W(SS_W), .P_SS_F0(F_MEM), .P_SS_NW(SS_WORDS)
            ) u_mem (
                .clk, .cen, .rst, .ac_s(core_rst),
                .rec_play, .st_sp, .pause, .frst, .vds, .ca, .d_sram, .rams, .d_i(din),
                .a_out, .ras_oe_n, .cas_n, .we_n, .fst_sel, .recm_ovr, .hz2,
                .sa_start_play, .sa_start_rec, .sa_stop, .sa_hold, .sa_rd_stb,
                .t_i(t_w), .t_end_i(tend_w), .ev_rise_i(ev_rise), .byte_period_i(byte_period), .mode_i(mode_w),
                .ss_do(ss_mem), .ss_di(ss_wdata), .ss_wsel
            );
            assign recm    = sa_en & recm_ovr ? hz2 : recm_bus;
            assign ovf_fst = sa_en & (mode_w == 2'd0) ? fst_sel : ovf;   // in standby the flag, elsewhere OVF [READ] [94] p. 458
        end else begin : g_nosa
            assign sa_start_play = 1'b0; assign sa_start_rec = 1'b0; assign sa_stop = 1'b0; assign sa_hold = 1'b0; assign sa_rd_stb = 1'b0;
            assign fst_sel = 1'b0; assign recm_ovr = 1'b0; assign hz2 = 1'b0;
            assign a_out = '0; assign ras_oe_n = 1'b1; assign cas_n = 1'b1; assign we_n = 1'b1;
            assign ss_mem = '0;
            assign recm = recm_bus;
            assign ovf_fst = ovf;
        end
    endgenerate

    // ------------------------------------------------------------------ save state: the only read point
    assign ss_all = ss_core | ss_bus | ss_ser | ss_mem | ss_enc;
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
    wire unused_ok = (^pcm_ch_unused) ^ busy_unused ^ (^idx_w) ^ (^scur_w) ^ (^pcm_in) ^ ana_stb ^ (^sr_in_unused) ^ ser_scon_unused ^ (^q_pins_unused) ^ (^div_half) ^
                     rec_play ^ st_sp ^ pause ^ vds ^ frst ^ (^ca) ^ d_sram ^ (^rams) ^ mpu ^ byte_period ^ (^mode_w) ^ fst_sel ^ recm_ovr ^ hz2 ^
                     sa_start_play ^ sa_start_rec ^ sa_stop ^ sa_hold ^ sa_rd_stb;
    /* verilator lint_on UNUSEDSIGNAL */
endmodule
