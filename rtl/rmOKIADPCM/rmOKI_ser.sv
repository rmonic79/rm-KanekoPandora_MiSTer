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
// rtl/rmOKI_ser.sv  -  serial paths of the MSM5218 and the MSM6258
//
// Serial PCM input ADSI + SICK (12-bit shift register, "if more than 12 pulses arrive
// the last 12 count": free with 12 stages and no counter), serial PCM output
// DASO/MSB-SO + SOCK (12 bits, MSB first), inverted SCON (5218 only).
//
// M10K = 0: THIS module carries the attribute against the automatic recognition of
// shift registers (SPECIFICATION section 2.2): sr_in and sr_out are exactly the
// construct that becomes altshift_taps, that is memory. The same attribute sits on
// rmOKI_6258_mem.sv for sfr (second module).
//
// SICK is ASYNCHRONOUS: two cascaded registers in the clk domain and an edge detector,
// never used as a clock (docs/11 section 3.6). ADSI is sampled at the instant of the
// detected edge (docs/11 section 3.6), that is two clk cycles after the real edge.
//
// Timing of the output train (t = phase of the VCK period, from the counter of the
// surrounding logic):
//   5218: SOCK = fosc/2 (192 kHz [READ] [94] p. 423), bit k at t = 10 + 2k, SOCK low at
//         10+2k and high at 11+2k (LOW_FIRST), last rising edge at t = 33; the bit is
//         valid BEFORE the positive edge: the data changes on the falling edge (P_DASO_EDGE = 1).
//   6258: SOCK = fosc/16 ([MEASURED] at the pins of the 6258 reference), first FALLING edge 32 periods
//         after the rising edge of VCK; the data changes on the RISING edge of SOCK and is
//         valid on the falling one (P_DASO_EDGE = 0, majority reading). For the first edge
//         at 32 to be a falling one the idle level is high [ASSUMED] (P_SOCK_IDLE = 1).
// The transmitted word is pcm_i (the output register of the core), loaded at the start
// of the train; MSB first ([READ] [94] p. 437 Figure 18).
// ---------------------------------------------------------------------------
(* altera_attribute = "-name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module rmOKI_ser
    import rmOKIADPCM_pkg::*;
#(
    parameter int            P_TW          = 7,          // width of the phase counter of the surrounding logic
    parameter int            P_SOCK_DIV    = 2,          // 2 (5218 [READ]) / 16 (6258 [MEASURED])
    parameter int            P_SOCK_START  = 10,         // 10 (5218) / 32 (6258): first instant of the train
    parameter bit            P_SOCK_IDLE   = 1'b0,       // idle level of SOCK
    parameter sock_phase_e   P_SOCK_PHASE  = LOW_FIRST,
    parameter bit            P_DASO_EDGE   = 1'b1,       // 1: the data changes on the first edge of the SOCK period
    parameter bit            P_SO_INV      = 1'b0,
    parameter edge_e         P_SICK_EDGE   = RISING,
    parameter order_e        P_ADSI_ORDER  = MSB_FIRST,
    parameter logic [11:0]   P_SR_RST      = 12'd0,      // P5218_SR_RST
    parameter bit            P_SCON_EN     = 1'b1,       // 5218: inverted SCON
    parameter int            P_SCON_T      = 5,          // [READ] 13 us = 5 T
    parameter int            P_SCON_W      = 1,          // [ASSUMED] narrow pulse
    parameter bit            P_PCM_IN_REG  = 1'b0,       // 6258: word latched at the rising edge of VCK (pcm_in)
    parameter bit            P_SS          = 1'b1,
    parameter ss_w_t         P_SS_W        = '0,
    parameter int            P_SS_F0       = 0,
    parameter int            P_SS_NW       = 1,
    parameter  int SDW = (P_SOCK_DIV > 2) ? $clog2(P_SOCK_DIV) : 1
)(
    input  logic                  clk,
    input  logic                  cen,
    input  logic                  rst,
    input  logic [P_TW-1:0]       t_i,          // current phase of the VCK period
    input  logic [P_TW-1:0]       t_end_i,      // T_END (for the events at t == 0)
    input  logic                  ev_rise_i,    // the cen on which VCK rises
    input  logic                  tx_en,        // the output train is generated (5218: DAS; 6258: PLAY)
    input  logic [11:0]           pcm_i,        // word to transmit (pcm_o of the core)
    input  logic                  sick,         // serial input clock (asynchronous)
    input  logic                  adsi,         // serial input data
    output logic [11:0]           sr_in_o,      // received word (5218: read by the quantiser)
    output logic [11:0]           pcm_in_o,     // 6258: word latched at the rising edge of VCK
    output logic                  sock,
    output logic                  so,           // DASO / MSB-SO
    output logic                  scon_n,
    output logic [P_SS_NW*32-1:0] ss_do,
    input  logic [31:0]           ss_di,
    input  logic [P_SS_NW-1:0]    ss_wsel
);
    localparam int HALF = P_SOCK_DIV / 2;
    localparam int T0   = P_SOCK_START - (P_DASO_EDGE ? 0 : HALF);   // start of the first period of the train
    generate
        if (P_SOCK_DIV < 2 || (P_SOCK_DIV % 2) != 0) begin : g_err_div
            // GUARD: rmOKI_ser: P_SOCK_DIV must be even and >= 2
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (T0 < 0) begin : g_err_t0
            // GUARD: rmOKI_ser: P_SOCK_START too small for the phase of the data
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
    endgenerate

    // event "the cen that brings t to K" (same convention as rmOKIADPCM_tick)
    function automatic logic ev_at(input int k);
        return cen & (t_i == ((k == 0) ? t_end_i : P_TW'(k - 1)));
    endfunction

    // ------------------------------------------------------------------ registers
    (* ramstyle = "logic" *) logic [11:0] sr_in;
    (* ramstyle = "logic" *) logic [11:0] sr_out;
    logic [1:0]     sick_sync;
    logic           sick_d;
    logic [11:0]    pcm_in;
    logic [SDW-1:0] sock_div;
    logic           sock_r;
    logic [3:0]     sock_bit;     // 0..11 = period in progress, 12 = idle
    logic           scon_r;

    wire sick_edge = (P_SICK_EDGE == RISING) ? (sick_sync[1] & ~sick_d) : (~sick_sync[1] & sick_d);
    wire tx_active = (sock_bit != 4'd12);
    wire last_div  = (sock_div == SDW'(P_SOCK_DIV - 1));
    // level of SOCK inside the period: first half / second half
    wire first_lvl = (P_DASO_EDGE ? 1'b0 : 1'b1) ^ (P_SOCK_PHASE == HIGH_FIRST);
    wire lvl_now   = (int'(sock_div) < HALF) ? first_lvl : ~first_lvl;

    function automatic int fpos(input int f); return ss_pos(P_SS_W, P_SS_F0 + f); endfunction
    // the optional fields (pcm_in, scon) have width 0 when off: the position is used only if they exist
    localparam int P_SRIN = fpos(0), P_SSYNC = fpos(1), P_SD = fpos(2), P_PCMIN = P_PCM_IN_REG ? fpos(4) : 0,
                   P_SROUT = fpos(5), P_SDIV = fpos(6), P_SOCK = fpos(7), P_SBIT = fpos(8), P_SCON = P_SCON_EN ? fpos(9) : 0;
    function automatic logic ss_we_f(input int p); return P_SS ? ss_wsel[p / 32] : 1'b0; endfunction
    wire ss_any = P_SS & (|ss_wsel);

    // ------------------------------------------------------------------ serial input
    always_ff @(posedge clk) begin
        if (rst) begin
            sr_in <= P_SR_RST; sick_sync <= 2'b00; sick_d <= 1'b0; pcm_in <= '0;
        end else if (ss_any) begin
            if (ss_we_f(P_SRIN))  sr_in     <= ss_di[(P_SRIN  % 32) +: 12];
            if (ss_we_f(P_SSYNC)) sick_sync <= ss_di[(P_SSYNC % 32) +: 2];
            if (ss_we_f(P_SD))    sick_d    <= ss_di[(P_SD    % 32) +: 1];
            if (P_PCM_IN_REG && ss_we_f(P_PCMIN)) pcm_in <= ss_di[(P_PCMIN % 32) +: 12];
        end else begin
            sick_sync <= {sick_sync[0], sick};      // every clk cycle, NOT on cen
            sick_d    <= sick_sync[1];
            if (sick_edge) begin
                if (P_ADSI_ORDER == MSB_FIRST) sr_in <= {sr_in[10:0], adsi};
                else                           sr_in <= {adsi, sr_in[11:1]};
            end
            if (P_PCM_IN_REG && ev_rise_i) pcm_in <= sr_in;   // "DATA LATCHED INTO MSM6258" at the rising edge of VCK
        end
    end
    assign sr_in_o  = sr_in;
    assign pcm_in_o = P_PCM_IN_REG ? pcm_in : sr_in;

    // ------------------------------------------------------------------ serial output
    always_ff @(posedge clk) begin
        if (rst) begin
            sr_out <= '0; sock_div <= '0; sock_r <= P_SOCK_IDLE; sock_bit <= 4'd12; scon_r <= 1'b1;
        end else if (ss_any) begin
            if (ss_we_f(P_SROUT)) sr_out   <= ss_di[(P_SROUT % 32) +: 12];
            if (ss_we_f(P_SDIV))  sock_div <= ss_di[(P_SDIV  % 32) +: SDW];
            if (ss_we_f(P_SOCK))  sock_r   <= ss_di[(P_SOCK  % 32) +: 1];
            if (ss_we_f(P_SBIT))  sock_bit <= ss_di[(P_SBIT  % 32) +: 4];
            if (P_SCON_EN && ss_we_f(P_SCON)) scon_r <= ss_di[(P_SCON % 32) +: 1];
        end else begin
            if (P_SCON_EN) begin
                if (ev_at(P_SCON_T))            scon_r <= 1'b0;
                if (ev_at(P_SCON_T + P_SCON_W)) scon_r <= 1'b1;
            end
            if (ev_at(T0) && tx_en) begin
                // start of the train: load the word, first bit (MSB) presented, period 0
                sr_out <= pcm_i; sock_bit <= 4'd0; sock_div <= '0;
                sock_r <= (P_DASO_EDGE ? 1'b0 : 1'b1) ^ (P_SOCK_PHASE == HIGH_FIRST);
            end else if (cen && tx_active) begin
                if (last_div) begin
                    sock_div <= '0;
                    if (sock_bit == 4'd11) begin
                        sock_bit <= 4'd12; sock_r <= P_SOCK_IDLE;       // end of the train
                    end else begin
                        sock_bit <= sock_bit + 4'd1;
                        sr_out   <= {sr_out[10:0], 1'b0};               // next bit (MSB first)
                        sock_r   <= first_lvl;
                    end
                end else begin
                    sock_div <= sock_div + 1'b1;
                    sock_r   <= (int'(sock_div) + 1 < HALF) ? first_lvl : ~first_lvl;
                end
            end
        end
    end
    // (lvl_now is the combinational form; the register sock_r anticipates it by one cen)
    /* verilator lint_off UNUSEDSIGNAL */
    wire lvl_unused = lvl_now;
    /* verilator lint_on UNUSEDSIGNAL */

    assign sock   = sock_r;
    assign so     = P_SO_INV ? ~sr_out[11] : sr_out[11];
    assign scon_n = P_SCON_EN ? scon_r : 1'b1;

    generate
        if (P_SS) begin : g_ss
            always_comb begin
                ss_do = '0;
                ss_do[P_SRIN +: 12] = sr_in;
                ss_do[P_SSYNC +: 2] = sick_sync;
                ss_do[P_SD +: 1]    = sick_d;
                if (P_PCM_IN_REG) ss_do[P_PCMIN +: 12] = pcm_in;
                ss_do[P_SROUT +: 12] = sr_out;
                ss_do[P_SDIV +: SDW] = sock_div;
                ss_do[P_SOCK +: 1]   = sock_r;
                ss_do[P_SBIT +: 4]   = sock_bit;
                if (P_SCON_EN) ss_do[P_SCON +: 1] = scon_r;
            end
        end else begin : g_nss
            assign ss_do = '0;
        end
    endgenerate
endmodule
