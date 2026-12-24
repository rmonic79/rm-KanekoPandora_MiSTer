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
// rtl/rmOKI_6295_voice.sv  -  MSM6295: command bus, voice table, path towards the
// ROM, four register groups per channel, decoding turn, Horner attenuator and mix on
// its OWN 14-bit adder, reset.
//
// Source: docs/12 PART 2 and SPECIFICATION section 2.2.1 (the sequence clock by clock).
//
// Three machines, three grids:
//  - the BUS (clk): two states WAIT_1st / WAIT_2nd (docs/12 section 2.4.1): the byte
//    with I7 = 1 is the first byte of a start, with I7 = 0 it is a stop; the 2nd
//    byte carries the channel (one-hot, ch1 = I4) and the attenuation. Two-stage
//    synchronisers on CS/WR/RD, a third one on WR for the edge and on CS for the level it
//    had with WR still low; the data is sampled with the edge.
//  - the FETCH (cen): at smp_cnt == P6295_SLOT_OFS[c] the channel c that has to
//    consume the HIGH nibble of the next byte presents cur_addr on the bus and
//    reads D0-D7 after P6295_ROM_LAT periods (tAD = 5 tCYC + 90 ns, [READ] [94]
//    p. 68). In the free window [P6295_DEC_T0, T_END - ROM_LAT - 1] the same
//    path reads the 6 bytes of the voice (SA1..SA3, EA1..EA3 at phrase x 8) of a
//    started channel: the table is a unit of its own ([READ] [94] p. 73).
//  - the TURN (clk): it starts with the cen that closes period P6295_DEC_T0 = 30 (the
//    clock that loads the byte of the last slot) and, for ch =
//    0..3 in a fixed order, does DEC (ld_stb to the core plus the NINE micro-steps, with
//    out_stb in the last one), ATT (9 Horner micro-steps on bit k = 0..8 of the
//    coefficient, from the LOW bit: [CORRECTION, bench 2 N3], k = 0 is a LOAD),
//    MIX (1 clock); then OUT (mix law, limiting on the CENTRED value,
//    return to natural binary). 4 x (11 + 9 + 1) + 1 = 85 clk cycles.
//    The DEC lasts 11 clocks (the load strobe plus the nine micro-steps plus ONE
//    of margin): they were 8 until 2026-09-29, when the core went from
//    seven to nine micro-steps to break the cone of the adder. pred is written
//    at clock 8 of the DEC, out_stb is at clock 10: the margin is the same as before
//    (two clocks). The number of SAMPLES and the sampling frequency do NOT
//    change: the turn stays entirely inside the window
//    [DEC_T0 = 30, T_END = 131] measured in periods of fosc, each of which
//    is worth many clk cycles. Gap 0 intact.
//
// The 6295 works RE-CENTRED (SPECIFICATION section 0.10): x = {~pred[11], pred[10:0]},
// everything signed on 14 bits, limiting to +2047 / -2048, then snd = mix + 2048
// by inversion of bit 11. A mute channel gives x = 0 -> snd = 2048 (G19).
//
// No '*' operator: the attenuator is Horner (DSP = 0 by structure). No array without
// an attribute: the per-channel banks are explicit register groups
// with ramstyle = "logic" ([ARBITRATION C13]). The bit of the coefficient is
// REGISTERED (att_bit_r) so that the cone of the adder stays at one level of mux.
//
// Start (docs/12 section 2.8.4, [INTERPRETATION declared]): busy rises P6295_BUSY_MUL
// x n periods of fosc after the write of the 2nd byte (counter start_dly, 7 bits:
// 75 max); the channel enters decoding at the first sample boundary in which busy
// is high and its voice has been read from the table; the voice comes out at the end of
// the turn of that sample. The printed "48 x n" is not realised as a counter
// (240 does not fit in 7 bits: the inventory of docs/12 section 2.13 and the printed number
// cannot be reconciled) and is declared in the delivery. Stop: at the sample boundary
// following the write ([READ] "stops all the next sample").
// ---------------------------------------------------------------------------
module rmOKI_6295_voice
    import rmOKIADPCM_pkg::*;
#(
    parameter int            P6295_SMP_MUL        = 33,        // [READ] [94] p. 78
    parameter int            P6295_BUSY_MUL       = 15,        // [READ]
    parameter int            P6295_N_SS_H         = 4,         // [READ]
    parameter int            P6295_N_SS_L         = 5,         // [READ]
    parameter att_tbl_t      P6295_ATT_NUM        = P6295_ATT_NUM_DFLT,
    parameter int            P6295_ATT_SHIFT      = 8,         // only 8: the coefficients are 9 bits wide
    parameter bit            P6295_ATT_ROUND      = 1'b0,      // [UNKNOWN] 0 = arithmetic truncation
    parameter int            P6295_MIX_LAW        = 0,         // [UNKNOWN] 0 clips, 1 >>>2, 2 both, 3 wraps
    parameter int            P6295_MIX_W          = 14,        // [COMPUTED]
    parameter int            P6295_MIX_CLIP_HI    = 2047,      // [UNKNOWN] extremes of the CENTRED value
    parameter int            P6295_MIX_CLIP_LO    = -2048,
    parameter int            P6295_DEC_T0         = 30,        // [ASSUMED] >= SLOT_OFS[3] + ROM_LAT + 1
    parameter bit            P6295_BUSY_BIT0_IS_CH1 = 1'b1,    // [MEASURED] at the pins of a black-box reference
    parameter bit            P6295_EA_INCLUSIVE   = 1'b1,      // [UNKNOWN]
    parameter bit            P6295_END_STOPS_BUSY = 1'b1,      // [UNKNOWN]
    parameter bit            P6295_RESTART_ACTIVE = 1'b1,      // [NO MANUFACTURER SOURCE] 1 = ignores a start on a channel that is busy or starting (from the 2nd byte to the end of the phrase: the two 6295 references differ, the one observed through a recorded program ignores and the one measured at the pins reloads; docs/12 I32); 0 = reloads
    parameter int            P6295_SECOND_BYTE_LAW = 0,        // [UNKNOWN] 0 = the second first-byte replaces
    parameter bit            P6295_RESET_CLEARS_SEQ = 1'b1,    // [UNKNOWN]
    parameter int            P6295_MULTI_START    = 0,         // [UNKNOWN] 0 = lowest index, 2 = none
    parameter bit            P6295_PRE_SILENCE    = 1'b0,      // only 0: before the voice the centre comes out
    parameter int            P6295_RESET_CYCLES   = 0,         // only 0
    parameter int            P6295_ROM_LAT        = 5,         // [COMPUTED] from tAD
    parameter slot_t         P6295_SLOT_OFS       = P6295_SLOT_OFS_DFLT,
    parameter bit            P6295_SLOT_ORDER     = 1'b0,      // only 0 = fixed
    parameter bit            P_NIB_HI_FIRST       = 1'b1,      // [READ] derived: high nibble first
    parameter bit            P_SS                 = 1'b1,
    parameter ss_w_t         P_SS_W               = '0,
    parameter int            P_SS_F0              = 0,
    parameter int            P_SS_NW              = 1
)(
    input  logic                  clk,
    input  logic                  cen,
    input  logic                  rst,
    input  logic                  res_pin,      // RESET bar: active LOW, asynchronous
    input  logic                  ss,           // 1: n = 4; 0: n = 5
    // CPU bus
    input  logic [7:0]            ibus_in,
    output logic [3:0]            ibus_out,
    output logic                  ibus_oe,
    input  logic                  cs_n,
    input  logic                  wr_n,
    input  logic                  rd_n,
    // ROM
    output logic [17:0]           rom_addr,
    input  logic [7:0]            rom_data,
    input  logic                  rom_ok,
    // output
    output logic [11:0]           snd,
    output logic signed [13:0]    snd_mix,      // sum of the four voices BEFORE the 12-bit limit, signed, 0 = rest (1.1)
    output logic                  snd_sample,
    // towards the core (P_NCH = 4)
    output logic                  ld_stb,
    output logic [3:0]            ln_o,
    output logic [1:0]            ch_o,
    output logic                  out_stb,
    output logic                  core_rst,
    output logic                  ch_init_stb,
    input  logic [12*4-1:0]       pcm_ch_i,     // the four output registers of the core
    // save state
    output logic [P_SS_NW*32-1:0] ss_do,
    input  logic [31:0]           ss_di,
    input  logic [P_SS_NW-1:0]    ss_wsel
);
    // ------------------------------------------------------------------ guards
    localparam int SLOT3 = slot_get(P6295_SLOT_OFS, 3);
    generate
        if (P6295_DEC_T0 < SLOT3 + P6295_ROM_LAT + 1) begin : g_err_dec
            // GUARD: rmOKI_6295_voice: P6295_DEC_T0 must be at least SLOT_OFS[3] + ROM_LAT + 1 (docs/12 section 2.8.3)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6295_ATT_SHIFT != 8) begin : g_err_sh
            // GUARD: rmOKI_6295_voice: P6295_ATT_SHIFT: only 8 is realised (9 Horner micro-steps)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6295_MIX_W != 14) begin : g_err_mw
            // GUARD: rmOKI_6295_voice: P6295_MIX_W: only 14 is realised
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6295_MIX_LAW < 0 || P6295_MIX_LAW > 3) begin : g_err_ml
            // GUARD: rmOKI_6295_voice: P6295_MIX_LAW admits 0..3
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6295_PRE_SILENCE || P6295_RESET_CYCLES != 0 || P6295_SLOT_ORDER || P6295_SECOND_BYTE_LAW != 0) begin : g_err_nr
            // GUARD: rmOKI_6295_voice: PRE_SILENCE, RESET_CYCLES, SLOT_ORDER, SECOND_BYTE_LAW: only the default is realised
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6295_MULTI_START == 1) begin : g_err_ms
            // GUARD: rmOKI_6295_voice: P6295_MULTI_START = 1 (start all) is not realised: a single ch_init per clock
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6295_BUSY_MUL * P6295_N_SS_L > 127) begin : g_err_bm
            // GUARD: rmOKI_6295_voice: BUSY_MUL x n must fit in 7 bits
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
    endgenerate

    localparam int MW = 14;
    localparam int PH_IDLE = 0, PH_DEC = 1, PH_ATT = 2, PH_MIX = 3, PH_OUT = 4;

    // ------------------------------------------------------------------ per-channel registers: four explicit groups
    (* ramstyle = "logic" *) logic [17:0] cur_addr [0:3];
    (* ramstyle = "logic" *) logic [17:0] end_addr [0:3];
    (* ramstyle = "logic" *) logic [7:0]  byte_buf [0:3];
    (* ramstyle = "logic" *) logic        nib_sel  [0:3];
    (* ramstyle = "logic" *) logic [3:0]  att      [0:3];
    (* ramstyle = "logic" *) logic        busy     [0:3];
    (* ramstyle = "logic" *) logic [6:0]  start_dly[0:3];
    // turn, attenuator, mix
    logic signed [MW-1:0] mix_acc, att_acc;
    logic [3:0]  att_cnt;
    logic [2:0]  turn_ph;
    logic [1:0]  turn_ch;
    logic [11:0] snd_out;
    // the mix as it is before the limit to 12 bits, held like snd_out: for a host mixer that has more headroom than the
    // 12-bit DAC. snd is always the limited (and recentred) value of snd_mix; what the real chip does when the sum of
    // the voices exceeds 12 bits is [UNKNOWN] (docs/12 section 2.9.3)
    logic signed [MW-1:0] mix_out;
    // timing
    logic [7:0]  smp_cnt;
    logic        irst;
    // fetch from the ROM
    logic [3:0]  slot_fsm;      // 0 idle, 1 channel fetch, 2 table read
    logic [2:0]  rom_lat_cnt;
    logic [17:0] a_out;
    logic [1:0]  fetch_ch;
    // voice table and commands
    logic [2:0]  tab_state;     // 0 idle, 1..6 = byte k-1 being read
    logic [6:0]  phrase_lat;
    logic        seq_state;     // 0 WAIT_1st, 1 WAIT_2nd
    // bus
    logic [1:0]  cs_q, rd_q, wr_q;
    logic        wr_q3, cs_q3;
    logic [7:0]  i_lat;
    logic [3:0]  d_out;
    logic [1:0]  res_q;
    // tail
    logic        att_bit_r;
    logic [3:0]  stop_pend;
    logic [1:0]  tab_ch;
    logic [3:0]  act;
    logic [3:0]  start_pend;

    // ------------------------------------------------------------------ timing: constants chosen by the SS pin
    wire signed [31:0] n_w = ss ? P6295_N_SS_H : P6295_N_SS_L;
    wire [7:0]   t_end   = ss ? 8'(P6295_SMP_MUL * P6295_N_SS_H - 1) : 8'(P6295_SMP_MUL * P6295_N_SS_L - 1);
    wire [6:0]   busy_t  = ss ? 7'(P6295_BUSY_MUL * P6295_N_SS_H)    : 7'(P6295_BUSY_MUL * P6295_N_SS_L);
    // slow ROM: while a read has finished its ROM_LAT periods and rom_ok is still low, the time of the chip (sample
    // counter, slots, sample boundaries, busy delay, start of the turn) stands still: no slot is skipped and no old
    // byte is used again. With rom_ok high within ROM_LAT periods (tAD) cen_i is cen.
    wire         rom_wait = (slot_fsm != 4'd0) & (rom_lat_cnt == 3'(P6295_ROM_LAT)) & ~rom_ok;
    wire         cen_i   = cen & ~rom_wait;
    // one increment only for the four channel pointers and for the table pointer: rom_addr is the pointer in use
    wire [18:0]  ra_inc  = {1'b0, rom_addr} + 19'd1;
    // the turn starts with the cen that CLOSES period DEC_T0: it is the clock that loads the byte of the last slot
    // (SLOT_OFS[3] + ROM_LAT + 1), so every channel decodes the byte just read at any clk / fosc ratio
    wire         ev_dec  = cen_i & (smp_cnt == 8'(P6295_DEC_T0));
    wire [7:0]   t_tab_hi = t_end - 8'(P6295_ROM_LAT + 1);                  // last useful instant for a table byte
    wire         tab_win = (smp_cnt >= 8'(P6295_DEC_T0)) & (smp_cnt < t_tab_hi);
    wire         res_s   = res_q[1];

    // ------------------------------------------------------------------ bus
    // the write counts if CS was low in the last sample in which WR was low: CS may rise together with WR
    // (tCWH = 0 ns minimum, [READ] [94] p. 68). cs_q3 is cs_q[1] of one clock before, as wr_q3 is of wr_q[1].
    wire wr_rise = wr_q[1] & ~wr_q3 & ~cs_q3;
    wire is_stop = ~seq_state & ~ibus_in[7];
    wire is_ph1  = ~seq_state &  ibus_in[7];
    wire is_ph2  =  seq_state;
    logic [1:0] st_ch;  logic st_ok;
    always_comb begin                                             // channel of the 2nd byte: one-hot, ch1 = I4
        st_ok = 1'b1; st_ch = 2'd0;
        case (ibus_in[7:4])
            4'b0001: st_ch = 2'd0;
            4'b0010: st_ch = 2'd1;
            4'b0100: st_ch = 2'd2;
            4'b1000: st_ch = 2'd3;
            4'b0000: st_ok = 1'b0;
            default: begin                                        // more than one [UNKNOWN]: P6295_MULTI_START
                if (P6295_MULTI_START == 2) st_ok = 1'b0;
                else if (ibus_in[4]) st_ch = 2'd0; else if (ibus_in[5]) st_ch = 2'd1; else if (ibus_in[6]) st_ch = 2'd2; else st_ch = 2'd3;
            end
        endcase
    end
    wire do_start = wr_rise & is_ph2 & st_ok & ~irst;

    // ------------------------------------------------------------------ fetch: who needs a byte in this sample
    // the byte is needed in the sample in which the nibble that comes FIRST is consumed (nib_sel = 0)
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic need_byte(input int c);
        return act[c] & ~nib_sel[c];
    endfunction
    function automatic logic at_slot(input int c);
        return cen_i & (smp_cnt == 8'(slot_get(P6295_SLOT_OFS, c)));
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    logic        slot_go;  logic [1:0] slot_ch;
    /* verilator lint_off UNUSEDSIGNAL */
    always_comb begin
        slot_go = 1'b0; slot_ch = 2'd0;
        for (int c = 0; c < 4; c++) if (at_slot(c) && need_byte(c)) begin slot_go = 1'b1; slot_ch = 2'(c); end
    end
    /* verilator lint_on UNUSEDSIGNAL */
    wire fetch_done = cen & (slot_fsm != 4'd0) & (rom_lat_cnt == 3'(P6295_ROM_LAT)) & rom_ok;
    wire fetch_end  = fetch_done & (slot_fsm == 4'd1);           // channel byte read
    wire tab_byte   = fetch_done & (slot_fsm == 4'd2);           // table byte read
    // end of the phrase: at the moment in which a byte beyond the end address would be needed.
    //
    // MEASUREMENT 2026-09-29 (m6295, Slow 1100mV -40C): with the core fixed, the worst path of the chip
    // became this one, and it was worth 9.132 ns of data delay with slack 1.119. Eight levels:
    //   act -> need_byte -> priority chain of slot_go/slot_ch -> 4:1 mux of cur_addr and end_addr
    //   -> 18-BIT COMPARE (three levels) -> enable of a_out
    // The 18-bit compare stood in line with the channel choice, inside the same clock cycle.
    // Now it is done PER CHANNEL in a REGISTER (pe_q, four flip-flops): the compare lives on its own
    // between registers and the cone gets shorter by four levels.
    //
    // BEHAVIOUR: pe_q is the snapshot of the compare of ONE clock cycle before. cur_addr[c] changes
    // only when a byte of that channel is consumed (fetch_done) or when the table loads the voice, and
    // the next slot of the same channel is a whole SAMPLE away (hundreds of clock cycles):
    // the cycle of delay is not observable. The instants do not overlap even by construction:
    // the slots are at smp_cnt = 0, 8, 16, 24 and a read ends ROM_LAT = 5 after its start,
    // while the table reads are in the window smp_cnt >= DEC_T0 = 30.
    //
    // pe_q does NOT enter the save-state map: it is a pure function of cur_addr and end_addr, which are
    // there, and it regenerates at the next clock cycle - the same category as iram_q and we_r of the
    // 6258 stand-alone.
    logic [3:0] pe_q;
    always_ff @(posedge clk) begin
        if (rst) pe_q <= '0;
        else for (int c = 0; c < 4; c++)
            pe_q[c] <= P6295_EA_INCLUSIVE ? (cur_addr[c] > end_addr[c]) : (cur_addr[c] >= end_addr[c]);
    end
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic past_end(input int c);
        return pe_q[c];
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    // table read: the next channel waiting
    logic tab_req; logic [1:0] tab_next;
    /* verilator lint_off UNUSEDSIGNAL */
    always_comb begin
        tab_req = 1'b0; tab_next = 2'd0;
        for (int c = 3; c >= 0; c--) if (start_pend[c]) begin tab_req = 1'b1; tab_next = 2'(c); end
    end
    /* verilator lint_on UNUSEDSIGNAL */
    wire tab_go = cen_i & (slot_fsm == 4'd0) & tab_win & (tab_state != 3'd0) & ~slot_go;
    wire tab_start = (tab_state == 3'd0) & tab_req & (slot_fsm == 4'd0) & cen_i & tab_win & ~slot_go;   // a read begins in this clock

    // ------------------------------------------------------------------ turn
    wire        dec_ph  = (turn_ph == 3'(PH_DEC));
    wire        att_ph  = (turn_ph == 3'(PH_ATT));
    wire        mix_ph  = (turn_ph == 3'(PH_MIX));
    wire        out_ph  = (turn_ph == 3'(PH_OUT));
    wire [11:0] pcm_t   = pcm_ch_i[12*turn_ch +: 12];
    wire signed [11:0] x_t = act[turn_ch] ? $signed({~pcm_t[11], pcm_t[10:0]}) : 12'sd0;   // re-centring: one bit
    wire signed [MW-1:0] x_ext = MW'(x_t);
    // bit k of the coefficient of the channel in turn, read for the NEXT clock
    wire [3:0]  k_next  = att_ph ? att_cnt + 4'd1 : 4'd0;
    (* romstyle = "logic" *) logic [ATT_VW-1:0] num_q;
    always_comb num_q = P6295_ATT_NUM[att[turn_ch]*ATT_VW +: ATT_VW];
    wire        bit_next = num_q[k_next[3:0]];
    // the OWN 14-bit adder
    // CAUTION: the arithmetic shift is done on a SIGNED signal and outside any expression
    // with an unsigned operand (a ?: with '0 would make the >>> logical: IEEE 1800 11.8.1).
    logic signed [MW-1:0] opa, opb, sum, acc_half, zero_s;
    assign acc_half = att_acc >>> 1;
    assign zero_s   = '0;
    always_comb begin
        opa = zero_s; opb = zero_s;
        if (att_ph) begin
            opa = (att_cnt == 4'd0) ? zero_s : acc_half;
            opb = att_bit_r ? x_ext : zero_s;
        end else if (mix_ph) begin
            opa = (turn_ch == 2'd0) ? zero_s : mix_acc;
            opb = att_acc;
        end
        sum = opa + opb + (att_ph ? MW'(P6295_ATT_ROUND) : MW'(0));
    end
    // mix law, limiting on the centred value, return to natural binary
    logic signed [MW-1:0] mix_law, mix_q;
    logic signed [11:0]   mix_clip;
    assign mix_q = mix_acc >>> 2;
    always_comb begin
        case (P6295_MIX_LAW)
            1, 2:    mix_law = mix_q;
            default: mix_law = mix_acc;
        endcase
        if (P6295_MIX_LAW == 3)                              mix_clip = mix_law[11:0];
        else if (mix_law > MW'(P6295_MIX_CLIP_HI))           mix_clip = 12'(P6295_MIX_CLIP_HI);
        else if (mix_law < MW'(P6295_MIX_CLIP_LO))           mix_clip = 12'(P6295_MIX_CLIP_LO);
        else                                                 mix_clip = mix_law[11:0];
    end
    wire [11:0] snd_next = {~mix_clip[11], mix_clip[10:0]};

    // ------------------------------------------------------------------ save state: positions
    function automatic int fpos(input int f); return ss_pos(P_SS_W, P_SS_F0 + f); endfunction
    localparam int FB = 28;   // first field after the 4 x 7 per channel
    localparam int P_MIX = fpos(FB+0), P_ATA = fpos(FB+1), P_ATC = fpos(FB+2), P_TPH = fpos(FB+3), P_TCH = fpos(FB+4), P_SND = fpos(FB+5),
                   P_SMP = fpos(FB+6), P_IRST = fpos(FB+7),
                   P_SFSM = fpos(FB+8), P_RLC = fpos(FB+9), P_AOUT = fpos(FB+10), P_FCH = fpos(FB+11),
                   P_TABS = fpos(FB+12), P_PHR = fpos(FB+13), P_SEQ = fpos(FB+14),
                   P_CSQ = fpos(FB+15), P_RDQ = fpos(FB+16), P_WRQ = fpos(FB+17), P_WR3 = fpos(FB+18), P_CS3 = fpos(FB+19), P_MXO = fpos(FB+28),
                   P_ILAT = fpos(FB+20), P_DOUT = fpos(FB+21), P_RESQ = fpos(FB+22),
                   P_ABR = fpos(FB+23), P_STP = fpos(FB+24), P_TCHN = fpos(FB+25), P_ACT = fpos(FB+26), P_SPD = fpos(FB+27);
    function automatic logic ss_we_f(input int p); return P_SS ? ss_wsel[p / 32] : 1'b0; endfunction
    wire ss_any = P_SS & (|ss_wsel);

    // ------------------------------------------------------------------ per-channel registers
    generate
        genvar c;
        for (c = 0; c < 4; c++) begin : g_ch
            localparam int PCA = fpos(7*c+0), PEA = fpos(7*c+1), PBB = fpos(7*c+2), PNS = fpos(7*c+3),
                           PAT = fpos(7*c+4), PBU = fpos(7*c+5), PSD = fpos(7*c+6);
            wire sel_bnd  = cen_i & (smp_cnt == t_end - 8'(3 - c)); // the cen "of the channel": the last four of the previous sample
            // start accepted for this channel in this clock cycle: it takes precedence over a fetch in flight, a table
            // byte and the turn (restart gate (g), 15/11/2026: without it, the fetch in flight made cur_addr = pointer + 1
            // and the table was read from there: garbage SA/EA, voice mute or from any address, 6 instants out of 330)
            wire st_acc   = do_start && st_ch == 2'(c) && !(P6295_RESTART_ACTIVE && (busy[c] || start_pend[c] || start_dly[c] != 7'd0));
            always_ff @(posedge clk) begin
                if (rst) begin
                    cur_addr[c] <= '0; end_addr[c] <= '0; byte_buf[c] <= '0; nib_sel[c] <= 1'b0;
                    att[c] <= '0; busy[c] <= 1'b0; start_dly[c] <= '0;
                end else if (ss_any) begin
                    if (ss_we_f(PCA)) cur_addr[c]  <= ss_di[(PCA % 32) +: 18];
                    if (ss_we_f(PEA)) end_addr[c]  <= ss_di[(PEA % 32) +: 18];
                    if (ss_we_f(PBB)) byte_buf[c]  <= ss_di[(PBB % 32) +: 8];
                    if (ss_we_f(PNS)) nib_sel[c]   <= ss_di[(PNS % 32) +: 1];
                    if (ss_we_f(PAT)) att[c]       <= ss_di[(PAT % 32) +: 4];
                    if (ss_we_f(PBU)) busy[c]      <= ss_di[(PBU % 32) +: 1];
                    if (ss_we_f(PSD)) start_dly[c] <= ss_di[(PSD % 32) +: 7];
                end else if (irst) begin
                    busy[c] <= 1'b0; start_dly[c] <= '0; nib_sel[c] <= 1'b0;
                end else begin
                    // start from the bus (clk): the pointer to the voice sits in cur_addr until the table is read
                    if (st_acc) begin
                        att[c]       <= ibus_in[3:0];
                        cur_addr[c]  <= {8'h00, phrase_lat, 3'b000};     // phrase x 8: concatenation [COMPUTED]
                        start_dly[c] <= busy_t;
                        busy[c]      <= 1'b0;
                        nib_sel[c]   <= 1'b0;
                    end
                    // busy delay (cen)
                    if (cen_i && start_dly[c] != 7'd0) begin
                        start_dly[c] <= start_dly[c] - 7'd1;
                        if (start_dly[c] == 7'd1) busy[c] <= 1'b1;
                    end
                    // table read: SA1..SA3 -> cur_addr, EA1..EA3 -> end_addr
                    if (tab_byte && tab_ch == 2'(c) && !st_acc) begin      // the byte in the same clock as the start is discarded
                        case (tab_state)
                            3'd1: cur_addr[c][17:16] <= rom_data[1:0];
                            3'd2: cur_addr[c][15:8]  <= rom_data;
                            3'd3: cur_addr[c][7:0]   <= rom_data;
                            3'd4: end_addr[c][17:16] <= rom_data[1:0];
                            3'd5: end_addr[c][15:8]  <= rom_data;
                            3'd6: end_addr[c][7:0]   <= rom_data;
                            default: ;                                   // 7 = read overtaken: the byte is discarded
                        endcase
                    end
                    // stop and end of phrase, at the sample boundary (the cen of the channel)
                    if (sel_bnd && stop_pend[c]) busy[c] <= 1'b0;
                    if (at_slot(c) && need_byte(c) && past_end(c)) begin
                        if (P6295_END_STOPS_BUSY) busy[c] <= 1'b0;
                    end
                    // byte read from the ROM
                    // a fetch in flight at the moment of the start (same clock: st_acc; later clocks: start_pend) does not touch the pointer
                    if (fetch_end && fetch_ch == 2'(c) && !st_acc && !start_pend[c]) begin
                        byte_buf[c] <= rom_data;
                        // last byte of the ROM (0x3FFFF, carry of the increment): the address does not wrap to 0. It stays
                        // there and the end address goes down by one, so the end-of-phrase comparison (cur_addr > end_addr)
                        // fires as for any other end. 0x3FFFF is read only with the end address at 0x3FFFF (a slot starts
                        // only with cur_addr <= end_addr): clearing its bit 0 is enough.
                        if (ra_inc[18]) end_addr[c][0] <= 1'b0;
                        else            cur_addr[c]    <= ra_inc[17:0];
                    end
                    // consumption of the nibble (turn, clk)
                    if (ld_stb && turn_ch == 2'(c) && !st_acc) nib_sel[c] <= ~nib_sel[c];
                end
            end
        end
    endgenerate

    // ------------------------------------------------------------------ common registers
    always_ff @(posedge clk) begin
        if (rst) begin
            mix_acc <= '0; att_acc <= '0; att_cnt <= '0; turn_ph <= '0; turn_ch <= '0; snd_out <= 12'd2048; mix_out <= '0;
            smp_cnt <= '0; irst <= 1'b1;
            slot_fsm <= '0; rom_lat_cnt <= '0; a_out <= '0; fetch_ch <= '0;
            tab_state <= '0; phrase_lat <= '0; seq_state <= 1'b0;
            cs_q <= 2'b11; rd_q <= 2'b11; wr_q <= 2'b11; wr_q3 <= 1'b1; cs_q3 <= 1'b1; i_lat <= '0; d_out <= '0; res_q <= 2'b00;
            att_bit_r <= 1'b0; stop_pend <= '0; tab_ch <= '0; act <= '0; start_pend <= '0;
        end else if (ss_any) begin
            if (ss_we_f(P_MIX))  mix_acc     <= ss_di[(P_MIX  % 32) +: MW];
            if (ss_we_f(P_ATA))  att_acc     <= ss_di[(P_ATA  % 32) +: MW];
            if (ss_we_f(P_ATC))  att_cnt     <= ss_di[(P_ATC  % 32) +: 4];
            if (ss_we_f(P_TPH))  turn_ph     <= ss_di[(P_TPH  % 32) +: 3];
            if (ss_we_f(P_TCH))  turn_ch     <= ss_di[(P_TCH  % 32) +: 2];
            if (ss_we_f(P_SND))  snd_out     <= ss_di[(P_SND  % 32) +: 12];
            if (ss_we_f(P_MXO))  mix_out     <= $signed(ss_di[(P_MXO  % 32) +: MW]);
            if (ss_we_f(P_SMP))  smp_cnt     <= ss_di[(P_SMP  % 32) +: 8];
            if (ss_we_f(P_IRST)) irst        <= ss_di[(P_IRST % 32) +: 1];
            if (ss_we_f(P_SFSM)) slot_fsm    <= ss_di[(P_SFSM % 32) +: 4];
            if (ss_we_f(P_RLC))  rom_lat_cnt <= ss_di[(P_RLC  % 32) +: 3];
            if (ss_we_f(P_AOUT)) a_out       <= ss_di[(P_AOUT % 32) +: 18];
            if (ss_we_f(P_FCH))  fetch_ch    <= ss_di[(P_FCH  % 32) +: 2];
            if (ss_we_f(P_TABS)) tab_state   <= ss_di[(P_TABS % 32) +: 3];
            if (ss_we_f(P_PHR))  phrase_lat  <= ss_di[(P_PHR  % 32) +: 7];
            if (ss_we_f(P_SEQ))  seq_state   <= ss_di[(P_SEQ  % 32) +: 1];
            if (ss_we_f(P_CSQ))  cs_q        <= ss_di[(P_CSQ  % 32) +: 2];
            if (ss_we_f(P_RDQ))  rd_q        <= ss_di[(P_RDQ  % 32) +: 2];
            if (ss_we_f(P_WRQ))  wr_q        <= ss_di[(P_WRQ  % 32) +: 2];
            if (ss_we_f(P_WR3))  wr_q3       <= ss_di[(P_WR3  % 32) +: 1];
            if (ss_we_f(P_CS3))  cs_q3       <= ss_di[(P_CS3  % 32) +: 1];
            if (ss_we_f(P_ILAT)) i_lat       <= ss_di[(P_ILAT % 32) +: 8];
            if (ss_we_f(P_DOUT)) d_out       <= ss_di[(P_DOUT % 32) +: 4];
            if (ss_we_f(P_RESQ)) res_q       <= ss_di[(P_RESQ % 32) +: 2];
            if (ss_we_f(P_ABR))  att_bit_r   <= ss_di[(P_ABR  % 32) +: 1];
            if (ss_we_f(P_STP))  stop_pend   <= ss_di[(P_STP  % 32) +: 4];
            if (ss_we_f(P_TCHN)) tab_ch      <= ss_di[(P_TCHN % 32) +: 2];
            if (ss_we_f(P_ACT))  act         <= ss_di[(P_ACT  % 32) +: 4];
            if (ss_we_f(P_SPD))  start_pend  <= ss_di[(P_SPD  % 32) +: 4];
        end else begin
            // --- synchronisers: every clk cycle ---
            res_q <= {res_q[0], res_pin};
            cs_q  <= {cs_q[0], cs_n};
            rd_q  <= {rd_q[0], rd_n};
            wr_q  <= {wr_q[0], wr_n};
            wr_q3 <= wr_q[1];
            cs_q3 <= cs_q[1];
            irst  <= ~res_s;                                       // level: "all functions are suspended during reset"
            d_out <= {busy[3], busy[2], busy[1], busy[0]};         // bit 0 = channel 1 [MEASURED]
            if (!P6295_BUSY_BIT0_IS_CH1) d_out <= {busy[0], busy[1], busy[2], busy[3]};

            if (irst) begin
                if (P6295_RESET_CLEARS_SEQ) seq_state <= 1'b0;
                turn_ph <= '0; att_cnt <= '0; slot_fsm <= '0; tab_state <= '0; stop_pend <= '0; act <= '0; start_pend <= '0;
                snd_out <= 12'd2048; mix_out <= '0; smp_cnt <= '0; a_out <= '0;
            end else begin
                // --- sample period counter ---
                if (cen_i) smp_cnt <= (smp_cnt == t_end) ? 8'd0 : smp_cnt + 8'd1;

                // --- activation and stop, at the cen "of the channel" (the last four cen of the sample:
                //     the turn has long finished, the slots of the new sample have not begun) ---
                for (int c = 0; c < 4; c++) begin
                    if (cen_i && smp_cnt == t_end - 8'(3 - c)) begin
                        if (stop_pend[c]) begin act[c] <= 1'b0; stop_pend[c] <= 1'b0; end
                        else if (busy[c] && !act[c] && !start_pend[c]) act[c] <= 1'b1;
                    end
                    if (at_slot(c) && need_byte(c) && past_end(c) && P6295_END_STOPS_BUSY) act[c] <= 1'b0;   // end of the phrase: mute
                end

                // --- fetch from the ROM: channel slots and table window ---
                if (slot_fsm == 4'd0) begin
                    if (slot_go) begin
                        if (!past_end(int'(slot_ch))) begin
                            // the address of the fetch is cur_addr[fetch_ch] (see rom_addr): a_out stays the pointer of the
                            // table read, which may be paused across the sample boundary (table-split gate, 15/11/2026)
                            slot_fsm <= 4'd1; fetch_ch <= slot_ch; rom_lat_cnt <= '0;
                        end
                    end else if (tab_go) begin
                        slot_fsm <= 4'd2; rom_lat_cnt <= '0;        // a_out already ready (see below)
                    end
                end else if (cen) begin
                    if (rom_lat_cnt != 3'(P6295_ROM_LAT)) rom_lat_cnt <= rom_lat_cnt + 3'd1;
                    if (fetch_done) begin
                        slot_fsm <= 4'd0;
                        if (slot_fsm == 4'd2) begin
                            a_out <= ra_inc[17:0];
                            if (tab_state == 3'd6) begin tab_state <= 3'd0; start_pend[tab_ch] <= 1'b0; end
                            else if (tab_state == 3'd7) tab_state <= 3'd0;   // read overtaken: start_pend stays at 1, the table is re-read from the pointer
                            else tab_state <= tab_state + 3'd1;
                        end
                    end
                end
                // start of a table read: it takes the waiting channel and its pointer
                if (tab_start) begin
                    tab_state <= 3'd1; tab_ch <= tab_next; a_out <= cur_addr[tab_next];
                end

                // --- two-state bus ---
                if (wr_rise) begin
                    i_lat <= ibus_in;
                    if (is_ph1) begin phrase_lat <= ibus_in[6:0]; seq_state <= 1'b1; end
                    else if (is_stop) stop_pend <= stop_pend | ibus_in[6:3];   // ch1 = I3 [READ] [94] p. 73
                    else begin
                        seq_state <= 1'b0;
                        if (st_ok && !(P6295_RESTART_ACTIVE && (busy[st_ch] || start_pend[st_ch] || start_dly[st_ch] != 7'd0))) begin
                            start_pend[st_ch] <= 1'b1;
                            act[st_ch]        <= 1'b0;
                            stop_pend[st_ch]  <= 1'b0;
                            // Start during the table read of the same channel (possible only with the reload,
                            // P6295_RESTART_ACTIVE = 0): the read is OVERTAKEN (tab_state = 7). The remaining bytes are discarded,
                            // at the end of the read start_pend stays at 1 and the table is re-read from the pointer just written in
                            // cur_addr. Without this the voice started from the pointer of the table (a commercial arcade program,
                            // phrase 67, 14/11/2026, docs/14 section 5.3.5). It holds even if the read begins in this very clock (tab_start).
                            if ((tab_state != 3'd0 && tab_ch == st_ch) || (tab_start && tab_next == st_ch)) tab_state <= 3'd7;
                        end
                    end
                end

                // --- the turn (clk) ---
                att_bit_r <= bit_next;
                case (turn_ph)
                    3'(PH_IDLE): if (ev_dec) begin turn_ph <= 3'(PH_DEC); turn_ch <= 2'd0; att_cnt <= '0; end
                    3'(PH_DEC): begin
                        // eleven clocks: load + nine micro-steps of the core + one clock of margin
                        if (att_cnt == 4'd10) begin turn_ph <= 3'(PH_ATT); att_cnt <= '0; end
                        else att_cnt <= att_cnt + 4'd1;
                    end
                    3'(PH_ATT): begin
                        att_acc <= sum;
                        if (att_cnt == 4'd8) begin turn_ph <= 3'(PH_MIX); att_cnt <= '0; end
                        else att_cnt <= att_cnt + 4'd1;
                    end
                    3'(PH_MIX): begin
                        mix_acc <= sum;
                        if (turn_ch == 2'd3) turn_ph <= 3'(PH_OUT);
                        else begin turn_ph <= 3'(PH_DEC); turn_ch <= turn_ch + 2'd1; end
                    end
                    default: begin snd_out <= snd_next; mix_out <= mix_law; turn_ph <= 3'(PH_IDLE); turn_ch <= 2'd0; end
                endcase
            end
        end
    end

    // ------------------------------------------------------------------ outputs and strobes towards the core
    wire [7:0] byte_t = byte_buf[turn_ch];
    assign ld_stb   = dec_ph & (att_cnt == 4'd0) & act[turn_ch] & ~irst;
    assign ln_o     = (nib_sel[turn_ch] ^ P_NIB_HI_FIRST) ? byte_t[7:4] : byte_t[3:0];   // first nibble: high (6295)
    assign out_stb  = dec_ph & (att_cnt == 4'd10) & act[turn_ch] & ~irst;   // the core writes pred at clock 8
    // ch_init: at activation, at the cen of the channel (smp_cnt = T_END-3+c), never during the turn
    // MEASUREMENT 2026-09-29 (m6295, Slow 1100mV -40C): the worst path of the chip was NOT the adder,
    // it was this one. It went from smp_cnt to the ENABLE of pred inside the core in a single clock:
    //   smp_cnt -> sel_bnd (compare) -> priority chain of ci_stb -> ch_o -> [route between the two
    //   modules, 1.924 ns] -> compare ch_i == c in the core -> enable of pred
    // five levels, 8.382 ns of data delay, slack 1.450. The strobe and the channel of ch_init are
    // now REGISTERED: the long route between the two modules starts from a register and the cone halves.
    // The ~irst gate enters the register, not after it: this way ch_init_stb is a pure register output.
    // BEHAVIOUR: the effect of ch_init arrives ONE clk cycle later. The instant is the boundary cen
    // of the channel (smp_cnt = T_END-3+c), which is thousands of clocks away from the turn and from the
    // output of the sample: no sample changes.
    logic ci_stb; logic [1:0] ci_ch;
    logic ci_stb_q; logic [1:0] ci_ch_q;
    /* verilator lint_off UNUSEDSIGNAL */
    always_comb begin
        ci_stb = 1'b0; ci_ch = 2'd0;
        for (int c = 0; c < 4; c++)
            if (cen_i && smp_cnt == t_end - 8'(3 - c) && busy[c] && !act[c] && !start_pend[c] && !stop_pend[c]) begin ci_stb = 1'b1; ci_ch = 2'(c); end
    end
    /* verilator lint_on UNUSEDSIGNAL */
    always_ff @(posedge clk) begin
        if (rst) begin ci_stb_q <= 1'b0; ci_ch_q <= 2'd0; end
        else     begin ci_stb_q <= ci_stb & ~irst; ci_ch_q <= ci_ch; end
    end
    assign ch_init_stb = ci_stb_q;
    assign ch_o        = ci_stb_q ? ci_ch_q : turn_ch;
    assign core_rst    = irst;
    // voice fetch: cur_addr of the channel being fetched (stable until fetch_end); otherwise the table pointer a_out
    assign rom_addr    = (slot_fsm == 4'd1) ? cur_addr[fetch_ch] : a_out;
    assign ibus_out    = d_out;
    assign ibus_oe     = ~cs_q[1] & ~rd_q[1];
    assign snd         = snd_out;
    assign snd_mix     = mix_out;
    assign snd_sample  = out_ph & ~irst;

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_ok = (^i_lat) ^ (^n_w) ^ (^k_next);
    /* verilator lint_on UNUSEDSIGNAL */

    // ------------------------------------------------------------------ save state: flat read
    generate
        if (P_SS) begin : g_ss
            always_comb begin
                ss_do = '0;
                for (int c = 0; c < 4; c++) begin
                    ss_do[fpos(7*c+0) +: 18] = cur_addr[c];  ss_do[fpos(7*c+1) +: 18] = end_addr[c];
                    ss_do[fpos(7*c+2) +: 8]  = byte_buf[c];  ss_do[fpos(7*c+3) +: 1]  = nib_sel[c];
                    ss_do[fpos(7*c+4) +: 4]  = att[c];       ss_do[fpos(7*c+5) +: 1]  = busy[c];
                    ss_do[fpos(7*c+6) +: 7]  = start_dly[c];
                end
                ss_do[P_MIX +: MW]  = mix_acc;   ss_do[P_ATA +: MW] = att_acc;  ss_do[P_ATC +: 4] = att_cnt;
                ss_do[P_TPH +: 3]   = turn_ph;   ss_do[P_TCH +: 2]  = turn_ch;  ss_do[P_SND +: 12] = snd_out;
                ss_do[P_MXO +: MW]  = mix_out;
                ss_do[P_SMP +: 8]   = smp_cnt;   ss_do[P_IRST +: 1] = irst;
                ss_do[P_SFSM +: 4]  = slot_fsm;  ss_do[P_RLC +: 3]  = rom_lat_cnt; ss_do[P_AOUT +: 18] = a_out; ss_do[P_FCH +: 2] = fetch_ch;
                ss_do[P_TABS +: 3]  = tab_state; ss_do[P_PHR +: 7]  = phrase_lat; ss_do[P_SEQ +: 1] = seq_state;
                ss_do[P_CSQ +: 2]   = cs_q;      ss_do[P_RDQ +: 2]  = rd_q;     ss_do[P_WRQ +: 2] = wr_q;
                ss_do[P_WR3 +: 1]   = wr_q3;     ss_do[P_CS3 +: 1]  = cs_q3;
                ss_do[P_ILAT +: 8]  = i_lat;     ss_do[P_DOUT +: 4] = d_out;    ss_do[P_RESQ +: 2] = res_q;
                ss_do[P_ABR +: 1]   = att_bit_r; ss_do[P_STP +: 4]  = stop_pend; ss_do[P_TCHN +: 2] = tab_ch;
                ss_do[P_ACT +: 4]   = act;       ss_do[P_SPD +: 4]  = start_pend;
            end
        end else begin : g_nss
            assign ss_do = '0;
        end
    endgenerate
endmodule
