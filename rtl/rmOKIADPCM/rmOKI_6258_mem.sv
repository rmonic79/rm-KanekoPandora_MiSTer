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
// rtl/rmOKI_6258_mem.sv  -  MSM6258 stand-alone (P6258_SA = 1): internal address RAM
// 16 x 13, address chain 13 + 8, end compare, channel flags, ST.SP / PAUSE / FRST, 2 Hz
// clock on RECM, SRAM/ROM memory machine.
//
// Source: docs/12 sections 1.11, 1.12, 1.13.4. This whole module exists only with
// P6258_SA = 1 (the shell does not instantiate it otherwise: docs/12 section 4.1).
//
// M10K = 0: iram is 16 words x 13 bits ([READ] [94] p. 473 "thirteen bits D0 through
// D12"), in ONE MLAB (ramstyle = "MLAB, no_rw_check", fallback "logic":
// P6258_ADDR_RAM_MLAB); the 21 bits of the address are 13 (cnt_hi) + 8 (cnt_lo), two
// distinct registers ([ARBITRATION C3/V1]). THIS module carries the attribute against
// the recognition of shift registers for sfr (18 bits), which is the largest of the three
// ([ARBITRATION V4]).
//
// DRAM branch: DECLARED NOT WRITTEN (docs/12 section 1.12.2): elaboration guard. Voice
// detector (VDS): the thresholds are "a certain value" twice ([READ] [94] p. 472) and
// cannot be measured without the chip: P6258_VDS = 1 is refused by the guard; its
// save-state fields stay RESERVED.
//
// Declared interpretations (no page prints them):
//  - the SRAM/ROM memory cycle falls in the VCK period that carries the byte (the one of
//    the transfer, byte_period_i), with the instants printed at fs = fosc/512 converted
//    into periods of fosc: address at 240, WE low from 192 for 32, internal read at 208
//    ([READ] [87] p. 144, [COMPUTED] x4);
//  - the end of a channel is the compare between cnt_hi and the end address of the
//    internal RAM at the carry of cnt_lo (step of 2 Kbit, [READ] [94] p. 468); for channel
//    0 (flag always H, addresses from zero) the compare does not act;
//  - the write of the internal RAM (mode D/SRAM = L, RAMS = H,H): D1 and D5 are sampled at
//    cen (pulses "more than 4 us": [READ] [94] p. 474), the bit on D0 enters the shift
//    register at the rising edge of D1, the word is written at the rising edge of D5 at the
//    address {CA3, CA2, CA1, D4};
//  - the address pins always carry the binary address ("binary output" mode); the
//    decoding of the chip selects per memory size is not written: in standby A0..A18 are
//    zero ([READ] [94] p. 460);
//  - the 2 Hz is cascaded from VCK ([UNKNOWN] I17, P6258_2HZ_SOURCE = 0): 4000 periods of
//    VCK at 8 kHz, half period 2000, and it scales with fs.
// ---------------------------------------------------------------------------
(* altera_attribute = "-name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module rmOKI_6258_mem
    import rmOKIADPCM_pkg::*;
#(
    parameter mem_e        P6258_MEM              = MEM_SRAM_ROM,
    parameter int          P6258_MEM_ADDR_AT      = 240,       // [READ]+[COMPUTED] docs/12 section 1.12.2
    parameter int          P6258_MEM_WE_AT        = 192,
    parameter int          P6258_MEM_WE_W         = 32,
    parameter int          P6258_MEM_RD_AT        = 208,
    parameter int          P6258_SFR_W            = 18,        // [READ] figure: 18 pulses
    parameter int          P6258_SFR_USED         = 13,        // [READ] text: 13 bits
    parameter int          P6258_CHATTER          = 0,         // only 0 realised
    parameter int          P6258_2HZ_SOURCE       = 0,         // only 0 realised (from VCK)
    parameter int          P6258_2HZ_VCK_PERIODS  = 4000,      // [COMPUTED] 8 kHz / 2 Hz
    parameter bit          P6258_VDS              = 1'b0,      // only 0: the thresholds are not printed
    parameter bit          P6258_PTR_PER_CHANNEL  = 1'b0,      // only 0: the 5 bits per channel are [ASSUMED]
    parameter bit          P6258_ADDR_RAM_MLAB    = 1'b1,      // 1 = MLAB, 0 = fallback "logic"
    parameter bit          P_SS                   = 1'b1,
    parameter ss_w_t       P_SS_W                 = '0,
    parameter int          P_SS_F0                = 0,
    parameter int          P_SS_NW                = 1,
    parameter  int TW = 10
)(
    input  logic                  clk,
    input  logic                  cen,
    input  logic                  rst,
    input  logic                  ac_s,         // synchronised AC (level), from the bus module
    // pins of the stand-alone
    input  logic                  rec_play,     // 1 = recording
    input  logic                  st_sp,        // start/stop pulse (pull-down)
    input  logic                  pause,        // pulse
    input  logic                  frst,         // level: clears the flag of the chosen channel (standby only)
    input  logic                  vds,          // ignored (P6258_VDS = 0)
    input  logic [2:0]            ca,           // channel, CA1 = bit 0
    input  logic                  d_sram,       // 1 = DRAM (refused), 0 = SRAM / ROM
    input  logic [1:0]            rams,         // {RAMS1, RAMS2}: 11 = access to the internal RAM
    input  logic [7:0]            d_i,          // D0..D7 (internal RAM mode: D0 data, D1 clock, D4 A0, D5 write)
    output logic [18:0]           a_out,
    output logic                  ras_oe_n,     // OE with SRAM: low in playback
    output logic                  cas_n,        // DRAM only: always high
    output logic                  we_n,
    output logic                  fst_sel,      // flag of the chosen channel (on OVF(FST) in standby)
    output logic                  recm_ovr,     // 1 = RECM carries the 2 Hz
    output logic                  hz2,
    // towards the bus module
    output logic                  sa_start_play,
    output logic                  sa_start_rec,
    output logic                  sa_stop,
    output logic                  sa_hold,
    output logic                  sa_rd_stb,
    input  logic [TW-1:0]         t_i,
    input  logic [TW-1:0]         t_end_i,
    input  logic                  ev_rise_i,
    input  logic                  byte_period_i,
    input  logic [1:0]            mode_i,
    // save state
    output logic [P_SS_NW*32-1:0] ss_do,
    input  logic [31:0]           ss_di,
    input  logic [P_SS_NW-1:0]    ss_wsel
);
    // ------------------------------------------------------------------ guards
    generate
        if (P6258_MEM == MEM_DRAM) begin : g_dram_non_scritta
            // GUARD: rmOKI_6258_mem: P6258_MEM = DRAM is DECLARED NOT WRITTEN: docs/12 section 1.12.2
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_VDS) begin : g_err_vds
            // GUARD: rmOKI_6258_mem: P6258_VDS = 1: threshold and count are not printed (docs/12 I15)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_PTR_PER_CHANNEL) begin : g_err_ppc
            // GUARD: rmOKI_6258_mem: P6258_PTR_PER_CHANNEL = 1 is not realised (docs/12 section 1.12.5, [ASSUMED])
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_CHATTER != 0) begin : g_err_chat
            // GUARD: rmOKI_6258_mem: P6258_CHATTER: only 0 is realised
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_2HZ_SOURCE != 0) begin : g_err_2hz
            // GUARD: rmOKI_6258_mem: P6258_2HZ_SOURCE: only 0 (from VCK) is realised
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_SFR_W < P6258_SFR_USED || P6258_SFR_USED != 13) begin : g_err_sfr
            // GUARD: rmOKI_6258_mem: P6258_SFR_USED must be 13 (width of the internal RAM)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
    endgenerate
`ifndef SYNTHESIS
    initial begin
        if (P6258_MEM == MEM_DRAM) $fatal(1, "P6258_MEM = DRAM is not specified: see docs/12 section 1.12.2");
    end
`endif

    localparam int FSM_STBY = 0, FSM_REC = 1, FSM_PLAY = 2;

    // ------------------------------------------------------------------ registers (docs/12 section 1.13.4)
    logic [12:0]  iram_q;                       // registered read of the RAM (output of the block, it rebuilds itself)
    logic [12:0]  cnt_hi;                       // D3
    logic [7:0]   cnt_lo;                       // D4
    logic [P6258_SFR_W-1:0] sfr;                // D5
    logic [4:0]   sfr_cnt;                      // D6
    logic [7:0]   fst;                          // D7
    logic [2:0]   ca_lat;                       // D8
    logic [18:0]  a_out_r;                      // D9
    logic [2:0]   stsp_q, pause_q, frst_q;      // D10
    logic         pause_state;                  // D11
    logic [11:0]  hz2_cnt;                      // D12
    logic         hz2_r;                        // D13
    logic [1:0]   mem_fsm;                      // D18 (2 bits with SRAM_ROM)
    logic [1:0]   d15_q;                        // at the end: D1 and D5 sampled at cen (edge for the internal RAM)

    // ------------------------------------------------------------------ internal RAM 16 x 13
    wire        iram_mode = ~d_sram & (rams == 2'b11) & ~rec_play;   // [READ] [94] p. 473 point (1)
    wire [3:0]  iram_wa   = {ca, d_i[4]};
    wire [3:0]  iram_ra   = {ca_lat_sel(), sel_end()};
    function automatic logic [2:0] ca_lat_sel(); return (mem_fsm == 2'(FSM_STBY)) ? ca : ca_lat; endfunction
    function automatic logic sel_end(); return (mem_fsm != 2'(FSM_STBY)); endfunction   // in operation the END is read
    wire        d1_rise  = cen & d_i[1] & ~d15_q[0];
    wire        d5_rise  = cen & d_i[5] & ~d15_q[1];
    wire        iram_we  = iram_mode & d5_rise;
    wire [12:0] iram_wd  = sfr[P6258_SFR_USED-1:0];

    // a single write port: in operation from the shift register, with the machine still from the save state
    logic        ss_hit;
    logic [3:0]  ss_idx;
    always_comb begin
        ss_hit = 1'b0; ss_idx = '0;
        if (P_SS) for (int i = 0; i < 16; i++)
            if (ss_wsel[ss_pos(P_SS_W, P_SS_F0 + i) / 32]) begin ss_hit = 1'b1; ss_idx = 4'(i); end
    end
    wire        w_en = ss_hit | iram_we;
    wire [3:0]  w_ad = ss_hit ? ss_idx : iram_wa;
    wire [12:0] w_dt = ss_hit ? ss_di[12:0] : iram_wd;
    logic [16*13-1:0] iram_flat;                // read of the save state only (wires)
    generate
        if (P6258_ADDR_RAM_MLAB) begin : g_mlab
            (* ramstyle = "MLAB, no_rw_check" *) logic [12:0] iram [0:15];
            always_ff @(posedge clk) begin
                if (w_en) iram[w_ad] <= w_dt;
                iram_q <= iram[iram_ra];
            end
            always_comb for (int i = 0; i < 16; i++) iram_flat[i*13 +: 13] = iram[i];
        end else begin : g_logic
            (* ramstyle = "logic" *) logic [12:0] iram [0:15];
            always_ff @(posedge clk) begin
                if (w_en) iram[w_ad] <= w_dt;
                iram_q <= iram[iram_ra];
            end
            always_comb for (int i = 0; i < 16; i++) iram_flat[i*13 +: 13] = iram[i];
        end
    endgenerate

    // ------------------------------------------------------------------ events of the memory cycle (in the byte period)
    function automatic logic ev_at(input int k);
        return cen & (t_i == ((k == 0) ? t_end_i : TW'(k - 1)));
    endfunction
    wire in_run   = (mem_fsm != 2'(FSM_STBY)) & ~pause_state;
    wire ev_addr  = in_run & byte_period_i & ev_at(P6258_MEM_ADDR_AT);
    wire ev_we_f  = in_run & byte_period_i & ev_at(P6258_MEM_WE_AT);
    wire ev_we_r  = in_run & byte_period_i & ev_at(P6258_MEM_WE_AT + P6258_MEM_WE_W);
    wire ev_rd    = in_run & byte_period_i & ev_at(P6258_MEM_RD_AT);
    wire lo_last  = (cnt_lo == 8'hFF);
    wire end_hit  = lo_last & (ca_lat != 3'd0) & (cnt_hi + 13'd1 == iram_q);   // end of the block of the channel

    // ------------------------------------------------------------------ edges of the pulse pins (3 stages each)
    wire stsp_rise  = stsp_q[1]  & ~stsp_q[2];
    wire pause_rise = pause_q[1] & ~pause_q[2];
    wire frst_lvl   = frst_q[1];
    wire flag_sel   = (ca == 3'd0) | fst[ca];                // channel 0: flag always H [READ] [94] p. 468

    // ------------------------------------------------------------------ commands towards the bus: cen-aligned
    logic start_play_p, start_rec_p, stop_p;                  // decisions taken at the edge, applied at the cen
    wire  cmd_start = stsp_rise & (mem_fsm == 2'(FSM_STBY)) & ~iram_mode &
                      (rec_play ? 1'b1 : flag_sel);           // playback forbidden with the flag L [READ] [94] p. 469
    wire  cmd_stop  = stsp_rise & (mem_fsm != 2'(FSM_STBY)) &
                      ~((mem_fsm == 2'(FSM_REC)) & fst[ca_lat] & (ca_lat != 3'd0));   // "no effect during recording" with the flag H
    wire  cmd_end   = ev_addr & end_hit;                      // automatic end

    // ------------------------------------------------------------------ save state: positions (fields 16.. of the group)
    function automatic int fpos(input int f); return ss_pos(P_SS_W, P_SS_F0 + f); endfunction
    localparam int P_CHI = fpos(16), P_CLO = fpos(17), P_SFR = fpos(18), P_SFC = fpos(19), P_FST = fpos(20),
                   P_CAL = fpos(21), P_AOUT = fpos(22), P_STQ = fpos(23), P_PAQ = fpos(24), P_FRQ = fpos(25),
                   P_PST = fpos(26), P_H2C = fpos(27), P_H2 = fpos(28), P_VDC = fpos(29), P_VDP = fpos(30),
                   P_VDL = fpos(31), P_FSM = fpos(32), P_D15 = fpos(33);
    function automatic logic ss_we_f(input int p); return P_SS ? ss_wsel[p / 32] : 1'b0; endfunction
    wire ss_any = P_SS & (|ss_wsel);

    always_ff @(posedge clk) begin
        if (rst) begin
            cnt_hi <= '0; cnt_lo <= '0; sfr <= '0; sfr_cnt <= '0; fst <= '0; ca_lat <= '0; a_out_r <= '0;
            stsp_q <= '0; pause_q <= '0; frst_q <= '0; pause_state <= 1'b0; hz2_cnt <= '0; hz2_r <= 1'b0;
            mem_fsm <= 2'(FSM_STBY); d15_q <= '0;
            start_play_p <= 1'b0; start_rec_p <= 1'b0; stop_p <= 1'b0;
        end else if (ss_any) begin
            if (ss_we_f(P_CHI))  cnt_hi      <= ss_di[(P_CHI  % 32) +: 13];
            if (ss_we_f(P_CLO))  cnt_lo      <= ss_di[(P_CLO  % 32) +: 8];
            if (ss_we_f(P_SFR))  sfr         <= ss_di[(P_SFR  % 32) +: P6258_SFR_W];
            if (ss_we_f(P_SFC))  sfr_cnt     <= ss_di[(P_SFC  % 32) +: 5];
            if (ss_we_f(P_FST))  fst         <= ss_di[(P_FST  % 32) +: 8];
            if (ss_we_f(P_CAL))  ca_lat      <= ss_di[(P_CAL  % 32) +: 3];
            if (ss_we_f(P_AOUT)) a_out_r     <= ss_di[(P_AOUT % 32) +: 19];
            if (ss_we_f(P_STQ))  stsp_q      <= ss_di[(P_STQ  % 32) +: 3];
            if (ss_we_f(P_PAQ))  pause_q     <= ss_di[(P_PAQ  % 32) +: 3];
            if (ss_we_f(P_FRQ))  frst_q      <= ss_di[(P_FRQ  % 32) +: 3];
            if (ss_we_f(P_PST))  pause_state <= ss_di[(P_PST  % 32) +: 1];
            if (ss_we_f(P_H2C))  hz2_cnt     <= ss_di[(P_H2C  % 32) +: 12];
            if (ss_we_f(P_H2))   hz2_r       <= ss_di[(P_H2   % 32) +: 1];
            if (ss_we_f(P_FSM))  mem_fsm     <= ss_di[(P_FSM  % 32) +: 2];
            if (ss_we_f(P_D15))  d15_q       <= ss_di[(P_D15  % 32) +: 2];
        end else begin
            stsp_q  <= {stsp_q[1:0],  st_sp};
            pause_q <= {pause_q[1:0], pause};
            frst_q  <= {frst_q[1:0],  frst};
            if (cen) d15_q <= {d_i[5], d_i[1]};

            // --- serial write of the internal RAM ---
            if (iram_mode) begin
                if (d1_rise) begin
                    sfr <= {sfr[P6258_SFR_W-2:0], d_i[0]};      // 18 pulses, MSB first [READ] Figure 13
                    if (sfr_cnt != 5'd31) sfr_cnt <= sfr_cnt + 5'd1;
                end
                if (d5_rise) begin
                    sfr_cnt <= '0;
                    if (d_i[4]) fst[ca] <= 1'b1;                // "the flag status for channel 1 is set to 'H'" after the end
                end
            end

            // --- FRST: clears the flag of the chosen channel, standby only ---
            if (frst_lvl && mem_fsm == 2'(FSM_STBY) && ca != 3'd0) fst[ca] <= 1'b0;

            // --- commands (the pulses towards the bus stay raised until the cen that carries them) ---
            if (cen) begin start_play_p <= 1'b0; start_rec_p <= 1'b0; stop_p <= 1'b0; end
            if (ac_s) begin
                mem_fsm <= 2'(FSM_STBY); pause_state <= 1'b0; fst <= '0;      // AC clears the flags [READ] [94] p. 458
            end else if (cmd_start) begin
                ca_lat  <= ca;
                cnt_hi  <= (ca == 3'd0) ? 13'd0 : iram_q;       // iram_q: START word of the chosen channel (read in standby)
                cnt_lo  <= '0;
                pause_state <= 1'b0;
                if (rec_play) begin mem_fsm <= 2'(FSM_REC);  start_rec_p  <= 1'b1; end
                else          begin mem_fsm <= 2'(FSM_PLAY); start_play_p <= 1'b1; end
            end else if (cmd_stop || cmd_end) begin
                if (mem_fsm == 2'(FSM_REC) && ca_lat != 3'd0 && !fst[ca_lat]) fst[ca_lat] <= 1'b1;
                mem_fsm <= 2'(FSM_STBY); pause_state <= 1'b0; stop_p <= 1'b1;
            end else if (pause_rise && mem_fsm != 2'(FSM_STBY)) begin
                pause_state <= ~pause_state;                     // one pulse suspends, the next resumes
            end

            // --- address chain ---
            if (ev_addr) begin
                cnt_lo <= cnt_lo + 8'd1;
                if (lo_last) cnt_hi <= cnt_hi + 13'd1;
                a_out_r <= {cnt_hi[10:0], cnt_lo} + 19'd1;      // D10 -> A18 ... D0 -> A8, then the 8 low ones
            end
            if (mem_fsm == 2'(FSM_STBY)) a_out_r <= '0;          // standby: addresses at L [READ] [94] p. 460
            if (cmd_start) a_out_r <= {(ca == 3'd0) ? 11'd0 : iram_q[10:0], 8'd0};

            // --- 2 Hz on VCK, during the pause ---
            if (ev_rise_i && pause_state) begin
                if (hz2_cnt == 12'(P6258_2HZ_VCK_PERIODS - 1)) hz2_cnt <= '0;
                else hz2_cnt <= hz2_cnt + 12'd1;
                hz2_r <= (hz2_cnt < 12'(P6258_2HZ_VCK_PERIODS / 2));
            end
            if (!pause_state) begin hz2_cnt <= '0; hz2_r <= 1'b0; end
        end
    end

    // ------------------------------------------------------------------ outputs
    logic we_r;
    always_ff @(posedge clk) begin
        if (rst) we_r <= 1'b0;
        else if (mem_fsm != 2'(FSM_REC)) we_r <= 1'b0;
        else if (ev_we_f) we_r <= 1'b1;
        else if (ev_we_r) we_r <= 1'b0;
    end
    // we_r is NOT in the save state: it rebuilds itself within the period from the memory cycle (declared)
    assign a_out      = a_out_r;
    assign we_n       = ~we_r;
    assign ras_oe_n   = ~(mem_fsm == 2'(FSM_PLAY));             // OE: L in playback, H elsewhere [READ] [87] p. 144
    assign cas_n      = 1'b1;
    assign fst_sel    = flag_sel;
    assign recm_ovr   = pause_state;
    assign hz2        = hz2_r;
    assign sa_start_play = start_play_p & cen;                  // aligned to the first cen (they last until that cen)
    assign sa_start_rec  = start_rec_p & cen;
    assign sa_stop       = stop_p & cen;
    assign sa_hold       = pause_state;
    assign sa_rd_stb     = ev_rd & (mem_fsm == 2'(FSM_PLAY));

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_ok = vds ^ mode_i[0] ^ mode_i[1] ^ (^sfr_cnt) ^ d_i[2] ^ d_i[3] ^ d_i[6] ^ d_i[7] ^ (^sfr[P6258_SFR_W-1:13]) ^ (^iram_q[12:11]);
    /* verilator lint_on UNUSEDSIGNAL */

    // ------------------------------------------------------------------ save state: flat read
    generate
        if (P_SS) begin : g_ss
            always_comb begin
                ss_do = '0;
                for (int i = 0; i < 16; i++) ss_do[fpos(i) +: 13] = iram_flat[i*13 +: 13];
                ss_do[P_CHI +: 13] = cnt_hi;      ss_do[P_CLO +: 8]  = cnt_lo;
                ss_do[P_SFR +: P6258_SFR_W] = sfr; ss_do[P_SFC +: 5] = sfr_cnt;
                ss_do[P_FST +: 8]  = fst;         ss_do[P_CAL +: 3]  = ca_lat;
                ss_do[P_AOUT +: 19] = a_out_r;
                ss_do[P_STQ +: 3]  = stsp_q;      ss_do[P_PAQ +: 3]  = pause_q;  ss_do[P_FRQ +: 3] = frst_q;
                ss_do[P_PST +: 1]  = pause_state; ss_do[P_H2C +: 12] = hz2_cnt;  ss_do[P_H2 +: 1]  = hz2_r;
                // vds_cnt (P_VDC), vds_prev (P_VDP), vds_lag (P_VDL): RESERVED, they read zero
                ss_do[P_FSM +: 2]  = mem_fsm;     ss_do[P_D15 +: 2]  = d15_q;
            end
        end else begin : g_nss
            assign ss_do = '0;
        end
    endgenerate
    /* verilator lint_off UNUSEDPARAM */
    localparam int P_VDC_U = P_VDC, P_VDP_U = P_VDP, P_VDL_U = P_VDL;
    /* verilator lint_on UNUSEDPARAM */
endmodule
