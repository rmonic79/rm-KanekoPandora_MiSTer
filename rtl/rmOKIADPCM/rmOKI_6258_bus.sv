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
// rtl/rmOKI_6258_bus.sv  -  MSM6258 / MSM6258V: fs divider, VCK, MCK, bus towards the
// CPU, the four registers (command, status, write data, read data), PLAYM / RECM / OVF
// monitors, AC reset, capture and output instants.
//
// Source: docs/12 PART 1 (pages cited line by line). Rules of the bus (docs/12
// section 1.6.1, all five): two synchroniser stages on CS/RD/WR at 96 MHz, a third stage
// for the edge; data and D/C SAMPLED with the detected edge, never synchronised; no latch,
// no always @(posedge wr_n); the command enters a register and the machine reads it at
// the next cen; d_o is a REGISTER updated continuously with the object chosen by D/C, and
// rd_n drives only d_oe.
//
// Timing (docs/12 section 1.7): fs = fosc/1024, /768, /512 from {SAM1,SAM2} (sel[1] =
// SAM1, sel[0] = SAM2, SPECIFICATION section 3.3); VCK at 50 %, a register, always
// running (in standby too, [READ] [94] p. 461); MCK = fs/2: rises at P6258_TVM = 80 and
// falls at P6258_TVM + P6258_TMH = 240 periods of fosc from the "even" rising edge of VCK
// ([READ] [87] p. 133); first even rising edge = 2nd rising edge of VCK after the START in
// playback, 4th in recording ([READ] [87] p. 136, [94] p. 451-452).
// ONE nibble per VCK period, one byte every two ([ARBITRATION B3], docs/12 section 1.7.2):
// nib_sel toggles at every capture; the new byte is taken once per MCK period. Capture at
// P6258_CAP_T = DIV/2 (the falling edge of VCK), output at P6258_OUT_T = 0 (the rising
// edge) [ASSUMED with a calculation, docs/12 section 1.7.2].
//
// Timing convention: identical to rmOKIADPCM_tick (the event "at t == K" is the cen that
// brings t to K, compare against K-1; K = 0: compare against T_END). The compares are
// against constants chosen by the SAM pins (docs/12 section 6.1 rule 6); on the 6258 there
// are NO registered constants: inventory 1.13 has none, and the save state holds
// everything (docs/12 section 6.2 rule 2).
//
// AC reset ([READ] [94] p. 458): a level, active high, synchronised in two stages
// ([ARBITRATION B11]); high = initial state (standby, MCK low, core in reset); VCK keeps
// running (the divider does not stop: [ASSUMED], the page says it runs "while AC is L" and
// does not say what it does with AC high).
//
// Stand-alone (P6258_SA = 1, pin mpu = 0): the commands come from the memory module
// (rmOKI_6258_mem) as cen-aligned pulses, the byte in playback enters from D0..D7 at the
// internal read instant (sa_rd_stb) and in recording the assembled byte leaves on D0..D7
// (d_oe high for the whole recording: [READ] [94] p. 459 "D0 to D7 output or input a pair
// of ADPCM nibbles"). MCK stays low: it is a pin of the CPU version only ([READ] [94] p. 461).
// ---------------------------------------------------------------------------
module rmOKI_6258_bus
    import rmOKIADPCM_pkg::*;
#(
    parameter int          P6258_TVM              = 80,        // [READ] tVM  = 19.5 us = 80 periods
    parameter int          P6258_TMH              = 160,       // [READ] tMH  = 39.1 us = 160 periods
    parameter int          P6258_CAP_T            = -1,        // -1 = DIV/2 (the falling edge of VCK) [ASSUMED]
    parameter int          P6258_OUT_T            = 0,         // 0 = the rising edge of VCK [ASSUMED]
    parameter int          P6258_MCK_PHASE_PLAY   = 2,         // [READ] 2nd rising edge
    parameter int          P6258_MCK_PHASE_REC    = 4,         // [READ] 4th rising edge
    parameter bit          P6258_VCK_POL          = 1'b0,      // [UNKNOWN] 0 = high in the first half
    parameter int          P6258_SAM_HH           = 0,         // [UNKNOWN] 0 = VCK stopped, 1 = as /512
    parameter int          P6258_STATUS_MAP       = 94,        // [MEASURED]+[READ] 0x80 at rest
    parameter ptr_law_e    P6258_PTR_LAW          = PTR_DIRECT,
    parameter ptr_map_t    P6258_PTR_MAP          = P6258_PTR_MAP_DFLT,
    parameter int          P6258_CMD_PRIORITY     = 0,         // [UNKNOWN] 0 = SP wins, 1 = REC, 2 = PLAY
    parameter bit          P6258_CS_GATES_WR      = 1'b1,      // [ASSUMED] a write with CS high is ignored
    parameter int          P6258_STARVE_LAW       = 0,         // [UNKNOWN] only 0 realised: repeats the last byte
    parameter bit          P6258_FIRST_NIBBLE     = 1'b0,      // [ASSUMED] first byte: D0-D3 first
    parameter int          P6258_OSC_WARMUP       = 0,         // only 0 realised: an FPGA has no transient
    parameter int          P6258_ANA_LATENCY      = 1,         // only 1 realised: structure, not a counter
    parameter bit          P6258_SP_IN_PAUSE      = 1'b0,      // [UNKNOWN] 0 = SP in pause ignored
    parameter bit          P_SS                   = 1'b1,
    parameter ss_w_t       P_SS_W                 = '0,
    parameter int          P_SS_F0                = 0,
    parameter int          P_SS_NW                = 1,
    parameter  int TW = 10                                     // maximum divider 1024
)(
    input  logic                  clk,
    input  logic                  cen,
    input  logic                  rst,
    input  logic [1:0]            sel,          // {SAM1, SAM2}
    input  logic                  res_pin,      // AC, active HIGH, asynchronous
    // CPU bus
    input  logic                  cs_n,
    input  logic                  rd_n,
    input  logic                  wr_n,
    input  logic                  dc,           // 1 = ADPCM data, 0 = command / status
    input  logic [7:0]            d_i,
    output logic [7:0]            d_o,
    output logic                  d_oe,
    // monitors and clocks
    output logic                  vck,
    output logic                  mck,
    output logic                  playm,
    output logic                  recm,
    output logic                  ovf,
    // towards the core
    input  logic [11:0]           pred_i,
    output logic                  ld_stb,
    output logic [3:0]            ln_o,
    output logic                  out_stb,
    output logic                  core_rst,
    output logic                  ch_init_stb,
    output logic [5:0]            init_idx_o,
    // quantiser (P_ENC_EN = 1)
    output logic                  ana_stb,      // start of the computation (and latch of the PCM word)
    input  logic [3:0]            q_code_i,
    // serial paths
    output logic [TW-1:0]         t_o,
    output logic [TW-1:0]         t_end_o,
    output logic                  ev_rise_o,
    output logic                  tx_en,        // the DASO/SOCK train is generated in playback
    // stand-alone (P6258_SA = 1)
    input  logic                  sa_en,        // 1 = stand-alone version (mpu = 0)
    input  logic                  sa_start_play,// cen-aligned pulses from the memory module
    input  logic                  sa_start_rec,
    input  logic                  sa_stop,
    input  logic                  sa_hold,      // pause: capture, output and phase count suspended
    input  logic                  sa_rd_stb,    // the cen in which the byte read from the memory is valid on d_i
    output logic                  byte_period_o,// 1 in the VCK period that carries the transfer of the byte
    output logic [1:0]            mode_o,       // 0 standby, 1 recording, 2 playback
    output logic [TW-1:0]         div_half_o,   // DIV/2 (for the instants of the memory)
    // save state
    output logic [P_SS_NW*32-1:0] ss_do,
    input  logic [31:0]           ss_di,
    input  logic [P_SS_NW-1:0]    ss_wsel
);
    // ------------------------------------------------------------------ guards
    generate
        if (P6258_STATUS_MAP != 94 && P6258_STATUS_MAP != 87) begin : g_err_map
            // GUARD: rmOKI_6258_bus: P6258_STATUS_MAP admits 94 (default, measured) or 87
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_STARVE_LAW != 0) begin : g_err_starve
            // GUARD: rmOKI_6258_bus: P6258_STARVE_LAW: only 0 (repeats the last byte) is realised
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_OSC_WARMUP != 0) begin : g_err_warm
            // GUARD: rmOKI_6258_bus: P6258_OSC_WARMUP: only 0 is realised
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_ANA_LATENCY != 1) begin : g_err_lat
            // GUARD: rmOKI_6258_bus: P6258_ANA_LATENCY: only 1 is realised (it is the structure, not a counter)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_SAM_HH != 0 && P6258_SAM_HH != 1) begin : g_err_hh
            // GUARD: rmOKI_6258_bus: P6258_SAM_HH admits 0 (VCK stopped) or 1 (as /512)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
        if (P6258_MCK_PHASE_PLAY < 1 || P6258_MCK_PHASE_PLAY > 7 || P6258_MCK_PHASE_REC < 1 || P6258_MCK_PHASE_REC > 7) begin : g_err_ph
            // GUARD: rmOKI_6258_bus: the MCK phases lie in 1..7 (3-bit counter)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
    endgenerate

    localparam int MODE_STBY = 0, MODE_REC = 1, MODE_PLAY = 2;

    // ------------------------------------------------------------------ state registers (docs/12 sections 1.13.1-1.13.2)
    logic [TW-1:0] fs_cnt;        // A5
    logic          vck_r;         // A6
    logic          mck_r, mck_half; // A7
    logic          nib_sel;       // A8
    logic [1:0]    mode;          // A9
    logic [2:0]    mck_phase_cnt; // A10
    logic [1:0]    cs_q, rd_q, wr_q;   // B1
    logic          wr_q3, cs_q3;  // B2
    logic [7:0]    d_in_lat;      // B3
    logic [7:0]    d_out;         // B4
    logic [2:0]    cmd;           // B5: {rec, play, sp}
    logic [4:0]    ptr;           // B6
    logic [1:0]    ac_q;          // B8
    logic          dc_lat;        // B9
    logic          recm_r;        // at the end: RECM monitor

    // ------------------------------------------------------------------ divider and instants: constants chosen by the pins
    wire signed [31:0] div_w = div_6258(sel, P6258_SAM_HH);     // 1024 / 768 / 512 / (0 or 512)
    wire           stop_w  = (div_w == 0);
    wire [TW-1:0]  t_end   = stop_w ? '0 : TW'(div_w - 1);
    wire [TW-1:0]  t_half  = TW'(div_w / 2);
    function automatic logic [TW-1:0] km1(input int k, input logic [TW-1:0] tend);
        return (k == 0) ? tend : TW'(k - 1);
    endfunction
    wire signed [31:0] cap_t = (P6258_CAP_T < 0) ? div_w / 2 : P6258_CAP_T;
    wire [TW-1:0]  t_fall  = km1(div_w / 2, t_end);
    wire [TW-1:0]  t_cap   = km1(cap_t, t_end);
    wire [TW-1:0]  t_take  = km1(cap_t + 1, t_end);           // recording: the produced code is ready
    wire [TW-1:0]  t_out   = km1(P6258_OUT_T, t_end);
    wire [TW-1:0]  t_mckr  = km1(P6258_TVM, t_end);
    wire [TW-1:0]  t_mckf  = km1(P6258_TVM + P6258_TMH, t_end);

    wire           adv     = cen & ~stop_w;
    wire [TW-1:0]  t_next  = (fs_cnt == t_end) ? '0 : fs_cnt + 1'b1;
    wire           ev_rise = adv & (fs_cnt == t_end);
    wire           ev_fall = adv & (fs_cnt == t_fall);
    wire           ev_cap  = adv & (fs_cnt == t_cap);
    wire           ev_take = adv & (fs_cnt == t_take);
    wire           ev_out  = adv & (fs_cnt == t_out);
    wire           ev_mckr = adv & (fs_cnt == t_mckr);
    wire           ev_mckf = adv & (fs_cnt == t_mckf);

    wire           ac_s    = ac_q[1];
    wire           active  = (mode == 2'(MODE_REC)) || (mode == 2'(MODE_PLAY));
    wire           is_play = (mode == 2'(MODE_PLAY));
    wire           is_rec  = (mode == 2'(MODE_REC));
    wire [2:0]     phase_w = is_rec ? 3'(P6258_MCK_PHASE_REC) : 3'(P6258_MCK_PHASE_PLAY);
    wire           run     = active & (mck_phase_cnt == phase_w) & ~sa_hold;   // the transfer has started

    // ------------------------------------------------------------------ bus: synchronisers and edges
    wire wr_rise = wr_q[1] & ~wr_q3;                          // rising edge of WR (active low: it goes back to 1)
    // CS counts with the level it had in the last sample with WR low: CS may rise together with WR (tCW = 0 ns in the
    // 1994 data book, docs/12 section 1.5.1). cs_q3 is cs_q[1] of one clock before, as wr_q3 is of wr_q[1].
    wire wr_ok   = wr_rise & (P6258_CS_GATES_WR ? ~cs_q3 : 1'b1) & ~sa_en;
    wire wr_cmd  = wr_ok & ~dc;                                // dc and d_i SAMPLED with the edge, not synchronised
    wire wr_dat  = wr_ok &  dc;

    // ------------------------------------------------------------------ commands: applied at the next cen
    logic do_sp, do_play, do_rec;
    always_comb begin
        do_sp = 1'b0; do_play = 1'b0; do_rec = 1'b0;
        if (sa_en) begin
            do_sp = sa_stop; do_play = sa_start_play; do_rec = sa_start_rec;
        end else begin
            case (P6258_CMD_PRIORITY)
                1: begin do_rec = cmd[2]; do_sp = cmd[0] & ~cmd[2]; do_play = cmd[1] & ~cmd[2] & ~cmd[0]; end
                2: begin do_play = cmd[1]; do_sp = cmd[0] & ~cmd[1]; do_rec = cmd[2] & ~cmd[1] & ~cmd[0]; end
                default: begin do_sp = cmd[0]; do_play = cmd[1] & ~cmd[0]; do_rec = cmd[2] & ~cmd[0] & ~cmd[1]; end
            endcase
        end
    end
    wire start_now = cen & ~ac_s & (mode == 2'(MODE_STBY)) & (do_play | do_rec);
    wire stop_now  = cen & ~ac_s & do_sp & (P6258_SP_IN_PAUSE | ~sa_hold);

    // ------------------------------------------------------------------ save state: positions
    function automatic int fpos(input int f); return ss_pos(P_SS_W, P_SS_F0 + f); endfunction
    localparam int P_FS = fpos(0), P_VCK = fpos(1), P_MCK = fpos(2), P_MHALF = fpos(3), P_NIB = fpos(4),
                   P_MODE = fpos(5), P_PHC = fpos(6), P_CSQ = fpos(7), P_RDQ = fpos(8), P_WRQ = fpos(9),
                   P_WR3 = fpos(10), P_CS3 = fpos(11), P_DIN = fpos(12), P_DOUT = fpos(13), P_CMD = fpos(14),
                   P_PTR = fpos(15), P_ACQ = fpos(16), P_DCL = fpos(17), P_RECM = fpos(18);
    function automatic logic ss_we_f(input int p); return P_SS ? ss_wsel[p / 32] : 1'b0; endfunction
    wire ss_any = P_SS & (|ss_wsel);

    // ------------------------------------------------------------------ registers
    always_ff @(posedge clk) begin
        if (rst) begin
            fs_cnt <= '0; vck_r <= 1'b1; mck_r <= 1'b0; mck_half <= 1'b0; nib_sel <= P6258_FIRST_NIBBLE;
            mode <= 2'(MODE_STBY); mck_phase_cnt <= '0;
            cs_q <= 2'b11; rd_q <= 2'b11; wr_q <= 2'b11; wr_q3 <= 1'b1; cs_q3 <= 1'b1;
            d_in_lat <= '0; d_out <= '0; cmd <= '0; ptr <= '0; ac_q <= 2'b00; dc_lat <= 1'b0; recm_r <= 1'b0;
        end else if (ss_any) begin
            if (ss_we_f(P_FS))    fs_cnt        <= ss_di[(P_FS    % 32) +: TW];
            if (ss_we_f(P_VCK))   vck_r         <= ss_di[(P_VCK   % 32) +: 1];
            if (ss_we_f(P_MCK))   mck_r         <= ss_di[(P_MCK   % 32) +: 1];
            if (ss_we_f(P_MHALF)) mck_half      <= ss_di[(P_MHALF % 32) +: 1];
            if (ss_we_f(P_NIB))   nib_sel       <= ss_di[(P_NIB   % 32) +: 1];
            if (ss_we_f(P_MODE))  mode          <= ss_di[(P_MODE  % 32) +: 2];
            if (ss_we_f(P_PHC))   mck_phase_cnt <= ss_di[(P_PHC   % 32) +: 3];
            if (ss_we_f(P_CSQ))   cs_q          <= ss_di[(P_CSQ   % 32) +: 2];
            if (ss_we_f(P_RDQ))   rd_q          <= ss_di[(P_RDQ   % 32) +: 2];
            if (ss_we_f(P_WRQ))   wr_q          <= ss_di[(P_WRQ   % 32) +: 2];
            if (ss_we_f(P_WR3))   wr_q3         <= ss_di[(P_WR3   % 32) +: 1];
            if (ss_we_f(P_CS3))   cs_q3         <= ss_di[(P_CS3   % 32) +: 1];
            if (ss_we_f(P_DIN))   d_in_lat      <= ss_di[(P_DIN   % 32) +: 8];
            if (ss_we_f(P_DOUT))  d_out         <= ss_di[(P_DOUT  % 32) +: 8];
            if (ss_we_f(P_CMD))   cmd           <= ss_di[(P_CMD   % 32) +: 3];
            if (ss_we_f(P_PTR))   ptr           <= ss_di[(P_PTR   % 32) +: 5];
            if (ss_we_f(P_ACQ))   ac_q          <= ss_di[(P_ACQ   % 32) +: 2];
            if (ss_we_f(P_DCL))   dc_lat        <= ss_di[(P_DCL   % 32) +: 1];
            if (ss_we_f(P_RECM))  recm_r        <= ss_di[(P_RECM  % 32) +: 1];
        end else begin
            // --- synchronisers: every clk cycle, never on cen ---
            ac_q  <= {ac_q[0], res_pin};
            cs_q  <= {cs_q[0], cs_n};
            rd_q  <= {rd_q[0], rd_n};
            wr_q  <= {wr_q[0], wr_n};
            wr_q3 <= wr_q[1];
            cs_q3 <= cs_q[1];

            // --- fs divider and VCK (always running) ---
            if (adv) begin
                fs_cnt <= t_next;
                vck_r  <= (t_next < t_half);                      // load law: high for DIV/2
            end

            // --- CPU writes (sampled with the detected edge) ---
            // the command stays in the register until the next cen consumes it: if the write falls in the same cen
            // cycle, it counts at the cen after (the capture takes precedence over the clearing)
            if (wr_cmd) begin
                cmd    <= {d_i[2], d_i[1], d_i[0]};               // REC ST, PLAY ST, SP  [READ] [94] p. 480
                ptr    <= {d_i[3], d_i[4], d_i[5], d_i[6], d_i[7]}; // P4 on D3 ... P0 on D7 [READ]
                dc_lat <= 1'b0;
            end else if (cen) begin
                cmd    <= '0;                                      // the command counts once
            end
            if (wr_dat) begin
                d_in_lat <= d_i;
                dc_lat   <= 1'b1;
            end
            // stand-alone in playback: the byte comes from the external memory
            if (sa_en && sa_rd_stb && is_play) d_in_lat <= d_i;
            // recording: the produced code enters the nibble in turn
            if (is_rec && run && ev_take) begin
                if (nib_sel) d_in_lat[7:4] <= q_code_i;
                else         d_in_lat[3:0] <= q_code_i;
            end

            // --- output register of the bus: updated continuously (docs/12 section 1.6.1 point 5) ---
            if (sa_en || dc) d_out <= d_in_lat;
            else begin
                if (P6258_STATUS_MAP == 94) d_out <= {~is_play, 7'b0000000};                  // [READ] [94] p. 480
                else                        d_out <= {is_rec, 1'b0, 1'b0, ptr[4], ptr[3], ptr[2], ptr[1], ptr[0]}; // [READ] [87] p. 139: VOICE not defined -> 0
            end

            // --- mode machine (docs/12 sections 1.7.4, 1.7.5, 1.8) ---
            if (ac_s) begin
                mode <= 2'(MODE_STBY); mck_r <= 1'b0; mck_half <= 1'b0; mck_phase_cnt <= '0; cmd <= '0;
            end else begin
                if (stop_now) begin
                    mode <= 2'(MODE_STBY); mck_r <= 1'b0; mck_half <= 1'b0; mck_phase_cnt <= '0;
                end else if (start_now) begin
                    mode <= do_rec ? 2'(MODE_REC) : 2'(MODE_PLAY);
                    mck_phase_cnt <= '0; mck_half <= 1'b0; nib_sel <= P6258_FIRST_NIBBLE;
                end else if (active) begin
                    if (ev_rise && !sa_hold) begin
                        if (mck_phase_cnt == phase_w) mck_half <= ~mck_half;
                        else begin
                            mck_phase_cnt <= mck_phase_cnt + 3'd1;
                            if (mck_phase_cnt == phase_w - 3'd1) mck_half <= 1'b1;   // the "even" rising edge
                        end
                    end
                    if (run && !sa_en && mck_half && ev_mckr) mck_r <= 1'b1;
                    if (ev_mckf) mck_r <= 1'b0;
                    if (is_play && run && ev_cap)  nib_sel <= ~nib_sel;
                    if (is_rec  && run && ev_take) nib_sel <= ~nib_sel;
                end
            end
            if (ev_fall) recm_r <= is_rec & ~ac_s;                 // tVRR / tVRF: from the falling edge of VCK [READ]
        end
    end

    // ------------------------------------------------------------------ outputs
    assign vck      = vck_r ^ P6258_VCK_POL;
    assign mck      = mck_r;
    assign playm    = is_play;
    assign recm     = recm_r;
    // OVF [READ] [94] p. 463: high beyond 80 % of the dynamic range in rec/play, high in every other mode.
    // [COMPUTED] 80 % of half scale = 1638.4 -> |pred - 2048| > 1638 -> pred > 3686 or pred < 410.
    assign ovf      = active ? ((pred_i > 12'd3686) || (pred_i < 12'd410)) : 1'b1;
    assign d_o      = d_out;
    assign d_oe     = sa_en ? is_rec : (~cs_q[1] & ~rd_q[1]);

    assign core_rst    = ac_s;
    assign ch_init_stb = start_now;                                // return to the centre at the start [READ] [94] p. 480
    assign ld_stb      = run & ((is_play & ev_cap) | (is_rec & ev_take));
    assign ln_o        = is_rec ? q_code_i : (nib_sel ? d_in_lat[7:4] : d_in_lat[3:0]);
    assign out_stb     = active & ~sa_hold & ev_out;
    assign ana_stb     = run & is_rec & ev_cap;
    assign tx_en       = is_play;
    assign t_o         = fs_cnt;
    assign t_end_o     = t_end;
    assign ev_rise_o   = ev_rise;
    assign byte_period_o = run & mck_half;
    assign mode_o      = mode;
    assign div_half_o  = t_half;

    // initial index from the command (docs/12 section 1.4.3): ptr <= 31 < 49, zero extension at the top
    generate
        if (P6258_PTR_LAW == PTR_DIRECT)     begin : g_ptr_direct assign init_idx_o = {1'b0, ptr}; end
        else if (P6258_PTR_LAW == PTR_TABLE) begin : g_ptr_table
            (* romstyle = "logic" *) logic [5:0] map_q;
            always_comb map_q = 6'(ptr_get(P6258_PTR_MAP, int'(ptr)));
            assign init_idx_o = map_q;
        end
        else                                 begin : g_ptr_zero   assign init_idx_o = 6'd0; end   // PTR_ZERO: the shell switches P_CH_INIT_IDX_PORT off and the core uses P_RST_IDX
    endgenerate

    // ------------------------------------------------------------------ save state: flat read
    generate
        if (P_SS) begin : g_ss
            always_comb begin
                ss_do = '0;
                ss_do[P_FS +: TW]   = fs_cnt;      ss_do[P_VCK +: 1]  = vck_r;
                ss_do[P_MCK +: 1]   = mck_r;       ss_do[P_MHALF +: 1] = mck_half;
                ss_do[P_NIB +: 1]   = nib_sel;     ss_do[P_MODE +: 2] = mode;
                ss_do[P_PHC +: 3]   = mck_phase_cnt;
                ss_do[P_CSQ +: 2]   = cs_q;        ss_do[P_RDQ +: 2]  = rd_q;   ss_do[P_WRQ +: 2] = wr_q;
                ss_do[P_WR3 +: 1]   = wr_q3;       ss_do[P_CS3 +: 1]  = cs_q3;
                ss_do[P_DIN +: 8]   = d_in_lat;    ss_do[P_DOUT +: 8] = d_out;
                ss_do[P_CMD +: 3]   = cmd;         ss_do[P_PTR +: 5]  = ptr;
                ss_do[P_ACQ +: 2]   = ac_q;        ss_do[P_DCL +: 1]  = dc_lat;
                ss_do[P_RECM +: 1]  = recm_r;
            end
        end else begin : g_nss
            assign ss_do = '0;
        end
    endgenerate
endmodule
