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

// rmYM2203_opl - the OPL models of the rmYM2203 core: YM3812 (OPL2) and YM3526 (OPL). Bus, registers, phase generator,
// envelope, operator, rhythm, timers, mix. Written from docs/08-opl-sources.md (Yamaha manuals) and docs/09-opl-behaviour.md
// (measurements on a reference used as a black box); the structure is in docs/10-opl-design.md.
//
// Time: a frame of 72 cen, one sample per frame; fc is the number of the incoming cen (0 = cen of the sample strobe). Slot s
// (0..17, in the order of the register offsets) enters the chain at the edge fc = 4s - 3 and moves one stage every 4 cen (edges
// with fc mod 4 = 1): K0 channel registers, K1 operator registers, K2 phase and envelope, R3 final phase (rhythm) and attenuation,
// R4 tremolo, R5 total attenuation, R6 operator output, R7/R8 wait, then the mix. Every input is taken at the edge the
// measurements give (docs/09 section 4): the values "at cen X" are those of the registers before the edge X + 1.
`default_nettype none

// 32-word memory in MLAB cells: asynchronous read, clocked write (no M10K)
module rm_oplram #(parameter int W = 8) (
    input  wire          clk,
    input  wire  [4:0]   ra,
    output logic [W-1:0] rd,
    input  wire          we,
    input  wire  [4:0]   wa,
    input  wire  [W-1:0] wd
);
    (* ramstyle = "MLAB, no_rw_check" *) logic [W-1:0] mem [0:31];
    assign rd = mem[ra];
    always_ff @(posedge clk) if (we) mem[wa] <= wd;
endmodule

(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name AUTO_ROM_RECOGNITION OFF; -name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module rm_opl #(parameter bit OPL2 = 1'b1, parameter bit HAS_SS = 1'b1, parameter bit HAS_VOL = 1'b0) (
    input  wire          clk,
    input  wire          rst,          // synchronous, at least 32 clocks (it clears the memories one word per clock)
    input  wire          cen,
    input  wire  [7:0]   din,
    input  wire          a0,
    input  wire          cs_n,
    input  wire          wr_n,
    output logic [7:0]   dout,
    output logic         irq_n,
    output logic [15:0]  snd,
    output logic         sample,
    // per-voice volume (with HAS_VOL only): 8 bits unsigned, 8'h10 = 1; [8*c +: 8] channel c (0..8); in rhythm mode the voices use
    // [72 +: 8] bass drum, [80 +: 8] snare drum, [88 +: 8] tom, [96 +: 8] cymbal, [104 +: 8] hi-hat
    input  wire  [111:0] ch_vol,
    input  wire  [9:0]   ss_addr,
    input  wire  [31:0]  ss_wdata,
    input  wire          ss_we,
    output logic [31:0]  ss_rdata
);
`include "rmYM2203_tables.svh"

    // REF = 1 only in the benches that replay vectors recorded from the reference (macro RM_OPL_REF): rate key scaling, decay at
    // rates 48 and above, release, CSM, the KSL codes and the scale of the feedback as the reference, so that everything else
    // compares at zero differences. In any other use REF = 0: those six points follow the Yamaha manual (docs/08 section 3,
    // docs/09 section 11)
`ifdef RM_OPL_REF
    localparam bit REF = 1'b1;
`else
    localparam bit REF = 1'b0;
`endif

    // ---------------------------------------------------------------- slots, channels, registers
    function automatic logic [3:0] ch_of(input logic [4:0] s);          // channel of the slot
        unique case (s)
            5'd0, 5'd3: ch_of = 4'd0;   5'd1, 5'd4: ch_of = 4'd1;   5'd2, 5'd5: ch_of = 4'd2;
            5'd6, 5'd9: ch_of = 4'd3;   5'd7, 5'd10: ch_of = 4'd4;  5'd8, 5'd11: ch_of = 4'd5;
            5'd12, 5'd15: ch_of = 4'd6; 5'd13, 5'd16: ch_of = 4'd7; default: ch_of = 4'd8;
        endcase
    endfunction
    function automatic logic op2_of(input logic [4:0] s);                // operator 2 of the channel
        op2_of = (s >= 5'd3 && s <= 5'd5) || (s >= 5'd9 && s <= 5'd11) || (s >= 5'd15);
    endfunction
    function automatic logic off_ok(input logic [4:0] o);                // register offset that corresponds to a slot
        off_ok = (o[4:3] != 2'd3) && (o[2:0] <= 3'd5);
    endfunction
    function automatic logic [4:0] slot_of(input logic [4:0] o);         // slot of the offset (0..17)
        slot_of = (o[4:3] == 2'd0) ? {2'b0, o[2:0]} : (o[4:3] == 2'd1) ? (5'd6 + {2'b0, o[2:0]}) : (5'd12 + {2'b0, o[2:0]});
    endfunction
    // offset in the frame (0..71) of the instant U = 4s + 4 of slot s, plus the window w
    function automatic logic [6:0] fo_of(input logic [4:0] s, input logic [3:0] w);
        logic [7:0] t;
        t = {1'b0, s, 2'b00} + 8'd4 + {4'b0, w};
        fo_of = (t >= 8'd72) ? 7'(t - 8'd72) : t[6:0];
    endfunction
    // row of the envelope pattern (index 0 first): 01010101 / 01010111 / 01110111 / 01111111
    function automatic logic eg_pat(input logic [1:0] row, input logic [2:0] idx);
        unique case (row)
            2'd0: eg_pat = idx[0];
            2'd1: eg_pat = idx[0] | (idx == 3'd6);
            2'd2: eg_pat = (idx[1:0] != 2'd0);
            default: eg_pat = (idx != 3'd0);
        endcase
    endfunction
    // KSL table (docs/09 section 7): F >> 6 -> steps of 32 units at block 7
    function automatic logic [5:0] ksl_rom(input logic [3:0] n);
        unique case (n)
            4'd0: ksl_rom = 6'd0;   4'd1: ksl_rom = 6'd24;  4'd2: ksl_rom = 6'd32;  4'd3: ksl_rom = 6'd37;
            4'd4: ksl_rom = 6'd40;  4'd5: ksl_rom = 6'd43;  4'd6: ksl_rom = 6'd45;  4'd7: ksl_rom = 6'd47;
            4'd8: ksl_rom = 6'd48;  4'd9: ksl_rom = 6'd50;  4'd10: ksl_rom = 6'd51; 4'd11: ksl_rom = 6'd52;
            4'd12: ksl_rom = 6'd53; 4'd13: ksl_rom = 6'd54; 4'd14: ksl_rom = 6'd55; default: ksl_rom = 6'd56;
        endcase
    endfunction
    // half of the frequency multiplier (MULTI 0 = 1/2, handled apart)
    function automatic logic [3:0] mul_h(input logic [3:0] m);
        unique case (m)
            4'd11: mul_h = 4'd10; 4'd13: mul_h = 4'd12; 4'd14: mul_h = 4'd15; default: mul_h = m;
        endcase
    endfunction

    // envelope states (0 = release: the word cleared by reset is "release at 1023", the envelope is stored inverted)
    localparam logic [1:0] M_R = 2'd0, M_A = 2'd1, M_D = 2'd2, M_S = 2'd3;
    // rhythm noise: a 23-bit register that steps at EVERY SLOT (18 steps per sample) with z[t+23] = z[t+22] ^ z[t+14] ^ z[t+13]
    // ^ z[t]; hi-hat and snare read the same bit, each at its own slot (3 steps apart). Value after reset: the register is held
    // while reset is active (measured: reset released at every offset of the frame, docs/09 section 9)
    localparam logic [22:0] NZ_RST = 23'h7C01FF;

    // ---------------------------------------------------------------- state (all in one structure: reset and savestate in one place)
    typedef struct packed {
        logic [6:0]  fc;                                   // incoming cen of the frame
        logic [13:0] cnt;                                  // sample counter (envelope, vibrato)
        logic [7:0]  n210;                                 // tremolo counter (one step every 64 samples, modulo 210)
        logic [22:0] nz;                                   // noise: 23-bit register, one step per slot
        logic [7:0]  areg, dreg, preg;                     // address, last data, pending register
        logic        pv;                                   // operator write pending
        logic [2:0]  done;                                 // fields already transferred: window 0, 4, 12
        logic [3:0]  qc;                                   // cen since the last bus write (saturated at 15)
        logic        wse, dam, dvb, ren, renk;             // $01 bit 5, $BD bit 7, 6, 5; ren taken at fc 49 for the keys
        logic [4:0]  rb, rbl;                              // $BD bits 4-0 and the copy taken at fc 1
        logic [7:0]  n1, n2, c1, c2;                       // timers: registers and counters
        logic        en1, en2, m1, m2, f1, f2;
        logic [3:0]  pre;                                  // timer prescaler (frames)
        logic [1:0]  clrc;                                 // cen in which the flag clear still suppresses a new flag
        logic [3:0]  h13a, h13b;                           // bits 8, 7, 3, 2 of the phase of slot 13: last pass and the one before
        logic [1:0]  t17a, t17b;                           // bits 5, 3 of the phase of slot 17
        // K0, K1
        logic [4:0]  s0, s1, s2, s3, s4, s5, s6, s7;       // slot of each stage
        logic [17:0] ca, cb, c2r;                          // channel registers: fb[2:0], con, key, blk[2:0], fh[1:0], fl[7:0]
        logic [33:0] ob, o2r;                              // operator registers: ws, rr, sl, dr, ar, tl, ksl, am, mul, ksr, egt, vib
        // K2
        logic        key2, rk2, ren82, dvb2, wse2;
        logic [13:0] cnt2;
        logic [2:0]  lc2;                                  // vibrato phase (LFO counter) taken at K2
        logic [15:0] px;
        logic [18:0] pprod;
        logic        rise;
        logic [5:0]  erate;
        logic        eatk;
        logic [1:0]  emode;
        logic        etr;                                  // pass of the crossing of SL with sustain: stored bit of rate 0
        logic [11:0] lvl;
        logic [9:0]  ph_n, eg_n;
        logic        elast;
        // R3, R4, R5
        logic [9:0]  ph3, ph4, ph5;
        logic [12:0] att3, att4, att5;
        logic        amb3, amb4;
        logic [3:0]  amv4;
        logic [1:0]  ws3, ws4, ws5;
        logic [2:0]  fb3, fb4, fb5;
        logic        con3, con4, con5, rk3, rk4, rk5, ren83, ren84, ren85;
        // operator
        logic [9:0]  oph;
        logic [13:0] ox;
        logic [12:0] oout;
        // R6, R7, R8
        logic [12:0] out6, out7, out8;
        logic        con6, con7, rk6, rk7, ren86, ren87;
        // mix
        logic [16:0] acca, accb, hold05, h68a, h68b;
        logic [15:0] snd;
        logic        smp;
        logic        csm, nts;                             // $08 bit 7 and bit 6
        logic        csmk;                                 // CSM: key to every slot for one pass after the overflow of timer 1
        logic        run;                                  // the frame in progress started (offset 0) outside reset
        logic [12:0] lc;                                   // LFO counter (tremolo, vibrato): like cnt, but it starts from the first whole frame
    } st_t;
    localparam int RW = $bits(st_t);
    localparam int NW = (RW + 31) / 32;

    function automatic st_t st_reset();
        st_reset = '0;
        st_reset.fc = 7'd1;           // power-up value: reset does not touch the frame counter (docs/09 section 10)
        st_reset.nz = NZ_RST;
        st_reset.qc = 4'd15;
    endfunction

    st_t r, n;
    localparam st_t ST_INIT = st_reset();
    initial r = ST_INIT;

    // ---------------------------------------------------------------- bus: one write per falling edge of the strobe
    logic wr_lvl, wr_q, wp_v, wp_a0; logic [7:0] wp_d;
    assign wr_lvl = ~cs_n & ~wr_n;
    logic wr_pulse; assign wr_pulse = wr_lvl & ~wr_q;
    logic ss_bw; assign ss_bw = HAS_SS & ss_we & (ss_addr == 10'h1C0);      // savestate: word of the write front end
    // timer registers ($02, $03, $04): the data write is taken at the clock of the pulse (tq), acts on irq_n and on the status
    // from the next clock (tq_vis) and enters the state at the first cen after the pulse, before the timer tick (docs/09 section 10)
    logic tq_v, tq_vis; logic [1:0] tq_r; logic [7:0] tq_d;
    logic tq_ld; logic [7:0] tq_areg;
    always_ff @(posedge clk) begin
        if (rst) begin wr_q <= 1'b0; wp_v <= 1'b0; wp_a0 <= 1'b0; wp_d <= 8'd0; tq_v <= 1'b0; tq_vis <= 1'b0; tq_r <= 2'd0; tq_d <= 8'd0; end
        else if (ss_bw) begin
            wr_q <= ss_wdata[0]; wp_v <= ss_wdata[1]; wp_a0 <= ss_wdata[2]; wp_d <= ss_wdata[10:3];
            tq_v <= ss_wdata[11]; tq_vis <= ss_wdata[12]; tq_r <= ss_wdata[14:13]; tq_d <= ss_wdata[22:15];
        end
        else begin
            wr_q <= wr_lvl;
            if (cen) wp_v <= 1'b0;
            else if (wr_pulse) begin wp_v <= 1'b1; wp_a0 <= a0; wp_d <= din; end
            if (tq_ld) begin tq_v <= 1'b1; tq_vis <= 1'b0; tq_r <= tq_areg[1:0]; tq_d <= din; end
            else begin
                if (cen) begin tq_v <= 1'b0; tq_vis <= 1'b0; end
                else tq_vis <= tq_v;
            end
        end
    end
    logic ev_v, ev_a0; logic [7:0] ev_d;       // write of this cen
    assign ev_v  = wr_pulse | wp_v;
    assign ev_a0 = wr_pulse ? a0 : wp_a0;
    assign ev_d  = wr_pulse ? din : wp_d;

    // ---------------------------------------------------------------- memories
    // operator registers (34 bits), channel registers (three memories: $A0, $B0, $C0), phase state, envelope state, feedback history
    logic [4:0]  rop_ra, rop_wa;   logic [33:0] rop_rd, rop_wd;   logic rop_we;
    logic [4:0]  rc_ra, rc_wa;     logic [7:0]  rca_rd, rca_wd;   logic rca_we;
    logic [5:0]  rcb_rd, rcb_wd;   logic rcb_we;
    logic [3:0]  rcc_rd, rcc_wd;   logic rcc_we;
    logic [4:0]  rpg_ra, rpg_wa;   logic [19:0] rpg_rd, rpg_wd;   logic rpg_we;
    logic [12:0] reg_rd, reg_wd;   logic reg_we;
    logic [4:0]  rfb_ra, rfb_wa;   logic [25:0] rfb_rd, rfb_wd;   logic rfb_we;
    // savestate access (chip stopped) and clearing at reset
    logic [4:0] swp;
    always_ff @(posedge clk) swp <= rst ? swp + 5'd1 : 5'd0;
    logic ss_on; assign ss_on = HAS_SS & ~cen;         // the read addresses do not depend on rst nor on ss_we (timing)
    logic ss_w;  assign ss_w  = HAS_SS & ss_we & ~rst;
    logic ss_rop, ss_rc, ss_rpg, ss_reg, ss_rfb;
    assign ss_rop = (ss_addr[9:6] == 4'b0100);     // $100 + 2*slot + part
    assign ss_rc  = (ss_addr[9:5] == 5'b01010);    // $140 + channel
    assign ss_rpg = (ss_addr[9:5] == 5'b01011);    // $160 + slot
    assign ss_reg = (ss_addr[9:5] == 5'b01100);    // $180 + slot
    assign ss_rfb = (ss_addr[9:5] == 5'b01101);    // $1A0 + channel
    // addresses and writes of the chip (decided further down)
    logic [4:0]  c_rop_ra, c_rop_wa; logic [33:0] c_rop_wd; logic c_rop_we;
    logic [4:0]  c_rc_ra, c_rc_wa;   logic c_rca_we, c_rcb_we, c_rcc_we; logic [7:0] c_rc_wd;
    logic [4:0]  c_rpg_a;            logic [19:0] c_rpg_wd; logic c_rpg_we;
    logic [12:0] c_reg_wd;           logic c_reg_we;
    logic [4:0]  c_rfb_a;            logic [25:0] c_rfb_wd; logic c_rfb_we;
    always_comb begin
        rop_ra = ss_on ? ss_addr[5:1] : c_rop_ra;
        rop_wa = rst ? swp : (ss_w ? ss_addr[5:1] : c_rop_wa);
        rop_wd = rst ? 34'd0 : (ss_w ? (ss_addr[0] ? {OPL2 ? ss_wdata[1:0] : 2'b00, rop_rd[31:0]} : {rop_rd[33:32], ss_wdata}) : c_rop_wd);
        rop_we = rst | (ss_w & ss_rop) | (cen & c_rop_we);
        rc_ra  = ss_on ? ss_addr[4:0] : c_rc_ra;
        rc_wa  = rst ? swp : (ss_w ? ss_addr[4:0] : c_rc_wa);
        rca_wd = rst ? 8'd0 : (ss_w ? ss_wdata[7:0] : c_rc_wd);
        rcb_wd = rst ? 6'd0 : (ss_w ? ss_wdata[13:8] : c_rc_wd[5:0]);
        rcc_wd = rst ? 4'd0 : (ss_w ? ss_wdata[17:14] : c_rc_wd[3:0]);
        rca_we = rst | (ss_w & ss_rc) | (cen & c_rca_we);
        rcb_we = rst | (ss_w & ss_rc) | (cen & c_rcb_we);
        rcc_we = rst | (ss_w & ss_rc) | (cen & c_rcc_we);
        rpg_ra = ss_on ? ss_addr[4:0] : c_rpg_a;
        rpg_wa = rst ? swp : (ss_w ? ss_addr[4:0] : c_rpg_a);
        rpg_wd = rst ? 20'd0 : (ss_w ? ss_wdata[19:0] : c_rpg_wd);
        rpg_we = rst | (ss_w & ss_rpg) | (cen & c_rpg_we);
        reg_wd = rst ? 13'd0 : (ss_w ? ss_wdata[12:0] : c_reg_wd);
        reg_we = rst | (ss_w & ss_reg) | (cen & c_reg_we);
        rfb_ra = ss_on ? ss_addr[4:0] : c_rfb_a;
        rfb_wa = rst ? swp : (ss_w ? ss_addr[4:0] : c_rfb_a);
        rfb_wd = rst ? 26'd0 : (ss_w ? ss_wdata[25:0] : c_rfb_wd);
        rfb_we = rst | (ss_w & ss_rfb) | (cen & c_rfb_we);
    end
    rm_oplram #(.W(34)) u_rop (.clk(clk), .ra(rop_ra), .rd(rop_rd), .we(rop_we), .wa(rop_wa), .wd(rop_wd));
    rm_oplram #(.W(8))  u_rca (.clk(clk), .ra(rc_ra),  .rd(rca_rd), .we(rca_we), .wa(rc_wa),  .wd(rca_wd));
    rm_oplram #(.W(6))  u_rcb (.clk(clk), .ra(rc_ra),  .rd(rcb_rd), .we(rcb_we), .wa(rc_wa),  .wd(rcb_wd));
    rm_oplram #(.W(4))  u_rcc (.clk(clk), .ra(rc_ra),  .rd(rcc_rd), .we(rcc_we), .wa(rc_wa),  .wd(rcc_wd));
    rm_oplram #(.W(20)) u_rpg (.clk(clk), .ra(rpg_ra), .rd(rpg_rd), .we(rpg_we), .wa(rpg_wa), .wd(rpg_wd));
    rm_oplram #(.W(13)) u_reg (.clk(clk), .ra(rpg_ra), .rd(reg_rd), .we(reg_we), .wa(rpg_wa), .wd(reg_wd));
    rm_oplram #(.W(26)) u_rfb (.clk(clk), .ra(rfb_ra), .rd(rfb_rd), .we(rfb_we), .wa(rfb_wa), .wd(rfb_wd));

    // ---------------------------------------------------------------- fields of the registers in the words
    // operator registers: [0] vib, [1] egt, [2] ksr, [6:3] mul, [7] am, [9:8] ksl, [15:10] tl, [19:16] ar, [23:20] dr,
    // [27:24] sl, [31:28] rr, [33:32] ws
    // channel registers:  [7:0] fl, [9:8] fh, [12:10] blk, [13] key, [14] con, [17:15] fb
    logic [1:0] p4;  assign p4 = r.fc[1:0];
    logic       st;  assign st = (p4 == 2'd1);

    // ---------------------------------------------------------------- combinational logic of the stages
    // K2: phase
    logic [9:0]  k2_f;     assign k2_f   = r.c2r[9:0];
    logic [2:0]  k2_blk;   assign k2_blk = r.c2r[12:10];
    logic k2_kprev;
    assign k2_kprev  = rpg_rd[19];
    logic [18:0] k2_acc;   assign k2_acc = rpg_rd[18:0];
    logic [2:0]  vb, vdl;  logic [10:0] f2v;  logic [17:0] fsh;
    always_comb begin
        vb  = r.dvb2 ? k2_f[9:7] : {1'b0, k2_f[9:8]};
        unique case (r.lc2[1:0])
            2'd0: vdl = 3'd0;
            2'd2: vdl = vb;
            default: vdl = {1'b0, vb[2:1]};
        endcase
        if (!r.o2r[0]) f2v = {1'b0, k2_f};
        else f2v = r.lc2[2] ? ({1'b0, k2_f} - {8'd0, vdl}) : ({1'b0, k2_f} + {8'd0, vdl});
        fsh = {7'd0, f2v} << k2_blk;
    end
    logic [19:0] pmul;     assign pmul = {4'd0, r.px} * {16'd0, mul_h(r.o2r[6:3])};
    logic [18:0] acc_n;    assign acc_n = r.rise ? 19'd0 : (k2_acc + r.pprod);
    // K2: envelope
    logic [9:0]  eg_c;     assign eg_c = ~reg_rd[9:0];
    logic [1:0]  mode_c;   assign mode_c = reg_rd[11:10];
    logic        last_c;   assign last_c = reg_rd[12];
    logic        k2_rise, k2_fall;
    assign k2_rise = r.key2 & ~k2_kprev;
    assign k2_fall = ~r.key2 & k2_kprev;
    // rate key scaling (manual p. 13 and 14): N = 2 * block + F-number bit (the second from the top with NOTE SEL 0, the first with
    // NOTE SEL 1); Rks = N with KSR 1, N / 4 with KSR 0. The reference uses block and block / 4
    logic       ks_f;  assign ks_f = r.nts ? k2_f[9] : k2_f[8];
    logic [3:0] rks;
    assign rks = REF ? (r.o2r[2] ? {1'b0, k2_blk} : {3'b0, k2_blk[2]}) : (r.o2r[2] ? {k2_blk, ks_f} : {2'b0, k2_blk[2:1]});
    function automatic logic [5:0] rate_of(input logic [3:0] rv, input logic [3:0] k);
        logic [6:0] t;
        t = {1'b0, rv, 2'b00} + {3'd0, k};
        rate_of = (rv == 4'd0) ? 6'd0 : (t[6] ? 6'd63 : t[5:0]);
    endfunction
    logic [5:0] rt_ar, rt_dr, rt_rr0, rt_rr; logic [6:0] rrt;
    always_comb begin
        rt_ar  = rate_of(r.o2r[19:16], rks);
        rt_dr  = rate_of(r.o2r[23:20], rks);
        rt_rr0 = rate_of(r.o2r[31:28], rks);
        rrt    = {1'b0, r.o2r[31:28], 2'b10} + {3'd0, rks};
        rt_rr  = REF ? (rrt[6] ? 6'd63 : rrt[5:0]) : rt_rr0;        // manual p. 17: the release has the times of the decay
    end
    logic [1:0] mode_k; logic sl_hit; logic [4:0] slv5;
    logic [5:0] d_rate; logic d_atk; logic [1:0] d_mode;
    always_comb begin
        mode_k = k2_rise ? M_A : (k2_fall ? M_R : mode_c);
        slv5   = (r.o2r[27:24] == 4'd15) ? 5'd31 : {1'b0, r.o2r[27:24]};
        sl_hit = (eg_c[9:5] >= slv5);
        d_rate = rt_rr; d_atk = 1'b0; d_mode = M_R;
        unique case (mode_k)
            M_A: begin
                if (eg_c == 10'd0 && !k2_rise) begin d_mode = M_D; d_rate = rt_dr; end
                else begin d_mode = M_A; d_rate = rt_ar; d_atk = 1'b1; end
            end
            M_D: begin
                if (sl_hit) begin
                    if (r.o2r[1] && !r.rk2) begin d_mode = M_S; d_rate = 6'd0; end
                    else begin d_mode = M_R; d_rate = rt_rr0; end
                end else begin d_mode = M_D; d_rate = rt_dr; end
            end
            M_S: begin d_mode = M_S; d_rate = 6'd0; end
            default: begin d_mode = M_R; d_rate = rt_rr; end
        endcase
    end
    // envelope step (docs/09 section 8)
    logic [3:0]  eg_g;  logic [1:0] eg_row; logic [3:0] eg_sh; logic eg_bit, eg_pt; logic [2:0] eg_ix;
    logic signed [11:0] eg_ne, eg_d, eg_s;
    logic [10:0] eg_up; logic [3:0] eg_dn;
    logic [9:0]  eg_nx;
    always_comb begin
        eg_g   = r.erate[5:2];
        eg_row = (eg_g == 4'd0) ? 2'd3 : r.erate[1:0];
        eg_sh  = r.eatk ? ((eg_g >= 4'd10) ? 4'd0 : (4'd10 - eg_g)) : ((eg_g >= 4'd11) ? 4'd0 : (4'd11 - eg_g));
        eg_bit = r.cnt2[eg_sh];
        eg_ix  = ((r.eatk || !REF) && eg_g >= 4'd12) ? {r.cnt2[1:0], 1'b0} : 3'(r.cnt2 >> eg_sh);
        eg_pt  = eg_pat(eg_row, eg_ix);
        eg_ne  = {2'b11, ~eg_c};                                  // ~eg with sign (-(eg + 1))
        unique case (eg_g)
            4'd11:   eg_d = eg_pt ? (eg_ne >>> 3) : 12'sd0;
            4'd12:   eg_d = eg_pt ? ((eg_ne >>> 3) <<< 1) : (eg_ne >>> 3);
            4'd13:   eg_d = eg_pt ? ((eg_ne >>> 2) <<< 1) : (eg_ne >>> 2);
            4'd14:   eg_d = (eg_ne >>> 2) <<< 1;
            4'd15:   eg_d = 12'sd0;
            default: eg_d = eg_pt ? (eg_ne >>> 4) : 12'sd0;
        endcase
        eg_s  = $signed({2'b00, eg_c}) + eg_d;
        // decay at rates 48 and above. Manual, Table 3-6: 1, 2, 4, 8 steps per sample at rates 48, 52, 56, 60, and the rows in
        // between x 5/4, 6/4, 7/4 (the pattern advances two positions per sample, as in the attack). Reference: 2, 4, 8, 15
        if (eg_g <= 4'd11) eg_dn = {3'd0, eg_pt};
        else if (REF) eg_dn = (eg_g == 4'd12) ? 4'd2 : (eg_g == 4'd13) ? 4'd4 : (eg_g == 4'd14) ? 4'd8 : 4'd15;
        else eg_dn = (eg_g == 4'd12) ? (eg_pt ? 4'd2 : 4'd1) : (eg_g == 4'd13) ? (eg_pt ? 4'd4 : 4'd2) : (eg_g == 4'd14) ? (eg_pt ? 4'd8 : 4'd4) : 4'd8;
        eg_up = {1'b0, eg_c} + {7'd0, eg_dn};
        if (r.eatk && eg_g == 4'd15) eg_nx = 10'd0;
        else if (eg_bit == last_c || r.erate == 6'd0) eg_nx = eg_c;
        else if (r.eatk) eg_nx = eg_s[11] ? 10'd0 : eg_s[9:0];
        else eg_nx = eg_up[10] ? 10'd1023 : eg_up[9:0];
    end
    // K2: level (TL and KSL)
    logic [6:0] ksl_b; logic [11:0] ksl_v, lvl_c;
    always_comb begin
        ksl_b = {1'b0, ksl_rom(k2_f[9:6])} - {1'b0, ~k2_blk, 3'b000};        // ROM - 8 * (7 - block)
        ksl_v = ksl_b[6] ? 12'd0 : {1'b0, ksl_b[5:0], 5'd0};
        // manual Table 3-4 (p. 16): KSL 01 = 3 dB/octave, 10 = 1.5 dB/octave, 11 = 6 dB/octave; the reference has 01 and 10 exchanged
        unique case (r.o2r[9:8])
            2'd0: lvl_c = 12'd0;
            2'd1: lvl_c = REF ? (ksl_v >> 2) : (ksl_v >> 1);
            2'd2: lvl_c = REF ? (ksl_v >> 1) : (ksl_v >> 2);
            default: lvl_c = ksl_v;
        endcase
        lvl_c = lvl_c + {1'b0, r.o2r[15:10], 5'd0};
    end
    // R3: final phase (rhythm)
    function automatic logic rhy_f(input logic [3:0] h, input logic [1:0] t);     // h = {h8, h7, h3, h2}, t = {t5, t3}
        rhy_f = (h[0] ^ h[2]) | (h[1] ^ t[1]) | (t[0] ^ t[1]);
    endfunction
    logic nz_sd; assign nz_sd = r.nz[0];
    logic [9:0] ph_f; logic pb13, pb17;
    always_comb begin
        pb13 = rhy_f(r.h13a, r.t17b);
        pb17 = rhy_f(r.h13b, r.t17a);
        ph_f = r.ph_n;
        if (r.ren) begin
            if (r.s2 == 5'd13) ph_f = {pb13, (pb13 ^ r.nz[0]) ? 9'h0D0 : 9'h034};
            else if (r.s2 == 5'd16) ph_f = {r.h13b[3], r.h13b[3] ^ nz_sd, 8'h00};
            else if (r.s2 == 5'd17) ph_f = {pb17, 9'h080};
        end
    end
    // R4: tremolo
    logic [7:0] am_tri; assign am_tri = (r.n210 <= 8'd104) ? r.n210 : (8'd210 - r.n210);
    // operator
    logic [3:0] s5ch;  assign s5ch = ch_of(r.s5);
    logic       s5op2; assign s5op2 = op2_of(r.s5);
    // the feedback memory holds the last output of operator 1 and HALF the sum of the last two: the sum has 14 bits and its
    // bit 0 is never used (computed at the write: the adder is not in the path of the phase). Manual Table 3-8 (p. 21): FB 1..7
    // = pi/16 .. 4 pi for a full-scale output, that is the sum >> (9 - FB). The reference wraps the sum at 13 bits and shifts
    // it by 10 - FB, half the modulation of the manual
    logic [12:0] fb_h0, fb_s, fb_x; logic [9:0] fb_v;
    always_comb begin
        fb_h0 = rfb_rd[12:0];
        fb_s  = rfb_rd[25:13];
        fb_x  = REF ? {fb_s[11], fb_s[11:0]} : fb_s;
        fb_v  = (r.fb5 == 3'd0) ? 10'd0 : 10'($signed(fb_x) >>> ((REF ? 4'd9 : 4'd8) - {1'b0, r.fb5}));
    end
    logic nomod; assign nomod = r.con5 | (r.rk5 & r.ren85 & (s5ch >= 4'd7));
    logic [9:0] oph_c; assign oph_c = r.ph5 + (s5op2 ? (nomod ? 10'd0 : r.out8[9:0]) : fb_v);
    logic [7:0] sidx;  assign sidx = r.oph[8] ? ~r.oph[7:0] : r.oph[7:0];
    logic [13:0] ox_c; assign ox_c = {2'b00, rm_logsin(sidx)} + {1'b0, r.att5};
    logic [11:0] om;   logic [12:0] oout_c;
    always_comb begin
        om = (r.ox[13:8] >= 6'd13) ? 12'd0 : (({1'b1, rm_exp(~r.ox[7:0]), 1'b0}) >> r.ox[11:8]);
        unique case (r.ws5)
            2'd0: oout_c = r.oph[9] ? ~{1'b0, om} : {1'b0, om};
            2'd1: oout_c = r.oph[9] ? 13'd0 : {1'b0, om};
            2'd2: oout_c = {1'b0, om};
            default: oout_c = r.oph[8] ? 13'd0 : {1'b0, om};
        endcase
    end
    // mix
    logic [3:0] s7ch;  assign s7ch = ch_of(r.s7);
    logic       s7op2; assign s7op2 = op2_of(r.s7);
    logic mx_g2, mx_rt, mx_on; logic signed [16:0] mx_v, mx_w;
    // per-voice volume (with HAS_VOL only): one multiplier, two registered products in the sub-steps of stage R7: the output of the
    // slot by the volume of its channel (fc mod 4 = 2) and by the volume of its rhythm voice (fc mod 4 = 3); the volume is selected
    // and registered one cen earlier, so the choice among the 14 volumes is not in the path of the multiplier. The mix chooses with
    // the rhythm mode of its own cen (measured instant, docs/09 section 4). Without HAS_VOL no multiplier and no registers
    logic signed [21:0] mpa, mpb;
    logic ss_vw; assign ss_vw = HAS_SS & HAS_VOL & ss_we & (ss_addr == 10'h1C1 || ss_addr == 10'h1C2 || ss_addr == 10'h1C3);
    logic [7:0] mvq;                   // selected volume, registered one sub-step before the product (timing)
    generate if (HAS_VOL) begin : g_vol
        logic [7:0] mv; logic signed [21:0] mprod;
        always_comb begin
            // at the stage edge: the volume of the channel of the slot entering R7; at the next sub-step: that of its rhythm voice
            if (p4 == 2'd1) mv = ch_vol[8 * ch_of(r.s6) +: 8];
            else unique case (r.s7)
                5'd12, 5'd15: mv = ch_vol[72 +: 8];      // bass drum
                5'd16: mv = ch_vol[80 +: 8];             // snare drum
                5'd14: mv = ch_vol[88 +: 8];             // tom
                5'd17: mv = ch_vol[96 +: 8];             // cymbal
                default: mv = ch_vol[104 +: 8];          // hi-hat
            endcase
        end
        assign mprod = $signed(r.out7) * $signed({1'b0, mvq});
        always_ff @(posedge clk) begin
            if (rst) begin mpa <= 22'sd0; mpb <= 22'sd0; mvq <= 8'd0; end
            else if (ss_vw) begin
                if (ss_addr[1:0] == 2'd1) mpa <= ss_wdata[21:0];
                if (ss_addr[1:0] == 2'd2) mpb <= ss_wdata[21:0];
                if (ss_addr[1:0] == 2'd3) mvq <= ss_wdata[7:0];
            end
            else if (cen) begin
                if (p4 == 2'd1 || p4 == 2'd2) mvq <= mv;
                if (p4 == 2'd2) mpa <= mprod;
                if (p4 == 2'd3) mpb <= mprod;
            end
        end
    end else begin : g_novol
        assign mpa = 22'sd0; assign mpb = 22'sd0; assign mvq = 8'd0;
    end endgenerate
    logic signed [22:0] mx_p; logic signed [18:0] mx_q;
    always_comb begin
        mx_g2 = r.ren & (s7ch >= 4'd6);
        mx_rt = r.rk7 & r.ren87 & (s7ch >= 4'd7);
        mx_on = s7op2 | mx_rt | r.con7;
        mx_v  = mx_on ? 17'($signed(r.out7)) : 17'sd0;
        if (mx_g2) mx_v = mx_v <<< 1;
        // the voice by its volume, divided by 16, is limited to 14 bits (measured: docs/09 section 13); at volume 1 a voice (at most
        // 2 * 4085 in rhythm mode) never reaches the limit, so 8'h10 and HAS_VOL = 0 give the same samples
        mx_p = mx_g2 ? {mpb, 1'b0} : 23'(mpa);
        mx_q = mx_p[22:4];
        mx_w = !HAS_VOL ? mx_v : !mx_on ? 17'sd0 : (mx_q > 19'sd8191) ? 17'sd8191 : (mx_q < -19'sd8192) ? -17'sd8192 : mx_q[16:0];
    end
    logic [16:0] out_sum; logic [15:0] out_clip;
    always_comb begin
        out_sum  = r.hold05 + r.h68b;
        out_clip = (out_sum[16] != out_sum[15]) ? {out_sum[16], {15{~out_sum[16]}}} : out_sum[15:0];
    end

    // ---------------------------------------------------------------- bus: decoding of the write of this cen
    logic ev_dat, ev_adr, ev_perop; logic [2:0] ev_grp;
    always_comb begin
        ev_adr   = ev_v & ~ev_a0;
        ev_dat   = ev_v & ev_a0;
        ev_grp   = r.areg[7:5];
        ev_perop = off_ok(r.areg[4:0]) & ((ev_grp >= 3'd1 && ev_grp <= 3'd4) | (OPL2 & ev_grp == 3'd7));
    end
    // pending write after the write of this cen, and its transfer to the operator
    logic p_v; logic [7:0] p_reg, p_d; logic [2:0] p_done; logic [3:0] p_since;
    logic [4:0] p_slot; logic [2:0] p_grp; logic [2:0] p_cls, p_go;
    always_comb begin
        p_v = r.pv; p_reg = r.preg; p_done = r.done; p_d = r.dreg;
        if (ev_dat) begin
            p_d = ev_d;
            if (ev_perop) begin p_v = 1'b1; p_reg = r.areg; p_done = 3'b000; end
            else p_v = 1'b0;
        end
        p_since = ev_v ? 4'd0 : r.qc;
        p_slot  = slot_of(p_reg[4:0]);
        p_grp   = p_reg[7:5];
        p_cls   = (p_grp == 3'd1) ? 3'b111 : (p_grp == 3'd2) ? 3'b100 : 3'b001;      // windows present in the register: 0, 4, 12
        p_go[0] = p_v & p_cls[0] & ~p_done[0] & (r.fc == fo_of(p_slot, 4'd0));
        p_go[1] = p_v & p_cls[1] & ~p_done[1] & (r.fc == fo_of(p_slot, 4'd4))  & (p_since >= 4'd4);
        p_go[2] = p_v & p_cls[2] & ~p_done[2] & (r.fc == fo_of(p_slot, 4'd12)) & (p_since >= 4'd12);
    end
    always_comb begin
        c_rop_wa = p_slot;
        c_rop_wd = rop_rd;
        c_rop_we = |p_go;
        unique case (p_grp)
            3'd1: begin
                if (p_go[0]) begin c_rop_wd[0] = p_d[6]; c_rop_wd[1] = p_d[5]; end
                if (p_go[1]) begin c_rop_wd[2] = p_d[4]; c_rop_wd[6:3] = p_d[3:0]; end
                if (p_go[2]) c_rop_wd[7] = p_d[7];
            end
            3'd2: if (p_go[2]) begin c_rop_wd[9:8] = p_d[7:6]; c_rop_wd[15:10] = p_d[5:0]; end
            3'd3: if (p_go[0]) begin c_rop_wd[19:16] = p_d[7:4]; c_rop_wd[23:20] = p_d[3:0]; end
            3'd4: if (p_go[0]) begin c_rop_wd[27:24] = p_d[7:4]; c_rop_wd[31:28] = p_d[3:0]; end
            default: if (p_go[0]) c_rop_wd[33:32] = p_d[1:0];
        endcase
    end
    // reads: operator registers for K1 (period with fc mod 4 = 1) or for the pending write (fc mod 4 = 0)
    assign c_rop_ra = (p4 == 2'd0) ? p_slot : r.s0;
    // channel registers: immediate write, read of the channel of the slot entering K0
    logic [4:0] s_in; assign s_in = (r.fc[6:2] == 5'd17) ? 5'd0 : (r.fc[6:2] + 5'd1);
    logic ev_chn; assign ev_chn = ev_dat & (r.areg[3:0] <= 4'd8);
    assign tq_areg = r.areg;
    assign tq_ld   = wr_pulse & a0 & (r.areg == 8'h02 || r.areg == 8'h03 || r.areg == 8'h04);
    always_comb begin
        c_rc_ra  = {1'b0, ch_of(s_in)};
        c_rc_wa  = {1'b0, r.areg[3:0]};
        c_rc_wd  = ev_d;
        c_rca_we = ev_chn & (r.areg[7:4] == 4'hA);      // $A0-$A8: F-number low
        c_rcb_we = ev_chn & (r.areg[7:4] == 4'hB);      // $B0-$B8: key, block, F-number high
        c_rcc_we = ev_chn & (r.areg[7:4] == 4'hC);      // $C0-$C8: feedback, CON
    end
    // phase and envelope state of the slot in K2: read for the whole window, written at the last edge (fc mod 4 = 0)
    assign c_rpg_a  = r.s2;
    assign c_rpg_wd = {r.key2, acc_n};
    assign c_rpg_we = (p4 == 2'd0);
    assign c_reg_wd = {r.elast, r.emode, ~r.eg_n};
    assign c_reg_we = (p4 == 2'd0);
    // feedback history of the channel in R5: read in the window, written when operator 1 comes out
    assign c_rfb_a  = {1'b0, s5ch};
    assign c_rfb_wd = {13'(({r.oout[12], r.oout} + {fb_h0[12], fb_h0}) >> 1), r.oout};
    assign c_rfb_we = st & ~s5op2;

    // ---------------------------------------------------------------- next state
    logic tk1, tk2, sup; logic [3:0] pre_n;
    logic [7:0] e_n1, e_n2, e_c1, e_c2; logic e_en1, e_en2, e_f1, e_f2, e_m1, e_m2; logic [1:0] e_clrc;
    always_comb begin
        e_n1 = r.n1; e_n2 = r.n2; e_c1 = r.c1; e_c2 = r.c2; e_en1 = r.en1; e_en2 = r.en2;
        e_f1 = r.f1; e_f2 = r.f2; e_m1 = r.m1; e_m2 = r.m2; e_clrc = r.clrc;
        if (tq_v) begin
            unique case (tq_r)
                2'd2: e_n1 = tq_d;
                2'd3: e_n2 = tq_d;
                default: begin
                    if (tq_d[7]) begin e_f1 = 1'b0; e_f2 = 1'b0; e_clrc = 2'd3; end
                    else begin
                        if (tq_d[0] && !r.en1) e_c1 = r.n1;
                        if (tq_d[1] && !r.en2) e_c2 = r.n2;
                        e_en1 = tq_d[0]; e_en2 = tq_d[1]; e_m1 = tq_d[6]; e_m2 = tq_d[5];
                        if (tq_d[6]) e_f1 = 1'b0;
                        if (tq_d[5]) e_f2 = 1'b0;
                    end
                end
            endcase
        end
    end
    always_comb begin
        n = r;
        n.fc  = (r.fc == 7'd71) ? 7'd0 : (r.fc + 7'd1);
        if (r.qc != 4'd15) n.qc = r.qc + 4'd1;
        n.n1 = e_n1; n.n2 = e_n2; n.c1 = e_c1; n.c2 = e_c2; n.en1 = e_en1; n.en2 = e_en2;
        n.f1 = e_f1; n.f2 = e_f2; n.m1 = e_m1; n.m2 = e_m2;
        n.clrc = (e_clrc != 2'd0) ? (e_clrc - 2'd1) : 2'd0;
        // ---- counters, noise, timers (fc = 4)
        pre_n = r.pre + 4'd1;
        tk1 = (r.fc == 7'd4) & (pre_n[1:0] == 2'd0) & e_en1;
        tk2 = (r.fc == 7'd4) & (pre_n == 4'd0) & e_en2;
        sup = (e_clrc != 2'd0);
        if (r.fc[1:0] == 2'd0) n.nz = {r.nz[22] ^ r.nz[14] ^ r.nz[13] ^ r.nz[0], r.nz[22:1]};      // noise: one step per slot
        if (r.fc == 7'd0) n.run = 1'b1;
        if (r.fc == 7'd4) n.csmk = 1'b0;
        if (r.fc == 7'd4) begin
            n.cnt = r.cnt + 14'd1;
            // the LFO counter advances only in frames that started outside reset (measured: reset released at every offset)
            if (r.run) begin
                n.lc = r.lc + 13'd1;
                if (r.lc[5:0] == 6'd63) n.n210 = (r.n210 == 8'd209) ? 8'd0 : (r.n210 + 8'd1);
            end
            n.pre = pre_n;
        end
        if (tk1) begin
            if (e_c1 == 8'd255) begin n.c1 = e_n1; if (!sup) n.f1 = 1'b1; n.csmk = r.csm & ~REF; end      // CSM: manual p. 13
            else n.c1 = e_c1 + 8'd1;
        end
        if (tk2) begin
            if (e_c2 == 8'd255) begin n.c2 = e_n2; if (!sup) n.f2 = 1'b1; end
            else n.c2 = e_c2 + 8'd1;
        end
        // ---- copies taken once per frame
        if (r.fc == 7'd49) n.renk = r.ren;
        if (r.fc == 7'd1)  n.rbl  = r.rb;
        // ---- sample (fc = 0)
        if (r.fc == 7'd0) begin
            n.h68b = r.h68a;
            n.smp  = 1'b1;
        end
        if (r.fc == 7'd4) n.smp = 1'b0;      // the sample strobe lasts 4 cen: it rises at offset 0 and falls when the new sample comes out
        // the sample comes out at offset 4 of the frame, 68 cen before its strobe (measured at every clock: docs/09 section 2)
        if (r.fc == 7'd4) n.snd = out_clip;
        // ---- sub-steps of K2 and of the operator
        if (p4 == 2'd2) begin
            n.px    = fsh[16:1];
            n.rise  = k2_rise;
            n.erate = d_rate; n.eatk = d_atk; n.emode = d_mode;
            n.lvl   = lvl_c;
            n.oph   = oph_c;
        end
        if (p4 == 2'd3) begin
            n.pprod = (r.o2r[6:3] == 4'd0) ? {4'd0, r.px[15:1]} : pmul[18:0];
            n.eg_n  = eg_nx;
            n.elast = eg_bit;
            n.ox    = ox_c;
        end
        if (p4 == 2'd0) begin
            n.ph_n = acc_n[18:9];
            n.oout = oout_c;
        end
        // ---- advance of the chain
        if (st) begin
            // K0: channel registers of the entering slot
            n.s0 = s_in;
            n.ca = {rcc_rd, rcb_rd, rca_rd};
            // K1: operator registers
            n.s1 = r.s0; n.cb = r.ca; n.ob = rop_rd;
            // K2: key (in rhythm mode from the instrument bits), inputs taken at this edge
            n.s2 = r.s1; n.c2r = r.cb; n.o2r = r.ob;
            n.rk2 = r.renk & (ch_of(r.s1) >= 4'd6);
            n.key2 = r.cb[13] | r.csmk;          // CSM (manual p. 13): at the overflow of timer 1 every slot sees its key on for one pass
            if (r.renk && ch_of(r.s1) >= 4'd6) begin
                unique case (r.s1)
                    5'd12, 5'd15: n.key2 = r.rbl[4];
                    5'd13: n.key2 = r.rbl[0];
                    5'd16: n.key2 = r.rbl[3];
                    5'd14: n.key2 = r.rbl[2];
                    default: n.key2 = r.rbl[1];
                endcase
            end
            n.ren82 = r.ren & (ch_of(r.s1) >= 4'd6);
            n.dvb2 = r.dvb; n.wse2 = r.wse; n.cnt2 = r.cnt; n.lc2 = r.lc[12:10];
            // R3: final phase, attenuation without tremolo
            n.s3 = r.s2; n.ph3 = ph_f;
            n.att3 = {1'b0, r.eg_n, 2'b00} + {1'b0, r.lvl};
            n.amb3 = r.o2r[7];
            n.ws3  = (OPL2 && r.wse2) ? r.o2r[33:32] : 2'd0;
            n.fb3  = r.c2r[17:15]; n.con3 = r.c2r[14]; n.rk3 = r.rk2; n.ren83 = r.ren82;
            if (r.s2 == 5'd13) begin n.h13b = r.h13a; n.h13a = {r.ph_n[8], r.ph_n[7], r.ph_n[3], r.ph_n[2]}; end
            if (r.s2 == 5'd17) begin n.t17b = r.t17a; n.t17a = {r.ph_n[5], r.ph_n[3]}; end
            // R4: tremolo
            n.s4 = r.s3; n.ph4 = r.ph3; n.att4 = r.att3; n.amb4 = r.amb3; n.amv4 = am_tri[6:3];
            n.ws4 = r.ws3; n.fb4 = r.fb3; n.con4 = r.con3; n.rk4 = r.rk3; n.ren84 = r.ren83;
            // R5: total attenuation
            n.s5 = r.s4; n.ph5 = r.ph4;
            n.att5 = r.att4 + (r.amb4 ? (r.dam ? {5'd0, r.amv4, 4'd0} : {7'd0, r.amv4, 2'd0}) : 13'd0);
            n.ws5 = r.ws4; n.fb5 = r.fb4; n.con5 = r.con4; n.rk5 = r.rk4; n.ren85 = r.ren84;
            // R6, R7, R8
            n.s6 = r.s5; n.out6 = r.oout; n.con6 = r.con5; n.rk6 = r.rk5; n.ren86 = r.ren85;
            n.s7 = r.s6; n.out7 = r.out6; n.con7 = r.con6; n.rk7 = r.rk6; n.ren87 = r.ren86;
            n.out8 = r.out7;
            // mix of the slot in R7
            if (r.s7 <= 5'd11) begin
                if (r.s7 == 5'd11) begin n.hold05 = r.acca + mx_w; n.acca = 17'd0; end
                else n.acca = r.acca + mx_w;
            end else begin
                if (r.s7 == 5'd17) begin n.h68a = r.accb + mx_w; n.accb = 17'd0; end
                else n.accb = r.accb + mx_w;
            end
        end
        // ---- bus write
        if (ev_v) n.qc = 4'd1;
        if (ev_adr) n.areg = ev_d;
        n.pv = p_v; n.preg = p_reg; n.dreg = p_d; n.done = p_done | p_go;
        if (p_v && ((p_done | p_go) & p_cls) == p_cls) n.pv = 1'b0;
        if (ev_dat && !ev_perop) begin
            unique case (r.areg)
                8'h01: n.wse = ev_d[5];
                8'h08: begin n.csm = ev_d[7]; n.nts = ev_d[6]; end
                8'hBD: begin n.dam = ev_d[7]; n.dvb = ev_d[6]; n.ren = ev_d[5]; n.rb = ev_d[4:0]; end
                default: ;
            endcase
        end
    end

    // ---------------------------------------------------------------- registers, savestate
    logic [32 * NW - 1:0] rflat, rnew;
    always_comb begin
        rflat = '0; rflat[RW-1:0] = r;
        rnew  = rflat; rnew[32 * ss_addr[7:0] +: 32] = ss_wdata;
    end
    always_ff @(posedge clk) begin
        // reset clears everything except the frame counter and the sample strobe, which stay free-running as in the reference and
        // as the sequence of the other models of this core: defined power-up value, state inside the savestate
        if (rst) begin r <= ST_INIT; r.fc <= cen ? n.fc : r.fc; r.smp <= cen ? n.smp : r.smp; end
        else if (ss_w && ss_addr[9:8] == 2'b00 && ss_addr[7:0] < 8'(NW)) r <= st_t'(rnew[RW-1:0]);
        else if (cen) r <= n;
    end
    logic [31:0] ss_mux;
    always_comb begin
        ss_mux = 32'd0;
        if (ss_addr[9:8] == 2'b00) begin if (ss_addr[7:0] < 8'(NW)) ss_mux = rflat[32 * ss_addr[7:0] +: 32]; end
        else if (ss_rop) ss_mux = ss_addr[0] ? {30'd0, OPL2 ? rop_rd[33:32] : 2'b00} : rop_rd[31:0];     // YM3526: no waveform select
        else if (ss_rc)  ss_mux = {14'd0, rcc_rd, rcb_rd, rca_rd};
        else if (ss_rpg) ss_mux = {12'd0, rpg_rd};
        else if (ss_reg) ss_mux = {19'd0, reg_rd};
        else if (ss_rfb) ss_mux = {6'd0, rfb_rd};
        else if (ss_addr == 10'h1C0) ss_mux = {9'd0, tq_d, tq_r, tq_vis, tq_v, wp_d, wp_a0, wp_v, wr_q};
        else if (HAS_VOL && ss_addr == 10'h1C1) ss_mux = {10'd0, mpa};
        else if (HAS_VOL && ss_addr == 10'h1C2) ss_mux = {10'd0, mpb};
        else if (HAS_VOL && ss_addr == 10'h1C3) ss_mux = {24'd0, mvq};
    end
    always_ff @(posedge clk) ss_rdata <= HAS_SS ? ss_mux : 32'd0;

    // ---------------------------------------------------------------- outputs
    // the pending write of $04 acts on irq_n and on the status from the clock after the pulse: flags and masks as they will be
    // output registers at clock rate: the sample and the flags raised by the timers appear one clock after their cen (a flag that
    // is lowered appears at once). Delayed copies of the state: with the chip stopped they reach it in one clock, so they are not saved
    logic [15:0] snd_o; logic fq1, fq2, smp_o;
    always_ff @(posedge clk) begin
        if (rst) begin snd_o <= 16'd0; fq1 <= 1'b0; fq2 <= 1'b0; smp_o <= 1'b0; end
        else begin snd_o <= r.snd; fq1 <= r.f1; fq2 <= r.f2; smp_o <= r.smp; end
    end
    logic f1_e, f2_e, m1_e, m2_e;
    always_comb begin
        f1_e = r.f1 & fq1; f2_e = r.f2 & fq2; m1_e = r.m1; m2_e = r.m2;
        // masks: from the clock of the pulse; flags lowered by $04 bit 7: from the next clock
        if (tq_v && tq_r == 2'd0) begin
            if (tq_d[7]) begin if (tq_vis) begin f1_e = 1'b0; f2_e = 1'b0; end end
            else begin m1_e = tq_d[6]; m2_e = tq_d[5]; end
        end
    end
    logic irq; assign irq = (f1_e & ~m1_e) | (f2_e & ~m2_e);
    assign irq_n  = ~irq;
    assign dout   = {irq, f1_e & ~m1_e, f2_e & ~m2_e, 5'b00110};         // the status, also with the chip not selected (measured: docs/09 section 10)
    assign snd    = snd_o;
    assign sample = smp_o;
endmodule
`default_nettype wire
