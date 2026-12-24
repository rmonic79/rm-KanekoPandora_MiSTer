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

// rm_adpcmb - ADPCM-B section of the OPNB/OPNA models (YM2610, YM2610B, YM2608): one 4-bit voice with a 16-bit Delta-N
// from an external memory. Written from the behaviour measured at the pins of the YM2610 reference (docs/04-adpcm.md
// §3, probes b1-b22, bt, bt2):
//  - registers (part 0): $10 START (bit 7), REC (6), MEMDATA (5), REPEAT (4), RESET (0); $11 L (7) R (6); $12/$13 start
//    and $14/$15 end in units of 256 bytes (end included); $19/$1A Delta-N; $1B level; $1C bit 7 mask/clear of the end
//    flag (status 1, bit 7);
//  - one memory access per nibble: at every sample the phase accumulator (16 bits) adds Delta-N and the carry requests
//    the access (the first access is immediate, at the first tick after START, with the accumulator at 0); high nibble
//    first; when stopped, one dummy access per sample at the current address; roe_n low for one clock, two clocks after
//    the strobe (bt);
//  - decoder (b2-b4): increment (step * (2 n + 1)) >> 3 with the sign from bit 3; x on 16 bits with a modulo 2^16 sum
//    and saturation if the sign of the result differs from that of two addends of the same sign (31694 + 44308 -> 10466
//    but 10466 + 46080 -> 32767); step' = (step * {57,57,57,57,77,102,128,153}[n & 7]) >> 6 between 127 and 24576; x
//    and step start from 0 and 127;
//  - output = (x * level) >>> 9, on L and R according to the bits of $11; between one nibble and the next the output is
//    interpolated linearly (b4: at Delta-N 8000 the midpoint, at 2000/4000 ramps of 8/4 equal steps); the decoded value
//    reaches the output with 3 nibble periods + 3 samples of delay (b4) [the law of the ramp for a Delta-N that is not
//    a power of 2 and the first ramp of a note: from the gate];
//  - end (b2, b3): without REPEAT the voice stops, x and the output stay, the flag goes to 1; with REPEAT it restarts
//    from the beginning with x = 0 and step 127 (the output passes through 0). STOP (START <- 0): the voice stops at
//    once, the output stays, the dummy accesses resume. RESET (bit 0): everything stops, no dummy accesses, output
//    frozen; a later START restarts from x = 0. START with a note in progress: it restarts from the start address.
`default_nettype none
(* altera_attribute = "-name OPTIMIZATION_TECHNIQUE AREA; -name AUTO_ROM_RECOGNITION OFF; -name AUTO_SHIFT_REGISTER_RECOGNITION OFF" *)
module rm_adpcmb #(
    parameter bit OPNA = 0         // 1 = ADPCM-B of the 2608 (docs/05 §3, 6): registers in part 1 $00-$0D, address units of 32 bytes
                                   // (ROM, DRAM x8) or 4 bytes (DRAM x1), limit address with wrap to 0, EOS flag masked and cleared
                                   // by the top ($110); REC, MEMDATA = 0, SPOFF, DA/AD, CPU data [OPEN]: synthesis from external memory only
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        cen_i,
    input  logic [4:0]  tick,
    input  logic [3:0]  cit,
    input  logic        wr_i,
    input  logic [7:0]  wr_addr,
    input  logic [7:0]  wr_data,
    input  logic        wr_part,
    output logic [23:0] rom_addr,
    output logic        rom_roe_n,
    input  logic [7:0]  rom_data,
    output logic signed [15:0] out_l,
    output logic signed [15:0] out_r,
    output logic        flag,
    // 2608 (OPNA): mask and clear of the EOS flag from the flag control register ($110, in the top), PCM BUSY status
    input  logic        ext_mask,
    input  logic        ext_clr,
    output logic        pcm_busy,
    // save state (docs/06-save-state.md): 12 words of 32 bits, immediate write, registered read (1 clock); word 12 OPNA only
    input  logic [3:0]  ss_addr,
    input  logic [31:0] ss_wdata,
    input  logic        ss_we,
    output logic [31:0] ss_rdata
);
    function automatic logic ss_hit(input int n); ss_hit = ss_we && (ss_addr == 4'(n)); endfunction
    // ---------------------------------------------------------------- registers
    logic start_b, repeat_b, reset_b, pan_l, pan_r, flag_mask;
    logic [15:0] start_u, end_u, dn;
    logic ram_x8, rom_b; logic [15:0] lim_u;          // 2608: memory type ($101 D1, D0) and limit address ($10C/$10D)
    logic unit32; assign unit32 = ram_x8 | rom_b;      // 2608: units of 32 bytes (ROM, DRAM x8) or 4 bytes (DRAM x1), docs/05 §3.3
    function automatic logic [23:0] u_addr(input logic [15:0] u);   // first byte of unit u
        u_addr = OPNA ? (unit32 ? {3'b0, u, 5'b0} : {6'b0, u, 2'b0}) : {u, 8'h00};
    endfunction
    logic [7:0]  lvl = 8'hFF;
    logic start_w, stop_w, start_dly, start_dly_clr;   // write of $10 with START 1 / 0 (pulse); START written together with the release of the RESET bit
    always_ff @(posedge clk) begin
        start_w <= 1'b0; stop_w <= 1'b0;
        if (start_dly_clr) start_dly <= 1'b0;
        if (rst) begin
            // the chip reset takes the level ($1B) to maximum (b13: level 80, reset, $11 -> the output reappears at FF even
            // without rewriting $1B); L/R, Delta-N and the others are cleared (b6 (b): after a reset without registers a single access)
            start_b <= 1'b0; repeat_b <= 1'b0; reset_b <= 1'b0; pan_l <= 1'b0; pan_r <= 1'b0; flag_mask <= 1'b0; start_dly <= 1'b0;
            start_u <= '0; end_u <= '0; dn <= '0; lvl <= 8'hFF; ram_x8 <= 1'b0; rom_b <= 1'b0; lim_u <= '0;
        end else if (OPNA && wr_i && wr_part && wr_addr[7:5] == 3'd0) begin
            // 2608 (docs/05 §3): $100 control 1 (START D7, REPEAT D4, RESET D0 as the 2610; REC D6, MEMDATA D5, SPOFF D3 [OPEN]),
            // $101 control 2 (L D7, R D6: docs/05 erratum 2; RAM TYPE D1, ROM D0), $102-$105 start and end, $109/$10A Delta-N,
            // $10B level, $10C/$10D limit; $106-$108, $10E, $10F (prescale, CPU data, DAC, PCM) [OPEN]
            case (wr_addr[4:0])
                5'h00: begin start_b <= wr_data[7]; repeat_b <= wr_data[4]; reset_b <= wr_data[0]; stop_w <= ~wr_data[7];
                             if (wr_data[7] && reset_b && !wr_data[0]) start_dly <= 1'b1; else start_w <= wr_data[7]; end
                5'h01: begin pan_l <= wr_data[7]; pan_r <= wr_data[6]; ram_x8 <= wr_data[1]; rom_b <= wr_data[0]; end
                5'h02: start_u[7:0]  <= wr_data;
                5'h03: start_u[15:8] <= wr_data;
                5'h04: end_u[7:0]    <= wr_data;
                5'h05: end_u[15:8]   <= wr_data;
                5'h09: dn[7:0]       <= wr_data;
                5'h0A: dn[15:8]      <= wr_data;
                5'h0B: lvl           <= wr_data;
                5'h0C: lim_u[7:0]    <= wr_data;
                5'h0D: lim_u[15:8]   <= wr_data;
                default: ;
            endcase
        end else if (!OPNA && wr_i && !wr_part) begin
            case (wr_addr)
                // bit 0 = RESET (b21): it is a STOP (deferred to the tick, same special case) that in addition switches the dummy
                // reads off while it is 1; it does not clear the address. A START written in the same write that releases it is
                // executed two ticks later (first access at START + 3); a START written after the release is normal.
                8'h10: begin start_b <= wr_data[7]; repeat_b <= wr_data[4]; reset_b <= wr_data[0]; stop_w <= ~wr_data[7];
                             if (wr_data[7] && reset_b && !wr_data[0]) start_dly <= 1'b1; else start_w <= wr_data[7]; end
                8'h11: begin pan_l <= wr_data[7]; pan_r <= wr_data[6]; end
                8'h12: start_u[7:0]  <= wr_data;
                8'h13: start_u[15:8] <= wr_data;
                8'h14: end_u[7:0]    <= wr_data;
                8'h15: end_u[15:8]   <= wr_data;
                8'h19: dn[7:0]       <= wr_data;
                8'h1A: dn[15:8]      <= wr_data;
                8'h1B: lvl           <= wr_data;
                8'h1C: flag_mask     <= wr_data[7];
                default: ;
            endcase
        end
        if (ss_hit(0)) begin start_u <= ss_wdata[15:0]; end_u <= ss_wdata[31:16]; end
        if (ss_hit(1)) begin dn <= ss_wdata[15:0]; lvl <= ss_wdata[23:16]; start_b <= ss_wdata[24]; repeat_b <= ss_wdata[25]; reset_b <= ss_wdata[26];
                             pan_l <= ss_wdata[27]; pan_r <= ss_wdata[28]; flag_mask <= ss_wdata[29]; start_dly <= ss_wdata[30]; end
        if (ss_hit(12)) begin lim_u <= ss_wdata[15:0]; ram_x8 <= ss_wdata[16]; rom_b <= ss_wdata[17]; end
    end

    // ---------------------------------------------------------------- sample tick and accesses
    // Sample tick of the section: the last cen before the strobe (tick 23, cen 5), like the ADPCM-A: there the access is
    // decided (carry of the accumulator), the period is counted and the STOP is applied (bt2, b5: a STOP written after
    // the tick acts at the following tick, and that sample still counts). The access is seen on the pins at the
    // following strobe.
    // Chronology of a sample (b17, chip reset at N clocks from cen 0, 40 cases): all the bookkeeping of the tick (decision
    // of the access, accumulator, first, period count, STOP, step of the ramp) is in the clock of the cen of tick 0
    // (t_pul): a reset visible in that clock cancels it; the access (roe_n) is in the clock after; the load of the ramp
    // is in the clock after the cen of tick 0 cit 2 (t_ld), under reset too (it reads the queue already cleared by the
    // reset); the deferred bookkeeping (queue, per_last, next slope) at the cen of tick 1 (t_out).
    logic t_pul, t_out, t_p3, t_ld;
    assign t_pul = cen_i && (tick == 5'd0) && (cit == 4'd0);
    assign t_out = cen_i && (tick == 5'd1) && (cit == 4'd0);
    assign t_p3  = cen_i && (tick == 5'd0) && (cit == 4'd2);
    always_ff @(posedge clk) t_ld <= t_p3;
    logic playing, hi, first, stop_pend, end_pend, ended, end_clr, rep_hold;   // rep_hold: after the REPEAT the ramp waits for the next load (b2 (4))  // end_pend: last nibble read; ended: note finished, fetches without decoding (b19, b2)
    logic [23:0] addr; logic adv;                 // adv: the low nibble has been read, the address advances at the next access
    logic [15:0] acc;
    logic acc_on;
    logic fetch, last_nib;
    assign fetch = t_pul && playing && (first || (acc + dn) < acc);   // carry of the accumulator
    // roe_n low for ONE clock, two clocks after the bus cen of the strobe (bt): at every sample when stopped, at every access in a note
    // rb_q: RESET bit seen at the previous tick; dead: first tick after the release of a reset (bit or chip), no dummy reads
    logic rb_q = 1'b0, dead = 1'b0, start_go;
    always_ff @(posedge clk) begin
        if (rst) dead <= 1'b1;
        else if (t_pul) begin rb_q <= reset_b; dead <= 1'b0; end
        if (ss_hit(11)) begin rb_q <= ss_wdata[8]; dead <= ss_wdata[9]; end
    end
    assign start_dly_clr = t_pul && start_dly && !rb_q && !reset_b;
    assign start_go = start_w || start_dly_clr;
    always_ff @(posedge clk) begin
        if (rst) acc_on <= 1'b0;
        else acc_on <= fetch || (t_pul && !playing && !reset_b && !rb_q && !dead && !start_dly_clr);   // at the tick where the deferred START goes no dummy read
    end
    assign rom_roe_n = ~acc_on;
    assign rom_addr  = addr;
    // the memory data is read in the clock of the access; the nibble is decoded at once
    // The access reads the byte in the clock of acc_on and in the same clock decodes, loads the ramp (from the previous
    // target to the value in q2, with the precomputed slope), advances nibble/address and detects the end. The DEFERRED
    // BOOKKEEPING (shift of the queue, consumption of per_last, precomputation of the slope for the next ramp) happens at
    // the cen of tick 1 of the same sample (t_out) and is skipped if a STOP arrived in the meantime (b12/b14: STOP between
    // the access and tick 1 -> the ramp is loaded but per_last stays and the next slope is computed from the 0 of the
    // START) or the note has ended.
    logic acc_end; assign acc_end = acc_on && playing && !stop_pend && !end_pend && !ended;   // with a STOP pending or the note ended the access reads but does not process (b12 W=60, b19, b2)
    logic [3:0] nib; assign nib = hi ? rom_data[7:4] : rom_data[3:0];
    logic acc_pend;
    always_ff @(posedge clk) begin
        if (rst) acc_pend <= 1'b0;
        else if (acc_end) acc_pend <= 1'b1;
        else if (t_out) acc_pend <= 1'b0;
        if (ss_hit(11)) acc_pend <= ss_wdata[10];
    end
    logic book; assign book = t_out && acc_pend && playing && !stop_pend;

    // ---------------------------------------------------------------- decoder
    logic signed [15:0] x = '0; logic [14:0] step = 15'd127;
    function automatic logic [7:0] fmul(input logic [2:0] m);
        case (m) 3'd4: fmul = 8'd77; 3'd5: fmul = 8'd102; 3'd6: fmul = 8'd128; 3'd7: fmul = 8'd153; default: fmul = 8'd57; endcase
    endfunction
    (* multstyle = "logic" *) logic [18:0] d_mul; logic [16:0] d_mag; logic [15:0] d_sum; logic d_ovf; logic signed [15:0] d_x;   // step * (2n+1): 4 bits, in logic
    logic [16:0] s_new; logic [14:0] d_step;
    // step * table constant: the five products (>> 6) are computed by constant and REGISTERED at every clock (the step
    // changes only in the clock of the access or of the START and is used at least one clock later); in the clock of the
    // access remain the choice by the nibble and the saturation. In one clock the variable multiplier measured 10.2 ns
    // (rmtest_2610 513d8fad: setup +0.036 ns at -40C; rmtest_2610noss -0.153)
    (* multstyle = "logic" *) logic [22:0] sm57, sm77, sm102, sm153;
    logic [16:0] sp57, sp77, sp102, sp128, sp153;
    assign sm57 = 23'(step) * 23'd57; assign sm77 = 23'(step) * 23'd77; assign sm102 = 23'(step) * 23'd102; assign sm153 = 23'(step) * 23'd153;
    always_ff @(posedge clk) begin
        sp57 <= sm57[22:6]; sp77 <= sm77[22:6]; sp102 <= sm102[22:6]; sp128 <= 17'({step, 7'b0} >> 6); sp153 <= sm153[22:6];
    end
    always_comb begin
        d_mul  = step * {1'b0, nib[2:0], 1'b1};                  // step * (2 n + 1), up to 24576 * 15
        d_mag  = d_mul[18:3];                                    // >> 3, up to 46080 (17 bits)
        d_sum  = nib[3] ? (x - 16'(d_mag)) : (x + 16'(d_mag));  // modulo 2^16
        d_ovf  = (nib[3] == x[15]) && (d_sum[15] != x[15]);
        d_x    = d_ovf ? (nib[3] ? 16'sh8000 : 16'sh7FFF) : $signed(d_sum);
        unique case (nib[2:0])
            3'd4: s_new = sp77; 3'd5: s_new = sp102; 3'd6: s_new = sp128; 3'd7: s_new = sp153; default: s_new = sp57;
        endcase
        d_step = (s_new < 17'd127) ? 15'd127 : (s_new > 17'd24576) ? 15'd24576 : 15'(s_new);
    end
    // last byte of the end unit; 2608: at the byte after the last of the limit unit the address goes back to 0 (docs/05 §3.3,
    // [ASSUMED] on the exact boundary)
    logic end_byte, lim_hit; logic [23:0] addr_n;
    assign end_byte = OPNA ? (unit32 ? ((addr[23:5] == {3'b0, end_u}) && (addr[4:0] == 5'h1F)) : ((addr[23:2] == {6'b0, end_u}) && (addr[1:0] == 2'b11)))
                           : ((addr[23:8] == end_u) && (addr[7:0] == 8'hFF));
    assign addr_n  = addr + 24'd1;
    assign lim_hit = OPNA && (unit32 ? (addr_n[23:5] == {3'b0, lim_u}) : (addr_n[23:2] == {6'b0, lim_u}));
    // ---------------------------------------------------------------- queue of the decoded nibbles and ramp (b4)
    // The value x(k) of nibble k is the target of a ramp that starts at access k + 2 and lasts until access k + 3: at the
    // load the output is x(k - 1), then at every sample it moves by step = floor(|x(k) - x(k - 1)| / n) with the sign,
    // stopping at the target, where n = number of samples of period k (between access k and k + 1, known at access k + 1).
    // Measured: Delta-N 2000/4000/8000 (ramps of 8/4/2 equal steps), 3000 (periods 6 5 5 with slopes /5 /5 /6), 5555,
    // FFFF; the output is delayed by another 2 samples (b4: the target comes out 3 periods + 3 samples after the access).
    // The period counter (per_cnt) is 4 bits saturating at 15: it is 1 after an access with carry, grows by 1 at every
    // sample in a note without access, does not change at the first access of a note, is NOT cleared by START, STOP nor
    // by the chip reset; n of a nibble = the counter at the moment of the following access. So the first ramp of a note
    // uses n = (samples since the last access of the previous note, frozen at the STOP) + (period - 1): b5, 24 cases,
    // also with the chip reset between the notes; from power-up n = period - 1.
    // The chip reset does NOT clear x, step, queue, ramp and counter (b6: after the reset the output stays and the next
    // START starts from the old value); it clears the registers and the command. START pushes a 0 into the queue (x and
    // step restart from 0 and 127): the output goes down to the old value -> 0 -> x(1) (b6 (a): 16319 ... 8160 0 59 118).
    // Queue: q1 = x(k), q2 = x(k-1) at access k; the ramp at access k starts from the previous target (= x(k-3)) and goes
    // to q2 (= x(k-2)). New note after a reset in the middle of a note (b9, 3 positions of the reset in the period, with
    // and without a second reset): the first access of the note does NOT load the ramp (the frozen ramp resumes from the
    // second access on, and takes no steps in the period of the first access), the second loads it from the old target
    // towards the 0 of the START with n = 0 (per_last cleared by the reset) = slope 0: it holds the value for the whole
    // period, then at the next access it goes to 0 (output: 2756 2788 2819 2851 | 2949 2949 2949 2949 | 0 19 38 58 | 118 ...).
    logic signed [15:0] q1_x = '0, q2_x = '0;                   // x(k), x(k-1) at access k (no reset)
    logic first_acc = 1'b0, run = 1'b0;                          // current access = first of the note; ramp running
    logic [3:0]  per_cnt = 4'd0, per_last = 4'd1;                // no reset (b5)
    logic [3:0]  cnt_n;
    logic signed [15:0] r_prev = '0, r_tgt = '0, r_val;          // ramp: start, target, current value
    logic r_load;
    assign cnt_n = (per_cnt == 4'd15) ? 4'd15 : per_cnt + 4'd1;
    // per_last (n of the last completed period) is taken at the sample tick of the access, read from the queue at the
    // access and CONSUMED (cleared) at tick 1 of the same sample; at the first access of a note it is not taken. The 0
    // pushed by START takes per_last at the first access: normally 0 (the ramp towards 0 holds the start value for the
    // whole period), it is the old period only if the STOP arrived between the access and tick 1 of that sample (b12,
    // 24 + 18 cases: position of the STOP in the period and in the sample, Delta-N 2000 and 8000). At the tick with the
    // STOP pending the sample does not count and the decided access does no bookkeeping (b12: n of the first ramp =
    // period + samples since the last access). The chip reset does NOT clear per_last (b7: after a STOP in the special
    // case, reset and START, n = old period).
    always_ff @(posedge clk) begin                               // per_last and per_cnt survive the chip reset (b7, b5)
        if (!rst) begin
            if (t_pul && playing && !stop_pend && !ended) begin                // with the note ended the counter is frozen (b2: n = 2 after end, reset, START)
                if (fetch) begin if (!first) begin per_last <= per_cnt; per_cnt <= 4'd1; end end
                else per_cnt <= cnt_n;
            end
            if (book && !first_acc) per_last <= 4'd0;             // consumed by the bookkeeping of a non-first access (b14 var. 5)
        end
        if (ss_hit(11)) begin per_cnt <= ss_wdata[3:0]; per_last <= ss_wdata[7:4]; end
    end
    always_ff @(posedge clk) begin
        end_clr <= 1'b0;
        if (rst) begin
            playing <= 1'b0; hi <= 1'b1; addr <= '0; acc <= '0; first <= 1'b0; flag <= 1'b0; last_nib <= 1'b0; stop_pend <= 1'b0; end_pend <= 1'b0; ended <= 1'b0; adv <= 1'b0; rep_hold <= 1'b0;
            x <= '0; step <= 15'd127; q1_x <= '0; q2_x <= '0;          // the reset clears decoder and queue, not the ramp (b17, b9)
        end else begin
            if (t_pul) first_acc <= fetch && first;
            // START with a note in progress (b22, 2 ROMs x 2 positions): only the address restarts (high nibble, start
            // byte); the accumulator and the decoder (x, step) go on, the queue does not receive the 0, the ramp does not
            // stop. START when stopped (STOP, end, reset): new note (first access without load, x = 0 in the queue).
            // [TO MEASURE] START on an ended note (ended) with neither STOP nor reset: treated here as a START when stopped.
            if (start_go && playing && !ended) begin
                hi <= 1'b1; addr <= u_addr(start_u); adv <= 1'b0; end_pend <= 1'b0; stop_pend <= 1'b0;
            end else if (start_go) begin
                playing <= 1'b1; first <= 1'b1; hi <= 1'b1; addr <= u_addr(start_u); acc <= '0; last_nib <= 1'b0; stop_pend <= 1'b0; end_pend <= 1'b0; ended <= 1'b0; adv <= 1'b0; rep_hold <= 1'b0;
                x <= '0; step <= 15'd127;
                q1_x <= '0; run <= 1'b0;                                   // the ramp in progress goes on from the first access (b4, b9)
            end
            if (stop_w) stop_pend <= 1'b1;
            if (!OPNA && wr_i && !wr_part && wr_addr == 8'h1C && wr_data[7]) flag <= 1'b0;
            if (OPNA && ext_clr) flag <= 1'b0;                                   // 2608: IRQ RESET or EOS mask written to 1 ($110)
            if (fetch && adv) begin addr <= lim_hit ? 24'd0 : addr_n; adv <= 1'b0; end      // the address advances at the access that reads the next byte (b12)
            if (t_pul && playing) begin
                if (first) begin acc <= '0; first <= 1'b0; end
                else acc <= acc + dn;
                if (stop_pend) begin playing <= 1'b0; stop_pend <= 1'b0; ended <= 1'b0; end
                // end of the note at the first tick where the nibble after the last would be needed (b19 at Delta-N FFFF: the
                // tick after; b2 at Delta-N 8000: two ticks after): the flag rises and the note stays "ended": the accumulator
                // goes on and at every carry there is an access to the last byte without decoding (b2: accesses every 2
                // samples after the end at Delta-N 8000, not one per sample as when stopped); the ramp stops after the step of
                // this tick and the period counter stays frozen (b2)
                // at the tick of the end (with REPEAT too): queue cleared and ramp loaded from the target towards 0 with the
                // precomputed slope (b3 (3): after end + START the frozen ramp resumes going down towards 0; b2: the START after
                // the end reaches 0 at the second access)
                if (end_pend && fetch) begin
                    q1_x <= '0; q2_x <= '0; end_clr <= 1'b1;
                    if (!repeat_b) begin ended <= 1'b1; end_pend <= 1'b0; if (!(OPNA ? ext_mask : flag_mask)) flag <= 1'b1; end
                end
            end
            // REPEAT (b2 (4): accesses ... FF FF FF 0 0 ...): after the last nibble there is one more access to the last byte
            // (the fetch decided at the following tick, without decoding); in that clock the decoder restarts (x = 0, step
            // 127, high nibble, start address) and the next fetch, at the normal carry, reads from the beginning: no "first
            // access" (the accumulator is not cleared), the queue and the ramp go on
            if (acc_on && playing && end_pend && repeat_b) begin
                addr <= u_addr(start_u); x <= '0; step <= 15'd127; hi <= 1'b1; end_pend <= 1'b0; adv <= 1'b0; rep_hold <= 1'b1;
            end
            if (r_load) rep_hold <= 1'b0;
            if (book) begin q1_x <= x; q2_x <= q1_x; end                   // queue: x(k) enters q1, q2 receives x(k-1) (at tick 1)
            if (acc_end) begin
                // decode at once; the ramp (from the previous target to q2) is loaded at t_ld, not at the first access of a
                // note (b9)
                x <= d_x; step <= d_step; run <= 1'b1;
                if (hi) hi <= 1'b0;
                else begin
                    hi <= 1'b1;
                    if (end_byte) begin
                        end_pend <= 1'b1;
                    end else adv <= 1'b1;
                end
            end
        end
        // save state: immediate write, with priority (the chip is stopped)
        if (ss_hit(1))  flag <= ss_wdata[31];
        if (ss_hit(2))  begin addr <= ss_wdata[23:0]; hi <= ss_wdata[24]; playing <= ss_wdata[25]; first <= ss_wdata[26]; stop_pend <= ss_wdata[27];
                              end_pend <= ss_wdata[28]; ended <= ss_wdata[29]; rep_hold <= ss_wdata[30]; adv <= ss_wdata[31]; end
        if (ss_hit(3))  begin acc <= ss_wdata[15:0]; step <= ss_wdata[30:16]; run <= ss_wdata[31]; end
        if (ss_hit(4))  begin x <= $signed(ss_wdata[15:0]); q1_x <= $signed(ss_wdata[31:16]); end
        if (ss_hit(5))  q2_x <= $signed(ss_wdata[15:0]);
        if (ss_hit(11)) first_acc <= ss_wdata[11];
    end

    // Slope PRECOMPUTED one access earlier (b15, 18 cases: reset on a short note, registers, START): at the bookkeeping of
    // access k one computes floor(|x(k-1) - x(k-2)| / per_last) with the sign (q1 before the shift minus the target just
    // loaded: so the 0 of the START enters the computation at the first access of the new note, b12 special case), i.e.
    // the slope of the ramp that will start at access k + 1; with per_last = 0 the computation is skipped and the
    // previous slope stays (b9: no step because the direction does not match; b15: after reset + START the second ramp,
    // towards 0, uses the slope computed at the last access of the previous note, and takes the step only if the
    // direction is downwards). At the load the ramp takes the precomputed slope. Divider by subtraction, ready within 18 clocks.
    logic [16:0] dv_num; logic [15:0] dv_den, dv_q; logic [17:0] dv_rem; logic [4:0] dv_i; logic dv_busy, dv_sign;
    logic [16:0] p_dif_abs; logic p_dif_neg;                      // |x(k-1) - x(k-2)|: q1 before the shift minus the target just loaded
    assign p_dif_neg = q1_x < r_tgt;
    assign p_dif_abs = p_dif_neg ? 17'(r_tgt) - 17'(q1_x) : 17'(q1_x) - 17'(r_tgt);
    logic [15:0] slope_pre = '0, slope = '0; logic slope_pre_neg = 1'b0, slope_neg = 1'b0;
    logic [17:0] dv_t; assign dv_t = {dv_rem[16:0], dv_num[16]};   // remainder shifted with the next bit of the numerator
    always_ff @(posedge clk) begin
        if (rst) begin dv_busy <= 1'b0; dv_i <= '0; end                   // slopes and signs survive the reset (b9, b15)
        else if (book && per_last != 4'd0) begin dv_num <= p_dif_abs; dv_den <= 16'(per_last); dv_rem <= '0; dv_q <= '0; dv_i <= 5'd17; dv_busy <= 1'b1; dv_sign <= p_dif_neg; end
        else if (dv_busy) begin
            // division by subtraction, one bit per clock
            dv_num <= {dv_num[15:0], 1'b0};
            if (dv_t >= 18'(dv_den)) begin dv_rem <= dv_t - 18'(dv_den); dv_q <= {dv_q[14:0], 1'b1}; end
            else begin dv_rem <= dv_t; dv_q <= {dv_q[14:0], 1'b0}; end
            dv_i <= dv_i - 5'd1;
            if (dv_i == 5'd1) begin dv_busy <= 1'b0; slope_pre <= (dv_t >= 18'(dv_den)) ? {dv_q[14:0], 1'b1} : {dv_q[14:0], 1'b0}; slope_pre_neg <= dv_sign; end
        end
        if (ss_hit(7))  slope_pre <= ss_wdata[15:0];
        if (ss_hit(11)) slope_pre_neg <= ss_wdata[13];
    end
    // value of the ramp: at the load r_prev; then at every sample in a note + slope (without saturating at the target) with
    // one compare "value < target": going up the step is taken while the value is below the target, going down while it is
    // NOT below (so from the exact target too). In a note the next load arrives after n steps, so the overshoot is seen
    // only with frozen ramps (STOP, reset) resumed by a START, or when the note no longer fetches: b12 2947 2979 2979 (up,
    // jump not divisible: 9 steps); b10 ... 366 401 401 (up, jump divisible: 8 steps); b14 32767 -> 23039 -> 13311 -> 3583
    // (down, jump divisible: 3 steps). The step is at the cen of tick 0 (t_pul, one cen after the sample tick): a chip
    // reset between the two cen freezes the ramp BEFORE the step (b4: reset at the strobe), a reset after the cen of tick 0
    // freezes it after (b8: reset at strobe + c, c = 0..140).
    logic signed [16:0] r_next;
    initial r_val = '0;
    assign r_next = slope_neg ? (17'(r_val) - 17'($signed({1'b0, slope}))) : (17'(r_val) + 17'($signed({1'b0, slope})));
    logic ld_pend = 1'b0;
    always_ff @(posedge clk) begin
        r_load <= 1'b0;
        if (end_clr) begin r_prev <= r_tgt; r_tgt <= '0; r_load <= 1'b1; end   // end of the note: load from the target towards 0 (b2, b3 (3))
        if (acc_end && !first_acc) ld_pend <= 1'b1;
        else if (t_ld && ld_pend) begin ld_pend <= 1'b0; r_prev <= r_tgt; r_tgt <= q2_x; r_load <= 1'b1; end
        if (ss_hit(5))  r_prev <= $signed(ss_wdata[31:16]);
        if (ss_hit(6))  r_tgt <= $signed(ss_wdata[15:0]);
        if (ss_hit(11)) ld_pend <= ss_wdata[12];
    end
    always_ff @(posedge clk) begin
        if (r_load) begin r_val <= r_prev; slope <= slope_pre; slope_neg <= slope_pre_neg; end
        else if (t_pul && !rst && playing && !stop_pend && !ended && !rep_hold && run && ((r_val < r_tgt) != slope_neg)) r_val <= 16'(r_next);   // no step with a STOP pending, reset, or the note ended (b2: the ramp stops at the tick of the end)
        if (ss_hit(6))  r_val <= $signed(ss_wdata[31:16]);
        if (ss_hit(7))  slope <= ss_wdata[31:16];
        if (ss_hit(11)) slope_neg <= ss_wdata[14];
    end

    // ---------------------------------------------------------------- level and output
    // The interpolated value goes through two registers latched at the strobe (tick 4) and the output register at tick 1
    // (the output changes 6 cen after the strobe, bt); the level and the L/R bits apply to the OUTPUT: output = (value *
    // level) >>> 9 (b4 across a reset: the cleared level switches the output off one sample earlier than it would
    // upstream of the chain)
    // Output chain (b7, latencies measured from the strobe of the write, the same for every cen of the write): at the cen of
    // tick 0 y = (ramp value * level) >>> 9 (the level comes out after 3 strobes + 6 cen); at tick 4 d1 <= y and d2 <= d1
    // switched off by the L/R bits read at the cen of tick 0 (L/R come out after 2 strobes + 6 cen; the chip reset clears
    // them and switches the output off through the same chain, b4/b8); at tick 1 the output register. The ramp (r_val) is
    // frozen when stopped and in reset; the level and the pan act when stopped too.
    logic signed [23:0] vl; assign vl = r_val * $signed({1'b0, lvl});
    logic signed [15:0] y, d1, d2_l, d2_r, cur_l, cur_r;
    logic pan_l_s, pan_r_s;
    logic cap_i, out_i;
    assign cap_i = cen_i && (cit == 4'd0) && (tick == 5'd4);
    assign out_i = cen_i && (cit == 4'd0) && (tick == 5'd1);
    always_ff @(posedge clk) begin
        if (t_pul) begin y <= 16'(vl >>> 9); pan_l_s <= pan_l; pan_r_s <= pan_r; end
        if (cap_i) begin d1 <= y; d2_l <= pan_l_s ? d1 : '0; d2_r <= pan_r_s ? d1 : '0; end
        if (out_i) begin cur_l <= d2_l; cur_r <= d2_r; end
        if (ss_hit(8))  begin y <= $signed(ss_wdata[15:0]); d1 <= $signed(ss_wdata[31:16]); end
        if (ss_hit(9))  begin d2_l <= $signed(ss_wdata[15:0]); d2_r <= $signed(ss_wdata[31:16]); end
        if (ss_hit(10)) begin cur_l <= $signed(ss_wdata[15:0]); cur_r <= $signed(ss_wdata[31:16]); end
        if (ss_hit(11)) begin pan_l_s <= ss_wdata[15]; pan_r_s <= ss_wdata[16]; end
    end
    assign out_l = cur_l; assign out_r = cur_r;
    assign pcm_busy = playing & ~ended;                                          // 2608: PCM BUSY of status 1 [ASSUMED: synthesis in progress, 0 after EOS]

    // ---------------------------------------------------------------- save state: words (docs/06-save-state.md) and registered read
    // The pulses (start_w, stop_w, start_dly_clr, t_ld, acc_on, end_clr, r_load) and the divider (dv_*: ready within 18
    // clocks from tick 1, with the chip stopped it finishes by itself) are not saved: slope_pre and its sign remain.
    logic [31:0] ss_w [16];
    always_comb begin
        for (int n = 0; n < 16; n++) ss_w[n] = '0;
        ss_w[0]  = {end_u, start_u};
        ss_w[1]  = {flag, start_dly, flag_mask, pan_r, pan_l, reset_b, repeat_b, start_b, lvl, dn};
        ss_w[2]  = {adv, rep_hold, ended, end_pend, stop_pend, first, playing, hi, addr};
        ss_w[3]  = {run, step, acc};
        ss_w[4]  = {q1_x, x};
        ss_w[5]  = {r_prev, q2_x};
        ss_w[6]  = {r_val, r_tgt};
        ss_w[7]  = {slope, slope_pre};
        ss_w[8]  = {d1, y};
        ss_w[9]  = {d2_r, d2_l};
        ss_w[10] = {cur_r, cur_l};
        ss_w[11] = {15'b0, pan_r_s, pan_l_s, slope_neg, slope_pre_neg, ld_pend, first_acc, acc_pend, dead, rb_q, per_last, per_cnt};
        ss_w[12] = OPNA ? {14'b0, rom_b, ram_x8, lim_u} : 32'd0;
    end
    always_ff @(posedge clk) ss_rdata <= ss_w[ss_addr];
endmodule
`default_nettype wire
