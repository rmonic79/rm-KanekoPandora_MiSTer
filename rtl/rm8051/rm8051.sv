// This file is part of rm8051, an 80C51 microcontroller in SystemVerilog.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rm8051 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

// rm8051 - 80C51 microcontroller (MCS-51), clean room, cycle accurate: 1 cen = 1 oscillator period,
// 12 cen per machine cycle. Single clock domain. Behaviour and sources: docs/01, docs/02.
//
// Savestate: ss_dout IS the state; ss_load = 1 for one clock loads ss_din (wins over cen, rst wins over
// all), then at least 2 clocks with cen = 0. The internal RAM goes through the ss_ram_* port, with cen = 0.
// Pins: pN_o is what the chip drives (latch and alternate output); a 0 on pN_o reads back as 0.
// INT0, INT1, T0, T1, RXD are P3.2, P3.3, P3.4, P3.5, P3.0, as on the chip.
module rm8051
	import rm8051_pkg::*;
(
	input  logic           clk,
	input  logic           cen,
	input  logic           rst,
	input  logic [7:0]     p0_i, p1_i, p2_i, p3_i,
	output logic [7:0]     p0_o, p1_o, p2_o, p3_o,
	// external data memory (MOVX)
	output logic [15:0]    x_addr,
	output logic [7:0]     x_dout,
	input  logic [7:0]     x_din,
	output logic           x_rd, x_wr,
	// internal ROM load
	input  logic [11:0]    prog_addr,
	input  logic [7:0]     prog_din,
	input  logic           prog_we,
	// savestate
	input  logic           ss_load,
	input  logic [SSW-1:0] ss_din,
	output logic [SSW-1:0] ss_dout,
	input  logic           ss_ram_en,
	input  logic           ss_ram_we,
	input  logic [6:0]     ss_ram_addr,
	input  logic [7:0]     ss_ram_din,
	output logic [7:0]     ss_ram_dout
);

	st_t  s;
	dec_t d;                       // decode(s.ir), one clock later: not state

	assign ss_dout = s;

	// Power Down stops everything; only rst leaves it
	wire ce = cen & ~s.pd;

	// ---------------------------------------------------------------- internal ROM, 4 KB
	(* ramstyle = "M10K, no_rw_check" *) logic [7:0] rom [0:4095];
	logic [7:0] rom_q;
	logic       rom_out;           // address beyond the internal ROM
	always_ff @(posedge clk) begin
		if (prog_we) rom[prog_addr] <= prog_din;
		rom_q   <= rom[s.pa[11:0]];
		rom_out <= |s.pa[15:12];
		d       <= decode(rst ? 8'h00 : s.ir);
	end
	wire [7:0] rom_d = rom_out ? 8'hff : rom_q;

	// fetched byte: the hardware LCALL of an interrupt supplies 00, vector
	wire [7:0] fb = ~s.irqs ? rom_d : s.mc[0] ? {2'b00, s.iq_n, 3'b011} : 8'h00;

	// ---------------------------------------------------------------- timing
	wire c1   = s.mc == 2'd0;
	wire c2   = s.mc == 2'd1;
	wire last = s.mc == d.cyc;
	wire wb   = last & (s.ph == 4'd11);

	// ---------------------------------------------------------------- pins
	wire m0   = s.scon[7:6] == 2'b00;
	wire m1   = s.scon[7:6] == 2'b01;
	wire m2   = s.scon[7:6] == 2'b10;
	wire send = m0 & (s.tx_n >= 4'd2);
	wire recv = m0 & (s.rx_n != 4'd0);
	wire shck = ~((send | recv) & (s.ph >= 4'd4) & (s.ph <= 4'd9));
	wire txd  = m0 ? shck : (s.tx_n == 4'd2) ? 1'b0 : (s.tx_n >= 4'd3) ? s.txsh[0] : 1'b1;
	wire rxdo = send ? s.txsh[0] : 1'b1;

	assign x_rd   = c2 & d.movx & ~s.ir[4] & (s.ph <= 4'd5);
	assign x_wr   = c2 & d.movx &  s.ir[4] & (s.ph <= 4'd5);
	assign x_addr = s.pa;
	assign x_dout = s.a;

	assign p0_o = s.p0;
	assign p1_o = s.p1;
	assign p2_o = s.p2;
	assign p3_o = s.p3 & {~x_rd, ~x_wr, 4'hf, txd, rxdo};

	wire [7:0] pin3 = p3_i & p3_o;

	// ---------------------------------------------------------------- internal RAM, 128 bytes
	(* ramstyle = "MLAB, no_rw_check" *) logic [7:0] ram [0:127];
	wire pclw = c2 & d.call & (s.ph == 4'd3);
	wire pchw = c2 & d.call & (s.ph == 4'd5);
	wire wm   = wb & d.wm & (s.ir != 8'h10 | s.cnd);      // JBC writes only if the bit was 1
	wire [6:0] ram_ra = ss_ram_en ? ss_ram_addr : (s.ph == 4'd1) ? {2'b00, s.rs, 2'b00, s.ir[0]} : s.ar[6:0];
	wire       ram_we = ss_ram_en ? ss_ram_we : ce & ~ss_load & ~s.ar[7] & (wm | pclw | pchw);
	wire [6:0] ram_wa = ss_ram_en ? ss_ram_addr : s.ar[6:0];
	wire [7:0] ram_wd = ss_ram_en ? ss_ram_din : pclw ? s.pc[7:0] : pchw ? s.pc[15:8] : s.r;
	wire [7:0] ram_rd = ram[ram_ra];
	always_ff @(posedge clk) if (ram_we) ram[ram_wa] <= ram_wd;
	assign ss_ram_dout = ram_rd;

	// ---------------------------------------------------------------- SFR read
	logic [7:0] sfr;
	always_comb begin
		case (s.ar)
		8'h80:   sfr = d.rmw ? s.p0 : p0_i & p0_o;
		8'h81:   sfr = s.sp;
		8'h82:   sfr = s.dptr[7:0];
		8'h83:   sfr = s.dptr[15:8];
		8'h87:   sfr = {s.smod, 3'b111, s.gf1, s.gf0, s.pd, s.idl};
		8'h88:   sfr = s.tcon;
		8'h89:   sfr = s.tmod;
		8'h8a:   sfr = s.tl0;
		8'h8b:   sfr = s.tl1;
		8'h8c:   sfr = s.th0;
		8'h8d:   sfr = s.th1;
		8'h90:   sfr = d.rmw ? s.p1 : p1_i & p1_o;
		8'h98:   sfr = s.scon;
		8'h99:   sfr = s.sbuf;
		8'ha0:   sfr = d.rmw ? s.p2 : p2_i & p2_o;
		8'ha8:   sfr = {s.ea, 2'b11, s.ie};
		8'hb0:   sfr = d.rmw ? s.p3 : pin3;
		8'hb8:   sfr = {3'b111, s.ip};
		8'hd0:   sfr = {s.cy, s.ac, s.f0, s.rs, s.ov, s.f1, ^s.a};
		8'he0:   sfr = s.a;
		8'hf0:   sfr = s.b;
		default: sfr = 8'hff;
		endcase
	end

	// ---------------------------------------------------------------- ALU
	wire [7:0] x   = d.xt ? s.t : s.a;
	wire [7:0] y   = d.yb ? s.b2 : s.t;
	wire       sub = (d.op == OP_SBB) | (d.op == OP_CMP);
	wire [7:0] yy  = (d.op == OP_INC) ? 8'h00 : (d.op == OP_DEC) ? 8'hff : y ^ {8{sub}};
	wire       ci  = (d.op == OP_ADC) ? s.cy : (d.op == OP_SBB) ? ~s.cy : (d.op == OP_CMP) | (d.op == OP_INC);
	wire [8:0] sum = {1'b0, x} + {1'b0, yy} + {8'd0, ci};
	wire       tb  = s.t[s.b2[2:0]];
	wire [7:0] ob  = 8'd1 << s.b2[2:0];
	wire       dah = (s.t[7:4] > 4'd9) | s.nc;
	// new value of the bit: MOV bit,C / CPL / SETB / CLR, JBC
	wire       nb  = (s.ir[7:4] == 4'h9) ? s.cy : (s.ir[7:4] == 4'hb) ? ~tb : (s.ir[7:4] == 4'hd);

	logic [7:0] res;
	logic       rc;
	always_comb begin
		res = y;
		rc  = s.cy;
		case (d.op)
		OP_PY:  res = y;
		OP_PX:  res = x;
		OP_ADD, OP_ADC: begin res = sum[7:0]; rc = sum[8]; end
		OP_SBB, OP_CMP: begin res = sum[7:0]; rc = ~sum[8]; end
		OP_INC, OP_DEC: res = sum[7:0];
		OP_AND: res = x & y;
		OP_OR:  res = x | y;
		OP_XOR: res = x ^ y;
		OP_RR:  res = {s.a[0], s.a[7:1]};
		OP_RRC: begin res = {s.cy, s.a[7:1]}; rc = s.a[0]; end
		OP_RL:  res = {s.a[6:0], s.a[7]};
		OP_RLC: begin res = {s.a[6:0], s.cy}; rc = s.a[7]; end
		OP_SWP: res = {s.a[3:0], s.a[7:4]};
		OP_CPL: res = ~s.a;
		OP_CLR: res = 8'h00;
		OP_DA:  begin res = {s.t[7:4] + (dah ? 4'd6 : 4'd0), s.t[3:0]}; rc = dah; end
		OP_XHD: res = {s.t[7:4], s.a[3:0]};
		OP_BIT: begin
			res = nb ? s.t | ob : s.t & ~ob;
			case (s.ir[7:4])
			4'h7:    rc = s.cy | tb;
			4'h8:    rc = s.cy & tb;
			4'ha:    rc = s.ir[1] ? tb : s.cy | ~tb;
			4'hb:    rc = s.cy & ~tb;
			default: rc = tb;
			endcase
		end
		OP_CY:  rc = (s.ir[7:4] == 4'hb) ? ~s.cy : (s.ir[7:4] == 4'hd);
		default: ;
		endcase
	end

	// DA, first half
	wire [8:0] da1 = {1'b0, s.a} + (((s.a[3:0] > 4'd9) | s.ac) ? 9'd6 : 9'd0);

	// MUL (shift-add) and DIV (restoring): {R,T} is the working pair, 8 steps
	wire       isdiv = ~s.ir[5];
	wire [8:0] mdx = isdiv ? {s.r, s.t[7]} : {1'b0, s.r};
	wire [9:0] mds = {1'b0, mdx} + (isdiv ? {2'b11, ~s.b} : {2'b00, s.b}) + {9'd0, isdiv};
	wire       mdq = ~mds[9];      // DIV: no borrow

	// ---------------------------------------------------------------- 16-bit adder
	wire        ph_ma  = c1 & (s.ph == 4'd10);
	wire        ph_jr  = c2 & (s.ph == 4'd3);
	wire        base_d = (ph_ma & s.ir[4]) | (ph_jr & (d.jmpa | d.incd));
	wire [15:0] add_y  = (ph_ma | (ph_jr & d.jmpa)) ? {8'h00, s.a} :
	                     (ph_jr & d.jr) ? {{8{s.b2[7]}}, s.b2} : 16'd1;
	wire [15:0] sum16  = (base_d ? s.dptr : s.pc) + add_y;

	// ---------------------------------------------------------------- interrupts
	wire [4:0] ien = s.pend & s.ie & {5{s.ea}};
	wire [4:0] ihi = ien & s.ip;
	wire [4:0] ilo = ien & ~s.ip;
	wire [3:0] isl = (|ihi) ? ihi[3:0] : ilo[3:0];
	wire       igo = (|ihi) ? ~s.isv_h : (|ilo) & ~s.isv_h & ~s.isv_l;
	// RETI, or a write to IE / IP: one more instruction first
	wire       iblk = (s.ir == 8'h32) | (wm & s.ar_d & ((s.ar == 8'ha8) | (s.ar == 8'hb8)));

	// ---------------------------------------------------------------- timers
	wire [1:0] tm0 = s.tmod[1:0];
	wire [1:0] tm1 = s.tmod[5:4];
	wire t0m3 = tm0 == 2'd3;
	wire inc0 = s.tcon[4] & (~s.tmod[3] | s.i0_l) & (~s.tmod[2] | s.ed0);
	wire inc1 = (s.tcon[6] | t0m3) & (~s.tmod[7] | s.i1_l) & (~s.tmod[6] | s.ed1) & (tm1 != 2'd3);
	wire cl0  = (tm0 == 2'd0) ? &s.tl0[4:0] : &s.tl0;
	wire cl1  = (tm1 == 2'd0) ? &s.tl1[4:0] : &s.tl1;
	wire [7:0] tl0p = s.tl0 + 8'd1;
	wire [7:0] tl1p = s.tl1 + 8'd1;

	// ---------------------------------------------------------------- serial port clock
	wire sck  = m2 ? s.ph[0] : s.of1s & (s.ph == 4'd5);
	wire tick = sck & (s.smod | s.sdiv);
	wire rxd  = pin3[0];
	wire rbit = (s.smp[0] & s.smp[1]) | (rxd & (s.smp[0] | s.smp[1]));

	wire [7:0] ri_addr = (d.am == AM_S) ? s.sp : (d.am == AM_I | (d.c2ar == 2'd3 & ~s.ir[3])) ? s.ram_q
	                                                                         : {3'b000, s.rs, s.ir[2:0]};

	// ---------------------------------------------------------------- state
	always_ff @(posedge clk) begin
		if (rst) s <= st_reset();
		else if (ss_load) s <= ss_din;
		else if (ce) begin
			s.ph    <= (s.ph == 4'd11) ? 4'd0 : s.ph + 4'd1;
			s.ram_q <= ram_rd;

			// ---- sequencer
			case (s.ph)
			4'd0: begin
				if (c1) begin
					s.ir   <= s.irqs ? 8'h12 : s.idl ? 8'h00 : fb;
					s.hold <= s.irqs | s.idl;
				end
				if (c2) begin
					if (d.by == 2'd2)   s.b2 <= fb;
					if (d.c2ar == 2'd1) begin s.ar <= s.b2; s.ar_d <= 1'b1; end
					if (d.c2ar == 2'd2) begin s.ar <= fb;   s.ar_d <= 1'b1; end
					if (d.movc)         s.t <= rom_d;
				end
			end
			4'd1: begin
				if (c1 ? ~s.hold : (c2 & (d.by == 2'd2) & ~s.irqs)) s.pc <= sum16;
				if (c1 & s.irqs) begin
					s.idl <= 1'b0;
					if (s.iq_lv) s.isv_h <= 1'b1; else s.isv_l <= 1'b1;
					case (s.iq_n)
					3'd0: if (s.tcon[0]) s.tcon[1] <= 1'b0;
					3'd1: s.tcon[5] <= 1'b0;
					3'd2: if (s.tcon[2]) s.tcon[3] <= 1'b0;
					3'd3: s.tcon[7] <= 1'b0;
					default: ;
					endcase
				end
			end
			4'd2: begin
				if (c1 | (c2 & (d.c2ar == 2'd3))) begin s.ar <= ri_addr; s.ar_d <= 1'b0; end
				if (c2 & (d.call | d.ret | d.push)) begin s.ar <= s.sp; s.ar_d <= 1'b0; end
			end
			4'd3: if (c2) begin
				if ((d.jr & s.cnd) | d.jmpa) s.pc <= sum16;
				if (d.incd) s.dptr <= sum16;
				if (d.call) s.sp <= s.sp + 8'd1;
			end
			4'd4: begin
				if (~(d.movx & c2)) s.pa <= s.pc;
				if (c1 & (d.push | d.call)) s.sp <= s.sp + 8'd1;
				if (c2 & d.call) s.ar <= s.sp;
				if (c2 & d.movx) s.t <= x_din;
			end
			4'd6: if (c1) begin
				s.b2 <= fb;
				if (d.am == AM_D) begin s.ar <= fb; s.ar_d <= 1'b1; end
				if (d.am == AM_B) begin s.ar <= fb[7] ? {fb[7:3], 3'b000} : {4'b0010, fb[6:3]}; s.ar_d <= 1'b1; end
			end
			4'd7: begin
				if (c1 & (d.by != 2'd0) & ~s.irqs) s.pc <= sum16;
				if (c2) begin
					if (d.aj)  s.pc <= {s.pc[15:11], s.ir[7:5], s.b2};
					if (d.lj)  s.pc <= {s.t, s.b2};
					if (d.ret) begin s.pc <= {s.t, s.ram_q}; s.sp <= s.sp - 8'd1; end
				end
			end
			4'd8: begin
				if (c1) begin
					s.t <= (d.am == AM_M) ? s.b2 : (d.op == OP_DA) ? da1[7:0] : (s.ar_d & s.ar[7]) ? sfr : s.ram_q;
					if (d.op == OP_DA) s.nc <= s.cy | da1[8];
					if (d.movx) begin s.pa <= s.ir[1] ? {s.p2, s.ar} : s.dptr; s.p0 <= 8'hff; end
				end
				if (last) begin
					s.iq_go <= igo;
					s.iq_lv <= |ihi;
					s.iq_n  <= isl[0] ? 3'd0 : isl[1] ? 3'd1 : isl[2] ? 3'd2 : isl[3] ? 3'd3 : 3'd4;
				end
			end
			4'd9: begin
				if (c1 | (c2 & d.a2)) begin
					s.r   <= res;
					s.nc  <= rc;
					s.nac <= sum[4] ^ x[4] ^ yy[4] ^ sub;
					s.nov <= sum[8] ^ sum[7] ^ x[7] ^ yy[7];
				end
				if (c1) s.bm <= (d.op == OP_BIT) ? ob : 8'hff;
				if (c1 & (d.am == AM_S)) s.sp <= s.sp - 8'd1;
			end
			4'd10: begin
				if (~(d.movx & c1)) s.pa <= (d.movc & c1) ? sum16 : s.pc;
				if (c1)
					case (s.ir[7:4])
					4'h1, 4'h2: s.cnd <= s.nc;                                        // JBC, JB
					4'h3:       s.cnd <= ~s.nc;                                       // JNB
					4'h4:       s.cnd <= s.cy;                                        // JC
					4'h5:       s.cnd <= ~s.cy;                                       // JNC
					4'h6:       s.cnd <= s.r == 8'h00;                                // JZ
					4'h8:       s.cnd <= 1'b1;                                        // SJMP
					default:    s.cnd <= s.r != 8'h00;                                // JNZ, CJNE, DJNZ
					endcase
			end
			4'd11: begin
				s.mc <= last ? 2'd0 : s.mc + 2'd1;
				if (last) s.irqs <= s.iq_go & ~iblk;
				if (c1 & d.md) begin s.r <= 8'h00; s.t <= s.a; end
			end
			default: ;
			endcase

			if (c2 & d.md & (s.ph <= 4'd7)) begin
				if (isdiv) begin s.r <= mdq ? mds[7:0] : mdx[7:0]; s.t <= {s.t[6:0], mdq}; end
				else       {s.r, s.t} <= s.t[0] ? {mds[8:0], s.t[7:1]} : {1'b0, s.r, s.t[7:1]};
			end

			// ---- timers advance in S3P1
			if (s.ph == 4'd4) begin
				s.of0  <= inc0 & cl0 & (tm0[1] | (&s.th0));
				s.of1s <= inc1 & cl1 & (tm1[1] | (&s.th1));
				s.of1  <= t0m3 ? s.tcon[6] & (&s.th0) : inc1 & cl1 & (tm1[1] | (&s.th1));
				if (inc0) begin
					s.tl0 <= (tm0 == 2'd0) ? {s.tl0[7:5], tl0p[4:0]} : (tm0 == 2'd2 & cl0) ? s.th0 : tl0p;
				end
				if (t0m3 ? s.tcon[6] : (inc0 & cl0 & ~tm0[1])) s.th0 <= s.th0 + 8'd1;
				if (inc1) begin
					s.tl1 <= (tm1 == 2'd0) ? {s.tl1[7:5], tl1p[4:0]} : (tm1 == 2'd2 & cl1) ? s.th1 : tl1p;
				end
				if (inc1 & cl1 & ~tm1[1]) s.th1 <= s.th1 + 8'd1;
			end

			// ---- pins and flags in S5P2
			if (s.ph == 4'd9) begin
				s.i0_l <= pin3[2];
				s.i1_l <= pin3[3];
				s.t0_l <= pin3[4];
				s.t1_l <= pin3[5];
				s.ed0  <= s.t0_l & ~pin3[4];
				s.ed1  <= s.t1_l & ~pin3[5];
				s.tcon[1] <= s.tcon[0] ? s.tcon[1] | (s.i0_l & ~pin3[2]) : ~pin3[2];
				s.tcon[3] <= s.tcon[2] ? s.tcon[3] | (s.i1_l & ~pin3[3]) : ~pin3[3];
				if (s.of0)  s.tcon[5] <= 1'b1;
				if (s.of1)  s.tcon[7] <= 1'b1;
				if (s.ti_p) s.scon[1] <= 1'b1;
				if (s.ri_p) s.scon[0] <= 1'b1;
				s.ti_p <= 1'b0;
				s.ri_p <= 1'b0;
			end
			if (s.ph == 4'd10) s.pend <= {|s.scon[1:0], s.tcon[7], s.tcon[3], s.tcon[5], s.tcon[1]};

			// ---- serial port
			if (sck)  s.sdiv <= ~s.sdiv;
			if (tick) s.tx_div <= s.tx_div + 4'd1;
			if (s.ph == 4'd11) begin
				s.tx_roll <= 1'b0;
				if (m0) begin
					if (s.tx_n != 4'd0) begin
						s.tx_n <= (s.tx_n == 4'd9) ? 4'd0 : s.tx_n + 4'd1;
						if (s.tx_n == 4'd9) s.scon[1] <= 1'b1;
					end
					if (send) s.txsh <= {1'b0, s.txsh[8:1]};
					if (s.rx_n != 4'd0) begin
						s.rxsh <= {s.rxd_l, s.rxsh[7:1]};
						s.rx_n <= (s.rx_n == 4'd8) ? 4'd0 : s.rx_n + 4'd1;
						if (s.rx_n == 4'd8) begin s.sbuf <= {s.rxd_l, s.rxsh[7:1]}; s.scon[0] <= 1'b1; end
					end
					else if (s.scon[4] & ~s.scon[0]) s.rx_n <= 4'd1;
				end
				else if (s.tx_roll & (s.tx_n != 4'd0)) begin
					if (s.tx_n == (m1 ? 4'd10 : 4'd11)) begin s.tx_n <= 4'd0; s.ti_p <= 1'b1; end
					else s.tx_n <= s.tx_n + 4'd1;
					if (s.tx_n >= 4'd3) s.txsh <= {1'b1, s.txsh[8:1]};
				end
			end
			if (~m0 & tick & (&s.tx_div)) s.tx_roll <= 1'b1;
			if (m0) begin
				if (s.ph == 4'd9) s.rxd_l <= rxd;
			end
			else if (tick) begin
				s.rxd_l <= rxd;
				if (s.rx_n == 4'd0) begin
					s.rx_div <= 4'd0;
					if (s.scon[4] & s.rxd_l & ~rxd) s.rx_n <= 4'd1;
				end
				else begin
					s.rx_div <= s.rx_div + 4'd1;
					if (s.rx_div == 4'd7) s.smp[0] <= rxd;
					if (s.rx_div == 4'd8) s.smp[1] <= rxd;
					if (s.rx_div == 4'd9) begin
						s.rx_n <= s.rx_n + 4'd1;
						if (s.rx_n == 4'd1 & rbit) s.rx_n <= 4'd0;            // false start
						if (s.rx_n >= 4'd2 & s.rx_n <= 4'd9) s.rxsh <= {rbit, s.rxsh[7:1]};
						if (s.rx_n == 4'd10) begin
							if (~s.scon[0] & ~s.ri_p & (~s.scon[5] | rbit)) begin
								s.sbuf <= s.rxsh; s.scon[2] <= rbit; s.ri_p <= 1'b1;
							end
							if (m1) s.rx_n <= 4'd0;
						end
						if (s.rx_n == 4'd11) s.rx_n <= 4'd0;                  // modes 2, 3: stop bit
					end
				end
			end

			// ---- write back in S6P2 of the last cycle
			if (wb) begin
				if (d.wa) s.a <= s.r;
				if (d.at) s.a <= (d.op == OP_XHD) ? {s.a[7:4], s.t[3:0]} : s.t;
				if (d.fc) s.cy <= s.nc;
				if (d.fao) begin s.ac <= s.nac; s.ov <= s.nov; end
				if (d.md) begin
					s.a  <= s.t;
					s.b  <= s.r;
					s.cy <= 1'b0;
					s.ov <= isdiv ? s.b == 8'h00 : s.r != 8'h00;
				end
				if (d.ldd) s.dptr <= {s.t, s.b2};
				if (s.ir == 8'h32) begin
					if (s.isv_h) s.isv_h <= 1'b0; else s.isv_l <= 1'b0;
				end
				if (wm & s.ar_d)
					case (s.ar)
					8'h80: s.p0 <= s.r;
					8'h81: s.sp <= s.r;
					8'h82: s.dptr[7:0]  <= s.r;
					8'h83: s.dptr[15:8] <= s.r;
					8'h87: {s.smod, s.gf1, s.gf0, s.pd, s.idl} <= {s.r[7], s.r[3:0]};
					8'h88: s.tcon <= (s.tcon & ~s.bm) | (s.r & s.bm);
					8'h89: s.tmod <= s.r;
					8'h8a: s.tl0  <= s.r;
					8'h8b: s.tl1  <= s.r;
					8'h8c: s.th0  <= s.r;
					8'h8d: s.th1  <= s.r;
					8'h90: s.p1   <= s.r;
					8'h98: s.scon <= (s.scon & ~s.bm) | (s.r & s.bm);
					8'h99: begin s.txsh <= {(m0 | m1) | s.scon[3], s.r}; s.tx_n <= 4'd1; end
					8'ha0: s.p2   <= s.r;
					8'ha8: {s.ea, s.ie} <= {s.r[7], s.r[4:0]};
					8'hb0: s.p3   <= s.r;
					8'hb8: s.ip   <= s.r[4:0];
					8'hd0: {s.cy, s.ac, s.f0, s.rs, s.ov, s.f1} <= s.r[7:1];
					8'he0: s.a    <= s.r;
					8'hf0: s.b    <= s.r;
					default: ;
					endcase
			end
		end
	end

endmodule
