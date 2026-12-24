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

// rm8051 - state and instruction decoder. Sources: docs/01-instructions.md, docs/02-timing.md.
package rm8051_pkg;

	// C1 operand addressing
	localparam [2:0] AM_N = 3'd0, AM_R = 3'd1, AM_I = 3'd2, AM_D = 3'd3, AM_B = 3'd4, AM_S = 3'd5, AM_M = 3'd6;

	// ALU operation
	localparam [4:0] OP_PY = 5'd0,  OP_PX = 5'd1,  OP_ADD = 5'd2,  OP_ADC = 5'd3,  OP_SBB = 5'd4,
	                 OP_CMP = 5'd5, OP_INC = 5'd6, OP_DEC = 5'd7,  OP_AND = 5'd8,  OP_OR = 5'd9,
	                 OP_XOR = 5'd10, OP_RR = 5'd11, OP_RRC = 5'd12, OP_RL = 5'd13, OP_RLC = 5'd14,
	                 OP_SWP = 5'd15, OP_CPL = 5'd16, OP_CLR = 5'd17, OP_DA = 5'd18, OP_XHD = 5'd19,
	                 OP_BIT = 5'd20, OP_CY = 5'd21;

	typedef struct packed {
		logic [1:0] cyc;    // machine cycles - 1
		logic [1:0] by;     // bytes - 1
		logic [2:0] am;
		logic [4:0] op;
		logic       xt;     // ALU x: 1 = T, 0 = A
		logic       yb;     // ALU y: 1 = B2, 0 = T
		logic       a2;     // ALU runs again in C2 (direct,#data)
		logic       wa;     // A <= R
		logic       at;     // A <= T
		logic       wm;     // memory/SFR[ar] <= R
		logic       fc;     // write C
		logic       fao;    // write AC, OV
		logic       rmw;    // ports: read the latch
		logic [1:0] c2ar;   // C2 address: 1 = B2, 2 = third byte, 3 = Rn/@Ri again
		logic       jr;     // relative jump
		logic       aj;     // 11-bit target
		logic       lj;     // 16-bit target
		logic       call;
		logic       ret;
		logic       push;
		logic       jmpa;   // JMP @A+DPTR
		logic       incd;   // INC DPTR
		logic       movc;
		logic       movx;
		logic       md;     // MUL / DIV
		logic       ldd;    // MOV DPTR,#data16
	} dec_t;

	// The whole state of the chip except the internal RAM. ss_dout IS this structure.
	typedef struct packed {
		logic [3:0]  ph;     // phase 0..11 = S1P1..S6P2
		logic [1:0]  mc;     // machine cycle of the instruction
		logic [7:0]  ir, b2, t, r, ar, ram_q, bm;
		logic        ar_d;   // direct space (bit 7 = SFR)
		logic        hold, cnd, nc, nac, nov;
		logic [15:0] pc, pa;
		// programmer's model
		logic [7:0]  a, b, sp;
		logic [15:0] dptr;
		logic        cy, ac, f0;
		logic [1:0]  rs;
		logic        ov, f1;
		logic [7:0]  p0, p1, p2, p3;
		logic [7:0]  tmod, tcon, tl0, th0, tl1, th1;
		logic        smod, gf1, gf0, pd, idl;
		// interrupts
		logic        ea;
		logic [4:0]  ie, ip, pend;
		logic        irqs, iq_go, iq_lv;
		logic [2:0]  iq_n;
		logic        isv_h, isv_l;
		logic        i0_l, i1_l, t0_l, t1_l, ed0, ed1, of0, of1, of1s;
		// serial port
		logic [7:0]  scon, sbuf, rxsh;
		logic [8:0]  txsh;
		logic [3:0]  tx_n, rx_n, tx_div, rx_div;
		logic        sdiv, tx_roll, ti_p, ri_p, rxd_l;
		logic [1:0]  smp;
	} st_t;

	localparam int SSW = $bits(st_t);

	function automatic st_t st_reset();
		st_t s;
		s = '0;
		s.ph = 4'd10;
		s.sp = 8'h07;
		s.p0 = 8'hff; s.p1 = 8'hff; s.p2 = 8'hff; s.p3 = 8'hff;
		return s;
	endfunction

	function automatic dec_t decode(input logic [7:0] ir);
		dec_t d;
		d = '0;
		d.op = OP_PY;
		if (ir[3])              d.am = AM_R;
		else if (ir[2:1] == 2'd3) d.am = AM_I;
		casez (ir)
		// ---- jumps and calls
		8'b???_?0001: begin d.am = AM_N; d.by = 2'd1; d.cyc = 2'd1; d.aj = 1'b1; d.call = ir[4]; end
		8'h02, 8'h12: begin d.am = AM_M; d.by = 2'd2; d.cyc = 2'd1; d.lj = 1'b1; d.call = ir[4]; end
		8'h22, 8'h32: begin d.am = AM_S; d.cyc = 2'd1; d.ret = 1'b1; end
		8'h10: begin d.am = AM_B; d.by = 2'd2; d.cyc = 2'd1; d.jr = 1'b1; d.op = OP_BIT; d.wm = 1'b1; d.rmw = 1'b1; end
		8'h20, 8'h30: begin d.am = AM_B; d.by = 2'd2; d.cyc = 2'd1; d.jr = 1'b1; d.op = OP_BIT; end
		8'h40, 8'h50, 8'h80: begin d.by = 2'd1; d.cyc = 2'd1; d.jr = 1'b1; end
		8'h60, 8'h70: begin d.by = 2'd1; d.cyc = 2'd1; d.jr = 1'b1; d.op = OP_PX; end
		8'h73: begin d.cyc = 2'd1; d.jmpa = 1'b1; end
		// ---- bits and carry
		8'h72, 8'h82, 8'ha0, 8'hb0: begin d.am = AM_B; d.by = 2'd1; d.cyc = 2'd1; d.op = OP_BIT; d.fc = 1'b1; end
		8'ha2: begin d.am = AM_B; d.by = 2'd1; d.op = OP_BIT; d.fc = 1'b1; end
		8'h92: begin d.am = AM_B; d.by = 2'd1; d.cyc = 2'd1; d.op = OP_BIT; d.wm = 1'b1; d.rmw = 1'b1; end
		8'hb2, 8'hc2, 8'hd2: begin d.am = AM_B; d.by = 2'd1; d.op = OP_BIT; d.wm = 1'b1; d.rmw = 1'b1; end
		8'hb3, 8'hc3, 8'hd3: begin d.op = OP_CY; d.fc = 1'b1; end
		// ---- accumulator
		8'h03: begin d.op = OP_RR;  d.wa = 1'b1; end
		8'h13: begin d.op = OP_RRC; d.wa = 1'b1; d.fc = 1'b1; end
		8'h23: begin d.op = OP_RL;  d.wa = 1'b1; end
		8'h33: begin d.op = OP_RLC; d.wa = 1'b1; d.fc = 1'b1; end
		8'hc4: begin d.op = OP_SWP; d.wa = 1'b1; end
		8'hd4: begin d.op = OP_DA;  d.wa = 1'b1; d.fc = 1'b1; end
		8'he4: begin d.op = OP_CLR; d.wa = 1'b1; end
		8'hf4: begin d.op = OP_CPL; d.wa = 1'b1; end
		8'h04: begin d.op = OP_INC; d.wa = 1'b1; end
		8'h14: begin d.op = OP_DEC; d.wa = 1'b1; end
		8'h84, 8'ha4: begin d.cyc = 2'd3; d.md = 1'b1; end
		// ---- DPTR, program and external memory, stack
		8'h90: begin d.am = AM_M; d.by = 2'd2; d.cyc = 2'd1; d.ldd = 1'b1; end
		8'ha3: begin d.cyc = 2'd1; d.incd = 1'b1; end
		8'h83, 8'h93: begin d.cyc = 2'd1; d.movc = 1'b1; d.at = 1'b1; end
		8'he0, 8'hf0: begin d.cyc = 2'd1; d.movx = 1'b1; d.at = ~ir[4]; end
		8'b111?_001?: begin d.am = AM_I; d.cyc = 2'd1; d.movx = 1'b1; d.at = ~ir[4]; end
		8'hc0: begin d.am = AM_D; d.by = 2'd1; d.cyc = 2'd1; d.push = 1'b1; d.wm = 1'b1; end
		8'hd0: begin d.am = AM_S; d.by = 2'd1; d.cyc = 2'd1; d.c2ar = 2'd1; d.wm = 1'b1; end
		// ---- logic on direct
		8'b010?_0010, 8'b0110_0010: begin d.am = AM_D; d.by = 2'd1; d.wm = 1'b1; d.rmw = 1'b1; end
		8'b010?_0011, 8'b0110_0011: begin d.am = AM_D; d.by = 2'd2; d.cyc = 2'd1; d.wm = 1'b1; d.rmw = 1'b1;
		                                  d.xt = 1'b1; d.yb = 1'b1; d.a2 = 1'b1; end
		8'h00, 8'ha5: d.am = AM_N;
		// ---- regular columns 4..F
		default: begin
			if (ir[3:0] == 4'd4) begin d.am = AM_M; d.by = 2'd1; end
			if (ir[3:0] == 4'd5) begin d.am = AM_D; d.by = 2'd1; end
			case (ir[7:4])
			4'h0: begin d.op = OP_INC; d.xt = 1'b1; d.wm = 1'b1; d.rmw = 1'b1; end
			4'h1: begin d.op = OP_DEC; d.xt = 1'b1; d.wm = 1'b1; d.rmw = 1'b1; end
			4'h2: begin d.op = OP_ADD; d.wa = 1'b1; d.fc = 1'b1; d.fao = 1'b1; end
			4'h3: begin d.op = OP_ADC; d.wa = 1'b1; d.fc = 1'b1; d.fao = 1'b1; end
			4'h4, 4'h5, 4'h6: d.wa = 1'b1;
			4'h7: if (ir[3:0] == 4'd4) d.wa = 1'b1;
			      else begin
			      	d.yb = 1'b1; d.wm = 1'b1; d.by = 2'd1;
			      	if (ir[3:0] == 4'd5) begin d.by = 2'd2; d.cyc = 2'd1; d.a2 = 1'b1; end
			      end
			4'h8: begin
			      	d.wm = 1'b1; d.cyc = 2'd1; d.by = 2'd1; d.c2ar = 2'd1;
			      	if (ir[3:0] == 4'd5) begin d.by = 2'd2; d.c2ar = 2'd2; end
			      end
			4'h9: begin d.op = OP_SBB; d.wa = 1'b1; d.fc = 1'b1; d.fao = 1'b1; end
			4'ha: begin d.am = AM_D; d.wm = 1'b1; d.cyc = 2'd1; d.by = 2'd1; d.c2ar = 2'd3; end
			4'hb: begin
			      	d.op = OP_CMP; d.fc = 1'b1; d.jr = 1'b1; d.by = 2'd2; d.cyc = 2'd1;
			      	if (ir[3:1] != 3'b010) begin d.xt = 1'b1; d.yb = 1'b1; end
			      end
			4'hc: begin d.op = OP_PX; d.wm = 1'b1; d.at = 1'b1; end
			4'hd: if (ir[3:1] == 3'b011) begin d.op = OP_XHD; d.wm = 1'b1; d.at = 1'b1; end
			      else begin
			      	d.op = OP_DEC; d.xt = 1'b1; d.wm = 1'b1; d.rmw = 1'b1; d.jr = 1'b1; d.cyc = 2'd1;
			      	d.by = ir[3] ? 2'd1 : 2'd2;
			      end
			4'he: d.wa = 1'b1;
			4'hf: begin d.op = OP_PX; d.wm = 1'b1; end
			endcase
		end
		endcase
		// ORL / ANL / XRL, any addressing
		if (ir[7:4] >= 4'h4 && ir[7:4] <= 4'h6 && ir[3:0] >= 4'h2)
			d.op = ir[5] ? OP_XOR : ir[4] ? OP_AND : OP_OR;
		return d;
	endfunction

endpackage
