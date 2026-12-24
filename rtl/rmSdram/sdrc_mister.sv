// This file is part of rmSdram, an SDRAM controller for the MiSTer SDRAM boards.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmSdram is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

//============================================================================
// sdrc_mister -- sdrc behind the port set most MiSTer arcade cores already use.
//
// Two kinds of ports, each one an sdrc_job on its own sdrc port:
//
//  - four TOGGLE ports (addr0..addr3), with the names, widths and protocol of
//    the common four-port MiSTer SDRAM controller, so a core that uses that
//    controller swaps the module and nothing else. A request is pending while
//    req != ack; ack follows req when the access is done, and the read word is
//    valid in the cycle ack reaches req. One 16-bit word per access; wrl/wrh
//    select the bytes of a write, both low means a read. prio_mode is kept for
//    pin compatibility and has no effect: sdrc arbitrates by age (AGE_MAX).
//
//  - NG GRAPHICS ports, read only, one per client (a tile layer, the sprites):
//    req is a level held with a byte address until valid; valid is a one-cycle
//    pulse with {word a, word a+1}, one job of two words. With one port per
//    client the reads are in flight together and sdrc overlaps the banks.
//    Address of port g: word = byte address[23:1] + GFX_BASE[g], then the low
//    GFX_ABITS bits of it (the upper bits are zero, so bank 0).
//
// sdrc keeps one row open per bank and buffers the writes: loading the ROMs
// does not stall the readers, and a read that touches a queued write is kept
// coherent. sdrc generates no clock towards the RAM: SDRAM_CLK comes from a
// dedicated, phase-shifted PLL output (clk_ram), which makes the clock-to-pin
// delay deterministic; the TCKO/TSU/TH parameters describe that path for the
// capture window (sdrc.sv, README section 3).
//============================================================================

module sdrc_mister #(
	parameter int CLK_KHZ      = 96000,
	// SDRAM clock from the PLL, phase plus pin delay, and the board's data window (README section 3)
	parameter int TCKO_SLOW_PS = 8148,
	parameter int TCKO_FAST_PS = 7748,
	parameter int TSU_SLOW_PS  = -584,
	parameter int TH_SLOW_PS   = 3737,
	parameter int TSU_FAST_PS  = 248,
	parameter int TH_FAST_PS   = 1716,
	parameter int CMD_STAGE    = 1,       // 1: command register stage (needed at 96 MHz); 0: one cycle less latency
	parameter int AGE_MAX      = 64,      // cycles before a request goes ahead of the open rows
	// board: N_CHIPS = 2, COL_BITS = 10 for both chips of the 128 MB board; N_CHIPS = 1, COL_BITS = 9 runs on every board
	parameter int N_CHIPS      = 2,
	parameter int COL_BITS     = 10,
	parameter int T_RRD_PS     = 14000,
	parameter int T_WR_PS      = 14000,
	parameter int T_MRD_PS     = 14000,
	parameter int INIT_REFS    = 2,       // AUTO REFRESH at power-up: 2 for the Alliance parts, 8 for the W9825G6KH
	// graphics ports
	parameter int NG           = 4,                          // number of graphics ports (1 or more)
	parameter logic [NG*24-1:0] GFX_BASE = '0,               // word-address base of each port, port g at [g*24 +: 24]
	parameter int GFX_ABITS    = 22                          // word-address bits kept (the rest is zero)
) (
	output     [12:0] SDRAM_A,
	output            SDRAM_DQML,
	output            SDRAM_DQMH,
	output      [1:0] SDRAM_BA,
	output            SDRAM_nCS,
	output            SDRAM_nWE,
	output            SDRAM_nRAS,
	output            SDRAM_nCAS,
	output            SDRAM_CLK,
	output            SDRAM_CKE,
	output            ready,
	inout      [15:0] SDRAM_DQ,
	input             clk_ram,   // phase-shifted PLL output, drives the SDRAM clock pin
	input             init,      // high until the PLL is locked: holds the controller in reset
	input             clk,
	input       [1:0] prio_mode, // no effect (pin compatibility)

	input      [24:1] addr0,
	input             wrl0,
	input             wrh0,
	input      [15:0] din0,
	output     [15:0] dout0,
	input             req0,
	output reg        ack0 = 0,

	input      [24:1] addr1,
	input             wrl1,
	input             wrh1,
	input      [15:0] din1,
	output     [15:0] dout1,
	input             req1,
	output reg        ack1 = 0,

	input      [24:1] addr2,
	input             wrl2,
	input             wrh2,
	input      [15:0] din2,
	output     [15:0] dout2,
	input             req2,
	output reg        ack2 = 0,

	input      [24:1] addr3,
	input             wrl3,
	input             wrh3,
	input      [15:0] din3,
	output     [15:0] dout3,
	input             req3,
	output reg        ack3 = 0,

	input          [NG-1:0] gfx_req,     // level, held until valid
	input       [NG*24-1:0] gfx_addr,    // byte address per port
	output      [NG*32-1:0] gfx_data,    // {word a, word a+1} per port
	output         [NG-1:0] gfx_valid    // one-cycle pulse with the data
);

	localparam int NT       = 4;     // toggle ports
	localparam int NP       = NT + NG;
	localparam int ADR_BITS = 24;    // word address, as addr0[24:1]
	localparam int LEN_BITS = 4;
	localparam [23:0] GFX_MASK = (GFX_ABITS >= 24) ? 24'hFFFFFF : ((24'd1 << GFX_ABITS) - 24'd1);

	wire rst_n = ~init;

	wire [1:0] unused_prio = prio_mode;

	// --- toggle ports, packed ----------------------------------------------
	wire [ADR_BITS-1:0] c_adr  [0:NT-1];
	wire         [15:0] c_din  [0:NT-1];
	wire          [1:0] c_bsel [0:NT-1];
	wire                c_req  [0:NT-1];
	wire                c_we   [0:NT-1];
	reg                 c_ack  [0:NT-1];
	reg          [15:0] c_dout [0:NT-1];

	assign c_adr[0] = addr0; assign c_din[0] = din0; assign c_bsel[0] = {wrh0, wrl0};
	assign c_adr[1] = addr1; assign c_din[1] = din1; assign c_bsel[1] = {wrh1, wrl1};
	assign c_adr[2] = addr2; assign c_din[2] = din2; assign c_bsel[2] = {wrh2, wrl2};
	assign c_adr[3] = addr3; assign c_din[3] = din3; assign c_bsel[3] = {wrh3, wrl3};

	assign c_req[0] = req0;  assign c_we[0] = wrl0 | wrh0;
	assign c_req[1] = req1;  assign c_we[1] = wrl1 | wrh1;
	assign c_req[2] = req2;  assign c_we[2] = wrl2 | wrh2;
	assign c_req[3] = req3;  assign c_we[3] = wrl3 | wrh3;

	assign dout0 = c_dout[0];
	assign dout1 = c_dout[1];
	assign dout2 = c_dout[2];
	assign dout3 = c_dout[3];

	always @(*) begin
		ack0 = c_ack[0];
		ack1 = c_ack[1];
		ack2 = c_ack[2];
		ack3 = c_ack[3];
	end

	// --- sdrc ports, packed ------------------------------------------------
	wire          [NP-1:0] p_req, p_we, p_ready, p_rvalid;
	wire       [NP*26-1:0] p_addr;
	wire [NP*LEN_BITS-1:0] p_len;
	wire       [NP*32-1:0] p_wdata;
	wire        [NP*4-1:0] p_wbe;
	wire            [15:0] p_rdata;

	genvar g;
	generate
		for (g = 0; g < NT; g = g + 1) begin : gp
			// From toggle to pulse: a job starts when a request is pending and none is being
			// served; the `serving` gate makes it one job per toggle of req.
			reg  serving = 1'b0;
			wire pend  = (c_req[g] != c_ack[g]);
			wire busy;
			wire done;
			wire start = pend & ~serving & ~busy;

			wire [15:0] j_rdat;

			always @(posedge clk) begin
				if (init) begin
					serving   <= 1'b0;
					c_ack[g]  <= 1'b0;
					c_dout[g] <= 16'h0;
				end else begin
					if (start) serving <= 1'b1;
					if (done) begin
						serving   <= 1'b0;
						c_ack[g]  <= c_req[g];   // served
						c_dout[g] <= j_rdat;     // valid with ack
					end
				end
			end

			sdrc_job #(
				.ADR_BITS (ADR_BITS),
				.BL_BITS  (1),
				.LEN_BITS (LEN_BITS),
				.FIXED1   (1)            // one word per access
			) u_job (
				.clk      (clk),
				.rst_n    (rst_n),
				.adr      (c_adr[g]),
				.rd       (start & ~c_we[g]),
				.wr       (start &  c_we[g]),
				.blen     (1'b1),
				.bsel     (c_bsel[g]),
				.wdat     (c_din[g]),
				.rdat     (j_rdat),
				.rval     (),
				.bnum     (),
				.done     (done),
				.busy     (busy),

				.p_req    (p_req[g]),
				.p_we     (p_we[g]),
				.p_addr   (p_addr[g*26 +: 26]),
				.p_len    (p_len[g*LEN_BITS +: LEN_BITS]),
				.p_wdata  (p_wdata[g*32 +: 32]),
				.p_wbe    (p_wbe[g*4 +: 4]),
				.p_ready  (p_ready[g]),
				.p_rdata  (p_rdata),
				.p_rvalid (p_rvalid[g])
			);
		end

		// --- graphics ports: one per client, one job of two words per read ---
		for (g = 0; g < NG; g = g + 1) begin : gg
			localparam int        P    = NT + g;                 // sdrc port
			localparam [23:0]     BASE = GFX_BASE[g*24 +: 24];

			reg         req_q = 1'b0;      // req one cycle earlier: the rising edge opens the read
			reg         go    = 1'b0;      // rd pulse to the job, the cycle after the edge
			reg  [23:0] adr   = 24'd0;     // word address of the read (the job takes it at the start)
			reg  [15:0] w_hi  = 16'd0;     // word 0 (address a)
			reg  [15:0] w_lo  = 16'd0;     // word 1 (address a+1)
			reg  [31:0] dat   = 32'd0;
			reg         val   = 1'b0;

			wire        j_rval, j_done, j_busy;
			wire [15:0] j_rdat;
			wire  [0:0] j_bnum;
			wire [23:0] word = {1'b0, gfx_addr[g*24+1 +: 23]} + BASE;

			always @(posedge clk) begin
				if (init) begin
					req_q <= 1'b0;
					go    <= 1'b0;
					val   <= 1'b0;
				end else begin
					req_q <= gfx_req[g];
					go    <= 1'b0;
					val   <= 1'b0;
					if (gfx_req[g] & ~req_q) begin
						adr <= word & GFX_MASK;
						go  <= 1'b1;
					end
					if (j_rval) begin
						if (j_bnum == 1'b0) w_hi <= j_rdat;
						else                w_lo <= j_rdat;
					end
					if (j_done) begin              // the cycle after the last word
						dat <= {w_hi, w_lo};
						val <= 1'b1;
					end
				end
			end

			assign gfx_data[g*32 +: 32] = dat;
			assign gfx_valid[g]         = val;

			sdrc_job #(
				.ADR_BITS (ADR_BITS),
				.BL_BITS  (1),
				.LEN_BITS (LEN_BITS),
				.FIXED1   (0),
				.HAS_RD   (1),
				.HAS_WR   (0)              // read only (matches WR_PORTS of sdrc)
			) u_job (
				.clk      (clk),
				.rst_n    (rst_n),
				.adr      (adr),
				.rd       (go),
				.wr       (1'b0),
				.blen     (1'b0),          // 0 = 2^BL_BITS = 2 words
				.bsel     (2'b00),
				.wdat     (16'h0),
				.rdat     (j_rdat),
				.rval     (j_rval),
				.bnum     (j_bnum),
				.done     (j_done),
				.busy     (j_busy),

				.p_req    (p_req[P]),
				.p_we     (p_we[P]),
				.p_addr   (p_addr[P*26 +: 26]),
				.p_len    (p_len[P*LEN_BITS +: LEN_BITS]),
				.p_wdata  (p_wdata[P*32 +: 32]),
				.p_wbe    (p_wbe[P*4 +: 4]),
				.p_ready  (p_ready[P]),
				.p_rdata  (p_rdata),
				.p_rvalid (p_rvalid[P])
			);
		end
	endgenerate

	// --- the controller ------------------------------------------------------
	sdrc #(
		.CLK_KHZ  (CLK_KHZ),
		.N_PORTS  (NP),
		.LEN_BITS (LEN_BITS),
		.MAP      (1),
		.WR_PORTS ({{NG{1'b0}}, {NT{1'b1}}}),   // graphics ports do not write
		.CMD_STAGE(CMD_STAGE),
		.AGE_MAX  (AGE_MAX),
		.N_CHIPS  (N_CHIPS),
		.COL_BITS (COL_BITS),
		.T_RRD_PS (T_RRD_PS),
		.T_WR_PS  (T_WR_PS),
		.T_MRD_PS (T_MRD_PS),
		.INIT_REFS(INIT_REFS),
		.TCKO_SLOW_PS (TCKO_SLOW_PS),
		.TCKO_FAST_PS (TCKO_FAST_PS),
		.TSU_SLOW_PS  (TSU_SLOW_PS),
		.TH_SLOW_PS   (TH_SLOW_PS),
		.TSU_FAST_PS  (TSU_FAST_PS),
		.TH_FAST_PS   (TH_FAST_PS)
	) u_sdrc (
		.clk         (clk),
		.rst_n       (rst_n),
		.ready       (ready),

		.req         (p_req),
		.we          (p_we),
		.urgent      ({NP{1'b0}}),
		.addr        (p_addr),
		.len         (p_len),
		.wdata       (p_wdata),
		.wbe         (p_wbe),
		.port_ready  (p_ready),
		.rdata       (p_rdata),
		.rvalid      (p_rvalid),

		.sdram_ncs   (SDRAM_nCS),
		.sdram_nras  (SDRAM_nRAS),
		.sdram_ncas  (SDRAM_nCAS),
		.sdram_nwe   (SDRAM_nWE),
		.sdram_ba    (SDRAM_BA),
		.sdram_a     (SDRAM_A),
		.sdram_dqm   ({SDRAM_DQMH, SDRAM_DQML}),
		.sdram_dq    (SDRAM_DQ)
	);

	// --- pins sdrc does not drive ----------------------------------------------
	assign SDRAM_CLK = clk_ram;
	assign SDRAM_CKE = 1'b1;

endmodule
