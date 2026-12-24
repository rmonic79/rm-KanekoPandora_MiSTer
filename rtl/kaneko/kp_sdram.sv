// SPDX-License-Identifier: GPL-3.0-or-later
/*  KanekoPandora_MiSTer — the SDRAM on sdrc (rmSdram, rm_module/rmSdram 675e809), native ports.
    Author: Umberto Parisi (rmonic79)

    port 0  sprite ROM (PANDORA)  read of 2 halfwords: data32 = {halfword@addr+2, halfword@addr}
    port 1  BG tiles ROM          read of 2 halfwords, same format
    port 2  download              write: one halfword per ioctl write, byte enables for its half

    Map: sdrc MAP 0, one chip, 9 column bits (runs on every MiSTer SDRAM board, author's
    decision 24/12/2026): bank = h[23:22], row = h[21:9], column = h[8:0] (h = halfword address).
      bank 0  sprite ROM 2 MB   ioctl 0x100000-0x2FFFFF   h = {2'd0, 1'b0, byte[21:1]}
      bank 1  BG ROM     1 MB   ioctl 0x300000-0x3FFFFF   h = {2'd1, 2'b0, byte[20:1]}
    One bank per stream, as before (ba0 / ba1): neither of the two closes the other's open row.

    Towards the game the protocol is the same as before: the request is a level change of *_req
    (toggle), the response a pulse of *_valid with the 32 bits. One read at a time per stream; a toggle
    that arrives while the previous read is in progress stays pending (it is not lost).
    During the download the readers stay idle; the download waits for 'ready' (end of power-up).

    sdrc parameters: the standard rmSdram values at 48 MHz:
    SDRAM_CLK from a second 48 MHz PLL output shifted by half a period (10417 ps, rtl/pll),
    pin delays measured on a reference netlist (rmSdram README, sect. 8), CMD_STAGE 0 at 48 MHz,
    W9825G6KH timings in cycles (T_RRD / T_WR / T_MRD = 2 clk, 8 refreshes at power-up).
*/
module kp_sdram #(
	parameter int CLK_KHZ = 48000
) (
	input         clk,
	input         rst,              // high: sdrc in reset (PLL not locked)
	output        ready,            // SDRAM power-up finished

	// download from the HPS
	input         ioctl_download,
	input         ioctl_wr,
	input  [26:0] ioctl_addr,
	input  [15:0] ioctl_dout,
	input  [15:0] ioctl_index,
	output        ioctl_wait,

	// sprite ROM (PANDORA)
	input  [23:0] spr_byte_addr,
	input         spr_req,          // toggle
	output [31:0] spr_data,
	output reg    spr_valid,

	// BG tiles ROM
	input  [23:0] bg_byte_addr,
	input         bg_req,           // toggle
	output [31:0] bg_data,
	output reg    bg_valid,

	// SDRAM pins (SDRAM_CLK and SDRAM_CKE in the top)
	output [12:0] SDRAM_A,
	output  [1:0] SDRAM_BA,
	inout  [15:0] SDRAM_DQ,
	output        SDRAM_DQML,
	output        SDRAM_DQMH,
	output        SDRAM_nCS,
	output        SDRAM_nCAS,
	output        SDRAM_nRAS,
	output        SDRAM_nWE
);

localparam int NP = 3;
localparam int LB = 2;              // reads of 1..3 halfwords

wire [NP-1:0]      p_req, p_we, p_ready, p_rvalid;
wire [NP*26-1:0]   p_addr;
wire [NP*LB-1:0]   p_len;
wire [NP*32-1:0]   p_wdata;
wire [NP*4-1:0]    p_wbe;
wire [15:0]        p_rdata;

sdrc #(
	.CLK_KHZ      (CLK_KHZ),
	.N_PORTS      (NP),
	.LEN_BITS     (LB),
	.MAP          (0),
	.N_CHIPS      (1),
	.COL_BITS     (9),
	.T_RRD_PS     (41666),
	.T_WR_PS      (41666),
	.T_MRD_PS     (41666),
	.INIT_REFS    (8),
	.CMD_STAGE    (0),
	.TCKO_SLOW_PS (13864),
	.TCKO_FAST_PS (6809),
	.TSU_SLOW_PS  (-5743),
	.TH_SLOW_PS   (8036),
	.TSU_FAST_PS  (-2384),
	.TH_FAST_PS   (3934),
	.RD_PORTS     (3'b011),
	.WR_PORTS     (3'b100)
) u_sdrc (
	.clk        (clk),
	.rst_n      (~rst),
	.ready      (ready),
	.req        (p_req),
	.we         (p_we),
	.urgent     ({NP{1'b0}}),
	.addr       (p_addr),
	.len        (p_len),
	.wdata      (p_wdata),
	.wbe        (p_wbe),
	.port_ready (p_ready),
	.rdata      (p_rdata),
	.rvalid     (p_rvalid),
	.sdram_ncs  (SDRAM_nCS),
	.sdram_nras (SDRAM_nRAS),
	.sdram_ncas (SDRAM_nCAS),
	.sdram_nwe  (SDRAM_nWE),
	.sdram_ba   (SDRAM_BA),
	.sdram_a    (SDRAM_A),
	.sdram_dqm  ({SDRAM_DQMH, SDRAM_DQML}),
	.sdram_dq   (SDRAM_DQ)
);

// =========================================================================
// Readers (ports 0 and 1): one read of 2 halfwords per toggle
// =========================================================================
reg         spr_busy, spr_rq, spr_seen, spr_half;
reg  [25:0] spr_h;
reg  [15:0] spr_lo, spr_hi;
reg         bg_busy, bg_rq, bg_seen, bg_half;
reg  [25:0] bg_h;
reg  [15:0] bg_lo, bg_hi;

always @(posedge clk) begin
	if (rst || ioctl_download) begin
		spr_busy  <= 1'b0;
		spr_rq    <= 1'b0;
		spr_half  <= 1'b0;
		spr_valid <= 1'b0;
		spr_seen  <= spr_req;
	end else begin
		spr_valid <= 1'b0;
		if (!spr_busy && (spr_req != spr_seen)) begin
			spr_seen <= spr_req;
			spr_h    <= {2'b00, 2'd0, 1'b0, spr_byte_addr[21:1]};
			spr_rq   <= 1'b1;
			spr_busy <= 1'b1;
			spr_half <= 1'b0;
		end
		if (spr_rq && p_ready[0]) spr_rq <= 1'b0;
		if (p_rvalid[0]) begin
			if (!spr_half) begin
				spr_lo   <= p_rdata;
				spr_half <= 1'b1;
			end else begin
				spr_hi    <= p_rdata;
				spr_valid <= 1'b1;
				spr_busy  <= 1'b0;
			end
		end
	end
end

always @(posedge clk) begin
	if (rst || ioctl_download) begin
		bg_busy  <= 1'b0;
		bg_rq    <= 1'b0;
		bg_half  <= 1'b0;
		bg_valid <= 1'b0;
		bg_seen  <= bg_req;
	end else begin
		bg_valid <= 1'b0;
		if (!bg_busy && (bg_req != bg_seen)) begin
			bg_seen <= bg_req;
			bg_h    <= {2'b00, 2'd1, 2'b00, bg_byte_addr[20:1]};
			bg_rq   <= 1'b1;
			bg_busy <= 1'b1;
			bg_half <= 1'b0;
		end
		if (bg_rq && p_ready[1]) bg_rq <= 1'b0;
		if (p_rvalid[1]) begin
			if (!bg_half) begin
				bg_lo   <= p_rdata;
				bg_half <= 1'b1;
			end else begin
				bg_hi    <= p_rdata;
				bg_valid <= 1'b1;
				bg_busy  <= 1'b0;
			end
		end
	end
end

assign spr_data = {spr_hi, spr_lo};
assign bg_data  = {bg_hi, bg_lo};

// =========================================================================
// Download (port 2): one halfword per ioctl write
// =========================================================================
reg         dl_rq;
reg  [25:0] dl_h;
reg  [15:0] dl_d;

wire dl_spr = (ioctl_addr >= 27'h100000) && (ioctl_addr < 27'h300000);
wire dl_bg  = (ioctl_addr >= 27'h300000) && (ioctl_addr < 27'h400000);
wire [26:0] dl_off_spr = ioctl_addr - 27'h100000;
wire [26:0] dl_off_bg  = ioctl_addr - 27'h300000;

always @(posedge clk) begin
	if (rst) begin
		dl_rq <= 1'b0;
	end else begin
		if (ioctl_wr && ioctl_download && ioctl_index == 16'd0 && (dl_spr || dl_bg) && !dl_rq) begin
			dl_h  <= dl_spr ? {2'b00, 2'd0, 1'b0, dl_off_spr[21:1]} : {2'b00, 2'd1, 2'b00, dl_off_bg[20:1]};
			dl_d  <= ioctl_dout;
			dl_rq <= 1'b1;
		end
		if (dl_rq && p_ready[2]) dl_rq <= 1'b0;
	end
end

assign ioctl_wait = dl_rq | (ioctl_download & ~ready);

// =========================================================================
// sdrc port vectors
// =========================================================================
assign p_req   = {dl_rq, bg_rq, spr_rq};
assign p_we    = 3'b100;
assign p_addr  = {{dl_h[25:1], 1'b0}, bg_h, spr_h};
assign p_len   = {2'd0, 2'd2, 2'd2};
assign p_wdata = {{dl_d, dl_d}, 32'd0, 32'd0};
assign p_wbe   = {(dl_h[0] ? 4'b1100 : 4'b0011), 4'd0, 4'd0};

endmodule
