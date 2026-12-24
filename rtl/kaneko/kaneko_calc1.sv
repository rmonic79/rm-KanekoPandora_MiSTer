// SPDX-License-Identifier: GPL-3.0-or-later
/*  KanekoPandora_MiSTer — Kaneko CALC1 (kaneko_hit type 0), Air Buster only
    Author: Umberto Parisi (rmonic79)
    From MAME reference/kaneko_hit.cpp:150-230 (type0_r/type0_w) + airbustr.cpp calc1_r/calc1_w:
      main Z80 EFE0-EFF5, offset 0x00-0x15. 16-bit chip: every byte write also goes
      into the RAM (devram) and the register receives {odd byte, even byte} of the RAM, so
      here a byte register for each of the 20 locations EFE0-EFF3 is enough.
      registers (offset/2): 0 x1p 1 x1s 2 y1p 3 y1s 4 x2p 5 x2s 6 y2p 7 y2s 8 mult_a 9 mult_b
      reads (offset/2): 2 = collision, 8 = product[31:16], 9 = product[15:0],
                          10 = random, everything else 0 (0 = watchdog). Odd byte = high.
    Written from scratch; behavioural reference: kaneko_hit of the MAME driver.
*/

module kaneko_calc1 (
	input            clk,
	input            we,          // byte write (already qualified with the CPU ce)
	input      [4:0] addr,        // offset within EFE0-EFF5
	input      [7:0] din,
	output reg [7:0] dout,        // 1 clk of latency, like the BRAMs

	// [SS-HOOK] savestate: 20 registers + random LFSR. ss_ld loads everything.
	output [175:0]   ss_out,
	input  [175:0]   ss_in,
	input            ss_ld
);

reg [7:0] r [0:19];
integer   si;
always @(posedge clk) begin
	if (ss_ld) begin
		for (si = 0; si < 20; si = si + 1) r[si] <= ss_in[si*8 +: 8];
	end else if (we && addr < 5'd20) r[addr] <= din;
end

wire [15:0] x1p    = {r[ 1], r[ 0]};
wire [15:0] x1s    = {r[ 3], r[ 2]};
wire [15:0] y1p    = {r[ 5], r[ 4]};
wire [15:0] y1s    = {r[ 7], r[ 6]};
wire [15:0] x2p    = {r[ 9], r[ 8]};
wire [15:0] x2s    = {r[11], r[10]};
wire [15:0] y2p    = {r[13], r[12]};
wire [15:0] y2s    = {r[15], r[14]};
wire [15:0] mult_a = {r[17], r[16]};
wire [15:0] mult_b = {r[19], r[18]};

// x12/y12/x21/y21 are int16_t in MAME: only the sign of the 16-bit difference matters
wire [15:0] x12 = x1p - (x2p + x2s);
wire [15:0] y12 = y1p - (y2p + y2s);
wire [15:0] x21 = (x1p + x1s) - x2p;
wire [15:0] y21 = (y1p + y1s) - y2p;
wire        overlap = x12[15] & y12[15] & ~x21[15] & ~y21[15];

// 0x0200/0x0400/0x0800 = x1p >,==,< x2p; 0x2000/0x4000/0x8000 = same on y; 0x0001 = overlap
wire [15:0] hit = {y1p < y2p, y1p == y2p, y1p > y2p, 1'b0,
                   x1p < x2p, x1p == x2p, x1p > x2p, 8'd0, overlap};

reg [31:0] prod;
always @(posedge clk) prod <= mult_a * mult_b;

// machine().rand(): any sequence is fine, free-running 16-bit LFSR
reg [15:0] rnd = 16'hACE1;
always @(posedge clk)
	if (ss_ld) rnd <= ss_in[175:160];
	else       rnd <= {rnd[14:0], rnd[15] ^ rnd[13] ^ rnd[12] ^ rnd[10]};

genvar gs;
generate for (gs = 0; gs < 20; gs = gs + 1) begin : g_ss
	assign ss_out[gs*8 +: 8] = r[gs];
end endgenerate
assign ss_out[175:160] = rnd;

reg [15:0] word;
always @* begin
	case (addr[4:1])
		4'd2:    word = hit;
		4'd8:    word = prod[31:16];
		4'd9:    word = prod[15:0];
		4'd10:   word = rnd;
		default: word = 16'd0;
	endcase
end

always @(posedge clk) dout <= addr[0] ? word[15:8] : word[7:0];

endmodule
