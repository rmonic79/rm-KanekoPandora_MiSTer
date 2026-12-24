// SPDX-License-Identifier: GPL-3.0-or-later
/*  KanekoPandora_MiSTer — background tilemap renderer (1 or 2 layers, 16x16 tilemap scan rows)
    Author: Umberto Parisi (rmonic79)
    MAME get_tile_info / screen_update of the three drivers:
      djboy.cpp     64x32, code = vram[i] + ((attr&0xF)<<8) (+0x1000 if attr bit7), attr at +0x800
      hvyunit.cpp   32x32, code = vram[i] + ((attr&0xF)<<8), attr at +0x400
      airbustr.cpp  2 layers 32x32 (L0 opaque at C800/CC00, L1 transparent pen 0 at C000/C400),
                    gfx packed lsb, flip screen on both axes
    color = attr[7:4]. The per-game scroll offsets are computed by the top (x0 = tilemap x of
    screen pixel 0, yoff = y offset); this module only draws.
    GFX ROM: 8x8x4 row_2x2_group (msb or lsb), 128 bytes/tile.
    Per-scanline render into a double-buffered line buffer (17 tiles per layer: 16 + 1 for fine scroll).
    The fetch goes through the 32-bit background SDRAM port (rtl/kaneko/kp_sdram.sv).
*/

module kp_bg (
	input         clk,
	input         reset,

	// game configuration
	input         cols64,         // DJ Boy: 64-column tilemap (otherwise 32)
	input         code_ext,       // DJ Boy: attr bit7 = code bit12
	input         nib_lsb,        // Air Buster: even pixel in the low nibble
	input         two_layers,     // Air Buster: second pass (layer B, pen 0 transparent)
	input         flip,           // Air Buster: flip screen X+Y

	// timing: at line_start line prep_line is prepared, shown after the next line_start
	input         line_start,
	input   [8:0] prep_line,

	// layer A (opaque) and B (transparent): tilemap x of screen pixel 0, y offset,
	// VRAM bases of code and attr, pixel high bit (palette +256 for Air Buster layer 0)
	input   [9:0] x0_a,
	input   [8:0] yoff_a,
	input  [11:0] vbase_a,
	input  [11:0] abase_a,
	input         lbit_a,
	input   [9:0] x0_b,
	input   [8:0] yoff_b,
	input  [11:0] vbase_b,
	input  [11:0] abase_b,

	// videoram read port (BRAM in the top, 1 clk latency)
	output reg [11:0] vram_addr,
	input       [7:0] vram_q,

	// BG ROM fetch (kp_sdram_bridge, toggle protocol)
	output reg [23:0] rom_addr,
	output reg        rom_req,
	input      [31:0] rom_data,
	input             rom_valid,

	// display side
	input   [7:0] disp_x,
	output  [8:0] disp_pen        // {lbit, color[3:0], pen[3:0]}
);

// =========================================================================
// Line buffer 2×256×9
// =========================================================================
// Canonical M10K (doc 04): separate read/write per array, mux after the registers,
// no ce_pix gate on the lookup (doc 07). Single selector lb_sel:
// latched), read = disp_line (shown now): always opposite parity.
// ONE SINGLE selector lb_sel that toggles at line_start.
// Write into buffer lb_sel, read from the OPPOSITE buffer (~lb_sel) → write/read relation
// ALWAYS opposite by construction. The previous version used two distinct selectors
// (bline[0] write vs disp_line[0] read) whose parity was NOT guaranteed opposite at the
// edge of the window (render_y lookahead) → read and write on the SAME buffer on the
// first line → the edge column read the line being written (partial) → shifted 2px line
// at x=0. A single toggle removes the parity deduction.
(* ramstyle = "M10K,no_rw_check" *) reg [8:0] linebuf0 [0:255];
(* ramstyle = "M10K,no_rw_check" *) reg [8:0] linebuf1 [0:255];
reg [8:0] lb0_q, lb1_q;
reg       lb_we;
reg [7:0] lb_waddr;
reg [8:0] lb_wdata;
reg       lb_sel;   // toggles at line_start; write into buffer lb_sel, read from ~lb_sel

always @(posedge clk) if (lb_we & ~lb_sel) linebuf0[lb_waddr] <= lb_wdata;
always @(posedge clk) if (lb_we &  lb_sel) linebuf1[lb_waddr] <= lb_wdata;

reg lb_sel_d;
always @(posedge clk) lb0_q     <= linebuf0[disp_x];
always @(posedge clk) lb1_q     <= linebuf1[disp_x];
always @(posedge clk) lb_sel_d  <= lb_sel;
// read from the buffer OPPOSITE to the one being written (lb_sel): sel=0 writes buf0 → reads buf1
assign disp_pen = lb_sel_d ? lb0_q : lb1_q;

// =========================================================================
// Render FSM
// =========================================================================
localparam [3:0]
	B_IDLE   = 4'd0,
	B_CODE   = 4'd1,   // addr code out
	B_ATTR   = 4'd2,   // addr attr out
	B_LATCH  = 4'd3,   // code in, attr next clk
	B_FETCHL = 4'd4,
	B_WAITL  = 4'd5,
	B_WAITR  = 4'd6,
	B_DRAW   = 4'd7,
	B_SETUP  = 4'd8;   // y/x0 of the current layer

reg [3:0]  bstate;
reg        pass;          // 0 = layer A, 1 = layer B (two_layers only)
reg [8:0]  line_l;        // prep_line latched at line_start
reg [4:0]  tile_cnt;      // 0..16
reg [8:0]  y_bg;
reg [9:0]  x0;            // tilemap x of screen pixel 0
reg [5:0]  col;
reg [7:0]  code8;
reg [12:0] code;
reg [3:0]  color;
reg [31:0] row_l, row_r;
reg [4:0]  draw_i;

wire [3:0] row_in = y_bg[3:0];
wire [4:0] trow   = y_bg[8:4];
wire [3:0] fine   = x0[3:0];

wire [9:0]  x0_sel    = pass ? x0_b    : x0_a;
wire [8:0]  yoff_sel  = pass ? yoff_b  : yoff_a;
wire [11:0] vbase_sel = pass ? vbase_b : vbase_a;
wire [11:0] abase_sel = pass ? abase_b : abase_a;
wire        lbit_sel  = pass ? 1'b0    : lbit_a;

// tile index in VRAM (scan rows): 64 columns {row,col[5:0]}, 32 columns {row,col[4:0]}
function [11:0] tile_idx;
	input       c64;
	input [4:0] row;
	input [5:0] c;
	tile_idx = c64 ? {1'b0, row, c} : {2'b00, row, c[4:0]};
endfunction
wire [5:0] col_next = x0[9:4] + {1'd0, tile_cnt};

// screen x of pixel draw_i of tile tile_cnt: tile_cnt*16 - fine + draw_i
wire signed [9:0] draw_sx = {1'b0, tile_cnt, 4'd0} - {6'd0, fine} + {5'd0, draw_i[3:0]};

// ROM addr row subtile: code*128 + {row[3], side}*32 + row[2:0]*4
function [23:0] bg_row_addr;
	input [12:0] tcode;
	input [3:0]  row;
	input        side;
	bg_row_addr = {4'd0, tcode, 7'd0} | {14'd0, row[3], side, row[2:0], 2'd0};
endfunction

// packed msb (gfx_8x8x4_row_2x2_group_packed_msb): even pixel = high nibble;
// packed lsb (..._lsb, generic.cpp:161): even pixel = low nibble
function [3:0] pix4;
	input [31:0] d;
	input [2:0]  k;
	input        lsb;
	reg   [7:0] b;
	begin
		case (k[2:1])
			2'd0: b = d[7:0];
			2'd1: b = d[15:8];
			2'd2: b = d[23:16];
			2'd3: b = d[31:24];
		endcase
		pix4 = (k[0] ^ lsb) ? b[3:0] : b[7:4];
	end
endfunction

wire [3:0] draw_pen_w = draw_i[3] ? pix4(row_r, draw_i[2:0], nib_lsb) : pix4(row_l, draw_i[2:0], nib_lsb);

// lb_sel toggles on EVERY line_start: at that instant the buffer just written goes to the
// display and the next line is started in the other one. The line has a whole scanline
// (6144 clk) to be prepared, not just the hblank: needed by the 2 Air Buster layers.
// A single selector: write and read always on opposite buffers.
always @(posedge clk) begin
	if (reset) begin
		bstate  <= B_IDLE;
		rom_req <= 1'b0;
		lb_we   <= 1'b0;
		lb_sel  <= 1'b0;
		pass    <= 1'b0;
	end else begin
		lb_we <= 1'b0;
		if (line_start) lb_sel <= ~lb_sel;

		case (bstate)
			B_IDLE: begin
				if (line_start) begin
					line_l <= prep_line;
					pass   <= 1'b0;
					bstate <= B_SETUP;
				end
			end
			B_SETUP: begin
				// flip (airbustr.cpp: tilemap FLIPX|FLIPY around the 256x256 center):
				// tilemap row = yoff - screen row; in X the logical pixels x0+i go to 255-i
				y_bg     <= flip ? (yoff_sel - line_l) : (line_l + yoff_sel);
				x0       <= x0_sel;
				tile_cnt <= 5'd0;
				bstate   <= B_CODE;
			end
			B_CODE: begin
				col       <= col_next;
				vram_addr <= vbase_sel | tile_idx(cols64, trow, col_next);
				bstate    <= B_ATTR;
			end
			B_ATTR: begin
				vram_addr <= abase_sel | tile_idx(cols64, trow, col);
				bstate    <= B_LATCH;
			end
			B_LATCH: begin
				code8  <= vram_q;   // code byte (addr from B_CODE)
				bstate <= B_FETCHL;
			end
			B_FETCHL: begin
				// vram_q = attr (addr from B_ATTR)
				code     <= {code_ext & vram_q[7], vram_q[3:0], code8};
				color    <= vram_q[7:4];
				rom_addr <= bg_row_addr({code_ext & vram_q[7], vram_q[3:0], code8}, row_in, 1'b0);
				rom_req  <= ~rom_req;
				bstate   <= B_WAITL;
			end
			B_WAITL: if (rom_valid) begin
				row_l    <= rom_data;
				rom_addr <= bg_row_addr(code, row_in, 1'b1);
				rom_req  <= ~rom_req;
				bstate   <= B_WAITR;
			end
			B_WAITR: if (rom_valid) begin
				row_r  <= rom_data;
				draw_i <= 5'd0;
				bstate <= B_DRAW;
			end
			B_DRAW: begin
				// layer B: pen 0 transparent (airbustr.cpp set_transparent_pen(0))
				if (draw_sx >= 10'sd0 && draw_sx < 10'sd256 && (!pass || draw_pen_w != 4'd0)) begin
					lb_we    <= 1'b1;
					lb_waddr <= flip ? ~draw_sx[7:0] : draw_sx[7:0];
					lb_wdata <= {lbit_sel, color, draw_pen_w};
				end
				draw_i <= draw_i + 5'd1;
				if (draw_i == 5'd15) begin
					tile_cnt <= tile_cnt + 5'd1;
					if (tile_cnt != 5'd16)
						bstate <= B_CODE;
					else if (two_layers && !pass) begin
						pass   <= 1'b1;
						bstate <= B_SETUP;
					end else
						bstate <= B_IDLE;
				end
			end
			default: bstate <= B_IDLE;
		endcase
	end
end

endmodule
