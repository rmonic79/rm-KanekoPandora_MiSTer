// SPDX-License-Identifier: GPL-3.0-or-later
/*  KanekoPandora_MiSTer — Kaneko PANDORA (PX79C480FP-3) sprite generator
    Author: Umberto Parisi (rmonic79)
    FRAMEBUFFER architecture, faithful to the real chip (kan_pand.cpp:203-211):
    the chip draws the ENTIRE frame into a 256x256 framebuffer, double-buffered at eof
    (vblank), then screen_update copies the buffer to the screen. NOT per-scanline.

    Why a framebuffer and not a per-scanline line buffer: relative chaining
    (byte3 bit2: x+=dx) accumulates while walking ALL 512 entries once per frame.
    A per-scanline renderer that rescans 512 entries on every line has no guaranteed
    time to complete the scanline under load → sprites broken into bands
    (verified: djboy.cpp draw() draws each sprite as a WHOLE 16x16 in one go).

    Framebuffer: 2x (256x256x8) in BRAM (rmRam_dp, M10K). Buffers A/B: one being
    written (renderer), one being read (display). Swap on vblank rising (eof).
    The renderer runs continuously on the buffer that is NOT displayed (it has ~1 frame of time).

    Spriteram 4KB (512 entries x 8 bytes, 8-bit CPU hookup with bitswap). Snapshot at vblank
    → shadow, to have coherent data while the CPU keeps writing.

    Sprite format (kan_pand.cpp:134-201): byte3 [7:4]pal [2]relative [1]Ysign [0]Xsign;
    byte4 X; byte5 Y; byte6 tile_lo; byte7 [7]flipx [6]flipy [5:0]tile_hi.
    tile = ((attr&0x3f)<<8)+byte6. Chaining: bit2? x+=dx,y+=dy : x=dx,y=dy.
    sx/sy = sext9(x&0x1ff). GFX 8x8x4 row_2x2_group_packed_msb (128 bytes/tile).
*/

module kaneko_pandora #(
	// [SS-HOOK] ssbus indices (-1 = chunk absent)
	parameter SS_IDX_SRAM = -1,
	parameter SS_IDX_FB0  = -1,
	parameter SS_IDX_FB1  = -1
) (
	input         clk,
	input         reset,

	// [SS-HOOK] savestate: CPU spriteram + the two framebuffers (needed for the Air Buster
	// trails, clear_bitmap off) + which buffer is being written.
	//   ss_hold    = DMA in progress: the renderer does not write and does not swap buffers
	//   ss_restart = end of DMA: the frame is redrawn from the spriteram (reloaded or not)
	input         ss_hold,
	input         ss_restart,
	output        ss_wr_buf,
	input         ss_wr_buf_in,
	input         ss_wr_buf_ld,
	ssbus_if.slave ss_sram,
	ssbus_if.slave ss_fb0,
	ssbus_if.slave ss_fb1,

	// CPU port (main Z80: B000-BFFF DJ Boy, C000-CFFF Heavy Unit / Air Buster)
	input         cpu_cs,
	input         cpu_we,
	input  [11:0] cpu_addr,
	input   [7:0] cpu_din,
	output  [7:0] cpu_dout,

	// chip controls (kan_pand.h flip_screen_set / set_clear_bitmap), sampled at eof.
	// Only Air Buster drives them (sub port 00 bit4/bit5); DJ Boy and Heavy Unit: 0 / 1.
	input         flip_screen,
	input         clear_bitmap,

	// timing
	input         vblank_in,      // rising = eof: swap buffer + snapshot spriteram

	// sprite ROM fetch (kp_sdram_bridge, toggle protocol)
	output reg [23:0] rom_addr,
	output reg        rom_req,
	input      [31:0] rom_data,
	input             rom_valid,

	// display side (framebuffer read)
	input   [7:0] disp_x,         // 0..255
	input   [7:0] disp_y,         // 0..255 (current screen line, not lookahead)
	output  [7:0] disp_pen        // {pal[3:0], pen[3:0]}, pen 0 = transparent
);

// =========================================================================
// spriteram 4KB (CPU) + shadow (renderer). Bitswap hookup 8-bit.
// =========================================================================
wire [11:0] cpu_addr_int = {cpu_addr[11], cpu_addr[7:0], cpu_addr[10:8]};

// =========================================================================
// single DUAL-PORT 4KB spriteram. Port A = CPU (r/w), Port B = renderer (read).
// The CPU ALWAYS sees its own writes (a single buffer, no swap → memtest passes).
// The renderer reads the same RAM through the 2nd port, directly (no 4096-clk copy
// to shadow, which was not atomic). A double buffer on the CPU side broke boot:
// the CPU wrote one buffer and the swap at vblank made it read back the other → memtest fail.
// =========================================================================
// real spriteram (u_sram): CPU r/w on port A, copy-read on port B. The CPU always sees it.
wire [7:0] cpu_dout_w;
reg  [11:0] copy_addr;       // copy read address (spriteram port B)
wire [7:0]  sram_copy_q;
// [SS-HOOK] adaptor on the CPU port: with ssbus idle everything passes through unchanged
wire        sram_we_o;
wire [11:0] sram_addr_o;
wire  [7:0] sram_din_o;
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(12), .SS_IDX(SS_IDX_SRAM)) u_ss_sram (
	.clk(clk),
	.wren_in(cpu_cs & cpu_we), .addr_in(cpu_addr_int), .wdata_in(cpu_din),
	.wren_out(sram_we_o), .addr_out(sram_addr_o), .wdata_out(sram_din_o),
	.q_in(cpu_dout_w),
	.ssbus(ss_sram)
);
rmRam_dp #(.AW(12), .DW(8)) u_sram (
	.clk_a  (clk),
	.addr_a (sram_addr_o),
	.din_a  (sram_din_o),
	.we_a   (sram_we_o),
	.dout_a (cpu_dout_w),
	.clk_b  (clk),
	.addr_b (copy_addr),
	.din_b  (8'd0),
	.we_b   (1'b0),
	.dout_b (sram_copy_q)
);
assign cpu_dout = cpu_dout_w;

// SEPARATE shadow (u_shadow): copy-write on port A, renderer-read on port B.
// The spriteram→shadow copy happens at vblank (CPU quiescent on the spriteram: it writes
// the sprites in the IRQ at scanline 64, disasm 0cec ld de,$BBB0/ldir, far from vblank)
// → ATOMIC snapshot. The renderer reads the shadow, STABLE for the whole frame → no
// tearing. RAM separate from u_sram → copy and render do not share ports (the old
// glitch: copy+render on the same port B of the single spriteram). BRAM is plentiful.
reg [11:0] shadow_raddr;      // renderer read address
wire [7:0] shadow_q;
reg [11:0] shadow_waddr;
reg  [7:0] shadow_wdata;
reg        shadow_we;
rmRam_dp #(.AW(12), .DW(8)) u_shadow (
	.clk_a  (clk),
	.addr_a (shadow_waddr),
	.din_a  (shadow_wdata),
	.we_a   (shadow_we),
	.dout_a (),
	.clk_b  (clk),
	.addr_b (shadow_raddr),
	.din_b  (8'd0),
	.we_b   (1'b0),
	.dout_b (shadow_q)
);

// =========================================================================
// vblank edge + buffer swap
// =========================================================================
reg vblank_d;
always @(posedge clk) vblank_d <= vblank_in;
wire vblank_rise = vblank_in & ~vblank_d;

reg wr_buf;   // FRAMEBUFFER being WRITTEN (renderer). The display reads ~wr_buf.
// (swap logic further down, after the FSM state declarations)

// =========================================================================
// Framebuffer 2x 256x256x8 (rmRam_dp, M10K). Port A = renderer (write+clear),
// Port B = display (read). The display reads the buffer NOT being written (~wr_buf).
// =========================================================================
reg  [15:0] fb_waddr;
reg  [ 7:0] fb_wdata;
reg         fb_we;
wire [15:0] fb_raddr = {disp_y, disp_x};
wire [ 7:0] fb0_q, fb1_q;

// writes go to buffer wr_buf; reads come from buffer ~wr_buf (display).
// [SS-HOOK] adaptor on port A (renderer), which now also reads back (q_a) for the save.
// During the DMA (ss_hold) the renderer does not write: the saved/loaded content stays as is.
wire [7:0]  fb0_qa, fb1_qa;
wire        fb0_we_o, fb1_we_o;
wire [15:0] fb0_addr_o, fb1_addr_o;
wire  [7:0] fb0_din_o, fb1_din_o;
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(16), .SS_IDX(SS_IDX_FB0)) u_ss_fb0 (
	.clk(clk),
	.wren_in(fb_we & ~ss_hold & (wr_buf==1'b0)), .addr_in(fb_waddr), .wdata_in(fb_wdata),
	.wren_out(fb0_we_o), .addr_out(fb0_addr_o), .wdata_out(fb0_din_o),
	.q_in(fb0_qa),
	.ssbus(ss_fb0)
);
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(16), .SS_IDX(SS_IDX_FB1)) u_ss_fb1 (
	.clk(clk),
	.wren_in(fb_we & ~ss_hold & (wr_buf==1'b1)), .addr_in(fb_waddr), .wdata_in(fb_wdata),
	.wren_out(fb1_we_o), .addr_out(fb1_addr_o), .wdata_out(fb1_din_o),
	.q_in(fb1_qa),
	.ssbus(ss_fb1)
);
rmRam_dp #(.AW(16), .DW(8)) u_fb0 (
	.clk_a  (clk),
	.addr_a (fb0_addr_o),
	.din_a  (fb0_din_o),
	.we_a   (fb0_we_o),
	.dout_a (fb0_qa),
	.clk_b  (clk),
	.addr_b (fb_raddr),
	.din_b  (8'd0),
	.we_b   (1'b0),
	.dout_b (fb0_q)
);
rmRam_dp #(.AW(16), .DW(8)) u_fb1 (
	.clk_a  (clk),
	.addr_a (fb1_addr_o),
	.din_a  (fb1_din_o),
	.we_a   (fb1_we_o),
	.dout_a (fb1_qa),
	.clk_b  (clk),
	.addr_b (fb_raddr),
	.din_b  (8'd0),
	.we_b   (1'b0),
	.dout_b (fb1_q)
);
reg wr_buf_d;
always @(posedge clk) wr_buf_d <= wr_buf;
assign disp_pen = wr_buf_d ? fb0_q : fb1_q;   // display reads ~wr_buf (with 1 clk of BRAM latency)

// =========================================================================
// Render FSM: continuous cycle. At the start of each cycle (after the swap) it does:
//   1) spriteram → shadow snapshot (4096 bytes)
//   2) CLEAR of buffer wr_buf (65536 bytes = all transparent, pen 0)
//   3) scan of 512 entries: chaining, each visible sprite is drawn as a whole 16x16
// It has ~1 full frame of clk (>1.5M) to complete → no per-scanline overflow.
// =========================================================================
localparam [3:0]
	S_IDLE   = 4'd0,
	S_COPY   = 4'd1,   // spriteram → shadow (atomic snapshot at vblank)
	S_CLEAR  = 4'd2,   // framebuffer wr_buf -> 0
	S_RD3    = 4'd3,
	S_RD4    = 4'd4,
	S_RD5    = 4'd5,
	S_RD6    = 4'd6,
	S_EVAL   = 4'd7,   // chaining + latch attr
	S_ROWSET = 4'd8,   // set sprite row, fetch left subtile
	S_WAIT_L = 4'd9,
	S_WAIT_R = 4'd10,
	S_DRAW   = 4'd11;

reg [3:0]  st;
reg [12:0] copy_cnt;
reg [16:0] clr_cnt;
reg [8:0]  entry;          // 0..511
reg [7:0]  b3, b4, b5, b6, b7;
reg [15:0] acc_x, acc_y;   // full-precision chaining accumulators (like the MAME int)
// current sprite
reg signed [9:0] spr_sx, spr_sy;
reg [3:0]  spr_pal;
reg        spr_flipx, spr_flipy;
reg [13:0] spr_tile;
reg [3:0]  spr_row;        // row 0..15 of the sprite in progress
reg [31:0] row_l, row_r;
reg [4:0]  draw_i;         // 0..15 column

wire vblank_start = vblank_rise;

// Framebuffer swap ONLY if the frame render is COMPLETE (st == S_IDLE).
// Previously the swap was unconditional on every vblank: if the render had not finished,
// the renderer kept writing into the buffer that had just become the DISPLAYED one
// (on-screen corruption) and an incomplete buffer was shown → many sprite glitches.
// Now: render not finished = no swap, the display repeats the previous (complete)
// frame and the renderer finishes undisturbed. Frame drop instead of garbage.
always @(posedge clk) begin
	if (reset)                                         wr_buf <= 1'b0;
	else if (ss_wr_buf_ld)                             wr_buf <= ss_wr_buf_in;   // [SS-HOOK]
	else if (vblank_rise && (st == S_IDLE) && !ss_hold) wr_buf <= ~wr_buf;
end
assign ss_wr_buf = wr_buf;

// chaining (kan_pand.cpp:155-177). CRITICAL: in MAME `x`/`y` are INT ACCUMULATORS
// with no mask during accumulation (x += dx); the `& 0x1ff` mask + sext is
// applied ONLY to the final coordinate sx=sext(x&0x1ff,9), NOT to the accumulator.
// Previous BUG: a 9-bit acc wrapped on every sprite → relative chaining after
// N sprites ended at wrong X/Y → sprites scattered across the screen. Now the acc is 16 bits
// (wide), 9-bit mask + sext only for the write coordinate.
wire [8:0]  dx9   = {b3[0], b4};
wire [8:0]  dy9   = {b3[1], b5};
wire [15:0] new_x = b3[2] ? (acc_x + {7'd0, dx9}) : {7'd0, dx9};
wire [15:0] new_y = b3[2] ? (acc_y + {7'd0, dy9}) : {7'd0, dy9};
// flip screen (kan_pand.cpp:180-186): sx = 240 - x, sy = 240 - y, flipx/flipy inverted,
// applied to the accumulated coordinate BEFORE the 0x1ff mask
reg         flip_l, clear_l;   // flip/clear sampled at eof, fixed for the whole render
wire [15:0] fin_x = flip_l ? (16'd240 - new_x) : new_x;
wire [15:0] fin_y = flip_l ? (16'd240 - new_y) : new_y;
// sx = sext(x & 0x1ff, 9): bit8 of the low 9 bits = sign
wire signed [9:0] sx_s = {fin_x[8], fin_x[8:0]};
wire signed [9:0] sy_s = {fin_y[8], fin_y[8:0]};

// ROM addr: tile*128 + {row[3],side}*... (row_2x2_group_packed_msb)
function [23:0] row_addr;
	input [13:0] tile;
	input [3:0]  row;
	input        side;   // 0=left, 1=right
	row_addr = {3'd0, tile, 7'd0} | {14'd0, row[3], side, row[2:0], 2'd0};
endfunction

function [3:0] pix4;
	input [31:0] d;
	input [2:0]  k;
	reg   [7:0] b;
	begin
		case (k[2:1])
			2'd0: b = d[7:0];
			2'd1: b = d[15:8];
			2'd2: b = d[23:16];
			2'd3: b = d[31:24];
		endcase
		pix4 = k[0] ? b[3:0] : b[7:4];
	end
endfunction

// effective row after flipy, column after flipx
wire [3:0] eff_row = spr_flipy ? (4'd15 - spr_row) : spr_row;
wire [3:0] draw_k  = spr_flipx ? (4'd15 - draw_i[3:0]) : draw_i[3:0];
wire [3:0] draw_pen = draw_k[3] ? pix4(row_r, draw_k[2:0]) : pix4(row_l, draw_k[2:0]);
wire signed [9:0] px_screen = spr_sx + {6'd0, draw_i[3:0]};
wire signed [9:0] py_screen = spr_sy + {6'd0, spr_row};
wire px_vis = (px_screen >= 0) && (px_screen < 256);
wire py_vis = (py_screen >= 0) && (py_screen < 256);

wire [8:0] entry_nx = entry + 9'd1;
wire       entries_done = (entry == 9'd511);

// Early-out: sprite entirely off screen (span sx..sx+15, sy..sy+15).
// The chaining (acc_x/acc_y) has already been updated in S_EVAL, so skipping
// fetch+draw does NOT alter the relative chain. Without this, EVERY entry cost
// 16 rows x (2 SDRAM fetches + 16 draws) even when invisible → 512x16x(2L+16) clk
// fixed: with SDRAM latency under contention with the BG the render OVERRUNS the frame.
wire spr_offscreen = (spr_sy >=  10'sd256) || (spr_sy <= -10'sd16)
                  || (spr_sx >=  10'sd256) || (spr_sx <= -10'sd16);

always @(posedge clk) begin
	if (reset) begin
		st        <= S_IDLE;
		rom_req   <= 1'b0;
		fb_we     <= 1'b0;
		shadow_we <= 1'b0;
	end else if (ss_restart) begin
		// [SS-HOOK] end of savestate DMA: restart from scratch as at an eof (copy,
		// clear if enabled, render). The render in progress and the one skipped during the
		// DMA do not matter: the frame ready at the next vblank is the correct one.
		// A ROM request still in flight returns during the copy and is ignored.
		fb_we     <= 1'b0;
		shadow_we <= 1'b0;
		copy_cnt  <= 13'd0;
		copy_addr <= 12'd0;
		flip_l    <= flip_screen;
		clear_l   <= clear_bitmap;
		st        <= S_COPY;
	end else begin
		fb_we     <= 1'b0;
		shadow_we <= 1'b0;

		case (st)
			// at vblank: ATOMIC spriteram→shadow snapshot (CPU quiescent on the
			// spriteram during vblank). Then framebuffer clear + render from the stable shadow.
			S_IDLE: if (vblank_start) begin
				copy_cnt  <= 13'd0;
				copy_addr <= 12'd0;
				flip_l    <= flip_screen;
				clear_l   <= clear_bitmap;
				st        <= S_COPY;
			end

			// copy spriteram (port B) → shadow (port A). sram_copy_q has 1 clk of latency.
			S_COPY: begin
				copy_cnt  <= copy_cnt + 13'd1;
				copy_addr <= copy_addr + 12'd1;
				if (copy_cnt != 13'd0) begin
					shadow_we    <= 1'b1;
					shadow_waddr <= copy_cnt[11:0] - 12'd1;
					shadow_wdata <= sram_copy_q;
				end
				if (copy_cnt == 13'd4096) begin
					clr_cnt <= 17'd0;
					if (clear_l) st <= S_CLEAR;
					else begin
						// set_clear_bitmap(0) (Air Buster, trails at the end of a level): no clear,
						// drawing goes over the buffer that holds the frame from 2 eofs ago,
						// exactly like m_sprites_bitmap[m_buffer] in kan_pand.cpp:204-211
						entry        <= 9'd0;
						acc_x        <= 16'd0;
						acc_y        <= 16'd0;
						shadow_raddr <= {9'd0, 3'd3};
						st           <= S_RD3;
					end
				end
			end

			// clear framebuffer wr_buf (65536 bytes)
			S_CLEAR: begin
				fb_we    <= 1'b1;
				fb_waddr <= clr_cnt[15:0];
				fb_wdata <= 8'd0;
				clr_cnt  <= clr_cnt + 17'd1;
				if (clr_cnt == 17'd65535) begin
					entry        <= 9'd0;
					acc_x        <= 16'd0;
					acc_y        <= 16'd0;
					shadow_raddr <= {9'd0, 3'd3};   // entry0 byte3
					st           <= S_RD3;
				end
			end

			// read 5 entry bytes (1-clk BRAM pipeline)
			S_RD3: begin shadow_raddr <= {entry, 3'd4}; st <= S_RD4; end
			S_RD4: begin b3 <= shadow_q; shadow_raddr <= {entry, 3'd5}; st <= S_RD5; end
			S_RD5: begin b4 <= shadow_q; shadow_raddr <= {entry, 3'd6}; st <= S_RD6; end
			S_RD6: begin b5 <= shadow_q; shadow_raddr <= {entry, 3'd7}; st <= S_EVAL; end
			S_EVAL: begin
				b6    <= shadow_q;   // byte6 (tile lo) — shadow_q here = byte6
				// shadow_q is now byte6; byte7 arrives on the next clk. Latch chaining now.
				acc_x <= new_x;
				acc_y <= new_y;
				spr_sx  <= sx_s;
				spr_sy  <= sy_s;
				spr_pal <= b3[7:4];
				st      <= S_ROWSET;
			end
			S_ROWSET: begin
				// shadow_q now = byte7 (attr)
				b7        <= shadow_q;
				spr_flipx <= shadow_q[7] ^ flip_l;
				spr_flipy <= shadow_q[6] ^ flip_l;
				spr_tile  <= {shadow_q[5:0], b6};
				spr_row   <= 4'd0;
				if (spr_offscreen) begin
					// entirely off screen: skip fetch+draw, next entry
					if (entries_done) st <= S_IDLE;
					else begin
						entry        <= entry_nx;
						shadow_raddr <= {entry_nx, 3'd3};
						st           <= S_RD3;
					end
				end else begin
					// fetch first row of the left subtile
					rom_addr  <= row_addr({shadow_q[5:0], b6},
					                      (shadow_q[6] ^ flip_l) ? 4'd15 : 4'd0, 1'b0);
					rom_req   <= ~rom_req;
					st        <= S_WAIT_L;
				end
			end
			S_WAIT_L: if (rom_valid) begin
				row_l    <= rom_data;
				rom_addr <= row_addr(spr_tile, eff_row, 1'b1);
				rom_req  <= ~rom_req;
				st       <= S_WAIT_R;
			end
			S_WAIT_R: if (rom_valid) begin
				row_r  <= rom_data;
				draw_i <= 5'd0;
				st     <= S_DRAW;
			end
			S_DRAW: begin
				if (draw_pen != 4'd0 && px_vis && py_vis) begin
					fb_we    <= 1'b1;
					fb_waddr <= {py_screen[7:0], px_screen[7:0]};
					fb_wdata <= {spr_pal, draw_pen};
				end
				draw_i <= draw_i + 5'd1;
				if (draw_i == 5'd15) begin
					// row finished: next row of the sprite, or next sprite
					if (spr_row == 4'd15) begin
						// sprite finished → next entry
						if (entries_done) st <= S_IDLE;
						else begin
							entry        <= entry_nx;
							shadow_raddr <= {entry_nx, 3'd3};
							st           <= S_RD3;
						end
					end else begin
						spr_row  <= spr_row + 4'd1;
						rom_addr <= row_addr(spr_tile,
						               spr_flipy ? (4'd15 - (spr_row + 4'd1)) : (spr_row + 4'd1),
						               1'b0);
						rom_req  <= ~rom_req;
						st       <= S_WAIT_L;
					end
				end
			end
			default: st <= S_IDLE;
		endcase
	end
end

endmodule
