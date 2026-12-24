// SPDX-License-Identifier: GPL-3.0-or-later
/*  This file is part of rmKanekoPandora_MiSTer.
    GPL-3.
    Author: Umberto Parisi (rmonic79)
*/

// pause_overlay.sv — standalone pause overlay.
//   - pause=0: video passes through unchanged (pure combinational, no shift on the path).
//   - pause=1: dimmed video (>>1) + 48x48 logo at the centre of the screen.
//
// Decoupled: reads only pause + render_x/y + RGB video. Does not touch the
// rest of the video pipeline, no registers on the video path, no HS/VS shift.
//
// BRAM 2304x2 (1 M10K) with a 1-ck read-ahead on render_x+1 to align q
// with the current video pixel.

module pause_overlay (
	input  wire        clk,
	input  wire        pause,
	input  wire        clean,    // OSD overlay bypass (no logo, no text)
	input  wire        vblank,   // external vblank pulse for the scroll tick

	input  wire [9:0]  render_x,
	input  wire [8:0]  render_y,

	input  wire [7:0]  rgb_r_in,
	input  wire [7:0]  rgb_g_in,
	input  wire [7:0]  rgb_b_in,

	output wire [7:0]  rgb_r_out,
	output wire [7:0]  rgb_g_out,
	output wire [7:0]  rgb_b_out
);

// Effective overlay: pause active but clean disabled.
wire overlay_on = pause & ~clean;

// VBlank pulse: rising edge of the external vblank signal (frame boundary).
reg vblank_d;
always @(posedge clk) vblank_d <= vblank;
wire vblank_pulse = vblank & ~vblank_d;

// =====================================================================
// Logo placement: 48x48 source, SCALE 2x → 96x96, centred.
// Centred on the visible area of the screen (below).
// Top-left logo = (LOGO_X, LOGO_Y) = (80, 81).
// =====================================================================
// Visible area of this core: x 0..255, render_y 17..240 (vcnt 16..239, render_y = vcnt+1).
localparam [9:0] LOGO_X    = 10'd80;    // (256-96)/2 = 80
localparam [8:0] LOGO_Y    = 9'd81;     // 17 + (224-96)/2 = 81
localparam [9:0] LOGO_XEND = LOGO_X + 10'd96;
localparam [8:0] LOGO_YEND = LOGO_Y + 9'd96;

// Read-ahead: the current pixel needs the address on the previous ck.
wire [9:0] x_ahead = render_x + 10'd1;
wire [9:0] dx10    = x_ahead - LOGO_X;
wire [9:0] dy10    = {1'b0, render_y} - {1'b0, LOGO_Y};

wire in_logo_ahead = overlay_on &&
	(x_ahead   >= LOGO_X) && (x_ahead   < LOGO_XEND) &&
	(render_y  >= LOGO_Y) && (render_y  < LOGO_YEND);

// SCALE 2x: dx/2, dy/2 (48x48 source drawn over 96x96)
wire [5:0] dx = dx10[6:1];
wire [5:0] dy = dy10[6:1];
// addr = dy*48 + dx = (dy<<5) + (dy<<4) + dx, max=47*48+47=2303
wire [11:0] logo_addr = {1'b0, dy, 5'd0} + {2'b0, dy, 4'd0} + {6'd0, dx};

// =====================================================================
// Logo BRAM 2304x2 initialised from logo/logo.mem
// =====================================================================
reg [1:0] logo_rom [0:2303] /* synthesis ramstyle = "M10K" */;
initial $readmemb("logo/logo.mem", logo_rom);
reg [1:0] logo_pix;
reg       in_logo_now;
always @(posedge clk) begin
	logo_pix    <= logo_rom[logo_addr];
	in_logo_now <= in_logo_ahead;
end

// Logo palette: pal0=black (transparent), pal1=magenta, pal2=cyan, pal3=white
reg [7:0] lr, lg, lb;
always @(*) case (logo_pix)
	2'd0: {lr, lg, lb} = 24'h000000;
	2'd1: {lr, lg, lb} = 24'hFF00FF;
	2'd2: {lr, lg, lb} = 24'h00E6E4;
	2'd3: {lr, lg, lb} = 24'hFFFFFF;
endcase

// Logo always opaque (including pal0=black).
wire logo_opaque = 1'b1;

// =====================================================================
// Header "SUPPORTERS" — top, centred. 10 chars × 8 = 80 px.
// Screen 256 → ORIGIN_X = (256-80)/2 = 88. Header+gap+list block = 8+8+192 = 208 of 224: margin 8.
// =====================================================================
wire       header_on;
wire [1:0] header_tier;
pause_text #(
	.W_CHARS      (10),
	.H_CHARS      (1),
	.MSG_ROWS     (1),
	.ORIGIN_X     (10'd88),    // (256-80)/2 = 88
	.ORIGIN_Y     (9'd25),     // 17 + 8 px margin
	.SCROLL_EN    (0),
	.FONT_FILE    ("logo/font_darius.hex"),
	.MSG_FILE     ("logo/header.mem")
) u_header (
	.clk          (clk),
	.active       (overlay_on),
	.vblank_pulse (vblank_pulse),
	.render_x     (render_x),
	.render_y     (render_y),
	.font_addr_o  (font_addr_a),
	.font_row_i   (font_row_a),
	.pixel_on     (header_on),
	.pixel_tier   (header_tier)
);

// =====================================================================
// Patron scroll — central area. 30 chars × 8 = 240 px.
// Screen 256 → ORIGIN_X = (256-240)/2 = 8. 24 visible rows (41..232), MSG_ROWS=65.
// =====================================================================
wire       patron_on;
wire [1:0] patron_tier;
pause_text #(
	.W_CHARS       (30),
	.H_CHARS       (24),
	.MSG_ROWS      (65),   // = rows of logo/patrons.txt, 4 blank at the end before it starts again
	.ORIGIN_X      (10'd8),     // (256-240)/2 = 8
	.ORIGIN_Y      (9'd41),     // 25 (header) + 8 + 8 gap
	.SCROLL_EN     (1),
	.SCROLL_PERIOD (3),
	.FONT_FILE     ("logo/font_darius.hex"),
	.MSG_FILE      ("logo/patrons.mem")
) u_patron (
	.clk          (clk),
	.active       (overlay_on),
	.vblank_pulse (vblank_pulse),
	.render_x     (render_x),
	.render_y     (render_y),
	.font_addr_o  (font_addr_b),
	.font_row_i   (font_row_b),
	.pixel_on     (patron_on),
	.pixel_tier   (patron_tier)
);

// SHARED font ROM: a single M10K for header+patron (dual read), instead of 2 duplicates.
// This way the pause overlay uses 1 M10K less -> it does not starve the OKI (tight M10K pool).
wire [9:0] font_addr_a, font_addr_b;
wire [7:0] font_row_a,  font_row_b;
pause_font u_font (
	.clk    (clk),
	.addr_a (font_addr_a),
	.q_a    (font_row_a),
	.addr_b (font_addr_b),
	.q_b    (font_row_b)
);

// =====================================================================
// Tier palette: 0=white 1=cyan 2=magenta 3=gold
// =====================================================================
function [23:0] tier_color;
	input [1:0] tier;
	begin
		case (tier)
			2'd0: tier_color = 24'hFFFFFF;
			2'd1: tier_color = 24'h00E6E4;
			2'd2: tier_color = 24'hFF00FF;
			2'd3: tier_color = 24'hFFD700;
		endcase
	end
endfunction

wire [23:0] header_rgb = 24'hFFD700;             // yellow/gold
wire [23:0] patron_rgb = tier_color(patron_tier);

// Priority: header > patron > logo > dim > raw
wire        text_on  = header_on | patron_on;
wire [23:0] text_rgb = header_on ? header_rgb : patron_rgb;

// =====================================================================
// Pure combinational output mux (no shift on the video path!)
// =====================================================================
wire [7:0] dim_r = {1'b0, rgb_r_in[7:1]};
wire [7:0] dim_g = {1'b0, rgb_g_in[7:1]};
wire [7:0] dim_b = {1'b0, rgb_b_in[7:1]};

assign rgb_r_out = !overlay_on              ? rgb_r_in :
                   text_on                  ? text_rgb[23:16] :
                   in_logo_now & logo_opaque ? lr        :
                                              dim_r;
assign rgb_g_out = !overlay_on              ? rgb_g_in :
                   text_on                  ? text_rgb[15:8]  :
                   in_logo_now & logo_opaque ? lg        :
                                              dim_g;
assign rgb_b_out = !overlay_on              ? rgb_b_in :
                   text_on                  ? text_rgb[7:0]   :
                   in_logo_now & logo_opaque ? lb        :
                                              dim_b;

endmodule
