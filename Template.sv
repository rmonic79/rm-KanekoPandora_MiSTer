// SPDX-License-Identifier: GPL-3.0-or-later
/*  This file is part of KanekoPandora_MiSTer.
    GPL-3.
    Based on the MiSTer core Template by Sorgelig.
    Author: Umberto Parisi (rmonic79)
*/

// DJ Boy (Kaneko 1989) — MiSTer core
// 3x Z80 @6MHz + MCU 8051 "BEAST" + Kaneko PANDORA + YM2203 + 2x OKI M6295

module emu
(
	input         CLK_50M,
	input         RESET,
	inout  [45:0] HPS_BUS,
	output        CLK_VIDEO,
	output        CE_PIXEL,
	output [12:0] VIDEO_ARX,
	output [12:0] VIDEO_ARY,
	output  [7:0] VGA_R,
	output  [7:0] VGA_G,
	output  [7:0] VGA_B,
	output        VGA_HS,
	output        VGA_VS,
	output        VGA_DE,
	output        VGA_F1,
	output [1:0]  VGA_SL,
	output        VGA_SCALER,
	output        VGA_DISABLE,
	input  [11:0] HDMI_WIDTH,
	input  [11:0] HDMI_HEIGHT,
	output        HDMI_FREEZE,
	output        HDMI_BLACKOUT,
	output        HDMI_BOB_DEINT,

`ifdef MISTER_FB
	output        FB_EN,
	output  [4:0] FB_FORMAT,
	output [11:0] FB_WIDTH,
	output [11:0] FB_HEIGHT,
	output [31:0] FB_BASE,
	output [13:0] FB_STRIDE,
	input         FB_VBL,
	input         FB_LL,
	output        FB_FORCE_BLANK,
`ifdef MISTER_FB_PALETTE
	output        FB_PAL_CLK,
	output  [7:0] FB_PAL_ADDR,
	output [23:0] FB_PAL_DOUT,
	input  [23:0] FB_PAL_DIN,
	output        FB_PAL_WR,
`endif
`endif

	output        LED_USER,
	output  [1:0] LED_POWER,
	output  [1:0] LED_DISK,
	output  [1:0] BUTTONS,

	input         CLK_AUDIO,
	output [15:0] AUDIO_L,
	output [15:0] AUDIO_R,
	output        AUDIO_S,
	output  [1:0] AUDIO_MIX,

	inout   [3:0] ADC_BUS,

	output        SD_SCK,
	output        SD_MOSI,
	input         SD_MISO,
	output        SD_CS,
	input         SD_CD,

	output        DDRAM_CLK,
	input         DDRAM_BUSY,
	output  [7:0] DDRAM_BURSTCNT,
	output [28:0] DDRAM_ADDR,
	input  [63:0] DDRAM_DOUT,
	input         DDRAM_DOUT_READY,
	output        DDRAM_RD,
	output [63:0] DDRAM_DIN,
	output  [7:0] DDRAM_BE,
	output        DDRAM_WE,

	output        SDRAM_CLK,
	output        SDRAM_CKE,
	output [12:0] SDRAM_A,
	output  [1:0] SDRAM_BA,
	inout  [15:0] SDRAM_DQ,
	output        SDRAM_DQML,
	output        SDRAM_DQMH,
	output        SDRAM_nCS,
	output        SDRAM_nCAS,
	output        SDRAM_nRAS,
	output        SDRAM_nWE,

`ifdef MISTER_DUAL_SDRAM
	input         SDRAM2_EN,
	output        SDRAM2_CLK,
	output [12:0] SDRAM2_A,
	output  [1:0] SDRAM2_BA,
	inout  [15:0] SDRAM2_DQ,
	output        SDRAM2_nCS,
	output        SDRAM2_nCAS,
	output        SDRAM2_nRAS,
	output        SDRAM2_nWE,
`endif

	input         UART_CTS,
	output        UART_RTS,
	input         UART_RXD,
	output        UART_TXD,
	output        UART_DTR,
	input         UART_DSR,

	input   [6:0] USER_IN,
	output  [6:0] USER_OUT,

	input         OSD_STATUS,

	// CRT Adjust (sys side): OSD values + true VBlank (see sys/emu_ports.vh)
	output              CRT_ON,
	output signed [4:0] CRT_HSIZE,
	output signed [8:0] CRT_HPOS,
	output signed [5:0] CRT_VSHIFT,
	output signed [5:0] CRT_VSIZE,
	output              CRT_VSMODE,
	output              CRT_VBL
);

///////// Unused ports /////////
assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
// HPS DDRAM driven by the game (CPU ROMs + OKI + savestate via ddram_4port)
assign DDRAM_CLK = clk_sys;

assign VGA_SL = 0;
assign VGA_F1 = 0;
assign VGA_SCALER  = 0;
assign VGA_DISABLE = 0;
// joy0/1 = P1/P2 (declared here: used by the pause block below).
wire [15:0] joy0, joy1;
// Pause: toggle on rising edge of joy[12] (built-in MiSTer pause bit,
// independent of the J1 buttons).
reg pause_toggle;
reg joy_pause_prev;
always @(posedge clk_sys) begin
	if (reset) begin
		pause_toggle <= 1'b0;
		joy_pause_prev <= 1'b0;
	end else begin
		joy_pause_prev <= joy0[12] | joy1[12];
		if ((joy0[12] | joy1[12]) && !joy_pause_prev)
			pause_toggle <= ~pause_toggle;
	end
end
wire pause = pause_toggle;     // joypad only (built-in MiSTer bit 12)
wire clean_pause = status[35]; // overlay off during pause
assign HDMI_FREEZE = 1'b0;  // the pause overlay is rendered in real time, no scaler freeze
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

assign AUDIO_S = 1;  // signed audio
wire signed [15:0] game_audio_l, game_audio_r;
wire paused_safe;   // from kp_top: gates the audio ce counters (frame-aligned gating)
assign AUDIO_L = game_audio_l;
assign AUDIO_R = game_audio_r;
assign AUDIO_MIX = 0;

assign LED_USER  = 0;
assign LED_DISK  = 0;
assign LED_POWER = 0;
assign BUTTONS = 0;

//////////////////////////////////////////////////////////////////

wire [1:0] ar = status[122:121];

`include "build_id.v"
localparam CONF_STR = {
	"KanekoPandora;SS3E000000:200000;",
	"-;",
	"O[65:61],Savestate Slot,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32;",
	"R[94],Save state (Alt-F1);",
	"R[95],Restore state (F1);",
	"-;",
	"P1,Video;",
	"P1O[122:121],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P1O[21:19],Scale,Normal,V-Integer,Narrower HV-Integer,Wider HV-Integer,HV-Integer;",
	// CRT Adjust (sys side); all of these status bits are free in this core.
	"P1O[72],CRT Adjust,Off,On;",
	"H1P1O[108:104],CRT H-Size,0,+1,+2,+3,+4,+5,+6,+7,+8,+9,+10,+11,+12,+13,+14,+15,-16,-15,-14,-13,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	"H1P1O[115:109],CRT H-Position,0,+1,+2,+3,+4,+5,+6,+7,+8,+9,+10,+11,+12,+13,+14,+15,+16,+17,+18,+19,+20,+21,+22,+23,+24,+25,+26,+27,+28,+29,+30,+31,+32,+33,+34,+35,+36,+37,+38,+39,+40,+41,+42,+43,+44,+45,+46,+47,+48,-48,-47,-46,-45,-44,-43,-42,-41,-40,-39,-38,-37,-36,-35,-34,-33,-32,-31,-30,-29,-28,-27,-26,-25,-24,-23,-22,-21,-20,-19,-18,-17,-16,-15,-14,-13,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	"H1P1O[6:1],CRT V-Shift,0,+1,+2,+3,+4,+5,+6,+7,+8,+9,+10,+11,+12,+13,+14,+15,+16,+17,+18,+19,+20,+21,+22,+23,+24,+25,+26,+27,+28,+29,+30,+31,-32,-31,-30,-29,-28,-27,-26,-25,-24,-23,-22,-21,-20,-19,-18,-17,-16,-15,-14,-13,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	"H1P1O[70:66],CRT V-Size,0,+1,+2,+3,+4,+5,+6,+7,+8,+9,+10,+11,+12,+13,+14,+15,-16,-15,-14,-13,-12,-11,-10,-9,-8,-7,-6,-5,-4,-3,-2,-1;",
	"H1P1O[71],CRT V-Size Mode,PVM,Cabinet;",
	"-;",
	"O[35],Clean Pause,Off,On;",
	"-;",
	"O[30],Layer BG,On,Off;",
	"O[31],Sprite,On,Off;",
	"-;",
	"P3,Audio Mixer;",
	"P3O[10:7],YM2203,Default,Mute,MAME,25%,50%,75%,100%,125%,150%,200%,250%,300%,400%,500%,700%,1000%;",
	"H2P3O[14:11],OKI L,Default,Mute,MAME,25%,50%,75%,100%,125%,150%,200%,250%,300%,400%,500%,700%,1000%;",
	"H3P3O[18:15],OKI R,Default,Mute,MAME,25%,50%,75%,100%,125%,150%,200%,250%,300%,400%,500%,700%,1000%;",
	"-;",
	"DIP;",
	"-;",
	"T[36],Service;",
	"T[0],Reset;",
	"R[0],Reset and close OSD;",
	"-;",
	// J1: bit 4=Punch(A), 5=Kick(B), 6=Jump(X), 7,8,9=unused, 10=Start1, 11=Coin1,
	// 12=Pause, 13=Start2, 14=Coin2 (fixed MiSTer arcade convention)
	"J1,Punch,Kick,Jump,-,-,-,Start,Coin,Pause,Start 2P,Coin 2P;",
	"jn,A,B,X,,,,Start,R,L,Select,;",
	"V,v",`BUILD_DATE
};

wire forced_scandoubler;
wire  [1:0] buttons;
wire [127:0] status;
wire [10:0] ps2_key;
// DJ Boy ROMs are NOT encrypted: ioctl goes straight to the bridge/game (no decryption chain).
wire        ioctl_download;
wire [15:0] ioctl_index;
wire        ioctl_wr;
wire [26:0] ioctl_addr;
wire [15:0] ioctl_dout;   // 16-bit: WIDE=1
wire        ioctl_wait_sdram;
wire        ioctl_wait_game;
wire        ioctl_wait = ioctl_wait_sdram | ioctl_wait_game;

// Running game: byte 0 of MRA region index=1 (00 DJ Boy, 01 Heavy Unit,
// 02 Air Buster), byte 1 = set variant. The latch is further down; declared here
// because the menumask and the button map already use them.
reg [7:0] game_id = 8'h00;
reg [7:0] set_var = 8'h00;
wire game_hu  = (game_id == 8'h01);
wire game_ab  = (game_id == 8'h02);
wire game_dj  = ~game_hu & ~game_ab;
// OSD mixer: Heavy Unit has no OKI, Air Buster has only one (OKI L)
wire hide_okl = game_hu;
wire hide_okr = game_hu | game_ab;

hps_io #(.CONF_STR(CONF_STR), .WIDE(1)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(),
	.forced_scandoubler(forced_scandoubler),
	.buttons(buttons),
	.status(status),
	// H1: CRT entries hidden when CRT Adjust=Off; H2/H3: OKI L/R not present in the loaded game
	.status_menumask({12'd0, hide_okr, hide_okl, ~status[72], 1'b0}),
	.ps2_key(ps2_key),
	.joystick_0(joy0),
	.joystick_1(joy1),
	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wait(ioctl_wait)
);

// === Savestate UI: save/load triggers from keys (Alt+F1-F4 / F1-F4), gamepad, OSD ===
wire        ss_save, ss_load;
wire [4:0]  ss_slot;        // 32 slots: [4:3]=region (files .ss1-.ss4), [2:0]=sub-slot
wire [15:0] joy_all = joy0 | joy1;
savestate_ui #(.INFO_TIMEOUT_BITS(24)) u_ss_ui (   // 2^24 clk at 48 MHz = 0.35 s, same as before
	.clk         (clk_sys),
	.ps2_key     (ps2_key),
	.allow_ss    (1'b1),
	.joySS       (joy_all[13]),   // Select
	.joyRight    (joy_all[0]),
	.joyLeft     (joy_all[1]),
	.joyDown     (joy_all[2]),
	.joyUp       (joy_all[3]),
	.joyStart    (joy_all[12]),
	.joyRewind   (1'b0),
	.rewindEnable(1'b0),
	.status_slot (status[65:61]),
	.autoincslot (1'b0),
	.OSD_saveload(status[95:94]),  // R[94]=save, R[95]=restore
	.ss_save     (ss_save),
	.ss_load     (ss_load),
	.ss_info_req (),
	.ss_info     (),
	.statusUpdate(),
	.selected_slot(ss_slot)
);

// --- INPUT mapping (MAME INPUT_PORTS_START of the three drivers, all active LOW) ---
// MiSTer joy bit layout: [0]=Right [1]=Left [2]=Down [3]=Up
//   [4]=A (B1) [5]=B (B2) [6]=X (B3) [10]=Start [11]=Coin [13]=Start2 [14]=Coin2
// IN0 (system): bit0 START1, bit1 START2, bit2 COIN1, bit3 COIN2,
//                bit4 TEST, bit5 TILT, bit6 SERVICE, bit7 unused
// Same layout in djboy.cpp IN0/IN1/IN2, hvyunit.cpp IN0/IN1/IN2 and airbustr.cpp
// SYSTEM/P1/P2. The only difference: bit 6 of IN1/IN2 is BUTTON3 on DJ Boy only (Jump);
// on the other two it is IPT_UNKNOWN and stays at 1.
wire       btn3_en = game_dj;
wire [7:0] in0_port = {
	1'b1,                       // bit 7 unused
	~status[36],                // bit 6 SERVICE (trigger OSD)
	1'b1,                       // bit 5 TILT
	1'b1,                       // bit 4 TEST
	~(joy1[11] | joy0[14]),     // bit 3 COIN2
	~joy0[11],                  // bit 2 COIN1
	~(joy1[10] | joy0[13]),     // bit 1 START2
	~joy0[10]                   // bit 0 START1
};
// IN1 (P1) / IN2 (P2): bit0 UP, 1 DOWN, 2 LEFT, 3 RIGHT, 4 B1, 5 B2, 6 B3 (DJ Boy only)
wire [7:0] in1_port = {
	1'b1, ~(joy0[6] & btn3_en), ~joy0[5], ~joy0[4],
	~joy0[0], ~joy0[1], ~joy0[2], ~joy0[3]
};
wire [7:0] in2_port = {
	1'b1, ~(joy1[6] & btn3_en), ~joy1[5], ~joy1[4],
	~joy1[0], ~joy1[1], ~joy1[2], ~joy1[3]
};

// DSW port — from the MRA via ioctl (index 254). {DSW2, DSW1}.
// Factory default: DSW1=0x00, DSW2=0x80 (stereo Off) -> 0x8000.
reg [15:0] dsw_port = 16'h8000;
always @(posedge clk_sys)
	if (ioctl_wr && (ioctl_index == 16'd254) && !ioctl_addr[26:1])
		dsw_port <= ioctl_dout;

// MRA configuration region index=1, loaded BEFORE the ROMs (doc 16): 4 bytes =
// 2 whole words. Word 0 = byte 0 game_id + byte 1 set_var
//   set_var DJ Boy    = main CPU bankxor (00 World/US, 1F Japan, djboy.cpp init_djboyj)
//   set_var Air Buster = 01 bootleg without CALC1 (airbustr.cpp airbustrb)
// Latched only on ioctl_wr: a soft reset does not return to the default game. Missing region = 00 00.
always @(posedge clk_sys)
	if (ioctl_wr && (ioctl_index == 16'd1) && (ioctl_addr[26:1] == 26'd0)) begin
		game_id <= ioctl_dout[7:0];
		set_var <= ioctl_dout[15:8];
	end

///////////////////////   CLOCKS   ///////////////////////////////

// clk_sys 48 MHz + clk_sdram 48 MHz shifted by half a period (10417 ps) for sdrc (rmSdram).
// docs/plan_48mhz.md
wire clk_sys;
wire clk_sdram;
wire pll_locked;
pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_sys),
	.outclk_1(clk_sdram),
	.locked(pll_locked)
);

// Game reset: includes download (game held in reset while ROM loads)
// + hold counter: keeps reset high for ~2^17 cycles after the cause drops,
// to give the SDRAM/clear FSM/PLL time to settle.
// game_wdog_reset: Air Buster watchdog expired (kp_top) = machine soft reset
// as in MAME (watchdog_timer), same path as the OSD Reset.
wire game_wdog_reset;
wire reset_cause = RESET | status[0] | buttons[1] | ~pll_locked | ioctl_download | game_wdog_reset;
reg [16:0] reset_hold_cnt = 17'h1FFFF;  // starts loaded at power-on
always @(posedge clk_sys) begin
	if (reset_cause) reset_hold_cnt <= 17'h1FFFF;  // reload while a cause is present
	else if (reset_hold_cnt != 17'd0) reset_hold_cnt <= reset_hold_cnt - 17'd1;
end
wire reset = (reset_hold_cnt != 17'd0);
// Bridge reset: ONLY pll_locked — bridge must run during download, before RESET drops
wire bridge_reset = ~pll_locked;
// Video reset: ONLY pll_locked — CRT needs sync always, even during RESET and download
wire video_reset = ~pll_locked;

///////////////////////   SDRAM (rmSdram sdrc, native ports)  ////////
//
// Sprite ROM (PANDORA, 2 MB) in bank 0, BG tiles ROM (1 MB) in bank 1, download on the third port:
// rtl/kaneko/kp_sdram.sv. CPU ROMs (main/sub/sound) + OKI + savestate = DDR3 (ddram_4port, inside the game).
// SDRAM_CLK = second PLL output at 48 MHz, shifted by half a period (10417 ps)
// (rmSdram README, section 8).
///////////////////////////////////////////////////////////////////////

// Sprite ROM (PANDORA)
wire [23:0] game_spr_addr_w;
wire        game_spr_req_w;
wire [31:0] game_spr_data_w;
wire        game_spr_valid_w;
// BG tiles ROM
wire [23:0] game_bg_addr_w;
wire        game_bg_req_w;
wire [31:0] game_bg_data_w;
wire        game_bg_valid_w;

wire sdram_ready;

kp_sdram #(.CLK_KHZ(48000)) sdram
(
	.clk            (clk_sys),
	.rst            (bridge_reset),
	.ready          (sdram_ready),

	.ioctl_download (ioctl_download),
	.ioctl_wr       (ioctl_wr),
	.ioctl_addr     (ioctl_addr),
	.ioctl_dout     (ioctl_dout),
	.ioctl_index    (ioctl_index),
	.ioctl_wait     (ioctl_wait_sdram),

	.spr_byte_addr  (game_spr_addr_w),
	.spr_req        (game_spr_req_w),
	.spr_data       (game_spr_data_w),
	.spr_valid      (game_spr_valid_w),

	.bg_byte_addr   (game_bg_addr_w),
	.bg_req         (game_bg_req_w),
	.bg_data        (game_bg_data_w),
	.bg_valid       (game_bg_valid_w),

	.SDRAM_A        (SDRAM_A),
	.SDRAM_BA       (SDRAM_BA),
	.SDRAM_DQ       (SDRAM_DQ),
	.SDRAM_DQML     (SDRAM_DQML),
	.SDRAM_DQMH     (SDRAM_DQMH),
	.SDRAM_nCS      (SDRAM_nCS),
	.SDRAM_nCAS     (SDRAM_nCAS),
	.SDRAM_nRAS     (SDRAM_nRAS),
	.SDRAM_nWE      (SDRAM_nWE)
);

assign SDRAM_CLK = clk_sdram;
assign SDRAM_CKE = 1'b1;

///////////////////////   CLOCK ENABLES   ///////////////////////////////
// PCB XTALs: 12 MHz (CPU/audio) + 16 MHz (video). clk_sys = 48 MHz.
// ce_pix: 48/8 = 6 MHz pixel clock.
// TODO DJBOY: verify the real pixel clock (HSync 15.68 kHz measured on the PCB);
// with htotal 384 -> 15.625 kHz, vtotal 272 -> 57.44 Hz (target 57.5).
reg [3:0] ce_pix_cnt;
reg       ce_pix_r;
always @(posedge clk_sys) begin
	if (video_reset) begin
		ce_pix_cnt <= 4'd0;
		ce_pix_r   <= 1'b0;
	end else if (ce_pix_cnt == 4'd7) begin
		ce_pix_cnt <= 4'd0;
		ce_pix_r   <= 1'b1;
	end else begin
		ce_pix_cnt <= ce_pix_cnt + 4'd1;
		ce_pix_r   <= 1'b0;
	end
end
wire ce_pix = ce_pix_r;

// ce_z80: 48/8 = exactly 6.000 MHz (12/2, verified on PCB): 6 MHz time base (I/O writes, watchdog).
// ce_z80x2: 48/4 = 12 MHz, cen of the three rmZ80s: the sequencer advances by HALF a T-state on each cen
// (intermediate state, rmZ80 docs/02 §8), so 12 MHz of pulses = 6 MHz of CPU.
// Same counter: ce_z80 falls on every other ce_z80x2; both are stopped in paused_safe.
reg [3:0] ce_z80_cnt;
reg       ce_z80_r;
reg       ce_z80x2_r;
always @(posedge clk_sys) begin
	if (reset) begin
		ce_z80_cnt <= 4'd0;
		ce_z80_r   <= 1'b0;
		ce_z80x2_r <= 1'b0;
	end else begin
		ce_z80_r   <= 1'b0;
		ce_z80x2_r <= 1'b0;
		if (~paused_safe) begin
			ce_z80x2_r <= (ce_z80_cnt == 4'd3) || (ce_z80_cnt == 4'd7);
			if (ce_z80_cnt == 4'd7) begin
				ce_z80_cnt <= 4'd0;
				ce_z80_r   <= 1'b1;
			end else begin
				ce_z80_cnt <= ce_z80_cnt + 4'd1;
			end
		end
	end
end
wire ce_z80 = ce_z80_r;
wire ce_z80x2 = ce_z80x2_r;

// ce_mcu: 48/8 = 6.000 MHz = the MCU oscillator (BEAST / MERMAID, djboy.cpp:58, hvyunit.cpp:46).
// rm8051 is cycle accurate: 1 cen = 1 oscillator period, 12 cen per machine cycle.
reg [3:0] ce_mcu_cnt;
reg       ce_mcu_r;
always @(posedge clk_sys) begin
	if (reset) begin
		ce_mcu_cnt <= 4'd0;
		ce_mcu_r   <= 1'b0;
	end else begin
		ce_mcu_r <= 1'b0;
		if (~paused_safe) begin
			if (ce_mcu_cnt == 4'd7) begin
				ce_mcu_cnt <= 4'd0;
				ce_mcu_r   <= 1'b1;
			end else begin
				ce_mcu_cnt <= ce_mcu_cnt + 4'd1;
			end
		end
	end
end
wire ce_mcu = ce_mcu_r;

// ce_ym: 48/16 = exactly 3.000 MHz (YM2203 = 12/4, verified on PCB)
reg [4:0] ce_ym_cnt;
reg       ce_ym_r;
always @(posedge clk_sys) begin
	if (reset) begin
		ce_ym_cnt <= 5'd0;
		ce_ym_r   <= 1'b0;
	end else begin
		ce_ym_r <= 1'b0;
		if (~paused_safe) begin
			if (ce_ym_cnt == 5'd15) begin
				ce_ym_cnt <= 5'd0;
				ce_ym_r   <= 1'b1;
			end else begin
				ce_ym_cnt <= ce_ym_cnt + 5'd1;
			end
		end
	end
end
wire ce_ym = ce_ym_r;

// ce_oki: 48/32 = exactly 1.500 MHz (OKI = 12/8, pin7 LOW, verified on PCB).
// A single cen for both OKIs (L and R, same frequency).
reg [5:0] ce_oki_cnt;
reg       ce_oki_r;
always @(posedge clk_sys) begin
	if (reset) begin
		ce_oki_cnt <= 6'd0;
		ce_oki_r   <= 1'b0;
	end else begin
		ce_oki_r <= 1'b0;
		if (~paused_safe) begin
			if (ce_oki_cnt == 6'd31) begin
				ce_oki_cnt <= 6'd0;
				ce_oki_r   <= 1'b1;
			end else begin
				ce_oki_cnt <= ce_oki_cnt + 6'd1;
			end
		end
	end
end
wire ce_oki = ce_oki_r;

// OSD audio gain decoder: 4 bit → gain 4.4 fixed point
// 0=Default 1=Mute 2=MAME 3=25% ... 15=1000% (scaling relative to Default)
function [11:0] osd_mul12;
	input [3:0] sel;
	case (sel)
		4'd0:  osd_mul12 = 12'd256;   // Default (placeholder, handled below)
		4'd1:  osd_mul12 = 12'd0;     // Mute
		4'd2:  osd_mul12 = 12'd0;     // MAME (placeholder, handled below)
		4'd3:  osd_mul12 = 12'd64;    // 25%
		4'd4:  osd_mul12 = 12'd128;   // 50%
		4'd5:  osd_mul12 = 12'd192;   // 75%
		4'd6:  osd_mul12 = 12'd256;   // 100%
		4'd7:  osd_mul12 = 12'd320;   // 125%
		4'd8:  osd_mul12 = 12'd384;   // 150%
		4'd9:  osd_mul12 = 12'd512;   // 200%
		4'd10: osd_mul12 = 12'd640;   // 250%
		4'd11: osd_mul12 = 12'd768;   // 300%
		4'd12: osd_mul12 = 12'd1024;  // 400%
		4'd13: osd_mul12 = 12'd1280;  // 500%
		4'd14: osd_mul12 = 12'd1792;  // 700%
		4'd15: osd_mul12 = 12'd2560;  // 1000%
	endcase
endfunction
function [7:0] osd_gain;
	input [3:0] sel;
	input [7:0] def_g;
	input [7:0] mame_g;
	reg [19:0] scaled;
	begin
		case (sel)
			4'd0: osd_gain = def_g;
			4'd1: osd_gain = 8'h00;
			4'd2: osd_gain = mame_g;
			default: begin
				scaled = def_g * osd_mul12(sel);
				osd_gain = (scaled[19:8] > 12'hFF) ? 8'hFF : scaled[15:8];
			end
		endcase
	end
endfunction
// OSD selectors passed to the game (Default/MAME hardcoded inside it).
wire [3:0] osd_sel_fm    = status[10:7];
wire [3:0] osd_sel_oki_l = status[14:11];
wire [3:0] osd_sel_oki_r = status[18:15];

// Layer enable OSD ("On,Off" → bit=0 = ON)
wire layer_bg_en  = ~status[30];
wire layer_spr_en = ~status[31];

wire [9:0]  render_x;
wire [8:0]  render_y;

// =========================================================================
// [SS-HOOK] SAVESTATE — savestate framework (rtl/ss). Deleting this
// block, rtl/ss/ and the [SS-HOOK] hooks (kp_top, kaneko_pandora, kaneko_calc1)
// leaves the core without savestate.
//
// SS_IDX_* = index of each state block. Order matters: the CPU registers
// first (the RAMs reloaded afterwards already see the buses of the reloaded CPUs).
// rmYM2203, the two rmMSM6295 and rm8051 save and restore their own state.
// =========================================================================
localparam SS_IDX_Z80M   = 0;   // main Z80 registers
localparam SS_IDX_Z80S   = 1;   // sub Z80 registers
localparam SS_IDX_Z80SND = 2;   // sound Z80 registers
localparam SS_IDX_MRAM   = 3;   // main RAM 8 KB
localparam SS_IDX_SUBRAM = 4;   // sub RAM 8 KB
localparam SS_IDX_SHARED = 5;   // main/sub shared RAM 8 KB
localparam SS_IDX_VRAM   = 6;   // VRAM 4 KB
localparam SS_IDX_PALHI  = 7;   // palette high byte 1 KB
localparam SS_IDX_PALLO  = 8;   // palette low byte 1 KB
localparam SS_IDX_SPRRAM = 9;   // PANDORA spriteram 4 KB
localparam SS_IDX_FB0    = 10;  // PANDORA framebuffer 0 (64 KB)
localparam SS_IDX_FB1    = 11;  // PANDORA framebuffer 1 (64 KB)
localparam SS_IDX_REGS   = 12;  // banks, scroll, latches, IRQ/NMI, watchdog, CALC1, PANDORA buffer
localparam SS_IDX_MCU    = 13;  // rm8051: chip state (auto_save_adaptor, SSW bits)
localparam SS_IDX_SNDRAM = 14;  // sound Z80 RAM 8 KB
localparam SS_IDX_OKIL   = 15;  // OKI L: rmMSM6295, internal savestate (ss_chip_slave, 32 bit)
localparam SS_IDX_OKIR   = 16;  // OKI R
localparam SS_IDX_YM     = 17;  // rmYM2203: internal savestate (ss_chip_slave, 32 bit)
localparam SS_IDX_MCURAM = 18;  // rm8051: internal RAM, 128 bytes (ss_ram_adaptor)
localparam SS_NSLAVES    = 19;
localparam SS_MS_COUNT   = 32;  // power of 2 >= NSLAVES; it fixes the slot layout:
                                // must NOT change after the first save (it would break the .ss files)

// DDR buses: ddr_game = ddram_4port inside the game (CPU ROMs + OKI),
// ddr_rot unused (horizontal game), ddr_host = mux output -> ss_ddr_gate -> pins,
// ddr_ss = savestate memory_stream -> gate -> pins.
ddr_if     ddr_game();
ddr_if     ddr_rot();
ddr_if     ddr_host();
ddr_if     ddr_ss();
ssbus_if   ssbus();
ssbus_if   ssb[SS_NSLAVES]();

wire ss_busy;                   // savestate DMA in progress
wire ss_slot_empty;             // load from a slot never written
wire ss_mgr_pause;              // pause requested by the manager (paused_safe in the game)
wire ss_mgr_wr, ss_mgr_rd;
wire ss_cpu_reload;             // pulse when the load has finished
wire ss_mgr_save, ss_mgr_load;  // requests from the game (after the MCU has been parked)

raiden_ss_manager u_ss_mgr (
	.clk           (clk_sys),
	.reset         (reset),
	.ss_save       (ss_mgr_save),
	.ss_load       (ss_mgr_load),
	.paused_safe   (paused_safe),
	.ss_busy       (ss_busy),
	.slot_empty    (ss_slot_empty),
	.ss_pause      (ss_mgr_pause),
	.write_start   (ss_mgr_wr),
	.read_start    (ss_mgr_rd),
	.ss_cpu_reload (ss_cpu_reload)
);

save_state_data #(.COUNT(SS_MS_COUNT)) u_ss_data (
	.clk         (clk_sys),
	.reset       (reset),
	.ddr         (ddr_ss),
	.read_start  (ss_mgr_rd),
	.write_start (ss_mgr_wr),
	.index       (ss_slot),
	.busy        (ss_busy),
	.slot_empty  (ss_slot_empty),
	.ssbus       (ssbus)
);

ssbus_mux #(.COUNT(SS_NSLAVES)) u_ssbus_mux (
	.clk    (clk_sys),
	.masters(ssb),
	.slave  (ssbus)
);

// --- game mux, then the savestate gate: with SS inactive the pins follow the game ---
wire        ss_hold, ss_ddr_grant, ss_idle, ss_want;
wire        ss_tx_inflight = ddr_ss.read | ddr_ss.write;
wire  [7:0] game_DDRAM_BURSTCNT;
wire [28:0] game_DDRAM_ADDR;
wire        game_DDRAM_RD;
wire [63:0] game_DDRAM_DIN;
wire  [7:0] game_DDRAM_BE;
wire        game_DDRAM_WE;

assign ddr_game.addr       = {game_DDRAM_ADDR, 3'b0};
assign ddr_game.wdata      = game_DDRAM_DIN;
assign ddr_game.read       = game_DDRAM_RD;
assign ddr_game.write      = game_DDRAM_WE;
assign ddr_game.burstcnt   = game_DDRAM_BURSTCNT;
assign ddr_game.byteenable = game_DDRAM_BE;
assign ddr_game.acquire    = ss_want;

assign ddr_rot.addr        = 32'd0;
assign ddr_rot.wdata       = 64'd0;
assign ddr_rot.read        = 1'b0;
assign ddr_rot.write       = 1'b0;
assign ddr_rot.burstcnt    = 8'd1;
assign ddr_rot.byteenable  = 8'd0;
assign ddr_rot.acquire     = 1'b0;

raiden_ddr_mux u_ddr_mux (
	.clk     (clk_sys),
	.ss_hold (ss_hold),
	.x       (ddr_host),
	.a       (ddr_game),
	.b       (ddr_rot)
);

ss_ddr_gate #(.AW(29), .DRAIN_TH(3)) u_ss_ddr_gate (
	.clk             (clk_sys),
	.reset           (reset),
	.ss_busy         (ss_busy),
	.ss_tx_inflight  (ss_tx_inflight),
	.game_burstcnt   (ddr_host.burstcnt),
	.game_addr       (ddr_host.addr[31:3]),
	.game_rd         (ddr_host.read),
	.game_din        (ddr_host.wdata),
	.game_be         (ddr_host.byteenable),
	.game_we         (ddr_host.write),
	.ss_burstcnt     (ddr_ss.burstcnt),
	.ss_addr         (ddr_ss.addr[31:3]),
	.ss_rd           (ddr_ss.read),
	.ss_din          (ddr_ss.wdata),
	.ss_be           (ddr_ss.byteenable),
	.ss_we           (ddr_ss.write),
	.DDRAM_BUSY      (DDRAM_BUSY),
	.DDRAM_DOUT_READY(DDRAM_DOUT_READY),
	.DDRAM_BURSTCNT  (DDRAM_BURSTCNT),
	.DDRAM_ADDR      (DDRAM_ADDR),
	.DDRAM_RD        (DDRAM_RD),
	.DDRAM_DIN       (DDRAM_DIN),
	.DDRAM_BE        (DDRAM_BE),
	.DDRAM_WE        (DDRAM_WE),
	.ss_hold         (ss_hold),
	.ss_ddr_grant    (ss_ddr_grant)
);

assign ddr_host.rdata       = DDRAM_DOUT;
assign ddr_host.rdata_ready = ss_ddr_grant ? 1'b0 : DDRAM_DOUT_READY;
assign ddr_host.busy        = (ss_ddr_grant | ss_hold) ? 1'b1 : DDRAM_BUSY;
assign ddr_ss.rdata         = DDRAM_DOUT;
assign ddr_ss.rdata_ready   = ss_ddr_grant ? DDRAM_DOUT_READY : 1'b0;
assign ddr_ss.busy          = ss_ddr_grant ? DDRAM_BUSY : 1'b1;

///////////////////////   GAME   ///////////////////////////////

wire [23:0] game_rgb;

kp_top #(
	.SS_IDX_Z80M  (SS_IDX_Z80M),
	.SS_IDX_Z80S  (SS_IDX_Z80S),
	.SS_IDX_Z80SND(SS_IDX_Z80SND),
	.SS_IDX_MRAM  (SS_IDX_MRAM),
	.SS_IDX_SUBRAM(SS_IDX_SUBRAM),
	.SS_IDX_SHARED(SS_IDX_SHARED),
	.SS_IDX_VRAM  (SS_IDX_VRAM),
	.SS_IDX_PALHI (SS_IDX_PALHI),
	.SS_IDX_PALLO (SS_IDX_PALLO),
	.SS_IDX_SPRRAM(SS_IDX_SPRRAM),
	.SS_IDX_FB0   (SS_IDX_FB0),
	.SS_IDX_FB1   (SS_IDX_FB1),
	.SS_IDX_REGS  (SS_IDX_REGS),
	.SS_IDX_MCU   (SS_IDX_MCU),
	.SS_IDX_MCURAM(SS_IDX_MCURAM),
	.SS_IDX_SNDRAM(SS_IDX_SNDRAM),
	.SS_IDX_OKIL  (SS_IDX_OKIL),
	.SS_IDX_OKIR  (SS_IDX_OKIR),
	.SS_IDX_YM    (SS_IDX_YM)
) game
(
	.clk(clk_sys),
	.reset(reset),
	.pause(pause),

	// [SS-HOOK] savestate
	.ss_ui_save   (ss_save),
	.ss_ui_load   (ss_load),
	.ss_mgr_save  (ss_mgr_save),
	.ss_mgr_load  (ss_mgr_load),
	.ss_pause     (ss_mgr_pause),
	.ss_busy      (ss_busy),
	.ss_cpu_reload(ss_cpu_reload),
	.ss_idle      (ss_idle),
	.ss_want      (ss_want),
	.ss_hold      (ss_hold),
	.ss_z80m      (ssb[SS_IDX_Z80M]),
	.ss_z80s      (ssb[SS_IDX_Z80S]),
	.ss_z80snd    (ssb[SS_IDX_Z80SND]),
	.ss_mram      (ssb[SS_IDX_MRAM]),
	.ss_subram    (ssb[SS_IDX_SUBRAM]),
	.ss_shared    (ssb[SS_IDX_SHARED]),
	.ss_vram      (ssb[SS_IDX_VRAM]),
	.ss_palhi     (ssb[SS_IDX_PALHI]),
	.ss_pallo     (ssb[SS_IDX_PALLO]),
	.ss_sprram    (ssb[SS_IDX_SPRRAM]),
	.ss_fb0       (ssb[SS_IDX_FB0]),
	.ss_fb1       (ssb[SS_IDX_FB1]),
	.ss_regs      (ssb[SS_IDX_REGS]),
	.ss_mcu       (ssb[SS_IDX_MCU]),
	.ss_mcuram    (ssb[SS_IDX_MCURAM]),
	.ss_sndram    (ssb[SS_IDX_SNDRAM]),
	.ss_okil      (ssb[SS_IDX_OKIL]),
	.ss_okir      (ssb[SS_IDX_OKIR]),
	.ss_ym        (ssb[SS_IDX_YM]),

	// Input (active low) + DIP + set select
	.in0_port(in0_port),
	.in1_port(in1_port),
	.in2_port(in2_port),
	.dsw_port(dsw_port),
	.game_id(game_id),
	.set_var(set_var),

	// SDRAM ROM (via bridge): sprite ba0, BG ba1
	.spr_rom_addr (game_spr_addr_w),
	.spr_rom_req  (game_spr_req_w),
	.spr_rom_data (game_spr_data_w),
	.spr_rom_valid(game_spr_valid_w),
	.bg_rom_addr  (game_bg_addr_w),
	.bg_rom_req   (game_bg_req_w),
	.bg_rom_data  (game_bg_data_w),
	.bg_rom_valid (game_bg_valid_w),

	// ioctl download (CPU/OKI ROMs -> DDR3, BEAST -> BRAM, inside the game)
	.ioctl_download(ioctl_download),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_index(ioctl_index),
	.ioctl_wait(ioctl_wait_game),

	// Video
	.render_x(render_x),
	.render_y(render_y),
	.hblank_in(HBlank),
	.vblank_in(VBlank),
	.ce_pix(ce_pix),

	// Clock enables
	.ce_z80(ce_z80),
	.ce_z80x2(ce_z80x2),
	.ce_mcu(ce_mcu),
	.ce_ym(ce_ym),
	.ce_oki(ce_oki),

	// OSD
	.osd_sel_fm   (osd_sel_fm),
	.osd_sel_oki_l(osd_sel_oki_l),
	.osd_sel_oki_r(osd_sel_oki_r),
	.layer_bg_en  (layer_bg_en),
	.layer_spr_en (layer_spr_en),

	// Audio
	.audio_l(game_audio_l),
	.audio_r(game_audio_r),
	.paused_safe(paused_safe),
	.wdog_reset(game_wdog_reset),

	.rgb_out(game_rgb),

	// DDR3: CPU ROMs + OKI via ddram_4port inside the game. The pins are driven by the
	// savestate gate; the game gets the mux return signals (busy while the SS owns the bus).
	.DDRAM_CLK(clk_sys),
	.DDRAM_BUSY(ddr_game.busy),
	.DDRAM_BURSTCNT(game_DDRAM_BURSTCNT),
	.DDRAM_ADDR(game_DDRAM_ADDR),
	.DDRAM_DOUT(ddr_game.rdata),
	.DDRAM_DOUT_READY(ddr_game.rdata_ready),
	.DDRAM_RD(game_DDRAM_RD),
	.DDRAM_DIN(game_DDRAM_DIN),
	.DDRAM_BE(game_DDRAM_BE),
	.DDRAM_WE(game_DDRAM_WE)
);


///////////////////////   VIDEO   ///////////////////////////////

// DJ Boy video: 256x256 screen, visible 256x224 (lines 16..239), 57.5 Hz,
// HSync 15.68 kHz (measured on PCB). ce_pix 6 MHz, htotal 384, vtotal 272.
// TODO DJBOY: refine htotal/vtotal to hit exactly 15.68 kHz / 57.5 Hz.
wire HBlank, VBlank, HSync, VSync;
wire [7:0] video_r, video_g, video_b;

reg [9:0] hcnt, vcnt;
// render_x/y, HBlank, VBlank are registers loaded together with the counters, with the formula
// applied to the NEXT value of hcnt/vcnt: on every clk they equal exactly the formula
// on the current counters, with no adders/comparators in the clk_sys paths.
// Initial values = formula at hcnt = vcnt = 0.
reg [9:0] render_x_r = 10'd1;
reg [8:0] render_y_r = 9'd1;
reg       hblank_r   = 1'b0;
reg       vblank_r   = 1'b1;
wire [9:0] hcnt_nx = (hcnt == 10'd383) ? 10'd0 : hcnt + 10'd1;
wire [9:0] vcnt_nx = (hcnt == 10'd383) ? ((vcnt == 10'd271) ? 10'd0 : vcnt + 10'd1) : vcnt;
always @(posedge clk_sys) begin
	if (video_reset) begin
		hcnt       <= 10'd0;
		vcnt       <= 10'd0;
		render_x_r <= 10'd1;
		render_y_r <= 9'd1;
		hblank_r   <= 1'b0;
		vblank_r   <= 1'b1;
	end else if (ce_pix) begin
		hcnt       <= hcnt_nx;
		vcnt       <= vcnt_nx;
		// render_x/y one pixel ahead (the pipeline samples on ce_pix: every pixel
		// comes out EXACTLY in its DE slot).
		render_x_r <= (hcnt_nx == 10'd383) ? 10'd0 : hcnt_nx + 10'd1;
		// render_y follows render_x on the look-ahead pixel too (hcnt 383 = column 0 of the next
		// line): without this, sprite column 0 read the line above.
		render_y_r <= (hcnt_nx == 10'd383) ? ((vcnt_nx == 10'd271) ? 9'd1 : vcnt_nx[8:0] + 9'd2)
		                                   : vcnt_nx[8:0] + 9'd1;
		hblank_r   <= ~(hcnt_nx < 10'd256);
		vblank_r   <= ~((vcnt_nx >= 10'd16) && (vcnt_nx < 10'd240));
	end
end
assign render_x = render_x_r;
assign render_y = render_y_r;
assign HBlank = hblank_r;
assign VBlank = vblank_r;
assign HSync  = (hcnt >= 10'd296) && (hcnt < 10'd328);
assign VSync  = (vcnt >= 10'd248) && (vcnt < 10'd251);

assign video_r = game_rgb[23:16];
assign video_g = game_rgb[15:8];
assign video_b = game_rgb[7:0];

assign CLK_VIDEO = clk_sys;
// Native CE_PIXEL: the CRT adjustment is in sys_top (sys side).

// Pause overlay: centered logo + SUPPORTERS header + patron scroll.
// Gated by paused_safe (frame-aligned freeze, like the game); Clean Pause
// (status[35]) = overlay bypass inside the module (raw video, the CPU stays frozen).
wire [7:0] av_r, av_g, av_b;
pause_overlay u_pause_ovl (
	.clk       (clk_sys),
	.pause     (paused_safe),
	.clean     (clean_pause),
	.vblank    (VBlank),
	.render_x  (render_x),
	.render_y  (render_y[8:0]),
	.rgb_r_in  (video_r),
	.rgb_g_in  (video_g),
	.rgb_b_in  (video_b),
	.rgb_r_out (av_r),
	.rgb_g_out (av_g),
	.rgb_b_out (av_b)
);

// ── CRT Adjust (Analog H-Size + H-Position + V-Shift + V-Size) ───────────────
// The modules live in sys/ (crt_adjust_sys, crt_vsize) between scanlines and vga_osd:
// only the OSD decode and the true VBlank remain here. Analog VGA only, HDMI
// bit-identical. The raster parameters are in sys_top.

// ON/OFF (status[72]). RULE 6 (doc 17): with the scandoubler the CE doubles and
// the read generator's time base is no longer valid -> forced Off. This core has
// no video_mixer: the only scandoubler is forced_scandoubler. Scale
// (status[21:19]) is HDMI integer scaling only and does not affect the analog output (1bis).
reg crt_on;
always @(posedge clk_sys) if (ce_pix)
	crt_on <= status[72] & ~forced_scandoubler;

// Bidirectional H-Size (status[108:104], two's complement -16..+15).
reg signed [4:0] hsize_s;
always @(posedge clk_sys) if (ce_pix) hsize_s <= $signed(status[108:104]);

// H-Position (status[115:109], 7 bit): the menu stores the INDEX into the 97-entry
// list (0, +1..+48, -48..-1): the wrap must be done at 97, not at 128.
reg [6:0] hpos_d;
always @(posedge clk_sys) if (ce_pix) hpos_d <= status[115:109];
wire signed [8:0] hpos_off = (hpos_d <= 7'd48)
	? $signed({2'b0, hpos_d})
	: $signed({2'b0, hpos_d}) - 9'sd97;

// V-Shift (status[6:1], -32..+31 lines): the full range is needed because the V-Size
// shrink pulls in the top edge and re-centering is done by hand.
reg signed [5:0] vshift_off;
always @(posedge clk_sys) if (ce_pix) vshift_off <= $signed(status[6:1]);

// V-Size: the module uses +N = SHORTER image; it is negated so that the OSD "+"
// means TALLER. PVM 1 line per step, Cabinet 3. Clamped to the ring:
// |vsize| <= RING_LINES/2 - 2 = 14. In PVM the module already limits the range with
// LINE_CLK_MIN/MAX (-8..+10 lines on this raster).
wire signed [5:0] vsz_step  = $signed(status[70:66]);
wire signed [7:0] vsz_ext   = {{2{vsz_step[5]}}, vsz_step};
wire signed [7:0] vsz_pvm_r = -vsz_ext;
wire signed [7:0] vsz_cab_r = -(vsz_ext + (vsz_ext <<< 1));
function signed [7:0] vsz_clamp(input signed [7:0] v);
	vsz_clamp = (v >  8'sd14) ?  8'sd14 : (v < -8'sd14) ? -8'sd14 : v;
endfunction
wire signed [5:0] vsz_lines = status[71] ? vsz_clamp(vsz_cab_r) : vsz_clamp(vsz_pvm_r);
reg  signed [5:0] crt_vsize_d;
reg               crt_vsmode_d;
always @(posedge clk_sys) if (ce_pix) begin
	crt_vsize_d  <= crt_on ? vsz_lines : 6'sd0;
	crt_vsmode_d <= status[71];
end

assign CRT_ON     = crt_on;
assign CRT_HSIZE  = hsize_s;
assign CRT_HPOS   = hpos_off;
assign CRT_VSHIFT = vshift_off;
assign CRT_VSIZE  = crt_vsize_d;
assign CRT_VSMODE = crt_vsmode_d;
assign CRT_VBL    = VBlank;        // native TRUE VBlank, never the combined blank

// Native outputs: the adjustment happens downstream, in sys_top.
assign VGA_HS   = HSync;
assign VGA_VS   = VSync;
assign VGA_R    = av_r;
assign VGA_G    = av_g;
assign VGA_B    = av_b;
assign CE_PIXEL = ce_pix;

// Aspect ratio: Original DJ Boy = 4:3 (256x224 on a horizontal monitor)
wire [11:0] arx = (!ar) ? 12'd4 : (ar - 1'd1);
wire [11:0] ary = (!ar) ? 12'd3 : 12'd0;

// Integer scaling (Scale menu)
video_freak video_freak
(
	.CLK_VIDEO(clk_sys),
	.CE_PIXEL(ce_pix),
	.VGA_VS(VSync),
	.HDMI_WIDTH(HDMI_WIDTH),
	.HDMI_HEIGHT(HDMI_HEIGHT),
	.VGA_DE(VGA_DE),
	.VIDEO_ARX(VIDEO_ARX),
	.VIDEO_ARY(VIDEO_ARY),
	.VGA_DE_IN(~(HBlank | VBlank)),
	.ARX(arx),
	.ARY(ary),
	.CROP_SIZE(12'd0),
	.CROP_OFF(5'd0),
	.SCALE(status[21:19])   // 0=Normal 1=V-Int 2=Narrower 3=Wider 4=HV-Integer
);


endmodule
