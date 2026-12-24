// SPDX-License-Identifier: GPL-3.0-or-later
/*  KanekoPandora_MiSTer — game top level
    Author: Umberto Parisi (rmonic79)
    Kaneko hardware with the PANDORA sprite chip, 3x Z80 @6MHz + YM2203, selected by game_id (MRA index=1):
      00 DJ Boy      (djboy.cpp)    MCU 8051 BEAST, 1 BG 64x32, 2x OKI M6295 1.5 MHz
      01 Heavy Unit  (hvyunit.cpp)  MCU 8751 MERMAID (same ports as the BEAST), 1 BG 32x32, no OKI
      02 Air Buster  (airbustr.cpp) no MCU, CALC1 on the main CPU, 2 BG 32x32, 1x OKI 3 MHz
    Reference: docs/multigame_plan.md + reference/*.cpp (MAME master)

    Memory:
      DDR3 (ddram_4port): main/sub/sound ROM (port 1/2/3, 8-bit cache line) + OKI (port 4/5)
      SDRAM (rmSdram, kp_sdram.sv): sprite ROM (bank 0) + BG tiles (bank 1)
      BRAM: MCU ROM 4KB (inside rm8051), VRAM 4KB, palette 1024x16, shared 8KB, main RAM 8KB, sub RAM 8KB,
            sndram 8KB, spriteram/shadow/framebuffer inside kaneko_pandora

    Savestate: rtl/ss scheme. rmZ80 and rmYM2203 with their own savestate (rmYM2203 via
    ss_chip_slave), rmMSM6295 x2 via ss_chip_slave, rm8051 with its own savestate (state +
    internal RAM). All hooks are marked [SS-HOOK].
*/

module kp_top #(
	// [SS-HOOK] ssbus chunk indices (assigned in Template.sv)
	parameter SS_IDX_Z80M   = -1,
	parameter SS_IDX_Z80S   = -1,
	parameter SS_IDX_Z80SND = -1,
	parameter SS_IDX_MRAM   = -1,
	parameter SS_IDX_SUBRAM = -1,
	parameter SS_IDX_SHARED = -1,
	parameter SS_IDX_VRAM   = -1,
	parameter SS_IDX_PALHI  = -1,
	parameter SS_IDX_PALLO  = -1,
	parameter SS_IDX_SPRRAM = -1,
	parameter SS_IDX_FB0    = -1,
	parameter SS_IDX_FB1    = -1,
	parameter SS_IDX_REGS   = -1,
	parameter SS_IDX_MCU    = -1,      // rm8051: state (auto_save_adaptor)
	parameter SS_IDX_MCURAM = -1,      // rm8051: 128-byte internal RAM (ss_ram_adaptor)
	parameter SS_IDX_SNDRAM = -1,
	parameter SS_IDX_OKIL   = -1,
	parameter SS_IDX_OKIR   = -1,
	parameter SS_IDX_YM     = -1      // rmYM2203: internal savestate (ss_chip_slave)
) (
	input         clk,
	input         reset,
	input         pause,

	// [SS-HOOK] savestate
	input         ss_ui_save,      // from savestate_ui
	input         ss_ui_load,
	output        ss_mgr_save,     // to the savestate manager (registered one clock, rm8051 needs no parking)
	output        ss_mgr_load,
	input         ss_pause,        // pause requested by the manager
	input         ss_busy,         // DMA in progress
	input         ss_cpu_reload,   // pulse at the end of a load (transient state machines back to idle)
	output        ss_idle,         // ddram_4port: ss_ddr_gate / DDR mux
	output        ss_want,
	input         ss_hold,
	ssbus_if.slave ss_z80m,
	ssbus_if.slave ss_z80s,
	ssbus_if.slave ss_z80snd,
	ssbus_if.slave ss_mram,
	ssbus_if.slave ss_subram,
	ssbus_if.slave ss_shared,
	ssbus_if.slave ss_vram,
	ssbus_if.slave ss_palhi,
	ssbus_if.slave ss_pallo,
	ssbus_if.slave ss_sprram,
	ssbus_if.slave ss_fb0,
	ssbus_if.slave ss_fb1,
	ssbus_if.slave ss_regs,
	ssbus_if.slave ss_mcu,
	ssbus_if.slave ss_mcuram,
	ssbus_if.slave ss_sndram,
	ssbus_if.slave ss_okil,
	ssbus_if.slave ss_okir,
	ssbus_if.slave ss_ym,

	// Input (active low) + DIP + set select
	input   [7:0] in0_port,
	input   [7:0] in1_port,
	input   [7:0] in2_port,
	input  [15:0] dsw_port,     // {DSW2, DSW1} = MAME port values (MRA)
	input   [7:0] game_id,      // MRA index=1 byte 0
	input   [7:0] set_var,      // MRA index=1 byte 1 (bankxor DJ Boy, 01 = Air Buster bootleg)

	// SDRAM ROM via bridge (toggle protocol)
	output [23:0] spr_rom_addr,
	output        spr_rom_req,
	input  [31:0] spr_rom_data,
	input         spr_rom_valid,
	output [23:0] bg_rom_addr,
	output        bg_rom_req,
	input  [31:0] bg_rom_data,
	input         bg_rom_valid,

	// ioctl download
	input         ioctl_download,
	input         ioctl_wr,
	input  [26:0] ioctl_addr,
	input  [15:0] ioctl_dout,
	input  [15:0] ioctl_index,
	output        ioctl_wait,

	// Video
	input   [9:0] render_x,
	input   [8:0] render_y,
	input         hblank_in,
	input         vblank_in,
	input         ce_pix,

	// Clock enables
	input         ce_z80,
	input         ce_z80x2,     // 12 MHz: rmZ80 cen (half a T-state per pulse)
	input         ce_mcu,
	input         ce_ym,
	input         ce_oki,

	// OSD
	input   [3:0] osd_sel_fm,
	input   [3:0] osd_sel_oki_l,
	input   [3:0] osd_sel_oki_r,
	input         layer_bg_en,
	input         layer_spr_en,

	// Audio
	output signed [15:0] audio_l,
	output signed [15:0] audio_r,
	output        paused_safe,

	// Air Buster watchdog expired: game reset (like the OSD Reset, RAM is kept)
	output reg    wdog_reset,

	output [23:0] rgb_out,

	// DDRAM HPS pins
	input         DDRAM_CLK,
	input         DDRAM_BUSY,
	output  [7:0] DDRAM_BURSTCNT,
	output [28:0] DDRAM_ADDR,
	input  [63:0] DDRAM_DOUT,
	input         DDRAM_DOUT_READY,
	output        DDRAM_RD,
	output [63:0] DDRAM_DIN,
	output  [7:0] DDRAM_BE,
	output        DDRAM_WE
);

// =========================================================================
// Game table. game_id = byte 0 of the MRA index=1 region, loaded
// before the ROMs (doc 16). Unknown id = DJ Boy.
//
//   id  game         main 8000-BFFF       spriteram  shared      NMI         MCU
//   00  DJ Boy       fixed+B000 / C000 bk  B000       E000-FFFF   sub->main   BEAST
//   01  Heavy Unit   bank 16K data&7       C000       E000-FFFF   main->sub   MERMAID
//   02  Air Buster   bank 16K data&7       C000       F000-FFFF   main->sub   — (CALC1)
//
//   id  sub bank   sub IRQ               main IRQ IM2 240/64   audio
//   00  data&0xF   vblank, ack intack    FD / FF               YM + 2 OKI 1.5MHz (06/07)
//   01  data&3     vblank, ack port 0E   FD / FF               YM
//   02  data&7     vblank vec. FD        FF / FD               YM + 1 OKI 3MHz (04)
// =========================================================================
localparam [7:0] GID_DJBOY    = 8'h00;
localparam [7:0] GID_HVYUNIT  = 8'h01;
localparam [7:0] GID_AIRBUSTR = 8'h02;

// game_id and set_var are static (written by the download while the core is in reset): the flags are
// registers, so the comparison does not enter the clk_sys paths to the CPUs.
// Initial values = those for game_id/set_var = 00.
reg cfg_hu = 1'b0, cfg_ab = 1'b0, cfg_dj = 1'b1;
// CALC1 (kaneko_hit type 0): airbustr and airbustrj yes; airbustrb (bootleg) no
reg cfg_calc1 = 1'b0;
// main bank XOR: djboy.cpp init_djboy 0x00 / init_djboyj 0x1F
reg [4:0] bankxor = 5'd0;
always @(posedge clk) begin
	cfg_hu    <= (game_id == GID_HVYUNIT);
	cfg_ab    <= (game_id == GID_AIRBUSTR);
	cfg_dj    <= (game_id != GID_HVYUNIT) && (game_id != GID_AIRBUSTR);
	cfg_calc1 <= (game_id == GID_AIRBUSTR) && (set_var != 8'h01);
	bankxor   <= ((game_id != GID_HVYUNIT) && (game_id != GID_AIRBUSTR)) ? set_var[4:0] : 5'd0;
end

// [SS-HOOK] REGS chunk: all of the game's glue registers in a single block (adaptor
// at the end of the file). regs_ld = load commit: every block that owns a register
// reloads it from regs_out with priority (this happens while the game is stopped).
localparam R_MBANK = 0,   R_SBANK = 5,   R_VREG  = 9,   R_SX8   = 17,  R_SY8   = 25,
           R_ABX0  = 33,  R_ABY0  = 41,  R_ABX1  = 49,  R_ABY1  = 57,  R_ABHB  = 65,
           R_ABFL  = 69,  R_ABCL  = 70,  R_SNDBK = 71,  R_SL    = 74,  R_SLP   = 82,
           R_SL2   = 83,  R_SL2P  = 91,  R_SUBL  = 92,  R_SUBLP = 100, R_BL    = 101,
           R_BLP   = 109, R_MIRQP = 110, R_MIRQV = 111, R_NMI   = 119, R_SIRQP = 126,
           R_WDOG  = 127, R_CALC  = 152, R_WRBUF = 328, R_BITS  = 329;
wire [R_BITS-1:0] regs_out;
wire              regs_ld;

// =========================================================================
// Frame-aligned pause (freeze at vblank)
// =========================================================================
// [SS-HOOK] once the savestate has requested the pause and the game is already stopped, it
// stays stopped until ss_pause falls, otherwise memory_stream would see changing state.
reg paused_safe_r;
always @(posedge clk) begin
	if (reset)          paused_safe_r <= 1'b0;
	else if (vblank_in) begin
		if (ss_pause & paused_safe_r) paused_safe_r <= 1'b1;
		else                          paused_safe_r <= pause | ss_pause;
	end
end
assign paused_safe = paused_safe_r;

// timing edges
reg hblank_d, vblank_d;
always @(posedge clk) begin
	hblank_d <= hblank_in;
	vblank_d <= vblank_in;
end
wire line_start  = hblank_in & ~hblank_d;
wire vblank_rise = vblank_in & ~vblank_d;

// =========================================================================
// Download: DDR3 (CPU ROM + OKI, ioctl < 0x100000) + BEAST BRAM (0xA0000-0xA0FFF)
// DDR3 layout = ioctl layout (docs/djboy_memory_map.md)
// =========================================================================
reg         ddr_we_req = 1'b0;
wire        ddr_we_ack;
reg  [27:0] ddr_wraddr;
reg  [15:0] ddr_wdata;
wire        ddr_we_pending = (ddr_we_req != ddr_we_ack);

// ============================================================
// BEAST ROM 4KB (beast.9s) → MCU internal BRAM. ioctl range 0xA0000-0xA0FFF.
// WIDE=1: ioctl_dout = 1 word (2 ROM bytes). The 8051 maps its internal ROM from addr 0:
// byte address = (ioctl_addr - 0xA0000). The 2 bytes are written in 2 clk with their OWN pacing
// (beast_dl_busy → ioctl_wait): the HPS does not advance until both bytes are written.
// Rewritten 2026-07-25: the previous version had wrong address twiddling
// (beast_waddr[11:1] lost a bit) + pacing tied to the DDR → corrupted BEAST ROM →
// MCU boots wrong firmware → controls/coin do not get through. Now direct byte addressing.
// ============================================================
localparam [26:0] BEAST_BASE = 27'hA0000;
wire        beast_dl_hit = ioctl_download && (ioctl_index == 16'd0)
                        && (ioctl_addr >= BEAST_BASE) && (ioctl_addr < BEAST_BASE + 27'h1000);
wire [11:0] beast_byte0  = (ioctl_addr - BEAST_BASE);   // even byte (low)

reg  [11:0] beast_prog_addr;
reg  [ 7:0] beast_prog_din;
reg         beast_we;
reg  [ 7:0] beast_hi_byte;
reg         beast_wr_hi;      // phase: 0 = low byte in progress, 1 = high byte
reg         beast_dl_busy;

always @(posedge clk) begin
	beast_we <= 1'b0;
	if (reset && !ioctl_download) begin
		beast_dl_busy <= 1'b0;
		beast_wr_hi   <= 1'b0;
	end else if (!beast_dl_busy) begin
		// ready for a new BEAST word
		if (ioctl_wr && beast_dl_hit) begin
			beast_prog_addr <= {beast_byte0[11:1], 1'b0};   // low byte (even)
			beast_prog_din  <= ioctl_dout[7:0];
			beast_hi_byte   <= ioctl_dout[15:8];
			beast_we        <= 1'b1;
			beast_wr_hi     <= 1'b0;
			beast_dl_busy   <= 1'b1;                          // stall the HPS
		end
	end else begin
		// low byte already written (beast_we pulse on the previous clock): now the high byte
		if (!beast_wr_hi) begin
			beast_prog_addr <= {beast_prog_addr[11:1], 1'b1}; // high byte (odd)
			beast_prog_din  <= beast_hi_byte;
			beast_we        <= 1'b1;
			beast_wr_hi     <= 1'b1;
		end else begin
			beast_dl_busy <= 1'b0;                            // release the HPS
			beast_wr_hi   <= 1'b0;
		end
	end
end

// CPU/OKI ROM (everything except the BEAST) → DDR3. The BEAST does NOT go to DDR (only the MCU BRAM takes it).
wire ddr_dl_hit = ioctl_wr && ioctl_download && (ioctl_index == 16'd0)
               && (ioctl_addr < 27'h100000) && !beast_dl_hit;
always @(posedge clk) begin
	if (ddr_dl_hit) begin
		ddr_wraddr <= {1'b0, ioctl_addr};
		ddr_wdata  <= ioctl_dout;
		ddr_we_req <= ~ddr_we_req;
	end
end
assign ioctl_wait = ddr_we_pending | beast_dl_busy;

// =========================================================================
// Main Z80 — sprites/text. DDR3 ROM, PANDORA, RAM shared with the sub
//   DJ Boy     (djboy.cpp:378)    0000-AFFF ROM, B000 PANDORA, C000-DFFF bank 8K, E000-FFFF shared
//   Heavy Unit (hvyunit.cpp:407)  0000-7FFF ROM, 8000-BFFF bank 16K, C000 PANDORA, D000 RAM, E000-FFFF shared
//   Air Buster (airbustr.cpp:514) 0000-7FFF ROM, 8000-BFFF bank 16K, C000 PANDORA, D000-EFFF RAM
//                                 (CALC1 EFE0-EFF5), F000-FFFF shared
// =========================================================================
wire [15:0] main_A;
wire  [7:0] main_dout;
reg   [7:0] main_di;
wire        main_mreq_n, main_iorq_n, main_rd_n, main_wr_n, main_m1_n;
wire        main_wait_n;
reg   [4:0] main_bank = 5'd0;

wire main_intack = ~main_iorq_n & ~main_m1_n;
wire main_io_wr  = ~main_iorq_n & main_m1_n & ~main_wr_n;

// bank write: OUT (00) on all games, also OUT (01) on Heavy Unit (hvyunit.cpp:418)
always @(posedge clk) begin
	if (reset) main_bank <= 5'd0;
	else if (regs_ld) main_bank <= regs_out[R_MBANK +: 5];   // [SS-HOOK]
	else if (main_io_wr && ce_z80) begin
		if (cfg_dj && main_A[7:0] == 8'h00)
			main_bank <= main_dout[4:0] ^ bankxor;
		else if (!cfg_dj && (main_A[7:0] == 8'h00 || (cfg_hu && main_A[7:0] == 8'h01)))
			main_bank <= {2'b00, main_dout[2:0]};
	end
end

// regions
wire main_rom_sel = ~main_mreq_n & (cfg_dj ? (main_A < 16'hB000 || (main_A >= 16'hC000 && main_A < 16'hE000))
                                           : (main_A < 16'hC000));
wire main_pand_sel = ~main_mreq_n & (main_A[15:12] == (cfg_dj ? 4'hB : 4'hC));
wire main_shared_sel = ~main_mreq_n & (cfg_ab ? (main_A[15:12] == 4'hF)       // F000-FFFF
                                              : (main_A[15:13] == 3'b111));   // E000-FFFF
wire main_wram_sel = ~main_mreq_n & ((cfg_hu && main_A[15:12] == 4'hD) ||
                                     (cfg_ab && (main_A[15:12] == 4'hD || main_A[15:12] == 4'hE)));
// CALC1: writes also go to the RAM (calc1_w writes m_devram), reads come from the chip
wire main_calc_sel = ~main_mreq_n & cfg_calc1 & (main_A >= 16'hEFE0) & (main_A <= 16'hEFF5);

// DDR addr
wire [27:0] main_ddr_addr = cfg_dj ?
	((main_A[15:13] == 3'b110) ? {10'd0, main_bank, main_A[12:0]} :   // C000-DFFF bank
	                             {12'd0, main_A}) :
	((main_A[15:14] == 2'b10)  ? {11'd0, main_bank[2:0], main_A[13:0]} : // 8000-BFFF bank
	                             {12'd0, main_A});

// fetch FSM
reg  main_rd_req = 1'b0;
wire main_rd_ack;
wire [7:0] main_ddr_dout;
reg  [27:0] main_rdaddr;
wire main_rom_rd = main_rom_sel & ~main_rd_n;
// (rom_rd_d / refetch replaced, rmz80 branch)
// ROM read: the data on hand (ddram_4port dout) is valid for
// main_rdaddr when no request is in flight; if the CPU asks for another address, that address is
// requested and the CPU cen is withheld until it arrives (wait_n tied to 1, no RD edge).
// [SS-HOOK] after a load the data on hand belongs to another state: hold cleared, read again.
reg  main_rom_hold = 1'b0;
wire main_rom_hit  = main_rom_hold & (main_rd_req == main_rd_ack) & (main_rdaddr == main_ddr_addr);
wire main_rom_wait = main_rom_rd & ~main_rom_hit;
always @(posedge clk) begin
	if (reset | ss_cpu_reload) main_rom_hold <= 1'b0;
	else if ((main_rd_req == main_rd_ack) & main_rom_rd & ~main_rom_hit) begin
		main_rdaddr   <= main_ddr_addr;
		main_rd_req   <= ~main_rd_req;
		main_rom_hold <= 1'b1;
	end
end
assign main_wait_n = 1'b1;

// =========================================================================
// Sub Z80 — tilemap/palette/scroll/MCU. Reset driven by the MCU (P3.1) on DJ Boy and Heavy Unit
//   DJ Boy     (djboy.cpp:395)    C000 VRAM, D000-D3FF pal, D400-D8FF RAM, E000-FFFF shared
//   Heavy Unit (hvyunit.cpp:425)  C000 VRAM, D000-D1FF pal hi, D200-D7FF RAM, D800-D9FF pal lo,
//                                 DA00-DFFF RAM, E000-FFFF shared
//   Air Buster (airbustr.cpp:538) C000 VRAM, D000-D5FF pal, D600-EFFF RAM, F000-FFFF shared
// =========================================================================
wire [15:0] sub_A;
wire  [7:0] sub_dout;
reg   [7:0] sub_di;
wire        sub_mreq_n, sub_iorq_n, sub_rd_n, sub_wr_n, sub_m1_n;
wire        sub_wait_n;
reg   [3:0] sub_bank = 4'd0;
reg   [7:0] videoreg = 8'd0;
reg   [7:0] scrollx8 = 8'd0, scrolly8 = 8'd0;
// Air Buster: per-layer scroll + complemented high bits (airbustr.cpp:366 scrollregs_w),
// flip screen and sprite bitmap clear (sub port 00 bit4/bit5, airbustr.cpp:464)
reg   [7:0] ab_scrollx0 = 8'd0, ab_scrolly0 = 8'd0, ab_scrollx1 = 8'd0, ab_scrolly1 = 8'd0;
reg   [3:0] ab_highbits = 4'd0;
reg         ab_flip  = 1'b0;
reg         ab_clear = 1'b1;   // kan_pand.cpp device_reset: m_clear_bitmap = true

wire sub_intack = ~sub_iorq_n & ~sub_m1_n;
wire sub_io_wr  = ~sub_iorq_n & sub_m1_n & ~sub_wr_n;
wire sub_io_rd  = ~sub_iorq_n & sub_m1_n & ~sub_rd_n;

wire sub_rom_sel    = ~sub_mreq_n & (sub_A < 16'hC000);
wire sub_vram_sel   = ~sub_mreq_n & (sub_A[15:12] == 4'hC);
wire sub_pal_sel    = ~sub_mreq_n & (cfg_hu ? ((sub_A >= 16'hD000 && sub_A < 16'hD200) ||
                                               (sub_A >= 16'hD800 && sub_A < 16'hDA00)) :
                                     cfg_ab ?  (sub_A >= 16'hD000 && sub_A < 16'hD600) :
                                               (sub_A >= 16'hD000 && sub_A < 16'hD400));
wire sub_ram_sel    = ~sub_mreq_n & (cfg_hu ? ((sub_A >= 16'hD200 && sub_A < 16'hD800) ||
                                               (sub_A >= 16'hDA00 && sub_A < 16'hE000)) :
                                     cfg_ab ?  (sub_A >= 16'hD600 && sub_A < 16'hF000) :
                                               (sub_A >= 16'hD400 && sub_A < 16'hD900));
wire sub_shared_sel = ~sub_mreq_n & (cfg_ab ? (sub_A[15:12] == 4'hF) : (sub_A[15:13] == 3'b111));

// DDR addr: fixed 0x40000+A; bank 8000-BFFF
//   DJ Boy: entry<8 → ROM1, entry>=8 → ROM2 (0x50000); Heavy Unit data&3, Air Buster data&7
wire [27:0] sub_ddr_addr = (sub_A[15] & ~sub_A[14]) ?
	(!cfg_dj      ? (28'h40000 + {11'd0, sub_bank[2:0], sub_A[13:0]}) :
	 sub_bank[3]  ? (28'h50000 + {11'd0, sub_bank[2:0], sub_A[13:0]})
	              : (28'h40000 + {12'd0, sub_bank[1:0], sub_A[13:0]})) :
	(28'h40000 + {12'd0, sub_A});

reg  sub_rd_req = 1'b0;
wire sub_rd_ack;
wire [7:0] sub_ddr_dout;
reg  [27:0] sub_rdaddr;
wire sub_rom_rd = sub_rom_sel & ~sub_rd_n;
// (rom_rd_d / refetch replaced, rmz80 branch)
// ROM read: the data on hand (ddram_4port dout) is valid for
// sub_rdaddr when no request is in flight; if the CPU asks for another address, that address is
// requested and the CPU cen is withheld until it arrives (wait_n tied to 1, no RD edge).
// [SS-HOOK] after a load the data on hand belongs to another state: hold cleared, read again.
reg  sub_rom_hold = 1'b0;
wire sub_rom_hit  = sub_rom_hold & (sub_rd_req == sub_rd_ack) & (sub_rdaddr == sub_ddr_addr);
wire sub_rom_wait = sub_rom_rd & ~sub_rom_hit;
always @(posedge clk) begin
	if (reset | ss_cpu_reload) sub_rom_hold <= 1'b0;
	else if ((sub_rd_req == sub_rd_ack) & sub_rom_rd & ~sub_rom_hit) begin
		sub_rdaddr   <= sub_ddr_addr;
		sub_rd_req   <= ~sub_rd_req;
		sub_rom_hold <= 1'b1;
	end
end
assign sub_wait_n = 1'b1;

// sub port writes
always @(posedge clk) begin
	if (reset) begin
		sub_bank    <= 4'd0;
		videoreg    <= 8'd0;
		scrollx8    <= 8'd0;
		scrolly8    <= 8'd0;
		ab_scrollx0 <= 8'd0;
		ab_scrolly0 <= 8'd0;
		ab_scrollx1 <= 8'd0;
		ab_scrolly1 <= 8'd0;
		ab_highbits <= 4'd0;   // airbustr.cpp machine_reset: m_highbits = 0
		ab_flip     <= 1'b0;
		ab_clear    <= 1'b1;
	end else if (regs_ld) begin   // [SS-HOOK]
		sub_bank    <= regs_out[R_SBANK +: 4];
		videoreg    <= regs_out[R_VREG  +: 8];
		scrollx8    <= regs_out[R_SX8   +: 8];
		scrolly8    <= regs_out[R_SY8   +: 8];
		ab_scrollx0 <= regs_out[R_ABX0  +: 8];
		ab_scrolly0 <= regs_out[R_ABY0  +: 8];
		ab_scrollx1 <= regs_out[R_ABX1  +: 8];
		ab_scrolly1 <= regs_out[R_ABY1  +: 8];
		ab_highbits <= regs_out[R_ABHB  +: 4];
		ab_flip     <= regs_out[R_ABFL];
		ab_clear    <= regs_out[R_ABCL];
	end else if (sub_io_wr && ce_z80) begin
		if (cfg_ab) begin
			case (sub_A[7:0])
				8'h00: begin
					sub_bank <= {1'b0, sub_dout[2:0]};
					ab_flip  <= sub_dout[4];
					ab_clear <= sub_dout[5];
				end
				// offset = port-4: 0x00/0x04 scrolly[^1], 0x02/0x06 scrollx[^1], 0x08 ~highbits
				8'h04: ab_scrolly1 <= sub_dout;
				8'h06: ab_scrollx1 <= sub_dout;
				8'h08: ab_scrolly0 <= sub_dout;
				8'h0A: ab_scrollx0 <= sub_dout;
				8'h0C: ab_highbits <= ~sub_dout[3:0];
				default: ;
			endcase
		end else begin
			case (sub_A[7:0])
				8'h00: begin
					videoreg <= sub_dout;
					if (cfg_hu)                           sub_bank <= {2'b00, sub_dout[1:0]};
					else if ((sub_dout & 8'h0C) != 8'h04) sub_bank <= sub_dout[3:0];
				end
				8'h06: scrolly8 <= sub_dout;
				8'h08: scrollx8 <= sub_dout;
				default: ;
			endcase
		end
	end
end

// DJ Boy: scroll msb in videoreg[7:6] (x) and [5] (y)
wire [9:0] scrollx10 = {videoreg[7:6], scrollx8};
wire [8:0] scrolly9  = {videoreg[5], scrolly8};
// Heavy Unit: port0 bit6 = msb x, bit7 = msb y (hvyunit.cpp:231-232)
wire [8:0] hu_scrollx9 = {videoreg[6], scrollx8};
wire [8:0] hu_scrolly9 = {videoreg[7], scrolly8};
// Air Buster: layer L, msb y = highbits bit (3-2L), msb x = highbits bit (2-2L) (airbustr.cpp:381)
wire [8:0] ab_sx0 = {ab_highbits[2], ab_scrollx0};
wire [8:0] ab_sy0 = {ab_highbits[3], ab_scrolly0};
wire [8:0] ab_sx1 = {ab_highbits[0], ab_scrollx1};
wire [8:0] ab_sy1 = {ab_highbits[1], ab_scrolly1};

// =========================================================================
// Sound Z80 — YM2203 (+ 2x OKI DJ Boy, 1x OKI Air Buster). Bank 16K: data&7 (DJ Boy,
// Air Buster), data&3 (Heavy Unit, hvyunit.cpp:320). RAM C000-DFFF (Heavy Unit only C000-C7FF)
// =========================================================================
wire [15:0] snd_A;
wire  [7:0] snd_dout;
reg   [7:0] snd_di;
wire        snd_mreq_n, snd_iorq_n, snd_rd_n, snd_wr_n, snd_m1_n;
wire        snd_wait_n;
reg   [2:0] snd_bank = 3'd0;

wire snd_intack = ~snd_iorq_n & ~snd_m1_n;
wire snd_io_wr  = ~snd_iorq_n & snd_m1_n & ~snd_wr_n;
wire snd_io_rd  = ~snd_iorq_n & snd_m1_n & ~snd_rd_n;

wire snd_rom_sel = ~snd_mreq_n & (snd_A < 16'hC000);
wire snd_ram_sel = ~snd_mreq_n & (snd_A[15:13] == 3'b110);   // C000-DFFF

always @(posedge clk) begin
	if (reset) snd_bank <= 3'd0;
	else if (regs_ld) snd_bank <= regs_out[R_SNDBK +: 3];   // [SS-HOOK]
	else if (snd_io_wr && snd_A[7:0] == 8'h00 && ce_z80)
		snd_bank <= cfg_hu ? {1'b0, snd_dout[1:0]} : snd_dout[2:0];
end

wire [27:0] snd_ddr_addr = (snd_A[15] & ~snd_A[14]) ?
	(28'h80000 + {11'd0, snd_bank, snd_A[13:0]}) :
	(28'h80000 + {12'd0, snd_A});

reg  snd_rd_req = 1'b0;
wire snd_rd_ack;
wire [7:0] snd_ddr_dout;
reg  [27:0] snd_rdaddr;
wire snd_rom_rd = snd_rom_sel & ~snd_rd_n;
// (rom_rd_d / refetch replaced, rmz80 branch)
// ROM read: the data on hand (ddram_4port dout) is valid for
// snd_rdaddr when no request is in flight; if the CPU asks for another address, that address is
// requested and the CPU cen is withheld until it arrives (wait_n tied to 1, no RD edge).
// [SS-HOOK] after a load the data on hand belongs to another state: hold cleared, read again.
reg  snd_rom_hold = 1'b0;
wire snd_rom_hit  = snd_rom_hold & (snd_rd_req == snd_rd_ack) & (snd_rdaddr == snd_ddr_addr);
wire snd_rom_wait = snd_rom_rd & ~snd_rom_hit;
always @(posedge clk) begin
	if (reset | ss_cpu_reload) snd_rom_hold <= 1'b0;
	else if ((snd_rd_req == snd_rd_ack) & snd_rom_rd & ~snd_rom_hit) begin
		snd_rdaddr   <= snd_ddr_addr;
		snd_rd_req   <= ~snd_rd_req;
		snd_rom_hold <= 1'b1;
	end
end
assign snd_wait_n = 1'b1;

// =========================================================================
// Inter-CPU latches (MAME generic_latch_8)
// =========================================================================
// soundlatch: sub port02 → sound port04 (port06 on Air Buster) (pending = sound NMI)
reg [7:0] soundlatch_data = 8'd0;
reg       soundlatch_pending = 1'b0;
// soundlatch2 (Air Buster only, airbustr.cpp:556/579): sound port06 write → sub port02 read
reg [7:0] soundlatch2_data = 8'd0;
reg       soundlatch2_pending = 1'b0;
// sublatch: MCU (P0.1 rising, data P1) → sub port04 read
reg [7:0] sublatch_data = 8'd0;
reg       sublatch_pending = 1'b0;
// beastlatch (mermaidlatch on Heavy Unit): sub port04 write → MCU P1 (IRQ0, ack via P0.0=0)
reg [7:0] beastlatch_data = 8'd0;
reg       beastlatch_pending = 1'b0;

wire [7:0] beast_p0_o, beast_p1_o, beast_p2_o, beast_p3_o;
reg  [7:0] beast_p0_d;
always @(posedge clk) beast_p0_d <= beast_p0_o;

wire [7:0] snd_latch_port = cfg_ab ? 8'h06 : 8'h04;

always @(posedge clk) begin
	if (reset) begin
		soundlatch_pending  <= 1'b0;
		soundlatch2_pending <= 1'b0;
		sublatch_pending    <= 1'b0;
		beastlatch_pending  <= 1'b0;
	end else if (regs_ld) begin   // [SS-HOOK]
		soundlatch_data     <= regs_out[R_SL   +: 8];
		soundlatch_pending  <= regs_out[R_SLP];
		soundlatch2_data    <= regs_out[R_SL2  +: 8];
		soundlatch2_pending <= regs_out[R_SL2P];
		sublatch_data       <= regs_out[R_SUBL +: 8];
		sublatch_pending    <= regs_out[R_SUBLP];
		beastlatch_data     <= regs_out[R_BL   +: 8];
		beastlatch_pending  <= regs_out[R_BLP];
	end else begin
		// clear (read side)
		if (snd_io_rd && snd_A[7:0] == snd_latch_port) soundlatch_pending <= 1'b0;
		if (sub_io_rd && sub_A[7:0] == 8'h04 && !cfg_ab) sublatch_pending <= 1'b0;
		if (sub_io_rd && sub_A[7:0] == 8'h02 &&  cfg_ab) soundlatch2_pending <= 1'b0;
		if (snd_io_wr && snd_A[7:0] == 8'h06 && cfg_ab && ce_z80) begin
			soundlatch2_data    <= snd_dout;
			soundlatch2_pending <= 1'b1;
		end
		// beastlatch ack (MAME beast_p0_w:450 `if(BIT(~data,0)) acknowledge_w()`):
		// MAME acks on EVERY P0 write with bit0=0 (level on the data, not edge). The
		// previous falling-edge version LOST repeated acks with P0.0 already at 0 → pending
		// stayed set → the game did not accept the next command → "press several times".
		// Level `~P0.0` = faithful to MAME; separate_acknowledge makes the pending flag
		// clear only when the BEAST sets P0.0=0 (after reading), not before.
		// BEAST → sublatch on rising P0.1 (beast_p0_w:445)
		if (~beast_p0_d[1] & beast_p0_o[1]) begin
			sublatch_data    <= beast_p1_o;
			sublatch_pending <= 1'b1;
		end
		// set (write side) — AFTER the ack: a freshly written command wins over the ack.
		if (sub_io_wr && sub_A[7:0] == 8'h02 && ce_z80) begin
			soundlatch_data    <= sub_dout;
			soundlatch_pending <= 1'b1;
		end
		if (sub_io_wr && sub_A[7:0] == 8'h04 && !cfg_ab && ce_z80) begin
			beastlatch_data    <= sub_dout;
			beastlatch_pending <= 1'b1;
		end else if (~beast_p0_o[0]) begin
			// MCU ack (MAME generic_latch_8 separate_acknowledge, beast_p0_w:450):
			// pending rises on the sub write (above, priority) and falls when the
			// BEAST drives P0.0=0 (ack). Level `~P0.0`, NOT edge: the edge lost the
			// acks when the BEAST held P0.0=0 and wrote it again → pending stuck →
			// the game did not accept the following command → "press several times". The set above
			// (else if) guarantees that a freshly written command wins over the ack.
			beastlatch_pending <= 1'b0;
		end
	end
end

// beast_status (sub port 0C): bit2 = !sublatch_pending, bit3 = beastlatch_pending
wire [7:0] beast_status = {4'd0, beastlatch_pending, ~sublatch_pending & 1'b1, 2'b00};
// MAME NOTE: (sublatch->pending_r() ? 0x0 : 0x4) | (beastlatch->pending_r() ? 0x8 : 0x0)
// identical on Heavy Unit (hvyunit.cpp:266 mermaid_status_r)
// Air Buster sub port 0E (airbustr.cpp:482): 4 | soundlatch pending<<1 | !soundlatch2 pending
wire [7:0] ab_snd_status = {5'd0, 1'b1, soundlatch_pending, ~soundlatch2_pending};

// =========================================================================
// IRQ / NMI
// =========================================================================
// Main: IM2, vector 0xFD @ vblank rise (scanline 240), 0xFF @ scanline 64
// (djboy.cpp:606, hvyunit.cpp:604). Air Buster has the two vectors swapped (airbustr.cpp:701).
reg       main_irq_pending = 1'b0;
reg [7:0] main_irq_vector = 8'hFD;
reg       main_intack_d;
wire      line64_tick = line_start && (render_y == 9'd64);
always @(posedge clk) begin
	main_intack_d <= main_intack;
	if (reset) main_irq_pending <= 1'b0;
	else if (regs_ld) begin   // [SS-HOOK]
		main_irq_pending <= regs_out[R_MIRQP];
		main_irq_vector  <= regs_out[R_MIRQV +: 8];
	end else begin
		if (vblank_rise) begin
			main_irq_pending <= 1'b1;
			main_irq_vector  <= cfg_ab ? 8'hFF : 8'hFD;
		end else if (line64_tick) begin
			main_irq_pending <= 1'b1;
			main_irq_vector  <= cfg_ab ? 8'hFD : 8'hFF;   // Pandora "sprite end dma" (approximate MAME timing)
		end
		if (main_intack & ~main_intack_d) main_irq_pending <= 1'b0;
	end
end

// NMI: pulse (held low ~4 cen: the CPU samples NMI on cen).
//   DJ Boy: sub port 0A → main (djboy.cpp:411)
//   Heavy Unit / Air Buster: main port 02 → sub (hvyunit.cpp:419, airbustr.cpp:535)
reg [6:0] nmi_cnt = 7'd0;
always @(posedge clk) begin
	if (reset) nmi_cnt <= 7'd0;
	else if (regs_ld) nmi_cnt <= regs_out[R_NMI +: 7];   // [SS-HOOK]
	else if ( cfg_dj && sub_io_wr  && sub_A[7:0]  == 8'h0A) nmi_cnt <= 7'd127;
	else if (!cfg_dj && main_io_wr && main_A[7:0] == 8'h02) nmi_cnt <= 7'd127;
	else if (nmi_cnt != 7'd0) nmi_cnt <= nmi_cnt - 7'd1;
end
wire main_nmi_n = ~(cfg_dj & (nmi_cnt != 7'd0));
wire sub_nmi_n  = ~(~cfg_dj & (nmi_cnt != 7'd0));

// Sub: IRQ0 at vblank. DJ Boy irq0_line_hold and Air Buster HOLD_LINE (vector 0xFD,
// airbustr.cpp:712): drops at intack. Heavy Unit irq0_line_assert: stays high until
// the sub writes port 0E (hvyunit.cpp:445 sub_ack_w).
reg  sub_irq_pending = 1'b0;
reg  sub_intack_d;
always @(posedge clk) begin
	sub_intack_d <= sub_intack;
	if (reset) sub_irq_pending <= 1'b0;
	else if (regs_ld) sub_irq_pending <= regs_out[R_SIRQP];   // [SS-HOOK]
	else begin
		if (vblank_rise) sub_irq_pending <= 1'b1;
		if (cfg_hu) begin
			if (sub_io_wr && sub_A[7:0] == 8'h0E) sub_irq_pending <= 1'b0;
		end else if (sub_intack & ~sub_intack_d) sub_irq_pending <= 1'b0;
	end
end

// Sound: IRQ from the YM2203 (level), NMI from soundlatch pending
wire ym_irq_n;
wire snd_nmi_n = ~soundlatch_pending;

// =========================================================================
// BRAM: shared 8KB, VRAM 4KB, palette 1024x16 (2x 1024x8), main RAM 8KB, sub RAM 8KB,
//       sndram 8KB
// =========================================================================
// shared main↔sub: rmRam_dp (rm_module/rmRam), true dual port, one port per CPU.
// Air Buster: only 4KB F000-FFFF (upper half), DJ Boy / Heavy Unit 8KB E000-FFFF.
wire [7:0] shared_q_main, shared_q_sub;
wire [12:0] shared_addr_main = cfg_ab ? {1'b1, main_A[11:0]} : main_A[12:0];
wire [12:0] shared_addr_sub  = cfg_ab ? {1'b1, sub_A[11:0]}  : sub_A[12:0];
// [SS-HOOK] adaptor on the main CPU port (CPUs stopped during the DMA)
wire        shared_we_o;
wire [12:0] shared_addr_o;
wire  [7:0] shared_din_o;
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(13), .SS_IDX(SS_IDX_SHARED)) u_ss_shared (
	.clk(clk),
	.wren_in(main_shared_sel & ~main_wr_n), .addr_in(shared_addr_main), .wdata_in(main_dout),
	.wren_out(shared_we_o), .addr_out(shared_addr_o), .wdata_out(shared_din_o),
	.q_in(shared_q_main),
	.ssbus(ss_shared)
);
rmRam_dp #(.AW(13), .DW(8)) u_shared (
	.clk_a  (clk),
	.addr_a (shared_addr_o),
	.din_a  (shared_din_o),
	.we_a   (shared_we_o),
	.dout_a (shared_q_main),
	.clk_b  (clk),
	.addr_b (shared_addr_sub),
	.din_b  (sub_dout),
	.we_b   (sub_shared_sel & ~sub_wr_n),
	.dout_b (shared_q_sub)
);

// main work RAM: Heavy Unit D000-DFFF, Air Buster D000-EFFF (A[12:0] distinguishes the two pages)
reg [7:0] mainram [0:8191];
reg [7:0] mainram_q;
// [SS-HOOK] adaptor on the CPU port: same address for write and read
wire        mram_we_o;
wire [12:0] mram_addr_o;
wire  [7:0] mram_din_o;
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(13), .SS_IDX(SS_IDX_MRAM)) u_ss_mram (
	.clk(clk),
	.wren_in(main_wram_sel & ~main_wr_n), .addr_in(main_A[12:0]), .wdata_in(main_dout),
	.wren_out(mram_we_o), .addr_out(mram_addr_o), .wdata_out(mram_din_o),
	.q_in(mainram_q),
	.ssbus(ss_mram)
);
always @(posedge clk) begin
	if (mram_we_o) mainram[mram_addr_o] <= mram_din_o;
	mainram_q <= mainram[mram_addr_o];
end

// Air Buster watchdog: airbustr.cpp:802 WATCHDOG_TIMER 3 s (machine soft reset),
// reloaded by reading CALC1 register 0 (kaneko_hit.cpp:157, EFE0/EFE1).
// It is really needed: on a cold boot (signature missing at D000) the main CPU writes the signature, draws
// the sprite grid and stops at `37E4: jp $37E4` with interrupts disabled; only the
// watchdog restarts it, and after the warm reset the signature is present and the game starts. The bootleg
// (no CALC1 and no watchdog) has `37F3: jp $0000` in its place. Counted on ce_z80 (6 MHz):
// stopped in pause. During gameplay the game reads EFE0 on every interrupt (0x287B, 0x298B).
localparam [24:0] WDOG_TICKS = 25'd18_000_000;   // 3 s at 6 MHz
reg  [24:0] wdog_cnt = 25'd0;
wire        wdog_kick = main_calc_sel & ~main_rd_n & (main_A[4:1] == 4'd0);
always @(posedge clk) begin
	wdog_reset <= 1'b0;
	if (regs_ld) wdog_cnt <= regs_out[R_WDOG +: 25];   // [SS-HOOK]
	else if (reset || !cfg_calc1 || wdog_kick) wdog_cnt <= 25'd0;
	else if (ce_z80) begin
		if (wdog_cnt == WDOG_TICKS - 25'd1) begin
			wdog_cnt   <= 25'd0;
			wdog_reset <= 1'b1;
		end else
			wdog_cnt <= wdog_cnt + 25'd1;
	end
end

// Air Buster CALC1 (offset EFE0-EFF5)
wire [7:0] calc1_q;
wire [175:0] calc1_ss;   // [SS-HOOK]
kaneko_calc1 u_calc1 (
	.clk  (clk),
	.we   (main_calc_sel & ~main_wr_n & ce_z80),
	.addr (main_A[4:0]),
	.din  (main_dout),
	.dout (calc1_q),
	.ss_out(calc1_ss),
	.ss_in (regs_out[R_CALC +: 176]),
	.ss_ld (regs_ld)
);

// VRAM (port A sub, port B video)
reg [7:0] vram [0:4095];
reg [7:0] vram_q_sub, vram_q_bg;
wire [11:0] bg_vram_addr;
// [SS-HOOK] adaptor on the sub CPU port
wire        vram_we_o;
wire [11:0] vram_addr_o;
wire  [7:0] vram_din_o;
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(12), .SS_IDX(SS_IDX_VRAM)) u_ss_vram (
	.clk(clk),
	.wren_in(sub_vram_sel & ~sub_wr_n), .addr_in(sub_A[11:0]), .wdata_in(sub_dout),
	.wren_out(vram_we_o), .addr_out(vram_addr_o), .wdata_out(vram_din_o),
	.q_in(vram_q_sub),
	.ssbus(ss_vram)
);
always @(posedge clk) begin
	if (vram_we_o) vram[vram_addr_o] <= vram_din_o;
	vram_q_sub <= vram[vram_addr_o];
end
always @(posedge clk) vram_q_bg <= vram[bg_vram_addr];

// palette: 2x rmRam_dp 1024x8 (high byte / low byte of the 16-bit entry).
// port A = sub CPU (byte), port B = video. CPU map per game:
//   DJ Boy     D000-D3FF xRGB444 big endian (set_endianness BIG): even byte = high {x,R}
//   Heavy Unit D000-D1FF high byte (palette_ext), D800-D9FF low byte (write8_ext)
//   Air Buster D000-D5FF xGRB555 little endian (Z80 share default): even byte = low
wire [7:0] pal_hi_q_sub, pal_lo_q_sub;
wire [7:0] pal_hi_q, pal_lo_q;
reg  [9:0] pal_vidx;
reg  [9:0] pal_cpu_entry;
reg        pal_cpu_hi;
always @* begin
	if (cfg_hu) begin
		pal_cpu_entry = {1'b0, sub_A[8:0]};
		pal_cpu_hi    = ~sub_A[11];          // D000 → high, D800 → low
	end else if (cfg_ab) begin
		pal_cpu_entry = sub_A[10:1];
		pal_cpu_hi    = sub_A[0];
	end else begin
		pal_cpu_entry = {1'b0, sub_A[9:1]};
		pal_cpu_hi    = ~sub_A[0];
	end
end
reg        pal_cpu_hi_d;
always @(posedge clk) pal_cpu_hi_d <= pal_cpu_hi;
wire [7:0] pal_q_sub = pal_cpu_hi_d ? pal_hi_q_sub : pal_lo_q_sub;

// [SS-HOOK] adaptors on the sub CPU ports (one per byte)
wire       palhi_we_o, pallo_we_o;
wire [9:0] palhi_addr_o, pallo_addr_o;
wire [7:0] palhi_din_o, pallo_din_o;
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(10), .SS_IDX(SS_IDX_PALHI)) u_ss_palhi (
	.clk(clk),
	.wren_in(sub_pal_sel & ~sub_wr_n & pal_cpu_hi), .addr_in(pal_cpu_entry), .wdata_in(sub_dout),
	.wren_out(palhi_we_o), .addr_out(palhi_addr_o), .wdata_out(palhi_din_o),
	.q_in(pal_hi_q_sub),
	.ssbus(ss_palhi)
);
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(10), .SS_IDX(SS_IDX_PALLO)) u_ss_pallo (
	.clk(clk),
	.wren_in(sub_pal_sel & ~sub_wr_n & ~pal_cpu_hi), .addr_in(pal_cpu_entry), .wdata_in(sub_dout),
	.wren_out(pallo_we_o), .addr_out(pallo_addr_o), .wdata_out(pallo_din_o),
	.q_in(pal_lo_q_sub),
	.ssbus(ss_pallo)
);
rmRam_dp #(.AW(10), .DW(8)) u_pal_hi (
	.clk_a  (clk),
	.addr_a (palhi_addr_o),
	.din_a  (palhi_din_o),
	.we_a   (palhi_we_o),
	.dout_a (pal_hi_q_sub),
	.clk_b  (clk),
	.addr_b (pal_vidx),
	.din_b  (8'd0),
	.we_b   (1'b0),
	.dout_b (pal_hi_q)
);
rmRam_dp #(.AW(10), .DW(8)) u_pal_lo (
	.clk_a  (clk),
	.addr_a (pallo_addr_o),
	.din_a  (pallo_din_o),
	.we_a   (pallo_we_o),
	.dout_a (pal_lo_q_sub),
	.clk_b  (clk),
	.addr_b (pal_vidx),
	.din_b  (8'd0),
	.we_b   (1'b0),
	.dout_b (pal_lo_q)
);

// sub work RAM: DJ Boy D400-D8FF, Heavy Unit D200-D7FF + DA00-DFFF, Air Buster D600-EFFF.
// A[12:0] over 8KB: all D000-DFFF / E000-EFFF pages stay distinct.
reg [7:0] subram [0:8191];
reg [7:0] subram_q;
// [SS-HOOK]
wire        subram_we_o;
wire [12:0] subram_addr_o;
wire  [7:0] subram_din_o;
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(13), .SS_IDX(SS_IDX_SUBRAM)) u_ss_subram (
	.clk(clk),
	.wren_in(sub_ram_sel & ~sub_wr_n), .addr_in(sub_A[12:0]), .wdata_in(sub_dout),
	.wren_out(subram_we_o), .addr_out(subram_addr_o), .wdata_out(subram_din_o),
	.q_in(subram_q),
	.ssbus(ss_subram)
);
always @(posedge clk) begin
	if (subram_we_o) subram[subram_addr_o] <= subram_din_o;
	subram_q <= subram[subram_addr_o];
end

// sound RAM C000-DFFF
reg [7:0] sndram [0:8191];
reg [7:0] sndram_q;
// [SS-HOOK]
wire        sndram_we_o;
wire [12:0] sndram_addr_o;
wire  [7:0] sndram_din_o;
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(13), .SS_IDX(SS_IDX_SNDRAM)) u_ss_sndram (
	.clk(clk),
	.wren_in(snd_ram_sel & ~snd_wr_n), .addr_in(snd_A[12:0]), .wdata_in(snd_dout),
	.wren_out(sndram_we_o), .addr_out(sndram_addr_o), .wdata_out(sndram_din_o),
	.q_in(sndram_q),
	.ssbus(ss_sndram)
);
always @(posedge clk) begin
	if (sndram_we_o) sndram[sndram_addr_o] <= sndram_din_o;
	sndram_q <= sndram[sndram_addr_o];
end

// =========================================================================
// BEAST / MERMAID — 8051 MCU = rm8051, 4KB internal ROM from the MRA
// =========================================================================
// P2 in: selected by P0[3:2] (0=IN1/P1, 1=IN2/P2, 2=IN0/system)
reg [7:0] beast_p2_i;
always @* begin
	case (beast_p0_o[3:2])
		2'd0: beast_p2_i = in1_port;
		2'd1: beast_p2_i = in2_port;
		2'd2: beast_p2_i = in0_port;
		default: beast_p2_i = 8'hFF;
	endcase
end

// P3 in: [7:4] DSW column (sel P0[6:5]), [3] sublatch pending, [2] !beastlatch pending.
// DIPs inverted only on DJ Boy (djboy.cpp:488 `~m_port_dsw`); the MERMAID reads them directly
// (hvyunit.cpp:379). Otherwise MERMAID = BEAST: the firmware (mermaid.bin, disasm) always reads the
// latch with `orl p1,#FF; clr p0.0; mov a,p1; setb p0.0` and writes the sublatch with
// `mov p1,a; clr p0.1; setb p0.1`, like beast.9s → same port logic.
wire [7:0] dsw1_i = cfg_hu ? dsw_port[7:0]  : ~dsw_port[7:0];
wire [7:0] dsw2_i = cfg_hu ? dsw_port[15:8] : ~dsw_port[15:8];
reg [3:0] dsw_col;
always @* begin
	case (beast_p0_o[6:5])
		2'd0: dsw_col = {dsw2_i[4], dsw2_i[0], dsw1_i[4], dsw1_i[0]};
		2'd1: dsw_col = {dsw2_i[5], dsw2_i[1], dsw1_i[5], dsw1_i[1]};
		2'd2: dsw_col = {dsw2_i[6], dsw2_i[2], dsw1_i[6], dsw1_i[2]};
		2'd3: dsw_col = {dsw2_i[7], dsw2_i[3], dsw1_i[7], dsw1_i[3]};
	endcase
end
wire [7:0] beast_p3_i = {dsw_col, sublatch_pending, ~beastlatch_pending, 2'b00};
wire [7:0] beast_p1_i = ~beast_p0_o[0] ? beastlatch_data : 8'h00;

// rm8051 (rm_CPU/rm8051, clean room, cycle accurate): 1 cen = 1 oscillator period, 12 cen per machine
// cycle. cen = ce_mcu = 6 MHz, the chip clock (djboy.cpp:58, hvyunit.cpp:46), stopped in paused_safe.
// INT0 = P3.2 = !beastlatch pending (beast_p3_i[2]), INT1 = P3.3 = sublatch pending, as on the silicon.
// Port inputs as in the MAME drivers and the chip's firmware testbench (sim/main_fw.cpp).
// Air Buster has no MCU: the chip is held in reset and the sub does not depend on P3.1.
// [SS-HOOK] chip state = ss_dout (SSW bits) with auto_save_adaptor; 128-byte internal RAM through the
// ss_ram_* port with ss_ram_adaptor. Both with the chip stopped (ce_mcu = 0 in paused_safe), at any instant.
wire [rm8051_pkg::SSW-1:0] mcu_ss_in, mcu_ss_out;
wire        mcu_ss_wr;
wire  [6:0] mcu_ram_addr;
wire  [7:0] mcu_ram_din, mcu_ram_dout;
wire        mcu_ram_we;
auto_save_adaptor #(.N_BITS(rm8051_pkg::SSW), .SS_IDX(SS_IDX_MCU)) u_ss_mcu (
	.clk(clk), .ssbus(ss_mcu),
	.bits_in(mcu_ss_out), .bits_out(mcu_ss_in), .bits_wr(mcu_ss_wr)
);
ss_ram_adaptor #(.WIDTH(8), .WIDTHAD(7), .SS_IDX(SS_IDX_MCURAM)) u_ss_mcuram (
	.clk(clk),
	.wren_in(1'b0), .addr_in(7'd0), .wdata_in(8'd0),
	.wren_out(mcu_ram_we), .addr_out(mcu_ram_addr), .wdata_out(mcu_ram_din),
	.q_in(mcu_ram_dout),
	.ssbus(ss_mcuram)
);
wire mcu_ram_sel = ss_mcuram.access(SS_IDX_MCURAM);   // the ss_ram_* port takes the RAM only during the access

rm8051 u_beast (
	.clk        (clk),
	.cen        (ce_mcu),
	.rst        (reset | cfg_ab),
	.p0_i       (8'h00),
	.p1_i       (beast_p1_i),
	.p2_i       (beast_p2_i),
	.p3_i       (beast_p3_i),
	.p0_o       (beast_p0_o),
	.p1_o       (beast_p1_o),
	.p2_o       (beast_p2_o),
	.p3_o       (beast_p3_o),
	.x_addr     (),            // MOVX: neither firmware uses it
	.x_dout     (),
	.x_din      (8'hFF),
	.x_rd       (),
	.x_wr       (),
	.prog_addr  (beast_prog_addr),
	.prog_din   (beast_prog_din),
	.prog_we    (beast_we),
	.ss_load    (mcu_ss_wr),
	.ss_din     (mcu_ss_in),
	.ss_dout    (mcu_ss_out),
	.ss_ram_en  (mcu_ram_sel),
	.ss_ram_we  (mcu_ram_we),
	.ss_ram_addr(mcu_ram_addr),
	.ss_ram_din (mcu_ram_din),
	.ss_ram_dout(mcu_ram_dout)
);

// [SS-HOOK] sequence towards the manager: the chip can be saved at any instant, so the request passes
// straight through (registered by one clock) for all three games.
reg ss_mgr_save_r = 1'b0, ss_mgr_load_r = 1'b0;
always @(posedge clk) begin
	ss_mgr_save_r <= ~reset & ss_ui_save;
	ss_mgr_load_r <= ~reset & ss_ui_load;
end
assign ss_mgr_save = ss_mgr_save_r;
assign ss_mgr_load = ss_mgr_load_r;

// P3.1 = sub CPU reset (0 = reset active) — djboy.cpp beast_p3_w, hvyunit.cpp:392
wire sub_reset = reset | (~cfg_ab & ~beast_p3_o[1]);

// =========================================================================
// rmZ80 CPUs (rm_CPU/rmZ80, rmz80 branch). [SS-HOOK] full state of the three CPUs = 274-bit
// parallel ss_dout (docs/07 §4): loaded with ss_load on bits_wr, with the CPUs stopped (ce_z80 = 0
// during paused_safe, hence >= 2 clocks without cen after the load, as the contract requires).
// =========================================================================
wire [273:0] z80m_ss_in, z80m_ss_out, z80s_ss_in, z80s_ss_out, z80snd_ss_in, z80snd_ss_out;
wire         z80m_ss_wr, z80s_ss_wr, z80snd_ss_wr;
auto_save_adaptor #(.N_BITS(274), .SS_IDX(SS_IDX_Z80M)) u_ss_z80m (
	.clk(clk), .ssbus(ss_z80m),
	.bits_in(z80m_ss_out), .bits_out(z80m_ss_in), .bits_wr(z80m_ss_wr)
);
auto_save_adaptor #(.N_BITS(274), .SS_IDX(SS_IDX_Z80S)) u_ss_z80s (
	.clk(clk), .ssbus(ss_z80s),
	.bits_in(z80s_ss_out), .bits_out(z80s_ss_in), .bits_wr(z80s_ss_wr)
);
auto_save_adaptor #(.N_BITS(274), .SS_IDX(SS_IDX_Z80SND)) u_ss_z80snd (
	.clk(clk), .ssbus(ss_z80snd),
	.bits_in(z80snd_ss_out), .bits_out(z80snd_ss_in), .bits_wr(z80snd_ss_wr)
);
rmZ80 u_main_z80 (
	.clk       (clk),
	.cen       (ce_z80x2 & ~main_rom_wait),
	.rst       (reset),        // active HIGH
	.addr      (main_A),
	.data_in   (main_di),
	.data_out  (main_dout),
	.data_oe   (),
	.mreq_n    (main_mreq_n),
	.iorq_n    (main_iorq_n),
	.rd_n      (main_rd_n),
	.wr_n      (main_wr_n),
	.rfsh_n    (),
	.m1_n      (main_m1_n),
	.halt_n    (),
	.wait_n    (main_wait_n),
	.busreq_n  (1'b1),
	.busack_n  (),
	.int_n     (~main_irq_pending),
	.nmi_n     (main_nmi_n),
	.ss_load   (z80m_ss_wr),
	.ss_din    (z80m_ss_in),
	.ss_dout   (z80m_ss_out)
);

rmZ80 u_sub_z80 (
	.clk       (clk),
	.cen       (ce_z80x2 & ~sub_rom_wait),
	.rst       (sub_reset),        // active HIGH
	.addr      (sub_A),
	.data_in   (sub_di),
	.data_out  (sub_dout),
	.data_oe   (),
	.mreq_n    (sub_mreq_n),
	.iorq_n    (sub_iorq_n),
	.rd_n      (sub_rd_n),
	.wr_n      (sub_wr_n),
	.rfsh_n    (),
	.m1_n      (sub_m1_n),
	.halt_n    (),
	.wait_n    (sub_wait_n),
	.busreq_n  (1'b1),
	.busack_n  (),
	.int_n     (~sub_irq_pending),
	.nmi_n     (sub_nmi_n),
	.ss_load   (z80s_ss_wr),
	.ss_din    (z80s_ss_in),
	.ss_dout   (z80s_ss_out)
);

rmZ80 u_snd_z80 (
	.clk       (clk),
	.cen       (ce_z80x2 & ~snd_rom_wait),
	.rst       (reset),        // active HIGH
	.addr      (snd_A),
	.data_in   (snd_di),
	.data_out  (snd_dout),
	.data_oe   (),
	.mreq_n    (snd_mreq_n),
	.iorq_n    (snd_iorq_n),
	.rd_n      (snd_rd_n),
	.wr_n      (snd_wr_n),
	.rfsh_n    (),
	.m1_n      (snd_m1_n),
	.halt_n    (),
	.wait_n    (snd_wait_n),
	.busreq_n  (1'b1),
	.busack_n  (),
	.int_n     (ym_irq_n),
	.nmi_n     (snd_nmi_n),
	.ss_load   (z80snd_ss_wr),
	.ss_din    (z80snd_ss_in),
	.ss_dout   (z80snd_ss_out)
);

// =========================================================================
// Data-in mux (IM2/IM1 vector during intack)
// =========================================================================
wire        main_pand_cs;
wire  [7:0] pandora_cpu_dout;

always @* begin
	if (main_intack)          main_di = main_irq_vector;
	else if (main_calc_sel)   main_di = calc1_q;
	else if (main_pand_sel)   main_di = pandora_cpu_dout;
	else if (main_shared_sel) main_di = shared_q_main;
	else if (main_wram_sel)   main_di = mainram_q;
	else                      main_di = main_ddr_dout;   // ROM (fixed/bank)
end

always @* begin
	if (sub_intack)           sub_di = cfg_ab ? 8'hFD : 8'hFF;   // Air Buster IM2 vector FD
	else if (sub_vram_sel)    sub_di = vram_q_sub;
	else if (sub_pal_sel)     sub_di = pal_q_sub;
	else if (sub_ram_sel)     sub_di = subram_q;
	else if (sub_shared_sel)  sub_di = shared_q_sub;
	else if (sub_io_rd) begin
		if (cfg_ab) begin
			// airbustr.cpp:552 sub_io_map
			case (sub_A[7:0])
				8'h02:   sub_di = soundlatch2_data;
				8'h0E:   sub_di = ab_snd_status;
				8'h20:   sub_di = in1_port;
				8'h22:   sub_di = in2_port;
				8'h24:   sub_di = in0_port;
				default: sub_di = 8'hFF;
			endcase
		end else begin
			case (sub_A[7:0])
				8'h04:   sub_di = sublatch_data;
				8'h0C:   sub_di = beast_status;
				default: sub_di = 8'hFF;
			endcase
		end
	end
	else                      sub_di = sub_ddr_dout;
end

wire [7:0] ym_dout, oki_l_dout, oki_r_dout;
always @* begin
	if (snd_intack)           snd_di = 8'hFF;            // IM1
	else if (snd_ram_sel)     snd_di = sndram_q;
	else if (snd_io_rd) begin
		if (cfg_ab) begin
			// airbustr.cpp:573 sound_io_map
			case (snd_A[7:0])
				8'h02, 8'h03: snd_di = ym_dout;
				8'h04:        snd_di = oki_l_dout;
				8'h06:        snd_di = soundlatch_data;
				default:      snd_di = 8'hFF;
			endcase
		end else begin
			case (snd_A[7:0])
				8'h02, 8'h03: snd_di = ym_dout;
				8'h04:        snd_di = soundlatch_data;
				8'h06:        snd_di = cfg_dj ? oki_l_dout : 8'hFF;
				8'h07:        snd_di = cfg_dj ? oki_r_dout : 8'hFF;
				default:      snd_di = 8'hFF;
			endcase
		end
	end
	else                      snd_di = snd_ddr_dout;
end

// =========================================================================
// Audio: rmYM2203 (YM2203) + 2x rmMSM6295 (OKI, shared ROM in DDR3)
// =========================================================================
wire ym_cs   = ~snd_iorq_n & snd_m1_n & (snd_A[7:1] == 7'b0000001);   // 02-03
wire signed [17:0] ym_snd;   // FM (+-32393) + SSG (765 << 6 = 48960): 18 bit

// rmYM2203 (rm_Chip rmYamahaOPN_FM + rmYM2149), with its internal savestate: no more register
// shadow and replay on restore. Runs on ce_ym (3 MHz, = chip clock), stopped in safe pause
// as its savestate requires.
//
// "Seen once" write: rmZ80 holds WR low from T2A to the end of T3A, ce_ym can tick twice
// in that window; without the mask the chip latches twice, one of them with the bus in
// transition -> corrupted register -> crackle.
reg ym_wr_seen;
always @(posedge clk) begin
	if (reset)                         ym_wr_seen <= 1'b0;
	else if (snd_wr_n)                 ym_wr_seen <= 1'b0;   // Z80 released WR: re-arm
	else if (ce_ym & ym_cs & ~snd_wr_n) ym_wr_seen <= 1'b1;   // the chip has just latched
end
wire ym_wr_n = snd_wr_n | ym_wr_seen;

// SSG: D/A step of each channel (psg_lvl_*, 0..31) -> level 0..255 with the curve measured
// on MAME's output. Audio_Compare 13/11, ssgmame variant: matches MAME within
// +-0.4 dB.
function automatic [7:0] psg_lvl_mame;
	input [4:0] lvl;
	case (lvl)
		5'd0 : psg_lvl_mame = 8'd0  ;  5'd1 : psg_lvl_mame = 8'd0;
		5'd2 : psg_lvl_mame = 8'd1  ;  5'd3 : psg_lvl_mame = 8'd2;
		5'd4 : psg_lvl_mame = 8'd3  ;  5'd5 : psg_lvl_mame = 8'd3;
		5'd6 : psg_lvl_mame = 8'd4  ;  5'd7 : psg_lvl_mame = 8'd5;
		5'd8 : psg_lvl_mame = 8'd6  ;  5'd9 : psg_lvl_mame = 8'd7;
		5'd10: psg_lvl_mame = 8'd8  ;  5'd11: psg_lvl_mame = 8'd9;
		5'd12: psg_lvl_mame = 8'd11 ;  5'd13: psg_lvl_mame = 8'd13;
		5'd14: psg_lvl_mame = 8'd15 ;  5'd15: psg_lvl_mame = 8'd17;
		5'd16: psg_lvl_mame = 8'd21 ;  5'd17: psg_lvl_mame = 8'd25;
		5'd18: psg_lvl_mame = 8'd29 ;  5'd19: psg_lvl_mame = 8'd33;
		5'd20: psg_lvl_mame = 8'd40 ;  5'd21: psg_lvl_mame = 8'd48;
		5'd22: psg_lvl_mame = 8'd56 ;  5'd23: psg_lvl_mame = 8'd64;
		5'd24: psg_lvl_mame = 8'd77 ;  5'd25: psg_lvl_mame = 8'd93;
		5'd26: psg_lvl_mame = 8'd109;  5'd27: psg_lvl_mame = 8'd127;
		5'd28: psg_lvl_mame = 8'd155;  5'd29: psg_lvl_mame = 8'd186;
		5'd30: psg_lvl_mame = 8'd220;  default: psg_lvl_mame = 8'd255;
	endcase
endfunction

wire signed [15:0] ym_fm_chip;   // rmYM2203 fm_snd
// rmYM2203 FM as is, unscaled: aligned to MAME's output with Audio_Compare 13/11 (with >>> 2
// it was x4 too low: Heavy Unit 4.00, DJ Boy 4.27, Air Buster 3.09 with gain 0x0B).
wire signed [15:0] ym_fm = ym_fm_chip;
wire        [ 9:0] ym_psg;
wire        [ 4:0] ym_lvl_a, ym_lvl_b, ym_lvl_c;
assign ym_psg = {2'b00, psg_lvl_mame(ym_lvl_a)} + {2'b00, psg_lvl_mame(ym_lvl_b)} + {2'b00, psg_lvl_mame(ym_lvl_c)};
assign ym_snd = ym_fm + $signed({1'b0, ym_psg, 6'd0});   // SSG x2: Heavy Unit 1.99, DJ Boy 2.03 (Audio_Compare 13/11)

// [SS-HOOK] rmYM2203 internal savestate: one ssbus slave (32-bit words, AW 10)
wire  [9:0] ss_ym_addr;
wire [31:0] ss_ym_wdata, ss_ym_rdata;
wire        ss_ym_we;
ss_chip_slave #(.SS_IDX(SS_IDX_YM), .AW(10)) u_ss_ym (
	.clk(clk), .rst(reset),
	.ss_addr(ss_ym_addr), .ss_wdata(ss_ym_wdata), .ss_we(ss_ym_we), .ss_rdata(ss_ym_rdata),
	.ssbus(ss_ym)
);

rmYM2203 u_ym2203 (
	.clk         (clk),
	.rst         (reset),
	.cen         (ce_ym),
	.din         (snd_dout),
	.addr        ({1'b0, snd_A[0]}),
	.cs_n        (~ym_cs),
	.wr_n        (ym_wr_n),
	.dout        (ym_dout),
	.irq_n       (ym_irq_n),
	.ct1         (),          // YM2151 only (rmYamahaFM 1.1): zero in the YM2203
	.ct2         (),
	// Air Buster reads the DIPs from the YM2203 ports (airbustr.cpp:785 DSW1/DSW2)
	.ioa_in      (cfg_ab ? dsw_port[7:0]  : 8'hFF),
	.iob_in      (cfg_ab ? dsw_port[15:8] : 8'hFF),
	.ioa_out     (),
	.iob_out     (),
	.ioa_oe      (),
	.iob_oe      (),
	.psg_a       (),
	.psg_b       (),
	.psg_c       (),
	.psg_lvl_a   (ym_lvl_a),
	.psg_lvl_b   (ym_lvl_b),
	.psg_lvl_c   (ym_lvl_c),
	.psg_snd     (),
	.fm_snd      (ym_fm_chip),
	.snd         (),
	.snd_left    (),
	.snd_right   (),
	.snd_sample  (),
	.adpcma_addr (),
	.adpcma_bank (),
	.adpcma_roe_n(),
	.adpcma_data (8'd0),
	.rhy_start   (144'd0),
	.rhy_end     (144'd0),
	.adpcmb_addr (),
	.adpcmb_roe_n(),
	.adpcmb_data (8'd0),
	.ss_addr     (ss_ym_addr),
	.ss_wdata    (ss_ym_wdata),
	.ss_we       (ss_ym_we),
	.ss_rdata    (ss_ym_rdata)
);

// OKI L/R = rmMSM6295 (rmOKI_MSM_ADPCM 1.1 = rm_Chip/Audio/rmOKI_MSM_ADPCM_Public fca3532).
//   DJ Boy: OKI L port 06, OKI R port 07, 1.5 MHz (12/8)
//   Air Buster: a single OKI (OKI L here) port 04, 3 MHz (12/4 = ce_ym), airbustr.cpp:793
//   Heavy Unit: no OKI
// Bus: the chip takes the byte on the RISING edge of WR and wants CS still low at that moment
// (two-stage synchronizers, docs/12 par. 1.6). WR = I/O write to the port, as before; CS = only
// the port address, without IORQ: IORQ rises together with WR, the address stays stable until the next T1.
wire oki_l_port = (cfg_dj && snd_A[7:0] == 8'h06) || (cfg_ab && snd_A[7:0] == 8'h04);
wire oki_r_port = cfg_dj && snd_A[7:0] == 8'h07;
wire oki_l_wrn = ~(snd_io_wr && oki_l_port);
wire oki_r_wrn = ~(snd_io_wr && oki_r_port);
wire ce_oki_l  = cfg_ab ? ce_ym : ce_oki;
wire [17:0] oki_l_rom_addr, oki_r_rom_addr;
wire  [7:0] oki_l_rom_data, oki_r_rom_data;
wire        oki_l_rom_ok, oki_r_rom_ok;
wire signed [13:0] oki_l_snd, oki_r_snd;
wire signed [13:0] oki_l_mix, oki_r_mix;
wire  [3:0] oki_l_busy, oki_r_busy;   // I0..I3: busy, bit 0 = channel 1
// chip snd_mix (1.1): sum of the four voices BEFORE the 12-bit clamp, signed, 0 at rest, same scale
// as snd (snd = clamped snd_mix). Unclamped as in MAME, user decision 24/12/2026: with snd the overlapping
// voices were clipped at 12 bits. Only remaining clamp: the 16-bit output (sat16), at MAME's level.
// Widths: {snd_mix, 2'b00} = +-32768 on 16 bits, x 8-bit gain = 25 bits (mix_okl), no overflow.
assign oki_l_snd = oki_l_mix;
assign oki_r_snd = oki_r_mix;
assign oki_l_dout = {4'hF, oki_l_busy};   // as in MAME: 0xF0 | busy
assign oki_r_dout = {4'hF, oki_r_busy};

// [SS-HOOK] rmMSM6295 internal savestate: one ssbus slave per chip (32-bit words)
localparam int OKI_SS_AW = rmOKIADPCM_pkg::ss_aw(rmOKIADPCM_pkg::ss_nwords(rmOKIADPCM_pkg::ss_build(
	rmOKIADPCM_pkg::V6295, 4, rmOKIADPCM_pkg::w_acc_of(rmOKIADPCM_pkg::M4), 0, 1'b0, 1'b0, 1'b0)));
wire [OKI_SS_AW-1:0] ss_okil_addr, ss_okir_addr;
wire [31:0] ss_okil_wdata, ss_okil_rdata, ss_okir_wdata, ss_okir_rdata;
wire        ss_okil_we, ss_okir_we;
ss_chip_slave #(.SS_IDX(SS_IDX_OKIL), .AW(OKI_SS_AW)) u_ss_okil (
	.clk(clk), .rst(reset),
	.ss_addr(ss_okil_addr), .ss_wdata(ss_okil_wdata), .ss_we(ss_okil_we), .ss_rdata(ss_okil_rdata),
	.ssbus(ss_okil)
);
ss_chip_slave #(.SS_IDX(SS_IDX_OKIR), .AW(OKI_SS_AW)) u_ss_okir (
	.clk(clk), .rst(reset),
	.ss_addr(ss_okir_addr), .ss_wdata(ss_okir_wdata), .ss_we(ss_okir_we), .ss_rdata(ss_okir_rdata),
	.ssbus(ss_okir)
);

// rmMSM6295 1.1, RESTART_ACTIVE = 1 (chip default). Two undocumented behaviours chosen as in MAME
// (user decision 15/11/2026):
//   - P_OVF = SAT: the predictor saturates at -2048..2047 (since 1.1 this is also the 6295 wrapper default). With WRAP
//     the Air Buster snare drum overflows and jumps to the opposite side: loud, dirty sound (tested on the MiSTer: builds
//     21:03 and 21:48 wrong, build 10:57 with SAT correct);
//   - attenuations 9..15 = silence (the chip default plays them like 8, -24 dB; MAME gives 0).
localparam rmOKIADPCM_pkg::att_tbl_t OKI_ATT_MAME = rmOKIADPCM_pkg::P6295_ATT_NUM_DFLT &
	{{(7*rmOKIADPCM_pkg::ATT_VW){1'b0}}, {(9*rmOKIADPCM_pkg::ATT_VW){1'b1}}};
rmMSM6295 #(.P_OVF(rmOKIADPCM_pkg::SAT), .P6295_ATT_NUM(OKI_ATT_MAME)) u_oki_l (
	.clk(clk), .cen(ce_oki_l), .rst(reset),
	.ss(1'b0),                 // pin7 LOW -> /165 (verified on PCB): in the chip ss = 0 -> 33 x 5
	.ibus_in(snd_dout), .ibus_out(oki_l_busy), .ibus_oe(),
	.cs_n(~oki_l_port), .wr_n(oki_l_wrn), .rd_n(~(snd_io_rd && oki_l_port)),
	.res_pin(1'b1),            // /RESET (active low): not driven by any port on these boards
	.rom_addr(oki_l_rom_addr), .rom_data(oki_l_rom_data), .rom_ok(oki_l_rom_ok),
	.snd(), .snd_mix(oki_l_mix), .snd_sample(),
	.ss_addr(ss_okil_addr), .ss_wdata(ss_okil_wdata), .ss_we(ss_okil_we), .ss_rdata(ss_okil_rdata),
	.tap_pred(), .tap_idx(), .tap_scur(), .tap_nib(), .tap_stb()
);

rmMSM6295 #(.P_OVF(rmOKIADPCM_pkg::SAT), .P6295_ATT_NUM(OKI_ATT_MAME)) u_oki_r (
	.clk(clk), .cen(ce_oki), .rst(reset),
	.ss(1'b0),
	.ibus_in(snd_dout), .ibus_out(oki_r_busy), .ibus_oe(),
	.cs_n(~oki_r_port), .wr_n(oki_r_wrn), .rd_n(~(snd_io_rd && oki_r_port)),
	.res_pin(1'b1),
	.rom_addr(oki_r_rom_addr), .rom_data(oki_r_rom_data), .rom_ok(oki_r_rom_ok),
	.snd(), .snd_mix(oki_r_mix), .snd_sample(),
	.ss_addr(ss_okir_addr), .ss_wdata(ss_okir_wdata), .ss_we(ss_okir_we), .ss_rdata(ss_okir_rdata),
	.tap_pred(), .tap_idx(), .tap_scur(), .tap_nib(), .tap_stb()
);

// OKI ROM → DDR3 port 4/5 adapters (32-bit, byte select from addr[1:0])
reg         okil_req = 1'b0, okir_req = 1'b0;
wire        okil_ack, okir_ack;
reg  [27:0] okil_addr, okir_addr;
wire [31:0] okil_dout32, okir_dout32;
reg  [17:0] okil_cached = ~18'd0, okir_cached = ~18'd0;

always @(posedge clk) begin
	if (reset) begin
		okil_cached <= ~18'd0;
		okir_cached <= ~18'd0;
	end else begin
		if (oki_l_rom_addr != okil_cached && okil_req == okil_ack) begin
			okil_addr   <= 28'hB0000 + {10'd0, oki_l_rom_addr};
			okil_cached <= oki_l_rom_addr;
			okil_req    <= ~okil_req;
		end
		if (oki_r_rom_addr != okir_cached && okir_req == okir_ack) begin
			okir_addr   <= 28'hB0000 + {10'd0, oki_r_rom_addr};
			okir_cached <= oki_r_rom_addr;
			okir_req    <= ~okir_req;
		end
	end
end
assign oki_l_rom_ok = (oki_l_rom_addr == okil_cached) && (okil_req == okil_ack);
assign oki_r_rom_ok = (oki_r_rom_addr == okir_cached) && (okir_req == okir_ack);

function [7:0] byte_sel32;
	input [31:0] d;
	input [1:0]  b;
	case (b)
		2'd0: byte_sel32 = d[7:0];
		2'd1: byte_sel32 = d[15:8];
		2'd2: byte_sel32 = d[23:16];
		2'd3: byte_sel32 = d[31:24];
	endcase
endfunction
assign oki_l_rom_data = byte_sel32(okil_dout32, okil_addr[1:0]);
assign oki_r_rom_data = byte_sel32(okir_dout32, okir_addr[1:0]);

// Mix + OSD gain (4.4 fixed). Default = MAME: YM 0.40→0x06, OKI 0.50→0x08.
function [11:0] osd_mul12;
	input [3:0] sel;
	case (sel)
		4'd0:  osd_mul12 = 12'd256;
		4'd1:  osd_mul12 = 12'd0;
		4'd2:  osd_mul12 = 12'd0;
		4'd3:  osd_mul12 = 12'd64;
		4'd4:  osd_mul12 = 12'd128;
		4'd5:  osd_mul12 = 12'd192;
		4'd6:  osd_mul12 = 12'd256;
		4'd7:  osd_mul12 = 12'd320;
		4'd8:  osd_mul12 = 12'd384;
		4'd9:  osd_mul12 = 12'd512;
		4'd10: osd_mul12 = 12'd640;
		4'd11: osd_mul12 = 12'd768;
		4'd12: osd_mul12 = 12'd1024;
		4'd13: osd_mul12 = 12'd1280;
		4'd14: osd_mul12 = 12'd1792;
		4'd15: osd_mul12 = 12'd2560;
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

// Default gains = MAME routes (4.4 fixed):
//   DJ Boy     YM 0.40 → 0x06, OKI L/R 0.50 → 0x08 (stereo)
//   Heavy Unit YM 0.80 → 0x0D (mono, hvyunit.cpp:672)
//   Air Buster YM FM 0.50 / SSG 0.25 → FM 0x08, SSG at half (airbustr.cpp:788-791), OKI 0.80 → 0x0D (mono)
//   Air Buster default FM 0x0B (+2.8 dB over MAME, music, user's choice); "MAME" in the OSD = 0x08.
//   Air Buster SSG 0x1D (x3.6, +11.2 dB over 0x08), scaled by the same OSD item as the FM: measured on the final
//   output against MAME in the demo (43.3-51.3 s, machine gun 57/53), 20 ms windows without OKI and with the SSG
//   dominant: with 0x14 MAME was still +3.3 dB above. Used only by Air Buster (DJ Boy and Heavy Unit use ym_snd).
wire [7:0] def_fm  = cfg_hu ? 8'h0D : cfg_ab ? 8'h0B : 8'h06;
wire [7:0] mame_fm = cfg_hu ? 8'h0D : cfg_ab ? 8'h08 : 8'h06;
wire [7:0] def_okl = cfg_ab ? 8'h0D : 8'h08;
wire [7:0] def_ssg = 8'h1D;
wire [7:0] g_fm  = osd_gain(osd_sel_fm,    def_fm,  mame_fm);
wire [7:0] g_ssg = osd_gain(osd_sel_fm,    def_ssg, def_ssg);
wire [7:0] g_okl = osd_gain(osd_sel_oki_l, def_okl, def_okl);
wire [7:0] g_okr = osd_gain(osd_sel_oki_r, 8'h08,   8'h08);

// signed products × gain(4.4) → >>4, sum, saturation
// Air Buster takes FM and SSG separately to give the SSG half of MAME's FM gain (0x08); DJ Boy and Heavy Unit
// sum them in ym_snd with the same weight.
wire signed [16:0] ym_psg_s = {2'b00, ym_psg, 5'd0};
wire signed [24:0] mix_ym  = cfg_ab ? ((($signed({1'b0, g_fm}) * ym_fm) >>> 4) + (($signed({1'b0, g_ssg}) * ym_psg_s) >>> 5))
                                    : ($signed({1'b0, g_fm})  * ym_snd) >>> 4;
// OKI x4 (>>> 2 instead of >>> 4): Audio_Compare 13/11, it was x4 below MAME (DJ Boy 4.00, Air Buster 3.25)
wire signed [24:0] mix_okl = ($signed({1'b0, g_okl}) * $signed({oki_l_snd, 2'b00})) >>> 2;
wire signed [24:0] mix_okr = ($signed({1'b0, g_okr}) * $signed({oki_r_snd, 2'b00})) >>> 2;

// Air Buster mono: its single OKI on both channels
wire signed [24:0] sum_l = mix_ym + mix_okl;
wire signed [24:0] sum_r = mix_ym + (cfg_ab ? mix_okl : mix_okr);

function signed [15:0] sat16;
	input signed [24:0] v;
	sat16 = (v > 25'sd32767) ? 16'sd32767 : (v < -25'sd32768) ? -16'sd32768 : v[15:0];
endfunction
assign audio_l = sat16(sum_l);
assign audio_r = sat16(sum_r);

// =========================================================================
// DDR3: ddram_4port (port1/2/3 = Z80 ROM, port4/5 = OKI)
// =========================================================================
ddram_4port u_ddram (
	.DDRAM_CLK       (DDRAM_CLK),
	.DDRAM_BUSY      (DDRAM_BUSY),
	.DDRAM_BURSTCNT  (DDRAM_BURSTCNT),
	.DDRAM_ADDR      (DDRAM_ADDR),
	.DDRAM_DOUT      (DDRAM_DOUT),
	.DDRAM_DOUT_READY(DDRAM_DOUT_READY),
	.DDRAM_RD        (DDRAM_RD),
	.DDRAM_DIN       (DDRAM_DIN),
	.DDRAM_BE        (DDRAM_BE),
	.DDRAM_WE        (DDRAM_WE),

	.wraddr  (ddr_wraddr),
	.din     (ddr_wdata),
	.we_byte (1'b0),
	.we_req  (ddr_we_req),
	.we_ack  (ddr_we_ack),

	.rdaddr  (main_rdaddr),
	.dout    (main_ddr_dout),
	.rd_req  (main_rd_req),
	.rd_ack  (main_rd_ack),

	.rdaddr2 (sub_rdaddr),
	.dout2   (sub_ddr_dout),
	.rd_req2 (sub_rd_req),
	.rd_ack2 (sub_rd_ack),

	.rdaddr3 (snd_rdaddr),
	.dout3   (snd_ddr_dout),
	.rd_req3 (snd_rd_req),
	.rd_ack3 (snd_rd_ack),

	.rdaddr4 (okil_addr),
	.dout4   (okil_dout32),
	.rd_req4 (okil_req),
	.rd_ack4 (okil_ack),

	.rdaddr5 (okir_addr),
	.dout5   (okir_dout32),
	.rd_req5 (okir_req),
	.rd_ack5 (okir_ack),

	.rdaddr6 (28'd0), .rd_req6 (1'b0), .dout6 (), .rd_ack6 (),
	.rdaddr7 (28'd0), .rd_req7 (1'b0), .dout7 (), .rd_ack7 (),
	.rdaddr8 (28'd0), .rd_req8 (1'b0), .dout8 (), .rd_ack8 (),
	.rdaddr9 (28'd0), .rd_req9 (1'b0), .dout9 (), .rd_ack9 (),

	.cpaddr  (28'd0),
	.cpdout  (),
	.cpwr    (),
	.cpreq   (1'b0),
	.cpbusy  (),

	// [SS-HOOK] arbitration with the savestate (ss_ddr_gate + mux in Template.sv)
	.ss_idle (ss_idle),
	.ss_want (ss_want),
	.ss_hold (ss_hold)
);

// =========================================================================
// Video: PANDORA + BG + compositing + palette
// =========================================================================
assign main_pand_cs = main_pand_sel;

// render_y has a +1 lookahead (Template.sv: render_y = vcnt+1, doc 02). The line physically
// DISPLAYED now = vcnt = render_y-1.
// BG: the line buffer swaps at EVERY line_start (end of active line vcnt): the line prepared
// in that period is displayed after the NEXT line_start, i.e. on active line
// vcnt+2 = render_y+1. Same screen line ↔ tilemap y mapping as before, but with
// a whole scanline of time per line (2 layers on Air Buster) instead of only the hblank.
wire [8:0] bg_prep_line = render_y + 9'd1;
// disp_line is used only for the PANDORA framebuffer read address: registered (1 clk
// after render_y); the pixel is sampled on ce_pix 8 clk later (48 MHz), the chain reaches the
// palette on the 5th edge.
reg  [8:0] disp_line;
always @(posedge clk) disp_line <= render_y - 9'd1;

wire [7:0] spr_pen;
wire [8:0] bg_pen;

// Per-game BG parameters (MAME tilemap: tilemap x = screen x + scroll - dx, doc 14)
//   DJ Boy     scrollx 10 bit - 0x391 (djboy.cpp:303), VRAM code 000 / attr 800, 64 col
//   Heavy Unit scrollx 9 bit + 96 (SX_POS, hvyunit.cpp:228), VRAM code 000 / attr 400
//   Air Buster scrolldx 0x094 / flip 0x06a, scrolldy 0x100 / flip 0x1ff (airbustr.cpp:405).
//              Flip (tilemap.cpp effective_rowscroll, extent 256): logical x = scroll + 0x95 - sx
//              → x0 (logical x of sx=255) = scroll - 0x6a; logical y = scroll + 0x100 - sy.
//              Layer A = L0 (C800/CC00, opaque, palette +256), layer B = L1 (C000/C400)
wire       bg_flip = cfg_ab & ab_flip;
wire [9:0] bg_x0_a   = cfg_ab ? ({1'b0, ab_sx0} - (bg_flip ? 10'h06A : 10'h094)) :
                       cfg_hu ? ({1'b0, hu_scrollx9} + 10'd96) :
                                (scrollx10 - 10'h391);
wire [8:0] bg_yoff_a = cfg_ab ? (ab_sy0 + 9'h100) : cfg_hu ? hu_scrolly9 : scrolly9;
wire [9:0] bg_x0_b   = {1'b0, ab_sx1} - (bg_flip ? 10'h06A : 10'h094);
wire [8:0] bg_yoff_b = ab_sy1 + 9'h100;

// Pandora = framebuffer (real chip architecture). disp_y = screen line DISPLAYED
// now = vcnt = render_y-1. disp_x = column. The framebuffer is indexed by absolute
// pixel (py,px) like MAME's m_sprites_bitmap.
// [SS-HOOK] ss_restart on the falling edge of the DMA: after a load the frame is redrawn from the
// reloaded spriteram, after a save the frame skipped while the renderer was stopped is redrawn.
reg  ss_busy_d;
always @(posedge clk) ss_busy_d <= ss_busy;
wire pand_ss_wr_buf;
kaneko_pandora #(
	.SS_IDX_SRAM(SS_IDX_SPRRAM),
	.SS_IDX_FB0 (SS_IDX_FB0),
	.SS_IDX_FB1 (SS_IDX_FB1)
) u_pandora (
	.clk       (clk),
	.reset     (reset),
	.ss_hold     (ss_busy),
	.ss_restart  (ss_busy_d & ~ss_busy),
	.ss_wr_buf   (pand_ss_wr_buf),
	.ss_wr_buf_in(regs_out[R_WRBUF]),
	.ss_wr_buf_ld(regs_ld),
	.ss_sram     (ss_sprram),
	.ss_fb0      (ss_fb0),
	.ss_fb1      (ss_fb1),
	.cpu_cs    (main_pand_cs),
	.cpu_we    (main_pand_sel & ~main_wr_n),
	.cpu_addr  (main_A[11:0]),
	.cpu_din   (main_dout),
	.cpu_dout  (pandora_cpu_dout),
	.flip_screen (cfg_ab & ab_flip),
	.clear_bitmap(~cfg_ab | ab_clear),
	.vblank_in (vblank_in),
	.rom_addr  (spr_rom_addr),
	.rom_req   (spr_rom_req),
	.rom_data  (spr_rom_data),
	.rom_valid (spr_rom_valid),
	.disp_x    (render_x[7:0]),
	.disp_y    (disp_line[7:0]),
	.disp_pen  (spr_pen)
);

kp_bg u_bg (
	.clk       (clk),
	.reset     (reset),
	.cols64    (cfg_dj),
	.code_ext  (cfg_dj),
	.nib_lsb   (cfg_ab),          // airbustr.cpp gfx_8x8x4_row_2x2_group_packed_lsb
	.two_layers(cfg_ab),
	.flip      (bg_flip),
	.line_start(line_start),
	.prep_line (bg_prep_line),
	.x0_a      (bg_x0_a),
	.yoff_a    (bg_yoff_a),
	.vbase_a   (cfg_ab ? 12'h800 : 12'h000),
	.abase_a   (cfg_ab ? 12'hC00 : cfg_hu ? 12'h400 : 12'h800),
	.lbit_a    (cfg_ab),
	.x0_b      (bg_x0_b),
	.yoff_b    (bg_yoff_b),
	.vbase_b   (12'h000),
	.abase_b   (12'h400),
	.vram_addr (bg_vram_addr),
	.vram_q    (vram_q_bg),
	.rom_addr  (bg_rom_addr),
	.rom_req   (bg_rom_req),
	.rom_data  (bg_rom_data),
	.rom_valid (bg_rom_valid),
	.disp_x    (render_x[7:0]),
	.disp_pen  (bg_pen)
);

// Compositing: sprites over BG, pen 0 transparent. Palette bases:
//   DJ Boy / Heavy Unit: BG 0x000-0x0FF, sprites 0x100 (gfxdecode base 0x100)
//   Air Buster: L1 0x000-0x0FF, L0 0x100-0x1FF (color + 16), sprites 0x200 (base 512)
// sprite pen registered at the framebuffer output (BRAM without output register): one extra clk
// in the chain to the palette: palette address on the 5th edge, ce_pix on the 8th (48 MHz).
reg  [7:0] spr_pen_r;
always @(posedge clk) spr_pen_r <= spr_pen;
wire spr_opaque = layer_spr_en && (spr_pen_r[3:0] != 4'd0);
wire [8:0] bg_pen_eff = layer_bg_en ? bg_pen : 9'd0;
// registered: the pixel is sampled on ce_pix, 8 clk after render_x changes (48 MHz), and the
// fb/line buffer -> pal_vidx -> palette chain arrives on the 5th edge: same RGB on every ce_pix.
always @(posedge clk) pal_vidx <= spr_opaque ? {cfg_ab, ~cfg_ab, spr_pen_r} : {1'b0, bg_pen_eff};

// palette out (1 clk) → RGB888
//   xRGB444 (DJ Boy, Heavy Unit): R = high[3:0], G = low[7:4], B = low[3:0], nibble dup
//   xGRB555 (Air Buster, emupal.h xGGGGGRRRRRBBBBB): pal5bit = {c, c[4:2]}
wire [15:0] pal_w  = {pal_hi_q, pal_lo_q};
wire [4:0]  pal5_r = pal_w[9:5];
wire [4:0]  pal5_g = pal_w[14:10];
wire [4:0]  pal5_b = pal_w[4:0];
wire [3:0]  pal_r = pal_hi_q[3:0];
wire [3:0]  pal_g = pal_lo_q[7:4];
wire [3:0]  pal_b = pal_lo_q[3:0];
reg [23:0] rgb_q;
always @(posedge clk) if (ce_pix)
	rgb_q <= cfg_ab ? {pal5_r, pal5_r[4:2], pal5_g, pal5_g[4:2], pal5_b, pal5_b[4:2]}
	                : {pal_r, pal_r, pal_g, pal_g, pal_b, pal_b};
assign rgb_out = rgb_q;

// =========================================================================
// [SS-HOOK] REGS chunk: glue registers (layout = localparam R_* at the top of the file,
// from bit 0 upward). The commit (regs_ld) reloads them into the blocks that own them.
// =========================================================================
auto_save_adaptor #(.N_BITS(R_BITS), .SS_IDX(SS_IDX_REGS)) u_ss_regs (
	.clk(clk), .ssbus(ss_regs),
	.bits_in ({pand_ss_wr_buf, calc1_ss, wdog_cnt, sub_irq_pending, nmi_cnt,
	           main_irq_vector, main_irq_pending,
	           beastlatch_pending, beastlatch_data, sublatch_pending, sublatch_data,
	           soundlatch2_pending, soundlatch2_data, soundlatch_pending, soundlatch_data,
	           snd_bank, ab_clear, ab_flip, ab_highbits,
	           ab_scrolly1, ab_scrollx1, ab_scrolly0, ab_scrollx0,
	           scrolly8, scrollx8, videoreg, sub_bank, main_bank}),
	.bits_out(regs_out),
	.bits_wr (regs_ld)
);

endmodule
