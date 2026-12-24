// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) Umberto Parisi (rmonic79). GPL v3 or later.
//
/*  raiden_ss_manager.sv — frame-aligned savestate coordinator.
    GPL-3.

    Problem #1 (solved): wiring ss_save/ss_load directly to save_state_data
    starts the DMA in the MIDDLE OF A FRAME → incoherent capture. Solution: pause FIRST
    (frame-aligned to vblank), THEN trigger the DMA.

    Problem #2 (broken RESTORE, audit 2026-07-15): the CPU reset must NOT
    fire when the CPU slave finishes loading (in the MIDDLE of the load, while the following
    slaves — sub CPU, z80_ram — are still loading). The CPUs would restart
    from an INCOHERENT system state (frozen video; the sub CPU drives the palette → b&w).
    Solution: CPU reset in a DEDICATED phase,
    AFTER the whole load has finished (ss_busy 1→0), with the game STILL stopped.
    → after the load DMA, I enter state S_RELOAD: I pulse ss_cpu_reload, extended to
      ALL the CPUs (which reload their registers from SS_CPU on reset), then I release the pause.

    Sequence:
      SAVE:  IDLE →(ss_save)→ WAIT(paused_safe) → TRIG(write_start) → RUN(busy) → IDLE
      LOAD:  IDLE →(ss_load)→ WAIT(paused_safe) → TRIG(read_start)  → RUN(busy)
                 → RELOAD(ss_cpu_reload N cycles, all RAMs coherent) → IDLE
      ss_pause stays high for the whole sequence (until the end of RELOAD in the load).
*/

`timescale 1ns / 1ps

module raiden_ss_manager (
	input  wire clk,
	input  wire reset,

	input  wire ss_save,        // pulse from savestate_ui
	input  wire ss_load,        // pulse from savestate_ui
	input  wire paused_safe,    // effective frame-aligned pause (from the top)
	input  wire ss_busy,        // save_state_data.busy (DMA in progress)
	input  wire slot_empty,     // 1 = the load found a NEVER-WRITTEN slot

	output reg  ss_pause,       // pause request (ORed into the top's paused_safe)
	output reg  write_start,    // → save_state_data.write_start (pulse)
	output reg  read_start,     // → save_state_data.read_start  (pulse)
	output reg  ss_cpu_reload   // pulse after a load (in this core: clears the ROM-read hold registers in kp_top)
);

localparam S_IDLE = 3'd0, S_WAIT = 3'd1, S_TRIG = 3'd2, S_RUN = 3'd3, S_RELOAD = 3'd4;
reg [2:0] state;
reg       is_load;             // 1=load, 0=save

// duration of the post-load pulse: 8 cycles.
localparam RELOAD_CYCLES = 5'd8;
reg [4:0] reload_cnt;

always @(posedge clk) begin
	if (reset) begin
		state         <= S_IDLE;
		ss_pause      <= 1'b0;
		write_start   <= 1'b0;
		read_start    <= 1'b0;
		ss_cpu_reload <= 1'b0;
		is_load       <= 1'b0;
		reload_cnt    <= 5'd0;
	end else begin
		write_start <= 1'b0;   // default: 1-cycle pulse
		read_start  <= 1'b0;

		case (state)
			S_IDLE: begin
				if (ss_save | ss_load) begin
					ss_pause <= 1'b1;          // request pause
					is_load  <= ss_load;
					state    <= S_WAIT;
				end
			end

			S_WAIT: begin
				// wait for the pause to be EFFECTIVE (frame-aligned, game stopped)
				if (paused_safe) begin
					if (is_load) read_start  <= 1'b1;   // trigger memory_stream
					else         write_start <= 1'b1;
					state <= S_TRIG;
				end
			end

			S_TRIG: begin
				// wait for save_state_data to raise busy (DMA started)
				if (ss_busy) state <= S_RUN;
			end

			S_RUN: begin
				// DMA in progress: hold the pause while busy is high
				if (~ss_busy) begin
					if (is_load && !slot_empty) begin
						// LOAD finished: ALL RAMs are coherent. Now (and ONLY now) the post-load pulse
						// is raised (the CPU registers are already reloaded by their auto_save_adaptor).
						ss_cpu_reload <= 1'b1;
						reload_cnt    <= 5'd0;
						state         <= S_RELOAD;
					end else if (is_load) begin
						// EMPTY SLOT: memory_stream wrote NOTHING into the RAMs.
						// Resetting the CPUs here would mean restarting with the current
						// state half-way — that is the empty load that broke the
						// game. Just release the pause: the game carries on intact.
						ss_pause <= 1'b0;
						state    <= S_IDLE;
					end else begin
						ss_pause <= 1'b0;   // SAVE finished → release immediately
						state    <= S_IDLE;
					end
				end
			end

			S_RELOAD: begin
				// hold the CPU reset for RELOAD_CYCLES, with the game still stopped (ss_pause high),
				// then release. The CPUs restart from a coherent state with ALL RAMs loaded.
				if (reload_cnt == RELOAD_CYCLES - 1) begin
					ss_cpu_reload <= 1'b0;
					ss_pause      <= 1'b0;   // now release the game
					state         <= S_IDLE;
				end else begin
					reload_cnt <= reload_cnt + 5'd1;
				end
			end
		endcase
	end
end

endmodule
