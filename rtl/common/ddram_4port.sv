// SPDX-License-Identifier: GPL-3.0-or-later
/*  This file is part of rmKanekoPandora_MiSTer.
    GPL-3.
    Original author: Sorgelig (MiSTer ddram.v).
    Modified (multi-port, 32-bit read ports): Umberto Parisi (rmonic79)
*/

//
// ddram.v
// Copyright (c) 2017 Sorgelig
//
//
// This source file is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published
// by the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version. 
//
// This source file is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of 
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the 
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License 
// along with this program.  If not, see <http://www.gnu.org/licenses/>.
//
// ------------------------------------------
//

// 8-bit version

module ddram_4port
(
	input         DDRAM_CLK,

	input         DDRAM_BUSY,
	output  [7:0] DDRAM_BURSTCNT,
	output [28:0] DDRAM_ADDR,
	input  [63:0] DDRAM_DOUT,
	input         DDRAM_DOUT_READY,
	output        DDRAM_RD,
	output [63:0] DDRAM_DIN,
	output  [7:0] DDRAM_BE,
	output        DDRAM_WE,

	input  [27:0] wraddr,
	input  [15:0] din,
	input         we_byte,  // 0:word write, 1:byte write
	input         we_req,
	output reg    we_ack = 0,

	// Ports 1-3: 8-bit reads through an 8-byte cache line. In this core: main, sub and sound Z80 ROMs.
	input     [27:0] rdaddr,
	output reg [7:0] dout = 0,
	input            rd_req,
	output reg       rd_ack = 0,

	input     [27:0] rdaddr2,
	output reg [7:0] dout2 = 0,
	input            rd_req2,
	output reg       rd_ack2 = 0,

	input     [27:0] rdaddr3,
	output reg [7:0] dout3 = 0,
	input            rd_req3,
	output reg       rd_ack3 = 0,

	// Port 4: 32-bit read, 8-byte cache line like the others; dout4 returns the 32 bits selected by
	// rdaddr4[2]. In this core: OKI L sample ROM.
	input     [27:0] rdaddr4,
	output reg [31:0] dout4 = 0,
	input            rd_req4,
	output reg       rd_ack4 = 0,

	// Port 5: 32-bit read, same as port 4. In this core: OKI R sample ROM.
	input     [27:0] rdaddr5,
	output reg [31:0] dout5 = 0,
	input            rd_req5,
	output reg       rd_ack5 = 0,

	// Ports 6-9: 32-bit reads, same as port 4. Unused in this core (tied to zero in kp_top).
	input     [27:0] rdaddr6,
	output reg [31:0] dout6 = 0,
	input            rd_req6,
	output reg       rd_ack6 = 0,

	input     [27:0] rdaddr7,
	output reg [31:0] dout7 = 0,
	input            rd_req7,
	output reg       rd_ack7 = 0,

	input     [27:0] rdaddr8,
	output reg [31:0] dout8 = 0,
	input            rd_req8,
	output reg       rd_ack8 = 0,

	input     [27:0] rdaddr9,
	output reg [31:0] dout9 = 0,
	input            rd_req9,
	output reg       rd_ack9 = 0,

	input     [27:0] cpaddr,
	output reg[63:0] cpdout,
	output reg       cpwr,
	input            cpreq,
	output reg       cpbusy,

	// Savestate quiescence: 1 = arbiter idle (state 0, no DDR transaction in flight,
	// all rd_ack == rd_req). Used by the DDRAM MUX to switch safely.
	output wire      ss_idle,
	// Pending arbiter request, WITHOUT the DDRAM_BUSY term: this is the signal
	// to use as `acquire` towards an external DDR mux. Do NOT use ~ss_idle for
	// that purpose: ss_idle contains ~DDRAM_BUSY and, since the mux drives precisely
	// the game's busy, it would stay low by construction while the other client holds
	// the bus -> acquire stuck at 1 -> the other client never gets it.
	output wire      ss_want,
	// Savestate hold: 1 = the savestate owns the DDR bus. The arbiter does NOT issue new transactions
	// (it stays in state 0); client requests stay pending and are served when ss_hold
	// falls. Prevents lost reads / a hung FSM when the MUX diverts DDRAM_* to the savestate.
	input  wire      ss_hold
);

reg  [7:0] ram_burst;
reg [63:0] ram_q, next_q, ram_q2, next_q2, ram_q3, next_q3, ram_q4, next_q4, ram_q5, next_q5, ram_q6, next_q6, ram_q7, next_q7, ram_q8, next_q8, ram_q9, next_q9;
reg [63:0] ram_data;
reg [27:0] ram_address;
// cache_addr* initialised to '1 (all ones) so the first cache compare ALWAYS fails
// and forces a real fetch from DDRAM. Without this init, at power-up
// cache_addr=0 and rdaddr=0 → false match → the Z80 reads ram_q=0 (8 NOPs) instead of the ROM.
reg [27:0] cache_addr  = '1;
reg [27:0] cache_addr2 = '1;
reg [27:0] cache_addr3 = '1;
reg [27:0] cache_addr4 = '1;
reg [27:0] cache_addr5 = '1;
reg [27:0] cache_addr6 = '1;
reg [27:0] cache_addr7 = '1;
reg [27:0] cache_addr8 = '1;
reg [27:0] cache_addr9 = '1;
reg        ram_read = 0;
reg        ram_write = 0;
reg  [7:0] ram_wr_be;

reg [2:0]  state  = 0;
reg [3:0]  ch = 0;

assign DDRAM_BURSTCNT = ram_burst;
assign DDRAM_BE       = ram_wr_be | {8{ram_read}};
assign DDRAM_ADDR     = {4'b0011, ram_address[27:3]}; // RAM at 0x30000000
assign DDRAM_RD       = ram_read;
assign DDRAM_DIN      = ram_data;
assign DDRAM_WE       = ram_write;

// Savestate quiescence: arbiter idle = FSM in state 0, no DDR transaction
// issued (~ram_read & ~ram_write), no pending client request (rd_ack==rd_req for
// all active ports), no pending write (we_ack==we_req). Only when ss_idle=1 can the
// DDRAM MUX switch to the savestate without losing/corrupting transactions in flight.
assign ss_want = (state != 3'd0) | ram_read | ram_write
               | (we_ack  != we_req)
               | (rd_ack  != rd_req)  | (rd_ack2 != rd_req2) | (rd_ack3 != rd_req3)
               | (rd_ack4 != rd_req4) | (rd_ack5 != rd_req5) | (rd_ack6 != rd_req6)
               | (rd_ack7 != rd_req7) | (rd_ack8 != rd_req8) | (rd_ack9 != rd_req9);

assign ss_idle = (state == 3'd0) & ~ram_read & ~ram_write & ~DDRAM_BUSY
               & (we_ack  == we_req)
               & (rd_ack  == rd_req)  & (rd_ack2 == rd_req2) & (rd_ack3 == rd_req3)
               & (rd_ack4 == rd_req4) & (rd_ack5 == rd_req5) & (rd_ack6 == rd_req6)
               & (rd_ack7 == rd_req7) & (rd_ack8 == rd_req8) & (rd_ack9 == rd_req9);

always @(posedge DDRAM_CLK) begin
	reg old_cpreq;
	reg [6:0] cpcnt;

	cpwr <= 0;
	// STALL/STRETCH FIX 2026-07-19: DDRAM_DOUT_READY (data channel) and DDRAM_BUSY
	// (command channel) are INDEPENDENT: read data can arrive while
	// BUSY is high. The CAPTURE states (2/3/4) were inside the !BUSY gate only,
	// so with the DDR3 under contention a DDRAM_DOUT_READY during
	// BUSY was LOST -> rd_ack never set -> the client read hung until BUSY fell.
	// The sim did not show it: ideal DDR stub
	// (busy=0). Now the FSM also runs with BUSY high IN THE CAPTURE STATES (>=2), so
	// the data is not lost; no command is issued during BUSY (states 0/1 stay
	// gated). Standard pattern (DOUT_READY captured outside the BUSY gate).
	if(!DDRAM_BUSY || (DDRAM_DOUT_READY && state >= 3'd2)) begin
		ram_write <= 0;
		ram_read  <= 0;

		case(state)
			0: if(ss_hold) begin
					// savestate owns the bus: do not issue new transactions, wait.
					ram_write <= 0;
					ram_read  <= 0;
				end
				else if(we_ack != we_req) begin
					ram_data	<= we_byte ? {8{din[7:0]}} : {4{din}};
					ram_address <= wraddr;
					ram_write 	<= 1;
					ram_burst   <= 1;
					ram_wr_be   <= we_byte ? (8'd1<<{wraddr[2:0]}) : (8'd3<<{wraddr[2:1],1'b0});
					state       <= 1;
					// RACE FIX 2026-07-11: writes (download) INVALIDATE all the
					// read caches. Previously they stayed stale between one load and the next
					// (same RBF, different MRA: FPGA not reconfigured) -> the first
					// fetches served the 8 bytes from the previous session = glitch
					// on the first load. Writes only happen during download: zero cost
					// at runtime.
					cache_addr  <= '1;
					cache_addr2 <= '1;
					cache_addr3 <= '1;
					cache_addr4 <= '1;
					cache_addr5 <= '1;
					cache_addr6 <= '1;
					cache_addr7 <= '1;
					cache_addr8 <= '1;
					cache_addr9 <= '1;
				end
				else if(rd_req != rd_ack) begin
					if(cache_addr[27:3] == rdaddr[27:3]) begin
						rd_ack      <= rd_req;
						dout        <= ram_q[{rdaddr[2:0],3'b000} +:8];
					end
					else if((cache_addr[27:3]+1'd1) == rdaddr[27:3]) begin
						rd_ack      <= rd_req;
						ram_q       <= next_q;
						dout        <= next_q[{rdaddr[2:0],3'b000} +:8];
						cache_addr  <= {rdaddr[27:3],3'b000};
						ram_address <= {rdaddr[27:3]+1'd1,3'b000};
						ram_read    <= 1;
						ram_burst   <= 1;
						ch 			<= 0; 
						state       <= 3;
					end
					else begin
						ram_address <= {rdaddr[27:3],3'b000};
						cache_addr  <= {rdaddr[27:3],3'b000};
						ram_read    <= 1;
						ram_burst   <= 2;
						ch 			<= 0; 
						state       <= 2;
					end 
				end
				else if(rd_req2 != rd_ack2) begin
					if(cache_addr2[27:3] == rdaddr2[27:3]) begin
						rd_ack2     <= rd_req2;
						dout2       <= ram_q2[{rdaddr2[2:0],3'b000} +:8];
					end
					else if((cache_addr2[27:3]+1'd1) == rdaddr2[27:3]) begin
						rd_ack2     <= rd_req2;
						ram_q2      <= next_q2;
						dout2       <= next_q2[{rdaddr2[2:0],3'b000} +:8];
						cache_addr2 <= {rdaddr2[27:3],3'b000};
						ram_address <= {rdaddr2[27:3]+1'd1,3'b000};
						ram_read    <= 1;
						ram_burst   <= 1;
						ch 			<= 1;
						state       <= 3;
					end
					else begin
						ram_address <= {rdaddr2[27:3],3'b000};
						cache_addr2 <= {rdaddr2[27:3],3'b000};
						ram_read    <= 1;
						ram_burst   <= 2;
						ch 			<= 1;
						state       <= 2;
					end 
				end 
				else if(rd_req3 != rd_ack3) begin
					if(cache_addr3[27:3] == rdaddr3[27:3]) begin
						rd_ack3     <= rd_req3;
						dout3       <= ram_q3[{rdaddr3[2:0],3'b000} +:8];
					end
					else if((cache_addr3[27:3]+1'd1) == rdaddr3[27:3]) begin
						rd_ack3     <= rd_req3;
						ram_q3      <= next_q3;
						dout3       <= next_q3[{rdaddr3[2:0],3'b000} +:8];
						cache_addr3 <= {rdaddr3[27:3],3'b000};
						ram_address <= {rdaddr3[27:3]+1'd1,3'b000};
						ram_read    <= 1;
						ram_burst   <= 1;
						ch 			<= 3'd2;
						state       <= 3;
					end
					else begin
						ram_address <= {rdaddr3[27:3],3'b000};
						cache_addr3 <= {rdaddr3[27:3],3'b000};
						ram_read    <= 1;
						ram_burst   <= 2;
						ch 			<= 3'd2;
						state       <= 2;
					end
				end
				else if(rd_req4 != rd_ack4) begin
					// Port 4 (in this core: OKI L sample ROM), served after ports 1-3.
					if(cache_addr4[27:3] == rdaddr4[27:3]) begin
						rd_ack4     <= rd_req4;
						dout4       <= ram_q4[{rdaddr4[2],5'b00000} +:32];
					end
					else if((cache_addr4[27:3]+1'd1) == rdaddr4[27:3]) begin
						rd_ack4     <= rd_req4;
						ram_q4      <= next_q4;
						dout4       <= next_q4[{rdaddr4[2],5'b00000} +:32];
						cache_addr4 <= {rdaddr4[27:3],3'b000};
						ram_address <= {rdaddr4[27:3]+1'd1,3'b000};
						ram_read    <= 1;
						ram_burst   <= 1;
						ch 			<= 3'd3;
						state       <= 3;
					end
					else begin
						ram_address <= {rdaddr4[27:3],3'b000};
						cache_addr4 <= {rdaddr4[27:3],3'b000};
						ram_read    <= 1;
						ram_burst   <= 2;
						ch 			<= 3'd3;
						state       <= 2;
					end
				end
				else if(rd_req7 != rd_ack7) begin
					// Port 7: unused in this core (tied to zero in kp_top).
					if(cache_addr7[27:3] == rdaddr7[27:3]) begin
						rd_ack7     <= rd_req7;
						dout7       <= ram_q7[{rdaddr7[2],5'b00000} +:32];
					end
					else if((cache_addr7[27:3]+1'd1) == rdaddr7[27:3]) begin
						rd_ack7     <= rd_req7;
						ram_q7      <= next_q7;
						dout7       <= next_q7[{rdaddr7[2],5'b00000} +:32];
						cache_addr7 <= {rdaddr7[27:3],3'b000};
						ram_address <= {rdaddr7[27:3]+1'd1,3'b000};
						ram_read    <= 1;
						ram_burst   <= 1;
						ch 			<= 4'd6;
						state       <= 3;
					end
					else begin
						ram_address <= {rdaddr7[27:3],3'b000};
						cache_addr7 <= {rdaddr7[27:3],3'b000};
						ram_read    <= 1;
						ram_burst   <= 2;
						ch 			<= 4'd6;
						state       <= 2;
					end
				end
				else if(rd_req9 != rd_ack9) begin
					// Port 9: unused in this core (tied to zero in kp_top).
					if(cache_addr9[27:3] == rdaddr9[27:3]) begin
						rd_ack9     <= rd_req9;
						dout9       <= ram_q9[{rdaddr9[2],5'b00000} +:32];
					end
					else if((cache_addr9[27:3]+1'd1) == rdaddr9[27:3]) begin
						rd_ack9     <= rd_req9;
						ram_q9      <= next_q9;
						dout9       <= next_q9[{rdaddr9[2],5'b00000} +:32];
						cache_addr9 <= {rdaddr9[27:3],3'b000};
						ram_address <= {rdaddr9[27:3]+1'd1,3'b000};
						ram_read    <= 1;
						ram_burst   <= 1;
						ch 			<= 4'd8;
						state       <= 3;
					end
					else begin
						ram_address <= {rdaddr9[27:3],3'b000};
						cache_addr9 <= {rdaddr9[27:3],3'b000};
						ram_read    <= 1;
						ram_burst   <= 2;
						ch 			<= 4'd8;
						state       <= 2;
					end
				end
				else if(rd_req5 != rd_ack5) begin
					// Port 5 (in this core: OKI R sample ROM). With ports 6-9 unused, the order of service in
					// this core is: write, ports 1-3 (Z80 ROMs), port 4 (OKI L), port 5 (OKI R).
					if(cache_addr5[27:3] == rdaddr5[27:3]) begin
						rd_ack5     <= rd_req5;
						dout5       <= ram_q5[{rdaddr5[2],5'b00000} +:32];
					end
					else if((cache_addr5[27:3]+1'd1) == rdaddr5[27:3]) begin
						rd_ack5     <= rd_req5;
						ram_q5      <= next_q5;
						dout5       <= next_q5[{rdaddr5[2],5'b00000} +:32];
						cache_addr5 <= {rdaddr5[27:3],3'b000};
						ram_address <= {rdaddr5[27:3]+1'd1,3'b000};
						ram_read    <= 1;
						ram_burst   <= 1;
						ch 			<= 4'd4;
						state       <= 3;
					end
					else begin
						ram_address <= {rdaddr5[27:3],3'b000};
						cache_addr5 <= {rdaddr5[27:3],3'b000};
						ram_read    <= 1;
						ram_burst   <= 2;
						ch 			<= 4'd4;
						state       <= 2;
					end
				end
				else if(rd_req6 != rd_ack6) begin
					// Port 6: unused in this core (tied to zero in kp_top).
					if(cache_addr6[27:3] == rdaddr6[27:3]) begin
						rd_ack6     <= rd_req6;
						dout6       <= ram_q6[{rdaddr6[2],5'b00000} +:32];
					end
					else if((cache_addr6[27:3]+1'd1) == rdaddr6[27:3]) begin
						rd_ack6     <= rd_req6;
						ram_q6      <= next_q6;
						dout6       <= next_q6[{rdaddr6[2],5'b00000} +:32];
						cache_addr6 <= {rdaddr6[27:3],3'b000};
						ram_address <= {rdaddr6[27:3]+1'd1,3'b000};
						ram_read    <= 1;
						ram_burst   <= 1;
						ch 			<= 4'd5;
						state       <= 3;
					end
					else begin
						ram_address <= {rdaddr6[27:3],3'b000};
						cache_addr6 <= {rdaddr6[27:3],3'b000};
						ram_read    <= 1;
						ram_burst   <= 2;
						ch 			<= 4'd5;
						state       <= 2;
					end
				end
				else if(rd_req8 != rd_ack8) begin
					// Port 8: unused in this core (tied to zero in kp_top).
					if(cache_addr8[27:3] == rdaddr8[27:3]) begin
						rd_ack8     <= rd_req8;
						dout8       <= ram_q8[{rdaddr8[2],5'b00000} +:32];
					end
					else if((cache_addr8[27:3]+1'd1) == rdaddr8[27:3]) begin
						rd_ack8     <= rd_req8;
						ram_q8      <= next_q8;
						dout8       <= next_q8[{rdaddr8[2],5'b00000} +:32];
						cache_addr8 <= {rdaddr8[27:3],3'b000};
						ram_address <= {rdaddr8[27:3]+1'd1,3'b000};
						ram_read    <= 1;
						ram_burst   <= 1;
						ch 			<= 4'd7;
						state       <= 3;
					end
					else begin
						ram_address <= {rdaddr8[27:3],3'b000};
						cache_addr8 <= {rdaddr8[27:3],3'b000};
						ram_read    <= 1;
						ram_burst   <= 2;
						ch 			<= 4'd7;
						state       <= 2;
					end
				end else begin
					cpbusy         <= 0;
					old_cpreq <= cpreq;
					if(~old_cpreq & cpreq) begin
						ram_address <= {cpaddr[27:3],3'b000};
						ram_burst   <= 128;
						ram_read    <= 1;
						state       <= 4;
						cpcnt       <= 127;
						cpbusy      <= 1;
					end
				end

			1: begin
					cache_addr <= '1;
					cache_addr2 <= '1;
					cache_addr3 <= '1;
					cache_addr4 <= '1;
					cache_addr5 <= '1;
					cache_addr6 <= '1;
					cache_addr7 <= '1;
					cache_addr8 <= '1;
					cache_addr9 <= '1;
					cache_addr[3:0] <= 0;
					cache_addr2[3:0] <= 0;
					cache_addr3[3:0] <= 0;
					cache_addr4[3:0] <= 0;
					cache_addr5[3:0] <= 0;
					cache_addr6[3:0] <= 0;
					cache_addr7[3:0] <= 0;
					cache_addr8[3:0] <= 0;
					cache_addr9[3:0] <= 0;
					we_ack <= we_req;
					state  <= 0;
				end

			2: if(DDRAM_DOUT_READY) begin
					if (ch==4'd0) begin
						ram_q  <= DDRAM_DOUT;
						dout   <= DDRAM_DOUT[{rdaddr[2:0],3'b000} +:8];
						rd_ack <= rd_req;
					end
					else if (ch==4'd1) begin
						ram_q2  <= DDRAM_DOUT;
						dout2   <= DDRAM_DOUT[{rdaddr2[2:0],3'b000} +:8];
						rd_ack2 <= rd_req2;
					end
					else if (ch==4'd2) begin
						ram_q3  <= DDRAM_DOUT;
						dout3   <= DDRAM_DOUT[{rdaddr3[2:0],3'b000} +:8];
						rd_ack3 <= rd_req3;
					end
					else if (ch==4'd3) begin
						ram_q4  <= DDRAM_DOUT;
						dout4   <= DDRAM_DOUT[{rdaddr4[2],5'b00000} +:32];
						rd_ack4 <= rd_req4;
					end
					else if (ch==4'd4) begin
						ram_q5  <= DDRAM_DOUT;
						dout5   <= DDRAM_DOUT[{rdaddr5[2],5'b00000} +:32];
						rd_ack5 <= rd_req5;
					end
					else if (ch==4'd5) begin
						ram_q6  <= DDRAM_DOUT;
						dout6   <= DDRAM_DOUT[{rdaddr6[2],5'b00000} +:32];
						rd_ack6 <= rd_req6;
					end
					else if (ch==4'd6) begin
						ram_q7  <= DDRAM_DOUT;
						dout7   <= DDRAM_DOUT[{rdaddr7[2],5'b00000} +:32];
						rd_ack7 <= rd_req7;
					end
					else if (ch==4'd7) begin
						ram_q8  <= DDRAM_DOUT;
						dout8   <= DDRAM_DOUT[{rdaddr8[2],5'b00000} +:32];
						rd_ack8 <= rd_req8;
					end
					else begin  // ch==4'd8
						ram_q9  <= DDRAM_DOUT;
						dout9   <= DDRAM_DOUT[{rdaddr9[2],5'b00000} +:32];
						rd_ack9 <= rd_req9;
					end
					state  <= 3;
				end

			3: if(DDRAM_DOUT_READY) begin
					if (ch==4'd0) begin
						next_q <= DDRAM_DOUT;
					end
					else if (ch==4'd1) begin
						next_q2 <= DDRAM_DOUT;
					end
					else if (ch==4'd2) begin
						next_q3 <= DDRAM_DOUT;
					end
					else if (ch==4'd3) begin
						next_q4 <= DDRAM_DOUT;
					end
					else if (ch==4'd4) begin
						next_q5 <= DDRAM_DOUT;
					end
					else if (ch==4'd5) begin
						next_q6 <= DDRAM_DOUT;
					end
					else if (ch==4'd6) begin
						next_q7 <= DDRAM_DOUT;
					end
					else if (ch==4'd7) begin
						next_q8 <= DDRAM_DOUT;
					end
					else begin  // ch==4'd8
						next_q9 <= DDRAM_DOUT;
					end
					state  <= 0;
				end

			4: if(DDRAM_DOUT_READY) begin
					cpwr   <= 1;
					cpcnt  <= cpcnt - 1'd1;
					cpdout <= DDRAM_DOUT;
					if(!cpcnt) state <= 0;
				end
		endcase
	end
end

endmodule
