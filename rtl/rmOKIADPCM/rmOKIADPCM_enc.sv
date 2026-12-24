// This file is part of rmOKI_MSM_ADPCM, the OKI MSM5205 / MSM5218 / MSM6258 / MSM6295 / MSM6585 ADPCM speech chips in SystemVerilog.
// Copyright (c) 2026 Umberto Parisi (rmonic79)
//
// rmOKI_MSM_ADPCM is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
// later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the
// implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details: LICENSE in the root of the repository, or <https://www.gnu.org/licenses/>.
//
// A commercial license, for use without the obligations of the GPL (for example in closed-source products), is
// available from the author, who can also be contacted for other licensing needs.

// ---------------------------------------------------------------------------
// rtl/rmOKIADPCM_enc.sv  -  quantiser of the ANALYSIS branch (MSM5218, MSM6258 with P_ENC_EN)
//
// It reuses the predictor and the step of the synthesis core (one for the whole chip:
// SPECIFICATION section 3.4, [87] p. 9: dn = Xn - X^(n-1), with the step Dn "at the
// present point of time"). It produces the code Ln = {B3, B2, B1, B0}.
//
// THE DECISION RULE IS NOT PUBLISHED (docs/11 section 3.6, SPECIFICATION section 4 row 13):
// [87] p. 9-11 print only the division. The three choices are declared [ASSUMED]:
//   P_Q_RULE = Q_FLOOR : m = integer part of |dn| in the terms of the reconstruction,
//              realised by SUCCESSIVE SUBTRACTIONS of the terms sh(0), sh(1), sh(2) (the
//              same ones the decoder adds: S, S>>1, S>>2 at 4 bits; with the base of the
//              3-bit mode). It is the exact counterpart of the per-term law.
//              Q_ROUND_HALF_UP: the half step sh(3) is added to |dn| first.
//   P_Q_SAT  = Q_CLIP7 : the successive subtractions saturate at m = 7 by themselves.
//              Q_WRAP is NOT realised (it would need a division): guard.
//   P_Q_ZERO = CODE_0000 : with dn = 0 the output is 0000; CODE_1000: it is 1000.
// The quantiser is verified ONLY for internal consistency (docs/14 T5), never by gap.
//
// An adder of ITS OWN at 13 bits (dn is the difference of two 12-bit quantities).
// docs/13 section 4.8.2 said "the same shared adder": bringing these operands onto the
// adder of the core would add a mux on its inputs, that is a level in the cone P1 (the
// trade that SPECIFICATION section 2.2.1 forbids for the 6295): the same rule holds
// here, and the adder is its own. [CHOICE] declared in the delivery.
//
// Micro-steps (q_st): 0 idle (dn holds the PCM word latched at VCK) ->
//   1: dn <= dn - pred; 2: dn <= |dn|, sign; (3: dn <= dn + sh3 only with ROUND_HALF_UP)
//   4: sh0 -> B2; 5: sh1 -> B1; 6: sh2 -> B0; then 0. The code is ready within 7 clk.
// ---------------------------------------------------------------------------
module rmOKIADPCM_enc
    import rmOKIADPCM_pkg::*;
#(
    parameter mode_e         P_MODE        = M_PIN,
    parameter mode3_map_e    P_MODE3_MAP   = HIGH,
    parameter int            P_MODE3_SHIFT = -1,
    parameter q_rule_e       P_Q_RULE      = Q_FLOOR,
    parameter q_sat_e        P_Q_SAT       = Q_CLIP7,
    parameter q_zero_e       P_Q_ZERO      = CODE_0000,
    parameter d0_out_e       P_D0_OUT_3B   = D0_ZERO,        // P5218_D0_OUT_3B
    parameter bit            P_SS          = 1'b1,
    parameter ss_w_t         P_SS_W        = '0,
    parameter int            P_SS_F0       = 0,
    parameter int            P_SS_NW       = 1
)(
    input  logic                  clk,
    input  logic                  rst,
    input  logic                  core_rst,
    input  logic                  mode3_i,      // 4B/3B level (M_PIN only)
    input  logic                  ld_x,         // latch of the PCM word (at the rising edge of VCK)
    input  logic [11:0]           x_i,          // 12-bit PCM word, offset binary (centre 2048)
    input  logic                  ana_stb,      // start of the computation (one T before the output instant)
    input  logic [11:0]           pred_i,       // predictor of the core (wires)
    input  logic [10:0]           s_cur_i,      // step in force in the core (wires)
    output logic [3:0]            q_code_o,     // canonical code {B3,B2,B1,B0} (for the core)
    output logic [3:0]            q_pins_o,     // code as it leaves on the pins D3..D0 (3-bit mode: map)
    output logic [P_SS_NW*32-1:0] ss_do,
    input  logic [31:0]           ss_di,
    input  logic [P_SS_NW-1:0]    ss_wsel
);
    generate
        if (P_Q_SAT == Q_WRAP) begin : g_err_wrap
            // GUARD: rmOKIADPCM_enc: P_Q_SAT = Q_WRAP is not realised (it needs a division)
            // Quartus 17 does not accept $error here: an elaboration error is forced
            RM_PARAMETRO_NON_AMMESSO guardia ();
        end
    endgenerate

    logic mode3;
    generate
        if (P_MODE == M3)         begin : g_m3   assign mode3 = 1'b1;    end
        else if (P_MODE == M_PIN) begin : g_mpin assign mode3 = mode3_i; end
        else                      begin : g_m4   assign mode3 = 1'b0;    end
    endgenerate
    localparam bit MODE3_SYNTH = (P_MODE != M4);
    localparam bit BASE_M1     = (P_MODE3_SHIFT == -1);

    // the same terms as the decoder (docs/10 section 5.3)
    logic [11:0] sh3, sh2, sh1, sh0;
    always_comb begin
        if (MODE3_SYNTH && BASE_M1 && mode3) begin
            sh3 = 12'(s_cur_i) >> 2; sh2 = 12'(s_cur_i) >> 1; sh1 = 12'(s_cur_i); sh0 = {s_cur_i, 1'b0};
        end else begin
            sh3 = 12'(s_cur_i) >> 3; sh2 = 12'(s_cur_i) >> 2; sh1 = 12'(s_cur_i) >> 1; sh0 = 12'(s_cur_i);
        end
    end
    // magnitude bit that the map of the 3-bit mode forces to zero: its term is not subtracted
    wire skip_m2 = MODE3_SYNTH && mode3 && (P_MODE3_MAP == LOW);
    wire skip_m0 = MODE3_SYNTH && mode3 && (P_MODE3_MAP == HIGH);

    // ------------------------------------------------------------------ state
    logic signed [12:0] dn;       // latched PCM word, then difference, then remainder
    logic [3:0]         q_code;
    logic [2:0]         q_st;

    // adder/subtractor of ITS OWN at 13 bits
    logic signed [12:0] opa, opb, res;
    logic               sub;
    always_comb begin
        opa = dn; opb = '0; sub = 1'b0;
        case (q_st)
            3'd1: begin opb = 13'($signed({1'b0, pred_i})); sub = 1'b1; end   // dn <= x - pred
            3'd2: begin opa = '0; opb = dn; sub = dn[12]; if (!dn[12]) opb = '0; end // |dn|: 0 - dn if negative
            3'd3: begin opb = 13'($signed({1'b0, sh3})); end                   // + half step (ROUND_HALF_UP)
            3'd4: begin opb = 13'($signed({1'b0, sh0})); sub = 1'b1; end
            3'd5: begin opb = 13'($signed({1'b0, sh1})); sub = 1'b1; end
            3'd6: begin opb = 13'($signed({1'b0, sh2})); sub = 1'b1; end
            default: ;
        endcase
        res = sub ? (opa - opb) : (opa + opb);
    end
    wire ge = ~res[12];   // no borrow: the term fits

    function automatic int fpos(input int f); return ss_pos(P_SS_W, P_SS_F0 + f); endfunction
    localparam int P_DN = fpos(0), P_QC = fpos(1), P_QS = fpos(2);
    function automatic logic ss_we_f(input int p); return P_SS ? ss_wsel[p / 32] : 1'b0; endfunction
    wire ss_any = P_SS & (|ss_wsel);

    always_ff @(posedge clk) begin
        if (rst) begin
            dn <= '0; q_code <= '0; q_st <= '0;
        end else if (ss_any) begin
            if (ss_we_f(P_DN)) dn     <= ss_di[(P_DN % 32) +: 13];
            if (ss_we_f(P_QC)) q_code <= ss_di[(P_QC % 32) +: 4];
            if (ss_we_f(P_QS)) q_st   <= ss_di[(P_QS % 32) +: 3];
        end else if (core_rst) begin
            q_st <= '0; q_code <= '0;
        end else begin
            case (q_st)
                3'd0: begin
                    if (ld_x)    dn <= {1'b0, x_i};
                    if (ana_stb) q_st <= 3'd1;
                end
                3'd1: begin dn <= res; q_st <= 3'd2; end
                3'd2: begin
                    // sign: B3 = 1 if dn < 0 (or dn == 0 with CODE_1000)
                    q_code[3] <= dn[12] | ((P_Q_ZERO == CODE_1000) && (dn == 13'sd0));
                    q_code[2:0] <= 3'b000;
                    dn <= dn[12] ? res : dn;
                    q_st <= (P_Q_RULE == Q_ROUND_HALF_UP) ? 3'd3 : 3'd4;
                end
                3'd3: begin dn <= res; q_st <= 3'd4; end
                3'd4: begin if (ge && !skip_m2) begin dn <= res; q_code[2] <= 1'b1; end q_st <= 3'd5; end
                3'd5: begin if (ge)             begin dn <= res; q_code[1] <= 1'b1; end q_st <= 3'd6; end
                3'd6: begin if (ge && !skip_m0) begin              q_code[0] <= 1'b1; end q_st <= 3'd0; end
                default: q_st <= 3'd0;
            endcase
        end
    end
    // with Q_CLIP7 no saturator is needed: the magnitude cannot exceed 7 by construction

    assign q_code_o = q_code;
    // code on the pins: 4 bits = {B3,B2,B1,B0}; 3 bits HIGH = {B3,B2,B1,D0}; 3 bits LOW = {0, B3, B1, B0}
    always_comb begin
        if (MODE3_SYNTH && mode3) begin
            if (P_MODE3_MAP == HIGH) q_pins_o = {q_code[3], q_code[2], q_code[1], (P_D0_OUT_3B == D0_COPY_B1) ? q_code[1] : 1'b0};
            else                     q_pins_o = {1'b0, q_code[3], q_code[1], q_code[0]};
        end else begin
            q_pins_o = q_code;
        end
    end

    generate
        if (P_SS) begin : g_ss
            always_comb begin
                ss_do = '0;
                ss_do[P_DN +: 13] = dn;
                ss_do[P_QC +: 4]  = q_code;
                ss_do[P_QS +: 3]  = q_st;
            end
        end else begin : g_nss
            assign ss_do = '0;
        end
    endgenerate
endmodule
