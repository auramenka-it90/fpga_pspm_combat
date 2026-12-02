`timescale 1ns / 1ps

// =============================================================================
// MODULE:       resolver_bist
// DESCRIPTION:  Synthetic resolver telemetry frame generator (resolver BIST).
//               Produces a 9-word payload with the EXACT word layout of
//               resolver_block (see resolver_block.v DMA mapping):
//                 w0 SIN_ROLL_L,  w1 SIN_ROLL_H,
//                 w2 COS_ROLL_L,  w3 COS_ROLL_H,
//                 w4 SIN_PITCH_L, w5 SIN_PITCH_H,
//                 w6 COS_PITCH_L, w7 COS_PITCH_H,
//                 w8 SAMPLES_CNT (constant 250)
//               Roll and pitch follow the same synthetic shaft angle.
//
// TIME BASE:    Rising edge of 'gen_uon23' (400 Hz square wave of the
//               bist_generator, taken BEFORE the MISC bit[5] mux): the block
//               runs independently of the comparator configuration and of any
//               external power network.
//
// ANGLE MODEL (recomputed every 2.5 ms, modes from REG_RBIAS_CTRL):
//   0 HOLD      : theta = RBIAS_AMP (BAM16 setpoint)
//   1 CONST     : theta += RBIAS_SPEED (0.1 deg/s, signed)
//   2 TRIANGLE  : sweep between +/- RBIAS_AMP at RBIAS_SPEED rate
//   3 STEP-SLIP : burst at RBIAS_SPEED for 40 ticks, pause 160 ticks
//
// SCALE:        Synthetic integrals = raw int16 amplitude x INTEGRAL_CNT,
//               matching the real lock-in normalization (STM32 divides by
//               SAMPLES_CNT, so rdc.c works with the frames unmodified).
//
// TIMING:       The entire computation is a 400 Hz event. It executes as an
//               8-step micro-sequenced pipeline, one step per 5 clocks
//               (400 ns total, 0.016 % of the tick period). EVERY stage holds
//               at most one adder/multiplier/comparator level, so every path
//               closes within a single 10 ns clock cycle. No UCF exceptions.
//               The frame is posted atomically; DMA always reads one
//               coherent frame. Synthetic data is marked by the caller
//               (MISC bit[6] mirror in the DMA status word).
// WIDTHS:       All register widths are exact: every stored bit is used,
//               every truncation is an explicit part-select with a proven
//               range, so the synthesis report stays free of block warnings.
// All comments in ASCII English.
// =============================================================================

module resolver_bist #(
    parameter integer INTEGRAL_CNT = 250,    // Pseudo sample count per period
    parameter integer AMPLITUDE    = 32000   // Synthetic raw amplitude (int16 scale)
)(
    input  wire               clk,          // System clock (100 MHz)
    input  wire               rst,          // Synchronous reset (active high)
    input  wire               gen_uon23,    // 400 Hz square wave (bist_generator)

    // --- Configuration (from debug_module RBIAS registers) ---
    input  wire        [2:0]  mode,         // Angle model selector
    input  wire signed [15:0] speed,        // Sweep speed, 0.1 deg/s, signed
    input  wire signed [15:0] amp,          // BAM16 offset / triangle amplitude

    // --- Synthetic DMA payload (9 words, resolver_block layout) ---
    output wire [143:0]       payload,

    // --- Readback for debug_module REG_RBIAS_READ ---
    output wire  [15:0]       angle_now     // Current synthetic angle (BAM16)
);

    // =========================================================================
    // 1. TIME BASE: 400 Hz tick from the rising edge of gen_uon23
    // =========================================================================
    reg [1:0] gen_sync;
    always @(posedge clk) begin
        gen_sync <= {gen_sync[0], gen_uon23};
    end
    wire tick400 = gen_sync[0] & ~gen_sync[1];

    // =========================================================================
    // 2. MICRO-SEQUENCER: tick starts step 1, then one step every 5 clocks
    //    step 1 : angle-model candidate sums
    //    step 2 : model decision (post theta, update direction/slip)
    //    step 3 : quarter/quadrant decomposition of the posted angle
    //    step 4 : table segment values
    //    step 5 : interpolation product (high bits kept, low 9 discarded)
    //    step 6 : interpolated quarter magnitudes
    //    step 7 : amplitude scaling + normalize to int16 (sign in operand)
    //    step 8 : integrals and atomic payload write
    // =========================================================================
    reg [3:0] seq;
    reg [2:0] div5;
    wire      running = (seq != 4'd0) && (seq <= 4'd8);
    wire      step_go = running & (div5 == 3'd4);

    always @(posedge clk) begin
        if (rst) begin
            seq  <= 4'd0;
            div5 <= 3'd0;
        end else if (tick400) begin
            seq  <= 4'd1;
            div5 <= 3'd0;
        end else if (running) begin
            if (step_go) begin
                div5 <= 3'd0;
                seq  <= (seq >= 4'd8) ? 4'd0 : seq + 4'd1;
            end else begin
                div5 <= div5 + 3'd1;
            end
        end
    end

    // =========================================================================
    // 3. CONFIG PRE-STAGING (quasi-static registers, one pipeline level each)
    //    theta accumulator: 2^32 counts = 360 deg (modulo by 32-bit wrap)
    //    step per tick for speed = 1 (0.1 deg/s):
    //      0.1 deg/s * 2.5 ms = 0.00025 deg = 2982.6 counts -> rounded to
    //      2983 (rate error +0.013 %, far below one BAM16 LSB)
    //    The triangle bound is held as its upper 16 BAM bits: the full value
    //    is always {tri_b16_r, 16'd0}, so no dead constant bits are stored.
    // =========================================================================
    localparam integer STEP_PER_SPEED = 2983;

    // |speed * 2983| <= 32767*2983 < 2^27 -> 28 signed bits are exact
    reg signed [27:0] step_r;
    reg        [26:0] step_mag_r;   // unsigned magnitude (< 2^27)
    reg signed [15:0] tri_b16_r;
    reg signed [15:0] bndn16_r;
    reg signed [27:0] tri_step_r;
    wire signed [31:0] step_p   = speed * STEP_PER_SPEED;
    wire signed [31:0] step_x   = {{4{step_r[27]}}, step_r};
    wire signed [31:0] tstep_x  = {{4{tri_step_r[27]}}, tri_step_r};
    wire signed [27:0] step_neg = -step_r;

    always @(posedge clk) begin
        step_r     <= step_p[27:0];
        tri_b16_r  <= amp;
    end

    always @(posedge clk) begin
        step_mag_r <= step_r[27] ? step_neg[26:0] : step_r[26:0];
        tri_step_r <= tri_dir ? $signed({1'b0, step_mag_r})
                              : -$signed({1'b0, step_mag_r});
        bndn16_r   <= -tri_b16_r;
    end

    // =========================================================================
    // 4. ANGLE MODEL (steps 1-2)
    // =========================================================================
    reg signed [31:0] theta;
    reg               tri_dir;
    reg  [7:0]        slip_cnt;
    reg  [2:0]        mode_prev;
    reg signed [31:0] sum_r;      // theta + step_r       (CONST / STEP-SLIP)
    reg signed [31:0] tsum_r;     // theta + tri_step_r   (TRIANGLE)

    wire signed [31:0] tri_bound = {tri_b16_r, 16'd0};   // HOLD / upper limit
    wire signed [31:0] bnd_neg   = {bndn16_r,  16'd0};   // lower limit

    always @(posedge clk) begin
        if ((seq == 4'd1) && step_go) begin
            sum_r  <= theta + step_x;
            tsum_r <= theta + tstep_x;
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            theta     <= 32'sd0;
            tri_dir   <= 1'b1;
            slip_cnt  <= 8'd0;
            mode_prev <= 3'd0;
        end else if ((seq == 4'd2) && step_go) begin
            if (mode != mode_prev) begin
                // Re-arm model state on mode change (theta still advances
                // below with the currently staged sums)
                tri_dir  <= 1'b1;
                slip_cnt <= 8'd0;
            end
            case (mode)
                3'd0: theta <= tri_bound;                          // HOLD
                3'd1: theta <= sum_r;                              // CONST
                3'd2: begin                                        // TRIANGLE
                    if (tri_step_r >= 32'sd0) begin
                        if (tsum_r >= tri_bound) begin
                            theta   <= tri_bound;
                            tri_dir <= 1'b0;
                        end else begin
                            theta   <= tsum_r;
                        end
                    end else begin
                        if (tsum_r <= bnd_neg) begin
                            theta   <= bnd_neg;
                            tri_dir <= 1'b1;
                        end else begin
                            theta   <= tsum_r;
                        end
                    end
                end
                3'd3: begin                                        // STEP-SLIP
                    // Re-arm consumes the first tick: start the profile at
                    // slip_cnt = 1 so exactly 40 ticks advance the angle.
                    if (mode != mode_prev) begin
                        slip_cnt <= 8'd1;
                    end else begin
                        slip_cnt <= (slip_cnt >= 8'd199) ? 8'd0 : slip_cnt + 8'd1;
                    end
                    if ((mode != mode_prev) || (slip_cnt < 8'd40)) begin
                        theta <= sum_r;
                    end
                end
                default: theta <= theta;
            endcase
            mode_prev <= mode;
        end
    end

    assign angle_now = theta[31:16];   // BAM16: 0..65535 = 0..360 deg

    // =========================================================================
    // 5. QUARTER-WAVE SIN LOOKUP (33 entries, linear interpolation)
    //    q in [0..16383] covers 0..90 deg; table units 16384 = 1.0.
    //    Index range is 0..31 (idx[13:9]), the 33rd entry is reached as k+1.
    // =========================================================================
    function [14:0] tabval;
        input [5:0] k;
        begin
            case (k)
                6'd0 : tabval = 15'd0;
                6'd1 : tabval = 15'd804;
                6'd2 : tabval = 15'd1605;
                6'd3 : tabval = 15'd2401;
                6'd4 : tabval = 15'd3197;
                6'd5 : tabval = 15'd3983;
                6'd6 : tabval = 15'd4756;
                6'd7 : tabval = 15'd5516;
                6'd8 : tabval = 15'd6270;
                6'd9 : tabval = 15'd7005;
                6'd10: tabval = 15'd7723;
                6'd11: tabval = 15'd8423;
                6'd12: tabval = 15'd9102;
                6'd13: tabval = 15'd9760;
                6'd14: tabval = 15'd10394;
                6'd15: tabval = 15'd10998;
                6'd16: tabval = 15'd11586;
                6'd17: tabval = 15'd12140;
                6'd18: tabval = 15'd12666;
                6'd19: tabval = 15'd13161;
                6'd20: tabval = 15'd13623;
                6'd21: tabval = 15'd14052;
                6'd22: tabval = 15'd14447;
                6'd23: tabval = 15'd14807;
                6'd24: tabval = 15'd15132;
                6'd25: tabval = 15'd15422;
                6'd26: tabval = 15'd15674;
                6'd27: tabval = 15'd15888;
                6'd28: tabval = 15'd16064;
                6'd29: tabval = 15'd16201;
                6'd30: tabval = 15'd16300;
                6'd31: tabval = 15'd16359;
                6'd32: tabval = 15'd16384;
                default: tabval = 15'd0;
            endcase
        end
    endfunction

    // =========================================================================
    // 6. FRAME PIPELINE (steps 3..8, one arithmetic level per stage)
    // =========================================================================
    // step 3 source: quadrant-corrected quarter index from the posted angle
    wire [15:0] ang     = theta[31:16];
    wire [13:0] sin_idx = ang[14] ? (14'd16383 - ang[13:0]) : ang[13:0];
    wire [13:0] cos_idx = ang[14] ? ang[13:0] : (14'd16383 - ang[13:0]);

    reg [4:0]  seg_s, seg_c;      // table segment index 0..31
    reg [8:0]  frac_s, frac_c;    // fraction within the segment
    reg [1:0]  quad_s2;
    reg [13:0] v0s, v0c;          // segment base (< 16384)
    reg [9:0]  v1s, v1c;          // low 10 bits: difference never exceeds 804
    reg [9:0]  inter_s, inter_c;  // interpolation product bits [18:9]
    reg [13:0] sm1, cm1;          // quarter magnitude (< 16384)
    reg signed [15:0] rs2, rc2;   // raw int16 (amplitude * quarter, >>14)

    // step 4 sources: segment differences never exceed 804 over all 32 table
    // segments, so the 10-bit low-part difference is exact (no borrow leaves
    // bit 9).
    wire [9:0] dif_s = v1s - v0s[9:0];
    wire [9:0] dif_c = v1c - v0c[9:0];

    // step 5 sources: 10x9 products, range < 2^19, stored as bits [18:9]
    wire [18:0] prod_s = dif_s * frac_s;
    wire [18:0] prod_c = dif_c * frac_c;

    // step 5 sources: table entries for the current segment pair
    wire [14:0] cur_s = tabval({1'b0, seg_s});
    wire [14:0] cur_c = tabval({1'b0, seg_c});
    wire [14:0] nxt_s = tabval({1'b0, seg_s} + 6'd1);
    wire [14:0] nxt_c = tabval({1'b0, seg_c} + 6'd1);

    // step 6 sources: quarter magnitude, range <= 16383 (fits 14 bits,
    // proven: seg 31 max = 16359 + ((16384-16359)*511)>>9 = 16383)
    wire [14:0] sm_full = {1'b0, v0s} + {5'd0, inter_s};
    wire [14:0] cm_full = {1'b0, v0c} + {5'd0, inter_c};
    wire [13:0] sm_sum  = sm_full[13:0];
    wire [13:0] cm_sum  = cm_full[13:0];

    // step 7 sources: amplitude operand carries the quadrant sign
    wire signed [16:0] amp_sin = quad_s2[1]             ? -AMPLITUDE : AMPLITUDE;
    wire signed [16:0] amp_cos = (quad_s2[1] ^ quad_s2[0])
                               ? -AMPLITUDE : AMPLITUDE;
    // |product| <= 16383*32000 < 2^29; >>>14 as a bit select gives exact
    // int16 in bits [29:14] (bits [33:30] are the duplicated sign).
    wire signed [33:0] ss_prod = $signed({3'b000, sm1}) * amp_sin;
    wire signed [33:0] cs_prod = $signed({3'b000, cm1}) * amp_cos;

    // step 8 source: full-period integrals, range |x| <= 32000*250 < 2^23
    wire signed [31:0] is_prod = rs2 * INTEGRAL_CNT;
    wire signed [31:0] ic_prod = rc2 * INTEGRAL_CNT;
    wire [31:0] is_f = {{8{is_prod[23]}}, is_prod[23:0]};
    wire [31:0] ic_f = {{8{ic_prod[23]}}, ic_prod[23:0]};

    reg [127:0] payload_r;
    assign payload = {{8'd0, INTEGRAL_CNT[7:0]}, payload_r};

    always @(posedge clk) begin
        if (rst) begin
            payload_r <= 128'd0;
        end else begin
            // step 3: quarter decomposition
            if ((seq == 4'd3) && step_go) begin
                seg_s   <= sin_idx[13:9];
                seg_c   <= cos_idx[13:9];
                frac_s  <= sin_idx[8:0];
                frac_c  <= cos_idx[8:0];
                quad_s2 <= ang[15:14];
            end

            // step 4: table segment values
            if ((seq == 4'd4) && step_go) begin
                v0s     <= cur_s[13:0];
                v1s     <= nxt_s[9:0];
                v0c     <= cur_c[13:0];
                v1c     <= nxt_c[9:0];
            end

            // step 5: interpolation product, high bits (>>9 as bit select)
            if ((seq == 4'd5) && step_go) begin
                inter_s <= prod_s[18:9];
                inter_c <= prod_c[18:9];
            end

            // step 6: interpolated quarter magnitudes
            if ((seq == 4'd6) && step_go) begin
                sm1     <= sm_sum[13:0];
                cm1     <= cm_sum[13:0];
            end

            // step 7: amplitude scaling + normalize to int16 (quadrant sign
            // folded into the operand; >>>14 as a bit select of the product)
            if ((seq == 4'd7) && step_go) begin
                rs2     <= ss_prod[29:14];
                rc2     <= cs_prod[29:14];
            end

            // step 8: integrals and atomic frame write
            if ((seq == 4'd8) && step_go) begin
                payload_r <= {
                    ic_f[31:16], ic_f[15:0],    // w7,w6 COS_PITCH_H/L
                    is_f[31:16], is_f[15:0],    // w5,w4 SIN_PITCH_H/L
                    ic_f[31:16], ic_f[15:0],    // w3,w2 COS_ROLL_H/L
                    is_f[31:16], is_f[15:0]     // w1,w0 SIN_ROLL_H/L
                };
            end
        end
    end

endmodule
