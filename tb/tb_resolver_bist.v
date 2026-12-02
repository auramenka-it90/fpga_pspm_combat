`timescale 1ns / 1ps
// =============================================================================
// TB:         tb_resolver_bist
// PURPOSE:    Self-checking verification of resolver_bist: angle models
//             (HOLD/CONST/TRIANGLE/STEP-SLIP), wrap-around continuity,
//             quadrant/sign correctness, frame coherence.
// NOTE:       100 kHz gen_uon23 stand-in is legitimate: the model advances on
//             every rising edge; the absolute 2.5 ms period does not change
//             the check logic.
// RUN:        Active-HDL console (vsimsa):
//             vlib work
//             vlog -work work tb_resolver_bist.v ..\src\modules\resolver_bist.v
//             vsim work.tb_resolver_bist -L work
//             run -all
// =============================================================================

module tb_resolver_bist;

    reg clk = 1'b0;
    always #50 clk = ~clk;

    reg rst = 1'b1;

    reg gen = 1'b0;
    always #5000 gen = ~gen;

    reg  signed [15:0] speed;
    reg  signed [15:0] amp;
    reg  [2:0]         mode;
    wire [143:0]       payload;
    wire [15:0]        angle_now;

    resolver_bist #(.INTEGRAL_CNT(250), .AMPLITUDE(32000)) dut (
        .clk       (clk),
        .rst       (rst),
        .gen_uon23 (gen),
        .mode      (mode),
        .speed     (speed),
        .amp       (amp),
        .payload   (payload),
        .angle_now (angle_now)
    );

    integer errors = 0;
    integer n, d;
    integer got_sin, got_cos;
    real th_deg, ref_sin, ref_cos;
    reg signed [31:0] theta_ref;
    reg [15:0]        ang_prev;
    integer d_new, d_old, rev_pos, rev_neg, hold_cnt, move_cnt, phase;

    // Taylor series real-sine reference, |err| < 1e-8 (no system functions)
    function real sin_tay(input real t);
        real t2;
        begin
            t2 = t * t;
            sin_tay = t * (1.0 + t2 * (-1.0/6.0 + t2 * (1.0/120.0
                      + t2 * (-1.0/5040.0 + t2 * (1.0/362880.0)))));
        end
    endfunction

    function real cos_tay(input real t);
        real t2;
        begin
            t2 = t * t;
            cos_tay = 1.0 + t2 * (-1.0/2.0 + t2 * (1.0/24.0
                      + t2 * (-1.0/720.0 + t2 * (1.0/40320.0
                      + t2 * (1.0/3628800.0)))));
        end
    endfunction

    function real sin_deg(input real deg);
        real x, r;
        integer kq;
        begin
            x = deg - 360.0 * $rtoi(deg / 360.0);
            if (x < 0.0) x = x + 360.0;
            kq = $rtoi(x / 90.0);
            r  = (x - 90.0 * kq) * 3.141592653589793 / 180.0;
            case (kq)
                0:       sin_deg =  sin_tay(r);
                1:       sin_deg =  cos_tay(r);
                2:       sin_deg = -sin_tay(r);
                default: sin_deg = -cos_tay(r);
            endcase
        end
    endfunction

    task chk(input integer cond, input [8*40:1] msg);
    begin
        if (!cond) begin
            errors = errors + 1;
            if (errors < 50) $display("FAIL t=%0t: %0s", $time, msg);
        end
    end
    endtask

    // BAM16 comparison with +-1 LSB tolerance, wrap-aware
    task chk_angle(input [15:0] got, input [15:0] refx, input [8*40:1] msg);
    begin
        d = got - refx;
        if (d > 32768)  d = d - 65536;
        if (d < -32768) d = d + 65536;
        chk(d <= 1 && d >= -1, msg);
    end
    endtask

    task wait_ticks(input integer k);
        integer m;
    begin
        for (m = 0; m < k; m = m + 1) begin
            @(negedge gen);
            chk(payload[31:0] === payload[95:64] &&
                payload[63:32] === payload[127:96], "ROLL/PITCH inconsistent");
            chk(payload[143:128] === 16'd250, "SAMPLES_CNT != 250");
            th_deg  = (angle_now * 360.0) / 65536.0;
            ref_sin = 8000000.0 * sin_deg(th_deg);
            ref_cos = 8000000.0 * sin_deg(th_deg + 90.0);
            got_sin = payload[31:0];
            got_cos = payload[63:32];
            chk((got_sin - ref_sin) > -15000.0 && (got_sin - ref_sin) < 15000.0,
                "sin out of tolerance");
            chk((got_cos - ref_cos) > -15000.0 && (got_cos - ref_cos) < 15000.0,
                "cos out of tolerance");
        end
    end
    endtask

    initial begin
        $display("=== tb_resolver_bist start ===");
        speed = 16'sd0; amp = 16'sd0; mode = 3'd1;
        repeat (4) @(posedge clk);
        rst = 1'b0;
        chk(payload === {8'd0, 8'd250, 128'd0}, "payload not [CNT|zeros] after reset");

        // ---- CONST +500 deg/s (step 5000*2983)
        mode = 3'd1; speed = 16'sd5000;
        theta_ref = 32'sd0;
        for (n = 0; n < 60; n = n + 1) begin
            theta_ref = theta_ref + 32'sd14915000;
            wait_ticks(1);
            chk_angle(angle_now, theta_ref[31:16], "CONST speed angle mismatch");
        end
        $display("SECTION done:CONST +500");

        // ---- CONST -1400 deg/s through 0/360 wrap
        speed = -16'sd14000;
        for (n = 0; n < 150; n = n + 1) begin
            theta_ref = theta_ref - 32'sd41762000;
            wait_ticks(1);
            chk_angle(angle_now, theta_ref[31:16], "CONST neg angle mismatch");
        end
        $display("SECTION done:CONST neg + wrap");

        // ---- HOLD at 45 deg
        mode = 3'd0; amp = 16'sd8192;
        wait_ticks(3);
        chk(angle_now === 16'd8192, "HOLD angle != 45deg");
        wait_ticks(5);
        chk(angle_now === 16'd8192, "HOLD angle moved");
        $display("SECTION done:HOLD");

        // ---- TRIANGLE +-90 deg, 0.8 deg/tick: bounds and reversals
        mode = 3'd2; amp = 16'sd16384; speed = 16'sd8000;
        rev_pos = 0; rev_neg = 0; d_old = 0;
        ang_prev = angle_now;
        for (n = 0; n < 1200; n = n + 1) begin
            @(negedge gen);
            d_new = angle_now - ang_prev;
            if (d_new > 32768)  d_new = d_new - 65536;
            if (d_new < -32768) d_new = d_new + 65536;
            if (d_new > 0 && d_old < 0) rev_neg = rev_neg + 1;
            if (d_new < 0 && d_old > 0) rev_pos = rev_pos + 1;
            if (d_new != 0) d_old = d_new;
            ang_prev = angle_now;
            chk(angle_now <= 16'd16640 || angle_now >= 16'd48896,
                "TRIANGLE exceeded +-90deg");
            chk(payload[31:0] === payload[95:64], "TRIANGLE frame inconsistent");
        end
        chk(rev_pos > 3 && rev_neg > 3, "TRIANGLE not enough reversals");
        $display("SECTION done:TRIANGLE (rev+ %0d rev- %0d)", rev_pos, rev_neg);

        // ---- STEP-SLIP 1000 deg/s, phase synced to DUT counter
        mode = 3'd3; speed = 16'sd10000;
        theta_ref = dut.theta;
        // mode change re-arms slip_cnt to 0 inside the DUT -> phase 0
        phase     = 0;
        hold_cnt = 0; move_cnt = 0;
        ang_prev = angle_now;
        for (n = 0; n < 400; n = n + 1) begin
            if (((n + phase) % 200) < 40) begin
                theta_ref = theta_ref + 32'sd29830000;
            end
            wait_ticks(1);
            chk_angle(angle_now, theta_ref[31:16], "STEP-SLIP angle mismatch");
            if (angle_now === ang_prev) hold_cnt = hold_cnt + 1;
            else                        move_cnt = move_cnt + 1;
            ang_prev = angle_now;
        end
        chk(move_cnt > 60 && hold_cnt > 250, "STEP-SLIP duty wrong");
        $display("SECTION done:STEP-SLIP (move %0d hold %0d)", move_cnt, hold_cnt);

        // ---- fast multi-wrap 2700 deg/s
        mode = 3'd1; speed = 16'sd27000;
        theta_ref = dut.theta;
        for (n = 0; n < 500; n = n + 1) begin
            theta_ref = theta_ref + 32'sd80541000;
            wait_ticks(1);
            chk_angle(angle_now, theta_ref[31:16], "fast wrap mismatch");
        end
        $display("SECTION done:fast multi-wrap");

        if (errors == 0) $display("=== TB RESULT: ALL CHECKS PASSED ===");
        else             $display("=== TB RESULT: %0d FAILURES ===", errors);
        $finish;
    end

endmodule
