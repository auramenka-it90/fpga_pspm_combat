`timescale 1ns / 1ps

// =============================================================================
// TESTBENCH: dac_ad5543_block + ad5543_dac_ctrl  vs  AD5543 datasheet (Rev H)
// AD5543 model: 16-bit word, MSB first, latched on CLK RISING edge,
// serial register -> DAC register on CS rising edge (no CLK toggling near it).
// Spec: tCH/tCL >= 10 ns, tDS >= 5 ns, tDH >= 10 ns, tCSH >= 10 ns, fCLK <= 50 MHz
// =============================================================================
module tb_ad5543_dac;

    reg clk = 0;
    reg rst = 1;
    always #5 clk = ~clk;   // 100 MHz

    reg  [5:0]  cpu_addr = 0;
    reg  [15:0] cpu_di   = 0;
    reg         cpu_wr   = 0;
    reg         cpu_rd   = 0;
    wire [15:0] cpu_do;

    reg  [159:0] hard_data = 0;
    reg          hard_trig = 0;

    wire [10:1] cs_n;
    wire        sclk;
    wire        sdi;

    integer checks = 0;
    integer fails  = 0;

    dac_ad5543_block #(.ADR_WIDTH(6)) dut (
        .clk(clk), .rst(rst),
        .cpu_addr(cpu_addr), .cpu_di(cpu_di), .cpu_wr(cpu_wr), .cpu_rd(cpu_rd),
        .cpu_do(cpu_do),
        .hard_data_in(hard_data), .hard_trigger(hard_trig),
        .dac_cs_n(cs_n), .dac_clk(sclk), .dac_sdi(sdi)
    );

    // =====================================================================
    // state arrays
    // =====================================================================
    reg  [15:0] cap  [1:10];
    integer     trn  [1:10];
    reg  [15:0] mreg [1:10];
    reg  [4:0]  nb   [1:10];
    real        t_cs_fall [1:10];
    integer     v_partial = 0;

    // global timing observers
    real t_sdi_chg   = -1.0;
    real t_sclk_chg  = -1.0;
    real t_last_rise = -1.0;
    real t_p = -1.0, t_n = -1.0;
    integer mn_hi = 1000000, mn_lo = 1000000, mn_per = 1000000;
    real dds;
    integer mn_tds = 1000000;
    integer v_tds = 0, v_tdh = 0, v_tcsh = 0;

    always @(sdi) begin
        if (t_last_rise >= 0.0 && ($realtime - t_last_rise) < 10.0) begin
            v_tdh = v_tdh + 1;
            $display("VTDH t=%0t: SDI changed %0f ns after latching rising edge",
                     $time, $realtime - t_last_rise);
        end
        t_sdi_chg = $realtime;
    end

    always @(sclk) begin
        t_sclk_chg = $realtime;
    end

    reg sclk_d = 1'b0;
    always @(sclk) begin
        if (sclk === 1'b1 && sclk_d !== 1'b1) begin
            if (t_p >= 0.0 && ($realtime - t_p) < mn_per)  mn_per = $rtoi($realtime - t_p);
            if (t_n >= 0.0 && ($realtime - t_n) < mn_hi)   mn_hi  = $rtoi($realtime - t_n);
            t_p = $realtime;
        end else if (sclk === 1'b0 && sclk_d === 1'b1) begin
            if (t_p >= 0.0 && ($realtime - t_p) < mn_lo) mn_lo = $rtoi($realtime - t_p);
            t_n = $realtime;
        end
        sclk_d = (sclk === 1'b1);
    end

    // tDS checker: after each rising edge with any CS active, let deltas settle
    always @(posedge sclk) begin
        if (cs_n[10:1] !== 10'h3FF) begin
            t_last_rise = $realtime;
            #0.2;
            if (t_sdi_chg >= 0.0) begin
                dds = $realtime - t_sdi_chg;
                if (dds < 5.0) begin
                    v_tds = v_tds + 1;
                    $display("VTDS t=%0t: SDI setup only %0f ns (< 5 ns)", $time, dds);
                end
                if (dds < mn_tds) mn_tds = $rtoi(dds);
            end
        end
    end

    // per-chip models: latch on rising, frame-load on CS rising
    genvar g;
    generate for (g = 1; g <= 10; g = g + 1) begin : M
        always @(posedge sclk) begin
            if (cs_n[g] === 1'b0) begin
                mreg[g] <= {mreg[g][14:0], sdi};
                nb[g]   <= nb[g] + 1'b1;
            end
        end
        always @(cs_n[g]) begin
            if (cs_n[g] === 1'b0) begin
                nb[g] <= 3'd0;
                t_cs_fall[g] = $realtime;
            end else begin                      // CS rising: transfer serial->DAC reg
                if (t_cs_fall[g] > 0.0) begin
                    if (nb[g] == 16) begin
                        cap[g] <= mreg[g];
                        trn[g] <= trn[g] + 1;
                    end else v_partial = v_partial + 1;
                    if (($realtime - t_sclk_chg) < 10.0) begin
                        v_tcsh = v_tcsh + 1;
                        $display("VTCSH chip %0d t=%0t: CS up only %0f ns after last CLK edge",
                                 g, $time, $realtime - t_sclk_chg);
                    end
                    if (g == 5) $display("MODEL5 t=%0t frame load: cap=%h nb=%0d", $time, mreg[5], nb[5]);
                end
            end
        end
    end endgenerate

    // =====================================================================
    // helpers
    // =====================================================================
    task fwr; input [5:0] a; input [15:0] d; begin
        @(negedge clk); cpu_addr = a; cpu_di = d; cpu_wr = 1;
        @(negedge clk); cpu_wr = 0;
    end endtask

    task frd; input [5:0] a; output [15:0] q; begin
        @(negedge clk); cpu_addr = a; cpu_rd = 1;
        @(negedge clk); q = cpu_do; cpu_rd = 0;
    end endtask

    task chk; input integer cond; input [255:0] name; begin
        checks = checks + 1;
        if (!cond) begin
            fails = fails + 1;
            $display("FAIL t=%0t: %0s", $time, name);
        end
    end endtask

    function integer total_tx0;
        input dummy;
        integer ii;
        begin
            total_tx0 = 0;
            for (ii = 1; ii <= 10; ii = ii + 1) total_tx0 = total_tx0 + trn[ii];
        end
    endfunction

    integer i;
    reg [15:0] q;
    integer tx0;

    initial begin
        for (i = 1; i <= 10; i = i + 1) begin
            cap[i] = 16'hxxxx; trn[i] = 0; nb[i] = 0; mreg[i] = 0;
            t_cs_fall[i] = -1.0;
        end
        repeat (5) @(negedge clk); rst = 0;
        repeat (5) @(negedge clk);

        // ---- T1: plain write, full 16-bit frame capture ----
        fwr(6'd5, 16'hBEEF);
        #8000;
        chk(trn[5] == 1,     "T1: DAC5 transaction completed");
        chk(cap[5] == 16'hBEEF, "T1: DAC5 full 16-bit frame matches BEEF");

        // ---- T2: register readback ----
        frd(6'd5, q);
        chk(q == 16'hBEEF, "T2: readback of DAC5 data register");

        // ---- T3: bipolar offset binary (2's complement -> offset binary = d^0x8000) ----
        fwr(6'd11, 16'h0010);          // bipolar mask bit for DAC5
        fwr(6'd5, 16'hFB2E);           // -1234
        #8000;
        $display("INFO T3: bipolar in=fb2e captured=%h expected=%h",
                 cap[5], 16'hFB2E ^ 16'h8000);
        chk(cap[5] == (16'hFB2E ^ 16'h8000),
            "T3: bipolar maps sign bit15 to offset-binary (d^0x8000)");

        // ---- T4: hardware sweep, all 10 ----
        for (i = 1; i <= 10; i = i + 1)
            hard_data[(i*16)-1 -: 16] = 16'h1000 + i[15:0];
        fwr(6'd11, 16'h0000);
        fwr(6'd13, 16'h83FF);          // EN + mask all
        tx0 = total_tx0(0);
        @(negedge clk); hard_trig = 1;
        @(negedge clk); hard_trig = 0;
        #60000;
        chk(total_tx0(0) == tx0 + 10, "T4: sweep produced exactly 10 transactions");
        for (i = 1; i <= 10; i = i + 1)
            chk(cap[i] == (16'h1000 + i), "T4: sweep DAC word matches hard_data slice");

        // ---- T5: back-to-back writes must not lose the second value ----
        fwr(6'd4, 16'hAAAA);
        fwr(6'd4, 16'h5555);
        #10000;
        $display("INFO T5: trn[4]=%0d cap[4]=%h", trn[4], cap[4]);
        chk(cap[4] == 16'h5555, "T5: second write not lost (latest wins)");

        // ---- T6: trigger with mask subset (DAC1 + DAC10) ----
        fwr(6'd13, 16'h8201);
        tx0 = total_tx0(0);
        @(negedge clk); hard_trig = 1;
        @(negedge clk); hard_trig = 0;
        #20000;
        chk(total_tx0(0) == tx0 + 2, "T6: masked sweep = 2 transactions");

        // ---- T7: status ----
        frd(6'd12, q);
        chk(q[0] == 1'b1, "T7: STATUS.ready = 1 when idle");

        // ---- verdicts ----
        $display("----------------------------------------------------------");
        $display("SCLK: min period=%0dns high=%0dns low=%0dns (tCH/tCL>=10, fCLK<=50MHz)",
                 mn_per, mn_hi, mn_lo);
        $display("tDS: min=%0dns (>=5)  violations tDS=%0d tDH=%0d tCSH=%0d partial=%0d",
                 mn_tds, v_tds, v_tdh, v_tcsh, v_partial);
        $display("checks=%0d  fails=%0d", checks, fails);
        $display("VERDICT: %0s",
                 (fails == 0 && mn_hi >= 10 && mn_lo >= 10 && mn_tds >= 5
                  && v_tds == 0 && v_tdh == 0 && v_tcsh == 0 && v_partial == 0)
                 ? "PASS" : "SEE FAILURES ABOVE");
        $finish;
    end

    initial begin
        #500000;
        $display("TIMEOUT"); $finish;
    end

endmodule
