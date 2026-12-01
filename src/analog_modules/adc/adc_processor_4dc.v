`timescale 1ns / 1ps
// =============================================================================
// MODULE:       adc_processor_4dc
// DESCRIPTION:  DC telemetry front-end for one AD7367 group (DA45).
//               Runs the ad7367_multi_mode hardware controller at a fixed
//               100 kHz poll rate and forwards the RAW samples to the STM32
//               after a programmable boxcar averaging (decimation) filter.
//               Unlike adc_processor_4ac there is NO phase-synchronized
//               amplitude measurement: DC channels are simply averaged.
//
// CHANNEL MAP (AD7367 SEQ sequencing, see ADC & Resolver Map.md):
//   acc_ch1 <- A1, acc_ch2 <- B1, acc_ch3 <- A2, acc_ch4 <- B2
//
// DATA PATH:
//   raw int16 -> sign-extend to 32 bit -> 32-bit boxcar sum (2^shift samples)
//   -> average = sum >>> shift -> 16-bit acc_chX output + ready_dc strobe.
//
// FOOLPROOFING:
//  - shift_sel is clamped to 16 (window <= 65536 samples, 32-bit sum cannot
//    overflow: 65536 * +-32768 = +-2^31 boundary is exactly representable);
//  - driver-side watchdog (err_timeout) is passed through unprocessed.
// =============================================================================

module adc_processor_4dc #(
    parameter RANGE1_CFG       = 1'b0,   // Hardwired level for ADC RANGE1 pin
    parameter RANGE0_CFG       = 1'b0,   // Hardwired level for ADC RANGE0 pin
    parameter integer SAMPLE_TICKS = 1000 // Poll period in clk (1000 @100 MHz = 100 kHz)
)(
    input  wire        clk,          // System clock (100 MHz)
    input  wire        rst_n,        // Synchronous reset (active low)
    input  wire [4:0]  shift_sel,    // Log2 averaging window, from STM32 CTRL reg

    // ADC Physical Interface (to AD7367 pins)
    output wire        cnvst_n, cs_n, sclk, addr, range0, range1,
    input  wire        busy, dout_a, dout_b,

    // Interface for STM32
    output reg [15:0]  acc_ch1,      // Averaged A1 sample (int16)
    output reg [15:0]  acc_ch2,      // Averaged B1 sample (int16)
    output reg [15:0]  acc_ch3,      // Averaged A2 sample (int16)
    output reg [15:0]  acc_ch4,      // Averaged B2 sample (int16)
    output reg         ready_dc,     // 1-clk strobe: averaged outputs updated
    output wire        err_timeout_out // ADC watchdog (driver pass-through)
);

    // =========================================================================
    // 0. UTILITY: ceiling log2 for timer sizing
    // =========================================================================
    function integer f_clog2;
        input integer value;
        begin
            for (f_clog2 = 0; value > 0; f_clog2 = f_clog2 + 1)
                value = value >> 1;
        end
    endfunction

    localparam integer TIMER_WIDTH = (f_clog2(SAMPLE_TICKS - 1) > 0) ? f_clog2(SAMPLE_TICKS - 1) : 1;

    // Clamp shift to 16 and derive the boxcar length (2^shift samples)
    wire [4:0]  safe_shift     = (shift_sel > 5'd16) ? 5'd16 : shift_sel;
    wire [15:0] decimation_max = (16'd1 << safe_shift) - 16'd1;

    // =========================================================================
    // 1. POLL TICK GENERATOR: start_pulse every SAMPLE_TICKS clocks.
    //    If the driver is still busy (e.g. timeout storm) it simply ignores
    //    the start, so ticks are silently swallowed - no deadlock.
    // =========================================================================
    reg [TIMER_WIDTH-1:0] sampling_timer; 
    reg                   start_pulse;

    always @(posedge clk) begin
        if (!rst_n) begin
            sampling_timer <= {TIMER_WIDTH{1'b0}};
            start_pulse    <= 1'b0;
        end else begin
            if (sampling_timer >= (SAMPLE_TICKS - 1)) begin
                sampling_timer <= {TIMER_WIDTH{1'b0}};
                start_pulse    <= 1'b1;
            end else begin
                sampling_timer <= sampling_timer + 1'b1;
                start_pulse    <= 1'b0;
            end
        end
    end

    // =========================================================================
    // 2. ADC DRIVER: mode 00 (all channels), two SEQ conversions per poll
    //    (addr=1: A1/B1, addr=0: A2/B2), outputs sign-extended to int16.
    // =========================================================================
    wire [15:0] raw_a1, raw_b1, raw_a2, raw_b2;
    wire        ready_pulse;

    ad7367_multi_mode u_adc (
        .clk         (clk),
        .rst_n       (rst_n),
        .start       (start_pulse),
        .mode        (2'b00),
        .cfg_range0  (RANGE0_CFG),
        .cfg_range1  (RANGE1_CFG),
        .cnvst_n     (cnvst_n),
        .cs_n        (cs_n),
        .sclk        (sclk),
        .addr        (addr),
        .range0      (range0),
        .range1      (range1),
        .busy        (busy),        
        .dout_a      (dout_a),
        .dout_b      (dout_b),
        .va1         (raw_a1),
        .vb1         (raw_b1),
        .va2         (raw_a2),
        .vb2         (raw_b2),
        .ready       (ready_pulse),
        .module_busy (),
        .err_timeout (err_timeout_out)
    );

    // =========================================================================
    // 3. SIGN EXTENSION TO 32 BIT for overflow-safe accumulation
    // =========================================================================
    wire [31:0] ext_ch1 = {{16{raw_a1[15]}}, raw_a1};
    wire [31:0] ext_ch2 = {{16{raw_b1[15]}}, raw_b1};
    wire [31:0] ext_ch3 = {{16{raw_a2[15]}}, raw_a2};
    wire [31:0] ext_ch4 = {{16{raw_b2[15]}}, raw_b2};

    // =========================================================================
    // 4. BOXCAR AVERAGING FILTER (decimation)
    //    Accumulates 2^safe_shift samples in 32-bit sums; on the last sample
    //    publishes average = sum >>> shift (arithmetic) as 16-bit outputs and
    //    pulses ready_dc for the DMA snapshot, then re-arms the window.
    //    Note: the N-th sample is included through final_chX = int + ext.
    // =========================================================================
    reg [15:0] decimation_cnt; 
    reg [31:0] int_ch1, int_ch2, int_ch3, int_ch4;

    wire [31:0] final_ch1 = int_ch1 + ext_ch1;
    wire [31:0] final_ch2 = int_ch2 + ext_ch2;
    wire [31:0] final_ch3 = int_ch3 + ext_ch3;
    wire [31:0] final_ch4 = int_ch4 + ext_ch4;

    always @(posedge clk) begin
        if (!rst_n) begin
            decimation_cnt <= 16'd0;
            int_ch1  <= 32'd0; int_ch2  <= 32'd0; int_ch3  <= 32'd0; int_ch4  <= 32'd0;
            acc_ch1  <= 16'd0; acc_ch2  <= 16'd0; acc_ch3  <= 16'd0; acc_ch4  <= 16'd0;
            ready_dc <= 1'b0;
        end else begin
            ready_dc <= 1'b0; 
            
            if (ready_pulse) begin
                if (decimation_cnt >= decimation_max) begin
                    // Window complete: publish average and re-arm
                    acc_ch1  <= final_ch1[safe_shift +: 16];
                    acc_ch2  <= final_ch2[safe_shift +: 16];
                    acc_ch3  <= final_ch3[safe_shift +: 16];
                    acc_ch4  <= final_ch4[safe_shift +: 16];
                    ready_dc <= 1'b1; 
                    
                    int_ch1  <= 32'd0; int_ch2  <= 32'd0; 
                    int_ch3  <= 32'd0; int_ch4  <= 32'd0;
                    decimation_cnt <= 16'd0;
                end else begin
                    // Partial window: keep summing
                    int_ch1  <= int_ch1 + ext_ch1;
                    int_ch2  <= int_ch2 + ext_ch2;
                    int_ch3  <= int_ch3 + ext_ch3;
                    int_ch4  <= int_ch4 + ext_ch4;
                    decimation_cnt <= decimation_cnt + 1'b1;
                end
            end
        end
    end

endmodule
