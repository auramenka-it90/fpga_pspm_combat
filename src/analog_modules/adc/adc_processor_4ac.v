`timescale 1ns / 1ps
// =============================================================================
// MODULE:       adc_processor_4ac
// DESCRIPTION:  Phase-synchronous amplitude front-end (lock-in amplifier /
//               synchronous demodulator) for one AD7367 group (DA21/DA22).
//               Polls the ADC at a fixed 100 kHz rate, multiplies every raw
//               sample by the sign of the comparator reference (comp_in) and
//               integrates over one full carrier period. The integral is
//               published on every rising zero-crossing of comp_in, so one
//               output frame = exactly one 400 Hz network cycle.
//
// CHANNEL MAP (AD7367 SEQ sequencing, see ADC & Resolver Map.md):
//   acc_ch1 <- A1, acc_ch2 <- B1, acc_ch3 <- A2, acc_ch4 <- B2
//
// DEMODULATION PRINCIPLE:
//   acc = SUM( sign(comp_in) * raw_sample ) over a full cycle.
//   In-phase signal adds up (x2), quadrature and DC components cancel out
//   over the symmetric period. cnt_samples reports how many polls were
//   integrated (STM32 normalizes and derives the half-period asymmetry).
//
// DATA PATH:
//   raw int16 -> sign-extend to 32 bit -> signed accumulation -> 32-bit
//   accumulator -> published on comp_in rising edge + ready_ac strobe.
//
// NOTE: unlike adc_processor_4dc there is NO programmable decimation here -
//       the network period itself defines the integration window.
// =============================================================================

module adc_processor_4ac #(
    parameter RANGE1_CFG   = 1'b0,   // Hardwired level for ADC RANGE1 pin
    parameter RANGE0_CFG   = 1'b0,   // Hardwired level for ADC RANGE0 pin
    parameter SAMPLE_TICKS = 1000    // Poll period in clk (1000 @100 MHz = 100 kHz)
)(
    // --- System Clock and Reset ---
    input  wire         clk,         // System clock (100 MHz)
    input  wire         rst_n,       // Synchronous reset (active low)

    // --- Common Reference Input ---
    input  wire         comp_in,     // Cleaned comparator phase signal (UON12/UON23, already debounced)

    // --- ADC Physical Interface (to AD7367 pins) ---
    output wire         cnvst_n, 
    output wire         cs_n, 
    output wire         sclk, 
    output wire         addr, 
    output wire         range0, 
    output wire         range1,
    input  wire         busy, 
    input  wire         dout_a, 
    input  wire         dout_b,

    // --- Interface for STM32 ---
    output reg  [31:0]  acc_ch1,     // Signed full-cycle integral of A1
    output reg  [31:0]  acc_ch2,     // Signed full-cycle integral of B1
    output reg  [31:0]  acc_ch3,     // Signed full-cycle integral of A2
    output reg  [31:0]  acc_ch4,     // Signed full-cycle integral of B2
    output reg  [15:0]  cnt_samples, // Number of polls integrated in the frame
    output reg          ready_ac,    // 1-clk strobe: acc_* and cnt_samples updated (400 Hz)
    output wire         err_timeout_out // ADC watchdog (driver pass-through)
);

    // =========================================================
    // 1. Bit-width calculation function (Eliminates Xst:1710)
    // =========================================================
    function integer f_clog2;
        input integer value;
        begin
            for (f_clog2 = 0; value > 0; f_clog2 = f_clog2 + 1)
                value = value >> 1;
        end
    endfunction

    localparam integer TIMER_WIDTH = (f_clog2(SAMPLE_TICKS - 1) > 0) ? f_clog2(SAMPLE_TICKS - 1) : 1;

    // =========================================================
    // 2. POLL TICK GENERATOR: start_pulse every SAMPLE_TICKS clocks.
    //    If the driver is still busy (e.g. timeout storm) it simply ignores
    //    the start, so ticks are silently swallowed - no deadlock.
    // =========================================================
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

    // =========================================================
    // 3. ADC DRIVER: mode 00 (all channels), two SEQ conversions per poll
    //    (addr=1: A1/B1, addr=0: A2/B2), outputs sign-extended to int16.
    // =========================================================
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

    // =========================================================
    // 4. SIGNAL SIGN EXTENSION AND REFERENCE EDGE DETECTION
    //    ext_chX: int16 -> int32 for overflow-safe accumulation.
    //    comp_edge: 1-clk pulse on the rising (zero-crossing) edge of the
    //    reference; defines the end of one integration period.
    // =========================================================
    wire [31:0] ext_ch1 = {{16{raw_a1[15]}}, raw_a1};
    wire [31:0] ext_ch2 = {{16{raw_b1[15]}}, raw_b1};
    wire [31:0] ext_ch3 = {{16{raw_a2[15]}}, raw_a2};
    wire [31:0] ext_ch4 = {{16{raw_b2[15]}}, raw_b2};

    // Synchronous Edge Detector
    reg comp_d;
    always @(posedge clk) begin
        if (!rst_n) comp_d <= 1'b0;
        else        comp_d <= comp_in;
    end
    
    wire comp_edge = comp_in && !comp_d; 

    // =========================================================
    // 5. Engine: QUAD SYNCHRONOUS DEMODULATOR
    //    Each poll accumulates +/- sample depending on the reference sign
    //    (multiplication by the square wave). On the reference rising edge
    //    the full-cycle integrals are published atomically (all 4 channels +
    //    sample count in one clock), the ready_ac strobe fires and the
    //    accumulators re-arm for the next period.
    //    Overflow: 2^15 x ~250 samples/period fits int32 with large margin.
    // =========================================================
    reg [31:0] int_ch1, int_ch2, int_ch3, int_ch4;
    reg [15:0] cnt_int;

    always @(posedge clk) begin
        if (!rst_n) begin
            int_ch1 <= 32'd0; int_ch2 <= 32'd0; 
            int_ch3 <= 32'd0; int_ch4 <= 32'd0;
            cnt_int <= 16'd0;
            
            acc_ch1 <= 32'd0; acc_ch2 <= 32'd0; 
            acc_ch3 <= 32'd0; acc_ch4 <= 32'd0;
            cnt_samples <= 16'd0;
            ready_ac <= 1'b0;
        end else begin
            ready_ac <= 1'b0; 
            
            if (comp_edge) begin
                // Full period done: publish integrals and re-arm
                acc_ch1 <= int_ch1; acc_ch2 <= int_ch2;
                acc_ch3 <= int_ch3; acc_ch4 <= int_ch4;
                cnt_samples <= cnt_int;
                ready_ac <= 1'b1;  
                
                int_ch1 <= 32'd0; int_ch2 <= 32'd0; 
                int_ch3 <= 32'd0; int_ch4 <= 32'd0;
                cnt_int <= 16'd0;
            end else if (ready_pulse) begin
                // Multiply-by-sign integration, split by half-period
                if (comp_in) begin
                    int_ch1 <= int_ch1 + ext_ch1;
                    int_ch2 <= int_ch2 + ext_ch2;
                    int_ch3 <= int_ch3 + ext_ch3;
                    int_ch4 <= int_ch4 + ext_ch4;
                end else begin
                    int_ch1 <= int_ch1 - ext_ch1;
                    int_ch2 <= int_ch2 - ext_ch2;
                    int_ch3 <= int_ch3 - ext_ch3;
                    int_ch4 <= int_ch4 - ext_ch4;
                end
                cnt_int <= cnt_int + 1'b1;
            end
        end
    end

endmodule
