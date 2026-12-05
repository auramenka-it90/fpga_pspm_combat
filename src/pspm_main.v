`include "define.v"
`timescale 1ns / 1ps

// =============================================================================
// MODULE: pspm_main (Top-Level)
// 
// DESCRIPTION:
//  High-Performance Mixed-Signal Processing System for Motor/Motion Control.
//  Implements a dual-plane architecture (Control Plane + Data Plane) over a 
//  shared physical SPI bus using two independent Chip Selects (NSS_P, NSS_D).
//  Includes UART/RS-485 hardware multiplexer for DD4 and DD5 transceivers.
//
//  Subsystems:
//   - DA36: Resolver ADC (Synchronous lock-in demodulation).
//   - DA21: Elevation ADC (4x AC Channels synchronized to UON23).
//   - DA22: Azimuth ADC   (4x AC Channels synchronized to UON12).
//   - DA45: Telemetry ADC (4x DC Channels with dynamic decimation).
//   - 10x AD5543 multiplying DACs with atomic DMA latch.
//   - Dual Comparator Watchdog (UON12 / UON23).
//
//  Target Silicon: Xilinx Spartan-6 (XC6SLX9-TQG144)
//  Toolchain:      Aldec Active-HDL 9.2 / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =============================================================================

module pspm_main (
    // --- System Clock Input ---
    input  wire                         clk_60mHz,       // P55 (60 MHz osc D2)

    // --- External Flash Lockout Line (Hardware protection for shared SPI) ---
    output wire                         w25q128_nss,     // P38 (Flash CSO_B) - STM32 side: INPUT

    // =========================================================================
    // SHARED SPI BUS (STM32 <-> FPGA)
    // =========================================================================
    input  wire                         spi_stm32_sck,   // P70 (STM32 PA5, CCLK dual-purpose)
    input  wire                         spi_stm32_mosi,  // P64 (STM32 PA7)
    output wire                         spi_stm32_miso,  // P65 (STM32 PA6)
    
    // --- Chip Selects ---
    input  wire                         spi_stm32_nss_p, // P48 CS for Polling / Config (PB0)
    input  wire                         spi_stm32_nss_d, // P50 CS for DMA / Burst (PB2)

    // --- Global Hardware Interrupt ---
    output wire                         fpga_2_stm32_interrupt_N, // P51 (STM32 PB10 / EXTI10)

    // =========================================================================
    // UART / RS-485 MULTIPLEXER INTERFACE
    // =========================================================================
    input  wire                         usart2_fpga_tx,  // P58 (TX data from STM32 PA2)
    output wire                         usart2_fpga_rx,  // P57 (RX data to STM32 PA3)

    // --- RS-485 / RS-422 Channel 1 (Transceiver DD4) ---
    output wire                         tx2,             // P11 TX output to DD4 (DI)
    input  wire                         rx2,             // P10 RX input from DD4 (RO)
    output wire                         de2,             // P12 Transmitter Driver Enable for DD4 (DE/RE_N)

    // --- RS-485 / RS-422 Channel 2 (Transceiver DD5) ---
    output wire                         tx3,             // P15 TX output to DD5 (DI)
    input  wire                         rx3,             // P14 RX input from DD5 (RO)
    output wire                         de3,             // P17 Transmitter Driver Enable for DD5 (DE/RE_N)
    
    // --- External Test Points & LEDs ---
    output wire [8:5]                   tp,              // TP5=P81, TP6=P80, TP7=P79, TP8=P8 (debug mux)
    output wire [2:0]                   led,             // [0]=P26 VD35 green, [1]=P27 VD36 yellow, [2]=P29 VD37 red
    
    // =========================================================================
    // PHYSICAL PINS: COMPARATORS, ADCs, DACs
    // =========================================================================
    // Comparators (3-Phase Zero-Crossing)
    input  wire                         UON12,           // P5  (Phase 1-2 comparator)
    input  wire                         UON23,           // P6  (Phase 2-3 comparator)
    
    // DA36: Resolver ADC (AD7367)
    output wire                         res_cnvst_n,     // P98  (CNV3)
    output wire                         res_cs_n,        // P95  (CS_ADC3)
    output wire                         res_sclk,        // P97  (CLK_ADC3)
    output wire                         res_addr,        // P100 (ADDR3)
    input  wire                         res_busy,        // P99  (BUSY3)
    input  wire                         res_dout_a,      // P102 (OUTA3)
    input  wire                         res_dout_b,      // P101 (OUTB3)

    // DA21: Elevation ADC (AD7367 - 4x AC)
    output wire                         da21_cnvst_n,    // P119 (CNV1)
    output wire                         da21_cs_n,       // P117 (CS_ADC1)
    output wire                         da21_sclk,       // P118 (CLK_ADC1)
    output wire                         da21_addr,       // P121 (ADDR1)
    input  wire                         da21_busy,       // P120 (BUSY1)
    input  wire                         da21_dout_a,     // P124 (OUTA1)
    input  wire                         da21_dout_b,     // P123 (OUTB1)

    // DA22: Azimuth ADC (AD7367 - 4x AC)
    output wire                         da22_cnvst_n,    // P111 (CNV2)
    output wire                         da22_cs_n,       // P104 (CS_ADC2)
    output wire                         da22_sclk,       // P105 (CLK_ADC2)
    output wire                         da22_addr,       // P114 (ADDR2)
    input  wire                         da22_busy,       // P112 (BUSY2)
    input  wire                         da22_dout_a,     // P116 (OUTA2)
    input  wire                         da22_dout_b,     // P115 (OUTB2)

    // DA45: Telemetry ADC (AD7367 - 4x DC)
    output wire                         da45_cnvst_n,    // P87 (CNV4)
    output wire                         da45_cs_n,       // P84 (CS_ADC4)
    output wire                         da45_sclk,       // P85 (CLK_ADC4)
    output wire                         da45_addr,       // P92 (ADDR4)
    input  wire                         da45_busy,       // P88 (BUSY4)
    input  wire                         da45_dout_a,     // P94 (OUTA4)
    input  wire                         da45_dout_b,     // P93 (OUTB4)

    // DACs (10x AD5543)
    output wire [10:1]                  dac_cs_n,        // [1..6]=P142..P137, [7]=P134, [8]=P133, [9]=P132, [10]=P131
    output wire                         dac_clk,         // P127 (CLK_DAC)
    output wire                         dac_sdi          // P126 (SDI_DAC)
);

    // =========================================================================
    // HARDWARE FLASH LOCKOUT
    // Keep external SPI Flash in disabled/standby mode to prevent MISO contention.
    // =========================================================================
    assign w25q128_nss = 1'b1;

    // =========================================================================
    // SYSTEM CLOCK & RESET
    // =========================================================================
    wire clk; 
    wire rst; 
    wire tick_1khz;
    wire tick_100hz;

    system_clk_rst u_sys_clk_rst (
        .ext_clk_60  (clk_60mHz),
        .clk_100     (clk),
        .rst_sync    (rst),
        .tick_1khz   (tick_1khz),
        .tick_100hz  (tick_100hz)
    );

    // =========================================================================
    // INTERNAL 400 Hz 3-PHASE GENERATOR (BIST / Self-Test)
    // =========================================================================
    wire gen_uon12;
    wire gen_uon23;
(* keep = "TRUE" *) wire gen_uon31_w; // Reserved phase-3 output (kept, unused yet)

    bist_generator #(
        .SYS_CLK_FREQ (`_D_CLK_),        // 100 MHz
        .TARGET_FREQ  (400)              // 400 Hz
    ) u_bist_gen (
        .clk          (clk),
        .rst          (rst),
        .gen_uon12    (gen_uon12),
        .gen_uon23    (gen_uon23),
        .gen_uon31    (gen_uon31_w)      // Reserved third phase, not wired yet
    );

    // =========================================================================
    // CONTROL PLANE: SPI POLLING BRIDGE (Uses NSS_P)
    // =========================================================================
    // Control plane wire set (cfg_* = register bridge on NSS_P, see the
    // dma_data_* family on NSS_D for the data plane). Names are written
    // from the FPGA fabric point of view: "to_fpga" = into the peripheral
    // fabric, "from_fpga" = back to the STM32 over MISO.
    wire [`_D_S_ADDR_WIDTH_-1:0] cfg_addr_raw;         // Parsed [device|register] address of the current SPI command
    wire [`_D_DATA_WIDTH_-1:0]   cfg_data_to_fpga;     // Word written by the STM32: feeds cpu_di of every device
    wire [`_D_DATA_WIDTH_-1:0]   cfg_data_from_fpga;   // Device read bus muxed by addr_dev_s: feeds MISO
    wire                         cfg_wr_strobe;        // Single-cycle pulse on a completed write frame
    wire                         cfg_rd_active;        // High while a read frame is being shifted out
    wire                         cfg_miso_internal;    // Bridge MISO driver (pad mux on NSS_P, see below)

    spi_stm32_fpga_bridge u_spi_config (
        .clk       (clk),          
        .rst       (rst),          
        .spi_in    (spi_stm32_mosi),  
        .sck_in    (spi_stm32_sck),   
        .nss_in    (spi_stm32_nss_p), 
        .spi_out   (cfg_miso_internal), 
        .addr      (cfg_addr_raw),
        .dout      (cfg_data_to_fpga), 
        .din       (cfg_data_from_fpga),
        .wr_strobe (cfg_wr_strobe),
        .rd        (cfg_rd_active),      
        .busy      () 
    );

    // --- Address and Device Decoding ---
    wire [`_D_S_DEV_ADDR_WIDTH_-1:0]  addr_dev_s  = cfg_addr_raw[`_D_S_DEV_HI_:`_D_S_DEV_LO_];
    wire [`_D_S_CHIP_ADDR_WIDTH_-1:0] addr_chip_s = cfg_addr_raw[`_D_S_CHIP_HI_:`_D_S_CHIP_LO_];

    // Array of strobes and read buses per peripheral device
    wire [`_D_S_NUM_OF_DEV_:1] wr_dev_s;
    wire [`_D_S_NUM_OF_DEV_:1] rd_dev_s;
    wire [`_D_DATA_WIDTH_-1:0] data_rd_dev_s [1:`_D_S_NUM_OF_DEV_];

    genvar j;
    generate
        for (j = 1; j <= `_D_S_NUM_OF_DEV_; j = j + 1) begin: SPI_GEN
            assign rd_dev_s[j] = (addr_dev_s == j) ? cfg_rd_active : 1'b0;
            assign wr_dev_s[j] = (addr_dev_s == j) ? cfg_wr_strobe : 1'b0;
        end
    endgenerate

    // Multi-Device SPI Read multiplexer
    assign cfg_data_from_fpga = 
        (addr_dev_s == `_D_S_DEBUG_ID_)     ? data_rd_dev_s[`_D_S_DEBUG_ID_]     :
        (addr_dev_s == `_D_S_INT_CTRL_ID_)  ? data_rd_dev_s[`_D_S_INT_CTRL_ID_]  : 
        (addr_dev_s == `_D_S_DAC_ID_)       ? data_rd_dev_s[`_D_S_DAC_ID_]       : 
        (addr_dev_s == `_D_S_RESOLVER_ID_)  ? data_rd_dev_s[`_D_S_RESOLVER_ID_]  : 
        (addr_dev_s == `_D_S_COMP_ID_)      ? data_rd_dev_s[`_D_S_COMP_ID_]      : 
        (addr_dev_s == `_D_S_ADC_BLOCK_ID_) ? data_rd_dev_s[`_D_S_ADC_BLOCK_ID_] : 
        {`_D_DATA_WIDTH_{1'b0}};

    // =========================================================================
    // DATA PLANE: SPI DMA BURST BRIDGE (Uses NSS_D)
    // =========================================================================
    wire [(16 * `_D_DMA_DAC_WORDS_)-1:0] dma_data_from_stm32; // 160 bits (10 DACs)
    wire [(16 * `_D_DMA_WORDS_)-1:0]     dma_data_to_stm32;   // 544 bits (34 words)
    
    wire dma_wr_strobe; 
    wire dma_rd_strobe; 
    wire dma_miso_internal;

    spi_stm32_multi_word_bridge #(
        .READ_WORDS (`_D_DMA_WORDS_),     // 34 words (544 bits)
        .WRITE_WORDS(`_D_DMA_DAC_WORDS_)  // 10 words (160 bits)
    ) u_spi_dma (
        .clk       (clk),       
        .rst       (rst),       
        .spi_in    (spi_stm32_mosi),  
        .sck_in    (spi_stm32_sck),   
        .nss_in    (spi_stm32_nss_d), 
        .spi_out   (dma_miso_internal),   
        .dout      (dma_data_from_stm32),      
        .din       (dma_data_to_stm32),       
        .wr_strobe (dma_wr_strobe), 
        .rd_strobe (dma_rd_strobe), 
        .busy      ()       
    );

    // =========================================================================
    // MISO ARBITRATION (Top-Level Tri-State)
    // =========================================================================
    assign spi_stm32_miso = (!spi_stm32_nss_p) ? cfg_miso_internal :
                            (!spi_stm32_nss_d) ? dma_miso_internal : 
                            1'bZ;

    // =========================================================================
    // CONTROL PLANE: DEBUG MODULE (Device ID = 1)
    // =========================================================================
    wire [`_D_DATA_WIDTH_-1:0] debug_misc_out; 
    wire [14:0]                debug_tp_mux_out;
    wire [4:0]                 debug_tp8_mux_out;
    wire [2:0]                 rbi_mode;
    wire [15:0]                rbi_speed;
    wire [15:0]                rbi_amp;
    wire [15:0]                rbi_angle_now;

    debug_module #(
        .ADR_WIDTH (`_D_S_CHIP_ADDR_WIDTH_),
        .DATA_WIDTH(`_D_DATA_WIDTH_)
    ) u_debug_module (
        .clk              (clk),
        .rst              (rst),
        .cpu_addr         (addr_chip_s),
        .cpu_di           (cfg_data_to_fpga),
        .cpu_wr           (wr_dev_s[`_D_S_DEBUG_ID_]),
        .cpu_rd           (rd_dev_s[`_D_S_DEBUG_ID_]),
        .cpu_do           (data_rd_dev_s[`_D_S_DEBUG_ID_]),
        .misc_out         (debug_misc_out),
        .tp_mux_out       (debug_tp_mux_out),
        .tp8_mux_out      (debug_tp8_mux_out),
        .rbi_mode         (rbi_mode),
        .rbi_speed        (rbi_speed),
        .rbi_amp          (rbi_amp),
        .rbi_angle        (rbi_angle_now)
    );

    // Physical LED mapping (UCF): led[0]=VD35 (green), led[1]=VD36 (yellow),
    // led[2]=VD37 (red). Board wiring is ACTIVE LOW: the Xilinx pin is the LED
    // cathode path (VD2..VD4 -> R166..R168 -> +3.3 V), so LOGIC 0 lights the
    // LED. MISC bits [2:0] keep "1 = on" semantics; polarity inverted here.
    assign led = ~debug_misc_out[2:0];

    // =========================================================================
    // UART / RS-485 HARDWARE MULTIPLEXER (Controlled by debug_misc_out[3])
    // =========================================================================
    // STM32 USART2 is routed to exactly one transceiver at a time.
    // sel=0 (reset default): DD4 active, sel=1: DD5 active. Inactive channel
    // holds its DI high (idle) and its DE/RE_N low (= receive-only, safe).
    wire uart_mux_sel = debug_misc_out[3];

    assign tx2 = (uart_mux_sel == 1'b0) ? usart2_fpga_tx : 1'b1;
    assign tx3 = (uart_mux_sel == 1'b1) ? usart2_fpga_tx : 1'b1;

    assign usart2_fpga_rx = (uart_mux_sel == 1'b0) ? rx2 : rx3;

    assign de2 = (uart_mux_sel == 1'b0) ? 1'b1 : 1'b0;
    assign de3 = (uart_mux_sel == 1'b1) ? 1'b1 : 1'b0;

    // =========================================================================
    // COMPARATOR & WATCHDOG BLOCK (Device ID = 5)
    // =========================================================================
    // Phase input source: MISC bit[5]=1 feeds the internal 400 Hz BIST
    // generator instead of the physical comparator pins (self-test mode).
    wire uon12_selected = debug_misc_out[5] ? gen_uon12 : UON12;
    wire uon23_selected = debug_misc_out[5] ? gen_uon23 : UON23;

    wire comp_uon12_clean;
    wire comp_uon23_clean;
    wire [31:0] comp_dma_payload; // 2 words
    wire irq_freq_err;

    // DMA status word flags sourced from the analog blocks
    wire        st_adc_err;   // adc_block aggregated watchdog
    wire        st_res_err;   // resolver_block watchdog
    wire        st_res_ovr;   // resolver_block overrun
    wire        st_err_12;    // comparator freq watchdog phase 1-2
    wire        st_err_23;    // comparator freq watchdog phase 2-3

    comparator_block #(
        .ADR_WIDTH    (`_D_S_CHIP_ADDR_WIDTH_),
        .DATA_WIDTH   (`_D_DATA_WIDTH_)
    ) u_comp_block (
        .clk          (clk),
        .rst          (rst),
        .cpu_addr     (addr_chip_s),
        .cpu_di       (cfg_data_to_fpga),
        .cpu_wr       (wr_dev_s[`_D_S_COMP_ID_]),
        .cpu_rd       (rd_dev_s[`_D_S_COMP_ID_]),
        .cpu_do       (data_rd_dev_s[`_D_S_COMP_ID_]),
        .comp_dma_out (comp_dma_payload),
        .uon12_in     (uon12_selected),
        .uon23_in     (uon23_selected),
        .uon12_clean  (comp_uon12_clean),
        .uon23_clean  (comp_uon23_clean),
        .irq_freq_err (irq_freq_err),
        .err_12_out   (st_err_12),
        .err_23_out   (st_err_23)
    );

    // Hardware Multiplexer for Resolver Reference Phase: Bit [4] (0=UON12, 1=UON23)
    // MISC bit[6] (Resolver BIST) forces the real lock-in detector to stop:
    // its reference input is held low, DMA data comes from resolver_bist.
    wire res_bist_en  = debug_misc_out[6];
    wire res_comp_mux = res_bist_en ? 1'b0
                                    : (debug_misc_out[4] ? comp_uon23_clean : comp_uon12_clean);

    // =========================================================================
    // CONTROL PLANE: INTERRUPT CONTROLLER (Device ID = 2)
    // =========================================================================
    wire irq_adc_data_ready_uon23;
    
    wire [2:0] hardware_irq_bus = {
        tick_100hz,                 // IRQ [2]: 100 Hz System Heartbeat (1-clk strobe)
        irq_freq_err,               // IRQ [1]: Frequency Watchdog Error
        irq_adc_data_ready_uon23             // IRQ [0]: ADC Block Data Ready (UON23)
    };

    interrupt_controller #(
        .ADR_WIDTH (`_D_S_CHIP_ADDR_WIDTH_),
        .IRQ_LINES (`_D_IRQ_LINES_)              // Exactly 3 active lines!
    ) u_ic_inst (
        .clk        (clk), 
        .rst        (rst), 
        .cpu_addr   (addr_chip_s),
        .cpu_di     (cfg_data_to_fpga),
        .cpu_wr     (wr_dev_s[`_D_S_INT_CTRL_ID_]),
        .cpu_rd     (rd_dev_s[`_D_S_INT_CTRL_ID_]),
        .cpu_do     (data_rd_dev_s[`_D_S_INT_CTRL_ID_]),
        .irq_inputs (hardware_irq_bus), 
        .irq_out_N  (fpga_2_stm32_interrupt_N) 
    );

    // =========================================================================
    // DATA PLANE: ADC SUBSYSTEM (DA21 4AC, DA22 4AC, DA45 4DC) (Device ID = 6)
    // =========================================================================
    wire [351:0] adc_dma_payload; // 22 words

    adc_block #(
        .ADR_WIDTH    (`_D_S_CHIP_ADDR_WIDTH_),
        .DATA_WIDTH   (`_D_DATA_WIDTH_),
        .SAMPLE_TICKS (`_D_RES_SAMPLE_TICKS_)
    ) u_adc_subsystem (
        .clk             (clk),
        .rst             (rst),
        
        .cpu_addr        (addr_chip_s),
        .cpu_di          (cfg_data_to_fpga),
        .cpu_wr          (wr_dev_s[`_D_S_ADC_BLOCK_ID_]),
        .cpu_rd          (rd_dev_s[`_D_S_ADC_BLOCK_ID_]),
        .cpu_do          (data_rd_dev_s[`_D_S_ADC_BLOCK_ID_]),
        
        .adc_data_out    (adc_dma_payload),
        .irq_adc_data_ready_uon23 (irq_adc_data_ready_uon23),
        .dma_ack         (dma_rd_strobe),
        .err_sticky_out  (st_adc_err),
        
        .comp_uon12      (comp_uon12_clean), // Synced to Phase 1-2
        .comp_uon23      (comp_uon23_clean), // Synced to Phase 2-3
        
        .da21_cnvst_n    (da21_cnvst_n), 
        .da21_cs_n       (da21_cs_n), 
        .da21_sclk       (da21_sclk), 
        .da21_addr       (da21_addr), 
        .da21_range0     (),
        .da21_range1     (),
        .da21_busy       (da21_busy), 
        .da21_dout_a     (da21_dout_a), 
        .da21_dout_b     (da21_dout_b),	
        
        .da22_cnvst_n    (da22_cnvst_n), 
        .da22_cs_n       (da22_cs_n), 
        .da22_sclk       (da22_sclk), 
        .da22_addr       (da22_addr), 
        .da22_range0     (),
        .da22_range1     (),
        .da22_busy       (da22_busy), 
        .da22_dout_a     (da22_dout_a), 
        .da22_dout_b     (da22_dout_b),	
        
        .da45_cnvst_n    (da45_cnvst_n), 
        .da45_cs_n       (da45_cs_n), 
        .da45_sclk       (da45_sclk), 
        .da45_addr       (da45_addr), 
        .da45_range0     (),
        .da45_range1     (),
        .da45_busy       (da45_busy), 
        .da45_dout_a     (da45_dout_a), 
        .da45_dout_b     (da45_dout_b)
    );

    // =========================================================================
    // DATA PLANE: RESOLVER SUBSYSTEM (DA36) (Device ID = 4)
    // =========================================================================
    wire [143:0] res_dma_payload; // 9 words
    
    resolver_block #(
        .ADR_WIDTH    (`_D_S_CHIP_ADDR_WIDTH_),
        .DATA_WIDTH   (`_D_DATA_WIDTH_),
        .SAMPLE_TICKS (`_D_RES_SAMPLE_TICKS_)
    ) u_resolver_block (
        .clk          (clk),
        .rst          (rst),
        
        .cpu_addr     (addr_chip_s),
        .cpu_di       (cfg_data_to_fpga),
        .cpu_wr       (wr_dev_s[`_D_S_RESOLVER_ID_]),
        .cpu_rd       (rd_dev_s[`_D_S_RESOLVER_ID_]),
        .cpu_do       (data_rd_dev_s[`_D_S_RESOLVER_ID_]),
        
        .res_data_out (res_dma_payload),
        .data_ready   (), 
        .dma_ack      (dma_rd_strobe),
        .err_sticky_out (st_res_err),
        .overrun_out    (st_res_ovr),
        
        .comp_in      (res_comp_mux), 
        .cnvst_n      (res_cnvst_n), 
        .cs_n         (res_cs_n), 
        .sclk         (res_sclk), 
        .addr         (res_addr), 
        .busy         (res_busy), 
        .dout_a       (res_dout_a), 
        .dout_b       (res_dout_b),
        .range0       (),
        .range1       ()
    );

    // Resolver Telemetry BIST: synthetic 400 Hz frames (MISC bit[6] enable).
    // Time base is the raw gen_uon23 edge, independent of MISC bit[5].
    wire [143:0] res_bist_payload;

    resolver_bist u_resolver_bist (
        .clk        (clk),
        .rst        (rst),
        .gen_uon23  (gen_uon23),
        .mode       (rbi_mode),
        .speed      (rbi_speed),
        .amp        (rbi_amp),
        .payload    (res_bist_payload),
        .angle_now  (rbi_angle_now)
    );

    // Data-plane substitution: DMA always sees one coherent 9-word frame
    wire [143:0] res_payload_active = res_bist_en ? res_bist_payload : res_dma_payload;

    // =========================================================================
    // DATA PLANE: DAC SUBSYSTEM (10x AD5543) (Device ID = 3)
    // =========================================================================
    dac_ad5543_block #(
        .ADR_WIDTH    (`_D_S_CHIP_ADDR_WIDTH_)
    ) u_dac_block (
        .clk          (clk),
        .rst          (rst),
        
        .cpu_addr     (addr_chip_s),
        .cpu_di       (cfg_data_to_fpga),
        .cpu_wr       (wr_dev_s[`_D_S_DAC_ID_]),
        .cpu_rd       (rd_dev_s[`_D_S_DAC_ID_]),
        .cpu_do       (data_rd_dev_s[`_D_S_DAC_ID_]),
        
        .hard_data_in (dma_data_from_stm32[159:0]), 
        .hard_trigger (dma_wr_strobe), 
        
        .dac_cs_n     (dac_cs_n),
        .dac_clk      (dac_clk),
        .dac_sdi      (dac_sdi)
    );

    // =========================================================================
    // DMA READ BUS PACKING (544 bits = 34 words)
    // Word [33] STATUS: {11'b0, err_23, err_12, res_ovr, res_err, adc_err}
    // Word [32:31] Comp Payload (2 words)
    // Word [30: 9] ADC Payload  (22 words)
    // Word [ 8: 0] Res Payload  (9 words)
    // (word [0] is transmitted first by the bridge)
    // =========================================================================
    // In Resolver BIST mode the synthetic source owns the resolver status
    // fields: real detector flags are masked (detector is stopped anyway) and
    // bit[5] permanently marks the substitution so nobody mistakes synthetic
    // telemetry for real shaft data.
    wire st_res_err_act = res_bist_en ? 1'b0 : st_res_err;
    wire st_res_ovr_act = res_bist_en ? 1'b0 : st_res_ovr;
    wire [15:0] dma_status_word = {10'd0, res_bist_en, st_err_23, st_err_12, st_res_ovr_act, st_res_err_act, st_adc_err};

    assign dma_data_to_stm32 = {dma_status_word, comp_dma_payload, adc_dma_payload, res_payload_active};

    // =========================================================================
    // TEST POINTS MULTIPLEXER (Controlled by Debug Module)
    // =========================================================================
    // Three dedicated 32-slot tables, one per programmable testpoint, grouped
    // by subject so each TP is a self-contained analyzer:
    //   TP5 = ADC subsystem (4 chips + events) and phase inputs
    //   TP6 = DAC (10 chips) + SPI/DMA bus + ALL device wr/rd strobes
    //   TP7 = interrupt controller, watchdogs, UART/RS-485, system flags
    // TP8 is muxed via REG_TP_MUX2 (DEBUG 0x08) bits[4:0]; slot 0 falls back
    // to the 1 kHz reference, so the scope default survives power-on.
    wire [31:0] tp5_signals;
    wire [31:0] tp6_signals;
    wire [31:0] tp7_signals;

    // Free-running square wave (~50 MHz / 2^1) proving the core clock lives;
    // observable on any TP regardless of the mux settings.
    reg clk_monitor_div2;
    always @(posedge clk or posedge rst) begin
        if (rst)
            clk_monitor_div2 <= 1'b0;
        else
            clk_monitor_div2 <= ~clk_monitor_div2;
    end

    // --- TP5: ADC subsystem + phase inputs ---
    assign tp5_signals[0]  = 1'b0;
    assign tp5_signals[1]  = da21_cnvst_n;
    assign tp5_signals[2]  = da21_cs_n;
    assign tp5_signals[3]  = da21_sclk;
    assign tp5_signals[4]  = da21_busy;
    assign tp5_signals[5]  = da21_dout_a;
    assign tp5_signals[6]  = da22_cnvst_n;
    assign tp5_signals[7]  = da22_cs_n;
    assign tp5_signals[8]  = da22_sclk;
    assign tp5_signals[9]  = da22_busy;
    assign tp5_signals[10] = da22_dout_a;
    assign tp5_signals[11] = da45_cnvst_n;
    assign tp5_signals[12] = da45_cs_n;
    assign tp5_signals[13] = da45_sclk;
    assign tp5_signals[14] = da45_busy;
    assign tp5_signals[15] = da45_dout_a;
    assign tp5_signals[16] = res_cnvst_n;
    assign tp5_signals[17] = res_cs_n;
    assign tp5_signals[18] = res_sclk;
    assign tp5_signals[19] = res_dout_a;
    assign tp5_signals[20] = res_dout_b;
    assign tp5_signals[21] = da21_addr;
    assign tp5_signals[22] = da22_addr;
    assign tp5_signals[23] = da45_addr;
    assign tp5_signals[24] = res_addr;
    assign tp5_signals[25] = irq_adc_data_ready_uon23;
    assign tp5_signals[26] = st_adc_err;
    assign tp5_signals[27] = dma_rd_strobe;
    assign tp5_signals[28] = UON12;
    assign tp5_signals[29] = comp_uon12_clean;
    assign tp5_signals[30] = UON23;
    assign tp5_signals[31] = comp_uon23_clean;

    // --- TP6: DAC + SPI/DMA bus + all device strobes ---
    assign tp6_signals[0]  = 1'b0;
    assign tp6_signals[1]  = dac_clk;
    assign tp6_signals[2]  = dac_sdi;
    assign tp6_signals[3]  = dac_cs_n[1];
    assign tp6_signals[4]  = dac_cs_n[2];
    assign tp6_signals[5]  = dac_cs_n[3];
    assign tp6_signals[6]  = dac_cs_n[4];
    assign tp6_signals[7]  = dac_cs_n[5];
    assign tp6_signals[8]  = dac_cs_n[6];
    assign tp6_signals[9]  = dac_cs_n[7];
    assign tp6_signals[10] = dac_cs_n[8];
    assign tp6_signals[11] = dac_cs_n[9];
    assign tp6_signals[12] = dac_cs_n[10];
    assign tp6_signals[13] = spi_stm32_sck;
    assign tp6_signals[14] = spi_stm32_mosi;
    assign tp6_signals[15] = spi_stm32_miso;
    assign tp6_signals[16] = spi_stm32_nss_p;
    assign tp6_signals[17] = spi_stm32_nss_d;
    assign tp6_signals[18] = wr_dev_s[`_D_S_DEBUG_ID_];
    assign tp6_signals[19] = rd_dev_s[`_D_S_DEBUG_ID_];
    assign tp6_signals[20] = wr_dev_s[`_D_S_INT_CTRL_ID_];
    assign tp6_signals[21] = rd_dev_s[`_D_S_INT_CTRL_ID_];
    assign tp6_signals[22] = wr_dev_s[`_D_S_DAC_ID_];
    assign tp6_signals[23] = rd_dev_s[`_D_S_DAC_ID_];
    assign tp6_signals[24] = wr_dev_s[`_D_S_RESOLVER_ID_];
    assign tp6_signals[25] = rd_dev_s[`_D_S_RESOLVER_ID_];
    assign tp6_signals[26] = wr_dev_s[`_D_S_ADC_BLOCK_ID_];
    assign tp6_signals[27] = rd_dev_s[`_D_S_ADC_BLOCK_ID_];
    assign tp6_signals[28] = wr_dev_s[`_D_S_COMP_ID_];
    assign tp6_signals[29] = rd_dev_s[`_D_S_COMP_ID_];
    assign tp6_signals[30] = dma_wr_strobe;
    assign tp6_signals[31] = dma_rd_strobe;

    // --- TP7: interrupts, watchdogs, UART/RS-485, system flags ---
    assign tp7_signals[0]  = 1'b0;
    assign tp7_signals[1]  = !fpga_2_stm32_interrupt_N; // IRQ line, active-high view
    assign tp7_signals[2]  = hardware_irq_bus[0];  // IC line 0 source: ADC data ready
    assign tp7_signals[3]  = hardware_irq_bus[1];  // IC line 1 source: freq watchdog
    assign tp7_signals[4]  = hardware_irq_bus[2];  // IC line 2 source: 100 Hz tick
    assign tp7_signals[5]  = st_err_12;
    assign tp7_signals[6]  = st_err_23;
    assign tp7_signals[7]  = st_adc_err;
    assign tp7_signals[8]  = uart_mux_sel;         // 0 = DD4, 1 = DD5
    assign tp7_signals[9]  = usart2_fpga_tx;
    assign tp7_signals[10] = usart2_fpga_rx;
    assign tp7_signals[11] = de2;
    assign tp7_signals[12] = de3;
    assign tp7_signals[13] = debug_misc_out[5];    // internal 400 Hz gen owns UON inputs
    assign tp7_signals[14] = res_bist_en;          // resolver BIST substitution active
    assign tp7_signals[15] = res_payload_active[143]; // MSB of sin_roll int. in active payload
    assign tp7_signals[16] = gen_uon12;
    assign tp7_signals[17] = gen_uon23;
    assign tp7_signals[18] = clk_monitor_div2;     // ~25 MHz square: core clock alive
    assign tp7_signals[19] = tx2;                  // RS-485 TX to DD4
    assign tp7_signals[20] = tx3;                  // RS-485 TX to DD5
    assign tp7_signals[21] = w25q128_nss;          // flash CS (must stay high)
    assign tp7_signals[22] = led[0];               // VD35 green  (MISC bit 0)
    assign tp7_signals[23] = led[1];               // VD36 yellow (MISC bit 1)
    assign tp7_signals[24] = led[2];               // VD37 red    (MISC bit 2)
    assign tp7_signals[31:25] = 7'd0;              // spare: future IC pending strobes

    // TP8 table: second scope channel companion. Slot 0 is not a signal:
    // it selects the 1 kHz reference (default after power-on, "mux disabled").
    // Contents: signals unavailable on other TPs (SDOTB, busy mirrors,
    // res_busy) plus DAC mirrors for ADC+DAC / DAC+DAC pairs.
    wire [31:0] tp8_signals;
    assign tp8_signals[0]  = 1'b0;                 // unused: slot 0 handled by default mux
    assign tp8_signals[1]  = da21_dout_b;          // SDOTB1 (chip DA21, channel B)
    assign tp8_signals[2]  = da22_dout_b;          // SDOTB2 (chip DA22, channel B)
    assign tp8_signals[3]  = da45_dout_b;          // SDOTB4 (chip DA45, channel B)
    assign tp8_signals[4]  = res_dout_b;           // SDOTB3 (resolver, channel B)
    assign tp8_signals[5]  = da21_busy;            // busy mirrors for convst+busy pairs
    assign tp8_signals[6]  = da22_busy;
    assign tp8_signals[7]  = da45_busy;
    assign tp8_signals[8]  = res_busy;             // resolver BUSY (not on TP5..TP7)
    assign tp8_signals[9]  = dac_cs_n[1];          // DAC pair companion (TP6 = clk/sdi)
    assign tp8_signals[10] = dac_cs_n[2];
    assign tp8_signals[11] = dac_clk;              // DAC mirrors
    assign tp8_signals[12] = dac_sdi;
    assign tp8_signals[31:13] = 19'd0;             // spare

    // Dynamic Routing to Physical Pins: each scope pin selects one slot of
    // its own table via a 5-bit field of debug_tp_mux_out (DEBUG module).
    assign tp[5] = tp5_signals[ debug_tp_mux_out[4:0]   ];
    assign tp[6] = tp6_signals[ debug_tp_mux_out[9:5]   ];
    assign tp[7] = tp7_signals[ debug_tp_mux_out[14:10] ];
    assign tp[8] = (debug_tp8_mux_out == 5'd0) ? tick_1khz
                                               : tp8_signals[debug_tp8_mux_out];
	
endmodule