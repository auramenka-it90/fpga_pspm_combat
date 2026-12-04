`include "define.v"
`timescale 1ns / 1ps

// =============================================================================
// MODULE: debug_module (Device ID = 1)
// DESCRIPTION: System Debug, Configuration & Testpoint Routing Module
// =============================================================================
//                          SPI CPU REGISTER ADDRESS MAP
// =============================================================================
// 0x00 | REG_FEED_BACK | [RW] Scratchpad register for SPI link testing
// 0x01 | REG_CONST     | [RO] Always reads 0xDEAD (Alive check)
// 0x02 | REG_MISC      | [RW] Misc Control (LEDs, UART MUX, Resolver Mux, BIST)
//                      |      Bits [2:0] : Status LEDs
//                      |      Bit  [3]   : RS-485 MUX (0=DD4, 1=DD5)
//                      |      Bit  [4]   : Resolver Phase MUX (0=UON12, 1=UON23)	
//                      |      Bit  [5]   : BIST 400Hz Gen Enable (0=Ext, 1=BIST)
//                      |      Bit  [6]   : Resolver BIST Enable (1=synthetic DMA frames)
// 0x03 | REG_TP_MUX    | [RW] Test Point Multiplexer Control (TP5, TP6, TP7)
//                      |      Bits [4:0]   : TP5 slot, Bits [9:5] : TP6 slot,
//                      |      Bits [14:10] : TP7 slot
// 0x04 | REG_RBIAS_CTRL | [RW] Resolver BIST Angle Model
//                      |      Bits [2:0] : Mode (0 HOLD, 1 CONST, 2 TRIANGLE, 3 STEP-SLIP)
// 0x05 | REG_RBIAS_SPEED | [RW] Sweep Speed, 0.1 deg/s, signed
// 0x06 | REG_RBIAS_AMP   | [RW] BAM16 Angle Setpoint (mode 0) / Triangle Amplitude (mode 2)
// 0x07 | REG_RBIAS_READ  | [RO] Current Synthetic Angle (BAM16)
// 0x08 | REG_TP_MUX2   | [RW] Test Point 8 Multiplexer Control
//                      |      Bits [4:0]   : TP8 slot (0 = default 1 kHz ref)
// =============================================================================

module debug_module #(
    parameter ADR_WIDTH  = `_D_S_CHIP_ADDR_WIDTH_, 
    parameter DATA_WIDTH = `_D_DATA_WIDTH_        
)(
    input  wire                  clk,
    input  wire                  rst,
    
    // --- Polling Interface ---
    input  wire [ADR_WIDTH-1:0]  cpu_addr,
    input  wire [DATA_WIDTH-1:0] cpu_di,
    input  wire                  cpu_wr, 
    input  wire                  cpu_rd, 
    output wire [DATA_WIDTH-1:0] cpu_do,
    
    // --- Internal Control Outputs ---
    output wire [DATA_WIDTH-1:0] misc_out,
    output wire [14:0]           tp_mux_out,
    output wire [4:0]            tp8_mux_out,

    // --- Resolver BIST Configuration (see REG_RBIAS_* above) ---
    output reg  [2:0]            rbi_mode,
    output reg  [15:0]           rbi_speed,
    output reg  [15:0]           rbi_amp,
    input  wire [15:0]           rbi_angle      // Synthetic angle readback (RO)
);

    // =========================================================================
    // 1. REGISTER MAP OFFSETS
    // =========================================================================
    localparam P_OFF_FEED_BACK  = 0; 
    localparam P_OFF_CONST      = 1;
    localparam P_OFF_MISC       = 2;
    localparam P_OFF_TP_MUX     = 3;
    localparam P_OFF_RBIAS_CTRL  = 4;
    localparam P_OFF_RBIAS_SPEED = 5;
    localparam P_OFF_RBIAS_AMP   = 6;
    localparam P_OFF_RBIAS_READ  = 7;
    localparam P_OFF_TP_MUX2    = 8;

    localparam [DATA_WIDTH-1:0] P_CONST_VAL   = 16'hDEAD;

    reg [DATA_WIDTH-1:0] fb_reg;
    reg [DATA_WIDTH-1:0] misc_reg;
    reg [14:0]           tp_mux_reg;
    reg [4:0]            tp_mux2_reg;

    // =========================================================================
    // 2. REGISTER WRITE LOGIC
    // =========================================================================
    wire wr_fb       = (cpu_addr == P_OFF_FEED_BACK)  && cpu_wr;
    wire wr_misc     = (cpu_addr == P_OFF_MISC)       && cpu_wr;
    wire wr_tp_mux   = (cpu_addr == P_OFF_TP_MUX)     && cpu_wr;
    wire wr_rbi_ctrl  = (cpu_addr == P_OFF_RBIAS_CTRL)  && cpu_wr;
    wire wr_rbi_speed = (cpu_addr == P_OFF_RBIAS_SPEED) && cpu_wr;
    wire wr_rbi_amp   = (cpu_addr == P_OFF_RBIAS_AMP)   && cpu_wr;
    wire wr_tp_mux2   = (cpu_addr == P_OFF_TP_MUX2)    && cpu_wr;

    always @(posedge clk) begin
        if (rst) begin
            fb_reg           <= {DATA_WIDTH{1'b0}};
            misc_reg         <= {DATA_WIDTH{1'b0}};
            tp_mux_reg       <= 15'd0; // Default: All TPs output signal 0
            tp_mux2_reg      <= 5'd0;  // Default: TP8 outputs 1 kHz reference
            rbi_mode         <= 3'd0;  // Resolver BIST: HOLD, disabled by MISC bit[6]
            rbi_speed        <= 16'd0;
            rbi_amp          <= 16'd0;
        end else begin
            if (wr_fb)       fb_reg           <= cpu_di;
            if (wr_misc)     misc_reg         <= cpu_di;
            if (wr_tp_mux)   tp_mux_reg       <= cpu_di[14:0];
            if (wr_rbi_ctrl)  rbi_mode        <= cpu_di[2:0];
            if (wr_rbi_speed) rbi_speed       <= cpu_di;
            if (wr_rbi_amp)   rbi_amp         <= cpu_di;
            if (wr_tp_mux2)  tp_mux2_reg     <= cpu_di[4:0];
        end
    end

    assign misc_out   = misc_reg; 
    assign tp_mux_out = tp_mux_reg;
    assign tp8_mux_out = tp_mux2_reg;

    // =========================================================================
    // 3. BUS INTERFACE READ DECODING
    // =========================================================================
    wire rd_fb     = (cpu_addr == P_OFF_FEED_BACK)  && cpu_rd;
    wire rd_const  = (cpu_addr == P_OFF_CONST)      && cpu_rd;
    wire rd_misc   = (cpu_addr == P_OFF_MISC)       && cpu_rd;
    wire rd_tp_mux = (cpu_addr == P_OFF_TP_MUX)     && cpu_rd;
    wire rd_rbi_ctrl  = (cpu_addr == P_OFF_RBIAS_CTRL)  && cpu_rd;
    wire rd_rbi_speed = (cpu_addr == P_OFF_RBIAS_SPEED) && cpu_rd;
    wire rd_rbi_amp   = (cpu_addr == P_OFF_RBIAS_AMP)   && cpu_rd;
    wire rd_rbi_read  = (cpu_addr == P_OFF_RBIAS_READ)  && cpu_rd;
    wire rd_tp_mux2   = (cpu_addr == P_OFF_TP_MUX2)    && cpu_rd;

    assign cpu_do = 
        rd_fb       ? fb_reg                    :
        rd_const    ? P_CONST_VAL               :
        rd_misc     ? misc_reg                  :
        rd_tp_mux   ? {1'b0, tp_mux_reg}        :
        rd_rbi_ctrl  ? {13'd0, rbi_mode}        :
        rd_rbi_speed ? rbi_speed                :
        rd_rbi_amp   ? rbi_amp                  :
        rd_rbi_read  ? rbi_angle                :
        rd_tp_mux2   ? {11'd0, tp_mux2_reg}     :
        {DATA_WIDTH{1'b0}};

endmodule