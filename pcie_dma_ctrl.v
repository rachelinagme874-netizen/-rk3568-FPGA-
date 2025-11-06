`timescale 1ns / 1ps

////////////////////////////////////////////////////////////////////////////////
//
// Module: pcie_dma_ctrl
// Function: 
// 1. Reads 128-bit image data from an Async FIFO.
// 2. Converts the data stream into AXI-Stream format.
// 3. Generates TLAST signal at the end of each image frame (640*640 bytes).
//
// Assumptions:
// - Image data is 8-bit (1 Byte/Pixel).
// - Target image frame size is 640 x 640 = 409,600 Bytes.
// - FIFO read width is 128 bits (16 Bytes).
// - Total 128-bit words per frame = 409,600 / 16 = 25,600.
//
////////////////////////////////////////////////////////////////////////////////

module pcie_dma_ctrl (
    // --- Clock & Reset ---
    // (Connect to pcie_inst pclk and core_rst_n)
    input wire clk,
    input wire rst_n, // Active-low reset

    // --- FIFO Read Interface ---
    input wire [127:0] i_fifo_data,  
    input wire         i_fifo_empty, 
    output reg         o_fifo_read_enable, 

    // --- AXI-Stream Output Interface ---
    // (Connect to pcie_inst axis_slave0 ports)
    output reg [127:0] o_axis_tdata,   
    output reg         o_axis_tvalid,  
    output reg         o_axis_tlast,   
    input wire         i_axis_tready   
);

    // --- Parameters ---
    localparam FRAME_WIDTH      = 640;
    localparam FRAME_HEIGHT     = 640;
    localparam BYTES_PER_PIXEL  = 1; 
    localparam FIFO_READ_WIDTH_BYTES = 128 / 8; // 16 bytes
    
    localparam TOTAL_WORDS_PER_FRAME = (FRAME_WIDTH * FRAME_HEIGHT * BYTES_PER_PIXEL) / FIFO_READ_WIDTH_BYTES;
    
    localparam CNT_WIDTH = $clog2(TOTAL_WORDS_PER_FRAME); // $clog2(25600) = 15

    // --- Internal Registers ---
    reg [CNT_WIDTH-1:0] word_counter; 
    reg rst_n_sync;                   

    // --- State Machine ---
    localparam S_IDLE      = 2'b01;
    localparam S_STREAMING = 2'b10;
    
    reg [1:0] state;
    reg [1:0] next_state;

    // --- Logic ---

    // 1. Synchronize Reset
    always @(posedge clk) begin
        rst_n_sync <= rst_n;
    end

    // 2. State Machine - Sequential
    always @(posedge clk) begin
        if (~rst_n_sync) begin
            state <= S_IDLE;
        end else begin
            state <= next_state;
        end
    end

    // 3. State Machine - Combinational
    always @(*) begin
        // Default outputs
        next_state           = state;
        o_fifo_read_enable   = 1'b0;
        o_axis_tvalid        = 1'b0;
        o_axis_tlast         = 1'b0;
        o_axis_tdata         = 128'h0;

        case (state)
            
            S_IDLE: begin
                if (~i_fifo_empty) begin
                    next_state = S_STREAMING;
                end
            end
            
            S_STREAMING: begin
                o_axis_tdata = i_fifo_data;
                o_axis_tvalid = ~i_fifo_empty;
                
                // Read from FIFO only when AXI handshake happens (valid and ready)
                o_fifo_read_enable = o_axis_tvalid & i_axis_tready;
                
                if (word_counter == (TOTAL_WORDS_PER_FRAME - 1)) begin
                    o_axis_tlast = 1'b1;
                    
                    if (o_fifo_read_enable) begin
                        next_state = S_IDLE; // Frame done, return to IDLE
                    end
                    
                end else if (o_fifo_read_enable) begin
                    next_state = S_STREAMING;
                end
            end
            
            default: begin
                next_state = S_IDLE;
            end
            
        endcase
    end

    // 4. Frame Word Counter
    always @(posedge clk) begin
        if (~rst_n_sync) begin
            word_counter <= 0;
        end else if (state == S_IDLE) begin
            word_counter <= 0; // Reset counter in IDLE
        end else if (o_fifo_read_enable) begin // Increment only on successful transfer
            if (o_axis_tlast) begin
                word_counter <= 0; // Reset at end of frame
            end else begin
                word_counter <= word_counter + 1;
            end
        end
    end

endmodule