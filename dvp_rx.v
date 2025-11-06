`timescale 1ns / 1ps

////////////////////////////////////////////////////////////////////////////////
//
// Module: dvp_rx
// Function: 
// Captures DVP (Digital Video Port) parallel data from a camera sensor.
// It latches data on the falling edge of the pixel clock (clk_pixel) 
// and outputs it on the rising edge, which is a standard practice 
// for DVP interfaces to ensure setup/hold time.
//
////////////////////////////////////////////////////////////////////////////////

module dvp_rx (
    // --- Inputs ---
    input wire clk_pixel,       // Pixel clock from sensor (e.g., cam_dvp_pclk)
    input wire rst_n,           // Active-low reset
    
    input wire [7:0] dvp_data_in, // 8-bit parallel data from sensor
    input wire       dvp_href_in,   // HREF (Horizontal reference / Line Valid)
    input wire       dvp_vsync_in,  // VSYNC (Vertical Sync / Frame Valid)

    // --- Outputs ---
    output wire [7:0] pixel_data_out, // Latched pixel data
    output wire       href_out,         // Latched HREF
    output wire       vsync_out        // Latched VSYNC
);

    // Internal registers to latch data on the falling edge
    reg [7:0] data_reg;
    reg       href_reg;
    reg       vsync_reg;

    // Latch data on the PCLK falling edge
    always @(negedge clk_pixel or negedge rst_n) begin
        if (!rst_n) begin
            data_reg  <= 8'h00;
            href_reg  <= 1'b0;
            vsync_reg <= 1'b0;
        end else begin
            data_reg  <= dvp_data_in;
            href_reg  <= dvp_href_in;
            vsync_reg <= dvp_vsync_in;
        end
    end

    // Output data on the PCLK rising edge (or from registers)
    // This simple passthrough is also fine if the registers are assigned on negedge.
    // For clarity, we use separate output registers assigned on posedge.

    reg [7:0] data_out_reg;
    reg       href_out_reg;
    reg       vsync_out_reg;

    always @(posedge clk_pixel or negedge rst_n) begin
        if (!rst_n) begin
            data_out_reg  <= 8'h00;
            href_out_reg  <= 1'b0;
            vsync_out_reg <= 1'b0;
        end else begin
            data_out_reg  <= data_reg;
            href_out_reg  <= href_reg;
            vsync_out_reg <= vsync_reg;
        end
    end

    assign pixel_data_out = data_out_reg;
    assign href_out       = href_out_reg;
    assign vsync_out      = vsync_out_reg;

endmodule