`timescale 1ns / 1ps

////////////////////////////////////////////////////////////////////////////////
//
// Module: i2c_bridge
// Function: 
// 1. Acts as an I2C Slave, responding to the RK3568 host.
// 2. Acts as a controller, driving the i2c_master.v module to configure
//    the camera (OV5640).
//
// I2C Slave Address (for RK3568 access): 7'h50
//
// Register Map (RK3568 perspective):
// --------------------------------------------------------------------------
// Addr | Name          | R/W | Description
// --------------------------------------------------------------------------
// 0x00 | CONTROL_REG   | W   | Trigger i2c_master operations (write 1 to trigger)
//      |               |     | [0] = cam_send_start
//      |               |     | [1] = cam_send_stop
//      |               |     | [2] = cam_write_enable
//      |               |     | [3] = cam_read_enable
//      |               |     | [4] = cam_send_ack
//      |               |     | [5] = cam_send_nack
// 0x01 | STATUS_REG    | R   | Read i2c_master status
//      |               |     | [0] = cam_controller_idle
//      |               |     | [1] = cam_slave_ack_received
//      |               |     | [2] = cam_slave_nack_received (derived)
// 0x02 | ADDR_RW_REG   | W   | Set target camera (OV5640) address and R/W bit
//      |               |     | [7] = cam_R_Wbar (1=Read, 0=Write)
//      |               |     | [6:0] = cam_addr_in (7-bit I2C Addr)
// 0x03 | TX_DATA_REG   | W   | Set data to be sent to the camera
//      |               |     | [7:0] = cam_data_in
// 0x04 | RX_DATA_REG   | R   | Read data received from the camera
//      |               |     | [7:0] = cam_data_out
// --------------------------------------------------------------------------
//
////////////////////////////////////////////////////////////////////////////////

module i2c_bridge (
    input wire clk,             // FPGA main clock (e.g., 50MHz or 100MHz)
    input wire reset,           // FPGA reset (active high)

    // --- 1. I2C Slave Interface (to RK3568) ---
    inout wire rk_i2c_scl,       
    inout wire rk_i2c_sda,       

    // --- 2. i2c_master.v Control Interface (to i2c_master.v) ---
    output reg        cam_send_start,
    output reg [6:0]  cam_addr_in,
    output reg        cam_R_Wbar,
    output reg [7:0]  cam_data_in,
    output reg        cam_write_enable,
    output reg        cam_read_enable,
    output reg        cam_send_ack,
    output reg        cam_send_nack,
    output reg        cam_send_stop,
    
    input wire  [7:0] cam_data_out,
    input wire        cam_slave_ack_received,
    input wire        cam_controller_idle
);

    // --- Internal Parameters ---
    parameter SLAVE_ADDR = 7'h50; 

    // --- Register Map ---
    parameter REG_CONTROL   = 8'h00;
    parameter REG_STATUS    = 8'h01;
    parameter REG_ADDR_RW   = 8'h02;
    parameter REG_TX_DATA   = 8'h03;
    parameter REG_RX_DATA   = 8'h04;

    // --- I2C Slave State Machine ---
    parameter S_IDLE        = 4'h0;
    parameter S_START       = 4'h1;
    parameter S_ADDR        = 4'h2;
    parameter S_ADDR_ACK    = 4'h3;
    parameter S_REG_ADDR    = 4'h4;
    parameter S_REG_ADDR_ACK= 4'h5;
    parameter S_DATA_WRITE  = 4'h6;
    parameter S_DATA_WRITE_ACK = 4'h7;
    parameter S_DATA_READ   = 4'h8;
    parameter S_DATA_READ_ACK = 4'h9;
    parameter S_STOP        = 4'hA;

    reg [3:0]  slave_state = S_IDLE;
    
    // --- Signal Synchronizers (Async I2C signals) ---
    reg rk_scl_r1, rk_scl_r2;
    reg rk_sda_r1, rk_sda_r2;
    wire scl_sync, sda_sync;
    wire scl_rising, scl_falling;
    wire sda_rising, sda_falling;

    assign scl_sync = rk_scl_r2;
    assign sda_sync = rk_sda_r2;

    always @(posedge clk) begin
        rk_scl_r1 <= rk_i2c_scl;
        rk_scl_r2 <= rk_scl_r1;
        rk_sda_r1 <= rk_i2c_sda;
        rk_sda_r2 <= rk_sda_r1;
    end

    assign scl_rising  = (~rk_scl_r1) & rk_scl_r2;
    assign scl_falling = rk_scl_r1 & (~rk_scl_r2);
    assign sda_rising  = (~rk_sda_r1) & rk_sda_r2;
    assign sda_falling = rk_sda_r1 & (~rk_sda_r2);

    // --- I2C SDA Output Control ---
    reg sda_enable_n; // 0 = Enable SDA output (pull low)
    reg sda_out;
    assign rk_i2c_sda = (sda_enable_n == 0) ? sda_out : 1'bz;

    // --- Internal Data & State ---
    reg [2:0]  bit_count;
    reg [7:0]  data_shift_reg;
    reg        slave_rw_bit;     // 0 = Master Write, 1 = Master Read
    reg [7:0]  reg_addr_ptr;     // Points to internal registers
    
    // --- Internal Registers (The core of the bridge) ---
    reg [7:0]  reg_status;       // (Read-Only) Status [2:NACK, 1:ACK, 0:Idle]
    reg [7:0]  reg_rx_data;      // (Read-Only) Data read from camera
    reg [7:0]  reg_addr_rw;      // (Writeable) Camera Addr + R/W [7:R/W, 6:0:Addr]
    reg [7:0]  reg_tx_data;      // (Writeable) Data to send to camera

    // --- Pulse Generation ---
    reg control_reg_written_pulse;

    // --- Logic Implementation ---

    // 1. Combinational: Update status register
    always @(*) begin
        reg_status[0] = cam_controller_idle;
        reg_status[1] = cam_slave_ack_received;
        reg_status[2] = ~cam_slave_ack_received; 
    end
    
    // 2. Latch data read back from camera
    always @(posedge clk) begin
        if (reset) begin
            reg_rx_data <= 8'h00;
        end else begin
            if (!cam_controller_idle) begin
                reg_rx_data <= cam_data_out;
            end
        end
    end

    // 3. Generate single-cycle pulses to trigger i2c_master.v
    always @(posedge clk) begin
        if (reset) begin
            cam_send_start   <= 1'b0;
            cam_send_stop    <= 1'b0;
            cam_write_enable <= 1'b0;
            cam_read_enable  <= 1'b0;
            cam_send_ack     <= 1'b0;
            cam_send_nack    <= 1'b0;
        end else begin
            // Default all triggers low
            cam_send_start   <= 1'b0;
            cam_send_stop    <= 1'b0;
            cam_write_enable <= 1'b0;
            cam_read_enable  <= 1'b0;
            cam_send_ack     <= 1'b0;
            cam_send_nack    <= 1'b0;

            if (control_reg_written_pulse) begin
                if (data_shift_reg[0]) cam_send_start   <= 1'b1;
                if (data_shift_reg[1]) cam_send_stop    <= 1'b1;
                if (data_shift_reg[2]) cam_write_enable <= 1'b1;
                if (data_shift_reg[3]) cam_read_enable  <= 1'b1;
                if (data_shift_reg[4]) cam_send_ack     <= 1'b1;
                if (data_shift_reg[5]) cam_send_nack    <= 1'b1;
            end
        end
    end

    // 4. I2C Slave Core State Machine
    always @(posedge clk) begin
        if (reset) begin
            slave_state      <= S_IDLE;
            sda_enable_n     <= 1'b1; // Release SDA
            sda_out          <= 1'b1;
            bit_count        <= 3'd0;
            data_shift_reg   <= 8'h00;
            slave_rw_bit     <= 1'b0;
            reg_addr_ptr     <= 8'h00;
            control_reg_written_pulse <= 1'b0;
            cam_addr_in      <= 7'h00;
            cam_R_Wbar       <= 1'b0;
            cam_data_in      <= 8'h00;
        end else begin
            
            control_reg_written_pulse <= 1'b0;

            // --- START/STOP Condition Detect (Async to SCL) ---
            if (scl_sync && sda_falling) begin // START Condition
                slave_state    <= S_START;
                bit_count      <= 3'd0;
                data_shift_reg <= 8'h00;
            end else if (scl_sync && sda_rising) begin // STOP Condition
                slave_state    <= S_STOP;
            end

            // --- State Machine Logic ---
            case (slave_state)
                
                S_IDLE: begin
                    sda_enable_n <= 1'b1; // Release SDA
                end

                S_START: begin // Received START, prepare to receive address
                    if (scl_falling) begin
                        slave_state <= S_ADDR;
                        bit_count   <= 3'd7; 
                    end
                end

                S_ADDR: begin // Receiving 7-bit address + 1 R/W bit
                    if (scl_rising) begin
                        data_shift_reg[bit_count] <= sda_sync;
                        if (bit_count == 0) begin
                            slave_state <= S_ADDR_ACK;
                        end else begin
                            bit_count <= bit_count - 1;
                        end
                    end
                end
                
                S_ADDR_ACK: begin // Check address and send ACK
                    if (scl_falling) begin
                        if (data_shift_reg[7:1] == SLAVE_ADDR) begin
                            sda_enable_n <= 1'b0; // Pull SDA low for ACK
                            sda_out      <= 1'b0;
                            slave_rw_bit <= data_shift_reg[0]; // Latch R/W bit
                            if (data_shift_reg[0] == 1'b1) begin // Master Read
                                slave_state <= S_DATA_READ;
                                bit_count   <= 3'd7;
                                // Prepare data to send back based on reg_addr_ptr
                                case (reg_addr_ptr)
                                    REG_STATUS:  data_shift_reg <= reg_status;
                                    REG_RX_DATA: data_shift_reg <= reg_rx_data;
                                    default:     data_shift_reg <= 8'hFF; // Invalid address
                                endcase
                            end else begin // Master Write
                                slave_state <= S_REG_ADDR;
                                bit_count   <= 3'd7;
                            end
                        end else begin
                            sda_enable_n <= 1'b1; // Address mismatch, NACK
                            slave_state  <= S_IDLE;
                        end
                    end
                end

                S_REG_ADDR: begin // (Master Write) Receiving internal register address
                    if (scl_rising) begin
                        data_shift_reg[bit_count] <= sda_sync;
                        if (bit_count == 0) begin
                            slave_state <= S_REG_ADDR_ACK;
                        end else begin
                            bit_count <= bit_count - 1;
                        end
                    end
                end

                S_REG_ADDR_ACK: begin
                    if (scl_falling) begin
                        reg_addr_ptr <= data_shift_reg; // Latch internal register address
                        sda_enable_n <= 1'b0; // Send ACK
                        sda_out      <= 1'b0;
                        slave_state  <= S_DATA_WRITE;
                        bit_count    <= 3'd7;
                    end
                end

                S_DATA_WRITE: begin // (Master Write) Receiving data
                    if (scl_rising) begin
                        if (bit_count == 7) begin // Release ACK
                            sda_enable_n <= 1'b1;
                        end
                        data_shift_reg[bit_count] <= sda_sync;
                        if (bit_count == 0) begin
                            slave_state <= S_DATA_WRITE_ACK;
                        end else begin
                            bit_count <= bit_count - 1;
                        end
                    end
                end

                S_DATA_WRITE_ACK: begin
                    if (scl_falling) begin
                        // Latch data based on internal register address
                        case (reg_addr_ptr)
                            REG_CONTROL: begin
                                control_reg_written_pulse <= 1'b1;
                            end
                            REG_ADDR_RW: begin
                                reg_addr_rw <= data_shift_reg;
                                cam_addr_in <= data_shift_reg[6:0];
                                cam_R_Wbar  <= data_shift_reg[7];
                            end
                            REG_TX_DATA: begin
                                reg_tx_data <= data_shift_reg;
                                cam_data_in <= data_shift_reg;
                            end
                            default: begin
                                // Wrote to a Read-Only address, ignore
                            end
                        endcase
                        
                        sda_enable_n <= 1'b0; // Send ACK
                        sda_out      <= 1'b0;
                        slave_state  <= S_DATA_WRITE; // Prepare for next data byte
                        bit_count    <= 3'd7;
                    end
                end
                
                S_DATA_READ: begin // (Master Read) Sending data
                    if (scl_falling) begin
                        // Prepare data on SCL falling edge
                        sda_out      <= data_shift_reg[bit_count];
                        sda_enable_n <= 1'b0; // Drive SDA
                    end
                    if (scl_rising) begin
                        if (bit_count == 0) begin
                            slave_state <= S_DATA_READ_ACK;
                        end else begin
                            bit_count <= bit_count - 1;
                        end
                    end
                end

                S_DATA_READ_ACK: begin // (Master Read) Waiting for Master's ACK
                    if (scl_falling) begin
                        sda_enable_n <= 1'b1; // Release SDA for Master
                    end
                    if (scl_rising) begin
                        if (sda_sync == 1'b0) begin // Master sent ACK
                            slave_state <= S_DATA_READ; 
                            bit_count   <= 3'd7;
                            // Reload data for next byte
                            case (reg_addr_ptr)
                                REG_STATUS:  data_shift_reg <= reg_status;
                                REG_RX_DATA: data_shift_reg <= reg_rx_data;
                                default:     data_shift_reg <= 8'hFF;
                            endcase
                        end else begin // Master sent NACK
                            slave_state <= S_IDLE; // End of read
                        end
                    end
                end

                S_STOP: begin
                    // STOP condition, reset state machine
                    slave_state <= S_IDLE;
                end

                default: begin
                    slave_state <= S_IDLE;
                end
                
            endcase
        end
    end

endmodule