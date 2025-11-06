`timescale 1ns / 1ps

////////////////////////////////////////////////////////////////////////////////
//
// Module: top_level.v
// Function: RK3568 + PG2L50H Project Top Level (Final Corrected Version)
//
// Dependencies (Add all to PDS Project):
// 1. top_level.v (This file)
// 2. i2c_bridge.v (Provided, No Comments)
// 3. i2c_master.v (Provided, No Comments, [cite: 6192-6260])
// 4. dvp_rx.v (Provided, No Comments)
// 5. padder.v (Provided, No Comments)
// 6. pcie_dma_ctrl.v (Provided, No Comments)
// 7. pcie_inst (PDS IP Core, user-generated, [cite: 9378-9668])
`timescale 1ns / 1ps

module top_level (
    // --- 1. Global Clock & Reset ---
    input wire fpga_clk_25m,      
    input wire fpga_reset_n,    

    // --- 2. PCIe Interface ---
    input  wire ref_clk_n,         
    input  wire ref_clk_p,         
    input  wire perst_n,           
    output wire txn,               
    output wire txp,               
    input  wire rxn,               
    input  wire rxp,               

    // --- 3. I2C Control Path ---
    inout wire rk_i2c_scl,         
    inout wire rk_i2c_sda,         
    inout wire cam_i2c_scl,        
    inout wire cam_i2c_sda,        

    // --- 4. DVP Camera Input ---
    input wire cam_dvp_pclk,       
    input wire cam_dvp_vsync,      
    input wire cam_dvp_href,       
    input wire [7:0] cam_dvp_data, 

    // --- 5. Debug IO ---
    input wire key0,               
    input wire key1,               
    output wire led3,              
    output wire led4,              
    output wire k17_led            
);

    // --- Internal Signals & Resets ---
    wire pcie_pclk;         
    wire pcie_core_rst_n;   
    wire main_reset;        
    
    assign main_reset = ~fpga_reset_n;

    // --- I2C Bridge Wires (Clock Domain 1) ---
    wire [7:0] cam_data_out_wire;
    wire       cam_slave_ack_wire;
    wire       cam_idle_wire;
    wire [6:0] cam_addr_wire;
    wire       cam_rwbar_wire;
    wire [7:0] cam_data_in_wire;
    wire       cam_start_wire, cam_stop_wire, cam_write_wire, cam_read_wire, cam_ack_wire, cam_nack_wire;

    // --- DVP -> Padder (Clock Domain 2) ---
    wire [7:0] dvp_pixel_data;  
    wire       dvp_href_out;    
    wire       dvp_vsync_out;   

    // --- Padder -> FIFO (Clock Domain 2) ---
    wire [7:0] padded_pixel_data; 
    wire       padded_data_valid; 

    // --- FIFO -> DMA (Clock Domain 3) ---
    wire [127:0] fifo_read_data;  
    wire         fifo_empty;      
    wire         fifo_full;       
    wire         fifo_read_enable;

    // --- DMA -> PCIe (Clock Domain 3) ---
    wire [127:0] axis_slave_tdata;  
    wire         axis_slave_tvalid; 
    wire         axis_slave_tlast;  
    wire         axis_slave_tready; 


    // =======================================================================
    // 1. Instantiate PCIe IP Core (pcie_inst)
    // =======================================================================
    pcie_inst u_pcie_core (
        .pclk(pcie_pclk),             
        .core_rst_n(pcie_core_rst_n), 
        .ref_clk_n(ref_clk_n),
        .ref_clk_p(ref_clk_p),
        .power_up_rst_n(fpga_reset_n),
        .perst_n(perst_n),
        .rxn(rxn), .rxp(rxp), .txn(txn), .txp(txp),
        
        .axis_slave0_tready(axis_slave_tready), 
        .axis_slave0_tvalid(axis_slave_tvalid), 
        .axis_slave0_tdata(axis_slave_tdata),   
        .axis_slave0_tlast(axis_slave_tlast),   
        .axis_slave0_tuser(1'b0),               

        // --- Ground all other unused ports ---
        .pclk_div2(), .ref_clk(), .button_rst_n(1'b1),
        .p_sel(1'b0), .p_strb(4'b0), .p_addr(16'b0), .p_wdata(32'b0), 
        .p_ce(1'b0), .p_we(1'b0), .p_rdy(), .p_rdata(),
        .axis_master_tvalid(), .axis_master_tready(1'b0), .axis_master_tdata(),
        .axis_master_tkeep(), .axis_master_tlast(), .axis_master_tuser(),
        .pcs_nearend_loop(1'b0), .pma_nearend_ploop(1'b0), .pma_nearend_sloop(1'b0),
        .pm_xtlh_block_tlp(), .cfg_send_cor_err_mux(), .cfg_send_nf_err_mux(), .cfg_send_f_err_mux(),
        .cfg_sys_err_rc(), .cfg_aer_rc_err_mux(), .radm_cpl_timeout(),
        .cfg_pbus_num(), .cfg_pbus_dev_num(), .cfg_max_rd_req_size(),
        .cfg_bus_master_en(), .cfg_max_payload_size(), .cfg_ext_tag_en(),
        .cfg_rcb(), .cfg_mem_space_en(), .cfg_pm_no_soft_rst(),
        .cfg_crs_sw_vis_en(), .cfg_no_snoop_en(), .cfg_relax_order_en(),
        
        .cfg_tph_req_en(), .cfg_pf_tph_st_mode(), .rbar_ctrl_update(), 
        
        // --- ะÞีý: าฦณýมห .cfg_atomic_req_en() ---
        .radm_idle(), .radm_q_not_empty(),
        .radm_qoverflow(), .diag_ctrl_bus(2'b0), .cfg_link_auto_bw_mux(),
        .cfg_bw_mgt_mux(), .cfg_pme_mux(), .app_ras_des_sd_hold_ltssm(1'b0),
        .app_ras_des_tba_ctrl(2'b0), .dyn_debug_info_sel(4'b0), .debug_info_mux(),
        .smlh_link_up(), .rdlh_link_up(), .smlh_ltssm_state()
    );

    // =======================================================================
    // 2. I2C Control Path (i2c_bridge + i2c_master)
    // =======================================================================
    
    i2c_bridge u_bridge (
        .clk(fpga_clk_25m), 
        .reset(main_reset), 
        .rk_i2c_scl(rk_i2c_scl),
        .rk_i2c_sda(rk_i2c_sda),
        .cam_send_start(cam_start_wire),
        .cam_addr_in(cam_addr_wire),
        .cam_R_Wbar(cam_rwbar_wire),
        .cam_data_in(cam_data_in_wire),
        .cam_write_enable(cam_write_wire),
        .cam_read_enable(cam_read_wire),
        .cam_send_ack(cam_ack_wire),
        .cam_send_nack(cam_nack_wire),
        .cam_send_stop(cam_stop_wire),
        .cam_data_out(cam_data_out_wire),
        .cam_slave_ack_received(cam_slave_ack_wire),
        .cam_controller_idle(cam_idle_wire)
    );

    i2c_controller u_i2c_master (
        .clk(fpga_clk_25m),     
        .reset(main_reset),     
        .i2c_scl(cam_i2c_scl),  
        .i2c_sda(cam_i2c_sda),  
        .addr_in(cam_addr_wire),
        .R_Wbar(cam_rwbar_wire),
        .send_start(cam_start_wire),
        .data_in(cam_data_in_wire),
        .write_enable(cam_write_wire),
        .read_enable(cam_read_wire),
        .send_ack(cam_ack_wire),
        .send_nack(cam_nack_wire),
        .send_stop(cam_stop_wire),
        .data_out(cam_data_out_wire),
        .slave_ack_received(cam_slave_ack_wire),
        .controller_idle(cam_idle_wire),
        .slave_nack_received() 
    );

    // =======================================================================
    // 3. DVP Data Path (Camera -> Padder -> FIFO)
    // =======================================================================

    dvp_rx u_dvp_receiver (
        .clk_pixel(cam_dvp_pclk), 
        .rst_n(fpga_reset_n),     
        .dvp_data_in(cam_dvp_data),
        .dvp_href_in(cam_dvp_href),
        .dvp_vsync_in(cam_dvp_vsync),
        .pixel_data_out(dvp_pixel_data),
        .href_out(dvp_href_out),
        .vsync_out(dvp_vsync_out)
    );

    padder #(
        .ACTIVE_WIDTH(640),      
        .ACTIVE_HEIGHT(640),     
        .PAD_VALUE(8'h00)        
    ) u_padder (
        .clk(cam_dvp_pclk),      
        .rst_n(fpga_reset_n),
        .data_in(dvp_pixel_data),
        .href_in(dvp_href_out),
        .vsync_in(dvp_vsync_out),
        .padded_data_out(padded_pixel_data), 
        .padded_valid_out(padded_data_valid) 
    );
    
    image_fifo_8w_128r u_fifo (
        .wr_rst(main_reset),        
        .rd_rst(~pcie_core_rst_n),  
        .wr_clk(cam_dvp_pclk),
        .wr_en(padded_data_valid), 
        .wr_data(padded_pixel_data),   
        .wr_full(fifo_full),       
        .rd_clk(pcie_pclk),
        .rd_en(fifo_read_enable),  
        .rd_data(fifo_read_data),    
        .rd_empty(fifo_empty)        
    );

    // =======================================================================
    // 4. DMA Control Logic (FIFO -> PCIe AXI-Stream)
    // =======================================================================
    pcie_dma_ctrl u_dma_ctrl (
        .clk(pcie_pclk),         
        .rst_n(pcie_core_rst_n), 
        .i_fifo_data(fifo_read_data),
        .i_fifo_empty(fifo_empty),
        .o_fifo_read_enable(fifo_read_enable), 
        .o_axis_tdata(axis_slave_tdata),
        .o_axis_tvalid(axis_slave_tvalid),
        .o_axis_tlast(axis_slave_tlast),
        .i_axis_tready(axis_slave_tready) 
    );
    
    // =======================================================================
    // 5. Debug LEDs and Keys
    // =======================================================================
    
    reg [23:0] blink_counter; 
    always @(posedge fpga_clk_25m or posedge main_reset) begin
        if (main_reset) begin
            blink_counter <= 0;
        end else begin
            blink_counter <= blink_counter + 1;
        end
    end
    assign k17_led = blink_counter[23]; 

    assign led3 = ~key0; 
    assign led4 = ~key1; 

endmodule