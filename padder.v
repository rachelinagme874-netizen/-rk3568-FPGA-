`timescale 1ns / 1ps

////////////////////////////////////////////////////////////////////////////////
//
// 模块: padder
// 功能: 
// 1. 接收来自 dvp_rx 的 8-bit 像素数据 (例如 640x480)。
// 2. 将其填充到一个更大的目标分辨率 (例如 640x640)。
// 3. 在非活动区域(填充区域)输出一个固定的 PAD_VALUE。
// 4. 为下游 FIFO 生成一个统一的数据有效信号 (padded_valid_out)。
//
// 假设: 
// - 输入的图像 (e.g., 640x480) 小于或等于目标输出 (640x640)。
// - 图像在输出帧的左上角对齐。
//
////////////////////////////////////////////////////////////////////////////////

module padder #(
    // --- 目标输出分辨率 (YOLOv8 模型输入) ---
    parameter ACTIVE_WIDTH  = 640,
    parameter ACTIVE_HEIGHT = 640,
    
    // --- 填充值 (例如 8'h00 = 黑色) ---
    parameter PAD_VALUE     = 8'h00
)(
    input wire clk,             // 像素时钟 (来自 cam_dvp_pclk)
    input wire rst_n,           // 低电平有效复位

    // --- 输入 (来自 dvp_rx) ---
    input wire [7:0] data_in,     // 8-bit 像素数据
    input wire       href_in,     // DVP 行有效
    input wire       vsync_in,    // DVP 帧同步 (高电平有效)

    // --- 输出 (发往 image_fifo) ---
    output wire [7:0] padded_data_out, // 填充后的 8-bit 像素
    output wire       padded_valid_out // 数据有效 (连接到 FIFO 的 wr_en)
);

    // 内部计数器，用于跟踪当前在 640x640 帧中的坐标
    reg [15:0] x_counter; // 0 to ACTIVE_WIDTH-1
    reg [15:0] y_counter; // 0 to ACTIVE_HEIGHT-1

    // 状态寄存器
    reg active_frame; // 1 = 正在处理一帧 (VYSNC 高)
    reg active_line;  // 1 = 正在处理一行 (HREF 高)
    
    wire in_frame;    // 1 = VSYNC 高, 且 Y 坐标在 640 范围内
    wire in_padding_x; // 1 = X 坐标在填充区域
    wire in_padding_y; // 1 = Y 坐标在填充区域

    // --- VSync 边缘检测 ---
    reg vsync_r1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            vsync_r1 <= 1'b0; // 假设 VSYNC 空闲时为低
        else
            vsync_r1 <= vsync_in;
    end
    
    // VSync 上升沿 (帧开始)
    wire vsync_posedge = (vsync_in == 1'b1) && (vsync_r1 == 1'b0);
    // VSync 下降沿 (帧结束)
    wire vsync_negedge = (vsync_in == 1'b0) && (vsync_r1 == 1'b1);

    // --- 状态机：帧处理 (active_frame) ---
    // 这个状态机负责生成一个 640x640 的完整帧
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active_frame <= 1'b0;
        end else begin
            if (vsync_posedge) begin
                active_frame <= 1'b1; // 帧开始
            end else if (y_counter == (ACTIVE_HEIGHT - 1) && x_counter == (ACTIVE_WIDTH - 1)) begin
                active_frame <= 1'b0; // 640x640 帧已满，停止
            end else if (vsync_negedge && active_frame) begin
                 // VSync 在我们完成 640x640 之前就结束了 (例如 640x480)
                 // 我们不能在这里停止 (active_frame 保持 1'b1)，
                 // 这样 y_counter 会继续计数，直到 639
            end
        end
    end

    // --- 状态机：行处理 (active_line) ---
    // active_line 信号跟踪输入的 href (来自 dvp_rx)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active_line <= 1'b0;
        end else begin
            // 只有在 active_frame 期间才关心 href
            active_line <= href_in & active_frame;
        end
    end

    // --- X 坐标计数器 (0 to 639) ---
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_counter <= 0;
        end else begin
            if (active_frame) begin
                if (x_counter == (ACTIVE_WIDTH - 1)) begin
                    x_counter <= 0; // 行尾回零
                end else begin
                    x_counter <= x_counter + 1;
                end
            end else begin
                x_counter <= 0; // 帧空闲时清零
            end
        end
    end

    // --- Y 坐标计数器 (0 to 639) ---
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            y_counter <= 0;
        end else begin
            if (active_frame) begin
                // 仅在行尾 (X 计数器回零时) Y 才增加
                if (x_counter == (ACTIVE_WIDTH - 1)) begin
                    if (y_counter == (ACTIVE_HEIGHT - 1)) begin
                        y_counter <= 0; // 帧尾回零
                    end else begin
                        y_counter <= y_counter + 1;
                    end
                end
            end else begin
                y_counter <= 0; // 帧空闲时清零
            end
        end
    end

    // --- 逻辑判断 ---
    // Y 坐标是否在填充区 (即 Y > 479)
    // 我们通过检查 VSYNC 信号来判断。如果 VSYNC 结束了 (变为低)，
    // 但我们的 640x640 帧 (active_frame) 还没结束，就说明 Y 在填充区。
    assign in_padding_y = ~vsync_in & active_frame;
    
    // X 坐标是否在填充区 (即 X > 639)
    // 我们通过检查 HREF 信号来判断。
    assign in_padding_x = ~active_line;

    // --- 输出逻辑 ---

    // 1. 数据输出 (padded_data_out)
    //    如果 X 或 Y 任意一个在填充区，输出 PAD_VALUE
    //    否则，输出摄像头数据
    assign padded_data_out = (in_padding_x || in_padding_y) ? PAD_VALUE : data_in;

    // 2. 数据有效 (padded_valid_out)
    //    只有当我们在一个 640x640 的有效帧内时，
    //    输出的数据 (无论是真实像素还是填充像素) 才被认为是有效的。
    assign padded_valid_out = active_frame;

endmodule