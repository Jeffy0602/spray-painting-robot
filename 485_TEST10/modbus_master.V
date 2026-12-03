/**
 * @file modbus_master.v
 * @brief MODBUS-RTU主控制器 
 */

module modbus_master(
    input clk,
    input rst_n,
    
    // MODBUS收发接口
    output reg tx_start,
    input tx_busy,
    output reg [7:0] tx_data,
    input [7:0] rx_data,
    input rx_valid,
    
    // 传感器数据输出
    output reg [31:0] sensor_data_0,
    output reg [31:0] sensor_data_1,
    output reg [31:0] sensor_data_2,
    output reg data_valid_0,
    output reg data_valid_1,
    output reg data_valid_2,
    
    // 状态指示
    output reg [2:0] sensor_status,
    output reg comm_status
);

    // 参数定义
    parameter CLK_FREQ = 100_000_000;      // 输入100MHz时钟
    parameter BAUD_RATE = 115200;          // 波特率
    parameter POLL_INTERVAL = 1_000_000;   // 轮询间隔1ms (100MHz时钟下)
    
    // 传感器地址定义
    parameter SENSOR_ADDR_0 = 8'h01;       // 传感器A地址
    parameter SENSOR_ADDR_1 = 8'h02;       // 传感器B地址
    parameter SENSOR_ADDR_2 = 8'h03;       // 传感器C地址
    
    // MODBUS功能码
    parameter FUNC_READ_HOLDING = 8'h03;
    
    // 状态机状态定义
    localparam STATE_IDLE          = 4'h0;
    localparam STATE_SEND_REQUEST  = 4'h1;
    localparam STATE_WAIT_RESPONSE = 4'h2;
    localparam STATE_PARSE_RESPONSE = 4'h3;
    localparam STATE_NEXT_SENSOR   = 4'h4;
    localparam STATE_ERROR         = 4'h5;
    
    // 内部寄存器
    reg [3:0] current_state;
    reg [3:0] next_state;
    reg [1:0] current_sensor;          // 当前轮询的传感器索引
    reg [23:0] poll_timer;             // 轮询定时器
    reg [7:0] tx_buffer [0:7];         // 发送缓冲区
    reg [7:0] rx_buffer [0:31];        // 接收缓冲区 扩大为32个元素
    reg [3:0] tx_index;                // 发送索引
    reg [5:0] rx_index;                // 接收索引 扩大到6位
    reg [15:0] crc_calc;               // CRC计算寄存器
    reg [15:0] crc_received;           // 接收到的CRC
    reg [31:0] timeout_counter;        // 超时计数器
    
    integer i, j;  // 循环变量
    
    // 状态机
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            current_state <= STATE_IDLE;
        end else begin
            current_state <= next_state;
        end
    end
    
    // 下一状态逻辑
    always @(*) begin
        case (current_state)
            STATE_IDLE: begin
                if (poll_timer >= POLL_INTERVAL && !tx_busy)
                    next_state = STATE_SEND_REQUEST;
                else
                    next_state = STATE_IDLE;
            end
            
            STATE_SEND_REQUEST: begin
                if (tx_index == 8 && !tx_busy)
                    next_state = STATE_WAIT_RESPONSE;
                else
                    next_state = STATE_SEND_REQUEST;
            end
            
            STATE_WAIT_RESPONSE: begin
                if (timeout_counter >= (CLK_FREQ / 1000) * 10) // 10ms超时
                    next_state = STATE_ERROR;
                else if (rx_index >= 9) // 接收到完整响应
                    next_state = STATE_PARSE_RESPONSE;
                else
                    next_state = STATE_WAIT_RESPONSE;
            end
            
            STATE_PARSE_RESPONSE: begin
                next_state = STATE_NEXT_SENSOR;
            end
            
            STATE_NEXT_SENSOR: begin
                next_state = STATE_IDLE;
            end
            
            STATE_ERROR: begin
                next_state = STATE_NEXT_SENSOR;
            end
            
            default: next_state = STATE_IDLE;
        endcase
    end
    
    // 轮询定时器
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            poll_timer <= 0;
        end else if (current_state == STATE_IDLE) begin
            if (poll_timer < POLL_INTERVAL)
                poll_timer <= poll_timer + 1;
        end else begin
            poll_timer <= 0;
        end
    end
    
    // 当前传感器选择
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            current_sensor <= 0;
        end else if (current_state == STATE_NEXT_SENSOR) begin
            current_sensor <= current_sensor + 1;
            if (current_sensor == 2)
                current_sensor <= 0;
        end
    end
    
    // MODBUS请求帧构建
    always @(*) begin
        case (current_sensor)
            2'h0: tx_buffer[0] = SENSOR_ADDR_0;
            2'h1: tx_buffer[0] = SENSOR_ADDR_1;
            2'h2: tx_buffer[0] = SENSOR_ADDR_2;
            default: tx_buffer[0] = SENSOR_ADDR_0;
        endcase
        
        tx_buffer[1] = FUNC_READ_HOLDING;  // 功能码
        tx_buffer[2] = 8'h00;              // 起始寄存器高字节
        tx_buffer[3] = 8'h00;              // 起始寄存器低字节
        tx_buffer[4] = 8'h00;              // 寄存器数量高字节
        tx_buffer[5] = 8'h02;              // 寄存器数量低字节（读2个寄存器）
        
        // 计算CRC
        {tx_buffer[6], tx_buffer[7]} = calculate_crc(6);
    end
    
    // 发送控制
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_start <= 0;
            tx_data <= 0;
            tx_index <= 0;
        end else begin
            case (current_state)
                STATE_SEND_REQUEST: begin
                    if (!tx_busy) begin
                        if (tx_index < 8) begin
                            tx_data <= tx_buffer[tx_index];
                            tx_start <= 1;
                            tx_index <= tx_index + 1;
                        end else begin
                            tx_start <= 0;
                        end
                    end else begin
                        tx_start <= 0;
                    end
                end
                
                default: begin
                    tx_start <= 0;
                    tx_index <= 0;
                end
            endcase
        end
    end
    
    // 接收处理 
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_index <= 0;
            timeout_counter <= 0;
        end else begin
            case (current_state)
                STATE_WAIT_RESPONSE: begin
                    if (rx_valid) begin
                        
                        if (rx_index < 32) begin  // 最大索引是31
                            rx_buffer[rx_index] <= rx_data;
                            if (rx_index < 31) begin  // 防止rx_index溢出
                                rx_index <= rx_index + 1;
                            end
                        end
                        timeout_counter <= 0;
                    end else begin
                        timeout_counter <= timeout_counter + 1;
                    end
                end
                
                default: begin
                    rx_index <= 0;
                    timeout_counter <= 0;
                end
            endcase
        end
    end
    
    // 响应解析 - 多重边界检查
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sensor_data_0 <= 0;
            sensor_data_1 <= 0;
            sensor_data_2 <= 0;
            data_valid_0 <= 0;
            data_valid_1 <= 0;
            data_valid_2 <= 0;
        end else if (current_state == STATE_PARSE_RESPONSE) begin
            // 多重边界检查
            if (rx_index >= 9 && rx_index <= 32) begin  // 确保有足够数据且不越界
                // 验证CRC 
                if (rx_index >= 2) begin
                    crc_received = {rx_buffer[rx_index-1], rx_buffer[rx_index-2]};
                    crc_calc = calculate_crc_rx(rx_index-2);
                    
                    if (crc_calc == crc_received && rx_buffer[1] == FUNC_READ_HOLDING) begin
                        // 确保有足够的数据解析
                        if (rx_index >= 7) begin  // 至少需要7个字节解析数据
                            // 解析传感器数据（32位编码器值）
                            case (current_sensor)
                                2'h0: begin
                                    sensor_data_0 <= {rx_buffer[6], rx_buffer[5], rx_buffer[4], rx_buffer[3]};
                                    data_valid_0 <= 1;
                                end
                                2'h1: begin
                                    sensor_data_1 <= {rx_buffer[6], rx_buffer[5], rx_buffer[4], rx_buffer[3]};
                                    data_valid_1 <= 1;
                                end
                                2'h2: begin
                                    sensor_data_2 <= {rx_buffer[6], rx_buffer[5], rx_buffer[4], rx_buffer[3]};
                                    data_valid_2 <= 1;
                                end
                            endcase
                        end
                    end else begin
                        data_valid_0 <= 0;
                        data_valid_1 <= 0;
                        data_valid_2 <= 0;
                    end
                end
            end
        end else begin
            data_valid_0 <= 0;
            data_valid_1 <= 0;
            data_valid_2 <= 0;
        end
    end
    
    // CRC16计算函数 - 发送数据
    function [15:0] calculate_crc;
        input [4:0] length;
        reg [15:0] crc;
        begin
            crc = 16'hFFFF;
            for (i = 0; i < length; i = i + 1) begin
                if (i < 8) begin  // 确保不越界
                    crc = crc ^ {8'h00, tx_buffer[i]};
                    for (j = 0; j < 8; j = j + 1) begin
                        if (crc[0]) begin
                            crc = {1'b0, crc[15:1]} ^ 16'hA001;
                        end else begin
                            crc = {1'b0, crc[15:1]};
                        end
                    end
                end
            end
            calculate_crc = crc;
        end
    endfunction
    
    // CRC16计算函数 - 接收数据
    function [15:0] calculate_crc_rx;
        input [5:0] length;  // 扩大到6位
        reg [15:0] crc;
        begin
            crc = 16'hFFFF;
            // 严格的边界检查
            if (length <= 32 && length > 0) begin  // 确保长度在有效范围内
                for (i = 0; i < length; i = i + 1) begin
                    if (i < 32) begin  // 确保不越界
                        crc = crc ^ {8'h00, rx_buffer[i]};
                        for (j = 0; j < 8; j = j + 1) begin
                            if (crc[0]) begin
                                crc = {1'b0, crc[15:1]} ^ 16'hA001;
                            end else begin
                                crc = {1'b0, crc[15:1]};
                            end
                        end
                    end
                end
            end else begin
                crc = 16'h0000;  // 长度错误，返回0
            end
            calculate_crc_rx = crc;
        end
    endfunction
    
    // 状态指示
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sensor_status <= 3'b000;
            comm_status <= 0;
        end else begin
            // 传感器状态指示
            sensor_status[0] <= data_valid_0;
            sensor_status[1] <= data_valid_1;
            sensor_status[2] <= data_valid_2;
             
            // 通信状态指示
            comm_status <= (current_state != STATE_ERROR);
        end
    end

endmodule