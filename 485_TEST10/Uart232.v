`timescale 1 ns / 1 ps

module Uart232(
    input CLK,                   // 100MHz 系统时钟
    input nRESET,                // 异步复位（低有效）
    
    input RXD,                   // RS232 接收引脚
    output TXD,                  // RS232 发送引脚（悬空高电平）
    
    input ENABLE,                // 模块使能
    
    (*keep*)output reg CommFault,        // 通讯错误标志（帧错误）
    (*keep*)output reg ResponFault,      // 响应错误标志（格式错误）
    output reg DataValid,        // 数据有效脉冲（高有效1个时钟周期）
    
    output reg [31:0] Roll_o,    // 横滚角原始值 (IEEE754 float位模式, 直接输出)
    output reg [31:0] Pitch_o,   // 俯仰角原始值 (IEEE754 float位模式, 直接输出)
    output reg [31:0] Yaw_o,     // 航向角原始值 (IEEE754 float位模式, 直接输出)
    output reg [7:0] debug_rx_byte
);

// ============================================================
// 参数定义
// 传感器协议帧格式 (依据实际抓包, 小端模式):
// [0x5A][0xA5][LEN_L][LEN_H][CRC_L][CRC_H][DATA(N字节)]
//  - 帧头: 0x5A, 0xA5 (2字节)
//  - 数据域长度: 2字节小端, N=76
//  - 校验码: 2字节 (位于长度之后、数据域之前, 本设计不校验, 直接跳过)
//  - 数据域: 76字节, 首字节为标签 0x91 (浮点型IMU数据帧)
//
// 数据域布局 (以数据域首字节为偏移0, 实测抓包对照):
//  [48:51]  Roll  (float 小端) -> Roll_o
//  [52:55]  Pitch (float 小端) -> Pitch_o
//  [56:59]  Yaw   (float 小端) -> Yaw_o
// ============================================================
localparam HEADER1         = 8'h5A;
localparam HEADER2         = 8'hA5;
localparam TAG_HI91        = 8'h91;
localparam FRAME_DATA_LEN  = 8'd76;

localparam OFFSET_ROLL     = 8'd48;
localparam OFFSET_PITCH    = 8'd52;
localparam OFFSET_YAW      = 8'd56;

localparam MAX_DATA_LEN    = 8'd255;

localparam S_IDLE          = 4'd0;
localparam S_HEADER2       = 4'd1;
localparam S_LEN_L         = 4'd2;
localparam S_LEN_H         = 4'd3;
localparam S_CRC_L         = 4'd4;
localparam S_CRC_H         = 4'd5;
localparam S_DATA          = 4'd6;
localparam S_PARSE         = 4'd7;

// ============================================================
// 信号声明
// ============================================================
wire RxFilt;
wire RxDataRdy;
wire [7:0] RxData;
wire FramingError, ParityError;
wire [13:0] BaudPeriod;

(*keep*)reg [3:0] state;
reg [15:0] data_len;
reg [7:0] rx_buf [0:MAX_DATA_LEN-1];
reg [15:0] data_byte_cnt;

integer j;

// ============================================================
// 模块例化
// ============================================================
DFilterN #(7,1) RX_FILTER(.CLK(CLK), .nRESET(nRESET), .SigIn(RXD), .SigFilt(RxFilt));

// BaudSelect:
// 000: 9600    001: 19200   010: 57600   011: 115200
// 100: 250k    101: 460800  110: 800k    111: 1M
BaudRateGen485 BAUDRATEGEN(
  .CLK(CLK), .nRESET(nRESET),
  .BaudSelect(3'b011),           // 115200 bps
  .BaudPeriod(BaudPeriod), .BaudClkEn());

UartReceiver485 RECEIVER(
  .CLK(CLK), .nRESET(nRESET),  
  .ParitySelect(2'b00),         // N-8-1 无校验
  .RxEnable(ENABLE), .BaudPeriod(BaudPeriod), 
  .Rx(RxFilt), .RxActive(),
  .RxData(RxData), .RxDataRdy(RxDataRdy), 
  .FramingError(FramingError), .ParityError(ParityError)); 

assign TXD = 1'b1;

// ============================================================
// 主状态机
// ============================================================
always @(posedge CLK or negedge nRESET) begin
    if (!nRESET) begin												
        state           <= S_IDLE;
        data_len        <= 16'd0;
        CommFault       <= 1'b0;
        ResponFault     <= 1'b0;
        DataValid       <= 1'b0;
        Roll_o          <= 32'd0;
        Pitch_o         <= 32'd0;
        Yaw_o           <= 32'd0;
        debug_rx_byte   <= 8'd0;
        data_byte_cnt   <= 16'd0;
        for (j = 0; j < MAX_DATA_LEN; j = j + 1) begin
            rx_buf[j] <= 8'd0;
        end
    end else if (!ENABLE) begin
        state           <= S_IDLE;
        data_len        <= 16'd0;
        CommFault       <= 1'b0;
        ResponFault     <= 1'b0;
        DataValid       <= 1'b0;
        debug_rx_byte   <= 8'd0;
        data_byte_cnt   <= 16'd0;
    end else begin
        DataValid <= 1'b0;
        
        case (state)
            // ----------------------------------------------------
            // S_IDLE: 搜索帧头第一字节 0x5A
            // ----------------------------------------------------
            S_IDLE: begin
                CommFault <= 1'b0;
                ResponFault <= 1'b0;
                if (RxDataRdy) begin
                    debug_rx_byte <= RxData;
                    if (FramingError) begin
                        CommFault <= 1'b1;
                    end else if (RxData == HEADER1) begin
                        state <= S_HEADER2;
                    end
                end
            end
            
            // ----------------------------------------------------
            // S_HEADER2: 验证帧头第二字节 0xA5
            // 支持错位重同步: 如果收到0x5A则保持此状态继续检测
            // ----------------------------------------------------
            S_HEADER2: begin
                if (RxDataRdy) begin
                    debug_rx_byte <= RxData;
                    if (FramingError) begin
                        CommFault <= 1'b1;
                        state <= S_IDLE;
                    end else if (RxData == HEADER2) begin
                        state <= S_LEN_L;
                    end else if (RxData == HEADER1) begin
                        state <= S_HEADER2;
                    end else begin
                        state <= S_IDLE;
                    end
                end
            end
            
            // ----------------------------------------------------
            // S_LEN_L: 接收数据域长度低字节
            // ----------------------------------------------------
            S_LEN_L: begin
                if (RxDataRdy) begin
                    debug_rx_byte <= RxData;
                    if (FramingError) begin
                        CommFault <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        data_len[7:0] <= RxData;
                        state <= S_LEN_H;
                    end
                end
            end
            
            // ----------------------------------------------------
            // S_LEN_H: 接收数据域长度高字节
            // 长度有效性检查: 高字节必须为0, 低字节非0 (N=1~255)
            // ----------------------------------------------------
            S_LEN_H: begin
                if (RxDataRdy) begin
                    debug_rx_byte <= RxData;
                    if (FramingError) begin
                        CommFault <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        data_len[15:8] <= RxData;
                        if (RxData != 8'd0 || data_len[7:0] == 8'd0) begin
                            state <= S_IDLE;
                        end else begin
                            state <= S_CRC_L;
                        end
                    end
                end
            end
            
            // ----------------------------------------------------
            // S_CRC_L: 跳过校验码低字节 (不校验)
            // ----------------------------------------------------
            S_CRC_L: begin
                if (RxDataRdy) begin
                    debug_rx_byte <= RxData;
                    if (FramingError) begin
                        CommFault <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        state <= S_CRC_H;
                    end
                end
            end
            
            // ----------------------------------------------------
            // S_CRC_H: 跳过校验码高字节 (不校验)
            // ----------------------------------------------------
            S_CRC_H: begin
                if (RxDataRdy) begin
                    debug_rx_byte <= RxData;
                    if (FramingError) begin
                        CommFault <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        data_byte_cnt <= 16'd0;
                        state <= S_DATA;
                    end
                end
            end
            
            // ----------------------------------------------------
            // S_DATA: 接收数据域（共 data_len 字节）
            // 存入rx_buf
            // ----------------------------------------------------
            S_DATA: begin
                if (RxDataRdy) begin
                    debug_rx_byte <= RxData;
                    if (FramingError) begin
                        CommFault <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        if (data_byte_cnt < MAX_DATA_LEN) begin
                            rx_buf[data_byte_cnt[7:0]] <= RxData;
                        end
                        
                        if (data_byte_cnt == data_len - 1'b1) begin
                            state <= S_PARSE;
                        end else begin
                            data_byte_cnt <= data_byte_cnt + 1'b1;
                        end
                    end
                end
            end
            
            // ----------------------------------------------------
            // S_PARSE: 帧格式检查 + 提取三个原始值
            // 校验标签与长度后, 将三组float位模式直接输出(不换算)
            // 小端模式: 低字节在前，高字节在后
            // ----------------------------------------------------
            S_PARSE: begin
                if (data_len == FRAME_DATA_LEN && rx_buf[0] == TAG_HI91) begin
//                    Roll_o  <= {rx_buf[OFFSET_ROLL+3],  rx_buf[OFFSET_ROLL+2],  rx_buf[OFFSET_ROLL+1],  rx_buf[OFFSET_ROLL]};
//                    Pitch_o <= {rx_buf[OFFSET_PITCH+3], rx_buf[OFFSET_PITCH+2], rx_buf[OFFSET_PITCH+1], rx_buf[OFFSET_PITCH]};
//                    Yaw_o   <= {rx_buf[OFFSET_YAW+3],   rx_buf[OFFSET_YAW+2],   rx_buf[OFFSET_YAW+1],   rx_buf[OFFSET_YAW]};

 					Roll_o  <= {rx_buf[OFFSET_ROLL],  rx_buf[OFFSET_ROLL+1],  rx_buf[OFFSET_ROLL+2],  rx_buf[OFFSET_ROLL+3]};
                    Pitch_o <= {rx_buf[OFFSET_PITCH], rx_buf[OFFSET_PITCH+1], rx_buf[OFFSET_PITCH+2], rx_buf[OFFSET_PITCH+3]};
                    Yaw_o   <= {rx_buf[OFFSET_YAW],   rx_buf[OFFSET_YAW+1],   rx_buf[OFFSET_YAW+2],   rx_buf[OFFSET_YAW+3]};
               
                    DataValid <= 1'b1;
                end else begin
                    ResponFault <= 1'b1;
                end
                state <= S_IDLE;
            end
            
            default: state <= S_IDLE;
        endcase
    end
end

endmodule
