
module wire_sensor_controller(
    input clk,                 // 系统时钟
    
    input [12:0] ABUS,      // 地址线
	inout [15:0] DBUS,      // 数据线
	input nCS, nWE, nRD, 	   // 读写信号
    output reg Run_LED,
    
    
    //外部输入
    input X1,
    input X2,
    input X3,
    input X4,
    input X5,
    input X6,
    input X7,
    input X8,
    
    //外部输出
    output Y1,
    output Y2,
    output Y3,
    output Y4,
    output Y5,
    output Y6,
    output Y7,
    output Y8,
    
    //位姿传感器
    input RS232_Rx1,
    output RS232_Tx1,
    
    input RS232_Rx2,
    output RS232_Tx2,
       
    
    
    //拉线传感器RS485
    input  rs485_rx1,           
    output rs485_tx1,          
    output rs485_tx_en1,  
    
    input  rs485_rx2,           
    output rs485_tx2,          
    output rs485_tx_en2, 
    
    input  rs485_rx3,           
    output rs485_tx3,          
    output rs485_tx_en3, 
    
    //主板RS485
    input  rs485_rx4,           
    output rs485_tx4,          
    output rs485_tx_en4 
            
);

wire nRESET,PLL_4M;
wire X1Filt,X2Filt,X3Filt,X4Filt,X5Filt,X6Filt,X7Filt,X8Filt;


reg [15:0] Rx_Buffer [0:19]; 


reg [15:0] data_out_mux;

wire [31:0] Senser1,Senser2,Senser3;

reg	[20:0]	Run_Cnt; 
(*keep*)wire [95:0] WEI_ZI;
(*keep*)wire [31:0] ROLL_OUT, PITCH_OUT, YAW_OUT;   // 新增中间连线
wire [159:0] Rx_Cmd_Data;
wire MAG_CAL_CTRL;





pll0 pll0_inst 
(
	.refclk(clk), 	// 输入时钟25M
	.reset(1'b0),
	.clk0_out(clk100M),
    .clk1_out(PLL_4M)
);

PowerOnReset_Self PO_RESET
(
	.CLK(clk100M), 
	.nPORESET(nRESET)
);
//===========================================================================
// 							输入
//===========================================================================

DFilterN #(9,0) X1_Filter(.CLK(clk100M), .nRESET(nRESET), .SigIn(X1),.SigFilt(X1Filt));
DFilterN #(9,0) X2_Filter(.CLK(clk100M), .nRESET(nRESET), .SigIn(X2),.SigFilt(X2Filt));
DFilterN #(9,0) X3_Filter(.CLK(clk100M), .nRESET(nRESET), .SigIn(X3),.SigFilt(X3Filt));
DFilterN #(9,0) X4_Filter(.CLK(clk100M), .nRESET(nRESET), .SigIn(X4),.SigFilt(X4Filt));
DFilterN #(9,0) X5_Filter(.CLK(clk100M), .nRESET(nRESET), .SigIn(X5),.SigFilt(X5Filt));
DFilterN #(9,0) X6_Filter(.CLK(clk100M), .nRESET(nRESET), .SigIn(X6),.SigFilt(X6Filt));
DFilterN #(9,0) X7_Filter(.CLK(clk100M), .nRESET(nRESET), .SigIn(X7),.SigFilt(X7Filt));
DFilterN #(9,0) X8_Filter(.CLK(clk100M), .nRESET(nRESET), .SigIn(X8),.SigFilt(X8Filt));

//===========================================================================
// 							输出
//===========================================================================

assign Y1 = ~Rx_Cmd_Data[144];
assign Y2 = ~Rx_Cmd_Data[145];
assign Y3 = ~Rx_Cmd_Data[146];
assign Y4 = ~Rx_Cmd_Data[147];
assign Y5 = ~Rx_Cmd_Data[148];
assign Y6 = ~Rx_Cmd_Data[149];
assign Y7 = ~Rx_Cmd_Data[150];
assign Y8 = ~Rx_Cmd_Data[151];




//===========================================================================
// 								LED运行灯
//===========================================================================


always@(posedge PLL_4M)
begin
	if(Run_Cnt < 21'd1_999_999)
	begin
		Run_Cnt <= Run_Cnt + 1'b1;
	end
	else
	begin
		Run_Cnt <= 21'd0;
		Run_LED <= ~Run_LED;
	end
end
//===========================================================================
// 								ARM并行总线通信
//===========================================================================
 always @(posedge nWE) 
 begin
      if(!nCS) 
      	begin
            // 只有当地址在 0x00 到 0x1F 之间时，才接收数据
            if(ABUS[12:0] <= 13'h001F) 
            	begin
                	Rx_Buffer[ABUS[7:0]] <= DBUS; 
       
            	end
        end
 end


//always @(posedge clk or negedge nRESET) 
   
//     	begin
//         	  Rx_Buffer[0] <= 16'd1;
//             Rx_Buffer[1] <= 16'd2;
//             Rx_Buffer[2] <= 16'd3;
//             Rx_Buffer[3] <= 16'd4;
//             Rx_Buffer[4] <= 16'd5;
//             Rx_Buffer[5] <= 16'd6;
//             Rx_Buffer[6] <= 16'd7;
//             Rx_Buffer[7] <= 16'd8;
//             Rx_Buffer[8] <= 16'd9;
//             Rx_Buffer[9] <= 16'd10;       
//       end



 always @(*) 
 begin
  	case(ABUS[12:0])
         13'h0020: data_out_mux = Senser1[15:0];
         13'h0021: data_out_mux = Senser1[31:16];
         13'h0022: data_out_mux = Senser2[15:0];
         13'h0023: data_out_mux = Senser2[31:16];
         13'h0024: data_out_mux = Senser3[15:0];
         13'h0025: data_out_mux = Senser3[31:16];
         13'h0026: data_out_mux = WEI_ZI[15:0];   // 旧Roll（保留，兼容旧示教器）
         13'h0027: data_out_mux = WEI_ZI[31:16];  // 旧Pitch
         13'h0028: data_out_mux = WEI_ZI[47:32];  // 旧Yaw
         13'h0029: data_out_mux = Rx_Cmd_Data[15:0];
         13'h002A: data_out_mux = Rx_Cmd_Data[31:16];
         13'h002B: data_out_mux = Rx_Cmd_Data[47:32];
        // 新增：新传感器32位姿态（0x2C~0x31）
         13'h002C: data_out_mux = WEI_ZI[15:0];   // Roll 低16位
         13'h002D: data_out_mux = WEI_ZI[31:16];  // Roll 高16位
         13'h002E: data_out_mux = WEI_ZI[47:32];  // Pitch 低16位
         13'h002F: data_out_mux = WEI_ZI[63:48];  // Pitch 高16位
         13'h0030: data_out_mux = WEI_ZI[79:64];  // Yaw 低16位
         13'h0031: data_out_mux = WEI_ZI[95:80];  // Yaw 高16位
         //测试
//         13'h002C: data_out_mux = 16'h1234;
//         13'h002D: data_out_mux = 16'h5678;
//         13'h002E: data_out_mux = 16'h1111;
//         13'h002F: data_out_mux = 16'h1112;  
//         13'h0030: data_out_mux = 16'h1113;  
//         13'h0031: data_out_mux = 16'h1114;  


         default:  data_out_mux = 16'hFFFF; 
    endcase
 end


 assign DBUS = (!nCS && !nRD) ? data_out_mux : 16'bzzzz_zzzz_zzzz_zzzz;



 
 
//===========================================================================
// 								传感器485通信
//===========================================================================

assign wire_senser_en = ~Rx_Cmd_Data[152];//1:使能 

 wire_senser_1 wire_senser_1(
  .CLK(clk100M), .nRESET(nRESET),   
  .BAUDSELECT(3'b011),  
  .PARITYSELECT(2'b00),    // 00/11: no parity; 01: odd parity; 10: even parity 
  .RXD(rs485_rx1), 				   // RX pin from external receiver out  
  .TXD(rs485_tx1), 				   // TX pin to external driver in 	  
  .TXENABLE(rs485_tx_en1),         // RS-485 transmitter tri-state control (positive logic) 
  .CommFault(),
  .ResponFault(),
  .FixRxdDB(Senser1),
  .ENABLE(wire_senser_en) 
  );
  
 wire_senser_1 wire_senser_2(
  .CLK(clk100M), .nRESET(nRESET),   
  .BAUDSELECT(3'b011),  
  .PARITYSELECT(2'b00),    // 00/11: no parity; 01: odd parity; 10: even parity 
  .RXD(rs485_rx2), 				   // RX pin from external receiver out  
  .TXD(rs485_tx2), 				   // TX pin to external driver in 	  
  .TXENABLE(rs485_tx_en2),         // RS-485 transmitter tri-state control (positive logic) 
  .CommFault(),
  .ResponFault(),
  .FixRxdDB(Senser2),
  .ENABLE(wire_senser_en) 
  );
  
 wire_senser_1 wire_senser_3(
  .CLK(clk100M), .nRESET(nRESET),   
  .BAUDSELECT(3'b011),  
  .PARITYSELECT(2'b00),    // 00/11: no parity; 01: odd parity; 10: even parity 
  .RXD(rs485_rx3), 				   // RX pin from external receiver out  
  .TXD(rs485_tx3), 				   // TX pin to external driver in 	  
  .TXENABLE(rs485_tx_en3),         // RS-485 transmitter tri-state control (positive logic) 
  .CommFault(),
  .ResponFault(),
  .FixRxdDB(Senser3),
  .ENABLE(wire_senser_en) 
  );
//===========================================================================
// 								姿态传感器232通信
//===========================================================================

//assign weizi_senser_en = ~Rx_Cmd_Data[153];//1:使能 
assign weizi_senser_en = 1'b1;   // 强制使能
assign MAG_CAL_CTRL = Rx_Cmd_Data[154];


Uart232 Uart_232(
  .CLK(clk100M), 
  .nRESET(nRESET), 
  .RXD(RS232_Rx1), 
  .TXD(RS232_Tx1), 
  .ENABLE(weizi_senser_en),
  .CommFault(),          // 悬空
  .ResponFault(),        // 悬空
  .Roll_o(ROLL_OUT),     // 32位输出
  .Pitch_o(PITCH_OUT),   // 32位输出
  .Yaw_o(YAW_OUT),        // 32位输出
  .debug_rx_byte(debug_rx_byte)   // 新增
);

// 将三轴拼接成96位宽，注意顺序为 {Yaw, Pitch, Roll}
assign WEI_ZI = {YAW_OUT, PITCH_OUT, ROLL_OUT};


//===========================================================================
// 								主板485通信
//===========================================================================

 Uart485 Uart_485(
  .CLK(clk100M), .nRESET(nRESET), 
   
  .BAUDSELECT(3'b011),  
  .PARITYSELECT(2'b10),    // 00/11: no parity; 01: odd parity; 10: even parity 
  .RXD(rs485_rx4), 				   // RX pin from external receiver out  
  .TXD(rs485_tx4), 				   // TX pin to external driver in 	  
  .TXENABLE(rs485_tx_en4),         // RS-485 transmitter tri-state control (positive logic) 
  .IS_MASTER(1'b0),
  .Tx_Data_Input({Rx_Buffer[14],Rx_Buffer[13],Rx_Buffer[12],Rx_Buffer[11],Rx_Buffer[10],Rx_Buffer[9],
           8'd0,X8Filt,X7Filt,X6Filt,X5Filt,X4Filt,X3Filt,X2Filt,X1Filt,
  				Rx_Buffer[8],Rx_Buffer[7],Rx_Buffer[6],Rx_Buffer[5],Rx_Buffer[4],
  				Rx_Buffer[3],Rx_Buffer[2],Rx_Buffer[1],Rx_Buffer[0]}),
   .Rx_Data_Output(Rx_Cmd_Data),

  .ENABLE(1'b1) 
  );

endmodule

 

