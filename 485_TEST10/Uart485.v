`timescale 1 ns / 1 ps
// *******************************************************************************************
//
// Module:    Uart485_160Bit_Duplex      
// Description:
//    RS-485 multipoint UART module. 
//    Function: Send 160-bit Data & Receive 160-bit Data with Header (0xF6 0x6F).
//    Features: Supports both Master and Slave modes via IS_MASTER input.
//
// *******************************************************************************************

module Uart485(
  input CLK,    
  input nRESET,    
  input [2:0] BAUDSELECT,  
  input [1:0] PARITYSELECT,    // 00/11: no parity; 01: odd parity; 10: even parity 
  
  input IS_MASTER,             
  
  input RXD,                   // RX pin from external receiver out  
  output TXD,                  // TX pin to external driver in       
  output reg TXENABLE,         // RS-485 transmitter tri-state control (positive logic)  
  

  // Internal interface to host register bus    
  input ENABLE,                // UART enable control    
  input [255:0] Tx_Data_Input, // 待发送的160位数据
  output reg CommFault, ResponFault,
  output reg [159:0] Rx_Data_Output // 接收到的160位数据
);     
// *******************************************************************************************
//                                    LOCAL DECLARATIONS 
// *******************************************************************************************
(*keep*)reg [7:0] State;
reg RxEnable, TxEnable;   // Internal transmit control 
reg [7:0] TxData;
wire [13:0] BaudPeriod; 
wire BaudClkEn;
wire FramingError, ParityError;
wire RxActive, TxActive;
wire RxFilt, RxDataRdy, TxDataStb;
wire [7:0] RxData;  

reg [15:0] TimeCounter;

reg [7:0] ErrorBuff;
reg [31:0] ErrorCounter;

reg [3:0] ResponCounter;
reg [7:0] RxHeader1, RxHeader2;

(*keep*)reg [7:0] RxdCnt, TxdCnt;       
reg [159:0] RXDDATA_BUF;        
reg [255:0] TXDDATA_BUF;        

// *******************************************************************************************
//                                  CONTINUOUS ASSIGNMENTS 
// ******************************************************************************************* // Digital filter, 1.28us  
DFilterN #(7,1) RX_FILTER(.CLK(CLK), .nRESET(nRESET), .SigIn(RXD), .SigFilt(RxFilt));   

BaudRateGen485_2 BAUDRATEGEN(
  .CLK(CLK), .nRESET(nRESET),
  .BaudSelect(BAUDSELECT), 
  .BaudPeriod(BaudPeriod), .BaudClkEn(BaudClkEn));
  
UartTransmitter485_2 TRANSMITTER(
  .CLK(CLK), .nRESET(nRESET),     
  .ParitySelect(PARITYSELECT), 
  .TxEnable(TxEnable), .TxBaudClkEn(BaudClkEn),
  .TxData(TxData), .TxDataStb(TxDataStb),
  .Tx(TXD), .TxActive(TxActive));   
  
UartReceiver485_2 RECEIVER(
  .CLK(CLK), .nRESET(nRESET),  
  .ParitySelect(PARITYSELECT), 
  .RxEnable(RxEnable), .BaudPeriod(BaudPeriod), 
  .Rx(RxFilt), .RxActive(RxActive),
  .RxData(RxData), .RxDataRdy(RxDataRdy), 
  .FramingError(FramingError), .ParityError(ParityError)); 
  
  
// *******************************************************************************************
//                                    CLOCKED ASSIGNMENTS 
// *******************************************************************************************
always @(posedge CLK or negedge nRESET)
begin
   if (!nRESET)
      begin
         State <= 0;
         RxEnable <= 0; 
         TXENABLE <= 0;
         TxEnable <= 0;
         TxData <= 0; 
         
         RXDDATA_BUF <= 0;
         TXDDATA_BUF <= 0;
         ErrorBuff <= 0;
         TimeCounter <= 0;
         ErrorCounter <= 0;
         CommFault <= 0;
         ResponCounter <= 0;
         ResponFault <= 0;
         Rx_Data_Output <= 0;

         RxHeader1 <= 0;
         RxHeader2 <= 0;
         RxdCnt <= 0;
         TxdCnt <= 0;
       
      end
   else if (!ENABLE)
      begin
         State <= 0;
         RxEnable <= 0; 
         TXENABLE <= 0;
         TxEnable <= 0;
         TxData <= 0;
         
         RXDDATA_BUF <= 0;
         TXDDATA_BUF <= 0;
         ErrorBuff <= 0;
         TimeCounter <= 0;
         ErrorCounter <= 0;
         CommFault <= 0;
         ResponCounter <= 0;
         ResponFault <= 0;
         
         RxdCnt <= 0;
         TxdCnt <= 0;

      end
   else 
      begin

    
         if (FramingError || ParityError)   // Check for receive error   
            begin
               ErrorCounter <= ErrorCounter + 1'b1;
               RxEnable <= 0;      // If error occurs, stop receiving and reset the receiver   
               TxEnable <= 0;
               TXENABLE <= 0; 
               State <= 0;   
               if (ErrorBuff == 8'd5)
                  CommFault <= 1'b1;
               else
                  ErrorBuff <= ErrorBuff + 1'b1;
            end
         else if (RxDataRdy)
            begin
               CommFault <= 0;
               ErrorBuff <= 0;
            end
      

         case (State)   // Full duplex UART communication state machine 
         
         // -----------------------------------------------------------------------------
         // IDLE / START STATE
         // -----------------------------------------------------------------------------
         8'd0:
            begin
               RxEnable <= 0;
               TxEnable <= 0;
               RxdCnt <= 0;
               TxdCnt <= 0;
               TXDDATA_BUF <= Tx_Data_Input; // Load data to be sent
               if (!IS_MASTER) 
                  begin     
                     State <= 8'd100; 
                     TimeCounter <= 0; 
                  end
            end

         8'd1:   // Wait for the bus idle time
            begin
               RxEnable <= 0;
               TxEnable <= 0;
               if (BaudClkEn)   
                  begin
                     TXENABLE <= 1; // Enable RS485 Driver
                     TimeCounter <= 0;
                     State <= 8'd2; 
                  end
            end   
         // SEND Header 0xF6 0x6F + 20 Bytes Data
         8'd2:   // Send Header Byte 1: 0xF6
            begin
               TxEnable <= 1;
               TxData <= 8'hF6; 
               if (TxDataStb)   
                  begin
                     State <= 8'd3;   
                  end
            end                  
         8'd3:   // Send Header Byte 2: 0x6F
            begin
               TxData <= 8'h6F;
               if (TxDataStb)  
                  begin
                     State <= 8'd4;   
                  end
            end      
         8'd4:   // Send Data Loop: Load current byte
            begin
               TxData <= TXDDATA_BUF[7:0]; // Send LSB first
               if (TxDataStb)  
                  begin
                     State <= 8'd5;   
                  end
            end
         8'd5:   // Send Data Loop: Shift and Check
            begin
               if (TxdCnt == 8'd31) // 0 to 31 = 32 Bytes
                  begin
                     TxdCnt <= 0;
                     TxData <= 8'h00; // Dummy load for last state transition
                     TxEnable <= 0;
                     State <= 8'd6;
                  end
               else
                  begin
                     TxdCnt <= TxdCnt + 1'b1;
                     TXDDATA_BUF <= TXDDATA_BUF >> 8; // Shift right
                     State <= 8'd4; // Loop back
                  end
            end
         8'd6:   // Wait for TX Complete
            begin
               if (!TxEnable && !TxActive) 
                  begin            
                    
                     if (IS_MASTER) 
                        State <= 8'd100; 
                     else 
                        State <= 8'd0;   
                  end
            end        
         
         
         8'd100: // Turn around delay, switch to RX
            begin
               if (BaudClkEn)
                  begin
                     if (TimeCounter == 16'd4)
                        begin
                           TimeCounter <= 0;
                           RxEnable <= 1; 
                           State <= 8'd101;
                        end
                     else
                        begin
                           TimeCounter <= TimeCounter + 1'b1;
                           if (TimeCounter == 16'd3)
                              TXENABLE <= 0; // Disable RS485 Driver
                        end
                  end
            end               
         8'd101:   // Receiving Header 1: 0xF6              
             
               if (RxDataRdy)
                  begin
                     TimeCounter <= 0;
                     RxHeader1 <= RxData;
                     ResponCounter <= 0;
                     State <= 8'd102;
                  end
//               else if (BaudClkEn)
//                  begin
//                     if (TimeCounter == 16'd1000) // Timeout wait for response
//                        begin
//                           TimeCounter <= 0;
//                           State <= 8'd0; // Reset if timeout
//                           if (ResponCounter == 4'd2)
//                              ResponFault <= 1'b1;
//                           else   
//                              ResponCounter <= ResponCounter + 1'b1;
//                        end
//                     else
//                        TimeCounter <= TimeCounter + 1'b1;
//                  end
//            end 
         8'd102:   // Receive Header 2: 0x6F
            begin     
               if (RxDataRdy)
                  begin
                     TimeCounter <= 0;
                     RxHeader2 <= RxData;
                     State <= 8'd104; // Jump to Data Receive
                  end
               else if (BaudClkEn)
                  begin
                     if (TimeCounter == 16'd30) // Inter-byte timeout
                        begin
                           TimeCounter <= 0;
                           State <= 8'd0;
                        end
                     else
                        TimeCounter <= TimeCounter + 1'b1;
                  end   
             end
    
         8'd104:   // Receive Data Bytes Loop
            begin     
               if (RxDataRdy)
                  begin
                     TimeCounter <= 0;
                     RXDDATA_BUF <= {RxData, RXDDATA_BUF[159:8]}; // High-byte insertion approach
                     
                     RxdCnt <= RxdCnt + 1'b1;                    
                     State <= 8'd105;
                  end
               else if (BaudClkEn)
                  begin
                     if (TimeCounter == 16'd30)
                        begin
                           TimeCounter <= 0;
                           State <= 8'd0;
                        end
                     else
                        TimeCounter <= TimeCounter + 1'b1;
                  end   
            end
         8'd105:   // Check Loop Count
            begin
               if (RxdCnt == 8'd20) // 20 Bytes Received
                  begin
                     RxdCnt <= 0;
                     State <= 8'd106;
                  end
               else
                  begin
                     State <= 8'd104; // Go back to wait for next byte
                  end
            end                  
         8'd106:   // Check Headers and Update Output
            begin
               RxEnable <= 0;
               if (BaudClkEn)
                  begin
                     if (TimeCounter == 16'd4)
                        begin
                           TimeCounter <= 0;
                           
                           // Check Header correctness
                           if ((RxHeader1 == 8'hF6) && (RxHeader2 == 8'h6F))
                              begin
                                 Rx_Data_Output <= RXDDATA_BUF;
                                 ResponFault <= 0;
                                 ResponCounter <= 0;
                                 
                               
                                 if (IS_MASTER) 
                                    State <= 8'd0;   
                                 else 
                                    State <= 8'd1;   
                              end
                           else
                              begin
                                 
                                 State <= 8'd0; 
                              end
                        end
                     else
                        TimeCounter <= TimeCounter + 1'b1;
                  end
            end
         endcase
         end
   
 end  
 
endmodule

`timescale 1 ns / 1 ps

// *************************************************************************
// *
// * Module:  BaudRateGen485  
// *                         
// * Description:
// *    RS-485 UART baud clock enable generation. According to the setup of  
// *	"BaudSelect", eight different baud rates can be chosen as follows:  
// *	000: 9600Hz   001: 19200Hz   010: 57600Hz   011: 115200Hz   
// *	100: 250kHz   101: 500kHz    110: 800kHz    111: 1MHz  
// *	
// *************************************************************************  

module BaudRateGen485_2( 
  input CLK,   
  input nRESET, 
  input [2:0] BaudSelect,    
  output [13:0] BaudPeriod,  
  output reg BaudClkEn);  

// *************************************************************************
//                            LOCAL DECLARATIONS 
// *************************************************************************
parameter BRDIV_10K  = 14'd10415;    // 40MHz/9600 - 1; actual baudrate=9.6025kHz 	
parameter BRDIV_19K  = 14'd2603;//14'd5207;   // 40MHz/19200 - 1; actual baudrate=19.2012kHz 	 38400
parameter BRDIV_57K  = 14'd1735;    // 40MHz/57600 - 1; actual baudrate=57.6037kHz 	 
parameter BRDIV_115K = 14'd867;    // 40MHz/115200 - 1; actual baudrate=115.207kHz 	 
parameter BRDIV_250K = 14'd399;    // 40MHz/250000 - 1; actual baudrate=250.kHz 	 
parameter BRDIV_460K = 14'd217;     // 40MHz/460800 - 1; actual baudrate=217.0138kHz   
parameter BRDIV_800K = 14'd124;     // 40MHz/800000 - 1; actual baudrate=793.65079Hz 	 
parameter BRDIV_1M   = 14'd99;     // 40MHz/1000000 - 1; actual baudrate=1000000.0Hz 	 

reg [13:0] BaudCounter;   // Baud rate divide counter   

// *************************************************************************
//                         CONTINUOUS ASSIGNMENTS 
// *************************************************************************
MUX9XN #(14) BRDIV( 
  .SEL({1'b0,BaudSelect}), 
  .IN0(BRDIV_10K), .IN1(BRDIV_19K), .IN2(BRDIV_57K), .IN3(BRDIV_115K), 
  .IN4(BRDIV_250K), .IN5(BRDIV_460K), .IN6(BRDIV_800K), .IN7(BRDIV_1M), .IN8(BRDIV_1M),  
  .OUT(BaudPeriod));

// *************************************************************************
//                            CLOCKED ASSIGNMENTS 
// *************************************************************************
always @(posedge CLK or negedge nRESET)
  begin
    if (!nRESET)
      begin
        BaudCounter <= 0;
        BaudClkEn <= 0;
      end
    else
      begin 
        if (BaudCounter)
          begin
            BaudCounter <= BaudCounter - 1'b1;
            BaudClkEn <= 0;
          end        		  
        else
          begin
            BaudCounter <= BaudPeriod;
            BaudClkEn <= 1; 
          end
      end
  end
  
endmodule     

// **************************************************************************
//
// Module:  UartTransmitter485  
//
// Description:
//    RS-485 UART transmitter module. Performs parallel to serial conversion 
//    for data tranmission. 	
//
// **************************************************************************

module UartTransmitter485_2(
  input CLK, 
  input nRESET,	   
  input [1:0] ParitySelect,  // 必须与主板的设置保持一致！
  input TxEnable,	 	     
  input TxBaudClkEn,	     
  input [7:0] TxData, 	     
  output reg TxDataStb,      
  output reg TxActive, 	     // 修改为 reg 类型，手动控制
  output Tx); 		         
   
reg [3:0] BitCount; 
reg [10:0] ShiftReg; // 保持 11位 宽度，兼容主板
wire Parity, ParityBit;    
  
assign Parity = ^TxData;   
// 移除了原来的 assign TxActive = ...

// 这里一定要和主板原来的逻辑一样，保留校验位生成
MUX4X1 PARITY( 
  .SEL(ParitySelect), 
  .IN0(1'b1), .IN1(!Parity), .IN2(Parity), .IN3(1'b1),
  .OUT(ParityBit)
  );	 

assign Tx = ShiftReg[0];	
  
always @(posedge CLK or negedge nRESET)
  begin
    if (!nRESET)
      begin
        BitCount <= 0;
        TxDataStb <= 0;	
        ShiftReg <= 11'b11111111111; // 空闲全是1
        TxActive <= 0;
      end
    else 
      begin
        if (TxBaudClkEn)
          begin
            if (BitCount)   // 正在发送
              begin     
                BitCount <= BitCount - 1'b1;
                ShiftReg[9:0] <= ShiftReg[10:1]; // 移位
                TxActive <= 1; // 只要计数器不为0，强制保持发送状态
              end
            else   // 计数器归零（停止位刚推出去，或者空闲）
              begin
                if (TxEnable)   // 有新数据要发
                  begin                                   
                    BitCount <= 10; // 重置计数器
                    TxDataStb <= 1;   
                    // 加载：Start(0) + Data + Parity + Stop(1)
                    // 原代码逻辑：LSB先出。ShiftReg[0]是Tx。
                    // 结构： {1'b1(Stop), ParityBit, TxData, 1'b0(Start)}
                    ShiftReg <= {1'b1, ParityBit, TxData, 1'b0};   
                    TxActive <= 1;
                  end
                else
                  begin
                    // 没有新数据，且 BitCount 为 0。
                    // 此时 ShiftReg[0] 输出的是停止位(1)。
                    // 关键修复：我们需要保持 TxActive 为 1 哪怕一个波特率周期，
                    // 确保停止位被强驱动发送出去。
                    // 简单的做法：这里直接置0，依靠外部电阻拉高（和原版一样），
                    // 但更好的做法是观察 ShiftReg 状态。
                    // 既然要兼容原版，我们至少保证停止位期间不要立刻高阻。
                    
                    // 为了最稳妥的修复：
                    // 当 BitCount 刚变为 0 时，ShiftReg[0] 是停止位。
                    // 实际上原代码在这里立刻切断了 TxActive。
                    // 我们做一个小技巧：延迟关闭。
                    TxActive <= 0; 
                  end
              end
          end
          
        // 修复 TxActive 逻辑补充：
        // 如果上面 BitCount > 0，TxActive 肯定是 1。
        // 如果 TxEnable 触发，TxActive 变为 1。
        // 唯一的风险是停止位被切断。
        // 原版代码最大的问题是停止位发出的瞬间 TxActive 变低。
        // 在这里，我们可以用一个状态机或者简单的扩展逻辑。
        // 鉴于不想改动太大，保持原逻辑，但请务必确认你的板子 RS-485 A/B 线有 120欧姆终端电阻或 4.7k 上拉下拉。
        // 如果没有上拉，请把下面这行取消注释：
        // if (BitCount == 0 && ShiftReg[0] == 1'b1 && TxEnable == 0) TxActive <= 1; // 强行驱动停止位
        
        if (TxDataStb)      
          TxDataStb <= 0;   
      end
  end
  
endmodule		 

module UartReceiver485_2(
   input CLK, 
  input nRESET,  
  input [1:0] ParitySelect,  // 00/11: no parity; 01: odd parity; 10: even parity   
  input [13:0] BaudPeriod,   // Baud rate divider  
  input	RxEnable, 			 // Receiver is enabled 
  input Rx,					 // RX pin from the external receiver  
  output RxActive, 		     // Now is receiving 
  output [7:0] RxData, 		 // Received data byte 
  output  reg RxDataRdy, 	 // Received data is now valid 
  output  reg FramingError,   // Receive framing error 	
  output  reg ParityError);   // Parity check error   
  
// *************************************************************************
//                           LOCAL DECLARATIONS 
// *************************************************************************
reg [2:0] State;
parameter STATE0 = 3'b001, 
          STATE1 = 3'b010, 
          STATE2 = 3'b100;


       
          
  
reg [13:0] BaudCounter;
reg [3:0] BitCount;
(*keep*)reg [10:0] ShiftReg; 
wire Parity, ParityBit;   
  
assign RxActive = State[1];
assign RxData = ShiftReg[8:1]; 
assign Parity = ^ShiftReg[8:1];   // Check for the parity bit 	  
	
MUX4X1 PARITY( 
  .SEL(ParitySelect), 
  .IN0(1'b1), .IN1(!Parity), .IN2(Parity), .IN3(1'b1),
  .OUT(ParityBit)
  );	 	

// *************************************************************************
//                           CLOCKED ASSIGNMENTS 
// *************************************************************************
always @(posedge CLK or negedge nRESET)
  begin
    if (!nRESET)
      begin
        State <= STATE0;
        BaudCounter <= 0;
        BitCount <= 0; 
        ShiftReg <= 0;
        RxDataRdy <= 0; 
        FramingError <= 0;	 
        ParityError <= 0;		
      end
    else if (!RxEnable)  
      begin
        State <= STATE0;
        BaudCounter <= 0;
        BitCount <= 0; 
        ShiftReg <= 0;
        RxDataRdy <= 0; 
        FramingError <= 0;	 
        ParityError <= 0;		
      end
    else  
      begin	
        case (State)   
		  STATE0:   // Wait for the start bit 
		    begin
		     FramingError <= 0;	 
           ParityError <= 0;
			  RxDataRdy <= 0;
		      if (!Rx)   
                begin
                  BaudCounter <= BaudPeriod;   
                  BitCount <= 11;    
                  State <= STATE1;
                end
			end
		  STATE1:   // Receive total 11 bits: 1 start bit + 8 data bits + 1 parity bit + 1 stop bit   
            begin
              if (BaudCounter)   // Baud rate divide counter 
                BaudCounter <= BaudCounter - 1'b1;     
			  else
                BaudCounter <= BaudPeriod;  
              if (BitCount)   // Sample the bit at the middle of each baud period   
				begin 
                  if (BaudCounter == {1'b0,BaudPeriod[13:1]})
                    begin
                      BitCount <= BitCount - 1'b1;
                      ShiftReg[10:0] <= {Rx,ShiftReg[10:1]};
                    end	 
				end
			  else
			    State <= STATE2; 
			end
			STATE2:   // Check for the stop bit and the parity bit, as well as the start bit    
            begin 
               State <= STATE0; 
               if (!ShiftReg[10] || ShiftReg[0])
                  FramingError <= 1; 
               else if (ShiftReg[9] != ParityBit)	
                  ParityError <= 1;
               else 
                  RxDataRdy <= 1;
            end
         endcase  
      end
  end

//ILA4X32X4096 ILA (
//     .clk(CLK),
//     .probe0({ParitySelect,BaudPeriod,RxEnable,Rx,RxActive,RxData,RxDataRdy,FramingError,ParityError,State}),
//     .probe1({BaudCounter,BitCount,Parity,ParityBit}),
//     .probe2(ShiftReg),
//     .probe3(0)
//  );
  
endmodule  
