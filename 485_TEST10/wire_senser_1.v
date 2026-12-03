`timescale 1 ns / 1 ps
// *******************************************************************************************
//
// Module:    wire_senser_1      
// 
// Author:    HUYUAN
// Created:   Dec 13, 2019
//
// Description:
//    RS-485 multipoint UART module, designed for full-duplex applications. According to the 
//    setup of "BAUDSELECT", eight different baud rates can be chosen as follows:  
// 	  000: 9600Hz   001: 19200Hz   010: 57600Hz   011: 115200Hz   
// 	  100: 250kHz   101: 500kHz    110: 800kHz    111: 1MHz  
//
// *******************************************************************************************     
module wire_senser_1(
  input CLK,    
  input nRESET, FaultClear,    
  input [2:0] BAUDSELECT,  
  input [1:0] PARITYSELECT,    // 00/11: no parity; 01: odd parity; 10: even parity 
  input RXD, 				   // RX pin from external receiver out  
  output TXD, 				   // TX pin to external driver in 	  
  output reg TXENABLE,         // RS-485 transmitter tri-state control (positive logic)  
  

// Internal interface to host register bus 	
  input ENABLE,                // UART enable control 	
  output reg CommFault, ResponFault,
  output reg [31:0] FixRxdDB); 	   // End of transfer   
// *******************************************************************************************
//                                    LOCAL DECLARATIONS 
// *******************************************************************************************
reg [7:0] State;
reg RxEnable, TxEnable;   // Internal transmit control 
reg [7:0] TxData;
wire [13:0] BaudPeriod; 
wire BaudClkEn;
wire FramingError, ParityError;
wire RxActive, TxActive;
wire RxFilt, RxDataRdy, TxDataStb;
wire [7:0] RxData;	
 reg [31:0] FixRxdDB;	

reg [4:0] WordCount, WordCounter;
reg [1:0] AxisId; 							
reg [7:0] RegAddr; 
reg [15:0] IRegData; 
reg [15:0] CRC, TimeCounter;

reg [7:0] BYTECOUNT, ErrorBuff;

reg [31:0]ErrorCounter;
reg [3:0] ResponCounter;
reg [7:0] Frame1,Frame2,Frame3;
reg [7:0] MacID,AbnorDATA,CmdDATA;
reg [7:0] RxdCnt;
reg [31:0] RXDDATA;
// *******************************************************************************************
//                                  CONTINUOUS ASSIGNMENTS 
// *******************************************************************************************		 
 

// Digital filter, 1.28us  
DFilterN #(7,1) RX_FILTER(.CLK(CLK), .nRESET(nRESET), .SigIn(RXD), .SigFilt(RxFilt));	

BaudRateGen485 BAUDRATEGEN(
  .CLK(CLK), .nRESET(nRESET),
  .BaudSelect(BAUDSELECT), 
  .BaudPeriod(BaudPeriod), .BaudClkEn(BaudClkEn));
  
UartTransmitter485 TRANSMITTER(
  .CLK(CLK), .nRESET(nRESET), 	  
  .ParitySelect(PARITYSELECT), 
  .TxEnable(TxEnable), .TxBaudClkEn(BaudClkEn),
  .TxData(TxData), .TxDataStb(TxDataStb),
  .Tx(TXD), .TxActive(TxActive));	
  
UartReceiver485 RECEIVER(
  .CLK(CLK), .nRESET(nRESET),  
  .ParitySelect(PARITYSELECT), 
  .RxEnable(RxEnable), .BaudPeriod(BaudPeriod), 
  .Rx(RxFilt), .RxActive(RxActive),
  .RxData(RxData), .RxDataRdy(RxDataRdy), 
  .FramingError(FramingError), .ParityError(ParityError)); 
  
assign BYTE = TxEnable ? TxData : RxData; 

  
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
         WordCount <= 0;
         WordCounter <= 0;
         AxisId <= 0;
         RegAddr <= 0;
         IRegData <= 0;
         RXDDATA <= 0;
         BYTECOUNT <= 0;
         ErrorBuff <= 0;
         TimeCounter <= 0;
         ErrorCounter <= 0;
         CommFault <= 0;
         ResponCounter <= 0;
         ResponFault <= 0;
         FixRxdDB <= 0;

         MacID <= 0;
         AbnorDATA <= 0;
         CmdDATA <= 0;
         RxdCnt <= 0;
       
      end
   else if (!ENABLE)
      begin
         State <= 0;
         RxEnable <= 0; 
         TXENABLE <= 0;
         TxEnable <= 0;
         TxData <= 0;
         
        
         WordCount <= 0;
         WordCounter <= 0;
         AxisId <= 0;
         RegAddr <= 0;
         IRegData <= 0;
        
         RXDDATA <= 0;
         BYTECOUNT <= 0;
         ErrorBuff <= 0;
         TimeCounter <= 0;
         ErrorCounter <= 0;
         CommFault <= 0;
         ResponCounter <= 0;
         ResponFault <= 0;
         FixRxdDB <= 0;

         MacID <= 0;
         AbnorDATA <= 0;
         CmdDATA <= 0;
         RxdCnt <= 0;

      end
   else 
      begin

    
         if (FramingError || ParityError)   // Check for receive error   
            begin
               ErrorCounter <= ErrorCounter + 1'b1;
               RxEnable <= 0;     // If error occurs, stop receiving and reset the receiver   
               TxEnable <= 0;
               TXENABLE <= 0; 
               CRC <= 16'hFFFF;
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
         8'd0:
            begin
               RxEnable <= 0;
               TxEnable <= 0;
               RxdCnt <= 0;
               RXDDATA <= 0;
               if (BaudClkEn)   // Wait for the second BaudClkEn to arrive 
                  begin
                     if (TimeCounter == 16'd100)
                        begin
                           TimeCounter <= 0;
                           State <= 8'd1;
                        end
                     else
                        begin
                           TimeCounter <= TimeCounter + 1'b1;
                        end  
                  end
            end
         8'd1:   // Wait for the bus idle time, which is equal to the length of 1 data frame   
            begin
               RxEnable <= 0;
               TxEnable <= 0;
               RxdCnt <= 0;
               RXDDATA <= 0;
               if (BaudClkEn)   // Wait for the second BaudClkEn to arrive 
                  begin
                     TXENABLE <= 1; 
                     TimeCounter <= 0;
                     State <= 8'd2; 
                  end
            end	  
         8'd2:   // Send  0x01
            begin
               TxEnable <= 1;
               TxData <= 8'h01; 
               if (TxDataStb)   // The second BaudClkEn has just arrived   
                  begin
                     State <= 8'd3;    
                  end
            end                  
         8'd3:   // Send  0x06
            begin
               TxData <= 8'h06;
               if (TxDataStb)  
                  begin
                     State <= 8'd4;    
                  end
            end      
         8'd4:   // Send  0x00
            begin
               TxData <= 8'h00;
               if (TxDataStb)  
                  begin
                     State <= 8'd5;    
                  end
            end
         8'd5:   // Send 0x08
            begin
               TxData <= 8'h08;
               if (TxDataStb)  
                  begin
                     State <= 8'd6;    
                  end
            end
         8'd6:   // Send 0x00
            begin
               TxData <= 8'h00;
               if (TxDataStb)  
                  begin
                     State <= 8'd7;    
                  end
            end      
         8'd7:   // Send 0x01
            begin
               TxData <= 8'h01;
               if (TxDataStb)  
                  begin
                     State <= 8'd8;    
                  end
            end    
         8'd8:   // Send 0xC9
            begin  
               TxData <= 8'hC9;
               if (TxDataStb)    
                  State <= 8'd9;
            end
         8'd9:   // Send 0xC8
            begin
               TxData <= 8'hC8;
               if (TxDataStb) 
               	  TxEnable <= 0;   
               if (!TxEnable && !TxActive) 
                  begin           
                     State <= 8'd10;
                  end
            end       
         8'd10:  //上电清零完成，等待总线空闲后，发送问询帧
         	begin
                RxEnable <= 0;
                TxEnable <= 0;
                RxdCnt <= 0;
                RXDDATA <= 0;
            	if (BaudClkEn)  
                  begin
                     if (TimeCounter == 16'd100)
                        begin
                           TimeCounter <= 0;
                           State <= 8'd11;
                        end
                     else
                        begin
                           TimeCounter <= TimeCounter + 1'b1;
                        end  
                  end
            end	      
         8'd11:   // Wait for the bus idle time, which is equal to the length of 1 data frame   
            begin
               RxEnable <= 0;
               TxEnable <= 0;
               RxdCnt <= 0;
               RXDDATA <= 0;
               if (BaudClkEn)   // Wait for the second BaudClkEn to arrive 
                  begin
                     TXENABLE <= 1; 
                     TimeCounter <= 0;
                     State <= 8'd12; 
                  end
            end	       
         8'd12:   // Send  0x01
            begin
               TxEnable <= 1;
               TxData <= 8'h01; 
               if (TxDataStb)   // The second BaudClkEn has just arrived   
                  begin
                     State <= 8'd13;    
                  end
            end                     
         8'd13:   // Send  0x03
            begin
               TxData <= 8'h03;
               if (TxDataStb)    
                  State <= 8'd14;
            end 
         8'd14:   // Send  0x00
            begin
               TxData <= 8'h00;
               if (TxDataStb)    
                  State <= 8'd15;
            end 
         8'd15:   // Send  0x00
            begin
               TxData <= 8'h00;
               if (TxDataStb)    
                  State <= 8'd16;
            end 
         8'd16:   // Send  0x00
            begin
               TxData <= 8'h00;
               if (TxDataStb)    
                  State <= 8'd17;
            end 
         8'd17:   // Send  0x02
            begin
               TxData <= 8'h02;
               if (TxDataStb)    
                  State <= 8'd18;
            end 
         8'd18:   // Send  0xC4
            begin
               TxData <= 8'hC4;
               if (TxDataStb)    
                  State <= 8'd19;
            end 
         8'd19:   // Send  0x0B
            begin
               TxData <= 8'h0B;
               if (TxDataStb)    
                  TxEnable <= 0;
               if (!TxEnable && !TxActive) 
                  begin           
                     State <= 8'd100;
                  end
            end    
         8'd100:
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
                              TXENABLE <= 0;
                        end
                  end
            end                
         8'd101:   // Receiving  0x01              
            begin	  
               if (RxDataRdy)
                  begin
                     TimeCounter <= 0;
                     Frame1 <= RxData;
                     ResponCounter <= 0;
                     State <= 8'd102;
                  end
               else if (BaudClkEn)
                  begin
                     if (TimeCounter == 16'd1000)
                        begin
                           TimeCounter <= 0;
                           State <= 8'd10;
                           if (ResponCounter == 4'd2)
                              ResponFault <= 1'b1;
                           else   
                              ResponCounter <= ResponCounter + 1'b1;
                        end
                     else
                        TimeCounter <= TimeCounter + 1'b1;
                  end
            end 
         8'd102:   // Receive 0x03
            begin     
               if (RxDataRdy)
                  begin
                     TimeCounter <= 0;
                     Frame2 <= RxData;
                     State <= 8'd103;
                  end
               else if (BaudClkEn)
                  begin
                     if (TimeCounter == 16'd30)
                        begin
                           TimeCounter <= 0;
                           State <= 8'd10;
                        end
                     else
                        TimeCounter <= TimeCounter + 1'b1;
                  end   
             end
         8'd103:   // Receive 0x04
             begin
                if (RxDataRdy)
                   begin
                      TimeCounter <= 0;
                      Frame3 <= RxData;
                      State <= 8'd104;
                   end
                else if (BaudClkEn)
                   begin
                      if (TimeCounter == 16'd30)
                         begin
                            TimeCounter <= 0;
                            State <= 8'd10;
                         end
                      else
                         TimeCounter <= TimeCounter + 1'b1;
                   end   
             end      
         8'd104:   // Receive RXDDATA
            begin     
               if (RxDataRdy)
                  begin
                     TimeCounter <= 0;
                     RXDDATA[7:0] <= RxData;
                     RxdCnt <= RxdCnt + 1'b1;                    
                     State <= 8'd105;
                  end
               else if (BaudClkEn)
                  begin
                     if (TimeCounter == 16'd30)
                        begin
                           TimeCounter <= 0;
                           State <= 8'd10;
                        end
                     else
                        TimeCounter <= TimeCounter + 1'b1;
                  end   
            end
         8'd105:   // CHECK
            begin
               if (RxdCnt == 8'd4)
                  begin
                     RxdCnt <= 0;
                     State <= 8'd106;
                  end
               else
                  begin
                     RXDDATA <= RXDDATA << 8;
                     State <= 8'd104;
                  end
            end              					
         8'd106:   // Update host register for write command   
            begin
               RxEnable <= 0;
               if (BaudClkEn)
                  begin
                     if (TimeCounter == 16'd4)
                        begin
                           TimeCounter <= 0;
                           State <= 8'd11;
                           if ((Frame1 == 8'h01)&&(Frame2 == 8'h03)&&(Frame3 == 8'h04))
                              begin
                                 FixRxdDB <= RXDDATA;
                                 ResponFault <= 0;
                                 ResponCounter <= 0;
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
