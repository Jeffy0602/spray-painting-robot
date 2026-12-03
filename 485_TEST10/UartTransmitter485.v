// **************************************************************************
//
// Module:  UartTransmitter485  
//
// Description:
//    RS-485 UART transmitter module. Performs parallel to serial conversion 
//    for data tranmission. 	
//
// **************************************************************************

module UartTransmitter485(
  input CLK, 
  input nRESET,	   
  input [1:0] ParitySelect,  // 00/11: no parity; 01: odd parity; 10: even parity    
  input TxEnable,	 	     // Transmitted data ready 
  input TxBaudClkEn,	     // Baud rate clock enable
  input [7:0] TxData, 	     // Data that will be transmitted 
  output reg TxDataStb,      // Transmitted data read strobe
  output TxActive, 	         // Now is transmitting  
  output Tx); 		         // TX pin to the external driver 
   

// *************************************************************************
//                           LOCAL DECLARATIONS 
// *************************************************************************  
reg [3:0] BitCount; 
reg [10:0] ShiftReg;
wire Parity, ParityBit;    
  
// *************************************************************************
//                         CONTINUOUS ASSIGNMENTS 
// *************************************************************************  
assign Parity = ^TxData;   // Parity = TxData[0] + TxData[1] + ... + TxData[7]	 
assign TxActive = BitCount != 0;
assign Tx = ShiftReg[0];	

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
        BitCount <= 0;
        TxDataStb <= 0;	
        ShiftReg <= 11'b00000000001;
      end
    else 
      begin
        if (TxBaudClkEn)
          begin
            if (BitCount)   // Shift in progress 
              begin     
                BitCount <= BitCount - 1'b1;
                ShiftReg[9:0] <= ShiftReg[10:1];    
              end
            else   // If transmitter is idle 
              begin
                if (TxEnable)   // If more data available
                  begin                                   
                    BitCount <= 10;
                    TxDataStb <= 1;   // Data has been loaded  
                    ShiftReg <= {1'b1,ParityBit,TxData,1'b0};   // Load start bit, data byte, parity bit and stop bit 
                  end
              end
          end
        if (TxDataStb)      // Clear read strobe after 1 clock cycle
          TxDataStb <= 0;   
      end
  end
  
endmodule		

module UartReceiver485(
  input CLK, 
  input nRESET,  
  input [1:0] ParitySelect,  // 00/11: no parity; 01: odd parity; 10: even parity   
  input [13:0] BaudPeriod,   // Baud rate divider  
  input	RxEnable, 			 // Receiver is enabled 
  input Rx,					 // RX pin from the external receiver  
  output RxActive, 		     // Now is receiving 
  output [7:0] RxData, 		 // Received data byte 
  output reg RxDataRdy, 	 // Received data is now valid 
  output reg FramingError,   // Receive framing error 	
  output reg ParityError);   // Parity check error   
  
// *************************************************************************
//                           LOCAL DECLARATIONS 
// *************************************************************************

(*keep*)reg FramingError,ParityError;
(*keep*)reg [2:0] State;
parameter STATE0 = 3'b001, 
          STATE1 = 3'b010, 
          STATE2 = 3'b100;
  
reg [13:0] BaudCounter;
reg [3:0] BitCount;
reg [9:0] ShiftReg; 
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
                  BitCount <= 10;    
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
                      ShiftReg[9:0] <= {Rx,ShiftReg[9:1]};
                    end	 
				end
			  else
			    State <= STATE2; 
			end
			STATE2:   // Check for the stop bit and the parity bit, as well as the start bit    
            begin 
               State <= STATE0; 
               if (!ShiftReg[9] || ShiftReg[0])
                  FramingError <= 1;   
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

module MUX4X1( 
  input [1:0] SEL, 
  input IN0, 
  input IN1,
  input IN2, 
  input IN3, 
  output reg OUT); 

always @* 
  begin
    case (SEL)
      2'b00: OUT = IN0;
      2'b01: OUT = IN1;
      2'b10: OUT = IN2;  
      2'b11: OUT = IN3;  
	  default: OUT = 0;
    endcase
  end
    
endmodule

module DFilterN #(parameter N = 4, INITVAL = 0)(
  input CLK,
  input nRESET, 
  input SigIn, 			 // Unfiltered signal in 
  output reg SigFilt);   // Filtered signal out  

reg [N:0] Counter;   // Filter counter 

always @(posedge CLK or negedge nRESET)
  begin
    if (!nRESET)                        
      begin
        Counter <= 0;
        SigFilt <= INITVAL[0];
      end
    else                              
      begin
        if (SigFilt == SigIn)   // Waiting for input signal change 
          Counter <= 0;
        else if (!Counter[N])   // Counter has not yet overflowed 
          Counter <= Counter + 1'b1;
        else                    // Execute state change 
          begin
            Counter <= 0;
            SigFilt <= SigIn;
          end
      end    
  end                         

endmodule