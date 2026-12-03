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

module BaudRateGen485( 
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



module MUX9XN #(parameter N = 16)( 
  input [3:0] SEL, 
  input [N-1:0] IN0,
  input [N-1:0] IN1, 
  input [N-1:0] IN2, 
  input [N-1:0] IN3, 
  input [N-1:0] IN4,
  input [N-1:0] IN5, 
  input [N-1:0] IN6, 
  input [N-1:0] IN7, 
  input [N-1:0] IN8, 
  output reg [N-1:0] OUT);

always @* 
  begin
    case (SEL)
      4'b0000: OUT = IN0;
      4'b0001: OUT = IN1;
      4'b0010: OUT = IN2;  
      4'b0011: OUT = IN3;  
      4'b0100: OUT = IN4;
      4'b0101: OUT = IN5;
      4'b0110: OUT = IN6;  
      4'b0111: OUT = IN7;  
      4'b1000: OUT = IN8;
	  default: OUT = 0;
    endcase
  end
    
endmodule
