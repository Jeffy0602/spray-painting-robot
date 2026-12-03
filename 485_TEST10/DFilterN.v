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