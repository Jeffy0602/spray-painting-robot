module PowerOnReset_Self(
  input  CLK, 
  output reg nPORESET
  );  
reg [2:0] PoResetCounter ;          
// Power-on reset generation
always @(posedge CLK)
  begin
    if (PoResetCounter == 3'h7)
		
      nPORESET <= 1;
    else
      begin
        nPORESET <= 0;
        PoResetCounter <= PoResetCounter+1'b1;
      end
  end   
  
endmodule