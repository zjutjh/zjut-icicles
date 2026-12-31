module CNT32(CLK, CLR, EN, Q);
input CLK, CLR, EN;
output[31:0] Q;
reg[31:0] Q;

always @(posedge CLK or posedge CLR)
begin
  if(CLR)
    Q <= 32'b0;
  else if(EN)
  begin
    Q <= Q + 32'b1;
  end
end
endmodule