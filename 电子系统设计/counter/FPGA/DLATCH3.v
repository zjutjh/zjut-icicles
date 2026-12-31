module DLATCH3(CLK, D, Q);
input CLK;
input [2:0] D;
output reg [2:0] Q;

always@(CLK or D)
begin
  if(CLK == 0)
    Q <= D;
end
endmodule