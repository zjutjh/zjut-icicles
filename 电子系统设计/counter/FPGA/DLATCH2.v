module DLATCH2(CLK, D, Q);
input CLK;
input [1:0] D;
output reg [1:0] Q;

always@(CLK or D)
begin
  if(CLK == 0)
    Q <= D;
end
endmodule