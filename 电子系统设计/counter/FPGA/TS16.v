module TS16(EN, DI, DO);
input EN;
input [15:0] DI;
output reg [15:0] DO;

always@(EN, DI)
begin
  if(EN == 0)
    DO[15:0] <= DI[15:0];
  else
    DO[15:0] <= 16'bzzzzzzzzzzzzzzzz;
end
endmodule