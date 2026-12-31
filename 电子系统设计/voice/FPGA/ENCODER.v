module ENCODER(I0, I1, I2, I3, Y0, Y1, KA);

input I0, I1, I2, I3;
output Y0, Y1, KA;

/*
 * ??????????????????
 * ?????????????
 *   KEY0 -> 2'b00?KEY1 -> 2'b01?KEY2 -> 2'b10?KEY3 -> 2'b11?
 * ???????? KEY0?KEY1?KEY2?KEY3 ??????
 */
reg [1:0] code;

always @(*)
begin
    if (I0 == 1'b0)
        code = 2'b00;
    else if (I1 == 1'b0)
        code = 2'b01;
    else if (I2 == 1'b0)
        code = 2'b10;
    else if (I3 == 1'b0)
        code = 2'b11;
    else
        code = 2'b00;
end

assign Y0 = code[0];
assign Y1 = code[1];
assign KA = I0 & I1 & I2 & I3;

endmodule
