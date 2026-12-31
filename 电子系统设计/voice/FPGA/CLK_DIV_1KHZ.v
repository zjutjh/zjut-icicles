module CLK_DIV_1KHZ(CLK_IN, RST_N, CLK_1KHZ);

parameter INPUT_HZ = 25000000;
parameter OUTPUT_HZ = 1000;
parameter HALF_COUNT = INPUT_HZ / (OUTPUT_HZ * 2);

input CLK_IN;
input RST_N;
output reg CLK_1KHZ;

reg [31:0] cnt;

/*
 * ??????????? KEYCLK??? 25 MHz ????????? 1 kHz?
 * INPUT_HZ ????????? PLL ???????
 */
always @(posedge CLK_IN or negedge RST_N)
begin
    if (RST_N == 1'b0)
    begin
        cnt <= 32'd0;
        CLK_1KHZ <= 1'b0;
    end
    else if (cnt == HALF_COUNT - 1)
    begin
        cnt <= 32'd0;
        CLK_1KHZ <= ~CLK_1KHZ;
    end
    else
    begin
        cnt <= cnt + 1'b1;
    end
end

endmodule
