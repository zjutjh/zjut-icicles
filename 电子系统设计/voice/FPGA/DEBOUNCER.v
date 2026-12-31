module DEBOUNCER(CLK, KIN, KOUT);
input CLK, KIN;
output KOUT;

reg [4:0] Q;

always @(posedge CLK)
begin
    if (KIN == 1)
    begin
        Q <= 5'b00000;
    end
    else if (Q == 16)
    begin
        Q <= 5'b10000;
    end
    else
    begin
        Q <= Q + 1'b1;
    end
end

assign KOUT = ~Q[4];

endmodule