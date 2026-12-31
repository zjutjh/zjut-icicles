module DFFA(
    input  wire clk_fin,
    input  wire clr,
    input  wire gate,
    output reg  gate_sync
);

always @(posedge clk_fin or posedge clr) begin
    if (clr)
        gate_sync <= 1'b0;
    else
        gate_sync <= gate;
end

endmodule