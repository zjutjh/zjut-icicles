module CNT_HIGH(
    input  wire CLK0,       // 标准时钟，和 N0 计数器用同一个
    input  wire CLR,        // 清零信号
    input  wire GATE_SYNC,  // 实际闸门
    input  wire FIN,        // 被测方波
    output reg  [31:0] Q    // 高电平时间计数 Nh
);

always @(posedge CLK0 or posedge CLR)
begin
    if (CLR)
        Q <= 32'd0;
    else if (GATE_SYNC && FIN)
        Q <= Q + 32'd1;
end

endmodule