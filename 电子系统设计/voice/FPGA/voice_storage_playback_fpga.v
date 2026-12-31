module voice_storage_playback_fpga(
    KEYCLK,
    KEY0,
    KEY1,
    KEY2,
    KEY3,
    KEYCS,
    NOE,
    KAV,
    D
);

input KEYCLK;
input KEY0, KEY1, KEY2, KEY3;
input KEYCS, NOE;
output KAV;
inout [1:0] D;

wire c0;
wire c1;
wire ka;
wire [1:0] key_code;
wire [1:0] latched_code;
wire ts_en;

ENCODER u_encoder(
    .I0(KEY0),
    .I1(KEY1),
    .I2(KEY2),
    .I3(KEY3),
    .Y0(c0),
    .Y1(c1),
    .KA(ka)
);

DEBOUNCER u_debouncer(
    .CLK(KEYCLK),
    .KIN(ka),
    .KOUT(KAV)
);

assign key_code = {c1, c0};

REG2 u_reg2(
    .CLK(KAV),
    .D(key_code),
    .Q(latched_code)
);

OR2_USER u_or2(
    .A(KEYCS),
    .B(NOE),
    .Y(ts_en)
);

TS2 u_ts2(
    .EN(ts_en),
    .DI(latched_code),
    .DQ(D)
);

endmodule

