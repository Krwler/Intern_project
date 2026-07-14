module motor_register(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [15:0] reg_addr_i,
    output reg  [15:0] reg_read_data_o,

    input  wire        reg_write_en_i,
    input  wire [15:0] reg_write_addr_i,
    input  wire [15:0] reg_write_data_i
);

reg [15:0] reg_00;
reg [15:0] reg_01;
reg [15:0] reg_02;
reg [15:0] reg_03;
reg [15:0] reg_04;
reg [15:0] reg_05;
reg [15:0] reg_06;
reg [15:0] reg_07;
reg [15:0] reg_08;
reg [15:0] reg_09;
reg [15:0] reg_0A;
reg [15:0] reg_0B;
reg [15:0] reg_0C;
reg [15:0] reg_0D;
reg [15:0] reg_0E;
reg [15:0] reg_0F;
reg [15:0] reg_10;
reg [15:0] reg_11;
reg [15:0] reg_12;
reg [15:0] reg_13;
reg [15:0] reg_14;
reg [15:0] reg_15;
reg [15:0] reg_16;
reg [15:0] reg_17;

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        reg_00 <= 16'h1234;
        reg_01 <= 16'h5678;
        reg_02 <= 16'h9ABC;
        reg_03 <= 16'hDEF0;
        reg_04 <= 16'h0004;
        reg_05 <= 16'h0005;
        reg_06 <= 16'h0006;
        reg_07 <= 16'h0007;
        reg_08 <= 16'h0008;
        reg_09 <= 16'h0009;
        reg_0A <= 16'h000A;
        reg_0B <= 16'h000B;
        reg_0C <= 16'h000C;
        reg_0D <= 16'h000D;
        reg_0E <= 16'h000E;
        reg_0F <= 16'h000F;
        reg_10 <= 16'h0010;
        reg_11 <= 16'h0011;
        reg_12 <= 16'h0012;
        reg_13 <= 16'h0013;
        reg_14 <= 16'h0014;
        reg_15 <= 16'h0015;
        reg_16 <= 16'h0016;
        reg_17 <= 16'h0017;
    end
    else if(reg_write_en_i) begin
    case(reg_write_addr_i)
        16'h0000: reg_00 <= reg_write_data_i;

        16'h0002: reg_02 <= reg_write_data_i;
        16'h0003: reg_03 <= reg_write_data_i;
        16'h0004: reg_04 <= reg_write_data_i;
        16'h0005: reg_05 <= reg_write_data_i;
        16'h0006: reg_06 <= reg_write_data_i;
        16'h0007: reg_07 <= reg_write_data_i;
        16'h0008: reg_08 <= reg_write_data_i;
        16'h0009: reg_09 <= reg_write_data_i;
        16'h000A: reg_0A <= reg_write_data_i;
        16'h000B: reg_0B <= reg_write_data_i;
        16'h000C: reg_0C <= reg_write_data_i;
        16'h000D: reg_0D <= reg_write_data_i;
        16'h000E: reg_0E <= reg_write_data_i;
        16'h000F: reg_0F <= reg_write_data_i;
        16'h0010: reg_10 <= reg_write_data_i;
        16'h0011: reg_11 <= reg_write_data_i;

        16'h0016: reg_16 <= reg_write_data_i;

        default: begin
        end
    endcase

    end
end

always @(*) begin
    case(reg_addr_i)
        16'h0000: reg_read_data_o = reg_00;
        16'h0001: reg_read_data_o = reg_01;
        16'h0002: reg_read_data_o = reg_02;
        16'h0003: reg_read_data_o = reg_03;
        16'h0004: reg_read_data_o = reg_04;
        16'h0005: reg_read_data_o = reg_05;
        16'h0006: reg_read_data_o = reg_06;
        16'h0007: reg_read_data_o = reg_07;
        16'h0008: reg_read_data_o = reg_08;
        16'h0009: reg_read_data_o = reg_09;
        16'h000A: reg_read_data_o = reg_0A;
        16'h000B: reg_read_data_o = reg_0B;
        16'h000C: reg_read_data_o = reg_0C;
        16'h000D: reg_read_data_o = reg_0D;
        16'h000E: reg_read_data_o = reg_0E;
        16'h000F: reg_read_data_o = reg_0F;
        16'h0010: reg_read_data_o = reg_10;
        16'h0011: reg_read_data_o = reg_11;
        16'h0012: reg_read_data_o = reg_12;
        16'h0013: reg_read_data_o = reg_13;
        16'h0014: reg_read_data_o = reg_14;
        16'h0015: reg_read_data_o = reg_15;
        16'h0016: reg_read_data_o = reg_16;
        16'h0017: reg_read_data_o = reg_17;
        default:   reg_read_data_o = 16'h0000;
    endcase
end

endmodule