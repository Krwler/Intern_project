module motor_register(
    input wire clk,
    input wire rst_n,

    input wire [15:0] reg_addr_i,
    output reg [15:0] reg_read_data_o,

    input wire reg_write_en_i,
    input wire [15:0] reg_write_addr_i,
    input wire [15:0] reg_write_data_i,

    input wire model_update_i,
    input wire state_snapshot_i,
    input wire signed [31:0] model_current_i,
    input wire signed [31:0] model_speed_i,

    output wire [15:0] ctrl_o,
    output wire signed [31:0] r_o,
    output wire signed [31:0] l_o,
    output wire signed [31:0] j_o,
    output wire signed [31:0] b_o,
    output wire signed [31:0] kt_o,
    output wire signed [31:0] ke_o,
    output wire signed [31:0] va_o,
    output wire signed [31:0] tl_o,
    output wire [15:0] dt_cycles_o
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

reg [15:0] snapshot_12;
reg [15:0] snapshot_13;
reg [15:0] snapshot_14;
reg [15:0] snapshot_15;

assign ctrl_o = reg_00;

assign r_o = {reg_02, reg_03};
assign l_o = {reg_04, reg_05};
assign j_o = {reg_06, reg_07};
assign b_o = {reg_08, reg_09};
assign kt_o = {reg_0A, reg_0B};
assign ke_o = {reg_0C, reg_0D};
assign va_o = {reg_0E, reg_0F};
assign tl_o = {reg_10, reg_11};

assign dt_cycles_o = reg_16;

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        reg_00 <= 16'h0000;
        reg_01 <= 16'h0000;

        reg_02 <= 16'h0002;
        reg_03 <= 16'h0000;

        reg_04 <= 16'h0000;
        reg_05 <= 16'h028F;

        reg_06 <= 16'h0000;
        reg_07 <= 16'h028F;

        reg_08 <= 16'h0000;
        reg_09 <= 16'h199A;

        reg_0A <= 16'h0000;
        reg_0B <= 16'h199A;

        reg_0C <= 16'h0000;
        reg_0D <= 16'h199A;

        reg_0E <= 16'h0000;
        reg_0F <= 16'h0000;

        reg_10 <= 16'h0000;
        reg_11 <= 16'h0000;

        reg_12 <= 16'h0000;
        reg_13 <= 16'h0000;
        reg_14 <= 16'h0000;
        reg_15 <= 16'h0000;

        snapshot_12 <= 16'h0000;
        snapshot_13 <= 16'h0000;
        snapshot_14 <= 16'h0000;
        snapshot_15 <= 16'h0000;

        reg_16 <= 16'd250;
        reg_17 <= 16'h0000;
    end else begin
        if(model_update_i) begin
            reg_12 <= model_current_i[31:16];
            reg_13 <= model_current_i[15:0];
            reg_14 <= model_speed_i[31:16];
            reg_15 <= model_speed_i[15:0];
        end

        if(state_snapshot_i) begin
            snapshot_12 <= model_current_i[31:16];
            snapshot_13 <= model_current_i[15:0];
            snapshot_14 <= model_speed_i[31:16];
            snapshot_15 <= model_speed_i[15:0];
        end

        if(reg_write_en_i) begin
            case(reg_write_addr_i)
                16'h0000: begin
                    reg_00 <= reg_write_data_i;

                    if(reg_write_data_i[1]) begin
                        reg_12 <= 16'h0000;
                        reg_13 <= 16'h0000;
                        reg_14 <= 16'h0000;
                        reg_15 <= 16'h0000;

                        snapshot_12 <= 16'h0000;
                        snapshot_13 <= 16'h0000;
                        snapshot_14 <= 16'h0000;
                        snapshot_15 <= 16'h0000;
                    end
                end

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

        16'h0012: reg_read_data_o = snapshot_12;
        16'h0013: reg_read_data_o = snapshot_13;
        16'h0014: reg_read_data_o = snapshot_14;
        16'h0015: reg_read_data_o = snapshot_15;

        16'h0016: reg_read_data_o = reg_16;
        16'h0017: reg_read_data_o = reg_17;

        default: reg_read_data_o = 16'h0000;
    endcase
end

endmodule