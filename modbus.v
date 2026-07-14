module modbus_frame #(
    parameter integer FRAME_TIMEOUT = 50000,
    parameter [7:0] SLAVE_ID = 8'h01
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [7:0]  rx_data_i,
    input  wire        rx_valid_i,

    output reg [63:0]  frame_data_o,
    output reg [7:0]   frame_len_o,
    output reg         frame_done_o,
    output reg         frame_busy_o,
    output reg         crc_error_o,
    output reg         address_error_o
);

reg [2:0]  byte_count;
reg [31:0] timeout_count;
reg [15:0] crc_value;
reg        crc_low_ok;
reg [7:0]  first_byte;
reg        frame_pending;

function [15:0] crc16_byte;
    input [15:0] crc_in;
    input [7:0]  data_in;

    integer i;
    reg [15:0] crc;

    begin
        crc = crc_in ^ {8'h00, data_in};

        for(i = 0; i < 8; i = i + 1) begin
            if(crc[0])
                crc = (crc >> 1) ^ 16'hA001;
            else
                crc = crc >> 1;
        end

        crc16_byte = crc;
    end
endfunction

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        frame_data_o    <= 64'd0;
        frame_len_o     <= 8'd0;
        frame_done_o    <= 1'b0;
        frame_busy_o    <= 1'b0;
        crc_error_o     <= 1'b0;
        address_error_o <= 1'b0;

        byte_count      <= 3'd0;
        timeout_count   <= 32'd0;
        crc_value       <= 16'hFFFF;
        crc_low_ok      <= 1'b0;
        first_byte      <= 8'd0;
        frame_pending   <= 1'b0;
    end
    else begin
        frame_done_o    <= 1'b0;
        crc_error_o     <= 1'b0;
        address_error_o <= 1'b0;

        if(frame_pending) begin
            frame_done_o  <= 1'b1;
            frame_len_o   <= 8'd8;
            frame_pending <= 1'b0;
        end

        if(rx_valid_i) begin
            timeout_count <= 32'd0;
            frame_busy_o  <= 1'b1;

            case(byte_count)
                3'd0: frame_data_o[7:0]   <= rx_data_i;
                3'd1: frame_data_o[15:8]  <= rx_data_i;
                3'd2: frame_data_o[23:16] <= rx_data_i;
                3'd3: frame_data_o[31:24] <= rx_data_i;
                3'd4: frame_data_o[39:32] <= rx_data_i;
                3'd5: frame_data_o[47:40] <= rx_data_i;
                3'd6: frame_data_o[55:48] <= rx_data_i;
                3'd7: frame_data_o[63:56] <= rx_data_i;
                default: frame_data_o <= frame_data_o;
            endcase

            if(byte_count == 3'd0) begin
                first_byte <= rx_data_i;
                crc_value  <= crc16_byte(16'hFFFF, rx_data_i);
                byte_count <= 3'd1;
            end
            else if(byte_count <= 3'd5) begin
                crc_value  <= crc16_byte(crc_value, rx_data_i);
                byte_count <= byte_count + 3'd1;
            end
            else if(byte_count == 3'd6) begin
                crc_low_ok <= (rx_data_i == crc_value[7:0]);
                byte_count <= 3'd7;
            end
            else begin
                if(first_byte != SLAVE_ID) begin
                    address_error_o <= 1'b1;
                    frame_len_o     <= 8'd0;
                end
                else if(!crc_low_ok ||
                        (rx_data_i != crc_value[15:8])) begin
                    crc_error_o <= 1'b1;
                    frame_len_o <= 8'd0;
                end
                else begin
                    frame_pending <= 1'b1;
                end

                byte_count    <= 3'd0;
                timeout_count <= 32'd0;
                crc_value     <= 16'hFFFF;
                crc_low_ok    <= 1'b0;
                frame_busy_o  <= 1'b0;
            end
        end
        else if(frame_busy_o) begin
            if(timeout_count >= FRAME_TIMEOUT - 1) begin
                byte_count      <= 3'd0;
                timeout_count   <= 32'd0;
                crc_value       <= 16'hFFFF;
                crc_low_ok      <= 1'b0;
                frame_busy_o    <= 1'b0;
                frame_len_o     <= 8'd0;
                frame_pending   <= 1'b0;
            end
            else begin
                timeout_count <= timeout_count + 32'd1;
            end
        end
    end
end

endmodule