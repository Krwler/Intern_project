module modbus_frame #(
    parameter integer FRAME_TIMEOUT   = 1000,
    parameter integer MAX_FRAME_BYTES = 64,
    parameter [7:0] SLAVE_ID          = 8'h01
)(
    input  wire                              clk,
    input  wire                              rst_n,

    input  wire [7:0]                        rx_data_i,
    input  wire                              rx_valid_i,

    output reg [(MAX_FRAME_BYTES*8)-1:0]     frame_data_o,
    output reg [7:0]                         frame_len_o,
    output reg                               frame_done_o,
    output reg                               frame_busy_o,
    output reg                               crc_error_o,
    output reg                               address_error_o
);

reg [7:0] byte_count;
reg [7:0] expected_len;
reg [7:0] function_code;
reg [7:0] first_byte;

reg [31:0] timeout_count;
reg [15:0] crc_value;

wire [15:0] crc_next;
wire [8:0] fc16_frame_len;
wire [8:0] fc23_frame_len;

function [15:0] crc16_byte;
    input [15:0] crc_in;
    input [7:0] data_in;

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

assign crc_next = crc16_byte(
    crc_value,
    rx_data_i
);

assign fc16_frame_len = {
    1'b0,
    rx_data_i
} + 9'd9;

assign fc23_frame_len = {
    1'b0,
    rx_data_i
} + 9'd13;

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        frame_data_o    <= {(MAX_FRAME_BYTES*8){1'b0}};
        frame_len_o     <= 8'd0;
        frame_done_o    <= 1'b0;
        frame_busy_o    <= 1'b0;
        crc_error_o     <= 1'b0;
        address_error_o <= 1'b0;

        byte_count      <= 8'd0;
        expected_len    <= 8'd0;
        function_code   <= 8'd0;
        first_byte      <= 8'd0;

        timeout_count   <= 32'd0;
        crc_value       <= 16'hFFFF;
    end
    else begin
        frame_done_o    <= 1'b0;
        crc_error_o     <= 1'b0;
        address_error_o <= 1'b0;

        if(rx_valid_i) begin
            timeout_count <= 32'd0;

            if(byte_count == 8'd0) begin
                frame_data_o <= {
                    {((MAX_FRAME_BYTES-1)*8){1'b0}},
                    rx_data_i
                };

                frame_len_o   <= 8'd0;
                frame_busy_o  <= 1'b1;

                first_byte    <= rx_data_i;
                function_code <= 8'd0;
                expected_len  <= 8'd0;

                crc_value     <= crc16_byte(
                    16'hFFFF,
                    rx_data_i
                );

                byte_count    <= 8'd1;
            end
            else if(byte_count < MAX_FRAME_BYTES) begin
                frame_data_o[
                    (byte_count * 8) +: 8
                ] <= rx_data_i;

                if(byte_count == 8'd1) begin
                    function_code <= rx_data_i;

                    if(
                        (rx_data_i == 8'h10) ||
                        (rx_data_i == 8'h17)
                    ) begin
                        expected_len <= 8'd0;
                    end
                    else begin
                        expected_len <= 8'd8;
                    end

                    crc_value  <= crc_next;
                    byte_count <= byte_count + 8'd1;
                end
                else if(
                    (function_code == 8'h10) &&
                    (byte_count == 8'd6)
                ) begin
                    if(
                        (fc16_frame_len > MAX_FRAME_BYTES) ||
                        (fc16_frame_len > 9'd255)
                    ) begin
                        byte_count    <= 8'd0;
                        expected_len  <= 8'd0;
                        function_code <= 8'd0;
                        timeout_count <= 32'd0;
                        crc_value     <= 16'hFFFF;
                        frame_busy_o  <= 1'b0;
                        frame_len_o   <= 8'd0;
                    end
                    else begin
                        expected_len <= fc16_frame_len[7:0];
                        crc_value    <= crc_next;
                        byte_count   <= byte_count + 8'd1;
                    end
                end
                else if(
                    (function_code == 8'h17) &&
                    (byte_count == 8'd10)
                ) begin
                    if(
                        (fc23_frame_len > MAX_FRAME_BYTES) ||
                        (fc23_frame_len > 9'd255)
                    ) begin
                        byte_count    <= 8'd0;
                        expected_len  <= 8'd0;
                        function_code <= 8'd0;
                        timeout_count <= 32'd0;
                        crc_value     <= 16'hFFFF;
                        frame_busy_o  <= 1'b0;
                        frame_len_o   <= 8'd0;
                    end
                    else begin
                        expected_len <= fc23_frame_len[7:0];
                        crc_value    <= crc_next;
                        byte_count   <= byte_count + 8'd1;
                    end
                end
                else if(
                    (expected_len != 8'd0) &&
                    ((byte_count + 8'd1) == expected_len)
                ) begin
                    if(first_byte != SLAVE_ID) begin
                        address_error_o <= 1'b1;
                        frame_len_o     <= 8'd0;
                    end
                    else if(crc_next != 16'h0000) begin
                        crc_error_o <= 1'b1;
                        frame_len_o <= 8'd0;
                    end
                    else begin
                        frame_len_o  <= expected_len;
                        frame_done_o <= 1'b1;
                    end

                    byte_count    <= 8'd0;
                    expected_len  <= 8'd0;
                    function_code <= 8'd0;
                    timeout_count <= 32'd0;
                    crc_value     <= 16'hFFFF;
                    frame_busy_o  <= 1'b0;
                end
                else begin
                    crc_value <= crc_next;

                    if(byte_count < MAX_FRAME_BYTES - 1) begin
                        byte_count <= byte_count + 8'd1;
                    end
                    else begin
                        byte_count    <= 8'd0;
                        expected_len  <= 8'd0;
                        function_code <= 8'd0;
                        timeout_count <= 32'd0;
                        crc_value     <= 16'hFFFF;
                        frame_busy_o  <= 1'b0;
                        frame_len_o   <= 8'd0;
                    end
                end
            end
            else begin
                byte_count    <= 8'd0;
                expected_len  <= 8'd0;
                function_code <= 8'd0;
                timeout_count <= 32'd0;
                crc_value     <= 16'hFFFF;
                frame_busy_o  <= 1'b0;
                frame_len_o   <= 8'd0;
            end
        end
        else if(frame_busy_o) begin
            if(timeout_count >= FRAME_TIMEOUT - 1) begin
                byte_count    <= 8'd0;
                expected_len  <= 8'd0;
                function_code <= 8'd0;
                timeout_count <= 32'd0;
                crc_value     <= 16'hFFFF;
                frame_busy_o  <= 1'b0;
                frame_len_o   <= 8'd0;
            end
            else begin
                timeout_count <= timeout_count + 32'd1;
            end
        end
    end
end

endmodule