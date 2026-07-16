module modbus_frame #(
    parameter integer FRAME_TIMEOUT  = 50000,
    parameter integer MAX_FRAME_BYTES = 64,
    parameter [7:0] SLAVE_ID = 8'h01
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

reg [7:0]  byte_count;
reg [7:0]  expected_len;
reg [7:0]  completed_len;
reg [7:0]  function_code;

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
        frame_data_o    <= {(MAX_FRAME_BYTES*8){1'b0}};
        frame_len_o     <= 8'd0;
        frame_done_o    <= 1'b0;
        frame_busy_o    <= 1'b0;
        crc_error_o     <= 1'b0;
        address_error_o <= 1'b0;

        byte_count      <= 8'd0;
        expected_len    <= 8'd0;
        completed_len   <= 8'd0;
        function_code   <= 8'd0;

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
            frame_len_o   <= completed_len;
            frame_pending <= 1'b0;
        end

        if(rx_valid_i) begin
            timeout_count <= 32'd0;
            frame_busy_o  <= 1'b1;

            if(byte_count == 8'd0) begin
                frame_data_o <= {
                    {((MAX_FRAME_BYTES-1)*8){1'b0}},
                    rx_data_i
                };

                frame_len_o   <= 8'd0;
                first_byte    <= rx_data_i;
                function_code <= 8'd0;
                expected_len  <= 8'd0;

                crc_value     <= crc16_byte(
                    16'hFFFF,
                    rx_data_i
                );

                crc_low_ok    <= 1'b0;
                byte_count    <= 8'd1;
            end
            else begin
                frame_data_o[(byte_count*8) +: 8]
                    <= rx_data_i;

                if(byte_count == 8'd1) begin
                    function_code <= rx_data_i;

                    if(rx_data_i == 8'h10)
                        expected_len <= 8'd0;
                    else
                        expected_len <= 8'd8;

                    crc_value  <= crc16_byte(
                        crc_value,
                        rx_data_i
                    );

                    byte_count <= byte_count + 8'd1;
                end
                else if((function_code == 8'h10) &&
                        (byte_count == 8'd6)) begin

                    if((rx_data_i + 8'd9) >
                       MAX_FRAME_BYTES) begin
                        byte_count     <= 8'd0;
                        expected_len   <= 8'd0;
                        timeout_count  <= 32'd0;
                        crc_value      <= 16'hFFFF;
                        crc_low_ok     <= 1'b0;
                        frame_busy_o   <= 1'b0;
                        frame_len_o    <= 8'd0;
                        frame_pending  <= 1'b0;
                    end
                    else begin
                        expected_len <= rx_data_i + 8'd9;

                        crc_value <= crc16_byte(
                            crc_value,
                            rx_data_i
                        );

                        byte_count <= byte_count + 8'd1;
                    end
                end
                else if((expected_len != 8'd0) &&
                        (byte_count ==
                         expected_len - 8'd2)) begin

                    crc_low_ok <=
                        (rx_data_i == crc_value[7:0]);

                    byte_count <= byte_count + 8'd1;
                end
                else if((expected_len != 8'd0) &&
                        (byte_count ==
                         expected_len - 8'd1)) begin

                    if(first_byte != SLAVE_ID) begin
                        address_error_o <= 1'b1;
                        frame_len_o     <= 8'd0;
                    end
                    else if(!crc_low_ok ||
                            (rx_data_i !=
                             crc_value[15:8])) begin
                        crc_error_o <= 1'b1;
                        frame_len_o <= 8'd0;
                    end
                    else begin
                        completed_len <= expected_len;
                        frame_pending <= 1'b1;
                    end

                    byte_count     <= 8'd0;
                    expected_len   <= 8'd0;
                    timeout_count  <= 32'd0;
                    crc_value      <= 16'hFFFF;
                    crc_low_ok     <= 1'b0;
                    frame_busy_o   <= 1'b0;
                end
                else begin
                    crc_value <= crc16_byte(
                        crc_value,
                        rx_data_i
                    );

                    if(byte_count <
                       MAX_FRAME_BYTES - 1) begin
                        byte_count <= byte_count + 8'd1;
                    end
                    else begin
                        byte_count     <= 8'd0;
                        expected_len   <= 8'd0;
                        timeout_count  <= 32'd0;
                        crc_value      <= 16'hFFFF;
                        crc_low_ok     <= 1'b0;
                        frame_busy_o   <= 1'b0;
                        frame_len_o    <= 8'd0;
                        frame_pending  <= 1'b0;
                    end
                end
            end
        end
        else if(frame_busy_o) begin
            if(timeout_count >= FRAME_TIMEOUT - 1) begin
                byte_count      <= 8'd0;
                expected_len    <= 8'd0;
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