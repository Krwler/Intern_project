module modbus_frame_rx(
    clk,
    rst_n,

    rx_data_i,
    rx_valid_i,

    frame_byte_ready_i,

    frame_byte_o,
    frame_byte_valid_o,
    frame_done_o,
    frame_len_o,
    frame_overflow_o,
    frame_busy_o
);

input clk;
input rst_n;

input [7:0] rx_data_i;
input rx_valid_i;

input frame_byte_ready_i;

output [7:0] frame_byte_o;
output frame_byte_valid_o;
output frame_done_o;
output [7:0] frame_len_o;
output frame_overflow_o;
output frame_busy_o;

reg [7:0] frame_byte_o;
reg frame_byte_valid_o;
reg frame_done_o;
reg [7:0] frame_len_o;
reg frame_overflow_o;
reg frame_busy_o;

reg [7:0] frame_mem [0:255];

reg [7:0] wr_ptr;
reg [7:0] rd_ptr;
reg [7:0] rx_len;
reg [7:0] out_len;

reg [15:0] idle_cnt;
reg out_active;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        wr_ptr             <= 8'd0;
        rd_ptr             <= 8'd0;
        rx_len             <= 8'd0;
        out_len            <= 8'd0;
        idle_cnt           <= 16'd0;
        out_active         <= 1'b0;

        frame_byte_o       <= 8'd0;
        frame_byte_valid_o <= 1'b0;
        frame_done_o       <= 1'b0;
        frame_len_o        <= 8'd0;
        frame_overflow_o   <= 1'b0;
        frame_busy_o       <= 1'b0;
    end else begin
        frame_done_o <= 1'b0;

        if (out_active) begin
            frame_busy_o <= 1'b1;

            if (rx_valid_i) begin
                frame_overflow_o <= 1'b1;
            end

            if (frame_byte_valid_o && frame_byte_ready_i) begin
                if (rd_ptr == out_len - 8'd1) begin
                    frame_byte_valid_o <= 1'b0;
                    out_active         <= 1'b0;
                    frame_busy_o       <= 1'b0;
                    rd_ptr             <= 8'd0;
                    out_len            <= 8'd0;
                end else begin
                    rd_ptr       <= rd_ptr + 8'd1;
                    frame_byte_o <= frame_mem[rd_ptr + 8'd1];
                end
            end
        end else begin
            if (rx_valid_i) begin
                frame_busy_o <= 1'b1;
                idle_cnt     <= 16'd0;

                if (rx_len == 8'd255) begin
                    frame_overflow_o <= 1'b1;
                end else begin
                    frame_mem[wr_ptr] <= rx_data_i;
                    wr_ptr            <= wr_ptr + 8'd1;
                    rx_len            <= rx_len + 8'd1;
                end
            end else begin
                if (rx_len != 8'd0) begin
                    if (idle_cnt >= 16'd950) begin
                        frame_done_o       <= 1'b1;
                        frame_len_o        <= rx_len;

                        out_active         <= 1'b1;
                        frame_byte_valid_o <= 1'b1;
                        frame_byte_o       <= frame_mem[0];

                        out_len            <= rx_len;
                        rd_ptr             <= 8'd0;

                        wr_ptr             <= 8'd0;
                        rx_len             <= 8'd0;
                        idle_cnt           <= 16'd0;
                    end else begin
                        idle_cnt <= idle_cnt + 16'd1;
                    end
                end else begin
                    idle_cnt     <= 16'd0;
                    frame_busy_o <= 1'b0;
                end
            end
        end
    end
end

endmodule
