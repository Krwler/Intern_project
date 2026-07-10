module modbus_frame_rx(
    input  wire       clk,
    input  wire       rst_n,

    input  wire [7:0] rx_data_i,
    input  wire       rx_valid_i,

    input  wire       frame_byte_ready_i,

    output reg  [7:0] frame_byte_o,
    output reg        frame_byte_valid_o,
    output reg        frame_done_o,
    output reg  [7:0] frame_len_o,
    output reg        frame_overflow_o,
    output reg        frame_busy_o
);

parameter MAX_FRAME_LEN = 8'd255;
parameter INTER_FRAME_GAP_CYCLES = 16'd950;

reg [7:0] frame_buf [0:255];

reg [7:0] wr_ptr;
reg [7:0] rd_ptr;
reg [7:0] frame_len;

reg [15:0] idle_cnt;

reg [1:0] state;

localparam S_IDLE = 2'd0;
localparam S_RX   = 2'd1;
localparam S_TX   = 2'd2;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        wr_ptr             <= 8'd0;
        rd_ptr             <= 8'd0;
        frame_len          <= 8'd0;
        idle_cnt           <= 16'd0;
        state              <= S_IDLE;

        frame_byte_o       <= 8'd0;
        frame_byte_valid_o <= 1'b0;
        frame_done_o       <= 1'b0;
        frame_len_o        <= 8'd0;
        frame_overflow_o   <= 1'b0;
        frame_busy_o       <= 1'b0;
    end else begin
        frame_done_o <= 1'b0;

        case (state)

            S_IDLE: begin
                frame_byte_valid_o <= 1'b0;
                frame_busy_o       <= 1'b0;
                idle_cnt           <= 16'd0;
                wr_ptr             <= 8'd0;
                rd_ptr             <= 8'd0;
                frame_len          <= 8'd0;

                if (rx_valid_i) begin
                    frame_buf[0]     <= rx_data_i;
                    wr_ptr           <= 8'd1;
                    frame_len        <= 8'd1;
                    frame_busy_o     <= 1'b1;
                    frame_overflow_o <= 1'b0;
                    state            <= S_RX;
                end
            end

            S_RX: begin
                frame_busy_o <= 1'b1;

                if (rx_valid_i) begin
                    idle_cnt <= 16'd0;

                    if (wr_ptr < MAX_FRAME_LEN) begin
                        frame_buf[wr_ptr] <= rx_data_i;
                        wr_ptr            <= wr_ptr + 8'd1;
                        frame_len         <= frame_len + 8'd1;
                    end else begin
                        frame_overflow_o <= 1'b1;
                    end
                end else begin
                    if (idle_cnt >= INTER_FRAME_GAP_CYCLES) begin
                        frame_done_o       <= 1'b1;
                        frame_len_o        <= frame_len;
                        rd_ptr             <= 8'd0;
                        frame_byte_o       <= frame_buf[0];
                        frame_byte_valid_o <= 1'b1;
                        state              <= S_TX;
                    end else begin
                        idle_cnt <= idle_cnt + 16'd1;
                    end
                end
            end

            S_TX: begin
                frame_busy_o <= 1'b1;

                if (frame_byte_valid_o && frame_byte_ready_i) begin
                    if (rd_ptr + 8'd1 >= frame_len) begin
                        frame_byte_valid_o <= 1'b0;
                        frame_busy_o       <= 1'b0;
                        state              <= S_IDLE;
                    end else begin
                        rd_ptr       <= rd_ptr + 8'd1;
                        frame_byte_o <= frame_buf[rd_ptr + 8'd1];
                    end
                end
            end

            default: begin
                state <= S_IDLE;
            end

        endcase
    end
end

endmodule