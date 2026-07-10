module intern_rx #(
    parameter integer CLK_FREQ = 25000000,
    parameter integer BAUD     = 921600
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       uart_rx_i,

    output reg [7:0]  rx_data_o,
    output reg        rx_valid_o,
    output reg        rx_busy_o,
    output reg        frame_error_o
);

localparam integer BAUD16 = BAUD * 16;

reg [31:0] baud_acc;
reg        tick16;

reg rx_meta;
reg rx_sync;

reg [1:0] state;
reg [3:0] sample_cnt;
reg [2:0] bit_cnt;
reg [7:0] shift_reg;

localparam S_IDLE  = 2'd0;
localparam S_START = 2'd1;
localparam S_DATA  = 2'd2;
localparam S_STOP  = 2'd3;

// 16x baud tick generator
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        baud_acc <= 32'd0;
        tick16   <= 1'b0;
    end else begin
        if (baud_acc >= (CLK_FREQ - BAUD16)) begin
            baud_acc <= baud_acc + BAUD16 - CLK_FREQ;
            tick16   <= 1'b1;
        end else begin
            baud_acc <= baud_acc + BAUD16;
            tick16   <= 1'b0;
        end
    end
end

// input synchronizer
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        rx_meta <= 1'b1;
        rx_sync <= 1'b1;
    end else begin
        rx_meta <= uart_rx_i;
        rx_sync <= rx_meta;
    end
end

// UART RX: 8N1, LSB first
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state         <= S_IDLE;
        sample_cnt    <= 4'd0;
        bit_cnt       <= 3'd0;
        shift_reg     <= 8'd0;
        rx_data_o     <= 8'd0;
        rx_valid_o    <= 1'b0;
        rx_busy_o     <= 1'b0;
        frame_error_o <= 1'b0;
    end else begin
        rx_valid_o <= 1'b0;

        case (state)
            S_IDLE: begin
                rx_busy_o     <= 1'b0;
                frame_error_o <= 1'b0;
                sample_cnt    <= 4'd0;
                bit_cnt       <= 3'd0;

                if (rx_sync == 1'b0) begin
                    state     <= S_START;
                    rx_busy_o <= 1'b1;
                end
            end

            S_START: begin
                if (tick16) begin
                    if (sample_cnt == 4'd7) begin
                        if (rx_sync == 1'b0) begin
                            sample_cnt <= 4'd0;
                            bit_cnt    <= 3'd0;
                            state      <= S_DATA;
                        end else begin
                            state <= S_IDLE;
                        end
                    end else begin
                        sample_cnt <= sample_cnt + 4'd1;
                    end
                end
            end

            S_DATA: begin
                if (tick16) begin
                    if (sample_cnt == 4'd15) begin
                        sample_cnt <= 4'd0;
                        shift_reg[bit_cnt] <= rx_sync;

                        if (bit_cnt == 3'd7) begin
                            state <= S_STOP;
                        end else begin
                            bit_cnt <= bit_cnt + 3'd1;
                        end
                    end else begin
                        sample_cnt <= sample_cnt + 4'd1;
                    end
                end
            end

            S_STOP: begin
                if (tick16) begin
                    if (sample_cnt == 4'd15) begin
                        rx_data_o     <= shift_reg;
                        rx_valid_o    <= rx_sync;
                        frame_error_o <= ~rx_sync;
                        rx_busy_o     <= 1'b0;
                        sample_cnt    <= 4'd0;
                        state         <= S_IDLE;
                    end else begin
                        sample_cnt <= sample_cnt + 4'd1;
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