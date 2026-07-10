module top(
    input  wire clk,
    input  wire intern_rx,
    output wire intern_tx
);

// ============================================================
// Power-on reset
// No external rst_n is used.
// The board RESET_FPGA signal is not used as a normal logic reset.
// ============================================================

reg [15:0] por_cnt = 16'd0;
wire rst_n = &por_cnt;

always @(posedge clk) begin
    if (!rst_n) begin
        por_cnt <= por_cnt + 16'd1;
    end
end

// ============================================================
// UART RX/TX internal signals
// ============================================================

wire [7:0] rx_data;
wire       rx_valid;
wire       rx_busy;
wire       rx_frame_error;

reg  [7:0] tx_data;
reg        tx_start;
wire       tx_busy;
wire       tx_done;

// one-byte pending buffer for simple echo test
reg [7:0] pending_data;
reg       pending_valid;

// ============================================================
// UART RX instance
// 25 MHz clock, 921600 bps, 8N1
// ============================================================

intern_rx #(
    .CLK_FREQ(25000000),
    .BAUD(921600)
) u_intern_rx (
    .clk(clk),
    .rst_n(rst_n),
    .uart_rx_i(intern_rx),

    .rx_data_o(rx_data),
    .rx_valid_o(rx_valid),
    .rx_busy_o(rx_busy),
    .frame_error_o(rx_frame_error)
);

// ============================================================
// UART TX instance
// 25 MHz clock, 921600 bps, 8N1
// ============================================================

intern_tx #(
    .CLK_FREQ(25000000),
    .BAUD(921600)
) u_intern_tx (
    .clk(clk),
    .rst_n(rst_n),

    .tx_data_i(tx_data),
    .tx_start_i(tx_start),

    .uart_tx_o(intern_tx),
    .tx_busy_o(tx_busy),
    .tx_done_o(tx_done)
);

// ============================================================
// Temporary echo logic
// Received byte -> send the same byte back.
// This is only for Week 1 Day 1 physical UART verification.
// ============================================================

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        tx_data       <= 8'd0;
        tx_start      <= 1'b0;
        pending_data  <= 8'd0;
        pending_valid <= 1'b0;
    end else begin
        tx_start <= 1'b0;

        if (rx_valid && !tx_busy) begin
            tx_data  <= rx_data;
            tx_start <= 1'b1;
        end else if (rx_valid && tx_busy) begin
            pending_data  <= rx_data;
            pending_valid <= 1'b1;
        end else if (pending_valid && !tx_busy) begin
            tx_data       <= pending_data;
            tx_start      <= 1'b1;
            pending_valid <= 1'b0;
        end
    end
end

endmodule