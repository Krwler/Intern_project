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

// ============================================================
// UART RX instance
// ============================================================

intern_rx u_intern_rx (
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
// ============================================================

intern_tx u_intern_tx (
    .clk(clk),
    .rst_n(rst_n),

    .tx_data_i(tx_data),
    .tx_start_i(tx_start),

    .uart_tx_o(intern_tx),
    .tx_busy_o(tx_busy),
    .tx_done_o(tx_done)
);

// ============================================================
// ModBus frame rx signals
// ============================================================

wire [7:0] frame_byte;
wire       frame_byte_valid;
wire       frame_done;
wire [7:0] frame_len;
wire       frame_overflow;
wire       frame_busy;

wire frame_byte_ready;

assign frame_byte_ready = frame_byte_valid && !tx_busy;

// ============================================================
// Frame collector
// ============================================================

modbus_frame_rx u_modbus_frame_rx (
    .clk(clk),
    .rst_n(rst_n),

    .rx_data_i(rx_data),
    .rx_valid_i(rx_valid),

    .frame_byte_ready_i(frame_byte_ready),

    .frame_byte_o(frame_byte),
    .frame_byte_valid_o(frame_byte_valid),
    .frame_done_o(frame_done),
    .frame_len_o(frame_len),
    .frame_overflow_o(frame_overflow),
    .frame_busy_o(frame_busy)
);

// ============================================================
// Send whole received frame back
// ============================================================

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        tx_data  <= 8'd0;
        tx_start <= 1'b0;
    end else begin
        tx_start <= 1'b0;

        if (frame_byte_valid && !tx_busy) begin
            tx_data  <= frame_byte;
            tx_start <= 1'b1;
        end
    end
end

endmodule