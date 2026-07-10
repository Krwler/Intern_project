module intern_tx #(
    parameter integer CLK_FREQ = 25000000,
    parameter integer BAUD     = 921600
)(
    input  wire       clk,
    input  wire       rst_n,

    input  wire [7:0] tx_data_i,
    input  wire       tx_start_i,

    output reg        uart_tx_o,
    output reg        tx_busy_o,
    output reg        tx_done_o
);

reg [31:0] baud_acc;
reg [3:0]  bit_cnt;
reg [9:0]  tx_frame;

// UART TX: 1 start + 8 data + 1 stop, LSB first
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        baud_acc  <= 32'd0;
        bit_cnt   <= 4'd0;
        tx_frame  <= 10'b1111111111;
        uart_tx_o <= 1'b1;
        tx_busy_o <= 1'b0;
        tx_done_o <= 1'b0;
    end else begin
        tx_done_o <= 1'b0;

        if (!tx_busy_o) begin
            baud_acc  <= 32'd0;
            bit_cnt   <= 4'd0;
            uart_tx_o <= 1'b1;

            if (tx_start_i) begin
                tx_frame  <= {1'b1, tx_data_i, 1'b0};
                uart_tx_o <= 1'b0;
                tx_busy_o <= 1'b1;
            end
        end else begin
            if (baud_acc >= (CLK_FREQ - BAUD)) begin
                baud_acc <= baud_acc + BAUD - CLK_FREQ;

                if (bit_cnt == 4'd9) begin
                    bit_cnt   <= 4'd0;
                    uart_tx_o <= 1'b1;
                    tx_busy_o <= 1'b0;
                    tx_done_o <= 1'b1;
                end else begin
                    bit_cnt   <= bit_cnt + 4'd1;
                    uart_tx_o <= tx_frame[bit_cnt + 4'd1];
                end
            end else begin
                baud_acc <= baud_acc + BAUD;
            end
        end
    end
end

endmodule