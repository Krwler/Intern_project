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

localparam [1:0] TX_IDLE  = 2'd0;
localparam [1:0] TX_START = 2'd1;
localparam [1:0] TX_DATA  = 2'd2;
localparam [1:0] TX_STOP  = 2'd3;

reg [1:0]  state;
reg [2:0]  bit_index;
reg [7:0]  tx_buffer;
reg [31:0] baud_acc;

wire [32:0] baud_sum;
wire        baud_tick;
wire [31:0] baud_acc_next;

assign baud_sum =
    {1'b0, baud_acc} + BAUD;

assign baud_tick =
    baud_sum >= CLK_FREQ;

assign baud_acc_next =
    baud_tick
    ? baud_sum - CLK_FREQ
    : baud_sum[31:0];

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        state       <= TX_IDLE;
        bit_index   <= 3'd0;
        tx_buffer   <= 8'd0;
        baud_acc    <= 32'd0;
        uart_tx_o   <= 1'b1;
        tx_busy_o   <= 1'b0;
        tx_done_o   <= 1'b0;
    end
    else begin
        tx_done_o <= 1'b0;

        case(state)

            TX_IDLE: begin
                uart_tx_o <= 1'b1;
                tx_busy_o <= 1'b0;
                bit_index <= 3'd0;
                baud_acc  <= 32'd0;

                if(tx_start_i) begin
                    tx_buffer <= tx_data_i;
                    uart_tx_o <= 1'b0;
                    tx_busy_o <= 1'b1;
                    state     <= TX_START;
                end
            end

            TX_START: begin
                tx_busy_o <= 1'b1;
                baud_acc  <= baud_acc_next;

                if(baud_tick) begin
                    uart_tx_o <= tx_buffer[0];
                    bit_index <= 3'd0;
                    state     <= TX_DATA;
                end
            end

            TX_DATA: begin
                tx_busy_o <= 1'b1;
                baud_acc  <= baud_acc_next;

                if(baud_tick) begin
                    if(bit_index == 3'd7) begin
                        bit_index <= 3'd0;
                        uart_tx_o <= 1'b1;
                        state     <= TX_STOP;
                    end
                    else begin
                        bit_index <= bit_index + 1'b1;
                        uart_tx_o <= tx_buffer[bit_index + 1'b1];
                    end
                end
            end

            TX_STOP: begin
                tx_busy_o <= 1'b1;
                uart_tx_o <= 1'b1;
                baud_acc  <= baud_acc_next;

                if(baud_tick) begin
                    baud_acc  <= 32'd0;
                    tx_busy_o <= 1'b0;
                    tx_done_o <= 1'b1;
                    state     <= TX_IDLE;
                end
            end

            default: begin
                state       <= TX_IDLE;
                bit_index   <= 3'd0;
                baud_acc    <= 32'd0;
                uart_tx_o   <= 1'b1;
                tx_busy_o   <= 1'b0;
                tx_done_o   <= 1'b0;
            end

        endcase
    end
end

endmodule