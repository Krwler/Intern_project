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

localparam integer CLKS_PER_BIT =
    (CLK_FREQ + BAUD / 2) / BAUD;

localparam integer HALF_CLKS =
    CLKS_PER_BIT / 2;

localparam [1:0] RX_IDLE  = 2'd0;
localparam [1:0] RX_START = 2'd1;
localparam [1:0] RX_DATA  = 2'd2;
localparam [1:0] RX_STOP  = 2'd3;

reg [1:0]  state;
reg [15:0] clk_count;
reg [2:0]  bit_index;
reg [7:0]  rx_buffer;

reg rx_meta;
reg rx_sync;

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        rx_meta <= 1'b1;
        rx_sync <= 1'b1;
    end
    else begin
        rx_meta <= uart_rx_i;
        rx_sync <= rx_meta;
    end
end

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        state         <= RX_IDLE;
        clk_count     <= 16'd0;
        bit_index     <= 3'd0;
        rx_buffer     <= 8'd0;
        rx_data_o     <= 8'd0;
        rx_valid_o    <= 1'b0;
        rx_busy_o     <= 1'b0;
        frame_error_o <= 1'b0;
    end
    else begin
        rx_valid_o    <= 1'b0;
        frame_error_o <= 1'b0;

        case(state)

            RX_IDLE: begin
                clk_count <= 16'd0;
                bit_index <= 3'd0;
                rx_busy_o <= 1'b0;

                if(rx_sync == 1'b0) begin
                    rx_busy_o <= 1'b1;
                    state     <= RX_START;
                end
            end

            RX_START: begin
                rx_busy_o <= 1'b1;

                if(clk_count == HALF_CLKS - 1) begin
                    clk_count <= 16'd0;

                    if(rx_sync == 1'b0)
                        state <= RX_DATA;
                    else
                        state <= RX_IDLE;
                end
                else begin
                    clk_count <= clk_count + 1'b1;
                end
            end

            RX_DATA: begin
                rx_busy_o <= 1'b1;

                if(clk_count == CLKS_PER_BIT - 1) begin
                    clk_count <= 16'd0;

                    rx_buffer[bit_index] <= rx_sync;

                    if(bit_index == 3'd7) begin
                        bit_index <= 3'd0;
                        state     <= RX_STOP;
                    end
                    else begin
                        bit_index <= bit_index + 1'b1;
                    end
                end
                else begin
                    clk_count <= clk_count + 1'b1;
                end
            end

            RX_STOP: begin
                rx_busy_o <= 1'b1;

                if(clk_count == CLKS_PER_BIT - 1) begin
                    clk_count <= 16'd0;
                    rx_busy_o <= 1'b0;
                    state     <= RX_IDLE;

                    if(rx_sync == 1'b1) begin
                        rx_data_o  <= rx_buffer;
                        rx_valid_o <= 1'b1;
                    end
                    else begin
                        frame_error_o <= 1'b1;
                    end
                end
                else begin
                    clk_count <= clk_count + 1'b1;
                end
            end

            default: begin
                state     <= RX_IDLE;
                rx_busy_o <= 1'b0;
            end

        endcase
    end
end

endmodule