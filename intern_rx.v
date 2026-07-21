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
reg rx_sync_d;

reg sample_a;
reg sample_b;

wire rx_falling_edge;

assign rx_falling_edge =
    rx_sync_d &&
    !rx_sync;

function majority3;
    input sample_1;
    input sample_2;
    input sample_3;
begin
    majority3 =
        (sample_1 & sample_2) |
        (sample_1 & sample_3) |
        (sample_2 & sample_3);
end
endfunction

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        rx_meta   <= 1'b1;
        rx_sync   <= 1'b1;
        rx_sync_d <= 1'b1;
    end
    else begin
        rx_meta   <= uart_rx_i;
        rx_sync   <= rx_meta;
        rx_sync_d <= rx_sync;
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
        sample_a      <= 1'b1;
        sample_b      <= 1'b1;
    end
    else begin
        rx_valid_o    <= 1'b0;
        frame_error_o <= 1'b0;

        case(state)

            RX_IDLE: begin
                clk_count <= 16'd0;
                bit_index <= 3'd0;
                rx_busy_o <= 1'b0;
                sample_a  <= 1'b1;
                sample_b  <= 1'b1;

                if(rx_falling_edge) begin
                    rx_busy_o <= 1'b1;
                    state     <= RX_START;
                end
            end

            RX_START: begin
                rx_busy_o <= 1'b1;

                if(
                    clk_count ==
                    HALF_CLKS - 2
                ) begin
                    sample_a <= rx_sync;
                    clk_count <=
                        clk_count + 1'b1;
                end
                else if(
                    clk_count ==
                    HALF_CLKS - 1
                ) begin
                    sample_b <= rx_sync;
                    clk_count <=
                        clk_count + 1'b1;
                end
                else if(
                    clk_count ==
                    HALF_CLKS
                ) begin
                    clk_count <= 16'd0;

                    if(
                        majority3(
                            sample_a,
                            sample_b,
                            rx_sync
                        ) == 1'b0
                    ) begin
                        state <= RX_DATA;
                    end
                    else begin
                        rx_busy_o <= 1'b0;
                        state     <= RX_IDLE;
                    end
                end
                else begin
                    clk_count <=
                        clk_count + 1'b1;
                end
            end

            RX_DATA: begin
                rx_busy_o <= 1'b1;

                if(
                    clk_count ==
                    CLKS_PER_BIT - 3
                ) begin
                    sample_a <= rx_sync;
                    clk_count <=
                        clk_count + 1'b1;
                end
                else if(
                    clk_count ==
                    CLKS_PER_BIT - 2
                ) begin
                    sample_b <= rx_sync;
                    clk_count <=
                        clk_count + 1'b1;
                end
                else if(
                    clk_count ==
                    CLKS_PER_BIT - 1
                ) begin
                    clk_count <= 16'd0;

                    rx_buffer[bit_index] <=
                        majority3(
                            sample_a,
                            sample_b,
                            rx_sync
                        );

                    if(bit_index == 3'd7) begin
                        bit_index <= 3'd0;
                        state     <= RX_STOP;
                    end
                    else begin
                        bit_index <=
                            bit_index + 1'b1;
                    end
                end
                else begin
                    clk_count <=
                        clk_count + 1'b1;
                end
            end

            RX_STOP: begin
                rx_busy_o <= 1'b1;

                if(
                    clk_count ==
                    CLKS_PER_BIT - 3
                ) begin
                    sample_a <= rx_sync;
                    clk_count <=
                        clk_count + 1'b1;
                end
                else if(
                    clk_count ==
                    CLKS_PER_BIT - 2
                ) begin
                    sample_b <= rx_sync;
                    clk_count <=
                        clk_count + 1'b1;
                end
                else if(
                    clk_count ==
                    CLKS_PER_BIT - 1
                ) begin
                    clk_count <= 16'd0;
                    rx_busy_o <= 1'b0;
                    state     <= RX_IDLE;

                    if(
                        majority3(
                            sample_a,
                            sample_b,
                            rx_sync
                        ) == 1'b1
                    ) begin
                        rx_data_o  <= rx_buffer;
                        rx_valid_o <= 1'b1;
                    end
                    else begin
                        frame_error_o <= 1'b1;
                    end
                end
                else begin
                    clk_count <=
                        clk_count + 1'b1;
                end
            end

            default: begin
                state         <= RX_IDLE;
                clk_count     <= 16'd0;
                bit_index     <= 3'd0;
                rx_busy_o     <= 1'b0;
                rx_valid_o    <= 1'b0;
                frame_error_o <= 1'b0;
            end

        endcase
    end
end

endmodule