module modbus_frame_echo #(
    parameter MAX_FRAME_LEN = 256,
    parameter INTER_FRAME_GAP_CYCLES = 950
)(
    input  wire       clk,
    input  wire       rst_n,

    // UART RX byte input
    input  wire [7:0] rx_data_i,
    input  wire       rx_valid_i,

    // UART TX interface
    input  wire       tx_busy_i,
    output reg  [7:0] tx_data_o,
    output reg        tx_start_o,

    // debug/status
    output reg        frame_busy_o,
    output reg        frame_done_o,
    output reg  [8:0] frame_len_o,
    output reg        frame_overflow_o
);

    // ============================================================
    // Internal frame buffer
    // ============================================================

    reg [7:0] frame_buf [0:MAX_FRAME_LEN-1];

    reg [8:0] wr_len;
    reg [8:0] tx_index;

    reg [15:0] idle_cnt;

    // ============================================================
    // FSM states
    // ============================================================

    localparam S_IDLE      = 3'd0;
    localparam S_RECEIVE   = 3'd1;
    localparam S_SEND      = 3'd2;
    localparam S_WAIT_BUSY = 3'd3;
    localparam S_WAIT_DONE = 3'd4;

    reg [2:0] state;

    // ============================================================
    // Main FSM
    // ============================================================

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= S_IDLE;
            wr_len           <= 9'd0;
            tx_index         <= 9'd0;
            idle_cnt         <= 16'd0;

            tx_data_o        <= 8'd0;
            tx_start_o       <= 1'b0;

            frame_busy_o     <= 1'b0;
            frame_done_o     <= 1'b0;
            frame_len_o      <= 9'd0;
            frame_overflow_o <= 1'b0;
        end else begin
            tx_start_o   <= 1'b0;
            frame_done_o <= 1'b0;

            case (state)

                // ------------------------------------------------
                // No frame is being received
                // ------------------------------------------------
                S_IDLE: begin
                    frame_busy_o <= 1'b0;
                    idle_cnt     <= 16'd0;

                    if (rx_valid_i) begin
                        frame_busy_o     <= 1'b1;
                        frame_overflow_o <= 1'b0;

                        frame_buf[0] <= rx_data_i;
                        wr_len       <= 9'd1;

                        state        <= S_RECEIVE;
                    end
                end

                // ------------------------------------------------
                // Collect bytes until Modbus RTU silent interval
                // ------------------------------------------------
                S_RECEIVE: begin
                    frame_busy_o <= 1'b1;

                    if (rx_valid_i) begin
                        idle_cnt <= 16'd0;

                        if (wr_len < MAX_FRAME_LEN) begin
                            frame_buf[wr_len] <= rx_data_i;
                            wr_len            <= wr_len + 9'd1;
                        end else begin
                            frame_overflow_o <= 1'b1;
                        end
                    end else begin
                        if (wr_len != 9'd0) begin
                            if (idle_cnt >= INTER_FRAME_GAP_CYCLES - 1) begin
                                frame_done_o <= 1'b1;
                                frame_len_o  <= wr_len;
                                tx_index     <= 9'd0;

                                state        <= S_SEND;
                            end else begin
                                idle_cnt <= idle_cnt + 16'd1;
                            end
                        end
                    end
                end

                // ------------------------------------------------
                // Start sending one byte when UART TX is free
                // ------------------------------------------------
                S_SEND: begin
                    frame_busy_o <= 1'b1;

                    if (!tx_busy_i) begin
                        tx_data_o  <= frame_buf[tx_index];
                        tx_start_o <= 1'b1;

                        state      <= S_WAIT_BUSY;
                    end
                end

                // ------------------------------------------------
                // Wait until UART TX actually becomes busy
                // ------------------------------------------------
                S_WAIT_BUSY: begin
                    frame_busy_o <= 1'b1;

                    if (tx_busy_i) begin
                        state <= S_WAIT_DONE;
                    end
                end

                // ------------------------------------------------
                // Wait until this byte transmission is complete
                // ------------------------------------------------
                S_WAIT_DONE: begin
                    frame_busy_o <= 1'b1;

                    if (!tx_busy_i) begin
                        if (tx_index + 9'd1 >= wr_len) begin
                            wr_len       <= 9'd0;
                            tx_index     <= 9'd0;
                            idle_cnt     <= 16'd0;
                            frame_busy_o <= 1'b0;

                            state        <= S_IDLE;
                        end else begin
                            tx_index <= tx_index + 9'd1;
                            state    <= S_SEND;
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