module top(
    input  wire       clk,
    input  wire       intern_rx,
    output wire       intern_tx,
    output wire [5:0] LED_Out
);

localparam integer CLK_FREQ      = 25000000;
localparam integer BAUD          = 921600;
localparam integer FRAME_TIMEOUT = 50000;

reg [15:0] por_cnt = 16'd0;
wire rst_n;

assign rst_n = &por_cnt;

always @(posedge clk) begin
    if(!rst_n)
        por_cnt <= por_cnt + 16'd1;
end

wire [7:0] rx_data;
wire       rx_valid;
wire       rx_busy;
wire       rx_frame_error;

intern_rx #(
    .CLK_FREQ(CLK_FREQ),
    .BAUD(BAUD)
) u_intern_rx (
    .clk(clk),
    .rst_n(rst_n),
    .uart_rx_i(intern_rx),
    .rx_data_o(rx_data),
    .rx_valid_o(rx_valid),
    .rx_busy_o(rx_busy),
    .frame_error_o(rx_frame_error)
);

wire [63:0] frame_data;
wire [7:0]  frame_len;
wire        frame_done;
wire        frame_busy;
wire        crc_error;
wire        address_error;

modbus_frame #(
    .FRAME_TIMEOUT(FRAME_TIMEOUT),
    .SLAVE_ID(8'h01)
) u_modbus_frame (
    .clk(clk),
    .rst_n(rst_n),
    .rx_data_i(rx_data),
    .rx_valid_i(rx_valid),
    .frame_data_o(frame_data),
    .frame_len_o(frame_len),
    .frame_done_o(frame_done),
    .frame_busy_o(frame_busy),
    .crc_error_o(crc_error),
    .address_error_o(address_error)
);

wire [15:0] reg_addr;
wire [15:0] reg_read_data;

wire        reg_write_en;
wire [15:0] reg_write_addr;
wire [15:0] reg_write_data;

motor_register u_motor_register (
    .clk(clk),
    .rst_n(rst_n),

    .reg_addr_i(reg_addr),
    .reg_read_data_o(reg_read_data),

    .reg_write_en_i(reg_write_en),
    .reg_write_addr_i(reg_write_addr),
    .reg_write_data_i(reg_write_data)
);

wire [7:0] response_byte;
wire       response_valid;
wire       tx_accept;

modbus_func #(
    .SLAVE_ID(8'h01),
    .REGISTER_COUNT(24)
) u_modbus_func (
    .clk(clk),
    .rst_n(rst_n),

    .frame_data_i(frame_data),
    .frame_done_i(frame_done),

    .reg_addr_o(reg_addr),
    .reg_read_data_i(reg_read_data),

    .reg_write_en_o(reg_write_en),
    .reg_write_addr_o(reg_write_addr),
    .reg_write_data_o(reg_write_data),

    .tx_accept_i(tx_accept),
    .response_byte_o(response_byte),
    .response_valid_o(response_valid)
);

wire tx_busy;
wire tx_done;
wire tx_start;

assign tx_start  = response_valid && !tx_busy;
assign tx_accept = tx_start;

intern_tx #(
    .CLK_FREQ(CLK_FREQ),
    .BAUD(BAUD)
) u_intern_tx (
    .clk(clk),
    .rst_n(rst_n),

    .tx_data_i(response_byte),
    .tx_start_i(tx_start),

    .uart_tx_o(intern_tx),
    .tx_busy_o(tx_busy),
    .tx_done_o(tx_done)
);

led_debug u_led_debug (
    .clk(clk),
    .rst_n(rst_n),

    .rx_valid(rx_valid),
    .frame_done(frame_done),
    .crc_error(crc_error),
    .address_error(address_error),
    .response_valid(response_valid),
    .tx_done(tx_done),

    .LED_Out(LED_Out)
);

endmodule