module led_debug(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx_valid,
    input  wire       frame_done,
    input  wire       crc_error,
    input  wire       address_error,
    input  wire       response_valid,
    input  wire       tx_done,
    output wire [5:0] LED_Out
);

reg [4:0]  led_status;
reg [23:0] build_counter;

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        led_status    <= 5'b00000;
        build_counter <= 24'd0;
    end
    else begin
        build_counter <= build_counter + 1'b1;

        if(frame_done)
            led_status[0] <= 1'b1;

        if(crc_error)
            led_status[1] <= 1'b1;

        if(address_error)
            led_status[2] <= 1'b1;

        if(response_valid)
            led_status[3] <= 1'b1;

        if(tx_done)
            led_status[4] <= 1'b1;
    end
end

assign LED_Out[0] = build_counter[23];
assign LED_Out[1] = led_status[0];
assign LED_Out[2] = led_status[1];
assign LED_Out[3] = led_status[2];
assign LED_Out[4] = led_status[3];
assign LED_Out[5] = led_status[4];

endmodule