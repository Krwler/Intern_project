module led_debug #(
    parameter integer EVENT_PULSE_CYCLES = 32
)(
    input  wire       clk,
    input  wire       rst_n,

    input  wire       rx_valid_i,
    input  wire       frame_done_i,
    input  wire       response_valid_i,
    input  wire       tx_done_i,

    output wire [5:0] LED_Out
);

reg [23:0] build_counter;

reg [7:0] rx_pulse_count;
reg [7:0] frame_pulse_count;
reg [7:0] tx_pulse_count;

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        build_counter     <= 24'd0;
        rx_pulse_count    <= 8'd0;
        frame_pulse_count <= 8'd0;
        tx_pulse_count    <= 8'd0;
    end
    else begin
        build_counter <= build_counter + 1'b1;

        if(rx_valid_i)
            rx_pulse_count <= EVENT_PULSE_CYCLES;
        else if(rx_pulse_count != 8'd0)
            rx_pulse_count <= rx_pulse_count - 1'b1;

        if(frame_done_i)
            frame_pulse_count <= EVENT_PULSE_CYCLES;
        else if(frame_pulse_count != 8'd0)
            frame_pulse_count <= frame_pulse_count - 1'b1;

        if(tx_done_i)
            tx_pulse_count <= EVENT_PULSE_CYCLES;
        else if(tx_pulse_count != 8'd0)
            tx_pulse_count <= tx_pulse_count - 1'b1;
    end
end

assign LED_Out[0] = (tx_pulse_count != 8'd0);//build_counter[23];
assign LED_Out[1] = response_valid_i;//clk;
assign LED_Out[2] = (rx_pulse_count != 8'd0);
assign LED_Out[3] = (frame_pulse_count != 8'd0);
assign LED_Out[4] = response_valid_i;
assign LED_Out[5] = (tx_pulse_count != 8'd0);

endmodule