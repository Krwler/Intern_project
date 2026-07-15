module motor_timer(
    input  wire clk,
    input  wire rst_n,
    input  wire enable_i,
    output reg  update_tick_o
);

reg [7:0] counter;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        counter       <= 8'd0;
        update_tick_o <= 1'b0;
    end else begin
        update_tick_o <= 1'b0;

        if (!enable_i) begin
            counter <= 8'd0;
        end else if (counter == 8'd249) begin
            counter       <= 8'd0;
            update_tick_o <= 1'b1;
        end else begin
            counter <= counter + 8'd1;
        end
    end
end

endmodule