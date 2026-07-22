module motor_model(
    input wire clk,
    input wire rst_n,
    input wire enable_i,
    input wire model_reset_i,
    input wire update_tick_i,
    input wire signed [31:0] r_i,
    input wire signed [31:0] l_i,
    input wire signed [31:0] j_i,
    input wire signed [31:0] b_i,
    input wire signed [31:0] kt_i,
    input wire signed [31:0] ke_i,
    input wire signed [31:0] va_i,
    input wire signed [31:0] tl_i,
    output reg signed [31:0] current_o,
    output reg signed [31:0] speed_o,
    output reg update_done_o
);

localparam [3:0] IDLE         = 4'd0;
localparam [3:0] MUL_RI       = 4'd1;
localparam [3:0] MUL_KE       = 4'd2;
localparam [3:0] CALC_ELEC    = 4'd3;
localparam [3:0] MUL_L        = 4'd4;
localparam [3:0] DIV_CUR_INIT = 4'd5;
localparam [3:0] DIV_CUR_RUN  = 4'd6;
localparam [3:0] MUL_KT       = 4'd7;
localparam [3:0] MUL_B        = 4'd8;
localparam [3:0] CALC_MECH    = 4'd9;
localparam [3:0] MUL_J        = 4'd10;
localparam [3:0] DIV_SPD_INIT = 4'd11;
localparam [3:0] DIV_SPD_RUN  = 4'd12;
localparam [3:0] UPDATE_STATE = 4'd13;

localparam [31:0] STEP_DIVISOR = 32'd100000;
localparam signed [31:0] CURRENT_LIMIT_Q16 = 32'sd6554;

reg [3:0] state;

reg signed [31:0] r_latched;
reg signed [31:0] l_latched;
reg signed [31:0] j_latched;
reg signed [31:0] b_latched;
reg signed [31:0] kt_latched;
reg signed [31:0] ke_latched;
reg signed [31:0] va_latched;
reg signed [31:0] tl_latched;

reg signed [31:0] current_latched;
reg signed [31:0] speed_latched;

reg signed [31:0] ri_term;
reg signed [31:0] kew_term;
reg signed [31:0] kti_term;
reg signed [31:0] bw_term;
reg signed [31:0] electrical_term;
reg signed [31:0] mechanical_term;

reg signed [63:0] current_denominator;
reg signed [63:0] speed_denominator;
reg signed [63:0] current_delta;
reg signed [63:0] speed_delta;

reg signed [31:0] mult_a;
reg signed [31:0] mult_b;
wire signed [63:0] mult_product;

reg [63:0] div_dividend;
reg [63:0] div_divisor;
reg [64:0] div_remainder;
reg [63:0] div_quotient;
reg [5:0] div_count;
reg div_negative;

reg [64:0] div_remainder_shift;
reg [64:0] div_remainder_next;
reg [63:0] div_quotient_next;

wire signed [63:0] electrical_numerator;
wire signed [63:0] mechanical_numerator;

assign mult_product = $signed(mult_a) * $signed(mult_b);

assign electrical_numerator =
    {{32{electrical_term[31]}}, electrical_term} <<< 16;

assign mechanical_numerator =
    {{32{mechanical_term[31]}}, mechanical_term} <<< 16;

function signed [31:0] sat32;
    input signed [63:0] value_i;
    begin
        if(value_i > 64'sh000000007FFFFFFF)
            sat32 = 32'sh7FFFFFFF;
        else if(value_i < 64'shFFFFFFFF80000000)
            sat32 = 32'sh80000000;
        else
            sat32 = value_i[31:0];
    end
endfunction

function signed [31:0] limit_current;
    input signed [31:0] value_i;
    begin
        if(value_i > CURRENT_LIMIT_Q16)
            limit_current = CURRENT_LIMIT_Q16;
        else if(value_i < -CURRENT_LIMIT_Q16)
            limit_current = -CURRENT_LIMIT_Q16;
        else
            limit_current = value_i;
    end
endfunction

function [63:0] abs64;
    input signed [63:0] value_i;
    begin
        if(value_i[63])
            abs64 = (~value_i) + 64'd1;
        else
            abs64 = value_i;
    end
endfunction

always @(*) begin
    mult_a = 32'sd0;
    mult_b = 32'sd0;

    case(state)
        MUL_RI: begin
            mult_a = r_latched;
            mult_b = current_latched;
        end

        MUL_KE: begin
            mult_a = ke_latched;
            mult_b = speed_latched;
        end

        MUL_L: begin
            mult_a = l_latched;
            mult_b = STEP_DIVISOR;
        end

        MUL_KT: begin
            mult_a = kt_latched;
            mult_b = current_latched;
        end

        MUL_B: begin
            mult_a = b_latched;
            mult_b = speed_latched;
        end

        MUL_J: begin
            mult_a = j_latched;
            mult_b = STEP_DIVISOR;
        end

        default: begin
            mult_a = 32'sd0;
            mult_b = 32'sd0;
        end
    endcase
end

always @(*) begin
    div_remainder_shift = div_remainder << 1;
    div_remainder_shift[0] = div_dividend[63];

    if(div_remainder_shift >= {1'b0, div_divisor}) begin
        div_remainder_next =
            div_remainder_shift - {1'b0, div_divisor};

        div_quotient_next =
            {div_quotient[62:0], 1'b1};
    end else begin
        div_remainder_next = div_remainder_shift;

        div_quotient_next =
            {div_quotient[62:0], 1'b0};
    end
end

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        state <= IDLE;

        current_o <= 32'sd0;
        speed_o <= 32'sd0;
        update_done_o <= 1'b0;

        r_latched <= 32'sd0;
        l_latched <= 32'sd0;
        j_latched <= 32'sd0;
        b_latched <= 32'sd0;
        kt_latched <= 32'sd0;
        ke_latched <= 32'sd0;
        va_latched <= 32'sd0;
        tl_latched <= 32'sd0;

        current_latched <= 32'sd0;
        speed_latched <= 32'sd0;

        ri_term <= 32'sd0;
        kew_term <= 32'sd0;
        kti_term <= 32'sd0;
        bw_term <= 32'sd0;
        electrical_term <= 32'sd0;
        mechanical_term <= 32'sd0;

        current_denominator <= 64'sd0;
        speed_denominator <= 64'sd0;
        current_delta <= 64'sd0;
        speed_delta <= 64'sd0;

        div_dividend <= 64'd0;
        div_divisor <= 64'd0;
        div_remainder <= 65'd0;
        div_quotient <= 64'd0;
        div_count <= 6'd0;
        div_negative <= 1'b0;
    end else if(model_reset_i) begin
        state <= IDLE;

        current_o <= 32'sd0;
        speed_o <= 32'sd0;
        update_done_o <= 1'b0;

        r_latched <= 32'sd0;
        l_latched <= 32'sd0;
        j_latched <= 32'sd0;
        b_latched <= 32'sd0;
        kt_latched <= 32'sd0;
        ke_latched <= 32'sd0;
        va_latched <= 32'sd0;
        tl_latched <= 32'sd0;

        current_latched <= 32'sd0;
        speed_latched <= 32'sd0;

        ri_term <= 32'sd0;
        kew_term <= 32'sd0;
        kti_term <= 32'sd0;
        bw_term <= 32'sd0;
        electrical_term <= 32'sd0;
        mechanical_term <= 32'sd0;

        current_denominator <= 64'sd0;
        speed_denominator <= 64'sd0;
        current_delta <= 64'sd0;
        speed_delta <= 64'sd0;

        div_dividend <= 64'd0;
        div_divisor <= 64'd0;
        div_remainder <= 65'd0;
        div_quotient <= 64'd0;
        div_count <= 6'd0;
        div_negative <= 1'b0;
    end else if(!enable_i) begin
        state <= IDLE;
        update_done_o <= 1'b0;

        current_latched <= current_o;
        speed_latched <= speed_o;

        ri_term <= 32'sd0;
        kew_term <= 32'sd0;
        kti_term <= 32'sd0;
        bw_term <= 32'sd0;
        electrical_term <= 32'sd0;
        mechanical_term <= 32'sd0;

        current_denominator <= 64'sd0;
        speed_denominator <= 64'sd0;
        current_delta <= 64'sd0;
        speed_delta <= 64'sd0;

        div_dividend <= 64'd0;
        div_divisor <= 64'd0;
        div_remainder <= 65'd0;
        div_quotient <= 64'd0;
        div_count <= 6'd0;
        div_negative <= 1'b0;
    end else begin
        update_done_o <= 1'b0;

        case(state)
            IDLE: begin
                if(update_tick_i) begin
                    r_latched <= r_i;
                    l_latched <= l_i;
                    j_latched <= j_i;
                    b_latched <= b_i;
                    kt_latched <= kt_i;
                    ke_latched <= ke_i;
                    va_latched <= va_i;
                    tl_latched <= tl_i;

                    current_latched <= current_o;
                    speed_latched <= speed_o;

                    state <= MUL_RI;
                end
            end

            MUL_RI: begin
                ri_term <= sat32(mult_product >>> 16);
                state <= MUL_KE;
            end

            MUL_KE: begin
                kew_term <= sat32(mult_product >>> 16);
                state <= CALC_ELEC;
            end

            CALC_ELEC: begin
                electrical_term <= sat32(
                    {{32{va_latched[31]}}, va_latched}
                    - {{32{ri_term[31]}}, ri_term}
                    - {{32{kew_term[31]}}, kew_term}
                );

                state <= MUL_L;
            end

            MUL_L: begin
                current_denominator <= mult_product;
                state <= DIV_CUR_INIT;
            end

            DIV_CUR_INIT: begin
                if(
                    l_latched <= 32'sd0 ||
                    current_denominator == 64'sd0
                ) begin
                    current_delta <= 64'sd0;
                    state <= MUL_KT;
                end else begin
                    div_dividend <= abs64(electrical_numerator);
                    div_divisor <= abs64(current_denominator);
                    div_remainder <= 65'd0;
                    div_quotient <= 64'd0;
                    div_count <= 6'd0;

                    div_negative <=
                        electrical_numerator[63] ^
                        current_denominator[63];

                    state <= DIV_CUR_RUN;
                end
            end

            DIV_CUR_RUN: begin
                div_remainder <= div_remainder_next;
                div_dividend <= {div_dividend[62:0], 1'b0};
                div_quotient <= div_quotient_next;

                if(div_count == 6'd63) begin
                    if(div_negative)
                        current_delta <= -$signed(div_quotient_next);
                    else
                        current_delta <= $signed(div_quotient_next);

                    state <= MUL_KT;
                end else begin
                    div_count <= div_count + 6'd1;
                end
            end

            MUL_KT: begin
                kti_term <= sat32(mult_product >>> 16);
                state <= MUL_B;
            end

            MUL_B: begin
                bw_term <= sat32(mult_product >>> 16);
                state <= CALC_MECH;
            end

            CALC_MECH: begin
                mechanical_term <= sat32(
                    {{32{kti_term[31]}}, kti_term}
                    - {{32{bw_term[31]}}, bw_term}
                    - {{32{tl_latched[31]}}, tl_latched}
                );

                state <= MUL_J;
            end

            MUL_J: begin
                speed_denominator <= mult_product;
                state <= DIV_SPD_INIT;
            end

            DIV_SPD_INIT: begin
                if(
                    j_latched <= 32'sd0 ||
                    speed_denominator == 64'sd0
                ) begin
                    speed_delta <= 64'sd0;
                    state <= UPDATE_STATE;
                end else begin
                    div_dividend <= abs64(mechanical_numerator);
                    div_divisor <= abs64(speed_denominator);
                    div_remainder <= 65'd0;
                    div_quotient <= 64'd0;
                    div_count <= 6'd0;

                    div_negative <=
                        mechanical_numerator[63] ^
                        speed_denominator[63];

                    state <= DIV_SPD_RUN;
                end
            end

            DIV_SPD_RUN: begin
                div_remainder <= div_remainder_next;
                div_dividend <= {div_dividend[62:0], 1'b0};
                div_quotient <= div_quotient_next;

                if(div_count == 6'd63) begin
                    if(div_negative)
                        speed_delta <= -$signed(div_quotient_next);
                    else
                        speed_delta <= $signed(div_quotient_next);

                    state <= UPDATE_STATE;
                end else begin
                    div_count <= div_count + 6'd1;
                end
            end

            UPDATE_STATE: begin
                current_o <= limit_current(
                    sat32(
                        {{32{current_latched[31]}}, current_latched}
                        + current_delta
                    )
                );

                speed_o <= sat32(
                    {{32{speed_latched[31]}}, speed_latched}
                    + speed_delta
                );

                update_done_o <= 1'b1;
                state <= IDLE;
            end

            default: begin
                state <= IDLE;
            end
        endcase
    end
end

endmodule