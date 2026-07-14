module modbus_func #(
    parameter [7:0] SLAVE_ID = 8'h01,
    parameter integer REGISTER_COUNT = 24
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [63:0] frame_data_i,
    input  wire        frame_done_i,

    output reg  [15:0] reg_addr_o,
    input  wire [15:0] reg_read_data_i,

    input  wire        tx_accept_i,
    output reg  [7:0]  response_byte_o,
    output reg         response_valid_o
);

localparam [2:0] IDLE      = 3'd0;
localparam [2:0] READ_WAIT = 3'd1;
localparam [2:0] READ_DATA = 3'd2;
localparam [2:0] SEND_RESP = 3'd3;

localparam [7:0] FUNC_READ_HOLDING = 8'h03;
localparam [7:0] EX_ILLEGAL_FUNC    = 8'h01;
localparam [7:0] EX_ILLEGAL_ADDR    = 8'h02;

localparam integer MAX_READ_QUANTITY = 24;

reg [2:0] state;

reg [7:0] response_buffer [0:63];
reg [5:0] response_length;
reg [5:0] response_index;

reg [15:0] read_quantity;
reg [15:0] read_index;
reg [5:0]  byte_count;

reg [15:0] response_crc;

wire [7:0] request_id;
wire [7:0] request_func;
wire [15:0] request_addr;
wire [15:0] request_quantity;

wire [7:0] response_byte_count;

wire [15:0] response_header_crc;
wire [15:0] read_crc_high;
wire [15:0] read_crc_next;

wire [15:0] illegal_func_crc;
wire [15:0] illegal_addr_crc;

function [15:0] crc16_byte;
    input [15:0] crc_in;
    input [7:0]  data_in;

    integer i;
    reg [15:0] crc;

    begin
        crc = crc_in ^ {8'h00, data_in};

        for(i = 0; i < 8; i = i + 1) begin
            if(crc[0])
                crc = (crc >> 1) ^ 16'hA001;
            else
                crc = crc >> 1;
        end

        crc16_byte = crc;
    end
endfunction

function read_range_valid;
    input [15:0] start_addr;
    input [15:0] quantity;

    reg [16:0] end_addr;

    begin
        end_addr =
            {1'b0, start_addr} +
            {1'b0, quantity};

        read_range_valid =
            (quantity >= 16'd1) &&
            (quantity <= MAX_READ_QUANTITY) &&
            (start_addr < REGISTER_COUNT) &&
            (end_addr <= REGISTER_COUNT);
    end
endfunction

assign request_id = frame_data_i[7:0];

assign request_func = frame_data_i[15:8];

assign request_addr = {
    frame_data_i[23:16],
    frame_data_i[31:24]
};

assign request_quantity = {
    frame_data_i[39:32],
    frame_data_i[47:40]
};

assign response_byte_count =
    request_quantity[7:0] << 1;

assign response_header_crc =
    crc16_byte(
        crc16_byte(
            crc16_byte(
                16'hFFFF,
                request_id
            ),
            FUNC_READ_HOLDING
        ),
        response_byte_count
    );

assign read_crc_high =
    crc16_byte(
        response_crc,
        reg_read_data_i[15:8]
    );

assign read_crc_next =
    crc16_byte(
        read_crc_high,
        reg_read_data_i[7:0]
    );

assign illegal_func_crc =
    crc16_byte(
        crc16_byte(
            crc16_byte(
                16'hFFFF,
                request_id
            ),
            request_func | 8'h80
        ),
        EX_ILLEGAL_FUNC
    );

assign illegal_addr_crc =
    crc16_byte(
        crc16_byte(
            crc16_byte(
                16'hFFFF,
                request_id
            ),
            request_func | 8'h80
        ),
        EX_ILLEGAL_ADDR
    );

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        state <= IDLE;

        reg_addr_o <= 16'd0;

        response_length <= 6'd0;
        response_index  <= 6'd0;

        read_quantity <= 16'd0;
        read_index    <= 16'd0;
        byte_count    <= 6'd0;

        response_crc <= 16'hFFFF;

        response_byte_o  <= 8'd0;
        response_valid_o <= 1'b0;
    end
    else begin
        case(state)

            IDLE: begin
                response_valid_o <= 1'b0;
                response_index   <= 6'd0;

                if(frame_done_i) begin
                    if(request_id != SLAVE_ID) begin
                        state <= IDLE;
                    end
                    else if(request_func != FUNC_READ_HOLDING) begin
                        response_buffer[0] <= request_id;
                        response_buffer[1] <= request_func | 8'h80;
                        response_buffer[2] <= EX_ILLEGAL_FUNC;
                        response_buffer[3] <= illegal_func_crc[7:0];
                        response_buffer[4] <= illegal_func_crc[15:8];

                        response_length <= 6'd5;
                        response_index  <= 6'd0;

                        state <= SEND_RESP;
                    end
                    else if(!read_range_valid(
                        request_addr,
                        request_quantity
                    )) begin
                        response_buffer[0] <= request_id;
                        response_buffer[1] <= request_func | 8'h80;
                        response_buffer[2] <= EX_ILLEGAL_ADDR;
                        response_buffer[3] <= illegal_addr_crc[7:0];
                        response_buffer[4] <= illegal_addr_crc[15:8];

                        response_length <= 6'd5;
                        response_index  <= 6'd0;

                        state <= SEND_RESP;
                    end
                    else begin
                        response_buffer[0] <= request_id;
                        response_buffer[1] <= FUNC_READ_HOLDING;
                        response_buffer[2] <= response_byte_count;

                        response_crc <= response_header_crc;

                        reg_addr_o <= request_addr;

                        read_quantity <= request_quantity;
                        read_index    <= 16'd0;
                        byte_count    <= response_byte_count[5:0];

                        response_index <= 6'd0;

                        state <= READ_WAIT;
                    end
                end
            end

            READ_WAIT: begin
                response_valid_o <= 1'b0;
                state <= READ_DATA;
            end

            READ_DATA: begin
                response_valid_o <= 1'b0;

                response_buffer[
                    6'd3 + {read_index[4:0], 1'b0}
                ] <= reg_read_data_i[15:8];

                response_buffer[
                    6'd4 + {read_index[4:0], 1'b0}
                ] <= reg_read_data_i[7:0];

                if(read_index == read_quantity - 16'd1) begin
                    response_buffer[
                        6'd3 + byte_count
                    ] <= read_crc_next[7:0];

                    response_buffer[
                        6'd4 + byte_count
                    ] <= read_crc_next[15:8];

                    response_crc <= read_crc_next;

                    response_length <=
                        6'd5 + byte_count;

                    response_index <= 6'd0;

                    state <= SEND_RESP;
                end
                else begin
                    response_crc <= read_crc_next;

                    read_index <= read_index + 16'd1;
                    reg_addr_o <= reg_addr_o + 16'd1;

                    state <= READ_WAIT;
                end
            end

            SEND_RESP: begin
                if(!response_valid_o) begin
                    response_byte_o <=
                        response_buffer[response_index];

                    response_valid_o <= 1'b1;
                end
                else if(tx_accept_i) begin
                    if(response_index ==
                       response_length - 6'd1) begin

                        response_index   <= 6'd0;
                        response_valid_o <= 1'b0;

                        state <= IDLE;
                    end
                    else begin
                        response_index <=
                            response_index + 6'd1;

                        response_byte_o <=
                            response_buffer[
                                response_index + 6'd1
                            ];

                        response_valid_o <= 1'b1;
                    end
                end
            end

            default: begin
                state <= IDLE;

                response_index   <= 6'd0;
                response_valid_o <= 1'b0;
            end

        endcase
    end
end

endmodule