module modbus_func #(
    parameter [7:0] SLAVE_ID = 8'h01,
    parameter integer REGISTER_COUNT = 24
)(
    input  wire         clk,
    input  wire         rst_n,

    input  wire [511:0] frame_data_i,
    input  wire         frame_done_i,

    output reg  [15:0]  reg_addr_o,
    input  wire [15:0]  reg_read_data_i,

    output reg           reg_write_en_o,
    output reg  [15:0]  reg_write_addr_o,
    output reg  [15:0]  reg_write_data_o,

    output reg           state_snapshot_o,

    input  wire          tx_accept_i,
    output reg  [7:0]    response_byte_o,
    output reg           response_valid_o
);

localparam [2:0] IDLE            = 3'd0;
localparam [2:0] READ_WAIT       = 3'd1;
localparam [2:0] READ_DATA       = 3'd2;
localparam [2:0] SEND_RESP       = 3'd3;
localparam [2:0] WRITE_MULTI     = 3'd4;
localparam [2:0] WRITE_READ_PREP = 3'd5;

localparam [7:0] FUNC_READ_HOLDING       = 8'h03;
localparam [7:0] FUNC_WRITE_SINGLE       = 8'h06;
localparam [7:0] FUNC_WRITE_MULTIPLE     = 8'h10;
localparam [7:0] FUNC_READ_WRITE_MULTIPLE = 8'h17;

localparam [7:0] EX_ILLEGAL_FUNC  = 8'h01;
localparam [7:0] EX_ILLEGAL_ADDR  = 8'h02;
localparam [7:0] EX_ILLEGAL_VALUE = 8'h03;

reg [2:0] state;

reg [7:0] response_buffer [0:63];
reg [5:0] response_length;
reg [5:0] response_index;

reg [15:0] read_start_addr;
reg [15:0] read_quantity;
reg [15:0] read_index;
reg [5:0] response_byte_count;
reg [15:0] response_crc;

reg [15:0] write_buffer [0:REGISTER_COUNT-1];
reg [15:0] write_start_addr;
reg [15:0] write_quantity;
reg [15:0] write_index;

reg read_write_mode;

integer buffer_index;

wire [7:0] request_id;
wire [7:0] request_func;
wire [15:0] request_addr;
wire [15:0] request_value;
wire [15:0] request_quantity;
wire [7:0] request_byte_count;

wire [15:0] rw_read_addr;
wire [15:0] rw_read_quantity;
wire [15:0] rw_write_addr;
wire [15:0] rw_write_quantity;
wire [7:0] rw_byte_count;

wire [15:0] read_crc_high;
wire [15:0] read_crc_next;

assign request_id = frame_data_i[7:0];
assign request_func = frame_data_i[15:8];

assign request_addr = {
    frame_data_i[23:16],
    frame_data_i[31:24]
};

assign request_value = {
    frame_data_i[39:32],
    frame_data_i[47:40]
};

assign request_quantity = {
    frame_data_i[39:32],
    frame_data_i[47:40]
};

assign request_byte_count = frame_data_i[55:48];

assign rw_read_addr = {
    frame_data_i[23:16],
    frame_data_i[31:24]
};

assign rw_read_quantity = {
    frame_data_i[39:32],
    frame_data_i[47:40]
};

assign rw_write_addr = {
    frame_data_i[55:48],
    frame_data_i[63:56]
};

assign rw_write_quantity = {
    frame_data_i[71:64],
    frame_data_i[79:72]
};

assign rw_byte_count = frame_data_i[87:80];

function [15:0] crc16_byte;
    input [15:0] crc_in;
    input [7:0] data_in;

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
            (quantity <= REGISTER_COUNT) &&
            (start_addr < REGISTER_COUNT) &&
            (end_addr <= REGISTER_COUNT);
    end
endfunction

function write_addr_valid;
    input [15:0] write_addr;

    begin
        case(write_addr)
            16'h0000,
            16'h0002, 16'h0003,
            16'h0004, 16'h0005,
            16'h0006, 16'h0007,
            16'h0008, 16'h0009,
            16'h000A, 16'h000B,
            16'h000C, 16'h000D,
            16'h000E, 16'h000F,
            16'h0010, 16'h0011,
            16'h0016:
                write_addr_valid = 1'b1;

            default:
                write_addr_valid = 1'b0;
        endcase
    end
endfunction

function write_range_valid;
    input [15:0] start_addr;
    input [15:0] quantity;

    integer i;
    reg [16:0] end_addr;
    reg valid;

    begin
        end_addr =
            {1'b0, start_addr} +
            {1'b0, quantity};

        valid = 1'b1;

        if(quantity < 16'd1)
            valid = 1'b0;
        else if(quantity > REGISTER_COUNT)
            valid = 1'b0;
        else if(start_addr >= REGISTER_COUNT)
            valid = 1'b0;
        else if(end_addr > REGISTER_COUNT)
            valid = 1'b0;
        else begin
            for(i = 0; i < REGISTER_COUNT; i = i + 1) begin
                if(i < quantity) begin
                    if(!write_addr_valid(start_addr + i))
                        valid = 1'b0;
                end
            end
        end

        write_range_valid = valid;
    end
endfunction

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

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        state <= IDLE;

        reg_addr_o <= 16'd0;

        reg_write_en_o <= 1'b0;
        reg_write_addr_o <= 16'd0;
        reg_write_data_o <= 16'd0;

        state_snapshot_o <= 1'b0;

        response_length <= 6'd0;
        response_index <= 6'd0;

        read_start_addr <= 16'd0;
        read_quantity <= 16'd0;
        read_index <= 16'd0;
        response_byte_count <= 6'd0;
        response_crc <= 16'hFFFF;

        write_start_addr <= 16'd0;
        write_quantity <= 16'd0;
        write_index <= 16'd0;

        read_write_mode <= 1'b0;

        response_byte_o <= 8'd0;
        response_valid_o <= 1'b0;
    end else begin
        reg_write_en_o <= 1'b0;
        state_snapshot_o <= 1'b0;

        case(state)
            IDLE: begin
                response_valid_o <= 1'b0;
                response_index <= 6'd0;

                if(frame_done_i) begin
                    if(request_id != SLAVE_ID) begin
                        state <= IDLE;
                    end else if(
                        request_func == FUNC_READ_HOLDING
                    ) begin
                        read_write_mode <= 1'b0;

                        if(!read_range_valid(
                            request_addr,
                            request_quantity
                        )) begin
                            response_buffer[0] <= request_id;
                            response_buffer[1] <=
                                FUNC_READ_HOLDING | 8'h80;
                            response_buffer[2] <=
                                EX_ILLEGAL_ADDR;

                            response_crc =
                                crc16_byte(
                                    crc16_byte(
                                        crc16_byte(
                                            16'hFFFF,
                                            request_id
                                        ),
                                        FUNC_READ_HOLDING |
                                        8'h80
                                    ),
                                    EX_ILLEGAL_ADDR
                                );

                            response_buffer[3] <=
                                response_crc[7:0];
                            response_buffer[4] <=
                                response_crc[15:8];

                            response_length <= 6'd5;
                            response_index <= 6'd0;

                            state <= SEND_RESP;
                        end else begin
                            response_buffer[0] <=
                                request_id;

                            response_buffer[1] <=
                                FUNC_READ_HOLDING;

                            response_buffer[2] <=
                                request_quantity[7:0] << 1;

                            response_crc <=
                                crc16_byte(
                                    crc16_byte(
                                        crc16_byte(
                                            16'hFFFF,
                                            request_id
                                        ),
                                        FUNC_READ_HOLDING
                                    ),
                                    request_quantity[7:0] << 1
                                );

                            read_start_addr <= request_addr;
                            reg_addr_o <= request_addr;

                            read_quantity <= request_quantity;
                            read_index <= 16'd0;

                            response_byte_count <=
                                request_quantity[5:0] << 1;

                            state_snapshot_o <= 1'b1;

                            state <= READ_WAIT;
                        end
                    end else if(
                        request_func == FUNC_WRITE_SINGLE
                    ) begin
                        read_write_mode <= 1'b0;

                        if(!write_addr_valid(request_addr)) begin
                            response_buffer[0] <= request_id;
                            response_buffer[1] <=
                                FUNC_WRITE_SINGLE | 8'h80;
                            response_buffer[2] <=
                                EX_ILLEGAL_ADDR;

                            response_crc =
                                crc16_byte(
                                    crc16_byte(
                                        crc16_byte(
                                            16'hFFFF,
                                            request_id
                                        ),
                                        FUNC_WRITE_SINGLE |
                                        8'h80
                                    ),
                                    EX_ILLEGAL_ADDR
                                );

                            response_buffer[3] <=
                                response_crc[7:0];
                            response_buffer[4] <=
                                response_crc[15:8];

                            response_length <= 6'd5;
                            response_index <= 6'd0;

                            state <= SEND_RESP;
                        end else begin
                            reg_write_addr_o <= request_addr;
                            reg_write_data_o <= request_value;
                            reg_write_en_o <= 1'b1;

                            response_buffer[0] <=
                                frame_data_i[7:0];

                            response_buffer[1] <=
                                frame_data_i[15:8];

                            response_buffer[2] <=
                                frame_data_i[23:16];

                            response_buffer[3] <=
                                frame_data_i[31:24];

                            response_buffer[4] <=
                                frame_data_i[39:32];

                            response_buffer[5] <=
                                frame_data_i[47:40];

                            response_buffer[6] <=
                                frame_data_i[55:48];

                            response_buffer[7] <=
                                frame_data_i[63:56];

                            response_length <= 6'd8;
                            response_index <= 6'd0;

                            state <= SEND_RESP;
                        end
                    end else if(
                        request_func == FUNC_WRITE_MULTIPLE
                    ) begin
                        read_write_mode <= 1'b0;

                        if(
                            (request_quantity < 16'd1) ||
                            (request_quantity > REGISTER_COUNT) ||
                            ({8'd0, request_byte_count} !=
                             (request_quantity << 1))
                        ) begin
                            response_buffer[0] <= request_id;
                            response_buffer[1] <=
                                FUNC_WRITE_MULTIPLE | 8'h80;
                            response_buffer[2] <=
                                EX_ILLEGAL_VALUE;

                            response_crc =
                                crc16_byte(
                                    crc16_byte(
                                        crc16_byte(
                                            16'hFFFF,
                                            request_id
                                        ),
                                        FUNC_WRITE_MULTIPLE |
                                        8'h80
                                    ),
                                    EX_ILLEGAL_VALUE
                                );

                            response_buffer[3] <=
                                response_crc[7:0];
                            response_buffer[4] <=
                                response_crc[15:8];

                            response_length <= 6'd5;
                            response_index <= 6'd0;

                            state <= SEND_RESP;
                        end else if(
                            !write_range_valid(
                                request_addr,
                                request_quantity
                            )
                        ) begin
                            response_buffer[0] <= request_id;
                            response_buffer[1] <=
                                FUNC_WRITE_MULTIPLE | 8'h80;
                            response_buffer[2] <=
                                EX_ILLEGAL_ADDR;

                            response_crc =
                                crc16_byte(
                                    crc16_byte(
                                        crc16_byte(
                                            16'hFFFF,
                                            request_id
                                        ),
                                        FUNC_WRITE_MULTIPLE |
                                        8'h80
                                    ),
                                    EX_ILLEGAL_ADDR
                                );

                            response_buffer[3] <=
                                response_crc[7:0];
                            response_buffer[4] <=
                                response_crc[15:8];

                            response_length <= 6'd5;
                            response_index <= 6'd0;

                            state <= SEND_RESP;
                        end else begin
                            for(
                                buffer_index = 0;
                                buffer_index < REGISTER_COUNT;
                                buffer_index = buffer_index + 1
                            ) begin
                                write_buffer[buffer_index] <= {
                                    frame_data_i[
                                        56 +
                                        (buffer_index * 16)
                                        +: 8
                                    ],
                                    frame_data_i[
                                        64 +
                                        (buffer_index * 16)
                                        +: 8
                                    ]
                                };
                            end

                            write_start_addr <= request_addr;
                            write_quantity <= request_quantity;
                            write_index <= 16'd0;

                            response_buffer[0] <=
                                frame_data_i[7:0];

                            response_buffer[1] <=
                                frame_data_i[15:8];

                            response_buffer[2] <=
                                frame_data_i[23:16];

                            response_buffer[3] <=
                                frame_data_i[31:24];

                            response_buffer[4] <=
                                frame_data_i[39:32];

                            response_buffer[5] <=
                                frame_data_i[47:40];

                            response_crc =
                                crc16_byte(
                                    crc16_byte(
                                        crc16_byte(
                                            crc16_byte(
                                                crc16_byte(
                                                    crc16_byte(
                                                        16'hFFFF,
                                                        frame_data_i[7:0]
                                                    ),
                                                    frame_data_i[15:8]
                                                ),
                                                frame_data_i[23:16]
                                            ),
                                            frame_data_i[31:24]
                                        ),
                                        frame_data_i[39:32]
                                    ),
                                    frame_data_i[47:40]
                                );

                            response_buffer[6] <=
                                response_crc[7:0];

                            response_buffer[7] <=
                                response_crc[15:8];

                            response_length <= 6'd8;
                            response_index <= 6'd0;

                            state <= WRITE_MULTI;
                        end
                    end else if(
                        request_func ==
                        FUNC_READ_WRITE_MULTIPLE
                    ) begin
                        if(
                            (rw_read_quantity < 16'd1) ||
                            (rw_read_quantity > REGISTER_COUNT) ||
                            (rw_write_quantity < 16'd1) ||
                            (rw_write_quantity > REGISTER_COUNT) ||
                            ({8'd0, rw_byte_count} !=
                             (rw_write_quantity << 1))
                        ) begin
                            response_buffer[0] <= request_id;
                            response_buffer[1] <=
                                FUNC_READ_WRITE_MULTIPLE |
                                8'h80;
                            response_buffer[2] <=
                                EX_ILLEGAL_VALUE;

                            response_crc =
                                crc16_byte(
                                    crc16_byte(
                                        crc16_byte(
                                            16'hFFFF,
                                            request_id
                                        ),
                                        FUNC_READ_WRITE_MULTIPLE |
                                        8'h80
                                    ),
                                    EX_ILLEGAL_VALUE
                                );

                            response_buffer[3] <=
                                response_crc[7:0];

                            response_buffer[4] <=
                                response_crc[15:8];

                            response_length <= 6'd5;
                            response_index <= 6'd0;

                            read_write_mode <= 1'b0;
                            state <= SEND_RESP;
                        end else if(
                            !read_range_valid(
                                rw_read_addr,
                                rw_read_quantity
                            ) ||
                            !write_range_valid(
                                rw_write_addr,
                                rw_write_quantity
                            )
                        ) begin
                            response_buffer[0] <= request_id;
                            response_buffer[1] <=
                                FUNC_READ_WRITE_MULTIPLE |
                                8'h80;
                            response_buffer[2] <=
                                EX_ILLEGAL_ADDR;

                            response_crc =
                                crc16_byte(
                                    crc16_byte(
                                        crc16_byte(
                                            16'hFFFF,
                                            request_id
                                        ),
                                        FUNC_READ_WRITE_MULTIPLE |
                                        8'h80
                                    ),
                                    EX_ILLEGAL_ADDR
                                );

                            response_buffer[3] <=
                                response_crc[7:0];

                            response_buffer[4] <=
                                response_crc[15:8];

                            response_length <= 6'd5;
                            response_index <= 6'd0;

                            read_write_mode <= 1'b0;
                            state <= SEND_RESP;
                        end else begin
                            for(
                                buffer_index = 0;
                                buffer_index < REGISTER_COUNT;
                                buffer_index = buffer_index + 1
                            ) begin
                                write_buffer[buffer_index] <= {
                                    frame_data_i[
                                        88 +
                                        (buffer_index * 16)
                                        +: 8
                                    ],
                                    frame_data_i[
                                        96 +
                                        (buffer_index * 16)
                                        +: 8
                                    ]
                                };
                            end

                            write_start_addr <= rw_write_addr;
                            write_quantity <= rw_write_quantity;
                            write_index <= 16'd0;

                            read_start_addr <= rw_read_addr;
                            reg_addr_o <= rw_read_addr;

                            read_quantity <= rw_read_quantity;
                            read_index <= 16'd0;

                            response_byte_count <=
                                rw_read_quantity[5:0] << 1;

                            response_buffer[0] <= request_id;
                            response_buffer[1] <=
                                FUNC_READ_WRITE_MULTIPLE;
                            response_buffer[2] <=
                                rw_read_quantity[7:0] << 1;

                            response_crc <=
                                crc16_byte(
                                    crc16_byte(
                                        crc16_byte(
                                            16'hFFFF,
                                            request_id
                                        ),
                                        FUNC_READ_WRITE_MULTIPLE
                                    ),
                                    rw_read_quantity[7:0] << 1
                                );

                            response_index <= 6'd0;
                            read_write_mode <= 1'b1;

                            state <= WRITE_MULTI;
                        end
                    end else begin
                        response_buffer[0] <= request_id;
                        response_buffer[1] <=
                            request_func | 8'h80;
                        response_buffer[2] <=
                            EX_ILLEGAL_FUNC;

                        response_crc =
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

                        response_buffer[3] <=
                            response_crc[7:0];

                        response_buffer[4] <=
                            response_crc[15:8];

                        response_length <= 6'd5;
                        response_index <= 6'd0;

                        read_write_mode <= 1'b0;

                        state <= SEND_RESP;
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

                if(
                    read_index ==
                    read_quantity - 16'd1
                ) begin
                    response_buffer[
                        6'd3 + response_byte_count
                    ] <= read_crc_next[7:0];

                    response_buffer[
                        6'd4 + response_byte_count
                    ] <= read_crc_next[15:8];

                    response_length <=
                        6'd5 + response_byte_count;

                    response_index <= 6'd0;
                    response_crc <= read_crc_next;

                    state <= SEND_RESP;
                end else begin
                    response_crc <= read_crc_next;

                    read_index <=
                        read_index + 16'd1;

                    reg_addr_o <=
                        reg_addr_o + 16'd1;

                    state <= READ_WAIT;
                end
            end

            WRITE_MULTI: begin
                response_valid_o <= 1'b0;

                reg_write_addr_o <=
                    write_start_addr + write_index;

                reg_write_data_o <=
                    write_buffer[write_index];

                reg_write_en_o <= 1'b1;

                if(
                    write_index ==
                    write_quantity - 16'd1
                ) begin
                    response_index <= 6'd0;

                    if(read_write_mode)
                        state <= WRITE_READ_PREP;
                    else
                        state <= SEND_RESP;
                end else begin
                    write_index <=
                        write_index + 16'd1;
                end
            end

            WRITE_READ_PREP: begin
                response_valid_o <= 1'b0;

                reg_addr_o <= read_start_addr;
                read_index <= 16'd0;

                state_snapshot_o <= 1'b1;

                state <= READ_WAIT;
            end

            SEND_RESP: begin
                if(!response_valid_o) begin
                    response_byte_o <=
                        response_buffer[response_index];

                    response_valid_o <= 1'b1;
                end else if(tx_accept_i) begin
                    if(
                        response_index ==
                        response_length - 6'd1
                    ) begin
                        response_index <= 6'd0;
                        response_valid_o <= 1'b0;

                        read_write_mode <= 1'b0;

                        state <= IDLE;
                    end else begin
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

                response_index <= 6'd0;
                response_valid_o <= 1'b0;

                reg_write_en_o <= 1'b0;
                state_snapshot_o <= 1'b0;

                read_write_mode <= 1'b0;
            end
        endcase
    end
end

endmodule