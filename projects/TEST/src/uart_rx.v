module uart_rx #(
    parameter UART_BPS = 115200,
    parameter CLK_FREQ = 50000000
)(
    input sys_clk, sys_rst_n, rx,
    output reg [7:0] po_data,
    output reg po_flag
);
    localparam BIT_CYCLES = CLK_FREQ / UART_BPS;
    localparam IDLE = 0, START = 1, DATA = 2, STOP = 3, RECOVER = 4;
    reg [1:0] sync_rx;
    reg [2:0] state;
    reg [31:0] count;
    reg [2:0] bit_index;
    reg [7:0] data;
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) sync_rx <= 2'b11;
        else sync_rx <= {sync_rx[0], rx};
    end
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            state <= IDLE; count <= 0; bit_index <= 0;
            data <= 0; po_data <= 0; po_flag <= 0;
        end else begin
            po_flag <= 0;
            case (state)
                IDLE: if (!sync_rx[1]) begin
                    state <= START;
                    count <= BIT_CYCLES / 2 - 1;
                end
                START: if (count != 0) count <= count - 1'b1;
                else if (sync_rx[1]) state <= IDLE;
                else begin
                    state <= DATA; count <= BIT_CYCLES - 1; bit_index <= 0;
                end
                DATA: if (count != 0) count <= count - 1'b1;
                else begin
                    data[bit_index] <= sync_rx[1];
                    count <= BIT_CYCLES - 1;
                    if (bit_index == 7) state <= STOP;
                    else bit_index <= bit_index + 1'b1;
                end
                STOP: if (count != 0) count <= count - 1'b1;
                else if (sync_rx[1]) begin
                    po_data <= data; po_flag <= 1; state <= IDLE;
                end else state <= RECOVER;
                RECOVER: if (sync_rx[1]) state <= IDLE;
                default: state <= IDLE;
            endcase
        end
    end
endmodule
