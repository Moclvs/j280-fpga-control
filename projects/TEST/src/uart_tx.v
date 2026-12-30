module uart_tx #(
    parameter UART_BPS = 115200,
    parameter CLK_FREQ = 50000000
)(
    input sys_clk, sys_rst_n,
    input [7:0] pi_data,
    input pi_flag,
    output tx,
    output reg pi_done
);
    localparam BIT_CYCLES = CLK_FREQ / UART_BPS;
    reg [31:0] count;
    reg [3:0] bit_index;
    reg [9:0] frame;
    reg busy;
    assign tx = busy ? frame[0] : 1'b1;
    always @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            count <= 0; bit_index <= 0; frame <= 10'h3ff;
            busy <= 0; pi_done <= 0;
        end else begin
            pi_done <= 0;
            if (!busy) begin
                if (pi_flag) begin
                    frame <= {1'b1, pi_data, 1'b0};
                    count <= BIT_CYCLES - 1;
                    bit_index <= 0;
                    busy <= 1;
                end
            end else if (count != 0) count <= count - 1'b1;
            else if (bit_index == 9) begin
                // Done only AFTER the complete stop bit.
                busy <= 0;
                pi_done <= 1;
            end else begin
                frame <= {1'b1, frame[9:1]};
                count <= BIT_CYCLES - 1;
                bit_index <= bit_index + 1'b1;
            end
        end
    end
endmodule
