`timescale 1ns/1ps
// 4x4 passive matrix keypad scanner (telesky board, no on-board resistors).
// Rows R1..R4 are driven open-drain: the selected row is pulled low, the others float (high-Z) so two keys
// in the same column can never short a driven-high row to a driven-low one. Columns C1..C4 are inputs with
// the FPGA pull-up enabled (fo_rip_top.cst); a pressed key on the selected row reads 0.
// Each row is held for ROW_CLKS clocks and the columns are sampled at the end of the slot (settling time for
// the weak pull-up). A full 16-key frame takes 4 x ROW_CLKS; keys only changes after DEB_SCANS identical
// frames in a row (default 50 MHz: 1 ms per row, 4 ms per frame, 20 ms debounce).
// keys[r*4 + c] = key S(r*4 + c + 1) held = row R(r+1) x column C(c+1).
module keypad4x4 #(
    parameter integer ROW_CLKS  = 50000,
    parameter integer DEB_SCANS = 5
)(
    input clk, input rst_n,
    output [3:0] row,                   // to R1..R4 (0 or high-Z)
    input  [3:0] col,                   // from C1..C4 (pulled up)
    output reg [15:0] keys
);
    reg [1:0] sel; reg [16:0] cnt; reg [3:0] c0, c1;
    reg [15:0] frame, last; reg [3:0] same;
    assign row[0] = sel == 2'd0 ? 1'b0 : 1'bz;
    assign row[1] = sel == 2'd1 ? 1'b0 : 1'bz;
    assign row[2] = sel == 2'd2 ? 1'b0 : 1'bz;
    assign row[3] = sel == 2'd3 ? 1'b0 : 1'bz;
    wire [15:0] next = {sel == 2'd3 ? ~c1 : frame[15:12], sel == 2'd2 ? ~c1 : frame[11:8],
                        sel == 2'd1 ? ~c1 : frame[7:4],   sel == 2'd0 ? ~c1 : frame[3:0]};
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin sel <= 0; cnt <= 0; c0 <= 4'hF; c1 <= 4'hF; frame <= 0; last <= 0; same <= 0; keys <= 0; end
        else begin
            c0 <= col; c1 <= c0;
            if (cnt == ROW_CLKS - 1) begin
                cnt <= 0; sel <= sel + 1'b1; frame <= next;
                if (sel == 2'd3) begin
                    if (next != last) begin last <= next; same <= 0; end
                    else if (same == DEB_SCANS - 1) keys <= next;
                    else same <= same + 1'b1;
                end
            end else cnt <= cnt + 1'b1;
        end
    end
endmodule
