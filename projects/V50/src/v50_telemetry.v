`timescale 1ns/1ps
// One 17-byte frame per control sample (3 ms) at 115200 8N1 (1.48 ms on wire):
//   A5 5A seq mode codeH codeL encH encL psiH psiL wH wL uH uL EH EL xor
// w = w_q8 >>> 4 (saturated 16 bit), u = signed duty, E = Q12 energy (sat 16 bit).
// xor covers bytes 2..15. A frame is dropped (never queued) if the UART is busy.
// v71 EXT_ENABLE adds a 15-byte A6/6A metadata frame with the SAME sequence:
// seq, {version=1,traj_type,ext_mode}, keys[31:0], position[15:0],
// core target Q4[15:0], phase[15:0], XOR (bytes 2..13). All words big-endian.
// 32 bytes total take 2.779 ms at 50 MHz / 115200, within the 3 ms sample.
// Key edges accumulate even while busy. An accepted frame consumes all edges
// including the acceptance clock; a rejected strobe never clears pending edges.
module v50_telemetry #(parameter CLK_FREQ = 50000000, parameter UART_BPS = 115200,
    parameter EXT_ENABLE = 0)(
    input clk, input rst_n,
    input frame_strobe,
    input [2:0] mode, input [15:0] code, input [15:0] enc,
    input signed [15:0] psi, input signed [31:0] w_q8, input signed [8:0] u, input signed [31:0] energy,
    input [31:0] key_events,
    input [1:0] ext_mode, input [1:0] traj_type,
    input signed [15:0] pos_target, input signed [15:0] arm_target,
    input [15:0] phase,
    output tx
);
    function [15:0] sat16; input signed [31:0] v;
        sat16 = v > 32767 ? 16'h7fff : v < -32768 ? 16'h8000 : v[15:0];
    endfunction
    localparam LAST_BYTE = EXT_ENABLE ? 31 : 16;
    reg [7:0] buf_mem [0:31];
    reg [31:0] pending_keys;
    wire [31:0] keys_snapshot = pending_keys | key_events;
    wire [7:0] meta_flags = {4'h1, traj_type, ext_mode};
    reg [7:0] seq;
    reg [4:0] idx;
    reg busy, start;
    reg [7:0] data;
    wire done_byte;
    uart_tx #(.CLK_FREQ(CLK_FREQ), .UART_BPS(UART_BPS)) tx_i(.sys_clk(clk), .sys_rst_n(rst_n),
        .pi_data(data), .pi_flag(start), .tx(tx), .pi_done(done_byte));
    wire [15:0] w16 = sat16(w_q8 >>> 4), e16 = sat16(energy), u16 = {{7{u[8]}}, u};
    wire [7:0] chk = seq ^ {5'd0, mode} ^ code[15:8] ^ code[7:0] ^ enc[15:8] ^ enc[7:0] ^
        psi[15:8] ^ psi[7:0] ^ w16[15:8] ^ w16[7:0] ^ u16[15:8] ^ u16[7:0] ^ e16[15:8] ^ e16[7:0];
    wire [7:0] meta_chk = seq ^ meta_flags ^ keys_snapshot[31:24] ^ keys_snapshot[23:16] ^
        keys_snapshot[15:8] ^ keys_snapshot[7:0] ^ pos_target[15:8] ^ pos_target[7:0] ^
        arm_target[15:8] ^ arm_target[7:0] ^ phase[15:8] ^ phase[7:0];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            seq <= 0; idx <= 0; busy <= 0; start <= 0; data <= 0; pending_keys <= 0;
        end else begin
            start <= 0;
            if (EXT_ENABLE) pending_keys <= keys_snapshot;
            if (!busy) begin
                if (frame_strobe) begin
                    buf_mem[0] <= 8'ha5; buf_mem[1] <= 8'h5a; buf_mem[2] <= seq; buf_mem[3] <= {5'd0, mode};
                    buf_mem[4] <= code[15:8]; buf_mem[5] <= code[7:0]; buf_mem[6] <= enc[15:8]; buf_mem[7] <= enc[7:0];
                    buf_mem[8] <= psi[15:8]; buf_mem[9] <= psi[7:0]; buf_mem[10] <= w16[15:8]; buf_mem[11] <= w16[7:0];
                    buf_mem[12] <= u16[15:8]; buf_mem[13] <= u16[7:0]; buf_mem[14] <= e16[15:8]; buf_mem[15] <= e16[7:0];
                    buf_mem[16] <= chk;
                    if (EXT_ENABLE) begin
                        buf_mem[17] <= 8'ha6; buf_mem[18] <= 8'h6a; buf_mem[19] <= seq;
                        buf_mem[20] <= meta_flags;
                        buf_mem[21] <= keys_snapshot[31:24]; buf_mem[22] <= keys_snapshot[23:16];
                        buf_mem[23] <= keys_snapshot[15:8]; buf_mem[24] <= keys_snapshot[7:0];
                        buf_mem[25] <= pos_target[15:8]; buf_mem[26] <= pos_target[7:0];
                        buf_mem[27] <= arm_target[15:8]; buf_mem[28] <= arm_target[7:0];
                        buf_mem[29] <= phase[15:8]; buf_mem[30] <= phase[7:0];
                        buf_mem[31] <= meta_chk;
                        pending_keys <= 0;
                    end
                    seq <= seq + 1'b1; idx <= 0; busy <= 1;
                    data <= 8'ha5; start <= 1;
                end
            end else if (done_byte) begin
                if (idx == LAST_BYTE) busy <= 0;
                else begin
                    data <= buf_mem[idx + 1]; start <= 1; idx <= idx + 1'b1;
                end
            end
        end
    end
endmodule
