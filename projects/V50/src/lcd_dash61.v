`timescale 1ns/1ps
`include "ui61/ui61_paths.vh"
// V61 dashboard renderer (lcd_pclk domain), 800x480 RGB565. Assets and layout: tools/ui61/ui61_gen.py.
// Pipeline (coordinates arrive 5 clocks ahead of the pixel; lcd_driver LEAD = 5):
//   S0  ROM/RAM addresses from (x, y)                       -> ROM outputs + metadata registered
//   S1  font/sprite/palette decode, view geometry            -> per-layer flags and coverage
//   S1b layer pick                                           -> base colour, top colour, coverage
//   S2  one anti-aliased blend                               -> pixel_data
// View geometry: thick anti-aliased segments (arm, target, rod) and discs (hub, arm tip, target, rod ball).
// Per segment the signed distance d and the position along it are kept as accumulators that advance by
// the unit vector per pixel; they are initialised for the next scanline during horizontal blanking with a
// single shared multiplier.
module lcd_dash61(
    input lcd_pclk, rst_n,
    input pixel_req,
    input [10:0] pixel_xpos, pixel_ypos,
    input [103:0] f40,
    input [309:0] f22,
    input [9:0] task_col,
    input [7:0] ebar,
    input signed [8:0] pwmbar,
    input [2:0] st, input [2:0] md,
    input signed [15:0] arm_ex, arm_ey, tgt_ex, tgt_ey,
    input signed [13:0] arm_ux, arm_uy, tgt_ux, tgt_uy,
    input [7:0] arm_len, tgt_len,
    input signed [15:0] rod_dx, rod_dy,
    input signed [13:0] rod_ux, rod_uy,
    input tgt_on,
    input rod_blind,
    input [7:0] rod_len,
    input [9:0] hist_next, input [8:0] hist_count,
    output [9:0] hist_ra, input [15:0] hist_rd,
    input [9:0] tr_wptr,
    output reg [9:0] tr_ra, input [15:0] tr_rd,
    output reg [15:0] pixel_data
);
`include "ui61/ui61_layout.vh"
    wire [10:0] x = pixel_xpos, y = pixel_ypos;

    // ---------------- ROMs ----------------
    reg [7:0]  bg_rom  [0:191999];
    reg [39:0] f40_rom [0:559];          // 14 glyphs x 40 rows, 20 px x 2 bit
    reg [23:0] f22_rom [0:431];          // 24 glyphs x 18 rows, 12 px x 2 bit
    reg [255:0] spr_rom [0:329];         // 11 sprites x 30 rows, 128 px x 2 bit
    initial begin
        $readmemh(`UI61_BG, bg_rom); $readmemh(`UI61_F40, f40_rom);
        $readmemh(`UI61_F22, f22_rom); $readmemh(`UI61_SPR, spr_rom);
    end

    // ---------------- S0: addresses ----------------
    wire [17:0] bg_a = {y, 8'd0} + {y, 7'd0} + {y, 4'd0} + x[10:1];     // y*400 + x/2
    // F40 fields: index of the first char of each field in f40 (char 0 = MSBs)
    function in_box; input [10:0] px, py, x0, y0, w, h; in_box = px >= x0 && px < x0 + w && py >= y0 && py < y0 + h; endfunction
    wire h40_0 = in_box(x, y, F40_psi_X, F40_psi_Y, F40_psi_N * 20, 40);
    wire h40_1 = in_box(x, y, F40_w_X,   F40_w_Y,   F40_w_N * 20, 40);
    wire h40_2 = in_box(x, y, F40_th_X,  F40_th_Y,  F40_th_N * 20, 40);
    wire h40_3 = in_box(x, y, F40_thv_X, F40_thv_Y, F40_thv_N * 20, 40);
    wire h40_4 = in_box(x, y, F40_E_X,   F40_E_Y,   F40_E_N * 20, 40);
    wire h40_5 = in_box(x, y, F40_pwm_X, F40_pwm_Y, F40_pwm_N * 20, 40);
    wire h40 = h40_0 | h40_1 | h40_2 | h40_3 | h40_4 | h40_5;
    wire [10:0] x40 = h40_0 ? F40_psi_X : h40_1 ? F40_w_X : h40_2 ? F40_th_X : h40_3 ? F40_thv_X : h40_4 ? F40_E_X : F40_pwm_X;
    wire [10:0] y40 = h40_0 ? F40_psi_Y : h40_1 ? F40_w_Y : h40_2 ? F40_th_Y : h40_3 ? F40_thv_Y : h40_4 ? F40_E_Y : F40_pwm_Y;
    wire [4:0]  b40 = h40_0 ? 5'd0 : h40_1 ? 5'd5 : h40_2 ? 5'd9 : h40_3 ? 5'd14 : h40_4 ? 5'd18 : 5'd22;
    wire [2:0]  c40 = h40_0 ? 3'd0 : h40_1 ? 3'd1 : h40_2 ? 3'd2 : h40_3 ? 3'd3 : h40_4 ? 3'd4 : 3'd5;
    wire [10:0] dx40 = x - x40;
    wire [2:0]  i40 = (dx40 >= 20) + (dx40 >= 40) + (dx40 >= 60) + (dx40 >= 80);
    wire [4:0]  col40 = dx40 - i40 * 20;
    wire [4:0]  p40 = b40 + i40;
    wire [3:0]  code40 = f40[103 - p40 * 4 -: 4];
    wire [5:0]  row40 = y - y40;
    wire [9:0]  a40 = {code40, 5'd0} + {code40, 3'd0} + row40;                  // code*40 + row
    // F22 fields
    wire h22_0 = in_box(x, y, F22_hold_X,  F22_hold_Y,  F22_hold_N * 12, 18);
    wire h22_1 = in_box(x, y, F22_swing_X, F22_swing_Y, F22_swing_N * 12, 18);
    wire h22_2 = in_box(x, y, F22_tgt_X,   F22_tgt_Y,   F22_tgt_N * 12, 18) && tgt_on;
    wire h22_3 = in_box(x, y, F22_task0_X, F22_task0_Y, F22_task0_N * 12, 18);
    wire h22_4 = in_box(x, y, F22_task1_X, F22_task1_Y, F22_task1_N * 12, 18);
    wire h22_5 = in_box(x, y, F22_task2_X, F22_task2_Y, F22_task2_N * 12, 18);
    wire h22_6 = in_box(x, y, F22_task3_X, F22_task3_Y, F22_task3_N * 12, 18);
    wire h22_7 = in_box(x, y, F22_task4_X, F22_task4_Y, F22_task4_N * 12, 18);
    wire h22_8 = in_box(x, y, F22_tdbg_X,  F22_tdbg_Y,  F22_tdbg_N * 12, 18);
    wire h22 = h22_0 | h22_1 | h22_2 | h22_3 | h22_4 | h22_5 | h22_6 | h22_7 | h22_8;
    wire [10:0] x22 = h22_0 ? F22_hold_X : h22_1 ? F22_swing_X : h22_2 ? F22_tgt_X : h22_8 ? F22_tdbg_X : F22_task0_X;
    wire [10:0] y22 = h22_0 ? F22_hold_Y : h22_1 ? F22_swing_Y : h22_2 ? F22_tgt_Y : h22_3 ? F22_task0_Y :
                      h22_4 ? F22_task1_Y : h22_5 ? F22_task2_Y : h22_6 ? F22_task3_Y : h22_7 ? F22_task4_Y : F22_tdbg_Y;
    wire [5:0]  b22 = h22_0 ? 6'd0 : h22_1 ? 6'd7 : h22_2 ? 6'd12 : h22_3 ? 6'd15 : h22_4 ? 6'd20 : h22_5 ? 6'd25 : h22_6 ? 6'd30 : h22_7 ? 6'd35 : 6'd40;
    wire [3:0]  c22 = h22_0 ? 4'd0 : h22_1 ? 4'd0 : h22_2 ? 4'd1 : h22_3 ? 4'd2 : h22_4 ? 4'd3 : h22_5 ? 4'd4 : h22_6 ? 4'd5 : h22_7 ? 4'd6 : 4'd7;
    wire [10:0] dx22 = x - x22;
    reg  [4:0]  i22; integer q22;
    always @(*) begin i22 = 0; for (q22 = 1; q22 < 22; q22 = q22 + 1) if (dx22 >= q22 * 12) i22 = q22; end
    wire [3:0]  col22 = dx22 - i22 * 12;
    wire [5:0]  p22 = b22 + i22;
    wire [4:0]  code22 = f22[309 - p22 * 5 -: 5];
    wire [4:0]  row22 = y - y22;
    wire [8:0]  a22 = {code22, 4'd0} + {code22, 1'd0} + row22;                  // code*18 + row
    // sprites: state badge and mode chip
    wire hb = in_box(x, y, BADGE_X, BADGE_Y, BADGE_W, BADGE_H);
    wire hc = in_box(x, y, CHIP_X, CHIP_Y, CHIP_W, CHIP_H);
    wire [6:0] sx = hb ? x - BADGE_X : x - CHIP_X;
    wire [4:0] sy = hb ? y - BADGE_Y : y - CHIP_Y;
    wire [3:0] sidx = hb ? {1'b0, st} : 4'd5 + {1'b0, md};
    wire [8:0] sa = {sidx, 4'd0} + {sidx, 3'd0} + {sidx, 2'd0} + {sidx, 1'b0} + sy;   // sidx*30 + row
    // trace
    wire htr = x >= TR_X0 && x < TR_X0 + TR_N && y > TR_Y0 && y < TR_Y1;
    always @(*) tr_ra = tr_wptr - TR_N + (x - TR_X0);
    wire [9:0] hist_age = POS_X0 + POS_N - x;
    assign hist_ra = hist_next - hist_age;
    wire hist_visible = x >= POS_X0 && x < POS_X0 + POS_N && hist_age <= hist_count &&
                        y > TR_Y0 && y < TR_Y1;
    reg hist1, hist_first1;
    always @(posedge lcd_pclk) begin
        hist1 <= pixel_req && hist_visible;
        hist_first1 <= x == POS_X0 || hist_age == hist_count;
    end

    // ROM reads and S1 metadata
    reg [7:0] bg_q; reg [39:0] f40_q; reg [23:0] f22_q; reg [255:0] spr_q;
    always @(posedge lcd_pclk) begin
        bg_q <= bg_rom[bg_a]; f40_q <= f40_rom[a40]; f22_q <= f22_rom[a22]; spr_q <= spr_rom[sa];
    end
    reg [10:0] x1, y1; reg req1, x1_odd, h40_1q, h22_1q, hb1, hc1, htr1;
    reg [4:0] col40_1; reg [3:0] col22_1; reg [6:0] sx1; reg [4:0] sy1; reg [2:0] c40_1; reg [3:0] c22_1;
    always @(posedge lcd_pclk or negedge rst_n) begin
        if (!rst_n) begin
            x1 <= 0; y1 <= 0; req1 <= 0; x1_odd <= 0; h40_1q <= 0; h22_1q <= 0; hb1 <= 0; hc1 <= 0; htr1 <= 0;
            col40_1 <= 0; col22_1 <= 0; sx1 <= 0; sy1 <= 0; c40_1 <= 0; c22_1 <= 0;
        end else begin
            x1 <= x; y1 <= y; req1 <= pixel_req; x1_odd <= x[0];
            h40_1q <= h40 && pixel_req; h22_1q <= h22 && pixel_req; hb1 <= hb && pixel_req; hc1 <= hc && pixel_req; htr1 <= htr && pixel_req;
            col40_1 <= col40; col22_1 <= col22; sx1 <= sx; sy1 <= sy; c40_1 <= c40; c22_1 <= c22;
        end
    end

    // ---------------- view geometry: scanline initialiser ----------------
    // Per scanline y (pixel units) and x starting at 0:
    //   segment k: px0 = -Ax (Q4), py = 16*y - Ay (Q4); al = px*ux + py*uy, d = px*uy - py*ux (Q16)
    //   disc k   : dx0 = -cx, dy = y - cy (pixels); d2 = dx0^2 + dy^2
    localparam signed [15:0] CX4 = VIEW_CX * 16, CY4 = VIEW_CY * 16;
    wire signed [15:0] A_rod_x = CX4 + arm_ex, A_rod_y = CY4 + arm_ey;
    wire signed [15:0] B_rod_x = A_rod_x + rod_dx, B_rod_y = A_rod_y + rod_dy;
    wire signed [15:0] T_x = CX4 + tgt_ex, T_y = CY4 + tgt_ey;
    reg [10:0] y_next; reg req_q;
    reg [4:0] ist; reg signed [17:0] ma, mb; reg signed [35:0] mp;
    always @(posedge lcd_pclk) mp <= ma * mb;
    reg signed [35:0] al0 [0:2], d0 [0:2]; reg signed [23:0] d2i [0:3]; reg signed [11:0] dxi [0:3];
    reg signed [35:0] tmp;
    wire signed [15:0] py_arm = {y_next, 4'd0} - CY4, py_rod = {y_next, 4'd0} - A_rod_y;
    // disc centres in integer pixels
    wire signed [11:0] cx_hub = VIEW_CX, cy_hub = VIEW_CY;
    wire signed [11:0] cx_tip = (CX4 + arm_ex + 8) >>> 4, cy_tip = (CY4 + arm_ey + 8) >>> 4;
    wire signed [11:0] cx_tgt = (T_x + 8) >>> 4, cy_tgt = (T_y + 8) >>> 4;
    wire signed [11:0] cx_bal = (B_rod_x + 8) >>> 4, cy_bal = (B_rod_y + 8) >>> 4;
    wire signed [11:0] yn = {1'b0, y_next};
    always @(posedge lcd_pclk or negedge rst_n) begin
        if (!rst_n) begin
            y_next <= 0; req_q <= 0; ist <= 0; ma <= 0; mb <= 0; tmp <= 0;
            al0[0] <= 0; al0[1] <= 0; al0[2] <= 0; d0[0] <= 0; d0[1] <= 0; d0[2] <= 0;
            d2i[0] <= 0; d2i[1] <= 0; d2i[2] <= 0; d2i[3] <= 0; dxi[0] <= 0; dxi[1] <= 0; dxi[2] <= 0; dxi[3] <= 0;
        end else begin
            req_q <= pixel_req;
            if (req_q && !pixel_req) begin y_next <= y1 == 11'd479 ? 11'd0 : y1 + 1'b1; ist <= 1; end
            // two products per step pair; product appears one clock after its operands
            case (ist)
            0: ;
            // arm (segment 0): A = centre
            1: begin ma <= -CX4; mb <= arm_ux; ist <= 2; end
            2: begin ma <= py_arm; mb <= arm_uy; ist <= 3; end
            3: begin tmp <= mp; ma <= -CX4; mb <= arm_uy; ist <= 4; end
            4: begin al0[0] <= tmp + mp; ma <= py_arm; mb <= arm_ux; ist <= 5; end
            5: begin tmp <= mp; ist <= 6; end
            6: begin d0[0] <= tmp - mp; ma <= -CX4; mb <= tgt_ux; ist <= 7; end
            // target (segment 1): A = centre
            7: begin ma <= py_arm; mb <= tgt_uy; ist <= 8; end
            8: begin tmp <= mp; ma <= -CX4; mb <= tgt_uy; ist <= 9; end
            9: begin al0[1] <= tmp + mp; ma <= py_arm; mb <= tgt_ux; ist <= 10; end
            10: begin tmp <= mp; ist <= 11; end
            11: begin d0[1] <= tmp - mp; ma <= -A_rod_x; mb <= rod_ux; ist <= 12; end
            // rod (segment 2): A = arm tip
            12: begin ma <= py_rod; mb <= rod_uy; ist <= 13; end
            13: begin tmp <= mp; ma <= -A_rod_x; mb <= rod_uy; ist <= 14; end
            14: begin al0[2] <= tmp + mp; ma <= py_rod; mb <= rod_ux; ist <= 15; end
            15: begin tmp <= mp; ist <= 16; end
            16: begin d0[2] <= tmp - mp;
                      // discs: d2 = cx^2 + (y-cy)^2 at x = 0, dx = -cx
                      ma <= cx_hub; mb <= cx_hub; ist <= 17; end
            17: begin ma <= yn - cy_hub; mb <= yn - cy_hub; ist <= 18; end
            18: begin tmp <= mp; ma <= cx_tip; mb <= cx_tip; ist <= 19; end
            19: begin d2i[0] <= tmp + mp; dxi[0] <= -cx_hub; ma <= yn - cy_tip; mb <= yn - cy_tip; ist <= 20; end
            20: begin tmp <= mp; ma <= cx_tgt; mb <= cx_tgt; ist <= 21; end
            21: begin d2i[1] <= tmp + mp; dxi[1] <= -cx_tip; ma <= yn - cy_tgt; mb <= yn - cy_tgt; ist <= 22; end
            22: begin tmp <= mp; ma <= cx_bal; mb <= cx_bal; ist <= 23; end
            23: begin d2i[2] <= tmp + mp; dxi[2] <= -cx_tgt; ma <= yn - cy_bal; mb <= yn - cy_bal; ist <= 24; end
            24: begin tmp <= mp; ist <= 25; end
            25: begin d2i[3] <= tmp + mp; dxi[3] <= -cx_bal; ist <= 0; end
            default: ist <= 0;
            endcase
        end
    end
    // per-pixel accumulators, aligned with S1 (x1)
    reg signed [35:0] al [0:2], dd [0:2]; reg signed [23:0] d2 [0:3]; reg signed [11:0] dxa [0:3];
    integer k;
    wire signed [35:0] stp_al0 = arm_ux * 16, stp_d0 = arm_uy * 16, stp_al1 = tgt_ux * 16, stp_d1 = tgt_uy * 16,
                       stp_al2 = rod_ux * 16, stp_d2 = rod_uy * 16;
    always @(posedge lcd_pclk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < 3; k = k + 1) begin al[k] <= 0; dd[k] <= 0; end
            for (k = 0; k < 4; k = k + 1) begin d2[k] <= 0; dxa[k] <= 0; end
        end else if (pixel_req && x == 0) begin     // becomes the value for x1 = 0 on the next clock
            for (k = 0; k < 3; k = k + 1) begin al[k] <= al0[k]; dd[k] <= d0[k]; end
            for (k = 0; k < 4; k = k + 1) begin d2[k] <= d2i[k]; dxa[k] <= dxi[k]; end
        end else if (req1) begin
            al[0] <= al[0] + stp_al0; dd[0] <= dd[0] + stp_d0;
            al[1] <= al[1] + stp_al1; dd[1] <= dd[1] + stp_d1;
            al[2] <= al[2] + stp_al2; dd[2] <= dd[2] + stp_d2;
            for (k = 0; k < 4; k = k + 1) begin d2[k] <= d2[k] + {{11{dxa[k][11]}}, dxa[k], 1'b0} + 1; dxa[k] <= dxa[k] + 1'b1; end
        end
    end
    // coverage: 3 = full, 2 / 1 = anti-aliased edge (thresholds in Q16 pixels)
    function [1:0] seg_lv;
        input signed [35:0] a, d; input [7:0] len; input [7:0] hw4;    // half width in quarter pixels
        reg signed [35:0] ad; reg [35:0] h;
        begin
            ad = d < 0 ? -d : d; h = {hw4, 14'd0};                            // hw4/4 px in Q16
            if (a < 0 || a > {len, 16'd0}) seg_lv = 0;
            else if (ad <= h - 36'd16384) seg_lv = 3;
            else if (ad <= h + 36'd16384) seg_lv = 2;
            else if (ad <= h + 36'd49152) seg_lv = 1;
            else seg_lv = 0;
        end
    endfunction
    function [1:0] disc_lv;              // r2a = (r-0.5)^2, r2b = r^2, r2c = (r+0.7)^2
        input signed [23:0] d; input [9:0] r2a, r2b, r2c;
        disc_lv = d <= r2a ? 2'd3 : d <= r2b ? 2'd2 : d <= r2c ? 2'd1 : 2'd0;
    endfunction
    wire in_view = x1 >= VIEW_X0 && x1 <= VIEW_X1 && y1 >= VIEW_Y0 && y1 <= VIEW_Y1;
    wire [1:0] lv_arm = in_view ? seg_lv(al[0], dd[0], arm_len, 8'd12) : 2'd0;
    wire [1:0] lv_tgt = in_view && tgt_on ? seg_lv(al[1], dd[1], tgt_len, 8'd4) : 2'd0;
    wire [1:0] lv_rod = in_view ? seg_lv(al[2], dd[2], rod_len, 8'd10) : 2'd0;     // ends exactly at the tip circle
    wire [1:0] lv_hub = in_view ? disc_lv(d2[0], 10'd56, 10'd64, 10'd75) : 2'd0;
    wire [1:0] lv_tip = in_view ? disc_lv(d2[1], 10'd6, 10'd9, 10'd13) : 2'd0;
    wire [1:0] lv_tgd = in_view && tgt_on ? disc_lv(d2[2], 10'd25, 10'd30, 10'd38) : 2'd0;
    wire [1:0] lv_bal = in_view ? disc_lv(d2[3], 10'd42, 10'd49, 10'd59) : 2'd0;

    // ---------------- S1: decode and layer pick ----------------
    wire [3:0] bg_nib = x1_odd ? bg_q[7:4] : bg_q[3:0];
    reg [15:0] pal;
    always @(*) case (bg_nib)
        4'd0: pal = PAL0;  4'd1: pal = PAL1;  4'd2: pal = PAL2;  4'd3: pal = PAL3;
        4'd4: pal = PAL4;  4'd5: pal = PAL5;  4'd6: pal = PAL6;  4'd7: pal = PAL7;
        4'd8: pal = PAL8;  4'd9: pal = PAL9;  4'd10: pal = PAL10; 4'd11: pal = PAL11;
        4'd12: pal = PAL12; 4'd13: pal = PAL13; 4'd14: pal = PAL14; default: pal = PAL15;
    endcase
    wire [1:0] g40 = f40_q[39 - col40_1 * 2 -: 2];
    wire [1:0] g22 = f22_q[23 - col22_1 * 2 -: 2];
    wire [1:0] gsp = spr_q[255 - sx1 * 2 -: 2];
    reg [15:0] c40c, c22c, stc, stb, mdc, mdb;
    always @(*) begin
        case (c40_1) 3'd0: c40c = C_CYAN; 3'd1: c40c = C_TXT; 3'd2: c40c = C_AMBER; 3'd3: c40c = C_TXT; 3'd4: c40c = C_GREEN; default: c40c = C_AMBER; endcase
        case (c22_1)
            4'd0: c22c = C_TXT; 4'd1: c22c = C_VIOLET; 4'd7: c22c = C_TXT2;
            default: c22c = tcol(task_col[9 - (c22_1 - 4'd2) * 2 -: 2]);
        endcase
        case (st) 3'd0: begin stc = C_ST0; stb = C_STB0; end 3'd1: begin stc = C_ST1; stb = C_STB1; end
                  3'd2: begin stc = C_ST2; stb = C_STB2; end 3'd3: begin stc = C_ST3; stb = C_STB3; end
                  default: begin stc = C_ST4; stb = C_STB4; end endcase
        case (md) 3'd1: begin mdc = C_MD1; mdb = C_MDB1; end 3'd2, 3'd3, 3'd4, 3'd5: begin mdc = C_MD2; mdb = C_MDB2; end
                  default: begin mdc = C_MD0; mdb = C_MDB0; end endcase
    end
    function [15:0] tcol; input [1:0] c; tcol = c == 2'd1 ? C_GREEN : c == 2'd2 ? C_VIOLET : C_TXT2; endfunction
    // rounded corners for badge/chip (radius 8): outside when inside the corner square beyond the arc
    function corner_out; input [6:0] lx; input [4:0] ly; input [6:0] w; input [4:0] h;
        reg [3:0] cx, cy; reg [7:0] r2;
        begin
            cx = lx < 8 ? 7 - lx : (lx >= w - 8 ? lx - (w - 8) : 4'd0);
            cy = ly < 8 ? 7 - ly : (ly >= h - 8 ? ly - (h - 8) : 4'd0);
            r2 = sq8(cx[2:0]) + sq8(cy[2:0]);
            corner_out = (lx < 8 || lx >= w - 8) && (ly < 8 || ly >= h - 8) && r2 > 8'd56;
        end
    endfunction
    // small dots (radius 4): badge dot and task dots
    function dot; input [10:0] px, py, cx, cy; reg signed [11:0] dx, dy; begin
        dx = $signed({1'b0, px}) - $signed({1'b0, cx}); dy = $signed({1'b0, py}) - $signed({1'b0, cy});
        dot = dx >= -4 && dx <= 4 && dy >= -4 && dy <= 4 &&
              (sq8(dx < 0 ? -dx[2:0] : dx[2:0]) + sq8(dy < 0 ? -dy[2:0] : dy[2:0])) <= 16; end endfunction
    function [7:0] sq8; input [2:0] v;      // v*v without a multiplier
        case (v) 3'd0: sq8 = 0; 3'd1: sq8 = 1; 3'd2: sq8 = 4; 3'd3: sq8 = 9; 3'd4: sq8 = 16; 3'd5: sq8 = 25; 3'd6: sq8 = 36; default: sq8 = 49; endcase
    endfunction
    wire bdot = dot(x1, y1, BADGE_X + 14, BADGE_Y + BADGE_H / 2);
    wire [2:0] tdot = dot(x1, y1, 586, 381) ? 3'd1 : dot(x1, y1, 586, 400) ? 3'd2 : dot(x1, y1, 586, 419) ? 3'd3 :
                      dot(x1, y1, 586, 438) ? 3'd4 : dot(x1, y1, 586, 457) ? 3'd5 : 3'd0;
    // bars
    wire ebar_box = x1 >= EBAR_X && x1 < EBAR_X + 160 && y1 >= EBAR_Y && y1 < EBAR_Y + 4;
    wire pbar_box = x1 >= PWMBAR_X && x1 < PWMBAR_X + 160 && y1 >= PWMBAR_Y && y1 < PWMBAR_Y + 4;
    wire signed [11:0] pb_rel = $signed({1'b0, x1}) - (PWMBAR_X + 80);
    wire pbar_on = pwmbar >= 0 ? (pb_rel >= 0 && pb_rel < pwmbar) : (pb_rel < 0 && pb_rel >= pwmbar);
    // trace: connected columns
    reg [7:0] pu, pp;                         // previous column's u and psi offsets
    wire [7:0] cu = tr_rd[7:0], cp = tr_rd[15:8];
    wire [7:0] ry = y1 - TR_Y0;
    wire [7:0] prev_u = x1 == TR_X0 ? cu : pu;
    wire [7:0] prev_p = x1 == TR_X0 ? cp : pp;
    reg [7:0] last_actual, last_requested;
    wire [7:0] actual = hist_rd[15:8], requested = hist_rd[7:0];
    wire [7:0] from_actual = hist_first1 ? actual : last_actual;
    wire [7:0] from_requested = hist_first1 ? requested : last_requested;
    // A solid actual curve and a dashed requested curve share one angle scale.
    // Give the dashes precedence where the curves coincide.
    function on_segment;
        input [7:0] row, a, b;
        begin on_segment = (row >= a && row <= b) || (row >= b && row <= a); end
    endfunction
    wire plot_actual = hist1 && on_segment(ry, from_actual, actual);
    wire plot_requested = hist1 && !x1[2] && on_segment(ry, from_requested, requested);
    always @(posedge lcd_pclk) if (req1) begin
        last_actual <= actual; last_requested <= requested;
    end
    wire tr_u = htr1 && ry >= (prev_u < cu ? prev_u : cu) && ry <= (prev_u < cu ? cu : prev_u);
    wire tr_p = htr1 && ry >= (prev_p < cp ? prev_p : cp) && ry <= (prev_p < cp ? cp : prev_p) + 1;
    always @(posedge lcd_pclk) if (req1) begin pu <= cu; pp <= cp; end
    // S1b: register every layer's flags/coverage, then pick the top layer
    reg r_req, r_hb, r_hc, r_bdot, r_h40, r_h22, r_tdot, r_eb, r_ebf, r_pb, r_pbf, r_trp, r_tru;
    reg [15:0] r_pal, r_stb, r_stc, r_mdb, r_mdc, r_c40c, r_c22c, r_tdc;
    reg [1:0] r_gsp, r_g40, r_g22, r_hub, r_bal, r_rod, r_tip, r_arm, r_tgd, r_tgt;
    wire [15:0] tdc = tcol(task_col[9 - (tdot - 3'd1) * 2 -: 2]);
    always @(posedge lcd_pclk or negedge rst_n) begin
        if (!rst_n) begin
            {r_req, r_hb, r_hc, r_bdot, r_h40, r_h22, r_tdot, r_eb, r_ebf, r_pb, r_pbf, r_trp, r_tru} <= 0;
            {r_pal, r_stb, r_stc, r_mdb, r_mdc, r_c40c, r_c22c, r_tdc} <= 0;
            {r_gsp, r_g40, r_g22, r_hub, r_bal, r_rod, r_tip, r_arm, r_tgd, r_tgt} <= 0;
        end else begin
            r_req <= req1; r_pal <= pal;
            r_hb <= hb1 && !corner_out(sx1, sy1, BADGE_W, BADGE_H); r_hc <= hc1 && !corner_out(sx1, sy1, CHIP_W, CHIP_H);
            r_bdot <= bdot; r_gsp <= gsp; r_stb <= stb; r_stc <= stc; r_mdb <= mdb; r_mdc <= mdc;
            r_h40 <= h40_1q; r_c40c <= c40c; r_g40 <= g40; r_h22 <= h22_1q; r_c22c <= c22c; r_g22 <= g22;
            r_tdot <= tdot != 0; r_tdc <= tdc == C_TXT2 ? C_TICK : tdc;
            r_eb <= ebar_box; r_ebf <= x1 - EBAR_X < ebar; r_pb <= pbar_box; r_pbf <= pbar_on; r_trp <= tr_p || (plot_actual && !plot_requested); r_tru <= tr_u || plot_requested;
            r_hub <= lv_hub; r_bal <= lv_bal; r_rod <= lv_rod; r_tip <= lv_tip; r_arm <= lv_arm; r_tgd <= lv_tgd; r_tgt <= lv_tgt;
        end
    end
    reg [15:0] base, fg; reg [1:0] lv;
    always @(*) begin
        base = r_pal; fg = r_pal; lv = 2'd0;
        if (r_hb) begin base = r_stb; fg = r_stc; lv = r_bdot ? 2'd3 : r_gsp; end
        else if (r_hc) begin base = r_mdb; fg = r_mdc; lv = r_gsp; end
        else if (r_h40) begin fg = r_c40c; lv = r_g40; end
        else if (r_h22) begin fg = r_c22c; lv = r_g22; end
        else if (r_tdot) begin fg = r_tdc; lv = 2'd3; end
        else if (r_eb) begin base = r_ebf ? C_GREEN : C_GRID; end
        else if (r_pb) begin base = r_pbf ? C_AMBER : C_GRID; end
        else if (r_trp) begin fg = C_CYAN; lv = 2'd3; end
        else if (r_tru) begin fg = C_AMBER; lv = 2'd3; end
        else if (r_hub != 0) begin fg = C_HUB; lv = r_hub; end
        else if (r_bal != 0) begin fg = rod_blind ? C_TXT2 : C_CYAN; lv = r_bal; end
        else if (r_rod != 0) begin fg = rod_blind ? C_TXT2 : C_CYAN; lv = r_rod; end
        else if (r_tip != 0) begin fg = C_AMBER; lv = r_tip; end
        else if (r_arm != 0) begin fg = C_AMBER; lv = r_arm; end
        else if (r_tgd != 0) begin fg = C_VIOLET; lv = r_tgd; end
        else if (r_tgt != 0) begin fg = C_VIOLET; lv = r_tgt; end
    end
    reg [15:0] base2, fg2; reg [1:0] lv2;
    always @(posedge lcd_pclk or negedge rst_n)
        if (!rst_n) begin base2 <= 0; fg2 <= 0; lv2 <= 0; end
        else begin base2 <= r_req ? base : 16'h0000; fg2 <= fg; lv2 <= lv; end

    // ---------------- S2: blend ----------------
    // weights 0, 3/8, 5/8, 1 per channel
    function [5:0] mixc; input [5:0] a, b; input [1:0] l; reg signed [7:0] d; reg signed [10:0] m;
        begin
            d = $signed({2'b0, b}) - $signed({2'b0, a});
            m = l == 2'd3 ? d * 8 : l == 2'd2 ? d * 5 : l == 2'd1 ? d * 3 : 0;
            mixc = a + (m >>> 3);
        end
    endfunction
    wire [4:0] r_o = mixc({1'b0, base2[15:11]}, {1'b0, fg2[15:11]}, lv2);
    wire [5:0] g_o = mixc(base2[10:5], fg2[10:5], lv2);
    wire [4:0] b_o = mixc({1'b0, base2[4:0]}, {1'b0, fg2[4:0]}, lv2);
    always @(posedge lcd_pclk or negedge rst_n)
        if (!rst_n) pixel_data <= 0; else pixel_data <= {r_o, g_o, b_o};
endmodule

// trace ring buffer: written in sys_clk, read in lcd_pclk (one entry = {psi_y, u_y})
module ui61_trace_ram(
    input wclk, we, input [9:0] wa, input [15:0] wd,
    input rclk, input [9:0] ra, output reg [15:0] rd
);
    reg [15:0] mem [0:1023];
    integer i; initial for (i = 0; i < 1024; i = i + 1) mem[i] = 16'h2D2D;   // mid-line
    always @(posedge wclk) if (we) mem[wa] <= wd;
    always @(posedge rclk) rd <= mem[ra];
endmodule
