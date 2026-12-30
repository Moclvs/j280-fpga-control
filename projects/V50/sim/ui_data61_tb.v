`timescale 1ns/1ps
// ui_data61 with steady inputs (psi 6 deg, arm 24 deg, target 90 counts, E = E0, u = 89, HOLD, POSITION):
// prints decoded digit fields and the view geometry for tools/ui61 cross-checking.
module ui_data61_tb;
    reg clk = 0, rst_n = 0, done = 0; reg signed [15:0] psi_in = 16'sd1092; reg [7:0] blind_in = 0; wire rbl; wire [7:0] rlen;
    always #10 clk = ~clk;
    wire [103:0] f40; wire [309:0] f22; wire [9:0] task_col; wire [7:0] ebar; wire signed [8:0] pwmbar;
    wire [2:0] st; wire [2:0] md; wire signed [15:0] aex, aey, tex, tey, rdx, rdy; wire signed [13:0] aux, auy, tux, tuy, rux, ruy;
    wire [7:0] al, tl; wire ton, twe; wire [9:0] twa, twp; wire [15:0] twd;
    ui_data61 #(.CLK_HZ(1_000_000)) dut(.clk(clk), .rst_n(rst_n), .done(done), .mode(3'd3), .ext_mode(2'd1),
        .psi(psi_in), .w_q8(32'sd0), .x_q8(32'sd18432), .u(9'sd89), .energy(32'sd8192), .arm_target(16'sd90), .traj_type(2'd0),
        .t_id(24'h393131), .t_cfg(40'h412003E001), .t_stat(8'h80), .blind(blind_in), .rod_blind(rbl), .rod_len(rlen),
        .f40(f40), .f22(f22), .task_col(task_col), .ebar(ebar), .pwmbar(pwmbar), .st_disp(st), .md_disp(md),
        .arm_ex(aex), .arm_ey(aey), .tgt_ex(tex), .tgt_ey(tey), .arm_ux(aux), .arm_uy(auy), .tgt_ux(tux), .tgt_uy(tuy),
        .arm_len(al), .tgt_len(tl), .rod_dx(rdx), .rod_dy(rdy), .rod_ux(rux), .rod_uy(ruy), .tgt_on(ton),
        .tr_we(twe), .tr_wa(twa), .tr_wd(twd), .tr_wptr(twp));
    reg [8*24:1] cs40, cs22; reg [8*26:1] s40; reg [8*15:1] s22; reg [8*22:1] sdb; integer i;
    initial begin cs40 = "0123456789+-. "; cs22 = "0123456789+-.:%sx ABCDEF"; end
    function [7:0] ch40; input [3:0] c; ch40 = cs40[8*(14 - c) -: 8]; endfunction   // cs40 holds 14 chars in the low bytes
    function [7:0] ch22; input [4:0] c; ch22 = cs22[8*(24 - c) -: 8]; endfunction
    always begin repeat (3000) @(posedge clk); done = 1; @(posedge clk); done = 0; end
    reg wrap_on = 0; reg tip_ok; integer ex, rl;
    always @(posedge done) if (wrap_on) psi_in <= psi_in > 0 ? -16'sd32700 : 16'sd32700;
    initial begin
        repeat (5) @(posedge clk); rst_n = 1;
        repeat (2_000_000) @(posedge clk);
        $write("F40 \""); for (i = 0; i < 26; i = i + 1) $write("%s", ch40(f40[103 - i*4 -: 4])); $display("\"");
        $write("F22 \""); for (i = 0; i < 62; i = i + 1) $write("%s", ch22(f22[309 - i*5 -: 5])); $display("\"");
        $display("GEOM aex %0d aey %0d aux %0d auy %0d al %0d | tex %0d tey %0d tl %0d | rdx %0d rdy %0d rux %0d ruy %0d | ebar %0d pwmbar %0d task %b st %0d md %0d",
            aex, aey, aux, auy, al, tex, tey, tl, rdx, rdy, rux, ruy, ebar, pwmbar, task_col, st, md);
        s40 = ""; for (i = 0; i < 26; i = i + 1) s40 = {s40, ch40(f40[103 - i*4 -: 4])};
        s22 = ""; for (i = 0; i < 15; i = i + 1) s22 = {s22, ch22(f22[309 - i*5 -: 5])};
        sdb = ""; for (i = 40; i < 62; i = i + 1) sdb = {sdb, ch22(f22[309 - i*5 -: 5])};
        $display("%s: ui_data61 digits/geometry", (s40 == "+ 5.9+  0+24.0+  01.00+ 37" && s22 == "00:01.9     030" && sdb == "                      " &&
            rdx > -200 && rdx < -160 && rdy > -1930 && rdy < -1880 && al == 67 && tl == 75 && task_col == 10'b0010001000 &&
            aex > -850 && aex < -810 && aey > 650 && aey < 690) ? "PASS" : "FAIL");   // 0 deg at the front: tip below the centre
        // regression for the 16-bit overflow in the rod filter: +-30 deg must give a correctly signed rod vector
        psi_in = 16'sd5461; repeat (300_000) @(posedge clk);
        $display("psi +30: rux %0d ruy %0d", rux, ruy);
        if (!(rux < -1700 && rux > -2050 && ruy < -3600 && ruy > -4100)) $display("FAIL: rod vector at +30 deg");
        else begin
            psi_in = -16'sd5461; repeat (300_000) @(posedge clk);
            $display("psi -30: rux %0d ruy %0d", rux, ruy);
            $display("%s: rod vector at +-30 deg", (rux > 1700 && rux < 2050 && ruy < -3050 && ruy > -3450) ? "PASS" : "FAIL");
        end
        // regression for the +-180 deg wrap: hanging at the bottom, psi alternates +179.6 / -179.6 deg every sample
        wrap_on = 1; repeat (2_000_000) @(posedge clk); wrap_on = 0;
        s40 = ""; for (i = 0; i < 26; i = i + 1) s40 = {s40, ch40(f40[103 - i*4 -: 4])};
        $display("bottom wrap: rux %0d ruy %0d psi field \"%s\"", rux, ruy, s40[8*26 -: 40]);
        $display("%s: wrap-safe rod and psi number at the bottom", (ruy > 3900 && rux > -400 && rux < 400 &&
            (s40[8*26 -: 40] == "+180 " || s40[8*26 -: 40] == "-180 " || s40[8*26 -: 40] == "+179 " || s40[8*26 -: 40] == "-179 ")) ? "PASS" : "FAIL");
        // tip circle at the line end: the segment length must equal ROD_L * |u|^2 (Q12 unit vector)
        $display("rod_len %0d vs %0d", rlen, (118 * (rux * rux + ruy * ruy) + 8388608) / 16777216);
        ex = (118 * ((rux * rux + ruy * ruy) / 256)) / 65536; rl = rlen; tip_ok = rl >= ex - 1 && rl <= ex + 1;
        psi_in = 16'sd5461; repeat (300_000) @(posedge clk);
        $display("psi+30 rod_len %0d vs %0d", rlen, (118 * ((rux * rux + ruy * ruy) / 256)) / 65536);
        ex = (118 * ((rux * rux + ruy * ruy) / 256)) / 65536; rl = rlen; tip_ok = tip_ok && rl >= ex - 1 && rl <= ex + 1;
        // blind sector: rod frozen at +97 deg (sin/cos at theta 24 deg: ux 3714, uy 1093) and grey
        blind_in = 8'd5; repeat (300_000) @(posedge clk);
        $display("blind: rbl %0d rux %0d ruy %0d rod_len %0d", rbl, rux, ruy, rlen);
        $display("%s: tip circle at the line end and blind-sector freeze", (tip_ok && rbl && rux < -3600 && rux > -3800 && ruy > -250 && ruy < 50) ? "PASS" : "FAIL");
        blind_in = 8'd0;
        $finish;
    end
endmodule
