`timescale 1ns/1ps
// ui_data61 continuity regression (V61g): the drawn arm tip and rod tip must move smoothly.
//  1. arm sweep -720..+720 deg (2 counts per sample) with the core's shortest-path re-origin applied to x
//     (x kept within +-540 counts), rod held at 0 / +30 / -60 / 180 deg;
//  2. rod sweep 0 -> +720 -> -720 deg (0.5 deg per sample) at arm 0 / +45 / +90 / -90 / 180 deg,
//     blind flag set while psi is in the pot dead zone +80..+114 deg.
// Checks per sample: arm tip and rod tip steps small; arm tip near the analytic front-view position;
// at a blind-sector entry the frozen rod stays on the same side (sign of rod_dx) as the last live rod.
module ui61_cont_tb;
    reg clk = 0, rst_n = 0, done = 0; always #10 clk = ~clk;
    reg signed [15:0] psi_in = 0; reg signed [31:0] x_in = 0; reg [7:0] blind_in = 0;
    wire rbl; wire [7:0] rlen;
    wire [103:0] f40; wire [309:0] f22; wire [9:0] task_col; wire [7:0] ebar; wire signed [8:0] pwmbar;
    wire [2:0] st; wire [2:0] md; wire signed [15:0] aex, aey, tex, tey, rdx, rdy; wire signed [13:0] aux, auy, tux, tuy, rux, ruy;
    wire [7:0] al, tl; wire ton, twe; wire [9:0] twa, twp; wire [15:0] twd;
    ui_data61 #(.CLK_HZ(1_000_000)) dut(.clk(clk), .rst_n(rst_n), .done(done), .mode(3'd3), .ext_mode(2'd0),
        .psi(psi_in), .w_q8(32'sd0), .x_q8(x_in), .u(9'sd0), .energy(32'sd8192), .arm_target(16'sd0), .traj_type(2'd0),
        .t_id(24'h0), .t_cfg(40'h0), .t_stat(8'h0), .blind(blind_in), .rod_blind(rbl), .rod_len(rlen),
        .f40(f40), .f22(f22), .task_col(task_col), .ebar(ebar), .pwmbar(pwmbar), .st_disp(st), .md_disp(md),
        .arm_ex(aex), .arm_ey(aey), .tgt_ex(tex), .tgt_ey(tey), .arm_ux(aux), .arm_uy(auy), .tgt_ux(tux), .tgt_uy(tuy),
        .arm_len(al), .tgt_len(tl), .rod_dx(rdx), .rod_dy(rdy), .rod_ux(rux), .rod_uy(ruy), .tgt_on(ton),
        .tr_we(twe), .tr_wa(twa), .tr_wd(twd), .tr_wptr(twp));

    integer errs = 0, n = 0, worst_arm = 0, worst_rod = 0, worst_pos = 0, entries = 0, side_errs = 0;
    integer pax, pay, prx, pry, d, k, j, xt, settle, loose, last_live_dx;
    reg prev_bl; real th, ex_exp, ey_exp;
    // one control sample: drive inputs, strobe done, wait for the geometry to publish
    task sample; begin
        @(posedge clk) done = 1; @(posedge clk) done = 0; repeat (62) @(posedge clk);
    end endtask
    function integer iabs; input integer v; iabs = v < 0 ? -v : v; endfunction
    task check(input integer arm_phase); begin
        n = n + 1;
        if (settle > 0) settle = settle - 1;
        else begin
            d = iabs(aex - pax) + iabs(aey - pay); if (d > worst_arm) worst_arm = d;
            if (d > 48) begin errs = errs + 1; if (errs < 10) $display("arm step %0d at n %0d (aex %0d->%0d)", d, n, pax, aex); end
            d = iabs(aex + rdx - prx) + iabs(aey + rdy - pry);
            if (rbl != prev_bl) begin loose = 14; if (rbl) begin entries = entries + 1;
                if (iabs(last_live_dx) > 160 && ((rdx < 0) != (last_live_dx < 0))) begin side_errs = side_errs + 1;
                    $display("blind entry on the other side at n %0d: live rod_dx %0d, frozen %0d", n, last_live_dx, rdx); end end end
            if (loose > 0) loose = loose - 1;
            else begin if (d > worst_rod) worst_rod = d;
                if (d > 64) begin errs = errs + 1; if (errs < 10) $display("rod step %0d at n %0d", d, n); end end
            if (arm_phase) begin   // analytic front view: tip = (-RX sin th, RY cos th), Q4; filter lag ~3 samples x 2 counts
                th = (xt - 6) * 2.0 * 3.14159265358979 / 1080.0;
                ex_exp = -2048.0 * $sin(th); ey_exp = 736.0 * $cos(th);
                d = iabs(aex - $rtoi(ex_exp)) + iabs(aey - $rtoi(ey_exp)); if (d > worst_pos) worst_pos = d;
                if (d > 140) begin errs = errs + 1; if (errs < 10) $display("arm tip off by %0d at %0d counts (aex %0d exp %0d)", d, xt, aex, $rtoi(ex_exp)); end
            end
        end
        if (!rbl) last_live_dx = rdx;
        pax = aex; pay = aey; prx = aex + rdx; pry = aey + rdy; prev_bl = rbl;
    end endtask
    function signed [31:0] core_x; input integer c;    // core re-origin: x within (-540, 540] counts
        integer w; begin w = c; while (w > 540) w = w - 1080; while (w <= -540) w = w + 1080; core_x = w * 256; end
    endfunction
    function [7:0] blind_of; input signed [15:0] p; blind_of = (p >= 16'sd14564 && p <= 16'sd20753) ? 8'd5 : 8'd0; endfunction   // +80..+114 deg
    integer rods [0:3]; integer arms [0:4];
    initial begin
        rods[0] = 0; rods[1] = 5461; rods[2] = -10923; rods[3] = -32768;
        arms[0] = 0; arms[1] = 135; arms[2] = 270; arms[3] = -270; arms[4] = 539;
        repeat (5) @(posedge clk); rst_n = 1; prev_bl = 0; loose = 0; last_live_dx = 0;
        // 1. arm sweeps
        for (j = 0; j < 4; j = j + 1) begin
            psi_in = rods[j]; xt = -2160; x_in = core_x(xt); settle = 60;
            for (k = 0; k < 60; k = k + 1) begin sample; check(1); end
            for (xt = -2160; xt <= 2160; xt = xt + 2) begin x_in = core_x(xt); sample; check(1); end
        end
        // 2. rod sweeps
        for (j = 0; j < 5; j = j + 1) begin
            x_in = core_x(arms[j]); psi_in = 0; blind_in = 0; settle = 60;
            for (k = 0; k < 60; k = k + 1) begin sample; check(0); end
            for (k = 0; k < 1440; k = k + 1) begin psi_in = psi_in + 16'sd91; blind_in = blind_of(psi_in); sample; check(0); end
            for (k = 0; k < 2880; k = k + 1) begin psi_in = psi_in - 16'sd91; blind_in = blind_of(psi_in); sample; check(0); end
        end
        $display("continuity: %0d samples, worst arm step %0d, rod step %0d (Q4), arm position error %0d, blind entries %0d, wrong side %0d",
            n, worst_arm, worst_rod, worst_pos, entries, side_errs);
        $display("%s: 3-D view continuity (arm +-720 deg with re-origin, rod +-720 deg through the blind sector)",
            (errs == 0 && side_errs == 0 && entries >= 10) ? "PASS" : "FAIL");
        $finish;
    end
endmodule
