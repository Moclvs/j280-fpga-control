`timescale 1ns/1ps
`include "ui61/ui61_paths.vh"
// V61 dashboard data path (sys_clk domain).
//  - display filters (IIR at the 333 Hz control rate) and a 4 Hz numeric latch, so numbers are readable;
//  - PWM direction with hysteresis; fixed-width digit codes with sign (fonts: see charsets.json);
//  - timers (current hold, last swing-up, longest hold) as BCD counters in 0.1 s;
//  - competition task states; 3-D view geometry (arm on the foreshortened circle, rod on the arm tip);
//  - trace samples (psi, u) every 7 control samples into the renderer's ring buffer.
// Digit codes, F40 set "0123456789+-. " (4 bit), F22 set "0123456789+-.:%sx " (5 bit).
(* syn_dspstyle = "logic" *)
module ui_data61 #(
    parameter CLK_HZ = 50_000_000
)(
    input clk, rst_n,
    input done,                          // control sample strobe (3 ms)
    input [2:0] mode,                    // IDLE SWING CATCH HOLD FAULT
    input [1:0] ext_mode,                // NORMAL POSITION TRAJECTORY
    input signed [15:0] psi,             // BAM, 0 = upright
    input signed [31:0] w_q8,            // BAM/sample, Q8
    input signed [31:0] x_q8,            // arm counts from origin, Q8
    input signed [8:0] u,                // duty -240..240
    input signed [31:0] energy,          // Q12, upright = 8192
    input signed [15:0] arm_target,      // counts: selected POSITION target or live waveform reference
    input [1:0] traj_type,               // sine, sinc, triangle, smooth square
    input [23:0] t_id, input [39:0] t_cfg, input [7:0] t_stat,   // touch diagnostics (unused)
    input [7:0] blind,                   // core: consecutive samples without a valid angle code
    output reg [103:0] f40,              // 26 chars x 4 bit: psi(5) w(4) th(5) thv(4) E(4) pwm(4), char 0 = MSBs
    output reg [309:0] f22,              // 62 chars x 5 bit: hold(7) swing(5) tgt(3) task0..4(5 each) touch(22)
    output reg [9:0] task_col,           // 5 x 2 bit: 0 idle, 1 done, 2 active
    output reg [7:0] ebar,               // 0..160 px
    output reg signed [8:0] pwmbar,      // -80..80 px
    output reg [2:0] st_disp,
    output reg [2:0] md_disp,           // 0 NORMAL 1 POSITION 2..5 trajectory sine/sinc/triangle/square
    // geometry (screen pixels Q4, unit vectors Q12)
    output reg signed [15:0] arm_ex, arm_ey, tgt_ex, tgt_ey,      // tip offsets from the view centre, Q4
    output reg signed [13:0] arm_ux, arm_uy, tgt_ux, tgt_uy,
    output reg [7:0] arm_len, tgt_len,
    output reg signed [15:0] rod_dx, rod_dy,                      // rod vector, Q4
    output reg signed [13:0] rod_ux, rod_uy,
    output reg tgt_on,
    output reg rod_blind,                // angle sensor dead zone: rod frozen at the sector centre, grey
    output reg [7:0] rod_len,            // rod segment length along the (non-unit) rod vector = ROD_L * |u|^2
    // trace ring buffer write port
    output reg tr_we, output reg [9:0] tr_wa, output reg [15:0] tr_wd,
    output reg [9:0] tr_wptr
);
    localparam ROD_L = 118, ARM_RX = 128, ARM_RY = 46;    // must match tools/ui61/ui61_gen.py
    `include "arm_scale79.vh"
    // ---------------- helpers ----------------
    function signed [31:0] iir;          // f += (v - f) >>> sh  (Q4 state)
        input signed [31:0] f, v; input [3:0] sh;
        iir = f + ((v - f + (32'sd1 <<< (sh - 1))) >>> sh);     // rounded, no truncation bias
    endfunction

    // ---------------- engineering values per sample ----------------
    wire signed [31:0] psi10 = ($signed(psi) * 32'sd225) >>> 12;                 // deg x10
    wire signed [31:0] wdeg  = ($signed(w_q8) * 32'sd117) >>> 14;                // deg/s
    // arm angle within +-180 deg, three registered stages (x_q8 settles ~20 clocks before `done`)
    reg signed [31:0] turns, x_approx, x_w, th10;
    always @(posedge clk) begin
        turns <= ($signed(x_q8) * ARM_TURNS_GAIN + 32'sd8388608) >>> 24;                  // nearest whole turn
        x_approx <= $signed(x_q8) - turns * ARM_TURN_Q8;
        // Correct reciprocal rounding at the half-turn seam, including signed Q8 fractions.
        x_w <= x_approx > ARM_HALF_Q8 ? x_approx - ARM_TURN_Q8 :
               x_approx <= -ARM_HALF_Q8 ? x_approx + ARM_TURN_Q8 : x_approx;
        th10 <= (x_w * ARM_DECI_DEG_GAIN + 32'sd262144) >>> 19;
    end
    reg  signed [31:0] x_prev;
    wire signed [31:0] dx0   = x_q8 - x_prev;
    reg  signed [31:0] dx;                                                       // registered, modulo one turn
    always @(posedge clk) begin
        dx  <= dx0 > ARM_HALF_Q8 ? dx0 - ARM_TURN_Q8 : dx0 < -ARM_HALF_Q8 ? dx0 + ARM_TURN_Q8 : dx0;   // Q8, +-half a turn
    end
    wire signed [31:0] thv   = (dx * ARM_DEG_PER_S_GAIN) >>> 11;                           // deg/s
    wire signed [31:0] e100  = (energy * 32'sd25) >>> 11;                        // E/E0 x100
    wire signed [31:0] pwm   = ($signed(u) * 32'sd427) >>> 10;                   // percent
    reg signed [31:0] f_psi, f_w, f_th, f_thv, f_e, f_pwm;                       // Q8
    reg signed [31:0] r_psi10, r_wdeg, r_th10, r_thv, r_e100, r_pwm; reg done_d;   // registered conversions
    always @(posedge clk) begin
        r_psi10 <= psi10; r_wdeg <= wdeg; r_th10 <= th10; r_thv <= thv; r_e100 <= e100; r_pwm <= pwm; done_d <= done;
    end
    reg signed [31:0] g_psi, g_x;                                                // graphics filters (Q4)
    wire signed [31:0] gx0 = ($signed(x_q8) >>> 4) - g_x;
    reg  signed [31:0] gxd;                                                      // arm filter step, modulo one turn (Q4)
    always @(posedge clk) gxd <= gx0 > ARM_HALF_Q4 ? gx0 - ARM_TURN_Q4 : gx0 < -ARM_HALF_Q4 ? gx0 + ARM_TURN_Q4 : gx0;
    // blind sector (pot dead zone, psi about +80..+114 deg): freeze the drawn rod at its centre, release 30 ms
    localparam signed [15:0] BLIND_PSI = 16'sd17658;                             // +97 deg in BAM
    reg blind_hold; reg [3:0] blind_rel;
    wire signed [15:0] gd = psi - g_psi[19:4];                                   // BAM difference, 16-bit wrap
    wire signed [31:0] fd0 = r_psi10 - ((f_psi + 32'sd128) >>> 8);
    reg signed [31:0] fd10, f_inc, td10, t_inc;
    wire signed [31:0] td0 = r_th10 - ((f_th + 32'sd128) >>> 8);
    always @(posedge clk) begin
        td10 <= td0 > 32'sd1800 ? td0 - 32'sd3600 : td0 < -32'sd1800 ? td0 + 32'sd3600 : td0;
        t_inc <= ((td10 <<< 8) + 32'sd8) >>> 4;
        fd10 <= fd0 > 32'sd1800 ? fd0 - 32'sd3600 : fd0 < -32'sd1800 ? fd0 + 32'sd3600 : fd0;
        f_inc <= ((fd10 <<< 8) + 32'sd8) >>> 4;
    end
    function signed [31:0] psi_wrap; input signed [31:0] v;
        psi_wrap = v > (32'sd1800 <<< 8) ? v - (32'sd3600 <<< 8) : v < -(32'sd1800 <<< 8) ? v + (32'sd3600 <<< 8) : v;
    endfunction
    reg pwm_neg;
    wire signed [31:0] down10 = r_psi10 >= 0 ? r_psi10 - 32'sd1800 : r_psi10 + 32'sd1800;   // angle from the bottom, deg x10
    reg [2:0] tr_div;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_prev <= 0; f_psi <= 0; f_w <= 0; f_th <= 0; f_thv <= 0; f_e <= 0; f_pwm <= 0; g_psi <= 0; g_x <= 0;
            pwm_neg <= 0; blind_hold <= 0; blind_rel <= 0; tr_div <= 0; tr_we <= 0; tr_wa <= 0; tr_wd <= 0; tr_wptr <= 0;
        end else begin
            tr_we <= 0;
            if (done) x_prev <= x_q8;
            if (done_d) begin
                f_psi <= psi_wrap(f_psi + f_inc);                                // wrap-safe at +-180 deg
                f_w   <= iir(f_w,   r_wdeg  <<< 8, 4'd5);
                f_th  <= psi_wrap(f_th + t_inc);                                 // wrap-safe at +-180 deg
                f_thv <= iir(f_thv, r_thv   <<< 8, 4'd6);
                f_e   <= iir(f_e,   r_e100  <<< 8, 4'd5);
                f_pwm <= iir(f_pwm, r_pwm   <<< 8, 4'd5);
                if (blind != 8'd0) begin blind_hold <= 1; blind_rel <= 4'd10; end
                else if (blind_rel != 0) blind_rel <= blind_rel - 1'b1;
                else blind_hold <= 0;
                if (blind_hold || blind != 8'd0) g_psi <= {{12{BLIND_PSI[15]}}, BLIND_PSI, 4'b0};
                else g_psi <= g_psi + ({{12{gd[15]}}, gd, 4'b0} >>> 2);         // wrap-safe: modular BAM difference
                g_x   <= g_x + ((gxd + 32'sd2) >>> 2);                           // Q4 counts, modular difference
                if (f_pwm > (32'sd4 <<< 8)) pwm_neg <= 0; else if (f_pwm < -(32'sd4 <<< 8)) pwm_neg <= 1;
                // trace: every 7 samples (21 ms/px), y offsets inside the 90 px box (mid = 45)
                tr_div <= tr_div == 3'd6 ? 3'd0 : tr_div + 1'b1;
                if (tr_div == 2'd0) begin
                    tr_we <= 1; tr_wa <= tr_wptr; tr_wptr <= tr_wptr + 1'b1;
                    tr_wd <= {clamp_y(45 - (mode == 3'd2 || mode == 3'd3 ? (r_psi10 * 230) >>> 10 : (down10 * 26) >>> 10)),
                              clamp_y(45 - (($signed(u) * 338) >>> 10))};
                end
            end
            // keep the drawn arm within +-half a turn; the LUT index is periodic in one turn
            else if (g_x > ARM_HALF_Q4) g_x <= g_x - ARM_TURN_Q4;
            else if (g_x < -ARM_HALF_Q4) g_x <= g_x + ARM_TURN_Q4;
        end
    end
    function [7:0] clamp_y; input signed [31:0] v; clamp_y = v < 1 ? 8'd1 : v > 89 ? 8'd89 : v[7:0]; endfunction

    // ---------------- timers (0.1 s ticks) and task logic ----------------
    localparam TENTH = CLK_HZ / 10;
    reg [23:0] tdiv; wire tick = tdiv == TENTH - 1;
    always @(posedge clk or negedge rst_n) if (!rst_n) tdiv <= 0; else tdiv <= tick ? 24'd0 : tdiv + 1'b1;
    // BCD counters: hold mm:ss.d (5 digits), swing ss.d (3), longest sss.d (4)
    reg [3:0] h_m1, h_m0, h_s1, h_s0, h_d, s_s1, s_s0, s_d, l_s2, l_s1, l_s0, l_d;
    reg [3:0] q_s1, q_s0, q_d;                       // running swing-up timer
    reg [3:0] c_s2, c_s1, c_s0, c_d;                 // current hold in sss.d
    reg [2:0] mode_q; reg swung; reg [7:0] pushes, sweeps; reg excursion; reg [3:0] calm;
    reg [8:0] reach_samples;
    reg signed [15:0] previous_target;
    reg reached; reg [1:0] ext_q; reg traj_side_q;
    wire signed [15:0] psi_abs = psi < 0 ? -psi : psi;
    wire in_hold = mode == 3'd3;
    function [15:0] bcd_inc; input [15:0] b; input [3:0] top3; // 4-digit decimal increment of {d3,d2,d1,d0}
        reg [3:0] d0, d1, d2, d3;
        begin
            {d3, d2, d1, d0} = b;
            if (d0 != 9) d0 = d0 + 1; else begin d0 = 0;
                if (d1 != 9) d1 = d1 + 1; else begin d1 = 0;
                    if (d2 != 9) d2 = d2 + 1; else begin d2 = 0; if (d3 != top3) d3 = d3 + 1; else d3 = 0; end end end
            bcd_inc = {d3, d2, d1, d0};
        end
    endfunction
    // x_w and the selected target are within one signed turn. The same
    // angular neighbourhood can straddle -540/+540 at the rear of the dial.
    wire signed [11:0] tgt_err = $signed(x_w[19:8]) - $signed(arm_target[11:0]);
    reg tgt_close;
    always @(posedge clk) tgt_close <= (tgt_err > -12 && tgt_err < 12) ||
                                       (tgt_err > 1068 && tgt_err < 1092) ||
                                       (tgt_err < -1068 && tgt_err > -1092);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            {h_m1, h_m0, h_s1, h_s0, h_d} <= 0; {c_s2, c_s1, c_s0, c_d} <= 0; {s_s1, s_s0, s_d} <= 0; {l_s2, l_s1, l_s0, l_d} <= 0; {q_s1, q_s0, q_d} <= 0;
            mode_q <= 0; swung <= 0; pushes <= 0; sweeps <= 0; excursion <= 0; calm <= 0;
            reach_samples <= 0; previous_target <= 0; reached <= 0;
            ext_q <= 0; traj_side_q <= 0;
        end else begin
            mode_q <= mode; ext_q <= ext_mode;
            // swing-up timer: runs in SWING/CATCH, latched at HOLD entry
            if (mode == 3'd1 && (mode_q == 3'd0 || mode_q == 3'd3 || mode_q == 3'd4)) {q_s1, q_s0, q_d} <= 0;
            else if ((mode == 3'd1 || mode == 3'd2) && tick && {q_s1, q_s0, q_d} != 12'h999) {q_s1, q_s0, q_d} <= bcd_inc({4'd0, q_s1, q_s0, q_d}, 4'd9);
            if (in_hold && mode_q == 3'd2) begin {s_s1, s_s0, s_d} <= {q_s1, q_s0, q_d}; swung <= 1; end
            // current hold mm:ss.d
            if (!in_hold) {h_m1, h_m0, h_s1, h_s0, h_d} <= 0;
            else if (tick) begin
                if (h_d != 9) h_d <= h_d + 1; else begin h_d <= 0;
                    if (h_s0 != 9) h_s0 <= h_s0 + 1; else begin h_s0 <= 0;
                        if (h_s1 != 5) h_s1 <= h_s1 + 1; else begin h_s1 <= 0;
                            if (h_m0 != 9) h_m0 <= h_m0 + 1; else begin h_m0 <= 0; if (h_m1 != 9) h_m1 <= h_m1 + 1; end end end end
            end
            // current hold in sss.d and the longest hold (BCD compares lexicographically)
            if (!in_hold) {c_s2, c_s1, c_s0, c_d} <= 0;
            else if (tick && {c_s2, c_s1, c_s0, c_d} != 16'h9999) {c_s2, c_s1, c_s0, c_d} <= bcd_inc({c_s2, c_s1, c_s0, c_d}, 4'd9);
            if ({c_s2, c_s1, c_s0, c_d} > {l_s2, l_s1, l_s0, l_d}) {l_s2, l_s1, l_s0, l_d} <= {c_s2, c_s1, c_s0, c_d};
            // push recoveries: |psi| beyond 8 deg in HOLD, then back under 2 deg for 0.5 s without leaving HOLD
            if (!in_hold) begin excursion <= 0; calm <= 0; end
            else if (psi_abs > 16'sd1456) begin excursion <= 1; calm <= 0; end
            else if (excursion && psi_abs < 16'sd364) begin
                if (tick) calm <= calm + 1'b1;
                if (calm == 4'd5) begin excursion <= 0; calm <= 0; if (pushes != 8'd99) pushes <= pushes + 1'b1; end
            end else calm <= 0;
            // 335 consecutive observations span 334 control intervals (1.002 s).
            // Even a 1-degree jog starts a fresh dwell for the newly selected angle.
            previous_target <= arm_target;
            if (!in_hold || ext_mode != 2'd1 || !tgt_close || arm_target != previous_target) begin
                reach_samples <= 0;
                reached <= 0;
            end else if (done && !reached) begin
                if (reach_samples == 9'd334) reached <= 1;
                else reach_samples <= reach_samples + 1'b1;
            end
            // trajectory sweeps: target sign changes while in HOLD
            traj_side_q <= arm_target[15];
            if (ext_mode == 2'd2 && in_hold && traj_side_q != arm_target[15] && sweeps != 8'd99) sweeps <= sweeps + 1'b1;
            if (ext_mode != 2'd2 && ext_q == 2'd2) sweeps <= 0;
        end
    end

    // ---------------- 4 Hz numeric latch and digit formatting ----------------
    reg [23:0] nd; wire num_tick = nd == CLK_HZ / 4 - 1;
    always @(posedge clk or negedge rst_n) if (!rst_n) nd <= 0; else nd <= num_tick ? 24'd0 : nd + 1'b1;
    // BCD conversion by repeated subtraction, one field per pass
    reg [2:0] cv_i; reg cv_busy; reg [13:0] cv_v; reg [3:0] cv_d [0:3]; reg [1:0] cv_k; reg [13:0] cv_w;
    reg cv_neg [0:7]; reg [15:0] cv_out [0:7]; reg cv_big [0:7];   // cv_big: |x10 value| > 999, digits hold whole units   // fields: 0 psi 1 w 2 th 3 thv 4 E 5 pwm 6 tgt 7 pushes/sweeps (unused slot)
    reg signed [31:0] lat [0:7];
    // per-field magnitude / sign / whole-degree flag, registered one clock after the 4 Hz latch
    reg [13:0] lm [0:7]; reg ln [0:7], lb [0:7]; integer jm;
    reg [13:0] m0; reg n0, b0;
    // v78: split rounding from magnitude formatting for 50 MHz timing.
    // Magnitude, sign and whole-degree flag all use the same previous sample;
    // the 4 Hz numeric display gains one clock (20 ns) of conversion latency.
    reg signed [31:0] psi_rounded78;
    always @(posedge clk) begin
        psi_rounded78 <= rq4(f_psi);
        m0 <= magx10(psi_rounded78);
        n0 <= psi_rounded78 < 0;
        b0 <= (psi_rounded78 > 999) || (psi_rounded78 < -999);
    end
    always @(posedge clk) for (jm = 0; jm < 8; jm = jm + 1) begin
        lm[jm] <= (jm == 0 || jm == 2) ? magx10(lat[jm]) : mag999(lat[jm]);
        ln[jm] <= lat[jm] < 0; lb[jm] <= (lat[jm] > 999) || (lat[jm] < -999);
    end
    wire [13:0] pow10 = cv_k == 0 ? 14'd1000 : cv_k == 1 ? 14'd100 : cv_k == 2 ? 14'd10 : 14'd1;
    integer j;
    function signed [31:0] rq4; input signed [31:0] v; rq4 = (v + 32'sd128) >>> 8; endfunction   // Q8 -> integer, rounded
    function [13:0] mag999; input signed [31:0] v; reg signed [31:0] a; begin a = v < 0 ? -v : v; mag999 = a > 999 ? 14'd999 : a[13:0]; end endfunction
    function [13:0] magx10; input signed [31:0] v; reg signed [31:0] a; begin a = v < 0 ? -v : v;   // x10 field: >99.9 -> whole units
        magx10 = a > 999 ? (((a * 205) >>> 11) > 999 ? 14'd999 : ((a * 205) >>> 11)) : a[13:0]; end endfunction
    wire signed [31:0] tgt_deg = (arm_target * ARM_TARGET_DEG_GAIN + 32'sd512) >>> 10;
    reg [8:0] position_degrees;
    always @(posedge clk)
        position_degrees <= tgt_deg < 0 ? tgt_deg[8:0] + 9'd360 : tgt_deg[8:0];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cv_busy <= 0; cv_i <= 0; cv_k <= 0; cv_v <= 0; cv_w <= 0;
            for (j = 0; j < 8; j = j + 1) begin cv_out[j] <= 0; cv_neg[j] <= 0; cv_big[j] <= 0; lat[j] <= 0; end
            for (j = 0; j < 4; j = j + 1) cv_d[j] <= 0;
        end else if (num_tick && !cv_busy) begin
            lat[0] <= rq4(f_psi); lat[1] <= rq4(f_w); lat[2] <= rq4(f_th); lat[3] <= rq4(f_thv);
            lat[4] <= rq4(f_e); lat[5] <= pwm_neg ? -rq4(f_pwm < 0 ? -f_pwm : f_pwm) : rq4(f_pwm < 0 ? -f_pwm : f_pwm);
            lat[6] <= ext_mode == 2'd1 ? $signed({1'b0,position_degrees}) : tgt_deg; lat[7] <= 0;
            cv_busy <= 1; cv_i <= 0; cv_k <= 0; cv_d[0] <= 0; cv_d[1] <= 0; cv_d[2] <= 0; cv_d[3] <= 0;
            cv_v <= m0; cv_neg[0] <= n0; cv_big[0] <= b0;
        end else if (cv_busy) begin
            if (cv_v >= pow10 && cv_k != 3) begin cv_v <= cv_v - pow10; cv_d[cv_k] <= cv_d[cv_k] + 1'b1; end
            else if (cv_k != 3) cv_k <= cv_k + 1'b1;
            else begin
                cv_out[cv_i] <= {cv_d[0], cv_d[1], cv_d[2], cv_v[3:0]};
                if (cv_i == 3'd6) cv_busy <= 0;
                else begin
                    cv_i <= cv_i + 1'b1; cv_k <= 0; cv_d[0] <= 0; cv_d[1] <= 0; cv_d[2] <= 0; cv_d[3] <= 0;
                    cv_v <= lm[cv_i + 1'b1]; cv_neg[cv_i + 1'b1] <= ln[cv_i + 1'b1]; cv_big[cv_i + 1'b1] <= lb[cv_i + 1'b1];
                end
            end
        end
    end
    // character codes
    localparam [3:0] A_P = 10, A_M = 11, A_DOT = 12, A_SP = 13;
    localparam [4:0] B_P = 10, B_M = 11, B_DOT = 12, B_COL = 13, B_PCT = 14, B_S = 15, B_X = 16, B_SP = 17;
    function [3:0] sgn4; input n; sgn4 = n ? A_M : A_P; endfunction
    function [4:0] dg; input [3:0] d; dg = {1'b0, d}; endfunction
    function [4:0] hx; input [3:0] d; hx = d < 10 ? {1'b0, d} : 5'd18 + (d - 4'd10); endfunction   // 'A' = 18
    function [4:0] sgn5; input n; sgn5 = n ? B_M : B_P; endfunction
    // d = {thousands, hundreds, tens, ones}
    function [19:0] fmt_x10_5;           // [S][tens|sp][ones][.][tenths] from deg x10; big: [S][hundreds][tens][ones][sp]
        input [15:0] d; input n; input big;
        fmt_x10_5 = big ? {sgn4(n), d[11:8], d[7:4], d[3:0], A_SP} : {sgn4(n), d[11:8] == 0 ? A_SP : d[11:8], d[7:4], A_DOT, d[3:0]};
    endfunction
    function [15:0] fmt_int4;            // [S][hundreds|sp][tens|sp][ones]
        input [15:0] d; input n;
        fmt_int4 = {sgn4(n), d[11:8] == 0 ? A_SP : d[11:8], (d[11:8] == 0 && d[7:4] == 0) ? A_SP : d[7:4], d[3:0]};
    endfunction
    wire [14:0] position_digits = {dg(cv_out[6][11:8]), dg(cv_out[6][7:4]), dg(cv_out[6][3:0])};
    wire [15:0] E_d = cv_out[4];
    reg [3:0] ex_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin f40 <= {26{A_SP}}; f22 <= {62{B_SP}}; task_col <= 0; rod_blind <= 0; ebar <= 0; pwmbar <= 0; st_disp <= 0; md_disp <= 0; tgt_on <= 0; end
        else begin
            rod_blind <= blind_hold;
            st_disp <= mode > 3'd4 ? 3'd0 : mode; md_disp <= ext_mode == 2'd2 ? 3'd2 + traj_type : {1'b0, ext_mode}; tgt_on <= ext_mode != 2'd0;
            f40 <= {fmt_x10_5(cv_out[0], cv_neg[0], cv_big[0]), fmt_int4(cv_out[1], cv_neg[1]), fmt_x10_5(cv_out[2], cv_neg[2], cv_big[2]),
                    fmt_int4(cv_out[3], cv_neg[3]), E_d[11:8], A_DOT, E_d[7:4], E_d[3:0], fmt_int4(cv_out[5], cv_neg[5])};
            f22 <= {dg(h_m1), dg(h_m0), B_COL, dg(h_s1), dg(h_s0), B_DOT, dg(h_d),                    // hold  mm:ss.d
                    !swung ? {5{B_SP}} : {s_s1 == 0 ? B_SP : dg(s_s1), dg(s_s0), B_DOT, dg(s_d), B_S},  // swing  ss.d s
                    ext_mode == 2'd1 ? position_digits : ext_mode != 0 ? {sgn5(cv_neg[6]), dg(cv_out[6][7:4]), dg(cv_out[6][3:0])} : {B_SP, B_SP, B_SP},
                    swung ? {B_SP, s_s1 == 0 ? B_SP : dg(s_s1), dg(s_s0), B_DOT, dg(s_d)} : {5{B_SP}},       // task0
                    {l_s2 == 0 ? B_SP : dg(l_s2), (l_s2 == 0 && l_s1 == 0) ? B_SP : dg(l_s1), dg(l_s0), B_DOT, dg(l_d)},
                    pushes == 0 ? {5{B_SP}} : count5(pushes),
                    ext_mode == 2'd1 ? {B_SP, B_SP, position_digits} : {5{B_SP}},
                    sweeps == 0 ? {5{B_SP}} : count5(sweeps),
                    {22{B_SP}}};                                                                    // (touch readout removed)
            task_col <= {swung ? 2'd1 : 2'd0,
                         ({l_s2, l_s1} != 0) ? 2'd1 : in_hold ? 2'd2 : 2'd0,
                         pushes != 0 ? 2'd1 : 2'd0,
                         ext_mode == 2'd1 ? (reached ? 2'd1 : 2'd2) : 2'd0,
                         ext_mode == 2'd2 ? (sweeps >= 2 ? 2'd1 : 2'd2) : 2'd0};
            ebar <= f_e <= 0 ? 8'd0 : rq4(f_e) >= 150 ? 8'd160 : ((rq4(f_e) * 32'sd1092) >>> 10);
            pwmbar <= (rq4(f_pwm) * 32'sd205) >>> 8;
        end
    end
    function [24:0] count5;              // right-aligned "x" + 1-2 digits
        input [7:0] c; reg [3:0] t, o; reg [7:0] r;
        begin
            t = c / 10; o = c % 10;
            count5 = t == 0 ? {B_SP, B_SP, B_SP, B_X, 1'b0, o} : {B_SP, B_SP, B_X, 1'b0, t, 1'b0, o};   // 25 bits
        end
    endfunction

    // ---------------- geometry (once per ~3 ms, sequential) ----------------
    reg [59:0] arm_lut [0:1023];
    reg [15:0] sin_lut [0:1023];
    initial begin $readmemh(`UI61_ARM, arm_lut); $readmemh(`UI61_SIN, sin_lut); end
    reg [4:0] gs; reg [9:0] la; reg [59:0] lq; reg [9:0] sa; reg signed [15:0] sq;
    reg signed [15:0] s_psi, c_psi, s_th, c_th;
    reg signed [15:0] n_arm_ex, n_arm_ey, n_tgt_ex, n_tgt_ey, n_rod_dx, n_rod_dy;   // shadow geometry
    reg signed [13:0] n_arm_ux, n_arm_uy, n_tgt_ux, n_tgt_uy, n_rod_ux, n_rod_uy; reg [7:0] n_arm_len, n_tgt_len, n_rod_len;
    always @(posedge clk) begin lq <= arm_lut[la]; sq <= sin_lut[sa]; end
    wire signed [31:0] th_cnt = g_x >>> 4;                            // counts
    wire signed [31:0] k_arm_f = (th_cnt * ARM_CIRCLE_GAIN) >>> 10;
    wire [9:0] k_arm = k_arm_f[9:0];
    wire signed [31:0] tq = arm_target;
    wire signed [31:0] k_tgt_f = (tq * ARM_CIRCLE_GAIN) >>> 10;
    wire [9:0] k_tgt = k_tgt_f[9:0];
    wire [9:0] k_psi = g_psi[19:10];                                  // BAM>>6 (Q4 state)
    reg signed [31:0] m1;
    reg signed [17:0] mua, mub; wire signed [35:0] mup;
    ui61_mul u_mul(.clk(clk), .a(mua), .b(mub), .p(mup));
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gs <= 0; la <= 0; sa <= 0; s_psi <= 0; c_psi <= 0; s_th <= 0; c_th <= 0; m1 <= 0; mua <= 0; mub <= 0;
            arm_ex <= 0; arm_ey <= 0; tgt_ex <= 0; tgt_ey <= 0; arm_ux <= 0; arm_uy <= 0; tgt_ux <= 0; tgt_uy <= 0;
            arm_len <= 0; tgt_len <= 0; rod_dx <= 0; rod_dy <= 0; rod_ux <= 0; rod_uy <= 0; rod_len <= ROD_L;
            n_arm_ex <= 0; n_arm_ey <= 0; n_tgt_ex <= 0; n_tgt_ey <= 0; n_arm_ux <= 0; n_arm_uy <= 0; n_tgt_ux <= 0; n_tgt_uy <= 0;
            n_arm_len <= 0; n_tgt_len <= 0; n_rod_dx <= 0; n_rod_dy <= 0; n_rod_ux <= 0; n_rod_uy <= 0; n_rod_len <= ROD_L;
        end else begin
            case (gs)
            0: if (done) begin la <= k_arm; sa <= k_psi; gs <= 1; end
            1: begin la <= k_tgt; sa <= k_psi + 10'd256; gs <= 2; end
            2: begin {n_arm_ex[11:0], n_arm_ey[11:0], n_arm_ux, n_arm_uy, n_arm_len} <= lq; s_psi <= sq; sa <= k_arm; gs <= 3; end
            3: begin {n_tgt_ex[11:0], n_tgt_ey[11:0], n_tgt_ux, n_tgt_uy, n_tgt_len} <= lq; c_psi <= sq; sa <= k_arm + 10'd256; gs <= 4; end
            4: begin n_arm_ex[15:12] <= {4{n_arm_ex[11]}}; n_arm_ey[15:12] <= {4{n_arm_ey[11]}};
                     n_tgt_ex[15:12] <= {4{n_tgt_ex[11]}}; n_tgt_ey[15:12] <= {4{n_tgt_ey[11]}}; s_th <= sq; gs <= 5; end
            5: begin c_th <= sq; gs <= 6; end
            // variable products go through the shared registered multiplier (result one clock later)
            6:  begin mua <= s_psi; mub <= c_th; gs <= 7; end
            7:  gs <= 8;
            8:  begin m1 <= mup >>> 14; gs <= 9; end                           // sin(psi) cos(th), Q14
            9:  begin n_rod_ux <= -(m1 >>> 2); mua <= -m1; mub <= ROD_L; gs <= 10; end   // front view: x mirrored
            10: begin mua <= s_psi; mub <= s_th; gs <= 11; end
            11: begin n_rod_dx <= mup >>> 10; gs <= 12; end
            12: begin m1 <= -(((mup >>> 14) * ARM_RY) >>> 7) - c_psi; gs <= 13; end   // -cos(psi) - (RY/RX) sin(psi) sin(th)
            13: begin n_rod_uy <= m1 >>> 2; mua <= m1; mub <= ROD_L; gs <= 14; end
            14: gs <= 15;
            15: begin n_rod_dy <= mup >>> 10; mua <= n_rod_ux; mub <= n_rod_ux; gs <= 16; end
            16: begin mua <= n_rod_uy; mub <= n_rod_uy; gs <= 17; end
            17: begin m1 <= mup >>> 8; gs <= 18; end                         // ux^2 (Q16)
            18: begin m1 <= m1 + (mup >>> 8); gs <= 19; end                 // + uy^2
            19: begin n_rod_len <= (m1 * ROD_L + 32'sd32768) >>> 16; gs <= 20; end
            20: begin arm_ex <= n_arm_ex; arm_ey <= n_arm_ey; tgt_ex <= n_tgt_ex; tgt_ey <= n_tgt_ey; arm_ux <= n_arm_ux; arm_uy <= n_arm_uy;
                      tgt_ux <= n_tgt_ux; tgt_uy <= n_tgt_uy; arm_len <= n_arm_len; tgt_len <= n_tgt_len; rod_dx <= n_rod_dx; rod_dy <= n_rod_dy;
                      rod_ux <= n_rod_ux; rod_uy <= n_rod_uy; rod_len <= n_rod_len; gs <= 0; end   // publish together (snapshot is asynchronous)
            default: gs <= 0;
            endcase
        end
    end
endmodule

// registered signed multiplier, kept on a DSP block (ui_data61 maps its constant products to logic)
(* syn_dspstyle = "dsp" *)
module ui61_mul(input clk, input signed [17:0] a, b, output reg signed [35:0] p);
    always @(posedge clk) p <= a * b;
endmodule
