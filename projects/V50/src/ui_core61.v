`timescale 1ns/1ps
// V61 LCD subsystem: display data path (sys_clk), one coherent mailbox per frame, renderer (lcd_pclk),
// trace ring buffer and LCD timing.
module ui_core61(
    input sys_clk, sys_rst_n,
    input done,
    input signed [15:0] encoder_counts, request_q8,
    input plot_enabled, plot_restart,
    input [2:0] mode,
    input [1:0] ext_mode,
    input signed [15:0] psi,
    input signed [31:0] w_q8, x_q8, energy,
    input signed [8:0] u,
    input signed [15:0] arm_target,
    input [1:0] traj_type,
    input [7:0] blind,
    output lcd_de, lcd_hs, lcd_vs, lcd_bl, lcd_clk, lcd_rst,
    output [15:0] lcd_rgb
);
    localparam LEAD = 5;
    // ---------------- clocks and LCD-domain reset ----------------
    wire lcd_pclk, lcd_lock;
    clk_div u_clk_div(.clk(sys_clk), .rst_n(sys_rst_n), .lcd_pclk(lcd_pclk), .lcd_lock(lcd_lock));
    reg [1:0] lcd_rs;
    always @(posedge lcd_pclk or negedge sys_rst_n) if (!sys_rst_n) lcd_rs <= 2'b00; else lcd_rs <= {lcd_rs[0], lcd_lock};
    wire lcd_rst_n = lcd_rs[1];

    // ---------------- display data (sys_clk) ----------------
    wire [103:0] f40; wire [309:0] f22; wire [9:0] task_col; wire [7:0] ebar; wire signed [8:0] pwmbar;
    wire [2:0] st; wire [2:0] md; wire signed [15:0] arm_ex, arm_ey, tgt_ex, tgt_ey, rod_dx, rod_dy;
    wire signed [13:0] arm_ux, arm_uy, tgt_ux, tgt_uy, rod_ux, rod_uy; wire [7:0] arm_len, tgt_len, rod_len; wire tgt_on, rod_blind;
    wire tr_we; wire [9:0] tr_wa, tr_wptr; wire [15:0] tr_wd;
    ui_data61 ud(.clk(sys_clk), .rst_n(sys_rst_n), .done(done), .mode(mode), .ext_mode(ext_mode), .psi(psi),
        .w_q8(w_q8), .x_q8(x_q8), .u(u), .energy(energy), .arm_target(arm_target), .traj_type(traj_type),
        .t_id(24'd0), .t_cfg(40'd0), .t_stat(8'd0), .blind(blind), .rod_blind(rod_blind), .rod_len(rod_len),
        .f40(f40), .f22(f22), .task_col(task_col), .ebar(ebar), .pwmbar(pwmbar), .st_disp(st), .md_disp(md),
        .arm_ex(arm_ex), .arm_ey(arm_ey), .tgt_ex(tgt_ex), .tgt_ey(tgt_ey), .arm_ux(arm_ux), .arm_uy(arm_uy),
        .tgt_ux(tgt_ux), .tgt_uy(tgt_uy), .arm_len(arm_len), .tgt_len(tgt_len), .rod_dx(rod_dx), .rod_dy(rod_dy),
        .rod_ux(rod_ux), .rod_uy(rod_uy), .tgt_on(tgt_on), .tr_we(tr_we), .tr_wa(tr_wa), .tr_wd(tr_wd), .tr_wptr(tr_wptr));

    // ---------------- LCD timing ----------------
    wire pixel_req; wire [10:0] px, py, h_disp, v_disp; wire [15:0] pixel_data;
    lcd_driver #(.LEAD(LEAD)) u_lcd_driver(.lcd_pclk(lcd_pclk), .rst_n(lcd_rst_n), .pixel_req(pixel_req),
        .pixel_data(pixel_data), .pixel_xpos(px), .pixel_ypos(py), .h_disp(h_disp), .v_disp(v_disp),
        .lcd_de(lcd_de), .lcd_hs(lcd_hs), .lcd_vs(lcd_vs), .lcd_bl(lcd_bl), .lcd_clk(lcd_clk), .lcd_rst(lcd_rst), .lcd_rgb(lcd_rgb));
    wire frame_end = px == 11'd799 && py == 11'd479;

    // ---------------- one mailbox per frame (bundled data; false paths in top.sdc) ----------------
    wire hist_we;
    wire [9:0] hist_next;
    wire [8:0] hist_count;
    wire [15:0] hist_data;
    ui87_position_history history(.clk(sys_clk), .rst_n(sys_rst_n), .done(done),
        .active(plot_enabled && mode == 3'd3), .restart(plot_restart),
        .encoder_counts(encoder_counts), .request_q8(request_q8),
        .we(hist_we), .wd(hist_data), .next_addr(hist_next), .count(hist_count));

    localparam W = 10 + 9 + 104 + 310 + 10 + 8 + 9 + 3 + 3 + 64 + 56 + 16 + 32 + 28 + 1 + 10 + 1 + 8;
    wire [W-1:0] pk_s = {hist_next, hist_count, f40, f22, task_col, ebar, pwmbar, st, md, arm_ex, arm_ey, tgt_ex, tgt_ey,
                         arm_ux, arm_uy, tgt_ux, tgt_uy, arm_len, tgt_len, rod_dx, rod_dy, rod_ux, rod_uy, tgt_on, tr_wptr, rod_blind, rod_len};
    wire [W-1:0] pk;
    ui_snapshot #(.WIDTH(W)) u_snapshot(.sys_clk(sys_clk), .lcd_clk(lcd_pclk), .rst_n(sys_rst_n), .lcd_rst_n(lcd_rst_n),
        .frame_end(frame_end), .source_data(pk_s), .display_data(pk));
    wire [103:0] f40_l; wire [309:0] f22_l; wire [9:0] task_l; wire [7:0] ebar_l; wire signed [8:0] pwm_l;
    wire [2:0] st_l; wire [2:0] md_l; wire signed [15:0] aex_l, aey_l, tex_l, tey_l, rdx_l, rdy_l;
    wire signed [13:0] aux_l, auy_l, tux_l, tuy_l, rux_l, ruy_l; wire [7:0] al_l, tl_l; wire ton_l, rbl_l; wire [9:0] wptr_l; wire [7:0] rl_l;
    wire [9:0] hist_next_l; wire [8:0] hist_count_l;
    assign {hist_next_l, hist_count_l, f40_l, f22_l, task_l, ebar_l, pwm_l, st_l, md_l, aex_l, aey_l, tex_l, tey_l,
            aux_l, auy_l, tux_l, tuy_l, al_l, tl_l, rdx_l, rdy_l, rux_l, ruy_l, ton_l, wptr_l, rbl_l, rl_l} = pk;

    // ---------------- renderer ----------------
    wire [9:0] tr_ra; wire [15:0] tr_rd; wire [15:0] dash_pixel;
    ui61_trace_ram u_trace(.wclk(sys_clk), .we(tr_we), .wa(tr_wa), .wd(tr_wd), .rclk(lcd_pclk), .ra(tr_ra), .rd(tr_rd));
    wire [9:0] hist_ra; wire [15:0] hist_rd;
    ui61_trace_ram position_ram(.wclk(sys_clk), .we(hist_we), .wa(hist_next), .wd(hist_data),
        .rclk(lcd_pclk), .ra(hist_ra), .rd(hist_rd));
    lcd_dash61 u_dash(.hist_next(hist_next_l), .hist_count(hist_count_l), .hist_ra(hist_ra), .hist_rd(hist_rd), .lcd_pclk(lcd_pclk), .rst_n(lcd_rst_n), .pixel_req(pixel_req), .pixel_xpos(px), .pixel_ypos(py),
        .f40(f40_l), .f22(f22_l), .task_col(task_l), .ebar(ebar_l), .pwmbar(pwm_l), .st(st_l), .md(md_l),
        .arm_ex(aex_l), .arm_ey(aey_l), .tgt_ex(tex_l), .tgt_ey(tey_l), .arm_ux(aux_l), .arm_uy(auy_l),
        .tgt_ux(tux_l), .tgt_uy(tuy_l), .arm_len(al_l), .tgt_len(tl_l), .rod_dx(rdx_l), .rod_dy(rdy_l),
        .rod_ux(rux_l), .rod_uy(ruy_l), .tgt_on(ton_l), .rod_blind(rbl_l), .rod_len(rl_l), .tr_wptr(wptr_l), .tr_ra(tr_ra), .tr_rd(tr_rd), .pixel_data(dash_pixel));

    assign pixel_data = dash_pixel;
endmodule

// 300 visible columns, 22 accepted 3 ms samples per column. Both ordinates
// use four encoder counts per pixel (4/3 degree). Keep the last run on stop.
module ui87_position_history(
    input clk, rst_n, done, active, restart,
    input signed [15:0] encoder_counts, request_q8,
    output we, output [15:0] wd,
    output reg [9:0] next_addr, output reg [8:0] count
);
    reg running;
    reg [4:0] ticks;
    wire first = !running || restart;
    assign we = rst_n && done && active && (first || ticks == 0);

    // Read the sampled encoder with the updated origin on the done strobe.
    function [7:0] ordinate;
        input signed [16:0] pixels;
        begin
            if (pixels > 44) ordinate = 1;
            else if (pixels < -44) ordinate = 89;
            else ordinate = 8'd45 - pixels[7:0];
        end
    endfunction
    wire signed [16:0] measured = ($signed({encoder_counts[15],encoder_counts}) + 17'sd2) >>> 2;
    wire signed [16:0] requested = ($signed({request_q8[15],request_q8}) + 17'sd512) >>> 10;
    assign wd = {ordinate(measured), ordinate(requested)};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin next_addr <= 0; count <= 0; ticks <= 0; running <= 0; end
        else if (done) begin
            running <= active;
            if (we) begin
                next_addr <= next_addr + 1'b1;
                if (first) count <= 1;
                else if (count < 300) count <= count + 1'b1;
                ticks <= 21;
            end else if (active) ticks <= ticks - 1'b1;
        end
    end
endmodule
