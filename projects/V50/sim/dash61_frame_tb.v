`timescale 1ns/1ps
// One frame of lcd_driver (LEAD 4) + lcd_dash61 with fixed sample values; dumps every DE pixel as "y x rgb565"
// (sampled on the rising edge of the forwarded clock, as the panel does). Checked by tools/ui61/frame_tb_gen.py.
module dash61_frame_tb;
`include "dash61_vals.vh"
    reg clk = 0, rst_n = 0;
    always #20 clk = ~clk;                     // 25 MHz pixel clock
    wire req; wire [10:0] px, py; wire [15:0] pix;
    wire [10:0] hd, vd; wire de, hs, vs, bl, lclk, lrst; wire [15:0] rgb;
    wire [9:0] tr_ra; wire [15:0] tr_rd;
    lcd_driver #(.LEAD(5)) drv(.lcd_pclk(clk), .rst_n(rst_n), .pixel_req(req), .pixel_data(pix), .pixel_xpos(px), .pixel_ypos(py),
        .h_disp(hd), .v_disp(vd), .lcd_de(de), .lcd_hs(hs), .lcd_vs(vs), .lcd_bl(bl), .lcd_clk(lclk), .lcd_rst(lrst), .lcd_rgb(rgb));
    // Preload the chronological result of the real history writer. Put the
    // newest entry across the address seam to test the renderer independently.
    reg [15:0] history[0:299]; integer i;
    reg [8*512-1:0] history_path;
    reg [8:0] visible_count;
    wire [9:0] hist_ra; wire [15:0] hist_rd;
    ui61_trace_ram pos_ram(.wclk(clk), .we(1'b0), .wa(10'd0), .wd(16'd0), .rclk(clk), .ra(hist_ra), .rd(hist_rd));
    initial begin
        #1;
        if (!$value$plusargs("history=%s",history_path)) $fatal(1,"missing history fixture");
        if (!$value$plusargs("count=%d",visible_count)) visible_count=300;
        $readmemh(history_path,history);
        for(i=0;i<300;i=i+1) pos_ram.mem[(100+1024-300+i)%1024]=history[i];
    end
    lcd_dash61 dut(.hist_next(10'd100), .hist_count(visible_count), .hist_ra(hist_ra), .hist_rd(hist_rd), .lcd_pclk(clk), .rst_n(rst_n), .pixel_req(req), .pixel_xpos(px), .pixel_ypos(py),
        .f40(V_F40), .f22(V_F22), .task_col(V_TASK), .ebar(V_EBAR), .pwmbar(V_PWM), .st(V_ST), .md(V_MD),
        .arm_ex(V_AEX), .arm_ey(V_AEY), .tgt_ex(V_TEX), .tgt_ey(V_TEY), .arm_ux(V_AUX), .arm_uy(V_AUY),
        .tgt_ux(V_TUX), .tgt_uy(V_TUY), .arm_len(V_AL), .tgt_len(V_TL), .rod_dx(V_RDX), .rod_dy(V_RDY),
        .rod_ux(V_RUX), .rod_uy(V_RUY), .tgt_on(1'b1), .rod_blind(1'b0), .rod_len(8'd118), .tr_wptr(10'd0), .tr_ra(tr_ra), .tr_rd(tr_rd), .pixel_data(pix));
    ui61_trace_ram tr(.wclk(clk), .we(1'b0), .wa(10'd0), .wd(16'd0), .rclk(clk), .ra(tr_ra), .rd(tr_rd));
    reg [8*512-1:0] dump_path;
    integer fd, frame = 0, n = 0, xx = 0, yy = 0; reg de_q = 0;
    initial begin
        if ($value$plusargs("dump=%s",dump_path)) fd = $fopen(dump_path, "w");
        else fd = $fopen("dash61_frame.txt", "w");
        repeat (4) @(posedge clk); rst_n = 1;
    end
    // count DE pixels; dump the second frame (the first frame's line 0 has no initialised geometry)
    always @(posedge lclk) begin
        if (de) begin
            if (frame == 1) begin $fdisplay(fd, "%0d %0d %h", yy, xx, rgb); n = n + 1; end
            xx = xx + 1;
        end else if (de_q) begin xx = 0; yy = yy + 1; if (yy == 480) begin yy = 0; frame = frame + 1; end end
        de_q = de;
        if (frame == 2) begin $fclose(fd); $display("dumped %0d pixels", n); $finish; end
    end
endmodule
