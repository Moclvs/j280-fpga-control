`timescale 1ns/1ps
// V61 extension keys: PC bytes on uart_rx ('p' mode, 'd' target +30, 's' start, 'x' stop) and SW4 mode cycling.
module top_v61_keys_tb;
    reg clk = 0, rst_n = 0; reg [3:0] keys = 4'b1111; reg rx = 1'b1;
    wire tx, adc_clk, adc_oe_n, AN1, AN2, PWMA, BN1, BN2, PWMB; wire [3:0] led;
    wire lcd_de,lcd_hs,lcd_vs,lcd_bl,lcd_clk,lcd_rst; wire [15:0] lcd_rgb;
    top #(.PWM_SYNC_ENABLE(1)) dut(.clk_50m(clk), .rst_n(rst_n), .key_sw(keys), .kp_c(4'hF), .uart_tx(tx), .uart_rx(rx),
        .adc_clk(adc_clk), .adc_oe_n(adc_oe_n), .adc_otr_in(1'b0), .adc_data_in(10'd204),
        .enc1_a(1'b0), .enc1_b(1'b0), .enc2_a(1'b0), .enc2_b(1'b0),
        .AN1(AN1), .AN2(AN2), .PWMA(PWMA), .BN1(BN1), .BN2(BN2), .PWMB(PWMB), .lab_led_n(led),
        .lcd_de(lcd_de),.lcd_hs(lcd_hs),.lcd_vs(lcd_vs),.lcd_bl(lcd_bl),.lcd_clk(lcd_clk),
        .lcd_rst(lcd_rst),.lcd_rgb(lcd_rgb));
    always #10 clk = ~clk;
    task send(input [7:0] c);
        integer i;
        begin
            rx = 0; repeat (434) @(posedge clk);
            for (i = 0; i < 8; i = i + 1) begin rx = c[i]; repeat (434) @(posedge clk); end
            rx = 1; repeat (868) @(posedge clk);
        end
    endtask
    integer ok = 1; reg [2:0] mode_run;
    initial begin
        repeat (10) @(posedge clk); rst_n = 1;
        #1_000_000;
        send("p"); send("d"); send("d");
        if (dut.ext_mode != 2'd1 || dut.pos_target != 16'sd60 || !dut.trk) begin ok = 0; $display("mode/target %0d %0d", dut.ext_mode, dut.pos_target); end
        send("s");
        #4_000_000;
        mode_run = dut.mode;
        if (mode_run == 3'd0) begin ok = 0; $display("PC start ignored"); end
        send("x");
        #4_000_000;
        if (dut.mode != 3'd0 || PWMB) begin ok = 0; $display("PC stop ignored, mode %0d", dut.mode); end
        force dut.sw4 = 1'b1; #100; @(posedge clk); @(posedge clk); release dut.sw4;
        force dut.sw4 = 1'b0; @(posedge clk); release dut.sw4;
        if (dut.ext_mode != 2'd2 || dut.traj_type != 2'd0) begin ok = 0; $display("SW4 cycle %0d type %0d", dut.ext_mode, dut.traj_type); end
        #100 force dut.sw3 = 1'b1; @(posedge clk); @(posedge clk); #100 release dut.sw3; force dut.sw3 = 1'b0; @(posedge clk); #100 release dut.sw3;
        if (dut.ext_mode != 2'd1 || dut.pos_target != 16'sd0) begin ok = 0; $display("SW3 enter %0d %0d", dut.ext_mode, dut.pos_target); end
        #100 force dut.sw3 = 1'b1; @(posedge clk); @(posedge clk); #100 release dut.sw3; force dut.sw3 = 1'b0; @(posedge clk); #100 release dut.sw3;
        if (dut.pos_target != 16'sd3) begin ok = 0; $display("SW3 jog %0d", dut.pos_target); end
        $display("%s: keys mode_after_start %0d ext_mode %0d jog %0d", ok ? "PASS" : "FAIL", mode_run, dut.ext_mode, dut.pos_target);
        $finish;
    end
endmodule
