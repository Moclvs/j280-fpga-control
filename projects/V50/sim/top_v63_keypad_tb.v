`timescale 1ns/1ps
// v63 external 4x4 keypad: a resistive-free matrix model (key S(r*4+c+1) shorts row r to column c; rows and
// columns pulled up like the .cst), checks every key's function, open-drain row drive, single-key rule
// and stop priority. Keypad scan shortened to 200 clocks per row.
module top_v63_keypad_tb;
    reg clk = 0, rst_n = 0; reg [3:0] keys = 4'b1111;
    wire tx, adc_clk, adc_oe_n, AN1, AN2, PWMA, BN1, BN2, PWMB; wire [3:0] led;
    wire lcd_de,lcd_hs,lcd_vs,lcd_bl,lcd_clk,lcd_rst; wire [15:0] lcd_rgb;
    wire [3:0] kr, kc; reg [15:0] held = 0;
    pullup (kr[0]); pullup (kr[1]); pullup (kr[2]); pullup (kr[3]);
    // a pressed key pulls its column low while its row is driven low
    genvar g;
    generate for (g = 0; g < 4; g = g + 1) begin : col_model
        assign kc[g] = !((held[g] && kr[0] === 1'b0) || (held[4 + g] && kr[1] === 1'b0) ||
                         (held[8 + g] && kr[2] === 1'b0) || (held[12 + g] && kr[3] === 1'b0));
    end endgenerate
    top #(.PWM_SYNC_ENABLE(1), .KP_ROW_CLKS(200)) dut(.clk_50m(clk), .rst_n(rst_n), .key_sw(keys),
        .kp_r(kr), .kp_c(kc), .uart_tx(tx), .uart_rx(1'b1),
        .adc_clk(adc_clk), .adc_oe_n(adc_oe_n), .adc_otr_in(1'b0), .adc_data_in(10'd204),
        .enc1_a(1'b0), .enc1_b(1'b0), .enc2_a(1'b0), .enc2_b(1'b0),
        .AN1(AN1), .AN2(AN2), .PWMA(PWMA), .BN1(BN1), .BN2(BN2), .PWMB(PWMB), .lab_led_n(led),
        .lcd_de(lcd_de),.lcd_hs(lcd_hs),.lcd_vs(lcd_vs),.lcd_bl(lcd_bl),.lcd_clk(lcd_clk),
        .lcd_rst(lcd_rst),.lcd_rgb(lcd_rgb));
    always #10 clk = ~clk;

    integer ok = 1;
    // rows are never driven high (a pull-up-free copy of the row drivers reads only 0 / z) and at most one is low
    wire [3:0] rd;
    keypad4x4 #(.ROW_CLKS(200)) probe(.clk(clk), .rst_n(dut.run_n), .row(rd), .col(kc), .keys());
    always @(posedge clk) if (rst_n) begin
        if ((rd[0] !== 1'b0 && rd[0] !== 1'bz) || (rd[1] !== 1'b0 && rd[1] !== 1'bz) ||
            (rd[2] !== 1'b0 && rd[2] !== 1'bz) || (rd[3] !== 1'b0 && rd[3] !== 1'bz) ||
            {rd[3] === 1'b0, rd[2] === 1'b0, rd[1] === 1'b0, rd[0] === 1'b0} !=
            {kr[3] === 1'b0, kr[2] === 1'b0, kr[1] === 1'b0, kr[0] === 1'b0} ||
            ((kr[0] === 1'b0) + (kr[1] === 1'b0) + (kr[2] === 1'b0) + (kr[3] === 1'b0)) > 1) begin
            if (ok) $display("row drive %b / %b", rd, kr);
            ok = 0;
        end
    end
    // one scan frame = 4 x 200 clocks; debounce needs 6 frames
    task tap(input integer s);
        begin held = 16'd1 << (s - 1); repeat (8000) @(posedge clk); held = 0; repeat (8000) @(posedge clk); end
    endtask
    task expect_pos(input integer s, input integer tgt);
        begin
            tap(s);
            if (dut.ext_mode != 2'd1 || dut.pos_target != tgt) begin
                ok = 0; $display("S%0d: ext_mode %0d target %0d, want 1 %0d", s, dut.ext_mode, dut.pos_target, tgt);
            end
        end
    endtask
    task expect_traj(input integer s, input integer m, input integer ty);
        begin
            tap(s);
            if (dut.ext_mode != m || (m == 2 && dut.traj_type != ty)) begin
                ok = 0; $display("S%0d: ext_mode %0d type %0d, want %0d %0d", s, dut.ext_mode, dut.traj_type, m, ty);
            end
        end
    endtask
    reg [2:0] mode_run;
    initial begin
        repeat (10) @(posedge clk); rst_n = 1;
        repeat (8000) @(posedge clk);
        if (dut.kp_keys != 0 || dut.ext_mode != 0) begin ok = 0; $display("idle keys %h", dut.kp_keys); end
        // every key position decodes to its own bit
        begin : each_key
            integer s;
            for (s = 1; s <= 16; s = s + 1) begin
                held = 16'd1 << (s - 1); repeat (8000) @(posedge clk);
                if (dut.kp_keys != held) begin ok = 0; $display("S%0d decoded as %h", s, dut.kp_keys); end
                held = 0; repeat (8000) @(posedge clk);
            end
        end
        if (dut.mode != 0) begin ok = 0; $display("S1 then S2 left mode %0d", dut.mode); end
        tap(3);                                         // back to NORMAL after the sweep
        // POSITION row and presets
        expect_pos(5, 0); expect_pos(8, 30); expect_pos(8, 60); expect_pos(6, 30); expect_pos(7, 0);
        expect_pos(16, 120); expect_pos(8, 150); expect_pos(15, 60); expect_pos(14, -60); expect_pos(13, -120);
        expect_pos(6, -150);
        // trajectory row and S4 / S3
        expect_traj(11, 2, 2); expect_traj(4, 2, 3); expect_traj(4, 0, 0); expect_traj(10, 2, 1); expect_traj(3, 0, 0);
        // jog keys enter POSITION from NORMAL, starting from 0
        expect_pos(8, 30);
        expect_traj(9, 2, 0);
        expect_pos(14, -60);
        // two keys at once (S3 + S11): ignored
        held = (16'd1 << 2) | (16'd1 << 10); repeat (8000) @(posedge clk); held = 0; repeat (8000) @(posedge clk);
        if (dut.ext_mode != 2'd1 || dut.pos_target != -16'sd60) begin ok = 0; $display("two keys acted: %0d %0d", dut.ext_mode, dut.pos_target); end
        // S1 start (held 4 ms so the 3 ms control frame sees it)
        held = 16'd1; #4_000_000; held = 0; #1_000_000;
        mode_run = dut.mode;
        if (mode_run == 3'd0) begin ok = 0; $display("S1 start ignored"); end
        // S1 + S2 together: stop wins, motor output cut while held
        held = 16'b11; #4_000_000;
        if (dut.mode != 3'd0 || PWMB || !dut.stop_now) begin ok = 0; $display("S2 stop ignored, mode %0d", dut.mode); end
        held = 0; #1_000_000;
        if (dut.mode != 3'd0) begin ok = 0; $display("restarted after S1+S2, mode %0d", dut.mode); end
        $display("%s: keypad 16 keys, mode_after_start %0d ext_mode %0d target %0d", ok ? "PASS" : "FAIL",
                 mode_run, dut.ext_mode, dut.pos_target);
        $finish;
    end
endmodule
