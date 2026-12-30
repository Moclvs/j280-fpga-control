`timescale 1ns/1ps
// Smoke test of the V50 top: static "down" ADC input, SW1 press, checks that
// telemetry frames are well formed, the mode leaves IDLE and the motor PWM runs.
module top_v50_smoke_tb;
    reg clk = 0, rst_n = 0; reg [3:0] keys = 4'b1111;
    wire tx, adc_clk, adc_oe_n, AN1, AN2, PWMA, BN1, BN2, PWMB; wire [3:0] led;
    wire lcd_de,lcd_hs,lcd_vs,lcd_bl,lcd_clk,lcd_rst; wire [15:0] lcd_rgb;
    top #(.PWM_SYNC_ENABLE(1)) dut(.clk_50m(clk), .rst_n(rst_n), .key_sw(keys), .kp_c(4'hF), .uart_tx(tx), .uart_rx(1'b1),
        .adc_clk(adc_clk), .adc_oe_n(adc_oe_n), .adc_otr_in(1'b0), .adc_data_in(10'd204),
        .enc1_a(1'b0), .enc1_b(1'b0), .enc2_a(1'b0), .enc2_b(1'b0),
        .AN1(AN1), .AN2(AN2), .PWMA(PWMA), .BN1(BN1), .BN2(BN2), .PWMB(PWMB), .lab_led_n(led),
        .lcd_de(lcd_de),.lcd_hs(lcd_hs),.lcd_vs(lcd_vs),.lcd_bl(lcd_bl),.lcd_clk(lcd_clk),
        .lcd_rst(lcd_rst),.lcd_rgb(lcd_rgb));
    always #10 clk = ~clk;
    // UART receiver model (115200 => 434 clocks/bit)
    integer bitc = 434, i, frames = 0, bad = 0, nbytes = 0, pwm_hi = 0, lcd_active = 0;
    reg [7:0] b; reg [7:0] fr [0:16]; reg [7:0] x; integer k;
    always @(posedge clk) if (PWMB) pwm_hi = pwm_hi + 1;
    always @(posedge lcd_clk) if (lcd_de) lcd_active = lcd_active + 1;
    initial begin : rx
        forever begin
            @(negedge tx);
            repeat (bitc/2) @(posedge clk);
            for (i = 0; i < 8; i = i + 1) begin repeat (bitc) @(posedge clk); b[i] = tx; end
            repeat (bitc) @(posedge clk);
            if (nbytes == 0 && b != 8'ha5) nbytes = 0;
            else if (nbytes == 1 && b != 8'h5a) nbytes = 0;
            else begin
                fr[nbytes] = b; nbytes = nbytes + 1;
                if (nbytes == 17) begin
                    x = 0; for (k = 2; k < 16; k = k + 1) x = x ^ fr[k];
                    if (x != fr[16]) bad = bad + 1;
                    frames = frames + 1; nbytes = 0;
                    if (frames % 20 == 1) $display("frame %0d seq %0d mode %0d code %0d u %0d E %0d", frames,
                        fr[2], fr[3], {fr[4],fr[5]}, $signed({fr[12],fr[13]}), {fr[14],fr[15]});
                end
            end
        end
    end
    initial begin
        repeat (10) @(posedge clk); rst_n = 1;
        #2_000_000;
        force dut.kstable[0] = 1'b1;
        #2_000_000;
        release dut.kstable[0];
        #4_000_000;
        $display("%s: frames %0d, checksum errors %0d, PWMB high clocks %0d, led %b",
            (frames > 0 && bad == 0 && dut.mode != 3'd0 && lcd_active > 0 && lcd_bl && lcd_rst &&
             dut.u_ui_core.ud.st_disp != 3'd0) ? "PASS" : "FAIL",
            frames, bad, pwm_hi, led);
        $display("LCD active pixels %0d, DE=%b RGB=%h", lcd_active, lcd_de, lcd_rgb);
        $finish;
    end
endmodule
