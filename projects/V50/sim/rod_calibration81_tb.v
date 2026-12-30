`timescale 1ns/1ps
// Replay sensor codes at the sampled input and inspect the measurement consumed
// by both the estimator and the balance controller on that same transaction.
module rod_calibration81_tb;
    reg clk = 0, rst_n = 0, strobe = 0;
    reg [12:0] code = 0;
    always #10 clk = !clk;
`ifdef MAPPED
    GSR GSR(.GSRI(1'b1));
    top dut(.clk_50m(clk), .rst_n(rst_n), .key_sw(4'hf), .kp_c(4'hf),
            .uart_rx(1'b1), .adc_otr_in(1'b0), .adc_data_in(10'd628),
            .enc1_a(1'b0), .enc1_b(1'b0), .enc2_a(1'b0), .enc2_b(1'b0));
    initial begin
        force dut.sv_q = strobe;
        force dut.code_q = code;
    end
    wire done = dut.core.done_s0.Q;
    wire [2:0] mode = dut.mode_Z;
    wire signed [23:0] measured = dut.core.am;
    wire valid = dut.core.valid;
`else
    wire done;
    wire [2:0] mode;
    rip_core dut(.clk(clk), .rst_n(rst_n), .sample_valid(strobe),
                 .angle_code({3'b0, code}), .encoder(16'd10000), .sw1(1'b0),
                 .sw2(1'b0), .trk(2'd0), .xt(16'sd0), .done(done), .mode(mode));
    wire signed [23:0] measured = dut.am[23:0];
    wire valid = dut.valid;
`endif
    integer sample_code, expected_angle, expected_valid, fd, cycles, count = 0;
    reg [4095:0] vector_path;
    initial begin
        if (!$value$plusargs("vectors=%s", vector_path)) $fatal(1, "Missing vector file");
        fd = $fopen(vector_path, "r");
        if (!fd) $fatal(1, "Cannot read calibration vectors");
        repeat (10) @(negedge clk);
        rst_n = 1;
        repeat (10) @(negedge clk);
        while ($fscanf(fd, "%d %d %d\n", sample_code, expected_angle, expected_valid) == 3) begin
            code = sample_code;
            strobe = 1;
            @(negedge clk);
            strobe = 0;
            cycles = 0;
            while (done !== 1'b1 && cycles < 150) begin
                @(negedge clk);
                cycles = cycles + 1;
            end
            if (cycles == 150 || mode !== 0 || valid !== expected_valid[0] ||
                (expected_valid && measured !== expected_angle[23:0]))
                $fatal(1,"code %0d angle %0d/%0d valid %b/%0d mode %d cycles %0d",
                       code, measured, expected_angle, valid, expected_valid, mode, cycles);
            count = count + 1;
            repeat (3) @(negedge clk);
        end
        if (!count) $fatal(1, "Empty calibration vectors");
        $display("PASS %0d sensor transactions", count);
        $finish;
    end
endmodule
