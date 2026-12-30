`timescale 1ns/1ps
// Replays vectors.txt (code enc sw1 sw2 trk xt expected_u expected_mode reset) produced by
// the bit-exact golden model tools/v50/rip_model.py and checks every sample.
module rip_core_tb;
    reg clk = 0, rst_n = 0, sample_valid = 0, sw1 = 0, sw2 = 0;
    reg [1:0] trk = 0;
    reg signed [15:0] xt = 0;
    reg [15:0] code = 952, enc = 10000;
    wire signed [8:0] u; wire [2:0] mode; wire done;
    wire signed [15:0] psi_bam; wire signed [31:0] w_q8, x_q8, energy; wire [7:0] blind;
    rip_core dut(.clk(clk), .rst_n(rst_n), .sample_valid(sample_valid), .angle_code(code),
        .encoder(enc), .sw1(sw1), .sw2(sw2), .trk(trk), .xt(xt), .u(u), .mode(mode), .done(done),
        .psi_bam(psi_bam), .w_q8(w_q8), .x_q8(x_q8), .energy(energy), .blind(blind));
    always #10 clk = ~clk;
    integer fd, rc, n, errors, ecode, eenc, esw1, esw2, etrk, ext, eu, emode, ereset, maxclk, c;
    reg [8191:0] vector_path;
    initial begin
        if (!$value$plusargs("vectors=%s",vector_path)) vector_path = "vectors.txt";
        fd = $fopen(vector_path, "r");
        if (fd == 0) $fatal(1,"missing controller vectors");
        errors = 0; n = 0; maxclk = 0;
        repeat (5) @(posedge clk); rst_n = 1; repeat (5) @(posedge clk);
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%d %d %d %d %d %d %d %d %d\n", ecode, eenc, esw1, esw2, etrk, ext, eu, emode, ereset);
            if (rc == 9) begin
                if (ereset != 0) begin
                    @(negedge clk); rst_n = 0; sample_valid = 0;
                    repeat (5) @(posedge clk);
                    @(negedge clk); rst_n = 1;
                    repeat (5) @(posedge clk);
                end
                @(negedge clk);
                code = ecode; enc = eenc; sw1 = esw1; sw2 = esw2; trk = etrk; xt = ext;
                sample_valid = 1; @(negedge clk); sample_valid = 0;
                c = 0;
                while (done !== 1'b1 && c < 150000) begin @(negedge clk); c = c + 1; end
                if (c == 150000) $fatal(1,"missed sample deadline at %0d",n);
                if (c > maxclk) maxclk = c;
                if (u !== eu || mode !== emode) begin
                    errors = errors + 1;
                    if (errors < 10) $display("MISMATCH sample %0d: rtl u=%0d mode=%0d  model u=%0d mode=%0d (code %0d psi %0d E %0d)",
                        n, u, mode, eu, emode, code, psi_bam, energy);
                end
                n = n + 1;
                repeat (3) @(posedge clk);
            end else if (rc != -1) $fatal(1,"malformed vector at %0d",n);
        end
        $display("%s: %0d samples, %0d mismatches, worst-case %0d clocks per sample (budget 150000)",
            errors == 0 ? "PASS" : "FAIL", n, errors, maxclk);
        if (errors != 0 || n == 0) $fatal(1,"empty or failed replay");
        $finish;
    end
endmodule
