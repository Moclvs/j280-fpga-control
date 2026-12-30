`timescale 1ns/1ps
// Test the production RTL function for every encoder count and user degree.
module circle80_geometry_tb;
    rip_core dut();
    integer start_count, target_deg, target_count, delta, expected, checked;
    reg signed [31:0] actual;
    initial begin
        checked = 0;
        for (start_count=-539; start_count<=540; start_count=start_count+1) begin
            for (target_deg=0; target_deg<360; target_deg=target_deg+1) begin
                target_count = target_deg > 180 ? 3*target_deg-1080 : 3*target_deg;
                delta = target_count-start_count;
                expected = ((delta+1619)%1080)-539;
                actual = dut.arc80(delta*256);
                if (actual !== expected*256)
                    $fatal(1, "wrong shortest displacement start=%0d deg=%0d got=%0d expected=%0d",
                              start_count,target_deg,actual,expected*256);
                checked = checked+1;
            end
        end
        $display("PASS circle80 geometry: %0d start-count and target-degree pairs",checked);
        $finish;
    end
endmodule
