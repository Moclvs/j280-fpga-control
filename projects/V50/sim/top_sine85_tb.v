`timescale 1ns/1ps
// Check unit amplitude from the raw sine ROM through both filters and the real core input.
module top_sine85_tb;
    reg clk=0,reset_n=0,done=0;reg [2:0] mode=0;
    reg [15:0] key=0;
    reg signed [31:0] arm=-321*256+7;
    top dut(.clk_50m(clk),.rst_n(reset_n),.key_sw(4'hf),.kp_c(4'hf),.uart_rx(1'b1),
            .adc_otr_in(1'b0),.adc_data_in(10'd204),.enc1_a(1'b0),.enc1_b(1'b0),.enc2_a(1'b0),.enc2_b(1'b0));
    always #10 clk=~clk;
    task tick;begin @(negedge clk);end endtask
    task sample;begin done=1;tick;done=0;repeat(7)tick;end endtask
    reg [7:0] rom[0:1023];
    integer phase=0,k,cell_idx,a,b,raw,prev1,r1,r2,wraps=0,max_raw=-999999,min_raw=999999;
    initial begin
        $readmemh("../src/ui61/wave.hex",rom);
        repeat(5)tick;reset_n=1;repeat(8)tick;
        force dut.mode=mode;force dut.done=done;force dut.kp_ev=key;force dut.x_now=arm;
        sample;mode=3;key=16'h0100;tick;key=0;repeat(8)tick;sample;
        r1=arm;r2=arm;
        for(k=0;k<16384;k=k+1)begin
            cell_idx=phase/256;a=rom[cell_idx];b=rom[(cell_idx+1)%256];
            if(a>=128)a=a-256;if(b>=128)b=b-256;
            raw=((a*(256-(phase%256))+b*(phase%256))*90)>>>7;
            if ($signed(dut.raw_q8)!==raw)
                $fatal(1,"phase %0d raw=%0d expected=%0d",phase,$signed(dut.raw_q8),raw);
            if (raw > max_raw) max_raw=raw;
            if (raw < min_raw) min_raw=raw;
            prev1=r1;r1=r1+((raw-r1+8)>>>4);r2=r2+((prev1-r2+8)>>>4);
            phase=phase+12;if(phase>=65536)begin phase=phase-65536;wraps=wraps+1;end
            sample;
            if(dut.phase!==phase || $signed(dut.ref1)!==r1 || $signed(dut.ref2)!==r2 || $signed(dut.core.xt)!==(r2>>>4))
                $fatal(1,"orbit i=%0d phase=%0d ref1=%0d/%0d ref2=%0d/%0d",k,phase,$signed(dut.ref1),r1,$signed(dut.ref2),r2);
        end
        if(phase!=0 || wraps!=3 || max_raw!=22860 || min_raw!=-22860)$fatal(1,"incomplete orbit");
        key=16'h0010;tick;key=0;tick;
        if(dut.ext_mode!==1 || $signed(dut.core.xt)!==0)$fatal(1,"sine to position");
        $display("PASS unit-gain sine: 16384 natural phase steps, 3 cycles, both peaks, raw target through filters to the core input");
        $finish;
    end
endmodule
