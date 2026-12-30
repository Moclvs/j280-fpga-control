`timescale 1ns/1ps
// Accelerated sample-boundary test of the production waveform, encoder tap,
// history writer and RAM. No plant is attached. Export the resulting sine
// history for the independent full-screen pixel test.
module position87_tb;
    reg clk=0, reset_n=0, done=0, sv=0;
    reg [2:0] mode=0;
    reg [15:0] key=0, enc=0, origin=16'hfffa;
    top dut(.clk_50m(clk), .rst_n(reset_n), .key_sw(4'hf), .kp_c(4'hf), .uart_rx(1'b1),
        .adc_otr_in(1'b0), .adc_data_in(10'd204), .enc1_a(1'b0), .enc1_b(1'b0), .enc2_a(1'b0), .enc2_b(1'b0));
    always #10 clk=~clk;
    task tick; begin @(negedge clk); end endtask
    reg [7:0] waves [0:1023];
    reg [15:0] expected [0:1023];
    integer head=0, count=0, ticks=0, sampled=0, writes=0;
    reg running=0;
    function integer clamp; input integer v; begin clamp=v<1 ? 1 : v>89 ? 89 : v; end endfunction
    task select_wave;
        input integer kind;
        begin key=16'h0100 << kind; tick; key=0; repeat(6) tick; end
    endtask
    task sample;
        input integer displacement;
        input active, restart;
        integer index, a, b, frac, q8, y1, y2, address, was_write;
        begin
            // The counter crosses 0xffff with positive displacement.
            enc=origin+displacement;
            index=dut.phase>>8; frac=dut.phase%256;
            a=$signed(waves[dut.traj_type*256+index]);
            b=$signed(waves[dut.traj_type*256+(index+1)%256]);
            q8=((a*(256-frac)+b*frac)*90)>>>7;
            sv=1; tick; sv=0; repeat(4) tick;
            if ($signed(dut.arm_encoder_counts)!==displacement || (active && $signed(dut.plot_request_q8)!==q8))
                $fatal(1,"sample alignment / signed source at %0d",sampled);
            done=1; #1;
            was_write=active && (!running || restart || ticks==0);
            if(dut.u_ui_core.hist_we!==was_write[0]) $fatal(1,"write cadence at %0d",sampled);
            address=head;
            if(was_write) begin
                y1=clamp(45-((displacement+2)>>>2)); y2=clamp(45-((q8+512)>>>10));
                expected[address]={y1[7:0],y2[7:0]};
                if(dut.u_ui_core.hist_data!==expected[address]) $fatal(1,"wrong ordinate at %0d",sampled);
                head=(head+1)%1024; count=(!running || restart) ? 1 : count<300 ? count+1 : 300;
                writes=writes+1; ticks=21;
            end else if(active) ticks=ticks-1;
            tick; done=0; repeat(5) tick;
            if(dut.u_ui_core.hist_count!==count[8:0] || dut.u_ui_core.hist_next!==head[9:0] ||
               (was_write && dut.u_ui_core.position_ram.mem[address]!==expected[address]))
                $fatal(1,"wrong history metadata or RAM at %0d",sampled);
            sampled=sampled+1; running=active;
        end
    endtask
    integer k, kind, fd, actual;
    reg [8*512-1:0] history_path;
    initial begin
        if(!$value$plusargs("history=%s",history_path)) $fatal(1,"missing +history");
        $readmemh("../src/ui61/wave.hex",waves);
        repeat(5) tick; reset_n=1; repeat(8) tick;
        force dut.mode=mode; force dut.done=done; force dut.sv_q=sv; force dut.kp_ev=key;
        force dut.core.enc_l=enc; force dut.core.origin=origin;
        sample(0,0,0); mode=1; select_wave(0); sample(0,0,0);
        mode=3;
        for(k=0;k<23000;k=k+1) begin
            // Delayed, slightly larger artificial arm response, with a ripple.
            actual=$rtoi(103*$sin(6.28318530718*(k-200)/5461.3333333)+5*$sin(0.012*k));
            sample(actual,1,0);
        end
        if(writes<1024 || count!=300) $fatal(1,"missed pointer wrap");
        fd=$fopen(history_path,"w"); if(!fd) $fatal(1,"fixture open");
        for(k=0;k<300;k=k+1) $fdisplay(fd,"%04x",dut.u_ui_core.position_ram.mem[(head+1024-300+k)%1024]);
        $fclose(fd);
        for(kind=0;kind<4;kind=kind+1) begin
            select_wave(kind); sample(540,1,1);
            for(k=0;k<240;k=k+1) sample(k<100 ? -540 : k-160,1,0);
        end
        // Restart the same waveform, exit HOLD and recover, then leave trajectory.
        select_wave(3); sample(-540,1,1);
        mode=2; sample(0,0,0); mode=3; sample(0,1,0);
        key=16'h0004; tick; key=0; repeat(5) tick; sample(30,0,0);
        // A key very close to acceptance must suppress stale ROM data.
        key=16'h0100; tick; key=0; sample(9,0,0); sample(10,1,0);
        reset_n=0; repeat(4) tick;
        if(dut.u_ui_core.hist_count!==0 || dut.u_ui_core.hist_next!==0) $fatal(1,"reset");
        $display("PASS position history samples=%0d writes=%0d; all waves, encoder wrap, history wrap, restart, freeze and reset",sampled,writes);
        $finish;
    end
endmodule
