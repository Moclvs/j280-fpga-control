`timescale 1ns / 1ps
// Serial framing is exercised at the real 115200 receiver pin. Exhaustive
// degree and collision cases then use the receiver's decoded-byte boundary.
module top_angle80_tb;
    reg clk=0, reset_n=0, serial_rx=1;
    reg [3:0] switches=4'hf;
    top dut(.clk_50m(clk),.rst_n(reset_n),.key_sw(switches),.kp_c(4'hf),
            .uart_rx(serial_rx),.adc_otr_in(1'b0),.adc_data_in(10'd204),
            .enc1_a(1'b0),.enc1_b(1'b0),.enc2_a(1'b0),.enc2_b(1'b0));
    always #10 clk=~clk;
    task tick; begin @(negedge clk); end endtask
    task send_wire(input [7:0] c);
        integer i;
        begin
            serial_rx=0;repeat(434) tick;
            for (i=0;i<8;i=i+1) begin serial_rx=c[i];repeat(434) tick;end
            serial_rx=1;repeat(868) tick;
        end
    endtask
    reg flag=0, sw3_edge=0, sample=0;
    reg [7:0] data=0;
    reg [15:0] matrix_event=0;
    reg signed [31:0] observed=0;
    task send_data(input [7:0] c);
        begin data=c;flag=1;tick;flag=0;tick;end
    endtask
    task degree(input integer d,input [7:0] terminator);
        begin
            send_data("@");send_data(48+d/100);send_data(48+(d/10)%10);send_data(48+d%10);
            send_data(terminator);
        end
    endtask
    task position(input integer d);
        integer cnt;
        begin
            cnt=(d<=180 ? d : d-360)*3;
            if (dut.ext_mode!==1 || $signed(dut.pos_target)!==cnt ||
                $signed(dut.core.xt)!==(cnt*16) || $signed(dut.arm_target_cnt)!==cnt)
                $fatal(1,"degree=%0d selection=%0d raw=%0d xt=%0d LCD=%0d",
                    d,dut.ext_mode,$signed(dut.pos_target),$signed(dut.core.xt),$signed(dut.arm_target_cnt));
        end
    endtask
    task select_key(input integer s);
        begin matrix_event=1<<(s-1);tick;matrix_event=0;tick;end
    endtask
    task result_digits(input integer d);
        reg [4:0] h,t,o;
        begin
            repeat(5) tick;
            force dut.u_ui_core.ud.num_tick=1;tick;release dut.u_ui_core.ud.num_tick;
            repeat(180) tick;
            h=d/100;t=(d/10)%10;o=d%10;
            if(dut.u_ui_core.f22[249 -:15]!=={h,t,o})
                $fatal(1,"LCD degree=%0d field=%b",d,dut.u_ui_core.f22[249 -:15]);
            if(dut.u_ui_core.f22[149 -:15]!=={h,t,o})
                $fatal(1,"LCD position task degree field=%b expected %0d",dut.u_ui_core.f22[149 -:15],d);
        end
    endtask
    integer d,i;
    initial begin
        repeat(8) tick;reset_n=1;repeat(8) tick;
        send_wire("@");send_wire("3");send_wire("5");send_wire("9");send_wire(13);
        position(359);
        if(dut.mode!==0 || dut.PWMB || dut.pc_start) $fatal(1,"selection started motor");
        force dut.rx_flag=flag; force dut.rx_byte=data;
        force dut.sw3_press=sw3_edge;force dut.kp_ev=matrix_event;
        for(d=0;d<=360;d=d+1) begin
            degree(d,(d%2) ? 13 : 10);
            position(d%360);result_digits(d%360);
        end
        degree(270,13);send_data(10);position(270);
        degree(361,13);position(270);
        degree(999,10);position(270);
        send_data("@");send_data("3");send_data("6");send_data(13);position(270);
        send_data("@");send_data("0");send_data("0");send_data("1");send_data("2");send_data(10);position(270);
        send_data("@");send_data("s");send_data("t");send_data("a");send_data(13);position(270);
        if(dut.pc_start!==0 || dut.mode!==0 || dut.pc_stop!==0) $fatal(1,"legacy key leaked in bad line");
        send_data("@");send_data(8'h00);send_data("0");send_data("9");send_data(10);position(270);
        send_data("@");send_data("1");degree(359,10);position(359); // restart truncated line
        for(i=0;i<360;i=i+1)begin
            sw3_edge=1;tick;sw3_edge=0;tick;position(i);end
        select_key(8);position(9);select_key(6);position(359);select_key(7);position(0);
        select_key(13);position(320);select_key(14);position(340);
        select_key(15);position(20);select_key(16);position(40);
        send_data("a");position(30);send_data("d");position(40);send_data("c");position(0);
        degree(180,13);
        force dut.x_q8=observed;
        observed=-539*256;repeat(12) tick;
        if(dut.u_ui_core.ud.tgt_close!==1) $fatal(1,"-539 and +540 must be neighbours");
        observed=-525*256;repeat(12) tick;
        if(dut.u_ui_core.ud.tgt_close!==0) $fatal(1,"beyond rear reach window");
        force dut.mode=3;force dut.done=sample;
        for(i=0;i<4;i=i+1)begin
            degree(315,10);observed=(i-2)*57123;
            sample=1;tick;sample=0;tick;position(315);
            if(dut.ref1!==observed || dut.ref2!==observed || dut.plan_x!==(observed<<<4) ||
               dut.plan_v!==0 || dut.plan_kind!==0) $fatal(1,"stale wave planner");
            select_key(9+i); if($signed(dut.core.xt)!==(observed>>>4)) $fatal(1,"transfer origin wave %0d",i);
            sample=1;tick;sample=0;tick;
            if(dut.phase!==0 || dut.ref2!==observed) $fatal(1,"wave first sample %0d",i);
        end
        release dut.mode;release dut.done;
        send_data("s");if(!dut.pc_start) $fatal(1,"legacy s");
        send_data("@");send_data("x");send_data("s");send_data(10);
        if(!dut.pc_stop || dut.pc_start || !dut.stop_now || dut.PWMB) $fatal(1,"out-of-band stop");
        send_data("s");if(dut.pc_start) $fatal(1,"start queued during stop");
        degree(153,10);position(153);
        if(!dut.pc_stop || dut.pc_start || dut.PWMB) $fatal(1,"stop failed during selection");
        $display("PASS v80 top real UART, 361 absolute commands/LCD fields, malformed lines, 360 SW3 jogs, keypad/stop and four waveform transfers");
        $finish;
    end
endmodule
