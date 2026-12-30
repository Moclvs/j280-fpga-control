`timescale 1ns/1ps
// Real 50 MHz UART waveform capture, including sequence wrap and busy events.
module telemetry71_tb;
    reg clk=0; always #10 clk=~clk;
    reg rst_n=0, strobe=0;
    reg [2:0] mode=0;
    reg [15:0] code=0, enc=0;
    reg signed [15:0] psi=0;
    reg signed [31:0] w=0, energy=0;
    reg signed [8:0] u=0;
    reg [31:0] keys=0;
    reg [1:0] ext=0, traj=0;
    reg signed [15:0] pos=0, target=0;
    reg [15:0] phase=0;
    wire tx;
    integer output_file, timing_file, i, j, bytes=0, packets=0, bit_no;
    reg [7:0] byte_value;
    time first_bit, last_bit;
    v50_telemetry #(.EXT_ENABLE(1)) dut(.clk(clk),.rst_n(rst_n),.frame_strobe(strobe),
        .mode(mode),.code(code),.enc(enc),.psi(psi),.w_q8(w),.u(u),.energy(energy),
        .key_events(keys),.ext_mode(ext),.traj_type(traj),.pos_target(pos),.arm_target(target),.phase(phase),.tx(tx));
    // Independently recover each UART bit from the TX wire, no access to buf_mem.
    initial begin
        output_file=$fopen("telemetry71_uart.bin","wb");
        timing_file=$fopen("telemetry71_timing.txt","w");
        forever begin
            @(negedge tx);
            first_bit=$time;
            #(434*20/2);
            if(tx!==0) $fatal(1,"bad start bit");
            for(bit_no=0;bit_no<8;bit_no=bit_no+1) begin
                #(434*20); byte_value[bit_no]=tx;
            end
            #(434*20);
            if(tx!==1) $fatal(1,"bad stop bit");
            $fwrite(output_file,"%c",byte_value);
            if(bytes%32==0) $fwrite(timing_file,"%0t ",first_bit);
            if(bytes%32==31) begin
                $fwrite(timing_file,"%0t\n",$time+434*20/2);
                packets=packets+1;
            end
            bytes=bytes+1;
        end
    end
    initial begin
        repeat(5) @(negedge clk); rst_n=1;
        for(i=0;i<260;i=i+1) begin
            // Pulse accepted once every exact 150000 clocks (3 ms).
            mode=i%5; code=1000+i; enc=10000+3*i; psi=-12000+31*i;
            w=(i%2) ? 600000 : -600000; u=(i%2) ? 240 : -240; energy=7000+i;
            ext=i%3; traj=i%4; pos=(i%2) ? -116 : 116;
            target=-32768+i*251; phase=65530+i*25;
            keys=32'd1 << (i%28); strobe=1;
            @(negedge clk); keys=0; strobe=0;
            repeat(9) @(negedge clk);
            // A second event while transmitting must survive until next frame.
            if(i<259) keys=32'd1 << ((i+7)%28);
            @(negedge clk); keys=0;
            repeat(989) @(negedge clk);
            // A busy strobe must not emit an extra frame or discard this edge.
            if(i==42) begin strobe=1; keys=32'h08000000; end
            @(negedge clk); strobe=0; keys=0;
            repeat(148999) @(negedge clk);
            if(dut.busy!==0) $fatal(1,"UART exceeded 3ms budget at frame %0d",i);
            if(packets!=i+1) $fatal(1,"Frame lost/repeated at %0d packets=%0d",i,packets);
        end
        // Pending events are cleared by reset; sequence and phase restart.
        keys=32'h00080000; @(negedge clk); keys=0;
        repeat(3) @(negedge clk); rst_n=0;
        repeat(5) @(negedge clk); rst_n=1;
        mode=0;code=952;enc=1234;psi=-32768;w=0;u=0;energy=0;
        ext=0;traj=0;pos=0;target=0;phase=0;strobe=1;
        @(negedge clk);strobe=0;
        repeat(150000) @(negedge clk);
        if(packets!=261 || bytes!=8352) $fatal(1,"wrong final count %0d %0d",packets,bytes);
        $fclose(output_file);$fclose(timing_file);
        $display("PASS telemetry71 real UART: 261 paired frames, 8352 bytes, sequence wrap, reset, busy and same-clock events");
        $finish;
    end
    initial begin #800000000; $fatal(1,"timeout"); end
endmodule
