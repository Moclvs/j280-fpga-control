`timescale 1ns/1ps
module balance79_tb;
 parameter COMPENSATE=1;
 reg clk=0,rst_n=0,enable=0,start=0,commit=0;
 always #10 clk=~clk;
 reg signed [8:0] applied=0;
 reg signed [31:0] origin_shift=0,w=0,x=0,v=0,angle=0,raw=0,xh=0,vr=0;
 reg signed [15:0] psi=0;
 reg ordinary=0;reg valid=0;reg [4:0] track=0;reg signed [31:0] integral=0;
 wire signed [8:0] command;
 wire signed [31:0] request;
 wire done;
 integer fd,rc,n=0,errors=0,cycles,maxcycles=0;
 balance69 #(.COMPENSATE(COMPENSATE)) dut(.clk(clk),.rst_n(rst_n),.enable(enable),.start(start),.commit(commit),
  .applied_u(applied),.origin_shift_q16(origin_shift),.psi(psi),.w_q8(w),.x_q8(x),.v_q8(v),.angle_q8(angle),
  .raw_arm_q16(raw),.ordinary_hold(ordinary),.trajectory_task(n[0]),.tracking_weight(track),.tracking_integral_q8(integral),.reference_q8(xh),.reference_velocity_q8(vr),.measurement_valid(valid),.command(command),.done(done),.request_q8(request));
 integer ir,ie,iv,ipsi,iw,ix,ivel,ia,iraw,ixh,ivr,iapplied,iorigin,itrack,iintegral,iordinary;
 reg signed [63:0] eu,erequest,ez0,ez1,ez2,ez3,ez4,ez5,eh0,eh1,eh2,einit,eload,evirtual,eer0,eer1,esh0,esh1,esh2,egain,eweak,etrack,eintegral,eordinary;
 reg [2047:0] vector_file;
 initial begin
  if(!$value$plusargs("vectors=%s",vector_file))$fatal(1,"FAIL missing vectors argument");
  fd=$fopen(vector_file,"r");if(fd==0)$fatal(1,"FAIL cannot open vectors");
  repeat(4)@(negedge clk);rst_n=1;
  while(!$feof(fd))begin
   rc=$fscanf(fd,"%d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",
       ir,ie,iv,ipsi,iw,ix,ivel,ia,iraw,ixh,ivr,iapplied,iorigin,itrack,iintegral,iordinary,
       eu,erequest,ez0,ez1,ez2,ez3,ez4,ez5,eh0,eh1,eh2,einit,eload,evirtual,eer0,eer1,esh0,esh1,esh2,egain,eweak,etrack,eintegral,eordinary);
   if(rc==40)begin
    @(negedge clk);start=0;commit=0;enable=0;
    if(ir)begin rst_n=0;repeat(3)@(negedge clk);rst_n=1;end
    enable=ie;psi=ipsi;w=iw;x=ix;v=ivel;angle=ia;raw=iraw;xh=ixh;vr=ivr;valid=iv;track=itrack;integral=iintegral;ordinary=iordinary;
    cycles=0;
    if(ie)begin
     start=1;@(negedge clk);start=0;
     while(done!==1'b1 && cycles<1000)begin @(negedge clk);cycles=cycles+1;end
     if(cycles==1000)$fatal(1,"FAIL balance timeout sample=%0d state=%0d",n,dut.state);
     if(cycles>maxcycles)maxcycles=cycles;
    end else repeat(2)@(negedge clk);
    // Commit the actual parent command, which can differ from this unit's request.
    @(negedge clk);applied=iapplied;origin_shift=iorigin*65536;commit=1;
    @(negedge clk);commit=0;origin_shift=0;
    if($signed(command)!==eu || $signed(request)!==erequest ||
       $signed(dut.z0)!==ez0 || $signed(dut.z1)!==ez1 || $signed(dut.z2)!==ez2 ||
       $signed(dut.z3)!==ez3 || $signed(dut.z4)!==ez4 || $signed(dut.z5)!==ez5 ||
       $signed(dut.h0)!==eh0 || $signed(dut.h1)!==eh1 || $signed(dut.h2)!==eh2 || dut.initialized!==einit || dut.ordinary_hold_l!==eordinary ||
       $signed(dut.load_q8)!==eload || $signed(dut.virtual_q8)!==evirtual ||
       $signed(dut.er0)!==eer0 || $signed(dut.er1)!==eer1 ||
       $signed(dut.sh0)!==esh0 || $signed(dut.sh1)!==esh1 || $signed(dut.sh2)!==esh2 || dut.schedule_weight!==egain || dut.schedule_weak!==eweak || dut.tracking_weight_l!==etrack || $signed(dut.tracking_integral_l)!==eintegral)begin
     errors=errors+1;
     if(errors<=8)$display("MISMATCH balance sample=%0d u=%0d/%0d request=%0d/%0d z0=%0d/%0d z1=%0d/%0d z2=%0d/%0d z3=%0d/%0d z4=%0d/%0d z5=%0d/%0d h=%0d,%0d,%0d expected=%0d,%0d,%0d init=%0d/%0d load=%0d/%0d virtual=%0d/%0d er=%0d,%0d expected=%0d,%0d snap=%0d,%0d,%0d expected=%0d,%0d,%0d",
       n,command,eu,request,erequest,$signed(dut.z0),ez0,$signed(dut.z1),ez1,$signed(dut.z2),ez2,$signed(dut.z3),ez3,$signed(dut.z4),ez4,$signed(dut.z5),ez5,
       $signed(dut.h0),$signed(dut.h1),$signed(dut.h2),eh0,eh1,eh2,dut.initialized,einit,$signed(dut.load_q8),eload,$signed(dut.virtual_q8),evirtual,
       $signed(dut.er0),$signed(dut.er1),eer0,eer1,$signed(dut.sh0),$signed(dut.sh1),$signed(dut.sh2),esh0,esh1,esh2);
     if(errors==8)$fatal(1,"FAIL balance early mismatch limit");
    end
    n=n+1;
   end else if(rc!=-1)$fatal(1,"FAIL malformed balance vector rc=%0d",rc);
  end
  if(errors)$fatal(1,"FAIL balance %0d mismatches",errors);
  $display("PASS balance69 compensate=%0d samples=%0d mismatches=0 maxcycles=%0d",COMPENSATE,n,maxcycles);
  $finish;
 end
endmodule
