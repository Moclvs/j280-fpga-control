`timescale 1ns/1ps
module core86_tb;
 parameter integer ENABLE=1;
 parameter integer TRACKING_ENABLE=1;
 reg clk=0,rst_n=0,sv=0;always #10 clk=~clk;
 reg [15:0] code=952,enc=10000;reg sw1=0,sw2=0;reg [1:0] trk=0;reg signed [15:0] xt=0;
 wire done;wire signed [8:0] u;wire [2:0] mode;
 rip_core #(.BALANCE69_ENABLE(ENABLE),.TRACKING74_ENABLE(TRACKING_ENABLE)) dut(.clk(clk),.rst_n(rst_n),.sample_valid(sv),.angle_code(code),.encoder(enc),.sw1(sw1),.sw2(sw2),.trk(trk),.xt(xt),.done(done),.u(u),.mode(mode));
 reg signed [63:0] ec;
reg signed [63:0] ee;
reg signed [63:0] es1;
reg signed [63:0] es2;
reg signed [63:0] etr;
reg signed [63:0] ext;
reg signed [63:0] ereset;
reg signed [63:0] expected_u;
reg signed [63:0] expected_mode;
reg signed [63:0] expected_psi;
reg signed [63:0] expected_w;
reg signed [63:0] expected_x;
reg signed [63:0] expected_v;
reg signed [63:0] expected_E;
reg signed [63:0] expected_origin;
reg signed [63:0] expected_n;
reg signed [63:0] expected_sq;
reg signed [63:0] expected_ei;
reg signed [63:0] expected_ufq;
reg signed [63:0] expected_hr;
reg signed [63:0] expected_q_level;
reg signed [63:0] expected_q_count;
reg signed [63:0] expected_q_anchor;
reg signed [63:0] expected_q_wavg;
reg signed [63:0] expected_vf;
reg signed [63:0] expected_capture_brake;
reg signed [63:0] expected_capture_brake_n;
reg signed [63:0] expected_energy_brake;
reg signed [63:0] expected_xh;
reg signed [63:0] expected_tb;
reg signed [63:0] expected_tbi;
reg signed [63:0] expected_precision_state;
reg signed [63:0] expected_precision_weight;
reg signed [63:0] expected_precision_dwell;
reg signed [63:0] expected_precision_rate_q8;
reg signed [63:0] expected_vr;
reg signed [63:0] expected_z0;
reg signed [63:0] expected_z1;
reg signed [63:0] expected_z2;
reg signed [63:0] expected_z3;
reg signed [63:0] expected_z4;
reg signed [63:0] expected_z5;
reg signed [63:0] expected_h0;
reg signed [63:0] expected_h1;
reg signed [63:0] expected_h2;
reg signed [63:0] expected_binit;
reg signed [63:0] expected_brequest;
reg signed [63:0] expected_bload;
reg signed [63:0] expected_bvirtual;
reg signed [63:0] expected_bgain, expected_bweak,expected_btrack,expected_bintegral;
 reg signed [63:0] expected_startup76_active,expected_startup76_age,expected_energy_pending77,expected_energy_rearm77,expected_ordinary_hold79,expected_turn_gap79;
 reg signed [63:0] expected_guard80,expected_goal80,expected_goal_valid80,expected_xcen,expected_fcnt,expected_goal_code80,expected_missed_apex86;
 reg [4095:0] vector_file;
 integer fd,rc,n=0,errors=0,cycles,maxcycles=0;
 initial begin
 if(!$value$plusargs("vectors=%s",vector_file)) vector_file="core69_vectors_1.txt";
 fd=$fopen(vector_file,"r");if(fd==0)$fatal(1,"FAIL missing vector file");repeat(4)@(negedge clk);rst_n=1;
 while(!$feof(fd))begin
  rc=$fscanf(fd,"%d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n",ec,ee,es1,es2,etr,ext,ereset,expected_u,expected_mode,expected_psi,expected_w,expected_x,expected_v,expected_E,expected_origin,expected_n,expected_sq,expected_ei,expected_ufq,expected_hr,expected_q_level,expected_q_count,expected_q_anchor,expected_q_wavg,expected_vf,expected_capture_brake,expected_capture_brake_n,expected_energy_brake,expected_xh,expected_tb,expected_tbi,expected_precision_state,expected_precision_weight,expected_precision_dwell,expected_precision_rate_q8,expected_vr,expected_z0,expected_z1,expected_z2,expected_z3,expected_z4,expected_z5,expected_h0,expected_h1,expected_h2,expected_binit,expected_brequest,expected_bload,expected_bvirtual,expected_bgain,expected_bweak,expected_btrack,expected_bintegral,expected_startup76_active,expected_startup76_age,expected_energy_pending77,expected_energy_rearm77,expected_ordinary_hold79,expected_turn_gap79,expected_guard80,expected_goal80,expected_goal_valid80,expected_xcen,expected_fcnt,expected_goal_code80,expected_missed_apex86);
  if(rc==66)begin
   if(ereset)begin
    @(negedge clk);rst_n=0;sv=0;sw1=0;sw2=0;trk=0;xt=0;
    repeat(4)@(negedge clk);rst_n=1;
   end
   @(negedge clk);code=ec;enc=ee;sw1=es1;sw2=es2;trk=etr;xt=ext;sv=1;
   @(negedge clk);sv=0;cycles=0;
   while(!done && cycles<1000)begin @(negedge clk);cycles=cycles+1;end
   if(cycles==1000)$fatal(1,"FAIL timeout");
   if(cycles>maxcycles)maxcycles=cycles;
   if(dut.missed_apex86!==expected_missed_apex86) $fatal(1,"missed apex mismatch n=%0d",n);
   if($signed(dut.xcen)!==expected_xcen || dut.fcnt!==expected_fcnt || $signed(dut.goal_code80)!==expected_goal_code80) $fatal(1,"xcen/fcnt/goal_code mismatch n=%0d",n);
   if($signed(dut.guard80)!==expected_guard80) $fatal(1,"guard80 mismatch n=%0d got=%0d want=%0d",n,$signed(dut.guard80),expected_guard80);
   if($signed(dut.goal80)!==expected_goal80) $fatal(1,"goal80 mismatch n=%0d got=%0d want=%0d",n,$signed(dut.goal80),expected_goal80);
   if(dut.goal_valid80!==expected_goal_valid80) $fatal(1,"goal_valid80 mismatch n=%0d got=%0d want=%0d",n,dut.goal_valid80,expected_goal_valid80);
   if(dut.turn_gap79 !== expected_turn_gap79) $fatal(1,"turn_gap79 mismatch sample=%0d",n);
   if(dut.b69.ordinary_hold_l !== expected_ordinary_hold79) $fatal(1,"ordinary HOLD selector mismatch sample=%0d",n);
   if(dut.startup76_active !== expected_startup76_active || dut.startup76_age !== expected_startup76_age) $fatal(1,"startup76 mismatch sample=%0d active=%0d/%0d age=%0d/%0d",n,dut.startup76_active,expected_startup76_active,dut.startup76_age,expected_startup76_age);
   if(dut.energy_pending77 !== expected_energy_pending77 || dut.energy_rearm77 !== expected_energy_rearm77) $fatal(1,"energy77 mismatch sample=%0d pending=%0d/%0d rearm=%0d/%0d",n,dut.energy_pending77,expected_energy_pending77,dut.energy_rearm77,expected_energy_rearm77);
   if($signed(dut.u)!==expected_u) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d u got=%0d want=%0d",n,$signed(dut.u),expected_u);end
if($signed({1'b0,dut.mode})!==expected_mode) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d mode got=%0d want=%0d",n,$signed({1'b0,dut.mode}),expected_mode);end
if($signed(dut.psi)!==expected_psi) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d psi got=%0d want=%0d",n,$signed(dut.psi),expected_psi);end
if($signed(dut.w)!==expected_w) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d w got=%0d want=%0d",n,$signed(dut.w),expected_w);end
if($signed(dut.x)!==expected_x) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d x got=%0d want=%0d",n,$signed(dut.x),expected_x);end
if($signed(dut.v)!==expected_v) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d v got=%0d want=%0d",n,$signed(dut.v),expected_v);end
if($signed(dut.E)!==expected_E) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d E got=%0d want=%0d",n,$signed(dut.E),expected_E);end
if($signed({1'b0,dut.origin})!==expected_origin) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d origin got=%0d want=%0d",n,$signed({1'b0,dut.origin}),expected_origin);end
if($signed({1'b0,dut.n})!==expected_n) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d n got=%0d want=%0d",n,$signed({1'b0,dut.n}),expected_n);end
if($signed(dut.sq)!==expected_sq) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d sq got=%0d want=%0d",n,$signed(dut.sq),expected_sq);end
if($signed(dut.ei)!==expected_ei) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d ei got=%0d want=%0d",n,$signed(dut.ei),expected_ei);end
if($signed(dut.ufq)!==expected_ufq) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d ufq got=%0d want=%0d",n,$signed(dut.ufq),expected_ufq);end
if($signed(dut.hr)!==expected_hr) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d hr got=%0d want=%0d",n,$signed(dut.hr),expected_hr);end
if($signed({1'b0,dut.q_level})!==expected_q_level) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d q_level got=%0d want=%0d",n,$signed({1'b0,dut.q_level}),expected_q_level);end
if($signed({1'b0,dut.q_count})!==expected_q_count) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d q_count got=%0d want=%0d",n,$signed({1'b0,dut.q_count}),expected_q_count);end
if($signed({1'b0,dut.q_anchor})!==expected_q_anchor) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d q_anchor got=%0d want=%0d",n,$signed({1'b0,dut.q_anchor}),expected_q_anchor);end
if($signed(dut.q_wavg)!==expected_q_wavg) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d q_wavg got=%0d want=%0d",n,$signed(dut.q_wavg),expected_q_wavg);end
if($signed(dut.vf)!==expected_vf) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d vf got=%0d want=%0d",n,$signed(dut.vf),expected_vf);end
if($signed({1'b0,dut.capture_brake})!==expected_capture_brake) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d capture_brake got=%0d want=%0d",n,$signed({1'b0,dut.capture_brake}),expected_capture_brake);end
if($signed({1'b0,dut.capture_brake_n})!==expected_capture_brake_n) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d capture_brake_n got=%0d want=%0d",n,$signed({1'b0,dut.capture_brake_n}),expected_capture_brake_n);end
if($signed({1'b0,dut.energy_brake})!==expected_energy_brake) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d energy_brake got=%0d want=%0d",n,$signed({1'b0,dut.energy_brake}),expected_energy_brake);end
if($signed(dut.xh)!==expected_xh) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d xh got=%0d want=%0d",n,$signed(dut.xh),expected_xh);end
if($signed(dut.tb)!==expected_tb) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d tb got=%0d want=%0d",n,$signed(dut.tb),expected_tb);end
if($signed(dut.tbi)!==expected_tbi) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d tbi got=%0d want=%0d",n,$signed(dut.tbi),expected_tbi);end
if($signed({1'b0,dut.precision_state})!==expected_precision_state) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d precision_state got=%0d want=%0d",n,$signed({1'b0,dut.precision_state}),expected_precision_state);end
if($signed({1'b0,dut.precision_weight})!==expected_precision_weight) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d precision_weight got=%0d want=%0d",n,$signed({1'b0,dut.precision_weight}),expected_precision_weight);end
if($signed({1'b0,dut.precision_dwell})!==expected_precision_dwell) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d precision_dwell got=%0d want=%0d",n,$signed({1'b0,dut.precision_dwell}),expected_precision_dwell);end
if($signed(dut.precision_rate_q8)!==expected_precision_rate_q8) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d precision_rate_q8 got=%0d want=%0d",n,$signed(dut.precision_rate_q8),expected_precision_rate_q8);end
if($signed(dut.vr)!==expected_vr) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d vr got=%0d want=%0d",n,$signed(dut.vr),expected_vr);end
if($signed(dut.b69.z0)!==expected_z0) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d z0 got=%0d want=%0d",n,$signed(dut.b69.z0),expected_z0);end
if($signed(dut.b69.z1)!==expected_z1) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d z1 got=%0d want=%0d",n,$signed(dut.b69.z1),expected_z1);end
if($signed(dut.b69.z2)!==expected_z2) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d z2 got=%0d want=%0d",n,$signed(dut.b69.z2),expected_z2);end
if($signed(dut.b69.z3)!==expected_z3) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d z3 got=%0d want=%0d",n,$signed(dut.b69.z3),expected_z3);end
if($signed(dut.b69.z4)!==expected_z4) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d z4 got=%0d want=%0d",n,$signed(dut.b69.z4),expected_z4);end
if($signed(dut.b69.z5)!==expected_z5) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d z5 got=%0d want=%0d",n,$signed(dut.b69.z5),expected_z5);end
if($signed(dut.b69.h0)!==expected_h0) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d h0 got=%0d want=%0d",n,$signed(dut.b69.h0),expected_h0);end
if($signed(dut.b69.h1)!==expected_h1) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d h1 got=%0d want=%0d",n,$signed(dut.b69.h1),expected_h1);end
if($signed(dut.b69.h2)!==expected_h2) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d h2 got=%0d want=%0d",n,$signed(dut.b69.h2),expected_h2);end
if($signed({1'b0,dut.b69.initialized})!==expected_binit) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d binit got=%0d want=%0d",n,$signed({1'b0,dut.b69.initialized}),expected_binit);end
if($signed(dut.b69.request_q8)!==expected_brequest) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d brequest got=%0d want=%0d",n,$signed(dut.b69.request_q8),expected_brequest);end
if($signed(dut.b69.load_q8)!==expected_bload) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d bload got=%0d want=%0d",n,$signed(dut.b69.load_q8),expected_bload);end
if($signed(dut.b69.virtual_q8)!==expected_bvirtual) begin errors=errors+1;if(errors<15) $display("MISMATCH n=%0d bvirtual got=%0d want=%0d",n,$signed(dut.b69.virtual_q8),expected_bvirtual);end
if($signed({1'b0,dut.b69.schedule_weight})!==expected_bgain)begin errors=errors+1;$display("MISMATCH n=%0d schedule_weight",n);end
if($signed({1'b0,dut.b69.schedule_weak})!==expected_bweak)begin errors=errors+1;$display("MISMATCH n=%0d schedule_weak",n);end
if(dut.b69.tracking_weight_l!==expected_btrack)begin errors=errors+1;$display("MISMATCH btrack n=%0d",n);end
if($signed(dut.b69.tracking_integral_l)!==expected_bintegral)begin errors=errors+1;$display("MISMATCH bintegral n=%0d",n);end
   if(errors>=15)$fatal(1,"FAIL early mismatches");
   n=n+1;repeat(3)@(negedge clk);
  end else if(rc!=-1)$fatal(1,"FAIL malformed vector %0d",rc);
 end
 if(errors)$fatal(1,"FAIL mismatches=%0d",errors);
 $display("PASS v86 full core enabled=%0d samples=%0d maxcycles=%0d",ENABLE,n,maxcycles);$finish;
 end
endmodule

