// Per-wave outer reference planner. Internal positions/velocities use Q12.
// The compatibility-named square weight ROM stores v79 cubic smoothstep values.
reg [1:0] plan_kind;
reg reference_pending;
reg signed [31:0] plan_x,plan_v,ref_delta;
reg [2:0] square_segment;
reg signed [31:0] square_start;
wire signed [31:0] plan_seed_x = plan_kind==traj_type ? plan_x : (ref2 <<< 4);
wire signed [31:0] plan_seed_v = plan_kind==traj_type ? plan_v : ref_delta;
wire [15:0] tri78_phase = phase + TRI78_PREVIEW;
wire signed [31:0] tri78_ff = tri78_phase<16'd16384 || tri78_phase>=16'd49152 ? TRI78_VELOCITY : -TRI78_VELOCITY;
reg signed [31:0] tri78_error,tri78_ff_l,tri78_request,tri78_wanted;
wire signed [31:0] tri78_vlo=plan_seed_v-TRI78_ACCEL,tri78_vhi=plan_seed_v+TRI78_ACCEL;
reg signed [31:0] tri78_vnext,tri78_xnext,tri78_filter_delta,tri78_filtered;
// Seven short clock stages settle between done boundaries; no additional
// 3 ms control-sample latency. Event entry is protected by reference_pending.
always @(posedge clk_50m) begin
    tri78_error <= (raw_q8 <<< 4)-plan_seed_x;
    tri78_ff_l <= tri78_ff;
    tri78_request <= tri78_ff_l+(tri78_error>>>TRI78_ERROR_SHIFT);
    tri78_wanted <= tri78_request>TRI78_VELOCITY ? TRI78_VELOCITY : tri78_request < -TRI78_VELOCITY ? -TRI78_VELOCITY : tri78_request;
    tri78_vnext <= tri78_wanted>tri78_vhi ? tri78_vhi : tri78_wanted<tri78_vlo ? tri78_vlo : tri78_wanted;
    tri78_xnext <= plan_seed_x+tri78_vnext;
    tri78_filter_delta <= ((tri78_xnext>>>4)-ref2+(32'sd1<<<(TRI78_FILTER_SHIFT-1)))>>>TRI78_FILTER_SHIFT;
    tri78_filtered <= ref2+tri78_filter_delta;
end
wire [2:0] sq78_segment = phase<16'd8192 ? 3'd0 : phase<16'd24576 ? 3'd1 : phase<16'd40960 ? 3'd2 : phase<16'd57344 ? 3'd3 : 3'd4;
wire signed [31:0] sq78_goal = sq78_segment<2 ? SQUARE78_ENDPOINT : sq78_segment<4 ? -SQUARE78_ENDPOINT : 32'sd0;
wire [15:0] sq78_fraction = sq78_segment==0 ? (phase<<3) : sq78_segment==2 ? ((phase-16'd24576)<<2) : sq78_segment==4 ? ((phase-16'd57344)<<3) : 16'd0;
wire signed [31:0] sq78_base = plan_kind==2'd3 && square_segment==sq78_segment ? square_start : plan_seed_x;
reg [16:0] quintic78_rom [0:256];
initial $readmemh(`UI61_QUINTIC78,quintic78_rom);
reg [16:0] sq78_w0,sq78_w1;
reg [25:0] sq78_interpolation_product;
reg [16:0] sq78_weight;
reg signed [49:0] sq78_product;
reg signed [31:0] sq78_scaled;
reg signed [31:0] sq78_xnext,sq78_filter_delta,sq78_refnext;
// These pipelines settle many clocks before the next 3 ms done boundary.  The
// signed 32 x 18 product is retained as a full 50-bit register before shifting.
always @(posedge clk_50m) begin
    sq78_w0 <= quintic78_rom[{1'b0,sq78_fraction[15:8]}];
    sq78_w1 <= quintic78_rom[{1'b0,sq78_fraction[15:8]}+9'd1];
    sq78_interpolation_product <= ({1'b0,sq78_w1}-{1'b0,sq78_w0}) * {1'b0,sq78_fraction[7:0]};
    sq78_weight <= sq78_w0 + (sq78_interpolation_product >> 8);
    sq78_product <= $signed(sq78_goal-sq78_base) * $signed({1'b0,sq78_weight});
    sq78_scaled <= sq78_product >>> 16;
    sq78_xnext <= (sq78_segment==1 || sq78_segment==3) ? sq78_goal : sq78_base+sq78_scaled;
    sq78_filter_delta <= ((sq78_xnext>>>4)-ref2+(32'sd1<<<(SQUARE78_FILTER_SHIFT-1)))>>>SQUARE78_FILTER_SHIFT;
    sq78_refnext <= SQUARE78_FILTER_SHIFT==0 ? (sq78_xnext>>>4) : ref2+sq78_filter_delta;
end
wire signed [31:0] smooth78_refnext = ref2 + ((ref1-ref2+(ext_mode==2'd2 && traj_type==2'd0 ? 32'sd8 : 32'sd16)) >>> (ext_mode==2'd2 && traj_type==2'd0 ? 4 : 5));
