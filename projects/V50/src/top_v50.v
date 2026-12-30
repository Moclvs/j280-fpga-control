`timescale 1ns/1ps
`include "ui61/ui61_paths.vh"
// V61 controller with the J280 LCD dashboard and the extension tasks (arm position / trajectory).
// SW1 (key_sw[0]) start/resume, SW2 (key_sw[1]) stop, SW5 = rst_n.
// SW3 (key_sw[2]) POSITION at 0, then +1 degree per press (359 wraps to 0); SW4 (key_sw[3]) TRAJECTORY waveform
// cycle sine / sinc / triangle / smooth square / back to NORMAL. PC keys on the CH340 UART (115200):
// s start, x stop, n NORMAL, p POSITION, t next trajectory, a/d jog -/+10 deg, c centre.
// @DDD followed by CR or LF selects 000..360 degrees (360 = 0). x always stops.
// LEDs (active low, lit = state): bit3 FAULT, bit2 SWING/CATCH, bit1 HOLD, bit0 heartbeat.
// v63: external 4x4 keypad (R1..R4 = kp_r, C1..C4 = kp_c; S1..S16 left to right, top to bottom):
//   S1  start          S2  stop           S3  NORMAL          S4  next trajectory (as SW4)
//   S5  POSITION       S6  target -10 deg S7  target 0 deg    S8  target +10 deg
//   S9  sine           S10 sinc pulse     S11 triangle        S12 smooth square
//   S13 target -40 deg S14 target -20 deg S15 target +20 deg  S16 target +40 deg
// S6..S8 and S13..S16 enter POSITION if needed. S2 stops whatever else is held; every other key acts
// only when it is the single key down (no ghost-key commands).
module top #(
    parameter PWM_SYNC_ENABLE = 1,      // sample at PWM midpoint to reject switching spikes
    parameter KP_ROW_CLKS = 50000       // keypad: 1 ms per row
)(
    input clk_50m, input rst_n,
    input [3:0] key_sw,
    output [3:0] kp_r, input [3:0] kp_c,
    output uart_tx, input uart_rx,
    output adc_clk, output adc_oe_n, input adc_otr_in, input [9:0] adc_data_in,
    input enc1_a, enc1_b, enc2_a, enc2_b,
    output AN1, AN2, PWMA,
    output BN1, BN2, PWMB,
    output [3:0] lab_led_n,
    output lcd_de, lcd_hs, lcd_vs, lcd_bl, lcd_clk, lcd_rst,
    output [15:0] lcd_rgb
);
    reg [1:0] rs;
    always @(posedge clk_50m or negedge rst_n) if (!rst_n) rs <= 0; else rs <= {rs[0], 1'b1};
    wire run_n = rs[1];

    // ---- keys: 2FF sync + 20 ms debounce (active-low buttons) ----
    reg [1:0] k0, k1; reg [1:0] kstable; reg [19:0] kcnt0, kcnt1;
    always @(posedge clk_50m or negedge run_n) begin
        if (!run_n) begin k0 <= 2'b11; k1 <= 2'b11; kstable <= 2'b00; kcnt0 <= 0; kcnt1 <= 0; end
        else begin
            k0 <= key_sw[1:0]; k1 <= k0;
            if (!k1[0] != kstable[0]) begin
                if (kcnt0 == 20'd999999) begin kstable[0] <= !k1[0]; kcnt0 <= 0; end else kcnt0 <= kcnt0 + 1'b1;
            end else kcnt0 <= 0;
            if (!k1[1] != kstable[1]) begin
                if (kcnt1 == 20'd999999) begin kstable[1] <= !k1[1]; kcnt1 <= 0; end else kcnt1 <= kcnt1 + 1'b1;
            end else kcnt1 <= 0;
        end
    end
    wire sw1 = kstable[0], sw2 = kstable[1];
    // SW4 (key_sw[3]) and SW3 (key_sw[2]): 20 ms debounce, used as press edges below.
    reg [1:0] k4; reg sw4; reg [19:0] kcnt4;
    always @(posedge clk_50m or negedge run_n) begin
        if (!run_n) begin k4 <= 2'b11; sw4 <= 1'b0; kcnt4 <= 0; end
        else begin
            k4 <= {k4[0], key_sw[3]};
            if (!k4[1] != sw4) begin
                if (kcnt4 == 20'd999999) begin sw4 <= !k4[1]; kcnt4 <= 0; end else kcnt4 <= kcnt4 + 1'b1;
            end else kcnt4 <= 0;
        end
    end
    reg [1:0] k3; reg sw3; reg [19:0] kcnt3;
    always @(posedge clk_50m or negedge run_n) begin
        if (!run_n) begin k3 <= 2'b11; sw3 <= 1'b0; kcnt3 <= 0; end
        else begin
            k3 <= {k3[0], key_sw[2]};
            if (!k3[1] != sw3) begin
                if (kcnt3 == 20'd999999) begin sw3 <= !k3[1]; kcnt3 <= 0; end else kcnt3 <= kcnt3 + 1'b1;
            end else kcnt3 <= 0;
        end
    end
    reg sw3_q, sw4_q;
    always @(posedge clk_50m or negedge run_n) if (!run_n) begin sw3_q <= 0; sw4_q <= 0; end else begin sw3_q <= sw3; sw4_q <= sw4; end
    wire sw3_press = sw3 && !sw3_q, sw4_press = sw4 && !sw4_q;

    // ---- PC keys over UART RX; start/stop are stretched to 50 ms so the 3 ms sampler sees them ----
    wire [7:0] rx_byte; wire rx_flag;
    uart_rx #(.UART_BPS(115200), .CLK_FREQ(50000000)) rx_i(.sys_clk(clk_50m), .sys_rst_n(run_n), .rx(uart_rx),
        .po_data(rx_byte), .po_flag(rx_flag));
    // A command is exactly three decimal digits. Bad lines are consumed through
    // CR/LF, so embedded legacy commands cannot arm the plant. Another @ starts
    // a new line; x remains available for stop even during an incomplete line.
    reg angle_line, angle_bad;
    reg [1:0] angle_digits;
    reg [9:0] angle_value;
    wire line_end = rx_byte == 8'd13 || rx_byte == 8'd10;
    wire angle_commit = rx_flag && angle_line && line_end && !angle_bad &&
                        angle_digits == 3 && angle_value <= 10'd360;
    wire legacy_key = rx_flag && !angle_line;
    wire stop_key = rx_flag && rx_byte == "x";
    always @(posedge clk_50m or negedge run_n) begin
        if (!run_n) begin
            angle_line <= 0; angle_bad <= 0; angle_digits <= 0; angle_value <= 0;
        end else if (rx_flag) begin
            if (rx_byte == "@") begin
                angle_line <= 1; angle_bad <= 0; angle_digits <= 0; angle_value <= 0;
            end else if (line_end) angle_line <= 0;
            else if (angle_line) begin
                if (rx_byte >= "0" && rx_byte <= "9" && angle_digits != 3) begin
                    angle_digits <= angle_digits + 1'b1;
                    angle_value <= (angle_value << 3) + (angle_value << 1) + rx_byte[3:0];
                end else angle_bad <= 1;
            end
        end
    end
    // ---- external 4x4 keypad ----
    wire [15:0] kp_keys; reg [15:0] kp_keys_q;
    keypad4x4 #(.ROW_CLKS(KP_ROW_CLKS)) kp_i(.clk(clk_50m), .rst_n(run_n), .row(kp_r), .col(kp_c), .keys(kp_keys));
    always @(posedge clk_50m or negedge run_n) if (!run_n) kp_keys_q <= 0; else kp_keys_q <= kp_keys;
    wire kp_one = kp_keys != 0 && (kp_keys & (kp_keys - 1'b1)) == 0;
    wire [15:0] kp_ev = kp_keys & ~kp_keys_q & {16{kp_one}};   // single-key press edges, index = S# - 1
    wire kp_start = kp_one && kp_keys[0], kp_stop = kp_keys[1];
    wire kp_pos = kp_ev[5] || kp_ev[6] || kp_ev[7] || kp_ev[12] || kp_ev[13] || kp_ev[14] || kp_ev[15];

    reg [21:0] pc_start_n, pc_stop_n;
    wire pc_start = pc_start_n != 0, pc_stop = pc_stop_n != 0;
    always @(posedge clk_50m or negedge run_n) begin
        if (!run_n) begin pc_start_n <= 0; pc_stop_n <= 0; end
        else begin
            if (stop_key || pc_stop || !k1[1] || sw2 || kp_stop) pc_start_n <= 0;
            else if (legacy_key && rx_byte == "s") pc_start_n <= 22'd2500000;
            else if (pc_start) pc_start_n <= pc_start_n - 1'b1;
            if (stop_key) pc_stop_n <= 22'd2500000;
            else if (pc_stop) pc_stop_n <= pc_stop_n - 1'b1;
        end
    end

    // controller outputs (declared here, used by the extension tasks below)
    wire signed [8:0] u; wire [2:0] mode; wire done;
    wire signed [15:0] psi; wire signed [31:0] w_q8, x_q8, energy; wire [7:0] blind;

    // ---- extension tasks: 0 NORMAL (v60 behaviour), 1 POSITION (jog), 2 TRAJECTORY ----
    // POSITION supplies the canonical signed target directly to the core profiler.
    // TRAJECTORY uses the periodic waveform planner at the 3 ms sample rate.
    `include "trajectory78_params.vh"
    reg [1:0] ext_mode, traj_type; reg signed [15:0] pos_target;
    reg [15:0] phase; reg signed [31:0] ref1, ref2;          // smoother state, counts Q8
    reg [7:0] wave_rom [0:1023];
    initial $readmemh(`UI61_WAVE, wave_rom);
    reg [7:0] w0, w1;
    always @(posedge clk_50m) begin w0 <= wave_rom[{traj_type, phase[15:8]}]; w1 <= wave_rom[{traj_type, phase[15:8] + 8'd1}]; end
    reg signed [15:0] wv; reg signed [31:0] traj_q8;                            // registered interpolation
    always @(posedge clk_50m) begin
        wv <= $signed(w0) * 256 + ($signed(w1) - $signed(w0)) * $signed({1'b0, phase[7:0]});  // Q15
        traj_q8 <= ($signed(wv) * TRAJECTORY79_AMPLITUDE) >>> 7;                 // 30-degree scale, Q8
    end
    wire signed [31:0] raw_q8 = ext_mode == 2'd2 ? traj_q8 : {{8{pos_target[15]}}, pos_target, 8'd0};
    wire signed [31:0] x_now = x_q8;                                              // counts Q8
    `include "trajectory78_planner.vh"
    `include "arm_scale79.vh"
    // 1080 counts/revolution. Select +540 for exactly 180 degrees.
    function signed [15:0] jog_counts;
        input signed [15:0] value, increment;
        reg signed [15:0] next_count;
        begin
            next_count = value + increment;
            jog_counts = next_count > 540 ? next_count - 16'sd1080 :
                         next_count <= -540 ? next_count + 16'sd1080 : next_count;
        end
    endfunction
    wire signed [15:0] kp_base = ext_mode == 2'd1 ? pos_target : 16'sd0;
    wire signed [15:0] kp_target = kp_ev[5] ? jog_counts(kp_base, -POS_STEP_COUNTS) :
                                   kp_ev[7] ? jog_counts(kp_base, POS_STEP_COUNTS) :
                                   kp_ev[12] ? -POS_LIMIT_COUNTS : kp_ev[13] ? -POS_MID_COUNTS :
                                   kp_ev[14] ? POS_MID_COUNTS : kp_ev[15] ? POS_LIMIT_COUNTS : 16'sd0;
    wire signed [15:0] uart_deg = $signed({1'b0, angle_value});
    wire signed [15:0] uart_counts = (uart_deg <<< 1) + uart_deg;
    wire signed [15:0] uart_target = angle_value > 180 ? uart_counts - 16'sd1080 : uart_counts;
    always @(posedge clk_50m or negedge run_n) begin
        if (!run_n) begin ext_mode <= 0; traj_type <= 0; pos_target <= 0; phase <= 0; ref1 <= 0; ref2 <= 0;
            plan_kind<=0;plan_x<=0;plan_v<=0;ref_delta<=0;square_segment<=7;square_start<=0;reference_pending<=0;end
        else begin
            // v77: sample-rate updates precede decoded task events, so a
            // simultaneous task change owns its phase reset/reference preload.
            if (done) begin
                reference_pending<=0;
                // v76: a task clock belongs to upright operation. Preload the
                // reference through IDLE/SWING/CATCH/FAULT so recovery does not
                // resume a trajectory that advanced while the arm was unavailable.
                if (mode != 3'd3) phase <= 0;
                else if (ext_mode == 2'd2) phase <= phase + TRAJECTORY78_PHASE_STEP; // v78: 16.384 s; amplitude and edge filters unchanged
                if (mode != 3'd3 || ext_mode != 2'd2) begin
                    ref1<=x_now;ref2<=x_now;plan_kind<=0;plan_x<=x_now<<<4;plan_v<=0;ref_delta<=0;square_segment<=7;square_start<=x_now<<<4;
                end else if (reference_pending) begin
                    // A key can arrive only one clock before done. Give the ROM
                    // and signed quintic pipeline one full sample to settle.
                    phase<=0;ref1<=ref2;plan_kind<=0;plan_x<=ref2<<<4;plan_v<=0;ref_delta<=0;square_segment<=7;square_start<=ref2<<<4;
                end else if (ext_mode==2'd2 && traj_type==2'd2) begin
                    plan_kind<=2;plan_x<=tri78_xnext;plan_v<=tri78_vnext;ref_delta<=(tri78_filtered-ref2)<<<4;
                    ref1<=tri78_filtered;ref2<=tri78_filtered;square_segment<=7;square_start<=tri78_xnext;
                end else if (ext_mode==2'd2 && traj_type==2'd3) begin
                    plan_kind<=3;plan_x<=sq78_xnext;plan_v<=sq78_xnext-plan_seed_x;ref_delta<=(sq78_refnext-ref2)<<<4;
                    ref1<=sq78_refnext;ref2<=sq78_refnext;square_segment<=sq78_segment;square_start<=sq78_base;
                end else begin
                    plan_kind<=0;plan_x<=smooth78_refnext<<<4;plan_v<=(smooth78_refnext-ref2)<<<4;ref_delta<=(smooth78_refnext-ref2)<<<4;
                    square_segment<=7;square_start<=smooth78_refnext<<<4;
                    // Sine uses 1/16 stages; sinc keeps 1/32. The other two
                    // waveforms use their dedicated planners above.
                    if (ext_mode == 2'd2 && traj_type == 2'd0) begin
                        ref1 <= ref1 + ((raw_q8 - ref1 + 32'sd8) >>> 4);
                        ref2 <= ref2 + ((ref1 - ref2 + 32'sd8) >>> 4);
                    end else begin
                        ref1 <= ref1 + ((raw_q8 - ref1 + 32'sd16) >>> 5);
                        ref2 <= ref2 + ((ref1 - ref2 + 32'sd16) >>> 5);
                    end
                end
            end
            if (sw3_press || kp_ev[4] || (legacy_key && rx_byte == "p")) begin
                plan_kind<=0;reference_pending<=0;
                if (ext_mode != 2'd1) begin
                    ext_mode <= 2'd1; pos_target <= 0; ref1 <= x_now; ref2 <= x_now; ref_delta <= 0;
                end else if (sw3_press) pos_target <= jog_counts(pos_target, 16'sd3);
            end
            if (sw4_press || kp_ev[3] || (legacy_key && rx_byte == "t")) begin
                plan_kind<=0;reference_pending<=1;
                if (ext_mode != 2'd2) begin ext_mode <= 2'd2; traj_type <= 0; phase <= 0; end
                else if (traj_type == 2'd3) ext_mode <= 2'd0;
                else begin traj_type <= traj_type + 1'b1; phase <= 0; end
            end
            if ((legacy_key && rx_byte == "n") || kp_ev[2]) begin ext_mode <= 2'd0;plan_kind<=0;reference_pending<=0;end
            if (kp_ev[8] || kp_ev[9] || kp_ev[10] || kp_ev[11]) begin
                plan_kind<=0;reference_pending<=1;
                ext_mode <= 2'd2; phase <= 0;
                traj_type <= kp_ev[8] ? 2'd0 : kp_ev[9] ? 2'd1 : kp_ev[10] ? 2'd2 : 2'd3;
            end
            if (kp_pos || angle_commit) begin
                plan_kind<=0;reference_pending<=0;
                if (ext_mode != 2'd1) begin ext_mode <= 2'd1; ref1 <= x_now; ref2 <= x_now;ref_delta<=0; end
                pos_target <= angle_commit ? uart_target : kp_target;
            end
            if (legacy_key && rx_byte == "c") pos_target <= 0;
            if (legacy_key && rx_byte == "d") pos_target <= jog_counts(pos_target, POS_STEP_COUNTS);
            if (legacy_key && rx_byte == "a") pos_target <= jog_counts(pos_target, -POS_STEP_COUNTS);

        end
    end
    wire [1:0] trk = ext_mode; // v73 preserves POSITION/TRAJECTORY identity at the core boundary
    wire signed [31:0] ref_q4 = ref2 >>> 4;
    wire signed [15:0] arm_target = ext_mode == 2'd1 ? (pos_target <<< 4) : ref_q4[15:0];                                 // counts Q4 to the core
    wire signed [15:0] arm_target_cnt = ext_mode == 2'd1 ? pos_target : (ref2 >>> 8);                               // counts, for the display
    wire sw2_raw = !k1[1] || pc_stop || kp_stop;   // immediate motor cut, before debounce

    // ---- sensors ----
    wire [11:0] theta; wire sample_valid;
    wire [9:0] adc_last, adc_min, adc_max; wire [4:0] adc_otr; wire adc_stby_unused;
    wire pwm_tick;
    adc #(.PWM_SYNC_ENABLE(PWM_SYNC_ENABLE)) adc_i(.clk_50m(clk_50m), .rst_n(run_n), .adc_clk(adc_clk),
        .adc_oe_n(adc_oe_n), .adc_stby_n(adc_stby_unused), .adc_otr_in(adc_otr_in), .adc_data_in(adc_data_in),
        .pwm_sample_tick(pwm_tick), .theta_out(theta), .sample_valid(sample_valid),
        .last_raw(adc_last), .raw_min(adc_min), .raw_max(adc_max), .overrange_count(adc_otr));
    wire [15:0] angle_code = {4'd0, theta} + 16'd135;
    wire [15:0] enc1, enc2;
    encoder e1(.clk_50m(clk_50m), .rst_n(run_n), .enc_a(enc1_a), .enc_b(enc1_b), .pos(enc1));
    encoder e2(.clk_50m(clk_50m), .rst_n(run_n), .enc_a(enc2_a), .enc_b(enc2_b), .pos(enc2));
    // register code/encoder at the sample boundary
    reg sv_q; reg [15:0] code_q, enc_q;
    always @(posedge clk_50m or negedge run_n)
        if (!run_n) begin sv_q <= 0; code_q <= 0; enc_q <= 0; end
        else begin sv_q <= sample_valid; if (sample_valid) begin code_q <= angle_code; enc_q <= enc1; end end

    // ---- controller ----
    wire signed [15:0] arm_encoder_counts;
    rip_core core(.clk(clk_50m), .rst_n(run_n), .sample_valid(sv_q), .angle_code(code_q), .encoder(enc_q),
        .sw1(sw1 || pc_start || kp_start), .sw2(sw2 || pc_stop || kp_stop), .trk(trk), .xt(arm_target), .u(u), .mode(mode), .done(done),
        .psi_bam(psi), .w_q8(w_q8), .x_q8(x_q8), .energy(energy), .blind(blind), .arm_encoder_counts(arm_encoder_counts));

    // ---- motor B (arm). + duty => direction 01 => enc1 counts up ----
    // IDLE / SW2: high-Z (00) so the arm can be turned by hand.
    // FAULT: short brake (11). v51 logs: in high-Z the swinging pendulum pushed the arm
    // a further 200-900 counts every fault (always the same way), so the automatic
    // recovery started far outside the window and faulted again after its grace time.
    // u == 0 while running is short brake too (PWM off-phase is already short brake).
    wire signed [8:0] u_drive = u;
    wire stop_now = sw2_raw || mode == 3'd0;
    wire [1:0] mode_b = stop_now ? 2'b00 : (mode == 3'd4 ? 2'b11 : (u_drive > 0 ? 2'b01 : u_drive < 0 ? 2'b10 : 2'b11));
    wire [8:0] mag = u_drive < 0 ? -u_drive : u_drive;
    wire [7:0] duty_b = (stop_now || mode == 3'd4) ? 8'd0 : mag[7:0];
    motor_ctrl #(.FULL_DUTY_VALUE(240), .COAST_ENABLE(1),
        .CONTINUOUS_FULL_SCALE(1), .PIPELINE_COMMANDS(1)) mb(
        .clk_50m(clk_50m), .rst_n(run_n), .motor_a_sel(mode_b), .duty_out(duty_b), .coast_request(1'b0),
        .sample_tick(pwm_tick), .ain1(BN1), .ain2(BN2), .pwm(PWMB));
    assign AN1 = 1'b0; assign AN2 = 1'b0; assign PWMA = 1'b0;

    // ---- telemetry ----
    // v71 receive-only instrumentation: key/command edges do not feed control.
    // Keypad reports stable detected presses, including combinations that the
    // command logic above may ignore. SW5 resets the design and cannot self-report.
    reg sw1_q, sw2_q;
    always @(posedge clk_50m or negedge run_n)
        if (!run_n) begin sw1_q <= 0; sw2_q <= 0; end
        else begin sw1_q <= sw1; sw2_q <= sw2; end
    wire [7:0] uart_key_events = {
        (legacy_key && rx_byte == "c"), (legacy_key && rx_byte == "d"),
        (legacy_key && rx_byte == "a"), (legacy_key && rx_byte == "t"),
        (legacy_key && rx_byte == "p"), (legacy_key && rx_byte == "n"),
        stop_key, (legacy_key && rx_byte == "s")};
    wire [31:0] telemetry_key_events = {3'b000, angle_commit, uart_key_events,
        (kp_keys & ~kp_keys_q), sw4_press, sw3_press,
        (sw2 && !sw2_q), (sw1 && !sw1_q)};
    // Capture the exact reference and task selectors presented when the core
    // accepts sv_q. done occurs later; UI keys can change selectors in between.
    // Key edges cover the interval through telemetry acceptance, so an edge
    // after sv_q may appear one sample before its resulting target change.
    reg [1:0] telemetry_ext_mode, telemetry_traj_type;
    reg signed [15:0] telemetry_pos_target, telemetry_arm_target;
    reg [15:0] telemetry_phase;
    always @(posedge clk_50m or negedge run_n) begin
        if (!run_n) begin
            telemetry_ext_mode <= 0; telemetry_traj_type <= 0;
            telemetry_pos_target <= 0; telemetry_arm_target <= 0; telemetry_phase <= 0;
        end else if (sv_q) begin
            telemetry_ext_mode <= ext_mode; telemetry_traj_type <= traj_type;
            telemetry_pos_target <= pos_target; telemetry_arm_target <= arm_target;
            telemetry_phase <= phase;
        end
    end
    v50_telemetry #(.EXT_ENABLE(1)) tel(.clk(clk_50m), .rst_n(run_n), .frame_strobe(done), .mode(mode), .code(code_q),
        .enc(enc_q), .psi(psi), .w_q8(w_q8), .u(u_drive), .energy(energy),
        .key_events(telemetry_key_events), .ext_mode(telemetry_ext_mode), .traj_type(telemetry_traj_type),
        .pos_target(telemetry_pos_target), .arm_target(telemetry_arm_target), .phase(telemetry_phase), .tx(uart_tx));

    // psi_bam is signed turns in 16-bit BAM units. Arm position stays in raw
    // relative encoder counts because counts/revolution is not calibrated.
    wire signed [21:0] display_angle_product = $signed(psi) * 22'sd45;
    wire signed [10:0] display_angle_deg = display_angle_product >>> 13;
    wire signed [31:0] display_arm_count_full = $signed(x_q8) >>> 8;
    wire signed [10:0] display_arm_counts = display_arm_count_full[10:0];
    wire [8:0] u_magnitude = (u < 0) ? -u : u;
    reg [16:0] display_duty_product;
    reg [6:0] display_duty_percent;
    reg display_feedback_valid_1, display_feedback_valid_2;
    always @(posedge clk_50m or negedge run_n) begin
        if (!run_n) begin
            display_duty_product <= 0;
            display_duty_percent <= 0;
            display_feedback_valid_1 <= 0;
            display_feedback_valid_2 <= 0;
        end else begin
            display_feedback_valid_1 <= done;
            display_feedback_valid_2 <= display_feedback_valid_1;
            if (done) display_duty_product <= u_magnitude * 17'd100;
            display_duty_percent <= display_duty_product / 17'd240;
        end
    end
    wire [1:0] display_motor_dir = (mode == 3'd0 || mode == 3'd4) ? 2'd0 :
                                   (u > 0) ? 2'd1 : (u < 0) ? 2'd2 : 2'd3;
    wire [1:0] display_system_state = (mode == 3'd0) ? 2'd0 :
                                      (mode == 3'd4) ? 2'd2 : 2'd1;
    // Tag the requested waveform at the same input boundary as the encoder.
    // The existing interpolator needs three fabric clocks after a key resets phase.
    wire wave_select = sw4_press || kp_ev[3] || (legacy_key && rx_byte == "t") || (|kp_ev[11:8]);
    reg [2:0] wave_settle;
    reg restart_pending, plot_restart, plot_enabled;
    reg signed [15:0] plot_request_q8; // raw_q8 in trajectory mode is within +/-90 counts Q8
    always @(posedge clk_50m or negedge run_n) begin
        if (!run_n) begin
            wave_settle <= 0; restart_pending <= 0; plot_restart <= 0;
            plot_enabled <= 0; plot_request_q8 <= 0;
        end else begin
            wave_settle <= wave_select ? 3'b111 : {1'b0, wave_settle[2:1]};
            if (sv_q) begin
                plot_enabled <= ext_mode == 2'd2 && wave_settle == 0;
                plot_request_q8 <= traj_q8[15:0];
                plot_restart <= restart_pending;
                restart_pending <= 0;
            end
            if (wave_select) restart_pending <= 1;
        end
    end

    ui_core61 u_ui_core(.encoder_counts(arm_encoder_counts), .request_q8(plot_request_q8),
        .plot_enabled(plot_enabled), .plot_restart(plot_restart), .sys_clk(clk_50m), .sys_rst_n(run_n), .done(done), .mode(mode), .ext_mode(ext_mode),
        .psi(psi), .w_q8(w_q8), .x_q8(x_q8), .energy(energy), .u(u_drive), .arm_target(arm_target_cnt), .traj_type(traj_type), .blind(blind),
        .lcd_de(lcd_de), .lcd_hs(lcd_hs), .lcd_vs(lcd_vs), .lcd_bl(lcd_bl), .lcd_clk(lcd_clk), .lcd_rst(lcd_rst), .lcd_rgb(lcd_rgb));

    reg [24:0] hb; always @(posedge clk_50m or negedge run_n) if (!run_n) hb <= 0; else hb <= hb + 1'b1;
    // bus polarity as in TEST/top.v: bits 3,2,0 active-low, bit 1 active-high
    assign lab_led_n = {!(mode == 3'd4), !(mode == 3'd1 || mode == 3'd2), !(mode == 3'd3), !hb[24]};
endmodule
