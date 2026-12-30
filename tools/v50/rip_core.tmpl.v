`timescale 1ns/1ps
// ============================================================================
// rip_core.v  -- V85 controller, J280 rotary inverted pendulum
//
// One motor owner per mode, no arbitration layers:
//   IDLE --SW1--> SWING --catch gate--> CATCH --1 s--> HOLD
//   CATCH/HOLD --|psi|>LOST--> SWING          (automatic re-swing after a fall)
//   Arm outside the commanded travel window or long sensor blindness --> FAULT.
//   FAULT -- timeout, pendulum quiet, arm slow --> SWING around saved azimuth.
//   any --SW2--> IDLE
//
// Every 3 ms the legacy estimator/swing datapath uses one shared multiplier.
// The new balance69 observer/controller has its own sequenced multiplier.
// BALANCE69_ENABLE=0 retains the v68 control branch for direct comparison.
// A micro-sequenced datapath with a registered 36x36 multiplier
// (product registered, consumed two states after issue) computes:
//   1. ADC code -> binary angle phi (BAM: 65536 = one turn, Q8).
//   2. alpha-beta estimator with gravity prediction; the side-B blind sector
//      (ADC rails) is bridged by dead reckoning, not treated as a fault.
//   3. arm alpha-beta estimator (counts Q8) relative to the SW1 origin.
//   4. pendulum energy E (Q12, 2.0 == upright at rest).
//   5. SWING: direct energy pump (Astrom) plus a soft arm spring, no
//      position tracking:
//        a = A*s(E)*clip(omega*max(cos,0)/ws) - kx*(x-xcen) - kv*v
//        u = (tau*a + v)/K  + (u>0 ? DZP : -DZN)   (motor-model inversion + asymmetric friction)
//        s = clip(KP*(E0-E) + I, -SQ_NEG, 1)        (<0 removes energy)
//      s is recomputed once per half swing, at an event: omega changes sign (turning point)
//      or the rod crosses the top. I += KI*(E0-E) at events with |E0-E| < EI_BAND, so the
//      regulator finds the pump level that balances the losses without knowing them (v54).
//      The pump term is dropped when it would push the arm outward beyond +-XP.
//      Pumping only happens in the lower half (cos>0), where it is most
//      effective; the spring returns the arm while the rod is high.
//      Below SEED_ON a resonant sinusoid at f0 starts the swing (no step kick); its
//      amplitude is above the measured motor friction (v52's 33 duty never moved the arm).
//   6. CATCH/HOLD: 4-state feedback with arm position about the capture pose;
//      the reference only glides when it sits beyond +-XWALL counts. The output adds
//      OUTPUT_BOOST plus the measured motor friction (HFP/HFN), ramped in below 2^HKS.
//      The command first passes a one-pole low-pass uf += (u-uf)>>HFSH (v54: the hardware
//      9 Hz limit cycle is the motor rattling inside the gear gap).
//
// Constants come from tools/v50/gen_params.py. tools/v50/rip_model.py is the
// bit-exact golden model; sim/rip_core_tb.v checks equality per sample.
// ============================================================================
module rip_core #(
@@PARAMS@@
)(
    input clk, input rst_n,
    input sample_valid,               // 1-clock strobe every 3 ms
    input [15:0] angle_code,          // 135..4227
    input [15:0] encoder,             // enc1, free running, wraps
    input sw1, input sw2,             // active-high key levels (debounced upstream)
    input [1:0] trk,                  // v73: 0 ordinary, 1 position, 2 trajectory; 3 reserved/ordinary
    input signed [15:0] xt,           // v61: arm target from the SW1 origin, counts Q4 (1/16 count)
    output reg signed [8:0] u,        // physical duty -240..240 (+ => enc1 counts up)
    output reg [2:0] mode,
    output reg done,                  // 1-clock strobe after u/mode update
    output reg signed [15:0] psi_bam, // telemetry: angle from upright (BAM)
    output reg signed [31:0] w_q8,    // telemetry: BAM/sample Q8
    output reg signed [31:0] x_q8,    // telemetry: arm counts Q8 from origin
    output reg signed [31:0] energy,  // telemetry: Q12
    output reg [7:0] blind,           // telemetry: consecutive blind samples
    output signed [15:0] arm_encoder_counts // sampled encoder relative to the current whole-turn origin
);
    localparam [2:0] IDLE=0, SWING=1, CATCH=2, HOLD=3, FAULT=4;
    localparam signed [71:0] ARM_HALF = (ARM_REV / 2) * 256, ARM_REV_Q8 = ARM_REV * 256;
    // Inputs to this reduction are differences of local Q8 coordinates.
    // The extra turn also covers legacy signed Q4 test/host inputs.
    function signed [31:0] arc80;
        input signed [31:0] d;
        begin
            if (ARM_REV == 0) arc80 = d;
            else if (d > 3 * ARM_HALF) arc80 = d - 2 * ARM_REV_Q8;
            else if (d <= -3 * ARM_HALF) arc80 = d + 2 * ARM_REV_Q8;
            else if (d > ARM_HALF) arc80 = d - ARM_REV_Q8;
            else if (d <= -ARM_HALF) arc80 = d + ARM_REV_Q8;
            else arc80 = d;
        end
    endfunction
    function signed [31:0] slew80;
        input signed [31:0] d, rate;
        begin
            if (d > rate) slew80 = rate;
            else if (d < -rate) slew80 = -rate;
            else slew80 = d;
        end
    endfunction
@@CONFIG69@@

    function signed [15:0] sin_q14;
        input [7:0] a;
        case (a)
@@ROM@@
        endcase
    endfunction
    function signed [71:0] clip;
        input signed [71:0] val; input signed [71:0] lo; input signed [71:0] hi;
        clip = val < lo ? lo : (val > hi ? hi : val);
    endfunction
    function signed [71:0] wrap24;
        input signed [71:0] val;
        wrap24 = {{48{val[23]}}, val[23:0]};
    endfunction
    function signed [71:0] wrap16;
        input signed [71:0] val;
        wrap16 = {{56{val[15]}}, val[15:0]};
    endfunction
    function signed [71:0] mag;
        input signed [71:0] val;
        mag = val < 0 ? -val : val;
    endfunction
    // Eight guard fractional bits inside the arm observer. Export the original
    // Q8 interface with symmetric rounding; do not threshold physical velocity.
    function signed [71:0] round_fine;
        input signed [71:0] val;
        begin
            round_fine = val < 0 ? -(((-val) + 72'sd128) >>> 8) :
                                  ((val + 72'sd128) >>> 8);
        end
    endfunction
    // Hold output pipeline: clip, select/schedule coefficient, then apply it.
    function [9:0] boost_pre;
        input signed [29:0] val;
        input signed [29:0] lim;
        reg signed [29:0] base;
        begin
            base = val > lim ? lim : (val < -lim ? -lim : val);
            boost_pre = {base < 0, base < 0 ? -base[8:0] : base[8:0]};
        end
    endfunction
    function [12:0] boost_coeff;
        input negative;
        input brake_pos, brake_neg;
        input [4:0] quiet_level;
        reg [12:0] bst, delta;
        reg [17:0] scaled;
        begin
            bst = OUTPUT_BOOST + (negative ? HFN : HFP);
            if (BC_ENABLE != 0 && ((negative && brake_pos) || (!negative && brake_neg)))
                bst = bst > ((HFP + HFN) >> BC_SHIFT) ? bst - ((HFP + HFN) >> BC_SHIFT) : 13'd0;
            // Reduce toward min(existing v65 boost, OUTPUT_BOOST), never
            // increase the already-small negative braking coefficient (2).
            delta = bst > OUTPUT_BOOST ? bst - OUTPUT_BOOST : 13'd0;
            scaled = (quiet_level[0] ? {5'd0, delta} : 18'd0) +
                     (quiet_level[1] ? ({5'd0, delta} << 1) : 18'd0) +
                     (quiet_level[2] ? ({5'd0, delta} << 2) : 18'd0) +
                     (quiet_level[3] ? ({5'd0, delta} << 3) : 18'd0) +
                     (quiet_level[4] ? ({5'd0, delta} << 4) : 18'd0);
            if (Q_ENABLE == 0) scaled = 0;
            boost_coeff = bst - (scaled >> 4);
        end
    endfunction
    function signed [8:0] boost_apply;
        input [9:0] pre;
        input signed [29:0] lim;
        input [12:0] bst;
        reg [8:0] magnitude, adjusted;
        reg [12:0] compensation;
        reg [21:0] coefficient;
        reg [21:0] p01, p23, p45, p67, p03, p47, product;
        begin
            magnitude = pre[8:0];
            // v67: explicit unsigned 9x13 shift/add, 22-bit exact product.
            // The v66 '*' was fused with coefficient arithmetic into a faulty
            // PADD18 -> MULT18X18 mapping. Keep this cone in ordinary logic;
            // the final top-level synthesis netlist is separately regressed.
            coefficient = {9'd0, bst};
            p01 = (magnitude[0] ? coefficient : 22'd0) +
                  (magnitude[1] ? (coefficient << 1) : 22'd0);
            p23 = (magnitude[2] ? (coefficient << 2) : 22'd0) +
                  (magnitude[3] ? (coefficient << 3) : 22'd0);
            p45 = (magnitude[4] ? (coefficient << 4) : 22'd0) +
                  (magnitude[5] ? (coefficient << 5) : 22'd0);
            p67 = (magnitude[6] ? (coefficient << 6) : 22'd0) +
                  (magnitude[7] ? (coefficient << 7) : 22'd0);
            p03 = p01 + p23;
            p47 = p45 + p67;
            product = p03 + p47 + (magnitude[8] ? (coefficient << 8) : 22'd0);
            compensation = magnitude >= (9'd1 << HKS) ? bst :
                           product >> HKS;
            adjusted = magnitude + compensation;
            if (adjusted > lim) adjusted = lim[8:0];
            boost_apply = pre[9] ? -$signed(adjusted[8:0]) : $signed(adjusted[8:0]);
        end
    endfunction
    // Combinational reference kept for exhaustive directed function checks.
    // The actual datapath registers boost_coeff separately before boost_apply.
    function signed [8:0] boost_fin;
        input [9:0] pre;
        input signed [29:0] lim;
        input brake_pos, brake_neg;
        input [4:0] quiet_level;
        begin
            boost_fin = boost_apply(pre, lim, boost_coeff(pre[9], brake_pos, brake_neg, quiet_level));
        end
    endfunction

    // ---------------- shared multiplier ----------------
    reg signed [35:0] ma, mb;
    reg signed [71:0] prod;
    wire signed [53:0] prod54 = $signed(prod[53:0]);
    always @(posedge clk) prod <= ma * mb;

    // ---------------- controller state ----------------
    reg signed [71:0] phi, w, x, v, xh, xcen, E;
    reg signed [31:0] guard80, travel80, goal80;
    reg signed [15:0] goal_code80;
    reg goal_valid80;
    reg signed [31:0] to_measured80, measured_arc80, new_goal80;
    reg signed [31:0] to_reference80, wave_arc80, normal_arc80, guard_home_arc80;
    reg signed [31:0] reference_minus_guard85;
    reg signed [31:0] normal_step80, guard_home_step80, guard_error80, guard_step80, guard_next80;
    reg signed [31:0] terminal_distance80, integral_step80;
    reg terminal80;
    wire signed [31:0] user_q8_80 = $signed(xt_l) * 32'sd16;
    reg signed [71:0] xa, va;          // arm observer internal counts Q16
    reg signed [71:0] vf;              // v68 motor velocity feedback, 8 guard fractional bits
    reg signed [71:0] q_wavg;          // EWMA |w| with 8 guard bits
    reg [4:0] q_level;                // 0=v65 compensation, 16=low-activity endpoint
    reg [15:0] q_count, q_anchor;
    reg signed [53:0] acc;
    reg init, first, valid, upper;
    reg [15:0] origin, n, grace, fcnt, sph;
    reg big;                          // v57: HOLD (v62: or CATCH) and |psi| > BIG_PSI selects the large-error output limit BIG_MAX
    reg big2;                         // v59: ... and the rod is moving away from upright (sign w = sign psi): BIG2_MAX
    reg startup76_active;
    reg [11:0] startup76_age;
    reg seed, wneg, pneg, evf, ev_c;  // ev_c: turning point or top crossing (registered in S_MODE)
    reg [2:0] turn_gap79;
    reg missed_apex86, turn_angle86, turn_sample86;
    reg coast_negative86, coast_positive86, coast_region86, coast_ready86;
    reg signed [8:0] swing_duty86;
    reg evu, ein;                     // evu: pump level update pending; ein: |E0-E| inside EI_BAND
    reg eov;                          // v59: E-E0 >= EI_OV (overshoot): a positive integrator is cleared
    reg signed [71:0] ei;             // energy integrator (Q12)
    reg signed [47:0] ufq;            // hold low-pass state (duty Q8)
    reg signed [29:0] hr;             // registered hold_raw
    reg [9:0] hpre;                   // registered boost_pre output
    reg [12:0] hbst;                  // registered scheduled friction coefficient
    reg brake_pos, brake_neg;
    reg [15:0] code_l, enc_l;
    assign arm_encoder_counts = enc_l - origin; // 16-bit modular subtraction across hardware counter wrap
    reg sw1_l, sw2_l, sw1_q;
    reg [1:0] trk_l; reg signed [15:0] xt_l; reg signed [71:0] xt_hi, xt_lo;
    reg [1:0] precision_state; // 0 ordinary, 1 position, 2 trajectory, 3 recovery
    reg [4:0] precision_weight,precision_dwell;
    reg signed [71:0] precision_rate_q8;
    reg signed [71:0] ref76_error,ref76_wanted,ref76_magnitude,ref76_rounded;
    reg signed [71:0] ref76_velocity,ref76_step,ref76_vlo,ref76_vhi,ref76_negative_rate;
    reg signed [71:0] ref76_elo,ref76_ehi;
    reg signed [71:0] tb;             // v61: slow integral of (target - arm) added to the target while tracking
    reg signed [71:0] t76_reference,t76_error,t76_sum,t76_leak,t76_next,t76_magnitude,t76_round,t76_tb;
    wire signed [31:0] integral_error80 = t76_error[31:0];
    wire signed [31:0] terminal_step80 = POSITION80_TERMINAL_GAIN==5 ?
        (integral_error80 <<< 2) + integral_error80 : integral_error80 * POSITION80_TERMINAL_GAIN;
    reg signed [71:0] tbi;            // v70: retain the TRK_ISH fractional integration bits
    localparam signed [71:0] TRACK_FINE_LIMIT = TRK_BMAX * (72'sd1 <<< TRK_ISH);
    // Equal effective integral authority across tasks: trajectory uses 1/4 gain.
    // Its state therefore needs 4x headroom to preserve a position handoff.
    wire signed [71:0] track_limit77 = TRACK_LQI74 && trk_l==2 ? (TRACK_FINE_LIMIT <<< 2) : TRACK_FINE_LIMIT;
    localparam signed [71:0] TRACK_FINE_HALF = 72'sd1 <<< (TRK_ISH-1);
    localparam integer TRACK_LQI74 = TRACKING74_ENABLE && PRECISION73_ENABLE && BALANCE69_ENABLE;
    wire signed [71:0] track_error73 = xh - (TRACK_LQI74 ? 72'sd0 : tb) - x;
    wire signed [71:0] track_step73 = precision_state==2'd1 && !TRACK_LQI74 ? (track_error73 <<< 1) : track_error73;
    wire track_integrate_ok = TRACK_LQI74 && precision_state != 2'd3 && precision_weight != 0 && valid && blind == 0;
    wire signed [71:0] track_fine_next = !TRACK_LQI74 ?
        clip(tbi + track_step73, -track_limit77, track_limit77) :
        (track_integrate_ok ?
         clip(tbi + track_step73, -track_limit77, track_limit77) :
         (tbi - (tbi >>> 4)));
    // Keep the balance69 port expressions explicitly 32-bit signed.  A
    // ternary containing the 72-bit accumulator otherwise widens the whole
    // expression and makes strict Verilog simulators prune the high bits.
    wire signed [31:0] tracking_integral_full_q8 = $signed(tbi[31:0]);
    wire signed [31:0] tracking_integral_half_q8 = $signed(tbi[31:0]) >>> 1;
    reg signed [71:0] xh_old, vr;     // v61: reference velocity feedforward (counts/sample Q8) while tracking
    reg energy_brake, capture_brake;
    reg energy_pending77, energy_rearm77;
    reg [15:0] capture_brake_n;
    reg cap69_extra, ordinary_catch_sampled;
    reg [CAPTURE69_ADDRESS_BITS-1:0] cap69_index;
    reg [31:0] cap69_t_bin,cap69_w_bin,cap69_v_bin,cap69_x_bin;
    reg signed [71:0] cap69_v96,cap69_v104,cap69_psi15,cap69_phase_base,cap69_phase;
    reg b69_start;
    wire b69_commit;
    wire signed [31:0] b69_origin_shift;
    wire b69_done;
    wire signed [8:0] b69_command;
    wire signed [31:0] b69_request_q8;
    // ---------------- temporaries ----------------
    reg [5:0] st;
    reg signed [71:0] am, php, wp, r, sn, cs, psi, xm, xp, g, q, sq, t1, de;
    wire signed [29:0] hold_raw = -($signed(acc) >>> 24);
    reg signed [71:0] xs;
    reg signed [31:0] pump_g, arm_g, xr;
    wire signed [31:0] arm_counts = travel80 >>> 8;
    wire arm_hard_exceeded = (arm_counts > ARM_HARD) || (arm_counts < -ARM_HARD);
    wire arm_catch_room = (arm_counts < CATCH_X) && (arm_counts > -CATCH_X);
    wire arm_pump_outward = (arm_counts > XP) || (arm_counts < -XP);
    // sq is finalized after the cosine product. Gate positive upper-half pump
    // here using that fresh sq; the resonant seed remains independent.
    wire pump69_positive_block = BALANCE69_ENABLE != 0 && ENERGY69_ENABLE != 0 && sq >= 0 && cs < 0;
    wire signed [71:0] pump_candidate = seed ? xs : (pump69_positive_block ? 72'sd0 : t1);
    wire arm_pump_outward_block = arm_pump_outward &&
        ((pump_candidate > 0 && travel80 > 0) || (pump_candidate < 0 && travel80 < 0));
    wire signed [71:0] xcen_new = clip(travel80, -(XCEN_MAX * 256), XCEN_MAX * 256);
    wire centered_pole80 = valid && blind==0 && psi<PRECISION73_EXIT && psi> -PRECISION73_EXIT;
    // A rapid outward fall may reach the loss angle in 80-120 ms. Increase
    // only the existing corrective command; keep its sign and the physical limit.
    reg rescue_positive85, rescue_negative85;
    // Q3 BAM keeps the projected displacement symmetrical without rounding.
    // 32 samples * w_q8 / 256 corresponds to 96 ms at the 3 ms control period.
    wire signed [32:0] pole_bam85={{17{psi[15]}},psi[15:0]};
    wire signed [32:0] pole_rate85={w[31],w[31:0]};
    localparam signed [32:0] RESCUE_EDGE85=LOST_PSI*33'sd8;
    reg signed [32:0] rescue_projection85;
    wire signed [9:0] base_duty85 = {b69_command[8],b69_command};
    wire signed [9:0] boosted_positive85 = base_duty85 + (base_duty85 >>> 2);
    wire signed [9:0] boosted_negative85 = base_duty85 + ((base_duty85 + 10'sd3) >>> 2);
    wire signed [8:0] applied_duty85 =
        rescue_positive85 && b69_command>0 ? (boosted_positive85>240 ? 9'sd240 : boosted_positive85[8:0]) :
        rescue_negative85 && b69_command<0 ? (boosted_negative85< -240 ? -9'sd240 : boosted_negative85[8:0]) :
        b69_command;
    wire signed [31:0] catch_ref80 = $signed(xh[31:0])-guard80;
    // Slow inward approaches may be captured outside the normal 25-degree
    // window when sufficient arm travel and phase margin remain.
    wire slow_inward = w > -24031 && w < 24031 && E >= 7168 && E <= 9011 &&
        ((psi < 0 && w > 0) || (psi > 0 && w < 0));
    wire startup76_turn = STARTUP76_ENABLE != 0 && BALANCE69_ENABLE != 0 &&
        startup76_active && startup76_age < STARTUP76_WINDOW &&
        mag(psi) < STARTUP76_ANGLE && mag(travel80) < 30720;
    wire approach85 = BALANCE69_ENABLE != 0 && CAPTURE_PHASE69_ENABLE != 0 &&
        mag(psi) < CATCH85_ANGLE && mag(travel80) < CATCH85_X_Q8;
    wire eligible_angle = mag(psi) < CATCH_PSI || (slow_inward && (startup76_turn || approach85));
    wire ordinary_catch = eligible_angle && w > -CATCH_W && w < CATCH_W &&
                          E > 8192-CATCH_E && E < 8192+CATCH_E && arm_catch_room &&
                          (BALANCE69_ENABLE == 0 || (valid && blind == 0 &&
                           (CAPTURE_PHASE69_ENABLE == 0 || mag(cap69_phase) < CAPTURE_PHASE69_MAX)));
    wire signed [71:0] cap69_theta = w < 0 ? -psi : psi;
    wire signed [71:0] cap69_omega = mag(w);
    wire signed [71:0] cap69_velocity = w < 0 ? -v : v;
    wire signed [71:0] cap69_position = w < 0 ? -$signed(travel80) : $signed(travel80);
    wire cap69_domain = cap69_theta >= CAP69_THETA_MIN && cap69_theta < CAP69_THETA_MAX &&
                         cap69_omega >= CAP69_OMEGA_MIN && cap69_omega < CAP69_OMEGA_MAX &&
                         cap69_velocity >= CAP69_VELOCITY_MIN && cap69_velocity < CAP69_VELOCITY_MAX &&
                         cap69_position >= CAP69_POSITION_MIN && cap69_position < CAP69_POSITION_MAX &&
                         mag(travel80) < 72'sd51200;
    wire signed [71:0] b69_angle_full = wrap24(am - (72'sd32768 <<< 8));
    wire signed [71:0] b69_arm_full = wrap16($signed({56'd0,enc_l}) - $signed({56'd0,origin})) <<< 16;
    wire signed [71:0] b69_vref_full = trk_l && mode == HOLD ? xh - xh_old : 72'sd0;
    localparam signed [71:0] ORDINARY79_ARM_Q8 = XWALL * 72'sd256;
    // A capture just outside XWALL can still be settled near its reference.
    // Use the ordinary gain there while retaining an absolute arm bound.
    reg signed [31:0] ordinary_ref_error85, normal_inner_step85;
    wire ordinary_arm_window85 = (x<ORDINARY79_ARM_Q8 && x> -ORDINARY79_ARM_Q8) ||
        (x<160*256 && x> -160*256 && ordinary_ref_error85<50*256 && ordinary_ref_error85> -50*256);
    wire b69_enable = BALANCE69_ENABLE != 0 && (mode == CATCH || mode == HOLD) && !capture_brake;
    assign b69_commit = st == S_OUT && BALANCE69_ENABLE != 0;
    assign b69_origin_shift = ARM_REV != 0 && x > ARM_HALF ? ARM_REV*65536 :
                              ARM_REV != 0 && x < -ARM_HALF ? -(ARM_REV*65536) : 32'sd0;
    balance69 #(.COMPENSATE(DISTURB69_ENABLE)) b69(
        .clk(clk),.rst_n(rst_n),.enable(b69_enable),.start(b69_start),
        .commit(b69_commit),.applied_u(u),.origin_shift_q16(b69_origin_shift),
        .psi(psi[15:0]),.w_q8(w[31:0]),.x_q8(x[31:0]),.v_q8(v[31:0]),
        .angle_q8(b69_angle_full[31:0]),.raw_arm_q16(b69_arm_full[31:0]),
        // Position uses the stronger v75 table.  Trajectory uses half the
        // schedule and a further half integral state to damp edge-rich waves
        // while retaining the lower-lag reference filter.
        .trajectory_task(TRACK_LQI74 && precision_state==2'd2),
        .ordinary_hold(TRACK_LQI74 && mode==HOLD && trk_l==0 && valid && blind==0 &&
                       psi<PRECISION73_EXIT && psi> -PRECISION73_EXIT &&
                       ordinary_arm_window85),
        .tracking_weight(TRACK_LQI74 ? (precision_state==2'd1 ? precision_weight :
                                       precision_state==2'd2 ? (precision_weight >>> 1) : 5'd0) : 5'd0),
        .tracking_integral_q8(TRACK_LQI74 ? (precision_state==2'd1 ? tracking_integral_full_q8 :
                                             precision_state==2'd2 ? tracking_integral_half_q8 : 32'sd0) : 32'sd0),
        .reference_q8(xh[31:0]),.reference_velocity_q8(b69_vref_full[31:0]),
        .measurement_valid(valid),.command(b69_command),.done(b69_done),.request_q8(b69_request_q8));
    // Filter only this feedback branch. Full measured v remains the source for
    // protection, SWING, brake compensation and quiet qualification. Risk bypass
    // is immediate, and preloads vf to prevent stale history at re-entry.
    wire vf_active = VF_ENABLE != 0 && mode == HOLD && !trk_l && valid && blind == 0 &&
                     mag(psi) < VF_PSI && mag(psi + (w >>> VF_PRED_SH)) < VF_PSI &&
                     mag(x) < ARM_SOFT * 256;
    wire signed [71:0] vfb = vf_active ? round_fine(vf) : v;
    wire seed_now = E < SEED_ON ? 1'b1 : (E > SEED_OFF ? 1'b0 : seed);
    // xh and xh_old are committed in S_H0. Stage this comparison before
    // S_H8, where the quiet-mode block consumes it alongside duty and velocity.
    reg q_base_ok;
    always @(posedge clk) q_base_ok <= Q_ENABLE != 0 && mode == HOLD && !trk_l && valid && blind == 0 &&
                                         xh == xh_old && mag(x) < ARM_SOFT * 256;
    wire signed [71:0] q_enc_delta = wrap16($signed({56'd0, enc_l}) - $signed({56'd0, q_anchor}));
    wire q_moved = mag(q_enc_delta) > Q_ENC_MAX;
    wire signed [47:0] q_filtered = ufq >>> 8;
    wire q_exit = !q_base_ok || mag(psi) >= Q_EXIT_PSI || mag(w) >= Q_EXIT_W ||
                  mag(psi + (w >>> 5)) >= Q_EXIT_PSI || mag(hr) >= Q_U_EXIT ||
                  mag(q_filtered) >= Q_U_EXIT || mag(v) >= Q_V_EXIT ||
                  ((q_count != 0 || q_level != 0) && q_moved);
    wire q_eligible = q_base_ok && mag(psi) < Q_ENTER_PSI && mag(w) < Q_ENTER_W &&
                      q_wavg < (Q_AVG_W * 256) && mag(v) <= Q_V_ENTER &&
                      mag(hr) <= Q_U_ENTER && mag(q_filtered) <= Q_U_ENTER;

    localparam [5:0]
        S_WAIT=0, S_M0=1, S_M1=2, S_M2=3, S_M3=4, S_COR=5, S_D0=6, S_D1=7,
        S_D2=8, S_D3=9, S_D4=10, S_D5=11, S_MODE=12,
        S_W0=13, S_W1=14, S_W2=15, S_W3=16, S_W4=17, S_W5=18, S_W6=19, S_W7=20,
        S_W8=21, S_W9=22, S_W10=23, S_W11=24, S_W12=25, S_W13=26,
        S_H0=27, S_H1=28, S_H2=29, S_H3=30, S_H4=31, S_H5=32, S_H6=33, S_OUT=34, S_WB=35,
        S_WC=36, S_H7=37, S_H8=38, S_H9=39, S_A0=40, S_A1=41, S_H10=42,
        S_BALWAIT=43,S_CP0=44,S_CP1=45,S_PREC73=46,S_PRATE73=47,S_PREF73=48,
        S_RROUND76=49,S_RSIGN76=50,S_RLIMIT76=51,S_RVELOC76=52,S_RSTEP76=53,S_TERR76=54,S_TADD76=55,S_TCLIP76=56,S_TMAG76=57,S_TROUND76=58,S_TSIGN76=59,S_TERRB76=60,S_ISTEP80=61;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_WAIT; mode <= IDLE; u <= 0; done <= 0;
            init <= 0; first <= 0; valid <= 0; upper <= 0;
            phi <= 0; w <= 0; x <= 0; v <= 0; xh <= 0; xcen <= 0; E <= 0;
            guard80<=0; travel80<=0; goal80<=0; goal_valid80<=0; goal_code80<=0;
            rescue_positive85<=0; rescue_negative85<=0;
            rescue_projection85<=0;
            ordinary_ref_error85<=0; normal_inner_step85<=0;
            xa <= 0; va <= 0; q_wavg <= 0; q_level <= 0; q_count <= 0; q_anchor <= 0;
            vf <= 0;
            origin <= 0; n <= 0; grace <= 0; fcnt <= 0; sph <= 0; seed <= 0; blind <= 0;
            wneg <= 0; pneg <= 0; evf <= 0; ev_c <= 0; ei <= 0; ufq <= 0; big <= 0; big2 <= 0;
            evu <= 0; ein <= 0; eov <= 0; hr <= 0; hpre <= 0; hbst <= 0; de <= 0;
            brake_pos <= 0; brake_neg <= 0;
            psi_bam <= 0; w_q8 <= 0; x_q8 <= 0; energy <= 0;
            code_l <= 0; enc_l <= 0; sw1_l <= 0; sw2_l <= 0; sw1_q <= 0;
            trk_l <= 0; xt_l <= 0; xt_hi <= 0; xt_lo <= 0; tb <= 0; tbi <= 0; xh_old <= 0; vr <= 0;
            precision_state<=0;precision_weight<=0;precision_dwell<=0;precision_rate_q8<=TRK_Q8;ref76_error<=0;ref76_wanted<=0;
            ref76_magnitude<=0;ref76_rounded<=0;ref76_velocity<=0;ref76_step<=0;
            ref76_vlo<=0;ref76_vhi<=0;ref76_negative_rate<=0;ref76_elo<=0;ref76_ehi<=0;
            t76_reference<=0;t76_error<=0;t76_sum<=0;t76_leak<=0;t76_next<=0;t76_magnitude<=0;t76_round<=0;t76_tb<=0;
            ma <= 0; mb <= 0;
            am <= 0; php <= 0; wp <= 0; sn <= 0; cs <= 0; psi <= 0; g <= 0;
            q <= 0; sq <= 0; t1 <= 0; acc <= 0; xs <= 0;
            pump_g <= 0; arm_g <= 0; xr <= 0;
            startup76_active<=0;startup76_age<=0;
            energy_brake<=0;capture_brake<=0;capture_brake_n<=0;
            energy_pending77<=0;energy_rearm77<=0;turn_gap79<=0;
            missed_apex86<=0;turn_angle86<=0;turn_sample86<=0;
            coast_negative86<=0;coast_positive86<=0;coast_region86<=0;coast_ready86<=0;swing_duty86<=0;
            ordinary_catch_sampled<=0;
            cap69_extra<=0;cap69_index<=0;cap69_t_bin<=0;cap69_w_bin<=0;cap69_v_bin<=0;cap69_x_bin<=0;
            cap69_v96<=0;cap69_v104<=0;cap69_psi15<=0;cap69_phase_base<=0;cap69_phase<=0;
            b69_start<=0;
        end else begin
            done <= 0;
            b69_start<=0;
            case (st)
            S_WAIT: if (sample_valid) begin
                code_l <= angle_code; enc_l <= encoder;
                sw1_l <= sw1 && !sw1_q; sw1_q <= sw1; sw2_l <= sw2;
                if (TRACK_LQI74 && mode==HOLD) begin
                    if (trk_l==2 && trk==1) tbi<=tbi>>>2;
                    else if (trk_l==1 && trk==2) tbi<=tbi<<<2;
                end
                case(trk) 2'd1:trk_l<=1;2'd2:trk_l<=2;default:trk_l<=0;endcase
                xt_l <= xt;
                st <= S_M0;
            end
            // ---- angle measurement and gravity prediction ----
            S_M0: begin
                valid <= code_l > CODE_LO && code_l < CODE_HI;
                xt_hi <= ($signed({{56{xt_l[15]}}, xt_l}) <<< 4) + tb + TRK_Q8;
                xt_lo <= ($signed({{56{xt_l[15]}}, xt_l}) <<< 4) + tb - TRK_Q8;
                first <= !init;
                upper <= code_l >= HORZ;
                ma <= code_l >= HORZ ? $signed({20'd0, code_l}) - HORZ : $signed({20'd0, code_l}) - DOWN;
                mb <= code_l >= HORZ ? S2 : S1;
                sn <= sin_q14(phi[23:16]);
                st <= S_M1;
            end
            S_M1: begin
                ma <= GRAV; mb <= sn;
                php <= wrap24(phi + w);
                st <= S_M2;
            end
            S_M2: begin   // product of (code-ref)*S
                am <= wrap24((upper ? (72'sd4194304 - HANGING_PHASE) : (72'sd0 - HANGING_PHASE)) + (prod >>> 2));
                st <= S_M3;
            end
            S_M3: begin   // product GRAV*sin
                wp <= w - (prod >>> 14);
                st <= S_COR;
            end
            S_COR: begin
                if (first) begin
                    phi <= valid ? am : 0; w <= 0; x <= 0; v <= 0;
                    xa <= 0; va <= 0;
                    origin <= enc_l; init <= 1;
                end else begin
                    if (valid) begin
                        r = clip(wrap24(am - php), -CLAMP, CLAMP);
                        phi <= wrap24(php + (r >>> ALPHA_SH));
                        w <= wp + (r >>> BETA_SH);
                        blind <= 0;
                    end else begin
                        phi <= php; w <= wp;
                        if (blind != 8'd255) blind <= blind + 1'b1;
                    end
                    if (ARM_FINE_ENABLE == 0) begin
                        xm = wrap16($signed({56'd0, enc_l}) - $signed({56'd0, origin})) <<< 8;
                        xp = x + v;
                        r  = xm - xp;
                        x <= xp + (((r <<< 1) + r) >>> 2); // alpha = 3/4
                        v <= v + (r >>> ARM_B_SH);         // beta = 1/16 by default
                        xa <= (xp + (((r <<< 1) + r) >>> 2)) <<< 8;
                        va <= (v + (r >>> ARM_B_SH)) <<< 8;
                    end
                end
                st <= ARM_FINE_ENABLE != 0 && !first ? S_A0 : S_D0;
            end
            S_A0: begin
                xm = wrap16($signed({56'd0, enc_l}) - $signed({56'd0, origin})) <<< 16;
                xp = xa + va;
                r = xm - xp;
                xa <= xp + (((r <<< 1) + r) >>> 2);
                va <= va + (r >>> ARM_B_SH);
                st <= S_A1;
            end
            S_A1: begin
                x <= round_fine(xa); v <= round_fine(va);
                st <= S_D0;
            end
            // ---- derived quantities ----
            S_D0: begin
                travel80 <= $signed(x[31:0])-guard80;
                reference_minus_guard85 <= $signed(xh[31:0])-guard80;
                to_measured80 <= user_q8_80-$signed(x[31:0]);
                to_reference80 <= user_q8_80-$signed(xh[31:0])+(TRACK_LQI74 ? 32'sd0 : $signed(tb[31:0]));
                cap69_v96 <= (v <<< 6) + (v <<< 5);
                cs  <= sin_q14(phi[23:16] + 8'd64);
                psi <= wrap16($signed({56'd0, phi[23:8]}) - 72'sd32768);
                ma <= w >>> 6; mb <= w >>> 6;
                st <= S_D1;
            end
            S_D1: begin
                rescue_projection85<=(pole_bam85<<<3)+pole_rate85;
                measured_arc80<=arc80(to_measured80); wave_arc80<=arc80(to_reference80);
                normal_arc80<=arc80(-$signed(xh[31:0]));
                cap69_v104 <= cap69_v96 + (v <<< 3);
                cap69_psi15 <= (psi <<< 4) - psi;
                // The sign of the final pump level is only known in S_WC.
                ma <= w; mb <= (BALANCE69_ENABLE != 0 && ENERGY69_ENABLE != 0) || cs > 0 ? cs : 72'sd0;
                st <= S_D2;
            end
            S_D2: begin   // prod = ws^2
                new_goal80<=$signed(x[31:0])+measured_arc80;
                normal_step80<=slew80(normal_arc80,GLIDE_Q8);
                normal_inner_step85<=slew80(normal_arc80,CENTER80_STEP_Q8);
                // Reference and guard can straddle the rear antipode. Follow
                // the same equivalent home as the reference on NORMAL return.
                guard_home_arc80<=reference_minus_guard85+normal_arc80;
                cap69_phase_base <= w + cap69_v104;
                ma <= prod; mb <= KE;
                st <= S_D3;
            end
            S_D3: begin   // prod = w*cos for v69, w*max(cos,0) for fallback
                turn_angle86 <= mag(psi)>TURN86_MIN_PSI && mag(psi)<TURN86_MAX_PSI;
                coast_region86 <= mag(psi)<COAST86_PSI && mag(travel80)>XP*256 && mag(travel80)<ARM_SOFT*256;
                coast_negative86 <= psi<0 && w>COAST86_MIN_W && travel80>0 && v<0;
                coast_positive86 <= psi>0 && w < -COAST86_MIN_W && travel80<0 && v>0;
                guard_home_step80<=slew80(guard_home_arc80,CENTER80_STEP_Q8);
                cap69_phase <= cap69_phase_base + (cap69_psi15 >>> 1);
                g <= prod >>> 14;
                st <= S_D4;
            end
            S_D4: begin   // prod = ws^2*KE
                E <= (prod >>> 20) + 72'sd4096 - (cs >>> 2);
                st <= BALANCE69_ENABLE != 0 && CAPTURE69_ENABLE != 0 ? S_CP0 : S_D5;
            end
            S_CP0: begin
                cap69_t_bin=(cap69_theta-CAP69_THETA_MIN) >>> CAP69_THETA_SHIFT;
                cap69_w_bin=(cap69_omega-CAP69_OMEGA_MIN) >>> CAP69_OMEGA_SHIFT;
                cap69_v_bin=(cap69_velocity-CAP69_VELOCITY_MIN) >>> CAP69_VELOCITY_SHIFT;
                cap69_x_bin=(cap69_position-CAP69_POSITION_MIN) >>> CAP69_POSITION_SHIFT;
                cap69_index<=(((cap69_t_bin*CAP69_OMEGA_N+cap69_w_bin)*CAP69_VELOCITY_N+cap69_v_bin)*CAP69_POSITION_N+cap69_x_bin);
                st<=S_CP1;
            end
            S_CP1: begin
                cap69_extra<=CAPTURE69_CONFIG_ENABLE != 0 && mode == SWING && valid && blind == 0 && cap69_domain ? CAPTURE69_MAP[cap69_index] : 1'b0;
                st<=S_D5;
            end
            S_D5: begin
                turn_sample86 <= COAST86_ENABLE != 0 && ENERGY69_ENABLE != 0 &&
                    startup76_active && startup76_age<STARTUP76_WINDOW && valid && turn_angle86 &&
                    E>=TURN86_MIN_E && E<TURN86_MAX_E;
                coast_ready86 <= valid && coast_region86 && E>=COAST86_MIN_E;
                // One fabric clock within this sample separates the capture
                // comparisons from the mode, timer and reference update muxes.
                ordinary_catch_sampled <= ordinary_catch;
                st <= S_MODE;
            end
            // ---- mode machine ----
            S_MODE: begin
                if (sw2_l || mode != SWING || startup76_age >= STARTUP76_WINDOW) startup76_active<=0;
                else if(startup76_active) startup76_age<=startup76_age+1'b1;
                psi_bam <= psi[15:0]; w_q8 <= w[31:0]; energy <= E[31:0];
                ev_c <= ((w < 0) != wneg) || (((psi < 0) != pneg) && (mag(psi) < LATCH_PSI));
                de <= E0 - E;
                if (sw2_l) mode <= IDLE;
                else if (mode == IDLE) begin
                    if (sw1_l) begin
                        startup76_active<=STARTUP76_ENABLE != 0 && BALANCE69_ENABLE != 0;
                        startup76_age<=STARTUP76_ENABLE != 0 && BALANCE69_ENABLE != 0 ? 1 : 0;
                        mode <= SWING; origin <= enc_l; x <= 0; v <= 0; xcen <= 0;
                        guard80<=0; travel80<=0;
                        xa <= 0; va <= 0;
                        seed <= 1; sph <= 0; grace <= 0; evf <= 1; ei <= EI0;
                    end
                end else if (mode == FAULT) begin
                    if (ARM_REV!=0 && travel80>ARM_HALF) guard80<=guard80+ARM_REV_Q8;
                    else if (ARM_REV!=0 && travel80<=-ARM_HALF) guard80<=guard80-ARM_REV_Q8;
                    else if (fcnt >= FAULT_N && E < QUIET_E && blind == 0 && v<=64 && v>=-64) begin
                        mode <= SWING; xcen <= xcen_new;
                        seed <= E < SEED_ON; sph <= 0; grace <= GRACE_N; evf <= 1; ei <= EI0;
                    end
                end else begin
                    if ((arm_hard_exceeded && grace == 0) || blind > BLIND_MAX) begin
                        mode <= FAULT; fcnt <= 0;
                    end else if (mode == SWING) begin
                        if (ordinary_catch_sampled || (BALANCE69_ENABLE != 0 && CAPTURE69_ENABLE != 0 && cap69_extra)) begin
                            mode <= CATCH; n <= 0; xh <= x; ufq <= 0;
                            capture_brake<=BALANCE69_ENABLE != 0 && CAPTURE69_ENABLE != 0 && cap69_extra && !ordinary_catch_sampled;
                            capture_brake_n<=0;
                        end
                    end else if (mag(psi) > LOST_PSI) begin
                        mode <= SWING; xcen <= xcen_new; seed <= 0; sph <= 0; evf <= 1; ei <= EI0;
                    end else if (mode == CATCH && n >= CATCH_N) mode <= HOLD;
                end
                st <= S_W0;
            end
            // ---- SWING: energy pump + arm spring ----
            S_W0: begin
                if (mode==HOLD && trk_l==1) begin
                    if (!goal_valid80 || xt_l!=goal_code80) goal80<=new_goal80;
                    goal_code80<=xt_l; goal_valid80<=1;
                end else begin goal_valid80<=0; goal80<=0; end
                energy_rearm77<=0;
                if(mode!=SWING) turn_gap79<=0;
                if(mode!=SWING || evf) missed_apex86<=0;
                else if(turn_sample86 && ((w<0)!=wneg) && ((w<0)==(psi<0)) && turn_gap79==0)
                    missed_apex86<=1;
                if(mode!=SWING || BALANCE69_ENABLE==0 || ENERGY69_ENABLE==0) energy_pending77<=0;
                if(mode != SWING) startup76_active<=0;
                x_q8 <= x[31:0];
                if(mode!=HOLD || trk_l==0 || PRECISION73_ENABLE==0 || BALANCE69_ENABLE==0) begin
                    precision_state<=0;precision_weight<=0;precision_dwell<=0;precision_rate_q8<=TRK_Q8;ref76_error<=0;ref76_wanted<=0;
                end
                if(BALANCE69_ENABLE != 0) begin
                    if(mode != CATCH) capture_brake<=0;
                    if(mode != SWING) energy_brake<=0;
                    else if(ENERGY69_ENABLE != 0) begin
                        if(energy_brake && !valid && ((w<0)!=wneg) && E<E0-410) energy_pending77<=1;
                        if(valid || !energy_brake) energy_pending77<=0;
                        if(valid && energy_brake && energy_pending77 && E<E0-410) energy_rearm77<=1;
                        if(valid && mag(psi)<CATCH_PSI && E>E0+819) energy_brake<=1;
                        // wneg still contains the preceding sample here.
                        if(valid && ((mag(psi)<CATCH_PSI && E<=E0+205) ||
                                     ((((w<0)!=wneg) || energy_pending77) && E<E0-410))) energy_brake<=0;
                    end
                end
                if (vf_active) vf <= vf + (((v <<< 8) - vf) >>> VF_SH);
                else vf <= v <<< 8;
                q_wavg <= q_wavg + (((mag(w) <<< 8) - q_wavg) >>> Q_AVG_SH);
                if (mode != HOLD) begin q_level <= 0; q_count <= 0; q_anchor <= enc_l; end
                if (mode == SWING) begin
                    seed <= seed_now;
                    wneg <= w < 0; pneg <= psi < 0;
                    if(evf) turn_gap79<=0;
                    else if(((w<0)!=wneg) && turn_gap79==0) turn_gap79<=3'd6;
                    else if(turn_gap79!=0) turn_gap79<=turn_gap79-1'b1;
                    // Suppress just the repeated positive I increment. Top passes,
                    // P, overshoot resets and braking still use every native event.
                    ein <= mag(de)<EI_BAND && !(BALANCE69_ENABLE!=0 && ENERGY69_ENABLE!=0 &&
                        de>0 && !evf && turn_gap79!=0 && ((w<0)!=wneg) &&
                        !(((psi<0)!=pneg) && mag(psi)<LATCH_PSI));
                    eov <= de <= -EI_OV;
                    ma <= de; mb <= KP;                           // proportional part
                    st <= S_W1;
                end else if (mode == CATCH || mode == HOLD) st <= S_PREC73;
                else begin u <= 0; st <= S_TERR76; end
            end
            S_W1: begin ma <= de; mb <= KI; st <= S_W2; end
            S_W2: begin   // prod = (E0-E)*KP
                t1 <= prod >>> 12;
                ma <= g; mb <= RWS;
                st <= S_WB;
            end
            S_WB: begin   // prod = (E0-E)*KI; update the pump level only at events
                if ((ev_c || evf) && eov && EI_RST != 0 && ei > 0) ei <= 0;   // v59: overshoot reset first
                else if ((ev_c || evf) && ein) ei <= clip(ei + (prod >>> 12), -EI_MAX, EI_MAX);
                evu <= ev_c || evf;
                evf <= 0;
                ma <= SEED_U; mb <= sin_q14(sph[15:8]);
                st <= S_WC;
            end
            S_WC: begin   // prod = g*RWS (ma/mb hold, so SEED_U*sin is still in S_W3/S_W4)
                q <= clip(prod >>> 16, -72'sd4096, 72'sd4096);
                if(BALANCE69_ENABLE != 0 && ENERGY69_ENABLE != 0 && energy_brake) begin
                    ei<=0;
                    sq<=de<0 ? clip(de,-72'sd4096,72'sd4096) : 72'sd0;
                end else if (evu || energy_rearm77) sq <= clip(t1 + ei, -SQ_NEG, 72'sd4096);   // <0 removes energy
                st <= S_W3;
            end
            S_W3: begin
                ma <= PA; mb <= sq;
                st <= S_W4;
            end
            S_W4: begin   // prod = SEED_U*sin
                xs <= prod >>> 14;
                ma <= KVS; mb <= v;
                st <= S_W5;
            end
            S_W5: begin   // prod = PA*sq
                ma <= prod >>> 12; mb <= q;
                st <= S_W6;
            end
            S_W6: begin   // prod = KVS*v
                acc <= prod54;
                ma <= KXS; mb <= travel80 - xcen;
                st <= S_W7;
            end
            S_W7: begin   // prod = (PA*sq>>12)*q
                t1 <= prod >>> 12;
                st <= S_W8;
            end
            S_W8: begin   // prod = KXS*(x-xcen)
                acc <= acc - prod54;
                pump_g <= arm_pump_outward_block ? 32'sd0 : $signed(pump_candidate[31:0]);
                arm_g <= $signed((acc - prod54) >>> 16);
                st <= S_W9;
            end
            S_W9: begin
                xr = pump_g + arm_g;
                if (xr >= 2) xr = xr + DZP;
                else if (xr <= -2) xr = xr - DZN;
                swing_duty86 <= clip({{40{xr[31]}}, xr}, -SWING_MAX, SWING_MAX);
                sph <= sph + DPH;
                st <= S_W10;
            end
            S_W10: begin
                // Divide the limited signed duty toward zero in both directions.
                if (missed_apex86 && !seed && coast_ready86 &&
                    ((coast_negative86 && swing_duty86<0) || (coast_positive86 && swing_duty86>0)))
                    u <= swing_duty86 / 2;
                else u <= swing_duty86;
                st <= S_TERR76;
            end
            // Task-specific reference/integral management; observer and safety owner unchanged.
            S_PREC73:begin
                if(BALANCE69_ENABLE==0 || PRECISION73_ENABLE==0 || mode!=HOLD || trk_l==0) begin
                    precision_state<=0;precision_weight<=0;precision_dwell<=0;
                end else if(!valid || blind!=0 || mag(psi)>=PRECISION73_ENTER) begin
                    precision_state<=3;precision_weight<=0;precision_dwell<=0;
                end else if(precision_state==3) begin
                    if(mag(psi)<PRECISION73_EXIT) begin
                        if(precision_dwell>=PRECISION73_DWELL-1) begin
                            precision_state<=trk_l;precision_weight<=1;precision_dwell<=0;
                        end else precision_dwell<=precision_dwell+1'b1;
                    end else precision_dwell<=0;
                end else begin
                    precision_state<=trk_l;precision_dwell<=0;
                    if(precision_weight<16)precision_weight<=precision_weight+1'b1;
                end
                st<=S_PRATE73;
            end
            S_PRATE73:begin
                if(trk_l==1) ref76_error<=$signed(goal80)-xh+(TRACK_LQI74 ? 72'sd0 : tb);
                else ref76_error<=$signed(wave_arc80);
                ref76_vlo<=vr-72'sd2;ref76_vhi<=vr+72'sd2;
                precision_rate_q8<=TRK_Q8+$signed({1'b0,precision_weight})*((TRACK_LQI74 && precision_state==2) ? PRECISION74_TRAJECTORY_STEP_Q8 : PRECISION73_STEP_Q8);
                st<=S_PREF73;
            end
            S_PREF73:begin
                ref76_magnitude<=ref76_error<0 ? -ref76_error : ref76_error;
                ref76_negative_rate<=-precision_rate_q8;
                ref76_elo<=ref76_error<0 ? ref76_error : 72'sd0;
                ref76_ehi<=ref76_error>0 ? ref76_error : 72'sd0;
                xt_hi<=precision_rate_q8;
                xt_lo<=-precision_rate_q8;
                st<=S_RROUND76;
            end
            // Register every carry/comparison stage; no control-sample delay.
            S_RROUND76:begin ref76_rounded<=(ref76_magnitude+((72'sd1<<POSITION77_DECEL_SHIFT)-72'sd1))>>>POSITION77_DECEL_SHIFT;st<=S_RSIGN76;end
            S_RSIGN76:begin ref76_wanted<=ref76_error<0 ? -ref76_rounded : ref76_rounded;st<=S_RLIMIT76;end
            S_RLIMIT76:begin ref76_wanted<=clip(ref76_wanted,ref76_negative_rate < -POSITION77_RATE_Q8 ? -POSITION77_RATE_Q8 : ref76_negative_rate,precision_rate_q8 > POSITION77_RATE_Q8 ? POSITION77_RATE_Q8 : precision_rate_q8);st<=S_RVELOC76;end
            S_RVELOC76:begin ref76_velocity<=clip(ref76_wanted,ref76_vlo,ref76_vhi);st<=S_RSTEP76;end
            S_RSTEP76:begin ref76_step<=clip(ref76_velocity,ref76_elo,ref76_ehi);st<=S_H0;end
            // ---- CATCH / HOLD: 4-state feedback with arm position ----
            S_H0: begin
                rescue_positive85<=mode==HOLD && n>=CATCH_N+HOLD85_RESCUE_DWELL && trk_l==0 && valid && blind==0 &&
                                   psi>=HOLD85_DIVERGE_PSI && w>=HOLD85_DIVERGE_W && rescue_projection85<RESCUE_EDGE85;
                rescue_negative85<=mode==HOLD && n>=CATCH_N+HOLD85_RESCUE_DWELL && trk_l==0 && valid && blind==0 &&
                                   psi<=-HOLD85_DIVERGE_PSI && w<=-HOLD85_DIVERGE_W && rescue_projection85> -RESCUE_EDGE85;
                brake_pos <= mode == HOLD && mag(psi) < BC_PSI && v > BC_V;
                brake_neg <= mode == HOLD && mag(psi) < BC_PSI && v < -BC_V;
                // v61: with trk the HOLD reference ramps to xt at TRK_Q8 per sample; otherwise the v60 wall glide
                xh_old <= xh;
                if (trk_l && mode == HOLD) begin
                    if(TRACKING74_ENABLE && trk_l==1) xh<=xh+ref76_step;
                    else begin
                        if (ref76_error < xt_lo) xh <= xh - precision_rate_q8;
                        else if (ref76_error > xt_hi) xh <= xh + precision_rate_q8;
                        else xh <= xh + ref76_error;
                    end
                end
                else if (mode==HOLD) begin
                    if (normal_arc80 > XWALL * 256 || normal_arc80 < -(XWALL * 256))
                        xh<=xh+$signed(normal_step80);
                    else if (centered_pole80 && w<12016 && w> -12016)
                        xh<=xh+$signed(normal_inner_step85);
                end else if (catch_ref80 > XWALL * 256) xh <= xh - GLIDE_Q8;
                else if (catch_ref80 < -(XWALL * 256)) xh <= xh + GLIDE_Q8;
                ma <= mode == CATCH ? KA_C : KA_H; mb <= psi <<< 8;
                // v62: CATCH_BIG = 1 lets CATCH use the same large-error limits (hardware: every lost catch sat at +-CATCH_MAX)
                big <= (mode == HOLD || (CATCH_BIG != 0 && mode == CATCH)) && ((psi > BIG_PSI) || (psi < -BIG_PSI));
                big2 <= (mode == HOLD || (CATCH_BIG != 0 && mode == CATCH)) && ((psi > BIG_PSI && !w[71]) || (psi < -BIG_PSI && w[71]));
                st <= S_H1;
            end
            S_H1: begin
                ordinary_ref_error85<=$signed(x[31:0])-$signed(xh[31:0]);
                vr <= (trk_l && mode == HOLD) ? xh - xh_old : 72'sd0;
                if(BALANCE69_ENABLE != 0) begin
                    q_level<=0;q_count<=0;q_anchor<=enc_l;
                    if(capture_brake && mag(w)>CAPTURE69_STOP_W && capture_brake_n<CAPTURE69_MAX_N) begin
                        capture_brake_n<=capture_brake_n+1'b1;
                        u<=w<0 ? -9'sd240 : 9'sd240;
                        ufq<=w<0 ? -48'sd61440 : 48'sd61440;
                        hr<=$signed(b69_request_q8)>>>8;
                        st <= S_TERR76;
                    end else begin capture_brake<=0;b69_start<=1;st<=S_BALWAIT;end
                end else begin ma <= mode == CATCH ? KW_C : KW_H; mb <= w; st <= S_H2;end
            end
            S_BALWAIT: if(b69_done) begin
                u<=applied_duty85;hr<=$signed(b69_request_q8)>>>8;
                ufq<=$signed({{39{applied_duty85[8]}},applied_duty85})<<<8;
                st <= S_TERR76;
            end
            S_H2: begin acc <= prod54; ma <= mode == CATCH ? KX_C : KX_H; mb <= x - xh; st <= S_H3; end
            // S_H3 is reachable only in the legacy branch. Static gating prevents
            // an unused vfb/vr subtractor timing cone in the default balance69 build.
            S_H3: begin acc <= acc + prod54; ma <= mode == CATCH ? KV_C : KV_H; mb <= BALANCE69_ENABLE==0 ? (vfb - vr) : 72'sd0; st <= S_H4; end
            S_H4: begin acc <= acc + prod54; st <= S_H5; end
            S_H5: begin
                acc <= acc + prod54;
                st <= S_H6;
            end
            // hold output pipeline: one carry chain per clock
            S_H6: begin hr <= hold_raw; st <= S_H7; end
            S_H7: begin
                ufq <= ufq + (($signed({{18{hr[29]}}, hr}) <<< 8) - ufq >>> HFSH);
                st <= S_H8;
            end
            S_H8: begin
                hpre <= boost_pre(ufq[37:8], big2 ? BIG2_MAX : big ? BIG_MAX : mode == CATCH ? CATCH_MAX : HOLD_MAX);
                // Decide before S_H9 so hard risk restores the original boost
                // in this very sample, independent of EWMA qualification.
                if (q_exit) begin
                    q_level <= 0; q_count <= 0; q_anchor <= enc_l;
                end else if (q_level != 0) begin
                    if (q_eligible && q_level < 16) q_level <= q_level + 1'b1;
                end else if (q_eligible) begin
                    if (q_count == 0) q_anchor <= enc_l;
                    if (q_count >= Q_ENTER_N - 1) begin q_count <= Q_ENTER_N; q_level <= 1; end
                    else q_count <= q_count + 1'b1;
                end else begin q_count <= 0; q_anchor <= enc_l; end
                st <= S_H9;
            end
            S_H9: begin
                hbst <= boost_coeff(hpre[9], brake_pos, brake_neg, q_level);
                st <= S_H10;
            end
            S_H10: begin
                u <= boost_apply(hpre, big2 ? BIG2_MAX : big ? BIG_MAX : mode == CATCH ? CATCH_MAX : HOLD_MAX, hbst);
                st <= S_TERR76;
            end
            // One arithmetic/comparison stage per clock. S_OUT remains the
            // actual output/history commit point; no extra control-sample lag.
            S_TERR76:begin
                guard_error80<=$signed(xh[31:0])-guard80;
                terminal_distance80<=goal80-$signed(xh[31:0]);
                t76_reference<=xh-(TRACK_LQI74 ? 72'sd0 : tb);st<=S_TERRB76;
            end
            S_TERRB76:begin
                guard_step80<=trk_l!=0 ? slew80(guard_error80,32'sd128) : guard_home_step80;
                terminal80<=TRACK_LQI74 && precision_state==1 &&
                            terminal_distance80>=-512 && terminal_distance80<=512;
                t76_error<=t76_reference-x;st<=S_ISTEP80;
            end
            S_ISTEP80:begin
                // Only the increment changes. The stored integral retains its
                // units across task handovers and keeps the same anti-windup limit.
                integral_step80<=terminal80 ? terminal_step80 :
                    ((precision_state==2 && TRACK_LQI74) || (precision_state==1 && !TRACK_LQI74)
                     ? integral_error80<<<1 : integral_error80);
                st<=S_TADD76;
            end
            S_TADD76:begin
                if(mode==IDLE) guard_next80<=0;
                else if(mode==HOLD && centered_pole80) guard_next80<=guard80+guard_step80;
                else guard_next80<=guard80;
                t76_sum<=tbi+$signed(integral_step80);
                t76_leak<=tbi-(tbi>>>4);st<=S_TCLIP76;
            end
            S_TCLIP76:begin t76_next<=(!TRACK_LQI74 || track_integrate_ok) ? clip(t76_sum,-track_limit77,track_limit77) : t76_leak;st<=S_TMAG76;end
            S_TMAG76:begin t76_magnitude<=t76_next<0 ? -t76_next : t76_next;st<=S_TROUND76;end
            S_TROUND76:begin t76_round<=(t76_magnitude+TRACK_FINE_HALF)>>>TRK_ISH;st<=S_TSIGN76;end
            S_TSIGN76:begin t76_tb<=t76_next<0 ? -t76_round : t76_round;st<=S_OUT;end
            S_OUT: begin
                if (n != 16'hffff) n <= n + 1'b1;
                if (!(trk_l && mode == HOLD)) begin tb <= 0; tbi <= 0; end
                else if (BALANCE69_ENABLE != 0 && TRACK_RAMP70_CONFIG_ENABLE != 0) begin
                    tbi <= t76_next;
                    tb <= t76_tb;
                end else begin
                    tb <= clip(tb + ((($signed({{56{xt_l[15]}}, xt_l}) <<< 4) - x) >>> TRK_ISH), -TRK_BMAX, TRK_BMAX);
                    tbi <= 0;
                end
                // v61: shortest-path arm: keep the arm estimate within half a turn of the origin by moving the
                // origin one revolution (ARM_REV counts); x - xh / x - xcen then never span whole turns.
                // v62: the hold reference moves with the origin (a re-origin inside the post-FAULT grace window, where
                // the arm limit is not checked, would otherwise leave x - xh a whole turn off)
                guard80<=guard_next80;
                if (ARM_REV != 0 && x > ARM_HALF) begin
                    x <= x - ARM_REV_Q8; xa <= xa - (ARM_REV_Q8 <<< 8);
                    xh <= xh - ARM_REV_Q8; origin <= origin + ARM_REV;
                    x_q8 <= x-ARM_REV_Q8;
                    if(mode!=IDLE) guard80<=guard_next80-ARM_REV_Q8;
                    if(goal_valid80) goal80<=goal80-ARM_REV_Q8;
                end else if (ARM_REV != 0 && x < -ARM_HALF) begin
                    x <= x + ARM_REV_Q8; xa <= xa + (ARM_REV_Q8 <<< 8);
                    xh <= xh + ARM_REV_Q8; origin <= origin - ARM_REV;
                    x_q8 <= x+ARM_REV_Q8;
                    if(mode!=IDLE) guard80<=guard_next80+ARM_REV_Q8;
                    if(goal_valid80) goal80<=goal80+ARM_REV_Q8;
                end
                if (mode == FAULT && fcnt != 16'hffff) fcnt <= fcnt + 1'b1;
                if (grace != 0) grace <= grace - 1'b1;
                done <= 1;
                st <= S_WAIT;
            end
            default: st <= S_WAIT;
            endcase
        end
    end
endmodule
