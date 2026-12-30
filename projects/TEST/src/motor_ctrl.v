module motor_ctrl #(
    parameter FULL_DUTY_VALUE = 0,
    parameter COAST_ENABLE = 0,
    parameter CONTINUOUS_FULL_SCALE = 0,
    parameter PIPELINE_COMMANDS = 0
)(

    input				clk_50m 	,	//时钟输入
    input				rst_n   	,	//复位输入
		
    // Motor A Control Command
    input       [1:0]   motor_a_sel ,   // A Motor Mode Selection：00:stop 01:CW 10:CCW 11:Short brake
    input       [7:0]   duty_out	,   // Duty ratio = duty_out * 20 / 5400
    input               coast_request,
    
    // TB6612FNG Hardware Output Pin
    output	reg			ain1        ,
    output	reg			ain2        ,	
    output              pwm       ,
    output              sample_tick

    );
	
//==================== PWM Carrier Generation ====================
// 50MHz / 5400 = 9.259kHz
reg [12:0] pwm_cnt;
localparam	PWM_PERIOD = 13'd5400;
reg [1:0] active_mode;
reg [12:0] active_compare;
reg active_coast;
reg [12:0] sample_phase;
wire requested_run = motor_a_sel == 2'b01 || motor_a_sel == 2'b10;
wire requested_coast = COAST_ENABLE != 0 && coast_request && motor_a_sel == 2'b00;
reg [7:0] command_duty;
reg [1:0] command_mode;
reg command_run, command_coast;
wire [7:0] curve_duty = PIPELINE_COMMANDS ? command_duty : duty_out;
// Keep the measured low-duty mapping. Blend the upper 10% of the240-unit
// range into full PWM instead of jumping from88% to100% at its last code.
wire [12:0] requested_compare = CONTINUOUS_FULL_SCALE && FULL_DUTY_VALUE == 240 && curve_duty >= 216 ?
    (curve_duty >= 240 ? PWM_PERIOD : 13'd4320 + (curve_duty - 8'd216) * 13'd45) :
    FULL_DUTY_VALUE != 0 && curve_duty == FULL_DUTY_VALUE ? PWM_PERIOD : curve_duty * 13'd20;
wire [12:0] requested_sample_phase = !requested_run ? PWM_PERIOD / 2 :
    requested_compare >= PWM_PERIOD / 2 ? requested_compare >> 1 :
    (PWM_PERIOD + requested_compare) >> 1;
reg [1:0] queued_mode;
reg [12:0] queued_compare;
reg queued_run, queued_coast;
wire [1:0] carrier_mode = PIPELINE_COMMANDS ? queued_mode : motor_a_sel;
wire [12:0] carrier_compare = PIPELINE_COMMANDS ? queued_compare : requested_compare;
wire [12:0] queued_sample_phase = !queued_run ? PWM_PERIOD / 2 :
    queued_compare >= PWM_PERIOD / 2 ? queued_compare >> 1 :
    (PWM_PERIOD + queued_compare) >> 1;
wire [12:0] carrier_sample_phase = PIPELINE_COMMANDS ? queued_sample_phase : requested_sample_phase;
wire carrier_run = PIPELINE_COMMANDS ? queued_run : requested_run;
wire carrier_coast = PIPELINE_COMMANDS ? queued_coast : requested_coast;

// Isolate the command mux before upper-range PWM arithmetic. Keep direction,
// coast and duty aligned through both stages; live STOP/reset bypass them.
always @(posedge clk_50m or negedge rst_n) begin
    if (!rst_n) begin
        command_duty <= 0;
        command_mode <= 0;
        command_run <= 0;
        command_coast <= 0;
        queued_mode <= 0;
        queued_compare <= 0;
        queued_run <= 0;
        queued_coast <= 0;
    end else begin
        command_duty <= duty_out;
        command_mode <= motor_a_sel;
        command_run <= requested_run;
        command_coast <= requested_coast;
        queued_mode <= PIPELINE_COMMANDS ? command_mode : motor_a_sel;
        queued_compare <= requested_compare;
        queued_run <= PIPELINE_COMMANDS ? command_run : requested_run;
        queued_coast <= PIPELINE_COMMANDS ? command_coast : requested_coast;
    end
end

always @(posedge clk_50m or negedge rst_n) begin
    if(!rst_n) begin
        pwm_cnt <= 'd0;
        active_mode <= 2'b00;
        active_compare <= 0;
        active_coast <= 0;
        sample_phase <= PWM_PERIOD / 2;
    end else begin
        if(pwm_cnt >= PWM_PERIOD - 1'b1)
            pwm_cnt <= 'd0;
        else
            pwm_cnt <= pwm_cnt + 'd1;

        // Update direction and duty together; never start a partial PWM pulse.
        if (!requested_run && !requested_coast) begin
            active_mode <= 2'b00;
            active_compare <= 0;
            active_coast <= 0;
        end else if (pwm_cnt == PWM_PERIOD - 1'b1) begin
            active_mode <= carrier_mode;
            active_compare <= carrier_run ? carrier_compare : 13'd0;
            active_coast <= carrier_coast;
        end
        // Keep one sampling phase for the entire carrier period, even if an
        // immediate STOP changes the electrical outputs in the middle of it.
        if (pwm_cnt == PWM_PERIOD - 1'b1)
            sample_phase <= carrier_sample_phase;
    end
end

//==================== Motor A Directional Logic ====================
always @* begin
    ain1 = 1'b0;
    ain2 = 1'b0;
    if (rst_n) begin
        if (motor_a_sel == 2'b11) begin
            ain1 = 1'b1;
            ain2 = 1'b1;
        end else if (requested_run) begin
            case(active_mode)
                2'b01 : begin ain1 = 1'b1; ain2 = 1'b0; end
                2'b10 : begin ain1 = 1'b0; ain2 = 1'b1; end
                default: begin end
            endcase
        end
    end
end

// TB6612FNG datasheet (2014-10-01), p4: 00/PWM1 is high-Z Stop;
// 11/PWMH or L is short brake. Legacy stop/reset remains 00/PWM0.
// A system STOP must clear coast_request as well as motor_a_sel.
assign pwm = rst_n && ((COAST_ENABLE != 0 && motor_a_sel == 2'b11) ||
             (requested_coast && active_coast) ||
             (requested_run && !active_coast &&
              (active_mode == 2'b01 || active_mode == 2'b10) &&
              pwm_cnt < active_compare));

// Midpoint of the longest stable high or low PWM interval. At full duty the
// on-window midpoint remains valid; no nonexistent off-window is assumed.
assign sample_tick = rst_n && pwm_cnt == sample_phase;

endmodule

