`timescale 1ns/1ps
// Six-state augmented observer + input-increment optimal feedback.
// Histories contain ACTUAL physical commands, including saturation/braking.
// Three samples are retained: h0 acted on the interval just measured;
// h1/h2 remain pending at a two-sample actuator delay. No UART/JTAG logic.
module balance69 #(parameter COMPENSATE=1)(
    input clk,input rst_n,input enable,input start,input commit,
    input signed [8:0] applied_u,
    input signed [31:0] origin_shift_q16,
    input signed [15:0] psi,
    input signed [31:0] w_q8,x_q8,v_q8,angle_q8,raw_arm_q16,
    input signed [31:0] reference_q8,reference_velocity_q8,
    input measurement_valid,
    input [4:0] tracking_weight,
    input trajectory_task,
    input ordinary_hold,
    input signed [31:0] tracking_integral_q8,
    output reg signed [8:0] command,
    output reg done,
    output reg signed [31:0] request_q8
);
`include "balance69_coeffs.vh"
`include "gain72_coeffs.vh"
`include "tracking74_coeffs.vh"
`include "tracking76_coeffs.vh"
`include "ordinary79_coeffs.vh"
    reg signed [35:0] z0,z1,z2,z3,z4,z5;
    reg signed [71:0] p0,p1,p2,p3,p4,p5;
    reg signed [16:0] h0,h1,h2,sh0,sh1,sh2;
    reg signed [35:0] angle_l,arm_l,ref_l,vr_l,tracking_integral_l;
    reg [4:0] tracking_weight_l;
    reg trajectory_task_l,ordinary_hold_l;
    reg valid_l,initialized;
    reg signed [35:0] er0,er1,load_q8;
    reg signed [35:0] reference_input_q8;
    reg signed [71:0] acc,du,virtual_q8,temp;
    reg signed [71:0] schedule_du_strong;
    reg signed [71:0] schedule_delta,schedule_numerator;
    reg [4:0] schedule_weight;
    reg schedule_weak, schedule_pass;
    // Compare signed psi directly, avoiding abs(-32768) overflow.
    wire schedule_enter = psi >= SCHEDULE72_ENTER || psi <= -SCHEDULE72_ENTER;
    wire schedule_exit = psi < SCHEDULE72_EXIT && psi > -SCHEDULE72_EXIT;
    wire schedule_wanted = schedule_enter ? 1'b1 : schedule_exit ? 1'b0 : schedule_weak;
    reg signed [35:0] ma,mb;
    reg signed [71:0] product;
    always @(posedge clk) product <= ma * mb;
    reg [4:0] state;
    reg [2:0] row,col;
    localparam WAIT=0,P_ISSUE=1,P_WAIT=2,P_ACC=3,C_ERROR=4,C_ISSUE=5,C_WAIT=6,C_ACC=7,
               LOAD=8,K_INIT=9,K_ISSUE=10,K_WAIT=11,K_ACC=12,LIMIT=13,ROUND=14,INIT_WAIT=15,
               REF_ISSUE=16,REF_WAIT=17,REF_ACC=18,
               BLEND_INIT=19,BLEND_ADD=20,BLEND_DONE=21;
    function signed [71:0] clipped;
        input signed [71:0] value,lo,hi;
        clipped=value<lo ? lo : value>hi ? hi : value;
    endfunction
    function signed [35:0] state_clip;
        input signed [71:0] value;
        state_clip=clipped(value,-72'sd17179869183,72'sd17179869183);
    endfunction
    function signed [71:0] rounded8;
        input signed [71:0] value;
        rounded8=value<0 ? -(((-value)+72'sd128)>>>8) : ((value+72'sd128)>>>8);
    endfunction
    // Each K MAC is scaled separately before blending. Five registered
    // shift/add steps avoid a long combinational carry chain and retain exact
    // signed arithmetic. There is no second multiplier or command slew limit.
    function signed [35:0] z_at;
        input [2:0] index;
        case(index)
            0:z_at=z0;1:z_at=z1;2:z_at=z2;3:z_at=z3;4:z_at=z4;default:z_at=z5;
        endcase
    endfunction
    function signed [71:0] p_at;
        input [2:0] index;
        case(index)
            0:p_at=p0;1:p_at=p1;2:p_at=p2;3:p_at=p3;4:p_at=p4;default:p_at=p5;
        endcase
    endfunction
    function signed [35:0] control_at;
        input [2:0] index;
        case(index)
            0:control_at=z0;
            1:control_at=z1;
            2:control_at=z2-(ref_l<<<8);
            3:control_at=z3-(vr_l<<<8);
            4:control_at=$signed(sh1)+load_q8-reference_input_q8;
            5,6:control_at=$signed(sh2)+load_q8-reference_input_q8;
            default:control_at=tracking_integral_l;
        endcase
    endfunction
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            state<=WAIT;command<=0;done<=0;request_q8<=0;initialized<=0;
            z0<=0;z1<=0;z2<=0;z3<=0;z4<=0;z5<=0;
            p0<=0;p1<=0;p2<=0;p3<=0;p4<=0;p5<=0;
            h0<=0;h1<=0;h2<=0;sh0<=0;sh1<=0;sh2<=0;
            angle_l<=0;arm_l<=0;ref_l<=0;vr_l<=0;valid_l<=0;tracking_integral_l<=0;tracking_weight_l<=0;trajectory_task_l<=0;
            ordinary_hold_l<=0;
            er0<=0;er1<=0;load_q8<=0;reference_input_q8<=0;acc<=0;du<=0;virtual_q8<=0;ma<=0;mb<=0;row<=0;col<=0;
            schedule_weight<=0;schedule_weak<=0;schedule_pass<=0;schedule_du_strong<=0;
            schedule_delta<=0;schedule_numerator<=0;
        end else begin
            done<=0;
            if(!enable) begin initialized<=0;schedule_weight<=0;schedule_weak<=0;tracking_integral_l<=0;tracking_weight_l<=0;trajectory_task_l<=0;ordinary_hold_l<=0;end
            if(commit) begin
                h0<=h1;h1<=h2;h2<={applied_u,8'd0};
                if(origin_shift_q16!=0) z2<=z2-$signed(origin_shift_q16);
            end
            case(state)
            WAIT:if(start && enable) begin
                if(SCHEDULE72_ENABLE) begin
                    schedule_weak<=schedule_wanted;
                    if(schedule_wanted) begin if(schedule_weight<16)schedule_weight<=schedule_weight+1'b1;end
                    else begin if(schedule_weight!=0)schedule_weight<=schedule_weight-1'b1;end
                end else begin schedule_weight<=0;schedule_weak<=0;end
                angle_l<={{4{angle_q8[31]}},angle_q8};arm_l<={{4{raw_arm_q16[31]}},raw_arm_q16};
                trajectory_task_l <= (trajectory_task === 1'b1);
                ordinary_hold_l <= (ordinary_hold === 1'b1);
                tracking_weight_l<=tracking_weight>16 ? 5'd16 : tracking_weight;
                tracking_integral_l<={{4{tracking_integral_q8[31]}},tracking_integral_q8};
                ref_l<={{4{reference_q8[31]}},reference_q8};vr_l<={{4{reference_velocity_q8[31]}},reference_velocity_q8};
                valid_l<=measurement_valid;sh0<=h0;sh1<=h1;sh2<=h2;row<=0;col<=0;acc<=0;
                if(!initialized) begin
                    p0<=$signed({{56{psi[15]}},psi})<<<16;
                    p1<=$signed({{40{w_q8[31]}},w_q8})<<<8;
                    p2<=$signed({{40{x_q8[31]}},x_q8})<<<8;
                    p3<=$signed({{40{v_q8[31]}},v_q8})<<<8;
                    p4<=$signed({{56{psi[15]}},psi})<<<16;p5<=0;
                    initialized<=1;state<=INIT_WAIT;
                end else state<=P_ISSUE;
            end
            INIT_WAIT:state<=C_ERROR;
            P_ISSUE:begin
                ma<=col<6 ? z_at(col) : $signed(sh0);
                mb<=col<6 ? coeff_F(row*6+col) : coeff_G(row);
                state<=P_WAIT;
            end
            P_WAIT:state<=P_ACC;
            P_ACC:begin
                if(col==6) begin
                    case(row)
                        0:p0<=(acc+product)>>>OBS_SHIFT;1:p1<=(acc+product)>>>OBS_SHIFT;
                        2:p2<=(acc+product)>>>OBS_SHIFT;3:p3<=(acc+product)>>>OBS_SHIFT;
                        4:p4<=(acc+product)>>>OBS_SHIFT;5:p5<=(acc+product)>>>OBS_SHIFT;
                    endcase
                    acc<=0;col<=0;
                    if(row==5) state<=C_ERROR;else begin row<=row+1'b1;state<=P_ISSUE;end
                end else begin acc<=acc+product;col<=col+1'b1;state<=P_ISSUE;end
            end
            C_ERROR:begin
                er0<=valid_l ? state_clip(($signed({{36{angle_l[35]}},angle_l})<<<8)-p4) : 36'sd0;
                er1<=state_clip($signed({{36{arm_l[35]}},arm_l})-p2);
                row<=0;col<=0;acc<=0;state<=C_ISSUE;
            end
            C_ISSUE:begin ma<=col==0 ? er0 : er1;mb<=coeff_L(row*2+col);state<=C_WAIT;end
            C_WAIT:state<=C_ACC;
            C_ACC:begin
                if(col==1) begin
                    temp=p_at(row)+((acc+product)>>>OBS_SHIFT);
                    case(row)
                        0:z0<=state_clip(temp);1:z1<=state_clip(temp);2:z2<=state_clip(temp);
                        3:z3<=state_clip(temp);4:z4<=state_clip(temp);
                        5:z5<=state_clip(clipped(temp,-LOAD_LIMIT,LOAD_LIMIT));
                    endcase
                    acc<=0;col<=0;
                    if(row==5) state<=LOAD;else begin row<=row+1'b1;state<=C_ISSUE;end
                end else begin acc<=acc+product;col<=1;state<=C_ISSUE;end
            end
            LOAD:begin load_q8<=COMPENSATE!=0 ? rounded8($signed(z5)) : 36'sd0;state<=REF_ISSUE;end
            REF_ISSUE:begin ma<=vr_l;mb<=REFERENCE_GAIN_Q16;state<=REF_WAIT;end
            REF_WAIT:state<=REF_ACC;
            REF_ACC:begin
                temp=product<0 ? -(((-product)+72'sd32768)>>>16) : ((product+72'sd32768)>>>16);
                reference_input_q8<=clipped(temp,-(PHYSICAL_LIMIT<<<8),PHYSICAL_LIMIT<<<8);
                state<=K_INIT;
            end
            K_INIT:begin col<=0;acc<=0;schedule_pass<=0;state<=K_ISSUE;end
            K_ISSUE:begin
                ma<=control_at(col);
                if(schedule_pass) mb<=coeff_K72_weak(col);
                else if(ordinary_hold_l) mb<=coeff_ordinary79(col);
                else mb<=trajectory_task_l ? coeff_K76T(col,tracking_weight_l) : coeff_K74(col,tracking_weight_l);
                state<=K_WAIT;
            end
            K_WAIT:state<=K_ACC;
            K_ACC:begin
                if(col==7) begin
                    if(!schedule_pass && schedule_weight!=0) begin
                        schedule_du_strong<=-((acc+product)>>>CTRL_SHIFT);
                        schedule_pass<=1;col<=0;acc<=0;state<=K_ISSUE;
                    end else begin
                        du<=-((acc+product)>>>CTRL_SHIFT);
                        state<=schedule_pass ? BLEND_INIT : LIMIT;
                    end
                end
                else begin acc<=acc+product;col<=col+1'b1;state<=K_ISSUE;end
            end
            BLEND_INIT:begin
                schedule_delta<=du-schedule_du_strong;
                schedule_numerator<=schedule_du_strong<<<4;
                col<=0;state<=BLEND_ADD;
            end
            BLEND_ADD:begin
                if(schedule_weight[col])schedule_numerator<=schedule_numerator+schedule_delta;
                schedule_delta<=schedule_delta<<<1;
                if(col==4)state<=BLEND_DONE;
                else col<=col+1'b1;
            end
            BLEND_DONE:begin du<=schedule_numerator>>>4;state<=LIMIT;end
            LIMIT:begin
                temp=$signed(sh2)+$signed(load_q8)+du;
                virtual_q8<=clipped(temp,-VIRTUAL_LIMIT,VIRTUAL_LIMIT);state<=ROUND;
            end
            ROUND:begin
                temp=virtual_q8-$signed(load_q8);request_q8<=temp;
                command<=clipped(rounded8(temp),-PHYSICAL_LIMIT,PHYSICAL_LIMIT);
                done<=1;state<=WAIT;
            end
            default:state<=WAIT;
            endcase
        end
    end
endmodule
