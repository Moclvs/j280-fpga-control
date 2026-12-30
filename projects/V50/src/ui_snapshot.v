// Coherent bundled-data mailbox: source bus held until next frame request.
module ui_snapshot #(parameter WIDTH=39)(
    input sys_clk,lcd_clk,rst_n,lcd_rst_n,frame_end,
    input [WIDTH-1:0] source_data,
    output reg [WIDTH-1:0] display_data
);
reg request,acknowledge,consumed;
reg request_s1,request_s2,ack_s1,ack_s2;
reg [WIDTH-1:0] held_data;
always @(posedge sys_clk or negedge rst_n) begin
    if(!rst_n) begin request_s1<=0;request_s2<=0;acknowledge<=0;held_data<=0;end
    else begin
        request_s1<=request;request_s2<=request_s1;
        if(request_s2!=acknowledge) begin
            held_data<=source_data;acknowledge<=request_s2;
        end
    end
end
always @(posedge lcd_clk or negedge lcd_rst_n) begin
    if(!lcd_rst_n) begin request<=0;consumed<=0;ack_s1<=0;ack_s2<=0;display_data<=0;end
    else begin
        ack_s1<=acknowledge;ack_s2<=ack_s1;
        if(ack_s2!=consumed) begin display_data<=held_data;consumed<=ack_s2;end
        if(frame_end && request==consumed) request<=~request;
    end
end
endmodule
