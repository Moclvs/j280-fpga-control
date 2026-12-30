
// File name:           lcd_driver
// Created by:          正点原子
// Created date:        2025年10月16日14:20:02
// Version:             V1.0
// Descriptions:        LCD驱动模块
//
//----------------------------------------------------------------------------------------
//****************************************************************************************//

module lcd_driver #(
    parameter LEAD = 2                // coordinates run LEAD pixel clocks ahead of the pixel they describe
)(
    input                lcd_pclk,    //时钟
    output reg           pixel_req,   // pixel_xpos/pixel_ypos describe an active pixel
    input                rst_n,       //复位，低电平有效
 //   input        [15:0]  lcd_id,      //LCD屏ID
    input        [15:0]  pixel_data,  //RGB565像素数据
    output reg   [10:0]  pixel_xpos,  //当前像素点横坐标
    output reg   [10:0]  pixel_ypos,  //当前像素点纵坐标   
    output       [10:0]  h_disp,      //LCD屏水平分辨率
    output       [10:0]  v_disp,      //LCD屏垂直分辨率
   // output  reg          data_req,    //数据请求信号
    //RGB LCD接口
    output               lcd_de,      //LCD 数据使能信号
    output               lcd_hs,      //LCD 行同步信号
    output               lcd_vs,      //LCD 场同步信号
    output               lcd_bl,      //LCD 背光控制信号
    output               lcd_clk,     //LCD 像素时钟
    output               lcd_rst,     //LCD 复位
    output       [15:0]  lcd_rgb      //LCD RGB565：R[15:11] G[10:5] B[4:0]
    );

//parameter define  
// 4.3' 480*272
/* parameter  H_SYNC_4342   =  11'd41;     //行同步
parameter  H_BACK_4342   =  11'd2;      //行显示后沿
parameter  H_DISP_4342   =  11'd480;    //行有效数据
parameter  H_FRONT_4342  =  11'd2;      //行显示前沿
parameter  H_TOTAL_4342  =  11'd525;    //行扫描周期
   
parameter  V_SYNC_4342   =  11'd10;     //场同步
parameter  V_BACK_4342   =  11'd2;      //场显示后沿
parameter  V_DISP_4342   =  11'd272;    //场有效数据
parameter  V_FRONT_4342  =  11'd2;      //场显示前沿
parameter  V_TOTAL_4342  =  11'd286;    //场扫描周期
   
// 7' 800*480   
parameter  H_SYNC_7084   =  11'd128;    //行同步
parameter  H_BACK_7084   =  11'd88;     //行显示后沿
parameter  H_DISP_7084   =  11'd800;    //行有效数据
parameter  H_FRONT_7084  =  11'd40;     //行显示前沿
parameter  H_TOTAL_7084  =  11'd1056;   //行扫描周期
   
parameter  V_SYNC_7084   =  11'd2;      //场同步
parameter  V_BACK_7084   =  11'd33;     //场显示后沿
parameter  V_DISP_7084   =  11'd480;    //场有效数据
parameter  V_FRONT_7084  =  11'd10;     //场显示前沿
parameter  V_TOTAL_7084  =  11'd525;    //场扫描周期       
   
// 7' 1024*600   
parameter  H_SYNC_7016   =  11'd20;     //行同步
parameter  H_BACK_7016   =  11'd140;    //行显示后沿
parameter  H_DISP_7016   =  11'd1024;   //行有效数据
parameter  H_FRONT_7016  =  11'd160;    //行显示前沿
parameter  H_TOTAL_7016  =  11'd1344;   //行扫描周期
   
parameter  V_SYNC_7016   =  11'd3;      //场同步
parameter  V_BACK_7016   =  11'd20;     //场显示后沿
parameter  V_DISP_7016   =  11'd600;    //场有效数据
parameter  V_FRONT_7016  =  11'd12;     //场显示前沿
parameter  V_TOTAL_7016  =  11'd635;    //场扫描周期
   
// 10.1' 1280*800   
parameter  H_SYNC_1018   =  11'd10;     //行同步
parameter  H_BACK_1018   =  11'd80;     //行显示后沿
parameter  H_DISP_1018   =  11'd1280;   //行有效数据
parameter  H_FRONT_1018  =  11'd70;     //行显示前沿
parameter  H_TOTAL_1018  =  11'd1440;   //行扫描周期
   
parameter  V_SYNC_1018   =  11'd3;      //场同步
parameter  V_BACK_1018   =  11'd10;     //场显示后沿
parameter  V_DISP_1018   =  11'd800;    //场有效数据
parameter  V_FRONT_1018  =  11'd10;     //场显示前沿
parameter  V_TOTAL_1018  =  11'd823;    //场扫描周期
 */
// 4.3' 800*480   
parameter  H_SYNC_4384   =  11'd128;    //行同步
parameter  H_BACK_4384   =  11'd88;     //行显示后沿
parameter  H_DISP_4384   =  11'd800;    //行有效数据
parameter  H_FRONT_4384  =  11'd40;     //行显示前沿
parameter  H_TOTAL_4384  =  11'd1056;   //行扫描周期
   
parameter  V_SYNC_4384   =  11'd2;      //场同步
parameter  V_BACK_4384   =  11'd33;     //场显示后沿
parameter  V_DISP_4384   =  11'd480;    //场有效数据
parameter  V_FRONT_4384  =  11'd10;     //场显示前沿
parameter  V_TOTAL_4384  =  11'd525;    //场扫描周期    

//reg define
wire [10:0] h_sync ;
wire [10:0] h_back ;
wire [10:0] h_total;
wire [10:0] v_sync ;
wire [10:0] v_back ;
wire [10:0] v_total;
reg  [10:0] h_cnt  ;
reg  [10:0] v_cnt  ;

//wire define
wire        lcd_en;
wire        data_req;


//*****************************************************
//**                    main code
//*****************************************************

//RGB LCD 采用DE模式时，行场同步信号需要拉高
assign  lcd_hs = 1'b1;        //LCD行同步信号
assign  lcd_vs = 1'b1;        //LCD场同步信号

assign  lcd_bl = 1'b1;        //LCD背光控制信号  
// Pixel data/DE change just after the rising edge of lcd_pclk. Forward the clock inverted through an
// output DDR so the panel's rising sampling edge falls mid-pixel (the bring-up image did the same);
// the same-edge forwarding left the panel almost no hold margin over the Dupont wiring.
`ifdef V50_SIMULATION
assign  lcd_clk = ~lcd_pclk;
`else
ODDR #(.INIT(1'b0), .TXCLK_POL(1'b0)) u_lcd_clk_oddr(
    .D0(1'b0), .D1(1'b1), .TX(1'b0), .CLK(lcd_pclk), .Q0(lcd_clk), .Q1());
`endif
assign  lcd_rst = 1'b1;       //LCD复位
// DE and RGB leave from output registers (one pixel of latency for both, so the image does not move);
// with the inverted forwarded clock the panel samples them half a pixel later.
reg lcd_de_q; reg [15:0] lcd_rgb_q;
assign  lcd_de = lcd_de_q;

//数据使能信号        
assign  lcd_en = (h_cnt >= h_sync + h_back) && (h_cnt < h_sync + h_back + h_disp)
             && (v_cnt >= v_sync + v_back) && (v_cnt < v_sync + v_back + v_disp) ? 1'b1 :1'b0;


assign  data_req = (h_cnt >= h_sync + h_back - 1'b1) && (h_cnt < h_sync + h_back + h_disp - 1'b1)
             && (v_cnt >= v_sync + v_back) && (v_cnt < v_sync + v_back + v_disp) ? 1'b1 :1'b0;
                  

// 16根数据线直接输出RGB565，消隐期间输出黑色。
assign lcd_rgb = lcd_rgb_q;
always @(posedge lcd_pclk or negedge rst_n) begin
    if(!rst_n) begin lcd_de_q <= 1'b0; lcd_rgb_q <= 16'h0000; end
    else begin lcd_de_q <= lcd_en; lcd_rgb_q <= lcd_en ? pixel_data : 16'h0000; end
end

//像素点x坐标
// Register look-ahead coordinates to remove counter/subtraction from the
// dashboard text critical path. At h_cnt=215 this still supplies pixel x=0.
wire coordinate_req=(h_cnt>=h_sync+h_back-LEAD) &&
    (h_cnt<h_sync+h_back+h_disp-LEAD) &&
    (v_cnt>=v_sync+v_back) && (v_cnt<v_sync+v_back+v_disp);
always @(posedge lcd_pclk or negedge rst_n) begin
    if(!rst_n) begin pixel_xpos<=0;pixel_ypos<=0;pixel_req<=0;end
    else begin
        pixel_req<=coordinate_req;
        pixel_xpos<=coordinate_req?h_cnt-(h_sync+h_back-LEAD):11'd0;
        pixel_ypos<=coordinate_req?v_cnt-(v_sync+v_back):11'd0;
    end
end

   
//像素点y坐标   

// 固定时序参数用连续赋值，避免无敏感信号的always @(*)在仿真中不执行。
assign h_sync  = H_SYNC_4384;
assign h_back  = H_BACK_4384;
assign h_disp  = H_DISP_4384;
assign h_total = H_TOTAL_4384;
assign v_sync  = V_SYNC_4384;
assign v_back  = V_BACK_4384;
assign v_disp  = V_DISP_4384;
assign v_total = V_TOTAL_4384;
    

                  
//行计数器对像素时钟计数
always@ (posedge lcd_pclk or negedge rst_n) begin
    if(!rst_n) 
        h_cnt <= 11'd0;
    else begin
        if(h_cnt == h_total - 11'b1)
            h_cnt <= 11'd0;
        else
            h_cnt <= h_cnt + 11'b1;           
    end
end

//场计数器对行计数
always@ (posedge lcd_pclk or negedge rst_n) begin
    if(!rst_n) 
        v_cnt <= 11'd0;
    else begin
        if(h_cnt == h_total - 11'b1) begin
            if(v_cnt == v_total - 11'b1)
                v_cnt <= 11'd0;
            else
                v_cnt <= v_cnt + 11'b1;    
        end
    end    
end

endmodule

