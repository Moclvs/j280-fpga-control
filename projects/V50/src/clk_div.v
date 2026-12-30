
// File name:           clk_div
// Created by:          正点原子
// Created date:        2025年10月16日14:20:02
// Version:             V1.0
// Descriptions:        时钟分频模块
//
//----------------------------------------------------------------------------------------
//****************************************************************************************//

module clk_div(
    input               clk,          //50MHz
    input               rst_n,
  //  input       [15:0]  lcd_id,
    output  wire        lcd_pclk,
    output  wire        lcd_lock      // PLL locked (simulation: 1)
    );

wire clk_25m;
`ifdef V50_SIMULATION
reg clk_25m_sim;
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) clk_25m_sim <= 1'b0;
    else clk_25m_sim <= ~clk_25m_sim;
end
assign clk_25m = clk_25m_sim;
assign lcd_lock = 1'b1;
`else
 rPLL #(
    .FCLKIN("50"), .IDIV_SEL(1), .FBDIV_SEL(0), .ODIV_SEL(32),
    .DYN_IDIV_SEL("false"), .DYN_FBDIV_SEL("false"), .DYN_ODIV_SEL("false"),
    .DYN_DA_EN("false"), .DEVICE("GW2A-55C")
 ) u_lcd_pll(
    .CLKIN(clk), .CLKFB(1'b0), .RESET(~rst_n), .RESET_P(1'b0),
    .FBDSEL(6'b0), .IDSEL(6'b0), .ODSEL(6'b0), .DUTYDA(4'b0), .PSDA(4'b0), .FDLY(4'b0),
    .CLKOUT(clk_25m), .CLKOUTP(), .CLKOUTD(), .CLKOUTD3(), .LOCK(lcd_lock)
);
`endif
assign lcd_pclk = clk_25m;

endmodule

