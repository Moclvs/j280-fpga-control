create_clock -name clk_50m -period 20.000 [get_ports {clk_50m}]
create_generated_clock -name adc_clk -source [get_ports {clk_50m}] -divide_by 8 [get_ports {adc_clk}]
# lcd_clk is forwarded inverted through an ODDR (lcd_driver.v): the panel samples mid-pixel.
create_generated_clock -name lcd_pclk -source [get_ports {clk_50m}] -divide_by 2 -invert [get_ports {lcd_clk}]
set_output_delay -clock lcd_pclk -max 5.000 [get_ports {lcd_de lcd_rgb[*]}]
set_output_delay -clock lcd_pclk -min 0.000 [get_ports {lcd_de lcd_rgb[*]}]
# ui_snapshot uses a bundled-data request/ack mailbox: held_data stays fixed
# from its sys_clk capture until the synchronized ack is consumed in lcd_pclk.
set_false_path -from [get_pins {u_ui_core/u_snapshot/held_data_*/Q}] -to [get_pins {u_ui_core/u_snapshot/display_data_*/D}]
set_false_path -to [get_pins {u_ui_core/u_snapshot/request_s1_s0/D}]
set_false_path -to [get_pins {u_ui_core/u_snapshot/ack_s1_s0/D}]
# ADC tOD is only specified as typical. Input delay and board skew need measured bounds.
