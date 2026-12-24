// sys_clk: 50M
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
// ddr_clk: 50M -> 400M
create_generated_clock -name ddr_clk -source [get_ports {sys_clk}] -multiply_by 8 [get_pins {u_ddr_ctrl/u_ddr_pll/u_gowin_pll_ddr_50_to_400/u_pll/PLL_inst/CLKOUT2}]
