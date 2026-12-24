// sys_clk: 50M
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
// vga_clk5x: 50M -> 125M
create_generated_clock -name vga_clk5x -source [get_ports {sys_clk}] -multiply_by 5 -divide_by 2 [get_pins {u_clk_vga/u_gowin_pll_50_to_125/u_pll/PLL_inst/CLKOUT0}]
// vga_clk: 125M -> 25M
create_generated_clock -name vga_clk -source [get_pins {u_clk_vga/u_gowin_pll_50_to_125/u_pll/PLL_inst/CLKOUT0}] -divide_by 5 [get_pins {u_clk_vga/u_clkdiv/CLKOUT}]
// ddr_clk: 50M -> 400M
create_generated_clock -name ddr_clk -source [get_ports {sys_clk}] -multiply_by 8 [get_pins {u_ddr_ctrl/u_ddr_pll/u_gowin_pll_ddr_50_to_400/u_pll/PLL_inst/CLKOUT2}]
