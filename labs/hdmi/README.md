# HDMI

Design:

50MHz sys_clk -> vga_pll -> 25MHz vga_clk and 125MHz vga_clkx5

vga_clk -> vga_ctrl -> hsync, vsync, pix_x, pix_y, ... -> hdmi_ctrl -> tmds
