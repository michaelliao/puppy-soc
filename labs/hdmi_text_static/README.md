# HDMI

Design:

50MHz sys_clk -> clk_vga (Gowin_PLL) -> 25MHz vga_clk and 125MHz vga_clk5x

vga_clk -> vga_ctrl -> hsync, vsync, pix_x, pix_y, ... -> hdmi_ctrl -> tmds

(pix_x, pix_y) -> char ascii in RAM -> font bitmap in ROM -> index color -> rgb color

Note:

ram_buffer (Gowin_SDP) and font_rom (Gowin_ROM) are generated in bypass
read mode (READ_MODE = 0), i.e. 1 cycle of read latency each, so pixel
request -> RGB out is 2 cycles. top.sv derives all alignment delays and
vga_ctrl's PIX_REQ_OFFSET from RAM_LATENCY / ROM_LATENCY; if the IP is
regenerated in pipeline mode (READ_MODE = 1), set those to 2.

hdmi_ctrl uses Gowin_DVI_TX for FPGA, or tmds_encoder + par_to_ser + ddio for simulation.
