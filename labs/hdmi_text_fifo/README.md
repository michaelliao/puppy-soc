# HDMI Display Engine

The ascii char is not fetched from RAM but FIFO:

fifo -> rom -> vga_ctrl

and ascii char is pre-fetched from DDR to FIFO:

ddr -> fifo

Design:

50MHz sys_clk -> clk_soc (Gowin_soc_PLL) -> 100MHz soc_clk (DDR fetch, FIFO write side)

50MHz sys_clk -> clk_vga (Gowin_HDMI_PLL) -> 25MHz vga_clk and 125MHz vga_clk5x

vga_clk -> vga_ctrl -> hsync, vsync, pix_x, pix_y, ... -> hdmi_ctrl -> tmds

(pix_x, pix_y) -> char ascii in fifo -> font bitmap in ROM -> index color -> rgb color

Modules:

top.sv instantiates clk_soc, clk_vga, display_engine and ram_buffer (ram_buffer runs on soc_clk):

display_engine (inputs soc_clk, vga_clk, vga_clk5x): vga_ctrl, async_fifo, char cache, font_rom, pixel pipeline, hdmi_ctrl.

ram_buffer: simulates DDR, 4 KB (1024 x 32-bit). It is read in bursts of 64 bytes: when rd_ready is 1, one rd_req cycle with a byte address
returns 16 beats of 32 bits on q / q_valid, the first beat READ_LATENCY (default 10, configurable) cycles after rd_req.
rd_ready is 0 for the 16 cycles the burst is read out, so bursts can be issued back to back.
It wraps Gowin_SDP (32-bit x 1024 on both ports, init from screen_4k.mi, bypass read mode = 1 cycle) and adds the extra cycles with a shift register.

Data prefetch:

The fetch runs in the soc_clk domain, the display in the vga_clk domain; async_fifo (Gowin_Async_FIFO, 512 x 32-bit,
standard mode, read latency 1, Almost_Full at 448) crosses between them.

vga_ctrl.data_reset is 1 for the last line (v_cnt == V_TOTAL - 1). display_engine resets the FIFO read side with it and,
through a 2-flop synchronizer, the FIFO write side and the fetch address in soc_clk.

display_engine.data_req is 1 when data_ready (ram_buffer.rd_ready) == 1, the FIFO is not almost full and fetched_bytes < 4096.
Each data_req cycle issues one 64-byte burst; the beats are pushed into the FIFO when q_valid is 1.
Almost_Full at 448 of 512 words leaves room for the bursts still in flight when it rises.

4096 bytes (64 bursts) are fetched per frame, but only the first 4000 bytes (80 x 25 chars x 2 bytes) are displayed. The unused 96 bytes are discarded by data_reset.

Char data:

Each char is 16 bits: {BG/FG color index, ASCII}. A 32-bit word holds 2 chars, little endian: [15:0] = even column, [31:16] = odd column.

Each char is displayed as 8x16 pixels, so a row of 80 chars is read on 16 scanlines, but the FIFO hands out each char only once.
display_engine copies a row of 80 chars from the FIFO into an 80-entry cache (16-bit per char) in the horizontal blanking before the row's first scanline
(vga_ctrl.line_start, 80 cycles, 1 FIFO pop per 2 cycles, flagged by fill_half). The popped word is loaded into the fill_word
shift register and shifted right by 16 bits on the next cycle, so every cycle writes fill_word[15:0] to the cache.
All 16 scanlines then read the cache.

Latency:

The cache has a read latency of 1. font_rom (Gowin_ROM) is generated in bypass read mode (READ_MODE = 0), i.e. 1 cycle of read latency,
so pixel request -> RGB out is CACHE_LATENCY + ROM_LATENCY = 2 cycles. display_engine derives all alignment delays and vga_ctrl's PIX_REQ_OFFSET from it.

hdmi_ctrl uses Gowin_DVI_TX for FPGA, or tmds_encoder + par_to_ser + ddio for simulation.
