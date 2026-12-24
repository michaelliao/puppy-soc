# HDMI Display Engine

The ascii char is not fetched from RAM but FIFO:

fifo -> rom -> vga_ctrl

and ascii char is pre-fetched from DDR to FIFO:

ddr -> fifo

Design:

50MHz sys_clk -> clk_vga (Gowin_PLL) -> 25MHz vga_clk and 125MHz vga_clk5x

50MHz sys_clk -> ddr_pll -> 400MHz memory_clk -> DDR3 IP -> 100MHz ddr_rw_clk (= soc_clk for the display engine's fetch side)

vga_clk -> vga_ctrl -> hsync, vsync, pix_x, pix_y, ... -> hdmi_ctrl -> tmds

(pix_x, pix_y) -> char ascii in fifo -> font bitmap in ROM -> index color -> rgb color

Modules:

top.sv instantiates clk_vga, ddr_ctrl, uart_cmd and display_engine:

display_engine: vga_ctrl, fifo, char cache, font_rom, pixel pipeline, hdmi_ctrl, and the fb_addr register.

ddr_ctrl: wraps ddr_pll and the Gowin DDR3 IP (256 MB, 16-bit DQ, clk_ratio 1:4) and offers a 64-byte block port in the ddr_rw_clk domain:

- ddr_ready is 1 when calibration is complete and no command is running.
- read: one rd_req cycle with a byte address (bits [5:0] ignored) while ddr_ready is 1 returns 16 consecutive beats of 32 bits on
  rd_data / rd_valid, lowest address first, little endian. Internally: 4 BL8 reads of 128 bits, collected into a 64-byte buffer, then shifted out.
- write: one wr_req cycle with a byte address and 64 bytes on wr_data[511:0] (byte 0 in [7:0]). Done when ddr_ready returns.

ddr_ready stays 0 until the block is done, so commands are issued one at a time.

display_engine and uart_cmd share the port through a fixed-priority arbiter in top.sv: the display fetch wins, uart_cmd is accepted
in a cycle where ddr_ready is 1 and the display does not request. owner_uart remembers who issued the running command and routes rd_valid.

fb_addr register:

display_engine.fb_addr is the DDR byte address of the 4 KB frame buffer, 64-byte aligned (low 6 bits of the written value are dropped).
It resets to FB_ADDR_RESET (top.sv FB_ADDR, default 0) and is written via fb_addr_we / fb_addr_wdata in the soc_clk domain
(driven by uart_cmd). The fetch latches it into fb_base at each frame restart, so a write takes effect at the next frame.

The frame buffer content after power-up is whatever the DDR holds (random) until it is written over the UART.

UART protocol (uart_cmd.sv, rx / tx pins, soc_clk domain):

921600 baud, 8-N-1. Addresses are DDR **byte** addresses, sent big-endian (MSB first); data bytes go in ascending address order.

| Command | Request (rx) | Response (tx) |
|---|---|---|
| Read 64 B   | `01 A3 A2 A1 A0` (5 bytes) | `00` + 64 data bytes, or `01` on error |
| Write 64 B  | `02 A3 A2 A1 A0` + 64 data bytes (69 bytes) | `00`, or `01` on error |
| Set FB addr | `03 A3 A2 A1 A0` | `00`, or `01` on error |

A command is answered with `01` when:

- the address is not 64-byte aligned;
- read / write: the address is >= 256 MB (`0x1000_0000`);
- set FB addr: the 4 KB frame buffer does not fit (address > `0x0FFF_F000`);
- the DDR port stalls for 10 ms;
- the host pauses for 10 ms in the middle of a command (partial command is dropped);
- the opcode is unknown: all following bytes are discarded until rx has been quiet for 10 ms, then a single `01` is sent.

A write with a bad address still consumes its 64 data bytes. Set FB addr takes effect at the next frame.
To show a screen, write the 64 blocks of the 4 KB frame buffer (2 bytes per char: ASCII, then {BG, FG} color index), then set FB addr.

Data prefetch:

vga_ctrl.data_reset is 1 for the last line of the frame. display_engine flushes the FIFO and restarts the fetch at fb_addr.

data_req is 1 when data_ready (ddr_ctrl.ddr_ready) == 1, fifo.almost_full == 0 and fetched_bytes < 4096.
Each data_req cycle issues one 64-byte burst at fb_base + fetched_bytes; the beats are pushed into the FIFO when rd_valid is 1.
Almost full (448 of 512 words) leaves room for the one burst in flight.

4096 bytes (64 bursts) are fetched per frame, but only the first 4000 bytes (80 x 25 chars x 2 bytes) are displayed. The unused 96 bytes are discarded by data_reset.

Char data:

Each char is 16 bits: {BG/FG color index, ASCII}. A 32-bit word holds 2 chars, little endian (the char at the lower byte address is in the lower half): [15:0] = even column, [31:16] = odd column.

Each char is displayed as 8x16 pixels, so a row of 80 chars is read on 16 scanlines, but the FIFO hands out each char only once.
display_engine copies a row of 80 chars from the FIFO into an 80-entry cache (16-bit per char) in the horizontal blanking before the row's first scanline
(vga_ctrl.line_start, 80 cycles, 1 FIFO pop per 2 cycles). All 16 scanlines then read the cache.

Latency:

The cache has a read latency of 1. font_rom (Gowin_ROM) is generated in bypass read mode (READ_MODE = 0), i.e. 1 cycle of read latency,
so pixel request -> RGB out is CACHE_LATENCY + ROM_LATENCY = 2 cycles. display_engine derives all alignment delays and vga_ctrl's PIX_REQ_OFFSET from it.

hdmi_ctrl uses Gowin_DVI_TX for FPGA, or tmds_encoder + par_to_ser + ddio for simulation.

Simulation:

tb/gowin_ddr_models.svh has behavioural models of the Gowin DDR PLL and DDR3 IP (64 KB of random data, fixed read latency, random
cmd_ready / wr_data_rdy back-pressure).

```powershell
cd hdmi_text_ddr; ..\Make.ps1                   # tb/top_tb.sv: pixel-exact frames from DDR, UART commands, set-fb at the frame boundary
cd hdmi_text_ddr; ..\Make.ps1 -TB ddr_ctrl_tb   # tb/ddr_ctrl_tb.sv: 64-byte read / write
```
