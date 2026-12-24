# HDMI Display Engine

Two display modes (640x480 @ 60 Hz), selected with the UART set-mode command and applied at the next frame:

- mode 0, text (after reset): 80x25 chars from a 4 KB frame buffer, rendered through the font ROM (described below);
- mode 1, graphics: 640x480 pixels from a 1228800-byte (1200 KB) frame buffer, 4 bytes per pixel (R, G, B, X; X is ignored).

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

display_engine: vga_ctrl, video fifo, audio fifo, char cache, font_rom, text pixel pipeline, text cursor, graphics pixel unpacker, hdmi_ctrl, and the fb_addr register.

ddr_ctrl: wraps ddr_pll and the Gowin DDR3 IP (256 MB, 16-bit DQ, clk_ratio 1:4) and offers a 64-byte block port in the ddr_rw_clk domain:

- ddr_ready is 1 when calibration is complete and no command is running.
- read: one rd_req cycle with a byte address (bits [5:0] ignored) while ddr_ready is 1 returns 16 consecutive beats of 32 bits on
  rd_data / rd_valid, lowest address first, little endian. Internally: 4 BL8 reads of 128 bits, collected into a 64-byte buffer, then shifted out.
- write: one wr_req cycle with a byte address and 64 bytes on wr_data[511:0] (byte 0 in [7:0]). Done when ddr_ready returns.

ddr_ready stays 0 until the block is done, so commands are issued one at a time.

display_engine and uart_cmd share the port through a fixed-priority arbiter in top.sv: the display fetch wins, uart_cmd is accepted
in a cycle where ddr_ready is 1 and the display does not request. owner_uart remembers who issued the running command and routes rd_valid.

fb_addr register:

display_engine.fb_addr is the DDR byte address of the frame buffer (4 KB text / 1200 KB graphics), 64-byte aligned (low 6 bits of the written value are dropped).
It resets to FB_ADDR_RESET (top.sv FB_ADDR, default 0) and is written via fb_addr_we / fb_addr_wdata in the soc_clk domain
(driven by uart_cmd). The fetch latches it into fb_base at each frame restart, so a write takes effect at the next frame.

The frame buffer content after power-up is whatever the DDR holds (random) until it is written over the UART.

UART protocol (uart_cmd.sv, rx / tx pins, soc_clk domain):

921600 baud, 8-N-1 (top.sv BAUD_RATE). Addresses are DDR **byte** addresses, sent big-endian (MSB first); data bytes go in ascending address order.

| Command | Request (rx) | Response (tx) |
|---|---|---|
| Read 64 B   | `01 A3 A2 A1 A0` (5 bytes) | `00` + 64 data bytes, or `01` on error |
| Write 64 B  | `02 A3 A2 A1 A0` + 64 data bytes (69 bytes) | `00`, or `01` on error |
| Set FB addr | `03 A3 A2 A1 A0` | `00`, or `01` on error |
| Set start line | `04 LL` (LL = 0 .. 24) | `00`, or `01` if LL > 24 |
| Set mode    | `05 MM` (00 = text, 01 = graphics) | `00`, or `01` if MM > 01 |
| Set cursor  | `07 XX YY SS` (text mode; XX = column 0..79, YY = frame buffer line 0..24, SS: bit0 1 = show, bit1 1 = blink) | `00`, or `01` on error |
| Play        | `06 A3 A2 A1 A0` | `00` when the 1024 bytes are in the audio FIFO, or `01` on error |

A command is answered with `01` when:

- the address is not 64-byte aligned;
- read / write: the address is >= 256 MB (`0x1000_0000`);
- play: the 1024 bytes do not fit below 256 MB (address > `0x0FFF_FC00`), or the audio FIFO stays almost full for 10 ms;
- set FB addr: the frame buffer does not fit, checked for the 1200 KB graphics frame in either mode (address > `0x0FED_4000`);
- set cursor: XX > 79, YY > 24 or SS > 03 (registers unchanged);
- the DDR port stalls for 10 ms;
- the host pauses for 10 ms in the middle of a command (partial command is dropped);
- the opcode is unknown: all following bytes are discarded until rx has been quiet for 10 ms, then a single `01` is sent.

A write with a bad address still consumes its 64 data bytes. Set FB addr, set start line, set mode and set cursor take effect at the next frame.
To show a screen, write the 64 blocks of the 4 KB frame buffer (2 bytes per char: ASCII, then {BG, FG} color index), then set FB addr.
To show an image, write the 19200 blocks of the 1200 KB frame buffer (4 bytes per pixel: R, G, B, X, row by row), set FB addr, then set mode `05 01`.

To play audio, write 16-bit stereo PCM at 48 kHz (interleaved L, R, little endian, as in a WAV file) to DDR with write commands, then send
play commands for consecutive 1024-byte chunks (256 samples, 5.33 ms each), e.g. `06 01 FF 00 00`, `06 01 FF 04 00`, ...
Play reads the chunk as 16 bursts of 64 bytes into the audio FIFO (2048 x 32-bit words, one sample `{R, L}` per word, in display_engine).
Before each burst it waits until the FIFO is below almost full (1920 words); the `00` reply comes when the whole chunk is queued,
so the host paces playback by waiting for it. If the FIFO stays almost full for 10 ms the reply is `01`, and the bursts already copied stay queued.
hdmi_ctrl (hdmi_audio) reads the FIFO at exactly the rate the sink plays: every pixel clock `acc += N`, and a sample is due each time
`acc` reaches `128 * CTS` (N = 6144, CTS = 25000: 48000 samples/s, 1 or 2 per line). It sends them in one Audio Sample Packet per line;
when the FIFO is empty the samples are 0 (silence).

Data prefetch:

vga_ctrl.data_reset is 1 for the last line of the frame. display_engine flushes the FIFO and restarts the fetch at fb_addr.

data_req is 1 when data_ready (ddr_ctrl.ddr_ready) == 1, video_fifo.almost_full == 0 and fetched_bytes < frame size (4096 text / 1228800 graphics).
Each data_req cycle issues one 64-byte burst; the beats are pushed into the FIFO when rd_valid is 1.
Almost full (1920 of 2048 words) leaves room for the one burst in flight.

Text: 4096 bytes (64 bursts) are fetched per frame, starting at the chunk of start_line and wrapping after the last frame buffer chunk
(see display_engine.sv); the first 4000 bytes kept (80 x 25 chars x 2 bytes) are displayed, the tail is discarded by data_reset.

Graphics: 1228800 bytes (19200 bursts, 40 per line) are fetched linearly from fb_base, and all of them are displayed.

Display mode: uart_cmd's mode register (soc_clk) is synchronized into vga_clk and latched into vga_mode when data_reset rises, then
synchronized back into soc_clk and latched into fetch_mode with fb_base, so both sides switch at the same frame boundary.

Text cursor (text mode only): uart_cmd's cursor registers — a packed `cursor_t` struct defined in `rtl/gpu_pkg.sv`
(x 0..79, y = frame buffer line 0..24, status bit0: 1 = show, bit1: 1 = blink; the field widths live only in the typedef) — are
synchronized into vga_clk and latched at the same data_reset edge as the mode, so the cursor moves at the
next frame. y is a frame buffer line, not a screen row: with hardware scroll the cursor stays on its frame buffer
line and moves on screen with the text (start_line = 0 → y is the screen row), like the VGA hardware cursor.
While shown, the last two glyph rows (14, 15 — an 8x2 bar) of the cursor cell are painted in the cell's foreground
color, overriding the glyph; pixel_index_color does the composite. Blinking gates the cursor with the MSB of a free-running 24-bit
vga_clk counter: shown while 1, hidden while 0, ~0.34 s per phase (~0.67 s period) at 25 MHz.

Graphics pixels:

Pixel (x, y) is the 4 bytes at fb + 4 * (640 * y + x), in ascending address order R, G, B, X (one DDR beat per pixel, X is ignored).
On the video FIFO write side X is dropped: every 4 beats are repacked into 3 FIFO words of R, G, B bytes only, so 4 pixels fill 3 FIFO words;
a pixel request pops a word on pix_x[1:0] = 0, 1, 2 and none on 3. One cycle later the pixel's 3 bytes are picked from the popped word
and the previous one, and registered: pixel request -> RGB out is 2 cycles, the same PIPE_LATENCY as text mode.

Char data:

Each char is 16 bits: {BG/FG color index, ASCII}. A 32-bit word holds 2 chars, little endian (the char at the lower byte address is in the lower half): [15:0] = even column, [31:16] = odd column.

Each char is displayed as 8x16 pixels, so a row of 80 chars is read on 16 scanlines, but the FIFO hands out each char only once.
display_engine copies a row of 80 chars from the FIFO into an 80-entry cache (16-bit per char) in the horizontal blanking before the row's first scanline
(vga_ctrl.line_start, 80 cycles, 1 FIFO pop per 2 cycles). All 16 scanlines then read the cache.

Latency:

The cache has a read latency of 1. font_rom (Gowin_ROM) is generated in bypass read mode (READ_MODE = 0), i.e. 1 cycle of read latency,
so pixel request -> RGB out is CACHE_LATENCY + ROM_LATENCY = 2 cycles. display_engine derives all alignment delays and vga_ctrl's PIX_REQ_OFFSET from it.

hdmi_ctrl: tmds_encoder (TMDS video, TERC4 data islands, guard bands) + par_to_ser + ddio (Gowin ODDR on FPGA, fabric logic in simulation).
Every line starts with a data island in the horizontal blanking (h = 0 .. 75) carrying two packets:

- slot 0: the line's Audio Sample Packet (hdmi_audio: 48 kHz, 2 channels, 16-bit, IEC 60958 channel status / parity / B flag);
- slot 1: AVI InfoFrame on line 0, Audio InfoFrame on line 1, otherwise an ACR packet (N, CTS) once every CTS pixel clocks (1 ms), or a null packet.

Active lines also get the 8-clock video preamble and 2-clock video guard band before the first pixel.
hdmi_ctrl's AUDIO_N / AUDIO_CTS parameters set both the ACR packet and the sample rate; for another pixel clock use N = 6144 and
CTS = pixel clock in kHz.

Simulation:

tb/gowin_ddr_models.svh has behavioural models of the Gowin DDR PLL and DDR3 IP (64 KB of random data, fixed read latency, random
cmd_ready / wr_data_rdy back-pressure).

```powershell
cd hdmi_display_audio_ddr; ..\Make.ps1                   # tb/top_tb.sv: pixel-exact text / scrolled / graphics frames from DDR, UART commands
cd hdmi_display_audio_ddr; ..\Make.ps1 -TB ddr_ctrl_tb   # tb/ddr_ctrl_tb.sv: 64-byte read / write
```
