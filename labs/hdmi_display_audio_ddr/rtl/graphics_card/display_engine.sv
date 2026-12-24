// Display engine, 640x480 @ 60 Hz over HDMI (DVI), two modes:
//   mode 0 (text, after reset): 80x25 chars from a 4 KB frame buffer;
//   mode 1 (graphics)         : 640x480 pixels, 4 bytes each (RGBX), from
//                               a 1228800-byte (1200 KB) frame buffer.
//
// Clocks come from top:
// soc_clk   : 100 MHz soc clock      (DDR fetch, FIFO write side; this is
//                                     the DDR IP's user clock)
// vga_clk   : 25 MHz pixel clock
// vga_clk5x : 125 MHz serial clock   (for the TMDS serializers)
//
// rst_n is asynchronous, active low, and must be held low until both
// clocks are stable; it is synchronized separately into each clock domain.
//
// fb_addr register (soc_clk domain): DDR byte address of the frame
// buffer (4 KB text / 1200 KB graphics), 64-byte aligned (bits [5:0] of fb_addr_wdata are dropped). It is
// written through fb_addr_we / fb_addr_wdata and resets to FB_ADDR_RESET.
// The fetch copies it into fb_base at every frame restart (data_reset), so
// a write takes effect at the next frame and never tears the current one.
//
// start_line (soc_clk domain, latched at frame restart like fb_addr):
// hardware scroll. Text row r on screen shows frame buffer line
// (start_line + r) % 25; values above 24 are treated as 0. The fetch
// starts at the 64-byte chunk holding line start_line and wraps after the
// last chunk with frame buffer data (chunk 62, bytes 3968..4031):
//   - first burst : drop (160 * start_line) % 64 bytes (0 or 32), the
//                   tail of the line before start_line;
//   - chunk 62    : drop its upper 32 bytes (4000..4031, not displayed),
//                   then continue at chunk 0.
// Dropped beats are simply not written into the FIFO.
//
// mode (soc_clk domain): 0 = text, 1 = graphics. Like fb_addr it takes
// effect at the next frame: it is synchronized into vga_clk and latched
// into vga_mode when data_reset rises (start of the last line), then
// synchronized back into soc_clk and latched into fetch_mode with
// fb_base. vga_mode is stable for the whole data_reset line, so both
// domains always use the same mode for a frame.
//
// Text cursor (text mode only): the cursor registers (gpu_pkg::cursor_t:
// x 0..79, y = frame buffer line 0..24, status bit0 1 = show / bit1 1 =
// blink) are written by uart_cmd in soc_clk, synchronized as one packed
// struct and latched into the vga_clk domain at the same data_reset edge
// as the mode, so a set-cursor command takes effect at the next frame.
// cursor.y is a frame buffer line, not a screen row: screen row r shows
// frame buffer line (start_line + r) % ROWS, and the cursor is drawn on
// its frame buffer line, so hardware scroll moves it with the text (like
// the VGA hardware cursor; with start_line = 0 it is the screen row).
// While shown, the cursor paints glyph rows 14 and 15 (the
// last two, an 8x2 bar) of its cell in the cell's foreground color,
// overriding the glyph. Blinking gates it with the MSB of a free-running
// 24-bit vga_clk counter: shown while 1, hidden while 0, ~0.34 s per phase
// (~0.67 s period) at 25 MHz. cursor_on is computed at the pixel request
// (T+0) and delayed by PIPE_LATENCY to meet font_line_data; the composite
// with the glyph happens in pixel_index_color.
//
// Frame data is read from external memory (DDR: 64-byte bursts, long read
// latency) in the soc_clk domain and handed to the vga_clk domain through
// an async FIFO (2048 x 32-bit) instead of being addressed randomly:
//
//   - vga_ctrl.data_reset (last line of the frame) resets both sides of
//     the FIFO and, through a synchronizer, the fetch address in soc_clk,
//     so every frame restarts at fb_addr.
//   - each soc_clk cycle data_req is 1 (memory ready, FIFO not almost
//     full, fewer than the frame size fetched), one burst (BURST_LEN beats of
//     32 bits = 64 bytes) is requested from external memory
//     (data_req/data_addr = fb_base + offset); the beats come back on
//     data_in/data_valid, 16 consecutive cycles per burst, and
//     are pushed into the FIFO. A frame fetches 4096 bytes (64 bursts);
//     after the start_line drops at least 4032 are kept and the first
//     4000 (80x25 chars x 2 bytes) are displayed; the tail is discarded
//     by data_reset. In graphics mode the frame (1228800 bytes = 19200
//     bursts, 40 bursts per line) is fetched linearly from fb_base, and
//     all of it is displayed.
//
// Graphics mode pixel data: pixel (x, y) is the 4 bytes at
// fb + 4 * (640 * y + x), in ascending address order R, G, B, X, i.e. one
// DDR beat per pixel: data_in = {X, B, G, R}. X is dropped on the write
// side: the packer (gfx_hold) repacks every 4 beats (pixels) into 3 FIFO
// words of R, G, B bytes only, so the video FIFO holds 3 bytes per pixel.
// Beats of a group are numbered by rx_beat[1:0] (BURST_LEN is a multiple
// of 4 and every frame starts at beat 0); beat 0 writes nothing, beats
// 1..3 write one word each. Four pixels (12 bytes b0..b11, b0..b2 =
// R0, G0, B0, ...) fill three 32-bit FIFO words, little endian:
//
//   word 0 = {b3,  b2,  b1, b0} = {R1, B0, G0, R0}
//   word 1 = {b7,  b6,  b5, b4} = {G2, R2, B1, G1}
//   word 2 = {b11, b10, b9, b8} = {B3, G3, R3, B2}
//
// The phase of a pixel request is pix_x[1:0]; phases 0, 1, 2 pop one word
// each, phase 3 pops none (640 pixels = 480 words per line, so the phase
// restarts with each line). One cycle later (FIFO read latency) the
// pixel's bytes are taken from video_fifo_dout and gfx_prev
// (video_fifo_dout one cycle earlier) and registered into gfx_rgb: pix_rgb arrives at
// T+2 = T+PIPE_LATENCY, the same as in text mode.
//
// Each 32-bit word holds two chars, {BG/FG palette, ASCII} each, little
// endian (the char at the lower byte address is in the lower half):
//   char 2n   = word[15:0]
//   char 2n+1 = word[31:16]
//
// A char row is displayed on 16 scanlines but the FIFO hands out each char
// only once, so the chars of a row are copied into an 80-entry cache
// (16-bit {bg_fg, ascii} per entry) and all 16 scanlines read the cache.
// The copy runs in the horizontal blanking before the row's first
// scanline (vga_ctrl.line_start): 80 cycles, one 32-bit FIFO pop every 2
// cycles (fill_half = 0), done well before the first pixel request at
// cnt_h = 142. The popped word is loaded into the fill_word shift register
// and shifted right by 16 on the next cycle, so the cache is always
// written from fill_word[15:0].
//
// Text pipeline, from pix_x/pix_y (T+0) to pix_rgb:
//
//   T+0                pixel_to_char      (combinational) -> char_pixel_*
//   T+CACHE_LATENCY    char_cache         -> char_data {bg_fg, ascii}
//   T+PIPE_LATENCY     font_rom.q         -> font_line_data
//   T+PIPE_LATENCY     pixel_index_color -> index_color_to_rgb -> pix_rgb (combinational)
//
// data_delay shift registers carry the side-band signals through the
// cache/ROM read latencies so they line up at the pixel_index_color stage.
// vga_ctrl requests pixels PIPE_LATENCY cycles early so pix_rgb arrives
// with pix_valid.

module display_engine #(
    parameter  int          ADDR_W        = 32,     // DDR byte address
    parameter  int          BURST_LEN     = 16,     // beats per burst
    parameter  int          FRAME_BYTES   = 4096,
    parameter  logic [31:0] FB_ADDR_RESET = 32'h0,  // fb_addr after reset
    localparam int          DATA_W        = 32      // two chars per beat
) (
    input  logic              soc_clk,
    input  logic              vga_clk,
    input  logic              vga_clk5x,
    input  logic              rst_n,

    // fb_addr register, base address of the frame buffer in external
    // memory (clocked by soc_clk):
    input  logic              fb_addr_we,
    input  logic [31:0]       fb_addr_wdata,
    output logic [31:0]       fb_addr,

    // hardware scroll: frame buffer line shown on the first text row,
    // 0 ~ 24 (clocked by soc_clk):
    input  logic [4:0]        start_line,

    // display mode: 0 = text, 1 = graphics, takes effect at the next frame
    // (clocked by soc_clk; driven by a register that resets to 0):
    input  logic              mode,

    // text cursor, text mode only, takes effect at the next frame (clocked
    // by soc_clk; driven by a register that resets to 0 = hidden at cell
    // 0, 0; type and field widths in gpu_pkg.sv):
    input  gpu_pkg::cursor_t  cursor,

    // external memory burst read port (clocked by soc_clk):
    input  logic              data_ready,
    output logic              data_req,
    output logic [ADDR_W-1:0] data_addr,
    input  logic [DATA_W-1:0] data_in,
    input  logic              data_valid,

    // audio FIFO write port (clocked by soc_clk), one 32-bit stereo sample
    // {R[15:0], L[15:0]} per word, written by uart_cmd's play command:
    input  logic              audio_wr_en,
    input  logic [31:0]       audio_wr_data,
    output logic              audio_almost_full,

    // hdmi output:
    output logic              tmds_clk_p,
    output logic              tmds_clk_n,
    output logic [2:0]        tmds_data_p,
    output logic [2:0]        tmds_data_n
);

    // Must match the Gowin_ROM read mode (bypass = 1, pipeline = 2).
    localparam int CACHE_LATENCY = 1;
    localparam int ROM_LATENCY   = 1;
    localparam int PIPE_LATENCY  = CACHE_LATENCY + ROM_LATENCY;

    localparam int COLS          = 80;
    localparam int ROWS          = 25;
    localparam int PIX_Y_START   = 32;
    localparam int PIX_Y_END     = PIX_Y_START + ROWS * 16;
    localparam int BURST_BYTES   = BURST_LEN * DATA_W / 8;
    localparam int GFX_FRAME_BYTES = 640 * 480 * 4;                       // 1228800
    localparam int FETCH_W       = $clog2(GFX_FRAME_BYTES + 1);
    localparam int BEAT_BYTES    = DATA_W / 8;
    localparam int LINE_BYTES    = COLS * 2;                              // 160
    localparam int FB_BYTES      = ROWS * LINE_BYTES;                     // 4000
    localparam int OFFSET_W      = $clog2(FRAME_BYTES);                   // byte offset in fb
    localparam int CHUNK_LSB     = $clog2(BURST_BYTES);
    localparam int CHUNK_W       = OFFSET_W - CHUNK_LSB;                  // burst index in fb
    localparam int BEAT_W        = $clog2(BURST_LEN);                     // beat index in burst
    localparam int LAST_CHUNK    = (FB_BYTES - 1) / BURST_BYTES;          // 62
    localparam int LAST_KEEP     = (FB_BYTES - LAST_CHUNK * BURST_BYTES)
                                 / BEAT_BYTES;                            // 8 beats

    logic soc_rst_n;
    logic vga_rst_n;

    logic        char_valid;
    logic        char_valid_delay;
    logic [15:0] char_data;        // [15:8]=BG/FG palette, [7:0]=ASCII
    logic [7:0]  color_index_delay;

    logic [2:0]  char_pixel_x;
    logic [3:0]  char_pixel_y;
    logic [2:0]  char_pixel_x_delay;
    logic [3:0]  char_pixel_y_delay;

    logic [7:0]  font_line_data;   // one 8-pixel row of the glyph
    logic [3:0]  pixel_color_index;
    logic [23:0] text_rgb;
    logic [23:0] pix_rgb;

    logic        pix_valid;
    logic        pix_data_req;
    logic [9:0]  pix_x;
    logic [9:0]  pix_y;

    logic        hsync;
    logic        vsync;
    logic [23:0] rgb;
    logic [9:0]  cnt_h;
    logic [9:0]  cnt_v;

    logic        data_reset;
    logic        line_start;
    logic [9:0]  line_y;

    logic              video_fifo_wr_rst_n;     // soc_clk domain
    logic              video_fifo_wr_en;
    logic [DATA_W-1:0] video_fifo_wr_data;
    logic              video_fifo_almost_full;
    logic              video_fifo_rd_rst_n;     // vga_clk domain
    logic              video_fifo_rd_en;
    logic [DATA_W-1:0] video_fifo_dout;
    logic              video_fifo_empty;

    logic              audio_fifo_rd_en;  // vga_clk domain
    logic [31:0]       audio_fifo_dout;
    logic              audio_fifo_empty;

    // ------------------------------------------------------------------
    // Reset: assert asynchronously, release synchronously to each
    // domain's clock.
    // ------------------------------------------------------------------

    logic [1:0] soc_rst_sync;

    always_ff @(posedge soc_clk or negedge rst_n) begin
        if (!rst_n)
            soc_rst_sync <= 2'b00;
        else
            soc_rst_sync <= {soc_rst_sync[0], 1'b1};
    end

    assign soc_rst_n = soc_rst_sync[1];

    logic [1:0] vga_rst_sync;

    always_ff @(posedge vga_clk or negedge rst_n) begin
        if (!rst_n)
            vga_rst_sync <= 2'b00;
        else
            vga_rst_sync <= {vga_rst_sync[0], 1'b1};
    end

    assign vga_rst_n = vga_rst_sync[1];

    // ------------------------------------------------------------------
    // Frame restart: data_reset (vga_clk) resets the FIFO read side
    // directly and, through a 2-flop synchronizer, the FIFO write side
    // and the fetch counters in soc_clk. The fetch also waits for the
    // vga_clk domain to leave reset. data_reset lasts a whole line, so
    // both FIFO sides are held in reset together for most of it.
    // ------------------------------------------------------------------

    // Registered, so the FIFO resets see a glitch-free signal.
    logic data_reset_q;

    always_ff @(posedge vga_clk or negedge vga_rst_n) begin
        if (!vga_rst_n)
            data_reset_q <= 1'b1;
        else
            data_reset_q <= data_reset;
    end

    assign video_fifo_rd_rst_n = vga_rst_n & ~data_reset_q;

    // fetch_run: vga_clk domain running and not in data_reset.
    logic       fetch_run;
    logic [1:0] fetch_run_sync;

    assign fetch_run = vga_rst_n & ~data_reset_q;

    always_ff @(posedge soc_clk or negedge soc_rst_n) begin
        if (!soc_rst_n) begin
            fetch_run_sync      <= 2'b00;
            video_fifo_wr_rst_n <= 1'b0;
        end else begin
            fetch_run_sync      <= {fetch_run_sync[0], fetch_run};
            video_fifo_wr_rst_n <= fetch_run_sync[1];
        end
    end

    // ------------------------------------------------------------------
    // Display mode, switched at frame restart (see the header).
    // ------------------------------------------------------------------

    logic [1:0] mode_vga_sync;
    logic       vga_mode;          // vga_clk: mode of the current frame
    logic [1:0] mode_soc_sync;
    logic       fetch_mode;        // soc_clk: mode of the current fetch

    always_ff @(posedge vga_clk or negedge vga_rst_n) begin
        if (!vga_rst_n) begin
            mode_vga_sync <= 2'b00;
            vga_mode      <= 1'b0;
        end else begin
            mode_vga_sync <= {mode_vga_sync[0], mode};
            if (data_reset && !data_reset_q)
                vga_mode <= mode_vga_sync[1];
        end
    end

    always_ff @(posedge soc_clk or negedge soc_rst_n) begin
        if (!soc_rst_n)
            mode_soc_sync <= 2'b00;
        else
            mode_soc_sync <= {mode_soc_sync[0], vga_mode};
    end

    // ------------------------------------------------------------------
    // Text cursor (see the header). The soc_clk cursor_t struct and
    // start_line travel as packed vectors: they are quasi-static
    // (uart_cmd writes), so per-bit synchronization is safe, and they are
    // latched when data_reset rises, like the mode.
    // ------------------------------------------------------------------

    gpu_pkg::cursor_t     cursor_sync_q0;
    gpu_pkg::cursor_t     cursor_sync_q1;
    gpu_pkg::cursor_t     cursor_v;        // vga_clk: cursor of the current frame
    logic [4:0]  start_line_sync_q0;
    logic [4:0]  start_line_sync_q1;
    logic [4:0]  start_line_v;    // vga_clk: scroll of the current frame
    logic [5:0]  fb_row_sum;      // start_line_v + screen row, 0 .. 48
    logic [4:0]  fb_row;          // frame buffer line shown at this screen row
    logic [23:0] blink_cnt;       // MSB = blink-shown phase
    logic [9:0]  text_y;          // pix_y - PIX_Y_START inside the char grid
    logic        cursor_on;       // cursor covers this pixel (T+0)
    logic        cursor_on_delay; // ... aligned at pixel_index_color (T+PIPE_LATENCY)

    always_ff @(posedge vga_clk or negedge vga_rst_n) begin
        if (!vga_rst_n) begin
            cursor_sync_q0     <= '0;
            cursor_sync_q1     <= '0;
            start_line_sync_q0 <= '0;
            start_line_sync_q1 <= '0;
        end else begin
            cursor_sync_q0     <= cursor;
            cursor_sync_q1     <= cursor_sync_q0;
            start_line_sync_q0 <= start_line;
            start_line_sync_q1 <= start_line_sync_q0;
        end
    end

    always_ff @(posedge vga_clk or negedge vga_rst_n) begin
        if (!vga_rst_n) begin
            cursor_v     <= '0;
            start_line_v <= '0;
        end else if (data_reset && !data_reset_q) begin
            cursor_v     <= cursor_sync_q1;
            start_line_v <= start_line_sync_q1;
        end
    end

    always_ff @(posedge vga_clk or negedge vga_rst_n) begin
        if (!vga_rst_n)
            blink_cnt <= '0;
        else
            blink_cnt <= blink_cnt + 24'd1;
    end

    assign text_y = pix_y - PIX_Y_START[9:0];

    // Screen row r shows frame buffer line (start_line + r) % ROWS, so the
    // cursor (a frame buffer line) is compared in frame buffer space:
    // hardware scroll moves it on screen with the text. The sum is at most
    // 48, so one conditional subtract does the modulo.
    assign fb_row_sum = {1'b0, start_line_v} + {1'b0, text_y[8:4]};
    assign fb_row     = (fb_row_sum >= 6'(ROWS)) ? fb_row_sum - 6'(ROWS)
                                                 : fb_row_sum[4:0];

    assign cursor_on = !vga_mode && char_valid
                    && (pix_x[9:3] == cursor_v.x)
                    && (fb_row == cursor_v.y)
                    && (char_pixel_y >= 4'd14)
                    && cursor_v.status[0]
                    && (!cursor_v.status[1] || blink_cnt[23]);

    // ------------------------------------------------------------------
    // Fetch frame data from external memory into the FIFO (soc_clk).
    // Almost full (1920 of 2048 words) leaves room for the bursts still in
    // flight when it rises; a beat arriving while the FIFO is full would
    // be dropped.
    // ------------------------------------------------------------------

    logic [FETCH_W-1:0] fetched_bytes;
    logic [ADDR_W-1:0]  fb_base;       // fb_addr latched for the current frame

    // Scroll start, from start_line: the chunk holding the first byte of
    // the line and the beats in front of it.
    logic [4:0]          start_row;
    logic [OFFSET_W-1:0] start_offset;
    logic [CHUNK_W-1:0]  start_chunk;
    logic [BEAT_W-1:0]   start_drop;   // beats to drop from the first burst, latched per frame

    assign start_row    = (start_line < 5'(ROWS)) ? start_line : 5'd0;
    assign start_offset = OFFSET_W'(start_row * LINE_BYTES);
    assign start_chunk  = start_offset[OFFSET_W-1:CHUNK_LSB];

    logic [CHUNK_W-1:0]  req_chunk;    // chunk of the next burst request
    logic [CHUNK_W-1:0]  rx_chunk;     // chunk of the burst being received
    logic [BEAT_W-1:0]   rx_beat;      // beat index inside that burst
    logic                rx_first;     // receiving the first burst of the frame

    always_ff @(posedge soc_clk or negedge soc_rst_n) begin
        if (!soc_rst_n)
            fb_addr <= {FB_ADDR_RESET[31:6], 6'b0};
        else if (fb_addr_we)
            fb_addr <= {fb_addr_wdata[31:6], 6'b0};
    end

    // video_fifo_wr_rst_n is low for most of the data_reset line (and after
    // reset), so the frame always starts from the latest fb_addr.
    // start_line and the mode are sampled the same way.
    always_ff @(posedge soc_clk) begin
        if (!video_fifo_wr_rst_n) begin
            fb_base    <= ADDR_W'(fb_addr);
            fetch_mode <= mode_soc_sync[1];
            start_drop <= start_offset[CHUNK_LSB-1:$clog2(BEAT_BYTES)];
        end
    end

    // Text: scrolled chunk sequence; graphics: linear from fb_base.
    assign data_req  = video_fifo_wr_rst_n && data_ready && !video_fifo_almost_full
                    && (fetched_bytes < (fetch_mode ? FETCH_W'(GFX_FRAME_BYTES)
                                                    : FETCH_W'(FRAME_BYTES)));
    assign data_addr = fb_base + (fetch_mode ? ADDR_W'(fetched_bytes)
                                             : ADDR_W'({req_chunk, CHUNK_LSB'(0)}));

    // Request side: start_chunk, start_chunk + 1, ..., LAST_CHUNK, 0, 1, ...
    always_ff @(posedge soc_clk) begin
        if (!video_fifo_wr_rst_n)
            req_chunk <= start_chunk;
        else if (data_req)
            req_chunk <= (req_chunk == CHUNK_W'(LAST_CHUNK)) ? '0 : req_chunk + 1'b1;
    end

    // Receive side: bursts return in request order, so the same chunk
    // sequence, advanced on the last beat of each burst.
    always_ff @(posedge soc_clk) begin
        if (!video_fifo_wr_rst_n) begin
            rx_chunk <= start_chunk;
            rx_beat  <= '0;
            rx_first <= 1'b1;
        end else if (data_valid) begin
            rx_beat <= rx_beat + 1'b1;
            if (rx_beat == BEAT_W'(BURST_LEN - 1)) begin
                rx_first <= 1'b0;
                rx_chunk <= (rx_chunk == CHUNK_W'(LAST_CHUNK)) ? '0 : rx_chunk + 1'b1;
            end
        end
    end

    // Graphics packer: drop X, 4 beats {X, B, G, R} -> 3 FIFO words.
    // gfx_hold is the previous beat's {B, G, R}; its bytes not yet written
    // complete the current word (3 bytes after beat 0, 2 after beat 1,
    // 1 after beat 2, none after beat 3).
    logic [1:0]  gfx_wr_phase;
    logic [23:0] gfx_hold;
    logic [31:0] gfx_wr_word;

    assign gfx_wr_phase = rx_beat[1:0];

    always_ff @(posedge soc_clk) begin
        if (data_valid)
            gfx_hold <= data_in[23:0];
    end

    always_comb begin
        case (gfx_wr_phase)
            2'd1:    gfx_wr_word = {data_in[7:0],  gfx_hold[23:0]};   // R1  B0  G0  R0
            2'd2:    gfx_wr_word = {data_in[15:0], gfx_hold[23:8]};   // G2  R2  B1  G1
            default: gfx_wr_word = {data_in[23:0], gfx_hold[23:16]};  // B3  G3  R3  B2
        endcase
    end

    assign video_fifo_wr_data = fetch_mode ? gfx_wr_word : data_in;

    // Text: drop the beats before start_line in the first burst, and the
    // beats past the frame buffer end in the last chunk. Graphics: write
    // on beats 1..3 of each group of 4 (see the packer).
    assign video_fifo_wr_en = data_valid
                           && (fetch_mode
                               ? (gfx_wr_phase != 2'd0)
                               : (!(rx_first && rx_beat < start_drop)
                                  && !(rx_chunk == CHUNK_W'(LAST_CHUNK) && int'(rx_beat) >= LAST_KEEP)));

    always_ff @(posedge soc_clk or negedge video_fifo_wr_rst_n) begin
        if (!video_fifo_wr_rst_n)
            fetched_bytes <= '0;
        else if (data_req)
            fetched_bytes <= fetched_bytes + FETCH_W'(BURST_BYTES);
    end

    async_fifo u_video_fifo (
        .wr_clk         (soc_clk),
        .wr_rst_n       (video_fifo_wr_rst_n),
        .wr_data        (video_fifo_wr_data),
        .wr_en          (video_fifo_wr_en),
        .wr_full        (),
        .wr_almost_full (video_fifo_almost_full),
        .rd_clk         (vga_clk),
        .rd_rst_n       (video_fifo_rd_rst_n),
        .rd_en          (video_fifo_rd_en),
        .rd_empty       (video_fifo_empty),
        .rd_data        (video_fifo_dout)
    );

    // ------------------------------------------------------------------
    // Audio FIFO: 32-bit stereo samples from uart_cmd (soc_clk), read in
    // vga_clk for the HDMI audio sample packets. Same IP as the video FIFO
    // (2048 words = 42.7 ms at 48 kHz, almost full at 1920). Not flushed
    // per frame: it is reset only with the display.
    //
    // hdmi_ctrl pops 48000 samples per second (1 or 2 per line) for its
    // audio sample packets, and sends silence while the FIFO is empty.
    // ------------------------------------------------------------------

    async_fifo u_audio_fifo (
        .wr_clk         (soc_clk),
        .wr_rst_n       (soc_rst_n),
        .wr_data        (audio_wr_data),
        .wr_en          (audio_wr_en),
        .wr_full        (),
        .wr_almost_full (audio_almost_full),
        .rd_clk         (vga_clk),
        .rd_rst_n       (vga_rst_n),
        .rd_en          (audio_fifo_rd_en),
        .rd_empty       (audio_fifo_empty),
        .rd_data        (audio_fifo_dout)
    );

    // ------------------------------------------------------------------
    // Char cache: one text row, refilled from the FIFO in the horizontal
    // blanking before the first scanline of each row.
    // ------------------------------------------------------------------

    logic              fill_start;
    logic              fill_active;
    logic [6:0]        fill_index;        // 0 .. COLS-1
    logic              fill_half;         // 0: pop a new word, 1: its upper char
    logic              fill_pop_delay;    // video_fifo_dout holds the word popped last cycle
    logic [DATA_W-1:0] fill_word;         // popped word, shifted right 16 per cycle
    logic              fill_we;
    logic [6:0]        fill_index_delay;

    logic [15:0] char_cache [0:COLS-1];

    assign fill_start = line_start
                     && !vga_mode
                     && (line_y >= PIX_Y_START[9:0])
                     && (line_y <  PIX_Y_END[9:0])
                     && (line_y[3:0] == PIX_Y_START[3:0]);

    always_ff @(posedge vga_clk or negedge vga_rst_n) begin
        if (!vga_rst_n) begin
            fill_active <= 1'b0;
            fill_index  <= '0;
            fill_half   <= 1'b0;
        end else if (fill_start) begin
            fill_active <= 1'b1;
            fill_index  <= '0;
            fill_half   <= 1'b0;
        end else if (fill_active) begin
            fill_active <= (fill_index != 7'(COLS - 1));
            fill_index  <= fill_index + 1'b1;
            fill_half   <= ~fill_half;
        end
    end

    // Text: one 32-bit pop holds two chars, pop on every other fill cycle.
    // Graphics: see gfx_pop.
    logic gfx_pop;

    assign video_fifo_rd_en = vga_mode ? gfx_pop : (fill_active && !fill_half);

    data_delay #(.WIDTH(1), .DELAY(1)) data_delay_for_fill_pop (
        .clk      (vga_clk),
        .in_data  (video_fifo_rd_en),
        .out_data (fill_pop_delay)
    );

    // Load the popped word (FIFO read latency 1), then shift the upper
    // char down, so fill_word[15:0] is the next char on every cycle.
    always_ff @(posedge vga_clk) begin
        if (fill_pop_delay)
            fill_word <= video_fifo_dout;
        else
            fill_word <= fill_word >> 16;
    end

    // pop -> video_fifo_dout -> fill_word: the cache write runs 2 cycles behind
    // the fill counter.
    data_delay #(.WIDTH(1 + 7), .DELAY(2)) data_delay_for_fill (
        .clk      (vga_clk),
        .in_data  ({fill_active, fill_index}),
        .out_data ({fill_we,     fill_index_delay})
    );

    always_ff @(posedge vga_clk) begin
        if (fill_we)
            char_cache[fill_index_delay] <= fill_word[15:0];
    end

    // Display read, CACHE_LATENCY = 1.
    always_ff @(posedge vga_clk) begin
        char_data <= char_cache[pix_x[9:3]];
    end

    // ------------------------------------------------------------------
    // Graphics pixels: 4 pixels per 3 FIFO words (see the header).
    // ------------------------------------------------------------------

    logic [1:0]        gfx_phase;   // pix_x[1:0] of last cycle's request
    logic [DATA_W-1:0] gfx_prev;    // video_fifo_dout one cycle earlier
    logic [23:0]       gfx_bytes;   // {byte 2, byte 1, byte 0} of the pixel
    logic [23:0]       gfx_rgb;

    assign gfx_pop = pix_data_req && (pix_x[1:0] != 2'd3);

    always_ff @(posedge vga_clk) begin
        gfx_phase <= pix_x[1:0];
        gfx_prev  <= video_fifo_dout;
    end

    // video_fifo_dout is the word popped for this pixel (phases 0..2) or, on
    // phase 3, still word 2; gfx_prev is the word popped for the previous
    // pixel.
    always_comb begin
        case (gfx_phase)
            2'd0:    gfx_bytes = video_fifo_dout[23:0];                           // b2  b1  b0
            2'd1:    gfx_bytes = {video_fifo_dout[15:0], gfx_prev[31:24]};        // b5  b4  b3
            2'd2:    gfx_bytes = {video_fifo_dout[7:0],  gfx_prev[31:16]};        // b8  b7  b6
            default: gfx_bytes = video_fifo_dout[31:8];                           // b11 b10 b9
        endcase
    end

    // Lowest byte is R: {R, G, B} = {byte 0, byte 1, byte 2}.
    always_ff @(posedge vga_clk) begin
        gfx_rgb <= {gfx_bytes[7:0], gfx_bytes[15:8], gfx_bytes[23:16]};
    end

    assign pix_rgb = vga_mode ? gfx_rgb : text_rgb;

    // ------------------------------------------------------------------
    // Pipeline alignment delays (all clocked by vga_clk).
    // ------------------------------------------------------------------

    data_delay #(.WIDTH(1), .DELAY(PIPE_LATENCY)) data_delay_for_char_valid (
        .clk      (vga_clk),
        .in_data  (char_valid),
        .out_data (char_valid_delay)
    );

    data_delay #(.WIDTH(1), .DELAY(PIPE_LATENCY)) data_delay_for_cursor (
        .clk      (vga_clk),
        .in_data  (cursor_on),
        .out_data (cursor_on_delay)
    );

    data_delay #(.WIDTH(3), .DELAY(PIPE_LATENCY)) data_delay_for_char_pixel_x (
        .clk      (vga_clk),
        .in_data  (char_pixel_x),
        .out_data (char_pixel_x_delay)
    );

    // Meets char_data at the ROM address input.
    data_delay #(.WIDTH(4), .DELAY(CACHE_LATENCY)) data_delay_for_char_pixel_y (
        .clk      (vga_clk),
        .in_data  (char_pixel_y),
        .out_data (char_pixel_y_delay)
    );

    // char_data is already CACHE_LATENCY late; only the ROM latency remains.
    data_delay #(.WIDTH(8), .DELAY(ROM_LATENCY)) data_delay_for_color_index (
        .clk      (vga_clk),
        .in_data  (char_data[15:8]),
        .out_data (color_index_delay)
    );

    // ------------------------------------------------------------------
    // Display pipeline.
    // ------------------------------------------------------------------

    vga_ctrl #(
        .PIX_REQ_OFFSET (PIPE_LATENCY)
    ) u_vga_ctrl (
        .clk            (vga_clk),
        .rst_n          (vga_rst_n),
        .in_rgb         (pix_rgb),
        .cnt_h          (cnt_h),
        .cnt_v          (cnt_v),
        .hsync          (hsync),
        .vsync          (vsync),
        .pix_valid      (pix_valid),
        .pix_data_req   (pix_data_req),
        .pix_x          (pix_x),
        .pix_y          (pix_y),
        .out_rgb        (rgb),
        .line_start     (line_start),
        .line_y         (line_y),
        .data_reset     (data_reset)
    );

    hdmi_ctrl u_hdmi_ctrl (
        .clk_1x         (vga_clk),
        .clk_5x         (vga_clk5x),
        .rst_n          (vga_rst_n),
        .h_cnt          (cnt_h),
        .v_cnt          (cnt_v),
        .rgb_r          (rgb[23:16]),
        .rgb_g          (rgb[15:8]),
        .rgb_b          (rgb[7:0]),
        .hsync          (hsync),
        .vsync          (vsync),
        .de             (pix_valid),
        .audio_rd_en    (audio_fifo_rd_en),
        .audio_rd_data  (audio_fifo_dout),
        .audio_rd_empty (audio_fifo_empty),
        .hdmi_clk_p     (tmds_clk_p),
        .hdmi_clk_n     (tmds_clk_n),
        .hdmi_r_p       (tmds_data_p[2]),
        .hdmi_r_n       (tmds_data_n[2]),
        .hdmi_g_p       (tmds_data_p[1]),
        .hdmi_g_n       (tmds_data_n[1]),
        .hdmi_b_p       (tmds_data_p[0]),
        .hdmi_b_n       (tmds_data_n[0])
    );

    pixel_to_char #(
        .PIX_Y_START (PIX_Y_START),
        .ROWS        (ROWS),
        .COLS        (COLS)
    ) u_pixel_to_char (
        .pix_req      (pix_data_req),
        .pix_x        (pix_x),
        .pix_y        (pix_y),
        .char_valid   (char_valid),
        .char_index   (),
        .char_pixel_x (char_pixel_x),
        .char_pixel_y (char_pixel_y)
    );

    font_rom #(.READ_LATENCY(ROM_LATENCY)) u_font_rom (
        .clk     (vga_clk),
        .address ({char_data[7:0], char_pixel_y_delay}),
        .q       (font_line_data)
    );

    pixel_index_color u_pixel_index_color (
        .valid          (char_valid_delay),
        .cursor_on      (cursor_on_delay),
        .font_line_data (font_line_data),
        .char_pix_x     (char_pixel_x_delay),
        .bg_fg_index    (color_index_delay),
        .color_index    (pixel_color_index)
    );

    index_color_to_rgb u_index_color_to_rgb (
        .color_index (pixel_color_index),
        .color_rgb   (text_rgb)
    );

endmodule
