// Text-mode display engine: 80x25 chars, 640x480 @ 60 Hz over HDMI (DVI).
//
// Clocks come from top (clk_soc / clk_vga PLLs):
// soc_clk   : 100 MHz soc clock      (DDR fetch, FIFO write side)
// vga_clk   : 25 MHz pixel clock
// vga_clk5x : 125 MHz serial clock   (for the TMDS serializers)
//
// rst_n is asynchronous, active low, and must be held low until both PLLs
// have locked; it is synchronized separately into each clock domain.
//
// Char data is read from external memory (DDR: 64-byte bursts, long read
// latency) in the soc_clk domain and handed to the vga_clk domain through
// an async FIFO (512 x 32-bit) instead of being addressed randomly:
//
//   - vga_ctrl.data_reset (last line of the frame) resets both sides of
//     the FIFO and, through a synchronizer, the fetch address in soc_clk,
//     so every frame restarts at address 0.
//   - each soc_clk cycle data_req is 1 (memory ready, FIFO not almost
//     full, fewer than FRAME_BYTES fetched), one burst (BURST_LEN beats of
//     32 bits = 64 bytes) is requested from external memory
//     (data_req/data_addr); the beats come back on data_in/data_valid and
//     are pushed into the FIFO. A frame fetches 4096 bytes, only the first
//     4000 (80x25 chars x 2 bytes) are displayed; the 96-byte tail is
//     discarded by data_reset.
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
// Pipeline, from pix_x/pix_y (T+0) to pix_rgb:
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
    parameter  int ADDR_W      = 12,   // byte address
    parameter  int BURST_LEN   = 16,   // beats per burst
    parameter  int FRAME_BYTES = 4096,
    localparam int DATA_W      = 32    // two chars per beat
) (
    input  logic              soc_clk,
    input  logic              vga_clk,
    input  logic              vga_clk5x,
    input  logic              rst_n,

    // external memory burst read port (clocked by soc_clk):
    input  logic              data_ready,
    output logic              data_req,
    output logic [ADDR_W-1:0] data_addr,
    input  logic [DATA_W-1:0] data_in,
    input  logic              data_valid,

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
    localparam int FETCH_W       = $clog2(FRAME_BYTES + 1);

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
    logic [23:0] pix_rgb;

    logic        pix_valid;
    logic        pix_data_req;
    logic [9:0]  pix_x;
    logic [9:0]  pix_y;

    logic        hsync;
    logic        vsync;
    logic [23:0] rgb;

    logic        data_reset;
    logic        line_start;
    logic [9:0]  line_y;

    logic              fifo_wr_rst_n;     // soc_clk domain
    logic              fifo_almost_full;
    logic              fifo_rd_rst_n;     // vga_clk domain
    logic              fifo_rd_en;
    logic [DATA_W-1:0] fifo_dout;
    logic              fifo_empty;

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

    assign fifo_rd_rst_n = vga_rst_n & ~data_reset_q;

    // fetch_run: vga_clk domain running and not in data_reset.
    logic       fetch_run;
    logic [1:0] fetch_run_sync;

    assign fetch_run = vga_rst_n & ~data_reset_q;

    always_ff @(posedge soc_clk or negedge soc_rst_n) begin
        if (!soc_rst_n) begin
            fetch_run_sync <= 2'b00;
            fifo_wr_rst_n  <= 1'b0;
        end else begin
            fetch_run_sync <= {fetch_run_sync[0], fetch_run};
            fifo_wr_rst_n  <= fetch_run_sync[1];
        end
    end

    // ------------------------------------------------------------------
    // Fetch char data from external memory into the FIFO (soc_clk).
    // Almost full (448 of 512 words) leaves room for the bursts still in
    // flight when it rises; a beat arriving while the FIFO is full would
    // be dropped.
    // ------------------------------------------------------------------

    logic [FETCH_W-1:0] fetched_bytes;

    assign data_req = fifo_wr_rst_n && data_ready && !fifo_almost_full
                   && (fetched_bytes < FETCH_W'(FRAME_BYTES));

    always_ff @(posedge soc_clk or negedge fifo_wr_rst_n) begin
        if (!fifo_wr_rst_n) begin
            data_addr     <= '0;
            fetched_bytes <= '0;
        end else if (data_req) begin
            data_addr     <= data_addr     + ADDR_W'(BURST_BYTES);
            fetched_bytes <= fetched_bytes + FETCH_W'(BURST_BYTES);
        end
    end

    async_fifo u_fifo (
        .wr_clk         (soc_clk),
        .wr_rst_n       (fifo_wr_rst_n),
        .wr_data        (data_in),
        .wr_en          (data_valid),
        .wr_full        (),
        .wr_almost_full (fifo_almost_full),
        .rd_clk         (vga_clk),
        .rd_rst_n       (fifo_rd_rst_n),
        .rd_en          (fifo_rd_en),
        .rd_empty       (fifo_empty),
        .rd_data        (fifo_dout)
    );

    // ------------------------------------------------------------------
    // Char cache: one text row, refilled from the FIFO in the horizontal
    // blanking before the first scanline of each row.
    // ------------------------------------------------------------------

    logic              fill_start;
    logic              fill_active;
    logic [6:0]        fill_index;        // 0 .. COLS-1
    logic              fill_half;         // 0: pop a new word, 1: its upper char
    logic              fill_pop_delay;    // fifo_dout holds the word popped last cycle
    logic [DATA_W-1:0] fill_word;         // popped word, shifted right 16 per cycle
    logic              fill_we;
    logic [6:0]        fill_index_delay;

    logic [15:0] char_cache [0:COLS-1];

    assign fill_start = line_start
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

    // One 32-bit pop holds two chars: pop on every other fill cycle.
    assign fifo_rd_en = fill_active && !fill_half;

    data_delay #(.WIDTH(1), .DELAY(1)) data_delay_for_fill_pop (
        .clk      (vga_clk),
        .in_data  (fifo_rd_en),
        .out_data (fill_pop_delay)
    );

    // Load the popped word (FIFO read latency 1), then shift the upper
    // char down, so fill_word[15:0] is the next char on every cycle.
    always_ff @(posedge vga_clk) begin
        if (fill_pop_delay)
            fill_word <= fifo_dout;
        else
            fill_word <= fill_word >> 16;
    end

    // pop -> fifo_dout -> fill_word: the cache write runs 2 cycles behind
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
    // Pipeline alignment delays (all clocked by vga_clk).
    // ------------------------------------------------------------------

    data_delay #(.WIDTH(1), .DELAY(PIPE_LATENCY)) data_delay_for_char_valid (
        .clk      (vga_clk),
        .in_data  (char_valid),
        .out_data (char_valid_delay)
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
        .clk_1x     (vga_clk),
        .clk_5x     (vga_clk5x),
        .rst_n      (vga_rst_n),
        .rgb_r      (rgb[23:16]),
        .rgb_g      (rgb[15:8]),
        .rgb_b      (rgb[7:0]),
        .hsync      (hsync),
        .vsync      (vsync),
        .de         (pix_valid),
        .hdmi_clk_p (tmds_clk_p),
        .hdmi_clk_n (tmds_clk_n),
        .hdmi_r_p   (tmds_data_p[2]),
        .hdmi_r_n   (tmds_data_n[2]),
        .hdmi_g_p   (tmds_data_p[1]),
        .hdmi_g_n   (tmds_data_n[1]),
        .hdmi_b_p   (tmds_data_p[0]),
        .hdmi_b_n   (tmds_data_n[0])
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
        .font_line_data (font_line_data),
        .char_pix_x     (char_pixel_x_delay),
        .bg_fg_index    (color_index_delay),
        .color_index    (pixel_color_index)
    );

    index_color_to_rgb u_index_color_to_rgb (
        .color_index (pixel_color_index),
        .color_rgb   (pix_rgb)
    );

endmodule
