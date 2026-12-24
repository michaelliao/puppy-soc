`timescale 1ns/1ps

// Integration test for the HDMI display top with the frame buffer in DDR3.
// The Gowin DDR PLL and DDR3 IP are replaced by the behavioural models in
// gowin_ddr_models.svh (64 KB of random data, read latency, random
// cmd_ready back-pressure). Drives the 50 MHz board clock, releases
// reset, then:
//   - checks hsync/vsync timing (negative polarity) and the pix_data_req
//     lead (PIPE_LATENCY),
//   - compares every pixel of the whole first frame, and the first text
//     rows of the second frame, against a reference model computed
//     directly from the DDR model memory at fb_addr and the font ROM.
//   - runs the UART protocol (uart_cmd) while the display fetches from
//     DDR: 64-byte reads / writes, error replies, resync after an unknown
//     opcode or a partial command, and set-fb in the middle of frame 0;
//     frame 0 must still come from the old address, frame 1 (part of
//     which was written over the UART) from the new one,
//   - audio play (06 A3..A0) over the UART, also during frame 0: each
//     play writes the 1024 bytes from DDR into the audio FIFO as 256
//     32-bit words, misaligned / out-of-range addresses are rejected, and
//     plays sent faster than hdmi_ctrl drains the FIFO (48000 words/s)
//     stop at the almost-full limit (1920 words) and reply 01 after the
//     timeout; every word hdmi_ctrl pops must be the next word written,
//   - checks the FIFO never underflows, and that a frame fetches exactly
//     4096 bytes; with start_line = 0 the 32 bytes past the frame buffer
//     end are dropped, leaving 64 bytes (16 words) for data_reset,
//   - hardware scroll: set-line (04 LL) over the UART, 25 rejected, then
//     frame 2 runs with start_line = 23 (odd, so the
//     first burst drops 32 bytes too, and the frame buffer wraps after two
//     text rows) and is compared pixel-exact; 8 words are left over,
//   - display mode: set-mode (05 MM) over the UART, 02 rejected, then
//     frame 3 runs in graphics mode (640x480, 4 bytes per pixel, RGBX) and is
//     compared pixel-exact against the DDR model; it fetches exactly
//     1228800 bytes in sequential bursts and leaves nothing in the FIFO.
//     Frame 4 is back in text mode.
//   - text cursor: set-cursor (07 XX YY SS) over the UART, out-of-range
//     x / y / status rejected, then frame 5 runs with a steady cursor at
//     column 10, frame buffer line 3. start_line is still 23, so the
//     cursor shows at screen row 5 -- the cursor is frame buffer
//     referenced and hardware scroll moves it with the text. The cell's
//     last two glyph rows paint in the foreground color, compared
//     pixel-exact (the reference model composites the cursor). Frames
//     6 / 7 re-check with a blinking cursor forced into the shown /
//     hidden blink phase (a natural half period, ~0.34 s, is far beyond
//     this testbench).
//
// The DDR model holds only 64 KB (addresses alias), so the 1200 KB graphics
// frame repeats the model memory; the reference model aliases the same way,
// and the burst monitor checks the full graphics address sequence.

`include "gowin_ddr_models.svh"

module top_tb;

    localparam int H_SYNC  = 96;
    localparam int H_BACK  = 48;
    localparam int H_SIZE  = 640;
    localparam int H_TOTAL = 800;
    localparam int V_SYNC  = 2;
    localparam int V_BACK  = 33;
    localparam int V_TOTAL = 525;

    localparam int PIX_Y_START  = 32;
    localparam int PIX_Y_END    = PIX_Y_START + 25 * 16;
    localparam int PIPE_LATENCY = 2;   // must match display_engine.PIPE_LATENCY

    localparam logic [31:0] FB_ADDR_0 = 32'h0000_2340;  // 64-byte aligned
    localparam logic [31:0] FB_ADDR_1 = 32'h0000_8000;

    // UART much faster than on hardware, so the commands fit in a frame.
    localparam int  BIT_TICKS     = 20;                     // soc_clk cycles per bit
    localparam int  BAUD_RATE     = 100_000_000 / BIT_TICKS;
    localparam int  TIMEOUT_TICKS = 4000;                   // 20 byte-times
    localparam real BIT_NS        = 10.0 * BIT_TICKS;

    logic       sys_clk = 1'b0;
    logic       sys_rst_n;
    logic       rx = 1'b1;
    logic       tx;
    logic       tmds_clk_p;
    logic       tmds_clk_n;
    logic [2:0] tmds_data_p;
    logic [2:0] tmds_data_n;
    wire [15:0] dq;
    wire [1:0]  dqs_p, dqs_n;
    int         errors = 0;

    top #(
        .FB_ADDR       (FB_ADDR_0),
        .BAUD_RATE     (BAUD_RATE),
        .TIMEOUT_TICKS (TIMEOUT_TICKS)
    ) dut (
        .sys_clk       (sys_clk),
        .sys_rst_n     (sys_rst_n),
        .rx            (rx),
        .tx            (tx),
        .O_ddr_addr    (),
        .O_ddr_ba      (),
        .O_ddr_cs_n    (),
        .O_ddr_ras_n   (),
        .O_ddr_cas_n   (),
        .O_ddr_we_n    (),
        .O_ddr_clk_p   (),
        .O_ddr_clk_n   (),
        .O_ddr_cke     (),
        .O_ddr_odt     (),
        .O_ddr_reset_n (),
        .O_ddr_dqm     (),
        .IO_ddr_dq     (dq),
        .IO_ddr_dqs_p  (dqs_p),
        .IO_ddr_dqs_n  (dqs_n),
        .tmds_clk_p    (tmds_clk_p),
        .tmds_clk_n    (tmds_clk_n),
        .tmds_data_p   (tmds_data_p),
        .tmds_data_n   (tmds_data_n)
    );

    // 50 MHz board clock.
    always #10 sys_clk = ~sys_clk;

    // Convenience aliases into the design hierarchy.
    wire        soc_clk   = dut.soc_clk;
    wire        vga_clk   = dut.u_display_engine.vga_clk;
    wire        hsync     = dut.u_display_engine.hsync;
    wire        vsync     = dut.u_display_engine.vsync;
    wire        pix_valid = dut.u_display_engine.pix_valid;
    wire        pix_req   = dut.u_display_engine.pix_data_req;
    wire [9:0]  pix_x     = dut.u_display_engine.pix_x;
    wire [23:0] rgb       = dut.u_display_engine.rgb;
    wire [9:0]  cnt_h     = dut.u_display_engine.u_vga_ctrl.cnt_h;
    wire [9:0]  cnt_v     = dut.u_display_engine.u_vga_ctrl.cnt_v;
    wire        video_fifo_rd    = dut.u_display_engine.video_fifo_rd_en;
    wire        video_fifo_empty = dut.u_display_engine.video_fifo_empty;

    int video_fifo_underflows = 0;
    always @(posedge vga_clk) begin
        if (video_fifo_rd && video_fifo_empty) video_fifo_underflows++;
    end

    // Audio FIFO end to end: every word hdmi_ctrl pops (vga_clk, data one
    // cycle after the pop) must be the next word uart_cmd wrote (soc_clk).
    logic [31:0] audio_written [$];
    int          audio_pops     = 0;
    int          audio_mismatch = 0;
    logic        audio_pop_q    = 1'b0;

    always @(posedge soc_clk) begin
        if (dut.u_display_engine.u_audio_fifo.wr_en && !dut.u_display_engine.u_audio_fifo.wr_full)
            audio_written.push_back(dut.u_display_engine.u_audio_fifo.wr_data);
    end

    always @(posedge vga_clk) begin
        #1;
        if (audio_pop_q) begin
            if (audio_written.size() == 0 ||
                dut.u_display_engine.audio_fifo_dout !== audio_written.pop_front())
                audio_mismatch++;
            audio_pops++;
        end
        audio_pop_q = dut.u_display_engine.audio_fifo_rd_en && !dut.u_display_engine.audio_fifo_empty;
    end

    // Every display burst must stay inside the frame buffer it was issued for;
    // in graphics mode the bursts must be sequential from fb_base.
    int bad_addr = 0;
    int gfx_bursts = 0;
    always @(posedge soc_clk) begin
        if (!dut.u_display_engine.video_fifo_wr_rst_n) begin
            gfx_bursts = 0;
        end else if (dut.disp_req && dut.ddr_ready) begin
            if (dut.ddr_addr[5:0] != 6'd0 ||
                dut.ddr_addr <  dut.u_display_engine.fb_base ||
                dut.ddr_addr >= dut.u_display_engine.fb_base +
                                (dut.u_display_engine.fetch_mode ? 1228800 : 4096) ||
                (dut.u_display_engine.fetch_mode &&
                 dut.ddr_addr != dut.u_display_engine.fb_base + 64 * gfx_bursts)) begin
                if (bad_addr < 5) $error("FAIL burst address %h", dut.ddr_addr);
                bad_addr++;
            end
            if (dut.u_display_engine.fetch_mode) gfx_bursts++;
        end
    end

    // Reference palette.
    logic [3:0]  ref_index;
    logic [23:0] ref_palette_rgb;

    index_color_to_rgb ref_palette (
        .color_index (ref_index),
        .color_rgb   (ref_palette_rgb)
    );

    task automatic step_to(input int target_h, input int target_v);
        forever begin
            @(posedge vga_clk); #1;
            if (cnt_h === target_h[9:0] && cnt_v === target_v[9:0]) return;
        end
    endtask

    task automatic expect_eq(input string name, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $error("FAIL %s: got=%0h expected=%0h", name, got, exp);
            errors++;
        end else begin
            $display("PASS %s = %0h", name, got);
        end
    endtask

    // Reference model for screen pixel (x, y), straight from DDR memory.
    // Char n is the 16-bit little-endian word at byte fb + 2n; the model
    // holds 16 bytes per entry, lowest address in the LSBs.
    logic [31:0] ref_fb;
    int          ref_start = 0;   // start_line of the frame being checked
    logic        ref_mode  = 0;   // 0 = text, 1 = graphics
    logic        ref_cursor = 0;  // cursor shown in the frame being checked
    logic [6:0]  ref_cur_x  = 0;
    logic [4:0]  ref_cur_y  = 0;

    function automatic logic [7:0] mem_byte(input logic [31:0] a);
        logic [127:0] beat;
        beat = dut.u_ddr_ctrl.u_ddr3.mem[a[15:4]];
        return beat[a[3:0] * 8 +: 8];
    endfunction

    // Graphics pixel (x, y): bytes R, G, B, X at fb + 4 * (640 * y + x); X is ignored.
    function automatic logic [23:0] gfx_pixel(input int x, input int y);
        logic [31:0] a;
        a = ref_fb + 4 * (640 * y + x);
        return {mem_byte(a), mem_byte(a + 1), mem_byte(a + 2)};
    endfunction

    function automatic logic [15:0] cell_data(input int x, input int y);
        int           idx;
        logic [31:0]  byte_addr;
        logic [127:0] beat;
        idx       = (((y - PIX_Y_START) / 16 + ref_start) % 25) * 80 + x / 8;
        byte_addr = ref_fb + 2 * idx;
        beat      = dut.u_ddr_ctrl.u_ddr3.mem[byte_addr[15:4]];
        return beat[byte_addr[3:0] * 8 +: 16];
    endfunction

    function automatic logic glyph_bit(input int x, input int y);
        logic [15:0] cd;
        logic [7:0]  line;
        cd   = cell_data(x, y);
        line = dut.u_display_engine.u_font_rom.mem[{cd[7:0], 4'((y - PIX_Y_START) % 16)}];
        return line[7 - (x % 8)];
    endfunction

    function automatic logic [3:0] expected_index(input int x, input int y);
        logic [15:0] cd;
        logic        cur;
        if (y < PIX_Y_START || y >= PIX_Y_END) return 4'd0;
        cd  = cell_data(x, y);
        // The cursor is frame buffer referenced: screen row r shows frame
        // buffer line (ref_start + r) % 25, and the cursor sits on its
        // frame buffer line wherever the scroll shows it.
        cur = ref_cursor && (x / 8 == int'(ref_cur_x))
                       && (((y - PIX_Y_START) / 16 + ref_start) % 25 == int'(ref_cur_y))
                       && ((y - PIX_Y_START) % 16 >= 14);
        return (glyph_bit(x, y) || cur) ? cd[11:8] : cd[15:12];   // FG : BG
    endfunction

    // Compare every active pixel of screen lines [y_from, y_to) against the
    // reference model. Starts at the next occurrence of line y_from.
    task automatic check_band(input string name, input int y_from, input int y_to);
        int checked, fg_count, pix_err;
        int x, y;
        logic [23:0] exp_rgb;
        checked  = 0;
        fg_count = 0;
        pix_err  = 0;
        step_to(0, V_SYNC + V_BACK + y_from);
        while (cnt_v >= V_SYNC + V_BACK + y_from && cnt_v < V_SYNC + V_BACK + y_to) begin
            if (pix_valid) begin
                x = cnt_h - (H_SYNC + H_BACK);
                y = cnt_v - (V_SYNC + V_BACK);
                if (!ref_mode) ref_index = expected_index(x, y);
                #0.1;
                exp_rgb = ref_mode ? gfx_pixel(x, y) : ref_palette_rgb;
                if (rgb !== exp_rgb) begin
                    if (pix_err < 10)
                        $error("FAIL %s pixel (%0d,%0d): rgb=%h expected=%h",
                               name, x, y, rgb, exp_rgb);
                    pix_err++;
                end
                // Non-vacuous: glyph pixels in text, non-black in graphics.
                if (ref_mode ? (exp_rgb != 24'd0)
                             : (y >= PIX_Y_START && y < PIX_Y_END && glyph_bit(x, y)))
                    fg_count++;
                checked++;
            end
            @(posedge vga_clk); #1;
        end
        $display("INFO %s: compared %0d pixels, %0d foreground (glyph) pixels",
                 name, checked, fg_count);
        expect_eq({name, " pixel mismatches"}, pix_err, 0);
        if (fg_count == 0) begin
            $error("FAIL %s: no glyph pixels in checked band (vacuous test)", name);
            errors++;
        end
    endtask

    // ------------------------------------------------------------------
    // UART host.
    // ------------------------------------------------------------------

    task automatic send_byte(input logic [7:0] b);
        rx = 1'b0;
        #(BIT_NS);
        for (int i = 0; i < 8; i++) begin
            rx = b[i];
            #(BIT_NS);
        end
        rx = 1'b1;
        #(BIT_NS);
    endtask

    task automatic send_addr(input logic [31:0] a);
        for (int i = 3; i >= 0; i--) send_byte(a[i*8 +: 8]);
    endtask

    // --- reference CRC-32 (MPEG-2), as the host runs it ---
    //
    // Same value rtl/crc.sv holds after the same bytes; catalog-checked
    // (b"123456789" -> 0x0376E6E7, asserted in the main initial block).
    function automatic logic [31:0] crc32_byte(input logic [31:0] c,
                                                input logic [7:0]  b);
        logic [31:0] x;
        x = c ^ {b, 24'h0};
        for (int i = 0; i < 8; i++)
            x = x[31] ? ((x << 1) ^ 32'h04C11DB7) : (x << 1);
        return x;
    endfunction

    logic [31:0] crc_state;

    task automatic crc_start();
        crc_state = 32'hFFFFFFFF;
    endtask

    task automatic crc_feed(input logic [7:0] b);
        crc_state = crc32_byte(crc_state, b);
    endtask

    task automatic send_crc();
        for (int i = 3; i >= 0; i--) send_byte(crc_state[i*8 +: 8]);
    endtask

    // DUT -> host: free-running receiver into rx_log.
    logic [7:0] rx_log [0:4095];
    int         rx_cnt = 0;
    int         rd_ptr = 0;

    initial begin : uart_monitor
        logic [7:0] b;
        forever begin
            @(negedge tx);
            #(BIT_NS * 1.5);
            for (int i = 0; i < 8; i++) begin
                b[i] = tx;
                #(BIT_NS);
            end
            if (tx !== 1'b1) begin
                $error("FAIL framing error on tx");
                errors++;
            end
            rx_log[rx_cnt] = b;
            rx_cnt = rx_cnt + 1;
        end
    end

    // Wait for n response bytes (or give up), then let any unexpected
    // trailing byte arrive so the caller sees it.
    task automatic wait_resp(input int n);
        int budget;
        budget = int'((BIT_NS * 10 * (n + 2) + 10.0 * TIMEOUT_TICKS * 2) / 10.0);
        while (rx_cnt < rd_ptr + n && budget > 0) begin
            #10;
            budget--;
        end
        #(BIT_NS * 12);
    endtask

    task automatic expect_status(input string name, input logic [7:0] exp);
        wait_resp(1);
        if (rx_cnt != rd_ptr + 1 || rx_log[rd_ptr] !== exp) begin
            $error("FAIL uart %s: expected [%02h], got %0d byte(s), first %02h",
                   name, exp, rx_cnt - rd_ptr, rx_log[rd_ptr]);
            errors++;
        end else begin
            $display("PASS uart %s", name);
        end
        rd_ptr = rx_cnt;
    endtask

    logic [7:0] blk [0:63];

    task automatic fill_blk(input logic [7:0] seed);
        for (int i = 0; i < 64; i++) blk[i] = seed ^ 8'(i * 7);
    endtask

    // blk = the DDR model's current contents at a.
    task automatic load_blk_from_model(input logic [31:0] a);
        logic [127:0] beat;
        for (int i = 0; i < 64; i++) begin
            beat   = dut.u_ddr_ctrl.u_ddr3.mem[{a[15:6], 2'(i / 16)}];
            blk[i] = beat[(i % 16) * 8 +: 8];
        end
    endtask

    task automatic uart_write(input string name, input logic [31:0] a, input logic [7:0] exp);
        crc_start();
        send_byte(8'h02);   crc_feed(8'h02);
        for (int i = 3; i >= 0; i--) begin
            send_byte(a[i*8 +: 8]);   crc_feed(a[i*8 +: 8]);
        end
        for (int i = 0; i < 64; i++) begin
            send_byte(blk[i]);        crc_feed(blk[i]);
        end
        send_crc();
        expect_status(name, exp);
    endtask

    task automatic uart_read_ok(input string name, input logic [31:0] a);
        int bad;
        crc_start();
        send_byte(8'h01);   crc_feed(8'h01);
        for (int i = 3; i >= 0; i--) begin
            send_byte(a[i*8 +: 8]);   crc_feed(a[i*8 +: 8]);
        end
        send_crc();
        wait_resp(65);
        bad = 0;
        if (rx_cnt != rd_ptr + 65 || rx_log[rd_ptr] !== 8'h00) begin
            bad = 1;
        end else begin
            for (int i = 0; i < 64; i++)
                if (rx_log[rd_ptr + 1 + i] !== blk[i]) begin
                    if (bad < 4)
                        $display("  byte %0d: expected %02h got %02h",
                                 i, blk[i], rx_log[rd_ptr + 1 + i]);
                    bad++;
                end
        end
        if (bad) begin
            $error("FAIL uart %s: %0d bytes received, status %02h, %0d mismatches",
                   name, rx_cnt - rd_ptr, rx_log[rd_ptr], bad);
            errors++;
        end else begin
            $display("PASS uart %s", name);
        end
        rd_ptr = rx_cnt;
    endtask

    // Play: 06 + address, then check the status, the number of words the
    // play wrote into the audio FIFO (exp_words; -1: some, but fewer than
    // 256) and, on success, the 256 words against the DDR model. hdmi_ctrl
    // drains the FIFO meanwhile, so the words are located by the write
    // pointer (wr_bin), not the fill level.
    task automatic uart_play(input string name, input logic [31:0] a,
                             input logic [7:0] exp, input int exp_words);
        int first;
        int written;
        int bad;
        logic [31:0] got;
        logic [31:0] want;
        first = int'(dut.u_display_engine.u_audio_fifo.wr_bin);
        crc_start();
        send_byte(8'h06);   crc_feed(8'h06);
        for (int i = 3; i >= 0; i--) begin
            send_byte(a[i*8 +: 8]);   crc_feed(a[i*8 +: 8]);
        end
        send_crc();
        expect_status(name, exp);
        written = int'(12'(dut.u_display_engine.u_audio_fifo.wr_bin - 12'(first)));
        if (exp_words >= 0) begin
            expect_eq({name, ": words written to the audio FIFO"}, written, exp_words);
        end else if (written > 0 && written < 256) begin
            $display("PASS %s: %0d words written before the timeout", name, written);
        end else begin
            $error("FAIL %s: %0d words written, expected 1 .. 255", name, written);
            errors++;
        end
        if (exp == 8'h00) begin
            bad = 0;
            for (int k = 0; k < 16; k++) begin
                load_blk_from_model(a + 32'(64 * k));
                for (int j = 0; j < 16; j++) begin
                    got  = dut.u_display_engine.u_audio_fifo.mem[(first + 16 * k + j) % 2048];
                    want = {blk[4*j + 3], blk[4*j + 2], blk[4*j + 1], blk[4*j]};
                    if (got !== want) begin
                        if (bad < 4)
                            $display("  word %0d: expected %08h got %08h",
                                     16 * k + j, want, got);
                        bad++;
                    end
                end
            end
            expect_eq({name, ": audio FIFO data mismatches"}, bad, 0);
        end
    endtask

    // 5+4-byte command (read / set fb / play) expecting a single status byte.
    task automatic uart_cmd5(input string name, input logic [7:0] op,
                             input logic [31:0] a, input logic [7:0] exp);
        crc_start();
        send_byte(op);   crc_feed(op);
        for (int i = 3; i >= 0; i--) begin
            send_byte(a[i*8 +: 8]);   crc_feed(a[i*8 +: 8]);
        end
        send_crc();
        expect_status(name, exp);
    endtask

    // 2+4-byte command (set line / set mode) expecting a single status byte.
    task automatic uart_cmd2(input string name, input logic [7:0] op,
                             input logic [7:0] arg, input logic [7:0] exp);
        crc_start();
        send_byte(op);   crc_feed(op);
        send_byte(arg);  crc_feed(arg);
        send_crc();
        expect_status(name, exp);
    endtask

    // 3+4-byte command (set cursor) expecting a single status byte.
    task automatic uart_cmd3(input string name, input logic [7:0] op,
                             input logic [7:0] x, input logic [7:0] y,
                             input logic [7:0] s, input logic [7:0] exp);
        crc_start();
        send_byte(op);   crc_feed(op);
        send_byte(x);    crc_feed(x);
        send_byte(y);    crc_feed(y);
        send_byte(s);    crc_feed(s);
        send_crc();
        expect_status(name, exp);
    endtask

    // Commands run while frame 0 is displayed (and fetched), so they
    // contend with the display for ddr_ctrl. Set-fb is sent at line 200.
    logic uart_done = 1'b0;

    initial begin : uart_host
        wait (cnt_v === 10'(V_SYNC + V_BACK + 8));

        load_blk_from_model(32'h0000_C000);
        uart_read_ok("read untouched 0xC000", 32'h0000_C000);

        fill_blk(8'h11);
        uart_write  ("write 0xC000", 32'h0000_C000, 8'h00);
        uart_read_ok("read  0xC000", 32'h0000_C000);

        fill_blk(8'hA5);
        uart_write  ("write 0xFFC0", 32'h0000_FFC0, 8'h00);
        uart_read_ok("read  0xFFC0", 32'h0000_FFC0);

        // First block of the frame-1 buffer: 32 chars "A".."`" in
        // white on blue. Frame 1's pixel check reads the model memory, so
        // this also checks the display fetches what the UART wrote.
        for (int i = 0; i < 32; i++) begin
            blk[2*i]     = 8'h41 + 8'(i);
            blk[2*i + 1] = 8'h1F;
        end
        uart_write  ("write fb1 block 0x8000", FB_ADDR_1, 8'h00);
        uart_read_ok("read  fb1 block 0x8000", FB_ADDR_1);

        // Invalid addresses.
        uart_cmd5("read misaligned 0x41",       8'h01, 32'h0000_0041, 8'h01);
        uart_cmd5("read out of range",          8'h01, 32'h1000_0000, 8'h01);
        fill_blk(8'h5A);
        uart_write("write misaligned 0x20",           32'h0000_0020, 8'h01);
        uart_cmd5("set fb misaligned 0x8020",   8'h03, 32'h0000_8020, 8'h01);
        uart_cmd5("set fb past end 0x0FFFF040", 8'h03, 32'h0FFF_F040, 8'h01);
        uart_cmd5("set fb, 1200 KB past end 0x0FED4040", 8'h03, 32'h0FED_4040, 8'h01);
        expect_eq("fb_addr unchanged by rejected set-fb", dut.fb_addr, FB_ADDR_0);

        // Unknown opcode followed by junk: flushed, one error byte, resync.
        send_byte(8'h55);
        for (int i = 0; i < 10; i++) send_byte(8'h01);
        expect_status("unknown opcode", 8'h01);
        fill_blk(8'h11);
        uart_read_ok("read after unknown opcode", 32'h0000_C000);

        // CRC mismatch on a write: the check bytes go out wrong, so the
        // data never reaches DDR and the reply is FF (resend class).
        begin
            logic [31:0] a;
            logic [7:0]  b;
            a = 32'h0000_C000;
            fill_blk(8'h3C);
            crc_start();
            send_byte(8'h02);   crc_feed(8'h02);
            for (int i = 3; i >= 0; i--) begin
                b = a[i*8 +: 8];
                send_byte(b);   crc_feed(b);
            end
            for (int i = 0; i < 64; i++) begin
                send_byte(blk[i]);   crc_feed(blk[i]);
            end
            crc_state ^= 32'h0000_0001;   // send wrong check bytes
            send_crc();
        end
        expect_status("write with corrupted CRC", 8'hFF);
        fill_blk(8'h11);
        uart_read_ok("DDR untouched by CRC-failed write", 32'h0000_C000);

        // CRC mismatch on a read command.
        begin
            logic [31:0] a;
            logic [7:0]  b;
            a = 32'h0000_C000;
            crc_start();
            send_byte(8'h01);   crc_feed(8'h01);
            for (int i = 3; i >= 0; i--) begin
                b = a[i*8 +: 8];
                send_byte(b);   crc_feed(b);
            end
            crc_state ^= 32'h0000_0001;
            send_crc();
        end
        expect_status("read with corrupted CRC", 8'hFF);

        // Host stops mid-command: bytes lost in flight -> FE.
        send_byte(8'h01);
        send_byte(8'h00);
        expect_status("partial command timeout", 8'hFE);
        uart_read_ok("read after partial command", 32'h0000_C000);

        // Audio play: 1024 bytes from DDR into the audio FIFO.
        uart_play("play 0xA000",             32'h0000_A000, 8'h00, 256);
        uart_play("play 0xA400",             32'h0000_A400, 8'h00, 256);
        uart_play("play misaligned 0xA020",  32'h0000_A020, 8'h01, 0);
        uart_play("play past end 0x0FFFFC40", 32'h0FFF_FC40, 8'h01, 0);
        uart_play("play last block 0x0FFFFC00", 32'h0FFF_FC00, 8'h00, 256);
        // hdmi_ctrl drains only ~1.5 words per line, so back-to-back plays
        // fill the FIFO: 4 more succeed (~1792 words), the next one stops
        // at the almost-full limit and times out.
        for (int i = 0; i < 4; i++)
            uart_play($sformatf("play fill %0d", i), 32'h0000_B000, 8'h00, 256);
        uart_play("play into full FIFO", 32'h0000_B000, 8'h03, -1);
        load_blk_from_model(32'h0000_C000);
        uart_read_ok("read after play timeout", 32'h0000_C000);

        // Set fb in the middle of frame 0.
        wait (cnt_v === 10'(V_SYNC + V_BACK + 200));
        uart_cmd5("set fb 0x8000", 8'h03, FB_ADDR_1, 8'h00);
        expect_eq("fb_addr after set-fb", dut.fb_addr, FB_ADDR_1);
        expect_eq("fb_base unchanged within frame 0",
                  dut.u_display_engine.fb_base, FB_ADDR_0);

        uart_done = 1'b1;
    end

    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(1, top_tb);

        // Catalog self-check of the reference CRC: b"123456789" ->
        // 0x0376E6E7 (CRC-32/MPEG-2), the same anchor as the generators
        // and the other project benches.
        begin
            logic [31:0] c;
            c = 32'hFFFFFFFF;
            for (int i = 0; i < 9; i++)
                c = crc32_byte(c, 8'h31 + 8'(i));
            expect_eq("reference CRC catalog vector", c, 32'h0376E6E7);
        end

        ref_fb    = FB_ADDR_0;
        sys_rst_n = 1'b0;
        repeat (4) @(posedge sys_clk);
        sys_rst_n = 1'b1;

        // The first frame after vga_rst_n releases starts at (0, 0).
        step_to(50, 0);
        expect_eq("fb_addr after reset", dut.fb_addr, FB_ADDR_0);
        expect_eq("hsync low (active) during front of line 0", hsync, 1'b0);
        expect_eq("vsync low (active) in V_SYNC region",       vsync, 1'b0);

        step_to(H_SYNC, 0);
        expect_eq("hsync rises at end of H_SYNC", hsync, 1'b1);

        step_to(0, V_SYNC);
        expect_eq("vsync rises at cnt_v=V_SYNC", vsync, 1'b1);

        // pix_data_req leads pix_valid by PIPE_LATENCY cycles.
        step_to(H_SYNC + H_BACK - PIPE_LATENCY - 1, V_SYNC + V_BACK);
        expect_eq("pix_data_req low before lead", pix_req, 1'b0);
        @(posedge vga_clk); #1;
        expect_eq("pix_x ramp start",      pix_x,   10'd0);
        expect_eq("pix_data_req asserted", pix_req, 1'b1);
        expect_eq("pix_valid not yet",     pix_valid,        1'b0);

        step_to(H_SYNC + H_BACK + 100, V_SYNC + V_BACK);
        expect_eq("pix_x leads by PIPE_LATENCY", pix_x, 10'd100 + PIPE_LATENCY);

        // Pixel-exact comparison over the whole first frame. fb_addr is
        // set over the UART at line 200, but frame 0 keeps its fb_base.
        check_band("frame 0", 1, 480);   // line 0 already passed (blank anyway)
        expect_eq("UART commands done during frame 0", uart_done, 1'b1);

        // End of frame 0: everything fetched, 8 words past the frame buffer
        // end dropped, 2000 chars (1000 words) consumed, 16 words of tail
        // left for data_reset to discard.
        step_to(0, V_TOTAL - 1);
        expect_eq("bytes fetched per frame",
                  dut.u_display_engine.fetched_bytes, 4096);
        expect_eq("unused words left in FIFO", dut.u_display_engine.u_video_fifo.rd_count, 16);
        // data_reset_q resets the read side one vga_clk later; the write
        // side follows through the soc_clk synchronizer.
        repeat (4) @(posedge vga_clk); #1;
        expect_eq("data_reset flushes FIFO (read side)",  dut.u_display_engine.u_video_fifo.rd_count, 0);
        expect_eq("data_reset flushes FIFO (write side)", dut.u_display_engine.u_video_fifo.wr_count, 0);
        expect_eq("data_reset restarts fetch",            dut.u_display_engine.fetched_bytes, 0);
        expect_eq("fb_base picks up new fb_addr",         dut.u_display_engine.fb_base, FB_ADDR_1);

        // Frame 1 must come from the new frame buffer.
        ref_fb = FB_ADDR_1;
        check_band("frame 1", PIX_Y_START - 2, PIX_Y_START + 2 * 16 + 1);

        // Frame 2 scrolled to line 23 over the UART; start_line is latched
        // at data_reset.
        uart_cmd2("set line 25 rejected", 8'h04, 8'd25, 8'h01);
        expect_eq("start_line unchanged by rejected set-line", dut.start_line, 0);
        uart_cmd2("set line 23", 8'h04, 8'd23, 8'h00);
        expect_eq("start_line after set-line", dut.start_line, 23);
        step_to(0, V_TOTAL - 1);
        repeat (4) @(posedge vga_clk); #1;
        expect_eq("start_drop for start_line 23 (beats)",
                  dut.u_display_engine.start_drop, 8);
        ref_start = 23;
        check_band("frame 2 (start_line 23)", 1, 480);

        // Frame 3 in graphics mode, set over the UART before data_reset.
        uart_cmd2("set mode 02 rejected", 8'h05, 8'h02, 8'h01);
        expect_eq("mode unchanged by rejected set-mode", dut.mode, 0);
        uart_cmd2("set mode 01 (graphics)", 8'h05, 8'h01, 8'h00);
        expect_eq("mode after set-mode", dut.mode, 1);
        expect_eq("display still in text mode in frame 2",
                  dut.u_display_engine.vga_mode, 0);

        step_to(0, V_TOTAL - 1);
        expect_eq("bytes fetched, scrolled frame",
                  dut.u_display_engine.fetched_bytes, 4096);
        expect_eq("unused words left in FIFO, scrolled frame",
                  dut.u_display_engine.u_video_fifo.rd_count, 8);
        repeat (4) @(posedge vga_clk); #1;
        expect_eq("vga_mode switches at data_reset", dut.u_display_engine.vga_mode, 1);

        ref_mode = 1;
        check_band("frame 3 (graphics)", 0, 480);
        expect_eq("fetch_mode in frame 3", dut.u_display_engine.fetch_mode, 1);

        // Back to text mode for frame 4.
        uart_cmd2("set mode 00 (text)", 8'h05, 8'h00, 8'h00);

        step_to(0, V_TOTAL - 1);
        expect_eq("bytes fetched, graphics frame",
                  dut.u_display_engine.fetched_bytes, 1228800);
        expect_eq("graphics bursts, all sequential", gfx_bursts, 19200);
        expect_eq("unused words left in FIFO, graphics frame",
                  dut.u_display_engine.u_video_fifo.rd_count, 0);

        ref_mode = 0;
        check_band("frame 4 (text again)", PIX_Y_START - 2, PIX_Y_START + 2 * 16 + 1);
        expect_eq("fetch_mode in frame 4", dut.u_display_engine.fetch_mode, 0);

        // Frame 5: text cursor at column 10, frame buffer line 3, set over
        // the UART after the rejected commands leave the registers
        // untouched. start_line is still 23 from frame 2, so the cursor
        // shows at screen row (3 - 23 + 25) % 25 = 5: hardware scroll
        // moves it with the text, and the bands below must reach row 5.
        uart_cmd3("set cursor x=80 rejected",     8'h07, 8'd80, 8'd3, 8'd1, 8'h01);
        uart_cmd3("set cursor y=25 rejected",     8'h07, 8'd10, 8'd25, 8'd1, 8'h01);
        uart_cmd3("set cursor status=4 rejected", 8'h07, 8'd10, 8'd3, 8'd4, 8'h01);
        expect_eq("cursor.x unchanged by rejected set-cursor", dut.cursor.x, 0);
        expect_eq("cursor.y unchanged by rejected set-cursor", dut.cursor.y, 0);
        expect_eq("cursor.status unchanged by rejected set-cursor", dut.cursor.status, 0);
        uart_cmd3("set cursor 10,3 steady", 8'h07, 8'd10, 8'd3, 8'd1, 8'h00);
        expect_eq("cursor.x after set-cursor",      dut.cursor.x,      10);
        expect_eq("cursor.y after set-cursor",      dut.cursor.y,      3);
        expect_eq("cursor.status after set-cursor", dut.cursor.status, 1);

        step_to(0, V_TOTAL - 1);
        repeat (4) @(posedge vga_clk); #1;
        expect_eq("cursor.x latched at data_reset",
                  dut.u_display_engine.cursor_v.x, 7'd10);
        expect_eq("cursor.y latched at data_reset",
                  dut.u_display_engine.cursor_v.y, 5'd3);

        ref_cursor = 1; ref_cur_x = 10; ref_cur_y = 3;
        check_band("frame 5 (cursor steady)", PIX_Y_START - 2, PIX_Y_START + 6 * 16 + 1);

        // Blinking cursor at the same cell: blink_cnt is deposited to hold
        // the shown / hidden phase (a natural half period, ~0.34 s, is far
        // beyond this testbench). The blink status takes effect in frame 6.
        uart_cmd3("set cursor blink", 8'h07, 8'd10, 8'd3, 8'd3, 8'h00);
        dut.u_display_engine.blink_cnt = 24'h800000;   // phase: shown
        check_band("frame 6 (cursor blink shown)", PIX_Y_START - 2, PIX_Y_START + 6 * 16 + 1);
        expect_eq("cursor.status latched at data_reset",
                  dut.u_display_engine.cursor_v.status, 2'd3);
        dut.u_display_engine.blink_cnt = 24'h000000;   // phase: hidden
        ref_cursor = 0;
        check_band("frame 7 (cursor blink hidden)", PIX_Y_START - 2, PIX_Y_START + 6 * 16 + 1);

        expect_eq("FIFO underflows", video_fifo_underflows, 0);
        $display("INFO audio FIFO: %0d words popped by hdmi_ctrl, %0d left",
                 audio_pops, audio_written.size());
        expect_eq("audio words popped out of order", audio_mismatch, 0);
        expect_eq("audio words popped at all", audio_pops > 0, 1);
        expect_eq("out-of-frame burst addresses", bad_addr, 0);
        $display("INFO DDR model: %0d read bursts, %0d write bursts (BL8)",
                 dut.u_ddr_ctrl.u_ddr3.n_rd, dut.u_ddr_ctrl.u_ddr3.n_wr);

        if (errors == 0) $display("\ntop: ALL TESTS PASSED");
        else             $display("\ntop: %0d TESTS FAILED", errors);
        $finish;
    end

    // Safety net: bail out if something hangs.
    initial begin
        #150_000_000; // 150 ms
        $error("FAIL: testbench timed out");
        $finish;
    end

endmodule
