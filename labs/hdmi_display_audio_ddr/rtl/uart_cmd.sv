// UART command interface: DDR 64-byte read / write, fb_addr, start_line,
// display mode set, and audio play (DDR -> audio FIFO).
//
// Binary protocol on the UART (8-N-1). Addresses are DDR *byte* addresses,
// big-endian (MSB first); data bytes are in ascending address order.
// Every command carries a CRC-32 trailer (MPEG-2: poly 0x04C11DB7, init
// 0xFFFFFFFF, no reflection, no final XOR -- see crc.sv) over everything
// before it, appended big-endian, exactly the way gen_uart_seq_with_crc.py
// frames them. Replies carry raw data only, no CRC on tx.
//
// Read 64 bytes from DDR (9-byte command):
//   rx: 01 A3 A2 A1 A0 C3 C2 C1 C0          (CRC over the 5 prefix bytes)
//   tx: 00 D0 D1 ... D63                    (65 bytes) on success
//
// Write 64 bytes to DDR (73-byte command):
//   rx: 02 A3 A2 A1 A0 D0 ... D63 C3..C0    (CRC over the 69 bytes)
//   tx: 00                                  on success
//
// Set frame buffer address (9-byte command):
//   rx: 03 A3 A2 A1 A0 C3 C2 C1 C0
//   tx: 00                     on success (display uses it from the next frame)
//
// Set start line, hardware scroll (6-byte command):
//   rx: 04 LL C3 C2 C1 C0      LL = frame buffer line shown on the first
//                              text row, 0x00 .. 0x18 (0 .. 24); CRC over
//                              the 2 prefix bytes
//   tx: 00                     on success (display uses it from the next frame)
//
// Set display mode (6-byte command):
//   rx: 05 MM C3 C2 C1 C0      MM = 00: text mode, 01: graphics mode;
//                              CRC over the 2 prefix bytes
//   tx: 00                     on success (display uses it from the next frame)
//
// Set text cursor (8-byte command, text mode only):
//   rx: 07 XX YY SS C3 C2 C1 C0
//                              XX = cursor column, 0x00 .. 0x4F (0 .. 79)
//                              YY = cursor frame buffer line, 0x00 .. 0x18
//                              (0 .. 24); hardware scroll (04) moves the
//                              cursor on screen with the text
//                              SS = bit0: 1 = show the cursor,
//                                   bit1: 1 = blink it (~0.67 s period)
//                              CRC over the 4 prefix bytes
//   tx: 00                     on success (display uses it from the next frame)
//
// Play audio (9-byte command):
//   rx: 06 A3 A2 A1 A0 C3 C2 C1 C0
//   tx: 00                     on success: the 1024 bytes at A3..A0 are
//                              queued in the audio FIFO
//   The 1024 bytes are read as 16 DDR bursts of 64 bytes; each 32-bit beat
//   (bytes A+4n .. A+4n+3, little endian) is one audio FIFO word, i.e. one
//   16-bit stereo PCM sample {R[15:0], L[15:0]} in the usual interleaved
//   L, R, little-endian layout. Before each burst the command waits until
//   the audio FIFO has room (audio_almost_full = 0); if it stays full for
//   TIMEOUT_TICKS it fails with 01, and the bursts already done stay
//   queued. The reply is sent when the last burst is in the FIFO, so the
//   host can pace playback by waiting for it.
//
// Replies: 00 = ok. Error bytes, split by the high nibble so the host
// just retransmits on F*:
//   FF  CRC mismatch (bit error on the wire) -> resend
//   FE  partial command: the host stopped mid-command for TIMEOUT_TICKS
//       (bytes lost in flight), or the rx FIFO went full (FIFO_DEPTH 128,
//       only happens when bytes are being lost) leaving a truncated
//       command -> resend
//   01  bad argument: the address is not 64-byte aligned, read / write
//       beyond the 256 MB device (>= 0x1000_0000), play: the 1024 bytes
//       do not fit (address > 0x0FFF_FC00), set fb not fitting the 4 KB
//       text frame / 1200 KB graphics frame (address > 0x0FED_4000,
//       checked for the larger frame whatever the mode), set line LL > 24,
//       set mode MM > 1, set cursor XX > 79 / YY > 24 / SS > 3, or
//       an unknown opcode with no lost bytes (every following byte is
//       discarded until the line has been quiet for TIMEOUT_TICKS, so the
//       host and the parser resynchronise on a clean boundary)
//   03  DDR port stalled (no ddr_ready / rd_valid) or the audio FIFO
//       stayed almost full for TIMEOUT_TICKS
// A write with an invalid address still consumes its data and CRC bytes
// before replying, so the stream stays in sync.
//
// Commands are handled one at a time; bytes sent ahead wait in the rx FIFO.
// Everything runs on clk (soc_clk, the DDR user clock). The DDR port is
// ddr_ctrl's block port (via the arbiter in top.sv): ddr_rd_req /
// ddr_wr_req are held until a cycle with ddr_ready = 1 accepts them; a
// read returns 16 beats of 32 bits on ddr_rd_data / ddr_rd_valid.

module uart_cmd #(
    parameter int CLK_FREQ_HZ   = 100_000_000,
    parameter int BAUD_RATE     = 921600,
    parameter int TIMEOUT_TICKS = CLK_FREQ_HZ / 100  // 10 ms: rx gap / DDR stall limit
) (
    input  logic         clk,
    input  logic         rst_n,

    // serial pins:
    input  logic         rx,
    output logic         tx,

    // DDR block port:
    input  logic         ddr_ready,
    output logic [31:0]  ddr_addr,
    output logic         ddr_rd_req,
    input  logic [31:0]  ddr_rd_data,
    input  logic         ddr_rd_valid,
    output logic         ddr_wr_req,
    output logic [511:0] ddr_wr_data,

    // display_engine fb_addr register write port:
    output logic         fb_addr_we,
    output logic [31:0]  fb_addr_wdata,

    // display_engine hardware scroll, 0 .. 24 (resets to 0):
    output logic [4:0]   start_line,

    // display_engine display mode, 0 = text, 1 = graphics (resets to 0):
    output logic         mode,

    // display_engine text cursor, text mode only (resets to 0 = hidden at
    // cell 0, 0; type and field widths in config.svh):
    output gpu_pkg::cursor_t      cursor,

    // audio FIFO write port (play command), one 32-bit sample per word:
    output logic         audio_wr_en,
    output logic [31:0]  audio_wr_data,
    input  logic         audio_almost_full
);

    localparam logic [7:0]  OP_READ     = 8'h01;
    localparam logic [7:0]  OP_WRITE    = 8'h02;
    localparam logic [7:0]  OP_SET_FB   = 8'h03;
    localparam logic [7:0]  OP_SET_LINE = 8'h04;
    localparam logic [7:0]  OP_SET_MODE = 8'h05;
    localparam logic [7:0]  OP_PLAY     = 8'h06;
    localparam logic [7:0]  OP_SET_CURSOR = 8'h07;
    localparam logic [7:0]  RESP_OK     = 8'h00;
    // 01: bad argument (misaligned / out-of-range address, bad set-line /
    //     set-mode / set-cursor argument)
    localparam logic [7:0]  RESP_ADDR   = 8'h01;
    // 03: the DDR port stalled (no ddr_ready / rd_valid) or the audio
    //     FIFO stayed almost full, for TIMEOUT_TICKS
    localparam logic [7:0]  RESP_DDR    = 8'h03;
    // F* = the frame is lost / damaged: resend it. FF = CRC mismatch,
    // FE = partial command (host gap timeout or rx bytes dropped).
    localparam logic [7:0]  RESP_CRC    = 8'hFF;
    localparam logic [7:0]  RESP_LATE   = 8'hFE;
    localparam int          BLOCK_BYTES = 64;
    localparam int          N_BEATS     = 16;           // 16 * 4 B = 64 B
    localparam int          CRC_BYTES   = 4;
    localparam logic [31:0] DDR_BYTES   = 32'h1000_0000;
    localparam logic [31:0] FB_BYTES    = 32'd1228800;  // 640 x 480 x 4, graphics frame
    localparam logic [31:0] FB_ADDR_MAX = DDR_BYTES - FB_BYTES;
    localparam logic [7:0]  LINE_MAX    = 8'd24;
    localparam logic [7:0]  MODE_MAX    = 8'd1;
    localparam logic [7:0]  CURSOR_X_MAX  = 8'd79;
    localparam logic [7:0]  CURSOR_Y_MAX  = 8'd24;
    localparam logic [7:0]  CURSOR_SS_MAX = 8'd3;
    localparam int          PLAY_BLOCKS = 16;           // 16 * 64 B = 1024 B
    localparam logic [31:0] PLAY_BYTES  = 32'(PLAY_BLOCKS * BLOCK_BYTES);
    localparam logic [31:0] PLAY_MAX    = DDR_BYTES - PLAY_BYTES;

    localparam int          TIMER_W     = $clog2(TIMEOUT_TICKS + 1);

    // --- UART (rx/tx FIFOs inside) ---
    logic       rx_rd_en;
    logic [7:0] rx_rd_data;
    logic       rx_empty;
    logic       rx_full;
    logic       tx_wr_en;
    logic [7:0] tx_wr_data;
    logic       tx_empty;
    logic       tx_full;

    // FIFO_DEPTH = 128: at 921600 baud a byte arrives every ~108 soc_clk
    // cycles, while the FSM pops bytes in a few cycles and a DDR command
    // finishes in well under 100, so the rx FIFO never legitimately fills.
    // rx_full therefore only rises when bytes are being lost / the FSM is
    // stuck, and it is latched as the FE (stream damaged) evidence.
    uart #(.CLK_FREQ_HZ(CLK_FREQ_HZ), .BAUD_RATE(BAUD_RATE), .FIFO_DEPTH(128))
        u_uart (
        .clk       (clk),
        .rst_n     (rst_n),
        .rx        (rx),
        .tx        (tx),
        .rx_rd_en  (rx_rd_en),
        .rx_rd_data(rx_rd_data),
        .rx_empty  (rx_empty),
        .rx_full   (rx_full),
        .tx_wr_en  (tx_wr_en),
        .tx_wr_data(tx_wr_data),
        .tx_empty  (tx_empty),
        .tx_full   (tx_full)
    );

    // --- command FSM ---
    //
    //   S_OPCODE     wait for the opcode byte (no timeout: this is idle)
    //   S_ADDR       collect 4 address bytes, MSB first (set line / set
    //                mode: the single argument byte, in byte_addr[7:0];
    //                set cursor: 3 bytes, x / y / status in
    //                byte_addr[23:16] / [15:8] / [7:0])
    //   S_WDATA      (write only) collect 64 data bytes into data_buf
    //   S_RXCRC      collect the 4 CRC check bytes; on the last one compare
    //                with the running CRC: FF on mismatch, else S_CHECK
    //   S_FLUSH      unknown opcode: drop bytes until rx is quiet, then 01
    //                (FF if bytes were dropped)
    //   S_CHECK      validate the argument, set fb_addr / start_line / mode
    //                / cursor
    //   S_PLAY_WAIT  (play only) wait for room in the audio FIFO
    //   S_DDR_WR     hold ddr_wr_req until accepted
    //   S_DDR_RD     hold ddr_rd_req until accepted
    //   S_RD_DATA    collect the 16 read beats into data_buf (play: write
    //                each beat to the audio FIFO, then go back through
    //                S_PLAY_WAIT for the next block until 16 are done)
    //   S_TX_STATUS  push status byte (00 / 01) into the tx FIFO
    //   S_TX_DATA    (successful read only) push 64 data bytes
    //
    // data_buf holds the 64-byte block for both directions, byte 0 (the
    // lowest DDR address) at data_buf[7:0], as ddr_ctrl expects.
    typedef enum logic [3:0] {
        S_OPCODE,
        S_ADDR,
        S_WDATA,
        S_RXCRC,
        S_FLUSH,
        S_CHECK,
        S_PLAY_WAIT,
        S_DDR_WR,
        S_DDR_RD,
        S_RD_DATA,
        S_TX_STATUS,
        S_TX_DATA
    } state_t;

    state_t       state;
    logic [7:0]   opcode;
    logic [31:0]  byte_addr;   // host byte address, assembled MSB first
    logic [5:0]   byte_cnt;    // 0..63, byte index within addr / data phase
    logic [511:0] data_buf;    // the 64-byte block, byte 0 at [7:0]
    logic [4:0]   beat_cnt;    // 0..16, read beats received
    logic [3:0]   block_cnt;   // play: 0..15, current 64-byte block
    logic [7:0]   status;      // response byte for S_TX_STATUS
    logic [TIMER_W-1:0] timer; // idle cycles in the current wait
    logic         timeout;

    // --- rx command CRC ---
    //
    // The CRC runs over everything before the 4 check bytes: opcode +
    // address (5), opcode + address + data (69), opcode + line / mode (2),
    // opcode + cursor args (4). The check bytes are collected big-endian
    // into crc_rx and compared with the running value when the last one
    // lands. crc_restart fires with the verdict push, so the next command
    // starts from the init value.
    logic [31:0] crc_run;
    logic [31:0] crc_rx;
    logic        crc_feed;
    logic        crc_restart;

    assign timeout = (timer == TIMER_W'(TIMEOUT_TICKS - 1));

    // rx pop: fifo.sv returns data one cycle after rd_en, so pop one byte,
    // consume it on the next cycle (rx_byte_valid), then pop the next. That
    // never over-pops past the end of a command when the FSM changes state.
    logic rx_byte_valid;
    logic is_rx_state;

    assign is_rx_state = (state == S_OPCODE) || (state == S_ADDR) ||
                         (state == S_WDATA)  || (state == S_RXCRC) ||
                         (state == S_FLUSH);
    assign rx_rd_en    = is_rx_state && !rx_empty && !rx_byte_valid;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) rx_byte_valid <= 1'b0;
        else        rx_byte_valid <= rx_rd_en;
    end

    // rx_full is FIFO_DEPTH = 128 deep, far beyond any legitimate fill
    // level (see u_uart above), so it only rises when the received byte
    // stream is being lost. Latch it while a command is being received:
    // it can rise while the FSM is still busy with the previous command,
    // and S_OPCODE would otherwise sample it too late. S_FLUSH then
    // attributes the unknown opcode to a damaged stream (FF) instead of
    // a plain bad opcode (01).
    logic stream_bad;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stream_bad <= 1'b0;
        end else begin
            case (state)
                S_OPCODE:  stream_bad <= u_uart.rx_full;  // fresh per command
                S_TX_STATUS: stream_bad <= 1'b0;          // reply sent, forget it
                default:   if (u_uart.rx_full) stream_bad <= 1'b1;
            endcase
        end
    end

    // tx push, back-pressured by the tx FIFO.
    assign tx_wr_en   = ((state == S_TX_STATUS) || (state == S_TX_DATA)) && !tx_full;
    assign tx_wr_data = (state == S_TX_DATA) ? data_buf[7:0] : status;

    // The CRC feeds from rx_byte_valid / the FSM states and restarts on
    // the reply push, so both live after those signals are declared.
    assign crc_feed    = rx_byte_valid &&
                         (state == S_OPCODE || state == S_ADDR ||
                          state == S_WDATA);
    assign crc_restart = (state == S_TX_STATUS) && tx_wr_en;

    crc u_crc (
        .clk     (clk),
        .rst_n   (rst_n),
        .restart (crc_restart),
        .feed_en (crc_feed),
        .data_in (rx_rd_data),
        .crc     (crc_run)
    );

    // DDR port.
    assign ddr_addr    = byte_addr;
    assign ddr_rd_req  = (state == S_DDR_RD);
    assign ddr_wr_req  = (state == S_DDR_WR);
    assign ddr_wr_data = data_buf;

    // Audio FIFO: play read beats go straight in. Room for a whole burst is
    // checked in S_PLAY_WAIT, so a beat is never dropped.
    assign audio_wr_en   = (state == S_RD_DATA) && (opcode == OP_PLAY) && ddr_rd_valid;
    assign audio_wr_data = ddr_rd_data;

    // fb_addr write: one cycle in S_CHECK for a valid set-fb command.
    logic addr_bad;
    logic arg_last;            // the current S_ADDR byte is the last one
    logic arg_1byte;           // set line / set mode: 1 argument byte
    logic arg_3byte;           // set cursor: 3 argument bytes

    assign arg_1byte     = (opcode == OP_SET_LINE) || (opcode == OP_SET_MODE);
    assign arg_3byte     = (opcode == OP_SET_CURSOR);
    assign addr_bad      = (opcode == OP_SET_LINE) ? (byte_addr[7:0] > LINE_MAX) :
                           (opcode == OP_SET_MODE) ? (byte_addr[7:0] > MODE_MAX) :
                           (opcode == OP_SET_CURSOR) ? (byte_addr[23:16] > CURSOR_X_MAX) ||
                                                       (byte_addr[15:8]  > CURSOR_Y_MAX) ||
                                                       (byte_addr[7:0]   > CURSOR_SS_MAX) :
                           (byte_addr[5:0] != 6'h0) ||
                           ((opcode == OP_SET_FB) ? (byte_addr > FB_ADDR_MAX) :
                            (opcode == OP_PLAY)   ? (byte_addr > PLAY_MAX)
                                                  : (byte_addr >= DDR_BYTES));
    assign arg_last      = arg_1byte ? (byte_cnt == 6'd0) :
                           arg_3byte ? (byte_cnt == 6'd2) : (byte_cnt == 6'd3);
    assign fb_addr_we    = (state == S_CHECK) && (opcode == OP_SET_FB) && !addr_bad;
    assign fb_addr_wdata = byte_addr;

    // start_line write: same cycle in S_CHECK for a valid set-line command.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            start_line <= '0;
        else if ((state == S_CHECK) && (opcode == OP_SET_LINE) && !addr_bad)
            start_line <= byte_addr[4:0];
    end

    // mode write: same cycle in S_CHECK for a valid set-mode command.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            mode <= 1'b0;
        else if ((state == S_CHECK) && (opcode == OP_SET_MODE) && !addr_bad)
            mode <= byte_addr[0];
    end

    // cursor write: same cycle in S_CHECK for a valid set-cursor command.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            cursor <= '0;
        else if ((state == S_CHECK) && (opcode == OP_SET_CURSOR) && !addr_bad) begin
            cursor.x      <= byte_addr[22:16];
            cursor.y      <= byte_addr[12:8];
            cursor.status <= byte_addr[1:0];
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= S_OPCODE;
            opcode    <= '0;
            byte_addr <= '0;
            byte_cnt  <= '0;
            data_buf  <= '0;
            beat_cnt  <= '0;
            block_cnt <= '0;
            status    <= RESP_OK;
            timer     <= '0;
            crc_rx    <= '0;
        end else begin
            case (state)
                S_OPCODE: begin
                    timer <= '0;
                    if (rx_byte_valid) begin
                        opcode   <= rx_rd_data;
                        byte_cnt <= '0;
                        if ((rx_rd_data == OP_READ) || (rx_rd_data == OP_WRITE) ||
                            (rx_rd_data == OP_SET_FB) || (rx_rd_data == OP_SET_LINE) ||
                            (rx_rd_data == OP_SET_MODE) || (rx_rd_data == OP_PLAY) ||
                            (rx_rd_data == OP_SET_CURSOR))
                            state <= S_ADDR;
                        else
                            state <= S_FLUSH;
                    end
                end

                S_ADDR: begin
                    if (rx_byte_valid) begin
                        timer     <= '0;
                        byte_addr <= {byte_addr[23:0], rx_rd_data};
                        if (arg_last) begin
                            byte_cnt <= '0;
                            if (opcode == OP_WRITE) state <= S_WDATA;
                            else                     state <= S_RXCRC;
                        end else begin
                            byte_cnt <= byte_cnt + 6'd1;
                        end
                    end else if (timeout) begin
                        status <= RESP_LATE;   // bytes lost mid-command
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_WDATA: begin
                    // Shift in from the top: after 64 bytes, byte 0 has
                    // reached data_buf[7:0].
                    if (rx_byte_valid) begin
                        timer    <= '0;
                        data_buf <= {rx_rd_data, data_buf[511:8]};
                        byte_cnt <= byte_cnt + 6'd1;
                        if (byte_cnt == 6'(BLOCK_BYTES - 1))
                            state <= S_RXCRC;
                    end else if (timeout) begin
                        status <= RESP_LATE;   // bytes lost mid-command
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_RXCRC: begin
                    // Collect the 4 check bytes, big-endian. On the last
                    // one, compare with the running CRC: mismatch replies
                    // FF right away, a match falls through to S_CHECK so
                    // the argument rules and then the DDR command run.
                    if (rx_byte_valid) begin
                        timer    <= '0;
                        crc_rx   <= {crc_rx[23:0], rx_rd_data};
                        byte_cnt <= byte_cnt + 6'd1;
                        if (byte_cnt == 6'(CRC_BYTES - 1)) begin
                            if (crc_run == {crc_rx[23:0], rx_rd_data}) begin
                                state <= S_CHECK;
                            end else begin
                                status <= RESP_CRC;
                                state  <= S_TX_STATUS;
                            end
                        end
                    end else if (timeout) begin
                        status <= RESP_LATE;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_FLUSH: begin
                    if (rx_byte_valid) begin
                        timer <= '0;
                    end else if (timeout) begin
                        // Unknown opcode: a lost byte most likely garbled the
                        // stream, so report that rather than a plain error.
                        status <= stream_bad ? RESP_CRC : RESP_ADDR;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_CHECK: begin
                    timer     <= '0;
                    beat_cnt  <= '0;
                    block_cnt <= '0;
                    if (addr_bad) begin
                        status <= RESP_ADDR;
                        state  <= S_TX_STATUS;
                    end else if ((opcode == OP_SET_FB) || arg_1byte ||
                                 (opcode == OP_SET_CURSOR)) begin
                        status <= RESP_OK;           // register written this cycle
                        state  <= S_TX_STATUS;
                    end else if (opcode == OP_PLAY) begin
                        state  <= S_PLAY_WAIT;
                    end else if (opcode == OP_WRITE) begin
                        state  <= S_DDR_WR;
                    end else begin
                        state  <= S_DDR_RD;
                    end
                end

                S_PLAY_WAIT: begin
                    // almost_full = 0 leaves room for well over one burst.
                    if (!audio_almost_full) begin
                        timer <= '0;
                        state <= S_DDR_RD;
                    end else if (timeout) begin
                        status <= RESP_DDR;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_DDR_WR: begin
                    // Accepted counts as done: ddr_ctrl finishes the write
                    // before it takes the next command.
                    if (ddr_ready) begin
                        status <= RESP_OK;
                        state  <= S_TX_STATUS;
                    end else if (timeout) begin
                        status <= RESP_DDR;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_DDR_RD: begin
                    if (ddr_ready) begin
                        timer <= '0;
                        state <= S_RD_DATA;
                    end else if (timeout) begin
                        status <= RESP_DDR;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_RD_DATA: begin
                    // Shift each beat in from the top: after 16 beats,
                    // byte 0 has reached data_buf[7:0].
                    if (ddr_rd_valid) begin
                        data_buf <= {ddr_rd_data, data_buf[511:32]};
                        beat_cnt <= beat_cnt + 5'd1;
                    end
                    if (beat_cnt == 5'(N_BEATS)) begin
                        if ((opcode == OP_PLAY) && (block_cnt != 4'(PLAY_BLOCKS - 1))) begin
                            // next 64-byte block of the play command
                            timer     <= '0;
                            beat_cnt  <= '0;
                            block_cnt <= block_cnt + 4'd1;
                            byte_addr <= byte_addr + 32'(BLOCK_BYTES);
                            state     <= S_PLAY_WAIT;
                        end else begin
                            status <= RESP_OK;
                            state  <= S_TX_STATUS;
                        end
                    end else if (ddr_rd_valid) begin
                        timer <= '0;
                    end else if (timeout) begin
                        status <= RESP_DDR;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_TX_STATUS: begin
                    if (tx_wr_en) begin
                        byte_cnt <= '0;
                        if ((status == RESP_OK) && (opcode == OP_READ))
                            state <= S_TX_DATA;
                        else
                            state <= S_OPCODE;
                    end
                end

                S_TX_DATA: begin
                    // tx_wr_data is data_buf[7:0]; shift the next byte down.
                    if (tx_wr_en) begin
                        data_buf <= {8'h00, data_buf[511:8]};
                        byte_cnt <= byte_cnt + 6'd1;
                        if (byte_cnt == 6'(BLOCK_BYTES - 1))
                            state <= S_OPCODE;
                    end
                end

                default: state <= S_OPCODE;
            endcase
        end
    end

endmodule
