// UART frame-check top.
//
// All the UART machinery (shifters plus the rx/tx FIFOs) lives in uart.sv.
// This top implements a checked frame protocol over it:
//
//   rx frame : 1 cmd byte + 4 data bytes + 4 CRC bytes = 9 bytes
//   tx reply : 00 (frame good) or one error byte:
//                FX (high nibble F) = resend the frame:
//                  FF  CRC mismatch
//                  FE  partial frame (host silent mid-frame for
//                      TIMEOUT_TICKS)
//              01 02 .. 0F = ordinary protocol error codes (future use:
//              bad address, DDR stall, ... on the projects that adopt
//              this frame layer)
//              So the host splits on the high nibble: F* -> retransmit,
//              anything else -> protocol-level handling.
//
// The CRC-32 (MPEG-2: poly 0x04C11DB7, init 0xFFFFFFFF, no reflection, no
// final XOR — see crc.sv) runs over the 65 cmd+data bytes; the next 4
// bytes are the sender's CRC, big-endian (MSB first), matched against the
// running value. The data bytes are not stored anywhere — this top only
// checks the frame, so the whole payload path is just the CRC shift
// register.
//
// The host sends the frame and waits for the reply before the next frame;
// on 01 or 02 it retransmits. A burst of noise long enough to flip bits inside
// one frame flips them in the CRC too, so a damaged frame always fails
// the check — with a plain checksum the same noise on data and sum could
// cancel out, with a CRC that needs a >= 4-byte noise pattern to slip.

module top #(
    parameter int CLK_FREQ_HZ  = 50_000_000,
    parameter int BAUD_RATE    = 921600,
    parameter int TIMEOUT_TICKS = CLK_FREQ_HZ / 100  // 10 ms rx gap limit
) (
    input  logic clk,
    input  logic rst_n,
    input  logic rx,
    output logic tx,
    output logic led_0, // high for 0.5 s after the last byte read out of the rx FIFO
    output logic led_1  // high for 0.5 s after the last byte written to the tx FIFO
);

    logic [7:0] rx_rd_data;
    logic       rx_rd_en;
    logic       rx_empty;
    logic [7:0] tx_wr_data;
    logic       tx_wr_en;
    logic       tx_full;

    uart #(.CLK_FREQ_HZ(CLK_FREQ_HZ), .BAUD_RATE(BAUD_RATE)) u_uart (
        .clk        (clk),
        .rst_n      (rst_n),
        .rx         (rx),
        .tx         (tx),
        .rx_rd_en   (rx_rd_en),
        .rx_rd_data (rx_rd_data),
        .rx_empty   (rx_empty),
        .rx_full    (),             // rx overflow shows up as overrun_err
        .tx_wr_en   (tx_wr_en),
        .tx_wr_data (tx_wr_data),
        .tx_empty   (),
        .tx_full    (tx_full)
    );

    // --- frame FSM ---
    //
    //   S_CMD    1 byte, fed to the CRC, then S_DATA
    //   S_DATA   4 bytes, fed to the CRC, then S_CRC
    //   S_CRC    4 bytes, collected big-endian into crc_rx, then S_REPLY
    //   S_REPLY  compare crc_rx with the running CRC, push 00 / 01
    //            into the tx FIFO (backpressured by tx_full), restart the
    //            CRC, back to S_CMD
    //
    // rx_rd_data is only valid the cycle after rx_rd_en (registered FIFO
    // output), so rx_byte_valid marks a freshly arrived byte; it is only
    // popped when no byte is pending, one byte in flight at a time.
    typedef enum logic [1:0] {
        S_CMD,
        S_DATA,
        S_CRC,
        S_REPLY
    } state_t;

    localparam int DATA_BYTES = 4;
    localparam int CRC_BYTES  = 4;
    localparam int TIMER_W    = $clog2(TIMEOUT_TICKS + 1);

    localparam logic [7:0] REPLY_OK   = 8'h00;
    // F* = the frame is lost/damaged: resend it. 01 .. 0F stay free for
    // ordinary protocol error codes.
    localparam logic [7:0] REPLY_CRC  = 8'hFF;   // CRC mismatch
    localparam logic [7:0] REPLY_LATE = 8'hFE;   // partial frame (timeout)

    state_t     state;
    logic [6:0] byte_cnt;    // 0..63 in S_DATA, 0..3 in S_CRC
    logic       rx_byte_valid;
    logic [31:0] crc_rx;      // the 4 received check bytes, MSB first
    logic [7:0] reply;        // the byte S_REPLY pushes
    logic       reply_valid;  // reply holds this frame's verdict, may push
    logic       frame_late;   // S_REPLY reached via the timeout path
    logic [TIMER_W-1:0] timer;  // idle cycles since the last frame byte
    logic       timeout;

    logic [31:0] crc_run;     // running CRC over cmd + data
    logic        crc_feed;
    logic        crc_restart;

    // Pop only in states that consume: S_REPLY lasts one cycle and drops
    // anything popped there. The host waits for the reply before the next
    // frame, so this never bites — but gating costs one term.
    assign rx_rd_en = (state != S_REPLY) && !rx_empty && !rx_byte_valid;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rx_byte_valid <= 1'b0;
        else
            rx_byte_valid <= rx_rd_en;
    end

    crc u_crc (
        .clk     (clk),
        .rst_n   (rst_n),
        .restart (crc_restart),
        .feed_en (crc_feed),
        .data_in (rx_rd_data),
        .crc     (crc_run)
    );

    assign crc_feed    = rx_byte_valid && (state == S_CMD || state == S_DATA);
    // restart exactly when the reply is pushed; crc_run keeps its value
    // until the next clock edge, so the compare in S_REPLY sees the full
    // frame CRC of the frame just checked.
    assign crc_restart = (state == S_REPLY) && tx_wr_en;

    assign tx_wr_en   = (state == S_REPLY) && reply_valid && !tx_full;
    assign tx_wr_data = reply;

    // Frame timeout: once the first byte of a frame has been accepted
    // (S_DATA on), silence for TIMEOUT_TICKS means the frame will never
    // complete — the host lost bytes mid-frame. Reply 02, restart the CRC
    // and drop the partial frame, so the next byte starts a fresh frame.
    assign timeout = (timer == TIMER_W'(TIMEOUT_TICKS - 1));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            timer <= '0;
        else if (state == S_DATA || state == S_CRC)
            timer <= rx_byte_valid ? '0 : (timeout ? timer : timer + TIMER_W'(1));
        else
            timer <= '0;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_CMD;
            byte_cnt    <= '0;
            crc_rx      <= '0;
            reply       <= REPLY_OK;
            reply_valid <= 1'b0;
            frame_late  <= 1'b0;
        end else begin
            case (state)
                S_CMD: begin
                    if (rx_byte_valid) begin
                        byte_cnt <= '0;
                        state    <= S_DATA;
                    end
                end

                S_DATA: begin
                    if (rx_byte_valid) begin
                        byte_cnt <= byte_cnt + 7'd1;
                        if (byte_cnt == 7'(DATA_BYTES - 1)) begin
                            byte_cnt <= '0;
                            state    <= S_CRC;
                        end
                    end else if (timeout) begin
                        reply     <= REPLY_LATE;
                        reply_valid <= 1'b1;
                        frame_late <= 1'b1;
                        state     <= S_REPLY;
                    end
                end

                S_CRC: begin
                    if (rx_byte_valid) begin
                        crc_rx <= {crc_rx[23:0], rx_rd_data};  // MSB first
                        byte_cnt <= byte_cnt + 7'd1;
                        if (byte_cnt == 7'(CRC_BYTES - 1)) begin
                            state <= S_REPLY;
                            // crc_rx settles at the end of this cycle, so
                            // the compare runs in S_REPLY (next cycle);
                            // reply_valid 0 marks "not latched yet".
                            reply_valid <= 1'b0;
                        end
                    end else if (timeout) begin
                        reply     <= REPLY_LATE;
                        reply_valid <= 1'b1;
                        frame_late <= 1'b1;
                        state     <= S_REPLY;
                    end
                end

                S_REPLY: begin
                    // First cycle (reply_valid 0): latch the verdict — all
                    // operands settled (crc_rx since the last S_CRC cycle,
                    // crc_run still holds the frame CRC). Then push.
                    if (!reply_valid) begin
                        reply       <= (crc_run == crc_rx) ? REPLY_OK : REPLY_CRC;
                        reply_valid <= 1'b1;
                    end else if (tx_wr_en) begin
                        byte_cnt    <= '0;
                        reply_valid <= 1'b0;
                        frame_late  <= 1'b0;
                        state       <= S_CMD;
                    end
                end

                default: state <= S_CMD;
            endcase
        end
    end

    // --- activity LEDs (retriggerable 0.5 s one-shots) ---
    //
    // Each event pulse reloads the counter to LED_TICKS-1; the LED stays
    // on while the counter is non-zero. Back-to-back events extend the
    // window seamlessly, matching the "stays on while traffic continues"
    // behavior.
    localparam int LED_TICKS = CLK_FREQ_HZ / 2;
    localparam int LED_CNT_W = $clog2(LED_TICKS + 1);

    logic [LED_CNT_W-1:0] led_rx_cnt;
    logic [LED_CNT_W-1:0] led_tx_cnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            led_rx_cnt <= '0;
        end else if (rx_rd_en) begin
            led_rx_cnt <= LED_CNT_W'(LED_TICKS - 1);
        end else if (led_rx_cnt != '0) begin
            led_rx_cnt <= led_rx_cnt - LED_CNT_W'(1);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            led_tx_cnt <= '0;
        end else if (tx_wr_en) begin
            led_tx_cnt <= LED_CNT_W'(LED_TICKS - 1);
        end else if (led_tx_cnt != '0) begin
            led_tx_cnt <= led_tx_cnt - LED_CNT_W'(1);
        end
    end

    assign led_0 = (led_rx_cnt != '0);
    assign led_1 = (led_tx_cnt != '0);

endmodule
