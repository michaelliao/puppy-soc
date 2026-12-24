// UART <-> DDR3 bridge top.
//
// Binary command protocol on the UART (8-N-1). Multi-byte addresses are
// big-endian (MSB first); data bytes are in ascending DDR byte-address order.
//
// Out of reset the ASCII banner "INIT R=rr L=ll\r\n" (16 bytes) is sent,
// where rr / ll are hex counts since power-on of rst_n presses and pll_lock
// drops (reset diagnostics, see below). Once DDR3 calibration completes,
// "READY" (5 bytes, no newline) follows.
// Commands received before "READY" are held in the rx FIFO and handled
// after it.
//
// Read 64 bytes from DDR (9-byte command):
//   rx: 01 A3 A2 A1 A0 C3 C2 C1 C0
//   tx: 00 D0 D1 ... D63       (65 bytes, raw data, no CRC on tx) on success
//   tx: FF / FE / 01 / 03     on error
//
// Write 64 bytes to DDR (73-byte command):
//   rx: 02 A3 A2 A1 A0 D0 D1 ... D63 C3 C2 C1 C0
//   tx: 00                     on success
//   tx: FF / FE / 01 / 03     on error
//
// {A3,A2,A1,A0} is a DDR *byte* address. {C3..C0} is the CRC-32 (MPEG-2,
// rtl/crc.sv) over everything before it in the command — 5 bytes for a
// read, 69 for a write — appended big-endian, exactly the way
// gen_uart_seq_with_crc.py frames them. Replies carry raw data only: the
// host re-checks a read with the same CRC function if it wants to.
//
// Replies: 00 = ok. Error bytes, split by the high nibble so the host
// just retransmits on F*:
//   FF  CRC mismatch (bit error on the wire)
//   FE  partial command: the host stopped mid-command for TIMEOUT_TICKS
//   01  bad argument: address not 64-byte aligned, or beyond the 256 MB
//       device (A3[7:4] != 0), or an unknown opcode with no lost bytes
//       (every following byte is discarded until the line has been quiet
//       for TIMEOUT_TICKS, then 01 — so the host and the parser
//       resynchronise on a clean boundary)
//   03  DDR3 IP stall: no cmd_ready / rd_data_valid for TIMEOUT_TICKS
// A write with an invalid address still consumes its data and CRC bytes
// before replying, so the stream stays in sync.
//
// Clocking: ddr_ctrl (rtl/ddr/ddr_ctrl.sv) owns the 50 MHz -> 400 MHz PLL
// and the DDR3 IP, and hands out the 100 MHz user clock (clk_out at
// clk_ratio = 1:4) together with its reset and the 64-byte block port this
// top talks to. *All* user logic here — UART, command FSM, LED counters —
// runs on that 100 MHz clk_out. The DDR-level details (128-bit beats, BL8
// bursts, word addressing) live inside ddr_ctrl; here a read is 16 beats of
// 32 bits and a write is one 512-bit word per 64-byte block.

`include "config.svh"

module top #(
    parameter int CLK_FREQ_HZ   = 100_000_000,       // ddr_rw_clk from ddr_ctrl
    parameter int BAUD_RATE     = 921600,
    parameter int TIMEOUT_TICKS = CLK_FREQ_HZ / 100  // 10 ms: rx gap / DDR stall limit
) (
    input  logic sys_clk,
    input  logic rst_n,
    input  logic rx,
    output logic tx,
    output logic led_2, // on if ddr is ready.
    output logic led_1,
    output logic led_0,

    // DDR3 SDRAM pins (passthrough to the IP).
    // Row = 14 bits on this board, so the address bus is A[13:0]; bank = 3.
    output logic [13:0] O_ddr_addr,
    output logic [2:0]  O_ddr_ba,
    output logic        O_ddr_cs_n,
    output logic        O_ddr_ras_n,
    output logic        O_ddr_cas_n,
    output logic        O_ddr_we_n,
    output logic        O_ddr_clk_p,
    output logic        O_ddr_clk_n,
    output logic        O_ddr_cke,
    output logic        O_ddr_odt,
    output logic        O_ddr_reset_n,
    output logic [1:0]  O_ddr_dqm,
    inout  wire  [15:0] IO_ddr_dq,
    inout  wire  [1:0]  IO_ddr_dqs_p,
    inout  wire  [1:0]  IO_ddr_dqs_n
);

    // --- protocol ---
    localparam logic [7:0]  OP_READ     = 8'h01;
    localparam logic [7:0]  OP_WRITE    = 8'h02;
    localparam logic [7:0]  RESP_OK     = 8'h00;
    localparam logic [7:0]  RESP_ADDR   = 8'h01;   // bad argument
    localparam logic [7:0]  RESP_DDR    = 8'h03;   // DDR stall timeout
    localparam logic [7:0]  RESP_CRC    = 8'hFF;   // CRC mismatch -> resend
    localparam logic [7:0]  RESP_LATE   = 8'hFE;   // partial cmd -> resend
    localparam int          BLOCK_BYTES = 64;
    localparam int          N_BEATS     = 16;           // 16 * 4 B = 64 B on ddr_rd_data
    localparam int          CRC_BYTES   = 4;

    localparam int          TIMER_W     = $clog2(TIMEOUT_TICKS + 1);

    // --- clocking ---
    //
    // ddr_ctrl owns the PLL and the DDR3 IP (see rtl/ddr/ddr_ctrl.sv):
    //
    //   sys_clk -> ddr_pll -> memory_clk (400 MHz) -> DDR3 IP -> clk_out
    //
    // clk_out comes back as ddr_rw_clk (the 100 MHz user clock, "clk"
    // below), with the IP's user reset as ddr_rst_n ("user_rst_n").
    logic clk;            // = ddr_rw_clk from ddr_ctrl
    logic user_rst_n;     // = ddr_rst_n from ddr_ctrl
    logic init_calib_complete;

    // --- reset diagnostics (sys_clk domain) ---
    //
    // Everything below runs on clk and is reset by user_rst_n, so it can't
    // tell *why* it was reset. These counters run on sys_clk, are never
    // reset (power-on init values only), and are reported in the INIT
    // banner: if INIT repeats but neither count moves, the DDR IP is
    // resetting itself rather than being reset by rst_n. The lock counter
    // watches user_rst_n (the IP's reset follows a pll_lock drop).
    logic [1:0] rst_n_sync   = 2'b11;
    logic       lock_q       = 1'b0;
    logic [7:0] rst_evt_cnt  = '0;   // rst_n falling edges, saturating
    logic [7:0] lock_evt_cnt = '0;   // user_rst_n falling edges, saturating

    always_ff @(posedge sys_clk) begin
        rst_n_sync <= {rst_n_sync[0], rst_n};
        lock_q     <= user_rst_n;
        if (rst_n_sync == 2'b10 && rst_evt_cnt != 8'hFF)
            rst_evt_cnt <= rst_evt_cnt + 8'd1;
        if (lock_q && !user_rst_n && lock_evt_cnt != 8'hFF)
            lock_evt_cnt <= lock_evt_cnt + 8'd1;
    end

    // Into clk. The counts only change around a reset, and are read a
    // few cycles after one, so a plain 2-FF sync per bit is good enough for
    // a diagnostic.
    logic [15:0] evt_sync0, evt_sync1;
    always_ff @(posedge clk) begin
        evt_sync0 <= {rst_evt_cnt, lock_evt_cnt};
        evt_sync1 <= evt_sync0;
    end

    function automatic logic [7:0] hex_char(input logic [3:0] n);
        return (n < 4'd10) ? (8'h30 + {4'h0, n}) : (8'h37 + {4'h0, n});
    endfunction

    logic [7:0] rst_hex_hi, rst_hex_lo, lock_hex_hi, lock_hex_lo;
    assign rst_hex_hi  = hex_char(evt_sync1[15:12]);
    assign rst_hex_lo  = hex_char(evt_sync1[11:8]);
    assign lock_hex_hi = hex_char(evt_sync1[7:4]);
    assign lock_hex_lo = hex_char(evt_sync1[3:0]);

    // --- DDR3 block port (via ddr_ctrl) ---
    //
    // ddr_ctrl wraps the IP and its PLL and offers one 64-byte block per
    // command in the clk (ddr_rw_clk) domain: a cycle with ddr_ready = 1
    // accepts rd_req / wr_req + addr; a read returns 16 beats of 32 bits
    // on ddr_rd_data / ddr_rd_valid, lowest address first. See
    // rtl/ddr/ddr_ctrl.sv.
    logic         ddr_ready;
    logic         ddr_rd_req;
    logic         ddr_rd_valid;
    logic [31:0]  ddr_rd_data;
    logic         ddr_wr_req;
    logic [511:0] ddr_wr_data;

    // --- UART (rx/tx FIFOs inside) ---
    logic       rx_rd_en;
    logic [7:0] rx_rd_data;
    logic       rx_empty;
    logic       rx_full;
    logic       tx_wr_en;
    logic [7:0] tx_wr_data;
    logic       tx_empty;
    logic       tx_full;

    uart #(.CLK_FREQ_HZ(CLK_FREQ_HZ), .BAUD_RATE(BAUD_RATE)) u_uart (
        .clk       (clk),
        .rst_n     (user_rst_n),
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
    //   S_INIT_MSG   push "INIT R=rr L=ll\r\n" into the tx FIFO
    //   S_INIT       wait for init_calib_complete (rx is not popped)
    //   S_READY      push "READY" into the tx FIFO, then S_OPCODE
    //   S_OPCODE     wait for the opcode byte (no timeout: this is idle)
    //   S_ADDR       collect 4 address bytes, MSB first
    //   S_WDATA      (write only) collect 64 data bytes into data_buf
    //   S_RXCRC      collect 4 CRC bytes; when the last one lands, compare
    //                with the running CRC -> FF on mismatch, else S_CHECK
    //   S_FLUSH      unknown opcode: drop bytes until rx is quiet, then 01
    //   S_CHECK      validate address, map to IP address
    //   S_WR         fire 4 BL8 writes back-to-back from data_buf
    //   S_RD         issue 4 BL8 reads back-to-back; capture the 4 beats
    //                into data_buf as rd_data_valid pulses arrive
    //   S_TX_STATUS  push status byte (00 / FF / FE / 01 / 03) into the
    //                tx FIFO
    //   S_TX_DATA    (successful read only) push 64 data bytes
    //
    // data_buf holds the 64-byte block for both directions, byte 0 (the
    // lowest DDR address) at data_buf[7:0]. Burst N is data_buf[N*128 +: 128],
    // which puts byte 0 of each burst at the LSB of the 128-bit beat — the
    // IP's little-endian convention (lowest DDR address = LSB of the beat).
    //
    // Handshake: cmd_en / wr_data_en / wr_data_end are *combinational* and
    // self-gated by their ready signals (cmd_en is only ever 1 when
    // cmd_ready is 1, etc). This is the protocol the Gowin reference
    // design uses; registering the enables one cycle behind sampling ready
    // can silently lose transfers when the IP de-asserts ready briefly
    // (refresh / calibration / arbitration), and that desyncs the cmd+data
    // pairing so writes appear to succeed but never reach the array.
    //
    // All four bursts of a block are staged before the first command fires
    // and are then issued back-to-back: interleaving FIFO work between
    // bursts wedges this IP version after the first pair of bursts.
    typedef enum logic [3:0] {
        S_INIT_MSG,
        S_INIT,
        S_READY,
        S_OPCODE,
        S_ADDR,
        S_WDATA,
        S_RXCRC,
        S_FLUSH,
        S_CHECK,
        S_WR,
        S_RD,
        S_TX_STATUS,
        S_TX_DATA
    } state_t;

    state_t       state;
    logic [7:0]   opcode;
    logic [31:0]  byte_addr;   // host byte address, assembled MSB first
    logic [5:0]   byte_cnt;    // 0..63, byte index within addr / data phase
    logic [511:0] data_buf;    // the 64-byte block, byte 0 at [7:0]
    logic [3:0]   beat_cnt;    // 0..15, ddr_rd_data beats received
    logic [7:0]   status;      // response byte for S_TX_STATUS
    logic [TIMER_W-1:0] timer; // idle cycles in the current wait
    logic         timeout;

    assign timeout = (timer == TIMER_W'(TIMEOUT_TICKS - 1));

    // --- ddr_ctrl instance (block port, see rtl/ddr/ddr_ctrl.sv) ---
    //
    // byte_addr is the command's DDR byte address (still held from the
    // accepted command — it only changes when the next command is checked
    // in, and ddr_ctrl latches it in its own accepted cycle), data_buf the
    // 64-byte block in both directions.
    assign ddr_wr_data = data_buf;

    // The FSM (S_INIT) waits for calibration on this signal; ddr_ready is
    // 1 exactly when the IP is calibrated and idle, which is the same
    // condition (nothing runs a command before S_INIT leaves).
    assign init_calib_complete = ddr_ready;

    ddr_ctrl u_ddr_ctrl (
        .sys_clk      (sys_clk),
        .rst_n        (rst_n),
        .ddr_rw_clk   (clk),
        .ddr_rst_n    (user_rst_n),
        .ddr_ready    (ddr_ready),
        .addr         (byte_addr),
        .rd_req       (ddr_rd_req),
        .rd_data      (ddr_rd_data),
        .rd_valid     (ddr_rd_valid),
        .wr_req       (ddr_wr_req),
        .wr_data      (ddr_wr_data),
        .O_ddr_addr   (O_ddr_addr),
        .O_ddr_ba     (O_ddr_ba),
        .O_ddr_cs_n   (O_ddr_cs_n),
        .O_ddr_ras_n  (O_ddr_ras_n),
        .O_ddr_cas_n  (O_ddr_cas_n),
        .O_ddr_we_n   (O_ddr_we_n),
        .O_ddr_clk_p  (O_ddr_clk_p),
        .O_ddr_clk_n  (O_ddr_clk_n),
        .O_ddr_cke    (O_ddr_cke),
        .O_ddr_odt    (O_ddr_odt),
        .O_ddr_reset_n(O_ddr_reset_n),
        .O_ddr_dqm    (O_ddr_dqm),
        .IO_ddr_dq    (IO_ddr_dq),
        .IO_ddr_dqs_p (IO_ddr_dqs_p),
        .IO_ddr_dqs_n (IO_ddr_dqs_n)
    );

    // rx pop: fifo.sv returns data one cycle after rd_en, so pop one byte,
    // consume it on the next cycle (rx_byte_valid), then pop the next. That
    // never over-pops past the end of a command when the FSM changes state.
    logic rx_byte_valid;
    logic is_rx_state;

    assign is_rx_state = (state == S_OPCODE) || (state == S_ADDR) ||
                         (state == S_WDATA)  || (state == S_RXCRC) ||
                         (state == S_FLUSH);
    assign rx_rd_en    = is_rx_state && !rx_empty && !rx_byte_valid;

    // --- rx command CRC ---
    //
    // The CRC runs over everything before the 4 check bytes: opcode +
    // address (5 bytes) for a read, + data (69 bytes) for a write. The
    // check bytes are collected into crc_rx big-endian and compared with
    // the running value when the last one lands. crc_restart fires with
    // the verdict push, so the next command starts from the init value.
    logic [31:0] crc_run;
    logic [31:0] crc_rx;
    logic        crc_feed;
    logic        crc_restart;

    assign crc_feed    = rx_byte_valid &&
                         (state == S_OPCODE || state == S_ADDR ||
                          state == S_WDATA);
    assign crc_restart = (state == S_TX_STATUS) && tx_wr_en;

    crc u_crc (
        .clk     (clk),
        .rst_n   (user_rst_n),
        .restart (crc_restart),
        .feed_en (crc_feed),
        .data_in (rx_rd_data),
        .crc     (crc_run)
    );

    always_ff @(posedge clk or negedge user_rst_n) begin
        if (!user_rst_n) rx_byte_valid <= 1'b0;
        else             rx_byte_valid <= rx_rd_en;
    end

    // "INIT" / "READY" banners, indexed by byte_cnt in S_INIT_MSG / S_READY.
    logic [7:0] banner_char;
    always_comb begin
        if (state == S_INIT_MSG) begin
            case (byte_cnt)                 // "INIT R=rr L=ll\r\n"
                6'd0:    banner_char = "I";
                6'd1:    banner_char = "N";
                6'd2:    banner_char = "I";
                6'd3:    banner_char = "T";
                6'd4:    banner_char = " ";
                6'd5:    banner_char = "R";
                6'd6:    banner_char = "=";
                6'd7:    banner_char = rst_hex_hi;
                6'd8:    banner_char = rst_hex_lo;
                6'd9:    banner_char = " ";
                6'd10:   banner_char = "L";
                6'd11:   banner_char = "=";
                6'd12:   banner_char = lock_hex_hi;
                6'd13:   banner_char = lock_hex_lo;
                6'd14:   banner_char = 8'h0D;   // CR
                default: banner_char = 8'h0A;   // LF

            endcase
        end else begin
            case (byte_cnt)
                6'd0:    banner_char = "R";
                6'd1:    banner_char = "E";
                6'd2:    banner_char = "A";
                6'd3:    banner_char = "D";
                default: banner_char = "Y";
            endcase
        end
    end

    // tx push, back-pressured by the tx FIFO.
    assign tx_wr_en   = ((state == S_INIT_MSG) || (state == S_READY) ||
                         (state == S_TX_STATUS) || (state == S_TX_DATA)) && !tx_full;
    assign tx_wr_data = ((state == S_INIT_MSG) || (state == S_READY)) ? banner_char   :
                        (state == S_TX_DATA)                          ? data_buf[7:0] :
                                                                        status;

    // --- DDR3 block-port handshake (ddr_ctrl) ---
    //
    // A command is accepted in a cycle where ddr_ready is 1; the request
    // lines are held until then. A write is done once accepted (ddr_ctrl
    // runs one command at a time). A read returns 16 beats of 32 bits,
    // shifted in from the top so byte 0 lands at data_buf[7:0] — the same
    // layout a write used when filling data_buf, so S_TX_DATA streams the
    // block out unchanged.
    assign ddr_wr_req  = (state == S_WR);
    assign ddr_rd_req  = (state == S_RD);

    always_ff @(posedge clk or negedge user_rst_n) begin
        if (!user_rst_n) begin
            state     <= S_INIT_MSG;
            opcode    <= '0;
            byte_addr <= '0;
            byte_cnt  <= '0;
            data_buf  <= '0;
            beat_cnt  <= '0;
            status    <= RESP_OK;
            timer     <= '0;
            crc_rx    <= '0;
        end else begin
            case (state)
                S_INIT_MSG: begin
                    if (tx_wr_en) begin
                        byte_cnt <= byte_cnt + 6'd1;
                        if (byte_cnt == 6'd15) begin
                            byte_cnt <= '0;
                            state    <= S_INIT;
                        end
                    end
                end

                S_INIT: begin
                    byte_cnt <= '0;
                    if (init_calib_complete) state <= S_READY;
                end

                S_READY: begin
                    if (tx_wr_en) begin
                        byte_cnt <= byte_cnt + 6'd1;
                        if (byte_cnt == 6'd4) begin
                            byte_cnt <= '0;
                            state    <= S_OPCODE;
                        end
                    end
                end

                S_OPCODE: begin
                    timer <= '0;
                    if (rx_byte_valid) begin
                        opcode   <= rx_rd_data;
                        byte_cnt <= '0;
                        if ((rx_rd_data == OP_READ) || (rx_rd_data == OP_WRITE))
                            state <= S_ADDR;
                        else
                            state <= S_FLUSH;
                    end
                end

                S_ADDR: begin
                    if (rx_byte_valid) begin
                        timer     <= '0;
                        byte_addr <= {byte_addr[23:0], rx_rd_data};
                        if (byte_cnt == 6'd3) begin
                            byte_cnt <= '0;
                            if (opcode == OP_WRITE) state <= S_WDATA;
                            else                     state <= S_RXCRC;
                        end else begin
                            byte_cnt <= byte_cnt + 6'd1;
                        end
                    end else if (timeout) begin
                        status <= RESP_LATE;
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
                        status <= RESP_LATE;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_RXCRC: begin
                    // Collect the 4 check bytes, big-endian. On the last
                    // one, compare with the running CRC: mismatch replies
                    // FF right away, a match falls through to S_CHECK so
                    // the address rules and then the DDR command run.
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
                        status <= RESP_ADDR;    // unknown opcode, resync
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_CHECK: begin
                    timer <= '0;
                    // ddr_ctrl takes the byte address on its block port
                    // (it latches it in the accepted cycle); the rules
                    // here are the 256 MB / 64-byte alignment check.
                    if ((byte_addr[31:28] != 4'h0) || (byte_addr[5:0] != 6'h0)) begin
                        status <= RESP_ADDR;
                        state  <= S_TX_STATUS;
                    end else if (opcode == OP_WRITE) begin
                        state  <= S_WR;
                    end else begin
                        state  <= S_RD;
                    end
                end

                S_WR: begin
                    // wr_req is held until ddr_ctrl accepts it; accepted
                    // counts as done (it runs one command at a time and
                    // orders write before any later read of the block).
                    if (ddr_ready && ddr_wr_req) begin
                        status <= RESP_OK;
                        state  <= S_TX_STATUS;
                    end else if (timeout) begin
                        status <= RESP_DDR;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_RD: begin
                    // rd_req is held until accepted; the 16 beats then
                    // stream back on ddr_rd_valid (rd_data), shifted in
                    // from the top so byte 0 reaches data_buf[7:0].
                    if (ddr_ready && ddr_rd_req) begin
                        timer <= '0;
                    end
                    if (ddr_rd_valid) begin
                        data_buf <= {ddr_rd_data, data_buf[511:32]};
                        beat_cnt <= beat_cnt + 4'd1;
                        timer    <= '0;
                        if (beat_cnt == 4'(N_BEATS - 1)) begin
                            status <= RESP_OK;
                            state  <= S_TX_STATUS;
                        end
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

                default: state <= S_INIT_MSG;
            endcase
        end
    end

    // --- activity LEDs (retriggerable 0.5 s one-shots) ---
    localparam int LED_TICKS = CLK_FREQ_HZ / 2;
    localparam int LED_CNT_W = $clog2(LED_TICKS + 1);

    logic [LED_CNT_W-1:0] led_rx_cnt;
    logic [LED_CNT_W-1:0] led_tx_cnt;

    always_ff @(posedge clk or negedge user_rst_n) begin
        if (!user_rst_n) begin
            led_rx_cnt <= '0;
        end else if (rx_rd_en) begin
            led_rx_cnt <= LED_CNT_W'(LED_TICKS - 1);
        end else if (led_rx_cnt != '0) begin
            led_rx_cnt <= led_rx_cnt - LED_CNT_W'(1);
        end
    end

    always_ff @(posedge clk or negedge user_rst_n) begin
        if (!user_rst_n) begin
            led_tx_cnt <= '0;
        end else if (tx_wr_en) begin
            led_tx_cnt <= LED_CNT_W'(LED_TICKS - 1);
        end else if (led_tx_cnt != '0) begin
            led_tx_cnt <= led_tx_cnt - LED_CNT_W'(1);
        end
    end

    assign led_1 = (led_rx_cnt != '0);
    assign led_0 = (led_tx_cnt != '0);

    // DDR ready: straight from the IP, independent of the command FSM and
    // UART, so it shows calibration status even if nothing reaches tx.
    assign led_2 = init_calib_complete;

endmodule
