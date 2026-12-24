// sdcard SPI driver:
//  - SPI mode 0 only (CPOL=0, CPHA=0)
//  - SD2.0 cards only (CMD8 must succeed)
//  - clocked by a single 100 MHz clock (spi_pll output)
//  - sd_clk is generated here from a divide-by-4 phase counter (clk_cnt):
//      run  clock : 25 MHz    (100 MHz / 4)
//      init clock : ~390 kHz  (100 MHz / 4 / 64)
//  - sd_clk leaves through an output register (one 100 MHz cycle of
//    latency); the run-mode edge is generated one cycle early so the pin
//    clock lands on its nominal phase
//  - MISO is sampled late in the sd_clk high phase (last clk_cnt value),
//    centred in the card's valid window
//  - single-block transfers (CMD17 read / CMD24 write), 512 bytes
//  - CMD9 SEND_CSD on request: a csd_req pulse (after init) makes the
//    driver fetch the 16 CSD bytes and present the raw register image on
//    `csd` with the usual done/error handshake — parsing the block count
//    is the caller's job (sdcard_ctrl does it)
//
// Block data is exchanged through a byte-wide buffer port (sdcard_ctrl's
// 512-byte memory):
//  - write transfer : the driver reads bytes 0..511 from the buffer
//  - read  transfer : the driver writes bytes 0..511 into the buffer
// The user side accesses the buffer only while the driver is idle.

module sdcard_spi_driver #(
    parameter int POWER_WAIT_CYC = 100_000   // ~1 ms @ 100 MHz supply-ramp wait
) (
    input  logic        clk,          // 100 MHz  (spi_pll output)
    input  logic        rst_n,

    // --- user side: block request / done handshake ---
    input  logic        req,          // 1-cycle pulse: start a transfer
    input  logic        wr,           // 1 = write block, 0 = read block
    input  logic [31:0] block_addr,   // block index (LBA)
    output logic        busy,         // high while a transfer (or init) is in progress
    output logic        ready,        // high once init has completed, stays high
    output logic        done,         // 1-cycle pulse on transfer completion
    output logic        error,        // sticky failure flag, cleared on next accepted req

    // --- capacity query: CMD9 / CSD ---
    input  logic        csd_req,      // 1-cycle pulse (after init): fetch the CSD
    output logic [127:0] csd,         // raw CSD register image, valid with done

    // --- block buffer port (8-bit, 512 bytes) ---
    output logic        buf_we,       // 1 = write buf_din into the buffer
    output logic [8:0]  buf_addr,     // byte index 0..511
    output logic [7:0]  buf_din,      // byte to store into the buffer
    input  logic [7:0]  buf_dout,     // byte read back (valid one cycle after buf_addr)

    // --- SPI pins to the SD socket ---
    output logic        sd_clk,       // pin 5  SCLK
    output logic        sd_cs_n,      // pin 1  CS
    output logic        sd_mosi,      // pin 2  DI
    input  logic        sd_miso       // pin 7  DO
);

    localparam int DUMMY_BYTES = 10;            // >= 74 clocks with CS high before CMD0
    localparam logic [7:0] TOKEN_START = 8'hFE; // single-block start token

    // ================================================================
    //  clock-rate select
    // ================================================================
    // fast_mode = 1 : run  — sd_clk = 100 MHz / 4      = 25 MHz
    // fast_mode = 0 : init — sd_clk = 100 MHz / 4 / 64 ~= 390 kHz
    logic fast_mode;

    // ================================================================
    //  SPI bit-phase counters
    // ================================================================
    //  clk_cnt  : free-running, divides the 100 MHz clk by 4 -> 25 MHz.
    //             clk_cnt == 0 is the sd_clk falling-edge phase (update MOSI,
    //             advance the bit); clk_cnt 2..3 is the high phase. MISO is
    //             sampled at clk_cnt == 3 (late in the high phase), centred in
    //             the card's valid window.
    //  slow_cnt : divides the 25 MHz tick by 64 to form the ~390 kHz init clock.
    logic [1:0] clk_cnt;
    logic [5:0] slow_cnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) clk_cnt <= 2'd0;
        else        clk_cnt <= clk_cnt + 2'd1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                slow_cnt <= 6'd0;
        else if (clk_cnt == 2'b11) slow_cnt <= slow_cnt + 6'd1;
    end

    // one SPI bit-period boundary: sd_clk falling-edge phase, update MOSI here
    logic fall_tick;
    assign fall_tick = (clk_cnt == 2'b00) && (fast_mode || slow_cnt == 6'd0);

    // ================================================================
    //  SPI byte engine — 8 bits, MSB first, mode 0
    // ================================================================
    //  One byte takes 8 SPI bit periods. MOSI is updated on the falling-edge
    //  phase (clk_cnt == 0); MISO is sampled late in the high phase
    //  (clk_cnt == 3). sd_clk is a clean 25 MHz / ~390 kHz square wave derived
    //  combinationally from the phase counters, gated low while idle.
    logic        spi_start;     // 1-cycle pulse to launch a byte
    logic [7:0]  spi_tx;        // registered tx byte (commands, tokens, 0xFF)
    logic [7:0]  tx_byte;       // byte actually fed to the engine (see assign below)
    logic        spi_done;      // 1-cycle pulse when the byte completes
    logic [7:0]  spi_rx;        // received byte (valid with spi_done)

    logic        spi_active;    // a byte transfer is in progress
    logic        start_pending; // a start request is latched, waiting for fall_tick
    logic [2:0]  bit_cnt;
    logic [7:0]  tx_shift;
    logic [7:0]  rx_shift;
    logic        miso_r;        // sd_miso sampled on the rising-edge phase

    // sd_clk: 25 MHz in run mode, ~390 kHz during init, held low while idle.
    //
    // sd_clk is driven from a register (glitch-free, packs into the IOB),
    // which delays it by one 100 MHz cycle (10 ns). In run mode the clock
    // edge is therefore generated one clk_cnt step early -- bit 1 of
    // (clk_cnt + 1) instead of clk_cnt[1] -- so the pin clock is high during
    // clk_cnt 2..3: MOSI (updated entering clk_cnt 1) gets 10 ns of setup
    // before the rising edge, and MISO is sampled at the falling edge.
    //
    // The init clock is ~390 kHz (multi-microsecond period), so 10 ns is
    // negligible there and slow_cnt[5] is used unshifted.
    logic [1:0] clk_cnt_adv;
    assign clk_cnt_adv = clk_cnt + 2'd1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) sd_clk <= 1'b0;
        else        sd_clk <= spi_active & (fast_mode ? clk_cnt_adv[1] : slow_cnt[5]);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            spi_active    <= 1'b0;
            start_pending <= 1'b0;
            sd_mosi       <= 1'b1;
            bit_cnt       <= 3'd0;
            tx_shift      <= 8'd0;
            rx_shift      <= 8'd0;
            spi_rx        <= 8'd0;
            spi_done      <= 1'b0;
            miso_r        <= 1'b1;
        end else begin
            spi_done <= 1'b0;

            // latch a start request (spi_start is only a 1-cycle pulse)
            if (spi_start)
                start_pending <= 1'b1;

            // sample MISO late in the sd_clk high phase (last clk_cnt value).
            // With the run-clock advance above compensating the sd_clk
            // output register, this lands the sample near the centre of the
            // card's MISO valid window, before it changes MISO for the next bit.
            if (clk_cnt == 2'b11)
                miso_r <= sd_miso;

            // act once per SPI bit period, on the falling-edge phase
            if (fall_tick) begin
                if (!spi_active) begin
                    if (start_pending || spi_start) begin
                        // begin a new byte — present the MSB before the
                        // first rising edge
                        spi_active    <= 1'b1;
                        start_pending <= 1'b0;
                        tx_shift      <= tx_byte;
                        sd_mosi       <= tx_byte[7];
                        bit_cnt       <= 3'd0;
                    end else begin
                        sd_mosi <= 1'b1;            // idle MOSI high
                    end
                end else begin
                    // shift in the bit captured during the period just ended
                    rx_shift <= {rx_shift[6:0], miso_r};
                    if (bit_cnt == 3'd7) begin
                        spi_active <= 1'b0;
                        spi_done   <= 1'b1;
                        spi_rx     <= {rx_shift[6:0], miso_r};
                        sd_mosi    <= 1'b1;
                    end else begin
                        bit_cnt  <= bit_cnt + 3'd1;
                        tx_shift <= {tx_shift[6:0], 1'b0};
                        sd_mosi  <= tx_shift[6];    // next bit, updated on falling phase
                    end
                end
            end
        end
    end

    // ================================================================
    //  control FSM  (init sequence + single-block read/write)
    // ================================================================
    // C_SEND / C_R1 / C_EXTRA form a shared command sub-engine: the caller
    // loads cmd_shift/need_extra/ret_state, jumps to C_SEND, and the engine
    // returns to ret_state with r1 (and resp for R3/R7) populated.
    typedef enum logic [4:0] {
        S_POWER, S_DUMMY, C_SEND, C_R1, C_EXTRA,
        S_CMD0, S_CMD8, S_ACMD55, S_ACMD41, S_CMD58,
        S_CSD_CMD, S_CSD_TOKEN, S_CSD_DATA, S_CSD_CRC,
        S_READY, S_RD_CMD, S_RD_TOKEN, S_RD_DATA, S_RD_CRC,
        S_WR_CMD, S_WR_PRE, S_WR_TOKEN, S_WR_DATA, S_WR_CRC,
        S_WR_RESP, S_WR_BUSY, S_TRAILER, S_FAIL
    } state_t;

    state_t state, ret_state;

    logic [127:0] csd_shift;      // 16 CSD bytes, MSB (bit 127) received first

    logic [16:0] pwr_cnt;       // power-up ramp counter
    logic [9:0]  cnt;           // dummy-byte / data-byte counter
    logic [23:0] tmo;           // poll timeout (counts polled bytes)
    logic [15:0] acmd_tries;    // ACMD41 retry counter
    logic [1:0]  sub;           // small per-state byte counter (CRC bytes)
    logic        issued;        // a spi byte has been launched, waiting for done

    logic [47:0] cmd_shift;     // 6-byte command being shifted out
    logic [2:0]  cmd_sendcnt;
    logic [2:0]  need_extra;    // extra response bytes after R1 (0 or 4)
    logic [2:0]  resp_cnt;
    logic [6:0]  ncr;           // response-wait (Ncr) byte counter
    logic [7:0]  r1;            // latched R1 response
    logic [31:0] resp;          // latched R3/R7 trailing bytes

    logic        ccs;           // 1 = SDHC/SDXC block addressing, 0 = SDSC byte addressing
    logic        inited;        // init sequence completed
    logic        cur_wr;        // latched direction of the in-flight request
    logic [31:0] cur_block;     // latched block index
    logic        req_pending;   // a req is latched and waiting to be served

    assign busy  = (state != S_READY && state != S_FAIL) || req_pending;
    // init completes when CMD58 latches CCS and switches sd_clk to 25 MHz;
    // fast_mode is set there and stays high, so it doubles as the ready flag.
    assign ready = fast_mode;
    assign csd   = csd_shift;

    // buffer Port B (8-bit).
    //   write path (S_RD_DATA): the write is combinational, so it lands in the
    //     same cycle spi_done pulses — buffer[cnt] gets the byte just received.
    //   read  path (S_WR_DATA): during the spi_done cycle the address is
    //     prefetched to cnt+1, so dout_b holds the next byte well before the
    //     engine latches it on the following fall_tick.
    assign buf_addr = (state == S_WR_DATA && spi_done && cnt != 10'd511)
                      ? (cnt[8:0] + 9'd1)
                      : cnt[8:0];
    assign buf_we  = (state == S_RD_DATA) && spi_done;
    assign buf_din = spi_rx;

    // The engine latches its tx byte when it begins. For the write data phase
    // that byte must come straight from buf_dout (combinational) -- latching it
    // into a register would capture the pre-prefetch value.
    assign tx_byte = (state == S_WR_DATA) ? buf_dout : spi_tx;

    // address handed to the card: byte address for SDSC, block index for SDHC
    logic [31:0] xfer_arg;
    assign xfer_arg = ccs ? cur_block : (cur_block << 9);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_POWER;
            ret_state   <= S_CMD0;
            pwr_cnt     <= '0;
            cnt         <= '0;
            tmo         <= '0;
            acmd_tries  <= '0;
            sub         <= '0;
            issued      <= 1'b0;
            cmd_shift   <= '0;
            cmd_sendcnt <= '0;
            need_extra  <= '0;
            resp_cnt    <= '0;
            ncr         <= '0;
            r1          <= '0;
            resp        <= '0;
            ccs         <= 1'b0;
            inited      <= 1'b0;
            csd_shift   <= '0;
            cur_wr      <= 1'b0;
            cur_block   <= '0;
            req_pending <= 1'b0;
            fast_mode   <= 1'b0;
            sd_cs_n     <= 1'b1;
            spi_start   <= 1'b0;
            spi_tx      <= 8'hFF;
            done        <= 1'b0;
            error       <= 1'b0;
        end else begin
            // defaults — pulses are re-asserted by the states that need them
            spi_start <= 1'b0;
            done      <= 1'b0;

            // latch an incoming request (one outstanding; a new req overwrites)
            if (req) begin
                req_pending <= 1'b1;
                cur_wr      <= wr;
                cur_block   <= block_addr;
            end

            case (state)

            // ---- power-up ramp wait, CS high ----
            S_POWER: begin
                sd_cs_n <= 1'b1;
                if (pwr_cnt == POWER_WAIT_CYC[16:0] - 17'd1) begin
                    pwr_cnt <= '0;
                    state   <= S_DUMMY;
                end else begin
                    pwr_cnt <= pwr_cnt + 17'd1;
                end
            end

            // ---- >=74 dummy clocks with CS high and MOSI high ----
            S_DUMMY: begin
                if (!issued) begin
                    spi_start <= 1'b1;
                    spi_tx    <= 8'hFF;
                    issued    <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if (cnt == DUMMY_BYTES - 1) begin
                        cnt     <= '0;
                        sd_cs_n <= 1'b0;
                        // launch CMD0 (GO_IDLE_STATE), real CRC7 required
                        cmd_shift   <= {8'h40, 32'h0000_0000, 8'h95};
                        cmd_sendcnt <= '0;
                        need_extra  <= 3'd0;
                        ret_state   <= S_CMD0;
                        state       <= C_SEND;
                    end else begin
                        cnt <= cnt + 10'd1;
                    end
                end
            end

            // ---- command sub-engine: send 6 command bytes ----
            C_SEND: begin
                if (!issued) begin
                    spi_start <= 1'b1;
                    spi_tx    <= cmd_shift[47:40];
                    issued    <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if (cmd_sendcnt == 3'd5) begin
                        ncr   <= '0;
                        state <= C_R1;
                    end else begin
                        cmd_sendcnt <= cmd_sendcnt + 3'd1;
                        cmd_shift   <= {cmd_shift[39:0], 8'h00};
                    end
                end
            end

            // ---- command sub-engine: wait for R1 (poll until bit7 == 0) ----
            C_R1: begin
                if (!issued) begin
                    spi_start <= 1'b1;
                    spi_tx    <= 8'hFF;
                    issued    <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if (!spi_rx[7]) begin
                        r1 <= spi_rx;
                        if (need_extra != 3'd0) begin
                            resp     <= '0;
                            resp_cnt <= '0;
                            state    <= C_EXTRA;
                        end else begin
                            state <= ret_state;
                        end
                    end else if (ncr == 7'd99) begin
                        // no response -> timeout
                        error <= 1'b1;
                        if (inited) begin done <= 1'b1; state <= S_READY; end
                        else            state <= S_FAIL;
                    end else begin
                        ncr <= ncr + 7'd1;
                    end
                end
            end

            // ---- command sub-engine: read 4 trailing bytes (R3 / R7) ----
            C_EXTRA: begin
                if (!issued) begin
                    spi_start <= 1'b1;
                    spi_tx    <= 8'hFF;
                    issued    <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    resp   <= {resp[23:0], spi_rx};
                    if (resp_cnt == 3'd3) state <= ret_state;
                    else                  resp_cnt <= resp_cnt + 3'd1;
                end
            end

            // ---- CMD0 result -> launch CMD8 ----
            S_CMD0: begin
                if (r1 == 8'h01) begin
                    // CMD8: VHS=1 (2.7-3.6V), check pattern 0xAA, real CRC7
                    cmd_shift   <= {8'h48, 32'h0000_01AA, 8'h87};
                    cmd_sendcnt <= '0;
                    need_extra  <= 3'd4;
                    ret_state   <= S_CMD8;
                    state       <= C_SEND;
                end else begin
                    error <= 1'b1;
                    state <= S_FAIL;
                end
            end

            // ---- CMD8 result -> must be a SD2.0 card ----
            S_CMD8: begin
                if (r1[2] || resp[11:0] != 12'h1AA) begin
                    // illegal-command bit set, or voltage/pattern mismatch
                    error <= 1'b1;
                    state <= S_FAIL;
                end else begin
                    acmd_tries  <= '0;
                    // CMD55 (APP_CMD), prefix for ACMD41
                    cmd_shift   <= {8'h77, 32'h0000_0000, 8'h01};
                    cmd_sendcnt <= '0;
                    need_extra  <= 3'd0;
                    ret_state   <= S_ACMD55;
                    state       <= C_SEND;
                end
            end

            // ---- CMD55 done -> issue ACMD41 ----
            S_ACMD55: begin
                // ACMD41 with HCS=1 (host supports high capacity)
                cmd_shift   <= {8'h69, 32'h4000_0000, 8'h01};
                cmd_sendcnt <= '0;
                need_extra  <= 3'd0;
                ret_state   <= S_ACMD41;
                state       <= C_SEND;
            end

            // ---- ACMD41 result -> loop until ready ----
            S_ACMD41: begin
                if (r1 == 8'h00) begin
                    // ready -> CMD58 to read OCR / CCS bit
                    cmd_shift   <= {8'h7A, 32'h0000_0000, 8'h01};
                    cmd_sendcnt <= '0;
                    need_extra  <= 3'd4;
                    ret_state   <= S_CMD58;
                    state       <= C_SEND;
                end else if (r1 == 8'h01) begin
                    if (acmd_tries == 16'hFFFF) begin
                        error <= 1'b1;
                        state <= S_FAIL;
                    end else begin
                        acmd_tries  <= acmd_tries + 16'd1;
                        cmd_shift   <= {8'h77, 32'h0000_0000, 8'h01}; // CMD55 again
                        cmd_sendcnt <= '0;
                        need_extra  <= 3'd0;
                        ret_state   <= S_ACMD55;
                        state       <= C_SEND;
                    end
                end else begin
                    error <= 1'b1;
                    state <= S_FAIL;
                end
            end

            // ---- CMD58 result -> latch CCS, init done ----
            S_CMD58: begin
                if (r1 == 8'h00) begin
                    ccs       <= resp[30];   // OCR bit30 = Card Capacity Status
                    inited    <= 1'b1;
                    fast_mode <= 1'b1;       // switch sd_clk to 25 MHz
                    state     <= S_READY;
                end else begin
                    error <= 1'b1;
                    state <= S_FAIL;
                end
            end

            // =============== capacity query (CMD9 / CSD) ===============
            // Entered from S_READY on a csd_req pulse; runs like a transfer
            // (done/error handshake), not as part of init.
            S_CSD_CMD: begin
                if (r1 == 8'h00) begin
                    tmo   <= '0;
                    state <= S_CSD_TOKEN;
                end else begin
                    error <= 1'b1; done <= 1'b1; state <= S_READY;
                end
            end

            // poll for the data start token 0xFE
            S_CSD_TOKEN: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= 8'hFF; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if (spi_rx == TOKEN_START) begin
                        cnt   <= '0;
                        state <= S_CSD_DATA;
                    end else if (spi_rx != 8'hFF && spi_rx[7:4] == 4'h0) begin
                        // data error token
                        error <= 1'b1; done <= 1'b1; state <= S_READY;
                    end else if (tmo == 24'hFFFFFF) begin
                        error <= 1'b1; done <= 1'b1; state <= S_READY;
                    end else begin
                        tmo <= tmo + 24'd1;
                    end
                end
            end

            // receive the 16 CSD bytes, MSB first into csd_shift
            S_CSD_DATA: begin
                if (spi_done) begin
                    csd_shift <= {csd_shift[119:0], spi_rx};
                    if (cnt == 10'd15) begin
                        cnt    <= '0;
                        sub    <= '0;
                        issued <= 1'b0;      // release the SPI engine for S_CSD_CRC
                        state  <= S_CSD_CRC;
                    end else begin
                        cnt       <= cnt + 10'd1;
                        spi_start <= 1'b1;   // chain the next 0xFF byte
                        spi_tx    <= 8'hFF;
                    end
                end else if (!issued) begin
                    // first byte only: kick off the receive chain
                    spi_start <= 1'b1;
                    spi_tx    <= 8'hFF;
                    issued    <= 1'b1;
                end
            end

            // discard the 2 CRC bytes, then report completion — the raw
            // CSD is already latched in csd_shift (output as `csd`)
            S_CSD_CRC: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= 8'hFF; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if (sub == 2'd1) begin
                        sub  <= '0;
                        done <= 1'b1;
                        state <= S_READY;
                    end else begin
                        sub <= sub + 2'd1;
                    end
                end
            end

            // ---- idle: serve a pending request ----
            S_READY: begin
                if (req_pending) begin
                    req_pending <= 1'b0;
                    error       <= 1'b0;
                    cmd_sendcnt <= '0;
                    need_extra  <= 3'd0;
                    if (cur_wr) begin
                        cmd_shift <= {8'h58, xfer_arg, 8'h01}; // CMD24 WRITE_BLOCK
                        ret_state <= S_WR_CMD;
                    end else begin
                        cmd_shift <= {8'h51, xfer_arg, 8'h01}; // CMD17 READ_SINGLE_BLOCK
                        ret_state <= S_RD_CMD;
                    end
                    state <= C_SEND;
                end else if (csd_req) begin
                    error       <= 1'b0;
                    // CMD9 SEND_CSD — the CSD comes back like a read block
                    cmd_shift   <= {8'h49, 32'h0000_0000, 8'h01};
                    cmd_sendcnt <= '0;
                    need_extra  <= 3'd0;
                    ret_state   <= S_CSD_CMD;
                    state       <= C_SEND;
                end
            end

            // =============== read path ===============
            S_RD_CMD: begin
                if (r1 == 8'h00) begin
                    tmo   <= '0;
                    state <= S_RD_TOKEN;
                end else begin
                    error <= 1'b1; done <= 1'b1; state <= S_READY;
                end
            end

            // poll for the data start token 0xFE
            S_RD_TOKEN: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= 8'hFF; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if (spi_rx == TOKEN_START) begin
                        cnt   <= '0;
                        state <= S_RD_DATA;
                    end else if (spi_rx != 8'hFF && spi_rx[7:4] == 4'h0) begin
                        // data error token
                        error <= 1'b1; done <= 1'b1; state <= S_READY;
                    end else if (tmo == 24'hFFFFFF) begin
                        error <= 1'b1; done <= 1'b1; state <= S_READY;
                    end else begin
                        tmo <= tmo + 24'd1;
                    end
                end
            end

            // receive 512 data bytes; each one is stored into buffer[cnt] by
            // the combinational buf_we/buf_din assigns at the spi_done cycle.
            S_RD_DATA: begin
                if (spi_done) begin
                    if (cnt == 10'd511) begin
                        cnt    <= '0;
                        sub    <= '0;
                        issued <= 1'b0;          // release the SPI engine for S_RD_CRC
                        state  <= S_RD_CRC;
                    end else begin
                        cnt       <= cnt + 10'd1;
                        spi_start <= 1'b1;       // launch the next byte
                        spi_tx    <= 8'hFF;
                    end
                end else if (!issued) begin
                    // first byte only: kick off the receive chain
                    spi_start <= 1'b1;
                    spi_tx    <= 8'hFF;
                    issued    <= 1'b1;
                end
            end

            // discard the 2 CRC bytes that follow the data block
            S_RD_CRC: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= 8'hFF; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if (sub == 2'd1) begin sub <= '0; state <= S_TRAILER; end
                    else                   sub <= sub + 2'd1;
                end
            end

            // =============== write path ===============
            S_WR_CMD: begin
                if (r1 == 8'h00) begin
                    state <= S_WR_PRE;
                end else begin
                    error <= 1'b1; done <= 1'b1; state <= S_READY;
                end
            end

            // one gap byte before the data token
            S_WR_PRE: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= 8'hFF; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0; state <= S_WR_TOKEN;
                end
            end

            // send the data start token
            S_WR_TOKEN: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= TOKEN_START; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    cnt    <= '0;
                    state  <= S_WR_DATA;
                end
            end

            // send 512 data bytes read from the buffer (Port B), pipelined:
            // tx_byte = buf_dout, and buf_addr is prefetched to cnt+1 in the
            // spi_done cycle, so the next byte is ready before the engine
            // latches it.
            S_WR_DATA: begin
                if (spi_done) begin
                    if (cnt == 10'd511) begin
                        cnt    <= '0;
                        sub    <= '0;
                        issued <= 1'b0;          // release the SPI engine for S_WR_CRC
                        state  <= S_WR_CRC;
                    end else begin
                        cnt       <= cnt + 10'd1;
                        spi_start <= 1'b1;       // launch the next byte
                    end
                end else if (!issued) begin
                    // first byte only: kick off the send chain (buffer[0])
                    spi_start <= 1'b1;
                    issued    <= 1'b1;
                end
            end

            // send 2 dummy CRC bytes (data CRC disabled in SPI mode)
            S_WR_CRC: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= 8'hFF; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if (sub == 2'd1) begin sub <= '0; state <= S_WR_RESP; end
                    else                   sub <= sub + 2'd1;
                end
            end

            // read the data-response byte: xxx0_0101 = accepted
            S_WR_RESP: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= 8'hFF; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if ((spi_rx & 8'h1F) == 8'h05) begin
                        tmo   <= '0;
                        state <= S_WR_BUSY;
                    end else begin
                        error <= 1'b1; done <= 1'b1; state <= S_READY;
                    end
                end
            end

            // wait while the card holds MISO low (programming busy)
            S_WR_BUSY: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= 8'hFF; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    if (spi_rx == 8'hFF) begin
                        state <= S_TRAILER;
                    end else if (tmo == 24'hFFFFFF) begin
                        error <= 1'b1; done <= 1'b1; state <= S_READY;
                    end else begin
                        tmo <= tmo + 24'd1;
                    end
                end
            end

            // 8 trailing clocks, then signal completion
            S_TRAILER: begin
                if (!issued) begin
                    spi_start <= 1'b1; spi_tx <= 8'hFF; issued <= 1'b1;
                end else if (spi_done) begin
                    issued <= 1'b0;
                    done   <= 1'b1;
                    state  <= S_READY;
                end
            end

            // terminal init-failure state
            S_FAIL: begin
                req_pending <= 1'b0;   // ignore requests once init has failed
            end

            default: state <= S_FAIL;
            endcase
        end
    end

endmodule
