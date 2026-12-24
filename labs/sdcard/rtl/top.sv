// sdcard demo top
//
//  spi_pll (50 MHz crystal -> 100 MHz)
//      uart (rx fifo) -> command parser
//                             |  read / write sector
//                             v
//                        sdcard_ctrl (512-byte memory) <-> sdcard_spi_driver <-> SD card
//                             |
//                             v  read 512 bytes
//                        uart (tx fifo)
//
//  The whole design runs in the 100 MHz clk domain (single domain, no CDC).
//  sdcard_ctrl and sdcard_spi_driver divides this 100 MHz clock down to the SPI sd_clk
//  (25 MHz run / ~390 kHz init).
//
//  Command protocol (UART frames):
//      read  : 0x01, addr[31:24], addr[23:16], addr[15:8], addr[7:0]
//      write : 0x02, addr[31:24], addr[23:16], addr[15:8], addr[7:0],
//              followed by 512 data bytes (byte 0 first)
//  The sector address is big-endian (byte 1 = MSB).
//  0x01 reads the sector from the SD card and streams it back byte 0..511.
//  0x02 loads the 512 data bytes into sdcard_ctrl, writes them to the sector
//  and replies "WROK".
//  An unrecognized command byte sends "BADCMD", a failed read sends "RDERR",
//  and a failed write sends "WRERR".
//
//  UART framing is 8-N-1; the 517-byte write frame may be sent back-to-back.
//
//  After reset, once sdcard_spi_driver finishes SD-card initialization and
//  the capacity query (CMD9) succeeds, the design sends "READY" followed by
//  the card size as 4 bytes (block count, big-endian, MSB first) before it
//  starts accepting command frames. If initialization fails it sends
//  "INITERR" and stops.

module top #(
    parameter int BAUD_RATE         = 921600,
    parameter int SD_POWER_WAIT_CYC = 100_000   // ~1 ms @ 100 MHz
) (
    input  logic sys_clk,       // 50 MHz board crystal
    input  logic rst_n,         // active-low board reset

    // UART
    input  logic uart_rx,
    output logic uart_tx,

    // SPI pins to the SD socket
    output logic sd_clk,
    output logic sd_cs_n,
    output logic sd_mosi,
    input  logic sd_miso,
    output logic sd_data1, // not used but set to z
    output logic sd_data2  // not used but set to z
);

    localparam int CLK_FREQ_HZ = 100_000_000;   // clk

    // ================================================================
    //  PLL: 50 MHz in -> 100 MHz
    // ================================================================
    logic clk;        // 100 MHz
    logic pll_lock;

    spi_pll u_pll (
        .clk_in  (sys_clk),
        .clk_out (clk),
        .locked  (pll_lock)
    );

    // hold the design in reset until board reset is released and the PLL locks
    logic rst_n_i;
    assign rst_n_i = rst_n & pll_lock;

    // ================================================================
    //  UART (with rx / tx fifos)
    // ================================================================
    logic       rx_rd_en;
    logic [7:0] rx_dout;       // valid the cycle after rx_rd_en
    logic       rx_empty;

    logic       tx_wr_en;
    logic [7:0] tx_din;
    logic       tx_full;

    uart #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE)
    ) u_uart (
        .clk        (clk),
        .rst_n      (rst_n_i),
        .rx         (uart_rx),
        .tx         (uart_tx),
        .rx_rd_en   (rx_rd_en),
        .rx_rd_data (rx_dout),
        .rx_empty   (rx_empty),
        .rx_full    (),
        .tx_wr_en   (tx_wr_en),
        .tx_wr_data (tx_din),
        .tx_empty   (),
        .tx_full    (tx_full)
    );

    // tx_full only reflects a push one cycle after tx_wr_en, so never push
    // on two consecutive cycles -- otherwise the second byte can be dropped
    // when the fifo has exactly one free slot.
    logic tx_can_push;
    assign tx_can_push = !tx_full && !tx_wr_en;

    // ================================================================
    //  SD card controller
    // ================================================================
    logic        sd_req;
    logic        sd_wr;         // 1 = write memory to the card, 0 = read
    logic [31:0] sd_block_addr;
    logic        sd_busy;
    logic        sd_ready;      // high once SD-card init has completed
    logic        sd_done;
    logic        sd_error;
    logic [31:0] sd_blocks;     // card size in 512-byte blocks (valid with sd_ready)

    logic        mem_we;
    logic [6:0]  mem_addr;
    logic [31:0] mem_wdata;
    logic [31:0] mem_rdata;

    sdcard_ctrl #(.POWER_WAIT_CYC(SD_POWER_WAIT_CYC)) u_sd (
        .clk        (clk),
        .rst_n      (rst_n_i),

        .req        (sd_req),
        .wr         (sd_wr),
        .addr       (sd_block_addr),
        .busy       (sd_busy),
        .ready      (sd_ready),
        .done       (sd_done),
        .error      (sd_error),
        .blocks     (sd_blocks),

        .data_we    (mem_we),
        .data_addr  (mem_addr),
        .data_wdata (mem_wdata),
        .data_rdata (mem_rdata),

        .sd_clk     (sd_clk),
        .sd_cs_n    (sd_cs_n),
        .sd_mosi    (sd_mosi),
        .sd_miso    (sd_miso)
    );

    // ================================================================
    //  status strings sent over the UART
    // ================================================================
    typedef enum logic [2:0] {
        M_READY,
        M_INITERR,
        M_WROK,
        M_BADCMD,
        M_RDERR,
        M_WRERR
    } msg_t;

    // text is right-justified: the first char sits in the highest used byte
    function automatic logic [55:0] msg_text(input msg_t m);
        case (m)
            M_READY:   msg_text = "READY";
            M_INITERR: msg_text = "INITERR";
            M_WROK:    msg_text = "WROK";
            M_BADCMD:  msg_text = "BADCMD";
            M_RDERR:   msg_text = "RDERR";
            default:   msg_text = "WRERR";
        endcase
    endfunction

    // index of the last character (length - 1)
    function automatic logic [2:0] msg_last(input msg_t m);
        case (m)
            M_READY:   msg_last = 3'd4;
            M_INITERR: msg_last = 3'd6;
            M_WROK:    msg_last = 3'd3;
            M_BADCMD:  msg_last = 3'd5;
            default:   msg_last = 3'd4;    // RDERR / WRERR
        endcase
    endfunction

    // ================================================================
    //  command orchestrator
    // ================================================================
    typedef enum logic [3:0] {
        F_GREET,     // wait for SD init, then report READY / INITERR
        F_COLLECT,   // gather a 5-byte command frame from the uart
        F_CHECK,     // validate the command byte
        F_LOAD,      // write: load 512 bytes from the uart into sdcard_ctrl
        F_SDXFER,    // trigger the SD read/write, wait for completion
        F_COPY,      // read: copy 512 bytes from sdcard_ctrl to the uart
        F_MSG,       // send a status string, then go to msg_next
        F_SIZE,      // after READY: send the 4-byte card size, MSB first
        F_HALT       // SD init failed: stop
    } fstate_t;

    fstate_t     fstate;
    fstate_t     msg_next;      // state after F_MSG
    msg_t        msg;           // string being sent in F_MSG
    logic [2:0]  msg_idx;       // char index into msg
    logic [31:0] size_reg;      // card size being shifted out in F_SIZE, MSB first

    logic [39:0] cmd_sh;        // 5-byte command shift register {b0,b1,b2,b3,b4}
    logic [2:0]  rx_cnt;        // command bytes collected so far
    logic [1:0]  rx_phase;      // uart rx read pipeline stage (0..2)
    logic        req_sent;      // sd_req pulse already issued

    logic [6:0]  word_idx;      // 32-bit word index into sdcard_ctrl memory (0..127)
    logic [1:0]  copy_cs;       // 0 = address settle, 1 = capture, 2 = push bytes
    logic [31:0] word_reg;      // word being assembled (F_LOAD) / sent (F_COPY)
    logic [1:0]  byte_idx;      // byte within word_reg (0..3)

    // rx_dout is valid in rx_phase 2 (fifo has registered dout)
    logic rx_byte_valid;
    assign rx_byte_valid = (rx_phase == 2'd2);

    // F_LOAD writes each word as its 4th byte arrives (little-endian)
    assign mem_we    = (fstate == F_LOAD) && rx_byte_valid && (byte_idx == 2'd3);
    assign mem_wdata = {rx_dout, word_reg[31:8]};
    assign mem_addr  = word_idx;

    always_ff @(posedge clk or negedge rst_n_i) begin
        if (!rst_n_i) begin
            fstate        <= F_GREET;
            msg_next      <= F_COLLECT;
            msg           <= M_READY;
            msg_idx       <= '0;
            size_reg      <= '0;
            cmd_sh        <= '0;
            rx_cnt        <= '0;
            rx_phase      <= 2'd0;
            req_sent      <= 1'b0;
            rx_rd_en      <= 1'b0;
            sd_req        <= 1'b0;
            sd_wr         <= 1'b0;
            sd_block_addr <= '0;
            tx_wr_en      <= 1'b0;
            tx_din        <= 8'h0;
            word_idx      <= '0;
            copy_cs       <= '0;
            word_reg      <= '0;
            byte_idx      <= '0;
        end else begin
            // default pulses
            rx_rd_en <= 1'b0;
            sd_req   <= 1'b0;
            tx_wr_en <= 1'b0;

            // uart rx read pipeline, used by F_COLLECT and F_LOAD:
            // rx_rd_en is high in phase 1, rx_dout is valid in phase 2.
            if (fstate == F_COLLECT || fstate == F_LOAD) begin
                case (rx_phase)
                    2'd0: if (!rx_empty) begin
                              rx_rd_en <= 1'b1;
                              rx_phase <= 2'd1;
                          end
                    2'd1:    rx_phase <= 2'd2;
                    default: rx_phase <= 2'd0;
                endcase
            end

            case (fstate)

            // ---- wait for SD init, then announce the result ----
            F_GREET: begin
                if (sd_ready) begin
                    msg      <= M_READY;
                    msg_next <= F_SIZE;      // READY is followed by the size
                    fstate   <= F_MSG;
                end else if (!sd_busy && sd_error) begin
                    msg      <= M_INITERR;
                    msg_next <= F_HALT;
                    fstate   <= F_MSG;
                end
            end

            // ---- collect a 5-byte command frame ----
            F_COLLECT: begin
                if (rx_byte_valid) begin
                    cmd_sh <= {cmd_sh[31:0], rx_dout};
                    if (rx_cnt == 3'd4) begin
                        rx_cnt <= '0;
                        fstate <= F_CHECK;
                    end else begin
                        rx_cnt <= rx_cnt + 3'd1;
                    end
                end
            end

            // ---- validate: byte 0 selects read (0x01) or write (0x02) ----
            F_CHECK: begin
                sd_block_addr <= cmd_sh[31:0];       // big-endian sector address
                req_sent      <= 1'b0;
                word_idx      <= '0;
                byte_idx      <= '0;
                case (cmd_sh[39:32])
                    8'h01: begin
                        sd_wr  <= 1'b0;
                        fstate <= F_SDXFER;
                    end
                    8'h02: begin
                        sd_wr  <= 1'b1;
                        fstate <= F_LOAD;            // payload comes first
                    end
                    default: begin
                        msg      <= M_BADCMD;        // unknown command, report it
                        msg_next <= F_COLLECT;
                        fstate   <= F_MSG;
                    end
                endcase
            end

            // ---- write: receive 512 bytes into sdcard_ctrl memory ----
            // mem_we fires combinationally on each word's 4th byte.
            F_LOAD: begin
                if (rx_byte_valid) begin
                    word_reg <= {rx_dout, word_reg[31:8]};
                    byte_idx <= byte_idx + 2'd1;
                    if (byte_idx == 2'd3) begin
                        if (word_idx == 7'd127) begin
                            word_idx <= '0;
                            fstate   <= F_SDXFER;
                        end else begin
                            word_idx <= word_idx + 7'd1;
                        end
                    end
                end
            end

            // ---- run the SD transfer (read or write), wait for completion ----
            F_SDXFER: begin
                if (!req_sent) begin
                    sd_req   <= 1'b1;                // 1-cycle request pulse
                    req_sent <= 1'b1;
                end else if (sd_done) begin
                    req_sent <= 1'b0;
                    msg_next <= F_COLLECT;
                    if (sd_error) begin
                        if (sd_wr) msg <= M_WRERR;
                        else       msg <= M_RDERR;
                        fstate <= F_MSG;
                    end else if (sd_wr) begin
                        msg    <= M_WROK;            // write done, acknowledge
                        fstate <= F_MSG;
                    end else begin
                        word_idx <= '0;
                        copy_cs  <= 2'd0;
                        fstate   <= F_COPY;
                    end
                end
            end

            // ---- read: copy 512 bytes (128 words) to the uart ----
            F_COPY: begin
                case (copy_cs)
                    2'd0: copy_cs <= 2'd1;           // mem_rdata <= mem[word_idx]
                    2'd1: begin
                        word_reg <= mem_rdata;       // capture word[word_idx]
                        byte_idx <= 2'd0;
                        copy_cs  <= 2'd2;
                    end
                    default: begin                   // push 4 bytes, little-endian
                        if (tx_can_push) begin
                            tx_wr_en <= 1'b1;
                            tx_din   <= word_reg[8*byte_idx +: 8];
                            if (byte_idx == 2'd3) begin
                                if (word_idx == 7'd127) begin
                                    word_idx <= '0;
                                    fstate   <= F_COLLECT;
                                end else begin
                                    word_idx <= word_idx + 7'd1;
                                    copy_cs  <= 2'd0;
                                end
                            end else begin
                                byte_idx <= byte_idx + 2'd1;
                            end
                        end
                    end
                endcase
            end

            // ---- send the status string `msg` ----
            F_MSG: begin
                if (tx_can_push) begin
                    tx_wr_en <= 1'b1;
                    tx_din   <= msg_text(msg) >> (8 * (msg_last(msg) - msg_idx));
                    if (msg_idx == msg_last(msg)) begin
                        msg_idx <= '0;
                        if (msg_next == F_SIZE)
                            size_reg <= sd_blocks;   // capture for F_SIZE
                        fstate <= msg_next;
                    end else begin
                        msg_idx <= msg_idx + 3'd1;
                    end
                end
            end

            // ---- send the 4-byte card size (block count, MSB first) ----
            // size_reg was loaded when the READY string finished; shift the
            // top byte out on each push. sd_blocks is stable by then: sd_ready
            // already implies the query completed and sdcard_ctrl latched it.
            F_SIZE: begin
                if (tx_can_push) begin
                    tx_wr_en <= 1'b1;
                    tx_din   <= size_reg[31:24];
                    size_reg <= {size_reg[23:0], 8'h00};
                    if (byte_idx == 2'd3) begin
                        byte_idx <= '0;
                        fstate   <= F_COLLECT;
                    end else begin
                        byte_idx <= byte_idx + 2'd1;
                    end
                end
            end

            F_HALT: ;

            default: fstate <= F_COLLECT;
            endcase
        end
    end

    assign sd_data1 = 1'bz;
    assign sd_data2 = 1'bz;
endmodule
