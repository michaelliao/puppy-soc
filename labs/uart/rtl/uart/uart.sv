// UART core with 16550A-style FIFO buffering.
//
// This is a subset of the 16550A: fixed 8-N-1 framing, no register file, no
// modem control lines, no interrupt controller, no divisor latch (the baud
// rate is a parameter). What it does take from the 16550A is the shape of
// the datapath -- two independent 16-byte FIFOs between the host and the
// serial shifters:
//
//   host --tx_wr_en/tx_wr_data--> [ tx fifo ] --> uart_tx --> tx pin
//   host <--rx_rd_en/rx_rd_data-- [ rx fifo ] <-- uart_rx <-- rx pin
//
// The host side is a plain FIFO handshake rather than a bus, so a register
// file can be layered on later: tx_wr_en/tx_wr_data become THR writes,
// rx_rd_en/rx_rd_data become RBR reads, and the flags below become LSR bits.
//
// Read latency: rx_rd_data is valid the cycle AFTER rx_rd_en is asserted,
// because fifo.sv registers its output. A register front end will want a
// show-ahead (first-word-fall-through) FIFO instead, so that an RBR read
// returns the head byte in the same cycle as the address decode.

module uart #(
    parameter int CLK_FREQ_HZ = 50_000_000,
    parameter int BAUD_RATE   = 921600,
    parameter int FIFO_DEPTH  = 16   // 16550A buffer depth; fifo.sv requires a power of 2
) (
    input  logic       clk,
    input  logic       rst_n,

    // --- serial side ---
    input  logic       rx,           // async from pad; synchronized inside uart_rx
    output logic       tx,

    // --- host side: receive buffer (RBR) ---
    input  logic       rx_rd_en,     // pop one byte; rx_rd_data valid next cycle
    output logic [7:0] rx_rd_data,
    output logic       rx_empty,
    output logic       rx_full,

    // --- host side: transmit holding register (THR) ---
    input  logic       tx_wr_en,     // push one byte; ignored when tx_full
    input  logic [7:0] tx_wr_data,
    output logic       tx_empty,     // tx FIFO drained (the shifter may still be busy)
    output logic       tx_full
);

    // ------------------------------------------------------------------
    // receive path: rx pin -> uart_rx -> rx fifo -> host
    // ------------------------------------------------------------------
    logic [7:0] rx_data;
    logic       rx_valid;

    uart_rx #(.CLK_FREQ_HZ(CLK_FREQ_HZ), .BAUD_RATE(BAUD_RATE)) u_rx (
        .clk       (clk),
        .rst_n     (rst_n),
        .rx        (rx),
        .data      (rx_data),
        .data_valid(rx_valid),
        // The byte is delivered with the data; a stop-bit error pulse has
        // no byte identity once the rx FIFO is in the path, so it is left
        // unconnected here instead of surfacing a misleading flag.
        .frame_err ()
    );

    // fifo.sv gates writes on !full internally:
    logic rx_fifo_wr_en;
    assign rx_fifo_wr_en = rx_valid && !rx_full;

    fifo #(.DEPTH(FIFO_DEPTH), .DATA_WIDTH(8)) u_rx_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .wr_en (rx_fifo_wr_en),
        .din   (rx_data),
        .rd_en (rx_rd_en),
        .dout  (rx_rd_data),
        .full  (rx_full),
        .empty (rx_empty)
    );

    // ------------------------------------------------------------------
    // transmit path: host -> tx fifo -> uart_tx -> tx pin
    // ------------------------------------------------------------------
    logic [7:0] tx_fifo_dout;
    logic       tx_fifo_rd_en;

    fifo #(.DEPTH(FIFO_DEPTH), .DATA_WIDTH(8)) u_tx_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .wr_en (tx_wr_en),
        .din   (tx_wr_data),
        .rd_en (tx_fifo_rd_en),
        .dout  (tx_fifo_dout),
        .full  (tx_full),
        .empty (tx_empty)
    );

    // Drain the tx FIFO into the shifter, one byte per frame.
    //
    // The FIFO has one cycle of read latency: we assert rd_en in T_POP,
    // tx_fifo_dout becomes valid the next cycle in T_SEND, and we pulse
    // tx_start to hand the byte to uart_tx. tx_ready drops one cycle after
    // we assert tx_start, so the T_SEND exit waits for it to go true again
    // (end-of-frame) before fetching the next entry.
    typedef enum logic [1:0] {
        T_IDLE,
        T_POP,
        T_SEND
    } drain_state_t;

    drain_state_t drain_state;
    logic         tx_start;
    logic         tx_ready;

    assign tx_fifo_rd_en = (drain_state == T_IDLE) && !tx_empty && tx_ready;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            drain_state <= T_IDLE;
            tx_start    <= 1'b0;
        end else begin
            tx_start <= 1'b0;
            case (drain_state)
                T_IDLE: begin
                    if (tx_fifo_rd_en) drain_state <= T_POP;
                end
                T_POP: begin
                    tx_start    <= 1'b1;
                    drain_state <= T_SEND;
                end
                T_SEND: begin
                    if (tx_ready && !tx_start) drain_state <= T_IDLE;
                end
                default: drain_state <= T_IDLE;
            endcase
        end
    end

    uart_tx #(.CLK_FREQ_HZ(CLK_FREQ_HZ), .BAUD_RATE(BAUD_RATE)) u_tx (
        .clk       (clk),
        .rst_n     (rst_n),
        .data      (tx_fifo_dout),
        .data_valid(tx_start),
        .ready     (tx_ready),
        .tx        (tx)
    );

endmodule
