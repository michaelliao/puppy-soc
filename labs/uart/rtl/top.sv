// UART echo top.
//
// All the UART machinery (shifters plus the rx/tx FIFOs) lives in uart.sv.
// This top is just the "host": it pops each received byte out of the rx
// FIFO and pushes the same byte into the tx FIFO. Send "hello" and the
// reply is "hello": every byte goes back unchanged, in order.

module top #(
    parameter int CLK_FREQ_HZ = 50_000_000,
    parameter int BAUD_RATE   = 921600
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
        .rx_full    (),
        .tx_wr_en   (tx_wr_en),
        .tx_wr_data (tx_wr_data),
        .tx_empty   (),
        .tx_full    (tx_full)
    );

    // --- rx fifo -> tx fifo ---
    //
    // rx_rd_data is only valid the cycle after rx_rd_en, so a one-byte
    // holding register bridges the two FIFOs:
    //
    //   pop_pending : rx_rd_en was asserted last cycle, data lands now
    //   hold_valid  : a byte is parked, waiting for room in the tx FIFO
    //
    // Popping only while the holding register is free keeps exactly one byte
    // in flight, so a full tx FIFO backpressures instead of dropping.
    logic [7:0] hold;        // the byte to send back, i.e. the received byte
    logic       hold_valid;
    logic       pop_pending;

    assign rx_rd_en   = !rx_empty && !pop_pending && !hold_valid;
    assign tx_wr_en   = hold_valid && !tx_full;
    assign tx_wr_data = hold;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hold        <= '0;
            hold_valid  <= 1'b0;
            pop_pending <= 1'b0;
        end else begin
            pop_pending <= rx_rd_en;

            if (pop_pending) begin
                hold       <= rx_rd_data;
                hold_valid <= 1'b1;
            end else if (tx_wr_en) begin
                hold_valid <= 1'b0;
            end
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
