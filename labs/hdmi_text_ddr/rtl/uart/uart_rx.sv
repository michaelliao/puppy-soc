// 8-N-1 UART receiver.
//
// Frame: 1 start bit (low) + 8 data bits (LSB first) + 1 stop bit (high).
// The external rx pin is synchronized internally via a 2-FF chain so the
// caller can wire the FPGA pad straight in.
//
// Sampling strategy: every cell (start, data, stop) is held for the full
// BIT_TICKS clk cycles and sampled once, at its midpoint — the point
// where line jitter, baud drift and sync-chain delay all have the most
// slack. No majority vote / re-sampling: bit errors are not filtered in
// hardware; the layer above detects them (frame_err for the stop bit,
// CRC / protocol checks for the data).
//
// The stop cell ends at its midpoint, so the receiver re-arms in time
// for a back-to-back frame and never accumulates drift. A stop bit that
// samples 0 pulses frame_err, but the byte is delivered regardless:
// dropping it would silently shift the whole byte stream, while a wrong
// byte is caught by the CRC in software. (The 16550 keeps the byte and
// sets an LSR flag too; here the flag is a wire.)

module uart_rx #(
    parameter int CLK_FREQ_HZ = 50_000_000,
    parameter int BAUD_RATE   = 921600
) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       rx,           // async from pad; synced inside
    output logic [7:0] data,
    output logic       data_valid,   // 1-cycle pulse when data is updated
    output logic       frame_err     // same-cycle pulse: stop bit sampled 0
);

    localparam int BIT_TICKS  = CLK_FREQ_HZ / BAUD_RATE;
    localparam int HALF_TICKS = BIT_TICKS / 2;
    localparam int CNT_W      = $clog2(BIT_TICKS + 1);

    // Two-stage flip-flop synchronizer: tames metastability on rx before
    // any FSM logic samples it. Reset to 1 (idle level) so we never see a
    // spurious "start bit" coming out of reset.
    logic rx_ff0, rx_s;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_ff0 <= 1'b1;
            rx_s   <= 1'b1;
        end else begin
            rx_ff0 <= rx;
            rx_s   <= rx_ff0;
        end
    end

    typedef enum logic [1:0] {
        S_IDLE,
        S_START,
        S_DATA,
        S_STOP
    } state_t;

    state_t            state;
    logic [CNT_W-1:0]  tick_cnt;
    logic [2:0]        bit_idx;
    logic [7:0]        shift;
    logic              bit_sample;   // latched midpoint sample of current bit cell

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            tick_cnt   <= '0;
            bit_idx    <= '0;
            shift      <= '0;
            bit_sample <= 1'b1;
            data       <= '0;
            data_valid <= 1'b0;
            frame_err  <= 1'b0;
        end else begin
            data_valid <= 1'b0;
            frame_err  <= 1'b0;

            // Midpoint capture is shared across all active states: whenever
            // we're inside a bit cell, at HALF_TICKS-1 latch rx_s.
            if (state != S_IDLE && tick_cnt == CNT_W'(HALF_TICKS - 1))
                bit_sample <= rx_s;

            case (state)
                S_IDLE: begin
                    tick_cnt <= '0;
                    bit_idx  <= '0;
                    if (!rx_s) state <= S_START;
                end

                S_START: begin
                    if (tick_cnt == CNT_W'(BIT_TICKS - 1)) begin
                        tick_cnt <= '0;
                        // Glitch reject: midpoint of start bit must be 0.
                        if (bit_sample) state <= S_IDLE;
                        else            state <= S_DATA;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_DATA: begin
                    if (tick_cnt == CNT_W'(BIT_TICKS - 1)) begin
                        tick_cnt <= '0;
                        shift    <= {bit_sample, shift[7:1]};   // LSB first
                        if (bit_idx == 3'd7)
                            state <= S_STOP;
                        else
                            bit_idx <= bit_idx + 3'd1;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                // End the frame at the stop-bit midpoint rather than its end:
                // back-to-back 8-N-1 frames start right after the stop bit,
                // so waiting the full cell would make the receiver slip a
                // few clks per frame until it loses sync. The remaining half
                // cell is spent in S_IDLE, which catches the next start bit.
                //
                // The byte is delivered regardless of the stop sample; a 0
                // only pulses frame_err — dropping the byte would silently
                // shift the whole byte stream, while a wrong byte is caught
                // by the software CRC / protocol checks.
                S_STOP: begin
                    if (tick_cnt == CNT_W'(HALF_TICKS - 1)) begin
                        tick_cnt <= '0;
                        data       <= shift;
                        data_valid <= 1'b1;
                        // Read rx_s, not bit_sample: the shared sampler
                        // latches bit_sample this same tick (non-blocking),
                        // so it still holds bit 7's value here.
                        frame_err  <= ~rx_s;
                        state <= S_IDLE;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
