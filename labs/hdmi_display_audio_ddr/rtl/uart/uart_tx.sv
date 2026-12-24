// 8-N-1 UART transmitter.
//
// Assert data_valid for one clk with data on the bus while ready is high
// to enqueue a byte; the line goes 0 (start) -> data[0..7] -> 1 (stop),
// each held for BIT_TICKS clk cycles.

module uart_tx #(
    parameter int CLK_FREQ_HZ = 50_000_000,
    parameter int BAUD_RATE   = 921600
) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic [7:0] data,
    input  logic       data_valid,
    output logic       ready,        // high when idle and accepting a byte
    output logic       tx
);

    localparam int BIT_TICKS = CLK_FREQ_HZ / BAUD_RATE;
    localparam int CNT_W     = $clog2(BIT_TICKS + 1);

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

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            tick_cnt <= '0;
            bit_idx  <= '0;
            shift    <= '0;
            tx       <= 1'b1;
        end else begin
            case (state)
                S_IDLE: begin
                    tx       <= 1'b1;
                    tick_cnt <= '0;
                    bit_idx  <= '0;
                    if (data_valid) begin
                        shift <= data;
                        tx    <= 1'b0;       // start bit drives next cycle
                        state <= S_START;
                    end
                end

                S_START: begin
                    if (tick_cnt == CNT_W'(BIT_TICKS - 1)) begin
                        tick_cnt <= '0;
                        tx       <= shift[0];
                        state    <= S_DATA;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_DATA: begin
                    if (tick_cnt == CNT_W'(BIT_TICKS - 1)) begin
                        tick_cnt <= '0;
                        shift    <= {1'b0, shift[7:1]};
                        if (bit_idx == 3'd7) begin
                            tx    <= 1'b1;   // stop bit
                            state <= S_STOP;
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                            tx      <= shift[1];   // post-shift bit 0
                        end
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_STOP: begin
                    tx <= 1'b1;
                    if (tick_cnt == CNT_W'(BIT_TICKS - 1)) begin
                        tick_cnt <= '0;
                        state    <= S_IDLE;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    assign ready = (state == S_IDLE);

endmodule
