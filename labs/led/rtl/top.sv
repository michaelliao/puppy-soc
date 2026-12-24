/**
 * 8个LED流水灯，每1秒切换一个LED
 */
module top #(
    parameter int CLK_FREQ_HZ = 50_000_000
) (
    input  logic clk,
    output logic [7:0] leds
);

    localparam int CNT_W = $clog2(CLK_FREQ_HZ);
    localparam int NUM_W = $clog2(8);

    logic [CNT_W-1:0] cnt = 0;
    logic [NUM_W-1:0] idx = 0;

    always_ff @(posedge clk) begin
        if (cnt < CLK_FREQ_HZ - 1) begin
            cnt <= cnt + 1'b1;
        end else begin
            cnt <= 0;
        end
        if (cnt == 0) begin
            if (idx == 8 - 1) begin
                idx <= 0;
            end else begin
                idx <= idx + 1;
            end
        end
    end

    always_comb begin
        for (int i = 0; i < 8; i++) begin
            leds[i] = (i == idx);
        end
    end

endmodule
