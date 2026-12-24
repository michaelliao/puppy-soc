/**
 * 74HC595驱动
 *
 * 每34个clk周期为一帧，前32个clk周期产生16个shcp，对应输出16bit的{seg, sel}，最后两个clk周期产生1个stcp。
 *
 * 调用方确保前32个clk周期内，seg和sel的值不变。
 *
 * done信号在第32个clk周期拉高，表示一帧数据已经输出完成。
 */
module dt_74hc595 (
    input logic clk,
    input logic [7:0] seg,
    input logic [7:0] sel,
    output logic shcp,
    output logic stcp,
    output logic ds,
    output logic done
);

    wire [15:0] frame = {seg, sel};
    logic [5:0] cnt = 0;

    // cnt计数器：0 ~ 33
    always_ff @(posedge clk) begin
        if (cnt < 33) begin
            cnt <= cnt + 1'b1;
        end else begin
            cnt <= 0;
        end
    end

    // 输出shcp, stcp, ds, done
    always_ff @(posedge clk) begin
        if (cnt < 32) begin
            shcp <= cnt[0];
            ds <= frame[15 - cnt[4:1]];
        end else begin
            shcp <= 0;
            ds <= 0;
        end
        stcp <= (cnt == 6'd33);
        done <= (cnt == 6'd32);
    end

endmodule
