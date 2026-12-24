/**
 * 分频器，确保DIV参数为2的N次方。
 */
module clk_divider #(
    parameter int DIV = 4
) (
    input logic clk_in,
    output logic clk_out
);
    generate
        if ((DIV & (DIV - 1)) != 0) begin : gen_div_check
            $fatal(1, "ERR_PARAM: DIV (%0d) must be a power of 2", DIV);
        end
    endgenerate

    localparam int CNT_W = $clog2(DIV);

    logic [CNT_W-1:0] cnt = 0;

    always_ff @(posedge clk_in) begin
        cnt <= cnt + 1'b1;
        clk_out <= cnt[CNT_W-1];
    end

endmodule
