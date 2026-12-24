`include "dt_chars.svh"

module top (
    input logic clk,
    output logic shcp,
    output logic stcp,
    output logic ds
);

    logic clk_595;

    // 50MHz / 64 = 781.25kHz
    clk_divider #(
        .DIV(64)
    ) u_clk_divider (
        .clk_in(clk),
        .clk_out(clk_595)
    );

    // COOL CAFE
    localparam logic [63:0] seg_chars = make_chars("COOLCAFE");

    logic [7:0] seg;
    logic [7:0] sel;
    logic [2:0] idx = 0;
    logic done;

    dt_74hc595 u_dt_74hc595 (
        .clk(clk_595),
        .seg(seg),
        .sel(sel),
        .shcp(shcp),
        .stcp(stcp),
        .ds(ds),
        .done(done)
    );

    always_ff @(posedge clk_595) begin
        if (done) begin
            idx <= idx + 1'b1;
        end
    end

    always_comb begin
        sel = 8'b0000_0001 << idx;
        seg = seg_chars[idx*8 +: 8];
    end

endmodule
