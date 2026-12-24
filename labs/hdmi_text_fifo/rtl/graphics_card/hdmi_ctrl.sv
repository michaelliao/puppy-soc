// HDMI encoder and output: TMDS 8b/10b encoders + 10:1 serializers, plain
// DVI (hdmi_display_audio_ddr runs the same chain with the HDMI data-island
// framing added for audio). ddio maps to the Gowin ODDR primitive in
// synthesis (VENDOR_GOWIN, see config.svh) and to fabric logic in Icarus
// (which predefines __ICARUS__, so VENDOR_GOWIN stays undefined).
module hdmi_ctrl
(
    input logic clk_1x,
    input logic clk_5x,
    input logic rst_n,

    input logic [7:0] rgb_r,
    input logic [7:0] rgb_g,
    input logic [7:0] rgb_b,

    input logic hsync,
    input logic vsync,
    input logic de,

    output logic hdmi_clk_p,
    output logic hdmi_clk_n,
    output logic hdmi_r_p,
    output logic hdmi_r_n,
    output logic hdmi_g_p,
    output logic hdmi_g_n,
    output logic hdmi_b_p,
    output logic hdmi_b_n
);

    // ------------------------------------------------------------------
    // TMDS 8b/10b encoders + 10:1 LVDS serializers.
    // Three tmds_encoder + par_to_ser pairs drive the R/G/B data lanes;
    // the clock lane sends the fixed pattern 10'b1111100000 through a
    // 4th serializer (1 TMDS_CLK period = 1 pixel = 10 serializer bits).
    // ------------------------------------------------------------------

    logic [9:0] tmds_r;
    logic [9:0] tmds_g;
    logic [9:0] tmds_b;

    // DVI: hsync/vsync ride on the blue channel (c0/c1). The red and green
    // control bits are CTL0..CTL3, which must stay 0 outside HDMI data
    // island preambles.
    tmds_encoder r_tmds_encoder (
        .clk      (clk_1x),
        .rst_n    (rst_n),
        .c0       (1'b0),
        .c1       (1'b0),
        .de       (de),
        .data_in  (rgb_r),
        .data_out (tmds_r)
    );

    tmds_encoder g_tmds_encoder (
        .clk      (clk_1x),
        .rst_n    (rst_n),
        .c0       (1'b0),
        .c1       (1'b0),
        .de       (de),
        .data_in  (rgb_g),
        .data_out (tmds_g)
    );

    tmds_encoder b_tmds_encoder (
        .clk      (clk_1x),
        .rst_n    (rst_n),
        .c0       (hsync),
        .c1       (vsync),
        .de       (de),
        .data_in  (rgb_b),
        .data_out (tmds_b)
    );

    par_to_ser r_par_to_ser (
        .clk_5x     (clk_5x),
        .par_data   (tmds_r),
        .ser_data_p (hdmi_r_p),
        .ser_data_n (hdmi_r_n)
    );

    par_to_ser g_par_to_ser (
        .clk_5x     (clk_5x),
        .par_data   (tmds_g),
        .ser_data_p (hdmi_g_p),
        .ser_data_n (hdmi_g_n)
    );

    par_to_ser b_par_to_ser (
        .clk_5x     (clk_5x),
        .par_data   (tmds_b),
        .ser_data_p (hdmi_b_p),
        .ser_data_n (hdmi_b_n)
    );

    par_to_ser clk_par_to_ser (
        .clk_5x     (clk_5x),
        .par_data   (10'b1111100000),
        .ser_data_p (hdmi_clk_p),
        .ser_data_n (hdmi_clk_n)
    );

endmodule
