// HDMI 640x480 @ 60 Hz color-bar display.
//
// sys_clk   : 50 MHz board clock
// vga_clk   : 25 MHz pixel clock   (clk_vga PLL)
// vga_clk5x : 125 MHz TMDS serializer clock (clk_vga PLL)
//
// Pipeline (latency from pix_x/pix_y to pix_rgb is 1 vga_clk cycle, so
// vga_ctrl is parameterised with PIX_REQ_OFFSET=1):
//
//   T+0  pixel_to_rgb  (combinational)  -> color_rgb
//   T+1  rgb_data_delay (register)      -> pix_rgb -> vga_ctrl.in_rgb
//
// vga_ctrl then gates the RGB with pix_valid and hdmi_ctrl encodes it as
// TMDS on the three data lanes plus the clock lane.

module top (
    input  logic sys_clk,
    input  logic sys_rst_n,
    output logic tmds_clk_p,
    output logic tmds_clk_n,
    output logic [2:0] tmds_data_p,
    output logic [2:0] tmds_data_n
);

    logic vga_clk;
    logic vga_clk5x;
    logic pll_lock;
    logic vga_rst_n;

    logic [23:0] color_rgb;
    logic [23:0] pix_rgb;

    logic        pix_valid;
    logic        pix_data_req;
    logic [9:0]  pix_x;
    logic [9:0]  pix_y;

    logic        hsync;
    logic        vsync;
    logic [23:0] rgb;

    clk_vga u_clk_vga (
        .clkin     (sys_clk),
        .rst_n     (sys_rst_n),
        .lock      (pll_lock),
        .vga_clk   (vga_clk),
        .vga_clk5x (vga_clk5x)
    );

    // Hold the display logic in reset until the PLL clocks are stable.
    assign vga_rst_n = sys_rst_n & pll_lock;

    // ------------------------------------------------------------------
    // Display pipeline.
    // ------------------------------------------------------------------

    vga_ctrl #(
        .PIX_REQ_OFFSET(1)
    ) u_vga_ctrl
    (
        .clk          (vga_clk),
        .rst_n        (vga_rst_n),
        .in_rgb       (pix_rgb),
        .hsync        (hsync),
        .vsync        (vsync),
        .pix_valid    (pix_valid),
        .pix_data_req (pix_data_req),
        .pix_x        (pix_x),
        .pix_y        (pix_y),
        .out_rgb      (rgb)
    );

    pixel_to_rgb u_pixel_to_rgb (
        .pix_x     (pix_x),
        .pix_y     (pix_y),
        .color_rgb (color_rgb)
    );

    // Align the color with pix_valid (PIX_REQ_OFFSET = 1).
    data_delay #(.WIDTH(24)) u_rgb_data_delay (
        .clk      (vga_clk),
        .in_data  (color_rgb),
        .out_data (pix_rgb)
    );

    hdmi_ctrl u_hdmi_ctrl (
        .clk_1x     (vga_clk),
        .clk_5x     (vga_clk5x),
        .rst_n      (vga_rst_n),
        .rgb_r      (rgb[23:16]),
        .rgb_g      (rgb[15:8]),
        .rgb_b      (rgb[7:0]),
        .hsync      (hsync),
        .vsync      (vsync),
        .de         (pix_valid),
        .hdmi_clk_p (tmds_clk_p),
        .hdmi_clk_n (tmds_clk_n),
        .hdmi_r_p   (tmds_data_p[2]),
        .hdmi_r_n   (tmds_data_n[2]),
        .hdmi_g_p   (tmds_data_p[1]),
        .hdmi_g_n   (tmds_data_n[1]),
        .hdmi_b_p   (tmds_data_p[0]),
        .hdmi_b_n   (tmds_data_n[0])
    );

endmodule
