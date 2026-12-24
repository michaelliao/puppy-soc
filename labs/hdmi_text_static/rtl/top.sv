// HDMI (DVI) 80x25 text-mode display.
//
// sys_clk   : 50 MHz board clock
// vga_clk   : 25 MHz pixel clock     (clk_vga PLL, 640x480 @ ~60 Hz)
// vga_clk5x : 125 MHz serial clock   (clk_vga PLL, for the TMDS serializers)
//
// Pipeline, from pix_x/pix_y (T+0) to pix_rgb:
//
//   T+0              pixel_to_char      (combinational) -> char_index, char_pixel_*
//   T+RAM_LATENCY    ram_buffer.q       -> char_data {bg_fg, ascii}
//   T+PIPE_LATENCY   font_rom.q         -> font_line_data
//   T+PIPE_LATENCY   pixel_index_color -> index_color_to_rgb -> pix_rgb (combinational)
//
// data_delay shift registers carry char_pixel_x, char_pixel_y, char_data[15:8]
// and char_valid through the RAM/ROM read latencies so they line up with
// font_line_data at the pixel_index_color stage. vga_ctrl requests pixels
// PIPE_LATENCY cycles early so pix_rgb arrives with pix_valid.

module top (
    input  logic       sys_clk,
    input  logic       sys_rst_n,
    output logic       tmds_clk_p,
    output logic       tmds_clk_n,
    output logic [2:0] tmds_data_p,
    output logic [2:0] tmds_data_n
);

    // Must match the Gowin IP read modes (bypass = 1, pipeline = 2).
    // Both Gowin_SDP and Gowin_ROM are generated in bypass mode.
    localparam int RAM_LATENCY  = 1;
    localparam int ROM_LATENCY  = 1;
    localparam int PIPE_LATENCY = RAM_LATENCY + ROM_LATENCY;

    logic vga_clk;
    logic vga_clk5x;
    logic pll_lock;
    logic vga_rst_n;

    logic        char_valid;
    logic        char_valid_delay;
    logic [10:0] char_index;       // 0 .. 1999
    logic [15:0] char_data;        // [15:8]=BG/FG palette, [7:0]=ASCII
    logic [7:0]  color_index_delay;

    logic [2:0]  char_pixel_x;
    logic [3:0]  char_pixel_y;
    logic [2:0]  char_pixel_x_delay;
    logic [3:0]  char_pixel_y_delay;

    logic [7:0]  font_line_data;   // one 8-pixel row of the glyph
    logic [3:0]  pixel_color_index;
    logic [23:0] pix_rgb;

    logic        pix_valid;
    logic        pix_data_req;
    logic [9:0]  pix_x;
    logic [9:0]  pix_y;

    logic        hsync;
    logic        vsync;
    logic [23:0] rgb;

    clk_vga u_clk_vga (
        .rst_n     (sys_rst_n),
        .clkin     (sys_clk),
        .lock      (pll_lock),
        .vga_clk   (vga_clk),
        .vga_clk5x (vga_clk5x)
    );

    // Hold the vga_clk domain in reset until the PLL has locked; assert
    // asynchronously, release synchronously to vga_clk.
    logic       vga_arst_n;
    logic [1:0] vga_rst_sync;

    assign vga_arst_n = sys_rst_n & pll_lock;

    always_ff @(posedge vga_clk or negedge vga_arst_n) begin
        if (!vga_arst_n)
            vga_rst_sync <= 2'b00;
        else
            vga_rst_sync <= {vga_rst_sync[0], 1'b1};
    end

    assign vga_rst_n = vga_rst_sync[1];

    // ------------------------------------------------------------------
    // Pipeline alignment delays (all clocked by vga_clk).
    // ------------------------------------------------------------------

    data_delay #(.WIDTH(1), .DELAY(PIPE_LATENCY)) data_delay_for_char_valid (
        .clk      (vga_clk),
        .in_data  (char_valid),
        .out_data (char_valid_delay)
    );

    data_delay #(.WIDTH(3), .DELAY(PIPE_LATENCY)) data_delay_for_char_pixel_x (
        .clk      (vga_clk),
        .in_data  (char_pixel_x),
        .out_data (char_pixel_x_delay)
    );

    // Meets char_data at the ROM address input.
    data_delay #(.WIDTH(4), .DELAY(RAM_LATENCY)) data_delay_for_char_pixel_y (
        .clk      (vga_clk),
        .in_data  (char_pixel_y),
        .out_data (char_pixel_y_delay)
    );

    // char_data is already RAM_LATENCY late; only the ROM latency remains.
    data_delay #(.WIDTH(8), .DELAY(ROM_LATENCY)) data_delay_for_color_index (
        .clk      (vga_clk),
        .in_data  (char_data[15:8]),
        .out_data (color_index_delay)
    );

    // ------------------------------------------------------------------
    // Display pipeline.
    // ------------------------------------------------------------------

    vga_ctrl #(.PIX_REQ_OFFSET(PIPE_LATENCY)) u_vga_ctrl (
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

    pixel_to_char u_pixel_to_char (
        .pix_req      (pix_data_req),
        .pix_x        (pix_x),
        .pix_y        (pix_y),
        .char_valid   (char_valid),
        .char_index   (char_index),
        .char_pixel_x (char_pixel_x),
        .char_pixel_y (char_pixel_y)
    );

    ram_buffer #(.READ_LATENCY(RAM_LATENCY)) u_ram_buffer (
        .rdclock   (vga_clk),
        .rdaddress (char_index),
        .q         (char_data),
        // write port unused (static screen):
        .wrclock   (vga_clk),
        .data      (16'd0),
        .wraddress (11'd0),
        .wren      (1'b0)
    );

    font_rom #(.READ_LATENCY(ROM_LATENCY)) u_font_rom (
        .clk     (vga_clk),
        .address ({char_data[7:0], char_pixel_y_delay}),
        .q       (font_line_data)
    );

    pixel_index_color u_pixel_index_color (
        .valid          (char_valid_delay),
        .font_line_data (font_line_data),
        .char_pix_x     (char_pixel_x_delay),
        .bg_fg_index    (color_index_delay),
        .color_index    (pixel_color_index)
    );

    index_color_to_rgb u_index_color_to_rgb (
        .color_index (pixel_color_index),
        .color_rgb   (pix_rgb)
    );

endmodule
