// hdmi_ctrl testbench: vga_ctrl drives hdmi_ctrl with 640x480 frames, an
// audio FIFO model feeds the audio sample packets, and the parallel TMDS
// symbols of the three lanes are logged to hdmi_symbols.txt for frame 1:
// h = 0 .. 79 (the data island) of every line, and all of lines 34 and 35
// (last blanking line, first active line). Each row is
//
//   v h sym_b sym_g sym_r     (h/v of the symbol, symbols in hex)
//
// The FIFO model holds AUDIO_WORDS samples, word i (1, 2, ...) =
// {~i[15:0], i[15:0]} (R = ~i, L = i), then stays empty, so frame 1 has
// real samples first and silence after the FIFO runs dry.
//
// tb/check_hdmi_symbols.py decodes the log and checks the HDMI framing:
// preambles, guard bands, TERC4 packets, BCH ECC, the InfoFrames, ACR and
// the audio samples.

`timescale 1ns/1ps

module hdmi_ctrl_tb;

    localparam int ENC_LATENCY = 3;     // tmds_encoder input -> data_out
    localparam int AUDIO_WORDS = 1200;  // frame 0 uses ~806, frame 1 the rest

    logic clk_1x  = 1'b0;
    logic clk_5x  = 1'b0;
    logic rst_n   = 1'b0;

    always #20 clk_1x = ~clk_1x;    // 25 MHz
    always #4  clk_5x = ~clk_5x;    // 125 MHz

    logic [9:0]  cnt_h;
    logic [9:0]  cnt_v;
    logic        hsync;
    logic        vsync;
    logic        pix_valid;
    logic [9:0]  pix_x;
    logic [9:0]  pix_y;
    logic [23:0] rgb;

    vga_ctrl u_vga_ctrl (
        .clk          (clk_1x),
        .rst_n        (rst_n),
        .in_rgb       ({pix_x[7:0], pix_y[7:0], pix_x[7:0] ^ pix_y[7:0]}),
        .cnt_h        (cnt_h),
        .cnt_v        (cnt_v),
        .hsync        (hsync),
        .vsync        (vsync),
        .pix_valid    (pix_valid),
        .pix_data_req (),
        .pix_x        (pix_x),
        .pix_y        (pix_y),
        .out_rgb      (rgb),
        .line_start   (),
        .line_y       (),
        .data_reset   ()
    );

    // audio FIFO model: read latency 1, AUDIO_WORDS words then empty
    logic        audio_rd_en;
    logic [31:0] audio_rd_data = '0;
    logic        audio_rd_empty;
    int          audio_next    = 1;

    assign audio_rd_empty = (audio_next > AUDIO_WORDS);

    always @(posedge clk_1x) begin
        if (audio_rd_en && !audio_rd_empty) begin
            audio_rd_data <= {~audio_next[15:0], audio_next[15:0]};
            audio_next    <= audio_next + 1;
        end
        if (audio_rd_en && audio_rd_empty)
            $error("FAIL audio_rd_en while the FIFO is empty");
    end

    hdmi_ctrl dut (
        .clk_1x         (clk_1x),
        .clk_5x         (clk_5x),
        .rst_n          (rst_n),
        .h_cnt          (cnt_h),
        .v_cnt          (cnt_v),
        .rgb_r          (rgb[23:16]),
        .rgb_g          (rgb[15:8]),
        .rgb_b          (rgb[7:0]),
        .hsync          (hsync),
        .vsync          (vsync),
        .de             (pix_valid),
        .audio_rd_en    (audio_rd_en),
        .audio_rd_data  (audio_rd_data),
        .audio_rd_empty (audio_rd_empty),
        .hdmi_clk_p     (),
        .hdmi_clk_n     (),
        .hdmi_r_p       (),
        .hdmi_r_n       (),
        .hdmi_g_p       (),
        .hdmi_g_n       (),
        .hdmi_b_p       (),
        .hdmi_b_n       ()
    );

    // h/v of the symbol currently on the encoder outputs
    logic [9:0] h_d [ENC_LATENCY];
    logic [9:0] v_d [ENC_LATENCY];

    always_ff @(posedge clk_1x) begin
        h_d[0]  <= cnt_h;
        v_d[0]  <= cnt_v;
        for (int i = 1; i < ENC_LATENCY; i++) begin
            h_d[i] <= h_d[i-1];
            v_d[i] <= v_d[i-1];
        end
    end

    logic [9:0] sym_h;
    logic [9:0] sym_v;
    int         fd;
    int         frame = 0;

    assign sym_h = h_d[ENC_LATENCY-1];
    assign sym_v = v_d[ENC_LATENCY-1];

    initial begin
        fd = $fopen("hdmi_symbols.txt", "w");
        repeat (5) @(posedge clk_1x);
        rst_n = 1'b1;

        // log frame 1: frame 0 starts at reset release, so its first
        // symbols still come out of the reset state
        forever begin
            @(posedge clk_1x); #1;
            if (sym_v == 524 && sym_h == 799)
                frame++;
            if (frame == 1 && (sym_h < 80 || sym_v == 34 || sym_v == 35))
                $fdisplay(fd, "%0d %0d %03h %03h %03h", sym_v, sym_h,
                          dut.tmds_b, dut.tmds_g, dut.tmds_r);
            if (frame == 2) begin
                $fclose(fd);
                $display("hdmi_ctrl_tb: wrote hdmi_symbols.txt (%0d audio words popped)",
                         audio_next - 1);
                $finish;
            end
        end
    end

endmodule
