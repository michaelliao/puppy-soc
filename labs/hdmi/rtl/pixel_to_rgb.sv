// Map a screen pixel (pix_x, pix_y) to RGB color to display a color bar.
module pixel_to_rgb (
    input  logic [9:0]  pix_x,        // 0 .. 639
    input  logic [9:0]  pix_y,        // 0 .. 479

    output logic [23:0] color_rgb
);

    // 64-pixel wide bars: color_index = 0 .. 9 across 640 pixels.
    logic [3:0] color_index;

    assign color_index = pix_x[9:6];

    assign color_rgb = {
        color_index[3:0], color_index[3:0],         // R
        ~color_index[3:0], color_index[1:0], 2'b00, // G
        color_index[1:0], 2'b00, ~color_index[3:0]  // B
    };
endmodule
