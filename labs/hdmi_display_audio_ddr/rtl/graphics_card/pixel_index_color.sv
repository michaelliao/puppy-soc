// Pick the foreground or background palette index for a single pixel based on
// the corresponding bit of the font line. char_pix_x = 0 selects the MSB
// (leftmost pixel of the 8-pixel-wide glyph row). cursor_on (text cursor)
// overrides the glyph bit and forces the foreground color.

module pixel_index_color (
    input  logic       valid,
    input  logic       cursor_on,   // text cursor: draw this pixel in FG
    input  logic [7:0] font_line_data,
    input  logic [2:0] char_pix_x,
    input  logic [7:0] bg_fg_index,    // [7:4]=BG index, [3:0]=FG index
    output logic [3:0] color_index
);

    logic pix;

    always_comb begin
        pix = font_line_data[3'd7 - char_pix_x];
    end

    // pix=1 → foreground, pix=0 → background; the cursor overrides to the
    // foreground; force black during blanking.
    assign color_index = valid ? ((pix || cursor_on) ? bg_fg_index[3:0]
                                                     : bg_fg_index[7:4]) : 4'd0;

endmodule
