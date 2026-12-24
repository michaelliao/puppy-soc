// Map a screen pixel (pix_x, pix_y) to the character cell that contains it
// and the pixel's position within that 8x16 glyph.
//
// Screen layout: 80 columns x 25 rows of 8x16 glyphs, vertically centered in
// 480 lines (PIX_Y_START rows of top blank → 25*16 active → bottom blank).

module pixel_to_char #(
    parameter int PIX_Y_START = 32,
    parameter int ROWS        = 25,
    parameter int COLS        = 80
) (
    input  logic        pix_req,
    input  logic [9:0]  pix_x,        // 0 .. 639
    input  logic [9:0]  pix_y,        // 0 .. 479

    output logic        char_valid,
    output logic [10:0] char_index,   // 0 .. ROWS*COLS-1
    output logic [2:0]  char_pixel_x, // 0 .. 7
    output logic [3:0]  char_pixel_y  // 0 .. 15
);

    localparam int PIX_Y_END = PIX_Y_START + ROWS * 16;

    logic [9:0]  y_in_grid;
    logic [10:0] row;
    logic [10:0] col;

    assign char_valid = pix_req
                     && (pix_y >= PIX_Y_START[9:0])
                     && (pix_y <  PIX_Y_END[9:0]);

    assign y_in_grid = pix_y - PIX_Y_START[9:0];
    assign row       = {5'd0, y_in_grid[9:4]};   // (pix_y - PIX_Y_START) / 16
    assign col       = {4'd0, pix_x[9:3]};       // pix_x / 8

    assign char_pixel_x = char_valid ? pix_x[2:0]     : '0;
    assign char_pixel_y = char_valid ? y_in_grid[3:0] : '0;
    assign char_index   = char_valid ? (row * 11'(COLS) + col) : '0;

endmodule
