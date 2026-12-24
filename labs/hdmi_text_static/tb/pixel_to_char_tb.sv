`timescale 1ns/1ps

// pixel_to_char maps a screen pixel (pix_x, pix_y) into the character cell
// that contains it. Active region: pix_y in [PIX_Y_START, PIX_Y_START+ROWS*16).
// Outputs zero (and char_valid=0) outside that region or when pix_req=0.

module pixel_to_char_tb;

    localparam int PIX_Y_START = 32;
    localparam int ROWS        = 25;
    localparam int COLS        = 80;

    logic        pix_req;
    logic [9:0]  pix_x;
    logic [9:0]  pix_y;
    logic        char_valid;
    logic [10:0] char_index;
    logic [2:0]  char_pixel_x;
    logic [3:0]  char_pixel_y;
    int          errors = 0;

    pixel_to_char #(
        .PIX_Y_START (PIX_Y_START),
        .ROWS        (ROWS),
        .COLS        (COLS)
    ) dut (
        .pix_req      (pix_req),
        .pix_x        (pix_x),
        .pix_y        (pix_y),
        .char_valid   (char_valid),
        .char_index   (char_index),
        .char_pixel_x (char_pixel_x),
        .char_pixel_y (char_pixel_y)
    );

    task automatic check_active(
        input logic [9:0]  px,
        input logic [9:0]  py,
        input logic [10:0] exp_index,
        input logic [2:0]  exp_pix_x,
        input logic [3:0]  exp_pix_y
    );
        pix_req = 1'b1;
        pix_x   = px;
        pix_y   = py;
        #1;
        if (char_valid !== 1'b1
            || char_index   !== exp_index
            || char_pixel_x !== exp_pix_x
            || char_pixel_y !== exp_pix_y) begin
            $error("FAIL active px=%0d py=%0d: valid=%b idx=%0d cx=%0d cy=%0d (exp idx=%0d cx=%0d cy=%0d)",
                   px, py, char_valid, char_index, char_pixel_x, char_pixel_y,
                   exp_index, exp_pix_x, exp_pix_y);
            errors++;
        end else begin
            $display("PASS active px=%0d py=%0d -> idx=%0d cx=%0d cy=%0d",
                     px, py, char_index, char_pixel_x, char_pixel_y);
        end
    endtask

    task automatic check_blank(input logic [9:0] px, input logic [9:0] py, input string ctx);
        pix_req = 1'b1;
        pix_x   = px;
        pix_y   = py;
        #1;
        if (char_valid !== 1'b0) begin
            $error("FAIL blank %s px=%0d py=%0d: valid should be 0", ctx, px, py);
            errors++;
        end else begin
            $display("PASS blank %s px=%0d py=%0d", ctx, px, py);
        end
    endtask

    initial begin
        $dumpfile("pixel_to_char_tb.vcd");
        $dumpvars(0, pixel_to_char_tb);

        // pix_req=0 always reports invalid.
        pix_req = 1'b0;
        pix_x   = 10'd0;
        pix_y   = 10'd32;
        #1;
        if (char_valid !== 1'b0) begin
            $error("FAIL pix_req=0 should clear char_valid");
            errors++;
        end

        // Top-left of active region: (0, 32) -> row 0, col 0, glyph (0,0).
        check_active(10'd0,  10'd32, 11'd0,    3'd0, 4'd0);

        // Within first cell: (7, 47) -> row 0, col 0, glyph (7, 15).
        check_active(10'd7,  10'd47, 11'd0,    3'd7, 4'd15);

        // Second column: (8, 32) -> row 0, col 1.
        check_active(10'd8,  10'd32, 11'd1,    3'd0, 4'd0);

        // Second row: (0, 48) -> row 1, col 0.
        check_active(10'd0,  10'd48, 11'd80,   3'd0, 4'd0);

        // Last visible cell: (639, 31 + 25*16 - 1) = (639, 431)
        // -> row 24, col 79, glyph (7, 15). idx = 24*80 + 79 = 1999.
        check_active(10'd639, 10'd431, 11'd1999, 3'd7, 4'd15);

        // Mid-screen sanity: (320, 240) -> col=40, row=(240-32)>>4 = 13.
        check_active(10'd320, 10'd240, 11'(13*80 + 40), 3'd0, 4'd0);

        // Above active region.
        check_blank(10'd0,   10'd0,   "above PIX_Y_START");
        check_blank(10'd0,   10'd31,  "y=31 just above");

        // Below active region.
        check_blank(10'd0,   10'd432, "y=432 just below");
        check_blank(10'd0,   10'd479, "bottom of screen");

        if (errors == 0) $display("\npixel_to_char: ALL TESTS PASSED");
        else             $display("\npixel_to_char: %0d TESTS FAILED", errors);
        $finish;
    end

endmodule
