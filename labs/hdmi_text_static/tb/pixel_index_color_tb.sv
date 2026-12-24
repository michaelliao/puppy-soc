`timescale 1ns/1ps

// pixel_index_color picks bg or fg for each pixel based on the corresponding
// bit of font_line_data. char_pix_x = 0 selects font_line_data[7] (MSB).

module pixel_index_color_tb;

    logic       valid;
    logic [7:0] font_line_data;
    logic [2:0] char_pix_x;
    logic [7:0] bg_fg_index;
    logic [3:0] color_index;
    int         errors = 0;

    pixel_index_color dut (
        .valid          (valid),
        .font_line_data (font_line_data),
        .char_pix_x     (char_pix_x),
        .bg_fg_index    (bg_fg_index),
        .color_index    (color_index)
    );

    task automatic check(input logic [3:0] expected, input string ctx);
        #1;
        if (color_index !== expected) begin
            $error("FAIL %s: got=%h expected=%h", ctx, color_index, expected);
            errors++;
        end else begin
            $display("PASS %s: got=%h", ctx, color_index);
        end
    endtask

    initial begin
        $dumpfile("pixel_index_color_tb.vcd");
        $dumpvars(0, pixel_index_color_tb);

        // valid=0 must force black regardless of inputs.
        valid          = 1'b0;
        font_line_data = 8'hFF;
        bg_fg_index    = 8'hAB;
        char_pix_x     = 3'd0;
        check(4'd0, "valid=0 forces black");

        // Walking-1 across font_line_data with valid=1.
        // bg_fg_index = {bg=0xC, fg=0x3}; pix=1 -> fg(3), pix=0 -> bg(C).
        valid       = 1'b1;
        bg_fg_index = 8'hC3;
        for (int b = 0; b < 8; b++) begin
            // char_pix_x = 0 selects bit 7 (MSB of the byte).
            font_line_data = 8'b1 << (7 - b);
            char_pix_x     = b[2:0];
            check(4'h3, $sformatf("walking 1, char_pix_x=%0d -> fg", b));
        end

        // Walking-0 — all other bits 1, the selected one 0 -> bg.
        for (int b = 0; b < 8; b++) begin
            font_line_data = ~(8'b1 << (7 - b));
            char_pix_x     = b[2:0];
            check(4'hC, $sformatf("walking 0, char_pix_x=%0d -> bg", b));
        end

        // All zeros -> bg always.
        font_line_data = 8'h00;
        for (int b = 0; b < 8; b++) begin
            char_pix_x = b[2:0];
            check(4'hC, $sformatf("all-zero font, char_pix_x=%0d -> bg", b));
        end

        if (errors == 0) $display("\npixel_index_color: ALL TESTS PASSED");
        else             $display("\npixel_index_color: %0d TESTS FAILED", errors);
        $finish;
    end

endmodule
