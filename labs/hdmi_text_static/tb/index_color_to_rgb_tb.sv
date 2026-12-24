`timescale 1ns/1ps

// Reference implementation of the 16-colour CGA palette in RGB-888.
// Kept separate from the DUT so a typo in either side gets caught.

module index_color_to_rgb_tb;

    logic [3:0]  color_index;
    logic [23:0] color_rgb;
    int          errors = 0;

    index_color_to_rgb dut (
        .color_index (color_index),
        .color_rgb   (color_rgb)
    );

    function automatic logic [23:0] expected(input logic [3:0] idx);
        case (idx)
            4'd0:  return 24'h00_00_00;
            4'd1:  return 24'h00_00_aa;
            4'd2:  return 24'h00_aa_00;
            4'd3:  return 24'h00_aa_aa;
            4'd4:  return 24'haa_00_00;
            4'd5:  return 24'haa_00_aa;
            4'd6:  return 24'haa_55_00;
            4'd7:  return 24'haa_aa_aa;
            4'd8:  return 24'h55_55_55;
            4'd9:  return 24'h55_55_ff;
            4'd10: return 24'h55_ff_55;
            4'd11: return 24'h55_ff_ff;
            4'd12: return 24'hff_55_55;
            4'd13: return 24'hff_55_ff;
            4'd14: return 24'hff_ff_55;
            4'd15: return 24'hff_ff_ff;
            default: return 24'h00_00_00;
        endcase
    endfunction

    initial begin
        $dumpfile("index_color_to_rgb_tb.vcd");
        $dumpvars(0, index_color_to_rgb_tb);

        for (int i = 0; i < 16; i++) begin
            color_index = i[3:0];
            #1;
            if (color_rgb !== expected(i[3:0])) begin
                $error("FAIL idx=%0d: rgb=%b expected=%b", i, color_rgb, expected(i[3:0]));
                errors++;
            end else begin
                $display("PASS idx=%2d: rgb=%b", i, color_rgb);
            end
        end

        if (errors == 0) $display("\nindex_color_to_rgb: ALL TESTS PASSED (16/16)");
        else             $display("\nindex_color_to_rgb: %0d TESTS FAILED", errors);
        $finish;
    end

endmodule
