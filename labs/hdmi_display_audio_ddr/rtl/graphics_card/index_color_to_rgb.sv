// VGA 16 Color Palette:
// https://en.wikipedia.org/wiki/Color_Graphics_Adapter

module index_color_to_rgb (
    input  logic [3:0]  color_index,
    output logic [23:0] color_rgb
);

    always_comb begin
        unique case (color_index)
            4'd00: color_rgb = 24'h00_00_00; // #000000 = black
            4'd01: color_rgb = 24'h00_00_aa; // #0000aa = blue
            4'd02: color_rgb = 24'h00_aa_00; // #00aa00 = green
            4'd03: color_rgb = 24'h00_aa_aa; // #00aaaa = cyan
            4'd04: color_rgb = 24'haa_00_00; // #aa0000 = red
            4'd05: color_rgb = 24'haa_00_aa; // #aa00aa = magenta
            4'd06: color_rgb = 24'haa_55_00; // #aa5500 = brown
            4'd07: color_rgb = 24'haa_aa_aa; // #aaaaaa = light gray
            4'd08: color_rgb = 24'h55_55_55; // #555555 = dark gray
            4'd09: color_rgb = 24'h55_55_ff; // #5555ff = light blue
            4'd10: color_rgb = 24'h55_ff_55; // #55ff55 = light green
            4'd11: color_rgb = 24'h55_ff_ff; // #55ffff = light cyan
            4'd12: color_rgb = 24'hff_55_55; // #ff5555 = light red
            4'd13: color_rgb = 24'hff_55_ff; // #ff55ff = light magenta
            4'd14: color_rgb = 24'hff_ff_55; // #ffff55 = yellow
            4'd15: color_rgb = 24'hff_ff_ff; // #ffffff = white
        endcase
    end

endmodule
