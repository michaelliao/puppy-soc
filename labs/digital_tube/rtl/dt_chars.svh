`ifndef _DT_CHARS_SVH_
`define _DT_CHARS_SVH_

function automatic logic [7:0] char_code(input byte c);
    case (c)
        "0": return 8'b11000000;
        "1": return 8'b11111001;
        "2": return 8'b10100100;
        "3": return 8'b10110000;
        "4": return 8'b10011001;
        "5": return 8'b10010010;
        "6": return 8'b10000010;
        "7": return 8'b11111000;
        "8": return 8'b10000000;
        "9": return 8'b10010000;

        "A": return 8'b10001000;
        "C": return 8'b11000110;
        "E": return 8'b10000110;
        "F": return 8'b10001110;
        "G": return 8'b11000010;
        "H": return 8'b10001001;
        "I": return 8'b11111001;
        "J": return 8'b11100001;
        "L": return 8'b11000111;
        "O": return 8'b11000000;
        "P": return 8'b10001100;
        "S": return 8'b10010010;
        "U": return 8'b11000001;
        "Y": return 8'b10010001;

        "X": return 8'b11111111;

        default: return 8'b11111111;
    endcase
endfunction

function automatic logic [63:0] make_chars(input string s);
    logic [63:0] result;

    for (int i = 0; i < 8; i++)
        result[i*8 +: 8] = char_code(s[7-i]);

    return result;
endfunction

`endif
