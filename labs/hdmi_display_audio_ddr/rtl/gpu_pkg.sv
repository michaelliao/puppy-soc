package gpu_pkg;

// Text cursor registers, uart_cmd -> top -> display_engine (soc_clk
// domain), then synchronized into vga_clk as one struct per frame. Change
// the field widths here; they must still fit the 07 XX YY SS UART command.
typedef struct packed {
    logic [6:0] x;        // 0 .. 79
    logic [4:0] y;        // frame buffer line 0 .. 24
    logic [1:0] status;   // bit0: 1 = show, bit1: 1 = blink
} cursor_t;

endpackage
