// 4096 x 8-bit character glyph ROM. Address layout: {ascii[7:0], row[3:0]},
// where row is the line within an 8x16 glyph; q is one 8-pixel scanline.
//
// Synthesis (VENDOR_GOWIN): wraps the Gowin_ROM IP (init from font.mi).
// READ_LATENCY must match the IP's read mode:
//   READ_MODE = 1'b0 (bypass)   -> READ_LATENCY = 1   (current IP config)
//   READ_MODE = 1'b1 (pipeline) -> READ_LATENCY = 2
//
// Simulation (no vendor macro): pure-RTL inferred ROM initialised from
// INIT_FILE via $readmemh. address is registered on clk; with
// READ_LATENCY = 2 an extra output register follows, mirroring the Gowin
// pipeline mode.

`include "config.svh"

module font_rom #(
    parameter  int READ_LATENCY = 1,          // 1 or 2, see above
    parameter      INIT_FILE    = "font.hex", // sim only; "" skips init
    localparam int ADDR_W       = 12,
    localparam int DATA_W       = 8,
    localparam int DEPTH        = 4096
) (
    input  logic              clk,
    input  logic [ADDR_W-1:0] address,
    output logic [DATA_W-1:0] q
);

`ifdef VENDOR_GOWIN

    Gowin_ROM_8x4096 u_gowin_font_rom (
        .clk   (clk),
        .ce    (1'b1),
        .oce   (1'b1),   // output register enable (only used in pipeline mode)
        .reset (1'b0),
        .ad    (address),
        .dout  (q)
    );

`else

    logic [DATA_W-1:0] mem [0:DEPTH-1];

    initial begin
        if (INIT_FILE != "") $readmemh(INIT_FILE, mem);
    end

    logic [ADDR_W-1:0] addr_reg;
    always_ff @(posedge clk) begin
        addr_reg <= address;
    end

    if (READ_LATENCY == 2) begin : g_out_reg
        logic [DATA_W-1:0] q_reg;
        always_ff @(posedge clk) begin
            q_reg <= mem[addr_reg];
        end
        assign q = q_reg;
    end else begin : g_no_out_reg
        assign q = mem[addr_reg];
    end

`endif

endmodule
