// VGA pixel-clock generator.
//
// Synthesis (VENDOR_GOWIN): wraps the Gowin_PLL IP (50 MHz in,
// clkout1 = 125 MHz serializer clock); the 25 MHz pixel clock is
// clkout1 / 5 from a CLKDIV, so it is phase aligned with the serializer
// clock (clkout0 is left unused).
//
// Simulation (no vendor macro): behavioural model producing phase-aligned
// 25 MHz and 125 MHz clocks, so iverilog can elaborate without the Gowin
// primitive libraries.

`include "config.svh"

`ifndef VENDOR_GOWIN
`timescale 1ns/1ps
`endif

module clk_vga (
    input  logic clkin,    // 50 MHz reference clock
    input  logic rst_n,    // active-low async reset
    output logic lock,     // pll lock
    output logic vga_clk,  // 25 MHz pixel clock
    output logic vga_clk5x // 125 MHz clock
);

`ifdef VENDOR_GOWIN

    // The OSER10 serializers in hdmi_ctrl load on vga_clk (PCLK) and
    // shift on vga_clk5x (FCLK); the two must be phase aligned at the
    // serializer. Deriving vga_clk from vga_clk5x with CLKDIV (/5) keeps
    // them aligned regardless of placement; two independent PLL outputs on
    // different clock networks do not, and corrupt TMDS symbols.
    Gowin_PLL_50_To_125 u_gowin_pll_50_to_125 (
        .clkin(clkin),
        .init_clk(clkin),
        .clkout0(vga_clk5x),
        .lock(lock)
    );

    CLKDIV u_clkdiv (
        .HCLKIN (vga_clk5x),
        .RESETN (lock),
        .CALIB  (1'b0),
        .CLKOUT (vga_clk)
    );
    defparam u_clkdiv.DIV_MODE = "5";

`else

    // ------------------------------------------------------------------
    // Behavioural model. Both clocks start low at t=0 so every vga_clk
    // rising edge coincides with a vga_clk5x rising edge. Not
    // synthesisable; clkin is unused.
    // ------------------------------------------------------------------

    initial begin
        vga_clk = 1'b0;
        forever #20ns vga_clk = ~vga_clk;   // 25 MHz
    end

    initial begin
        vga_clk5x = 1'b0;
        forever #4ns vga_clk5x = ~vga_clk5x; // 125 MHz
    end

    assign lock = rst_n;
`endif

endmodule
