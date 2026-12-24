// 100 MHz clock generator.
//
// Simulation (no vendor macro): behavioural model producing 100 MHz clock,
// so iverilog can elaborate without the Gowin primitive libraries.

`include "config.svh"

`ifndef VENDOR_GOWIN
`timescale 1ns/1ps
`endif

module clk_soc (
    input  logic clkin,    // 50 MHz reference clock
    input  logic rst_n,    // active-low async reset
    output logic lock,     // pll lock
    output logic soc_clk   // 100 MHz clock
);

`ifdef VENDOR_GOWIN

    Gowin_PLL_50_To_100 u_gowin_soc_pll (
        .clkin(clkin),
        .init_clk(clkin),
        .clkout0(soc_clk),
        .lock(lock)
    );

`else

    // ------------------------------------------------------------------
    // Behavioural model. Not synthesisable; clkin is unused.
    // ------------------------------------------------------------------

    initial begin
        soc_clk = 1'b0;
        forever #5ns soc_clk = ~soc_clk;    // 100 MHz
    end

    assign lock = rst_n;
`endif

endmodule
