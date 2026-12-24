// generate DDR3 400MHz from system clock 50MHz.

`include "config.svh"

`ifndef VENDOR_GOWIN
`timescale 1ns/1ps
`endif

module ddr_pll (
    input  logic clk50m,
    input  logic rst_n,
    input  logic pll_stop,
    output logic clk400m,
    output logic pll_lock      // to the DDR3 IP's pll_lock
);

`ifdef VENDOR_GOWIN

    Gowin_PLL_DDR_50_To_400 u_gowin_pll_ddr_50_to_400 (
        .clkin   (clk50m),
        .init_clk(clk50m),
        .enclk0  ('b0),
        .enclk2  (pll_stop),
        .clkout0 (),
        .clkout2 (clk400m),
        .lock    (pll_lock)
    );

`else

    // ------------------------------------------------------------------
    // Behavioural model: 400MHz clk400m.
    // ------------------------------------------------------------------

    initial begin
        clk400m = 1'b0;
        forever #1.25ns clk400m = ~clk400m;   // 400 MHz
    end

    assign pll_lock = rst_n;

`endif

endmodule
