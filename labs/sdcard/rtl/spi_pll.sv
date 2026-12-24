// PLL: 50 MHz board crystal in -> 100 MHz out.
//
//   clk_out : 100 MHz   (clocks the whole sdcard design)
//
// The SPI clock (sd_clk: 25 MHz run / ~390 kHz init) is derived from this
// 100 MHz clock inside sdcard_spi_driver.

`timescale 1ns/1ps

`include "config.svh"

module spi_pll (
    input  logic clk_in,    // 50 MHz board crystal
    output logic clk_out,   // 100 MHz
    output logic locked     // PLL lock status
);

`ifdef VENDOR_GOWIN

    // The Gowin PLL IP must be configured for a 2x multiply (50 MHz -> 100 MHz).
    Gowin_PLL_50_To_100 u_pll_50_to_100 (
        .clkin    (clk_in),  // input  50 MHz
        .init_clk (clk_in),
        .clkout0  (clk_out), // output 100 MHz
        .lock     (locked)
    );

`else

    // Simulation: a 100 MHz clock cannot be produced from the 50 MHz input by
    // division, so model the PLL's frequency multiplication with an
    // independent 100 MHz oscillator (10 ns period).
    logic clk_gen = 1'b0;
    always #5 clk_gen = ~clk_gen;

    assign clk_out = clk_gen;
    assign locked  = 1'b1;

`endif

endmodule
