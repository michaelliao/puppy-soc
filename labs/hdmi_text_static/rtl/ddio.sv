// Single-bit DDR output: two bits per clk period, datain_first then
// datain_second. datain_first is captured on the clk negedge and shown
// while clk is low; datain_second is captured on the next posedge and
// shown while clk is high. Both registers use clk directly (no inverted
// clock).
//
// The inputs must change on the clk posedge (as par_to_ser's shift
// registers do): datain_first then has half a period of setup before the
// negedge, and datain_second is the bit that was paired with it.
//
// Synthesis (VENDOR_GOWIN): the Gowin ODDR primitive in the I/O cell, so
// the output is glitch-free on the clock network and STA times
// datain_first / datain_second to it. Simulation (Icarus): fabric logic
// with a clk mux — the mux uses the clock as data, so the path to the pin
// is not timed by STA; never build the fabric version for hardware.

`include "config.svh"

module ddio (
    input  logic datain_first,
    input  logic datain_second,
    input  logic clk,
    output logic dataout
);

`ifdef VENDOR_GOWIN

    ODDR u_oddr (
        .D0(datain_first),
        .D1(datain_second),
        .CLK(clk),
        .TX(1'b0),
        .Q0(dataout),
        .Q1()
    );
    defparam u_oddr.TXCLK_POL=1'b0;

`else

    logic q_first;
    logic q_second;

    always_ff @(negedge clk) q_first  <= datain_first;
    always_ff @(posedge clk) q_second <= datain_second;

    assign dataout = clk ? q_second : q_first;

`endif

endmodule
