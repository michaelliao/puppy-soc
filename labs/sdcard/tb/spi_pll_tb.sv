// Testbench for spi_pll (behavioural / simulation branch — no VENDOR_GOWIN).
//
// spi_pll multiplies the 50 MHz board crystal up to 100 MHz.
//
// Checks:
//   - locked asserts
//   - clk_out is 100 MHz (10 ns period)
//
// Run:
//   iverilog -g2012 -o spi_pll_tb.vvp rtl/spi_pll.sv tb/spi_pll_tb.sv
//   vvp spi_pll_tb.vvp

`timescale 1ns/1ps

module spi_pll_tb;

    logic clk_in = 1'b0;
    logic clk_out, locked;

    integer  errors = 0;
    realtime t1, t2;

    // 50 MHz input clock -> 20 ns period
    always #10 clk_in = ~clk_in;

    spi_pll dut (
        .clk_in  (clk_in),
        .clk_out (clk_out),
        .locked  (locked)
    );

    initial begin
        $dumpfile("spi_pll_tb.vcd");
        $dumpvars(0, spi_pll_tb);

        #100;

        // locked
        if (locked !== 1'b1) begin
            $error("locked is not high (%b)", locked);
            errors = errors + 1;
        end else begin
            $display("  PASS: locked asserted");
        end

        // clk_out should be 100 MHz (10 ns period)
        @(posedge clk_out); t1 = $realtime;
        @(posedge clk_out); t2 = $realtime;
        if (t2 - t1 < 9.9 || t2 - t1 > 10.1) begin
            $error("clk_out period = %0.2f ns, expected 10.00 ns", t2 - t1);
            errors = errors + 1;
        end else begin
            $display("  PASS: clk_out period = %0.2f ns", t2 - t1);
        end

        if (errors == 0)
            $display("\n=== SPI_PLL TB PASSED ===");
        else
            $display("\n=== SPI_PLL TB FAILED: %0d error(s) ===", errors);
        $finish;
    end

    // safety timeout
    initial begin
        #100000;
        $error("timeout — testbench did not finish");
        $finish;
    end

endmodule
