`timescale 1ns/1ps

// In sim mode (no VENDOR_GOWIN), clk_vga is the toggle-FF divide-by-2 model.
// Verify: c0 stays low while rst_n is asserted (active-low), and after
// reset release c0 toggles every inclk0 edge (period = 2 * inclk0 period).

module clk_vga_tb;

    logic rst_n;
    logic inclk0 = 1'b0;
    logic c0;
    int   errors = 0;

    clk_vga dut (
        .rst_n  (rst_n),
        .inclk0 (inclk0),
        .c0     (c0)
    );

    always #10 inclk0 = ~inclk0; // 50 MHz

    realtime t0, t1;

    initial begin
        $dumpfile("clk_vga_tb.vcd");
        $dumpvars(0, clk_vga_tb);

        // Hold reset (active-low) and verify c0 stays at 0.
        rst_n = 1'b0;
        repeat (3) @(posedge inclk0); #1;
        if (c0 !== 1'b0) begin
            $error("FAIL: c0 should be 0 under reset, got %b", c0);
            errors++;
        end else begin
            $display("PASS: c0 held low under reset");
        end

        // Release reset on a clean edge.
        @(negedge inclk0);
        rst_n = 1'b1;

        // c0 period should be 2 * inclk0 period = 40 ns.
        @(posedge c0); t0 = $realtime;
        @(posedge c0); t1 = $realtime;
        if ((t1 - t0) != 40.0) begin
            $error("FAIL: c0 period = %0t ns, expected 40 ns", t1 - t0);
            errors++;
        end else begin
            $display("PASS: c0 period = 40 ns (divide-by-2 of 50 MHz)");
        end

        // Reassert reset and verify c0 drops back to 0.
        rst_n = 1'b0;
        @(posedge inclk0); #1;
        if (c0 !== 1'b0) begin
            $error("FAIL: c0 should drop to 0 on reset, got %b", c0);
            errors++;
        end else begin
            $display("PASS: c0 drops to 0 on reset");
        end

        if (errors == 0) $display("\nclk_vga: ALL TESTS PASSED");
        else             $display("\nclk_vga: %0d TESTS FAILED", errors);
        $finish;
    end

endmodule
