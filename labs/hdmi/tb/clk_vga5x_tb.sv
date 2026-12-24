`timescale 1ns/1ps

// In sim mode (no VENDOR_GOWIN), clk_vga5x is the period-measurement
// behavioural PLL. Verify:
//   - c0 stays low until the model has measured two inclk0 edges.
//   - Once locked, c0's period = inclk0_period / 5 (125 MHz at 25 MHz in).
//   - The 5x clock has 50% duty cycle.
//   - The model retracks when inclk0's period changes.

module clk_vga5x_tb;

    logic inclk0 = 1'b0;
    logic c0;
    int   errors = 0;

    clk_vga5x dut (
        .inclk0 (inclk0),
        .c0     (c0)
    );

    // Default: 25 MHz (40 ns period). Variable so the test can change it.
    realtime half_period_in = 20.0;
    always #(half_period_in) inclk0 = ~inclk0;

    realtime t0, t1, t_rise, t_fall, t_rise2;
    real     period_5x, t_high, t_low;

    task automatic expect_close(input string name, input real got, input real exp, input real tol);
        if ((got > exp + tol) || (got < exp - tol)) begin
            $error("FAIL %s: got=%0.3f ns expected=%0.3f ns (tol=%0.3f)", name, got, exp, tol);
            errors++;
        end else begin
            $display("PASS %s: %0.3f ns (~%0.3f)", name, got, exp);
        end
    endtask

    initial begin
        $dumpfile("clk_vga5x_tb.vcd");
        $dumpvars(0, clk_vga5x_tb);

        // Before two inclk0 edges have been observed the model holds c0 low.
        #1;
        if (c0 !== 1'b0) begin
            $error("FAIL: c0 should start low, got %b", c0);
            errors++;
        end else begin
            $display("PASS: c0 starts low");
        end

        // Wait well past lock so the forever-toggle loop is in steady state.
        #200;

        // c0 period at 25 MHz inclk0 should be 8 ns (= 1/125 MHz).
        @(posedge c0); t0 = $realtime;
        @(posedge c0); t1 = $realtime;
        period_5x = t1 - t0;
        expect_close("c0 period at 25 MHz inclk0", period_5x, 8.0, 0.05);

        // 50% duty cycle.
        @(posedge c0); t_rise  = $realtime;
        @(negedge c0); t_fall  = $realtime;
        @(posedge c0); t_rise2 = $realtime;
        t_high = t_fall  - t_rise;
        t_low  = t_rise2 - t_fall;
        expect_close("c0 high time", t_high, 4.0, 0.05);
        expect_close("c0 low time",  t_low,  4.0, 0.05);

        // Bump inclk0 to 50 MHz (20 ns period). c0 should retrack to 4 ns.
        half_period_in = 10.0;
        #200;
        @(posedge c0); t0 = $realtime;
        @(posedge c0); t1 = $realtime;
        period_5x = t1 - t0;
        expect_close("c0 period after inclk0 -> 50 MHz", period_5x, 4.0, 0.05);

        if (errors == 0) $display("\nclk_vga5x: ALL TESTS PASSED");
        else             $display("\nclk_vga5x: %0d TESTS FAILED", errors);
        $finish;
    end

    // Safety net.
    initial begin
        #100_000;
        $error("FAIL: testbench timed out");
        $finish;
    end

endmodule
