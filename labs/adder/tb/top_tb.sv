`timescale 1ns/1ps

module top_tb;

    logic [1:0] a, b;
    logic [1:0] sum;
    logic       cout;
    int         errors = 0;

    top dut (
        .keys ({~a, ~b}),
        .leds (sum),
        .led_2(cout)
    );

    task automatic check(input logic [1:0] ea, input logic [1:0] eb);
        logic [2:0] expected;
        expected = ea + eb;
        a = ea; b = eb;
        #1;
        if ({cout, sum} !== expected) begin
            $error("FAIL: a=%b b=%b -> {cout,sum}=%b, expected=%b",
                   ea, eb, {cout, sum}, expected);
            errors++;
        end else begin
            $display("PASS: a=%b b=%b -> {cout,sum}=%b",
                     ea, eb, {cout, sum});
        end
    endtask

    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(0, top_tb);

        // Exhaustive: 2 + 2 = 4 input bits = 16 patterns.
        for (int i = 0; i < 16; i++) begin
            check(i[1:0], i[3:2]);
        end

        if (errors == 0) begin
            $display("\ntop (2-bit adder): ALL TESTS PASSED (16/16)");
        end else begin
            $display("\ntop (2-bit adder): %0d TESTS FAILED", errors);
        end
        $finish;
    end

endmodule
