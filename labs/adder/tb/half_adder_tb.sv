`timescale 1ns/1ps

module half_adder_tb;

    logic a, b;
    logic carry, sum;
    int   errors = 0;

    half_adder dut (
        .a    (a),
        .b    (b),
        .carry(carry),
        .sum  (sum)
    );

    task automatic check(input logic ea, input logic eb);
        logic [1:0] expected;
        expected = ea + eb;
        a = ea; b = eb;
        #1;
        if ({carry, sum} !== expected) begin
            $error("FAIL: a=%b b=%b -> {carry,sum}=%b, expected=%b",
                   ea, eb, {carry, sum}, expected);
            errors++;
        end else begin
            $display("PASS: a=%b b=%b -> {carry,sum}=%b",
                     ea, eb, {carry, sum});
        end
    endtask

    initial begin
        $dumpfile("half_adder_tb.vcd");
        $dumpvars(0, half_adder_tb);

        for (int i = 0; i < 4; i++) begin
            check(i[0], i[1]);
        end

        if (errors == 0) begin
            $display("\nhalf_adder: ALL TESTS PASSED (4/4)");
        end else begin
            $display("\nhalf_adder: %0d TESTS FAILED", errors);
        end
        $finish;
    end

endmodule
