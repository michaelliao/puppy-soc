`timescale 1ns/1ps

module full_adder_tb;

    logic a, b, cin;
    logic carry, sum;
    int   errors = 0;

    full_adder dut (
        .a    (a),
        .b    (b),
        .cin  (cin),
        .carry(carry),
        .sum  (sum)
    );

    task automatic check(input logic ea, input logic eb, input logic ecin);
        logic [1:0] expected;
        expected = ea + eb + ecin;
        a = ea; b = eb; cin = ecin;
        #1;
        if ({carry, sum} !== expected) begin
            $error("FAIL: a=%b b=%b cin=%b -> {carry,sum}=%b, expected=%b",
                   ea, eb, ecin, {carry, sum}, expected);
            errors++;
        end else begin
            $display("PASS: a=%b b=%b cin=%b -> {carry,sum}=%b",
                     ea, eb, ecin, {carry, sum});
        end
    endtask

    initial begin
        $dumpfile("full_adder_tb.vcd");
        $dumpvars(0, full_adder_tb);

        // Exhaustive 8-pattern check
        for (int i = 0; i < 8; i++) begin
            check(i[0], i[1], i[2]);
        end

        if (errors == 0) begin
            $display("\nfull_adder: ALL TESTS PASSED (8/8)");
        end else begin
            $display("\nfull_adder: %0d TESTS FAILED", errors);
        end
        $finish;
    end

endmodule
