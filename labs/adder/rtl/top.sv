// 2-bit ripple-carry adder built from two full_adder cells.
// {cout, sum[1:0]} = a[1:0] + b[1:0]

module top (
    input  logic [3:0] keys,
    output logic [1:0] leds,
    output logic       led_2
);

    logic c0;
    logic [1:0] a, b, sum;
    logic cout;

    assign a = {~keys[3], ~keys[2]};
    assign b = {~keys[1], ~keys[0]};

    assign leds = sum;
    assign led_2 = cout;

    full_adder fa0 (
        .a    (a[0]),
        .b    (b[0]),
        .cin  (1'b0),
        .carry(c0),
        .sum  (sum[0])
    );

    full_adder fa1 (
        .a    (a[1]),
        .b    (b[1]),
        .cin  (c0),
        .carry(cout),
        .sum  (sum[1])
    );

endmodule
