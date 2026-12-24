// Full adder built from two half adders.
// {carry, sum} = a + b + cin

module full_adder (
    input  logic a,
    input  logic b,
    input  logic cin,
    output logic carry,
    output logic sum
);

    logic h1_carry, h1_sum;
    logic h2_carry;

    half_adder h1 (
        .a    (a),
        .b    (b),
        .carry(h1_carry),
        .sum  (h1_sum)
    );

    half_adder h2 (
        .a    (h1_sum),
        .b    (cin),
        .carry(h2_carry),
        .sum  (sum)
    );

    always_comb begin
        carry = h1_carry | h2_carry;
    end

endmodule
