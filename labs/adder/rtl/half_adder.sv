// Half adder
//
//  a  b | carry sum
//  -----+----------
//  0  0 |   0    0
//  0  1 |   0    1
//  1  0 |   0    1
//  1  1 |   1    0

module half_adder (
    input  logic a,
    input  logic b,
    output logic carry,
    output logic sum
);

    always_comb begin
        carry = a & b;
        sum   = a ^ b;
    end

endmodule
