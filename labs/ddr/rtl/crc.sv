// Byte-fed CRC-32 (MPEG-2 parameters), as an unrolled 8-step LFSR:
//
//   polynomial 0x04C11DB7, init 0xFFFFFFFF, no reflection, no final XOR
//
// One feed_en cycle shifts one byte in, MSB-first within the byte, the
// way a byte-at-a-time CRC loop does it on the host:
//
//   c ^= byte << 24            (align the byte with the register MSBs)
//   repeat 8: c = (c << 1) ^ (MSB ? POLY : 0)
//
// The hardware below is that loop unrolled: the byte is XORed into the
// top 8 bits combinationally, then 8 shift/xor steps run in one clock.
// crc stays valid after the last feed, so the caller can compare it
// against the 4 check bytes it received separately.
//
// Host side (Python), same value, bytes big-endian on the wire:
//   c = 0xFFFFFFFF
//   for b in data: c = ((c << 8) & 0xFFFFFFFF) ^ CRC_TABLE[(c >> 24) ^ b]

module crc (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        restart,   // 1-cycle: reload the init value
    input  logic        feed_en,   // 1-cycle: shift one byte in
    input  logic [7:0]  data_in,
    output logic [31:0] crc
);

    localparam logic [31:0] POLY = 32'h04C11DB7;
    localparam logic [31:0] INIT = 32'hFFFFFFFF;

    // c0: the byte XORed into the register's top 8 bits (crc ^= b << 24).
    logic [31:0] c0;
    assign c0 = crc ^ {data_in, 24'h0};

    // Unrolled x1..x8: one shift-and-conditional-XOR per bit.
    logic [31:0] c1, c2, c3, c4, c5, c6, c7;

    assign c1 = {c0[30:0], 1'b0} ^ (c0[31] ? POLY : 32'h0);
    assign c2 = {c1[30:0], 1'b0} ^ (c1[31] ? POLY : 32'h0);
    assign c3 = {c2[30:0], 1'b0} ^ (c2[31] ? POLY : 32'h0);
    assign c4 = {c3[30:0], 1'b0} ^ (c3[31] ? POLY : 32'h0);
    assign c5 = {c4[30:0], 1'b0} ^ (c4[31] ? POLY : 32'h0);
    assign c6 = {c5[30:0], 1'b0} ^ (c5[31] ? POLY : 32'h0);
    assign c7 = {c6[30:0], 1'b0} ^ (c6[31] ? POLY : 32'h0);
    logic [31:0] c8;
    assign c8 = {c7[30:0], 1'b0} ^ (c7[31] ? POLY : 32'h0);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            crc <= INIT;
        else if (restart)
            crc <= INIT;
        else if (feed_en)
            crc <= c8;
    end

endmodule
