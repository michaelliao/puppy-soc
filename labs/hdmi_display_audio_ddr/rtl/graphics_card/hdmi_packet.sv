// HDMI data island packet serializer with BCH ECC (HDMI 1.4b 5.2.3.4).
//
// A packet is 32 pixel clocks. header (HB0..HB2, HB0 in [7:0]) and the
// four subpackets sub0..sub3 (SB0..SB6, SB0 in [7:0]) must be stable for
// the whole packet; cnt counts 0 .. 31 while active is 1.
//
//   hdr_bit  -> channel 0 TERC4 bit 2: header bit cnt for cnt < 24, then
//               the 8 header ECC bits.
//   ch1_bits -> channel 1 TERC4 bits [3:0]: bit 2*cnt of subpacket 3..0
//   ch2_bits -> channel 2 TERC4 bits [3:0]: bit 2*cnt+1 of subpacket 3..0
//               (cnt < 28: data, then the 8 subpacket ECC bits).
//
// ECC: BCH(32,24) for the header and BCH(64,56) for each subpacket, both
// with G(x) = 1 + x^6 + x^7 + x^8, data LSB first. The parity registers
// hold the ECC of the bits sent so far and are cleared between packets.

module hdmi_packet (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        active,
    input  logic [4:0]  cnt,
    input  logic [23:0] header,
    input  logic [55:0] sub0,
    input  logic [55:0] sub1,
    input  logic [55:0] sub2,
    input  logic [55:0] sub3,
    output logic        hdr_bit,
    output logic [3:0]  ch1_bits,
    output logic [3:0]  ch2_bits
);

    function automatic logic [7:0] next_ecc(input logic [7:0] ecc, input logic bit_in);
        next_ecc = (ecc >> 1) ^ ((ecc[0] ^ bit_in) ? 8'b1000_0011 : 8'd0);
    endfunction

    logic [7:0]  hdr_ecc;
    logic [7:0]  sub_ecc [4];
    logic [63:0] bch [4];
    logic [31:0] hdr_bch;
    logic [5:0]  even;
    logic [5:0]  odd;

    assign even    = {cnt, 1'b0};
    assign odd     = {cnt, 1'b1};
    assign hdr_bch = {hdr_ecc, header};
    assign bch[0]  = {sub_ecc[0], sub0};
    assign bch[1]  = {sub_ecc[1], sub1};
    assign bch[2]  = {sub_ecc[2], sub2};
    assign bch[3]  = {sub_ecc[3], sub3};

    assign hdr_bit  = hdr_bch[cnt];
    assign ch1_bits = {bch[3][even], bch[2][even], bch[1][even], bch[0][even]};
    assign ch2_bits = {bch[3][odd],  bch[2][odd],  bch[1][odd],  bch[0][odd]};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hdr_ecc <= 8'd0;
            for (int i = 0; i < 4; i++)
                sub_ecc[i] <= 8'd0;
        end else if (!active || cnt == 5'd31) begin
            hdr_ecc <= 8'd0;
            for (int i = 0; i < 4; i++)
                sub_ecc[i] <= 8'd0;
        end else begin
            if (cnt < 5'd24)
                hdr_ecc <= next_ecc(hdr_ecc, header[cnt]);
            if (cnt < 5'd28)
                for (int i = 0; i < 4; i++)
                    sub_ecc[i] <= next_ecc(next_ecc(sub_ecc[i], bch[i][even]), bch[i][odd]);
        end
    end

endmodule
