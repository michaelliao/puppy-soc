// TMDS 8b/10b encoder. One stage of the DVI/HDMI encoder per channel: takes
// an 8-bit data byte plus two control bits (c0, c1) and a data-enable, and
// emits a 10-bit symbol whose DC running disparity stays bounded.
//
// During de=1 the output is the encoded data symbol; during de=0 the
// output is one of the four reserved control symbols selected by {c1, c0}.

module tmds_encoder (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       c0,
    input  logic       c1,
    input  logic       de,
    input  logic [7:0] data_in,
    output logic [9:0] data_out
);

    logic        condition_1;
    logic        condition_2;
    logic        condition_3;
    logic [8:0]  q_m;

    logic [3:0]  data_in_n1;
    logic [7:0]  data_in_reg;
    logic [3:0]  q_m_n1;
    logic [3:0]  q_m_n0;
    logic [4:0]  cnt;
    logic        de_reg1;
    logic        de_reg2;
    logic        c0_reg1;
    logic        c0_reg2;
    logic        c1_reg1;
    logic        c1_reg2;
    logic [8:0]  q_m_reg;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            data_in_n1 <= 4'd0;
        else
            data_in_n1 <= data_in[0] + data_in[1] + data_in[2] + data_in[3]
                        + data_in[4] + data_in[5] + data_in[6] + data_in[7];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            data_in_reg <= 8'd0;
        else
            data_in_reg <= data_in;
    end

    assign condition_1 = (data_in_n1 > 4'd4)
                      || ((data_in_n1 == 4'd4) && (data_in_reg[0] == 1'b0));

    assign q_m[0] = data_in_reg[0];
    assign q_m[1] = condition_1 ? (q_m[0] ^~ data_in_reg[1]) : (q_m[0] ^ data_in_reg[1]);
    assign q_m[2] = condition_1 ? (q_m[1] ^~ data_in_reg[2]) : (q_m[1] ^ data_in_reg[2]);
    assign q_m[3] = condition_1 ? (q_m[2] ^~ data_in_reg[3]) : (q_m[2] ^ data_in_reg[3]);
    assign q_m[4] = condition_1 ? (q_m[3] ^~ data_in_reg[4]) : (q_m[3] ^ data_in_reg[4]);
    assign q_m[5] = condition_1 ? (q_m[4] ^~ data_in_reg[5]) : (q_m[4] ^ data_in_reg[5]);
    assign q_m[6] = condition_1 ? (q_m[5] ^~ data_in_reg[6]) : (q_m[5] ^ data_in_reg[6]);
    assign q_m[7] = condition_1 ? (q_m[6] ^~ data_in_reg[7]) : (q_m[6] ^ data_in_reg[7]);
    assign q_m[8] = condition_1 ? 1'b0 : 1'b1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q_m_n1 <= 4'd0;
            q_m_n0 <= 4'd0;
        end else begin
            q_m_n1 <= q_m[0] + q_m[1] + q_m[2] + q_m[3]
                    + q_m[4] + q_m[5] + q_m[6] + q_m[7];
            q_m_n0 <= 4'd8 - (q_m[0] + q_m[1] + q_m[2] + q_m[3]
                            + q_m[4] + q_m[5] + q_m[6] + q_m[7]);
        end
    end

    assign condition_2 = (cnt == 5'd0) || (q_m_n1 == q_m_n0);
    assign condition_3 = ((~cnt[4] == 1'b1) && (q_m_n1 > q_m_n0))
                      || ((cnt[4] == 1'b1) && (q_m_n0 > q_m_n1));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            de_reg1 <= 1'b0;
            de_reg2 <= 1'b0;
            c0_reg1 <= 1'b0;
            c0_reg2 <= 1'b0;
            c1_reg1 <= 1'b0;
            c1_reg2 <= 1'b0;
            q_m_reg <= 9'd0;
        end else begin
            de_reg1 <= de;
            de_reg2 <= de_reg1;
            c0_reg1 <= c0;
            c0_reg2 <= c0_reg1;
            c1_reg1 <= c1;
            c1_reg2 <= c1_reg1;
            q_m_reg <= q_m;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_out <= 10'd0;
            cnt      <= 5'd0;
        end else if (de_reg2) begin
            if (condition_2) begin
                data_out[9]   <= ~q_m_reg[8];
                data_out[8]   <=  q_m_reg[8];
                data_out[7:0] <=  q_m_reg[8] ? q_m_reg[7:0] : ~q_m_reg[7:0];
                cnt           <= ~q_m_reg[8] ? (cnt + q_m_n0 - q_m_n1)
                                             : (cnt + q_m_n1 - q_m_n0);
            end else if (condition_3) begin
                data_out[9]   <= 1'b1;
                data_out[8]   <= q_m_reg[8];
                data_out[7:0] <= ~q_m_reg[7:0];
                cnt           <= cnt + {q_m_reg[8], 1'b0} + (q_m_n0 - q_m_n1);
            end else begin
                data_out[9]   <= 1'b0;
                data_out[8]   <= q_m_reg[8];
                data_out[7:0] <= q_m_reg[7:0];
                cnt           <= cnt - {~q_m_reg[8], 1'b0} + (q_m_n1 - q_m_n0);
            end
        end else begin
            unique case ({c1_reg2, c0_reg2})
                2'b00:   data_out <= 10'b1101010100;
                2'b01:   data_out <= 10'b0010101011;
                2'b10:   data_out <= 10'b0101010100;
                default: data_out <= 10'b1010101011;
            endcase
            cnt <= 5'd0;
        end
    end

endmodule
