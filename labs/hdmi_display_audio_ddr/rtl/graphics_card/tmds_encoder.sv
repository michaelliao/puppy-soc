// TMDS encoder for one HDMI channel (CHANNEL = 0 blue, 1 green, 2 red).
// Each pixel clock emits one 10-bit symbol, chosen by the period inputs
// (at most one is 1; all 0 = control period):
//
//   de     : video data, 8b/10b TMDS with DC running disparity
//   vguard : video leading guard band (2 clocks before active video)
//   island : data island packet character, TERC4 of terc4_in
//   dguard : data island leading/trailing guard band; channel 0 sends
//            TERC4 of terc4_in (hdmi_ctrl drives {1, 1, vsync, hsync}),
//            channels 1 and 2 send a fixed symbol
//   none   : control symbol selected by {c1, c0} (sync or preamble CTL bits)
//
// Every input goes through the same 3-cycle latency as the video data.

module tmds_encoder #(
    parameter int CHANNEL = 0
) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       c0,
    input  logic       c1,
    input  logic       de,
    input  logic       vguard,
    input  logic       island,
    input  logic       dguard,
    input  logic [3:0] terc4_in,
    input  logic [7:0] data_in,
    output logic [9:0] data_out
);

    localparam logic [9:0] VIDEO_GUARD = (CHANNEL == 1) ? 10'b0100110011
                                                        : 10'b1011001100;
    localparam logic [9:0] DATA_GUARD  = 10'b0100110011; // channels 1, 2

    function automatic logic [9:0] terc4(input logic [3:0] d);
        unique case (d)
            4'b0000: terc4 = 10'b1010011100;
            4'b0001: terc4 = 10'b1001100011;
            4'b0010: terc4 = 10'b1011100100;
            4'b0011: terc4 = 10'b1011100010;
            4'b0100: terc4 = 10'b0101110001;
            4'b0101: terc4 = 10'b0100011110;
            4'b0110: terc4 = 10'b0110001110;
            4'b0111: terc4 = 10'b0100111100;
            4'b1000: terc4 = 10'b1011001100;
            4'b1001: terc4 = 10'b0100111001;
            4'b1010: terc4 = 10'b0110011100;
            4'b1011: terc4 = 10'b1011000110;
            4'b1100: terc4 = 10'b1010001110;
            4'b1101: terc4 = 10'b1001110001;
            4'b1110: terc4 = 10'b0101100011;
            default: terc4 = 10'b1011000011;
        endcase
    endfunction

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
    logic        vguard_reg1;
    logic        vguard_reg2;
    logic        island_reg1;
    logic        island_reg2;
    logic        dguard_reg1;
    logic        dguard_reg2;
    logic [3:0]  terc4_reg1;
    logic [3:0]  terc4_reg2;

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
            vguard_reg1 <= 1'b0;
            vguard_reg2 <= 1'b0;
            island_reg1 <= 1'b0;
            island_reg2 <= 1'b0;
            dguard_reg1 <= 1'b0;
            dguard_reg2 <= 1'b0;
            terc4_reg1  <= 4'd0;
            terc4_reg2  <= 4'd0;
        end else begin
            de_reg1 <= de;
            de_reg2 <= de_reg1;
            c0_reg1 <= c0;
            c0_reg2 <= c0_reg1;
            c1_reg1 <= c1;
            c1_reg2 <= c1_reg1;
            q_m_reg <= q_m;
            vguard_reg1 <= vguard;
            vguard_reg2 <= vguard_reg1;
            island_reg1 <= island;
            island_reg2 <= island_reg1;
            dguard_reg1 <= dguard;
            dguard_reg2 <= dguard_reg1;
            terc4_reg1  <= terc4_in;
            terc4_reg2  <= terc4_reg1;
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
        end else if (vguard_reg2) begin
            data_out <= VIDEO_GUARD;
            cnt      <= 5'd0;
        end else if (island_reg2 || (dguard_reg2 && CHANNEL == 0)) begin
            data_out <= terc4(terc4_reg2);
            cnt      <= 5'd0;
        end else if (dguard_reg2) begin
            data_out <= DATA_GUARD;
            cnt      <= 5'd0;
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
