// HDMI transmitter: TMDS encoders + 10:1 serializers for the R/G/B lanes and
// the clock lane, plus the HDMI framing that turns the DVI stream into HDMI.
//
// All inputs share one timebase: at h_cnt/v_cnt (vga_ctrl counters) the
// inputs rgb/hsync/vsync/de belong to that position. Default timing is
// 640x480 @ 60 (H: sync 96, back 48, active 640, front 16; V: sync 2,
// back 33, active 480, front 10).
//
// HDMI framing, per HDMI 1.4b 5.2:
//
//   active lines, before the first pixel (h = H_ACTIVE - 10 .. H_ACTIVE - 1):
//     8 clocks video preamble    CTL0..3 = 1,0,0,0
//     2 clocks video guard band
//
//   every line, a data island at the start of the line:
//     h = 0 .. 7    data island preamble  CTL0..3 = 1,0,1,0
//     h = 8 .. 9    leading guard band
//     h = 10 .. 41  packet slot 0 (32 clocks, TERC4)
//     h = 42 .. 73  packet slot 1
//     h = 74 .. 75  trailing guard band
//
//   The island sits in the horizontal blanking: video ends at h = 783 of the
//   previous line, so the control period before it is 16 + 8 >= 12 clocks,
//   and the next video preamble (h = 134) is 58 clocks after it.
//
//   slot 0: the line's Audio Sample Packet from hdmi_audio (1 .. 4 samples,
//           or a null packet when no sample is due).
//   slot 1, chosen at h = 0:
//     v == AVI_LINE   AVI InfoFrame (mandatory in HDMI mode, every frame)
//     v == AIF_LINE   Audio InfoFrame (every frame)
//     ACR pending     Audio Clock Regeneration (N, CTS), every AUDIO_CTS
//                     clocks (1 ms); waits a line or two if it falls on
//                     the InfoFrame lines
//     otherwise       null packet
//
// Audio: 48 kHz, 2 channels, 16-bit L-PCM. The sink's audio clock is
// f_pixel * AUDIO_N / (128 * AUDIO_CTS); hdmi_audio sends samples at that
// same rate from the same parameters. HDMI recommends AUDIO_N = 6144 and
// AUDIO_CTS = pixel clock in kHz for 48 kHz (25000 for 25 MHz).
//
// Channel mapping: 0 = blue (carries hsync/vsync), 1 = green, 2 = red.
// CTL0/CTL1 are channel 1 {c0, c1}, CTL2/CTL3 are channel 2 {c0, c1}.

module hdmi_ctrl #(
    parameter logic [9:0] H_ACTIVE  = 10'd144, // h_cnt of the first active pixel
    parameter logic [9:0] V_ACTIVE  = 10'd35,  // v_cnt of the first active line
    parameter logic [9:0] V_SIZE    = 10'd480,
    parameter logic [9:0] AVI_LINE  = 10'd0,   // line carrying the AVI InfoFrame
    parameter logic [9:0] AIF_LINE  = 10'd1,   // line carrying the Audio InfoFrame
    parameter int         AUDIO_N   = 6144,    // ACR N for 48 kHz
    parameter int         AUDIO_CTS = 25000    // ACR CTS: pixel clock in kHz
) (
    input logic clk_1x,
    input logic clk_5x,
    input logic rst_n,

    input logic [9:0] h_cnt,
    input logic [9:0] v_cnt,

    input logic [7:0] rgb_r,
    input logic [7:0] rgb_g,
    input logic [7:0] rgb_b,

    input logic hsync,
    input logic vsync,
    input logic de,

    // audio FIFO read port, one sample {R[15:0], L[15:0]} per word
    // (read latency 1):
    output logic        audio_rd_en,
    input  logic [31:0] audio_rd_data,
    input  logic        audio_rd_empty,

    output logic hdmi_clk_p,
    output logic hdmi_clk_n,
    output logic hdmi_r_p,
    output logic hdmi_r_n,
    output logic hdmi_g_p,
    output logic hdmi_g_n,
    output logic hdmi_b_p,
    output logic hdmi_b_n
);

    // ------------------------------------------------------------------
    // Packets
    // ------------------------------------------------------------------

    // AVI InfoFrame, version 2, length 13 (CEA-861):
    //   PB1 = 0x10  RGB, A0 = 1 (active format R valid), no bar/scan info
    //   PB2 = 0x18  no colorimetry, picture aspect 4:3, active format = picture
    //   PB3 = 0x00  default quantization range (full range for VIC 1)
    //   PB4 = 0x01  VIC 1: 640x480p
    //   PB5 = 0x00  no pixel repetition
    //   PB0 = checksum: HB0 + HB1 + HB2 + PB0 + ... + PB13 == 0 (mod 256)
    localparam logic [7:0] AVI_HB0 = 8'h82;
    localparam logic [7:0] AVI_HB1 = 8'h02;
    localparam logic [7:0] AVI_HB2 = 8'h0D;
    localparam logic [7:0] AVI_PB1 = 8'h10;
    localparam logic [7:0] AVI_PB2 = 8'h18;
    localparam logic [7:0] AVI_PB3 = 8'h00;
    localparam logic [7:0] AVI_PB4 = 8'h01;
    localparam logic [7:0] AVI_PB5 = 8'h00;
    localparam logic [7:0] AVI_SUM = AVI_HB0 + AVI_HB1 + AVI_HB2 + AVI_PB1
                                   + AVI_PB2 + AVI_PB3 + AVI_PB4 + AVI_PB5;
    localparam logic [7:0] AVI_PB0 = 8'h00 - AVI_SUM;

    localparam logic [23:0] AVI_HEADER = {AVI_HB2, AVI_HB1, AVI_HB0};
    localparam logic [55:0] AVI_SUB0   = {8'h00, AVI_PB5, AVI_PB4, AVI_PB3,
                                          AVI_PB2, AVI_PB1, AVI_PB0};

    // Audio InfoFrame, version 1, length 10 (CEA-861):
    //   PB1 = 0x01  coding type and sample size/rate: refer to stream header,
    //               channel count 2 (CC = 1)
    //   PB2 .. PB5 = 0: refer to stream header, speaker allocation FL/FR,
    //               no level shift, down-mix allowed
    localparam logic [7:0] AIF_HB0 = 8'h84;
    localparam logic [7:0] AIF_HB1 = 8'h01;
    localparam logic [7:0] AIF_HB2 = 8'h0A;
    localparam logic [7:0] AIF_PB1 = 8'h01;
    localparam logic [7:0] AIF_SUM = AIF_HB0 + AIF_HB1 + AIF_HB2 + AIF_PB1;
    localparam logic [7:0] AIF_PB0 = 8'h00 - AIF_SUM;

    localparam logic [23:0] AIF_HEADER = {AIF_HB2, AIF_HB1, AIF_HB0};
    localparam logic [55:0] AIF_SUB0   = {8'h00, 8'h00, 8'h00, 8'h00,
                                          8'h00, AIF_PB1, AIF_PB0};

    // Audio Clock Regeneration packet: HB = 01 00 00; the four subpackets
    // are the same: SB0 = 0, SB1..3 = CTS[19:0], SB4..6 = N[19:0], MSB first.
    localparam logic [19:0] ACR_CTS    = 20'(AUDIO_CTS);
    localparam logic [19:0] ACR_N      = 20'(AUDIO_N);
    localparam logic [23:0] ACR_HEADER = 24'h00_00_01;
    localparam logic [55:0] ACR_SUB    = {ACR_N[7:0], ACR_N[15:8], 4'h0, ACR_N[19:16],
                                          ACR_CTS[7:0], ACR_CTS[15:8], 4'h0, ACR_CTS[19:16],
                                          8'h00};

    // ------------------------------------------------------------------
    // Period decode
    // ------------------------------------------------------------------

    localparam int         DI_PACKETS     = 2;
    localparam logic [9:0] DI_GUARD_LEAD  = 10'd8;   // preamble is h = 0 .. 7
    localparam logic [9:0] DI_DATA        = 10'd10;  // first packet character
    localparam logic [9:0] DI_GUARD_TRAIL = DI_DATA + DI_PACKETS * 32;

    logic video_line;
    logic island_line;
    logic video_preamble;
    logic video_guard;
    logic di_preamble;
    logic di_guard;
    logic di_data;

    assign video_line  = (v_cnt >= V_ACTIVE) && (v_cnt < V_ACTIVE + V_SIZE);
    assign island_line = rst_n;

    assign video_preamble = video_line
                         && (h_cnt >= H_ACTIVE - 10'd10) && (h_cnt < H_ACTIVE - 10'd2);
    assign video_guard    = video_line
                         && (h_cnt >= H_ACTIVE - 10'd2) && (h_cnt < H_ACTIVE);

    assign di_preamble = island_line && (h_cnt < DI_GUARD_LEAD);
    assign di_guard    = island_line
                      && (((h_cnt >= DI_GUARD_LEAD)  && (h_cnt < DI_DATA))
                       || ((h_cnt >= DI_GUARD_TRAIL) && (h_cnt < DI_GUARD_TRAIL + 10'd2)));
    assign di_data     = island_line && (h_cnt >= DI_DATA) && (h_cnt < DI_GUARD_TRAIL);

    // ------------------------------------------------------------------
    // Packet serializer
    // ------------------------------------------------------------------

    logic [9:0]  di_pos;      // 0 .. 32 * DI_PACKETS - 1 inside the island
    logic        packet_idx;
    logic [23:0] header;
    logic [55:0] sub0;
    logic [55:0] sub1;
    logic [55:0] sub2;
    logic [55:0] sub3;
    logic        hdr_bit;
    logic [3:0]  ch1_bits;
    logic [3:0]  ch2_bits;

    assign di_pos     = h_cnt - DI_DATA;
    assign packet_idx = di_pos[5];

    // slot 0: Audio Sample Packet (or null) from hdmi_audio
    logic [23:0] asp_header;
    logic [55:0] asp_sub0;
    logic [55:0] asp_sub1;
    logic [55:0] asp_sub2;
    logic [55:0] asp_sub3;
    logic        acr_pending;
    logic        acr_ack;

    hdmi_audio #(
        .AUDIO_N   (AUDIO_N),
        .AUDIO_CTS (AUDIO_CTS)
    ) u_hdmi_audio (
        .clk          (clk_1x),
        .rst_n        (rst_n),
        .h_cnt        (h_cnt),
        .fifo_rd_en   (audio_rd_en),
        .fifo_rd_data (audio_rd_data),
        .fifo_empty   (audio_rd_empty),
        .asp_header   (asp_header),
        .asp_sub0     (asp_sub0),
        .asp_sub1     (asp_sub1),
        .asp_sub2     (asp_sub2),
        .asp_sub3     (asp_sub3),
        .acr_pending  (acr_pending),
        .acr_ack      (acr_ack)
    );

    // slot 1: chosen at h = 0, held for the line
    typedef enum logic [1:0] {
        SLOT1_NULL,
        SLOT1_AVI,
        SLOT1_AIF,
        SLOT1_ACR
    } slot1_t;

    slot1_t slot1;

    assign acr_ack = (h_cnt == 10'd0) && (v_cnt != AVI_LINE) && (v_cnt != AIF_LINE)
                  && acr_pending;

    always_ff @(posedge clk_1x or negedge rst_n) begin
        if (!rst_n)
            slot1 <= SLOT1_NULL;
        else if (h_cnt == 10'd0) begin
            if (v_cnt == AVI_LINE)
                slot1 <= SLOT1_AVI;
            else if (v_cnt == AIF_LINE)
                slot1 <= SLOT1_AIF;
            else if (acr_pending)
                slot1 <= SLOT1_ACR;
            else
                slot1 <= SLOT1_NULL;
        end
    end

    always_comb begin
        if (packet_idx == 1'b0) begin
            header = asp_header;
            sub0   = asp_sub0;
            sub1   = asp_sub1;
            sub2   = asp_sub2;
            sub3   = asp_sub3;
        end else begin
            unique case (slot1)
                SLOT1_AVI: begin
                    header = AVI_HEADER;
                    sub0   = AVI_SUB0;
                    sub1   = 56'd0;
                    sub2   = 56'd0;
                    sub3   = 56'd0;
                end
                SLOT1_AIF: begin
                    header = AIF_HEADER;
                    sub0   = AIF_SUB0;
                    sub1   = 56'd0;
                    sub2   = 56'd0;
                    sub3   = 56'd0;
                end
                SLOT1_ACR: begin
                    header = ACR_HEADER;
                    sub0   = ACR_SUB;
                    sub1   = ACR_SUB;
                    sub2   = ACR_SUB;
                    sub3   = ACR_SUB;
                end
                default: begin
                    header = 24'd0;
                    sub0   = 56'd0;
                    sub1   = 56'd0;
                    sub2   = 56'd0;
                    sub3   = 56'd0;
                end
            endcase
        end
    end

    hdmi_packet u_hdmi_packet (
        .clk      (clk_1x),
        .rst_n    (rst_n),
        .active   (di_data),
        .cnt      (di_pos[4:0]),
        .header   (header),
        .sub0     (sub0),
        .sub1     (sub1),
        .sub2     (sub2),
        .sub3     (sub3),
        .hdr_bit  (hdr_bit),
        .ch1_bits (ch1_bits),
        .ch2_bits (ch2_bits)
    );

    // Channel 0 TERC4: {bit 3, header bit, vsync, hsync}. Bit 3 is 0 only
    // on the first character after the leading guard band. The guard band
    // itself is {1, 1, vsync, hsync}.
    logic [3:0] terc4_b;

    assign terc4_b = di_data ? {h_cnt != DI_DATA, hdr_bit, vsync, hsync}
                             : {2'b11, vsync, hsync};

    // ------------------------------------------------------------------
    // TMDS encoders and serializers
    // ------------------------------------------------------------------

    logic [9:0] tmds_r;
    logic [9:0] tmds_g;
    logic [9:0] tmds_b;

    tmds_encoder #(
        .CHANNEL (2)
    ) r_tmds_encoder (
        .clk      (clk_1x),
        .rst_n    (rst_n),
        .c0       (di_preamble),                    // CTL2
        .c1       (1'b0),                           // CTL3
        .de       (de),
        .vguard   (video_guard),
        .island   (di_data),
        .dguard   (di_guard),
        .terc4_in (ch2_bits),
        .data_in  (rgb_r),
        .data_out (tmds_r)
    );

    tmds_encoder #(
        .CHANNEL (1)
    ) g_tmds_encoder (
        .clk      (clk_1x),
        .rst_n    (rst_n),
        .c0       (video_preamble || di_preamble),  // CTL0
        .c1       (1'b0),                           // CTL1
        .de       (de),
        .vguard   (video_guard),
        .island   (di_data),
        .dguard   (di_guard),
        .terc4_in (ch1_bits),
        .data_in  (rgb_g),
        .data_out (tmds_g)
    );

    tmds_encoder #(
        .CHANNEL (0)
    ) b_tmds_encoder (
        .clk      (clk_1x),
        .rst_n    (rst_n),
        .c0       (hsync),
        .c1       (vsync),
        .de       (de),
        .vguard   (video_guard),
        .island   (di_data),
        .dguard   (di_guard),
        .terc4_in (terc4_b),
        .data_in  (rgb_b),
        .data_out (tmds_b)
    );

    // ------------------------------------------------------------------
    // Serializer load phase
    // ------------------------------------------------------------------
    //
    // clk_1x is clk_5x / 5 (CLKDIV), phase aligned, so every clk_1x posedge
    // coincides with one clk_5x posedge, and the TMDS words change right
    // after it. A load on that coincident edge races the word change; the
    // other 4 clk_5x edges are safe. The phase is not known in advance
    // (CLKDIV starts at PLL lock), so it is measured once:
    //
    //   pix_toggle flips on every clk_1x posedge. In clk_5x it goes through
    //   a 2-flop synchronizer (tog_s1 may sample on the racing edge, so it
    //   can be late by one cycle or metastable; tog_s2 resolves it), and
    //   tog_s2 != tog_s3 marks the 2nd or 3rd clk_5x cycle after the clk_1x
    //   edge. The first such mark after reset starts a free-running mod-5
    //   counter, which keeps that phase: every load is 2 or 3 clk_5x cycles
    //   after the word change and 2 or 3 before the next one.
    //
    // Later marks are ignored, so the load period stays exactly 5 even if
    // the synchronizer resolves the racing edge differently over time.

    logic       pix_toggle = 1'b0;
    logic       tog_s1     = 1'b0;
    logic       tog_s2     = 1'b0;
    logic       tog_s3     = 1'b0;
    logic [1:0] rst5_sync  = 2'b00;  // rst_n synchronized to clk_5x
    logic       ser_locked;
    logic [2:0] ser_phase;          // 0 .. 4, 0 = cycle after a load
    logic       ser_load;

    always_ff @(posedge clk_1x)
        pix_toggle <= ~pix_toggle;

    always_ff @(posedge clk_5x) begin
        tog_s1 <= pix_toggle;
        tog_s2 <= tog_s1;
        tog_s3 <= tog_s2;
    end

    always_ff @(posedge clk_5x or negedge rst_n) begin
        if (!rst_n)
            rst5_sync <= 2'b00;
        else
            rst5_sync <= {rst5_sync[0], 1'b1};
    end

    assign ser_load = ser_locked ? (ser_phase == 3'd4) : (tog_s2 != tog_s3);

    always_ff @(posedge clk_5x or negedge rst5_sync[1]) begin
        if (!rst5_sync[1]) begin
            ser_locked <= 1'b0;
            ser_phase  <= 3'd0;
        end else begin
            if (ser_load)
                ser_locked <= 1'b1;
            ser_phase <= ser_load ? 3'd0 : ser_phase + 3'd1;
        end
    end

    par_to_ser r_par_to_ser (
        .clk_5x     (clk_5x),
        .load       (ser_load),
        .par_data   (tmds_r),
        .ser_data_p (hdmi_r_p),
        .ser_data_n (hdmi_r_n)
    );

    par_to_ser g_par_to_ser (
        .clk_5x     (clk_5x),
        .load       (ser_load),
        .par_data   (tmds_g),
        .ser_data_p (hdmi_g_p),
        .ser_data_n (hdmi_g_n)
    );

    par_to_ser b_par_to_ser (
        .clk_5x     (clk_5x),
        .load       (ser_load),
        .par_data   (tmds_b),
        .ser_data_p (hdmi_b_p),
        .ser_data_n (hdmi_b_n)
    );

    par_to_ser clk_par_to_ser (
        .clk_5x     (clk_5x),
        .load       (ser_load),
        .par_data   (10'b1111100000),
        .ser_data_p (hdmi_clk_p),
        .ser_data_n (hdmi_clk_n)
    );

endmodule
