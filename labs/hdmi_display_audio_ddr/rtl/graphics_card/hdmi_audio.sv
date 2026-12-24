// HDMI audio: 48 kHz 2-channel 16-bit L-PCM from the audio FIFO into one
// Audio Sample Packet (ASP) per line, plus the ACR (Audio Clock
// Regeneration) timing.
//
// Sample rate: the sink rebuilds its audio clock from the ACR packet as
// fs = f_pixel * N / (128 * CTS). The same N and CTS drive a sample
// accumulator here, so samples go out at exactly the rate the sink plays
// them, for any pixel clock:
//
//   every clk:  acc += AUDIO_N;  if acc >= 128 * AUDIO_CTS: acc -= 128 * AUDIO_CTS,
//               one more sample is due.
//
// Per line (clk = pixel clock, h_cnt from vga_ctrl):
//   h = 0       take = min(due, 4) samples for this line's ASP
//   h = 1 .. 4  pop them from the audio FIFO (read latency 1); a sample
//               whose pop finds the FIFO empty is sent as 0 (silence), so
//               the sink always gets fs samples per second
//   h = 6       the ASP (header + 4 subpackets) is registered; it is stable
//               from h = 7 until h = 6 of the next line, covering the
//               packet slot 0 of the data island (h = 10 .. 41)
//   take = 0 gives a null packet (all zero).
//
// ASP (HDMI 1.4b 5.3.4), layout 0 (2 channels), one sample per subpacket:
//   HB0 = 0x02, HB1 = {3'b0, layout 0, sample_present[3:0]},
//   HB2 = {B[3:0], sample_flat[3:0] = 0}
//   subpacket = {P.r, C.r, U.r, V.r, P.l, C.l, U.l, V.l, R[23:0], L[23:0]}
//   16-bit samples are left aligned in the 24-bit fields ({s, 8'h00}).
//   V = 0 (valid), U = 0, C = IEC 60958 channel status bit of this frame,
//   P = even parity over sample, V, U, C. B = 1 on the subpacket carrying
//   frame 0 of the 192-frame channel status block.
//
// Channel status (IEC 60958-3 consumer, same for L and R):
//   byte 0 = 0x04  PCM, no copyright asserted, no pre-emphasis
//   byte 3 = 0x02  48 kHz, clock accuracy level II
//   byte 4 = 0x02  word length 16 bits (max 20)
//
// ACR: acr_pending is set every AUDIO_CTS clocks (= 128 * fs / N per
// second, 1 kHz for N = 6144) and cleared by acr_ack when hdmi_ctrl sends
// the ACR packet.
//
// FIFO word = {R[15:0], L[15:0]} (the 32-bit little-endian beat of the
// interleaved L, R PCM stream).

module hdmi_audio #(
    parameter int AUDIO_N   = 6144,
    parameter int AUDIO_CTS = 25000
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [9:0]  h_cnt,

    // audio FIFO read port (read latency 1):
    output logic        fifo_rd_en,
    input  logic [31:0] fifo_rd_data,
    input  logic        fifo_empty,

    // Audio Sample Packet for this line's island slot 0:
    output logic [23:0] asp_header,
    output logic [55:0] asp_sub0,
    output logic [55:0] asp_sub1,
    output logic [55:0] asp_sub2,
    output logic [55:0] asp_sub3,

    // ACR request:
    output logic        acr_pending,
    input  logic        acr_ack
);

    localparam int ACC_TOP = 128 * AUDIO_CTS;
    localparam int ACC_W   = $clog2(ACC_TOP + AUDIO_N);
    localparam int CTS_W   = $clog2(AUDIO_CTS);

    localparam logic [9:0] H_TAKE  = 10'd0;
    localparam logic [9:0] H_BUILD = 10'd6;

    // IEC 60958 channel status, bit i is sent in frame i (0 .. 191);
    // bits 40 .. 191 are 0.
    localparam logic [39:0] CH_STATUS = {8'h02, 8'h02, 8'h00, 8'h00, 8'h04};

    // ------------------------------------------------------------------
    // Sample accumulator
    // ------------------------------------------------------------------

    logic [ACC_W-1:0] acc;
    logic             tick;       // one more sample due this clk
    logic [2:0]       due;        // samples due, not yet taken
    logic [2:0]       take;       // samples for this line's ASP

    assign tick = (acc + ACC_W'(AUDIO_N)) >= ACC_W'(ACC_TOP);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            acc <= '0;
        else if (tick)
            acc <= acc + ACC_W'(AUDIO_N) - ACC_W'(ACC_TOP);
        else
            acc <= acc + ACC_W'(AUDIO_N);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            due  <= '0;
            take <= '0;
        end else if (h_cnt == H_TAKE) begin
            take <= (due > 3'd4) ? 3'd4 : due;
            due  <= due - ((due > 3'd4) ? 3'd4 : due) + 3'(tick);
        end else begin
            due  <= due + 3'(tick);
        end
    end

    // ------------------------------------------------------------------
    // FIFO pops: sample i (i < take) at h = 1 + i, data one clk later
    // ------------------------------------------------------------------

    logic [1:0]  pop_idx;
    logic        pop_now;      // this clk pops (or would pop) sample pop_idx
    logic        got_valid;    // fifo_rd_data / silence belongs to got_idx
    logic        got_data;     // the pop succeeded (FIFO was not empty)
    logic [1:0]  got_idx;
    logic [31:0] sample [4];

    assign pop_now    = (h_cnt >= 10'd1) && (h_cnt <= 10'd4)
                     && (3'(h_cnt - 10'd1) < take);
    assign pop_idx    = 2'(h_cnt - 10'd1);
    assign fifo_rd_en = pop_now && !fifo_empty;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            got_valid <= 1'b0;
            got_data  <= 1'b0;
            got_idx   <= '0;
            for (int i = 0; i < 4; i++)
                sample[i] <= '0;
        end else begin
            got_valid <= pop_now;
            got_data  <= fifo_rd_en;
            got_idx   <= pop_idx;
            if (got_valid)
                sample[got_idx] <= got_data ? fifo_rd_data : 32'd0;
        end
    end

    // ------------------------------------------------------------------
    // ASP build
    // ------------------------------------------------------------------

    logic [7:0] frame;          // IEC 60958 frame index of the next sample

    function automatic logic [7:0] frame_add(input logic [7:0] f, input logic [2:0] n);
        logic [8:0] s;
        s = {1'b0, f} + {6'd0, n};
        if (s >= 9'd192)
            s = s - 9'd192;
        frame_add = s[7:0];
    endfunction

    function automatic logic [55:0] subpacket(input logic [31:0] w, input logic [7:0] f);
        logic [23:0] l;
        logic [23:0] r;
        logic        c;
        l = {w[15:0],  8'h00};
        r = {w[31:16], 8'h00};
        c = (f < 8'd40) ? CH_STATUS[f[5:0]] : 1'b0;
        //          P.r      C.r U.r   V.r   P.l      C.l U.l   V.l
        subpacket = {^{r, c}, c, 1'b0, 1'b0, ^{l, c}, c, 1'b0, 1'b0, r, l};
    endfunction

    logic [3:0]  present;
    logic [3:0]  b_flag;
    logic [55:0] sub_next [4];

    always_comb begin
        for (int i = 0; i < 4; i++) begin
            present[i]  = (3'(i) < take);
            b_flag[i]   = present[i] && (frame_add(frame, 3'(i)) == 8'd0);
            sub_next[i] = present[i] ? subpacket(sample[i], frame_add(frame, 3'(i))) : 56'd0;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            frame      <= '0;
            asp_header <= '0;
            asp_sub0   <= '0;
            asp_sub1   <= '0;
            asp_sub2   <= '0;
            asp_sub3   <= '0;
        end else if (h_cnt == H_BUILD) begin
            frame      <= frame_add(frame, take);
            asp_header <= (take == 3'd0) ? 24'd0
                        : {b_flag, 4'b0000, 4'b0000, present, 8'h02};
            asp_sub0   <= sub_next[0];
            asp_sub1   <= sub_next[1];
            asp_sub2   <= sub_next[2];
            asp_sub3   <= sub_next[3];
        end
    end

    // ------------------------------------------------------------------
    // ACR timer
    // ------------------------------------------------------------------

    logic [CTS_W-1:0] cts_cnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cts_cnt     <= '0;
            acr_pending <= 1'b0;
        end else begin
            if (cts_cnt == CTS_W'(AUDIO_CTS - 1))
                cts_cnt <= '0;
            else
                cts_cnt <= cts_cnt + CTS_W'(1);

            if (cts_cnt == CTS_W'(AUDIO_CTS - 1))
                acr_pending <= 1'b1;
            else if (acr_ack)
                acr_pending <= 1'b0;
        end
    end

endmodule
