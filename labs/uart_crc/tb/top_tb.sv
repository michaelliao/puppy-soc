`timescale 1ns/1ps

// Frame-check test: drive a 9-byte frame (cmd + 4 data + 4 CRC) on rx,
// expect the 00 / 01 reply on tx. Uses a small CLK/BAUD ratio so each
// frame fits in a manageable number of simulated cycles. The RTL itself
// uses the same ratio formula, so this proves the parameter math, the
// frame FSM and the CRC datapath end-to-end.
//
// The reference CRC below is the host-side model: the same byte loop the
// PC software runs (Python:
//   c = 0xFFFFFFFF
//   for b in data:
//     c ^= b << 24
//     for _ in range(8):
//       c = ((c << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if c & 0x80000000 \
//           else (c << 1) & 0xFFFFFFFF
// ).

module top_tb;

    localparam int CLK_HZ    = 1_000_000;
    localparam int BAUD      = 100_000;            // BIT_TICKS = 10
    localparam int BIT_TICKS = CLK_HZ / BAUD;
    localparam int TIMEOUT_TICKS = 2000;           // 2 ms at 1 MHz: short for the sim

    localparam int DATA_BYTES  = 4;
    localparam int CRC_BYTES   = 4;
    localparam int FRAME_BYTES = 1 + DATA_BYTES + CRC_BYTES;   // 9

    logic clk = 1'b0;
    always #500 clk = ~clk;                        // 1 us period -> 1 MHz

    logic rst_n = 1'b0;
    logic rx    = 1'b1;
    logic tx;

    top #(.CLK_FREQ_HZ(CLK_HZ), .BAUD_RATE(BAUD),
          .TIMEOUT_TICKS(TIMEOUT_TICKS)) dut (
        .clk  (clk),
        .rst_n(rst_n),
        .rx   (rx),
        .tx   (tx)
    );

    int errors = 0;

    task automatic drive_byte(input logic [7:0] b);
        rx = 1'b0;                                 // start
        repeat (BIT_TICKS) @(posedge clk);
        for (int i = 0; i < 8; i++) begin
            rx = b[i];
            repeat (BIT_TICKS) @(posedge clk);
        end
        rx = 1'b1;                                 // stop
        repeat (BIT_TICKS) @(posedge clk);
    endtask

    task automatic capture_byte(output logic [7:0] b);
        @(negedge tx);                             // start bit edge
        repeat (BIT_TICKS / 2) @(posedge clk);     // align to midpoint
        if (tx !== 1'b0) begin
            $error("capture: start bit not low");
            errors++;
        end
        for (int i = 0; i < 8; i++) begin
            repeat (BIT_TICKS) @(posedge clk);
            b[i] = tx;
        end
        repeat (BIT_TICKS) @(posedge clk);
        if (tx !== 1'b1) begin
            $error("capture: stop bit not high");
            errors++;
        end
    endtask

    // Reference CRC-32 (MPEG-2), one byte at a time. Same value the RTL's
    // crc.sv holds after feeding the same bytes, checked against the
    // standard catalog vector below (b"123456789" -> 0x0376E6E7).
    function automatic logic [31:0] crc32_byte(input logic [31:0] c,
                                                input logic [7:0]  b);
        logic [31:0] x;
        x = c ^ {b, 24'h0};
        for (int i = 0; i < 8; i++)
            x = x[31] ? ((x << 1) ^ 32'h04C11DB7) : (x << 1);
        return x;
    endfunction

    logic [7:0] frame [$];      // bytes as driven on rx
    logic [31:0] ref_crc;

    // Build the frame bytes: cmd + data, then the running CRC of those,
    // big-endian. Bad-bit injection happens on the byte list before
    // driving, so the CRC can be computed over the untampered bytes.
    task automatic build_frame(input logic [7:0] cmd, input logic [7:0] seed);
        frame = {};
        frame.push_back(cmd);
        for (int i = 0; i < DATA_BYTES; i++)
            frame.push_back(seed ^ 8'(i * 7));
        ref_crc = 32'hFFFFFFFF;
        for (int i = 0; i < frame.size(); i++)
            ref_crc = crc32_byte(ref_crc, frame[i]);
        for (int i = 3; i >= 0; i--)               // MSB first
            frame.push_back(ref_crc[i*8 +: 8]);
    endtask

    // Send the current frame list and check the reply.
    task automatic send_frame_expect(input string name, input logic [7:0] exp);
        logic [7:0] got;
        fork
            begin
                for (int i = 0; i < frame.size(); i++)
                    drive_byte(frame[i]);
            end
            capture_byte(got);
        join
        if (got !== exp) begin
            $error("FAIL %s: reply %02h, expected %02h", name, got, exp);
            errors++;
        end else begin
            $display("PASS %s: reply %02h", name, got);
        end
    endtask

    logic [7:0] got_reply;

    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(0, top_tb);

        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // Catalog self-check of the reference model: CRC-32/MPEG-2 of
        // b"123456789" (0x31..0x39) is 0x0376E6E7. This links the tb model
        // (and through it the RTL) to the host-side gen_test_seq.py /
        // zlib-verified implementation, so a convention drift like a byte
        // landing in the wrong 8 bits can never pass unnoticed again.
        begin
            logic [7:0]  vec [0:8];
            logic [31:0] c;
            for (int i = 0; i < 9; i++)
                vec[i] = 8'h31 + 8'(i);
            c = 32'hFFFFFFFF;
            for (int i = 0; i < 9; i++)
                c = crc32_byte(c, vec[i]);
            if (c !== 32'h0376E6E7) begin
                $error("FAIL reference model catalog vector: %h (expected 0376e6e7)", c);
                errors++;
            end else begin
                $display("PASS reference model catalog vector = 0376e6e7");
            end
        end

        // Good frames with different cmd / data patterns.
        build_frame(8'h02, 8'h5A);  send_frame_expect("good frame (cmd 02)",  8'h00);
        build_frame(8'h11, 8'h00);  send_frame_expect("good frame (zeros)",  8'h00);
        build_frame(8'h03, 8'hFF);  send_frame_expect("good frame (ff seed)", 8'h00);

        // Corrupted data byte 3, CRC still the untampered one.
        build_frame(8'h02, 8'hA5);
        frame[3] ^= 8'h01;
        send_frame_expect("corrupted data byte", 8'hFF);

        // Corrupted cmd byte -> 01 (the cmd is inside the CRC too).
        build_frame(8'h02, 8'hC3);
        frame[0] ^= 8'h80;
        send_frame_expect("corrupted cmd byte", 8'hFF);

        // Corrupted check byte (last CRC byte) -> 01.
        build_frame(8'h02, 8'h3C);
        frame[frame.size()-1] ^= 8'h10;
        send_frame_expect("corrupted crc byte", 8'hFF);

        // Two flipped bits in the data still fail (burst-noise shape).
        build_frame(8'h02, 8'h96);
        frame[2] ^= 8'h04;
        frame[3] ^= 8'h20;
        send_frame_expect("two-bit burst in data", 8'hFF);

        // Partial frame: the host stops after 2 of the 9 bytes (cmd and
        // one data byte); after the rx gap limit the reply must be FE (the
        // F* resend class; never FF here: no CRC bytes arrived to compare).
        build_frame(8'h02, 8'h77);
        fork
            begin
                for (int i = 0; i < 2; i++)
                    drive_byte(frame[i]);
            end
            capture_byte(got_reply);
        join
        if (got_reply !== 8'hFE) begin
            $error("FAIL partial frame timeout: reply %02h, expected fe", got_reply);
            errors++;
        end else begin
            $display("PASS partial frame timeout: reply fe");
        end

        // Partial frame in the CRC phase (8 bytes sent, 1 CRC byte missing).
        build_frame(8'h02, 8'h88);
        fork
            begin
                for (int i = 0; i < frame.size() - 1; i++)
                    drive_byte(frame[i]);
            end
            capture_byte(got_reply);
        join
        if (got_reply !== 8'hFE) begin
            $error("FAIL partial frame in CRC phase: reply %02h, expected fe", got_reply);
            errors++;
        end else begin
            $display("PASS partial frame in CRC phase: reply fe");
        end

        // Recovery: a good frame right after the timeouts replies 00.
        build_frame(8'h06, 8'h69);  send_frame_expect("good frame after timeouts", 8'h00);

        // Replay of a frame whose check bytes were computed on the host
        // (gen_uart_seq_with_crc.py, catalog-checked) rather than by the
        // tb model, so the two cannot be wrong the same way: reply 00.
        frame = {8'h07, 8'h9A, 8'hBE, 8'hA3, 8'h5A, 8'hEF, 8'hF7, 8'h68, 8'h63};
        send_frame_expect("host-verified frame replay", 8'h00);

        // Back-to-back streaming, the way the board was exercised on
        // 2026-12-19 09:01: ten frames driven with no gap (the host never
        // waits for the reply), all replies captured afterwards. Proves the
        // FSM frames and CRC-restarts correctly across frame boundaries
        // while replies are being transmitted mid-stream.
        begin
            logic [7:0] streamed [0:9][0:FRAME_BYTES-1];
            logic [7:0] replies [0:9];
            for (int f = 0; f < 10; f++) begin
                build_frame(8'h10 + 8'(f), 8'h20 + 8'(f));
                for (int i = 0; i < frame.size(); i++)
                    streamed[f][i] = frame[i];
            end
            fork
                begin : drive_all
                    for (int f = 0; f < 10; f++)
                        for (int i = 0; i < FRAME_BYTES; i++)
                            drive_byte(streamed[f][i]);
                end
                begin : capture_all
                    for (int f = 0; f < 10; f++)
                        capture_byte(replies[f]);
                end
            join
            for (int f = 0; f < 10; f++) begin
                if (replies[f] !== 8'h00) begin
                    $error("FAIL streamed frame %0d: reply %02h, expected 00",
                           f, replies[f]);
                    errors++;
                end
            end
            if (errors == 0)
                $display("PASS 10 back-to-back streamed frames: all reply 00");
        end

        build_frame(8'h05, 8'h42);  send_frame_expect("good frame final", 8'h00);

        if (errors == 0)
            $display("\nuart frame-check: ALL TESTS PASSED (14/14)");
        else
            $display("\nuart frame-check: %0d TESTS FAILED", errors);

        $finish;
    end

    // safety net so a hung FSM doesn't run forever
    // (14 sends + 10 streamed frames ~ 25 ms of simulated time)
    initial begin
        #100_000_000;
        $display("TIMEOUT");
        $finish;
    end

endmodule
