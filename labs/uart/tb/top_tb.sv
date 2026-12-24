`timescale 1ns/1ps

// Echo test: drive bytes on rx, expect the same bytes on tx. Uses a small
// CLK/BAUD ratio so each frame fits in a manageable number of simulated
// cycles. The RTL itself uses the same ratio formula, so this proves the
// parameter math and FSMs end-to-end.

module top_tb;

    localparam int CLK_HZ    = 1_000_000;
    localparam int BAUD      = 100_000;            // BIT_TICKS = 10
    localparam int BIT_TICKS = CLK_HZ / BAUD;

    logic clk = 1'b0;
    always #500 clk = ~clk;                        // 1 us period -> 1 MHz

    logic rst_n = 1'b0;
    logic rx    = 1'b1;
    logic tx;

    top #(.CLK_FREQ_HZ(CLK_HZ), .BAUD_RATE(BAUD)) dut (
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

    // One byte in, the same byte out.
    task automatic check(input logic [7:0] b);
        logic [7:0] got;
        fork
            drive_byte(b);
            capture_byte(got);
        join
        if (got !== b) begin
            $error("FAIL: sent %02h, got %02h (expected the same byte back)", b, got);
            errors++;
        end else begin
            $display("PASS: %02h -> %02h", b, got);
        end
    endtask

    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(0, top_tb);

        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // Single bytes: corners and alternating patterns.
        check(8'h00);
        check(8'hFF);
        check(8'h55);
        check(8'hAA);
        check(8'h80);
        check(8'h7F);
        check(8'h01);
        check(8'hFE);

        // "hello" sent back to back comes back as "hello", in order.
        begin
            logic [39:0] text;
            logic [7:0]  msg [0:4];
            logic [7:0]  got [0:4];
            int          bad;
            text = "hello";
            for (int i = 0; i < 5; i++) begin
                msg[i] = text[39:32];               // leftmost character first
                text   = text << 8;
            end
            fork
                begin : drive_text
                    for (int i = 0; i < 5; i++) drive_byte(msg[i]);
                end
                begin : capture_text
                    for (int i = 0; i < 5; i++) capture_byte(got[i]);
                end
            join
            bad = 0;
            for (int i = 0; i < 5; i++)
                if (got[i] !== msg[i]) bad++;
            if (bad != 0) begin
                $error("FAIL: sent hello, got %02h %02h %02h %02h %02h",
                       got[0], got[1], got[2], got[3], got[4]);
                errors++;
            end else begin
                $display("PASS: hello -> hello (%02h %02h %02h %02h %02h)",
                         got[0], got[1], got[2], got[3], got[4]);
            end
        end

        // The stream keeps flowing after the burst.
        check(8'hA5);
        check(8'h5A);

        if (errors == 0)
            $display("\nuart echo: ALL TESTS PASSED (11/11)");
        else
            $display("\nuart echo: %0d TESTS FAILED", errors);

        $finish;
    end

    // safety net so a hung FSM doesn't run forever
    initial begin
        #5_000_000;
        $display("TIMEOUT");
        $finish;
    end

endmodule
