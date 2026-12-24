`timescale 1ns/1ps

// ram_buffer (simulated DDR) in behavioural mode. Verify:
//   - a burst returns BURST_LEN consecutive 32-bit words, the first one
//     READ_LATENCY cycles after rd_req, qualified by q_valid.
//   - rd_ready is low while a burst is being read out, and back-to-back
//     bursts stream with no gap between them.
//   - words written through the write port read back unchanged.
//
// INIT_FILE is overridden to "" so the model doesn't try to $readmemh a
// missing hex file; we drive the contents via the write port.

module ram_buffer_tb;

    localparam int LAT   = 10;
    localparam int BURST = 16;

    logic        clk = 1'b0;
    logic        rst_n;
    logic [9:0]  wraddress;
    logic [31:0] data;
    logic        wren;
    logic        rd_ready;
    logic        rd_req;
    logic [11:0] rd_addr;
    logic [31:0] q;
    logic        q_valid;
    int          errors = 0;

    ram_buffer #(.READ_LATENCY(LAT), .BURST_LEN(BURST), .INIT_FILE("")) dut (
        .data      (data),
        .wraddress (wraddress),
        .wrclock   (clk),
        .wren      (wren),
        .rdclock   (clk),
        .rst_n     (rst_n),
        .rd_ready  (rd_ready),
        .rd_req    (rd_req),
        .rd_addr   (rd_addr),
        .q         (q),
        .q_valid   (q_valid)
    );

    always #5 clk = ~clk;

    // Word at byte address a (4-byte aligned): unique per word.
    function automatic logic [31:0] word_at(input int a);
        return {16'hC0DE ^ 16'(a * 3), 16'(a)};
    endfunction

    task automatic expect_eq(input string name, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $error("FAIL %s: got=%h expected=%h", name, got, exp);
            errors++;
        end else begin
            $display("PASS %s = %h", name, got);
        end
    endtask

    // Issue bursts at the given addresses as fast as rd_ready allows, and
    // check every cycle of q_valid / q until all beats have arrived.
    task automatic run_bursts(input int n, input int base);
        int issued, beats, cycles, first_req_cycle, first_beat_cycle;
        issued = 0;
        beats  = 0;
        cycles = 0;
        first_beat_cycle = -1;
        while (beats < n * BURST && cycles < 1000) begin
            @(negedge clk);
            rd_req  = (issued < n) && rd_ready;
            rd_addr = 12'(base + issued * BURST * 4);
            if (rd_req) begin
                if (issued == 0) first_req_cycle = cycles;
                issued++;
            end
            @(posedge clk); #1;
            cycles++;
            if (q_valid) begin
                if (first_beat_cycle < 0) first_beat_cycle = cycles;
                if (q !== word_at(base + beats * 4)) begin
                    $error("FAIL beat %0d: q=%h expected=%h", beats, q, word_at(base + beats * 4));
                    errors++;
                end
                beats++;
            end else if (beats > 0 && beats < n * BURST) begin
                $error("FAIL gap in q_valid after beat %0d", beats);
                errors++;
            end
        end
        @(negedge clk);
        rd_req = 1'b0;
        expect_eq("beats received", beats, n * BURST);
        expect_eq("first beat latency", first_beat_cycle - first_req_cycle, LAT);
    endtask

    initial begin
        $dumpfile("ram_buffer_tb.vcd");
        $dumpvars(0, ram_buffer_tb);

        rst_n     = 1'b0;
        wren      = 1'b0;
        rd_req    = 1'b0;
        rd_addr   = '0;
        wraddress = '0;
        data      = '0;
        repeat (2) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;

        // Fill the whole 4 KB through the word write port.
        for (int w = 0; w < 1024; w++) begin
            @(negedge clk);
            wraddress = 10'(w);
            data      = word_at(w * 4);
            wren      = 1'b1;
        end
        @(negedge clk);
        wren = 1'b0;

        expect_eq("rd_ready when idle", rd_ready, 1'b1);

        // Single burst; rd_ready drops for the remaining beats.
        @(negedge clk);
        rd_req  = 1'b1;
        rd_addr = 12'h040;
        @(posedge clk); #1;
        rd_req  = 1'b0;
        expect_eq("rd_ready low during burst", rd_ready, 1'b0);
        repeat (BURST - 2) @(posedge clk);
        #1;
        expect_eq("rd_ready still low on last beat", rd_ready, 1'b0);
        @(posedge clk); #1;
        expect_eq("rd_ready back after BURST_LEN cycles", rd_ready, 1'b1);
        repeat (LAT + BURST) @(posedge clk);

        // Burst data and latency.
        run_bursts(1, 'h080);

        // Back-to-back bursts, including the last 64 bytes of the page.
        run_bursts(4, 'hF00);

        if (errors == 0) $display("\nram_buffer: ALL TESTS PASSED");
        else             $display("\nram_buffer: %0d TESTS FAILED", errors);
        $finish;
    end

endmodule
