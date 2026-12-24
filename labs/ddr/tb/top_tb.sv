// Testbench for the UART <-> DDR3 bridge.
//
// The DDR3 IP is replaced by the behavioural model in gowin_ddr_models.svh
// (the vendor netlist does not simulate under Icarus); the PLL models in
// rtl/ddr/ddr_pll.sv are already simulation-safe. The DDR model mimics the
// IP's user interface at clk_ratio = 1:4: 128-bit beats, cmd+wr_data in
// the same cycle, reads returned in order after a fixed latency, and
// randomly de-asserted cmd_ready / wr_data_rdy to exercise back-pressure.
//
// UART runs much faster than on hardware (BAUD_RATE = CLK/20) and the
// timeout is shortened, so the whole run takes a few ms of sim time.
// No `timescale: the RTL has none, so all delays here are in the default
// unit, read as ns (#5 half-period = 100 MHz).

`include "gowin_ddr_models.svh"

module top_tb;

    localparam int CLK_FREQ_HZ   = 100_000_000;
    localparam int BIT_TICKS     = 20;
    localparam int BAUD_RATE     = CLK_FREQ_HZ / BIT_TICKS;
    localparam int TIMEOUT_TICKS = 4000;          // 20 byte-times
    localparam real BIT_NS       = 10.0 * BIT_TICKS;

    logic sys_clk = 1'b0;
    logic rst_n   = 1'b0;
    logic rx      = 1'b1;
    logic tx;
    logic led_2, led_1, led_0;

    wire [15:0] dq;
    wire [1:0]  dqs_p, dqs_n;

    always #10 sys_clk = ~sys_clk;   // 50 MHz

    top #(
        .CLK_FREQ_HZ  (CLK_FREQ_HZ),
        .BAUD_RATE    (BAUD_RATE),
        .TIMEOUT_TICKS(TIMEOUT_TICKS)
    ) dut (
        .sys_clk      (sys_clk),
        .rst_n        (rst_n),
        .rx           (rx),
        .tx           (tx),
        .led_2        (led_2),
        .led_1        (led_1),
        .led_0        (led_0),
        .O_ddr_addr   (),
        .O_ddr_ba     (),
        .O_ddr_cs_n   (),
        .O_ddr_ras_n  (),
        .O_ddr_cas_n  (),
        .O_ddr_we_n   (),
        .O_ddr_clk_p  (),
        .O_ddr_clk_n  (),
        .O_ddr_cke    (),
        .O_ddr_odt    (),
        .O_ddr_reset_n(),
        .O_ddr_dqm    (),
        .IO_ddr_dq    (dq),
        .IO_ddr_dqs_p (dqs_p),
        .IO_ddr_dqs_n (dqs_n)
    );

    // --- host -> DUT ---
    task automatic send_byte(input logic [7:0] b);
        rx = 1'b0;
        #(BIT_NS);
        for (int i = 0; i < 8; i++) begin
            rx = b[i];
            #(BIT_NS);
        end
        rx = 1'b1;
        #(BIT_NS);
    endtask

    task automatic send_addr(input logic [31:0] a);
        for (int i = 3; i >= 0; i--) send_byte(a[i*8 +: 8]);
    endtask

    // --- reference CRC-32 (MPEG-2), as the host runs it ---
    //
    // Same value rtl/crc.sv holds after the same bytes; catalog-checked
    // (b"123456789" -> 0x0376E6E7, asserted in the main initial block).
    function automatic logic [31:0] crc32_byte(input logic [31:0] c,
                                                input logic [7:0]  b);
        logic [31:0] x;
        x = c ^ {b, 24'h0};
        for (int i = 0; i < 8; i++)
            x = x[31] ? ((x << 1) ^ 32'h04C11DB7) : (x << 1);
        return x;
    endfunction

    logic [31:0] crc_state;

    // 64-byte payload shared by the command builders below, filled by
    // fill_blk. Declared before the tasks that index it.
    logic [7:0] blk [0:63];

    // Reset the reference CRC; feed bytes; send the 4 check bytes.
    task automatic crc_start();
        crc_state = 32'hFFFFFFFF;
    endtask

    // Addressed commands with their CRC trailer, as gen_test_ddr.py
    // frames them (address bytes MSB first, then 4 big-endian check
    // bytes). crc_feed runs on the local copy so the literal part-select
    // works on a variable, not a constant (Icarus rejects the latter).
    task automatic send_read_cmd(input logic [31:0] a);
        logic [7:0] b;
        crc_start();
        send_byte(8'h01);   crc_feed(8'h01);
        for (int i = 3; i >= 0; i--) begin
            b = a[i*8 +: 8];
            send_byte(b);   crc_feed(b);
        end
        send_crc();
    endtask

    task automatic send_write_cmd(input logic [31:0] a);
        logic [7:0] b;
        crc_start();
        send_byte(8'h02);   crc_feed(8'h02);
        for (int i = 3; i >= 0; i--) begin
            b = a[i*8 +: 8];
            send_byte(b);   crc_feed(b);
        end
        for (int i = 0; i < 64; i++) begin
            send_byte(blk[i]);   crc_feed(blk[i]);
        end
        send_crc();
    endtask

    // Like send_write_cmd, but the check bytes go out XORed with flaw:
    // a burst-noise shape, the data reaching the FPGA bit-perfect but the
    // CRC not matching it.
    task automatic send_write_cmd_wrong_crc(input logic [31:0] a,
                                            input logic [31:0] flaw);
        logic [7:0] b;
        crc_start();
        send_byte(8'h02);   crc_feed(8'h02);
        for (int i = 3; i >= 0; i--) begin
            b = a[i*8 +: 8];
            send_byte(b);   crc_feed(b);
        end
        for (int i = 0; i < 64; i++) begin
            send_byte(blk[i]);   crc_feed(blk[i]);
        end
        crc_state ^= flaw;
        send_crc();
    endtask

    task automatic crc_feed(input logic [7:0] b);
        crc_state = crc32_byte(crc_state, b);
    endtask

    task automatic send_crc();
        for (int i = 3; i >= 0; i--) send_byte(crc_state[i*8 +: 8]);
    endtask

    // --- DUT -> host: free-running receiver into rx_log ---
    logic [7:0] rx_log [0:4095];
    int         rx_cnt = 0;

    initial begin : uart_monitor
        logic [7:0] b;
        forever begin
            @(negedge tx);
            #(BIT_NS * 1.5);
            for (int i = 0; i < 8; i++) begin
                b[i] = tx;
                #(BIT_NS);
            end
            if (tx !== 1'b1) $display("ERROR: framing error on tx");
            rx_log[rx_cnt] = b;
            rx_cnt = rx_cnt + 1;
        end
    end

    int errors = 0;
    int rd_ptr = 0;
    int pbad;
    localparam logic [127:0] INIT_MSG = {"INIT R=01 L=00", 8'h0D, 8'h0A};

    // Wait for n response bytes (or give up), return them via rx_log[rd_ptr..].
    // (Polled rather than fork/join_any + disable, which crashes vvp inside
    // an automatic task.)
    task automatic wait_resp(input int n);
        int budget;
        budget = int'((BIT_NS * 10 * (n + 2) + 10.0 * TIMEOUT_TICKS * 2) / 10.0);
        while (rx_cnt < rd_ptr + n && budget > 0) begin
            #10;
            budget--;
        end
        if (rx_cnt < rd_ptr + n) begin
            $display("ERROR: timed out waiting for %0d response bytes (got %0d)",
                     n, rx_cnt - rd_ptr);
            errors++;
        end
        // Let any unexpected trailing byte arrive so it's caught below.
        #(BIT_NS * 12);
    endtask

    task automatic expect_status(input string name, input logic [7:0] exp);
        wait_resp(1);
        if (rx_cnt != rd_ptr + 1 || rx_log[rd_ptr] !== exp) begin
            $display("FAIL %s: expected [%02h], got %0d byte(s), first %02h",
                     name, exp, rx_cnt - rd_ptr, rx_log[rd_ptr]);
            errors++;
        end else begin
            $display("PASS %s", name);
        end
        rd_ptr = rx_cnt;
    endtask

    task automatic fill_blk(input logic [7:0] seed);
        for (int i = 0; i < 64; i++) blk[i] = seed ^ 8'(i * 7);
    endtask

    task automatic do_write(input string name, input logic [31:0] a, input logic [7:0] exp);
        crc_start();
        send_byte(8'h02);   crc_feed(8'h02);
        for (int i = 3; i >= 0; i--) begin
            send_byte(a[i*8 +: 8]);   crc_feed(a[i*8 +: 8]);
        end
        for (int i = 0; i < 64; i++) begin
            send_byte(blk[i]);        crc_feed(blk[i]);
        end
        send_crc();
        expect_status(name, exp);
    endtask

    task automatic do_read_ok(input string name, input logic [31:0] a);
        int bad;
        crc_start();
        send_byte(8'h01);   crc_feed(8'h01);
        for (int i = 3; i >= 0; i--) begin
            send_byte(a[i*8 +: 8]);   crc_feed(a[i*8 +: 8]);
        end
        send_crc();
        wait_resp(65);
        bad = 0;
        if (rx_cnt != rd_ptr + 65 || rx_log[rd_ptr] !== 8'h00) begin
            bad = 1;
        end else begin
            for (int i = 0; i < 64; i++)
                if (rx_log[rd_ptr + 1 + i] !== blk[i]) begin
                    if (bad < 4)
                        $display("  byte %0d: expected %02h got %02h",
                                 i, blk[i], rx_log[rd_ptr + 1 + i]);
                    bad++;
                end
        end
        if (bad) begin
            $display("FAIL %s: %0d bytes received, status %02h, %0d mismatches",
                     name, rx_cnt - rd_ptr, rx_log[rd_ptr], bad);
            errors++;
        end else begin
            $display("PASS %s", name);
        end
        rd_ptr = rx_cnt;
    endtask

    task automatic do_read_err(input string name, input logic [31:0] a);
        crc_start();
        send_byte(8'h01);   crc_feed(8'h01);
        for (int i = 3; i >= 0; i--) begin
            send_byte(a[i*8 +: 8]);   crc_feed(a[i*8 +: 8]);
        end
        send_crc();
        expect_status(name, 8'h01);
    endtask

    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(1, top_tb);
        $dumpvars(1, dut);

        // Catalog self-check of the reference CRC: b"123456789" ->
        // 0x0376E6E7 (CRC-32/MPEG-2), same anchor as gen_test_ddr.py.
        begin
            logic [31:0] c;
            c = 32'hFFFFFFFF;
            for (int i = 0; i < 9; i++)
                c = crc32_byte(c, 8'h31 + 8'(i));
            if (c !== 32'h0376E6E7) begin
                $display("FAIL reference CRC catalog vector: %h", c);
                errors++;
            end else begin
                $display("PASS reference CRC catalog vector = 0376e6e7");
            end
        end

        #100 rst_n = 1'b1;
        wait (dut.user_rst_n === 1'b1);
        repeat (10) @(posedge dut.clk);

        // "INIT R=01 L=00\r\n" comes out of reset (R=01: rst_n starts low in
        // this bench); a read sent during calibration is held
        // until after "READY". The DDR model's memory is initialised to
        // DEADBEEF.
        wait_resp(16);
        pbad = (rx_cnt != 16);
        for (int i = 0; i < 16; i++)
            if (rx_log[i] !== 8'(INIT_MSG >> (8 * (15 - i)))) pbad = 1;
        if (pbad) begin
            $display("FAIL: expected only the INIT banner before calibration, got %0d byte(s)", rx_cnt);
            errors++;
        end else begin
            $display("PASS INIT banner before calibration");
        end
        rd_ptr = 16;
        // Read command queued during calibration (CRC over the 5 bytes).
        send_read_cmd(32'h0000_0040);
        if (dut.init_calib_complete !== 1'b0) begin
            $display("FAIL: bench timing: calibration finished before the queued read");
            errors++;
        end
        if (led_2 !== 1'b0) begin
            $display("FAIL: led_2 on before calibration");
            errors++;
        end
        wait_resp(5 + 65);
        pbad = (rx_cnt != 86) || (rx_log[21] !== 8'h00);
        if ({rx_log[16], rx_log[17], rx_log[18], rx_log[19], rx_log[20]} !== "READY") pbad = 1;
        // The DDR model powers up with random contents; compare against the
        // model's own memory, same indexing as ddr_ctrl_tb's model_block:
        // burst j of byte address a is mem[{a[15:6], 2'(j)}] — for block
        // 0x40 that is mem[4 + j] (IP word address 0x40>>1 = 0x20, model
        // index 0x20>>3 = 4). Byte i%16 of the beat, LSB = lowest address.
        for (int i = 0; i < 64; i++)
            if (rx_log[22 + i] !==
                dut.u_ddr_ctrl.u_ddr3.mem[4 + i / 16][(i % 16)*8 +: 8])
                pbad = 1;
        if (pbad) begin
            $display("FAIL READY banner + queued read: got %0d bytes: %s ...",
                     rx_cnt - 16, {rx_log[16], rx_log[17], rx_log[18], rx_log[19], rx_log[20]});
            $write("  reply dump (from rx_log[16]):");
            for (int i = 0; i < rx_cnt - 16; i++) $write(" %02h", rx_log[16 + i]);
            $write("\n  model 0x40:");
            for (int i = 0; i < 16; i++) $write(" %02h",
                dut.u_ddr_ctrl.u_ddr3.mem[4][i*8 +: 8]);
            $write("\n");
            errors++;
        end else begin
            $display("PASS READY banner + queued read");
        end
        if (led_2 !== 1'b1) begin
            $display("FAIL: led_2 off after calibration");
            errors++;
        end else begin
            $display("PASS led_2 on after calibration");
        end
        rd_ptr = rx_cnt;

        fill_blk(8'h11);
        do_write  ("write 0x40",      32'h0000_0040, 8'h00);
        do_read_ok("read  0x40",      32'h0000_0040);

        fill_blk(8'hA5);
        do_write  ("write 0x0000FFC0", 32'h0000_FFC0, 8'h00);
        do_read_ok("read  0x0000FFC0", 32'h0000_FFC0);

        fill_blk(8'h11);
        do_read_ok("read  0x40 again (not clobbered)", 32'h0000_0040);

        // Invalid addresses.
        do_read_err("read misaligned 0x41",      32'h0000_0041);
        do_read_err("read misaligned 0x60",      32'h0000_0060);
        do_read_err("read out of range",          32'h1000_0000);
        fill_blk(8'h5A);
        do_write   ("write misaligned 0x20",     32'h0000_0020, 8'h01);
        // The stream must still be in sync after the rejected write.
        fill_blk(8'h11);
        do_read_ok ("read after rejected write", 32'h0000_0040);

        // Unknown opcode followed by junk: flushed, one error byte, resync.
        send_byte(8'h55);
        for (int i = 0; i < 10; i++) send_byte(8'h01);
        expect_status("unknown opcode", 8'h01);
        do_read_ok("read after unknown opcode", 32'h0000_0040);

        // CRC mismatch on a write: correct command+data, then 4 wrong
        // check bytes, so the data never reaches DDR and the reply is FF
        // (resend class).
        fill_blk(8'h3C);
        send_write_cmd_wrong_crc(32'h0000_0040, 32'h0000_0001);
        expect_status("write with corrupted CRC", 8'hFF);
        fill_blk(8'h11);
        do_read_ok("DDR untouched by CRC-failed write", 32'h0000_0040);

        // CRC mismatch on a read command: correct 5 command bytes, then
        // 4 wrong check bytes.
        begin
            logic [31:0] a;
            logic [7:0]  b;
            a = 32'h0000_0040;
            crc_start();
            send_byte(8'h01);   crc_feed(8'h01);
            for (int i = 3; i >= 0; i--) begin
                b = a[i*8 +: 8];
                send_byte(b);   crc_feed(b);
            end
            crc_state ^= 32'h0000_0001;   // send wrong check bytes
            send_crc();
        end
        expect_status("read with corrupted CRC", 8'hFF);

        // Host stops mid-command.
        send_byte(8'h01);
        send_byte(8'h00);
        send_byte(8'h00);
        expect_status("partial command timeout", 8'hFE);
        send_byte(8'h02);
        send_addr(32'h0000_0080);
        for (int i = 0; i < 10; i++) send_byte(8'hEE);
        expect_status("partial write timeout", 8'hFE);
        do_read_ok("read after partial commands", 32'h0000_0040);

        // Back-to-back commands without waiting for the write's response:
        // expect 00 (write) then 00 + 64 bytes (read).
        fill_blk(8'hC3);
        send_write_cmd(32'h0000_0100);
        send_read_cmd (32'h0000_0100);
        wait_resp(66);
        begin
            pbad = 0;
            if (rx_cnt != rd_ptr + 66 || rx_log[rd_ptr] !== 8'h00 || rx_log[rd_ptr + 1] !== 8'h00)
                pbad = 1;
            else
                for (int i = 0; i < 64; i++)
                    if (rx_log[rd_ptr + 2 + i] !== blk[i]) pbad++;
            if (pbad) begin
                $display("FAIL pipelined write+read: %0d bytes, %0d mismatches",
                         rx_cnt - rd_ptr, pbad);
                errors++;
            end else begin
                $display("PASS pipelined write+read");
            end
            rd_ptr = rx_cnt;
        end

        $display("DDR model: %0d write bursts, %0d read bursts",
                 dut.u_ddr_ctrl.u_ddr3.n_wr, dut.u_ddr_ctrl.u_ddr3.n_rd);
        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("%0d TEST(S) FAILED", errors);
        $finish;
    end

endmodule
