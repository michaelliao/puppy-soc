`timescale 1ns/1ps

// Unit test for ddr_ctrl's 64-byte block port, against the behavioural
// DDR3 IP model (random cmd_ready / wr_data_rdy back-pressure):
//   - ddr_ready stays low until calibration completes,
//   - a read of untouched memory returns the model's contents,
//   - write + read back of several blocks, incl. adjacent ones and the
//     last block of the model, with the low 6 address bits ignored,
//   - a read returns exactly 16 consecutive rd_valid beats, little endian,
//   - ddr_ready is low while a command runs.
//
// Run: cd hdmi_text_ddr; ..\Make.ps1 -TB ddr_ctrl_tb

`include "gowin_ddr_models.svh"

module ddr_ctrl_tb;

    logic         sys_clk = 1'b0;
    logic         rst_n   = 1'b0;
    logic         clk;
    logic         ddr_rst_n;
    logic         ddr_ready;
    logic [31:0]  addr    = '0;
    logic         rd_req  = 1'b0;
    logic [31:0]  rd_data;
    logic         rd_valid;
    logic         wr_req  = 1'b0;
    logic [511:0] wr_data = '0;
    wire  [15:0]  dq;
    wire  [1:0]   dqs_p, dqs_n;
    int           errors  = 0;

    always #10 sys_clk = ~sys_clk;   // 50 MHz

    ddr_ctrl dut (
        .sys_clk      (sys_clk),
        .rst_n        (rst_n),
        .ddr_rw_clk   (clk),
        .ddr_rst_n    (ddr_rst_n),
        .ddr_ready    (ddr_ready),
        .addr         (addr),
        .rd_req       (rd_req),
        .rd_data      (rd_data),
        .rd_valid     (rd_valid),
        .wr_req       (wr_req),
        .wr_data      (wr_data),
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

    task automatic check(input string name, input logic ok);
        if (!ok) begin
            $error("FAIL %s", name);
            errors++;
        end else begin
            $display("PASS %s", name);
        end
    endtask

    // Expected 64 bytes at a (64-byte aligned) byte address, from the model.
    function automatic logic [511:0] model_block(input logic [31:0] a);
        logic [511:0] b;
        for (int i = 0; i < 4; i++)
            b[i*128 +: 128] = dut.u_ddr3.mem[{a[15:6], 2'(i)}];
        return b;
    endfunction

    task automatic do_write(input logic [31:0] a, input logic [511:0] d);
        wait_ready();
        addr    = a;
        wr_data = d;
        wr_req  = 1'b1;
        @(posedge clk); #1;
        wr_req  = 1'b0;
        wr_data = 'x;
        addr    = 'x;
        if (ddr_ready) begin
            $error("FAIL ddr_ready still high after wr_req");
            errors++;
        end
        wait_ready();
    endtask

    // Wait for ddr_ready, sampling #1 after each clock edge (after the
    // design's nonblocking updates).
    task automatic wait_ready();
        while (!ddr_ready) begin
            @(posedge clk); #1;
        end
    endtask

    // Read one block; checks that the 16 beats are consecutive.
    task automatic do_read(input logic [31:0] a, output logic [511:0] d);
        int gaps;
        wait_ready();
        addr   = a;
        rd_req = 1'b1;
        @(posedge clk); #1;
        rd_req = 1'b0;
        addr   = 'x;
        while (!rd_valid) begin
            @(posedge clk); #1;
        end
        gaps = 0;
        for (int beat = 0; beat < 16; beat++) begin
            if (!rd_valid) gaps++;
            d[beat*32 +: 32] = rd_data;
            @(posedge clk); #1;
        end
        if (gaps != 0 || rd_valid) begin
            $error("FAIL read %h: beats not 16 consecutive cycles", a);
            errors++;
        end
    endtask

    function automatic logic [511:0] rand_block();
        logic [511:0] b;
        for (int i = 0; i < 16; i++) b[i*32 +: 32] = $urandom;
        return b;
    endfunction

    logic [511:0] got, exp0, exp1, exp2;

    initial begin
        $dumpfile("ddr_ctrl_tb.vcd");
        $dumpvars(1, ddr_ctrl_tb);
        $dumpvars(1, dut);

        #100 rst_n = 1'b1;
        wait (ddr_rst_n === 1'b1);
        repeat (10) @(posedge clk); #1;
        check("ddr_ready low before calibration", ddr_ready === 1'b0);
        wait (ddr_ready === 1'b1);

        // Untouched memory reads back as the model's power-up contents.
        exp0 = model_block(32'h0000_1000);
        do_read(32'h0000_1000, got);
        check("read untouched block", got === exp0);
        check("little endian beat 0", got[31:0] === exp0[31:0]);

        exp0 = rand_block();
        exp1 = rand_block();
        exp2 = rand_block();
        do_write(32'h0000_0040, exp0);
        do_write(32'h0000_0080, exp1);
        do_write(32'h0000_FFC0, exp2);
        check("write lands in model 0x40",   model_block(32'h0000_0040) === exp0);
        check("write lands in model 0x80",   model_block(32'h0000_0080) === exp1);
        check("write lands in model 0xFFC0", model_block(32'h0000_FFC0) === exp2);

        do_read(32'h0000_0040, got);
        check("read back 0x40", got === exp0);
        do_read(32'h0000_0080, got);
        check("read back 0x80 (adjacent block intact)", got === exp1);
        do_read(32'h0000_FFC0, got);
        check("read back 0xFFC0", got === exp2);
        do_read(32'h0000_007F, got);   // low 6 bits ignored -> 0x40
        check("unaligned address reads its 64-byte block", got === exp0);

        // Write then immediately read the same block.
        exp0 = rand_block();
        do_write(32'h0000_0040, exp0);
        do_read(32'h0000_0040, got);
        check("read right after write", got === exp0);

        $display("INFO DDR model: %0d write bursts, %0d read bursts",
                 dut.u_ddr3.n_wr, dut.u_ddr3.n_rd);
        check("burst count: 4 writes x 4", dut.u_ddr3.n_wr == 16);
        check("burst count: 6 reads x 4",  dut.u_ddr3.n_rd == 24);

        if (errors == 0) $display("\nddr_ctrl: ALL TESTS PASSED");
        else             $display("\nddr_ctrl: %0d TESTS FAILED", errors);
        $finish;
    end

    initial begin
        #2_000_000;
        $error("FAIL: testbench timed out");
        $finish;
    end

endmodule
