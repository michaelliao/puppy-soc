`timescale 1ns/1ps

// ====================================================================
//  top_tb — end-to-end testbench for the sdcard design.
//
//  Part 1: drives sdcard_ctrl directly (with the SD-card model) and
//          exercises BOTH a 512-byte write and a 512-byte read through
//          its 32-bit data port.
//
//  Part 2: drives the whole `top` over the UART:
//            - "READY" greeting after SD init, then the card size as
//              4 bytes (block count, big-endian)
//            - write command (0x02 + addr + 512 bytes) -> "WROK"
//            - read  command (0x01 + addr) -> 512 bytes back
//            - unknown command -> "BADCMD"
//
//  Run (from the sdcard/ directory):
//    ..\Make.ps1
//
//  sd_card_model.sv is pulled in by the include below (it lives in tb/,
//  so it is not part of the rtl/*.sv glob).
// ====================================================================

`include "sd_card_model.sv"

module top_tb;

    integer errors = 0;
    integer i, w, k;
    logic [31:0] rdword;
    logic [7:0]  rxbyte;

    // card capacity used by both SD-card models; the greeting and the
    // ctrl's `blocks` output must match it exactly
    localparam logic [31:0] CARD_BLOCKS = 32'h07E0_0000;

    // patterns written/read back
    function [7:0] pat_a(input integer idx); pat_a = idx*5 + 8'h03; endfunction
    function [7:0] pat_b(input integer idx); pat_b = idx*3 + 8'h47; endfunction
    function [7:0] pat_c(input integer idx); pat_c = idx*7 + 8'h91; endfunction

    task check8(input string tag, input integer idx,
                input [7:0] got, input [7:0] exp);
        begin
            if (got !== exp) begin
                $error("%s: byte %0d mismatch  got=%02h  expected=%02h",
                       tag, idx, got, exp);
                errors = errors + 1;
            end
        end
    endtask

    // ================================================================
    //  Part 1 — direct sdcard_ctrl write + read
    // ================================================================
    logic clk100 = 1'b0;
    always #5 clk100 = ~clk100;          // 100 MHz

    logic        rst1_n;
    logic        sd1_req, sd1_wr;
    logic [31:0] sd1_block;
    logic        sd1_busy, sd1_ready, sd1_done, sd1_error;

    logic        d1_we;
    logic [6:0]  d1_addr;
    logic [31:0] d1_wdata, d1_rdata;

    logic        sd1_clk, sd1_cs_n, sd1_mosi, sd1_miso;

    sdcard_ctrl #(.POWER_WAIT_CYC(64)) u_sd1 (
        .clk        (clk100),
        .rst_n      (rst1_n),
        .req        (sd1_req),
        .wr         (sd1_wr),
        .addr       (sd1_block),
        .busy       (sd1_busy),
        .ready      (sd1_ready),
        .done       (sd1_done),
        .error      (sd1_error),
        .data_we    (d1_we),
        .data_addr  (d1_addr),
        .data_wdata (d1_wdata),
        .data_rdata (d1_rdata),
        .sd_clk     (sd1_clk),
        .sd_cs_n    (sd1_cs_n),
        .sd_mosi    (sd1_mosi),
        .sd_miso    (sd1_miso)
    );

    sd_card_model #(.CAPACITY_BLOCKS(CARD_BLOCKS)) u_card1 (
        .sd_clk (sd1_clk), .sd_cs_n(sd1_cs_n),
        .sd_mosi(sd1_mosi), .sd_miso(sd1_miso)
    );

    // ---- data port helpers (byte-little-endian within a word) ----
    task data_write(input [6:0] wa, input [31:0] data);
        begin
            @(posedge clk100);
            d1_we    <= 1'b1;
            d1_addr  <= wa;
            d1_wdata <= data;
            @(posedge clk100);
            d1_we    <= 1'b0;
        end
    endtask

    task data_read(input [6:0] wa, output [31:0] data);
        begin
            @(posedge clk100);
            d1_we   <= 1'b0;
            d1_addr <= wa;
            @(posedge clk100);          // address presented
            @(posedge clk100);          // data_rdata valid
            data = d1_rdata;
        end
    endtask

    // ---- issue one transfer and wait for the done pulse ----
    task sd1_transfer(input wr_bit, input [31:0] blk);
        begin
            @(posedge clk100);
            sd1_wr    <= wr_bit;
            sd1_block <= blk;
            sd1_req   <= 1'b1;
            @(posedge clk100);
            sd1_req   <= 1'b0;
            @(posedge clk100);
            while (!sd1_done) @(posedge clk100);
            if (sd1_error) begin
                $error("Part1: transfer error (wr=%0d blk=%0d)", wr_bit, blk);
                errors = errors + 1;
            end
        end
    endtask

    // ================================================================
    //  Part 2 — full `top` over the UART
    // ================================================================
    logic sys_clk = 1'b0;
    always #10 sys_clk = ~sys_clk;       // 50 MHz crystal (cosmetic)

    logic rst2_n = 1'b0;
    logic uart_rxd = 1'b1;
    logic uart_txd;
    logic sd2_clk, sd2_cs_n, sd2_mosi, sd2_miso;

    // speed up simulation — a faster UART and a short power-up wait.
    top #(
        .BAUD_RATE         (2_000_000),
        .SD_POWER_WAIT_CYC (64)
    ) u_top (
        .sys_clk (sys_clk),
        .rst_n   (rst2_n),
        .uart_rx (uart_rxd),
        .uart_tx (uart_txd),
        .sd_clk  (sd2_clk),
        .sd_cs_n (sd2_cs_n),
        .sd_mosi (sd2_mosi),
        .sd_miso (sd2_miso),
        .sd_data1(),
        .sd_data2()
    );

    sd_card_model #(.CAPACITY_BLOCKS(CARD_BLOCKS)) u_card2 (
        .sd_clk (sd2_clk), .sd_cs_n(sd2_cs_n),
        .sd_mosi(sd2_mosi), .sd_miso(sd2_miso)
    );

    localparam real BIT_NS = 500.0;      // 100 MHz / 2 MBd = 50 clk = 500 ns

    task uart_send(input [7:0] b);
        integer k;
        begin
            uart_rxd = 1'b0;                       // start bit
            #(BIT_NS);
            for (k = 0; k < 8; k = k + 1) begin    // 8 data bits, LSB first
                uart_rxd = b[k];
                #(BIT_NS);
            end
            uart_rxd = 1'b1;                       // stop bit
            #(BIT_NS);
        end
    endtask

    task uart_send_cmd(input [7:0] cmd, input [31:0] sector);
        begin
            uart_send(cmd);
            uart_send(sector[31:24]);
            uart_send(sector[23:16]);
            uart_send(sector[15:8]);
            uart_send(sector[7:0]);
        end
    endtask

    task uart_recv(output [7:0] b);
        integer k;
        begin
            @(negedge uart_txd);                   // start bit edge
            #(BIT_NS + BIT_NS/2.0);                // -> centre of data bit 0
            for (k = 0; k < 8; k = k + 1) begin
                b[k] = uart_txd;                   // LSB first
                #(BIT_NS);
            end
        end
    endtask

    // receive a status string and compare it
    task uart_expect(input string tag, input string s);
        integer k;
        begin
            for (k = 0; k < s.len(); k = k + 1) begin
                uart_recv(rxbyte);
                check8(tag, k, rxbyte, s[k]);
            end
            $display("[%0t] %s: got \"%s\" (%0d errors so far)",
                     $time, tag, s, errors);
        end
    endtask

    // ---- debug probes (Part 2) ----
    logic dbg_en = 1'b0;
    always @(posedge u_top.clk) if (dbg_en && u_top.sd_req)
        $display("[%0t]  DBG sd_req, wr=%0d block=%0d",
                 $time, u_top.sd_wr, u_top.sd_block_addr);
    integer fstate_prev = -1;
    always @(posedge u_top.clk) if (dbg_en && u_top.fstate !== fstate_prev) begin
        $display("[%0t]  DBG fstate -> %s", $time, u_top.fstate.name());
        fstate_prev = u_top.fstate;
    end

    // ================================================================
    //  test sequence
    // ================================================================
    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(0, top_tb);

        // ---- Part 1 : direct write + read --------------------------
        rst1_n = 1'b0;
        sd1_req = 1'b0; sd1_wr = 1'b0; sd1_block = 32'h0;
        d1_we = 1'b0; d1_addr = '0; d1_wdata = '0;
        repeat (10) @(posedge clk100);
        rst1_n = 1'b1;

        $display("\n[%0t] Part1: waiting for SD init + capacity query...", $time);
        @(posedge clk100);
        // wait on ready/error, not on !busy: there is a one-cycle busy gap
        // between driver init and the CMD9 query this ctrl issues
        wait (sd1_ready == 1'b1 || sd1_error == 1'b1);
        if (!sd1_ready || sd1_error) begin
            $error("Part1: SD init failed");
            errors = errors + 1;
        end else
            $display("[%0t] Part1: SD init complete", $time);

        // capacity query must have completed with the modelled size
        if (u_sd1.blocks !== CARD_BLOCKS) begin
            $error("Part1: blocks = %08h, expected %08h",
                   u_sd1.blocks, CARD_BLOCKS);
            errors = errors + 1;
        end else
            $display("[%0t] Part1: card size = %0d blocks", $time, u_sd1.blocks);

        // write: fill the memory with pattern A, then CMD24 to the card
        for (w = 0; w < 128; w = w + 1)
            data_write(w[6:0], {pat_a(4*w+3), pat_a(4*w+2),
                                pat_a(4*w+1), pat_a(4*w+0)});
        $display("[%0t] Part1: issuing WRITE (block 10)", $time);
        sd1_transfer(1'b1, 32'd10);
        for (i = 0; i < 512; i = i + 1)
            check8("Part1-WRITE", i, u_card1.mem[i], pat_a(i));
        $display("[%0t] Part1: WRITE checked (%0d errors so far)",
                 $time, errors);

        // read: load the card with pattern B, CMD17, verify the memory
        for (i = 0; i < 512; i = i + 1) u_card1.mem[i] = pat_b(i);
        $display("[%0t] Part1: issuing READ (block 20)", $time);
        sd1_transfer(1'b0, 32'd20);
        for (w = 0; w < 128; w = w + 1) begin
            data_read(w[6:0], rdword);
            check8("Part1-READ", 4*w+0, rdword[7:0],   pat_b(4*w+0));
            check8("Part1-READ", 4*w+1, rdword[15:8],  pat_b(4*w+1));
            check8("Part1-READ", 4*w+2, rdword[23:16], pat_b(4*w+2));
            check8("Part1-READ", 4*w+3, rdword[31:24], pat_b(4*w+3));
        end
        $display("[%0t] Part1: READ checked (%0d errors so far)",
                 $time, errors);

        // ---- Part 2 : full `top` over the UART ---------------------
        #2000;
        rst2_n = 1'b1;
        dbg_en = 1'b1;

        $display("\n[%0t] Part2: waiting for READY...", $time);
        uart_expect("Part2-READY", "READY");

        // the greeting carries the card size: 4 bytes, big-endian
        rdword = 32'd0;
        for (k = 0; k < 4; k = k + 1) begin
            uart_recv(rxbyte);
            rdword = {rdword[23:0], rxbyte};
        end
        if (rdword !== CARD_BLOCKS) begin
            $error("Part2-SIZE: got %08h, expected %08h", rdword, CARD_BLOCKS);
            errors = errors + 1;
        end else begin
            $display("[%0t] Part2: card size = 0x%08h OK (%0d errors so far)",
                     $time, rdword, errors);
        end

        // write: 0x02 + sector + 512 bytes of pattern C
        $display("[%0t] Part2: sending write command for sector 0x21", $time);
        uart_send_cmd(8'h02, 32'h0000_0021);
        for (i = 0; i < 512; i = i + 1) uart_send(pat_c(i));
        uart_expect("Part2-WROK", "WROK");
        for (i = 0; i < 512; i = i + 1)
            check8("Part2-WRITE", i, u_card2.mem[i], pat_c(i));
        $display("[%0t] Part2: card contents checked (%0d errors so far)",
                 $time, errors);

        // read: load the card with pattern B, 0x01 + sector, check the stream
        for (i = 0; i < 512; i = i + 1) u_card2.mem[i] = pat_b(i);
        $display("[%0t] Part2: sending read command for sector 0x14", $time);
        uart_send_cmd(8'h01, 32'h0000_0014);
        for (i = 0; i < 512; i = i + 1) begin
            uart_recv(rxbyte);
            check8("Part2-READ", i, rxbyte, pat_b(i));
        end
        $display("[%0t] Part2: UART read response checked (%0d errors so far)",
                 $time, errors);

        // unknown command: the reply starts while the last stop bit is
        // still being sent, so listen in parallel
        fork
            uart_send_cmd(8'h7F, 32'h0);
            uart_expect("Part2-BADCMD", "BADCMD");
        join

        // ---- verdict ----------------------------------------------
        if (errors == 0)
            $display("\n=== TOP_TB PASSED ===\n");
        else
            $display("\n=== TOP_TB FAILED: %0d error(s) ===\n", errors);
        $finish;
    end

    // safety timeout
    initial begin
        #20_000_000;
        $error("timeout — testbench did not finish");
        $finish;
    end

endmodule
