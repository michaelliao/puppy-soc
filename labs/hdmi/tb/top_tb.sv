`timescale 1ns/1ps

// Integration smoke test for the HDMI color-bar top. Drives the 50 MHz
// board clock, releases reset, and checks (on the behavioural clocks and
// portable TMDS path):
//   - hsync/vsync timing from vga_ctrl,
//   - pix_x ramps inside an active line,
//   - the RGB reaching hdmi_ctrl matches pixel_to_rgb for the pixel that is
//     currently valid (PIX_REQ_OFFSET / data_delay alignment),
//   - the TMDS clock lane toggles at the pixel rate.

module top_tb;

    localparam int H_SYNC  = 96;
    localparam int H_BACK  = 48;
    localparam int H_SIZE  = 640;
    localparam int H_TOTAL = 800;
    localparam int V_SYNC  = 2;
    localparam int V_BACK  = 33;

    logic        sys_clk = 1'b0;
    logic        sys_rst_n;
    logic        tmds_clk_p;
    logic        tmds_clk_n;
    logic [2:0]  tmds_data_p;
    logic [2:0]  tmds_data_n;
    int          errors = 0;

    top dut (
        .sys_clk     (sys_clk),
        .sys_rst_n   (sys_rst_n),
        .tmds_clk_p  (tmds_clk_p),
        .tmds_clk_n  (tmds_clk_n),
        .tmds_data_p (tmds_data_p),
        .tmds_data_n (tmds_data_n)
    );

    // 50 MHz board clock.
    always #10 sys_clk = ~sys_clk;

    // Convenience aliases into the design hierarchy.
    wire        vga_clk   = dut.vga_clk;
    wire [9:0]  cnt_h     = dut.u_vga_ctrl.cnt_h;
    wire [9:0]  cnt_v     = dut.u_vga_ctrl.cnt_v;
    wire        hsync     = dut.hsync;
    wire        vsync     = dut.vsync;
    wire        pix_valid = dut.pix_valid;
    wire [23:0] rgb       = dut.rgb;

    // Expected bar color for screen column x (mirrors pixel_to_rgb).
    function automatic logic [23:0] bar_rgb(input int x);
        logic [3:0] ci;
        ci = x[9:6];
        return {ci, ci, ~ci, ci[1:0], 2'b00, ci[1:0], 2'b00, ~ci};
    endfunction

    task automatic step_to(input int target_h, input int target_v);
        forever begin
            @(posedge vga_clk); #1;
            if (cnt_h === target_h[9:0] && cnt_v === target_v[9:0]) return;
        end
    endtask

    task automatic expect_eq(input string name, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $error("FAIL %s: got=%0d expected=%0d", name, got, exp);
            errors++;
        end else begin
            $display("PASS %s = %0d", name, got);
        end
    endtask

    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(0, top_tb);

        sys_rst_n = 1'b0;
        repeat (4) @(posedge sys_clk);
        sys_rst_n = 1'b1;

        step_to(50, 0);
        expect_eq("hsync low (active) in H_SYNC region", hsync, 1'b0);
        expect_eq("vsync low (active) in V_SYNC region", vsync, 1'b0);

        step_to(H_SYNC, 0);
        expect_eq("hsync rises at end of H_SYNC", hsync, 1'b1);

        step_to(0, V_SYNC);
        expect_eq("vsync rises at cnt_v=V_SYNC", vsync, 1'b1);

        // pix_data_req rises at cnt_h = H_SYNC+H_BACK-PIX_REQ_OFFSET (OFFSET=1).
        step_to(H_SYNC + H_BACK - 1, V_SYNC + V_BACK);
        expect_eq("pix_x ramp start",      dut.pix_x,        10'd0);
        expect_eq("pix_data_req asserted", dut.pix_data_req, 1'b1);
        expect_eq("pix_valid not yet",     pix_valid,        1'b0);
        expect_eq("rgb blanked",           rgb,              24'h0);

        // Walk the whole first active line: every valid pixel must carry
        // the bar color of its own column.
        begin
            int mismatches;
            mismatches = 0;
            for (int x = 0; x < H_SIZE; x++) begin
                @(posedge vga_clk); #1;
                if (!pix_valid || rgb !== bar_rgb(x)) begin
                    if (mismatches < 5)
                        $error("FAIL pixel x=%0d: valid=%b rgb=%h expected=%h",
                               x, pix_valid, rgb, bar_rgb(x));
                    mismatches++;
                end
            end
            expect_eq("active-line pixel mismatches", mismatches, 0);
            @(posedge vga_clk); #1;
            expect_eq("pix_valid drops after 640 pixels", pix_valid, 1'b0);
        end

        // hsync pulses exactly once per line.
        begin
            int hsync_pulses;
            logic prev_hsync;
            hsync_pulses = 0;
            prev_hsync = hsync;
            for (int i = 0; i < H_TOTAL; i++) begin
                @(posedge vga_clk); #1;
                if (prev_hsync && !hsync) hsync_pulses++;
                prev_hsync = hsync;
            end
            expect_eq("exactly one hsync pulse (falling edge) per line", hsync_pulses, 1);
        end

        // TMDS clock lane: pattern 1111100000 -> one rising edge per pixel.
        begin
            int clk_rises;
            logic prev;
            clk_rises = 0;
            prev = tmds_clk_p;
            for (int i = 0; i < 1000; i++) begin
                #1;
                if (!prev && tmds_clk_p) clk_rises++;
                prev = tmds_clk_p;
            end
            // 1000 ns = 25 pixel periods.
            expect_eq("tmds_clk_p rises in 1 us", clk_rises, 25);
            expect_eq("tmds_clk_n is complement", tmds_clk_n ^ tmds_clk_p, 1'b1);
        end

        if (errors == 0) $display("\ntop: ALL TESTS PASSED");
        else             $display("\ntop: %0d TESTS FAILED", errors);
        $finish;
    end

    // Safety net: bail out if something hangs.
    initial begin
        #10_000_000; // 10 ms
        $error("FAIL: testbench timed out");
        $finish;
    end

endmodule
