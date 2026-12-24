`timescale 1ns/1ps

// Integration test for the HDMI text top. Drives the 50 MHz board clock,
// releases reset, then:
//   - checks hsync/vsync timing (negative polarity) and the pix_data_req
//     lead (PIPE_LATENCY),
//   - compares every pixel of dut.rgb over a band of lines (top blank ->
//     first text rows) against a reference model computed directly from
//     the RAM/ROM contents (screen.hex / font.hex). This catches any
//     misalignment between the data_delay chains and the memory latencies.

module top_tb;

    localparam int H_SYNC  = 96;
    localparam int H_BACK  = 48;
    localparam int H_SIZE  = 640;
    localparam int H_TOTAL = 800;
    localparam int V_SYNC  = 2;
    localparam int V_BACK  = 33;

    localparam int PIX_Y_START  = 32;
    localparam int PIX_Y_END    = PIX_Y_START + 25 * 16;
    localparam int PIPE_LATENCY = 2;   // must match top.PIPE_LATENCY

    // Active lines to compare pixel-by-pixel (screen y coordinates).
    localparam int CHECK_Y_FROM = PIX_Y_START - 2;
    localparam int CHECK_Y_TO   = PIX_Y_START + 2 * 16 + 1;

    logic       sys_clk = 1'b0;
    logic       sys_rst_n;
    logic       tmds_clk_p;
    logic       tmds_clk_n;
    logic [2:0] tmds_data_p;
    logic [2:0] tmds_data_n;
    int         errors = 0;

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
    wire        hsync     = dut.hsync;
    wire        vsync     = dut.vsync;
    wire        pix_valid = dut.pix_valid;
    wire [23:0] rgb       = dut.rgb;
    wire [9:0]  cnt_h     = dut.u_vga_ctrl.cnt_h;
    wire [9:0]  cnt_v     = dut.u_vga_ctrl.cnt_v;

    // Reference palette.
    logic [3:0]  ref_index;
    logic [23:0] ref_palette_rgb;

    index_color_to_rgb ref_palette (
        .color_index (ref_index),
        .color_rgb   (ref_palette_rgb)
    );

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

    // Reference model for screen pixel (x, y), straight from memory.
    function automatic logic [15:0] cell_data(input int x, input int y);
        return dut.u_ram_buffer.mem[((y - PIX_Y_START) / 16) * 80 + x / 8];
    endfunction

    function automatic logic glyph_bit(input int x, input int y);
        logic [15:0] cd;
        logic [7:0]  line;
        cd   = cell_data(x, y);
        line = dut.u_font_rom.mem[{cd[7:0], 4'((y - PIX_Y_START) % 16)}];
        return line[7 - (x % 8)];
    endfunction

    function automatic logic [3:0] expected_index(input int x, input int y);
        logic [15:0] cd;
        if (y < PIX_Y_START || y >= PIX_Y_END) return 4'd0;
        cd = cell_data(x, y);
        return glyph_bit(x, y) ? cd[11:8] : cd[15:12];   // FG : BG
    endfunction

    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(1, top_tb);

        sys_rst_n = 1'b0;
        repeat (4) @(posedge sys_clk);
        sys_rst_n = 1'b1;

        // The first frame after vga_rst_n releases starts at (0, 0).
        step_to(50, 0);
        expect_eq("hsync low (active) during front of line 0", hsync, 1'b0);
        expect_eq("vsync low (active) in V_SYNC region",       vsync, 1'b0);

        step_to(H_SYNC, 0);
        expect_eq("hsync rises at end of H_SYNC", hsync, 1'b1);

        step_to(0, V_SYNC);
        expect_eq("vsync rises at cnt_v=V_SYNC", vsync, 1'b1);

        // pix_data_req leads pix_valid by PIPE_LATENCY cycles.
        step_to(H_SYNC + H_BACK - PIPE_LATENCY - 1, V_SYNC + V_BACK);
        expect_eq("pix_data_req low before lead", dut.pix_data_req, 1'b0);
        @(posedge vga_clk); #1;
        expect_eq("pix_x ramp start",      dut.pix_x,        10'd0);
        expect_eq("pix_data_req asserted", dut.pix_data_req, 1'b1);
        expect_eq("pix_valid not yet",     pix_valid,        1'b0);

        step_to(H_SYNC + H_BACK + 100, V_SYNC + V_BACK);
        expect_eq("pix_x leads by PIPE_LATENCY", dut.pix_x, 10'd100 + PIPE_LATENCY);

        // Pixel-exact comparison over a band of lines.
        begin
            int checked, fg_count, pix_err;
            int x, y;
            checked  = 0;
            fg_count = 0;
            pix_err  = 0;
            step_to(0, V_SYNC + V_BACK + CHECK_Y_FROM);
            while (cnt_v < V_SYNC + V_BACK + CHECK_Y_TO) begin
                if (pix_valid) begin
                    x = cnt_h - (H_SYNC + H_BACK);
                    y = cnt_v - (V_SYNC + V_BACK);
                    ref_index = expected_index(x, y);
                    #0.1;
                    if (rgb !== ref_palette_rgb) begin
                        if (pix_err < 10)
                            $error("FAIL pixel (%0d,%0d): rgb=%h expected=%h",
                                   x, y, rgb, ref_palette_rgb);
                        pix_err++;
                    end
                    if (y >= PIX_Y_START && glyph_bit(x, y))
                        fg_count++;
                    checked++;
                end
                @(posedge vga_clk); #1;
            end
            $display("INFO compared %0d pixels, %0d foreground (glyph) pixels", checked, fg_count);
            expect_eq("pixel mismatches", pix_err, 0);
            if (fg_count == 0) begin
                $error("FAIL: no glyph pixels in checked band (vacuous test)");
                errors++;
            end
        end

        // Sanity: hsync should pulse exactly once per line.
        begin
            int   hsync_pulses;
            logic prev_hsync;
            hsync_pulses = 0;
            prev_hsync  = hsync;
            for (int i = 0; i < H_TOTAL; i++) begin
                @(posedge vga_clk); #1;
                if (prev_hsync && !hsync) hsync_pulses++;
                prev_hsync = hsync;
            end
            expect_eq("exactly one hsync pulse (falling edge) per line", hsync_pulses, 1);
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
