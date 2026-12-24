`timescale 1ns/1ps

// vga_ctrl produces 640x480@60 timing. Verify against a few key invariants
// rather than every cycle of every frame:
//   - Hsync width = H_SYNC pixel clocks; vsync width = V_SYNC lines.
//   - cnt_h wraps at H_TOTAL-1; cnt_v advances on that wrap and wraps at
//     V_TOTAL-1.
//   - pix_data_req leads pix_valid by PIX_REQ_OFFSET cycles, and pix_x ramps
//     0..H_SIZE-1 over the request window.
//   - out_rgb passes in_rgb during pix_valid and is forced to 0 otherwise.

module vga_ctrl_tb;

    localparam int H_SYNC  = 96;
    localparam int H_BACK  = 48;
    localparam int H_SIZE  = 640;
    localparam int H_TOTAL = 800;
    localparam int V_SYNC  = 2;
    localparam int V_BACK  = 33;
    localparam int V_SIZE  = 480;
    localparam int V_TOTAL = 525;
    localparam int OFFSET  = 2;

    logic        clk = 1'b0;
    logic        rst_n;
    logic [23:0] in_rgb;
    logic        hsync, vsync;
    logic        pix_data_req;
    logic [9:0]  pix_x, pix_y;
    logic [23:0] out_rgb;
    int          errors = 0;

    vga_ctrl #(
        .PIX_REQ_OFFSET (OFFSET)
    ) dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .in_rgb       (in_rgb),
        .hsync        (hsync),
        .vsync        (vsync),
        .pix_data_req (pix_data_req),
        .pix_x        (pix_x),
        .pix_y        (pix_y),
        .out_rgb      (out_rgb)
    );

    wire pix_valid = dut.pix_valid;

    always #5 clk = ~clk;

    // Wait until (cnt_h, cnt_v) reaches (target_h, target_v). The ticks
    // happen at posedge clk; the comparison happens just after, so the
    // body of the caller observes the design just after that posedge.
    task automatic step_to(input int target_h, input int target_v);
        forever begin
            @(posedge clk); #1;
            if (dut.cnt_h === target_h[9:0] && dut.cnt_v === target_v[9:0])
                return;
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
        $dumpfile("vga_ctrl_tb.vcd");
        $dumpvars(0, vga_ctrl_tb);

        rst_n  = 1'b0;
        in_rgb = 24'hAB_CD_EF;
        repeat (3) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;

        // ----- Frame 0, line 0 (cnt_v=0): inside V_SYNC -----
        step_to(10, 0);
        expect_eq("hsync low (active) at cnt_h=10", hsync, 1'b0);
        expect_eq("vsync low (active) at cnt_v=0",  vsync, 1'b0);

        step_to(96, 0);
        expect_eq("hsync deasserted (high) at cnt_h=96", hsync, 1'b1);

        step_to(799, 0);
        // Next posedge wraps cnt_h to 0 and bumps cnt_v to 1.
        @(posedge clk); #1;
        expect_eq("cnt_h wraps to 0",  dut.cnt_h, 10'd0);
        expect_eq("cnt_v advances to 1", dut.cnt_v, 10'd1);

        // ----- vsync ends after V_SYNC lines -----
        step_to(0, V_SYNC);
        expect_eq("vsync deasserted (high) at cnt_v=V_SYNC", vsync, 1'b1);

        // ----- First active line: cnt_v = V_SYNC + V_BACK = 35 -----
        // pix_data_req should rise at cnt_h = H_SYNC+H_BACK-OFFSET = 142.
        step_to(H_SYNC + H_BACK - OFFSET - 1, V_SYNC + V_BACK);
        expect_eq("pix_data_req still 0 at cnt_h=141", pix_data_req, 1'b0);
        expect_eq("pix_valid    still 0 at cnt_h=141", pix_valid,    1'b0);

        step_to(H_SYNC + H_BACK - OFFSET, V_SYNC + V_BACK);
        expect_eq("pix_data_req high at cnt_h=142", pix_data_req, 1'b1);
        expect_eq("pix_x = 0 at request start",     pix_x,        10'd0);
        expect_eq("pix_y = 0 at first active line", pix_y,        10'd0);
        expect_eq("pix_valid still low (lead by 2)", pix_valid,   1'b0);

        // pix_valid rises OFFSET cycles later, when cnt_h = H_SYNC+H_BACK.
        step_to(H_SYNC + H_BACK, V_SYNC + V_BACK);
        expect_eq("pix_valid high at cnt_h=144",    pix_valid, 1'b1);
        expect_eq("pix_x = 2 at pix_valid rising",  pix_x,     10'd2);

        // out_rgb passes in_rgb while pix_valid.
        in_rgb = 24'h12_34_56;
        @(posedge clk); #1;
        expect_eq("out_rgb passes in_rgb", out_rgb, 24'h12_34_56);

        // Last requested pixel: pix_data_req falls at cnt_h = 782.
        step_to(H_SYNC + H_BACK + H_SIZE - OFFSET - 1, V_SYNC + V_BACK);
        expect_eq("pix_data_req still high at last req cnt_h=781", pix_data_req, 1'b1);
        expect_eq("pix_x = 639 at last req",                       pix_x,        10'd639);

        step_to(H_SYNC + H_BACK + H_SIZE - OFFSET, V_SYNC + V_BACK);
        expect_eq("pix_data_req drops at cnt_h=782", pix_data_req, 1'b0);

        // pix_valid falls OFFSET cycles after pix_data_req.
        step_to(H_SYNC + H_BACK + H_SIZE, V_SYNC + V_BACK);
        expect_eq("pix_valid drops at cnt_h=784", pix_valid, 1'b0);
        // Outside pix_valid, out_rgb is forced to 0.
        @(posedge clk); #1;
        expect_eq("out_rgb forced to 0 outside active", out_rgb, 24'h00_00_00);

        // ----- cnt_v wraps cleanly at V_TOTAL-1 -----
        step_to(799, V_TOTAL - 1);
        @(posedge clk); #1;
        expect_eq("cnt_v wraps to 0", dut.cnt_v, 10'd0);
        expect_eq("vsync re-asserts (low)", vsync,     1'b0);

        if (errors == 0) $display("\nvga_ctrl: ALL TESTS PASSED");
        else             $display("\nvga_ctrl: %0d TESTS FAILED", errors);
        $finish;
    end

endmodule
