`timescale 1ns/1ps

module data_delay_tb;

    localparam int W = 8;
    localparam int D = 3;

    logic         clk = 1'b0;
    logic [W-1:0] in_data;
    logic [W-1:0] out_data;
    int           errors = 0;

    logic [W-1:0] out_data_d;

    // DEPTH = D instance, checked by the sweep below.
    data_delay #(.WIDTH(W), .DELAY(D)) dut_d (
        .clk      (clk),
        .in_data  (in_data),
        .out_data (out_data_d)
    );

    data_delay #(.WIDTH(W)) dut (
        .clk      (clk),
        .in_data  (in_data),
        .out_data (out_data)
    );

    always #5 clk = ~clk; // 100 MHz

    task automatic check(input logic [W-1:0] expected, input string ctx);
        if (out_data !== expected) begin
            $error("FAIL %s: out_data=%h expected=%h", ctx, out_data, expected);
            errors++;
        end else begin
            $display("PASS %s: out_data=%h", ctx, out_data);
        end
    endtask

    initial begin
        $dumpfile("data_delay_tb.vcd");
        $dumpvars(0, data_delay_tb);

        in_data = '0;
        @(posedge clk);
        @(posedge clk); #1;

        // Drive a value, expect it on the output one cycle later.
        in_data = 8'h5A;
        @(posedge clk); #1;
        check(8'h5A, "1-cycle latency, value 5A");

        in_data = 8'hA5;
        @(posedge clk); #1;
        check(8'hA5, "1-cycle latency, value A5");

        // Output should hold when input stops changing.
        @(posedge clk); #1;
        check(8'hA5, "hold previous value");

        // Sweep patterns back-to-back; DEPTH=1 follows each cycle, DEPTH=D
        // shows the value from D cycles earlier.
        for (int i = 0; i < 8; i++) begin
            in_data = i[W-1:0] ^ 8'hCC;
            @(posedge clk); #1;
            check(i[W-1:0] ^ 8'hCC, $sformatf("sweep i=%0d", i));
            if (i >= D - 1) begin
                if (out_data_d !== W'((i - D + 1) ^ 8'hCC)) begin
                    $error("FAIL depth-%0d i=%0d: out=%h expected=%h",
                           D, i, out_data_d, W'((i - D + 1) ^ 8'hCC));
                    errors++;
                end else begin
                    $display("PASS depth-%0d i=%0d: out=%h", D, i, out_data_d);
                end
            end
        end

        if (errors == 0) $display("\ndata_delay: ALL TESTS PASSED");
        else             $display("\ndata_delay: %0d TESTS FAILED", errors);
        $finish;
    end

endmodule
