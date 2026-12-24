`timescale 1ns/1ps

// ram_buffer in behavioural mode. Verify:
//   - read latency is READ_LATENCY cycles (1 = Gowin bypass mode).
//   - written values read back correctly.
//   - back-to-back reads stream one result per cycle.
//
// INIT_FILE is overridden to "" so the model doesn't try to $readmemh a
// missing hex file; we drive the contents via the write port.

module ram_buffer_tb;

    localparam int LAT = 1;

    logic        rdclock = 1'b0;
    logic        wrclock;
    logic [10:0] rdaddress;
    logic [10:0] wraddress;
    logic [15:0] data;
    logic        wren;
    logic [15:0] q;
    int          errors = 0;

    ram_buffer #(.READ_LATENCY(LAT), .INIT_FILE("")) dut (
        .data      (data),
        .rdaddress (rdaddress),
        .rdclock   (rdclock),
        .wraddress (wraddress),
        .wrclock   (wrclock),
        .wren      (wren),
        .q         (q)
    );

    // Single shared clock keeps the test simple — the wrapper supports
    // independent rd/wr clocks but exercising that is not the goal here.
    always #5 rdclock = ~rdclock;
    assign wrclock = rdclock;

    task automatic write(input logic [10:0] a, input logic [15:0] d);
        @(negedge rdclock);
        wraddress = a;
        data      = d;
        wren      = 1'b1;
        @(posedge rdclock);
        @(negedge rdclock);
        wren      = 1'b0;
    endtask

    task automatic read_check(input logic [10:0] a, input logic [15:0] expected);
        @(negedge rdclock);
        rdaddress = a;
        repeat (LAT) @(posedge rdclock); #1; // q valid LAT cycles after sample
        if (q !== expected) begin
            $error("FAIL read addr=%0d: q=%h expected=%h", a, q, expected);
            errors++;
        end else begin
            $display("PASS read addr=%0d: q=%h", a, q);
        end
    endtask

    initial begin
        $dumpfile("ram_buffer_tb.vcd");
        $dumpvars(0, ram_buffer_tb);

        wren      = 1'b0;
        wraddress = '0;
        rdaddress = '0;
        data      = '0;
        @(posedge rdclock);

        // Write a few cells, then read them back.
        write(11'd0,    16'hDEAD);
        write(11'd1,    16'hBEEF);
        write(11'd1023, 16'hCAFE);
        write(11'd1999, 16'hF00D);

        read_check(11'd0,    16'hDEAD);
        read_check(11'd1,    16'hBEEF);
        read_check(11'd1023, 16'hCAFE);
        read_check(11'd1999, 16'hF00D);

        // Back-to-back reads on consecutive cycles stream one result per cycle.
        write(11'd2, 16'h1234);
        write(11'd3, 16'h5678);
        write(11'd4, 16'h9ABC);
        begin
            logic [15:0] exp [0:2];
            exp[0] = 16'h1234; exp[1] = 16'h5678; exp[2] = 16'h9ABC;
            for (int i = 0; i < 3 + LAT; i++) begin
                @(negedge rdclock);
                rdaddress = 11'(2 + i);
                @(posedge rdclock); #1;
                // Result for the address applied LAT cycles ago.
                if (i >= LAT - 1 && i - (LAT - 1) < 3) begin
                    if (q !== exp[i - (LAT - 1)]) begin
                        $error("FAIL streamed read %0d: q=%h expected=%h",
                               i - (LAT - 1), q, exp[i - (LAT - 1)]);
                        errors++;
                    end else begin
                        $display("PASS streamed read %0d: q=%h", i - (LAT - 1), q);
                    end
                end
            end
        end

        if (errors == 0) $display("\nram_buffer: ALL TESTS PASSED");
        else             $display("\nram_buffer: %0d TESTS FAILED", errors);
        $finish;
    end

endmodule
