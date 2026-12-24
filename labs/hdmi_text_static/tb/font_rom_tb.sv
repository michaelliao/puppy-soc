`timescale 1ns/1ps

// font_rom in behavioural mode. Verify READ_LATENCY-cycle reads
// (1 = Gowin bypass mode).
//
// INIT_FILE is overridden to "" — the testbench seeds the ROM contents
// directly via hierarchical reference, so the result doesn't depend on a
// font.hex sitting in the build directory.

module font_rom_tb;

    localparam int LAT = 1;

    logic        clock = 1'b0;
    logic [11:0] address;
    logic [7:0]  q;
    int          errors = 0;

    font_rom #(.READ_LATENCY(LAT), .INIT_FILE("")) dut (
        .address (address),
        .clk     (clock),
        .q       (q)
    );

    always #5 clock = ~clock;

    task automatic read_check(input logic [11:0] a, input logic [7:0] expected);
        @(negedge clock);
        address = a;
        repeat (LAT) @(posedge clock); #1;
        if (q !== expected) begin
            $error("FAIL addr=%h: q=%h expected=%h", a, q, expected);
            errors++;
        end else begin
            $display("PASS addr=%h: q=%h", a, q);
        end
    endtask

    initial begin
        $dumpfile("font_rom_tb.vcd");
        $dumpvars(0, font_rom_tb);

        // Seed a few ROM entries (the wrapper exposes the unpacked memory
        // because we built the behavioural model, not the vendor wrapper).
        dut.mem[12'h000] = 8'h00;
        dut.mem[12'h001] = 8'hFF;
        dut.mem[12'h041] = 8'hAA; // ASCII 'A' (0x41), row 0 line if used as such
        dut.mem[12'h0A5] = 8'h55;
        dut.mem[12'hFFF] = 8'h81;

        address = '0;
        @(posedge clock);

        read_check(12'h000, 8'h00);
        read_check(12'h001, 8'hFF);
        read_check(12'h041, 8'hAA);
        read_check(12'h0A5, 8'h55);
        read_check(12'hFFF, 8'h81);

        // After reading an unseeded address we don't check the value (X is
        // the expected behavioural result), but the read itself must still
        // produce a stable q — exercise it for waveform coverage.
        @(negedge clock); address = 12'h200;
        repeat (LAT) @(posedge clock); #1;
        $display("INFO unseeded addr=200 -> q=%h (expect X)", q);

        if (errors == 0) $display("\nfont_rom: ALL TESTS PASSED");
        else             $display("\nfont_rom: %0d TESTS FAILED", errors);
        $finish;
    end

endmodule
