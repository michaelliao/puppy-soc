// Asynchronous (dual-clock) FIFO, 512 x 32-bit.
//
// Synthesis (VENDOR_GOWIN): wraps the Gowin_Async_FIFO IP. The IP is
// generated as a standard (non-FWFT) FIFO without output register,
// 32-bit on both ports, Almost_Full set at ALMOST_FULL_THRESHOLD, and
// asynchronous WrReset / RdReset. FIFO_DEPTH, DATA_WIDTH and
// ALMOST_FULL_THRESHOLD must match the IP.
//
// Simulation (no vendor macro): behavioural model of the same FIFO:
//   - read latency 1: rd_data is registered on rd_en && !rd_empty and holds
//     its value until the next successful read.
//   - binary + Gray pointers, Gray pointers cross clock domains through
//     2-flop synchronizers, so rd_empty / wr_full are pessimistic (they
//     release 2-3 cycles after the other side moves), as in the IP.
//   - wr_almost_full = 1 while the write-side word count is
//     >= ALMOST_FULL_THRESHOLD.
//   - each port is reset by its own asynchronous active-low reset.

`include "config.svh"

`ifndef VENDOR_GOWIN
`timescale 1ns/1ps
`endif

module async_fifo #(
    localparam int FIFO_DEPTH            = 2048,
    localparam int DATA_WIDTH            = 32,
    localparam int ALMOST_FULL_THRESHOLD = 1920
) (
    input  logic                  wr_clk,
    input  logic                  wr_rst_n,
    input  logic [DATA_WIDTH-1:0] wr_data,
    input  logic                  wr_en,
    output logic                  wr_full,
    output logic                  wr_almost_full,

    input  logic                  rd_clk,
    input  logic                  rd_rst_n,
    input  logic                  rd_en,
    output logic                  rd_empty,
    output logic [DATA_WIDTH-1:0] rd_data
);

`ifdef VENDOR_GOWIN

    Gowin_Async_FIFO_32x2048 u_gowin_async_fifo (
        // write port:
        .WrClk       (wr_clk),
        .WrReset     (~wr_rst_n),
        .WrEn        (wr_en),
        .Full        (wr_full),
        .Almost_Full (wr_almost_full),
        .Data        (wr_data),
        // read port:
        .RdClk       (rd_clk),
        .RdReset     (~rd_rst_n),
        .RdEn        (rd_en),
        .Empty       (rd_empty),
        .Q           (rd_data)
    );

`else

    // ------------------------------------------------------------------
    // Behavioural model.
    // ------------------------------------------------------------------

    localparam int ADDR_W = $clog2(FIFO_DEPTH);
    localparam int PTR_W  = ADDR_W + 1;   // extra MSB tells full from empty

    function automatic logic [PTR_W-1:0] bin2gray(input logic [PTR_W-1:0] b);
        return b ^ (b >> 1);
    endfunction

    function automatic logic [PTR_W-1:0] gray2bin(input logic [PTR_W-1:0] g);
        logic [PTR_W-1:0] b;
        b[PTR_W-1] = g[PTR_W-1];
        for (int i = PTR_W - 2; i >= 0; i--)
            b[i] = b[i+1] ^ g[i];
        return b;
    endfunction

    logic [DATA_WIDTH-1:0] mem [0:FIFO_DEPTH-1];

    logic [PTR_W-1:0] wr_bin,  wr_gray;
    logic [PTR_W-1:0] rd_bin,  rd_gray;
    logic [PTR_W-1:0] rd_gray_wsync1, rd_gray_wsync2;  // rd_gray in wr_clk domain
    logic [PTR_W-1:0] wr_gray_rsync1, wr_gray_rsync2;  // wr_gray in rd_clk domain

    // Word counts as seen by each side (debug / testbench visibility).
    logic [PTR_W-1:0] wr_count;
    logic [PTR_W-1:0] rd_count;

    // --- write side ---
    assign wr_count       = wr_bin - gray2bin(rd_gray_wsync2);
    assign wr_full        = (wr_count == PTR_W'(FIFO_DEPTH));
    assign wr_almost_full = (wr_count >= PTR_W'(ALMOST_FULL_THRESHOLD));

    always_ff @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin  <= '0;
            wr_gray <= '0;
        end else if (wr_en && !wr_full) begin
            mem[wr_bin[ADDR_W-1:0]] <= wr_data;
            wr_bin  <= wr_bin + 1'b1;
            wr_gray <= bin2gray(wr_bin + 1'b1);
        end
    end

    always_ff @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            rd_gray_wsync1 <= '0;
            rd_gray_wsync2 <= '0;
        end else begin
            rd_gray_wsync1 <= rd_gray;
            rd_gray_wsync2 <= rd_gray_wsync1;
        end
    end

    // --- read side ---
    assign rd_count = gray2bin(wr_gray_rsync2) - rd_bin;
    assign rd_empty = (rd_gray == wr_gray_rsync2);

    always_ff @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            rd_bin  <= '0;
            rd_gray <= '0;
            rd_data <= '0;
        end else if (rd_en && !rd_empty) begin
            rd_data <= mem[rd_bin[ADDR_W-1:0]];
            rd_bin  <= rd_bin + 1'b1;
            rd_gray <= bin2gray(rd_bin + 1'b1);
        end
    end

    always_ff @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            wr_gray_rsync1 <= '0;
            wr_gray_rsync2 <= '0;
        end else begin
            wr_gray_rsync1 <= wr_gray;
            wr_gray_rsync2 <= wr_gray_rsync1;
        end
    end

`endif

endmodule
