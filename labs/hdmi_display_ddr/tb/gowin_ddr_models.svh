// Behavioural models of the Gowin DDR PLL and DDR3 IP, `include'd by the
// testbenches (the vendor netlists do not simulate under Icarus). Adapted
// from ddr/tb/top_tb.sv.
//
// The DDR model mimics the IP's user interface at clk_ratio = 1:4: 128-bit
// beats, cmd+wr_data in the same cycle, reads returned in order after a
// fixed latency, and randomly de-asserted cmd_ready / wr_data_rdy to
// exercise back-pressure. Memory is 64 KB (byte addresses 0..0xFFFF),
// filled with random data at time 0, like a DDR after power-up.
// No `timescale: delays are in the default unit, read as ns.

`ifndef GOWIN_DDR_MODELS_SVH
`define GOWIN_DDR_MODELS_SVH

// Same module name as the vendor netlist top (gowin_ddr3_memory_interface.v),
// which ddr_ctrl instantiates.
module Gowin_DDR3_Memory_Interface_Top (
    input  logic         clk,
    input  logic         memory_clk,
    input  logic         pll_lock,
    output logic         pll_stop,
    input  logic         rst_n,
    output logic         clk_out,
    output logic         ddr_rst,
    output logic         init_calib_complete,
    output logic         cmd_ready,
    input  logic [2:0]   cmd,
    input  logic         cmd_en,
    input  logic [27:0]  addr,
    output logic         wr_data_rdy,
    input  logic [127:0] wr_data,
    input  logic         wr_data_en,
    input  logic         wr_data_end,
    input  logic [15:0]  wr_data_mask,
    output logic [127:0] rd_data,
    output logic         rd_data_valid,
    output logic         rd_data_end,
    input  logic         sr_req,
    input  logic         ref_req,
    output logic         sr_ack,
    output logic         ref_ack,
    input  logic         burst,
    output logic [13:0]  O_ddr_addr,
    output logic [2:0]   O_ddr_ba,
    output logic         O_ddr_cs_n,
    output logic         O_ddr_ras_n,
    output logic         O_ddr_cas_n,
    output logic         O_ddr_we_n,
    output logic         O_ddr_clk,
    output logic         O_ddr_clk_n,
    output logic         O_ddr_cke,
    output logic         O_ddr_odt,
    output logic         O_ddr_reset_n,
    output logic [1:0]   O_ddr_dqm,
    inout  wire  [15:0]  IO_ddr_dq,
    inout  wire  [1:0]   IO_ddr_dqs,
    inout  wire  [1:0]   IO_ddr_dqs_n
);
    localparam int RD_LAT    = 12;     // clk_out cycles from read cmd to data
    localparam int MEM_BEATS = 4096;   // 64 KB model, indexed by addr[14:3]
    localparam int CALIB_CYC = 8000;

    logic [127:0] mem [0:MEM_BEATS-1];

    // Test hooks, read hierarchically by the testbenches.
    int n_wr = 0;
    int n_rd = 0;

    assign pll_stop = 1'b0;
    assign sr_ack = 1'b0;
    assign ref_ack = 1'b0;
    assign {O_ddr_addr, O_ddr_ba, O_ddr_cs_n, O_ddr_ras_n, O_ddr_cas_n, O_ddr_we_n,
            O_ddr_clk, O_ddr_clk_n, O_ddr_cke, O_ddr_odt, O_ddr_reset_n, O_ddr_dqm} = '0;

    initial clk_out = 1'b0;
    always #5 clk_out = ~clk_out;          // 100 MHz user clock

    int cyc = 0;
    always @(posedge clk_out) begin
        cyc <= cyc + 1;
        ddr_rst             <= !(rst_n && pll_lock) || (cyc < 20);
        init_calib_complete <= (cyc >= CALIB_CYC);
        cmd_ready           <= ($urandom % 4 != 0);
        wr_data_rdy         <= ($urandom % 4 != 0);
    end
    initial begin
        ddr_rst = 1'b1;
        init_calib_complete = 1'b0;
        cmd_ready = 1'b0;
        wr_data_rdy = 1'b0;
    end

    // Read pipeline: fixed latency, in order.
    logic [RD_LAT-1:0] rd_pipe_v = '0;
    logic [27:0]       rd_pipe_a [0:RD_LAT-1];

    always @(posedge clk_out) begin
        if (cmd_en) begin
            if (!cmd_ready)
                $display("ERROR: DDR model: cmd_en while !cmd_ready");
            if (!init_calib_complete)
                $display("ERROR: DDR model: cmd_en before init_calib_complete");
            if (cmd == 3'b000) begin
                if (!(wr_data_en && wr_data_end && wr_data_rdy))
                    $display("ERROR: DDR model: write cmd without data handshake");
                if (addr[2:0] != 3'b0)
                    $display("ERROR: DDR model: write addr %h not BL8 aligned", addr);
                mem[addr[14:3]] <= wr_data;
                n_wr <= n_wr + 1;
            end else if (cmd == 3'b001) begin
                if (addr[2:0] != 3'b0)
                    $display("ERROR: DDR model: read addr %h not BL8 aligned", addr);
                n_rd <= n_rd + 1;
            end
        end else if (wr_data_en) begin
            $display("ERROR: DDR model: wr_data_en without cmd_en");
        end

        rd_pipe_v    <= {rd_pipe_v[RD_LAT-2:0], cmd_en && (cmd == 3'b001)};
        rd_pipe_a[0] <= addr;
        for (int i = 1; i < RD_LAT; i++) rd_pipe_a[i] <= rd_pipe_a[i-1];

        rd_data_valid <= rd_pipe_v[RD_LAT-1];
        rd_data_end   <= rd_pipe_v[RD_LAT-1];
        rd_data       <= rd_pipe_v[RD_LAT-1] ? mem[rd_pipe_a[RD_LAT-1][14:3]] : 'x;
    end
    initial begin
        rd_data_valid = 1'b0;
        rd_data_end   = 1'b0;
        for (int i = 0; i < MEM_BEATS; i++)
            mem[i] = {$urandom, $urandom, $urandom, $urandom};
    end
endmodule

`endif
