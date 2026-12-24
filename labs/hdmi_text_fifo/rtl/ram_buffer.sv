// Simulate DDR for read characters to display engine.
//
// 4 KB (1024 x 32-bit), simple dual-port.
//   port A : write, 32-bit, word address (clocked by wrclock)
//   port B : burst read, 32-bit, byte address (clocked by rdclock)
//
// Burst read: when rd_ready is 1, asserting rd_req for one cycle with a
// byte address rd_addr (aligned to BURST_LEN * 4 bytes) issues one burst. The burst
// returns BURST_LEN 32-bit beats on q on consecutive cycles, qualified by
// q_valid; the first beat arrives READ_LATENCY cycles after rd_req.
// rd_ready is 0 while the burst's beats are being read out of the RAM, so
// bursts can be issued back to back, one every BURST_LEN cycles.
//
// Beats are whole 32-bit words as stored in INIT_FILE / screen_4k.mi.
//
// The underlying block RAM has SDP_READ_LATENCY cycles of latency; the
// remaining READ_LATENCY - SDP_READ_LATENCY cycles are a shift register
// that models DDR access time.
//
// Synthesis (VENDOR_GOWIN): wraps the Gowin_SDP IP (init from screen_4k.mi).
// The IP is generated as 32-bit x 1024 on both ports. SDP_READ_LATENCY
// must match its read mode:
//   READ_MODE = 1'b0 (bypass)   -> SDP_READ_LATENCY = 1   (current IP config)
//   READ_MODE = 1'b1 (pipeline) -> SDP_READ_LATENCY = 2
//
// Simulation (no vendor macro): pure-RTL word memory initialised from
// INIT_FILE via $readmemh, modelling bypass mode (SDP_READ_LATENCY = 1).

`include "config.svh"

module ram_buffer #(
    // 4K page:
    parameter  int ADDR_W           = 12,   // byte address of the read port
    parameter  int DEPTH            = 1024, // 32-bit words
    // DDR read latency (rd_req -> first beat), >= SDP_READ_LATENCY:
    parameter  int READ_LATENCY     = 10,
    parameter  int BURST_LEN        = 16,   // beats per burst
    parameter      INIT_FILE        = "screen_4k.hex", // sim only; "" skips init
    localparam int DATA_W           = 32,
    localparam int WORD_ADDR_W      = ADDR_W - 2,
    localparam int SDP_READ_LATENCY = 1
) (
    input  logic [DATA_W-1:0]      data,
    input  logic [WORD_ADDR_W-1:0] wraddress,
    input  logic              wrclock,
    input  logic              wren,

    input  logic              rdclock,
    input  logic              rst_n,
    output logic              rd_ready,
    input  logic              rd_req,
    input  logic [ADDR_W-1:0] rd_addr,
    output logic [DATA_W-1:0] q,
    output logic              q_valid
);

    generate
        if (READ_LATENCY < SDP_READ_LATENCY)
            $fatal(1, "ERR_PARAM: READ_LATENCY (%0d) must be >= %0d", READ_LATENCY, SDP_READ_LATENCY);
        if (BURST_LEN < 2 || (BURST_LEN & (BURST_LEN - 1)) != 0)
            $fatal(1, "ERR_PARAM: BURST_LEN (%0d) must be a power of 2 and >= 2", BURST_LEN);
    endgenerate

    // ------------------------------------------------------------------
    // Burst address generator: the first beat is read in the rd_req
    // cycle, the remaining BURST_LEN-1 beats on the following cycles.
    // ------------------------------------------------------------------

    logic [$clog2(BURST_LEN)-1:0] beats_left;
    logic [WORD_ADDR_W-1:0]       burst_addr;
    logic                         beat_en;
    logic [WORD_ADDR_W-1:0]       word_addr;

    assign rd_ready  = (beats_left == '0);
    assign beat_en   = (rd_ready && rd_req) || !rd_ready;
    assign word_addr = rd_ready ? rd_addr[ADDR_W-1:2] : burst_addr;

    always_ff @(posedge rdclock or negedge rst_n) begin
        if (!rst_n) begin
            beats_left <= '0;
            burst_addr <= '0;
        end else if (beat_en) begin
            beats_left <= beats_left - 1'b1;   // wraps BURST_LEN-1 on a new burst
            burst_addr <= word_addr + 1'b1;
        end
    end

    logic [DATA_W-1:0] sdp_q;

`ifdef VENDOR_GOWIN

    Gowin_SDP_32x1024 u_gowin_ram_sdp (
        // Port A: write
        .clka   (wrclock),
        .cea    (wren),
        .ada    (wraddress),
        .din    (data),
        // Port B: read
        .clkb   (rdclock),
        .ceb    (1'b1),
        .oce    (1'b1),   // output register enable (only used in pipeline mode)
        .adb    (word_addr),
        .dout   (sdp_q),
        .reset  (1'b0)
    );

`else

    logic [DATA_W-1:0] mem [0:DEPTH-1];

    initial begin
        if (INIT_FILE != "") $readmemh(INIT_FILE, mem);
    end

    always_ff @(posedge wrclock) begin
        if (wren) begin
            mem[wraddress] <= data;
        end
    end

    logic [WORD_ADDR_W-1:0] rdaddr_reg;
    always_ff @(posedge rdclock) begin
        rdaddr_reg <= word_addr;
    end

    assign sdp_q = mem[rdaddr_reg];

`endif

    // ------------------------------------------------------------------
    // Extra DDR latency on top of the block RAM.
    // ------------------------------------------------------------------

    data_delay #(.WIDTH(1), .DELAY(READ_LATENCY)) data_delay_for_q_valid (
        .clk      (rdclock),
        .in_data  (beat_en),
        .out_data (q_valid)
    );

    if (READ_LATENCY > SDP_READ_LATENCY) begin : g_ddr_delay
        data_delay #(.WIDTH(DATA_W), .DELAY(READ_LATENCY - SDP_READ_LATENCY)) data_delay_for_q (
            .clk      (rdclock),
            .in_data  (sdp_q),
            .out_data (q)
        );
    end else begin : g_no_ddr_delay
        assign q = sdp_q;
    end

endmodule
