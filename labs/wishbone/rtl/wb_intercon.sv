// Wishbone Classic interconnect
//
// 1 master, up to 8 slaves.
//
// The CPU only sends peripheral accesses to this bus.
// DDR accesses bypass Wishbone and are handled directly by the CPU.
//
// Address (wb_pkg::master_req_t.adr = SoC byte address[22:2], a word address):
//
//   adr[20:18] : slave index (8 slots)
//   adr[17:0]  : word address inside slave
//
// Each slot occupies 1 MiB of byte address space:
//
//   slot 0 : 0x0080_0000 .. 0x008F_FFFF
//   slot 1 : 0x0090_0000 .. 0x009F_FFFF
//   ...
//   slot 7 : 0x00F0_0000 .. 0x00FF_FFFF
//
// Only Classic Cycle is supported: stb is a one-cycle request strobe and cyc stays
// up until the response (ack or err). No RTY, no STALL, no pipelined operation, word
// accesses only (there are no SEL lines).
//
// Both sides are packed arrays of the wb_pkg structs, one element per slave:
// the requests are built by a genvar loop (which one-hots cyc/stb into the
// addressed slave's element and copies the payload into all of them), and the
// responses are read with a REGISTERED select that slices the whole struct
// first — iverilog rejects a field select on a dynamically indexed struct
// array (s_i[idx].dat), and an unpacked-array port would crash it, so the
// arrays stay packed. Synthesis collapses the payload copies back into one
// fanout.
//
// Unmapped addresses (a slot index >= NUM_SLAVES) are terminated with ERR, registered
// like a slave's ack. A slave answers the cycle after its strobe, or later: it latches
// the request at the strobe and raises ack/err when it is ready. No slave may respond
// combinationally in the request cycle — its ack/err must be flop-origin, they steer the
// master's response and the CPU's trap logic. The response select is latched with the
// strobe (below), and the master's stb is low for the rest of the cycle, so a slow slave
// at work never re-loads it — although the address lines have moved on to whatever the
// CPU presents next (wb_master.sv).

module wb_intercon #(
    parameter int NUM_SLAVES = 8
) (
    input  logic        clk,
    input  logic        rst_n,

    // ----------------------------------------------------------------
    // Wishbone master side
    // ----------------------------------------------------------------
    input  wb_pkg::master_req_t m_i,   // cyc, stb, we, adr (SoC addr[22:2]), dat
    output wb_pkg::master_resp_t m_o,  // dat, ack, err

    // ----------------------------------------------------------------
    // Wishbone slave side: one request/response struct per slave
    // ----------------------------------------------------------------
    output wb_pkg::slave_req_t  [NUM_SLAVES-1:0] s_o,
    input  wb_pkg::slave_resp_t [NUM_SLAVES-1:0] s_i
);

    generate
        if (NUM_SLAVES < 1 || NUM_SLAVES > 8) begin : g_check_n
            initial $fatal(1, "ERR_PARAM: wb_intercon NUM_SLAVES=%0d out of [1,8]",
                           NUM_SLAVES);
        end
    endgenerate

    logic [2:0]  slave_idx;
    logic [17:0] reg_adr;
    logic [3:0]  num_slaves_w;
    logic        in_range;

    // ------------------------------------------------------------
    // Decode address
    // ------------------------------------------------------------

    assign slave_idx = m_i.adr[20:18];
    assign reg_adr   = m_i.adr[17:0];

    // The range check needs a wider compare: 8 (the maximum) does not fit in
    // 3 bits, and truncating it to 3'd(8) = 0 would ERR every access.
    assign num_slaves_w = 4'(NUM_SLAVES);
    assign in_range     = ({1'b0, slave_idx} < num_slaves_w);

    // ------------------------------------------------------------
    // Master -> slaves: the payload goes to every slave, cyc/stb only to
    // the addressed one (the genvar index is constant, so the field
    // selects are safe)
    // ------------------------------------------------------------

    for (genvar i = 0; i < NUM_SLAVES; i++) begin : g_slave_req
        assign s_o[i].cyc = m_i.cyc && in_range && (slave_idx == i);
        assign s_o[i].stb = m_i.stb && in_range && (slave_idx == i);
        assign s_o[i].we  = m_i.we;
        assign s_o[i].adr = reg_adr;
        assign s_o[i].dat = m_i.dat;
    end

    // ------------------------------------------------------------
    // Slaves -> master. The response select is REGISTERED with the strobe — the same edge
    // the slaves register their ack — like address_decoder's sel_target_q: the request
    // address reaches this bus combinationally from the CPU (the PC), and ack/err steer
    // the trap logic (mem_fault / irq_take / redirect and the trap-CSR mux selects), so a
    // combinational mux select here puts the whole bus decode inside the redirect path
    // (that build measured 88.3 MHz). Registered, the response routing depends only on
    // flops; the request-side decode above stays combinational (it ends at the slaves'
    // own registers). Slice the array with the variable index first, then constant field
    // selects (iverilog).
    // ------------------------------------------------------------

    logic [2:0] sel_idx_q;
    logic       in_range_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sel_idx_q  <= '0;
            in_range_q <= 1'b0;
        end else if (m_i.cyc && m_i.stb) begin
            sel_idx_q  <= slave_idx;
            in_range_q <= in_range;
        end
    end

    wb_pkg::slave_resp_t s_sel;
    always_comb s_sel = s_i[sel_idx_q];

    // the unmapped ERR, registered like an ack (see the header)
    logic unmapped_q;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            unmapped_q <= 1'b0;
        else
            unmapped_q <= m_i.cyc && m_i.stb && !in_range;
    end

    always_comb begin
        m_o = '0;

        if (in_range_q) begin
            m_o.dat = s_sel.dat;
            m_o.ack = s_sel.ack;
            m_o.err = s_sel.err;
        end else begin
            m_o.err = unmapped_q; // terminate the transaction so the CPU cannot hang
        end
    end

endmodule
