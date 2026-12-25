// The 4K SRAM as a wishbone slave
//
// address 0x0: mem[0]
// address 0x4: mem[1]
// address 0x8: mem[2]
// ...
//
// One word (4 bytes) per access. req_i.adr is the word address inside the
// slot (SoC address bits [19:2]): mem[0:1023] is adr[9:0], byte address
// 0x000..0xFFF. Anything above that is answered with ERR and leaves the
// memory alone.
//
// The request is taken at the strobe (cyc && stb): a write lands in mem at
// once, a read registers the word. ack / err follow in the next cycle, from
// flip-flops, as wb_intercon.sv requires (no response in the request cycle).

module wb_sram (
    input  logic        clk,
    input  logic        rst_n,

    input  wb_pkg::slave_req_t  req_i,
    output wb_pkg::slave_resp_t resp_o
);

    logic [31:0] mem [0:1023];

    logic        strobe;
    logic        in_range;
    logic        sel_q;        // the strobed request is answered this cycle
    logic        in_range_q;
    logic [31:0] rdata_q;

    assign strobe   = req_i.cyc && req_i.stb;
    assign in_range = (req_i.adr[17:10] == '0);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sel_q      <= 1'b0;
            in_range_q <= 1'b0;
            rdata_q    <= '0;
        end else begin
            sel_q <= strobe;
            if (strobe) begin
                in_range_q <= in_range;
                rdata_q    <= mem[req_i.adr[9:0]];
                if (req_i.we && in_range)
                    mem[req_i.adr[9:0]] <= req_i.dat;
            end
        end
    end

    always_comb begin
        resp_o     = '0;
        resp_o.dat = rdata_q;
        resp_o.ack = sel_q && in_range_q;
        resp_o.err = sel_q && !in_range_q;
    end

endmodule
