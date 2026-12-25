// The LED as a wishbone slave.
//
// address 0x0: leds[0]
// address 0x4: leds[1]
// address 0x8: leds[2]
// address 0xC: leds[3]
// address 0x10: leds[4]
// address 0x14: leds[5]
// address 0x18: leds[6]
// address 0x1C: leds[7]
//
// One word (4 bytes) per access, and only bit 0 of it is written: a write
// sets the LED the word address selects to dat[0] and ignores the other 31
// bits; a read returns {31'b0, leds[n]}. req_i.adr is the word address
// inside the slot (SoC address bits [19:2]): LED n is at adr = n, so byte
// address 4 * n. adr 8 and above are answered with ERR and leave the LEDs
// alone.
//
// The request is taken at the strobe (cyc && stb); ack / err follow in the
// next cycle, from flip-flops, as wb_intercon.sv requires (no response in
// the request cycle).

module wb_leds (
    input  logic        clk,
    input  logic        rst_n,

    // the wishbone slave side
    input  wb_pkg::slave_req_t  req_i,
    output wb_pkg::slave_resp_t resp_o,

    // to the pins:
    output logic [7:0] leds
);

    logic strobe;
    logic in_range;
    logic sel_q;        // the strobed request is answered this cycle
    logic in_range_q;
    logic rdata_q;

    assign strobe   = req_i.cyc && req_i.stb;
    assign in_range = (req_i.adr[17:3] == '0);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            leds       <= '0;
            sel_q      <= 1'b0;
            in_range_q <= 1'b0;
            rdata_q    <= 1'b0;
        end else begin
            sel_q <= strobe;
            if (strobe) begin
                in_range_q <= in_range;
                rdata_q    <= leds[req_i.adr[2:0]];
                if (req_i.we && in_range)
                    leds[req_i.adr[2:0]] <= req_i.dat[0];
            end
        end
    end

    always_comb begin
        resp_o     = '0;
        resp_o.dat = {31'b0, rdata_q};
        resp_o.ack = sel_q && in_range_q;
        resp_o.err = sel_q && !in_range_q;
    end

endmodule
