// Wishbone Classic bus master: turns one read / write request into one
// Classic cycle and sends it to a slave through wb_intercon.
//
// Request handshake: rd_req / wr_req are one-cycle pulses and must be low
// again by the cycle after done / err -- a request still high when this
// module is back in S_IDLE starts another transaction (read wins if both
// are high). addr / wdata must be valid in the cycle of the request.
//
//   rd_req + addr           read 4 bytes: rdata is valid with done
//   wr_req + addr + wdata   write 4 bytes: done means the slave acknowledged
//   done / err              one-cycle pulse: the slave's ACK / ERR. An address
//                           outside a slave's own range, or a slot without a
//                           slave (terminated with ERR by wb_intercon), is err
//
// Classic Cycle (see wb_intercon.sv): stb is a one-cycle request strobe and
// cyc stays up until the response (ack or err). A slave answers the cycle
// after the strobe, or later; it never answers in the request cycle.
//
// Address: addr is a SoC byte address (4-byte aligned); adr = addr[22:2] is
// the word address:
//
//   adr[20:18] : slave index (8 slots)
//   adr[17:0]  : word address inside slave

module wb_master (
    input  logic        clk,
    input  logic        rst_n,

    // the request side:
    input  logic        rd_req,
    input  logic        wr_req,
    input  logic [31:0] addr,
    input  logic [31:0] wdata,
    output logic        busy,
    output logic [31:0] rdata,
    output logic        done,
    output logic        err,

    // the wishbone side:
    output wb_pkg::master_req_t  m_o,
    input  wb_pkg::master_resp_t m_i
);

    typedef enum logic [2:0] {
        S_IDLE,   // ready for a request
        S_REQ,    // cyc = stb = 1: the one-cycle request strobe
        S_WAIT,   // cyc = 1, stb = 0: waiting for ack / err
        S_DONE,   // one-cycle done
        S_ERR     // one-cycle err
    } state_t;

    state_t       state;
    logic         we_q;
    logic [20:0]  adr_q;
    logic [31:0]  dat_q;

    assign busy = (state != S_IDLE);
    assign done = (state == S_DONE);
    assign err  = (state == S_ERR);

    always_comb begin
        m_o     = '0;
        m_o.cyc = (state == S_REQ) || (state == S_WAIT);
        m_o.stb = (state == S_REQ);
        m_o.we  = we_q;
        m_o.adr = adr_q;
        m_o.dat = dat_q;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            we_q  <= 1'b0;
            adr_q <= '0;
            dat_q <= '0;
            rdata <= '0;
        end else begin
            case (state)
                // the request is latched here, so the bus sees it stable for the whole cycle
                S_IDLE: begin
                    if (rd_req || wr_req) begin
                        we_q  <= wr_req && !rd_req;
                        adr_q <= addr[22:2];
                        dat_q <= wdata;
                        state <= S_REQ;
                    end
                end

                S_REQ: state <= S_WAIT;

                S_WAIT: begin
                    if (m_i.ack) begin
                        rdata <= m_i.dat;
                        state <= S_DONE;
                    end else if (m_i.err) begin
                        state <= S_ERR;
                    end
                end

                S_DONE: state <= S_IDLE;

                S_ERR: state <= S_IDLE;

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
