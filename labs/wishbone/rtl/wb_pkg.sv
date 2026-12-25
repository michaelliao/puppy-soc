
package wb_pkg;
    // ----------------------------------------------------------------
    // Wishbone master -> bus
    // ----------------------------------------------------------------
    typedef struct packed {
        logic        cyc;
        logic        stb;
        logic        we;
        logic [20:0] adr;   // word address = SoC addr[22:2]
        logic [31:0] dat;
    } master_req_t;


    // ----------------------------------------------------------------
    // Wishbone bus -> master
    // ----------------------------------------------------------------
    typedef struct packed {
        logic [31:0] dat;
        logic        ack;
        logic        err;
    } master_resp_t;


    // ----------------------------------------------------------------
    // Wishbone bus -> slave: what one slave sees. cyc/stb are already
    // one-hot decoded for it, and adr is the word address inside its own
    // 1 MiB slot (SoC addr[19:2]), not the whole-bus address.
    // ----------------------------------------------------------------
    typedef struct packed {
        logic        cyc;
        logic        stb;
        logic        we;
        logic [17:0] adr;
        logic [31:0] dat;
    } slave_req_t;


    // ----------------------------------------------------------------
    // Wishbone slave -> bus
    // ----------------------------------------------------------------
    typedef struct packed {
        logic [31:0] dat;
        logic        ack;
        logic        err;
    } slave_resp_t;
endpackage
