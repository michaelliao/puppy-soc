// 80x25 character buffer (2000 x 16-bit), simple dual-port.
//   port A : write   (clocked by wrclock)
//   port B : read    (clocked by rdclock, READ_LATENCY cycles)
//
// Synthesis (VENDOR_GOWIN): wraps the Gowin_SDP IP (init from screen.mi).
// READ_LATENCY must match the IP's read mode:
//   READ_MODE = 1'b0 (bypass)   -> READ_LATENCY = 1   (current IP config)
//   READ_MODE = 1'b1 (pipeline) -> READ_LATENCY = 2
//
// Simulation (no vendor macro): pure-RTL inferred BRAM initialised from
// INIT_FILE via $readmemh. rdaddress is registered on rdclock; with
// READ_LATENCY = 2 an extra output register follows, mirroring the Gowin
// pipeline mode.

`include "config.svh"

module ram_buffer #(
    parameter int ADDR_W       = 11,
    parameter int DATA_W       = 16,
    parameter int DEPTH        = 2000,
    parameter int READ_LATENCY = 1,           // 1 or 2, see above
    parameter     INIT_FILE    = "screen.hex" // sim only; "" skips init
) (
    input  logic [DATA_W-1:0] data,
    input  logic [ADDR_W-1:0] rdaddress,
    input  logic              rdclock,
    input  logic [ADDR_W-1:0] wraddress,
    input  logic              wrclock,
    input  logic              wren,
    output logic [DATA_W-1:0] q
);

`ifdef VENDOR_GOWIN

    Gowin_SDP_16x2000 u_gowin_ram_sdp (
        // Port A: write
        .clka   (wrclock),
        .cea    (wren),
        .ada    (wraddress),
        .din    (data),
        // Port B: read
        .clkb   (rdclock),
        .ceb    (1'b1),
        .oce    (1'b1),   // output register enable (only used in pipeline mode)
        .adb    (rdaddress),
        .dout   (q),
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

    logic [ADDR_W-1:0] rdaddr_reg;
    always_ff @(posedge rdclock) begin
        rdaddr_reg <= rdaddress;
    end

    if (READ_LATENCY == 2) begin : g_out_reg
        logic [DATA_W-1:0] q_reg;
        always_ff @(posedge rdclock) begin
            q_reg <= mem[rdaddr_reg];
        end
        assign q = q_reg;
    end else begin : g_no_out_reg
        assign q = mem[rdaddr_reg];
    end

`endif

endmodule
