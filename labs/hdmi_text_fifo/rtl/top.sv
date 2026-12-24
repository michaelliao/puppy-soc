// HDMI (DVI) 80x25 text-mode display.
//
// clk_soc and clk_vga generate the soc clock (100 MHz) and the pixel /
// serializer clocks (25 / 125 MHz) from the 50 MHz board clock.
// display_engine renders the screen and streams its char data from
// ram_buffer, which stands in for DDR (64-byte burst reads, READ_LATENCY
// cycles of read latency) and runs on soc_clk.
// See display_engine.sv for the clocking and the FIFO prefetch scheme.

module top (
    input  logic       sys_clk,
    input  logic       sys_rst_n,
    output logic       tmds_clk_p,
    output logic       tmds_clk_n,
    output logic [2:0] tmds_data_p,
    output logic [2:0] tmds_data_n
);

    localparam int ADDR_W       = 12;  // 4 KB, byte address
    localparam int DATA_W       = 32;
    localparam int BURST_LEN    = 16;  // 16 x 32-bit = 64-byte burst
    localparam int READ_LATENCY = 10;  // simulated DDR read latency

    logic              soc_clk;
    logic              soc_lock;
    logic              vga_clk;
    logic              vga_clk5x;
    logic              vga_lock;
    logic              rst_n;

    logic              data_ready;
    logic              data_req;
    logic [ADDR_W-1:0] data_addr;
    logic [DATA_W-1:0] data_q;
    logic              data_valid;

    clk_soc u_clk_soc (
        .clkin   (sys_clk),
        .rst_n   (sys_rst_n),
        .lock    (soc_lock),
        .soc_clk (soc_clk)
    );

    clk_vga u_clk_vga (
        .clkin     (sys_clk),
        .rst_n     (sys_rst_n),
        .lock      (vga_lock),
        .vga_clk   (vga_clk),
        .vga_clk5x (vga_clk5x)
    );

    // Hold the design in reset until both PLLs have locked.
    assign rst_n = sys_rst_n & soc_lock & vga_lock;

    display_engine #(
        .ADDR_W    (ADDR_W),
        .BURST_LEN (BURST_LEN)
    ) u_display_engine (
        .soc_clk     (soc_clk),
        .vga_clk     (vga_clk),
        .vga_clk5x   (vga_clk5x),
        .rst_n       (rst_n),
        .data_ready  (data_ready),
        .data_req    (data_req),
        .data_addr   (data_addr),
        .data_in     (data_q),
        .data_valid  (data_valid),
        .tmds_clk_p  (tmds_clk_p),
        .tmds_clk_n  (tmds_clk_n),
        .tmds_data_p (tmds_data_p),
        .tmds_data_n (tmds_data_n)
    );

    ram_buffer #(
        .ADDR_W       (ADDR_W),
        .BURST_LEN    (BURST_LEN),
        .READ_LATENCY (READ_LATENCY)
    ) u_ram_buffer (
        .rdclock   (soc_clk),
        .rst_n     (sys_rst_n),  // only clears the burst address generator
        .rd_ready  (data_ready),
        .rd_req    (data_req),
        .rd_addr   (data_addr),
        .q         (data_q),
        .q_valid   (data_valid),
        // write port unused (static screen):
        .wrclock   (soc_clk),
        .data      ('0),
        .wraddress ('0),
        .wren      (1'b0)
    );

endmodule
