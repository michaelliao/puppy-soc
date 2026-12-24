// HDMI (DVI) display, frame buffer in DDR3: 80x25 text mode (4 KB frame
// buffer) or 640x480 graphics mode (4 bytes per pixel RGBX, 1200 KB).
//
// ddr_ctrl wraps the DDR3 IP and its PLL (50 MHz sys_clk -> 400 MHz
// memory clock -> DDR3 IP -> 100 MHz user clock). That 100 MHz user clock
// is soc_clk, which also runs the display engine's fetch side.
// clk_vga generates the pixel / serializer clocks (25 / 125 MHz).
//
// display_engine streams its frame data from DDR in 64-byte bursts, from
// the frame buffer at fb_addr. See display_engine.sv for the clocking
// and the FIFO prefetch scheme.
//
// uart_cmd takes commands on the UART (921600 8-N-1, see uart_cmd.sv):
// read / write a 64-byte DDR block, set fb_addr, start_line and the
// display mode, set the text-mode cursor, and play audio (copy 1024 bytes
// of PCM samples from DDR into display_engine's audio FIFO). Until the
// host writes the frame buffer, the screen shows whatever the DDR holds
// at FB_ADDR after power-up.
//
// display_engine and uart_cmd share ddr_ctrl's block port through a fixed
// priority arbiter: the display fetch wins (it must keep its FIFO fed),
// uart_cmd's request is accepted in a cycle where ddr_ready is 1 and the
// display does not request. ddr_ctrl runs one command at a time, so the
// read beats go to whoever issued the last command (owner_uart).

module top #(
    parameter logic [31:0] FB_ADDR       = 32'h0,       // initial frame buffer address
    parameter int          BAUD_RATE     = 921600,
    parameter int          TIMEOUT_TICKS = 100_000_000 / 100  // 10 ms at soc_clk
) (
    input  logic        sys_clk,
    input  logic        sys_rst_n,

    // UART pins:
    input  logic        rx,
    output logic        tx,

    // DDR3 SDRAM pins (passthrough to the IP).
    // Row = 14 bits on this board, so the address bus is A[13:0]; bank = 3.
    output logic [13:0] O_ddr_addr,
    output logic [2:0]  O_ddr_ba,
    output logic        O_ddr_cs_n,
    output logic        O_ddr_ras_n,
    output logic        O_ddr_cas_n,
    output logic        O_ddr_we_n,
    output logic        O_ddr_clk_p,
    output logic        O_ddr_clk_n,
    output logic        O_ddr_cke,
    output logic        O_ddr_odt,
    output logic        O_ddr_reset_n,
    output logic [1:0]  O_ddr_dqm,
    inout  wire  [15:0] IO_ddr_dq,
    inout  wire  [1:0]  IO_ddr_dqs_p,
    inout  wire  [1:0]  IO_ddr_dqs_n,

    // HDMI output pins:
    output logic        tmds_clk_p,
    output logic        tmds_clk_n,
    output logic [2:0]  tmds_data_p,
    output logic [2:0]  tmds_data_n
);

    logic         soc_clk;    // 100 MHz from the DDR IP
    logic         soc_rst_n;  // DDR IP user reset
    logic         vga_clk;    // 25 MHz pixel clock
    logic         vga_clk5x;  // 125 MHz TMDS clock
    logic         vga_lock;
    logic         rst_n;

    // ddr_ctrl user port (soc_clk domain):
    logic         ddr_ready;
    logic [31:0]  ddr_addr;
    logic         ddr_rd_req;
    logic [31:0]  ddr_rd_data;
    logic         ddr_rd_valid;
    logic         ddr_wr_req;
    logic [511:0] ddr_wr_data;

    // display_engine side of the arbiter (read only):
    logic         disp_ready;
    logic         disp_req;
    logic [31:0]  disp_addr;
    logic         disp_valid;

    // uart_cmd side of the arbiter:
    logic         uart_ready;
    logic [31:0]  uart_addr;
    logic         uart_rd_req;
    logic         uart_rd_valid;
    logic         uart_wr_req;

    // fb_addr register write port (soc_clk domain):
    logic         fb_addr_we;
    logic [31:0]  fb_addr_wdata;
    logic [31:0]  fb_addr;

    // Hardware scroll and display mode, set by uart_cmd (soc_clk domain):
    logic [4:0]   start_line;
    logic         mode;

    // Text cursor, set by uart_cmd (soc_clk domain):
    gpu_pkg::cursor_t      cursor;

    // Audio FIFO write port, uart_cmd -> display_engine (soc_clk domain):
    logic         audio_wr_en;
    logic [31:0]  audio_wr_data;
    logic         audio_almost_full;

    // ------------------------------------------------------------------
    // DDR port arbiter: display first, then uart_cmd.
    // ------------------------------------------------------------------
    logic owner_uart;   // the running / last ddr_ctrl command is uart_cmd's

    assign disp_ready   = ddr_ready;
    assign uart_ready   = ddr_ready && !disp_req;

    assign ddr_addr     = disp_req ? disp_addr : uart_addr;
    assign ddr_rd_req   = disp_req || uart_rd_req;
    assign ddr_wr_req   = !disp_req && uart_wr_req;

    always_ff @(posedge soc_clk or negedge soc_rst_n) begin
        if (!soc_rst_n)
            owner_uart <= 1'b0;
        else if (ddr_ready && (ddr_rd_req || ddr_wr_req))
            owner_uart <= !disp_req;
    end

    assign disp_valid    = ddr_rd_valid && !owner_uart;
    assign uart_rd_valid = ddr_rd_valid &&  owner_uart;

    clk_vga u_clk_vga (
        .clkin     (sys_clk),
        .rst_n     (sys_rst_n),
        .lock      (vga_lock),
        .vga_clk   (vga_clk),
        .vga_clk5x (vga_clk5x)
    );

    ddr_ctrl u_ddr_ctrl (
        .sys_clk      (sys_clk),
        .rst_n        (sys_rst_n),
        .ddr_rw_clk   (soc_clk),
        .ddr_rst_n    (soc_rst_n),
        .ddr_ready    (ddr_ready),
        .addr         (ddr_addr),
        .rd_req       (ddr_rd_req),
        .rd_data      (ddr_rd_data),
        .rd_valid     (ddr_rd_valid),
        .wr_req       (ddr_wr_req),
        .wr_data      (ddr_wr_data),
        .O_ddr_addr   (O_ddr_addr),
        .O_ddr_ba     (O_ddr_ba),
        .O_ddr_cs_n   (O_ddr_cs_n),
        .O_ddr_ras_n  (O_ddr_ras_n),
        .O_ddr_cas_n  (O_ddr_cas_n),
        .O_ddr_we_n   (O_ddr_we_n),
        .O_ddr_clk_p  (O_ddr_clk_p),
        .O_ddr_clk_n  (O_ddr_clk_n),
        .O_ddr_cke    (O_ddr_cke),
        .O_ddr_odt    (O_ddr_odt),
        .O_ddr_reset_n(O_ddr_reset_n),
        .O_ddr_dqm    (O_ddr_dqm),
        .IO_ddr_dq    (IO_ddr_dq),
        .IO_ddr_dqs_p (IO_ddr_dqs_p),
        .IO_ddr_dqs_n (IO_ddr_dqs_n)
    );

    // Hold the display in reset until the HDMI PLL has locked and the DDR
    // IP has released its user reset (soc_clk is running).
    assign rst_n = sys_rst_n & vga_lock & soc_rst_n;

    uart_cmd #(
        .CLK_FREQ_HZ   (100_000_000),
        .BAUD_RATE     (BAUD_RATE),
        .TIMEOUT_TICKS (TIMEOUT_TICKS)
    ) u_uart_cmd (
        .clk               (soc_clk),
        .rst_n             (soc_rst_n),
        .rx                (rx),
        .tx                (tx),
        .ddr_ready         (uart_ready),
        .ddr_addr          (uart_addr),
        .ddr_rd_req        (uart_rd_req),
        .ddr_rd_data       (ddr_rd_data),
        .ddr_rd_valid      (uart_rd_valid),
        .ddr_wr_req        (uart_wr_req),
        .ddr_wr_data       (ddr_wr_data),
        .fb_addr_we        (fb_addr_we),
        .fb_addr_wdata     (fb_addr_wdata),
        .start_line        (start_line),
        .mode              (mode),
        .cursor            (cursor),
        .audio_wr_en       (audio_wr_en),
        .audio_wr_data     (audio_wr_data),
        .audio_almost_full (audio_almost_full)
    );

    display_engine #(
        .ADDR_W        (32),
        .BURST_LEN     (16),
        .FB_ADDR_RESET (FB_ADDR)
    ) u_display_engine (
        .soc_clk           (soc_clk),
        .vga_clk           (vga_clk),
        .vga_clk5x         (vga_clk5x),
        .rst_n             (rst_n),
        .fb_addr_we        (fb_addr_we),
        .fb_addr_wdata     (fb_addr_wdata),
        .fb_addr           (fb_addr),
        .start_line        (start_line),
        .mode              (mode),
        .cursor            (cursor),
        .data_ready        (disp_ready),
        .data_req          (disp_req),
        .data_addr         (disp_addr),
        .data_in           (ddr_rd_data),
        .data_valid        (disp_valid),
        .audio_wr_en       (audio_wr_en),
        .audio_wr_data     (audio_wr_data),
        .audio_almost_full (audio_almost_full),
        .tmds_clk_p        (tmds_clk_p),
        .tmds_clk_n        (tmds_clk_n),
        .tmds_data_p       (tmds_data_p),
        .tmds_data_n       (tmds_data_n)
    );

endmodule
