/**
 * sdcard_ctrl.sv
 *
 * A simple SD card controller that reads and writes 512-byte block.
 *
 * Read:
 *   1. pulse req with wr = 0 and the block address
 *   2. sdcard -> sdcard_spi_driver -> mem
 *   3. after done, read 128 words from mem through the data port
 * Write:
 *   1. write 128 words into mem through the data port
 *   2. pulse req with wr = 1 and the block address
 *   3. mem -> sdcard_spi_driver -> sdcard
 *
 * The data port may only be used while busy == 0; during a transfer the
 * memory belongs to sdcard_spi_driver. Bytes are little-endian within a
 * word: byte 4*n+0 of the block is mem[n][7:0], byte 4*n+3 is mem[n][31:24].
 */

`include "config.svh"

module sdcard_ctrl #(
    parameter int POWER_WAIT_CYC = 100_000   // ~1 ms @ 100 MHz supply-ramp wait
) (
    input  logic        clk,        // 100MHz clock from spi_pll
    input  logic        rst_n,

    // block request / done handshake
    input  logic        req,        // 1-cycle pulse: start a transfer
    input  logic        wr,         // 1 = write block, 0 = read block
    input  logic [31:0] addr,       // block address
    output logic        busy,       // high while init or a transfer is in progress
    output logic        ready,      // high once init + capacity query completed
    output logic        done,       // 1-cycle pulse when read/write is done
    output logic        error,      // set on failure, cleared by the next req
    output logic [31:0] blocks,     // card size in 512-byte blocks (valid with ready)

    // read / write 512 bytes of data, 32-bit x 128 words
    input  logic        data_we,    // write data_wdata into mem[data_addr]
    input  logic [6:0]  data_addr,  // word index 0..127
    input  logic [31:0] data_wdata, // 32-bit data bus for 4 bytes at a time
    output logic [31:0] data_rdata, // mem[data_addr], valid one cycle after data_addr

    // sdcard pins:
    output logic        sd_clk,
    output logic        sd_cs_n,
    output logic        sd_mosi,
    input  logic        sd_miso
);

    localparam int BLOCK_SIZE = 512; // bytes
    localparam int DATA_WIDTH = 32;  // bits
    localparam int DATA_ROWS  = BLOCK_SIZE / (DATA_WIDTH / 8); // 128 rows of 4 bytes each

    // memery size: 4 bytes x 128 = 512 bytes
    logic [DATA_WIDTH-1:0] mem [DATA_ROWS-1:0];

    // ================================================================
    //  SPI driver (byte-wide view of mem)
    // ================================================================
    logic       buf_we;
    logic [8:0] buf_addr;
    logic [7:0] buf_din;
    logic [7:0] buf_dout;

    // ================================================================
    //  capacity query: once the driver finishes SD init (drv_ready), issue
    //  a CMD9 / CSD query and parse the block count out of the CSD.
    //  `ready` is only asserted to the user when the query succeeded; a
    //  failed query keeps ready low (the driver's sticky error flag stays
    //  visible on `error`, so top reports INITERR and halts).
    // ================================================================
    logic         drv_busy, drv_ready, drv_done, drv_error;
    logic [127:0] drv_csd;
    logic         csd_req;
    logic         ready_q;
    logic [31:0]  blocks_q;

    // CSD -> block count, straight from the SD physical layer spec
    // (512-byte block units):
    //   v1.0 SDSC : (C_SIZE+1) * 2^(C_SIZE_MULT+2) * 2^READ_BL_LEN bytes
    //   v2.0 SDHC : (C_SIZE+1) * 512 KB  ->  (C_SIZE+1) * 1024 blocks
    logic [31:0] csd_blocks;
    logic        csd_ok;

    always_comb begin
        if (drv_csd[127:126] == 2'b00) begin
            csd_blocks = (32'(drv_csd[73:62]) + 32'd1)
                         << (32'(drv_csd[49:47]) + 32'(drv_csd[83:80]) - 32'd7);
            csd_ok     = 1'b1;
        end else if (drv_csd[127:126] == 2'b01) begin
            csd_blocks = (32'(drv_csd[69:48]) + 32'd1) << 10;
            csd_ok     = 1'b1;
        end else begin
            csd_blocks = 32'd0;
            csd_ok     = 1'b0;
        end
    end

    typedef enum logic [1:0] {
        Q_INIT,     // wait for the driver's init to complete
        Q_QUERY,    // CMD9 in flight, wait for done
        Q_OK,       // sized: ready high, blocks valid
        Q_FAIL      // query failed: ready stays low
    } qstate_t;

    qstate_t qstate;

    // single-cycle request pulse: drv_ready rises once and stays high,
    // qstate leaves Q_INIT on the next edge
    assign csd_req = (qstate == Q_INIT) && drv_ready;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            qstate   <= Q_INIT;
            ready_q  <= 1'b0;
            blocks_q <= '0;
        end else begin
            case (qstate)
                Q_INIT:
                    if (drv_ready)
                        qstate <= Q_QUERY;
                Q_QUERY:
                    if (drv_done) begin
                        if (!drv_error && csd_ok) begin
                            blocks_q <= csd_blocks;
                            ready_q  <= 1'b1;
                            qstate   <= Q_OK;
                        end else begin
                            qstate <= Q_FAIL;
                        end
                    end
                default: ;   // Q_OK / Q_FAIL are terminal
            endcase
        end
    end

    assign busy   = drv_busy;
    assign done   = drv_done;
    assign error  = drv_error;
    assign ready  = ready_q;
    assign blocks = blocks_q;

    sdcard_spi_driver #(.POWER_WAIT_CYC(POWER_WAIT_CYC)) u_driver (
        .clk        (clk),
        .rst_n      (rst_n),
        .req        (req),
        .wr         (wr),
        .block_addr (addr),
        .busy       (drv_busy),
        .ready      (drv_ready),
        .done       (drv_done),
        .error      (drv_error),
        .csd_req    (csd_req),
        .csd        (drv_csd),
        .buf_we     (buf_we),
        .buf_addr   (buf_addr),
        .buf_din    (buf_din),
        .buf_dout   (buf_dout),
        .sd_clk     (sd_clk),
        .sd_cs_n    (sd_cs_n),
        .sd_mosi    (sd_mosi),
        .sd_miso    (sd_miso)
    );

    // ================================================================
    //  single-port memory with byte enables
    // ================================================================
    // The user and the driver never access mem at the same time, so one
    // port is shared: the driver owns it while busy, the user otherwise.
    // Driver byte writes use a one-hot byte enable; user writes all four.
    logic [6:0]  mem_addr;
    logic [3:0]  mem_be;
    logic [31:0] mem_wdata;
    logic [31:0] mem_rdata;
    logic [1:0]  byte_sel;   // buf_addr[1:0] registered with the read

    always_comb begin
        if (busy) begin
            mem_addr  = buf_addr[8:2];
            mem_be    = buf_we ? (4'b0001 << buf_addr[1:0]) : 4'b0000;
            mem_wdata = {4{buf_din}};
        end else begin
            mem_addr  = data_addr;
            mem_be    = {4{data_we}};
            mem_wdata = data_wdata;
        end
    end

    // Read only when not writing: this maps to the BRAM's normal write mode
    // (mem_rdata holds during a write). Reading on every cycle would infer
    // read-before-write mode, which Gowin place & route rejects (PA2122).
    // No user of the memory needs read data from a write cycle.
    always_ff @(posedge clk) begin
        if (|mem_be) begin
            for (int i = 0; i < 4; i++) begin
                if (mem_be[i])
                    mem[mem_addr][8*i +: 8] <= mem_wdata[8*i +: 8];
            end
        end else begin
            mem_rdata <= mem[mem_addr];
        end
        byte_sel <= buf_addr[1:0];
    end

    assign data_rdata = mem_rdata;
    assign buf_dout   = mem_rdata[8*byte_sel +: 8];

`ifndef VENDOR_GOWIN
    // simulation: zero the memory to avoid X states
    initial begin
        for (int i = 0; i < DATA_ROWS; i++) begin
            mem[i] = '0;
        end
    end
`endif

endmodule
