// DDR3 controller: 64-byte block read / write on top of the Gowin DDR3 IP.
//
// Clocking:
//
//   sys_clk (50 MHz) -> ddr_pll -> memory_clk (400 MHz, HCLK to DDR3 PHY)
//   sys_clk, memory_clk, pll_lock, rst_n -> DDR3 IP -> ddr_rw_clk (100 MHz)
//
// Everything on the user port below is synchronous to ddr_rw_clk and is
// reset by ddr_rst_n (released by the IP after its own reset sequence).
//
// User port, one 64-byte block per command, address is a DDR *byte*
// address (bits [5:0] are ignored, i.e. the block is 64-byte aligned;
// bits [31:28] are ignored, the device is 256 MB):
//
//   ddr_ready  1 when calibration is complete and no command is running.
//              A command is accepted in a cycle where ddr_ready == 1 and
//              rd_req or wr_req is 1 (rd_req wins if both are set).
//   read       rd_req + addr. The 64 bytes come back later as 16
//              consecutive beats of 32 bits on rd_data while rd_valid = 1,
//              lowest address first; within a beat the lowest address is
//              in rd_data[7:0] (little endian).
//   write      wr_req + addr + wr_data. wr_data[7:0] is the byte at the
//              lowest address. wr_data is sampled in the cycle of wr_req.
//              The command is done (ddr_ready returns) once all four
//              bursts are accepted by the IP; a later read of the same
//              block returns the new data (the IP orders them).
//
// At clk_ratio = 1:4 the IP data bus is 128 bits and one BL8 burst is one
// user-clock cycle of wr_data / rd_data, so 64 bytes = four bursts. The IP
// address counts 16-bit DQ words, so a BL8 burst advances it by 8, and
// byte address B maps to IP address B >> 1.
//
// Handshake: cmd_en / wr_data_en / wr_data_end are combinational and
// gated by their ready signals, as in the Gowin reference design (see
// ddr/rtl/top.sv): registering them one cycle behind ready can lose
// transfers when the IP de-asserts ready briefly. All four bursts of a
// block are staged in data_buf before the first command fires and are
// then issued back to back.

module ddr_ctrl (
    input  logic         sys_clk, // 50 MHz system clock
    input  logic         rst_n,

    output logic         ddr_rw_clk, // 100 MHz DDR clock for r/w DDR (from the IP)
    output logic         ddr_rst_n,  // reset for the ddr_rw_clk domain, active low

    // user port (ddr_rw_clk domain):
    output logic         ddr_ready,  // calibrated and idle, accepts rd_req / wr_req
    input  logic [31:0]  addr,       // byte address, 64-byte aligned
    input  logic         rd_req,
    output logic [31:0]  rd_data,
    output logic         rd_valid,
    input  logic         wr_req,
    input  logic [511:0] wr_data,

    // DDR3 SDRAM pins (passthrough to the IP).
    // Row = 14 bits on this board, so the address bus is A[13:0]; bank = 3.
    output logic [13:0]  O_ddr_addr,
    output logic [2:0]   O_ddr_ba,
    output logic         O_ddr_cs_n,
    output logic         O_ddr_ras_n,
    output logic         O_ddr_cas_n,
    output logic         O_ddr_we_n,
    output logic         O_ddr_clk_p,
    output logic         O_ddr_clk_n,
    output logic         O_ddr_cke,
    output logic         O_ddr_odt,
    output logic         O_ddr_reset_n,
    output logic [1:0]   O_ddr_dqm,
    inout  wire  [15:0]  IO_ddr_dq,
    inout  wire  [1:0]   IO_ddr_dqs_p,
    inout  wire  [1:0]   IO_ddr_dqs_n
);

    // --- protocol ---
    localparam int N_BURSTS = 4;   // 4 * 16 B = 64 B
    localparam int N_BEATS  = 16;  // 16 * 4 B = 64 B on rd_data

    // cmd encoding per Gowin DDR3 IP table 4-1, cross-checked against the
    // reference designs in ddr_sample/ywd/ddr3_rw.v and
    // DDR3_MC_PHY_1vs4/project/src/ddrtest.v: WRITE=3'b000, READ=3'b001.
    localparam logic [2:0] CMD_WRITE = 3'b000;
    localparam logic [2:0] CMD_READ  = 3'b001;

    // --- clocking ---
    logic memory_clk; // 400 MHz DDR clock
    logic pll_lock;
    logic pll_stop;   // DDR IP -> ddr_pll: stop/restart memory_clk
    logic ddr_rst;    // active-high global reset from the IP
    logic init_calib_complete;

    assign ddr_rst_n = ~ddr_rst;

    ddr_pll u_ddr_pll (
        .clk50m  (sys_clk),
        .rst_n   (rst_n),
        .pll_stop(pll_stop),
        .clk400m (memory_clk),
        .pll_lock(pll_lock)
    );

    // --- DDR3 IP user interface ---
    logic [2:0]   cmd;
    logic         cmd_en;
    logic         cmd_ready;
    logic [27:0]  ip_addr;
    logic         wr_data_rdy;
    logic [127:0] ip_wr_data;
    logic         wr_data_en;
    logic         wr_data_end;
    logic [127:0] ip_rd_data;
    logic         rd_data_valid;
    logic         rd_data_end;
    logic         sr_ack;
    logic         ref_ack;

    Gowin_DDR3_Memory_Interface_Top u_ddr3 (
        .clk                (sys_clk),
        .memory_clk         (memory_clk),
        .pll_lock           (pll_lock),
        .pll_stop           (pll_stop),
        .rst_n              (rst_n),
        .clk_out            (ddr_rw_clk),
        .ddr_rst            (ddr_rst),
        .init_calib_complete(init_calib_complete),
        .cmd_ready          (cmd_ready),
        .cmd                (cmd),
        .cmd_en             (cmd_en),
        .addr               (ip_addr),
        .wr_data_rdy        (wr_data_rdy),
        .wr_data            (ip_wr_data),
        .wr_data_en         (wr_data_en),
        .wr_data_end        (wr_data_end),
        .wr_data_mask       (16'h0000), // write every byte
        .rd_data            (ip_rd_data),
        .rd_data_valid      (rd_data_valid),
        .rd_data_end        (rd_data_end),
        .sr_req             (1'b0),     // no self-refresh
        .ref_req            (1'b0),     // no manual user refresh
        .sr_ack             (sr_ack),
        .ref_ack            (ref_ack),
        .burst              (1'b1),     // OTF select; don't-care at clk_ratio=1:4
        .O_ddr_addr         (O_ddr_addr),
        .O_ddr_ba           (O_ddr_ba),
        .O_ddr_cs_n         (O_ddr_cs_n),
        .O_ddr_ras_n        (O_ddr_ras_n),
        .O_ddr_cas_n        (O_ddr_cas_n),
        .O_ddr_we_n         (O_ddr_we_n),
        .O_ddr_clk          (O_ddr_clk_p),
        .O_ddr_clk_n        (O_ddr_clk_n),
        .O_ddr_cke          (O_ddr_cke),
        .O_ddr_odt          (O_ddr_odt),
        .O_ddr_reset_n      (O_ddr_reset_n),
        .O_ddr_dqm          (O_ddr_dqm),
        .IO_ddr_dq          (IO_ddr_dq),
        .IO_ddr_dqs         (IO_ddr_dqs_p),
        .IO_ddr_dqs_n       (IO_ddr_dqs_n)
    );

    // --- block FSM ---
    //
    //   S_IDLE    wait for rd_req / wr_req (ddr_ready = calibrated)
    //   S_WR      fire 4 BL8 writes back to back from data_buf
    //   S_RD      issue 4 BL8 reads; capture the 4 beats into data_buf
    //             as rd_data_valid pulses arrive (in command order)
    //   S_RD_OUT  shift data_buf out, 32 bits per cycle, 16 cycles
    //
    // data_buf holds the 64-byte block, byte 0 (lowest address) at
    // data_buf[7:0]; burst N is data_buf[N*128 +: 128], which puts byte 0
    // of each burst at the LSB of the 128-bit beat (the IP's convention).
    typedef enum logic [1:0] {
        S_IDLE,
        S_WR,
        S_RD,
        S_RD_OUT
    } state_t;

    state_t       state;
    logic [511:0] data_buf;
    logic [2:0]   issue_cnt;   // 0..4, bursts issued
    logic [2:0]   recv_cnt;    // 0..4, read beats captured
    logic [3:0]   beat_cnt;    // 0..15, rd_data beats sent

    assign ddr_ready = (state == S_IDLE) && init_calib_complete;

    logic wr_fire;
    logic rd_fire;

    assign wr_fire     = (state == S_WR) && (issue_cnt < 3'(N_BURSTS)) && cmd_ready && wr_data_rdy;
    assign rd_fire     = (state == S_RD) && (issue_cnt < 3'(N_BURSTS)) && cmd_ready;

    assign cmd_en      = wr_fire || rd_fire;
    assign cmd         = (state == S_RD) ? CMD_READ : CMD_WRITE;
    assign ip_wr_data  = data_buf[issue_cnt[1:0]*128 +: 128];
    assign wr_data_en  = wr_fire;
    assign wr_data_end = wr_fire;

    assign rd_valid    = (state == S_RD_OUT);
    assign rd_data     = data_buf[31:0];

    always_ff @(posedge ddr_rw_clk or negedge ddr_rst_n) begin
        if (!ddr_rst_n) begin
            state     <= S_IDLE;
            data_buf  <= '0;
            ip_addr   <= '0;
            issue_cnt <= '0;
            recv_cnt  <= '0;
            beat_cnt  <= '0;
        end else begin
            case (state)
                S_IDLE: begin
                    issue_cnt <= '0;
                    recv_cnt  <= '0;
                    beat_cnt  <= '0;
                    // rank 0, 16-bit word address of the 64-byte block
                    ip_addr   <= {1'b0, addr[27:6], 5'b0};
                    if (ddr_ready && rd_req) begin
                        state    <= S_RD;
                    end else if (ddr_ready && wr_req) begin
                        data_buf <= wr_data;
                        state    <= S_WR;
                    end
                end

                S_WR: begin
                    // No write completion is reported by the IP: accepted
                    // by the controller counts as done.
                    if (issue_cnt == 3'(N_BURSTS)) begin
                        state <= S_IDLE;
                    end else if (wr_fire) begin
                        issue_cnt <= issue_cnt + 3'd1;
                        ip_addr   <= ip_addr + 28'd8;
                    end
                end

                S_RD: begin
                    // Reads are pipelined: issue_cnt and recv_cnt advance
                    // independently because of the IP's read latency.
                    if (rd_fire) begin
                        issue_cnt <= issue_cnt + 3'd1;
                        ip_addr   <= ip_addr + 28'd8;
                    end
                    if (rd_data_valid && (recv_cnt < 3'(N_BURSTS))) begin
                        data_buf[recv_cnt[1:0]*128 +: 128] <= ip_rd_data;
                        recv_cnt <= recv_cnt + 3'd1;
                    end
                    if ((issue_cnt == 3'(N_BURSTS)) && (recv_cnt == 3'(N_BURSTS)))
                        state <= S_RD_OUT;
                end

                S_RD_OUT: begin
                    // rd_data is data_buf[31:0]; shift the next beat down.
                    data_buf <= data_buf >> 32;
                    beat_cnt <= beat_cnt + 4'd1;
                    if (beat_cnt == 4'(N_BEATS - 1))
                        state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
