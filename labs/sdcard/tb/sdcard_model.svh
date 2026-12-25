`timescale 1ns/1ps

// ====================================================================
//  Behavioral SD-card model — SPI mode (mode 0), simulation only.
//
//  Implements just enough of the SPI-mode protocol to exercise
//  spi_user_interface end-to-end:
//      init : CMD0, CMD8, CMD55 + ACMD41 (ready on the 2nd try), CMD58,
//             CMD9 SEND_CSD (v2.0 CSD built from CAPACITY_BLOCKS)
//      data : CMD17 single-block read, CMD24 single-block write
//
//  Storage is a single 512-byte block; the block address in the command
//  is accepted but ignored. A testbench may peek/poke `mem` through a
//  hierarchical reference (e.g. card.mem[i]).
//
//  SPI mode 0: MOSI is sampled on the rising edge of sd_clk; MISO is
//  updated on the falling edge. Bytes are MSB-first.
// ====================================================================

`ifndef SDCARD_MODEL_SVH
`define SDCARD_MODEL_SVH

module sdcard_model #(
    parameter logic [31:0] CAPACITY_BLOCKS = 32'h07E0_0000   // ~68 GB
) (
    input  logic sd_clk,
    input  logic sd_cs_n,
    input  logic sd_mosi,
    output logic sd_miso
);

    // ---- 512-byte block storage ----
    logic [7:0] mem [0:511];

    // ---- CSD v2.0 register image, built from CAPACITY_BLOCKS ----
    logic [127:0] csd;

    // ---- response stream (what the card will clock out on MISO) ----
    logic [7:0] resp [0:1023];
    integer     resp_len;
    integer     resp_ptr;

    // ---- bit/byte machinery ----
    logic [7:0] rx_sh;        // MOSI receive shift register
    logic [7:0] miso_sh;      // MISO transmit shift register
    logic [7:0] tx_for_next;  // byte to drive during the NEXT 8-clock window
    integer     bitcnt;       // 0..7 within the current byte

    // ---- byte-level FSM phases ----
    localparam integer ST_CMD     = 0;   // collecting a 6-byte command
    localparam integer ST_SEND    = 1;   // streaming the response
    localparam integer ST_WR_WAIT = 2;   // waiting for the write data token
    localparam integer ST_WR_DATA = 3;   // receiving 512 write-data bytes
    localparam integer ST_WR_CRC  = 4;   // receiving 2 write-data CRC bytes

    integer     phase;
    integer     after_resp;   // phase to enter once the response is fully sent
    logic [7:0] cmd_buf [0:5];
    integer     cmd_ptr;
    integer     wr_ptr;
    integer     crc_ptr;
    integer     acmd41_count;

    // MISO is driven only while the card is selected; idle high otherwise
    assign sd_miso = sd_cs_n ? 1'b1 : miso_sh[7];

    initial begin
        bitcnt       = 0;
        rx_sh        = 8'h00;
        miso_sh      = 8'hFF;
        tx_for_next  = 8'hFF;
        phase        = ST_CMD;
        after_resp   = ST_CMD;
        cmd_ptr      = 0;
        resp_len     = 0;
        resp_ptr     = 0;
        wr_ptr       = 0;
        crc_ptr      = 0;
        acmd41_count = 0;
        for (int i = 0; i < 512; i++)  mem[i]  = 8'h00;
        for (int i = 0; i < 1024; i++) resp[i] = 8'hFF;

        // CSD v2.0 (SDHC/SDXC): C_SIZE at bits [69:48], capacity
        // (C_SIZE+1)*1024 blocks of 512 B.  Other fields plausible but
        // ignored by the driver.
        csd[127:120] = 8'h40;    // CSD_STRUCTURE = 01 (v2.0)
        csd[119:112] = 8'h0E;    // TAAC
        csd[111:104] = 8'h00;    // NSAC
        csd[103:96]  = 8'h32;    // TRAN_SPEED
        csd[95:84]   = 12'h5B5;  // CCC
        csd[83:80]   = 4'h9;     // READ_BL_LEN = 512 B
        csd[79:74]   = 6'b111111;
        csd[73:70]   = 4'h0;     // reserved
        csd[69:48]   = (CAPACITY_BLOCKS >> 10) - 32'd1;
        csd[47:0]    = 48'h0;
    end

    // ----------------------------------------------------------------
    //  pull the next response byte into the transmit pipeline
    // ----------------------------------------------------------------
    task send_step;
        begin
            if (resp_ptr < resp_len) begin
                tx_for_next = resp[resp_ptr];
                resp_ptr    = resp_ptr + 1;
            end else begin
                phase       = after_resp;
                cmd_ptr     = 0;
                tx_for_next = 8'hFF;
            end
        end
    endtask

    // ----------------------------------------------------------------
    //  decode a completed 6-byte command and build the response stream
    // ----------------------------------------------------------------
    task decode_command;
        reg [5:0] idx;
        integer   i;
        begin
            idx = cmd_buf[0][5:0];
            case (idx)
                6'd0: begin                       // CMD0 GO_IDLE_STATE
                    resp[0]=8'hFF; resp[1]=8'h01;
                    resp_len=2; after_resp=ST_CMD;
                end
                6'd8: begin                       // CMD8 SEND_IF_COND -> R7
                    resp[0]=8'hFF; resp[1]=8'h01;
                    resp[2]=8'h00; resp[3]=8'h00; resp[4]=8'h01; resp[5]=8'hAA;
                    resp_len=6; after_resp=ST_CMD;
                end
                6'd55: begin                      // CMD55 APP_CMD
                    resp[0]=8'hFF; resp[1]=8'h01;
                    resp_len=2; after_resp=ST_CMD;
                end
                6'd41: begin                      // ACMD41 -> ready on 2nd try
                    acmd41_count = acmd41_count + 1;
                    resp[0]=8'hFF;
                    resp[1]=(acmd41_count >= 2) ? 8'h00 : 8'h01;
                    resp_len=2; after_resp=ST_CMD;
                end
                6'd58: begin                      // CMD58 READ_OCR -> R3, CCS=1
                    resp[0]=8'hFF; resp[1]=8'h00;
                    resp[2]=8'hC0; resp[3]=8'hFF; resp[4]=8'h80; resp[5]=8'h00;
                    resp_len=6; after_resp=ST_CMD;
                end
                6'd9: begin                       // CMD9 SEND_CSD -> R1 + CSD block
                    resp[0]=8'hFF;                //  Ncr padding
                    resp[1]=8'h00;                //  R1 = ok
                    resp[2]=8'hFF;                //  gap before token
                    resp[3]=8'hFE;                //  data start token
                    for (i=0;i<16;i=i+1) resp[4+i]=csd[127-8*i -: 8];
                    resp[20]=8'hFF; resp[21]=8'hFF;   // 2 CRC bytes
                    resp_len=22; after_resp=ST_CMD;
                end
                6'd17: begin                      // CMD17 READ_SINGLE_BLOCK
                    resp[0]=8'hFF;                //  Ncr padding
                    resp[1]=8'h00;                //  R1 = ok
                    resp[2]=8'hFF;                //  gap before token
                    resp[3]=8'hFE;                //  data start token
                    for (i=0;i<512;i=i+1) resp[4+i]=mem[i];
                    resp[516]=8'hFF; resp[517]=8'hFF;   // 2 CRC bytes
                    resp_len=518; after_resp=ST_CMD;
                end
                6'd24: begin                      // CMD24 WRITE_BLOCK
                    resp[0]=8'hFF; resp[1]=8'h00; //  R1 = ok, then receive data
                    resp_len=2; after_resp=ST_WR_WAIT;
                end
                default: begin                    // unknown -> illegal command
                    resp[0]=8'hFF; resp[1]=8'h05;
                    resp_len=2; after_resp=ST_CMD;
                end
            endcase
            $display("[%0t] sdcard_model: CMD%0d arg=%02h%02h%02h%02h", $time,
                     idx, cmd_buf[1], cmd_buf[2], cmd_buf[3], cmd_buf[4]);
            phase    = ST_SEND;
            resp_ptr = 0;
        end
    endtask

    // ----------------------------------------------------------------
    //  build the write data-response (0xE5 accepted + busy + idle)
    // ----------------------------------------------------------------
    task build_write_resp;
        begin
            resp[0]=8'hE5;   // xxx0_0101 = data accepted
            resp[1]=8'h00;   // busy (card programming)
            resp[2]=8'h00;   // busy
            resp[3]=8'hFF;   // not busy
            resp[4]=8'hFF;
            resp_len=5; after_resp=ST_CMD;
            phase=ST_SEND; resp_ptr=0;
            $display("[%0t] sdcard_model: write block accepted", $time);
        end
    endtask

    // ----------------------------------------------------------------
    //  process one fully received byte; decide the byte to send next
    // ----------------------------------------------------------------
    task process_byte(input [7:0] b);
        begin
            case (phase)
                ST_CMD: begin
                    if (cmd_ptr == 0 && b[7:6] != 2'b01) begin
                        tx_for_next = 8'hFF;          // not a command start
                    end else begin
                        cmd_buf[cmd_ptr] = b;
                        if (cmd_ptr == 5) begin
                            decode_command;           // -> ST_SEND
                            send_step;                // tx_for_next = resp[0]
                        end else begin
                            cmd_ptr     = cmd_ptr + 1;
                            tx_for_next = 8'hFF;
                        end
                    end
                end

                ST_SEND: send_step;

                ST_WR_WAIT: begin
                    tx_for_next = 8'hFF;
                    if (b == 8'hFE) begin             // data start token
                        phase  = ST_WR_DATA;
                        wr_ptr = 0;
                    end
                end

                ST_WR_DATA: begin
                    tx_for_next = 8'hFF;
                    mem[wr_ptr] = b;
                    wr_ptr      = wr_ptr + 1;
                    if (wr_ptr == 512) begin
                        phase   = ST_WR_CRC;
                        crc_ptr = 0;
                    end
                end

                ST_WR_CRC: begin
                    crc_ptr = crc_ptr + 1;
                    if (crc_ptr == 2) begin
                        build_write_resp;             // -> ST_SEND
                        send_step;                    // tx_for_next = resp[0]
                    end else begin
                        tx_for_next = 8'hFF;
                    end
                end

                default: tx_for_next = 8'hFF;
            endcase
        end
    endtask

    // ----------------------------------------------------------------
    //  bit-level engine
    //    posedge : sample MOSI; on the 8th bit, process the byte
    //    negedge : shift MISO out; reload it at each byte boundary
    // ----------------------------------------------------------------
    always @(posedge sd_clk) begin
        if (!sd_cs_n) begin
            rx_sh = {rx_sh[6:0], sd_mosi};
            if (bitcnt == 7) begin
                bitcnt = 0;
                process_byte(rx_sh);
            end else begin
                bitcnt = bitcnt + 1;
            end
        end
    end

    always @(negedge sd_clk) begin
        if (!sd_cs_n) begin
            if (bitcnt == 0) miso_sh <= tx_for_next;       // byte boundary
            else             miso_sh <= {miso_sh[6:0], 1'b1};
        end
    end

endmodule

`endif
