// PCF8563 RTC 读写控制器：内部经 i2c.sv 访问芯片，对外暴露寄存器式
// 请求接口（将来可直接挂 wishbone 适配层）。
//
// 请求时序约定：wr_req / rd_req 必须是单拍脉冲，且在 done/err 置位后的
// 下一拍之前撤掉——本模块回到 ST_IDLE 时若 req 仍为高会重复启动事务。
// seg_sel / wr_data 在 req 为高的那一拍必须有效。
//
// 数据均为原始字节（BCD、VL 位、century 位等不在硬件层掩码/校验，
// 由软件处理）：
//   seg_sel=0 时间段：寄存器 0x02..0x04，3 字节，0x00HHMMSS
//   seg_sel=1 日期段：寄存器 0x05..0x08，4 字节，0xYYMMWWDD
// 字节序：字内小端对齐芯片递增的寄存器地址（LSB 对应起始寄存器）。

module rtc #(
    parameter int          CLK_FREQ_HZ   = 50_000_000,
    parameter int          I2C_FREQ_HZ   = 100_000,
    parameter logic [6:0]  PCF8563_ADDR  = 7'h51,
    parameter logic [7:0]  TIME_REG_BASE = 8'h02, // 0x02..0x04 (3B: 0x00HHMMSS)
    parameter logic [7:0]  DATE_REG_BASE = 8'h05  // 0x05..0x08 (4B: 0xYYMMWWDD)
) (
    input  logic        clk,
    input  logic        rst_n,

    
    // 段选择：0 = 时间段 (0x02..0x04, 3B, 0x00HHMMSS)
    //         1 = 日期段 (0x05..0x08, 4B, 0xYYMMWWDD)
    input  logic        seg_sel,

    // 读写请求与完成握手
    input  logic        wr_req,
    input  logic [31:0] wr_data,

    input  logic        rd_req,
    output logic [31:0] rd_data,

    output logic        busy,
    output logic        done,
    output logic        err,

    // 仅对外暴露 I2C 物理引脚
    inout  wire         i2c_scl,
    inout  wire         i2c_sda
);

    localparam logic [7:0] I2C_WR_ADDR = {PCF8563_ADDR, 1'b0}; // 8'hA2
    localparam logic [7:0] I2C_RD_ADDR = {PCF8563_ADDR, 1'b1}; // 8'hA3

    typedef enum logic [3:0] {
        ST_IDLE,
        ST_WR_ADDR,
        ST_WR_REG,
        ST_WR_DATA,
        ST_RD_ADDR_WR,
        ST_RD_REG,
        ST_RD_REP_START,
        ST_RD_DATA,
        ST_ERR_STOP,
        ST_DONE
    } state_t;

    state_t      state, next_state;
    logic [2:0]  byte_cnt, byte_cnt_next;
    logic [2:0]  target_len, target_len_next;
    logic [7:0]  start_reg, start_reg_next;
    logic [31:0] wr_buf, wr_buf_next;
    logic [31:0] rd_buf, rd_buf_next;
    logic        err_flag, err_flag_next;

    // 内部 I2C 控制器连线
    logic        i2c_cmd_valid;
    logic        i2c_cmd_ready;
    logic        i2c_op_start;
    logic        i2c_op_rep_start;
    logic        i2c_op_stop;
    logic        i2c_op_tx;
    logic        i2c_op_rx;
    logic        i2c_rx_nack;
    logic [7:0]  i2c_tx_data;
    logic        i2c_rsp_valid;
    logic        i2c_rsp_ack_err;
    logic [7:0]  i2c_rx_data;

    i2c #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .I2C_FREQ_HZ (I2C_FREQ_HZ)
    ) u_i2c (
        .clk           (clk),
        .rst_n         (rst_n),
        .cmd_valid     (i2c_cmd_valid),
        .cmd_ready     (i2c_cmd_ready),
        .op_start      (i2c_op_start),
        .op_rep_start  (i2c_op_rep_start),
        .op_stop       (i2c_op_stop),
        .op_tx         (i2c_op_tx),
        .op_rx         (i2c_op_rx),
        .rx_nack       (i2c_rx_nack),
        .tx_data       (i2c_tx_data),
        .rsp_valid     (i2c_rsp_valid),
        .rsp_ack_err   (i2c_rsp_ack_err),
        .rx_data       (i2c_rx_data),
        .i2c_scl       (i2c_scl),
        .i2c_sda       (i2c_sda)
    );

    logic [2:0]  req_len;
    logic [7:0]  req_reg;
    logic [31:0] req_wr_word;

    always_comb begin
        if (seg_sel) begin
            req_len     = 3'd4;
            req_reg     = DATE_REG_BASE;
            req_wr_word = wr_data;
        end else begin
            req_len     = 3'd3;
            req_reg     = TIME_REG_BASE;
            req_wr_word = {8'h00, wr_data[23:0]};
        end
    end

    always_comb begin
        i2c_cmd_valid    = 1'b0;
        i2c_op_start     = 1'b0;
        i2c_op_rep_start = 1'b0;
        i2c_op_stop      = 1'b0;
        i2c_op_tx        = 1'b0;
        i2c_op_rx        = 1'b0;
        i2c_rx_nack      = 1'b0;
        i2c_tx_data      = 8'h00;

        case (state)
            ST_WR_ADDR: begin
                i2c_cmd_valid = 1'b1;
                i2c_op_start  = 1'b1;
                i2c_op_tx     = 1'b1;
                i2c_tx_data   = I2C_WR_ADDR;
            end

            ST_WR_REG: begin
                i2c_cmd_valid = 1'b1;
                i2c_op_tx     = 1'b1;
                i2c_tx_data   = start_reg;
            end

            ST_WR_DATA: begin
                i2c_cmd_valid = 1'b1;
                i2c_op_tx     = 1'b1;
                i2c_tx_data   = wr_buf[byte_cnt*8 +: 8];
                if (byte_cnt == target_len - 3'd1) begin
                    i2c_op_stop = 1'b1;
                end
            end

            ST_RD_ADDR_WR: begin
                i2c_cmd_valid = 1'b1;
                i2c_op_start  = 1'b1;
                i2c_op_tx     = 1'b1;
                i2c_tx_data   = I2C_WR_ADDR;
            end

            ST_RD_REG: begin
                i2c_cmd_valid = 1'b1;
                i2c_op_tx     = 1'b1;
                i2c_tx_data   = start_reg;
            end

            ST_RD_REP_START: begin
                i2c_cmd_valid    = 1'b1;
                i2c_op_rep_start = 1'b1;
                i2c_op_tx        = 1'b1;
                i2c_tx_data      = I2C_RD_ADDR;
            end

            ST_RD_DATA: begin
                i2c_cmd_valid = 1'b1;
                i2c_op_rx     = 1'b1;
                if (byte_cnt == target_len - 3'd1) begin
                    i2c_rx_nack = 1'b1;
                    i2c_op_stop = 1'b1;
                end else begin
                    i2c_rx_nack = 1'b0;
                end
            end

            ST_ERR_STOP: begin
                i2c_cmd_valid = 1'b1;
                i2c_op_stop   = 1'b1;
            end

            default: ;
        endcase
    end

    always_comb begin
        next_state      = state;
        byte_cnt_next   = byte_cnt;
        target_len_next = target_len;
        start_reg_next  = start_reg;
        wr_buf_next     = wr_buf;
        rd_buf_next     = rd_buf;
        err_flag_next   = err_flag;

        done = 1'b0;
        err  = 1'b0;

        case (state)
            ST_IDLE: begin
                err_flag_next = 1'b0;
                byte_cnt_next = 3'd0;

                if (wr_req) begin
                    target_len_next = req_len;
                    start_reg_next  = req_reg;
                    wr_buf_next     = req_wr_word;
                    next_state      = ST_WR_ADDR;
                end else if (rd_req) begin
                    target_len_next = req_len;
                    start_reg_next  = req_reg;
                    rd_buf_next     = 32'h0000_0000;
                    next_state      = ST_RD_ADDR_WR;
                end
            end

            ST_WR_ADDR: begin
                if (i2c_rsp_valid) begin
                    if (i2c_rsp_ack_err) begin
                        err_flag_next = 1'b1;
                        next_state    = ST_ERR_STOP;
                    end else begin
                        next_state = ST_WR_REG;
                    end
                end
            end

            ST_WR_REG: begin
                if (i2c_rsp_valid) begin
                    if (i2c_rsp_ack_err) begin
                        err_flag_next = 1'b1;
                        next_state    = ST_ERR_STOP;
                    end else begin
                        byte_cnt_next = 3'd0;
                        next_state    = ST_WR_DATA;
                    end
                end
            end

            ST_WR_DATA: begin
                if (i2c_rsp_valid) begin
                    if (i2c_rsp_ack_err) begin
                        err_flag_next = 1'b1;
                        // 末字节的 STOP 已随本字节合并发出，无需再补
                        if (byte_cnt == target_len - 3'd1)
                            next_state = ST_DONE;
                        else
                            next_state = ST_ERR_STOP;
                    end else if (byte_cnt == target_len - 3'd1) begin
                        next_state = ST_DONE;
                    end else begin
                        byte_cnt_next = byte_cnt + 3'd1;
                    end
                end
            end

            ST_RD_ADDR_WR: begin
                if (i2c_rsp_valid) begin
                    if (i2c_rsp_ack_err) begin
                        err_flag_next = 1'b1;
                        next_state    = ST_ERR_STOP;
                    end else begin
                        next_state = ST_RD_REG;
                    end
                end
            end

            ST_RD_REG: begin
                if (i2c_rsp_valid) begin
                    if (i2c_rsp_ack_err) begin
                        err_flag_next = 1'b1;
                        next_state    = ST_ERR_STOP;
                    end else begin
                        next_state = ST_RD_REP_START;
                    end
                end
            end

            ST_RD_REP_START: begin
                if (i2c_rsp_valid) begin
                    if (i2c_rsp_ack_err) begin
                        err_flag_next = 1'b1;
                        next_state    = ST_ERR_STOP;
                    end else begin
                        byte_cnt_next = 3'd0;
                        next_state    = ST_RD_DATA;
                    end
                end
            end

            ST_RD_DATA: begin
                if (i2c_rsp_valid) begin
                    rd_buf_next[byte_cnt*8 +: 8] = i2c_rx_data;
                    if (byte_cnt == target_len - 3'd1) begin
                        next_state = ST_DONE;
                    end else begin
                        byte_cnt_next = byte_cnt + 3'd1;
                    end
                end
            end

            ST_ERR_STOP: begin
                if (i2c_rsp_valid) begin
                    next_state = ST_DONE;
                end
            end

            ST_DONE: begin
                if (err_flag) begin
                    err = 1'b1;
                end else begin
                    done = 1'b1;
                end
                next_state = ST_IDLE;
            end

            default: next_state = ST_IDLE;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= ST_IDLE;
            byte_cnt   <= 3'd0;
            target_len <= 3'd3;
            start_reg  <= TIME_REG_BASE;
            wr_buf     <= 32'd0;
            rd_buf     <= 32'd0;
            err_flag   <= 1'b0;
        end else begin
            state      <= next_state;
            byte_cnt   <= byte_cnt_next;
            target_len <= target_len_next;
            start_reg  <= start_reg_next;
            wr_buf     <= wr_buf_next;
            rd_buf     <= rd_buf_next;
            err_flag   <= err_flag_next;
        end
    end

    assign busy    = (state != ST_IDLE);
    assign rd_data = rd_buf;

endmodule
