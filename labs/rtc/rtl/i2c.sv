// I2C driver:
module i2c #(
    parameter int CLK_FREQ_HZ = 50_000_000,
    parameter int I2C_FREQ_HZ = 100_000
) (
    input  logic       clk,
    input  logic       rst_n,

    // 命令接口
    input  logic       cmd_valid,
    output logic       cmd_ready,
    input  logic       op_start,
    input  logic       op_rep_start,
    input  logic       op_stop,
    input  logic       op_tx,
    input  logic       op_rx,
    input  logic       rx_nack,      // 1: 读完本字节发 NACK, 0: 发 ACK
    input  logic [7:0] tx_data,

    // 响应接口
    output logic       rsp_valid,
    output logic       rsp_ack_err,  // 1: 发送字节时收到 NACK
    output logic [7:0] rx_data,

    // I2C 物理总线（开漏：0=拉低，Z=释放）
    inout  wire        i2c_scl,
    inout  wire        i2c_sda
);

    // 每个 I2C 时钟周期分 4 个 quarter 节拍，半周期=2 节拍，全周期=4 节拍
    localparam int QUARTER_TICKS = CLK_FREQ_HZ / (I2C_FREQ_HZ * 4);
    // +1 保证 QUARTER_TICKS 为 1 或 2 时位宽非 0（同 uart_rx.sv 惯用法）
    localparam int CNT_W         = $clog2(QUARTER_TICKS + 1);

    logic scl_oe; // 1 = 拉低 SCL, 0 = 释放 ('z)
    logic sda_oe; // 1 = 拉低 SDA, 0 = 释放 ('z)

    assign i2c_scl = scl_oe ? 1'b0 : 1'bz;
    assign i2c_sda = sda_oe ? 1'b0 : 1'bz;

    typedef enum logic [3:0] {
        S_IDLE,
        S_START_SETUP,
        S_START_HOLD,
        S_REP_START_PREP,
        S_REP_START_SETUP,
        S_REP_START_HOLD,
        S_BIT0_SETUP,
        S_BIT_LOW,
        S_BIT_HIGH_PRE,
        S_BIT_HIGH_POST,
        S_BIT_FALL,
        S_STOP_PREP,
        S_STOP_HIGH,
        S_STOP_END,
        S_RSP
    } state_t;

    state_t          state;
    logic [CNT_W-1:0] tick_cnt;
    logic [3:0]  bit_idx;      // 0..7 数据位, 8 为 ACK/NACK 位
    logic        do_start;
    logic        do_rep_start;
    logic        do_stop;
    logic        do_tx;
    logic        do_rx;
    logic        do_rx_nack;
    logic [7:0]  shift_tx;
    logic [7:0]  shift_rx;
    logic        ack_err_reg;
    logic        sda_out_bit;  // 0 = 拉低, 1 = 释放

    assign sda_oe      = ~sda_out_bit;
    assign cmd_ready   = (state == S_IDLE) && !rsp_valid;
    assign rx_data     = shift_rx;
    assign rsp_ack_err = ack_err_reg;

    wire tick_done = (tick_cnt == CNT_W'(QUARTER_TICKS - 1));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            tick_cnt     <= '0;
            bit_idx      <= 4'd0;
            do_start     <= 1'b0;
            do_rep_start <= 1'b0;
            do_stop      <= 1'b0;
            do_tx        <= 1'b0;
            do_rx        <= 1'b0;
            do_rx_nack   <= 1'b0;
            shift_tx     <= 8'h00;
            shift_rx     <= 8'h00;
            ack_err_reg  <= 1'b0;
            scl_oe       <= 1'b0;
            sda_out_bit  <= 1'b1;
            rsp_valid    <= 1'b0;
        end else begin
            rsp_valid <= 1'b0;

            case (state)
                S_IDLE: begin
                    tick_cnt <= '0;
                    bit_idx  <= 4'd0;
                    // rsp_valid 打一拍后正好落在回到 S_IDLE 的第一拍，
                    // 该拍调用方的 cmd_valid 往往还维持着刚执行的命令，
                    // 不加 !rsp_valid 门控会把同一条命令重复执行一遍
                    // （总线上出现两次 START+地址字节）。
                    if (cmd_valid && !rsp_valid) begin
                        do_start     <= op_start;
                        do_rep_start <= op_rep_start;
                        do_stop      <= op_stop;
                        do_tx        <= op_tx;
                        do_rx        <= op_rx;
                        do_rx_nack   <= rx_nack;
                        shift_tx     <= tx_data;
                        shift_rx     <= 8'h00;
                        ack_err_reg  <= 1'b0;

                        if (op_rep_start) begin
                            // 先确保 SCL 拉低以便安全释放 SDA 准备重复起始
                            scl_oe      <= 1'b1;
                            sda_out_bit <= 1'b1;
                            state       <= S_REP_START_PREP;
                        end else if (op_start) begin
                            scl_oe      <= 1'b0;
                            sda_out_bit <= 1'b1;
                            state       <= S_START_SETUP;
                        end else if (op_tx || op_rx) begin
                            scl_oe      <= 1'b1;
                            if (op_tx)
                                sda_out_bit <= tx_data[7];
                            else
                                sda_out_bit <= 1'b1;
                            state       <= S_BIT_LOW;
                        end else if (op_stop) begin
                            scl_oe      <= 1'b1;
                            sda_out_bit <= 1'b0;
                            state       <= S_STOP_PREP;
                        end else begin
                            state       <= S_RSP;
                        end
                    end
                end

                // 标准 START: SCL 高时 SDA 由高变低，随后拉低 SCL
                S_START_SETUP: begin
                    if (tick_done) begin
                        tick_cnt    <= '0;
                        sda_out_bit <= 1'b0;
                        state       <= S_START_HOLD;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_START_HOLD: begin
                    if (tick_done) begin
                        tick_cnt <= '0;
                        scl_oe   <= 1'b1;   // SCL 先拉低，SDA 暂不动
                        if (do_tx || do_rx) begin
                            state <= S_BIT0_SETUP;
                        end else if (do_stop) begin
                            state <= S_STOP_PREP;
                        end else begin
                            state <= S_RSP;
                        end
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                // START 后 SDA 为低，而地址字节 MSB=1，首个数据位是
                // 0->1 跳变；若与 SCL 下降沿同拍，SDA 略先于 SCL 跳变时
                // 会被总线判成 STOP 毛刺。这里隔一个 quarter 再摆数据位。
                S_BIT0_SETUP: begin
                    if (tick_done) begin
                        tick_cnt     <= '0;
                        bit_idx      <= 4'd0;
                        sda_out_bit  <= do_tx ? shift_tx[7] : 1'b1;
                        state        <= S_BIT_LOW;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                // 重复 START: SCL 低 -> SDA 释放为高 -> SCL 释放为高 -> SDA 拉低 -> SCL 拉低
                S_REP_START_PREP: begin
                    if (tick_done) begin
                        tick_cnt    <= '0;
                        sda_out_bit <= 1'b1;
                        state       <= S_REP_START_SETUP;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_REP_START_SETUP: begin
                    if (tick_done) begin
                        tick_cnt <= '0;
                        scl_oe   <= 1'b0;
                        state    <= S_REP_START_HOLD;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_REP_START_HOLD: begin
                    if (tick_done) begin
                        tick_cnt    <= '0;
                        sda_out_bit <= 1'b0;
                        state       <= S_START_HOLD;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                // 数据位 / ACK 位传输（共 9 个 bit: 0..7 为数据，8 为 ACK/NACK）
                S_BIT_LOW: begin
                    if (tick_done) begin
                        tick_cnt <= '0;
                        scl_oe   <= 1'b0; // 释放 SCL 为高
                        state    <= S_BIT_HIGH_PRE;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_BIT_HIGH_PRE: begin
                    if (tick_done) begin
                        tick_cnt <= '0;
                        // 高电平期间采样总线
                        if (bit_idx < 4'd8) begin
                            if (do_rx) begin
                                shift_rx[7 - bit_idx[2:0]] <= i2c_sda;
                            end
                        end else begin
                            // 第 9 拍：发送时采样从机 ACK (低电平有效，高电平为 NACK)
                            if (do_tx && (i2c_sda == 1'b1)) begin
                                ack_err_reg <= 1'b1;
                            end
                        end
                        state <= S_BIT_HIGH_POST;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_BIT_HIGH_POST: begin
                    if (tick_done) begin
                        tick_cnt <= '0;
                        scl_oe   <= 1'b1; // 拉低 SCL
                        state    <= S_BIT_FALL;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_BIT_FALL: begin
                    if (tick_done) begin
                        tick_cnt <= '0;
                        if (bit_idx < 4'd7) begin
                            bit_idx <= bit_idx + 4'd1;
                            if (do_tx)
                                sda_out_bit <= shift_tx[6 - bit_idx[2:0]];
                            else
                                sda_out_bit <= 1'b1;
                            state <= S_BIT_LOW;
                        end else if (bit_idx == 4'd7) begin
                            // 准备第 9 位（ACK/NACK）
                            bit_idx <= 4'd8;
                            if (do_tx)
                                sda_out_bit <= 1'b1; // 主机释放 SDA 等待从机 ACK
                            else
                                sda_out_bit <= do_rx_nack ? 1'b1 : 1'b0; // 主机发 ACK(0) 或 NACK(1)
                            state <= S_BIT_LOW;
                        end else begin
                            // 9 位全部完成
                            sda_out_bit <= 1'b0;
                            if (do_stop)
                                state <= S_STOP_PREP;
                            else
                                state <= S_RSP;
                        end
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                // STOP 条件：确保 SCL 低且 SDA 低 -> 释放 SCL 为高 -> 释放 SDA 为高
                S_STOP_PREP: begin
                    if (tick_done) begin
                        tick_cnt    <= '0;
                        sda_out_bit <= 1'b0;
                        scl_oe      <= 1'b1;
                        state       <= S_STOP_HIGH;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_STOP_HIGH: begin
                    if (tick_done) begin
                        tick_cnt <= '0;
                        scl_oe   <= 1'b0;
                        state    <= S_STOP_END;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_STOP_END: begin
                    if (tick_done) begin
                        tick_cnt    <= '0;
                        sda_out_bit <= 1'b1;
                        state       <= S_RSP;
                    end else begin
                        tick_cnt <= tick_cnt + CNT_W'(1);
                    end
                end

                S_RSP: begin
                    rsp_valid <= 1'b1;
                    state     <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
