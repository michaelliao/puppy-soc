// RTC 顶层：UART 命令 <-> rtc.sv (PCF8563)。
//
// 二进制协议 (8-N-1)，多字节一律 MSB 在前。收发的都是芯片原始字节
// （BCD、VL 位、century 位不做任何掩码/校验，由上位机软件处理）：
//
// 读日期 (1 字节命令):
//   rx: 00
//   tx: YY MM WW DD        32 位 0xYYMMWWDD (寄存器 0x05..0x08)
// 读时间 (1 字节命令):
//   rx: 01
//   tx: 00 HH MM SS        32 位 0x00HHMMSS (寄存器 0x02..0x04)
// 写日期 (5 字节命令):
//   rx: 02 YY MM WW DD
//   tx: 00 成功 / 01 失败 (I2C 无应答)
// 写时间 (5 字节命令):
//   rx: 03 00 HH MM SS     首字节为占位 00，凑成统一的 4 字节载荷
//   tx: 00 成功 / 01 失败
//
// 读命令固定回 4 字节：I2C 失败时 rtc 的读缓冲为全 0，回 00 00 00 00；
// 写命令固定回 1 字节状态。响应长度可预期，上位机不会失步。
//
// 命令失败 (回 01) 的情形：
//   - 写命令：载荷未收齐就超时 (TIMEOUT_TICKS 内 rx 静默)
//   - I2C 任意字节 NACK (芯片不在线/总线异常)
//   - 未知命令码：丢弃后续字节直到总线静默再回 01，与命令边界重新同步
//
// 命令逐条处理，提前发来的字节在 rx FIFO 里排队 (16 深，写命令最多
// 排 4 字节，足够)。rtc 的 wr_req/rd_req 按其头注释约定发单拍脉冲。

module top #(
    parameter int CLK_FREQ_HZ   = 50_000_000,
    parameter int BAUD_RATE     = 921600,
    parameter int I2C_FREQ_HZ   = 100_000,
    parameter int TIMEOUT_TICKS = CLK_FREQ_HZ / 100   // 10 ms: rx 载荷间隙上限
) (
    input  logic sys_clk,       // 板上晶振
    input  logic rst_n,         // 低有效复位

    // UART
    input  logic uart_rxd,
    output logic uart_txd,

    // IIC (开漏，板上需上拉)
    inout  wire  iic_scl,
    inout  wire  iic_sda
);

    localparam logic [7:0] OP_RD_DATE = 8'h00;
    localparam logic [7:0] OP_RD_TIME = 8'h01;
    localparam logic [7:0] OP_WR_DATE = 8'h02;
    localparam logic [7:0] OP_WR_TIME = 8'h03;
    localparam logic [7:0] RESP_OK    = 8'h00;
    localparam logic [7:0] RESP_ERR   = 8'h01;
    localparam int          ARG_BYTES  = 4;

    localparam int TIMER_W = $clog2(TIMEOUT_TICKS + 1);

    // ================================================================
    //  UART (with rx / tx fifos)
    // ================================================================
    logic       rx_rd_en;
    logic [7:0] rx_dout;       // valid the cycle after rx_rd_en
    logic       rx_empty;

    logic       tx_wr_en;
    logic [7:0] tx_din;
    logic       tx_full;

    uart #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE)
    ) u_uart (
        .clk        (sys_clk),
        .rst_n      (rst_n),
        .rx         (uart_rxd),
        .tx         (uart_txd),
        .rx_rd_en   (rx_rd_en),
        .rx_rd_data (rx_dout),
        .rx_empty   (rx_empty),
        .rx_full    (),
        .tx_wr_en   (tx_wr_en),
        .tx_wr_data (tx_din),
        .tx_empty   (),
        .tx_full    (tx_full)
    );

    // ================================================================
    //  rtc (PCF8563 经 i2c)
    // ================================================================
    logic        seg_sel;
    logic        wr_req;
    logic [31:0] wr_data;
    logic        rd_req;
    logic [31:0] rd_data;
    logic        busy;
    logic        done;
    logic        err;

    rtc #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .I2C_FREQ_HZ (I2C_FREQ_HZ)
    ) u_rtc (
        .clk     (sys_clk),
        .rst_n   (rst_n),
        .seg_sel (seg_sel),
        .wr_req  (wr_req),
        .wr_data (wr_data),
        .rd_req  (rd_req),
        .rd_data (rd_data),
        .busy    (busy),
        .done    (done),
        .err     (err),
        .i2c_scl (iic_scl),
        .i2c_sda (iic_sda)
    );

    // ================================================================
    //  命令 FSM (结构同 hdmi_display_ddr/rtl/uart_cmd.sv)
    //
    //  S_OPCODE     等命令字节 (空闲态，不超时)
    //  S_WDATA      (写) 收 4 字节载荷进 data_word, MSB 在前
    //  S_REQ        单拍脉冲 rd_req/wr_req
    //  S_WAIT       等 rtc done/err, 读命令同时捕获 rd_data
    //  S_TX_STATUS  推 1 字节状态 (写命令/超时/未知命令码)
    //  S_TX_DATA    推 4 字节数据, MSB 在前 (读命令)
    //  S_FLUSH      未知命令码: 丢弃 rx 直到静默再回 01
    // ================================================================
    typedef enum logic [2:0] {
        S_OPCODE,
        S_WDATA,
        S_REQ,
        S_WAIT,
        S_TX_STATUS,
        S_TX_DATA,
        S_FLUSH
    } state_t;

    state_t       state;
    logic [7:0]   opcode;
    logic [31:0]  data_word;   // 写: 载荷; 读: rtc 返回值
    logic [1:0]   byte_cnt;
    logic [7:0]   status;
    logic [TIMER_W-1:0] timer;
    logic         timeout;

    assign timeout = (timer == TIMER_W'(TIMEOUT_TICKS - 1));

    // rx pop: fifo 一拍读延迟，弹出后下一拍消费 (rx_byte_valid)，
    // 不会在状态切换时过弹。
    logic rx_byte_valid;
    logic is_rx_state;

    assign is_rx_state = (state == S_OPCODE) || (state == S_WDATA) ||
                         (state == S_FLUSH);
    assign rx_rd_en    = is_rx_state && !rx_empty && !rx_byte_valid;

    always_ff @(posedge sys_clk or negedge rst_n) begin
        if (!rst_n) rx_byte_valid <= 1'b0;
        else        rx_byte_valid <= rx_rd_en;
    end

    // tx push, tx FIFO 满则等待。
    assign tx_wr_en = ((state == S_TX_STATUS) || (state == S_TX_DATA)) && !tx_full;
    assign tx_din   = (state == S_TX_DATA) ? data_word[31:24] : status;

    // rtc 请求: S_REQ 仅一拍。00/02 日期 (opcode[0]=0), 01/03 时间
    // (opcode[0]=1); 00/01 读 (opcode[1]=0), 02/03 写 (opcode[1]=1)。
    assign rd_req  = (state == S_REQ) && ~opcode[1];
    assign wr_req  = (state == S_REQ) &&  opcode[1];
    assign seg_sel = ~opcode[0];
    assign wr_data = data_word;

    always_ff @(posedge sys_clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_OPCODE;
            opcode     <= '0;
            data_word  <= '0;
            byte_cnt   <= '0;
            status     <= RESP_OK;
            timer      <= '0;
        end else begin
            case (state)
                S_OPCODE: begin
                    timer <= '0;
                    if (rx_byte_valid) begin
                        opcode <= rx_dout;
                        byte_cnt <= '0;
                        if ((rx_dout == OP_RD_DATE) || (rx_dout == OP_RD_TIME))
                            state <= S_REQ;
                        else if ((rx_dout == OP_WR_DATE) || (rx_dout == OP_WR_TIME))
                            state <= S_WDATA;
                        else
                            state <= S_FLUSH;
                    end
                end

                S_WDATA: begin
                    if (rx_byte_valid) begin
                        timer      <= '0;
                        data_word  <= {data_word[23:0], rx_dout};
                        byte_cnt   <= byte_cnt + 2'd1;
                        if (byte_cnt == 2'(ARG_BYTES - 1))
                            state <= S_REQ;
                    end else if (timeout) begin
                        status <= RESP_ERR;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                // 仅停留一拍: rtc 在本拍结束的时钟沿锁存请求
                S_REQ: begin
                    state <= S_WAIT;
                end

                S_WAIT: begin
                    if (done || err) begin
                        status     <= err ? RESP_ERR : RESP_OK;
                        data_word  <= rd_data;   // 读: 缓冲值; 写: 无关
                        byte_cnt   <= '0;
                        if (opcode[1])
                            state <= S_TX_STATUS;   // 写命令: 回状态
                        else
                            state <= S_TX_DATA;     // 读命令: 回数据
                    end
                end

                S_TX_STATUS: begin
                    if (tx_wr_en)
                        state <= S_OPCODE;
                end

                S_TX_DATA: begin
                    // tx_din 是 data_word[31:24], 推走后左移出下一字节
                    if (tx_wr_en) begin
                        data_word <= {data_word[23:0], 8'h00};
                        byte_cnt  <= byte_cnt + 2'd1;
                        if (byte_cnt == 2'(ARG_BYTES - 1))
                            state <= S_OPCODE;
                    end
                end

                S_FLUSH: begin
                    if (rx_byte_valid) begin
                        timer <= '0;
                    end else if (timeout) begin
                        status <= RESP_ERR;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                default: state <= S_OPCODE;
            endcase
        end
    end

endmodule
