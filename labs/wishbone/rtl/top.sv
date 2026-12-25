// UART命令:
// 读: 01 + 4字节地址 a1 a2 a3 a4
// 返回: 00 + 4字节数据 = 成功
// 返回: 01 = slave响应失败

// 写: 02 + 4字节地址 a1 a2 a3 a4 + 4字节数据 d1 d2 d3 d4
// 返回: 00 = 成功
// 返回: 01 = slave响应失败

// 返回 FF = UART帧错误
// 返回 FE = 地址不是4字节对齐
// 返回 FD = 地址不在wishbone范围
//
// 二进制协议 (8-N-1)，多字节一律 MSB 在前，无 CRC。地址是 SoC 字节地址，
// 必须 4 字节对齐并落在 wishbone 范围内 (见 wb_intercon.sv)：
//
//   slot 0 : 0x0080_0000 .. 0x008F_FFFF   wb_sram: 4 KB, 字节地址 0x000..0xFFF
//   slot 1 : 0x0090_0000 .. 0x009F_FFFF   wb_leds: 字节地址 4*n -> leds[n], n = 0..7
//   ...
//   slot 7 : 0x00F0_0000 .. 0x00FF_FFFF
//
// 例: 写 SRAM 字节地址 0x20, 数据 a1b2c3d4
//   rx: 02 00 80 00 20 a1 b2 c3 d4
//   0x0080_0020 在 slot 0；slave 看到的 adr 是字地址 (addr[19:2]) = 8, 即 mem[8]
//
// 返回 (状态字节):
//   00  成功, 读命令后跟 4 字节数据
//   01  slave 响应失败: 地址超出 slave 内部范围, 或 slot 上没有 slave
//       (wb_intercon 以 ERR 结束)
//   FF  UART帧错误: 命令要求 N 字节但只收到 M 字节就超时 (TIMEOUT_TICKS 内 rx 静默)；
//       或命令码不是 01 / 02: 丢弃后续字节直到总线静默再回 FF, 与命令边界重新同步
//   FE  地址不是 4 字节对齐
//   FD  地址不在 wishbone 范围
// 地址先查对齐, 再查范围。地址错误的命令不上总线: 读命令直接回错误; 写命令先收齐
// 4 字节数据再回 (数据丢弃), 字节流不失步。
//
// 命令逐条处理, 提前发来的字节在 rx FIFO 里排队 (16 深, 写命令最多排 8 字节, 足够)。
// wb_master 的 rd_req / wr_req 按其头注释约定发单拍脉冲。

module top #(
    parameter int CLK_FREQ_HZ   = 50_000_000,
    parameter int BAUD_RATE     = 921600,
    parameter int TIMEOUT_TICKS = CLK_FREQ_HZ / 100   // 10 ms: rx 载荷间隙上限
) (
    input  logic        sys_clk,
    input  logic        rst_n,

    // the UART's serial side
    input  logic        uart_rx,
    output logic        uart_tx,

    // led pins:
    output logic [7:0]  leds
);

    localparam logic [7:0] OP_READ    = 8'h01;
    localparam logic [7:0] OP_WRITE   = 8'h02;
    localparam logic [7:0] RESP_OK    = 8'h00;
    localparam logic [7:0] RESP_SLAVE = 8'h01;   // slave响应失败
    localparam logic [7:0] RESP_FRAME = 8'hFF;   // UART帧错误
    localparam logic [7:0] RESP_ALIGN = 8'hFE;   // 地址未对齐
    localparam logic [7:0] RESP_RANGE = 8'hFD;   // 地址不在wishbone范围
    localparam int ARG_BYTES = 4;

    localparam int TIMER_W = $clog2(TIMEOUT_TICKS + 1);

    // slot 0: wb_sram, 1: wb_leds
    localparam int NUM_SLAVES = 2;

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
        .rx         (uart_rx),
        .tx         (uart_tx),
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
    //  wishbone: wb_master -> wb_intercon -> slaves
    // ================================================================
    wb_pkg::master_req_t  m_req;
    wb_pkg::master_resp_t m_resp;
    wb_pkg::slave_req_t  [NUM_SLAVES-1:0] s_req;
    wb_pkg::slave_resp_t [NUM_SLAVES-1:0] s_resp;

    logic        rd_req;
    logic        wr_req;
    logic [31:0] addr_word;    // 写 / 读: SoC 字节地址
    logic [31:0] data_word;    // 写: 载荷; 读: wb_master 返回值
    logic [31:0] rdata;
    logic        done;
    logic        err;

    wb_master u_wb_master (
        .clk   (sys_clk),
        .rst_n (rst_n),
        .rd_req(rd_req),
        .wr_req(wr_req),
        .addr  (addr_word),
        .wdata (data_word),
        .busy  (),
        .rdata (rdata),
        .done  (done),
        .err   (err),
        .m_o   (m_req),
        .m_i   (m_resp)
    );

    wb_intercon #(.NUM_SLAVES(NUM_SLAVES)) u_intercon (
        .clk  (sys_clk),
        .rst_n(rst_n),
        .m_i (m_req),
        .m_o (m_resp),
        .s_o (s_req),
        .s_i (s_resp)
    );

    wb_sram u_wb_sram (
        .clk    (sys_clk),
        .rst_n  (rst_n),
        .req_i  (s_req[0]),
        .resp_o (s_resp[0])
    );

    wb_leds u_wb_leds (
        .clk       (sys_clk),
        .rst_n     (rst_n),
        .req_i     (s_req[1]),
        .resp_o    (s_resp[1]),
        .leds      (leds)
    );

    // ================================================================
    //  命令 FSM (结构同 rtc/rtl/top.sv)
    //
    //  S_OPCODE     等命令字节 (空闲态, 不超时)
    //  S_ADDR       收 4 字节地址进 addr_word, MSB 在前; 收齐后查对齐 / 范围
    //  S_WDATA      (写) 收 4 字节数据进 data_word, MSB 在前
    //  S_DROP       (写且地址错误) 照收 4 字节数据, 丢弃
    //  S_REQ        单拍脉冲 rd_req / wr_req
    //  S_WAIT       等 wb_master done / err, 读命令同时捕获 rdata
    //  S_TX_STATUS  推 1 字节状态
    //  S_TX_DATA    (读且成功) 推 4 字节数据, MSB 在前
    //  S_FLUSH      未知命令码: 丢弃 rx 直到静默再回 FF
    // ================================================================
    typedef enum logic [3:0] {
        S_OPCODE,
        S_ADDR,
        S_WDATA,
        S_DROP,
        S_REQ,
        S_WAIT,
        S_TX_STATUS,
        S_TX_DATA,
        S_FLUSH
    } state_t;

    state_t       state;
    logic [7:0]   opcode;
    logic [1:0]   byte_cnt;
    logic [7:0]   status;
    logic [TIMER_W-1:0] timer;
    logic         timeout;

    assign timeout = (timer == TIMER_W'(TIMEOUT_TICKS - 1));

    // 只有收齐 4 字节的那一拍才能判断: addr_full 是完整地址。
    // wishbone 范围 0x0080_0000..0x00FF_FFFF: 高 8 位为 0, bit 23 为 1。
    logic [31:0] addr_full;
    logic        addr_aligned;
    logic        addr_in_range;

    assign addr_full     = {addr_word[23:0], rx_dout};
    assign addr_aligned  = (addr_full[1:0] == 2'b00);
    assign addr_in_range = (addr_full[31:24] == 8'h00) && addr_full[23];

    // rx pop: fifo 一拍读延迟，弹出后下一拍消费 (rx_byte_valid)，
    // 不会在状态切换时过弹。
    logic rx_byte_valid;
    logic is_rx_state;

    assign is_rx_state = (state == S_OPCODE) || (state == S_ADDR) ||
                         (state == S_WDATA) || (state == S_DROP) ||
                         (state == S_FLUSH);
    assign rx_rd_en    = is_rx_state && !rx_empty && !rx_byte_valid;

    always_ff @(posedge sys_clk or negedge rst_n) begin
        if (!rst_n) rx_byte_valid <= 1'b0;
        else        rx_byte_valid <= rx_rd_en;
    end

    // tx push, tx FIFO 满则等待。
    assign tx_wr_en = ((state == S_TX_STATUS) || (state == S_TX_DATA)) && !tx_full;
    assign tx_din   = (state == S_TX_DATA) ? data_word[31:24] : status;

    // wb_master 请求: S_REQ 仅一拍。
    assign rd_req = (state == S_REQ) && (opcode == OP_READ);
    assign wr_req = (state == S_REQ) && (opcode == OP_WRITE);

    always_ff @(posedge sys_clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= S_OPCODE;
            opcode    <= '0;
            addr_word <= '0;
            data_word <= '0;
            byte_cnt  <= '0;
            status    <= RESP_OK;
            timer     <= '0;
        end else begin
            case (state)
                S_OPCODE: begin
                    timer <= '0;
                    if (rx_byte_valid) begin
                        opcode   <= rx_dout;
                        byte_cnt <= '0;
                        if ((rx_dout == OP_READ) || (rx_dout == OP_WRITE))
                            state <= S_ADDR;
                        else
                            state <= S_FLUSH;
                    end
                end

                S_ADDR: begin
                    if (rx_byte_valid) begin
                        timer     <= '0;
                        addr_word <= addr_full;
                        byte_cnt  <= byte_cnt + 2'd1;
                        if (byte_cnt == 2'(ARG_BYTES - 1)) begin
                            byte_cnt <= '0;
                            if (!addr_aligned || !addr_in_range) begin
                                status <= addr_aligned ? RESP_RANGE : RESP_ALIGN;
                                // 写命令的数据照收 (S_DROP), 读命令直接回
                                if (opcode == OP_WRITE)
                                    state <= S_DROP;
                                else
                                    state <= S_TX_STATUS;
                            end else if (opcode == OP_WRITE) begin
                                state <= S_WDATA;
                            end else begin
                                state <= S_REQ;
                            end
                        end
                    end else if (timeout) begin
                        status <= RESP_FRAME;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                S_WDATA: begin
                    if (rx_byte_valid) begin
                        timer     <= '0;
                        data_word <= {data_word[23:0], rx_dout};
                        byte_cnt  <= byte_cnt + 2'd1;
                        if (byte_cnt == 2'(ARG_BYTES - 1))
                            state <= S_REQ;
                    end else if (timeout) begin
                        status <= RESP_FRAME;
                        state  <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                // 地址错误的写命令: 数据收齐 (或超时) 后回已置好的地址错误
                S_DROP: begin
                    if (rx_byte_valid) begin
                        timer    <= '0;
                        byte_cnt <= byte_cnt + 2'd1;
                        if (byte_cnt == 2'(ARG_BYTES - 1))
                            state <= S_TX_STATUS;
                    end else if (timeout) begin
                        state <= S_TX_STATUS;
                    end else begin
                        timer <= timer + TIMER_W'(1);
                    end
                end

                // 仅停留一拍: wb_master 在本拍结束的时钟沿锁存请求
                S_REQ: state <= S_WAIT;

                S_WAIT: begin
                    if (done || err) begin
                        status    <= err ? RESP_SLAVE : RESP_OK;
                        data_word <= rdata;   // 读: 返回值; 写: 无关
                        byte_cnt  <= '0;
                        state     <= S_TX_STATUS;
                    end
                end

                S_TX_STATUS: begin
                    if (tx_wr_en) begin
                        byte_cnt <= '0;
                        // 读且成功: 状态后面跟 4 字节数据
                        if ((status == RESP_OK) && (opcode == OP_READ))
                            state <= S_TX_DATA;
                        else
                            state <= S_OPCODE;
                    end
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
                        status <= RESP_FRAME;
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
