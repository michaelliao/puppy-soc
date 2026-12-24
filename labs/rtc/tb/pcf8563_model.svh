// 行为级 PCF8563 模型 (仅够本 tb 用)：
// - 7 位从机地址 0x51，寄存器空间 0x00..0x0F，地址指针读写均自增
// - 支持普通 START、重复 START、STOP；地址/数据一律回 ACK
// - 不模拟计时走时、报警、VL/century 位语义 (纯存储)
// - 每次寄存器写入打印一行日志，便于人工核对寄存器映射
module pcf8563_model (
    inout wire scl,
    inout wire sda
);

    logic [7:0] regs [0:15];

    initial begin
        for (int i = 0; i < 16; i++) regs[i] = 8'h00;
        regs[8'h02] = 8'h56;  // 56 s
        regs[8'h03] = 8'h34;  // 34 min
        regs[8'h04] = 8'h12;  // 12 h
        regs[8'h05] = 8'h30;  // 30 day
        regs[8'h06] = 8'h01;  // Monday
        regs[8'h07] = 8'h11;  // November
        regs[8'h08] = 8'h26;  // 2026
    end

    logic sda_drive = 1'b0;                  // 1 = 拉低 (开漏)
    assign sda = sda_drive ? 1'b0 : 1'bz;

    typedef enum logic [2:0] {
        M_IDLE,      // 总线空闲
        M_ADDR,      // 移位地址字节
        M_REGPTR,    // 移位寄存器地址 (写指针)
        M_WR,        // 移位写入数据
        M_RD         // 逐位送出数据
    } m_state_t;

    m_state_t m_state = M_IDLE;
    logic [7:0] shift_in;
    logic [7:0] shift_out;
    int         bit_cnt = 0;                 // 当前字节内已见的 SCL 上升沿数
    logic [3:0] ptr;
    logic       master_acked;
    logic       rd_pending = 1'b0;           // 读方向首个字节已在地址拍装载

    // START / 重复 START: SCL 高时 SDA 下降沿
    always @(negedge sda) begin
        if (scl === 1'b1) begin
            $display("[pcf] %0t START", $time);
            m_state   = M_ADDR;
            bit_cnt   = 0;
            sda_drive = 1'b0;
        end
    end

    // STOP: SCL 高时 SDA 上升沿
    always @(posedge sda) begin
        if (scl === 1'b1) begin
            $display("[pcf] %0t STOP", $time);
            m_state   = M_IDLE;
            bit_cnt   = 0;
            sda_drive = 1'b0;
        end
    end

    // SCL 上升沿采样
    always @(posedge scl) begin
        case (m_state)
            M_ADDR, M_REGPTR, M_WR: begin
                if (bit_cnt < 8)
                    shift_in = {shift_in[6:0], sda};
                bit_cnt = bit_cnt + 1;
            end
            M_RD: begin
                if (bit_cnt == 8)            // 第 9 拍: 采主机的 ACK
                    master_acked = (sda === 1'b0);
                bit_cnt = bit_cnt + 1;
            end
            default: ;
        endcase
    end

    // SCL 下降沿驱动
    always @(negedge scl) begin
        if (bit_cnt == 8) begin
            // 第 9 拍 ACK 槽
            case (m_state)
                M_ADDR: begin
                    $display("[pcf] %0t addr byte %02h (ptr=%02h)",
                             $time, shift_in, ptr);
                    if (shift_in[7:1] == 7'h51) begin
                        sda_drive = 1'b1;    // ACK
                        if (shift_in[0]) begin
                            m_state    = M_RD;
                            shift_out  = regs[ptr];
                            rd_pending = 1'b1;
                        end else begin
                            m_state = M_REGPTR;
                        end
                    end else begin
                        m_state = M_IDLE;    // 地址不匹配, 不应答
                    end
                end
                M_REGPTR: begin
                    ptr       = shift_in[3:0];
                    m_state   = M_WR;
                    sda_drive = 1'b1;        // ACK
                end
                M_WR: begin
                    regs[ptr] = shift_in;
                    $display("[pcf8563] %0t ns: write reg 0x%02h <- 0x%02h",
                             $time, ptr, shift_in);
                    ptr       = ptr + 4'd1;
                    sda_drive = 1'b1;        // ACK
                end
                M_RD: begin
                    sda_drive = 1'b0;        // 释放 SDA 给主机应答
                end
                default: ;
            endcase
        end else if (bit_cnt == 9) begin
            // ACK 槽结束, 释放总线, 准备下一字节
            sda_drive = 1'b0;
            bit_cnt   = 0;
            if (m_state == M_RD && master_acked) begin
                if (rd_pending)
                    rd_pending = 1'b0;       // 首字节已在地址拍装载, 不递增
                else begin
                    ptr       = ptr + 4'd1;
                    shift_out = regs[ptr];
                end
            end
            // bit0 必须在本低电平期就摆好, 等下一个 negedge 就晚一拍。
            // 仅在主机 ACK (事务继续) 时预驱动: 主机 NACK 即宣告最后一个
            // 字节, 随后主机会发 STOP, 从机必须释放 SDA 让 STOP 的
            // 上升沿出现, 否则总线被从机锁死。
            if (m_state == M_RD && master_acked)
                sda_drive = ~shift_out[7];
        end else if (m_state == M_RD) begin
            sda_drive = ~shift_out[7 - bit_cnt];   // 低电平表示 0
        end
    end

endmodule
