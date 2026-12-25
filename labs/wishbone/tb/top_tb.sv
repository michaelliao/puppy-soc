`timescale 1ns / 1ps

// wishbone 顶层测试：UART 命令 -> wb_master -> wb_intercon -> wb_sram / wb_leds。
// 缩小比例加快仿真 (RTL 的参数公式不变)：
//   CLK 4 MHz / BAUD 200 kHz (BIT_TICKS=20) / 超时 1 ms
//
// 覆盖：
//   - SRAM 写 / 回读 (含 0x0080_0020 <- a1b2c3d4 -> mem[8])，直接比对 mem
//   - LED 只写 bit 0，读回 {31'b0, leds[n]}
//   - slave 内部越界、没接 slave 的 slot -> 01，存储和 LED 不变
//   - 地址未对齐 -> FE，地址越出 wishbone 范围 -> FD；地址错误的写命令照收 4 字节数据
//   - UART 帧错误 -> FF：未知命令码 (静默后回)、地址 / 数据没收齐就超时
//   - 连发：10 条命令不等应答
//   - 总线协议监视：stb 单拍且在 cyc 内、slave 不在请求当拍应答、应答后 cyc 即撤、
//     slot 译码和 slave 内的字地址
module top_tb;

    localparam int CLK_HZ    = 4_000_000;
    localparam int BAUD      = 200_000;            // BIT_TICKS = 20
    localparam int BIT_TICKS = CLK_HZ / BAUD;
    localparam int TIMEOUT_TICKS = 4000;           // 1 ms at 4 MHz
    localparam real CLK_NS    = 1_000_000_000.0 / CLK_HZ;
    localparam real BIT_NS    = CLK_NS * BIT_TICKS;   // 一位的时间

    localparam logic [31:0] SRAM_BASE = 32'h0080_0000;   // slot 0
    localparam logic [31:0] LEDS_BASE = 32'h0090_0000;   // slot 1

    localparam logic [7:0] RESP_OK    = 8'h00;
    localparam logic [7:0] RESP_SLAVE = 8'h01;
    localparam logic [7:0] RESP_FRAME = 8'hFF;
    localparam logic [7:0] RESP_ALIGN = 8'hFE;
    localparam logic [7:0] RESP_RANGE = 8'hFD;

    logic clk = 1'b0;
    always #125 clk = ~clk;                        // 250 ns period -> 4 MHz

    logic rst_n = 1'b0;
    logic rx    = 1'b1;
    logic tx;
    logic [7:0] leds;

    top #(.CLK_FREQ_HZ(CLK_HZ), .BAUD_RATE(BAUD),
          .TIMEOUT_TICKS(TIMEOUT_TICKS)) dut (
        .sys_clk (clk),
        .rst_n   (rst_n),
        .uart_rx (rx),
        .uart_tx (tx),
        .leds    (leds)
    );

    int errors = 0;
    int passes = 0;

    task automatic check(input bit ok, input string what);
        if (!ok) begin
            $error("FAIL: %s", what);
            errors++;
        end else begin
            $display("PASS: %s", what);
            passes++;
        end
    endtask

    // ================================================================
    //  host -> DUT
    // ================================================================
    task automatic drive_byte(input logic [7:0] b);
        rx = 1'b0;                                 // start
        repeat (BIT_TICKS) @(posedge clk);
        for (int i = 0; i < 8; i++) begin
            rx = b[i];
            repeat (BIT_TICKS) @(posedge clk);
        end
        rx = 1'b1;                                 // stop
        repeat (BIT_TICKS) @(posedge clk);
    endtask

    // ================================================================
    //  DUT -> host: 自由运行的接收器，tx 上的每个字节记入 tx_log
    // ================================================================
    logic [7:0] tx_log [$];
    time       tx_time [$];        // 每个字节起始位的时刻
    int        framing_errors = 0;

    initial begin : uart_monitor
        logic [7:0] b;
        time       t_start;
        forever begin
            @(negedge tx);                         // start bit edge
            t_start = $time;
            #(BIT_NS / 2);                         // align to midpoint
            if (tx !== 1'b0) framing_errors++;
            for (int i = 0; i < 8; i++) begin
                #(BIT_NS);
                b[i] = tx;
            end
            #(BIT_NS);                             // stop bit
            if (tx !== 1'b1) framing_errors++;
            tx_log.push_back(b);
            tx_time.push_back(t_start);
        end
    end

    // ================================================================
    //  命令：字节攒进 cmd_q 再发；应答与 exp_q 逐字节比对
    // ================================================================
    logic [7:0] cmd_q [$];
    logic [7:0] exp_q [$];
    time       t_last;             // 最后一个命令字节发完的时刻
    bit        got_all;            // 期望的应答字节收齐了
    int        latency_check = 0;  // 0 不查；1 应答在一个超时之后；2 应答在超时之前
    int        bus_cmds = 0;       // 应该上总线的命令数 (地址对齐且在 wishbone 范围内)
    int        exp_total = 0;      // 期望的应答字节总数

    task automatic cmd_byte(input logic [7:0] b);
        cmd_q.push_back(b);
    endtask

    task automatic exp_byte(input logic [7:0] b);
        exp_q.push_back(b);
    endtask

    task automatic on_bus(input logic [31:0] addr);
        if ((addr[1:0] == 2'b00) && (addr[31:24] == 8'h00) && addr[23])
            bus_cmds++;
    endtask

    // 加一条读: 01 + 地址；成功时 00 + 4 字节数据
    task automatic add_read(input logic [31:0] addr, input logic [7:0] exp,
                            input logic [31:0] exp_data);
        cmd_byte(8'h01);
        for (int i = 3; i >= 0; i--)
            cmd_byte(addr[8*i +: 8]);
        exp_byte(exp);
        if (exp == RESP_OK)
            for (int i = 3; i >= 0; i--)
                exp_byte(exp_data[8*i +: 8]);
        on_bus(addr);
    endtask

    // 加一条写: 02 + 地址 + 4 字节数据；1 字节状态
    task automatic add_write(input logic [31:0] addr, input logic [31:0] data,
                             input logic [7:0] exp);
        cmd_byte(8'h02);
        for (int i = 3; i >= 0; i--)
            cmd_byte(addr[8*i +: 8]);
        for (int i = 3; i >= 0; i--)
            cmd_byte(data[8*i +: 8]);
        exp_byte(exp);
        on_bus(addr);
    endtask

    task automatic read_cmd(input logic [31:0] addr, input logic [7:0] exp,
                            input logic [31:0] exp_data, input string name);
        cmd_q = {};
        exp_q = {};
        add_read(addr, exp, exp_data);
        run_cmd(name);
    endtask

    task automatic write_cmd(input logic [31:0] addr, input logic [31:0] data,
                             input logic [7:0] exp, input string name);
        cmd_q = {};
        exp_q = {};
        add_write(addr, data, exp);
        run_cmd(name);
    endtask

    // 发送 cmd_q，等应答收齐，与 exp_q 逐字节比对。
    // 等待上限：发完所有命令字节的时间，再加 3 个超时周期。
    task automatic run_cmd(input string name);
        int    base;
        int    bad;
        int    extra;
        int    lat_ticks;
        int    exp_lat;
        string got_s;
        string exp_s;
        string msg;
        base = tx_log.size();
        fork
            begin
                for (int i = 0; i < cmd_q.size(); i++)
                    drive_byte(cmd_q[i]);
                t_last = $time;
            end
            begin
                int waited;
                int budget;
                budget  = cmd_q.size() * (10 * BIT_TICKS) + 3 * TIMEOUT_TICKS;
                waited  = 0;
                got_all = 1'b0;
                while (waited < budget) begin
                    if (tx_log.size() >= base + exp_q.size()) begin
                        got_all = 1'b1;
                        break;
                    end
                    @(posedge clk);
                    waited++;
                end
            end
        join
        exp_total += exp_q.size();

        if (!got_all) begin
            $error("FAIL: %s: reply incomplete: %0d of %0d bytes",
                   name, tx_log.size() - base, exp_q.size());
            errors++;
            return;
        end

        bad   = 0;
        got_s = "";
        exp_s = "";
        for (int i = 0; i < exp_q.size(); i++) begin
            if (tx_log[base + i] !== exp_q[i])
                bad++;
            got_s = {got_s, $sformatf(" %02h", tx_log[base + i])};
            exp_s = {exp_s, $sformatf(" %02h", exp_q[i])};
        end
        extra = tx_log.size() - base - exp_q.size();
        // (iverilog 在三目运算符里遇到字符串操作数会崩溃, 所以用 if 拼字符串)
        msg = $sformatf("%s: reply%s", name, got_s);
        if (bad != 0)
            msg = {msg, $sformatf(", expected%s", exp_s)};
        if (extra > 0)
            msg = {msg, $sformatf(" (%0d extra byte(s))", extra)};
        check((bad == 0) && (extra == 0), msg);

        // 应答时机：最后一个命令字节发完到第一个应答字节，折成时钟数。
        // DUT 在停止位中点就收到了字节，所以立即回的应答可能比 t_last 还早 (负数)：
        // time 是无符号的，相减要按有符号数算。
        lat_ticks = int'($signed(tx_time[base] - t_last) / CLK_NS);
        if (latency_check == 1) begin
            // 超时后的应答：接收器在停止位中点 (BIT_TICKS/2 个时钟之前) 收到字节，timer 从 0
            // 数到 TIMEOUT_TICKS 超时，再加 FIFO 和发送启动的固定延迟 9 拍
            exp_lat = TIMEOUT_TICKS + 9 - BIT_TICKS / 2;
            check((lat_ticks >= exp_lat - 4) && (lat_ticks <= exp_lat + 4),
                  $sformatf("%s: reply %0d clocks after the last byte (expected %0d +- 4)",
                            name, lat_ticks, exp_lat));
        end else if (latency_check == 2)
            check(lat_ticks < TIMEOUT_TICKS,
                  $sformatf("%s: replied %0d clocks after the last byte, before the timeout",
                            name, lat_ticks));
    endtask

    // ================================================================
    //  参考模型
    // ================================================================
    logic [31:0] ref_mem [0:1023];
    logic [7:0]  ref_leds;

    // 写 SRAM：应答 00，mem 与参考模型一致
    task automatic sram_write(input int word, input logic [31:0] data, input string name);
        write_cmd(SRAM_BASE + 32'(4 * word), data, RESP_OK, name);
        ref_mem[word] = data;
        check(dut.u_wb_sram.mem[word] === data,
              $sformatf("%s: mem[%0d] = %08h", name, word, data));
    endtask

    task automatic sram_read(input int word, input string name);
        read_cmd(SRAM_BASE + 32'(4 * word), RESP_OK, ref_mem[word], name);
    endtask

    // 写 LED：应答 00，只有 bit 0 进 leds[n]
    task automatic leds_write(input int n, input logic [31:0] data, input string name);
        write_cmd(LEDS_BASE + 32'(4 * n), data, RESP_OK, name);
        ref_leds[n] = data[0];
        check(leds === ref_leds, $sformatf("%s: leds = %02h", name, ref_leds));
    endtask

    // ================================================================
    //  wishbone 协议监视 (wb_intercon.sv 头注释里的约定)
    // ================================================================
    int strobes    = 0;    // 请求 strobe 数
    int responses  = 0;    // ack + err 数
    int acks       = 0;
    int errs       = 0;
    int proto_reports = 0; // 协议违例只报前 10 条
    bit resp_last   = 1'b0;   // 上一拍有应答
    bit strobe_last = 1'b0;   // 上一拍有 strobe
    wb_pkg::slave_req_t  s_req_i;
    wb_pkg::slave_resp_t s_resp_i;

    task automatic proto_check(input bit ok, input string what);
        if (!ok) begin
            errors++;
            proto_reports++;
            if (proto_reports <= 10)
                $error("FAIL: bus protocol: %s at %0t", what, $time);
        end
    endtask

    always @(posedge clk) begin
        #1;
        if (rst_n) begin
            // 主机侧：stb 只在 cyc 内，且只是单拍
            proto_check(!dut.m_req.stb || dut.m_req.cyc, "stb without cyc");
            proto_check(!dut.m_req.stb || !strobe_last, "stb held for more than one cycle");
            // slave 不得在请求当拍应答；应答只在 cyc 内；ack / err 不同时
            proto_check(!(dut.m_req.stb && (dut.m_resp.ack || dut.m_resp.err)),
                        "response in the request cycle");
            proto_check(!(dut.m_resp.ack && dut.m_resp.err), "ack and err together");
            proto_check(!(dut.m_resp.ack || dut.m_resp.err) || dut.m_req.cyc,
                        "response outside a cycle");
            // 本工程的 slave 都在 strobe 的下一拍应答
            proto_check(!strobe_last || dut.m_resp.ack || dut.m_resp.err,
                        "no response the cycle after the strobe");
            // 应答之后 cyc 即撤，下一拍不再有应答
            proto_check(!(resp_last && dut.m_req.cyc), "cyc still up after the response");
            proto_check(!(resp_last && (dut.m_resp.ack || dut.m_resp.err)),
                        "two responses in one cycle");
            // 从机侧：只有被寻址的 slot 看到 strobe，地址是 slot 内的字地址
            for (int i = 0; i < 2; i++) begin
                s_req_i  = dut.s_req[i];    // 先整体取出再选字段 (iverilog)
                s_resp_i = dut.s_resp[i];
                proto_check(s_req_i.stb === (dut.m_req.stb && (dut.m_req.adr[20:18] == 3'(i))),
                            $sformatf("slot %0d strobe decode", i));
                proto_check(!s_req_i.stb || s_req_i.cyc, $sformatf("slot %0d stb without cyc", i));
                proto_check(!s_req_i.stb || (s_req_i.adr === dut.m_req.adr[17:0]),
                            $sformatf("slot %0d word address", i));
                proto_check(!s_req_i.stb || (s_req_i.we === dut.m_req.we),
                            $sformatf("slot %0d we", i));
                proto_check(!s_req_i.stb || (s_req_i.dat === dut.m_req.dat),
                            $sformatf("slot %0d dat", i));
                proto_check(!(s_req_i.stb && (s_resp_i.ack || s_resp_i.err)),
                            $sformatf("slot %0d answered in the request cycle", i));
                proto_check(!(s_resp_i.ack || s_resp_i.err) || s_req_i.cyc,
                            $sformatf("slot %0d response outside a cycle", i));
            end
            if (dut.m_req.stb) strobes++;
            if (dut.m_resp.ack) acks++;
            if (dut.m_resp.err) errs++;
            if (dut.m_resp.ack || dut.m_resp.err) responses++;
            strobe_last <= dut.m_req.stb;
            resp_last   <= dut.m_resp.ack || dut.m_resp.err;
        end else begin
            strobe_last <= 1'b0;
            resp_last   <= 1'b0;
        end
    end

    // ================================================================
    //  测试
    // ================================================================
    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(0, top_tb);

        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        latency_check = 2;

        // 1. 复位后 LED 全灭
        check(leds === 8'h00, "leds are all off after reset");
        ref_leds = 8'h00;

        // 2. SRAM：题设的例子、首尾两个字、若干别的字
        sram_write(8, 32'ha1b2_c3d4, "write SRAM byte 0x20 <- a1b2c3d4");
        sram_read (8, "read SRAM byte 0x20");
        sram_write(0,    32'h0000_0001, "write SRAM byte 0x00 (first word)");
        sram_write(1023, 32'hdead_beef, "write SRAM byte 0xFFC (last word)");
        sram_read (0,    "read SRAM byte 0x00");
        sram_read (1023, "read SRAM byte 0xFFC");
        begin
            int          w;
            logic [31:0] d;
            for (int i = 0; i < 8; i++) begin
                w = ((i * 337) + 101) % 1024;
                d = 32'h0bad_c0de ^ (32'(i) * 32'h0101_0101);
                sram_write(w, d, $sformatf("write SRAM word %0d", w));
                sram_read (w, $sformatf("read SRAM word %0d", w));
            end
        end

        // 3. SRAM 内部越界：01，不带数据，存储不变
        write_cmd(SRAM_BASE + 32'h0000_1000, 32'h1234_5678, RESP_SLAVE,
                  "write SRAM byte 0x1000 (out of range)");
        check(dut.u_wb_sram.mem[0] === ref_mem[0], "SRAM word 0 untouched by the out-of-range write");
        read_cmd (SRAM_BASE + 32'h0000_1000, RESP_SLAVE, '0, "read SRAM byte 0x1000 (out of range)");
        read_cmd (SRAM_BASE + 32'h000f_fffc, RESP_SLAVE, '0, "read SRAM byte 0xFFFC (out of range)");
        sram_read (8, "read SRAM byte 0x20 again (unchanged)");

        // 4. LED：只写 bit 0
        leds_write(0, 32'h0000_0001, "set leds[0]");
        leds_write(1, 32'hdead_beef, "set leds[1] (only bit 0 is written)");
        leds_write(2, 32'h0000_0001, "set leds[2]");
        leds_write(2, 32'hffff_fffe, "clear leds[2] (bit 0 is 0)");
        leds_write(7, 32'h0000_0001, "set leds[7]");
        read_cmd(LEDS_BASE + 32'h04, RESP_OK, 32'h0000_0001, "read leds[1]");
        read_cmd(LEDS_BASE + 32'h08, RESP_OK, 32'h0000_0000, "read leds[2]");
        read_cmd(LEDS_BASE + 32'h1c, RESP_OK, 32'h0000_0001, "read leds[7]");
        read_cmd(LEDS_BASE + 32'h14, RESP_OK, 32'h0000_0000, "read leds[5] (never written)");
        write_cmd(LEDS_BASE + 32'h0020, 32'h0000_0001, RESP_SLAVE,
                  "write LED byte 0x20 (out of range)");
        check(leds === ref_leds, "leds untouched by the out-of-range write");
        read_cmd (LEDS_BASE + 32'h0020, RESP_SLAVE, '0, "read LED byte 0x20 (out of range)");

        // 5. 没接 slave 的 slot：wb_intercon 以 ERR 结束 -> 01
        write_cmd(32'h00a0_0000, 32'h5555_5555, RESP_SLAVE, "write slot 2 (no slave)");
        read_cmd (32'h00f0_0000, RESP_SLAVE, '0, "read slot 7 (no slave)");
        read_cmd (32'h00ff_fffc, RESP_SLAVE, '0, "read slot 7 last word (no slave)");

        // 6. 地址错误：FE / FD，命令不上总线
        read_cmd (SRAM_BASE + 32'h21, RESP_ALIGN, '0, "read a misaligned address");
        write_cmd(SRAM_BASE + 32'h22, 32'h1122_3344, RESP_ALIGN,
                  "write a misaligned address (data consumed)");
        check(dut.u_wb_sram.mem[8] === 32'ha1b2_c3d4, "SRAM word 8 untouched by the misaligned write");
        write_cmd(LEDS_BASE + 32'h03, 32'hffff_ffff, RESP_ALIGN, "write LEDs at a misaligned address");
        check(leds === ref_leds, "leds untouched by the misaligned write");
        read_cmd (32'h0000_0000, RESP_RANGE, '0, "read 0x0000_0000 (outside Wishbone)");
        read_cmd (32'h007f_fffc, RESP_RANGE, '0, "read 0x007F_FFFC (below the range)");
        write_cmd(32'h0100_0000, 32'h0000_0000, RESP_RANGE, "write 0x0100_0000 (above the range)");
        read_cmd (32'hffff_fffc, RESP_RANGE, '0, "read 0xFFFF_FFFC (outside Wishbone)");
        read_cmd (32'h0000_0021, RESP_ALIGN, '0, "misaligned and out of range -> FE (alignment first)");

        // 地址错误的写命令后面紧跟一条正常命令：4 字节数据被吃掉，应答顺序正确
        cmd_q = {};
        exp_q = {};
        add_write(SRAM_BASE + 32'h22, 32'h55aa_55aa, RESP_ALIGN);
        add_read (SRAM_BASE + 32'h20, RESP_OK, ref_mem[8]);
        latency_check = 0;
        run_cmd("misaligned write followed by a good read, back-to-back");
        check(dut.u_wb_sram.mem[8] === ref_mem[8], "SRAM word 8 still unchanged");
        latency_check = 2;

        // 7. UART 帧错误 -> FF，之后解析器照常工作
        latency_check = 1;
        // 未知命令码：后面的字节一律丢弃，静默后回一个 FF
        cmd_q = {};
        exp_q = {};
        cmd_byte(8'h05); cmd_byte(8'h00); cmd_byte(8'h80); cmd_byte(8'h00); cmd_byte(8'h20);
        exp_byte(RESP_FRAME);
        run_cmd("unknown opcode 05 followed by 4 junk bytes");
        cmd_q = {};
        exp_q = {};
        cmd_byte(8'h00); cmd_byte(8'h01); cmd_byte(8'h02);
        exp_byte(RESP_FRAME);
        run_cmd("unknown opcode 00 followed by junk opcodes");
        cmd_q = {};
        exp_q = {};
        cmd_byte(8'hff);
        exp_byte(RESP_FRAME);
        run_cmd("unknown opcode ff");
        // 地址没收齐
        cmd_q = {};
        exp_q = {};
        cmd_byte(8'h01); cmd_byte(8'h00); cmd_byte(8'h80);
        exp_byte(RESP_FRAME);
        run_cmd("read command with 2 of 4 address bytes");
        cmd_q = {};
        exp_q = {};
        cmd_byte(8'h02); cmd_byte(8'h00); cmd_byte(8'h80); cmd_byte(8'h00);
        exp_byte(RESP_FRAME);
        run_cmd("write command with 3 of 4 address bytes");
        // 数据没收齐：不得写入
        cmd_q = {};
        exp_q = {};
        cmd_byte(8'h02); cmd_byte(8'h00); cmd_byte(8'h80); cmd_byte(8'h00); cmd_byte(8'h20);
        cmd_byte(8'h11); cmd_byte(8'h22);
        exp_byte(RESP_FRAME);
        run_cmd("write command with 2 of 4 data bytes");
        check(dut.u_wb_sram.mem[8] === ref_mem[8], "SRAM word 8 untouched by the partial write");
        // 地址错误且数据没收齐：回先查出的地址错误
        cmd_q = {};
        exp_q = {};
        cmd_byte(8'h02); cmd_byte(8'h00); cmd_byte(8'h80); cmd_byte(8'h00); cmd_byte(8'h23);
        cmd_byte(8'h11);
        exp_byte(RESP_ALIGN);
        run_cmd("misaligned write with 1 of 4 data bytes -> FE");
        latency_check = 2;
        sram_read (8, "read SRAM byte 0x20 after the frame errors");
        leds_write(3, 32'h0000_0001, "set leds[3] after the frame errors");

        // 8. 连发：10 条命令不等应答
        cmd_q = {};
        exp_q = {};
        add_write(SRAM_BASE + 32'h40, 32'h1234_5678, RESP_OK);  ref_mem[16] = 32'h1234_5678;
        add_write(LEDS_BASE + 32'h00, 32'h0000_0000, RESP_OK);  ref_leds[0] = 1'b0;
        add_read (SRAM_BASE + 32'h40, RESP_OK, 32'h1234_5678);
        add_read (SRAM_BASE + 32'h41, RESP_ALIGN, '0);
        add_write(32'h00b0_0000, 32'h0000_0000, RESP_SLAVE);    // slot 3: no slave
        add_read (LEDS_BASE + 32'h1c, RESP_OK, 32'h0000_0001);
        add_write(SRAM_BASE + 32'h44, 32'h0f0f_0f0f, RESP_OK);  ref_mem[17] = 32'h0f0f_0f0f;
        add_write(SRAM_BASE + 32'h0000_1000, 32'hffff_ffff, RESP_SLAVE);
        add_read (SRAM_BASE + 32'h44, RESP_OK, 32'h0f0f_0f0f);
        add_read (LEDS_BASE + 32'h00, RESP_OK, 32'h0000_0000);
        latency_check = 0;
        run_cmd("10 commands back-to-back");
        check((dut.u_wb_sram.mem[16] === ref_mem[16]) && (dut.u_wb_sram.mem[17] === ref_mem[17]),
              "streamed SRAM writes landed");
        check(leds === ref_leds, $sformatf("streamed LED write landed: leds = %02h", leds));

        // 9. 收尾
        repeat (BIT_TICKS * 120) @(posedge clk);
        check(tx_log.size() == exp_total,
              $sformatf("no stray reply bytes (%0d received, %0d expected)", tx_log.size(), exp_total));
        check(framing_errors == 0, $sformatf("no framing errors on tx (%0d)", framing_errors));
        check((strobes == bus_cmds) && (responses == strobes),
              $sformatf("bus: %0d strobes, %0d responses, %0d commands expected",
                        strobes, responses, bus_cmds));
        $display("INFO: bus responses: %0d ack, %0d err", acks, errs);

        if (errors == 0)
            $display("\nwishbone top: ALL TESTS PASSED (%0d/%0d)", passes, passes + errors);
        else
            $display("\nwishbone top: %0d TESTS FAILED (%0d passed)", errors, passes);

        $finish;
    end

    // safety net so a hung FSM doesn't run forever
    initial begin
        #200_000_000;
        $display("TIMEOUT");
        $finish;
    end

endmodule
