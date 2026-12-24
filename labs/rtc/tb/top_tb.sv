`timescale 1ns / 1ps

`include "pcf8563_model.svh"

// rtc 顶层测试。缩小比例加快仿真 (RTL 的参数公式不变):
//   CLK 1 MHz / BAUD 100 kHz (BIT_TICKS=10) / I2C 125 kHz (quarter=2)
// 覆盖: 读日期/时间、写日期/时间 + 回读、跨段隔离 (写时间不动日期)、
// 载荷超时、未知命令码。读回值与模型寄存器初值/写入值逐字节比对，
// 寄存器映射另由模型的 write 日志人工核对。
module top_tb;

    localparam int CLK_HZ    = 1_000_000;
    localparam int BAUD      = 100_000;
    localparam int I2C_HZ    = 125_000;
    localparam int TIMEOUT   = 1_000;              // 1 ms
    localparam int BIT_TICKS = CLK_HZ / BAUD;      // 10

    logic clk = 1'b0;
    always #500 clk = ~clk;                        // 1 us period

    logic rst_n = 1'b0;
    logic rx    = 1'b1;
    logic tx;
    wire  iic_scl, iic_sda;

    pullup(iic_scl);
    pullup(iic_sda);

    top #(
        .CLK_FREQ_HZ  (CLK_HZ),
        .BAUD_RATE    (BAUD),
        .I2C_FREQ_HZ  (I2C_HZ),
        .TIMEOUT_TICKS(TIMEOUT)
    ) dut (
        .sys_clk  (clk),
        .rst_n    (rst_n),
        .uart_rxd (rx),
        .uart_txd (tx),
        .iic_scl  (iic_scl),
        .iic_sda  (iic_sda)
    );

    pcf8563_model pcf (.scl(iic_scl), .sda(iic_sda));

    int errors = 0;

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

    task automatic capture_byte(output logic [7:0] b);
        @(negedge tx);                             // start bit edge
        repeat (BIT_TICKS / 2) @(posedge clk);     // align to midpoint
        if (tx !== 1'b0) begin
            $error("capture: start bit not low");
            errors++;
        end
        for (int i = 0; i < 8; i++) begin
            repeat (BIT_TICKS) @(posedge clk);
            b[i] = tx;
        end
        repeat (BIT_TICKS) @(posedge clk);
        if (tx !== 1'b1) begin
            $error("capture: stop bit not high");
            errors++;
        end
    endtask

    // 读命令: 发 opcode, 收 4 字节, 与期望逐字比对
    task automatic cmd_read(input logic [7:0] opcode, input logic [31:0] exp,
                            input string what);
        logic [7:0]  tmp;
        logic [31:0] got;
        got = '0;
        drive_byte(opcode);
        repeat (4) begin
            capture_byte(tmp);
            got = {got[23:0], tmp};
        end
        if (got !== exp) begin
            $error("FAIL: %s: expected %08h, got %08h", what, exp, got);
            errors++;
        end else begin
            $display("PASS: %s -> %08h", what, got);
        end
    endtask

    // 写命令: 发 opcode + 4 字节载荷, 收 1 字节状态
    task automatic cmd_write(input logic [7:0] opcode, input logic [31:0] payload,
                             input logic [7:0] exp_status, input string what);
        logic [7:0] got;
        drive_byte(opcode);
        for (int i = 3; i >= 0; i--)
            drive_byte(payload[8*i +: 8]);
        capture_byte(got);
        if (got !== exp_status) begin
            $error("FAIL: %s: status %02h, expected %02h", what, got, exp_status);
            errors++;
        end else begin
            $display("PASS: %s (status %02h)", what, got);
        end
    endtask

    initial begin
        $dumpfile("top_tb.vcd");
        $dumpvars(0, top_tb);

        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // 1. 上电读: 模型初值 2026-11-30 Mon / 12:34:56
        cmd_read(8'h00, 32'h2611_0130, "read date 2026-11-30 Mon");
        cmd_read(8'h01, 32'h0012_3456, "read time 12:34:56");

        // 2. 写日期 2027-12-31, WW=03 (原始字节, 不校验) + 回读
        cmd_write(8'h02, 32'h2712_031F, 8'h00, "write date 2027-12-31 WW=03");
        cmd_read (8'h00, 32'h2712_031F, "read back date");

        // 3. 写时间 23:45:67 (秒 0x67 非法 BCD, 按 RAW 直通) + 回读;
        //    日期段应不受影响
        cmd_write(8'h03, 32'h0023_4567, 8'h00, "write time 23:45:67 raw");
        cmd_read (8'h01, 32'h0023_4567, "read back time");
        cmd_read (8'h00, 32'h2712_031F, "date unchanged after time write");

        // 4. 载荷超时: 只发 2/4 字节, 等超时后应回 01
        drive_byte(8'h02);
        drive_byte(8'h27);
        drive_byte(8'h12);
        begin
            logic [7:0] got;
            capture_byte(got);                     // 等待含超时窗口
            if (got !== 8'h01) begin
                $error("FAIL: payload timeout: status %02h, expected 01", got);
                errors++;
            end else
                $display("PASS: payload timeout -> 01");
        end

        // 5. 未知命令码: 静默超时后应回 01
        begin
            logic [7:0] got;
            drive_byte(8'hFF);
            capture_byte(got);
            if (got !== 8'h01) begin
                $error("FAIL: unknown opcode: status %02h, expected 01", got);
                errors++;
            end else
                $display("PASS: unknown opcode -> 01");
        end

        // 6. 超时丢弃后命令解析器仍能正常工作
        cmd_read(8'h01, 32'h0023_4567, "read time after errors");

        if (errors == 0)
            $display("\nrtc top: ALL TESTS PASSED");
        else
            $display("\nrtc top: %0d CHECKS FAILED", errors);

        $finish;
    end

    // safety net so a hung FSM doesn't run forever
    initial begin
        #20_000_000;
        $display("TIMEOUT");
        $finish;
    end

endmodule
