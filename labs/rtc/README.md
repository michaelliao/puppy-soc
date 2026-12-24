# RTC

PCF8563 RTC (I2C slave address `0x51`) behind a UART command interface.

```
top.sv  UART command FSM
  └─ rtc.sv  PCF8563 register transactions (seg_sel / req / done / err)
      └─ i2c.sv  byte-level I2C master (open-drain iic_scl / iic_sda)
```

50 MHz `sys_clk`, I2C at 100 kHz. `iic_scl`/`iic_sda` are open-drain and
need board pullups (2.2 kΩ typ.). `rtc.cst` holds the pin constraints.

## UART protocol

921600 baud, 8-N-1. Multi-byte values MSB first. All date/time bytes are
**raw** PCF8563 registers: BCD unconverted, VL bit (bit 7 of seconds) and
century bit (bit 7 of month) pass through unmasked, no range checks —
cleaning up is the host's job.

- time = regs `0x02..0x04`, 3 bytes, 32-bit word `0x00HHMMSS`
- date = regs `0x05..0x08`, 4 bytes, 32-bit word `0xYYMMWWDD` (`WW` = weekday)
- the low byte of a word maps to the lowest register address

| Command    | Request (rx)          | Response (tx)                    |
|------------|-----------------------|----------------------------------|
| Read date  | `00`                  | `YY MM WW DD` (4 bytes)          |
| Read time  | `01`                  | `00 HH MM SS` (4 bytes)          |
| Write date | `02 YY MM WW DD`      | `00`, or `01` on error           |
| Write time | `03 00 HH MM SS`      | `00`, or `01` on error           |

Example: send `01`, receive `00 12 34 56` → 12:34:56. Send
`02 27 12 03 1F`, receive `00` → date set to 2027-12-31, weekday 3.

A read always replies exactly 4 bytes (on I2C failure the read buffer is
cleared, so the reply is `00 00 00 00`); a write always replies exactly 1
status byte — response lengths are predictable, the host never loses sync.

A write (and unknown-opcode handling) answers `01` when:

- any I2C byte is NACKed (chip absent / bus fault);
- the host pauses for 10 ms in the middle of a write command (partial
  command dropped);
- the opcode is unknown: following bytes are discarded until rx has been
  quiet for 10 ms, then a single `01` is sent.

## Simulation

`tb/top_tb.sv` instantiates a behavioural PCF8563 model
(`tb/pcf8563_model.svh`, logs every register write) with pullups on the
I2C lines and covers reads, write + read-back, segment isolation, timeouts
and unknown opcodes:

```powershell
cd rtc; ..\Make.ps1
```

## Log

First read second=0xC6: bit7 = VL = 1: not initialized.

```
>> 00
<< 00 02 02 26

>> 01
<< 00 17 06 C6
```

Write and read again:

```
>> 00
<< 26 11 01 30

>> 01
<< 00 08 49 55
```

Date = 2026-11-30 Mon, time = 08:49:55.

## Wishbone (future)

`rtc.sv`'s request interface (`seg_sel`, `wr_req`/`rd_req` + `done`/`err`)
is shaped to sit under a wishbone adapter so the CPU can access the RTC
directly; requests are single-cycle pulses.
