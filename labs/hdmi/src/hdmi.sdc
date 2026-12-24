//Copyright (C)2014-2026 GOWIN Semiconductor Corporation.
//All rights reserved.
//File Title: Timing Constraints file
//Tool Version: V1.9.12.02_SP2 (64-bit) 
//Created Time: 2026-05-11 18:40:35
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
