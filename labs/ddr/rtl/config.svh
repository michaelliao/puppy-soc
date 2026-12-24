// global config

`ifndef CONFIG_SVH
`define CONFIG_SVH

// Gowin IP (PLL, DVI TX) for synthesis; Icarus uses the behavioural models.
`ifndef __ICARUS__
`define VENDOR_GOWIN
`endif

`endif
