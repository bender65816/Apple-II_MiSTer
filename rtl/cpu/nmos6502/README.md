Unified 6502 / WDC 65C02 CPU core
Copyright (c) 2026 Jamie Blanks

Runtime `wdc_mode` input selects between NMOS 6502 (`0`) and WDC W65C02S (`1`)
opcode decoding, bus cycle behavior, RMW writeback vs re-read, `JMP ($xxFF)`
page-boundary behavior, interrupt `D` flag clearing, and decimal `ADC`/`SBC`
flags and cycle counts.
