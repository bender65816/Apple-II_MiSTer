# Prebuilt MiSTer Binaries (`bender65816/Apple-II_MiSTer`)

Ready-to-run Apple IIe Cyclone V FPGA bitstream built from `integration` (`1560da1` / RTL `20cb95f`, 2026-12-20).

Timing-closed across **all 4 Slow/Fast corners** in Quartus Prime 17.0.2 (`SEED 2`, **`23,598 / 41,910` ALMs [56.3%, `-12,074` ALMs reclaimed from `35,672`]**, **`430 / 553` M10K RAM blocks [77.8%, `-52` M10Ks reclaimed from `482`]**, **`56 / 112` DSP blocks [50.0%, `-41` DSPs reclaimed]**, **`9 / 10` GCLK spines**, `0` unconstrained or ripple clocks, **`0.000 TNS`** across all 4 corners: `+14.057 ns` `CLK_14M` / `+12.390 ns` `CLK_VIDEO` / `+0.341 ns` `pll_hdmi` worst setup slack, `+0.115 ns` overall worst hold slack). Works self-contained with stock `Main_MiSTer` (`0` `sys/` modifications).

## Installation on MiSTer SD Card

1. Copy `Apple-II-bender-beta_20261220.rbf` to `/media/fat/_Computer/` (or `/media/fat/_Test/`).
2. It appears in the MiSTer menu as **`Apple-II-bender-beta`** alongside any existing `Apple-II` core and shares `/media/fat/games/Apple-II/` (disk images, palettes, Joy2Key maps, `Apple-II.CFG`, and `SS_VERSION = 1` save states).

## Changelog

### `2026-12-20` (`1560da1` / RTL `20cb95f` — Cyclone V Resource Reclamation & Hardware-Accuracy Refactoring)
- **Slot 7 ProDOS `hdd.sv` M10K & `PHI0` Qualification (`~-4,940` ALMs)**:
  - Replaces multi-process register-array `sector_buf` (`5,006` ALMs) with synchronous dual-port M10Ks, qualifies all `$C0F0-$C0F8` bus side effects on `PHI0` cycle end, and sets `reg_status` error bit on write-protect (`$2B`) so ProDOS `ROR $C0F1` receives `Carry = 1`.
- **Phasor Shared Dual SSI-263AP Vocal-Tract Engine (`~-1,400` ALMs, `-12` DSPs, `-4` M10Ks)**:
  - Time-multiplexes a single bit-exact switched-capacitor vocal-tract filter (`ssi263_tract`) and `{socket_id, bank}` `16x24` capacitor-plate M10Ks across both SSI-263AP speech sockets (`0 LSB` filter state difference).
- **Single Movable Slot 4/5 AppleMouse II & Compressed `jt6805` Microcode (`~-1,420` ALMs)**:
  - Unifies `mouse_4` and `mouse_5` into a single movable Slot 4/5 `applemouse` card with live OSD auto-vacate, compresses `jt6805` microcode into 5 inline-initialized synchronous M10Ks (`4096x8` index + `256x39` unique micro-word palette), and qualifies MC6821 PIA register writes & IRQ clears on `PHI0`.
- **5.25" WOZ Disk II Shared Controller, `DISK_CE` & 16 KB `BIDIR_DUAL_PORT` M10Ks (`~-1,150` ALMs, `-32` M10Ks, `-1` GCLK)**:
  - Eliminates the `clk_14m_disk` LUT-gated clock (`GCLK8`), running `woz_floppy_controller` on continuous `CLK_14M` (preventing mid-`SD_ACK` freezes during `cpu_stall`) and drive mechanics on `DISK_CE`; unifies both drives onto one shared SD/WOZ1/WOZ2/FLUX track loader; replaces `woz_cell525` divider/LUTs with closed-form `Q7.10` shift-add math; right-sizes track buffers to 16 KB/drive true-dual-port M10Ks; and eliminates all async-load latches in `flux_drive.v`.
- **Unified Runtime 6502 / W65C02S CPU, IIe/Saturn `PHI0` Qualification, Font ROM Dedup & Synchronous R6551 SSC (`~-860` ALMs, `-8` M10Ks, `0` ripple clocks)**:
  - Consolidates NMOS 6502 and WDC W65C02S into one runtime-switched CPU core with genuine NMOS opcode NOP gating and NMOS BCD `N`/`Z` flag semantics (preserving `SS_VERSION = 1` save-state layout).
  - Deduplicates the 8 KB OSK font ROM via Port B of `video_generator`'s `BIDIR_DUAL_PORT` M10K (also fixing non-ROM `ioctl_wr` downloads corrupting OSK glyphs).
  - Qualifies IIe `INTC8ROM` (`$C3xx`/`$CFFF`), `$C01x` `READ_KEY`, `$C030`, `$C05x`, Language Card `$C08x`, and Slot 5 Saturn 256K `$C0Dx` against `PHI1` glitches and multi-cycle `CPU_WAIT` stalls; holds DS1216E No-Slot Clock readout bit valid across the entire `PHI0` cycle.
  - Converts the Slot 2 Super Serial Card (`R6551`) to synchronous `CLK_14M` with a 24-bit `1.8432 MHz` fractional NCO (`0.03 ppm`), single-shot `PHI0` Status/Data IRQ & `RDRF` clearing, and 74LS279 `/IOSEL` + `$CFFF` `$C800-$CFFF` expansion ROM latching.
- **Video, OSK, Dividers, Input & Savestate Cleanup (`~-2,200` ALMs, `-29` DSPs, `-2` M10Ks)**:
  - Moves `vga_controller` palette RAM to M10K and `composite_decoder` / `video_pipeline` delay lines & `savestate_manager` register shadow to MLABs; replaces RS-170A/SMPTE-170M luma/YIQ/tint and joystick calibration DSPs with exact shift-adds (`0 LSB` active pixel diff across RGB & Composite); packs OSK overlay/controller & Joy2Key maps into M10Ks; removes all 3 hardware `lpm_divide` dividers (`hdv_seek_sound` + exact `(s * 56300) >> 15` speaker reciprocal); and removes duplicate BCD calendar carry logic from `no_slot_clock`.

### `2026-12-19` (`2a4328c` — Single Movable Slot 4/5 Phasor & Upstream `.CFG` Map)
- Unifies `rtl/phasor/phasor.sv` into a single movable Slot 4/5 sound card (`-1,279` ALMs) with `P3OST`/`P3OUV` `.CFG` compatibility, dynamic `h1` `Card mode` / `Card volume` options, and live OSD auto-vacate.

### `2026-12-17` (`fa5cec6` — Upstream PR #57 Merged)
- Applied Engineering Phasor (12-Voice), Mockingboard, Echo+, Dual SSI-263AP & Votrax SC-01A Speech, `PHI0` bus alignment, floating bus, `/IRQ` routing, and 16-bit signed audio mixer.

## Checksums

| File | Size | MD5 | SHA-256 |
| --- | --- | --- | --- |
| `Apple-II-bender-beta_20261220.rbf` | 3,903,100 B | `1bdb1e19e63a88bdaba17fe15d649db9` | `ee0019c7b6d746b2135bc5a56369e9779f27ced5bd68bf3d1aa4f096df233781` |
