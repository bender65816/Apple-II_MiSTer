# Prebuilt MiSTer Binaries (`bender65816/Apple-II_MiSTer`)

Ready-to-run Apple IIe Cyclone V FPGA bitstream built from `integration` (`08954be` / `pr/single-phasor` `2a4328c`, 2026-12-19), combining merged upstream PR **#57** (`fa5cec6`) with the **Single Movable Slot 4/5 Phasor** optimization (`pr/single-phasor`).

Timing-closed across **all 4 Slow/Fast corners** in Quartus Prime 17.0.2 (`SEED 2`, **`34,393 / 41,910` ALMs [82%, `-1,279` ALMs saved]**, **`473 / 553` M10K RAM blocks [86%]**, `97 / 112` DSP blocks [87%], **`0.000 TNS`** across all 4 corners: `+5.391 ns` `CLK_14M` / `+3.683 ns` `CLK_VIDEO` / `+0.373 ns` `pll_hdmi` worst setup slack, `+0.120 ns` `CLK_14M` / `+0.082 ns` overall worst hold slack). Works self-contained with stock `Main_MiSTer` (`0` `sys/` modifications).

## Installation on MiSTer SD Card

1. Copy `Apple-II-bender-beta_20261219.rbf` to `/media/fat/_Computer/` (or `/media/fat/_Test/`).
2. It appears in the MiSTer menu as **`Apple-II-bender-beta`** alongside any existing `Apple-II` core and shares `/media/fat/games/Apple-II/` (disk images, palettes, Joy2Key maps, `Apple-II.CFG`, and save states).

## Changelog

### `2026-12-19` (`2a4328c` — Single Movable Slot 4/5 Phasor & Upstream `.CFG` Map)
- **Single Movable Sound Card Architecture (`-1,279` Cyclone V ALMs, `85% -> 82%`)**:
  - Unifies `rtl/phasor/phasor.sv` into a single self-contained `phasor` instance (2x Rockwell R6522 VIAs, 4x GI AY-3-8913 PSGs = 12 voices, PH1/PH2 GALs, dual SSI-263AP speech sockets + Votrax SC-01A, ~10.2 kHz RC anti-alias LPF, and ~20 Hz AC-coupling DC blocker) dynamically routed to **Slot 4** or **Slot 5**.
  - Restores upstream's 2-bit `P3OST` (`status[29:28]`: `Slot 4: Sound Card, Mouse, Z80 Softcard, Empty`) and `P3OUV` (`status[31:30]`: `Slot 5: Mouse, Sound Card, 256K Saturn, Empty`) status-bit layout for `Apple-II.CFG` backward compatibility.
  - Adds dynamic `h1`-masked **`Hardware -> Card mode: Phasor / Mockingboard / Echo+`** and **`Audio & Video -> Card volume: 100% / 75% / 50% / 25%`** (automatically hidden when neither Slot 4 nor Slot 5 holds `Sound Card`), plus live OSD auto-vacate (moving `Sound Card` to Slot 5 automatically sets Slot 4 to `Empty`, and vice versa).
  - Cleanly resets card state on live slot/mode changes and dynamically frees the vacated slot for `no_slot_clock`.

### `2026-12-17` (`fa5cec6` — Upstream PR #57 Merged)
- **Applied Engineering Phasor (12-Voice), Mockingboard, Echo+, Dual SSI-263AP & Votrax SC-01A Speech**:
  - Cycle-accurate Rockwell R6522 VIAs, four GI AY-3-8913 PSGs (`1.023` / `2.041 MHz` `PHI0`/`Q3` clock doubling & 16-level GI logarithmic DAC), dual Silicon Systems SSI-263AP speech sockets (`$Cn40` primary, `$Cn20` secondary, `$Cn60` dual broadcast, smart centered-mono to stereo speech panning), and Mockingboard Sound/Speech I Votrax SC-01A phoneme & 4-level inflection compatibility on `VIA1 ORB`/`CB1`.
  - Native Apple IIe `PHI0` cycle-commit bus alignment, VIA1/VIA2/SSI `/IRQ` -> `IRQ_n` routing (`NMI_n` tied high), `VIDEO_DL` floating-bus readback, and 16-bit signed audio mixer (`AUDIO_S = 1`) with ~20 Hz AC-coupling on `$C030` speaker and floppy drive sound.

## Checksums

| File | Size | MD5 | SHA-256 |
| --- | --- | --- | --- |
| `Apple-II-bender-beta_20261219.rbf` | 4,399,972 B | `88764e02faf413481cf7fd3b37f88f26` | `9623f9eb5644e36f16007e0d5ba87dff103c4de7d3c2596b7bd8d7c536753735` |
