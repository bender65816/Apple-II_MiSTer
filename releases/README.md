# Prebuilt MiSTer Binaries (`bender65816/Apple-II_MiSTer`)

Ready-to-run Apple IIe Cyclone V FPGA bitstream built from `integration` (`22829c5` / `pr/phasor-soundcard` `bd8d1c8`, 2026-12-17), upgrading the core's sound card subsystem to the cycle-accurate **Applied Engineering Phasor (12-Voice) / Mockingboard / Echo+** architecture with **dual Silicon Systems SSI-263AP speech sockets**, **Votrax SC-01A phoneme & inflection compatibility**, **native Apple IIe floating-bus & `/IRQ` routing**, and a **full 16-bit signed stereo audio pipeline**.

Timing-closed across **all 4 Slow/Fast corners** in Quartus Prime 17.0.2 (`SEED 2`, **`35,672 / 41,910` ALMs [85%]**, **`473 / 553` M10K RAM blocks [86%]**, `97 / 112` DSP blocks [87%], **`0.000 TNS`** across all 4 corners: `+6.364 ns` `CLK_14M` / `+4.562 ns` `CLK_VIDEO` / `+0.190 ns` `pll_hdmi` worst setup slack, `+0.137 ns` `CLK_14M` / `+0.069 ns` `pll_hdmi` / `+0.032 ns` overall worst hold slack). Works self-contained with stock `Main_MiSTer` (`0` `sys/` modifications).

## Installation on MiSTer SD Card

1. Copy `Apple-II-bender-beta_20261217.rbf` to `/media/fat/_Computer/` (or `/media/fat/_Test/`).
2. It appears in the MiSTer menu as **`Apple-II-bender-beta`** alongside any existing `Apple-II` core and shares `/media/fat/games/Apple-II/` (disk images, palettes, Joy2Key maps, and save states).

## Changelog (`2026-12-17` — `bd8d1c8`)

- **Applied Engineering Phasor (12-Voice), Mockingboard & Echo+ Across Slots 4 and 5 (`Hardware -> Slot 4 / Slot 5`)**:
  - Per-slot selection of **Phasor**, **Mockingboard**, or **Echo+** in **Slot 4** (default: `Phasor`) and/or **Slot 5** (default: `Mouse`), enabling both single-card 12-voice Phasor auto-switching (powers on in 100% Mockingboard-compatible mode with speech and switches to 12-voice Phasor Native or Echo+ via `$C0n0–$C0nF` PH1 GAL decode) and simultaneous **Dual-Slot 12-Voice Mockingboard** configurations across Slots 4 and 5.
  - Cycle-accurate Rockwell R6522 VIAs (`N + 2` `PHI0` Timer 1/2 periods, free-running `T1C`/`T2C` & `T1L`/`T2L` retention across warm `/RES`, shift register, and same-cycle timer-vs-read race handling) and four General Instrument AY-3-8913 PSGs (`1.023 MHz` `PHI0` / `2.041 MHz` `Q3` clock doubling, hardware PH2 GAL secondary chip-select latches, `R7=$3F`/`R14=$0E`/`R15=$0F` readback masks, 16-level GI logarithmic DAC, ~10.2 kHz RC anti-alias LPF, ~20 Hz AC-coupling DC blocker, and `Audio & Video -> Card volume: 100% / 75% / 50% / 25%`).
- **Dual Silicon Systems SSI-263AP Speech Sockets & Votrax SC-01A Compatibility**:
  - Models both Phasor / Mockingboard speech sockets (`$Cn40` primary -> `VIA2.CA1`, `$Cn20` secondary -> `VIA1.CA1`, and `$Cn60` dual-write broadcast; direct `/IRQ` & `{D7, float_bus[6:0]}` status readback in Phasor Native mode; `DR=00` interrupt-disable mode; SSI-263AP `!PD/!RST` warm-reset power-down) with automatic centered-mono to Left/Right stereo speech panning, dynamically routed to the active sound slot (`Slot 4` primary, or `Slot 5` when `Slot 4` holds no speech-capable card).
  - Includes Mockingboard Sound/Speech I **Votrax SC-01A** phoneme and 4-level `I2:I1` inflection pitch translation on `VIA1 ORB` (`$Cn00`, `PCR[7:4]=$B` -> one-shot `VIA1.CB1` `A/!R` handshake with `DDRB` passive pull-ups).
- **Native Apple IIe Bus, Interrupt & 16-Bit Signed Audio Pipeline Fixes**:
  - Aligns `ph0_en`, `q3_en`, and `bus_ce` to the exact Apple IIe `PHI0` CPU cycle-commit edge (freezing cleanly during OSD pause and `SS_VERSION = 1` save states, and qualifying Slot 4 Z80 Softcard `MREQ_n`/`RFSH_n` cycles so DRAM refreshes never clear VIA `IFR` flags).
  - Routes VIA1, VIA2, and Phasor Native SSI-263 `/IRQ` to `IRQ_n` (fixing the legacy Mockingboard bug where VIA2 asserted non-maskable `NMI_n`), returns authentic `VIDEO_DL` floating-bus bytes on `$C0n0–$C0nF` `DEVSEL`, unmapped Phasor Native `$Cn0x`, and empty-slot reads, and isolates occupied sound-card slots from the DS1216E No-Slot Clock.
  - Upgrades the audio pipeline to **16-bit signed PCM (`AUDIO_S = 1`)** with ~20 Hz AC-coupling on `$C030` speaker and floppy drive sound so resting-high speaker states never reduce sound-card headroom.

## Checksums

| File | Size | MD5 | SHA-256 |
| --- | --- | --- | --- |
| `Apple-II-bender-beta_20261217.rbf` | 4,407,484 B | `c504a9345e01d524ecb70800726b33be` | `09b659130f79e5fc9917a1f481347342113db09b05eca4382da6406b3b710807` |
