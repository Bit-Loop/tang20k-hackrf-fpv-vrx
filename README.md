# tang20k-hackrf-fpv-vrx

[![CI — RTL Verification & Gowin GW2A-18C Bitstream Synthesis](https://github.com/Bit-Loop/tang20k-hackrf-fpv-vrx/actions/workflows/ci.yml/badge.svg)](https://github.com/Bit-Loop/tang20k-hackrf-fpv-vrx/actions/workflows/ci.yml)

Standalone, ultra-low-latency (**< 0.25 ms** glass-to-glass DSP + video pipeline) **5.8 GHz Analog FPV Video Receiver** implemented in 100% synthesizable Verilog RTL for the **Sipeed Tang Primer 20K SOM + Dock** (`Gowin GW2A-LV18PG256C8/I7`).

It connects directly to a **HackRF One** over the Dock's onboard **Microchip USB3317 ULPI PHY** in bare-metal USB 2.0 High-Speed Host mode (**no PC, Raspberry Pi, or soft CPU in the loop**), runs a **Dual-Loop Hardware AGC** (live USB EP0 RF LNA/VGA control + baseband sync-tip/blanking video normalization), demodulates wideband FM NTSC/PAL composite video with a pipelined CORDIC discriminator, locks sync through heavy indoor multipath static, line-doubles via a **4-line BSRAM ring buffer** (zero full-frame DDR3 lag), and outputs **free-running, zero-blue-screen `720x480p60` / `720x576p50` HDMI** with a live hardware OSD overlay.

---

## System Architecture

```text
                                             60 MHz ULPI / DSP / AGC Domain                                          27 MHz / 135 MHz HDMI Domain
                                  +------------------------------------------------------------------------+    +------------------------------------------+
 +---------------+                |                                                                        |    |                                          |
 |  HackRF One   |  USB 2.0 HS    |  +-----------------------+    +---------------------+                  |    |  +-------------------+   +-------------+ |
 |  5.8 GHz SDR  |<== 480 Mbps ==>|  |  usb_ulpi_host_hackrf |    |    async_iq_fifo    |                  |    |  | bsram_linedoubler |-->| osd_overlay | |
 |  20 MSPS IQ   |  (USB3317 PHY) |  |  - HS Chirp K/J       |--->|  1024x16 BSRAM FIFO |---+              |    |  | 4-Line Dual-Port  |   | 8x8 Bitmap  | |
 |  LO = F - 2.5M|                |  |  - 125us SOF Gen      |    |  (20 MSPS Pacing)   |   |              |    |  | BSRAM Ring Buffer |   | RSSI/AGC/CH | |
 +---------------+                |  |  - EP0 Setup & AGC    |    +---------------------+   |              |    |  +-------------------+   +------+------+ |
                                  |  |  - EP1 IN 512B Bulk   |                              |              |    |           ^                      |       |
                                  |  +-----------+-----------+                              |              |    |           | (10 MSPS -> 27 MHz)  v       |
                                  |              ^ (live EP0 LNA/VGA                        v              |    |           |              +-------------+ |
                                  |              |  interleaved w/ RX)     +----------------+------------+ |    |           |              | hdmi_tx_top | |
                                  |  +-----------+-----------+             |        fm_video_demod       | |    |           |              | Free-Run    | |
                                  |  |      fpga_rf_agc      |<------------| 1. Zero-IF DC HPF (>45 dB)  | |    |           |              | 720x480p60/ | |
                                  |  |  Stage A RF/IF AGC    |             | 2. -Fs/8 Complex Rotator    | |    |           |              | 720x576p50  | |
                                  |  |  32,768-samp windows  |             | 3. 15-Tap HB LPF + 2:1 Dec  | |    |           |              | 3x TMDS +   | |
                                  |  |  Fast-Attack / Friis  |             | 4. Conj Prod + 12-Stg CORDIC| |    |           |              | 4x OSER10 + | |
                                  |  |  Slow-Decay Hysteresis|             | 5. 9-Tap BB LPF + De-Emph   | |    |           |              | 4x TLVDS    | |
                                  |  +-----------------------+             +--------------+--------------+ |    |           |              +------+------+ |
                                  |                                                       | 10 MSPS        |    |           |                     |        |
                                  |  +-----------------------+             +--------------v--------------+ |    |           |                     v        |
                                  |  |    fpv_channel_lut    |             |        video_sync_agc       | |    |           |               HDMI Type-A    |
                                  |  |  48 Ch: R/F/A/B/E/L   |             |  Stage B Baseband Video AGC |-+----+-----------+               (Zero Blue     |
                                  |  |  LO = F_CH - 2.5 MHz  |             |  V_sync/V_blank + MULT18X18 | |    |                           Screen Lock)   |
                                  |  +-----------------------+             +--------------+--------------+ |    |                                          |
                                  |                                                       |                |    |   27 MHz XTAL (H11)                      |
                                  |                                        +--------------v--------------+ |    |      -> rPLL (135 MHz 5x DDR TMDS)       |
                                  |                                        |       sync_separator        |-+----+      -> CLKDIV /5 (27 MHz Pix Clk)     |
                                  |                                        | 500kHz LPF + Flywheel PLL   | |    |                                          |
                                  |                                        | NTSC (525i) / PAL (625i)    | |    |                                          |
                                  |                                        +-----------------------------+ |    +------------------------------------------+
                                  +------------------------------------------------------------------------+
```

### Key Architectural Highlights
- **Zero-IF DC Spike Avoidance (`-Fs/8` Offset Tuning)**: The HackRF LO is always programmed to `F_LO = F_CH - 2.5 MHz` (`bRequest = 16`, `SET_FREQ`). The MAX2837 zero-IF DC spike lands at `0 Hz` baseband while the FPV FM carrier sits at `+2.5 MHz`, allowing the 1st-order leaky DC HPF (`y[n] = x[n] - x[n-1] + (1 - 2^-10)y[n-1]`) to notch DC by `> 45 dB` (`155 dB` measured on steady DC) before the multiplier-free `-Fs/8` complex rotator (`cos/sin` in `{0, ±1, ±181/256}`) centers the signal cleanly at `0 Hz`.
- **Correct `libhackrf` USB Vendor Protocol**: `SET_LNA_GAIN` (`bRequest = 19`) and `SET_VGA_GAIN` (`bRequest = 20`) strictly use **`bmRequestType = 0xC0` (Control-IN, `wLength = 1`)** per HackRF firmware requirements, while `SAMPLE_RATE_SET` (`6`), `BASEBAND_FILTER_BANDWIDTH_SET` (`7`), `SET_FREQ` (`16`), `AMP_ENABLE` (`17`), and `SET_TRANSCEIVER_MODE` (`1`) use `0x40` (Control-OUT). Mid-stream AGC, channel-step, and RF-amp updates interleave cleanly between `EP1 IN` 512-byte bulk packets without dropping RX mode or missing `125 us` microframe `SOF` tokens.
- **AM-Immune FM Discriminator**: Conjugate-product phase extraction `atan2(Im(z[n] * conj(z[n-1])), Re(z[n] * conj(z[n-1])))` via a 12-stage pipelined fixed-point CORDIC completely rejects rapid AM multipath fading dips without division blow-up.
- **Zero-Blue-Screen Free-Running HDMI**: HDMI pixel timing (`858x525 @ 27 MHz` for `720x480p60` NTSC, `864x625 @ 27 MHz` for `720x576p50` PAL) is clocked exclusively from the onboard `27 MHz` crystal via `rPLL` + `CLKDIV` and **never stalls or resets** on RF dropout. Total RF loss displays live analog snow with `[SNOW]` highlighted in amber/red on the OSD while maintaining **0 pixel clocks of HSYNC/VSYNC/DE jitter**.

---

## Dual-Loop Hardware AGC

HackRF's 8-bit `MAX5864` ADC provides ~48 dB dynamic range with no onboard hardware AGC, whereas indoor whoop flight swings received signal power by `> 55 dB` between near-field flybys and concrete-wall multipath fades.

### Stage A — Coarse RF/IF Hardware AGC (`rtl/agc/fpga_rf_agc.v`)

Operates over `32,768`-sample windows (`1.64 ms` @ 20 MSPS), paired with a **rolling `2,048`-sample (`102 us`) dual-axis ADC rail occupancy detector** (`|I| >= 126 && |Q| >= 126`) running continuously across every sub-window (zero phase blindspot). Computes `clip_count` (`|I| >= 116 || |Q| >= 116`) and L1 envelope RSSI `mag_avg = mean(max(|I|,|Q|) + 0.5 * min(|I|,|Q|))`.

| FSM State | Trigger Condition | Gain Action | Staging Priority & Rationale |
| :--- | :--- | :--- | :--- |
| `ST_MEASURE` | Every `2,048` samples: `both_rail >= 1640` (`>=80%`, `>= +18 dB` FM overload) | **Extreme Rail Attack (`-48 dB`)** -> `ST_EVAL` | Cuts `VGA` down to `16 dB` first, then steps `LNA` down in `8 dB` increments, then remaining `VGA` only when `LNA == 0`. Clears `+60 dB` near-field overload in `< 2.5 ms`. |
| `ST_MEASURE` | Every `2,048` samples: `both_rail >= 960` (`>=47%`, `+8..+18 dB` FM overload) | **Heavy Rail Attack (`-32 dB`)** -> `ST_EVAL` | Same strict VGA-down-to-16-dB-first -> LNA-8-dB priority; avoids over-slamming mild `+1..+7 dB` FM peaks (`both_rail < 47%`) into noise blackout. |
| `ST_MEASURE` | `sample_cnt == 32767` (`1.64 ms`) | Snapshot `(mag_avg, clip_count)` -> `ST_EVAL` | Completes full measurement window with zero pipelined timing bottleneck. |
| `ST_EVAL` | `clip_count > 256` (`>0.78%`) or `mag_avg > 88` | **Moderate Attack (`-6 dB` / `-8 dB`)** -> `ST_WAIT_ACK` | Steps `VGA` down `-6 dB` to `16 dB` first, then `LNA` `-8 dB`, preventing MAX2837 mixer/baseband compression. |
| `ST_EVAL` | `clip_count == 0` & `mag_avg < 32` for `3` consecutive windows (`~5 ms`) | **Slow Decay (`+2..+8 dB`)** -> `ST_WAIT_ACK` | **Friis Noise-Figure Priority**: ramps `LNA` up to `32 dB` *before* raising `VGA` above `20 dB`; reserves `LNA = 40 dB` + high `VGA` for deep fade. |
| `ST_EVAL` | `32 <= mag_avg <= 88` & `clip_count <= 256` | **Hold (Deadband)** -> `ST_MEASURE` | Zero steady-state gain hunting or oscillation. |
| `ST_WAIT_ACK` | `gain_commit_ack` from `usb_ulpi_host_hackrf` | Clear `gain_update_req` -> `ST_COOLDOWN` | Waits for interleaved USB `EP0` `SET_LNA_GAIN` / `SET_VGA_GAIN` completion. |
| `ST_COOLDOWN` | `cooldown_cnt == 120,000` (`2.0 ms` @ 60 MHz) | Reset accumulators -> `ST_MEASURE` | Lets MAX2837 gain settling + USB pipeline flush completely before re-measuring. |

### Stage B — Fine Baseband Composite Video AGC & DC Clamp (`rtl/agc/video_sync_agc.v`)

- Tracks horizontal sync-tip minimum (`V_sync = -40 IRE`) via a 16-sample noise-immune boxcar and gates a 16-sample back-porch blanking pedestal average (`V_blank = 0 IRE`) on every scanline.
- Runs a compact 22-cycle iterative restoring divider once per scanline (`gain_q14 = 102 * 2^14 / (V_blank - V_sync)`) and scales `(video_in - V_blank)` via a single Gowin `MULT18X18` hardware multiplier so `40 IRE` sync depth maps to `102` counts and `100 IRE` white maps to `255` (`[0..255]` active luma), compensating both carrier AFC drift and `±30%` VTX FM deviation tolerances within `±3%`.

---

## End-to-End Glass-to-Glass Latency Math

| Pipeline Stage | Buffering / Pipeline Depth | Sample Rate | Latency |
| :--- | :--- | :--- | ---: |
| USB 2.0 HS Bulk 512-byte Packet Transfer | 256 IQ pairs (half-FIFO elastic target) | 480 Mbps / 20 MSPS | `~12.8 us` |
| `fm_video_demod` (DC HPF + Rotator + 15-Tap RF LPF + CORDIC + 9-Tap BB LPF + De-Emph) | ~24 samples effective group delay | 20 MSPS / 10 MSPS | `~2.1 us` |
| `video_sync_agc` + `sync_separator` | 3 cycles (`60 MHz`) | 10 MSPS | `~0.1 us` |
| `bsram_linedoubler` (4-Line Ring Buffer, 1-2 line safe write-to-read separation) | `1.4` to `2.0` NTSC scanlines (`63.556 us/line`) | 10 MSPS -> 27 MHz | `~90–127 us` |
| `osd_overlay` + `tmds_encoder` + `OSER10` | 3 pixel clocks + 10 DDR bits | 27 MHz / 135 MHz | `~0.15 us` |
| **Total Glass-to-Glass Hardware Pipeline** | **< 3 scanlines (zero DDR3 frame buffer)** | **Measured in RTL Sim** | **`~105 us` (< 250 us spec)** |

---

## Verification & Simulation Results

Every module was developed under strict **Red -> Green TDD** (`test:` commit verified failing before `feat:` implementation commit) and verified with `cocotb` + `Verilator`/`Icarus` + `pytest` (`make test`).

### Decoded Serialized TMDS HDMI Frame (`artifacts/decoded_frame.png`)

Decoded bit-for-bit directly from physical `135 MHz` DDR serialized `tmds_d_p/n[2:0]` and `tmds_clk_p/n` differential lanes driven by the full IQ -> FM Demod -> Video AGC -> Flywheel Sync -> 4-Line BSRAM Line-Doubler -> OSD -> TMDS -> `OSER10` -> `TLVDS_OBUF` RTL chain:

![Decoded 720x480p60 TMDS Simulation Frame](artifacts/decoded_frame.png)

### Automated Test Suite Summary (`make test` — 13/13 Passed)

| Testbench | Verified Behavior & Measured Metrics | Result |
| :--- | :--- | :--- |
| `test_ulpi_hackrf_host` | Real `USB3317` `RESETB`/`CLKOUT` gating (`ulpi_clk` stopped when `ulpi_rst=0`, released by `27 MHz` `ref_clk`), single unbroken `NOPID` HS K-J-K-J-K-J chirp (`>= T_DRST`) + USB 2.0 §7.1.7.5 post-chirp SE0 idle period (`T_DCHSE0` = `250 us` default), `T_DRST` missing-Chirp-K timeout recovery, mid-`ST_POST_CHIRP_SE0` & `tx_state == TXS_STP` `HostDisconnect` race regressions, unbroken `125 us` `SOF` across `>125 us` `SET_FREQ` NAK storms, `VID=0x1d50/PID=0x6089` check, spec-compliant `NYET`/`NAK` Control-OUT, `0xC0` Control-IN on `19`/`20`, `-2.5 MHz` LO offset on `16`, RX CRC16 + duplicate-toggle `EP1 IN` filtering, and simultaneous `SOF+AGC+Tune+Amp` race | **PASS** |
| `test_fpga_agc` (`fpga_rf_agc` + `video_sync_agc`) | 60 dB step power sweep: mild `+1.5 dB` FM overload steps gently (no false `-48 dB` slam), mid-window `+60 dB` near-field overload clears clipping in `< 4 ms` (strict `VGA -> 16 dB` before `LNA` invariant), Friis LNA-first weak ramp (`LNA -> 32 dB` before `VGA > 20 dB`), zero oscillation in `[32..88]` deadband, `>= 2 ms` cooldown; baseband `video_sync_agc` normalizes active luma within `±3%` across `±30%` FM deviation shifts | **PASS** |
| `test_fm_demod` | Zero-IF DC spike rejection **`> 150 dB`** (gate `> 35 dB`), CORDIC FM demod correlation **`0.999+`** vs Python golden reference (gate `> 0.96`), AM multipath dip immunity, zero overflow across full-scale `[-128, 127]` IQ | **PASS** |
| `test_sync_separator` | NTSC (525i/240p) flywheel lock held continuously through `-3 dB SNR` heavy static burst (zero spurious HSYNC period glitches) + automatic switchover to PAL (625i/288p) detection | **PASS** |
| `test_sync_and_hdmi` | NTSC `720x480p60` physical DDR TMDS decode into `artifacts/decoded_frame.png`: active SMPTE bars **PSNR `> 34 dB`** (gate `> 28 dB`), glass-to-glass latency **`~105 us`** (gate `< 250 us`), **0 pixel-clock jitter** on HDMI `HSYNC`/`VSYNC`/`DE` across clean video, `-3 dB` bursts, and total RF snow blackout | **PASS** |
| `test_pal_720x576p50_hdmi` | End-to-end PAL (625i/288p) wideband FM IQ -> dynamic NTSC->PAL switchover -> `720x576p50` (`864x625`) physical DDR TMDS decode with **0 pixel-clock HSYNC/DE jitter** across all 576 active lines and **PSNR `> 28 dB`** | **PASS** |
| `test_top_integration` | Full `tang20k_fpv_vrx_top` integration with real `USB3317` `RESETB`/`CLKOUT` gating, `rPLL`, `CLKDIV`, `OSER10`, `TLVDS_OBUF`, glitch-free atomic telemetry CDC, button debouncers (`S1..S4`) + rapid back-to-back press committed-state tracking, channel LUT, and status LEDs (`led_n[5:0]`) | **PASS** |
| `test_constraints_and_sdc` (2 tests) | Gowin SUG940 Tcl/SDC syntax & `get_pins` validation (`tclsh`), `tang20k_fpv_vrx.gprj` <-> `scripts/build_gowin.tcl` file-list parity, and exact ball-for-ball parity between `tang_primer_20k_dock.cst` and `tang_primer_20k_dock_gowin.cst` | **PASS** |
| `test_golden_model` (3 tests) | Pre-emphasis/de-emphasis identity, NTSC/PAL composite + wideband FM loopback, 60 dB RF profile & TMDS control token round-trip | **PASS** |

---

## Gowin `GW2A-LV18PG256C8/I7` Synthesis & Timing Closure (`make synth`)

Synthesized, placed, routed, and packed with the open-source flow (`yosys` + `nextpnr-himbaechel --device GW2A-LV18PG256C8/I7 --vopt family=GW2A-18C` + `gowin_pack`), with native Gowin EDA project files (`tang20k_fpv_vrx.gprj`, `scripts/build_gowin.tcl`) also provided.

| Resource / Clock | Used / Achieved | Available / Required | Utilization / Margin | Gate |
| :--- | :---: | :---: | :---: | :---: |
| **LUT4** | `7,241` (`+ 5,304 ALU`) | `20,736` | `34.92%` (`60.50%` combined) | `< 80%` **PASS** |
| **DFF (Registers)** | `4,109` | `15,552` | `26.42%` | **PASS** |
| **BSRAM (18 Kb)** | `3` (`2 DPB + 1 DPX9B`) | `46` | `6.52%` | `<= 46` **PASS** |
| **MULT18X18 (DSP)** | `5` (`4 FM + 1 Video AGC`) | `48` | `10.42%` | `<= 48` **PASS** |
| **rPLL / CLKDIV / OSER10** | `1 / 1 / 4` | `2 / 8 / 384` | — | **PASS** |
| **`ulpi_clk` (USB + DSP + AGC)** | **`67.31 MHz`** | `60.00 MHz` | `+12.2%` (`+1.81 ns` slack) | **PASS** |
| **`pix_clk` (HDMI + OSD)** | **`52.15 MHz`** | `27.00 MHz` | `+93.1%` | **PASS** |
| **`clk_27m` (`ref_clk` -> `ulpi_rst`)** | **`273.60 MHz`** | `27.00 MHz` | `+913.3%` | **PASS** |
| **Bitstream (`build/tang20k_fpv_vrx.fs`)** | `7,261,512 bytes` | `GW2A-18C` | Packed & verified | **PASS** |

---

## Tang Primer 20K Dock Hardware Checklist

Before flashing and connecting a HackRF One to the Sipeed Tang Primer 20K Dock:

1. **DIP Switch #1 -> DOWN**: Set onboard DIP switch `#1` to the **DOWN** position to route JTAG to the onboard BL702 USB-JTAG debugger (`openFPGALoader -b tangprimer20k`).
2. **Dock USB Slide Switch -> Host / OTG**: Slide the Dock's USB mode switch (adjacent to the `USB3317` PHY / USB-A / Type-C OTG port) to **Host / OTG** so the FPGA drives VBUS and D+/D- pulldowns for the HackRF One.
3. **External 5V Power Supply Connected**: Connect a dedicated **5V (>= 2A) power supply** to the Tang Primer 20K Dock! A HackRF One draws ~450–500 mA in 5.8 GHz RX mode; powering the Dock + HackRF through an unpowered laptop USB hub can cause USB3317 brownouts or enumeration resets.
4. **5.8 GHz Antenna Attached**: Attach a 5.8 GHz LHCP/RHCP FPV antenna to the HackRF One SMA port (keep `AMP` OFF indoors to avoid front-end overload; toggle with `S4` only for long-range flight).
5. **HDMI Monitor Connected**: Connect any standard HDMI display or FPV goggles (`720x480p60` / `720x576p50`) to the Dock's onboard HDMI Type-A connector.

### Verified Dock Pinout, Buttons & Status LEDs (`constraints/tang_primer_20k_dock.cst`)

Cross-checked against Sipeed's official [`TangPrimer-20K-example`](https://github.com/sipeed/TangPrimer-20K-example) repository and Apycula `GW2A-18C` `PBGA256` pinout:

| Interface | Signal | Pin(s) | IO Standard | Function |
| :--- | :--- | :--- | :--- | :--- |
| **Clock / Reset** | `clk_27m`, `rst_n` (`S0`) | `H11`, `T10` | `LVCMOS33` | 27 MHz XTAL, Active-Low Global Reset |
| **User Buttons** | `btn_n[0]` (`S1`) | `T3` | `LVCMOS15` | **Channel Up (`CH+`)** (1..8 wrap) |
| | `btn_n[1]` (`S2`) | `T2` | `LVCMOS15` | **Channel Down (`CH-`)** (8..1 wrap) |
| | `btn_n[2]` (`S3`) | `D7` | `LVCMOS15` | **Band Step** (`R -> F -> A -> B -> E -> L`) |
| | `btn_n[3]` (`S4`) | `C7` | `LVCMOS15` | **HackRF 14 dB RF Amp Toggle** (default OFF) |
| **Status LEDs** | `led_n[0..5]` (active-low) | `L16, L14, N14, N16, A13, C13` | `LVCMOS33` | `LED0`: HDMI PLL Lock, `LED1`: USB HS Connected, `LED2`: HackRF Ready, `LED3`: IQ Streaming, `LED4`: Video Sync Lock, `LED5`: RF Amp ON |
| **USB3317 ULPI** | `clk, dir, nxt, stp, rst` | `T15, K12, K13, K11, F10` | `LVCMOS33` | 60 MHz ULPI Host PHY (`F10` active-low `RESETB`) |
| | `ulpi_data[0..7]` | `G11, H12, J12, H13, T14, R13, P13, R12` | `LVCMOS33` | Bidirectional 8-bit ULPI Data Bus |
| **HDMI TX** | `tmds_clk_p/n` | `G16 / H15` | `TLVDS` (3.5 mA) | TMDS Differential Clock Pair |
| | `tmds_d_p/n[0..2]` | `H14/H16, J15/K16, K14/K15` | `TLVDS` (3.5 mA) | TMDS Differential Data Lanes B/G/R |

### 48-Channel 5.8 GHz FPV LUT (`rtl/top/fpv_channel_lut.v`)

| Band | OSD Code | Ch 1 | Ch 2 | Ch 3 | Ch 4 | Ch 5 | Ch 6 | Ch 7 | Ch 8 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Raceband** | `R1..R8` | 5658 | 5695 | 5732 | 5769 | 5806 | 5843 | 5880 | 5917 |
| **Fatshark / IRC** | `F1..F8` | 5740 | 5760 | 5780 | 5800 | 5820 | 5840 | 5860 | 5880 |
| **Boscam A** | `A1..A8` | 5865 | 5845 | 5825 | 5805 | 5785 | 5765 | 5745 | 5725 |
| **Boscam B** | `B1..B8` | 5733 | 5752 | 5771 | 5790 | 5809 | 5828 | 5847 | 5866 |
| **Boscam E** | `E1..E8` | 5705 | 5685 | 5665 | 5645 | 5885 | 5905 | 5925 | 5945 |
| **Lowband** | `L1..L8` | 5362 | 5399 | 5436 | 5473 | 5510 | 5547 | 5584 | 5621 |

*(All frequencies in MHz; HackRF LO automatically tuned `-2.5 MHz` below channel center.)*

---

## Quick Start

### Prerequisites
- [OSS CAD Suite](https://github.com/YosysHQ/oss-cad-suite-build) (`iverilog`, `verilator`, `yosys`, `nextpnr-himbaechel`, `gowin_pack`, `openFPGALoader`) installed in `~/oss-cad-suite`, `/opt/oss-cad-suite`, or on `PATH`.
- Python 3.10+ with `cocotb`, `pytest`, `numpy`, `scipy`, `Pillow`:
  ```bash
  python3 -m venv .venv
  .venv/bin/pip install cocotb pytest numpy scipy Pillow
  ```

### Build, Verify & Flash
```bash
# 1. Run full cocotb + Python golden verification suite (regenerates artifacts/decoded_frame.png)
make test

# 2. Synthesize, place-and-route, verify resource/timing gates, and pack GW2A-18C .fs bitstream
make synth

# 3. (Optional) Build with native Gowin EDA CLI
make synth-gowin

# 4. Flash Tang Primer 20K Dock (ensure DIP switch #1 is DOWN)
make flash
```

---

## Repository Structure

```text
tang20k-hackrf-fpv-vrx/
├── rtl/
│   ├── top/
│   │   ├── tang20k_fpv_vrx_top.v       # Top-level SoC integration (rPLL, CLKDIV, CDC, LEDs, buttons)
│   │   └── fpv_channel_lut.v           # 48-channel 5.8 GHz LUT with -2.5 MHz LO offset math
│   ├── usb/
│   │   ├── usb_ulpi_host_hackrf.v      # Bare-metal USB 2.0 HS ULPI Host & libhackrf EP0/EP1 controller
│   │   └── async_iq_fifo.v             # Dual-clock 1024x16 BSRAM elastic IQ FIFO
│   ├── agc/
│   │   ├── fpga_rf_agc.v               # Stage A coarse RF/IF AGC (fast-attack / Friis slow-decay)
│   │   └── video_sync_agc.v            # Stage B baseband sync-tip/blanking clamp + MULT18X18 AGC
│   ├── dsp/
│   │   ├── cordic_atan2.v              # 12-stage pipelined fixed-point CORDIC atan2
│   │   └── fm_video_demod.v            # Zero-IF DC HPF, -Fs/8 rotator, HB LPF, FM disc, BB LPF, de-emph
│   └── video/
│       ├── sync_separator.v            # 500 kHz LPF + flywheel HSYNC/VSYNC PLL + NTSC/PAL auto-detect
│       ├── bsram_linedoubler.v         # 4-line dual-port BSRAM ring buffer (< 3 scanline lag)
│       ├── osd_overlay.v               # 8x8 bitmap hardware OSD ([BAND/CH FREQ] [RSSI] [LNA/VGA] [LOCK/SNOW])
│       ├── tmds_encoder.v              # DVI/HDMI 8b/10b DC-balanced TMDS encoder
│       └── hdmi_tx_top.v               # Zero-blue-screen free-running HDMI TX (OSER10 + TLVDS_OBUF)
├── constraints/
│   ├── tang_primer_20k_dock.cst        # Ground-truth Sipeed Tang Primer 20K Dock pinout (nextpnr-himbaechel)
│   ├── tang_primer_20k_dock_gowin.cst  # Native Gowin EDA pinout (Sipeed paired G16,H15 TLVDS syntax)
│   └── tang_primer_20k_dock.sdc        # Multi-domain timing constraints (60 / 27 / 135 MHz)
├── tests/
│   ├── golden/                         # Python NTSC/PAL + wideband FM + 60 dB fading golden RF model
│   ├── cocotb/                         # Unit & full-pipeline cocotb testbenches
│   └── sim_models/                     # Behavioral Gowin primitive models (rPLL, CLKDIV, OSER10, TLVDS)
├── scripts/
│   ├── build_oss.sh                    # Yosys -> nextpnr-himbaechel -> gowin_pack -> gate script
│   ├── clocks.py                       # nextpnr-himbaechel per-domain clock constraints
│   ├── check_synth_gate.py             # Automated LUT4/BSRAM/MULT18X18/Fmax CI gate
│   └── build_gowin.tcl                 # Native Gowin EDA CLI build script
├── artifacts/decoded_frame.png         # Decoded physical DDR TMDS simulation output frame
├── tang20k_fpv_vrx.gprj                # Native Gowin EDA project file
├── Makefile                            # make test / synth / synth-gowin / flash / clean
└── .github/workflows/ci.yml            # GitHub Actions CI (cocotb verification + bitstream synthesis)
```
