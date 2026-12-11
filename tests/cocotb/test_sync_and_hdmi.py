"""
Cocotb testbenches & pytest entry points for Video Pipeline:
  sync_separator + bsram_linedoubler + osd_overlay + tmds_encoder + hdmi_tx_top
  fed through fm_video_demod + video_sync_agc!

Verifies:
  1. Standalone sync_separator: locks cleanly to NTSC & auto-detects PAL (625i/288p)
     vs NTSC (525i/240p); holds flywheel HSYNC lock through -3 dB SNR heavy static
     bursts without spurious resync glitches.
  2. Full IQ -> FM Demod -> Video AGC -> Sync -> 4-Line BSRAM Line-Doubler ->
     OSD + Free-Running Serialized TMDS HDMI pipeline:
       * HDMI HSYNC / VSYNC / DE period jitter is EXACTLY 0 pixel clocks across
         clean video AND during sudden total RF signal loss / -3 dB static bursts
         (zero blue-screen proof!).
       * End-to-end glass-to-glass pipeline latency from IQ input transition to
         serialized TMDS pixel output is < 250 us (< 3 scanlines).
       * Decodes physical DDR serialized TMDS outputs (tmds_d_p/n[2:0] & tmds_clk_p/n)
         into artifacts/decoded_frame.png (720x480 RGB) and asserts PSNR > 28 dB
         on the active SMPTE video bars + verifies hardware OSD banner rendering!
"""

from __future__ import annotations

import numpy as np
from PIL import Image
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

from tests.cocotb.sim_helper import ARTIFACTS_DIR, RTL_DIR, SIM_MODELS_DIR, run_cocotb_test
from tests.golden.fpv_rf_model import (
    compute_psnr,
    decode_tmds_10b,
    generate_composite_video,
    modulate_wideband_fm_iq,
    render_smpte_osd_image,
)


@cocotb.test()
async def cocotb_sync_separator_flywheel_and_pal_detect(dut):
    """Verify flywheel HSYNC holds through -3 dB SNR static bursts & auto-detects NTSC vs PAL."""
    cocotb.start_soon(Clock(dut.clk, 100.0, unit="ns").start())  # 10 MHz (1 sample/clk)

    dut.rst_n.value = 0
    dut.in_valid.value = 0
    dut.comp_in.value = 0
    for _ in range(8):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1

    # 1. Generate 2.2 fields of NTSC (clean -> -3 dB SNR burst -> clean recovery)
    comp_ntsc, _, meta_n = generate_composite_video("NTSC", num_lines=560, add_osd=False)
    # Normalized composite scale matching video_sync_agc.comp_norm_out: 1.0 IRE = 255, -0.4 IRE = -102
    sig = comp_ntsc * 255.0

    # Inject -3 dB SNR heavy static burst over 14 scanlines (lines 320..333)
    rng = np.random.default_rng(99)
    spl = meta_n["samples_per_line"]
    burst_start = int(round(320 * spl))
    burst_end = int(round(334 * spl))
    sig_power = float(np.mean(sig[burst_start:burst_end] ** 2))
    # -3 dB SNR -> noise_power = 2 * sig_power
    noise_sigma = np.sqrt(sig_power * (10.0 ** (3.0 / 10.0)))
    sig_noisy = sig.copy()
    sig_noisy[burst_start:burst_end] += rng.normal(0.0, noise_sigma, size=(burst_end - burst_start))
    sig_i16 = np.clip(np.round(sig_noisy), -32000, 32000).astype(np.int16)

    hsync_indices = []
    locked_during_burst = []
    for idx, val in enumerate(sig_i16):
        dut.in_valid.value = 1
        dut.comp_in.value = int(val)
        await RisingEdge(dut.clk)
        if int(dut.hsync_pulse.value) == 1:
            hsync_indices.append(idx)
        if burst_start <= idx < burst_end and (idx % 636 == 0):
            locked_during_burst.append(int(dut.sync_locked.value))

    assert int(dut.sync_locked.value) == 1, "Sync separator failed to lock onto NTSC!"
    assert int(dut.is_pal.value) == 0, "NTSC incorrectly classified as PAL!"
    assert all(lk == 1 for lk in locked_during_burst), (
        f"Flywheel HSYNC lost lock during -3 dB SNR static burst! states={locked_during_burst}"
    )

    # Check HSYNC intervals during the -3 dB burst stayed rock-steady around 635.56 samples
    burst_hs = [h for h in hsync_indices if burst_start <= h <= burst_end]
    for h0, h1 in zip(burst_hs, burst_hs[1:]):
        assert 628 <= (h1 - h0) <= 644, f"Flywheel HSYNC period glitched during -3 dB burst: {h1 - h0}"

    # 2. Switch to PAL (625i/288p, 312 lines/field, 640 samples/line) -> verify auto-detection!
    comp_pal, _, _ = generate_composite_video("PAL", num_lines=960, add_osd=False)
    pal_i16 = np.clip(np.round(comp_pal * 255.0), -32000, 32000).astype(np.int16)
    for val in pal_i16:
        dut.in_valid.value = 1
        dut.comp_in.value = int(val)
        await RisingEdge(dut.clk)

    assert int(dut.sync_locked.value) == 1, "Sync separator failed to lock onto PAL!"
    assert int(dut.is_pal.value) == 1, "Sync separator failed to auto-detect PAL (625i/288p)!"


@cocotb.test()
async def cocotb_full_iq_to_hdmi_tmds_frame_and_jitter(dut):
    """
    End-to-end IQ -> FM Demod -> Video AGC -> Flywheel Sync -> 4-Line BSRAM Line-Doubler
    -> OSD + Free-Running Serialized TMDS HDMI verification.
    """
    # Clocks: 20.000 MHz DSP/IQ clock (50.000 ns) & 135.000 MHz TMDS 5x DDR clock (7.407 ns -> 27.0 MHz pix_clk)
    cocotb.start_soon(Clock(dut.dsp_clk, 50.0, unit="ns").start())
    cocotb.start_soon(Clock(dut.ser_clk, 7.408, unit="ns").start())  # 134.989 MHz (27.0 MHz /5)

    dut.rst_n.value = 0
    dut.iq_valid.value = 0
    dut.iq_i.value = 0
    dut.iq_q.value = 0
    dut.osd_en.value = 1
    dut.band_ascii.value = ord("R")
    dut.ch_sel.value = 0          # R1
    dut.ch_freq_mhz.value = 5658
    dut.rssi_mag.value = 72
    dut.lna_db.value = 24
    dut.vga_db.value = 20

    for _ in range(25):
        await RisingEdge(dut.ser_clk)
    dut.rst_n.value = 1

    # Build 2.45 NTSC fields (~640 lines = 40.7 ms):
    #   Field 0 (262 lines): Settling SMPTE bars (locks DC blocker, AGC, and flywheel sync -> [LOCK]!)
    #   Field 1 (262 lines): Clean SMPTE bars + Betaflight OSD (aligned to HDMI Frame 1 for 720x480 PNG + PSNR!)
    #   Field 2 (116 lines): Black -> sudden white latency probe -> -3 dB SNR static burst -> total RF snow dropout!
    # Roll each NTSC field so active line 0 aligns with HDMI v_cnt=0 (VBI sits in HDMI vertical blanking 480..524)
    ref_field = render_smpte_osd_image(720, 240, add_osd=True)
    comp_std, _, meta = generate_composite_video("NTSC", num_lines=262, add_osd=True, luma_image=ref_field)
    vbi_samp = int(round((meta["v_sync_lines"] + meta["v_bporch_lines"]) * meta["samples_per_line"]))
    comp_field_aligned = np.concatenate([comp_std[vbi_samp:], comp_std[:vbi_samp]])

    # Field 2: lines 0..24 black -> lines 25..49 full white (latency step probe!), then static & RF blackout snow
    f2_img = np.zeros((240, 720), dtype=np.uint8)
    f2_img[25:70, :] = 255
    comp_f2_full, _, _ = generate_composite_video("NTSC", num_lines=262, add_osd=False, luma_image=f2_img)
    comp_f2_aligned = np.concatenate([comp_f2_full[vbi_samp:], comp_f2_full[:vbi_samp]])
    comp_f2 = comp_f2_aligned[: int(round(120 * meta["samples_per_line"]))]

    comp_all = np.concatenate([comp_field_aligned, comp_field_aligned, comp_f2])
    i8_all, q8_all = modulate_wideband_fm_iq(
        comp_all,
        dc_spike=14.0 - 10.0j,
        snr_db=28.0,
        multipath_delay_samples=2,
        multipath_gain=0.10 * np.exp(1j * 0.8),
        seed=2026,
    )

    # Corrupt Field 2 lines 55..119 into -3 dB SNR heavy static burst + pure RF noise (snow!)
    rng = np.random.default_rng(77)
    spl_iq = int(round(meta["samples_per_line"] * 2))  # 1271 IQ samples/line @ 20 MSPS
    noise_start_iq = (524 + 55) * spl_iq
    noise_mid_iq = (524 + 80) * spl_iq
    sig_seg = i8_all[noise_start_iq:noise_mid_iq].astype(np.float64) + 1j * q8_all[noise_start_iq:noise_mid_iq].astype(np.float64)
    p_sig = float(np.mean(np.abs(sig_seg) ** 2))
    sigma_n = np.sqrt(p_sig * (10.0 ** (3.0 / 10.0)) / 2.0)
    noisy_seg = sig_seg + sigma_n * (rng.standard_normal(len(sig_seg)) + 1j * rng.standard_normal(len(sig_seg)))
    i8_all[noise_start_iq:noise_mid_iq] = np.clip(np.round(noisy_seg.real), -128, 127).astype(np.int8)
    q8_all[noise_start_iq:noise_mid_iq] = np.clip(np.round(noisy_seg.imag), -128, 127).astype(np.int8)
    # Segment B (lines 80..119): pure RF noise (complete signal loss -> analog snow!)
    rem_len = len(i8_all) - noise_mid_iq
    i8_all[noise_mid_iq:] = np.clip(np.round(rng.normal(0, 40, rem_len)), -128, 127).astype(np.int8)
    q8_all[noise_mid_iq:] = np.clip(np.round(rng.normal(0, 40, rem_len)), -128, 127).astype(np.int8)

    # Latency step index in IQ stream: Field 2 active line 25 (transitions from black -> full white)
    step_iq_idx = (524 + 25) * spl_iq
    step_iq_time_ns: list[float] = []
    step_hdmi_time_ns: list[float] = []

    # IQ feeder coroutine (20 MSPS)
    iq_done = False

    async def drive_iq():
        nonlocal iq_done
        for idx in range(len(i8_all)):
            dut.iq_valid.value = 1
            dut.iq_i.value = int(i8_all[idx])
            dut.iq_q.value = int(q8_all[idx])
            if idx == step_iq_idx:
                step_iq_time_ns.append(cocotb.utils.get_sim_time("ns"))
            await RisingEdge(dut.dsp_clk)
        iq_done = True

    cocotb.start_soon(drive_iq())

    # Capture 27 MHz deserialized TMDS symbols across ~2.45 HDMI frames (720x480p60):
    #   Frame 0: warm-up & lock
    #   Frame 1: decode full 720x480 RGB image directly from physical TMDS DDR pins (with green [LOCK] OSD!)
    #   Frame 2: measure exact IQ->TMDS step latency & verify 0-pixel-clock HSYNC/VSYNC/DE jitter during static/snow!
    frame_rgb = np.zeros((480, 720, 3), dtype=np.uint8)
    hsync_fall_pix: list[int] = []
    vsync_fall_pix: list[int] = []
    de_rise_pix: list[int] = []
    de_widths: list[int] = []

    pix_cnt = 0
    prev_hs = 1
    prev_vs = 1
    prev_de = 0
    cur_de_w = 0
    vsync_count = 0
    frame_active_y = -1
    frame_active_x = 0
    tmds_clk_errors = 0
    snow_pixels_seen: list[tuple[int, int, int]] = []

    max_pix = 1_150_000
    while pix_cnt < max_pix and not iq_done:
        await RisingEdge(dut.pix_clk)
        pix_cnt += 1

        if int(dut.rx_tmds_valid.value) == 0 or pix_cnt < 12:
            continue

        # Verify TMDS clock channel serializes exact 10'b0000011111 pattern
        clk_sym = int(dut.rx_tmds_clk_sym.value)
        if clk_sym != 0b0000011111:
            tmds_clk_errors += 1

        # Decode physical 10-bit TMDS symbols on all 3 lanes (Ch0=Blue+HV, Ch1=Green, Ch2=Red)
        s0 = int(dut.rx_tmds_ch0_sym.value)
        s1 = int(dut.rx_tmds_ch1_sym.value)
        s2 = int(dut.rx_tmds_ch2_sym.value)

        is_ctrl0, val0 = decode_tmds_10b(s0)
        is_ctrl1, val1 = decode_tmds_10b(s1)
        is_ctrl2, val2 = decode_tmds_10b(s2)

        de = 0 if is_ctrl0 else 1
        if is_ctrl0:
            hs = val0 & 1
            vs = (val0 >> 1) & 1
        else:
            hs = 1
            vs = 1

        # Track HSYNC, VSYNC, DE exact pixel-clock timing (for 0-jitter proof!)
        if prev_hs == 1 and hs == 0:
            hsync_fall_pix.append(pix_cnt)
        if prev_vs == 1 and vs == 0:
            vsync_fall_pix.append(pix_cnt)
            vsync_count += 1
            frame_active_y = -1
        if prev_de == 0 and de == 1:
            de_rise_pix.append(pix_cnt)
            cur_de_w = 1
            frame_active_y += 1
            frame_active_x = 0
        elif prev_de == 1 and de == 1:
            cur_de_w += 1
            frame_active_x += 1
        elif prev_de == 1 and de == 0:
            de_widths.append(cur_de_w)

        if de == 1:
            r_px, g_px, b_px = val2, val1, val0
            # Record Frame 1 (fully locked steady-state active frame!) directly from decoded TMDS!
            if vsync_count == 1 and 0 <= frame_active_y < 480 and 0 <= frame_active_x < 720:
                frame_rgb[frame_active_y, frame_active_x, 0] = r_px
                frame_rgb[frame_active_y, frame_active_x, 1] = g_px
                frame_rgb[frame_active_y, frame_active_x, 2] = b_px

            # Measure latency from IQ white-step (Frame 2 line 25 -> y~50) to decoded TMDS pixel jumping > 180
            if step_iq_time_ns and not step_hdmi_time_ns and frame_active_y >= 40 and 100 <= frame_active_x <= 600:
                if g_px > 180:
                    step_hdmi_time_ns.append(cocotb.utils.get_sim_time("ns"))

            # During pure RF snow at end of Field 2 (y >= 170 in Frame 2), prove live analog snow (NOT blue screen!)
            if vsync_count >= 2 and frame_active_y >= 170 and 100 <= frame_active_x < 300:
                snow_pixels_seen.append((r_px, g_px, b_px))

        prev_hs = hs
        prev_vs = vs
        prev_de = de

    # 1. Differential pair & TMDS clock integrity
    assert int(dut.diff_pair_err.value) == 0, "Differential TMDS p/n complementarity violated!"
    assert tmds_clk_errors == 0, f"TMDS clock lane emitted {tmds_clk_errors} invalid symbols (expected 10'b0000011111)"

    # 2. ZERO PIXEL-CLOCK JITTER on HDMI HSYNC, VSYNC, and DE across clean + static + RF loss!
    hs_periods = [b - a for a, b in zip(hsync_fall_pix[2:], hsync_fall_pix[3:])]
    vs_periods = [b - a for a, b in zip(vsync_fall_pix, vsync_fall_pix[1:])]
    assert len(hs_periods) > 800, f"Too few HSYNC periods captured: {len(hs_periods)}"
    assert all(p == 858 for p in hs_periods), (
        f"HDMI HSYNC jitter detected! Unique periods: {set(hs_periods)} (must be strictly 858!)"
    )
    assert all(w == 720 for w in de_widths[2:]), (
        f"HDMI DE width jitter detected! Unique widths: {set(de_widths[2:])} (must be strictly 720!)"
    )
    if vs_periods:
        assert all(p == 858 * 525 for p in vs_periods), (
            f"HDMI VSYNC period jitter detected! Unique periods: {set(vs_periods)} (must be 450450!)"
        )
    # Also verify DE-to-DE spacing within active frame is strictly 858 pixel clocks (ignoring VBI jumps)
    de_diffs = [b - a for a, b in zip(de_rise_pix[2:], de_rise_pix[3:])]
    active_line_diffs = [d for d in de_diffs if d < 2000]
    assert all(d == 858 for d in active_line_diffs), (
        f"HDMI DE line-to-line jitter detected! Unique active diffs: {set(active_line_diffs)}"
    )

    # 3. Verify zero blue-screen during total RF signal loss (live grayscale snow has variance & R==G==B!)
    assert len(snow_pixels_seen) > 1000, "Failed to capture pixels during RF dropout window"
    snow_arr = np.array(snow_pixels_seen, dtype=np.float64)
    assert np.std(snow_arr[:, 1]) > 8.0, f"Expected live analog snow during RF loss, got flat screen std={np.std(snow_arr[:,1]):.2f}"
    # Verify it is NOT a solid blue screen (blue channel must not exceed red/green on snow!)
    assert np.mean(snow_arr[:, 2] - snow_arr[:, 0]) < 2.0, "Blue screen detected instead of analog snow!"

    # 4. Pipeline latency from IQ input step to decoded TMDS pixel output < 250 us
    assert step_iq_time_ns and step_hdmi_time_ns, "Latency marker step was not observed at HDMI output!"
    latency_us = (step_hdmi_time_ns[0] - step_iq_time_ns[0]) / 1000.0
    dut._log.info(f"End-to-end IQ-to-TMDS pipeline latency: {latency_us:.2f} us (limit < 250 us)")
    assert 10.0 < latency_us < 250.0, f"Pipeline latency {latency_us:.2f} us outside (10, 250) us!"

    # 5. Save decoded 720x480 RGB PNG artifact & verify PSNR > 28 dB on active SMPTE video bars!
    ARTIFACTS_DIR.mkdir(parents=True, exist_ok=True)
    out_png = ARTIFACTS_DIR / "decoded_frame.png"
    Image.fromarray(frame_rgb, mode="RGB").save(out_png)

    # Verify hardware OSD banner is visibly rendered in top-left corner (rows 8..23)
    osd_region = frame_rgb[8:24, 16:400, :]
    assert np.max(osd_region[:, :, 1]) > 200, "Hardware OSD banner not rendered in top-left corner!"

    # Compare active SMPTE video bar rows (y = 80..380, fully settled after boot VBI & clear of top OSD and bottom camera OSD)
    # against exact line-doubled ground-truth SMPTE bar reference!
    ref_480 = np.repeat(ref_field, 2, axis=0)  # 720x480 line-doubled reference
    # Check active interior horizontally (x = 16..704 to exclude 2-pixel left/right blanking edge alignment tolerance)
    ref_crop = ref_480[80:380, 16:704]
    dec_crop = frame_rgb[80:380, 16:704, 1]  # Green luma channel (grayscale R==G==B)
    # Allow tiny constant horizontal sampling alignment offset (<= +/-12 px) from DSP+boxcar group delay
    best_psnr = -1.0
    best_dx = 0
    for dx in range(-12, 13):
        dec_shifted = frame_rgb[80:380, 16 + dx : 704 + dx, 1]
        p = compute_psnr(ref_crop, dec_shifted)
        if p > best_psnr:
            best_psnr = p
            best_dx = dx

    dut._log.info(f"Decoded TMDS Frame Active SMPTE Bars PSNR: {best_psnr:.2f} dB (dx={best_dx} px, saved {out_png})")
    assert best_psnr > 28.0, f"Decoded TMDS active bars PSNR {best_psnr:.2f} dB <= 28.0 dB!"


@cocotb.test()
async def cocotb_pal_720x576p50_switchover_and_tmds(dut):
    """
    End-to-end PAL (625i/288p) wideband FM IQ -> auto-detect NTSC->PAL switchover ->
    720x576p50 (864x625) zero-jitter physical DDR TMDS decode & PSNR > 28 dB verification.
    """
    cocotb.start_soon(Clock(dut.dsp_clk, 50.0, unit="ns").start())
    cocotb.start_soon(Clock(dut.ser_clk, 7.408, unit="ns").start())

    dut.rst_n.value = 0
    dut.iq_valid.value = 0
    dut.iq_i.value = 0
    dut.iq_q.value = 0
    dut.osd_en.value = 1
    dut.band_ascii.value = ord("F")
    dut.ch_sel.value = 3          # F4 = 5800 MHz
    dut.ch_freq_mhz.value = 5800
    dut.rssi_mag.value = 84
    dut.lna_db.value = 24
    dut.vga_db.value = 18

    for _ in range(25):
        await RisingEdge(dut.ser_clk)
    dut.rst_n.value = 1

    # Generate 3.65 standard PAL fields (1,140 lines @ 64.0 us = 72.96 ms):
    #   Lines 0..624  : Locks sync_separator & votes PAL (is_pal 0 -> 1 around line 624 = 39.9 ms)
    #   HDMI Frame 0..2: Free-running NTSC (720x480p60, ends cleanly at 50.05 ms = PAL line 782)
    #   HDMI Frame 3  : Switches atomically at frame boundary to PAL (720x576p50, 864x625 = 20.0 ms, lines 782..1094)
    ref_pal_field = render_smpte_osd_image(720, 288, add_osd=False)
    comp_pal, _, _ = generate_composite_video("PAL", num_lines=1140, add_osd=False, luma_image=ref_pal_field)
    i8_pal, q8_pal = modulate_wideband_fm_iq(
        comp_pal,
        dc_spike=12.0 - 9.0j,
        snr_db=28.0,
        multipath_delay_samples=2,
        multipath_gain=0.08 * np.exp(1j * 0.6),
        seed=2027,
    )

    iq_done = False

    async def drive_iq():
        nonlocal iq_done
        for idx in range(len(i8_pal)):
            dut.iq_valid.value = 1
            dut.iq_i.value = int(i8_pal[idx])
            dut.iq_q.value = int(q8_pal[idx])
            await RisingEdge(dut.dsp_clk)
        iq_done = True

    cocotb.start_soon(drive_iq())

    pal_frame_rgb = np.zeros((576, 720, 3), dtype=np.uint8)
    pal_hs_fall: list[int] = []
    pal_de_widths: list[int] = []
    pal_active_lines = 0
    vsync_fall_pix: list[int] = []

    pix_cnt = 0
    prev_hs = 1
    prev_vs = 1
    prev_de = 0
    cur_de_w = 0
    vsync_count = 0
    frame_active_y = -1
    frame_active_x = 0

    while pix_cnt < 1_960_000 and not iq_done:
        await RisingEdge(dut.pix_clk)
        pix_cnt += 1

        if int(dut.rx_tmds_valid.value) == 0 or pix_cnt < 12:
            continue

        s0 = int(dut.rx_tmds_ch0_sym.value)
        s1 = int(dut.rx_tmds_ch1_sym.value)
        s2 = int(dut.rx_tmds_ch2_sym.value)
        is_ctrl0, val0 = decode_tmds_10b(s0)
        _, val1 = decode_tmds_10b(s1)
        _, val2 = decode_tmds_10b(s2)

        de = 0 if is_ctrl0 else 1
        hs = (val0 & 1) if is_ctrl0 else 1
        vs = ((val0 >> 1) & 1) if is_ctrl0 else 1

        if prev_hs == 1 and hs == 0:
            # Record HSYNC during active PAL Frame 3 (frame_active_y >= 0, after NTSC Frame 2 back porch ends!)
            if vsync_count == 3 and frame_active_y >= 0:
                pal_hs_fall.append(pix_cnt)
        if prev_vs == 1 and vs == 0:
            vsync_fall_pix.append(pix_cnt)
            vsync_count += 1
            frame_active_y = -1
        if prev_de == 0 and de == 1:
            cur_de_w = 1
            frame_active_y += 1
            frame_active_x = 0
            if vsync_count == 3:
                pal_active_lines += 1
        elif prev_de == 1 and de == 1:
            cur_de_w += 1
            frame_active_x += 1
        elif prev_de == 1 and de == 0:
            if vsync_count == 3:
                pal_de_widths.append(cur_de_w)

        if de == 1 and vsync_count == 3 and 0 <= frame_active_y < 576 and 0 <= frame_active_x < 720:
            pal_frame_rgb[frame_active_y, frame_active_x, 0] = val2
            pal_frame_rgb[frame_active_y, frame_active_x, 1] = val1
            pal_frame_rgb[frame_active_y, frame_active_x, 2] = val0

        prev_hs = hs
        prev_vs = vs
        prev_de = de

    assert int(dut.diff_pair_err.value) == 0, "Differential TMDS error in PAL mode!"
    assert int(dut.is_pal.value) == 1, "Pipeline failed to auto-detect PAL from wideband FM IQ!"
    assert pal_active_lines == 576, f"Expected 576 active lines in 720x576p50 PAL frame, got {pal_active_lines}"
    assert all(w == 720 for w in pal_de_widths), f"PAL DE width jitter: {set(pal_de_widths)}"

    # Verify PAL 864-pixel horizontal timing across ALL 576 active PAL lines (ZERO jitter!)
    pal_hs_periods = [b - a for a, b in zip(pal_hs_fall, pal_hs_fall[1:])]
    assert len(pal_hs_periods) >= 575, f"Too few PAL HSYNC periods captured: {len(pal_hs_periods)}"
    assert all(p == 864 for p in pal_hs_periods), (
        f"PAL 720x576p50 HSYNC jitter detected! Unique periods: {set(pal_hs_periods)} (expected strictly 864!)"
    )

    # Verify PAL active SMPTE bars (rows 40..240 are pure active PAL video, clear of top OSD & mid-frame VBI)
    ref_row = ref_pal_field[0, 16:704]
    ref_band = np.tile(ref_row, (200, 1))
    best_psnr = -1.0
    for dx in range(-12, 13):
        dec_band = pal_frame_rgb[40:240, 16 + dx : 704 + dx, 1]
        p = compute_psnr(ref_band, dec_band)
        if p > best_psnr:
            best_psnr = p
    dut._log.info(f"Decoded PAL 720x576p50 TMDS Active SMPTE Bars PSNR: {best_psnr:.2f} dB")
    assert best_psnr > 28.0, f"PAL 720x576p50 TMDS active bars PSNR {best_psnr:.2f} dB <= 28.0 dB!"


def test_sync_separator():
    run_cocotb_test(
        sources=[RTL_DIR / "video" / "sync_separator.v"],
        toplevel="sync_separator",
        test_module="tests.cocotb.test_sync_and_hdmi",
        build_name="sync_separator",
        sim="verilator",
        extra_env={"COCOTB_TEST_FILTER": "cocotb_sync_separator_flywheel_and_pal_detect"},
    )


def test_sync_and_hdmi():
    run_cocotb_test(
        sources=[
            SIM_MODELS_DIR / "gowin_sim_prims.v",
            RTL_DIR / "dsp" / "cordic_atan2.v",
            RTL_DIR / "dsp" / "fm_video_demod.v",
            RTL_DIR / "agc" / "video_sync_agc.v",
            RTL_DIR / "video" / "sync_separator.v",
            RTL_DIR / "video" / "bsram_linedoubler.v",
            RTL_DIR / "video" / "osd_overlay.v",
            RTL_DIR / "video" / "tmds_encoder.v",
            RTL_DIR / "video" / "hdmi_tx_top.v",
            SIM_MODELS_DIR / "tb_video_pipeline_harness.v",
        ],
        toplevel="tb_video_pipeline_harness",
        test_module="tests.cocotb.test_sync_and_hdmi",
        build_name="sync_and_hdmi",
        sim="verilator",
        extra_env={"COCOTB_TEST_FILTER": "cocotb_full_iq_to_hdmi_tmds_frame_and_jitter"},
    )


def test_pal_720x576p50_hdmi():
    run_cocotb_test(
        sources=[
            SIM_MODELS_DIR / "gowin_sim_prims.v",
            RTL_DIR / "dsp" / "cordic_atan2.v",
            RTL_DIR / "dsp" / "fm_video_demod.v",
            RTL_DIR / "agc" / "video_sync_agc.v",
            RTL_DIR / "video" / "sync_separator.v",
            RTL_DIR / "video" / "bsram_linedoubler.v",
            RTL_DIR / "video" / "osd_overlay.v",
            RTL_DIR / "video" / "tmds_encoder.v",
            RTL_DIR / "video" / "hdmi_tx_top.v",
            SIM_MODELS_DIR / "tb_video_pipeline_harness.v",
        ],
        toplevel="tb_video_pipeline_harness",
        test_module="tests.cocotb.test_sync_and_hdmi",
        build_name="sync_and_hdmi",
        sim="verilator",
        extra_env={"COCOTB_TEST_FILTER": "cocotb_pal_720x576p50_switchover_and_tmds"},
    )
