"""
Cocotb testbench & pytest entry point for fm_video_demod.v + cordic_atan2.v.

Verifies:
  1. Zero-IF DC spike canceller achieves > 35 dB DC rejection while passing +2.5 MHz IF.
  2. Wideband FM demodulated waveform correlation > 0.96 vs Python golden reference
     (with FPV pre-emphasis, +/-4 MHz FM deviation, +2.5 MHz IF offset, synthetic HackRF
     DC spike, 2-ray multipath fading, and AWGN).
  3. AM-rejecting CORDIC phase discriminator immunity to 50% multipath envelope dips
     and zero-signal (0, 0) input without division blow-up.
  4. Zero internal overflow across worst-case full-scale [-128, 127] rail-to-rail inputs.
"""

from __future__ import annotations

import numpy as np
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

from tests.cocotb.sim_helper import RTL_DIR, run_cocotb_test
from tests.golden.fpv_rf_model import (
    generate_composite_video,
    golden_fm_demod,
    modulate_wideband_fm_iq,
)


async def reset_dut(dut):
    dut.rst_n.value = 0
    dut.in_valid.value = 0
    dut.iq_i.value = 0
    dut.iq_q.value = 0
    for _ in range(8):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)


async def feed_iq(dut, iq_i: np.ndarray, iq_q: np.ndarray):
    """Feed int8 IQ arrays at 1 sample/clock and capture dc_out and video_out."""
    dc_i_list = []
    dc_q_list = []
    vid_list = []
    ovf_seen = False

    for iv, qv in zip(iq_i, iq_q):
        dut.in_valid.value = 1
        dut.iq_i.value = int(iv)
        dut.iq_q.value = int(qv)
        await RisingEdge(dut.clk)
        if int(dut.overflow_flag.value) == 1:
            ovf_seen = True
        if int(dut.dc_out_valid.value) == 1:
            dc_i_list.append(dut.dc_out_i.value.to_signed())
            dc_q_list.append(dut.dc_out_q.value.to_signed())
        if int(dut.out_valid.value) == 1:
            vid_list.append(dut.video_out.value.to_signed())

    # Flush pipeline (~40 clocks)
    dut.in_valid.value = 0
    for _ in range(48):
        await RisingEdge(dut.clk)
        if int(dut.overflow_flag.value) == 1:
            ovf_seen = True
        if int(dut.out_valid.value) == 1:
            vid_list.append(dut.video_out.value.to_signed())

    return (
        np.array(dc_i_list, dtype=np.float64),
        np.array(dc_q_list, dtype=np.float64),
        np.array(vid_list, dtype=np.float64),
        ovf_seen,
    )


@cocotb.test()
async def cocotb_fm_demod_full_verification(dut):
    """Test DC spike rejection, golden FM waveform correlation, AM rejection, and full-scale overflow."""
    cocotb.start_soon(Clock(dut.clk, 16.666, unit="ns").start())

    # -------------------------------------------------------------------------
    # 1. Zero-IF DC Spike Rejection > 35 dB
    # -------------------------------------------------------------------------
    await reset_dut(dut)
    n_dc = 8192
    n = np.arange(n_dc, dtype=np.float64)
    dc_in = 45.0 - 38.0j
    sig_if = 55.0 * np.exp(1j * 2.0 * np.pi * (2.5 / 20.0) * n) + dc_in
    iq_i_dc = np.clip(np.round(sig_if.real), -128, 127).astype(np.int8)
    iq_q_dc = np.clip(np.round(sig_if.imag), -128, 127).astype(np.int8)

    dc_i_out, dc_q_out, _, ovf1 = await feed_iq(dut, iq_i_dc, iq_q_dc)
    assert not ovf1, "Unexpected overflow during DC spike rejection test!"

    # Measure steady-state residual DC over final 2048 samples (~6..8 time constants)
    z_out_ss = dc_i_out[-2048:] + 1j * dc_q_out[-2048:]
    res_dc_mag = abs(np.mean(z_out_ss))
    in_dc_mag = abs(dc_in)
    dc_rej_db = 20.0 * np.log10(in_dc_mag / max(res_dc_mag, 1e-6))
    dut._log.info(f"DC spike rejection: {dc_rej_db:.2f} dB (in={in_dc_mag:.1f}, residual={res_dc_mag:.4f})")
    assert dc_rej_db > 35.0, f"DC spike rejection {dc_rej_db:.2f} dB is below 35 dB gate!"

    # Verify +2.5 MHz IF tone power is preserved
    tone_out = abs(np.mean(z_out_ss * np.exp(-1j * 2.0 * np.pi * (2.5 / 20.0) * np.arange(len(z_out_ss)))))
    assert tone_out > 48.0, f"+2.5 MHz IF carrier attenuated excessively: {tone_out:.2f} (expected ~55)"

    # -------------------------------------------------------------------------
    # 2. Golden Wideband FM Composite Video Correlation > 0.96
    # -------------------------------------------------------------------------
    await reset_dut(dut)
    comp, _, meta = generate_composite_video("NTSC", num_lines=28, add_osd=True)
    # Include VBI + active SMPTE bars + OSD glyphs with DC spike, AWGN (25 dB), and 2-ray multipath
    i8, q8 = modulate_wideband_fm_iq(
        comp,
        dc_spike=18.0 - 15.0j,
        snr_db=25.0,
        multipath_delay_samples=3,
        multipath_gain=0.18 * np.exp(1j * 1.1),
        seed=123,
    )
    golden_ref = golden_fm_demod(i8, q8, use_deemphasis=True)
    _, _, rtl_vid, ovf2 = await feed_iq(dut, i8, q8)
    assert not ovf2, "Unexpected overflow during golden wideband FM composite video demod!"

    # Skip initial DC-blocker settling (~5500 baseband samples = ~8.5 lines) and align pipeline lag
    start = 5500
    end = min(len(golden_ref), len(rtl_vid), len(comp)) - 64
    best_corr_golden = -1.0
    best_lag_g = 0
    for lag in range(-32, 33):
        c = float(np.corrcoef(golden_ref[start:end], rtl_vid[start + lag : end + lag])[0, 1])
        if c > best_corr_golden:
            best_corr_golden = c
            best_lag_g = lag

    best_corr_comp = -1.0
    for lag in range(-32, 33):
        c = float(np.corrcoef(comp[start:end], rtl_vid[start + lag : end + lag])[0, 1])
        if c > best_corr_comp:
            best_corr_comp = c

    dut._log.info(
        f"FM Demod correlation vs golden_fm_demod={best_corr_golden:.5f} (lag={best_lag_g}), "
        f"vs clean composite={best_corr_comp:.5f}"
    )
    assert best_corr_golden > 0.96, f"RTL vs golden FM correlation {best_corr_golden:.4f} <= 0.96!"
    assert best_corr_comp > 0.96, f"RTL vs clean composite correlation {best_corr_comp:.4f} <= 0.96!"

    # -------------------------------------------------------------------------
    # 3. AM-Multipath Rejection & Zero-Input Immunity
    # -------------------------------------------------------------------------
    await reset_dut(dut)
    n_am = 4096
    t_am = np.arange(n_am, dtype=np.float64)
    # Constant +1.5 MHz FM deviation around +2.5 MHz IF (+4.0 MHz total), with deep 50% AM fading envelope
    env_am = 75.0 * (1.0 - 0.50 * np.sin(2.0 * np.pi * t_am / 512.0))
    z_am = env_am * np.exp(1j * 2.0 * np.pi * (4.0 / 20.0) * t_am)
    _, _, am_vid, ovf3 = await feed_iq(
        dut,
        np.clip(np.round(z_am.real), -128, 127).astype(np.int8),
        np.clip(np.round(z_am.imag), -128, 127).astype(np.int8),
    )
    assert not ovf3
    am_ss = am_vid[600:1800]
    am_ripple_ratio = float(np.std(am_ss) / max(abs(np.mean(am_ss)), 1.0))
    dut._log.info(f"AM envelope rejection std/mean: {am_ripple_ratio:.5f} (mean={np.mean(am_ss):.1f})")
    assert am_ripple_ratio < 0.03, f"FM discriminator leaked AM multipath envelope: std/mean={am_ripple_ratio:.4f}"

    # -------------------------------------------------------------------------
    # 4. Worst-Case Full-Scale [-128, 127] & Zero (0,0) Overflow Stress Test
    # -------------------------------------------------------------------------
    await reset_dut(dut)
    # Mix of (-128,-128), (+127,+127), alternating rails, full-scale swept FM, and zeros
    t_fs = np.arange(1024, dtype=np.float64)
    sweep_phase = 2.0 * np.pi * np.cumsum((2.5 + 4.0 * np.sin(2.0 * np.pi * t_fs / 256.0)) / 20.0)
    stress_i = np.concatenate([
        np.full(256, -128, dtype=np.int8),
        np.full(256, 127, dtype=np.int8),
        np.where(np.arange(512) % 2 == 0, -128, 127).astype(np.int8),
        np.clip(np.round(127.0 * np.cos(sweep_phase)), -128, 127).astype(np.int8),
        np.zeros(256, dtype=np.int8),
    ])
    stress_q = np.concatenate([
        np.full(256, -128, dtype=np.int8),
        np.full(256, 127, dtype=np.int8),
        np.where(np.arange(512) % 2 == 0, 127, -128).astype(np.int8),
        np.clip(np.round(127.0 * np.sin(sweep_phase)), -128, 127).astype(np.int8),
        np.zeros(256, dtype=np.int8),
    ])
    _, _, stress_vid, ovf4 = await feed_iq(dut, stress_i, stress_q)
    assert not ovf4, "Internal overflow flag asserted during full-scale [-128, 127] stress test!"
    assert np.all(np.isfinite(stress_vid)) and len(stress_vid) > 1000


def test_fm_demod():
    run_cocotb_test(
        sources=[
            RTL_DIR / "dsp" / "cordic_atan2.v",
            RTL_DIR / "dsp" / "fm_video_demod.v",
        ],
        toplevel="fm_video_demod",
        test_module="tests.cocotb.test_fm_demod",
        build_name="fm_video_demod",
        sim="icarus",
    )
