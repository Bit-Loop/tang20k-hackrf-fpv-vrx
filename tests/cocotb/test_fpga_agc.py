"""
Cocotb testbenches & pytest entry points for Dual-Loop FPGA Hardware AGC:
  1. Stage A: fpga_rf_agc.v (60 dB step sweep, < 4 ms overload clearing,
     LNA-first Friis staging, VGA-first overload backoff, >= 2 ms cooldown,
     zero steady-state deadband oscillation).
  2. Stage B: video_sync_agc.v (sync-tip & back-porch blanking clamp,
     40 IRE scaling normalizing active luma within +/-3% across +/-30%
     VTX FM deviation shifts and large DC carrier offsets).
"""

from __future__ import annotations

import math
import numpy as np
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ReadOnly

from tests.cocotb.sim_helper import RTL_DIR, run_cocotb_test
from tests.golden.fpv_rf_model import generate_composite_video

VALID_LNA_GAINS = {0, 8, 16, 24, 32, 40}
VALID_VGA_GAINS = set(range(0, 64, 2))


@cocotb.test()
async def cocotb_rf_agc_60db_sweep(dut):
    """Real-time closed-loop 60 dB RF power step sweep on fpga_rf_agc.v."""
    # Drive at 20 MHz (1 IQ sample/clk, COOLDOWN_CYCLES=40,000 = exact 2.0 ms!)
    # Keeps full 32,768-sample (1.64 ms) real-time window & 2.0 ms cooldown while simulating 3x faster.
    cocotb.start_soon(Clock(dut.clk, 50.0, unit="ns").start())

    dut.rst_n.value = 0
    dut.iq_valid.value = 0
    dut.iq_i.value = 0
    dut.iq_q.value = 0
    dut.gain_commit_ack.value = 0

    for _ in range(10):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1

    # Closed-loop HackRF front-end state (updated after realistic 30 us EP0 commit delay)
    active_lna = int(dut.lna_gain_db.value)
    active_vga = int(dut.vga_gain_db.value)
    ep0_pending = False
    ep0_timer = 0
    ep0_target_lna = active_lna
    ep0_target_vga = active_vga

    # Telemetry logs
    gain_history: list[tuple[int, int, int]] = []  # (cycle, lna, vga)
    commit_cycles: list[int] = []
    lna_first_violations: list[str] = []
    vga_first_backoff_violations: list[str] = []

    cycle = 0
    phase = 0.0
    phase_inc = 2.0 * math.pi * (2.5 / 20.0)  # +2.5 MHz carrier

    async def step_rf(
        num_iq_samples: int,
        input_dbfs: float,
        track_lna_first: bool = False,
        fm_sweep: bool = False,
    ):
        """Drive num_iq_samples at 20 MSPS (1 sample per 20 MHz cycle)."""
        nonlocal cycle, phase, active_lna, active_vga, ep0_pending, ep0_timer
        nonlocal ep0_target_lna, ep0_target_vga

        clip_window = 0
        first_clean_iq: int | None = None
        consec_clean = 0

        for s in range(num_iq_samples):
            total_gain_db = active_lna + active_vga
            amp = 96.0 * (10.0 ** ((input_dbfs + total_gain_db) / 20.0))
            iv = int(max(-128, min(127, round(amp * math.cos(phase)))))
            qv = int(max(-128, min(127, round(amp * math.sin(phase)))))
            if fm_sweep:
                # Realistic wideband FM carrier (+/-3 MHz deviation around +2.5 MHz IF)
                inst_inc = 2.0 * math.pi * ((2.5 + 3.0 * math.sin(2.0 * math.pi * s / 512.0)) / 20.0)
                phase += inst_inc
            else:
                phase += phase_inc
            if phase > 2.0 * math.pi:
                phase -= 2.0 * math.pi
            elif phase < 0.0:
                phase += 2.0 * math.pi

            is_clip = (abs(iv) >= 116) or (abs(qv) >= 116)
            if is_clip:
                clip_window += 1
                consec_clean = 0
            else:
                consec_clean += 1
                if first_clean_iq is None and consec_clean >= 512:
                    first_clean_iq = s - 512

            dut.iq_valid.value = 1
            dut.iq_i.value = iv
            dut.iq_q.value = qv
            ack_now = False
            dut.gain_commit_ack.value = 0

            if ep0_pending:
                ep0_timer -= 1
                if ep0_timer <= 0:
                    ep0_pending = False
                    active_lna = ep0_target_lna
                    active_vga = ep0_target_vga
                    dut.gain_commit_ack.value = 1
                    ack_now = True
                    commit_cycles.append(cycle)

            await RisingEdge(dut.clk)
            cycle += 1

            if int(dut.gain_update_req.value) == 1 and not ep0_pending and not ack_now:
                req_lna = int(dut.lna_gain_db.value)
                req_vga = int(dut.vga_gain_db.value)
                assert req_lna in VALID_LNA_GAINS, f"Invalid LNA gain: {req_lna}"
                assert req_vga in VALID_VGA_GAINS, f"Invalid VGA gain: {req_vga}"

                if track_lna_first and req_vga > 20 and req_lna < 32:
                    lna_first_violations.append(
                        f"Cycle {cycle}: VGA raised to {req_vga} dB while LNA={req_lna} dB (< 32 dB)"
                    )
                # On EVERY downward gain step, VGA must NEVER drop below 16 dB while LNA > 0!
                if (req_lna + req_vga) < (active_lna + active_vga):
                    if req_vga < 16 and req_lna > 0:
                        vga_first_backoff_violations.append(
                            f"Cycle {cycle}: VGA dropped to {req_vga} dB (<16) while LNA={req_lna} dB (>0)"
                        )
                gain_history.append((cycle, req_lna, req_vga))
                ep0_pending = True
                ep0_timer = 600  # 30 us EP0 USB Control-IN transaction time @ 20 MHz
                ep0_target_lna = req_lna
                ep0_target_vga = req_vga

        return clip_window, first_clean_iq

    # 1. Weak signal (-68 dBFS): verify Friis LNA-first staging up to LNA>=32 before VGA>20
    await step_rf(num_iq_samples=950_000, input_dbfs=-68.0, track_lna_first=True)
    assert not lna_first_violations, "Friis LNA-first rule violated: " + "; ".join(lna_first_violations)
    assert active_lna >= 32, f"Expected LNA >= 32 dB on weak signal, got LNA={active_lna}, VGA={active_vga}"
    mag_weak = int(dut.rssi_mag_avg.value)
    assert 30 <= mag_weak <= 90, f"Weak signal AGC failed to converge into deadband: mag_avg={mag_weak}, LNA={active_lna}, VGA={active_vga}"

    # 2. Deadband stability test: hold same weak signal for 240,000 IQ samples (12 ms) -> ZERO oscillation!
    commits_before_deadband = len(commit_cycles)
    await step_rf(num_iq_samples=240_000, input_dbfs=-68.0)
    commits_during_deadband = len(commit_cycles) - commits_before_deadband
    assert commits_during_deadband == 0, (
        f"AGC hunted/oscillated inside deadband! {commits_during_deadband} updates occurred; "
        f"history={gain_history[-5:]}"
    )

    # 2b. Mild +1.5 dB over-FS FM overload probe (regression test against false -48 dB slam!):
    #     Compute input level ~+1.5 dB above full scale (amp ~ 152) with swept wideband FM carrier.
    #     AGC must step down gently (-6/-8 dB), NOT slam by -32/-48 dB into noise-floor blackout!
    gain_before_mild = active_lna + active_vga
    mild_input_dbfs = 4.0 - gain_before_mild  # amp = 96 * 10^(4/20) = 152 (+1.5 dB over 127 FS)
    await step_rf(num_iq_samples=220_000, input_dbfs=mild_input_dbfs, fm_sweep=True)
    gain_after_mild = active_lna + active_vga
    mild_drop_db = gain_before_mild - gain_after_mild
    assert 4 <= mild_drop_db <= 16, (
        f"Mild +1.5 dB FM overload caused excessive/missing backoff ({mild_drop_db} dB drop; "
        f"before={gain_before_mild} dB, after={gain_after_mild} dB)! Must NOT slam -48 dB!"
    )
    mag_mild = int(dut.rssi_mag_avg.value)
    assert 32 <= mag_mild <= 88, (
        f"Mild +1.5 dB FM overload failed to settle cleanly inside deadband: mag_avg={mag_mild}"
    )

    # Return to weak signal (-68 dBFS -> LNA=40, high VGA) with odd mid-window phase (+7,000 samples)
    # before sudden +60 dB near-field saturation step to prove rolling sub-window has zero blindspot!
    await step_rf(num_iq_samples=357_000, input_dbfs=-68.0)

    # 3. Sudden +60 dB near-field saturation step (-68 dBFS -> -8 dBFS) arriving mid-window:
    #    Assert clipping clears in < 4.0 ms (80,000 IQ samples @ 20 MSPS)!
    commits_before_step = len(commit_cycles)
    _, first_clean_iq = await step_rf(num_iq_samples=160_000, input_dbfs=-8.0, fm_sweep=True)
    assert first_clean_iq is not None, (
        f"Clipping never cleared after +60 dB step! final LNA={active_lna}, VGA={active_vga}"
    )
    clear_time_ms = first_clean_iq / 20_000.0
    assert clear_time_ms < 4.0, (
        f"Clipping took {clear_time_ms:.2f} ms to clear (must be < 4.0 ms)! "
        f"history={gain_history[commits_before_step:]}"
    )
    assert not vga_first_backoff_violations, (
        "VGA-down-to-16dB-first priority violated: " + "; ".join(vga_first_backoff_violations)
    )

    # Verify cooldown >= 2.0 ms (40,000 cycles @ 20 MHz) between every consecutive EP0 commit!
    for c0, c1 in zip(commit_cycles, commit_cycles[1:]):
        assert (c1 - c0) >= 40_000, (
            f"Cooldown violated: consecutive EP0 commits only {(c1 - c0)/20_000:.2f} ms apart (< 2.0 ms)"
        )

    # 4. Fade recovery (-8 dBFS -> -38 dBFS): settle back into deadband cleanly
    await step_rf(num_iq_samples=700_000, input_dbfs=-38.0)
    mag_rec = int(dut.rssi_mag_avg.value)
    assert 30 <= mag_rec <= 90, f"Fade recovery failed to settle in deadband: mag_avg={mag_rec}, LNA={active_lna}, VGA={active_vga}"


@cocotb.test()
async def cocotb_video_sync_agc_deviation_shifts(dut):
    """Verify baseband video_sync_agc clamps DC offset and normalizes luma within +/-3% across +/-30% FM deviation."""
    cocotb.start_soon(Clock(dut.clk, 16.666, unit="ns").start())

    dut.rst_n.value = 0
    dut.in_valid.value = 0
    dut.video_in.value = 0
    for _ in range(8):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1

    # Generate 45 clean NTSC scanlines with known flat SMPTE bars (no OSD on these lines)
    # Starting right at active lines by passing uniform bar image
    bar_row = np.zeros((240, 720), dtype=np.uint8)
    bar_levels = [64, 128, 192, 255]  # 25%, 50%, 75%, 100% IRE
    for idx, lv in enumerate(bar_levels):
        bar_row[:, idx * 180 : (idx + 1) * 180] = lv
    comp_full, _, meta = generate_composite_video("NTSC", num_lines=65, add_osd=False, luma_image=bar_row)
    # Extract active lines portion (skip 18 VBI lines so every line has clean HSYNC + bars)
    start_samp = int(round(20 * meta["samples_per_line"]))
    comp_lines = comp_full[start_samp:]

    async def run_regime(scale_factor: float, dc_offset: float, label: str):
        # Nominal FM discriminator output: 1.0 IRE span -> ~10,000 counts, sync depth (-0.4 IRE) -> 4,000 counts
        nom_counts_per_ire = 10_000.0
        scaled = comp_lines * (nom_counts_per_ire * scale_factor) + dc_offset
        scaled_i16 = np.clip(np.round(scaled), -32000, 32000).astype(np.int16)

        luma_out_list = []
        for s in scaled_i16:
            dut.in_valid.value = 1
            dut.video_in.value = int(s)
            await RisingEdge(dut.clk)
            if int(dut.out_valid.value) == 1:
                luma_out_list.append(int(dut.luma_out.value))

        # Measure active bars on the last 5 scanlines (fully settled)
        out_arr = np.array(luma_out_list, dtype=np.float64)
        spl = meta["samples_per_line"]
        act_start = meta["active_start_samples"]
        act_len = meta["active_len_samples"]
        bar_s = act_len // 4

        n_lines_avail = int(len(out_arr) // spl)
        for b_idx, exp_val in enumerate(bar_levels):
            samples = []
            for ln in range(n_lines_avail - 6, n_lines_avail - 1):
                ls = int(round(ln * spl)) + act_start
                # Sample center 50% of each bar (away from bar transition edges)
                x0 = ls + b_idx * bar_s + bar_s // 4
                x1 = ls + (b_idx + 1) * bar_s - bar_s // 4
                samples.append(out_arr[x0:x1])
            meas = float(np.mean(np.concatenate(samples)))
            err_pct = abs(meas - exp_val) / 255.0 * 100.0
            assert err_pct <= 3.0, (
                f"[{label}] Bar {b_idx} (exp={exp_val}): measured={meas:.2f}, "
                f"error={err_pct:.2f}% (> 3.0% limit!)"
            )

    # Test Nominal (1.0x), -30% deviation (0.70x), and +30% deviation (1.30x) with large AFC DC offsets
    await run_regime(1.00, +500.0, "nominal_1.0x")
    await run_regime(0.70, -1800.0, "low_dev_0.7x")
    await run_regime(1.30, +2400.0, "high_dev_1.3x")


def test_fpga_rf_agc():
    run_cocotb_test(
        sources=[RTL_DIR / "agc" / "fpga_rf_agc.v"],
        toplevel="fpga_rf_agc",
        test_module="tests.cocotb.test_fpga_agc",
        build_name="fpga_rf_agc",
        parameters={"COOLDOWN_CYCLES": 40_000},  # Exact 2.0 ms @ 20 MHz sim clk
        sim="verilator",
        extra_env={"COCOTB_TEST_FILTER": "cocotb_rf_agc_60db_sweep"},
    )


def test_video_sync_agc():
    run_cocotb_test(
        sources=[RTL_DIR / "agc" / "video_sync_agc.v"],
        toplevel="video_sync_agc",
        test_module="tests.cocotb.test_fpga_agc",
        build_name="video_sync_agc",
        sim="icarus",
        extra_env={"COCOTB_TEST_FILTER": "cocotb_video_sync_agc_deviation_shifts"},
    )
