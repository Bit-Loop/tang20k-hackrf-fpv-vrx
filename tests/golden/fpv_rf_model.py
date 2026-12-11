"""
Golden RF, Composite Video, Wideband FM, Multipath & TMDS Reference Model
for tang20k-hackrf-fpv-vrx.

Generates realistic NTSC (525i/240p) and PAL (625i/288p) composite video with
SMPTE luma bars and simulated white-on-black OSD glyphs, applies FPV video
pre-emphasis, wideband FM modulation (+/-4 MHz peak deviation), +2.5 MHz IF
offset (+Fs/8 at 20 MSPS), synthetic HackRF zero-IF DC spike, AWGN, 2-ray
indoor multipath fading, and a 60 dB dynamic RF power profile quantized to
signed int8 HackRF IQ samples.
"""

from __future__ import annotations

import numpy as np
from scipy import signal

FS_IQ = 20_000_000.0        # HackRF sample rate: 20 MSPS
FS_BB = 10_000_000.0        # Decimated baseband composite video rate: 10 MSPS
IF_OFFSET_HZ = 2_500_000.0  # +Fs/8 offset (HackRF LO tuned -2.5 MHz below F_CH)
FM_DEV_HZ = 4_000_000.0     # +/-4 MHz peak FM video deviation
DEEMPH_ALPHA = 0.5          # 1st-order IIR de-emphasis pole at 10 MSPS (f_3dB = 1.1 MHz)

# Standard SMPTE 8-bar luma levels (IRE 0..100 -> normalized 0..1)
SMPTE_LUMA_BARS = np.array([1.00, 0.89, 0.70, 0.59, 0.41, 0.30, 0.11, 0.00], dtype=np.float64)

# Tiny 5x7 pixel font for simulated FPV camera / Betaflight OSD glyphs ("FPV 5.8G")
MINI_FONT_5X7 = {
    "F": ["11111", "10000", "10000", "11110", "10000", "10000", "10000"],
    "P": ["11110", "10001", "10001", "11110", "10000", "10000", "10000"],
    "V": ["10001", "10001", "10001", "10001", "10001", "01010", "00100"],
    " ": ["00000", "00000", "00000", "00000", "00000", "00000", "00000"],
    "5": ["11111", "10000", "11110", "00001", "00001", "10001", "01110"],
    ".": ["00000", "00000", "00000", "00000", "00000", "01100", "01100"],
    "8": ["01110", "10001", "10001", "01110", "10001", "10001", "01110"],
    "G": ["01110", "10001", "10000", "10111", "10001", "10001", "01110"],
    "B": ["11110", "10001", "10001", "11110", "10001", "10001", "11110"],
    "A": ["01110", "10001", "10001", "11111", "10001", "10001", "10001"],
    "T": ["11111", "00100", "00100", "00100", "00100", "00100", "00100"],
}


def render_smpte_osd_image(width: int = 720, height: int = 240, add_osd: bool = True) -> np.ndarray:
    """Render a uint8 (height, width) luma field with SMPTE bars + white-on-black OSD glyphs."""
    img = np.zeros((height, width), dtype=np.uint8)
    bar_w = width // len(SMPTE_LUMA_BARS)
    for i, lvl in enumerate(SMPTE_LUMA_BARS):
        x0 = i * bar_w
        x1 = width if i == len(SMPTE_LUMA_BARS) - 1 else (i + 1) * bar_w
        img[:, x0:x1] = int(round(lvl * 255.0))

    if add_osd and height >= 60:
        # Place crisp white-on-black simulated Betaflight OSD banner near bottom-center
        text = "FPV 5.8G BAT"
        scale_x = 4
        scale_y = 2
        char_w = 6 * scale_x
        total_w = len(text) * char_w
        ox = (width - total_w) // 2
        oy = height - 28
        # Black box behind OSD glyphs
        img[max(0, oy - 3):min(height, oy + 7 * scale_y + 3),
            max(0, ox - 6):min(width, ox + total_w + 6)] = 0
        for ci, ch in enumerate(text):
            rows = MINI_FONT_5X7.get(ch, MINI_FONT_5X7[" "])
            for ry, row_bits in enumerate(rows):
                for rx, bit in enumerate(row_bits):
                    if bit == "1":
                        y0 = oy + ry * scale_y
                        x0 = ox + ci * char_w + rx * scale_x
                        img[y0:y0 + scale_y, x0:x0 + scale_x] = 255
    return img


def generate_composite_video(
    standard: str = "NTSC",
    num_lines: int | None = None,
    fs: float = FS_BB,
    add_osd: bool = True,
    luma_image: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, dict]:
    """
    Generate composite video waveform normalized to IRE scale:
      - Sync tip = -0.40 (-40 IRE)
      - Blanking =  0.00 (0 IRE)
      - White    = +1.00 (+100 IRE)

    Returns (waveform_ire, active_luma_img_u8, timing_meta).
    """
    std = standard.upper()
    if std == "NTSC":
        total_lines_field = 262
        active_lines = 240
        v_sync_lines = 3
        v_bporch_lines = 15   # Active starts at line 18 (3 + 15), 240 active, 4 fporch = 262
        line_us = 63.555556
        hsync_us = 4.7
        bporch_us = 4.7
        active_us = 53.333333  # 720 pixels at 13.5 MHz
    elif std == "PAL":
        total_lines_field = 312
        active_lines = 288
        v_sync_lines = 3
        v_bporch_lines = 19   # 3 + 19 + 288 + 2 = 312
        line_us = 64.0
        hsync_us = 4.7
        bporch_us = 5.7
        active_us = 53.333333
    else:
        raise ValueError(f"Unsupported video standard: {standard}")

    if num_lines is None:
        num_lines = total_lines_field

    if luma_image is None:
        luma_image = render_smpte_osd_image(720, active_lines, add_osd=add_osd)

    samples_per_line_f = line_us * 1e-6 * fs
    hsync_s = int(round(hsync_us * 1e-6 * fs))
    active_start_s = int(round((hsync_us + bporch_us) * 1e-6 * fs))
    active_len_s = int(round(active_us * 1e-6 * fs))
    # Fractional line length tracking for exact NTSC 635.556 samples/line
    chunks = []
    acc_f = 0.0
    for ln in range(num_lines):
        next_f = acc_f + samples_per_line_f
        n_samp = int(round(next_f)) - int(round(acc_f))
        acc_f = next_f

        line_buf = np.zeros(n_samp, dtype=np.float64)
        field_ln = ln % total_lines_field
        if field_ln < v_sync_lines:
            # Broad vertical sync serration pulses (2x per line, ~27 us low each)
            half = n_samp // 2
            broad = int(round(27.0e-6 * fs))
            line_buf[0:min(broad, half)] = -0.40
            line_buf[half:min(half + broad, n_samp)] = -0.40
        else:
            # Normal horizontal sync pulse
            line_buf[0:hsync_s] = -0.40
            # Active video lines
            if v_sync_lines + v_bporch_lines <= field_ln < v_sync_lines + v_bporch_lines + active_lines:
                act_y = field_ln - (v_sync_lines + v_bporch_lines)
                row_u8 = luma_image[act_y]
                # Resample 720 pixels onto active_len_s samples at fs
                src_x = np.linspace(0.0, len(row_u8) - 1, active_len_s, endpoint=True)
                row_ire = np.interp(src_x, np.arange(len(row_u8)), row_u8.astype(np.float64) / 255.0)
                end_s = min(active_start_s + active_len_s, n_samp - 4)
                line_buf[active_start_s:end_s] = row_ire[:end_s - active_start_s]
        chunks.append(line_buf)

    waveform = np.concatenate(chunks)
    meta = {
        "standard": std,
        "fs": fs,
        "samples_per_line": samples_per_line_f,
        "hsync_samples": hsync_s,
        "active_start_samples": active_start_s,
        "active_len_samples": active_len_s,
        "v_sync_lines": v_sync_lines,
        "v_bporch_lines": v_bporch_lines,
        "active_lines": active_lines,
        "total_lines_field": total_lines_field,
    }
    return waveform, luma_image, meta


def apply_fpv_preemphasis(baseband_10m: np.ndarray, alpha: float = DEEMPH_ALPHA) -> np.ndarray:
    """
    Apply 1st-order FPV VTX pre-emphasis matching RTL de-emphasis:
      H_pre(z) = (1 - alpha * z^-1) / (1 - alpha)
      H_de(z)  = (1 - alpha) / (1 - alpha * z^-1)
    Note: H_pre(z) * H_de(z) = 1.0 identically across all frequencies.
    """
    b = np.array([1.0, -alpha], dtype=np.float64) / (1.0 - alpha)
    a = np.array([1.0], dtype=np.float64)
    return signal.lfilter(b, a, baseband_10m)


def apply_fpv_deemphasis(baseband_10m: np.ndarray, alpha: float = DEEMPH_ALPHA) -> np.ndarray:
    """1st-order de-emphasis filter H_de(z) = (1 - alpha) / (1 - alpha * z^-1)."""
    b = np.array([1.0 - alpha], dtype=np.float64)
    a = np.array([1.0, -alpha], dtype=np.float64)
    return signal.lfilter(b, a, baseband_10m)


def modulate_wideband_fm_iq(
    baseband_10m: np.ndarray,
    fs_iq: float = FS_IQ,
    fm_dev_hz: float = FM_DEV_HZ,
    if_offset_hz: float = IF_OFFSET_HZ,
    use_preemphasis: bool = True,
    amp_scale: float = 95.0,
    dc_spike: complex = 14.0 - 11.0j,
    snr_db: float | None = None,
    multipath_delay_samples: int = 0,
    multipath_gain: complex = 0.0 + 0.0j,
    power_profile_db: np.ndarray | None = None,
    seed: int = 42,
) -> tuple[np.ndarray, np.ndarray]:
    """
    Modulate 10 MSPS composite video (in IRE: -0.4..+1.0) onto wideband FM
    at 20 MSPS with +2.5 MHz IF offset, synthetic HackRF DC spike, optional
    2-ray indoor multipath, AWGN, and optional per-sample RF power profile.

    Returns (iq_i_int8, iq_q_int8).
    """
    rng = np.random.default_rng(seed)

    # Center IRE range [-0.4, +1.0] around midpoint +0.3 -> [-0.7, +0.7], normalized to [-1, +1]
    centered = (baseband_10m - 0.30) / 0.70

    if use_preemphasis:
        mod_in = apply_fpv_preemphasis(centered)
        # Soft-limit extreme overshoot spikes (> 1.15) just like an analog VTX FM modulator
        mod_in = np.clip(mod_in, -1.15, 1.15)
    else:
        mod_in = np.clip(centered, -1.15, 1.15)

    # 2x smooth upsample 10 MSPS -> 20 MSPS (linear interpolation preserves fast edges cleanly)
    n10 = len(mod_in)
    t10 = np.arange(n10, dtype=np.float64)
    t20 = np.arange(2 * n10, dtype=np.float64) * 0.5
    mod_20m = np.interp(t20, t10, mod_in)

    # Instantaneous frequency = IF_OFFSET + fm_dev_hz * mod_20m
    inst_freq = if_offset_hz + fm_dev_hz * mod_20m
    phase = 2.0 * np.pi * np.cumsum(inst_freq) / fs_iq
    rf = np.exp(1j * phase)

    # 2-ray indoor multipath channel
    if multipath_delay_samples > 0 and abs(multipath_gain) > 0.0:
        echo = np.zeros_like(rf)
        echo[multipath_delay_samples:] = rf[:-multipath_delay_samples]
        rf = rf + multipath_gain * echo
        # Normalize average envelope back to ~1.0
        rf = rf / np.sqrt(1.0 + abs(multipath_gain) ** 2)

    # Dynamic RF power profile (dB relative to nominal amp_scale)
    if power_profile_db is not None:
        if len(power_profile_db) != len(rf):
            prof = np.interp(
                np.linspace(0, len(power_profile_db) - 1, len(rf)),
                np.arange(len(power_profile_db)),
                power_profile_db,
            )
        else:
            prof = power_profile_db
        rf = rf * (10.0 ** (prof / 20.0))

    # Scale to ADC counts before noise and DC spike
    sig = rf * amp_scale

    # AWGN (defined relative to current signal RMS)
    if snr_db is not None:
        sig_power = float(np.mean(np.abs(sig) ** 2))
        noise_power = sig_power / (10.0 ** (snr_db / 10.0))
        sigma = np.sqrt(noise_power / 2.0)
        sig = sig + sigma * (rng.standard_normal(len(sig)) + 1j * rng.standard_normal(len(sig)))

    # Add synthetic HackRF MAX2837 zero-IF DC spike
    sig = sig + dc_spike

    iq_i = np.clip(np.round(sig.real), -128, 127).astype(np.int8)
    iq_q = np.clip(np.round(sig.imag), -128, 127).astype(np.int8)
    return iq_i, iq_q


def build_60db_dynamic_profile(num_samples: int) -> np.ndarray:
    """
    Build a 60 dB indoor whoop dynamic power profile (in dBFS):
      - Segment 1 (0..35%): weak signal -55 dBFS
      - Segment 2 (35..65%): sudden near-field pass 0 dBFS saturation
      - Segment 3 (65..100%): post-pass fade recovery -30 dBFS
    """
    prof = np.empty(num_samples, dtype=np.float64)
    s1 = int(0.35 * num_samples)
    s2 = int(0.65 * num_samples)
    prof[:s1] = -55.0
    prof[s1:s2] = 0.0
    prof[s2:] = -30.0
    return prof


def golden_fm_demod(iq_i: np.ndarray, iq_q: np.ndarray, use_deemphasis: bool = True) -> np.ndarray:
    """Floating-point golden reference FM demodulator matching RTL DSP architecture."""
    z = iq_i.astype(np.float64) + 1j * iq_q.astype(np.float64)
    # 1. Zero-IF DC spike HPF: y[n] = x[n] - x[n-1] + (1 - 2^-10) * y[n-1]
    b_dc = np.array([1.0, -1.0])
    a_dc = np.array([1.0, -(1.0 - 2.0 ** -10)])
    z_dc = signal.lfilter(b_dc, a_dc, z)

    # 2. Shift +Fs/8 (+2.5 MHz) down to 0 Hz
    n = np.arange(len(z_dc), dtype=np.float64)
    z_rot = z_dc * np.exp(-1j * (np.pi / 4.0) * n)

    # 3. 15-tap half-band RF channel LPF (~8 MHz bandwidth) + 2:1 decimation to 10 MSPS
    h_rf = np.array([-3, 0, 10, 0, -25, 0, 82, 128, 82, 0, -25, 0, 10, 0, -3], dtype=np.float64) / 256.0
    z_lpf = signal.lfilter(h_rf, [1.0], z_rot)
    z_10m = z_lpf[::2]

    # 4. Conjugate-product phase discriminator (AM-rejecting)
    prod = z_10m[1:] * np.conj(z_10m[:-1])
    demod = np.concatenate([[0.0], np.angle(prod)])  # radians/sample in [-pi, +pi]

    # 5. 9-tap composite baseband LPF (~4.0-4.2 MHz passband at 10 MSPS, crisp OSD edges)
    h_bb = np.array([-2, 6, -13, 18, 110, 18, -13, 6, -2], dtype=np.float64) / 128.0
    demod = signal.lfilter(h_bb, [1.0], demod)

    # 6. 1st-order de-emphasis IIR
    if use_deemphasis:
        demod = apply_fpv_deemphasis(demod)

    return demod


# Standard DVI/HDMI TMDS control tokens (10-bit, LSB first)
TMDS_CTRL_TOKENS = {
    0b1101010100: (0, 0),
    0b0010101011: (0, 1),
    0b0101010100: (1, 0),
    0b1010101011: (1, 1),
}


def decode_tmds_10b(symbol: int) -> tuple[bool, int]:
    """
    Decode a 10-bit TMDS symbol (bit 0 = first bit transmitted).
    Returns (is_control, value):
      - If is_control is True, value is (c1 << 1) | c0 (e.g. (vsync << 1) | hsync on ch0).
      - If is_control is False, value is the decoded 8-bit pixel channel [0..255].
    """
    sym = symbol & 0x3FF
    if sym in TMDS_CTRL_TOKENS:
        c1, c0 = TMDS_CTRL_TOKENS[sym]
        return True, (c1 << 1) | c0

    d = sym & 0xFF
    q_m8 = (sym >> 8) & 1
    inv = (sym >> 9) & 1
    if inv:
        d = (~d) & 0xFF

    out = d & 1
    for i in range(1, 8):
        bi = (d >> i) & 1
        bprev = (d >> (i - 1)) & 1
        if q_m8:
            # XOR encoded
            orig = bi ^ bprev
        else:
            # XNOR encoded
            orig = 1 ^ (bi ^ bprev)
        out |= (orig << i)
    return False, out


def compute_psnr(ref_u8: np.ndarray, test_u8: np.ndarray) -> float:
    """Compute Peak Signal-to-Noise Ratio (dB) between two uint8 images."""
    diff = ref_u8.astype(np.float64) - test_u8.astype(np.float64)
    mse = float(np.mean(diff * diff))
    if mse <= 1e-12:
        return 99.0
    return 10.0 * np.log10((255.0 ** 2) / mse)
