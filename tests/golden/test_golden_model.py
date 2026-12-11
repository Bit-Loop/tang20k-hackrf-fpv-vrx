"""Sanity tests for the Python golden RF & composite video reference model."""

import numpy as np
from tests.golden.fpv_rf_model import (
    apply_fpv_deemphasis,
    apply_fpv_preemphasis,
    build_60db_dynamic_profile,
    decode_tmds_10b,
    generate_composite_video,
    golden_fm_demod,
    modulate_wideband_fm_iq,
)


def test_preemphasis_deemphasis_identity():
    rng = np.random.default_rng(7)
    x = rng.uniform(-1.0, 1.0, size=2048)
    y = apply_fpv_deemphasis(apply_fpv_preemphasis(x))
    assert np.max(np.abs(x[16:] - y[16:])) < 1e-10


def test_ntsc_pal_composite_and_fm_loop():
    for std in ("NTSC", "PAL"):
        comp, img, meta = generate_composite_video(std, num_lines=24)
        assert img.shape[1] == 720
        assert np.min(comp) == -0.40
        assert np.max(comp) > 0.95

        i8, q8 = modulate_wideband_fm_iq(
            comp,
            dc_spike=16.0 - 12.0j,
            snr_db=25.0,
            multipath_delay_samples=3,
            multipath_gain=0.15 * np.exp(1j * 0.9),
        )
        assert i8.dtype == np.int8 and q8.dtype == np.int8
        assert len(i8) == 2 * len(comp)

        demod = golden_fm_demod(i8, q8)
        lags = range(-20, 21)
        corrs = [
            np.corrcoef(comp[4000 : len(comp) - 50], demod[4000 + L : len(comp) - 50 + L])[0, 1]
            for L in lags
        ]
        assert max(corrs) > 0.99


def test_60db_power_profile_and_tmds_ctrl():
    prof = build_60db_dynamic_profile(1000)
    assert np.min(prof) <= -55.0
    assert np.max(prof) >= 0.0
    is_ctrl, val = decode_tmds_10b(0b1101010100)
    assert is_ctrl and val == 0
    is_ctrl, val = decode_tmds_10b(0b1010101011)
    assert is_ctrl and val == 3
