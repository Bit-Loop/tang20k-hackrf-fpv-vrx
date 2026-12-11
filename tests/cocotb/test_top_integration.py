"""
Top-level integration cocotb testbench & pytest entry point for tang20k_fpv_vrx_top.v.

Verifies the complete Tang Primer 20K Dock FPGA top-level with:
  - 27 MHz crystal -> Gowin rPLL (135 MHz) + CLKDIV(/5 -> 27 MHz) + differential TMDS
  - 60 MHz USB3317 ULPI bidirectional inout bus + HackRF enumeration & EP1 IN streaming
  - Dock user buttons S1..S4 (Channel Up/Down, Band Step, RF Amp Toggle) driving live
    EP0 SET_FREQ (-2.5 MHz LO offset) and AMP_ENABLE without dropping RX streaming
  - 6 onboard active-low status LEDs (led_n[5:0])
"""

from __future__ import annotations

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

from tests.cocotb.sim_helper import RTL_DIR, SIM_MODELS_DIR, run_cocotb_test
from tests.cocotb.test_ulpi_hackrf_host import BehavioralUSB3317HackRF


class BidirectionalULPIAdapter:
    """Adapts BehavioralUSB3317HackRF to top-level inout ulpi_data[7:0]."""

    def __init__(self, dut):
        self._dut = dut
        self._phy_data = 0
        self._dir = 0
        self._nxt = 0

    @property
    def ulpi_clk(self):
        return self._dut.ulpi_clk

    @property
    def ulpi_rst(self):
        return self._dut.ulpi_rst

    @property
    def ulpi_stp(self):
        return self._dut.ulpi_stp

    @property
    def ulpi_data_oe(self):
        return self._dut.ulpi_data_oe

    @property
    def ulpi_data_o(self):
        return self._dut.ulpi_data_o

    @property
    def ulpi_dir(self):
        return _DirProxy(self)

    @property
    def ulpi_nxt(self):
        return self._dut.ulpi_nxt

    @property
    def ulpi_data_i(self):
        return _DataProxy(self)

    def _apply_bus(self):
        self._dut.ulpi_dir.value = self._dir
        if self._dir:
            self._dut.ulpi_data.value = self._phy_data
        else:
            from cocotb.types import LogicArray
            self._dut.ulpi_data.value = LogicArray("ZZZZZZZZ")


class _DirProxy:
    def __init__(self, parent: BidirectionalULPIAdapter):
        self._p = parent

    @property
    def value(self):
        return self._p._dir

    @value.setter
    def value(self, v):
        self._p._dir = int(v)
        self._p._apply_bus()


class _DataProxy:
    def __init__(self, parent: BidirectionalULPIAdapter):
        self._p = parent

    @property
    def value(self):
        return self._p._phy_data

    @value.setter
    def value(self, v):
        self._p._phy_data = int(v)
        self._p._apply_bus()


@cocotb.test()
async def cocotb_top_boot_buttons_and_tmds(dut):
    """Full top-level Tang Primer 20K Dock bring-up (real USB3317 CLKOUT gating), buttons, LEDs & TMDS."""
    cocotb.start_soon(Clock(dut.clk_27m, 37.038, unit="ns").start())

    adapter = BidirectionalULPIAdapter(dut)
    # BehavioralUSB3317HackRF gates ulpi_clk OFF whenever ulpi_rst==0 (real USB3317 silicon behavior!)
    phy = BehavioralUSB3317HackRF(adapter, inject_stress=False)
    cocotb.start_soon(phy.run())

    # Active-low reset & buttons (all released = 1)
    dut.rst_n.value = 0
    dut.btn_n.value = 0xF
    for _ in range(10):
        await RisingEdge(dut.clk_27m)
    dut.rst_n.value = 1

    # Wait for clk_27m-timed ulpi_rst to release and USB3317 CLKOUT to start!
    for _ in range(200):
        await RisingEdge(dut.clk_27m)
        if dut.ulpi_rst.value.is_resolvable and int(dut.ulpi_rst.value) == 1:
            break
    else:
        raise AssertionError("SILICON DEADLOCK: top-level ulpi_rst never released while ulpi_clk was stopped!")

    # Wait for USB HS connect, HackRF enumeration, and streaming active (led_n[0..3] active-low -> 0)
    for _ in range(30_000):
        await RisingEdge(dut.ulpi_clk)
        if phy.transceiver_mode == 1 and phy.ep1_pkt_idx >= 2:
            break
    else:
        raise AssertionError(
            f"Top-level failed to enumerate HackRF & stream IQ: phy_state={phy.phy_state} "
            f"mode={phy.transceiver_mode} pkts={phy.ep1_pkt_idx}"
        )

    # Check boot channel R1 = 5658 MHz -> LO = 5655.5 MHz, Amp OFF
    assert phy.lo_freq_mhz == 5655 and phy.lo_freq_hz_rem == 500_000
    assert phy.amp_enable == 0

    # Check active-low Dock LEDs: LED0 (PLL), LED1 (HS), LED2 (HackRF), LED3 (Stream) ON (0); LED5 (Amp) OFF (1)
    leds = int(dut.led_n.value)
    assert (leds & 0x0F) == 0x00, f"Expected LED0..3 active-low ON (0), got led_n={leds:06b}"
    assert ((leds >> 5) & 1) == 1, f"Expected LED5 (RF Amp) OFF (1) at boot, got led_n={leds:06b}"

    # Verify physical differential HDMI TMDS clock and data outputs are actively toggling and complementary
    tmds_clk_vals = set()
    for _ in range(60):
        await RisingEdge(dut.ulpi_clk)
        cp = int(dut.tmds_clk_p.value)
        cn = int(dut.tmds_clk_n.value)
        assert cp == (1 - cn), "tmds_clk_p/n not complementary!"
        dp = int(dut.tmds_d_p.value)
        dn = int(dut.tmds_d_n.value)
        assert (dp ^ dn) == 0x7, "tmds_d_p/n not complementary!"
        tmds_clk_vals.add(cp)
    assert len(tmds_clk_vals) == 2, "HDMI TMDS clock output is stuck (not toggling)!"

    async def press_button(bit_idx: int):
        dut.btn_n.value = 0xF & ~(1 << bit_idx)
        for _ in range(40):
            await RisingEdge(dut.ulpi_clk)
        dut.btn_n.value = 0xF
        for _ in range(40):
            await RisingEdge(dut.ulpi_clk)

    # Press S1 (btn_n[0] = Channel Up): R1 (5658) -> R2 (5695 MHz -> LO 5692.5 MHz)
    await press_button(0)
    for _ in range(8_000):
        await RisingEdge(dut.ulpi_clk)
        if phy.lo_freq_mhz == 5692:
            break
    assert phy.lo_freq_mhz == 5692 and phy.lo_freq_hz_rem == 500_000, (
        f"Button S1 (CH+) failed to tune R2 (5692.5 MHz LO): got {phy.lo_freq_mhz}.{phy.lo_freq_hz_rem}"
    )

    # Press S3 (btn_n[2] = Band Step): R2 -> F2 (Fatshark Ch2 = 5760 MHz -> LO 5757.5 MHz)
    await press_button(2)
    for _ in range(8_000):
        await RisingEdge(dut.ulpi_clk)
        if phy.lo_freq_mhz == 5757:
            break
    assert phy.lo_freq_mhz == 5757 and phy.lo_freq_hz_rem == 500_000, (
        f"Button S3 (Band+) failed to tune F2 (5757.5 MHz LO): got {phy.lo_freq_mhz}.{phy.lo_freq_hz_rem}"
    )

    # Press S4 (btn_n[3] = RF Amp Toggle): 0 -> 1 and LED5 turns ON (active-low 0)
    await press_button(3)
    for _ in range(8_000):
        await RisingEdge(dut.ulpi_clk)
        if phy.amp_enable == 1:
            break
    assert phy.amp_enable == 1, "Button S4 (Amp Toggle) failed to send AMP_ENABLE(1)!"
    assert ((int(dut.led_n.value) >> 5) & 1) == 0, "LED5 did not illuminate when RF Amp enabled!"
    assert phy.transceiver_mode == 1, "RX streaming mode dropped after button controls!"

    # Regression: Rapid back-to-back S1 (CH+) presses while first SET_FREQ is still in flight over EP0!
    # F2 (5760) -> press 1 -> F3 (5780) -> immediate press 2 -> F4 (5800 MHz -> LO 5797.5 MHz)
    await press_button(0)  # Starts SET_FREQ for F3 (takes hundreds of ulpi_clk cycles)
    await press_button(0)  # Immediately advances ch_sel to F4 while F3 transfer is STILL in flight!
    for _ in range(12_000):
        await RisingEdge(dut.ulpi_clk)
        if phy.lo_freq_mhz == 5797:
            break
    assert phy.lo_freq_mhz == 5797 and phy.lo_freq_hz_rem == 500_000, (
        f"DROPPED RAPID PRESS BUG: Rapid double-tap S1 (F2->F3->F4) desynced HackRF LO from OSD! "
        f"Expected 5797.5 MHz, got {phy.lo_freq_mhz}.{phy.lo_freq_hz_rem}"
    )

    # Regression: Rapid double-tap S4 (RF Amp Toggle: 1 -> 0 -> 1) while first AMP_ENABLE(0) is in flight!
    await press_button(3)  # Starts AMP_ENABLE(0)
    await press_button(3)  # Immediately toggles amp_enable back to 1 while AMP_ENABLE(0) is in flight!
    for _ in range(12_000):
        await RisingEdge(dut.ulpi_clk)
    assert phy.amp_enable == 1 and ((int(dut.led_n.value) >> 5) & 1) == 0, (
        f"DROPPED RAPID AMP BUG: Rapid double-tap S4 desynced HackRF amp_enable={phy.amp_enable} "
        f"from LED5={((int(dut.led_n.value) >> 5) & 1)}!"
    )
    assert phy.transceiver_mode == 1, "RX streaming mode dropped after rapid button controls!"


def test_top_integration():
    run_cocotb_test(
        sources=[
            SIM_MODELS_DIR / "gowin_sim_prims.v",
            RTL_DIR / "top" / "fpv_channel_lut.v",
            RTL_DIR / "usb" / "usb_ulpi_host_hackrf.v",
            RTL_DIR / "usb" / "async_iq_fifo.v",
            RTL_DIR / "agc" / "fpga_rf_agc.v",
            RTL_DIR / "agc" / "video_sync_agc.v",
            RTL_DIR / "dsp" / "cordic_atan2.v",
            RTL_DIR / "dsp" / "fm_video_demod.v",
            RTL_DIR / "video" / "sync_separator.v",
            RTL_DIR / "video" / "bsram_linedoubler.v",
            RTL_DIR / "video" / "osd_overlay.v",
            RTL_DIR / "video" / "tmds_encoder.v",
            RTL_DIR / "video" / "hdmi_tx_top.v",
            RTL_DIR / "top" / "tang20k_fpv_vrx_top.v",
        ],
        toplevel="tang20k_fpv_vrx_top",
        test_module="tests.cocotb.test_top_integration",
        build_name="top_integration",
        parameters={
            "PHY_RST_CYCLES": 30,
            "RESET_HOLD_CYCLES": 140,
            "CHIRP_K_MIN_CYCLES": 40,
            "CHIRP_SYM_CYCLES": 12,
            "CHIRP_SE0_CYCLES": 40,
            "SOF_PERIOD_CYCLES": 7500,
            "BTN_DEBOUNCE_CYCLES": 16,
        },
        sim="icarus",
    )
