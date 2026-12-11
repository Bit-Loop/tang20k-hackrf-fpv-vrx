"""
Cocotb testbench & pytest entry point for usb_ulpi_host_hackrf.v.

Includes a cycle-accurate behavioral Microchip USB3317 ULPI PHY + stateful
Mock HackRF One (VID=0x1d50, PID=0x6089) verifying:
  - Active-low ULPI PHY reset and OTG_CTRL DpPulldown/DmPulldown host enable
  - USB 2.0 High-Speed Reset + Device Chirp-K / Host Chirp K-J handshake
  - Final FUNC_CTRL HS normal mode (XcvrSelect=00, TermSelect=0, OpMode=00)
  - 125 us microframe SOF token generation (7,500 cycles @ 60 MHz)
  - Exact EP0 enumeration + libhackrf vendor transfers with NAK/NYET retries:
      * SET_ADDRESS(1), SET_CONFIGURATION(1)
      * SAMPLE_RATE_SET (20 MSPS, bRequest=6, 0x40)
      * BASEBAND_FILTER_BANDWIDTH_SET (15 MHz, bRequest=7, 0x40)
      * AMP_ENABLE (bRequest=17, 0x40, wValue=0)
      * SET_LNA_GAIN (bRequest=19, bmRequestType=0xC0 Control-IN!)
      * SET_VGA_GAIN (bRequest=20, bmRequestType=0xC0 Control-IN!)
      * SET_FREQ (bRequest=16, 0x40, -2.5 MHz LO offset!)
      * SET_TRANSCEIVER_MODE (bRequest=1, 0x40, wValue=1 RX)
  - Continuous 512-byte EP1 IN bulk streaming of signed int8 IQ samples
  - Glitch-free mid-stream EP0 AGC gain updates, channel re-tune, and amp toggle
"""

from __future__ import annotations

import struct
from collections import deque

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ReadOnly

from tests.cocotb.sim_helper import RTL_DIR, run_cocotb_test

# USB 4-bit PIDs (low nibble)
PID_OUT = 0x1
PID_IN = 0x9
PID_SOF = 0x5
PID_SETUP = 0xD
PID_DATA0 = 0x3
PID_DATA1 = 0xB
PID_ACK = 0x2
PID_NAK = 0xA
PID_STALL = 0xE
PID_NYET = 0x6

# Full 8-bit USB PID bytes {~pid, pid}
def full_pid(pid4: int) -> int:
    p = pid4 & 0xF
    return ((~p & 0xF) << 4) | p


def usb_crc5(data11: int) -> int:
    """Standard USB 2.0 CRC5 over 11-bit token/SOF field (LSB first)."""
    crc = 0x1F
    for i in range(11):
        bit = (data11 >> i) & 1
        top = (crc >> 4) & 1
        crc = ((crc << 1) & 0x1F)
        if bit ^ top:
            crc ^= 0x05
    # Complement and bit-reverse for wire order in token[15:11]
    inv = (~crc) & 0x1F
    rev = 0
    for i in range(5):
        rev = (rev << 1) | ((inv >> i) & 1)
    return rev


def usb_crc16(payload: bytes) -> int:
    """Standard USB 2.0 CRC16 over payload bytes (LSB first), returned as uint16 LE."""
    crc = 0xFFFF
    for b in payload:
        for i in range(8):
            bit = (b >> i) & 1
            top = (crc >> 15) & 1
            crc = ((crc << 1) & 0xFFFF)
            if bit ^ top:
                crc ^= 0x8005
    inv = (~crc) & 0xFFFF
    rev = 0
    for i in range(16):
        rev = (rev << 1) | ((inv >> i) & 1)
    return rev


class BehavioralUSB3317HackRF:
    """Cycle-accurate USB3317 ULPI PHY + Stateful Mock HackRF One."""

    def __init__(self, dut):
        self.dut = dut
        self.cycle = 0

        # ULPI registers
        self.regs: dict[int, int] = {0x04: 0x41, 0x0A: 0x00}
        self.reg_writes: list[tuple[int, int, int]] = []  # (cycle, addr, val)

        # USB HS chirp tracking
        self.reset_seen = False
        self.phy_state = "WAIT_RESET"
        self.state_timer = 0
        self.linestate = 0  # 0=SE0, 1=J, 2=K
        self.host_chirp_bytes = 0
        self.hs_active = False

        # USB packet logs
        self.sof_cycles: list[int] = []
        self.sof_frames: list[int] = []
        self.control_transfers: list[dict] = []

        # Stateful Mock HackRF state
        self.dev_addr = 0
        self.configured = False
        self.sample_rate_hz = 0
        self.filter_bw_hz = 0
        self.amp_enable = 0
        self.lna_gain_db = -1
        self.vga_gain_db = -1
        self.lo_freq_mhz = 0
        self.lo_freq_hz_rem = 0
        self.transceiver_mode = 0

        # Active USB transaction state
        self.last_token: tuple[int, int, int] | None = None  # (pid4, addr, endp)
        self.ep0_setup: dict | None = None
        self.ep0_data_buf = bytearray()
        self.ep0_nak_inject = 2  # Inject NAKs on first 2 EP0 data/status polls
        self.ep0_nyet_inject = 1  # Inject NYET once on Control-OUT
        self.ep1_nak_countdown = 1  # Periodically inject EP1 NAK
        self.ep1_toggle = 0
        self.ep1_pkt_idx = 0
        self.expected_iq_pairs: list[tuple[int, int]] = []

        # ULPI RX queue (PHY -> Link): entries are ("RXCMD", byte) or ("DATA", byte) or ("END", byte)
        self.rx_queue: deque[tuple[str, int]] = deque()
        self.tx_active = False
        self.tx_cmd_ack = False
        self.tx_is_regw = False
        self.tx_reg_addr = 0
        self.tx_pid4 = 0
        self.tx_bytes = bytearray()

        # Device descriptor for HackRF One (VID=0x1d50, PID=0x6089)
        self.dev_desc = bytes([
            0x12, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40,
            0x50, 0x1D,  # idVendor = 0x1d50 (OpenMoko / Great Scott Gadgets)
            0x89, 0x60,  # idProduct = 0x6089 (HackRF One)
            0x00, 0x01, 0x01, 0x02, 0x03, 0x01,
        ])

    def _queue_rxcmd(self, linestate: int, rx_event: int = 0) -> None:
        vbus = 0x3 if (self.regs.get(0x0A, 0) & 0x20) else 0x0
        rxcmd = ((rx_event & 0x3) << 4) | (vbus << 2) | (linestate & 0x3)
        self.rx_queue.append(("RXCMD", rxcmd))

    def _queue_usb_packet(self, pid4: int, payload: bytes = b"") -> None:
        vbus = 0x3
        rxcmd_active = (0x1 << 4) | (vbus << 2) | (self.linestate & 0x3)
        rxcmd_idle = (0x0 << 4) | (vbus << 2) | (self.linestate & 0x3)
        self.rx_queue.append(("RXCMD", rxcmd_active))
        self.rx_queue.append(("DATA", full_pid(pid4)))
        if pid4 in (PID_DATA0, PID_DATA1):
            for b in payload:
                self.rx_queue.append(("DATA", b))
            crc = usb_crc16(payload)
            self.rx_queue.append(("DATA", crc & 0xFF))
            self.rx_queue.append(("DATA", (crc >> 8) & 0xFF))
        self.rx_queue.append(("RXCMD", rxcmd_idle))

    def _finish_ep0_transfer(self, data_out: bytes = b"") -> None:
        assert self.ep0_setup is not None
        s = self.ep0_setup
        rec = dict(s)
        rec["data_out"] = bytes(data_out)
        self.control_transfers.append(rec)

        bm = s["bmRequestType"]
        breq = s["bRequest"]
        wval = s["wValue"]
        widx = s["wIndex"]

        if bm == 0x00 and breq == 5:  # SET_ADDRESS
            self.dev_addr = wval & 0x7F
        elif bm == 0x00 and breq == 9:  # SET_CONFIGURATION
            self.configured = (wval == 1)
        elif bm == 0x40 and breq == 6:  # SAMPLE_RATE_SET
            assert len(data_out) == 8
            freq_hz, div = struct.unpack("<II", data_out)
            self.sample_rate_hz = freq_hz // max(1, div)
        elif bm == 0x40 and breq == 7:  # BASEBAND_FILTER_BANDWIDTH_SET
            self.filter_bw_hz = (widx << 16) | wval
        elif bm == 0x40 and breq == 17:  # AMP_ENABLE
            self.amp_enable = wval
        elif bm == 0xC0 and breq == 19:  # SET_LNA_GAIN (Control-IN!)
            self.lna_gain_db = widx
        elif bm == 0xC0 and breq == 20:  # SET_VGA_GAIN (Control-IN!)
            self.vga_gain_db = widx
        elif bm == 0x40 and breq == 16:  # SET_FREQ
            assert len(data_out) == 8
            self.lo_freq_mhz, self.lo_freq_hz_rem = struct.unpack("<II", data_out)
        elif bm == 0x40 and breq == 1:  # SET_TRANSCEIVER_MODE
            self.transceiver_mode = wval

    def _handle_host_packet(self, pid4: int, data: bytes) -> None:
        if pid4 == 0x0:
            # NOPID transmit during HS Chirp K/J
            self.host_chirp_bytes += len(data)
            return

        if pid4 == PID_SOF:
            assert len(data) == 2, f"SOF must be 2 bytes, got {len(data)}"
            word = data[0] | (data[1] << 8)
            frame11 = word & 0x7FF
            crc5_rx = (word >> 11) & 0x1F
            assert crc5_rx == usb_crc5(frame11), f"Bad SOF CRC5: got {crc5_rx:#x} exp {usb_crc5(frame11):#x}"
            self.sof_cycles.append(self.cycle)
            self.sof_frames.append(frame11)
            return

        if pid4 in (PID_SETUP, PID_OUT, PID_IN):
            assert len(data) == 2, f"Token must be 2 bytes, got {len(data)}"
            word = data[0] | (data[1] << 8)
            field11 = word & 0x7FF
            crc5_rx = (word >> 11) & 0x1F
            assert crc5_rx == usb_crc5(field11), f"Bad Token CRC5: got {crc5_rx:#x} exp {usb_crc5(field11):#x}"
            addr = field11 & 0x7F
            endp = (field11 >> 7) & 0xF
            self.last_token = (pid4, addr, endp)

            if addr != self.dev_addr:
                return

            if pid4 == PID_IN and endp == 0:
                assert self.ep0_setup is not None
                if self.ep0_nak_inject > 0:
                    self.ep0_nak_inject -= 1
                    self._queue_usb_packet(PID_NAK)
                    return
                bm = self.ep0_setup["bmRequestType"]
                breq = self.ep0_setup["bRequest"]
                wlen = self.ep0_setup["wLength"]
                if (bm & 0x80) and wlen > 0 and not self.ep0_setup.get("in_data_sent"):
                    # Control-IN DATA stage
                    if bm == 0x80 and breq == 6:
                        payload = self.dev_desc[:wlen]
                    elif bm == 0xC0 and breq in (19, 20):
                        payload = bytes([0x01])
                    else:
                        payload = bytes([0x00] * wlen)
                    self.ep0_setup["in_data_sent"] = True
                    self._queue_usb_packet(PID_DATA1, payload)
                else:
                    # Control-OUT STATUS stage (0-byte DATA1)
                    self._queue_usb_packet(PID_DATA1, b"")
                    self._finish_ep0_transfer(bytes(self.ep0_data_buf))
            elif pid4 == PID_IN and endp == 1:
                assert self.transceiver_mode == 1, "EP1 IN polled while HackRF not in RX mode!"
                if self.ep1_nak_countdown == 0:
                    self.ep1_nak_countdown = 3
                    self._queue_usb_packet(PID_NAK)
                    return
                self.ep1_nak_countdown -= 1
                # Build deterministic 512-byte (256 signed IQ pair) bulk packet
                pkt = bytearray(512)
                base = (self.ep1_pkt_idx * 37) & 0xFF
                for j in range(256):
                    iv = ((base + j * 3) & 0xFF) - 128
                    qv = ((base + 0x55 - j * 5) & 0xFF) - 128
                    pkt[2 * j] = iv & 0xFF
                    pkt[2 * j + 1] = qv & 0xFF
                    self.expected_iq_pairs.append((iv, qv))
                pid_d = PID_DATA1 if self.ep1_toggle else PID_DATA0
                self._queue_usb_packet(pid_d, bytes(pkt))
                self.ep1_pkt_idx += 1
            return

        if pid4 in (PID_DATA0, PID_DATA1):
            assert len(data) >= 2, "DATA packet missing CRC16"
            payload = data[:-2]
            crc_rx = data[-2] | (data[-1] << 8)
            crc_exp = usb_crc16(payload)
            assert crc_rx == crc_exp, f"Bad DATA CRC16: got {crc_rx:#06x} exp {crc_exp:#06x}"
            assert self.last_token is not None
            tok_pid, addr, endp = self.last_token
            if addr != self.dev_addr:
                return
            if tok_pid == PID_SETUP and endp == 0:
                assert pid4 == PID_DATA0, "SETUP data stage MUST use DATA0"
                assert len(payload) == 8, f"SETUP packet must be 8 bytes, got {len(payload)}"
                bm, breq, wval, widx, wlen = struct.unpack("<BBHHH", payload)
                self.ep0_setup = {
                    "bmRequestType": bm,
                    "bRequest": breq,
                    "wValue": wval,
                    "wIndex": widx,
                    "wLength": wlen,
                    "in_data_sent": False,
                }
                self.ep0_data_buf = bytearray()
                self._queue_usb_packet(PID_ACK)
            elif tok_pid == PID_OUT and endp == 0:
                assert self.ep0_setup is not None
                if len(payload) > 0:
                    if self.ep0_nyet_inject > 0:
                        self.ep0_nyet_inject -= 1
                        self._queue_usb_packet(PID_NYET)
                        return
                    self.ep0_data_buf.extend(payload)
                    self._queue_usb_packet(PID_ACK)
                else:
                    # Control-IN STATUS stage (0-byte OUT DATA1)
                    assert pid4 == PID_DATA1, "Control-IN STATUS stage MUST use DATA1"
                    self._queue_usb_packet(PID_ACK)
                    self._finish_ep0_transfer(b"")
            return

        if pid4 == PID_ACK:
            if self.last_token and self.last_token[0] == PID_IN and self.last_token[2] == 1:
                self.ep1_toggle ^= 1

    async def run(self) -> None:
        """Main 60 MHz ULPI PHY coroutine."""
        self.dut.ulpi_dir.value = 0
        self.dut.ulpi_nxt.value = 0
        self.dut.ulpi_data_i.value = 0

        dir_cur = 0
        turnaround_in = False
        turnaround_out = False

        while True:
            await RisingEdge(self.dut.ulpi_clk)
            self.cycle += 1

            # Check PHY active-low reset pin
            if not self.dut.ulpi_rst.value.is_resolvable:
                continue
            rst_pin = int(self.dut.ulpi_rst.value)
            if rst_pin == 0:
                self.reset_seen = True
                self.phy_state = "IN_RESET"
                self.dut.ulpi_dir.value = 1
                self.dut.ulpi_nxt.value = 0
                self.dut.ulpi_data_i.value = 0
                dir_cur = 1
                self.tx_active = False
                self.tx_cmd_ack = False
                continue

            if self.phy_state == "IN_RESET":
                self.phy_state = "IDLE_WAIT_OTG"
                self.dut.ulpi_dir.value = 0
                self.dut.ulpi_nxt.value = 0
                dir_cur = 0
                turnaround_out = True
                continue

            # Progress HS attach & chirp state machine
            if self.phy_state == "WAIT_ATTACH":
                self.state_timer += 1
                if self.state_timer == 20:
                    self.linestate = 1  # J-state (FS/HS pullup on D+)
                    self._queue_rxcmd(self.linestate)
                    self.phy_state = "ATTACHED_WAIT_SE0"
            elif self.phy_state == "DEVICE_CHIRP_K":
                self.state_timer += 1
                if self.state_timer == 10:
                    self.linestate = 2  # Device Chirp K
                    self._queue_rxcmd(self.linestate)
                elif self.state_timer == 110:
                    self.linestate = 0  # End Device Chirp K (SE0)
                    self._queue_rxcmd(self.linestate)
                    self.phy_state = "WAIT_HOST_CHIRP"

            # Handle Link->PHY TX sampling on current posedge (when dir_cur == 0)
            stp = int(self.dut.ulpi_stp.value)
            oe = int(self.dut.ulpi_data_oe.value)
            txd = int(self.dut.ulpi_data_o.value)

            next_dir = dir_cur
            next_nxt = 0
            next_data = 0

            if turnaround_out:
                turnaround_out = False
                next_dir = 0
                next_nxt = 0
            elif dir_cur == 0:
                if not self.tx_active:
                    if oe and (txd != 0x00) and not stp:
                        cmd_code = (txd >> 6) & 0x3
                        if cmd_code == 2:
                            # Register write: 10_xxxxxx
                            self.tx_active = True
                            self.tx_cmd_ack = True
                            self.tx_is_regw = True
                            self.tx_reg_addr = txd & 0x3F
                            self.tx_bytes = bytearray()
                            next_nxt = 1
                        elif cmd_code == 1:
                            # Transmit USB packet: 01_00_pppp
                            self.tx_active = True
                            self.tx_cmd_ack = True
                            self.tx_is_regw = False
                            self.tx_pid4 = txd & 0xF
                            self.tx_bytes = bytearray()
                            next_nxt = 1
                    elif len(self.rx_queue) > 0:
                        # Start PHY -> Link transfer (1 turnaround cycle first)
                        next_dir = 1
                        next_nxt = 0
                        turnaround_in = True
                elif self.tx_cmd_ack:
                    # Cycle where Link samples nxt=1 acknowledging TXCMD and presents byte 0 next
                    self.tx_cmd_ack = False
                    next_nxt = 1
                else:
                    if stp:
                        # End of TX transfer
                        if self.tx_is_regw:
                            assert len(self.tx_bytes) >= 1, "ULPI reg write missing value byte"
                            val = self.tx_bytes[0]
                            self.regs[self.tx_reg_addr] = val
                            self.reg_writes.append((self.cycle, self.tx_reg_addr, val))
                            # React to OTG_CTRL / FUNC_CTRL writes
                            if self.tx_reg_addr == 0x0A and (val & 0x06) == 0x06:
                                if self.phy_state == "IDLE_WAIT_OTG":
                                    self.phy_state = "WAIT_ATTACH"
                                    self.state_timer = 0
                            elif self.tx_reg_addr == 0x04:
                                xcvr = val & 0x3
                                term = (val >> 2) & 0x1
                                opmode = (val >> 3) & 0x3
                                if self.phy_state == "ATTACHED_WAIT_SE0" and xcvr == 0 and term == 0 and opmode == 2:
                                    self.phy_state = "DEVICE_CHIRP_K"
                                    self.state_timer = 0
                                elif self.phy_state == "WAIT_HOST_CHIRP" and xcvr == 0 and term == 0 and opmode == 0:
                                    self.hs_active = True
                                    self.phy_state = "HS_ACTIVE"
                        else:
                            self._handle_host_packet(self.tx_pid4, bytes(self.tx_bytes))
                        self.tx_active = False
                        next_nxt = 0
                    else:
                        # Accept data byte from Link
                        self.tx_bytes.append(txd)
                        next_nxt = 1
            else:
                # dir_cur == 1 (PHY owns bus)
                if turnaround_in:
                    turnaround_in = False
                if len(self.rx_queue) > 0:
                    kind, val = self.rx_queue.popleft()
                    next_dir = 1
                    next_nxt = 1 if kind == "DATA" else 0
                    next_data = val
                else:
                    next_dir = 0
                    next_nxt = 0
                    next_data = 0
                    turnaround_out = True

            dir_cur = next_dir
            self.dut.ulpi_dir.value = next_dir
            self.dut.ulpi_nxt.value = next_nxt
            self.dut.ulpi_data_i.value = next_data


@cocotb.test()
async def test_ulpi_hackrf_bringup_enum_stream_and_agc(dut):
    """Verify full USB3317 HS bringup, HackRF enumeration, EP1 IN streaming, and live EP0 AGC/tune."""
    cocotb.start_soon(Clock(dut.ulpi_clk, 16.666, unit="ns").start())
    phy = BehavioralUSB3317HackRF(dut)
    cocotb.start_soon(phy.run())

    # Initial control inputs: Raceband R1 = 5658 MHz, Amp OFF, LNA=24 dB, VGA=20 dB
    dut.rst_n.value = 0
    dut.ch_freq_mhz.value = 5658
    dut.tune_req.value = 0
    dut.amp_enable.value = 0
    dut.amp_req.value = 0
    dut.agc_lna_db.value = 24
    dut.agc_vga_db.value = 20
    dut.agc_req.value = 0

    for _ in range(10):
        await RisingEdge(dut.ulpi_clk)
    dut.rst_n.value = 1

    # Capture IQ output stream continuously
    captured_iq: list[tuple[int, int]] = []

    async def iq_monitor():
        while True:
            await RisingEdge(dut.ulpi_clk)
            await ReadOnly()
            if int(dut.iq_valid.value) == 1:
                iv = dut.iq_i.value.to_signed()
                qv = dut.iq_q.value.to_signed()
                captured_iq.append((iv, qv))

    cocotb.start_soon(iq_monitor())

    # Wait until HackRF enumeration completes, >= 4 EP1 IN bulk packets, and >= 3 SOF microframes (~250 us)
    for _ in range(45_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.rx_pkt_count.value) >= 4 and len(phy.sof_cycles) >= 3:
            break
    else:
        raise AssertionError(
            f"Timeout waiting for 4 EP1 IN packets: hs={int(dut.hs_connected.value)} "
            f"ready={int(dut.hackrf_ready.value)} pkts={int(dut.rx_pkt_count.value)} "
            f"phy_state={phy.phy_state} ep0_cnt={len(phy.control_transfers)}"
        )

    # 1. Verify ULPI PHY reset, OTG_CTRL pulldowns, HS Chirp, and final FUNC_CTRL
    assert phy.reset_seen, "USB3317 active-low ulpi_rst pulse was never asserted!"
    otg_writes = [v for _, a, v in phy.reg_writes if a == 0x0A]
    assert any((v & 0x06) == 0x06 for v in otg_writes), f"OTG_CTRL DpPulldown/DmPulldown not set: {otg_writes}"
    assert phy.host_chirp_bytes > 0, "Host HS Chirp K/J sequence was never transmitted!"
    assert phy.hs_active and int(dut.hs_connected.value) == 1, "USB 2.0 HS mode not established!"
    func_writes = [v for _, a, v in phy.reg_writes if a == 0x04]
    final_func = func_writes[-1]
    assert (final_func & 0x1F) == 0x00, (
        f"Final FUNC_CTRL must have XcvrSelect=00, TermSelect=0, OpMode=00; got {final_func:#04x}"
    )

    # 2. Verify microframe SOF timing (7,500 cycles @ 60 MHz = 125 us)
    assert len(phy.sof_cycles) >= 3, f"Expected >= 3 SOF microframes, got {len(phy.sof_cycles)}"
    for t0, t1 in zip(phy.sof_cycles, phy.sof_cycles[1:]):
        dt = t1 - t0
        assert 6800 <= dt <= 8400, f"SOF microframe interval out of bounds: {dt} cycles (expected ~7500)"

    # 3. Verify all HackRF EP0 setup transfers byte-for-byte
    assert phy.dev_addr == 1, f"Expected SET_ADDRESS(1), got addr={phy.dev_addr}"
    assert phy.configured, "SET_CONFIGURATION(1) was not executed"
    assert phy.sample_rate_hz == 20_000_000, f"Wrong sample rate: {phy.sample_rate_hz}"
    assert phy.filter_bw_hz == 15_000_000, f"Wrong filter bandwidth: {phy.filter_bw_hz}"
    assert phy.amp_enable == 0, f"RF amp must boot OFF (0), got {phy.amp_enable}"
    assert phy.lna_gain_db == 24, f"Initial LNA gain mismatch: {phy.lna_gain_db}"
    assert phy.vga_gain_db == 20, f"Initial VGA gain mismatch: {phy.vga_gain_db}"
    # CRITICAL: -2.5 MHz LO offset on 5658 MHz -> 5655.5 MHz
    assert phy.lo_freq_mhz == 5655 and phy.lo_freq_hz_rem == 500_000, (
        f"Expected -2.5 MHz LO offset (5655 MHz + 500000 Hz), got {phy.lo_freq_mhz} MHz + {phy.lo_freq_hz_rem} Hz"
    )
    assert phy.transceiver_mode == 1, f"HackRF transceiver mode must be RX (1), got {phy.transceiver_mode}"

    # Explicitly assert 0xC0 Control-IN on bRequest 19 (LNA) and 20 (VGA)
    lna_xfers = [x for x in phy.control_transfers if x["bRequest"] == 19]
    vga_xfers = [x for x in phy.control_transfers if x["bRequest"] == 20]
    assert len(lna_xfers) >= 1 and all(x["bmRequestType"] == 0xC0 and x["wLength"] == 1 for x in lna_xfers), (
        f"SET_LNA_GAIN must use bmRequestType=0xC0 Control-IN, wLength=1: {lna_xfers}"
    )
    assert len(vga_xfers) >= 1 and all(x["bmRequestType"] == 0xC0 and x["wLength"] == 1 for x in vga_xfers), (
        f"SET_VGA_GAIN must use bmRequestType=0xC0 Control-IN, wLength=1: {vga_xfers}"
    )

    # 4. Trigger mid-stream live AGC gain update (LNA=16, VGA=28) WITHOUT interrupting RX mode
    pkts_before = int(dut.rx_pkt_count.value)
    dut.agc_lna_db.value = 16
    dut.agc_vga_db.value = 28
    dut.agc_req.value = 1
    agc_acked = False
    for _ in range(10_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.agc_ack.value) == 1:
            agc_acked = True
            dut.agc_req.value = 0
            break
    assert agc_acked, "Mid-stream EP0 AGC update never acknowledged!"
    assert phy.lna_gain_db == 16 and phy.vga_gain_db == 28, (
        f"Mid-stream AGC update failed: LNA={phy.lna_gain_db}, VGA={phy.vga_gain_db}"
    )
    assert phy.transceiver_mode == 1, "Mid-stream AGC update disturbed HackRF RX mode!"

    # 5. Trigger mid-stream channel re-tune (R4 = 5769 MHz -> LO = 5766.5 MHz) & Amp ON
    dut.ch_freq_mhz.value = 5769
    dut.tune_req.value = 1
    tune_acked = False
    for _ in range(10_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.tune_ack.value) == 1:
            tune_acked = True
            dut.tune_req.value = 0
            break
    assert tune_acked, "Mid-stream channel re-tune never acknowledged!"
    assert phy.lo_freq_mhz == 5766 and phy.lo_freq_hz_rem == 500_000, (
        f"Re-tune -2.5 MHz LO offset failed: {phy.lo_freq_mhz} MHz + {phy.lo_freq_hz_rem} Hz"
    )

    dut.amp_enable.value = 1
    dut.amp_req.value = 1
    amp_acked = False
    for _ in range(10_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.amp_ack.value) == 1:
            amp_acked = True
            dut.amp_req.value = 0
            break
    assert amp_acked and phy.amp_enable == 1, "Mid-stream AMP_ENABLE toggle failed!"

    # 6. Verify streaming continues cleanly and every single IQ byte matches bit-for-bit!
    for _ in range(15_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.rx_pkt_count.value) >= pkts_before + 3:
            break
    assert int(dut.rx_pkt_count.value) >= pkts_before + 3, "EP1 IN streaming stalled after mid-stream EP0 updates!"

    n_pairs = len(captured_iq)
    assert n_pairs >= 7 * 256, f"Expected >= {7*256} IQ pairs, captured {n_pairs}"
    assert captured_iq == phy.expected_iq_pairs[:n_pairs], (
        "Captured signed int8 (I, Q) stream did not match HackRF bulk payload bit-for-bit!"
    )


def test_ulpi_hackrf_host():
    run_cocotb_test(
        sources=[RTL_DIR / "usb" / "usb_ulpi_host_hackrf.v"],
        toplevel="usb_ulpi_host_hackrf",
        test_module="tests.cocotb.test_ulpi_hackrf_host",
        build_name="ulpi_hackrf_host",
        parameters={
            "PHY_RST_CYCLES": 30,
            "RESET_HOLD_CYCLES": 140,
            "CHIRP_K_MIN_CYCLES": 40,
            "CHIRP_SYM_CYCLES": 12,
            "SOF_PERIOD_CYCLES": 7500,
        },
        sim="icarus",
    )
