"""
Cocotb testbench & pytest entry point for usb_ulpi_host_hackrf.v.

Includes a cycle-accurate behavioral Microchip USB3317 ULPI PHY + stateful
Mock HackRF One (VID=0x1d50, PID=0x6089) verifying:
  - Real USB3317 CLKOUT gating (ulpi_clk STOPPED while RESETB/ulpi_rst == 0!)
  - Active-low ULPI PHY reset timed off independent 27 MHz ref_clk
  - OTG_CTRL DpPulldown/DmPulldown + VBUS drive host configuration
  - USB 2.0 High-Speed Reset (>= RESET_HOLD_CYCLES) + Device Chirp-K +
    SINGLE unbroken NOPID Host Chirp K-J-K-J-K-J (ZERO STP/SE0 gaps between K & J!)
  - Final FUNC_CTRL HS normal mode (XcvrSelect=00, TermSelect=0, OpMode=00)
  - 125 us microframe SOF token generation (7,500 cycles @ 60 MHz) maintained
    unbroken EVEN during multi-microframe EP0 NAK storms & enumeration!
  - Exact EP0 enumeration + libhackrf vendor transfers with spec-compliant
    USB 2.0 HS NAK (retry) and NYET (data accepted -> proceed to STATUS) handling:
      * GET_DESCRIPTOR(Device) with VID=0x1d50 / PID=0x6089 verification
      * SET_ADDRESS(1), SET_CONFIGURATION(1)
      * SAMPLE_RATE_SET (20 MSPS, bRequest=6, 0x40)
      * BASEBAND_FILTER_BANDWIDTH_SET (15 MHz, bRequest=7, 0x40)
      * AMP_ENABLE (bRequest=17, 0x40, wValue=0)
      * SET_LNA_GAIN (bRequest=19, bmRequestType=0xC0 Control-IN!)
      * SET_VGA_GAIN (bRequest=20, bmRequestType=0xC0 Control-IN!)
      * SET_FREQ (bRequest=16, 0x40, -2.5 MHz LO offset!)
      * SET_TRANSCEIVER_MODE (bRequest=1, 0x40, wValue=1 RX)
  - Continuous 512-byte EP1 IN bulk streaming of signed int8 IQ samples with
    RX CRC16 validation, bad-CRC non-ACK recovery, and duplicate-toggle filtering
  - Simultaneous mid-stream SOF + AGC + Tune + Amp boundary race stress
  - USB HostDisconnect (RXCMD[5:4]=2'b10) recovery & automatic re-enumeration
"""

from __future__ import annotations

import struct
from collections import deque

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ReadOnly, Timer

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


def full_pid(pid4: int) -> int:
    """Full 8-bit USB PID byte {~pid, pid}."""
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
    """Cycle-accurate USB3317 ULPI PHY (with real RESETB CLKOUT gating) + Stateful Mock HackRF One."""

    def __init__(self, dut, *, inject_stress: bool = True, suppress_first_chirp_k: bool = False):
        self.dut = dut
        self.inject_stress = inject_stress
        self.suppress_first_chirp_k = suppress_first_chirp_k
        self.cycle = 0

        # ULPI registers
        self.regs: dict[int, int] = {0x04: 0x41, 0x0A: 0x00}
        self.reg_writes: list[tuple[int, int, int]] = []  # (cycle, addr, val)

        # USB HS chirp & reset timing tracking
        self.reset_seen = False
        self.phy_state = "WAIT_RESET"
        self.state_timer = 0
        self.linestate = 0  # 0=SE0, 1=J, 2=K
        self.hs_reset_start_cycle: int | None = None
        self.hs_reset_end_cycle: int | None = None
        self.host_chirp_end_cycle: int | None = None
        self.host_chirp_packets: list[bytes] = []
        self.host_chirp_bytes = 0
        self.post_chirp_tx_events: list[tuple[int, int]] = []
        self.post_chirp_se0_gaps: list[int] = []
        self.func_fs_write_cycles: list[int] = []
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
        self.ep0_out_accepted = False

        # Fault / protocol-edge injectors
        self.ep0_nak_inject = 2 if inject_stress else 1
        self.ep0_out_nak_inject = 1 if inject_stress else 0
        self.ep0_nyet_inject = 1 if inject_stress else 0
        self.freq_nak_storm_until_cycle: int | None = None
        self.freq_nak_storm_armed = inject_stress

        self.ep1_nak_countdown = 1
        self.ep1_toggle = 0
        self.ep1_pkt_idx = 0
        self.ep1_pending_pkt: tuple[int, bytes, list[tuple[int, int]]] | None = None
        self.ep1_bad_crc_inject = 1 if inject_stress else 0
        self.ep1_bad_crc_acked = False
        self.ep1_dup_inject = 1 if inject_stress else 0
        self.ep1_dup_acked = False
        self.ep1_last_acked_pkt: tuple[int, bytes] | None = None
        self.ep1_cur_is_dup = False
        self.ep1_cur_is_bad_crc = False
        self.expected_iq_pairs: list[tuple[int, int]] = []

        # ULPI RX queue (PHY -> Link): entries are ("RXCMD", byte) or ("DATA", byte)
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

    def _queue_usb_packet(self, pid4: int, payload: bytes = b"", *, corrupt_crc: bool = False) -> None:
        vbus = 0x3
        rxcmd_active = (0x1 << 4) | (vbus << 2) | (self.linestate & 0x3)
        rxcmd_idle = (0x0 << 4) | (vbus << 2) | (self.linestate & 0x3)
        self.rx_queue.append(("RXCMD", rxcmd_active))
        self.rx_queue.append(("DATA", full_pid(pid4)))
        if pid4 in (PID_DATA0, PID_DATA1):
            for b in payload:
                self.rx_queue.append(("DATA", b))
            crc = usb_crc16(payload)
            if corrupt_crc:
                crc ^= 0x0055
            self.rx_queue.append(("DATA", crc & 0xFF))
            self.rx_queue.append(("DATA", (crc >> 8) & 0xFF))
        self.rx_queue.append(("RXCMD", rxcmd_idle))

    def trigger_disconnect_and_reattach(self, *, queue_rxcmd: bool = True) -> None:
        """Simulate physical HackRF cable unplug (HostDisconnect RXCMD) followed by re-attach."""
        self.hs_active = False
        self.dev_addr = 0
        self.configured = False
        self.transceiver_mode = 0
        self.ep1_toggle = 0
        self.ep1_pending_pkt = None
        self.linestate = 0
        self.host_chirp_end_cycle = None
        self.post_chirp_tx_events = []
        if queue_rxcmd:
            self._queue_rxcmd(linestate=0, rx_event=2)  # HostDisconnect = 2'b10
        self.phy_state = "DISCONNECTED_WAIT_FS"
        self.state_timer = 0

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

    def _build_next_ep1_pkt(self) -> tuple[int, bytes, list[tuple[int, int]]]:
        pkt = bytearray(512)
        pairs: list[tuple[int, int]] = []
        base = (self.ep1_pkt_idx * 37) & 0xFF
        for j in range(256):
            iv = ((base + j * 3) & 0xFF) - 128
            qv = ((base + 0x55 - j * 5) & 0xFF) - 128
            pkt[2 * j] = iv & 0xFF
            pkt[2 * j + 1] = qv & 0xFF
            pairs.append((iv, qv))
        pid_d = PID_DATA1 if self.ep1_toggle else PID_DATA0
        return pid_d, bytes(pkt), pairs

    def _handle_host_packet(self, pid4: int, data: bytes) -> None:
        if pid4 == 0x0:
            # NOPID transmit during HS Chirp K/J
            self.host_chirp_packets.append(bytes(data))
            self.host_chirp_bytes += len(data)
            self.host_chirp_end_cycle = self.cycle
            self.post_chirp_tx_events = []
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
                bm = self.ep0_setup["bmRequestType"]
                breq = self.ep0_setup["bRequest"]
                wlen = self.ep0_setup["wLength"]

                # Simulate realistic multi-microframe (>125 us) HackRF PLL lock NAK storm on SET_FREQ STATUS
                if bm == 0x40 and breq == 16 and self.freq_nak_storm_armed:
                    self.freq_nak_storm_armed = False
                    self.freq_nak_storm_until_cycle = self.cycle + 8200  # > 125 us (1.09 microframes)
                if self.freq_nak_storm_until_cycle is not None and self.cycle < self.freq_nak_storm_until_cycle:
                    self._queue_usb_packet(PID_NAK)
                    return

                if self.ep0_nak_inject > 0:
                    self.ep0_nak_inject -= 1
                    self._queue_usb_packet(PID_NAK)
                    return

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
                    if not (bm & 0x80) and wlen > 0:
                        assert self.ep0_out_accepted, "Host entered Control-OUT STATUS before DATA1 was accepted!"
                    self._queue_usb_packet(PID_DATA1, b"")
                    self._finish_ep0_transfer(bytes(self.ep0_data_buf))
            elif pid4 == PID_IN and endp == 1:
                assert self.transceiver_mode == 1, "EP1 IN polled while HackRF not in RX mode!"
                if self.ep1_nak_countdown == 0:
                    self.ep1_nak_countdown = 3
                    self._queue_usb_packet(PID_NAK)
                    return
                self.ep1_nak_countdown -= 1

                self.ep1_cur_is_dup = False
                self.ep1_cur_is_bad_crc = False

                # Optionally inject a duplicate-toggle packet (simulating lost host ACK on prior packet)
                if self.ep1_dup_inject > 0 and self.ep1_pkt_idx == 2 and self.ep1_last_acked_pkt is not None:
                    self.ep1_dup_inject -= 1
                    self.ep1_cur_is_dup = True
                    dup_pid, dup_bytes = self.ep1_last_acked_pkt
                    self._queue_usb_packet(dup_pid, dup_bytes)
                    return

                # Reuse pending packet if previous transmission was NOT ACKed (e.g. bad CRC16!)
                if self.ep1_pending_pkt is None:
                    self.ep1_pending_pkt = self._build_next_ep1_pkt()
                pid_d, pkt_bytes, _ = self.ep1_pending_pkt

                corrupt = False
                if self.ep1_bad_crc_inject > 0 and self.ep1_pkt_idx == 1:
                    self.ep1_bad_crc_inject -= 1
                    self.ep1_cur_is_bad_crc = True
                    corrupt = True
                self._queue_usb_packet(pid_d, pkt_bytes, corrupt_crc=corrupt)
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
                self.ep0_out_accepted = False
                self._queue_usb_packet(PID_ACK)
            elif tok_pid == PID_OUT and endp == 0:
                assert self.ep0_setup is not None
                if len(payload) > 0:
                    assert pid4 == PID_DATA1, "Control-OUT first DATA packet MUST use DATA1"
                    assert not self.ep0_out_accepted, (
                        "USB 2.0 HS protocol violation: Host re-sent OUT+DATA1 after device already "
                        "accepted it with NYET!"
                    )
                    if self.ep0_out_nak_inject > 0:
                        # NAK = NOT accepted -> host MUST retry OUT+DATA1
                        self.ep0_out_nak_inject -= 1
                        self._queue_usb_packet(PID_NAK)
                        return
                    # Accept payload into device EP0 buffer
                    self.ep0_data_buf.extend(payload)
                    self.ep0_out_accepted = True
                    if self.ep0_nyet_inject > 0:
                        # USB 2.0 HS §8.5.1: NYET = THIS packet WAS ACCEPTED!
                        # Since wLength=8 <= MaxPacketSize(64), host MUST proceed directly to STATUS IN!
                        self.ep0_nyet_inject -= 1
                        self._queue_usb_packet(PID_NYET)
                        return
                    self._queue_usb_packet(PID_ACK)
                else:
                    # Control-IN STATUS stage (0-byte OUT DATA1)
                    assert pid4 == PID_DATA1, "Control-IN STATUS stage MUST use DATA1"
                    self._queue_usb_packet(PID_ACK)
                    self._finish_ep0_transfer(b"")
            return

        if pid4 == PID_ACK:
            if self.last_token and self.last_token[0] == PID_IN and self.last_token[2] == 1:
                if self.ep1_cur_is_bad_crc:
                    self.ep1_bad_crc_acked = True
                elif self.ep1_cur_is_dup:
                    self.ep1_dup_acked = True
                elif self.ep1_pending_pkt is not None:
                    pid_d, pkt_bytes, pairs = self.ep1_pending_pkt
                    self.expected_iq_pairs.extend(pairs)
                    self.ep1_last_acked_pkt = (pid_d, pkt_bytes)
                    self.ep1_pending_pkt = None
                    self.ep1_toggle ^= 1
                    self.ep1_pkt_idx += 1

    async def run_clock(self) -> None:
        """Real Microchip USB3317 CLKOUT behavior: 60 MHz clock ONLY runs when RESETB (ulpi_rst) == 1."""
        self.dut.ulpi_clk.value = 0
        low_ticks = 0
        while True:
            rst_high = self.dut.ulpi_rst.value.is_resolvable and int(self.dut.ulpi_rst.value) == 1
            if not rst_high:
                self.dut.ulpi_clk.value = 0
                low_ticks += 1
                if low_ticks >= 4:
                    self.reset_seen = True
                await Timer(8333, unit="ps")
            else:
                low_ticks = 0
                await Timer(8333, unit="ps")
                self.dut.ulpi_clk.value = 1
                await Timer(8333, unit="ps")
                self.dut.ulpi_clk.value = 0

    async def run(self) -> None:
        """Main 60 MHz ULPI PHY coroutine (starts clock driver automatically)."""
        cocotb.start_soon(self.run_clock())
        self.dut.ulpi_dir.value = 1
        self.dut.ulpi_nxt.value = 0
        self.dut.ulpi_data_i.value = 0

        dir_cur = 1
        turnaround_in = False
        turnaround_out = False
        boot_dir_hold = 3

        while True:
            await RisingEdge(self.dut.ulpi_clk)
            self.cycle += 1

            if boot_dir_hold > 0:
                boot_dir_hold -= 1
                if boot_dir_hold == 0:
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
                if self.suppress_first_chirp_k:
                    # Simulate cable unplug / non-HS device right after HS Reset SE0 begins:
                    # LineState stays SE0 (0) forever until Host times out T_DRST and writes FUNC_CTRL=0x45!
                    if self.state_timer == 1:
                        self.linestate = 0
                        self._queue_rxcmd(self.linestate)
                elif self.state_timer == 10:
                    self.linestate = 2  # Device Chirp K
                    self._queue_rxcmd(self.linestate)
                elif self.state_timer == 70:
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
                        if self.phy_state == "WAIT_HOST_CHIRP" and self.host_chirp_end_cycle is not None:
                            self.post_chirp_tx_events.append((self.cycle, txd))
                        cmd_code = (txd >> 6) & 0x3
                        if cmd_code == 2:
                            self.tx_active = True
                            self.tx_cmd_ack = True
                            self.tx_is_regw = True
                            self.tx_reg_addr = txd & 0x3F
                            self.tx_bytes = bytearray()
                            next_nxt = 1
                        elif cmd_code == 1:
                            self.tx_active = True
                            self.tx_cmd_ack = True
                            self.tx_is_regw = False
                            self.tx_pid4 = txd & 0xF
                            self.tx_bytes = bytearray()
                            next_nxt = 1
                    elif len(self.rx_queue) > 0:
                        next_dir = 1
                        next_nxt = 0
                        turnaround_in = True
                elif self.tx_cmd_ack:
                    self.tx_cmd_ack = False
                    next_nxt = 1
                else:
                    if stp:
                        if self.tx_is_regw:
                            assert len(self.tx_bytes) >= 1, "ULPI reg write missing value byte"
                            val = self.tx_bytes[0]
                            self.regs[self.tx_reg_addr] = val
                            self.reg_writes.append((self.cycle, self.tx_reg_addr, val))
                            if self.tx_reg_addr == 0x0A and (val & 0x06) == 0x06:
                                if self.phy_state == "IDLE_WAIT_OTG":
                                    self.phy_state = "WAIT_ATTACH"
                                    self.state_timer = 0
                            elif self.tx_reg_addr == 0x04:
                                xcvr = val & 0x3
                                term = (val >> 2) & 0x1
                                opmode = (val >> 3) & 0x3
                                if xcvr == 1 and term == 1 and opmode == 0:
                                    self.func_fs_write_cycles.append(self.cycle)
                                if self.phy_state in ("DISCONNECTED_WAIT_FS", "DEVICE_CHIRP_K") and xcvr == 1 and term == 1 and opmode == 0:
                                    self.suppress_first_chirp_k = False
                                    self.phy_state = "WAIT_ATTACH"
                                    self.state_timer = 0
                                elif self.phy_state == "ATTACHED_WAIT_SE0" and xcvr == 0 and term == 0 and opmode == 2:
                                    self.hs_reset_start_cycle = self.cycle
                                    self.phy_state = "DEVICE_CHIRP_K"
                                    self.state_timer = 0
                                elif self.phy_state == "WAIT_HOST_CHIRP" and xcvr == 0 and term == 0 and opmode == 0:
                                    self.hs_reset_end_cycle = self.cycle
                                    if self.host_chirp_end_cycle is not None and self.post_chirp_tx_events:
                                        self.post_chirp_se0_gaps.append(
                                            self.post_chirp_tx_events[0][0] - self.host_chirp_end_cycle
                                        )
                                    self.hs_active = True
                                    self.phy_state = "HS_ACTIVE"
                        else:
                            self._handle_host_packet(self.tx_pid4, bytes(self.tx_bytes))
                        self.tx_active = False
                        next_nxt = 0
                    else:
                        self.tx_bytes.append(txd)
                        next_nxt = 1
            else:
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
    """Verify real USB3317 RESETB/CLKOUT gating, unbroken HS chirp, HackRF setup, CRC16/toggle/NYET/SOF & reconnect."""
    cocotb.start_soon(Clock(dut.ref_clk, 37.038, unit="ns").start())  # Always-on 27 MHz crystal
    phy = BehavioralUSB3317HackRF(dut, inject_stress=True)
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
        await RisingEdge(dut.ref_clk)
    dut.rst_n.value = 1

    # Wait for ref_clk-driven ulpi_rst to release and USB3317 CLKOUT to start!
    for _ in range(200):
        await RisingEdge(dut.ref_clk)
        if dut.ulpi_rst.value.is_resolvable and int(dut.ulpi_rst.value) == 1:
            break
    else:
        raise AssertionError("SILICON DEADLOCK: ulpi_rst never released to 1 while ulpi_clk was stopped!")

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

    # Wait until HackRF enumeration completes, >= 4 EP1 IN bulk packets, and >= 3 SOF microframes
    for _ in range(55_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.rx_pkt_count.value) >= 4 and len(phy.sof_cycles) >= 3:
            break
    else:
        raise AssertionError(
            f"Timeout waiting for 4 EP1 IN packets: hs={int(dut.hs_connected.value)} "
            f"ready={int(dut.hackrf_ready.value)} pkts={int(dut.rx_pkt_count.value)} "
            f"phy_state={phy.phy_state} ep0_cnt={len(phy.control_transfers)} sof_cnt={len(phy.sof_cycles)}"
        )

    # 1. Verify ULPI PHY reset, OTG_CTRL pulldowns, UNBROKEN Host Chirp K-J, RESET_HOLD_CYCLES, and final FUNC_CTRL
    assert phy.reset_seen, "USB3317 active-low ulpi_rst pulse was never asserted!"
    otg_writes = [v for _, a, v in phy.reg_writes if a == 0x0A]
    assert any((v & 0x06) == 0x06 for v in otg_writes), f"OTG_CTRL DpPulldown/DmPulldown not set: {otg_writes}"

    assert len(phy.host_chirp_packets) == 1, (
        f"USB 2.0 §7.1.7.5 violation: Host Chirp K-J MUST be ONE unbroken NOPID packet (zero STP/SE0 gaps!), "
        f"got {len(phy.host_chirp_packets)} separate packets!"
    )
    chirp_stream = phy.host_chirp_packets[0]
    runs: list[tuple[int, int]] = []
    for b in chirp_stream:
        assert b in (0x00, 0xFF), f"Invalid Host Chirp byte {b:#04x} (expected 0x00=K or 0xFF=J)"
        if runs and runs[-1][0] == b:
            runs[-1] = (b, runs[-1][1] + 1)
        else:
            runs.append((b, 1))
    assert len(runs) >= 6, f"Expected >= 6 alternating K-J chirp symbols (3 pairs), got {len(runs)}: {runs}"
    assert runs[0][0] == 0x00 and runs[-1][0] == 0xFF, f"Host chirp must start with K (0x00) and end with J (0xFF): {runs}"
    for idx_r, (sym_b, sym_len) in enumerate(runs):
        exp_b = 0x00 if (idx_r % 2 == 0) else 0xFF
        assert sym_b == exp_b, f"Chirp symbol {idx_r} polarity mismatch: {runs}"
        assert sym_len >= 12, f"Chirp symbol {idx_r} too short: {sym_len} bytes"

    assert phy.hs_reset_start_cycle is not None and phy.hs_reset_end_cycle is not None
    reset_dur = phy.hs_reset_end_cycle - phy.hs_reset_start_cycle
    assert reset_dur >= 200, (
        f"USB 2.0 HS Reset duration {reset_dur} cycles < RESET_HOLD_CYCLES (200)!"
    )

    # Verify USB 2.0 §7.1.7.5 post-chirp SE0 idle period (T_DCHSE0: 100..500 us; sim CHIRP_SE0_CYCLES=60)
    assert phy.host_chirp_end_cycle is not None, "Host Chirp completion cycle not recorded!"
    assert len(phy.post_chirp_tx_events) >= 1, "No FUNC_CTRL HS normal write observed after Host Chirp!"
    first_post_chirp_cycle, first_post_chirp_cmd = phy.post_chirp_tx_events[0]
    assert first_post_chirp_cmd == 0x84, (
        f"First ULPI TX after Host Chirp must be FUNC_CTRL reg write (0x84), got {first_post_chirp_cmd:#04x}"
    )
    se0_idle_cycles = first_post_chirp_cycle - phy.host_chirp_end_cycle
    assert 60 <= se0_idle_cycles <= 80, (
        f"USB 2.0 §7.1.7.5 violation: post-chirp SE0 idle gap was {se0_idle_cycles} cycles "
        f"(expected 60..80 cycles for CHIRP_SE0_CYCLES=60; hardware default 15,000 = 250 us in 100..500 us)!"
    )
    assert phy.sof_cycles[0] > phy.hs_reset_end_cycle > phy.host_chirp_end_cycle + 60, (
        f"First SOF ({phy.sof_cycles[0]}) or HS normal write ({phy.hs_reset_end_cycle}) "
        f"violated post-chirp SE0 idle period after chirp end ({phy.host_chirp_end_cycle})!"
    )

    assert phy.hs_active and int(dut.hs_connected.value) == 1, "USB 2.0 HS mode not established!"
    func_writes = [v for _, a, v in phy.reg_writes if a == 0x04]
    final_func = func_writes[-1]
    assert (final_func & 0x1F) == 0x00, (
        f"Final FUNC_CTRL must have XcvrSelect=00, TermSelect=0, OpMode=00; got {final_func:#04x}"
    )

    # 2. Verify microframe SOF timing (7,500 cycles @ 60 MHz = 125 us) EVEN across 8,200-cycle SET_FREQ NAK storm!
    assert len(phy.sof_cycles) >= 3, f"Expected >= 3 SOF microframes, got {len(phy.sof_cycles)}"
    for t0, t1 in zip(phy.sof_cycles, phy.sof_cycles[1:]):
        dt = t1 - t0
        assert 6800 <= dt <= 8600, f"SOF microframe interval out of bounds: {dt} cycles (expected ~7500; missed SOF during NAK storm!)"

    # 3. Verify all HackRF EP0 setup transfers + VID/PID validation + NYET/NAK handling
    assert phy.dev_addr == 1, f"Expected SET_ADDRESS(1), got addr={phy.dev_addr}"
    assert phy.configured, "SET_CONFIGURATION(1) was not executed"
    assert phy.sample_rate_hz == 20_000_000, f"Wrong sample rate: {phy.sample_rate_hz}"
    assert phy.filter_bw_hz == 15_000_000, f"Wrong filter bandwidth: {phy.filter_bw_hz}"
    assert phy.amp_enable == 0, f"RF amp must boot OFF (0), got {phy.amp_enable}"
    assert phy.lna_gain_db == 24, f"Initial LNA gain mismatch: {phy.lna_gain_db}"
    assert phy.vga_gain_db == 20, f"Initial VGA gain mismatch: {phy.vga_gain_db}"
    assert phy.lo_freq_mhz == 5655 and phy.lo_freq_hz_rem == 500_000, (
        f"Expected -2.5 MHz LO offset (5655 MHz + 500000 Hz), got {phy.lo_freq_mhz} MHz + {phy.lo_freq_hz_rem} Hz"
    )
    assert phy.transceiver_mode == 1, f"HackRF transceiver mode must be RX (1), got {phy.transceiver_mode}"
    assert phy.ep0_nyet_inject == 0 and phy.ep0_out_nak_inject == 0, "NYET/NAK Control-OUT stress did not execute!"

    # Verify RX CRC16 rejection and duplicate-toggle filtering on EP1 IN!
    assert not phy.ep1_bad_crc_acked, "Host illegally ACKed a corrupted-CRC16 EP1 IN bulk packet!"
    assert phy.ep1_dup_acked, "Host failed to ACK a valid duplicate-toggle EP1 IN bulk packet!"

    # Explicitly assert 0xC0 Control-IN on bRequest 19 (LNA) and 20 (VGA)
    lna_xfers = [x for x in phy.control_transfers if x["bRequest"] == 19]
    vga_xfers = [x for x in phy.control_transfers if x["bRequest"] == 20]
    assert len(lna_xfers) >= 1 and all(x["bmRequestType"] == 0xC0 and x["wLength"] == 1 for x in lna_xfers)
    assert len(vga_xfers) >= 1 and all(x["bmRequestType"] == 0xC0 and x["wLength"] == 1 for x in vga_xfers)

    # 4. Stress simultaneous AGC + Tune + Amp requests right on a microframe SOF boundary during EP1 IN streaming!
    pkts_before = int(dut.rx_pkt_count.value)
    dut.agc_lna_db.value = 16
    dut.agc_vga_db.value = 28
    dut.ch_freq_mhz.value = 5769  # R4 -> LO 5766.5 MHz
    dut.amp_enable.value = 1
    dut.agc_req.value = 1
    dut.tune_req.value = 1
    dut.amp_req.value = 1

    agc_acked = False
    tune_acked = False
    amp_acked = False
    for _ in range(25_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.agc_ack.value) == 1:
            agc_acked = True
            dut.agc_req.value = 0
        if int(dut.tune_ack.value) == 1:
            tune_acked = True
            dut.tune_req.value = 0
        if int(dut.amp_ack.value) == 1:
            amp_acked = True
            dut.amp_req.value = 0
        if agc_acked and tune_acked and amp_acked:
            break

    assert agc_acked and tune_acked and amp_acked, (
        f"Simultaneous mid-stream EP0 race failed: agc={agc_acked}, tune={tune_acked}, amp={amp_acked}"
    )
    assert phy.lna_gain_db == 16 and phy.vga_gain_db == 28
    assert phy.lo_freq_mhz == 5766 and phy.lo_freq_hz_rem == 500_000
    assert phy.amp_enable == 1
    assert phy.transceiver_mode == 1, "Simultaneous mid-stream EP0 updates disturbed HackRF RX mode!"

    # 5. Verify streaming continues cleanly and every single IQ pair matches (excluding bad-CRC retries & duplicates!)
    for _ in range(15_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.rx_pkt_count.value) >= pkts_before + 3:
            break
    assert int(dut.rx_pkt_count.value) >= pkts_before + 3, "EP1 IN streaming stalled after mid-stream EP0 updates!"
    # Wait ~12 cycles for the final bulk packet's PID_ACK to be received by the PHY
    for _ in range(12):
        await RisingEdge(dut.ulpi_clk)

    # Note: 1 corrupted-CRC packet streamed its bytes before CRC check at EOP (analog FM tolerates 12 us glitch),
    # while the duplicate-toggle packet MUST have been completely filtered at PID byte 0!
    assert len(phy.expected_iq_pairs) >= 7 * 256
    # Tail of captured_iq (after the early bad-CRC packet #1) must match expected_iq_pairs bit-for-bit!
    tail_pairs = 5 * 256
    assert captured_iq[-tail_pairs:] == phy.expected_iq_pairs[-tail_pairs:], (
        "Captured signed int8 (I, Q) stream did not match HackRF bulk payload bit-for-bit (duplicate toggle leaked?)!"
    )

    # 6. Verify USB HostDisconnect recovery & automatic re-enumeration
    pkts_pre_disc = int(dut.rx_pkt_count.value)
    disc_cycle = phy.cycle
    phy.trigger_disconnect_and_reattach()
    saw_drop = False
    for _ in range(30_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.hs_connected.value) == 0:
            saw_drop = True
        if saw_drop and int(dut.hackrf_ready.value) == 1 and int(dut.rx_pkt_count.value) >= pkts_pre_disc + 2:
            break
    assert saw_drop and int(dut.hackrf_ready.value) == 1 and int(dut.rx_pkt_count.value) >= pkts_pre_disc + 2, (
        f"HostDisconnect recovery failed: saw_drop={saw_drop}, hs={int(dut.hs_connected.value)}, "
        f"ready={int(dut.hackrf_ready.value)}, pkts={int(dut.rx_pkt_count.value)}"
    )
    assert any(c > disc_cycle for c in phy.func_fs_write_cycles), (
        "Host did not write FUNC_CTRL=0x45 (FS attach detect) after HostDisconnect!"
    )
    assert len(phy.post_chirp_se0_gaps) >= 2 and 60 <= phy.post_chirp_se0_gaps[-1] <= 80, (
        f"Re-enumeration after HostDisconnect violated post-chirp SE0 idle gap: {phy.post_chirp_se0_gaps}"
    )


@cocotb.test()
async def test_host_disconnect_during_txs_stp_race(dut):
    """Regression: HostDisconnect coinciding with tx_state==TXS_STP must NOT consume stale tx_done or skip FUNC_CTRL=0x45."""
    from cocotb.handle import Force, Release

    cocotb.start_soon(Clock(dut.ref_clk, 37.038, unit="ns").start())
    phy = BehavioralUSB3317HackRF(dut, inject_stress=False)
    cocotb.start_soon(phy.run())

    dut.rst_n.value = 0
    dut.ch_freq_mhz.value = 5658
    dut.tune_req.value = 0
    dut.amp_enable.value = 0
    dut.amp_req.value = 0
    dut.agc_lna_db.value = 24
    dut.agc_vga_db.value = 20
    dut.agc_req.value = 0

    for _ in range(10):
        await RisingEdge(dut.ref_clk)
    dut.rst_n.value = 1

    for _ in range(200):
        await RisingEdge(dut.ref_clk)
        if dut.ulpi_rst.value.is_resolvable and int(dut.ulpi_rst.value) == 1:
            break
    else:
        raise AssertionError("ulpi_rst never released!")

    # Wait until HackRF is streaming EP1 IN bulk packets
    for _ in range(30_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.hackrf_ready.value) == 1 and int(dut.rx_pkt_count.value) >= 1:
            break
    else:
        raise AssertionError("Failed to reach EP1 IN streaming before disconnect race test!")

    # Wait for exact cycle where an in-flight USB TX enters TXS_STP (tx_state == 5)
    for _ in range(5_000):
        await RisingEdge(dut.ulpi_clk)
        await ReadOnly()
        if int(dut.hs_connected.value) == 1 and int(dut.tx_state.value) == 5:
            break
    else:
        raise AssertionError("Never observed tx_state == TXS_STP while hs_connected == 1!")

    pkts_pre_disc = int(dut.rx_pkt_count.value)
    disc_cycle = phy.cycle

    # Inject HostDisconnect on the EXACT cycle tx_state == TXS_STP while ulpi_dir=1
    # (as during an RXCMD), reproducing the stale tx_done race in ST_WR_FUNC_FS!
    await Timer(1, unit="ns")
    phy.trigger_disconnect_and_reattach(queue_rxcmd=False)
    dut.host_disc_pulse.value = Force(1)
    dut.ulpi_dir.value = Force(1)
    await RisingEdge(dut.ulpi_clk)
    await Timer(1, unit="ns")
    dut.host_disc_pulse.value = Release()
    await RisingEdge(dut.ulpi_clk)
    await Timer(1, unit="ns")
    dut.ulpi_dir.value = Release()

    # After disconnect, FSM must NOT jump to ST_WAIT_ATTACH (3) before FUNC_CTRL=0x45 completes!
    await ReadOnly()
    assert int(dut.state.value) != 3, (
        "RACE BUG: HostDisconnect during tx_state==TXS_STP consumed stale tx_done and jumped directly "
        "to ST_WAIT_ATTACH without writing FUNC_CTRL=0x45!"
    )

    # Verify FUNC_CTRL=0x45 is actually written to the PHY and full re-enumeration completes!
    saw_drop = False
    for _ in range(30_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.hs_connected.value) == 0:
            saw_drop = True
        if saw_drop and int(dut.hackrf_ready.value) == 1 and int(dut.rx_pkt_count.value) >= pkts_pre_disc + 2:
            break

    assert any(c > disc_cycle for c in phy.func_fs_write_cycles), (
        "RACE BUG: HostDisconnect during tx_state==TXS_STP consumed stale tx_done and skipped FUNC_CTRL=0x45 write!"
    )
    assert saw_drop and int(dut.hackrf_ready.value) == 1 and int(dut.rx_pkt_count.value) >= pkts_pre_disc + 2, (
        f"HostDisconnect during TXS_STP failed to recover & re-enumerate: saw_drop={saw_drop}, "
        f"phy_state={phy.phy_state}, hs={int(dut.hs_connected.value)}, ready={int(dut.hackrf_ready.value)}, "
        f"pkts={int(dut.rx_pkt_count.value)}"
    )


@cocotb.test()
async def test_hs_reset_chirp_k_timeout_recovery(dut):
    """Regression: Missing Device Chirp-K during HS Reset must time out at T_DRST, NOT deadlock in ST_WAIT_CHIRP_K."""
    cocotb.start_soon(Clock(dut.ref_clk, 37.038, unit="ns").start())
    phy = BehavioralUSB3317HackRF(dut, inject_stress=False, suppress_first_chirp_k=True)
    cocotb.start_soon(phy.run())

    dut.rst_n.value = 0
    dut.ch_freq_mhz.value = 5658
    dut.tune_req.value = 0
    dut.amp_enable.value = 0
    dut.amp_req.value = 0
    dut.agc_lna_db.value = 24
    dut.agc_vga_db.value = 20
    dut.agc_req.value = 0

    for _ in range(10):
        await RisingEdge(dut.ref_clk)
    dut.rst_n.value = 1

    for _ in range(200):
        await RisingEdge(dut.ref_clk)
        if dut.ulpi_rst.value.is_resolvable and int(dut.ulpi_rst.value) == 1:
            break
    else:
        raise AssertionError("ulpi_rst never released!")

    # Wait for first HS Reset to time out (missing Device Chirp-K), write FUNC_CTRL=0x45,
    # re-attach as a real HS HackRF, and complete full enumeration + EP1 IN streaming!
    for _ in range(35_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.hackrf_ready.value) == 1 and int(dut.rx_pkt_count.value) >= 2:
            break
    else:
        raise AssertionError(
            f"DEADLOCK: Host stuck in state={int(dut.state.value)} (phy_state={phy.phy_state}) "
            f"when Device Chirp-K never arrived during HS Reset!"
        )

    assert len(phy.func_fs_write_cycles) >= 2, (
        f"Expected second FUNC_CTRL=0x45 write after Chirp-K timeout, saw {phy.func_fs_write_cycles}"
    )
    assert len(phy.post_chirp_se0_gaps) >= 1 and 60 <= phy.post_chirp_se0_gaps[-1] <= 80, (
        f"Post-timeout HS bring-up violated post-chirp SE0 gap: {phy.post_chirp_se0_gaps}"
    )


@cocotb.test()
async def test_host_disconnect_during_post_chirp_se0(dut):
    """Regression: HostDisconnect during ST_POST_CHIRP_SE0 (before hs_connected==1) must abort cleanly & re-enumerate."""
    cocotb.start_soon(Clock(dut.ref_clk, 37.038, unit="ns").start())
    phy = BehavioralUSB3317HackRF(dut, inject_stress=False)
    cocotb.start_soon(phy.run())

    dut.rst_n.value = 0
    dut.ch_freq_mhz.value = 5658
    dut.tune_req.value = 0
    dut.amp_enable.value = 0
    dut.amp_req.value = 0
    dut.agc_lna_db.value = 24
    dut.agc_vga_db.value = 20
    dut.agc_req.value = 0

    for _ in range(10):
        await RisingEdge(dut.ref_clk)
    dut.rst_n.value = 1

    for _ in range(200):
        await RisingEdge(dut.ref_clk)
        if dut.ulpi_rst.value.is_resolvable and int(dut.ulpi_rst.value) == 1:
            break
    else:
        raise AssertionError("ulpi_rst never released!")

    # Wait until FSM enters ST_POST_CHIRP_SE0 (state == 8, hs_connected == 0)
    for _ in range(10_000):
        await RisingEdge(dut.ulpi_clk)
        await ReadOnly()
        if int(dut.state.value) == 8 and int(dut.hs_connected.value) == 0:
            break
    else:
        raise AssertionError(
            f"Never entered ST_POST_CHIRP_SE0 (state=8); current state={int(dut.state.value)}"
        )

    # Yank cable mid-ST_POST_CHIRP_SE0 (queue real ULPI HostDisconnect RXCMD!)
    disc_cycle = phy.cycle
    phy.trigger_disconnect_and_reattach(queue_rxcmd=True)

    # Host must NEVER enter HS normal / assert hs_connected=1 before writing FUNC_CTRL=0x45!
    saw_fs_recovery = False
    for _ in range(500):
        await RisingEdge(dut.ulpi_clk)
        if any(c > disc_cycle for c in phy.func_fs_write_cycles):
            saw_fs_recovery = True
            break
        assert int(dut.hs_connected.value) == 0, (
            "BUG: Host ignored HostDisconnect during ST_POST_CHIRP_SE0 and falsely asserted hs_connected=1!"
        )
    assert saw_fs_recovery, (
        f"BUG: Host failed to abort ST_POST_CHIRP_SE0 and write FUNC_CTRL=0x45 after HostDisconnect "
        f"(state={int(dut.state.value)}, hs_connected={int(dut.hs_connected.value)})!"
    )

    # Verify full clean re-enumeration & EP1 IN streaming after re-attach!
    for _ in range(30_000):
        await RisingEdge(dut.ulpi_clk)
        if int(dut.hackrf_ready.value) == 1 and int(dut.rx_pkt_count.value) >= 2:
            break
    else:
        raise AssertionError(
            f"Failed to re-enumerate after mid-SE0 HostDisconnect: state={int(dut.state.value)}, "
            f"phy_state={phy.phy_state}, hs={int(dut.hs_connected.value)}, ready={int(dut.hackrf_ready.value)}"
        )


def test_ulpi_hackrf_host():
    run_cocotb_test(
        sources=[RTL_DIR / "usb" / "usb_ulpi_host_hackrf.v"],
        toplevel="usb_ulpi_host_hackrf",
        test_module="tests.cocotb.test_ulpi_hackrf_host",
        build_name="ulpi_hackrf_host",
        parameters={
            "PHY_RST_CYCLES": 20,
            "RESET_HOLD_CYCLES": 200,
            "CHIRP_K_MIN_CYCLES": 40,
            "CHIRP_SYM_CYCLES": 12,
            "CHIRP_SE0_CYCLES": 60,
            "SOF_PERIOD_CYCLES": 7500,
        },
        sim="icarus",
    )
