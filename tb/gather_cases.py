"""TX gather round-trip cases.

Lives outside the test module on purpose: this cocotb version discovers
every module-level coroutine as a test case, so a shared async helper in
test_nic_loopback.py would be collected and run as a test.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ClockCycles


async def roundtrip_cases(dut, cases):
    """Boot the link once and round-trip a sequence of TX frames.

    Each element of ``cases`` is ``(label, segs)``, where ``segs`` is a
    non-empty list of ``(tx_buf_offset, length)`` pairs describing the SQ
    descriptors for one frame. Unmapped bytes around each segment in the TX
    scratch window are filled with 0xCC poison so any leading/trailing byte
    masking error surfaces immediately as a payload mismatch.
    """
    from cocotbext.axi import AxiBus, AxiLiteBus, AxiLiteMaster
    from test_nic_loopback import (
        Q, RQ, NIC, SQ0_RING, CQ0_RING, CQ0_SHADOW, SQ1_RING, CQ1_RING,
        CQ1_SHADOW, TX_BUF, RX_BUF, RX_COOKIE, _make_ram, _sanitize_ready,
        poll_reg, axil_rd,
        axil_wr, rx_descr, tx_descr_more, macphy_init,
        SQ_BASE_LO, SQ_BASE_HI, SQ_TAIL, SQ_WB_LO, SQ_WB_HI, SQ_HEAD,
        CQ_BASE_LO, CQ_BASE_HI, CQ_HEAD, CQ_WB_LO, CQ_WB_HI, QCTL)

    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    cocotb.start_soon(Clock(dut.freerun_clk, 6400, units="ps").start())

    # AXI models before reset: m_axi must never be undriven across the
    # reset edge or axi_dma_cpl registers an X completion valid and the
    # engine's read credits stay X (no fetch ever issues).
    dut.rst_n.value = 0
    axil = AxiLiteMaster(AxiLiteBus.from_prefix(dut, "s_axil"), dut.clk,
                         dut.rst_n, reset_active_level=False)
    ram = _make_ram(AxiBus.from_prefix(dut, "m_axi"), dut.clk, dut.rst_n,
                    size=0x80000)
    _sanitize_ready(axil)
    _sanitize_ready(ram)
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    assert await axil_rd(axil, NIC + 0x00) == 0x4E4B_4C4E, "NKLN magic"
    await macphy_init(axil, dut)
    await poll_reg(axil, dut, NIC + 0x04, 0x20, 0x20)
    await ClockCycles(dut.clk, 5000)

    for win, sq, cq, wb in ((Q, SQ0_RING, CQ0_RING, CQ0_SHADOW),
                            (RQ, SQ1_RING, CQ1_RING, CQ1_SHADOW)):
        await axil_wr(axil, win + SQ_BASE_LO, sq & 0xFFFF_FFFF)
        await axil_wr(axil, win + SQ_BASE_HI, sq >> 32)
        await axil_wr(axil, win + SQ_TAIL, 0)
        await axil_wr(axil, win + SQ_WB_LO, 0)
        await axil_wr(axil, win + SQ_WB_HI, 0)
        await axil_wr(axil, win + CQ_BASE_LO, cq & 0xFFFF_FFFF)
        await axil_wr(axil, win + CQ_BASE_HI, cq >> 32)
        await axil_wr(axil, win + CQ_HEAD, 0)
        await axil_wr(axil, win + CQ_WB_LO, wb)
        await axil_wr(axil, win + CQ_WB_HI, 0)
        await axil_wr(axil, win + QCTL, 1)
    ram.write(CQ0_RING, bytes(4096))
    ram.write(CQ1_RING, bytes(4096))

    tx_idx = 0
    rx_idx = 0

    for c_idx, (label, segs) in enumerate(cases):
        assert segs, "%s: empty segment list" % label
        max_end = max(off + length for off, length in segs)
        poison_len = ((max_end + 0x100) + 0xFF) & ~0xFF
        ram.write(TX_BUF, b"\xcc" * poison_len)

        pieces = []
        first_tx = tx_idx
        for s_idx, (off, length) in enumerate(segs):
            # deterministic per-segment byte pattern avoiding 0xCC poison
            mult = 5 + 2 * (s_idx % 5)
            bias = (c_idx * 29 + s_idx * 17 + 1) & 0xFF
            data = bytes(((j * mult + bias) & 0xFF) for j in range(length))
            pieces.append(data)
            ram.write(TX_BUF + off, data)
            more = (s_idx + 1 < len(segs))
            cookie = 0x3000 + (c_idx << 4) + s_idx
            ram.write(SQ0_RING + tx_idx * 16,
                      tx_descr_more(TX_BUF + off, length, cookie, more))
            tx_idx += 1

        frame = b"".join(pieces)
        rx_cookie = RX_COOKIE + rx_idx
        ram.write(RX_BUF, b"\xaa" * (len(frame) + 32))
        ram.write(SQ1_RING + rx_idx * 16, rx_descr(RX_BUF, rx_cookie))
        rx_idx += 1

        await axil_wr(axil, RQ + SQ_TAIL, rx_idx)
        await axil_wr(axil, Q + SQ_TAIL, tx_idx)

        for _ in range(20000):
            if int.from_bytes(ram.read(CQ0_SHADOW, 4), "little") >= tx_idx:
                break
            await ClockCycles(dut.clk, 50)
        else:
            raise AssertionError("%s: TX never completed (%d/%d)" % (
                label, int.from_bytes(ram.read(CQ0_SHADOW, 4), "little"),
                tx_idx))

        # one completion per record; only the final record carries LAST (bit 95)
        for s_idx, (_, want_len) in enumerate(segs):
            rec = ram.read(CQ0_RING + (first_tx + s_idx) * 16, 16)
            got_len = int.from_bytes(rec[8:10], "little") & 0x3FFF
            assert got_len == want_len, "%s cpl %d len %d != %d" % (
                label, s_idx, got_len, want_len)
            assert not (rec[11] & 0x40), "%s cpl %d has err: %s" % (
                label, s_idx, rec.hex())
            last = bool(rec[11] & 0x80)
            assert last == (s_idx + 1 == len(segs)), (
                "%s cpl %d LAST=%s" % (label, s_idx, last))
            want_ck = 0x3000 + (c_idx << 4) + s_idx
            got_ck = int.from_bytes(rec[12:16], "little") & 0x7FFF_FFFF
            assert got_ck == want_ck, "%s cpl %d cookie 0x%x != 0x%x" % (
                label, s_idx, got_ck, want_ck)

        for _ in range(20000):
            if int.from_bytes(ram.read(CQ1_SHADOW, 4), "little") >= rx_idx:
                break
            await ClockCycles(dut.clk, 50)
        else:
            raise AssertionError("%s: RX never completed" % label)

        rxrec = ram.read(CQ1_RING + (rx_idx - 1) * 16, 16)
        assert not (rxrec[11] & 0x40), "%s RX cpl has err: %s" % (
            label, rxrec.hex())
        got_rx_len = int.from_bytes(rxrec[8:10], "little") & 0x3FFF
        assert got_rx_len == len(frame), "%s RX len %d != %d" % (
            label, got_rx_len, len(frame))
        got = ram.read(RX_BUF, len(frame))
        if got != frame:
            bad = next(k for k, (a, b) in enumerate(zip(got, frame)) if a != b)
            raise AssertionError(
                "%s: RX payload mismatch at byte %d (len=%d)\n"
                "got  %s\nwant %s" % (
                    label, bad, len(frame),
                    got[max(0, bad - 8):bad + 24].hex(),
                    frame[max(0, bad - 8):bad + 24].hex()))
        dut._log.info("%s round-tripped: %d bytes (%d segs)",
                      label, len(frame), len(segs))


async def roundtrip_segs(dut, segs):
    """Round-trip a single multi-segment TX frame described by
    ``[(tx_buf_offset, length), ...]``."""
    await roundtrip_cases(dut, [("gather", segs)])


async def roundtrip(dut, seg0_len, seg1_len, seg0_off=0, seg1_off=0x1000):
    """One TX frame carried by two SQ records (gather): the first record
    sets MORE, the second does not. The mover must stream both segments in
    order into one ebuf frame and complete once per record, with LAST on
    the final one."""
    label = "gather %d+%d" % (seg0_len, seg1_len)
    await roundtrip_cases(dut, [(label, [(seg0_off, seg0_len),
                                         (seg1_off, seg1_len)])])
