"""TX gather round-trip cases.

Lives outside the test module on purpose: this cocotb version discovers
every module-level coroutine as a test case, so a shared async helper in
test_nic_loopback.py would be collected and run as a test.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ClockCycles


async def roundtrip(dut, seg0_len, seg1_len):
    """One TX frame carried by two SQ records (gather): the first record
    sets MORE, the second does not. The mover must stream both segments in
    order into one ebuf frame and complete once per record, with LAST on
    the final one. This is the path the driver uses when a frame's pieces
    cannot be mapped as one contiguous buffer."""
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
    ram.write(CQ0_RING, bytes(1024))
    ram.write(CQ1_RING, bytes(1024))

    # both segments live in 128B-aligned buffers, as the driver's records
    # require; only their lengths differ between the two cases
    seg0 = bytes((j * 5 + 1) & 0xFF for j in range(seg0_len))
    seg1 = bytes((j * 11 + 7) & 0xFF for j in range(seg1_len))
    frame = seg0 + seg1
    ram.write(TX_BUF, seg0)
    ram.write(TX_BUF + 0x1000, seg1)
    ram.write(RX_BUF, b"\xaa" * (len(frame) + 32))

    ram.write(SQ1_RING, rx_descr(RX_BUF, RX_COOKIE))
    ram.write(SQ0_RING, tx_descr_more(TX_BUF, seg0_len, 0x31, True))
    ram.write(SQ0_RING + 16,
              tx_descr_more(TX_BUF + 0x1000, seg1_len, 0x32, False))

    await axil_wr(axil, RQ + SQ_TAIL, 1)
    await axil_wr(axil, Q + SQ_TAIL, 2)

    for _ in range(20000):
        if int.from_bytes(ram.read(CQ0_SHADOW, 4), "little") >= 2:
            break
        await ClockCycles(dut.clk, 50)
    else:
        raise AssertionError("gather: TX never completed twice")

    # one completion per record; the second carries LAST (bit 95)
    for i, want_len in enumerate((seg0_len, seg1_len)):
        rec = ram.read(CQ0_RING + i * 16, 16)
        got_len = int.from_bytes(rec[8:10], "little") & 0x3FFF
        assert got_len == want_len, "gather cpl %d len %d != %d" % (
            i, got_len, want_len)
        assert not (rec[11] & 0x40), "gather cpl %d has err" % i
        last = bool(rec[11] & 0x80)
        assert last == (i == 1), "gather cpl %d LAST=%s" % (i, last)

    for _ in range(20000):
        if int.from_bytes(ram.read(CQ1_SHADOW, 4), "little") >= 1:
            break
        await ClockCycles(dut.clk, 50)
    else:
        raise AssertionError("gather: RX never completed")

    got = ram.read(RX_BUF, len(frame))
    assert got == frame, ("gather %d+%d: RX payload mismatch\n"
                          "got  %s\nwant %s" % (seg0_len, seg1_len,
                                              got[:64].hex(),
                                              frame[:64].hex()))
    dut._log.info("gather %d+%d frame round-tripped: %d bytes",
                  seg0_len, seg1_len, len(frame))
