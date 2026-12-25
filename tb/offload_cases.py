"""Short-frame TX/RX checksum-offload integration cases.

One board setup is shared by all cases so the full cocotb suite does not pay
the MAC/PCS startup cost for every protocol variant.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

from test_nic_loopback import (
    Q, RQ, NIC, SQ0_RING, CQ0_RING, CQ0_SHADOW, SQ1_RING, CQ1_RING,
    CQ1_SHADOW, TX_BUF, RX_BUF, _make_ram, _sanitize_ready, poll_reg,
    axil_rd, axil_wr, rx_descr, tx_descr_more, macphy_init, ones_csum,
    raw_sum, SQ_BASE_LO, SQ_BASE_HI, SQ_TAIL, SQ_WB_LO, SQ_WB_HI,
    SQ_HEAD, CQ_BASE_LO, CQ_BASE_HI, CQ_HEAD, CQ_WB_LO, CQ_WB_HI, QCTL)


def protocol_frame(length, outer=0x0800, inner=None, vlan=None, l4=6):
    """Build a deterministic Ethernet/IPv4-or-IPv6/L4 frame."""
    if length < 80:
        raise ValueError("protocol test frames must be at least 80 bytes")
    f = bytearray((j * 11 + 5) & 0xFF for j in range(length))
    f[0:12] = bytes((j * 3 + 1) & 0xFF for j in range(12))
    f[12:14] = outer.to_bytes(2, "big")
    l3 = 14
    etype = outer
    if vlan is not None:
        f[12:14] = vlan.to_bytes(2, "big")
        f[14:16] = b"\x00\x2a"
        f[16:18] = inner.to_bytes(2, "big")
        l3 = 18
        etype = inner
    if etype == 0x0800:
        f[l3] = 0x45
        f[l3 + 2:l3 + 4] = (length - l3).to_bytes(2, "big")
        f[l3 + 8] = 64
        f[l3 + 9] = l4
        start = l3 + 20
    elif etype == 0x86DD:
        f[l3] = 0x60
        f[l3 + 4:l3 + 6] = (length - l3 - 40).to_bytes(2, "big")
        f[l3 + 6] = l4
        f[l3 + 7] = 64
        start = l3 + 40
    else:
        raise ValueError("not an IP EtherType")
    # The checksum field starts at zero, making the reference unambiguous.
    off = 6 if l4 == 17 else 16
    f[start + off:start + off + 2] = b"\x00\x00"
    return bytes(f), start, off, l3


def raw_frame(length, seed=0):
    f = bytearray((j * 7 + seed + 3) & 0xFF for j in range(length))
    f[12:14] = b"\x88\xb5"
    return f


def tx_csum_descr(addr, length, cookie, start=None, off=0, more=False):
    d = bytearray(tx_descr_more(addr, length, cookie, more))
    if start is not None:
        d[9] |= 0x80
        d[10] = start
        d[11] = off
    return bytes(d)


def expected_meta(frame, parsed, l3_type, l4_raw):
    outer = int.from_bytes(frame[12:14], "big")
    vlan = outer in (0x8100, 0x88A8)
    inner = int.from_bytes(frame[16:18], "big") if vlan else 0
    l4_code = {6: 1, 17: 2, 1: 3, 58: 3}.get(l4_raw, 0) if parsed else 0
    return {
        "sum": raw_sum(frame, 14), "valid": 1, "parsed": int(parsed),
        "l3": l3_type, "vlan": int(vlan), "l4_code": l4_code,
        "outer": outer, "inner": inner, "l4_raw": l4_raw if parsed else 0,
    }


def check_meta(rec, want, label):
    got_sum = int.from_bytes(rec[0:2], "little")
    flags = rec[2]
    addr = int.from_bytes(rec[0:8], "little")
    got = {
        "sum": got_sum, "valid": flags & 1, "parsed": (flags >> 1) & 1,
        "l3": (addr >> 18) & 3, "vlan": (addr >> 20) & 1,
        "l4_code": (addr >> 21) & 7, "outer": (addr >> 24) & 0xFFFF,
        "inner": (addr >> 40) & 0xFFFF, "l4_raw": (addr >> 56) & 0xFF,
    }
    assert got == want, "%s metadata mismatch\n got %s\nwant %s\nrec %s" % (
        label, got, want, rec.hex())


async def run_suite(dut):
    from cocotbext.axi import AxiBus, AxiLiteBus, AxiLiteMaster

    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    cocotb.start_soon(Clock(dut.freerun_clk, 6400, units="ps").start())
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
    assert await axil_rd(axil, NIC) == 0x4E4B4C4E
    await macphy_init(axil, dut)
    await poll_reg(axil, dut, NIC + 4, 0x20, 0x20)
    await ClockCycles(dut.clk, 5000)

    for win, sq, cq, wb in ((Q, SQ0_RING, CQ0_RING, CQ0_SHADOW),
                            (RQ, SQ1_RING, CQ1_RING, CQ1_SHADOW)):
        await axil_wr(axil, win + SQ_BASE_LO, sq)
        await axil_wr(axil, win + SQ_BASE_HI, 0)
        await axil_wr(axil, win + SQ_TAIL, 0)
        await axil_wr(axil, win + SQ_WB_LO, 0)
        await axil_wr(axil, win + SQ_WB_HI, 0)
        await axil_wr(axil, win + CQ_BASE_LO, cq)
        await axil_wr(axil, win + CQ_BASE_HI, 0)
        await axil_wr(axil, win + CQ_HEAD, 0)
        await axil_wr(axil, win + CQ_WB_LO, wb)
        await axil_wr(axil, win + CQ_WB_HI, 0)
        await axil_wr(axil, win + QCTL, 1)
    ram.write(CQ0_RING, bytes(4096))
    ram.write(CQ1_RING, bytes(8192))

    tx_idx = 0
    rx_idx = 0

    async def wait_shadow(addr, target, label):
        for _ in range(20000):
            if int.from_bytes(ram.read(addr, 4), "little") >= target:
                return
            await ClockCycles(dut.clk, 50)
        raise AssertionError("%s: shadow %d never reached %d" % (
            label, int.from_bytes(ram.read(addr, 4), "little"), target))

    async def send(frame, csum=None, gather=False, segs=None, meta=None,
                   label="frame"):
        nonlocal tx_idx, rx_idx
        start, off = csum if csum is not None else (None, 0)
        expected = bytearray(frame)
        if start is not None:
            value = ones_csum(frame, start)
            expected[start + off] = value >> 8
            expected[start + off + 1] = value & 0xFF
        expected = bytes(expected)
        txb = TX_BUF + (rx_idx % 4) * 0x4000
        rxb = RX_BUF + (rx_idx % 4) * 0x4000
        ram.write(rxb, b"\xaa" * (len(expected) + 32))
        ram.write(SQ1_RING + rx_idx * 16, rx_descr(rxb, 0x5000 + rx_idx))
        first_tx = tx_idx
        if segs is not None:
            max_end = max(s_off + s_len for s_off, s_len in segs)
            poison_len = min(0x4000, ((max_end + 0x100) + 0xFF) & ~0xFF)
            ram.write(txb, b"\xcc" * poison_len)
            pos = 0
            for s_idx, (s_off, s_len) in enumerate(segs):
                ram.write(txb + s_off, frame[pos:pos + s_len])
                pos += s_len
                more = (s_idx + 1 < len(segs))
                ram.write(SQ0_RING + tx_idx * 16,
                          tx_csum_descr(txb + s_off, s_len, 0x4100 + tx_idx,
                                        start if s_idx == 0 else None,
                                        off if s_idx == 0 else 0, more))
                tx_idx += 1
            assert pos == len(frame), "%s seg lengths != frame len" % label
        elif gather:
            split = 126
            assert len(frame) > split
            ram.write(txb, frame[:split])
            ram.write(txb + 0x1000, frame[split:])
            ram.write(SQ0_RING + tx_idx * 16,
                      tx_csum_descr(txb, split, 0x4100 + tx_idx,
                                    start, off, True))
            tx_idx += 1
            ram.write(SQ0_RING + tx_idx * 16,
                      tx_csum_descr(txb + 0x1000, len(frame) - split,
                                    0x4100 + tx_idx, None, 0, False))
            tx_idx += 1
        else:
            ram.write(txb, frame)
            ram.write(SQ0_RING + tx_idx * 16,
                      tx_csum_descr(txb, len(frame), 0x4100 + tx_idx,
                                    start, off, False))
            tx_idx += 1
        await axil_wr(axil, RQ + SQ_TAIL, rx_idx + 1)
        await axil_wr(axil, Q + SQ_TAIL, tx_idx)
        await wait_shadow(CQ0_SHADOW, tx_idx, label + " TX")
        for i in range(first_tx, tx_idx):
            rec = ram.read(CQ0_RING + i * 16, 16)
            assert not rec[11] & 0x40, "%s TX completion error: %s" % (
                label, rec.hex())
        await wait_shadow(CQ1_SHADOW, rx_idx + 1, label + " RX")
        rec = ram.read(CQ1_RING + rx_idx * 16, 16)
        assert not rec[11] & 0x40, "%s RX completion error: %s" % (
            label, rec.hex())
        got = ram.read(rxb, len(expected))
        assert got == expected, "%s payload mismatch at %s\n got %s\nwant %s" % (
            label, next((str(i) for i, (a, b) in enumerate(zip(got, expected))
                         if a != b), "?"), got.hex(), expected.hex())
        if meta is not None:
            check_meta(rec, expected_meta(expected, *meta), label)
        dut._log.info("%s: %d bytes passed%s", label, len(frame),
                      " with TX checksum" if start is not None else "")
        rx_idx += 1
        return rec

    # TX CHECKSUM_PARTIAL protocol variants and RX classification.
    cases = [
        ("IPv4/TCP", dict(outer=0x0800, l4=6), (1, 1, 6)),
        ("IPv4/UDP", dict(outer=0x0800, l4=17), (1, 1, 17)),
        ("IPv6/TCP", dict(outer=0x86DD, l4=6), (1, 2, 6)),
        ("802.1Q IPv4/TCP", dict(outer=0x8100, inner=0x0800,
                                  vlan=0x8100, l4=6), (1, 1, 6)),
        ("802.1ad IPv6/UDP", dict(outer=0x88A8, inner=0x86DD,
                                   vlan=0x88A8, l4=17), (1, 2, 17)),
    ]
    for name, kw, meta in cases:
        frame, start, off, _ = protocol_frame(173 if "UDP" in name else 172,
                                               **kw)
        await send(frame, (start, off), meta=meta, label=name)

    # Untagged IPv6/UDP without TX offload still exercises RX extraction.
    frame, _, _, _ = protocol_frame(175, outer=0x86DD, l4=17)
    await send(frame, meta=(1, 2, 17), label="RX IPv6/UDP")

    # A raw non-IP frame has a valid sum but no parsed protocol metadata.
    await send(bytes(raw_frame(129)), meta=(0, 0, 0), label="raw non-IP")

    # Complement zero is transmitted as 0xFFFF. Bytes 16..17 supply the
    # 0xFFFF raw sum while the patched field at 14 starts at zero.
    edge = bytearray(raw_frame(64, 9))
    edge[14:] = b"\x00" * (len(edge) - 14)
    edge[16:18] = b"\xff\xff"
    assert ones_csum(edge, 14) == 0xFFFF
    await send(bytes(edge), (14, 0), meta=(0, 0, 0),
               label="checksum 0x0000 to 0xFFFF")

    # The two-byte patch straddles a 16-byte beat at 47/48, with odd length.
    beat = raw_frame(79, 13)
    await send(bytes(beat), (14, 33), meta=(0, 0, 0),
               label="odd frame patch at 47")

    # Odd csum_start and a patch at 31/32 exercise relative byte parity.
    odd = raw_frame(77, 17)
    await send(bytes(odd), (15, 16), meta=(0, 0, 0),
               label="odd start patch at 31")

    # Arbitrary gather packing and checksum offload share the same frame.
    frame, start, off, _ = protocol_frame(512, outer=0x0800, l4=6)
    await send(frame, (start, off), gather=True, meta=(1, 1, 6),
               label="gather 126+386 IPv4/TCP checksum")

    # Unaligned gather (realistic 1500B GSO head + 4KiB-crossing frag) with
    # hardware TX checksum offload.
    frame, start, off, _ = protocol_frame(1514, outer=0x0800, l4=6)
    await send(frame, (start, off), segs=[(0x0002, 66), (0x1F7B, 1448)],
               meta=(1, 1, 6),
               label="unaligned gather 66+1448 IPv4/TCP checksum")

    # Multi-segment odd-offset unaligned gather with odd total length and
    # IPv4/UDP checksum offload.
    frame, start, off, _ = protocol_frame(173, outer=0x0800, l4=17)
    await send(frame, (start, off),
               segs=[(0x000F, 15), (0x017F, 51), (0x0FF9, 107)],
               meta=(1, 1, 17),
               label="unaligned 3seg 15+51+107 IPv4/UDP checksum")

    # Abort a checksum-enabled frame on its second 128B DMA read op. The
    # first op has already streamed into tx_cs_acc; its partial sum must not
    # leak into the immediately following clean frame.
    aborted, start, off, _ = protocol_frame(384, outer=0x0800, l4=6)
    aborted_cookie = 0x4A80
    txb = TX_BUF + (rx_idx % 4) * 0x4000
    ram.write(txb, aborted)
    ram.write(SQ0_RING + tx_idx * 16,
              tx_csum_descr(txb, len(aborted), aborted_cookie, start, off))
    tx_idx += 1

    inject = {"armed": True, "ops": 0, "active": False,
              "beats": 0, "done": False}
    original_ar_recv = ram.read_if.ar_channel.recv
    original_r_send = ram.read_if.r_channel.send

    async def ar_recv_with_error_marker():
        ar = await original_ar_recv()
        if inject["armed"] and int(ar.arid) == 1:
            inject["ops"] += 1
            if inject["ops"] == 2:
                inject["active"] = True
                inject["armed"] = False
        return ar

    async def r_send_with_slverr(r):
        if inject["active"] and int(r.rid) == 1:
            r.rresp = 2  # AxiResp.SLVERR
            inject["beats"] += 1
            if int(r.rlast):
                inject["active"] = False
                inject["done"] = True
        await original_r_send(r)

    ram.read_if.ar_channel.recv = ar_recv_with_error_marker
    ram.read_if.r_channel.send = r_send_with_slverr
    await axil_wr(axil, Q + SQ_TAIL, tx_idx)
    await wait_shadow(CQ0_SHADOW, tx_idx, "mid-stream abort TX")
    ram.read_if.ar_channel.recv = original_ar_recv
    ram.read_if.r_channel.send = original_r_send
    assert inject["done"] and inject["ops"] == 2 and inject["beats"] == 8, \
        "second-op SLVERR injection did not occur: %s" % inject
    rec = ram.read(CQ0_RING + (tx_idx - 1) * 16, 16)
    assert rec[11] & 0x40, "aborted frame was not completed with err: %s" % (
        rec.hex())
    assert int.from_bytes(rec[12:16], "little") == aborted_cookie
    await ClockCycles(dut.clk, 200)
    assert int.from_bytes(ram.read(CQ1_SHADOW, 4), "little") == rx_idx, \
        "poisoned frame reached RX"
    dut._log.info("mid-stream checksum frame aborted with SLVERR; no RX frame")

    # This exact payload/checksum comparison fails if the aborted frame's
    # accumulator is reused.
    frame, start, off, _ = protocol_frame(173, outer=0x0800, l4=6)
    await send(frame, (start, off), meta=(1, 1, 6),
               label="clean checksum after mid-stream abort")

    # Reject an out-of-bounds checksum without consuming an RX buffer.
    bad = bytes(raw_frame(64, 21))
    bad_cookie = 0x4BAD
    ram.write(TX_BUF, bad)
    ram.write(SQ0_RING + tx_idx * 16,
              tx_csum_descr(TX_BUF, len(bad), bad_cookie, 60, 16))
    tx_idx += 1
    await axil_wr(axil, Q + SQ_TAIL, tx_idx)
    await wait_shadow(CQ0_SHADOW, tx_idx, "out-of-bounds rejection")
    rec = ram.read(CQ0_RING + (tx_idx - 1) * 16, 16)
    assert rec[11] & 0x40 and rec[10] & 7 == 4, \
        "out-of-bounds checksum was not CAUSE_REJECT: %s" % rec.hex()
    assert int.from_bytes(rec[12:16], "little") == bad_cookie
    # A following valid frame proves that rejection did not wedge the mover.
    frame, start, off, _ = protocol_frame(96, outer=0x0800, l4=6)
    await send(frame, (start, off), meta=(1, 1, 6),
               label="valid frame after rejection")

    # Disable rule 0 at runtime: outer EtherType is no longer available and
    # the frame must degrade to valid-sum/unparsed. Restore and prove the
    # default rule works again. The first parsed cases already prove autoinit.
    await axil_wr(axil, NIC + 0x4C, 0)  # valid=0, idx=0, len=0, off=0
    await ClockCycles(dut.clk, 4)
    frame, start, off, _ = protocol_frame(100, outer=0x0800, l4=6)
    rec = await send(frame, (start, off), meta=None,
                     label="runtime ibuf rule disable")
    patched = bytearray(frame)
    value = ones_csum(frame, start)
    patched[start + off:start + off + 2] = value.to_bytes(2, "big")
    assert int.from_bytes(rec[0:2], "little") == raw_sum(patched, 14)
    assert rec[2] & 3 == 1, "disabled rule 0 must clear hdr_parsed"
    await axil_wr(axil, NIC + 0x4C, (1 << 31) | (50 << 16) | 12)
    await ClockCycles(dut.clk, 4)
    frame, start, off, _ = protocol_frame(101, outer=0x0800, l4=6)
    await send(frame, (start, off), meta=(1, 1, 6),
               label="runtime ibuf rule restore")

    dut._log.info("all TX/RX checksum-offload cases passed")
