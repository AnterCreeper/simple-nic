"""PHV-time L3/L4 RSS and programmable-window steering integration cases."""

import ipaddress

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

from test_nic_loopback import (
    Q, RQ, NIC, SQ0_RING, CQ0_RING, CQ0_SHADOW, CQ1_SHADOW,
    RXQ_SQ, RXQ_CQ, RXQ_SHADOW, TX_BUF, _make_ram, _sanitize_ready,
    poll_reg, axil_rd, axil_wr, rx_descr, tx_descr, macphy_init,
    SQ_BASE_LO, SQ_BASE_HI, SQ_TAIL, SQ_WB_LO, SQ_WB_HI, SQ_HEAD,
    CQ_BASE_LO, CQ_BASE_HI, CQ_HEAD, CQ_WB_LO, CQ_WB_HI, Q_STRIDE, QCTL)
from offload_cases import protocol_frame, raw_frame

STEER_CTRL = NIC + 0x18
EXTRACT_OFF = [NIC + 0x1C + 8 * i for i in range(4)]
EXTRACT_MASK = [NIC + 0x20 + 8 * i for i in range(4)]
RSS_FALLBACK = NIC + 0x50


def parity(value):
    return value.bit_count() & 1


def toeplitz_qid(fold):
    return (parity(fold & 0x9B56) << 1) | parity(fold & 0x36AD)


def fold_words(words):
    value = 0
    for word in words:
        value ^= word
    return value & 0xFFFF


def be16(data):
    return [int.from_bytes(data[i:i + 2], "big") for i in range(0, len(data), 2)]


def flow_frame(length, outer=0x0800, inner=None, vlan=None, l4=6,
               src="192.0.2.1", dst="198.51.100.2", sport=12345, dport=443,
               fragment=False):
    frame, start, _, l3 = protocol_frame(length, outer=outer, inner=inner,
                                         vlan=vlan, l4=l4)
    frame = bytearray(frame)
    src = ipaddress.ip_address(src).packed
    dst = ipaddress.ip_address(dst).packed
    if len(src) == 4:
        frame[l3 + 12:l3 + 16] = src
        frame[l3 + 16:l3 + 20] = dst
    else:
        frame[l3 + 8:l3 + 24] = src
        frame[l3 + 24:l3 + 40] = dst
    frame[start:start + 2] = sport.to_bytes(2, "big")
    frame[start + 2:start + 4] = dport.to_bytes(2, "big")
    if fragment:
        # MF=1 with a nonzero fragment offset exercises L3-only pinning.
        frame[l3 + 6:l3 + 8] = (0x2001).to_bytes(2, "big")
    return bytes(frame)


def flow_qid(frame):
    outer = int.from_bytes(frame[12:14], "big")
    l3 = 18 if outer in (0x8100, 0x88A8) else 14
    etype = int.from_bytes(frame[16:18], "big") if l3 == 18 else outer
    version = frame[l3] >> 4
    if etype == 0x0800 and version == 4:
        words = be16(frame[l3 + 12:l3 + 20])
        frag = int.from_bytes(frame[l3 + 6:l3 + 8], "big") & 0x3FFF
        if (frame[l3] & 0x0F) == 5 and frag == 0 and frame[l3 + 9] in (6, 17):
            words += be16(frame[l3 + 20:l3 + 24])
    elif etype == 0x86DD and version == 6:
        words = be16(frame[l3 + 8:l3 + 40])
        if frame[l3 + 6] in (6, 17):
            words += be16(frame[l3 + 40:l3 + 44])
    else:
        raise ValueError("flow_qid expects a classified IPv4/IPv6 frame")
    return toeplitz_qid(fold_words(words))


def l3_qid(frame):
    outer = int.from_bytes(frame[12:14], "big")
    l3 = 18 if outer in (0x8100, 0x88A8) else 14
    if frame[l3] >> 4 == 4:
        return toeplitz_qid(fold_words(be16(frame[l3 + 12:l3 + 20])))
    return toeplitz_qid(fold_words(be16(frame[l3 + 8:l3 + 40])))


def extract_multi_qid(frame, specs):
    fold = 0
    for off, mask in specs:
        word = int.from_bytes(frame[off:off + 4], "little") & mask
        fold ^= ((word >> 16) ^ (word & 0xFFFF))
    return toeplitz_qid(fold)


def rx_descr_cap(addr, cap, cookie):
    return (addr.to_bytes(8, "little") + cap.to_bytes(2, "little") +
            b"\x00\x00" + cookie.to_bytes(4, "little"))


async def run_suite(dut):
    from cocotbext.axi import AxiBus, AxiLiteBus, AxiLiteMaster

    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    cocotb.start_soon(Clock(dut.freerun_clk, 6400, units="ps").start())
    dut.rst_n.value = 0
    axil = AxiLiteMaster(AxiLiteBus.from_prefix(dut, "s_axil"), dut.clk,
                         dut.rst_n, reset_active_level=False)
    ram = _make_ram(AxiBus.from_prefix(dut, "m_axi"), dut.clk, dut.rst_n,
                    size=0x100000)
    _sanitize_ready(axil)
    _sanitize_ready(ram)
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    assert await axil_rd(axil, NIC) == 0x4E4B4C4E
    await macphy_init(axil, dut)
    await poll_reg(axil, dut, NIC + 4, 0x20, 0x20)
    await ClockCycles(dut.clk, 5000)

    # TX q0 plus all four RX queue pairs.
    for win, sq, cq, wb in ((Q, SQ0_RING, CQ0_RING, CQ0_SHADOW),):
        for reg, value in ((SQ_BASE_LO, sq), (SQ_BASE_HI, 0), (SQ_TAIL, 0),
                           (SQ_WB_LO, 0), (SQ_WB_HI, 0), (CQ_BASE_LO, cq),
                           (CQ_BASE_HI, 0), (CQ_HEAD, 0), (CQ_WB_LO, wb),
                           (CQ_WB_HI, 0), (QCTL, 1)):
            await axil_wr(axil, win + reg, value)
    for q in range(4):
        win = RQ + q * Q_STRIDE
        for reg, value in ((SQ_BASE_LO, RXQ_SQ[q]), (SQ_BASE_HI, 0),
                           (SQ_TAIL, 0), (SQ_WB_LO, 0), (SQ_WB_HI, 0),
                           (CQ_BASE_LO, RXQ_CQ[q]), (CQ_BASE_HI, 0),
                           (CQ_HEAD, 0), (CQ_WB_LO, RXQ_SHADOW[q]),
                           (CQ_WB_HI, 0), (QCTL, 1)):
            await axil_wr(axil, win + reg, value)
        ram.write(RXQ_CQ[q], bytes(8192))
    ram.write(CQ0_RING, bytes(4096))

    tx_idx = 0
    sq_tail = [0, 0, 0, 0]
    seen = [0, 0, 0, 0]
    all_q = (0, 1, 2, 3)
    buffer_map = {}

    async def wait_value(addr, target, label):
        for _ in range(20000):
            if int.from_bytes(ram.read(addr, 4), "little") >= target:
                return
            await ClockCycles(dut.clk, 50)
        raise AssertionError("%s: shadow did not reach %d" % (label, target))

    async def send_group(frames, expected=None, active_qs=all_q,
                         post_qs=None, label="group"):
        """Send at most eight frames and check every completion and payload."""
        nonlocal tx_idx
        assert len(frames) <= 8
        if post_qs is None:
            post_qs = active_qs
        if expected is None:
            expected = [None] * len(frames)
        entries = []
        for slot, (frame, want_q) in enumerate(zip(frames, expected)):
            txb = TX_BUF + slot * 0x1000
            cookie = 0x600000 + tx_idx
            buffers = {}
            ram.write(txb, frame)
            for q in post_qs:
                # A cookie owns a unique buffer for the whole suite; later
                # groups must not overwrite it before an old queued buffer
                # is consumed and checked.
                rxb = 0x80000 + (tx_idx * 4 + q) * 0x400
                buffers[q] = rxb
                ram.write(rxb, b"\xaa" * max(len(frame), 16))
                ram.write(RXQ_SQ[q] + sq_tail[q] * 16,
                          rx_descr_cap(rxb, 256, cookie))
                sq_tail[q] += 1
            ram.write(SQ0_RING + tx_idx * 16, tx_descr(txb, len(frame), cookie))
            tx_idx += 1
            buffer_map[cookie] = buffers
            entries.append({"frame": frame, "want": want_q,
                            "actual": None})
        for q in post_qs:
            await axil_wr(axil, RQ + q * Q_STRIDE + SQ_TAIL, sq_tail[q])
        # Let every offered queue's first record reach the mover, making a
        # preferred-queue hit independent of SQ-fetch latency.
        await ClockCycles(dut.clk, 400)
        await axil_wr(axil, Q + SQ_TAIL, tx_idx)
        await wait_value(CQ0_SHADOW, tx_idx, label + " TX")

        pending = list(entries)
        for _ in range(20000):
            if not pending:
                break
            progressed = False
            for q in active_qs:
                shadow = int.from_bytes(ram.read(RXQ_SHADOW[q], 4), "little")
                if shadow <= seen[q]:
                    continue
                await ClockCycles(dut.clk, 4)
                rec = ram.read(RXQ_CQ[q] + seen[q] * 16, 16)
                seen[q] += 1
                progressed = True
                cookie = int.from_bytes(rec[12:16], "little")
                assert not rec[11] & 0x40, "%s: RX error %s" % (label, rec.hex())
                # Cookies name free buffers, not frames. An older queued
                # buffer is valid on a later frame; match its new payload.
                assert cookie in buffer_map and q in buffer_map[cookie], \
                    "%s: unknown buffer cookie 0x%x on q%d" % (label, cookie, q)
                rxb = buffer_map[cookie][q]
                matches = [entry for entry in pending
                           if (entry["want"] is None or entry["want"] == q) and
                           ram.read(rxb, len(entry["frame"])) == entry["frame"]]
                assert matches, "%s: no pending frame matches q%d cookie 0x%x" % (
                    label, q, cookie)
                entry = matches[0]
                pending.remove(entry)
                entry["actual"] = q
            if not progressed:
                await ClockCycles(dut.clk, 50)
        assert not pending, "%s: missing RX completions" % label
        actual = [entry["actual"] for entry in entries]
        dut._log.info("%s: queues %s", label, actual)
        return actual

    await axil_wr(axil, STEER_CTRL, 1)  # legacy shorthand: all full masks
    assert await axil_rd(axil, RSS_FALLBACK) == 0

    # 1. Identical IPv4/TCP flow: all eight records hit one exact queue.
    pinned = flow_frame(128, sport=1000, dport=5000)
    pinned_q = flow_qid(pinned)
    actual = await send_group([pinned] * 8, [pinned_q] * 8,
                              label="single-flow pinning")
    assert actual == [pinned_q] * 8
    assert await axil_rd(axil, RSS_FALLBACK) == 0

    # Consume q3's eight initial records with exact q3 flows, leaving that
    # queue genuinely empty without a reset or pause/flush side effects.
    drain3 = []
    fallback = None
    for last in range(1, 101):
        candidate = flow_frame(128, src="192.0.2.%d" % last)
        if flow_qid(candidate) == 3:
            if fallback is None:
                fallback = candidate
            if len(drain3) < 8:
                drain3.append(candidate)
        if fallback is not None and len(drain3) == 8:
            break
    assert fallback is not None and len(drain3) == 8
    await send_group(drain3, [3] * 8, post_qs=(0, 1, 2),
                     label="drain q3 before fallback")
    actual = await send_group([fallback], active_qs=(0, 1, 2),
                              label="empty-preferred-queue fallback")
    assert actual[0] != 3
    internal_fallback = int(dut.dut.rx_mover.rss_fallback_cnt_r.value)
    dut._log.info("internal RSS fallback counter = %d", internal_fallback)
    assert internal_fallback == 1
    assert await axil_rd(axil, RSS_FALLBACK) == 1

    # 2. Protocol/VLAN distribution. TCP4 uses eight sequential sports then
    # eight even-strided sports; every frame has an exact model queue.
    distribution = []
    expected = []
    tcp4 = [flow_frame(128, src="192.0.2.%d" % (i + 1))
            for i in range(8)]
    tcp4 += [flow_frame(128, src="192.0.2.%d" % (1 + 2 * i))
             for i in range(8)]
    udp4 = [flow_frame(128, l4=17, dst="198.51.100.%d" % (i + 1))
            for i in range(8)]
    vlan4 = [flow_frame(128, outer=0x8100, inner=0x0800, vlan=0x8100,
                        src="192.0.2.%d" % (i + 1)) for i in range(8)]
    tcp6 = [flow_frame(128, outer=0x86DD, src="2001:db8::%x" % (i + 1),
                       dst="2001:db8::2") for i in range(8)]
    vlan6 = [flow_frame(128, outer=0x88A8, inner=0x86DD, vlan=0x88A8,
                        l4=17, src="2001:db8:1::%x" % (i + 1),
                        dst="2001:db8:1::2") for i in range(8)]
    for name, group in (("TCP4 sequential/even", tcp4), ("UDP4", udp4),
                        ("802.1Q TCP4", vlan4), ("TCP6", tcp6),
                        ("802.1ad UDP6", vlan6)):
        for start in range(0, len(group), 8):
            frames = group[start:start + 8]
            qids = [flow_qid(frame) for frame in frames]
            distribution.extend(qids)
            expected.extend(qids)
            await send_group(frames, qids, label=name)
    assert set(distribution) == {0, 1, 2, 3}, \
        "multi-flow model did not cover all four queues: %s" % distribution

    # 3. ICMP and fragmented TCP hash only the same IPv4 addresses.
    icmp = flow_frame(128, l4=1, sport=1, dport=2)
    fragmented = flow_frame(128, l4=6, sport=9999, dport=8888, fragment=True)
    l3q = l3_qid(icmp)
    assert l3_qid(fragmented) == l3q
    actual = await send_group([icmp, fragmented], [l3q, l3q],
                              label="ICMP/fragment L3-only")
    assert actual == [l3q, l3q]

    # 4. Non-IP traffic ignores steering and takes one RR queue per frame.
    raw = bytes(raw_frame(128, 31))
    actual = await send_group([raw] * 4, label="non-IP round-robin")
    assert set(actual) == {0, 1, 2, 3}, actual
    assert await axil_rd(axil, RSS_FALLBACK) == 1

    # 6. A 400-byte frame consumes two 256-byte buffers on one hashed queue.
    scatter = flow_frame(400, sport=15000)
    scatter_q = flow_qid(scatter)
    txb = TX_BUF
    cookie0, cookie1 = 0x700000, 0x700001
    ram.write(txb, scatter)
    for q in all_q:
        b0 = 0x70000 + q * 0x800
        b1 = b0 + 0x400
        ram.write(RXQ_SQ[q] + sq_tail[q] * 16, rx_descr_cap(b0, 256, cookie0))
        sq_tail[q] += 1
        ram.write(RXQ_SQ[q] + sq_tail[q] * 16, rx_descr_cap(b1, 256, cookie1))
        sq_tail[q] += 1
        ram.write(b0, b"\xaa" * 256)
        ram.write(b1, b"\xaa" * 144)
        buffer_map[cookie0] = buffer_map.get(cookie0, {}) | {q: b0}
        buffer_map[cookie1] = buffer_map.get(cookie1, {}) | {q: b1}
    ram.write(SQ0_RING + tx_idx * 16, tx_descr(txb, len(scatter), 0x700002))
    tx_idx += 1
    for q in all_q:
        await axil_wr(axil, RQ + q * Q_STRIDE + SQ_TAIL, sq_tail[q])
    await ClockCycles(dut.clk, 400)
    await axil_wr(axil, Q + SQ_TAIL, tx_idx)
    await wait_value(CQ0_SHADOW, tx_idx, "scatter TX")
    for _ in range(20000):
        if int.from_bytes(ram.read(RXQ_SHADOW[scatter_q], 4), "little") >= \
                seen[scatter_q] + 2:
            break
        await ClockCycles(dut.clk, 50)
    else:
        raise AssertionError("scatter frame did not complete twice")
    q = scatter_q
    await ClockCycles(dut.clk, 4)
    rec0 = ram.read(RXQ_CQ[q] + seen[q] * 16, 16)
    rec1 = ram.read(RXQ_CQ[q] + (seen[q] + 1) * 16, 16)
    seen[q] += 2
    c0 = int.from_bytes(rec0[12:16], "little")
    c1 = int.from_bytes(rec1[12:16], "little")
    assert c0 in buffer_map and c1 in buffer_map
    assert not rec0[11] & 0x80 and rec1[11] & 0x80
    assert (int.from_bytes(rec0[8:10], "little") & 0x3FFF) == 256
    assert (int.from_bytes(rec1[8:10], "little") & 0x3FFF) == 144
    got = ram.read(buffer_map[c0][q], 256) + \
          ram.read(buffer_map[c1][q], 144)
    assert got == scatter
    dut._log.info("RSS scatter consistency: both segments on q%d", q)

    # 7. Programmable EXTRACT0..3 mode: test each window individually
    # (including boundary offsets 12 and 58 and non-trivial LE masks),
    # all four windows combined, and out-of-range offsets (11, 59) falling
    # back cleanly to round-robin.
    ex_frame = bytearray(pinned)
    ex_frame[12:16] = bytes([0x11, 0x22, 0x33, 0x44])
    ex_frame[26:30] = bytes([0x55, 0x66, 0x77, 0x88])
    ex_frame[40:44] = bytes([0x9A, 0xBC, 0xDE, 0xF0])
    ex_frame[58:62] = bytes([0xA1, 0xB2, 0xC3, 0xD4])
    ex_frame = bytes(ex_frame)
    ex_specs = [
        (12, 0xFF00FFFF),  # EXTRACT0 at lower bound 12
        (26, 0x00FFFF00),  # EXTRACT1 mid-header
        (40, 0xF0F00F0F),  # EXTRACT2 mid-header
        (58, 0xFFFF00FF),  # EXTRACT3 at upper bound 58
    ]
    await axil_wr(axil, STEER_CTRL, 3)  # enable + programmable mode
    for idx, (off, mask) in enumerate(ex_specs):
        for j in range(4):
            await axil_wr(axil, EXTRACT_OFF[j], (1 << 8) | off if j == idx else 0)
            await axil_wr(axil, EXTRACT_MASK[j], mask if j == idx else 0)
        eq = extract_multi_qid(ex_frame, [(off, mask)])
        actual = await send_group([ex_frame] * 2, [eq] * 2,
                                  label="programmable EXTRACT%d@%d" % (idx, off))
        assert actual == [eq] * 2

    # All four EXTRACT0..3 windows enabled simultaneously.
    for idx, (off, mask) in enumerate(ex_specs):
        await axil_wr(axil, EXTRACT_OFF[idx], (1 << 8) | off)
        await axil_wr(axil, EXTRACT_MASK[idx], mask)
    eq_all = extract_multi_qid(ex_frame, ex_specs)
    actual = await send_group([ex_frame] * 2, [eq_all] * 2,
                              label="programmable EXTRACT0..3 combined")
    assert actual == [eq_all] * 2

    # Out-of-bounds offsets (11 and 59) must not hit -> round-robin fallback.
    for j in range(4):
        await axil_wr(axil, EXTRACT_OFF[j], 0)
        await axil_wr(axil, EXTRACT_MASK[j], 0)
    await axil_wr(axil, EXTRACT_OFF[1], (1 << 8) | 11)
    await axil_wr(axil, EXTRACT_MASK[1], 0xFFFFFFFF)
    await axil_wr(axil, EXTRACT_OFF[3], (1 << 8) | 59)
    await axil_wr(axil, EXTRACT_MASK[3], 0xFFFFFFFF)
    actual = await send_group([ex_frame] * 4, label="programmable EXTRACT OOB RR")
    assert set(actual) == {0, 1, 2, 3}, actual

    # 8. Disabling steering returns four identical frames to pure RR.
    await axil_wr(axil, STEER_CTRL, 0)
    actual = await send_group([pinned] * 4, label="steering disabled RR")
    assert set(actual) == {0, 1, 2, 3}, actual
    assert await axil_rd(axil, RSS_FALLBACK) == 1

    for j in range(4):
        await axil_wr(axil, EXTRACT_OFF[j], 0)
        await axil_wr(axil, EXTRACT_MASK[j], 0)
    await axil_wr(axil, STEER_CTRL, 1)
    dut._log.info("all PHV-time RSS cases passed")
