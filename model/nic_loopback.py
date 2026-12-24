#!/usr/bin/env python3
"""Board test: NIC closed loop on the KR260 (raw UIO, no driver).

  host -> SQ0 (TX) -> nic_tx_mover_wb -> ebuf -> mac10 -> phy10 ->
  SFP+ loopback -> phy10 RX -> mac10 RX -> ibuf ->
  nic_rx_mover_wb -> host buffer + CQ1 completion

Mirrors the nkl_nic driver's ABI: pcie-sq/pcie-cq host rings (queue 0 of
each pair), CQ head-shadow completion (the engine publishes a tail to
CQ_WB covering only records already written, so a shadow read is a
race-free consumption bound). Checks: NKLN magic, PCS link-up through
the SFP+ loopback, TX/RX completion records (err, cookie, len), payload
byte-compare, QIRQ bits, clean QERRs.

Register map (per queue window; qid=addr[7:6], reg=addr[5:2], 4B stride):
  0x00/0x04 SQ_BASE lo/hi   0x08 SQ_TAIL   0x14 SQ_HEAD (ro)
  0x18/0x1C CQ_BASE lo/hi   0x20 CQ_HEAD   0x24/0x28 CQ_WB lo/hi
  0x2C CQ_TAIL (ro)  0x30 QCTL (op0=REINIT,1=ARM)  0x38 QERR  0x3C QIRQ

Runs against a FRESH PL state (reloads the app itself, needs sudo):

  sudo python3 nic_loopback.py
"""

import ctypes
import mmap
import os
import subprocess
import sys
import time

# fresh PL state: queue cursors are PL state, only reset by app reload
subprocess.run(["xmutil", "unloadapp"], check=False)
subprocess.run(["xmutil", "loadapp", "simple_nic"], check=True)
subprocess.run(["chmod", "666", "/dev/uio4"], check=False)

UIO = sys.argv[1] if len(sys.argv) > 1 else "/dev/uio4"
fd = os.open(UIO, os.O_RDWR | os.O_SYNC)
m = mmap.mmap(fd, 0x10000, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
base = ctypes.addressof(ctypes.c_char.from_buffer(m))


def rd(off):
    return ctypes.c_uint32.from_address(base + off).value


def wr(off, val):
    ctypes.c_uint32.from_address(base + off).value = val


# --- cacheable host pages + EL0 cache maintenance ---
libc = ctypes.CDLL("libc.so.6", use_errno=True)


def alloc_page():
    page = mmap.mmap(-1, 4096, mmap.MAP_PRIVATE | mmap.MAP_ANONYMOUS,
                     mmap.PROT_READ | mmap.PROT_WRITE)
    pbase = ctypes.addressof(ctypes.c_char.from_buffer(page))
    if libc.mlock(ctypes.c_void_p(pbase), ctypes.c_size_t(4096)) != 0:
        raise OSError(ctypes.get_errno(), "mlock failed")
    with open("/proc/self/pagemap", "rb") as f:
        f.seek(8 * (pbase >> 12))
        entry = int.from_bytes(f.read(8), "little")
    phys = (entry & ((1 << 55) - 1)) << 12
    return page, pbase, phys


# 4 rings (256 * 16B = 4096 each) + payload + shadow page
_txsq_pg, TXSQ, TXSQ_PA = alloc_page()
_txcq_pg, TXCQ, TXCQ_PA = alloc_page()
_rxsq_pg, RXSQ, RXSQ_PA = alloc_page()
_rxcq_pg, RXCQ, RXCQ_PA = alloc_page()
_pl_pg, PL, PL_PA = alloc_page()          # payload: TX buf @0, RX buf @0x800
_sh_pg, SH, SH_PA = alloc_page()          # shadows: TX @0, RX @0x40
print("rings pa: txsq=0x%x txcq=0x%x rxsq=0x%x rxcq=0x%x payload=0x%x" %
      (TXSQ_PA, TXCQ_PA, RXSQ_PA, RXCQ_PA, PL_PA), file=sys.stderr)

DC_CVAC_X0 = 0xD50B7A20
DC_CIVAC_X0 = 0xD50B7E20
ADD_X0_64 = 0x91010000
DSB_SY = 0xD5033F9F
RET = 0xD65F03C0


def make_sync_op(opcode):
    code_words = []
    for _ in range(4096 // 64):
        code_words += [opcode, ADD_X0_64]
    code_words += [DSB_SY, RET]
    codepage = mmap.mmap(-1, 4096, mmap.MAP_PRIVATE | mmap.MAP_ANONYMOUS,
                         mmap.PROT_READ | mmap.PROT_WRITE | mmap.PROT_EXEC)
    codepage.write(b"".join(w.to_bytes(4, "little") for w in code_words))
    fn = ctypes.CFUNCTYPE(None, ctypes.c_void_p)(
        ctypes.addressof(ctypes.c_char.from_buffer(codepage)))
    fn._codepage = codepage
    return fn


cvac = make_sync_op(DC_CVAC_X0)   # clean+invalidate to PoC (flush our writes)
civac = make_sync_op(DC_CIVAC_X0)  # invalidate (see PL writes)


def fail(msg):
    print("FAIL: " + msg, file=sys.stderr)
    sys.exit(1)


# --- register windows / offsets ---
Q = 0x9000                 # TX queue pair
RQ = 0xA000                # RX queue pair
NIC = 0xC000               # NIC window
MACPHY = 0xE000            # macphy10_top shell (via AXI-Lite CDC)
SQ_BASE_LO, SQ_BASE_HI = 0x00, 0x04
SQ_TAIL, SQ_HEAD = 0x08, 0x14
CQ_BASE_LO, CQ_BASE_HI = 0x18, 0x1C
CQ_HEAD = 0x20
CQ_WB_LO, CQ_WB_HI = 0x24, 0x28
CQ_TAIL = 0x2C
Q_CTL, Q_STAT, Q_ERR, Q_IRQ = 0x30, 0x34, 0x38, 0x3C
NIC_MAGIC_OFF, NIC_STATUS = 0x00, 0x04
GT_CAPS, SERDES_CTRL, GT_ANALOG, GT_STATUS = 0x00, 0x04, 0x08, 0x0C
MAC_CTRL, MAC_STATUS = 0x40, 0x44

O_TX, O_RX = 0x000, 0x800  # payload buffer offsets (128B aligned)

TX_COOKIE = 0x0AFE0001
RX_COOKIE = 0x0EEF0001
FRAME_LEN = 100


def pa_wr(pbase, off, data):
    ctypes.memmove(pbase + off, data, len(data))


def pa_rd(pbase, off, n):
    return ctypes.string_at(pbase + off, n)


def tx_descr(addr, length, cookie):
    return (addr.to_bytes(8, "little") + length.to_bytes(2, "little")
            + b"\x00\x00" + cookie.to_bytes(4, "little"))


def rx_descr(addr, cookie):
    return addr.to_bytes(8, "little") + b"\x00" * 4 + cookie.to_bytes(4, "little")


def check_cpl(rec, cookie, length, who):
    if rec[11] & 0x40:
        fail("%s: err set, cause=%d: %s" % (who, rec[10] & 7, rec.hex()))
    got_cookie = int.from_bytes(rec[12:16], "little")
    if got_cookie != cookie:
        fail("%s: cookie 0x%08x != 0x%08x" % (who, got_cookie, cookie))
    got_len = int.from_bytes(rec[8:10], "little") & 0x3FFF
    if got_len != length:
        fail("%s: len %d != %d" % (who, got_len, length))


def poll_reg(reg, mask, want, what, tries=200000):
    for _ in range(tries):
        if rd(reg) & mask == want:
            return
        time.sleep(0.00005)
    fail("%s: reg 0x%x stuck at 0x%08x" % (what, reg, rd(reg)))


def poll_shadow(pbase, off, want, what, tries=200000):
    for _ in range(tries):
        civac(pbase)
        if int.from_bytes(pa_rd(pbase, off, 4), "little") >= want:
            return
        time.sleep(0.00005)
    fail("%s: shadow stuck at %d" % (what, int.from_bytes(pa_rd(pbase, off, 4), "little")))


# --- NIC window magic + GT defaults + link-up ---
if rd(NIC + NIC_MAGIC_OFF) != 0x4E4B4C4E:
    fail("NKLN magic missing at 0xC000: 0x%08x" % rd(NIC + NIC_MAGIC_OFF))

wr(MACPHY + SERDES_CTRL, 0x00000F00)   # KR260 gearbox bit-order [11:8]
wr(MACPHY + GT_ANALOG,   0x00063000)   # maincursor=0x0C, diffctrl=0x0C
poll_reg(MACPHY + GT_STATUS, 0x1F, 0x1F, "gt_status")
wr(MACPHY + MAC_CTRL, 0x3)             # tx_en | rx_en
poll_reg(NIC + NIC_STATUS, 0x20, 0x20, "link_up")
print("link up: status=0x%08x" % rd(NIC + NIC_STATUS))
time.sleep(0.001)          # RS fault hysteresis

# --- program both queue pairs (queue 0): SQ ring, CQ ring, CQ shadow ---
for win, sq_pa, cq_pa, sh_pa in ((Q, TXSQ_PA, TXCQ_PA, SH_PA),
                                 (RQ, RXSQ_PA, RXCQ_PA, SH_PA + 0x40)):
    wr(win + SQ_BASE_LO, sq_pa & 0xFFFFFFFF)
    wr(win + SQ_BASE_HI, sq_pa >> 32)
    wr(win + SQ_TAIL, 0)
    wr(win + CQ_BASE_LO, cq_pa & 0xFFFFFFFF)
    wr(win + CQ_BASE_HI, cq_pa >> 32)
    wr(win + CQ_HEAD, 0)
    wr(win + CQ_WB_LO, sh_pa & 0xFFFFFFFF)
    wr(win + CQ_WB_HI, sh_pa >> 32)

# clear rings + shadows, post RX free buffer + TX descriptor
pa_wr(TXSQ, 0, bytes(4096)); pa_wr(TXCQ, 0, bytes(4096))
pa_wr(RXSQ, 0, bytes(4096)); pa_wr(RXCQ, 0, bytes(4096))
pa_wr(SH, 0, bytes(0x80))
payload = bytes((i * 7 + 3) & 0xFF for i in range(FRAME_LEN))
pa_wr(PL, O_TX, payload)
pa_wr(PL, O_RX, b"\xaa" * 256)
pa_wr(RXSQ, 0, rx_descr(PL_PA + O_RX, RX_COOKIE))
pa_wr(TXSQ, 0, tx_descr(PL_PA + O_TX, FRAME_LEN, TX_COOKIE))
for p in (_txsq_pg, _txcq_pg, _rxsq_pg, _rxcq_pg, _pl_pg, _sh_pg):
    cvac(ctypes.addressof(ctypes.c_char.from_buffer(p)))

# --- ARM both queues (op 1), then publish tails ---
wr(RQ + Q_CTL, 1)
wr(Q + Q_CTL, 1)
wr(RQ + SQ_TAIL, 1)        # 1 RX free buffer
wr(Q + SQ_TAIL, 1)         # 1 TX descriptor

# --- TX completion (CQ shadow tail) ---
poll_shadow(SH, 0x00, 1, "TX CQ shadow")
civac(_txcq_pg)
check_cpl(pa_rd(TXCQ, 0, 16), TX_COOKIE, FRAME_LEN, "CQ0")
print("TX completion OK")

# --- RX completion + payload ---
poll_shadow(SH, 0x40, 1, "RX CQ shadow")
civac(_rxcq_pg)
civac(_pl_pg)
check_cpl(pa_rd(RXCQ, 0, 16), RX_COOKIE, FRAME_LEN, "CQ1")

got = pa_rd(PL, O_RX, FRAME_LEN)
if got != payload:
    fail("RX payload mismatch:\n got %s\nwant %s" % (got.hex(), payload.hex()))
print("RX payload OK: %dB byte-identical" % FRAME_LEN)

# --- QIRQ bits + health ---
if not (rd(Q + Q_IRQ) & 0x1):
    fail("TX QIRQ not set: 0x%08x" % rd(Q + Q_IRQ))
if not (rd(RQ + Q_IRQ) & 0x1):
    fail("RX QIRQ not set: 0x%08x" % rd(RQ + Q_IRQ))
st = rd(NIC + NIC_STATUS)
if rd(Q + Q_ERR) != 0:
    fail("TX QERR: 0x%08x" % rd(Q + Q_ERR))
if rd(RQ + Q_ERR) != 0:
    fail("RX QERR: 0x%08x" % rd(RQ + Q_ERR))

print("PASS: NIC closed loop (SQ0->MAC->loopback->RX->CQ1), "
      "link=0x%02x qirq TX/RX set" % (st & 0x3F))
