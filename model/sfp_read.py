#!/usr/bin/env python3
"""Read an SFP+ module EEPROM (SFF-8472, A0h) through the simple-nic
PL i2c-host (regmap at UIO /dev/uio4, see assets/i2c-host README)."""

import ctypes
import mmap
import os
import sys

UIO = sys.argv[1] if len(sys.argv) > 1 else "/dev/uio4"

CTRL = 0x00
DIV = 0x04
TIMEOUT = 0x08
STATUS = 0x0C
PROGRESS = 0x10
IRQ_STATUS = 0x14
TX_FIFO = 0x1000
RX_FIFO = 0x1004

ENT_READ = 1 << 8
ENT_RESTART = 1 << 9
ENT_STOP = 1 << 10

fd = os.open(UIO, os.O_RDWR | os.O_SYNC)
m = mmap.mmap(fd, 0x10000, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
base = ctypes.addressof(ctypes.c_char.from_buffer(m))


def rd(off):
    # single 32-bit load/store: struct.pack_into issues multiple partial
    # stores on this platform, which would split one register write into
    # several AXI transactions (fatal for the trigger-only TX_FIFO row)
    return ctypes.c_uint32.from_address(base + off).value


def wr(off, val):
    ctypes.c_uint32.from_address(base + off).value = val


def push(entry):
    for _ in range(100000):
        if ((rd(STATUS) >> 8) & 0xFF) < 16:
            wr(TX_FIFO, entry)
            return
    raise TimeoutError("TX FIFO never drained")


def pop_all():
    out = []
    while True:
        v = rd(RX_FIFO)
        if not (v & (1 << 8)):
            return out
        out.append(v & 0xFF)


# reset the engine first: a crashed run can leave it halted mid-byte
wr(CTRL, 0x0)
# configure then enable (ENABLE=1 must be its own CTRL write)
wr(DIV, 500 | (500 << 16))      # 100 kHz @ 100 MHz
wr(TIMEOUT, 100000)             # 1 ms stretch timeout
wr(IRQ_STATUS, 0x3F)            # W1C any stale status
wr(CTRL, 0x1)
# bus recovery: an aborted transaction can leave the slave holding SDA.
# The input spike filter is forced to 1 while ENABLE=0, so SCL_IN/SDA_IN
# read a fake 1 immediately after enable; wait for the filter to settle
# (SPIKE_FILTER=32 clk @ 100 MHz = 0.32 us, use 5 ms) before trusting it.
import time as _time
_time.sleep(0.005)
if not (rd(STATUS) & 0xC0) == 0xC0:
    wr(CTRL, 0x1 | 0x8)         # BUS_CLEAR: clock SCL <=9x then STOP
    for _ in range(10000):
        if (rd(STATUS) & 0xC0) == 0xC0:
            break
    wr(IRQ_STATUS, 0x3F)
st = rd(STATUS)
print("STATUS=0x%08x (after ENABLE%s)" % (st, "+BUS_CLEAR" if st & 0xC0 != 0xC0 else ""))

def run_batch(entries, drain=None):
    """Run a batch; for long reads pass drain=[] to pop RX mid-batch
    (the engine stalls SCL when the RX FIFO is full)."""
    done_prev = (rd(STATUS) >> 24) & 0xFF
    wr(IRQ_STATUS, 0x3F)
    ei = 0
    import time
    t0 = time.time()
    while time.time() - t0 < 2.0:
        if drain is not None:
            drain.extend(pop_all())
        while ei < len(entries) and ((rd(STATUS) >> 8) & 0xFF) < 16:
            wr(TX_FIFO, entries[ei])
            ei += 1
        if ei == len(entries) and ((rd(STATUS) >> 24) & 0xFF) != done_prev:
            break
    else:
        raise TimeoutError("batch never completed")
    if drain is not None:
        drain.extend(pop_all())
    return rd(IRQ_STATUS)

# probe 0x50
irq = run_batch([0x50 << 1 | ENT_STOP])
print("probe 0x50: IRQ_STATUS=0x%02x" % irq)
if irq & 0x02:
    print("NACK: no SFP EEPROM at 0x50 (module present? correct cage?)")
    sys.exit(2)

# sequential read 256 bytes from A0h offset 0 (single-byte addressing)
entries = [0x50 << 1, 0x00, (0x50 << 1 | 1) | ENT_RESTART]
entries += [ENT_READ | (ENT_STOP if i == 255 else 0) for i in range(256)]
data = []
irq = run_batch(entries, drain=data)
print("read irq=0x%02x, %d bytes" % (irq, len(data)))
for base in range(0, len(data), 16):
    chunk = data[base:base + 16]
    hexs = " ".join("%02x" % b for b in chunk)
    text = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
    print("%04x  %-47s  %s" % (base, hexs, text))

wr(IRQ_STATUS, 0x3F)
import sys as _sys
_sys.stdout.flush()
os._exit(0)  # skip ctypes/mmap teardown (segfaults on this platform)
