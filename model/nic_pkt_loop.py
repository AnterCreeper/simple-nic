#!/usr/bin/env python3
"""nkl-nic AF_PACKET loop test: send N raw frames out the interface and
receive them back through the hardware fabric loopback (PL serdes
loop). Exercises the kernel TX path (ndo_start_xmit -> SQ0 -> mover ->
MAC) and the kernel RX path (MAC -> ibuf -> mover -> CQ1 -> NAPI ->
netif).

Usage: sudo python3 nic_pkt_loop.py [iface] [count]
"""

import socket
import struct
import sys
import time

IFACE = sys.argv[1] if len(sys.argv) > 1 else "eth2"
COUNT = int(sys.argv[2]) if len(sys.argv) > 2 else 16
ETHERTYPE = 0x88B5   # local experimental

s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW,
                  socket.htons(ETHERTYPE))
# raise the global cap first (SO_RCVBUFFORCE silently no-ops here),
# then the per-socket buffer: the HW loops at line rate and a slow
# python drain must not look like packet loss
with open("/proc/sys/net/core/rmem_max", "w") as f:
    f.write("16777216\n")
s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 16 * 1024 * 1024)
s.bind((IFACE, 0))
s.settimeout(2.0)

mac = bytes.fromhex(open(f"/sys/class/net/{IFACE}/address").read()
                    .strip().replace(":", ""))

sent = []
for i in range(COUNT):
    payload = ("nkl-nic-loop-%04d" % i).encode().ljust(46, b".")
    frame = mac + mac + struct.pack(">H", ETHERTYPE) + payload
    s.send(frame)
    sent.append(frame)

got = 0
deadline = time.time() + 5.0
while got < COUNT and time.time() < deadline:
    try:
        frame = s.recv(2048)
    except socket.timeout:
        break
    if frame[12:14] != struct.pack(">H", ETHERTYPE):
        continue
    if frame == sent[got]:
        got += 1
    else:
        print("frame %d mismatch:\n got %s\nwant %s" %
              (got, frame.hex(), sent[got].hex()))
        sys.exit(1)

if got != COUNT:
    print("FAIL: %d/%d frames looped" % (got, COUNT))
    sys.exit(1)
print("PASS: %d/%d frames looped through hardware byte-identical"
      % (got, COUNT))
