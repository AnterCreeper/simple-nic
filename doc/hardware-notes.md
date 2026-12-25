# Hardware notes, benchmarks and bring-up log

## Verified on hardware

- **2026-11-23** — full 256-byte SFF-8472 EEPROM dump from a Finisar
  FTLX8571D3BCL (10G SR) through `i2c-host` on the carrier `sfp_iic` bus.
- **2026-12-03** — 10GBASE-R through the SFP+ cage (GTH quad 224 lane 2,
  `X0Y6`) to an Arista 7050QX 10G lane: 64 B through 8972 B frames,
  300-frame bursts, zero loss, zero errors at both ends.
- **2026-12-04** — iperf3 throughput and `ethtool -S/-d/-t/-m` on the
  netdev (numbers below).
- **2026-12-09** — the consolidated register layer on board: `make gen` /
  `make bit` clean (64K aperture, `S_AXI_HP0_FPD`), probe on the 4-byte
  stride map, link up, ICMP 20/20 to the Core peer, `ethtool -S/-d/-t/-m`
  (SFP+ EEPROM through the 2-row FIFO page), and the retired windows read
  0 (`0x8000`, `0x1008`).
- **2026-12-22** — `simple-nic` with `eth-ebuf` dynamic 2-byte TX checksum
  offload (`NETIF_F_HW_CSUM`) and `eth-ibuf` 4-rule × 16 B programmable RX
  header extraction: `make gen` / `make bit` clean with timing met across
  all domains (`WNS = +0.233 ns`, `TNS = 0.000 ns`, `WHS = +0.010 ns`,
  36,926 LUT / 36,088 FF / 24 RAMB36 + 2 RAMB18 / 4 URAM / 1 DSP), clean
  probe on KR260 (`6.8.0-1036-xilinx`), `ethtool -t/-d/-m/-S/-k` pass
  (`tx-checksumming: on`, `rx-checksumming: on`), 64 MiB bidirectional TCP
  MD5 match with gathered TX frames (`tx_segs / tx_frames ~ 1.7–1.9`),
  **9.89 Gbps** jumbo TX (`-P4`, full 10GbE wire rate; `do_csum` eliminated
  from 16 % → 0 %), and a clean 60 s jumbo + 15 s std-MTU bidirectional
  soak (28.8M TX / 13.3M RX frames, zero `TcpInCsumErrors`, zero
  `mac_rx_err_frames`, zero `dma_err`/`sq_err`, zero drops).
- **2026-12-23** — PHV-time L3/L4 RSS flow-affinity steering (`eth-ibuf`
  50 B extraction into 472-bit `rd_phv`, Woo & Park symmetric Toeplitz
  `0x6D5A` hash, 4 programmable `EXTRACT[0..3]` windows, deadlock-free RR
  fallback counter `RSS_FALLBACK_CNT` at `0xC050`, balanced TX checksum
  adder tree, and live `ethtool -N/-n` `GRXFH`/`SRXFH` control): `make gen`
  / `make bit` clean with improved timing across all domains
  (`WNS = +0.354 ns`, `TNS = 0.000 ns`, `WHS = +0.010 ns`, 47,094 LUT /
  37,872 FF / 21 RAMB36 + 1 RAMB18 / 4 URAM / 1 DSP). Verified on KR260
  against a peer host: **99.998–100.00 % single-flow queue pinning** (`rx_pl_rss_fallback = 0`),
  **+249 % (3.49×)** std-MTU RX `-P1` (`0.925 → 3.23 Gbps`, `24.4×` GRO,
  `-96.9 %` TCP OFO), **+232 % (3.32×)** std-MTU RX `-P4`
  (`1.32 → 4.38 Gbps`), **+37.1 %** jumbo RX `-P1` (`3.80 → 5.21 Gbps`,
  `-91.9 %` TCP OFO), **7.37–7.44 Gbps** jumbo RX `-P8` across all 4 RX
  queues, **9.90 / 9.89 Gbps** jumbo TX `-P4` intact, 64 MiB bidirectional
  TCP MD5 match, and a clean 60 s bidirectional jumbo soak (**10.46 Gbps**
  aggregate: 6.47 Gbps TX + 3.99 Gbps RX, 73.1 GB, zero checksum/MAC/DMA/SQ
  errors, zero `rxq*_dropped`, zero `rx_pl_rss_fallback`).

- **2026-12-24** — ordered-rule PHV replacement/extraction integration:
  ebuf uses one two-byte rule with per-frame base offset and a registered
  final-beat checksum value; ibuf uses balanced parallel header capture.
  Final RTL passes all 8 integration tests; Vivado closes all clocks with
  setup WNS **+0.503 ns**, TNS 0, 42,023 logic LUT / 37,222 registers /
  22.5 BRAM tiles / 4 URAM. Bitstream SHA-256
  `5f0267781f91eaa71f752e4d79435fe3e0bf8be182cd02d6563cd6dcd7adfcb1`.
  On KR260, `ethtool -t` passed and both checksum offloads were enabled;
  ICMP was 20/20 to the peer host (0.223 ms average). Jumbo TCP `-P4` transferred
  10.5 GiB TX at **8.97 Gbps** and 8.24 GiB RX at **7.08 Gbps**, with zero
  TCP/IP checksum errors, MAC RX errors, DMA/SQ errors, or netdev drops.

> **Status (2026-12-24)**: the ordered-rule PHV integration is built,
> timing-closed, and running on KR260. The 2026-12-24 measurements above
> are the current evidence; older throughput and resource numbers below
> are historical baselines. Remaining work is listed under "Open items".


## Hardware gotchas (active platform constraints)

1. **PS GP0 width is boot-time, not bitstream-time.** The Kria boot firmware
   configures `HPM0_FPD` as 128-bit; the BD must set
   `PSU__MAXIGP0__DATA_WIDTH = 128` or reads at `addr[3:2] != 0` return 0.
2. **Tristate only infers at the top level.** Split open-drain I2C into
   `i`/`oe` pins inside the BD and instantiate `IOBUF`s in
   `simple_nic_kr260_top.v`; an in-module `1'bz` becomes a plain OBUF and
   the line reads 0.
3. **Avoid partial stores on trigger rows.** `struct.pack_into` on the mmap
   emits several AXI writes on ARM64; use one `ctypes.c_uint32` store for
   `TX_FIFO`.
4. **`i2c-host` RX FIFO is 16 deep and stalls SCL when full.** Drain
   mid-batch for reads longer than 16 bytes (`model/sfp_read.py`).
5. **The I2C input filter reads a fake 1 right after `ENABLE`.** Wait at
   least the filter depth (32 `clk`; use 5 ms) before trusting
   `STATUS.SCL_IN/SDA_IN`, then issue `CTRL.BUS_CLEAR` if SDA is low.
6. **CCI-400 snoop is off in the stock Kria boot firmware.** DMA targets
   `S_AXI_HP0_FPD`; userspace tests must `dc cvac` before PL reads and
   `dc civac` before CPU reads, and must not write device-owned lines.
7. **ZynqMP PL-PS interrupts are GIC SPI 121–128 / 136–143**, not the
   Zynq-7000 61+ numbering (DT `<0 89+c 4>`).
8. **Board scripts reading `/proc/self/pagemap` require root**; non-root
   reads PFN 0 and DMA targets physical address 0.
9. **An interrupted `make bit` leaves a stale local `.bit.bin`** while
   Vivado keeps running on `BUILD_HOST`. Compare md5 with the remote before
   `make deploy`.
10. **A GT LOC constraint that matches nothing fails silently.** Filter
    `REF_NAME =~ GTHE4_CHANNEL_X0Y6` and error out unless exactly one
    channel matches. `PRIMITIVE_TYPE` matches no cells at constraint-read
    time (Vivado 12-180) and the channel auto-places on the wrong lane
    while on-chip loopback still passes.
11. **The KR260 `gt_10ge` gearbox is MSB-first vs `phy10` LSB-first.** Write
    `SERDES_CTRL=0x0F00` and `GT_ANALOG=0x0006_3000`, wait for
    `GT_STATUS[4:0]==0x1F`, then enable `MAC_CTRL`. Block lock alone cannot
    detect a bit-order mismatch, and GT loopbacks cancel it.
12. **The management network (`eth1`) hijacks `eth2` test traffic** through
    ICMP redirects and DHCP routes. Check `ip route get <dst>` or use
    `AF_PACKET` raw frames.
13. **`RING_DEPTH * 16` must stay under 16384.** `pcie_sq_engine` clamps the
    ring-end padding to 14 bits, so a 1024-record ring wraps to a
    zero-length fetch. TX uses 256, RX uses 512.
14. **`IDLE_FLUSH` is asymmetric on purpose.** TX 12800 cycles (128 µs)
    batches completions; RX must stay at 64 or completion latency collapses
    the TCP receive window.
15. **Clause-45 `1.1.2` / `3.1.2` / `3.33.15` are latching.** Read twice
    after link-up to clear the latched fault bit.
16. **Icarus accepts multi-statement function bodies, Vivado 2022.2 does
    not.** A `function` with more than one statement must be wrapped in
    `begin`/`end` (`Synth 8-2371: multiple statement function/task without
    begin/end not supported in this mode of Verilog`); the sim is not a
    gate for this.
17. **`xmutil loadapp` can silently no-op, and reloading around a loaded
    module can hang the PS.** Two separate traps, both seen on 2026-12-09:
    - If the `fpga-region` still has an overlay applied, `loadapp` reports
      "Loaded with slot_handle 0" while dmesg shows `Region already has
      overlay applied` + notifier error `-22`, and the PL keeps the
      previous image. On a fresh boot `loadapp` can also fail outright
      (`Load Error: -1`). Always `xmutil unloadapp` (verify `listapps`
      shows `-1`) before `loadapp`, and prove the image by reading a
      register only the new one answers (`0x8000 == 0`, `0xC000 == "NKLN"`).
    - Program the PL **before** the module can probe, i.e. `loadapp` then
      `insmod`. Two board hangs (hard, nothing flushed to `kern.log` — the
      power had to be cycled) happened when the module was already loaded
      across a reload: `insmod` → `loadapp`, and `rmmod`/`insmod` on a PL
      whose cursors were stale followed by link up/down. The probe guards
      on stale cursors, but a reload around a live module does not. Later
      occurrences also happened *after* a clean `loadapp` → `insmod`, so
      the ordering rule is necessary but not sufficient.
18. **A hard hang + power cut can truncate files that were just written.**
    After the 2026-12-09 hangs, `nkl_nic.ko` on the board came back as a
    0-byte file (ext4 delayed allocation, power cut before writeback). A
    0-byte `.ko` is *newer* than its sources, so `make` happily skips the
    relink and `insmod` then fails with `Invalid parameters` (EINVAL).
    After every power-cycle: check the size and `rm -f nkl_nic.ko nkl_nic.o`
    before rebuilding.
19. **Kernel log over UDP is the non-invasive way to see a hang.**
    `modprobe netconsole netconsole=6666@<kria-ip>/eth1,6666@<host-ip>/ff:ff:ff:ff:ff:ff`
    plus `socat -u udp-recv:6666 -` on the host needs no cable and cannot
    reset the board. Two traps: `console_loglevel` is 4 by default, so
    level 4+ messages are never forwarded (`dmesg -n 8` first), and the
    last forwarded line is all you get — the 2026-12-09 hangs stop right
    after the probe line with no oops, which points at a PS/AXI lockup
    rather than a kernel fault.

## Resource footprint

Routed design, Vivado 2022.2 (`xck26-sfvc784-2LV-c`):

| Build | LUT | FF | RAMB36 | RAMB18 | URAM | DSP | WNS / WHS |
|---|---|---|---|---|---|---|---|
| 2026-12-09 (early baseline) | 32,281 (27.56 %) | 35,030 (14.95 %) | 21 | 3 | 4 | 1 | met |
| 2026-12-22 (`simple-nic` + TX/RX offload) | 36,926 (31.53 %) | 36,088 (15.41 %) | 24 | 2 | 4 | 1 | +0.233 ns / +0.010 ns |
| **2026-12-23 (`simple-nic` + PHV RSS)** | **47,094 (40.21 %)** | **37,872 (16.17 %)** | **21** | **1** | **4** | **1** | **+0.354 ns / +0.010 ns** |

All clocks meet timing on the 2026-12-23 routed build (`clk_pl_0` +0.354 ns,
`mac_clk` +1.742 ns, `rx_clk_i` +2.459 ns, `TNS = 0.000 ns`, 0/110,036
failing endpoints). Expanding `eth-ibuf` extraction to 50 B, widening the
PHV FIFO to 472 bits (mapped into LUTRAM/RAM64M8 by Vivado, reducing BRAM
tiles from 25 to 21.5), adding PHV-time L3/L4 Toeplitz RSS + 4 `EXTRACT`
windows, and replacing the TX checksum adder with a balanced tree added
+10,168 LUT and +1,784 FF while *improving* `clk_pl_0` WNS from +0.233 ns
to +0.354 ns with **0 additional URAM / DSP**.

2026-12-09 per-block breakdown for reference (Total LUT 32,281 / FF 35,030 / RAMB36 21 + RAMB18 3 + URAM 4 / DSP 1):

| Block | LUT | FF | RAMB36 | URAM |
|---|---|---|---|---|
| `dma_eng` (3R+5W AXI4 engine) | 5,890 | 4,456 | 5 | — |
| `u_qp_rx` (RX pair: SQ+CQ engines) | 5,103 | 7,585 | — | — |
| `u_qp_tx` (TX pair: SQ+CQ engines) | 4,941 | 7,591 | — | — |
| `tx_mover` (XLS core + wrapper) | 3,565 | 2,258 | 8 | — |
| `rx_mover` (XLS core + wrapper) | 3,216 | 1,967 | 8 | — |
| `macphy` (MAC + PCS + GT wrapper) | 3,108 | 2,148 | — | — |
| `shell` (`axil_regmap`, 228 rows) | 2,463 | 3,961 | — | — |
| `ibuf` | 1,210 | 1,168 | — (+1 RAMB18) | 2 |
| `ebuf` | 1,139 | 2,012 | — (+2 RAMB18) | 2 |
| `i2c-host` core | 631 | 589 | — | — |
| SmartConnect (1x1, PS control path) | 602 | 872 | — | — |
| `axil_cdc` (mac-domain bridge) | 349 | 412 | — | — |

Both buffers are parameterised identically (`--num-blocks 256 --block-words 8
--data-width 128 --max-frame-bytes 9000`, one 2-URAM payload macro each), so
the pools are symmetric. The one asymmetry is a pair of 256-deep lookup
tables: egress needs `ctx_ram` (per-frame context) and a `64x256` seal FIFO
in RAMB18 because a frame must be remembered until it is sealed and drained
by the MAC, while ingress keeps its four small tables (`ftab`, `id`, `rctx`,
`next`, ~40 LUTRAM each) in distributed RAM and only queues the `472x256`
PHV FIFO in a RAMB18. That also explains the FF split (ebuf 2,012 vs ibuf
1,168): the egress wrapper carries the seal/gearbox/poison state.

**K70T (41,000 LUT / 82,000 FF / 75 RAMB36 / 8 GTX) budget:** 79 % LUT and
73 % BRAM-equivalent (the four URAM288 are 32 RAMB36 on 7-series, so
21 + 1.5 + 32 ≈ 55 of 75). Comfortable means ≤ 60 % LUT, i.e. ~7,700 LUT
have to go. In size order the cuts are:

1. **Queue pairs 4 -> 2** (`NQ=2`): the two pairs are 10,044 LUT / 15,176 FF
   (31 % of the design). Halving the per-queue state also shrinks the shell
   (QP pages 64 -> 32 rows). ~-3,000 LUT. Costs RX/TX queue flexibility —
   and RX measured *better* with one queue, so this is mostly free on this
   workload.
2. **DMA engine ports 3R+5W -> 2R+4W** (fold the SQ/CQ shadow writebacks
   into one port): ~-1,000 LUT, touches the asset contract.
3. **Movers**: `NKL_TX_MAX_SEG` 8 -> 4, narrower segment tables, smaller
   record FIFOs: ~-1,000 LUT, needs the XLS cores re-generated and the sim
   suite re-run.
4. **Pools sized for the real MTU** (4 KB instead of 9 KB): URAM -> 16
   RAMB36-equivalent, i.e. BRAM ~55 -> ~40. Only valid if `max_mtu` drops.

Together that plausibly lands ~22-24k LUT (55-58 %) and ~40 RAMB36 (53 %),
which is the "comfortable" target. Nothing here affects 10G line rate; the
fixed cost (MAC/PCS/GT wrapper 3.1k, clocks, PS/SmartConnect) stays.

## Open items

Nothing in the datapath is known-broken. What is left, in order:

- **Intermittent hard hang at probe (6x on 2026-12-09).** Last message on
  netconsole is always the successful probe line, then silence and no oops
  — consistent with a PS/AXI lockup. Every occurrence needed a power cycle
  (the only remote option, a remote power switch). `loadapp` → `insmod` ordering is
  necessary but not sufficient. Next step is to reproduce it with netconsole
  attached and a register/`ethtool -S` snapshot on both sides of the first
  traffic burst; a UART would be faster but is considered too invasive.
- **Multi-stream jumbo RX ceiling (`7.4 Gbps` at `-P8` with 24.6 % CPU
  idle)**: PHV-time RSS eliminated the 4-queue GRO/OFO split (+249 % on
  M1400 `-P1`, +37 % on M8900 `-P1`), exposing the 32 KiB `eth-ibuf` pool
  (3.6 jumbo frames = 25.6 µs at 10 Gbps) + shared 128-bit @ 100 MHz
  `S_AXI_HP0_FPD` ceiling as the remaining multi-stream RX limiter
  (`mac_rx_frames - sum(rxq*_packets)` matches TCP retransmits 1-for-1).
  Increasing `eth-ibuf` URAM depth (64–128 KiB) or adding IEEE 802.3x PAUSE
  / higher HP0 clock is the next hardware lever.
- `generic-uio` overlay variant for `model/sfp_read.py` and
  `model/nic_loopback.py`; on the `nkl-nic` overlay the EEPROM path is
  `ethtool -m` (verified), and the closed loop needs `nic_pkt_loop.py` plus
  a peer.
- a soak with the on-board watchdog script (`nkl_watch.sh`, kept on the board,
  not in this tree) on the consolidated map — the wedges it guards predate the
  refactor.
- `rx_recover=1` was exercised (idle and loaded pause/resume, 7 cycles, no
  wedge) but stays off by default; enabling it needs a longer soak plus a
  recheck of one unexplained `ibuf_free = 258` reading.
- K70T fit: today 79 % LUT / 73 % BRAM-equivalent. Making it comfortable
  (~60 %) means cutting the RX queue count to 1-2, trimming the DMA engine
  ports, and dropping the URAM pools to BRAM — a deliberate project, not a
  tweak.
