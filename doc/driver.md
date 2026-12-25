# Linux driver (`driver/nkl_nic.c`)


- **Queues**: 4 TX (256-deep rings, GIC SPI 121–124) and 4 RX (512-deep,
  SPI 125–128), per-queue NAPI, `irq_set_affinity_hint` pins queue `q`'s
  TX and RX IRQs to CPU `q`, BQL, and `ndo_poll_controller` for netpoll.
  XPS (`tx_xps`, default on) makes CPU `(q+1)%4` the only producer of TX
  queue `q`: one producer per queue keeps multi-stream TX even, and the
  one-core stagger keeps a single stream's sender off the core that runs
  its TX completion (a 1:1 map saturated that core: MTU 1500 `-P1`
  2.13 Gbps vs 3.16 staggered, MTU 8972 4.77 vs 6.44). `nkl_stop()` does
  not issue `QCTL RESET`, so PL and SW cursors stay in lockstep across
  down/up; `probe()` returns `-EBUSY` if cursors are non-zero (reload the
  app instead of rmmod/insmod).
- **Coherency**: the DT node deliberately omits `dma-coherent` (CCI-400
  snoop is off in this boot firmware), so rings allocate non-cacheable.
  Frame buffers use per-queue `page_pool` (zero-copy RX) with streaming
  DMA sync at each ownership handoff.
- **Offloads**: `NETIF_F_HW_CSUM` (ordered-rule TX replacement, including gather),
  `NETIF_F_RXCSUM` (PL raw sum plus VLAN/L3/L4 classification, software
  fallback), `NETIF_F_SG` (unlocks software GSO), `max_mtu = 8972`. `rx_recover` stays off (in-place RX recovery is not
  safe to arm automatically). `tx_gather` is **on** — it is the zero-copy
  path: every skb piece is mapped straight to the DMA instead of being
  copied into a bounce buffer, and it is the normal path, not an exotic
  one (a plain 1 MiB `write()` TCP stream hands over ~2.3 pieces/frame:
  7578 frames / 17180 records for 64 MiB). Verified on this bitstream
  with 64 MiB transfers, md5 identical at both ends. The old "multi-record
  TX corrupts payloads" warning described the pre-consolidation design;
  `sendfile`/`MSG_ZEROCOPY` on this driver happen to produce linear skbs,
  which is why a gather test can look linear and prove nothing.
  Gather applies only to skbs of at least `tx_gather_min` (default 2048 B).
  Software-GSO 1500 B frames (66 B head + unaligned 1448 B frag) split into
  3–4 records each, which shrank the 256-slot ring to ~65–80 frames and
  pushed TX completion into `ksoftirqd`. One bounce record per short frame
  took MTU 1500 `-P1` TX from 1.71 to 3.17 Gbps.
- **TX doorbell / completion**: `Q_SQ_TAIL` is written once per
  `netdev_xmit_more()` batch (`nkl_tx_commit`). The batch is flushed
  early when the ring is within `NKL_TX_MAX_SEG` of full and on every
  drop/busy/pause path (`nkl_tx_flush_db`), so a deferred tail is never
  stranded. Completion takes one `dma_rmb()` per shadow read, frees
  through `napi_consume_skb()`, and skips the CQ-head write when nothing
  completed. The `tx_*`/`rx_segs` diagnostic counters are per queue, so
  the cores no longer share one statistics cacheline.
- **Carrier**: no link-change IRQ, so a 1 s delayed work polls
  `NIC_STATUS[5]` and drives `netif_carrier_on/off`.

Driver-only TX tuning, measured 2026-12-23 on the PHV-RSS bitstream, KR260 ↔
a test peer, iperf3 8 s (no bitstream change):

| MTU | TX `-P1` | TX `-P4` | TX `-P8` | RX `-P1` | RX `-P4` | RX `-P8` |
|---|---:|---:|---:|---:|---:|---:|
| 1500, before | 1.71 | 4.06 | 3.80 | 3.38 | 4.29 | 4.25 |
| 1500, after | **3.17** | **5.25** | **4.68** | 3.38 | 4.32 | 3.69 |
| 8972, after | **6.47** | 9.54 | 9.42 | 4.73 | 6.77 | 7.37 |

Trade-off: staggered XPS takes jumbo multi-stream TX from ~9.89 to
9.2–9.7 Gbps (1:1 XPS keeps 9.89 but drops jumbo `-P1` to 4.77). RX is
unchanged within run-to-run noise.

Pre-consolidation baseline for reference (2026-12-04, 16-byte register
stride): TX 4.28 / 6.03 Gbps (`-P1` / `-P4`), RX 2.85 / 2.92 / 2.88 Gbps
(`-P1` / `-P4` / `-P8`).

Measured **2026-12-23** on the PHV-time RSS bitstream (`1595f5ef4935e925af5b10cf0671ab94`)
with exact same-bitstream A/B comparison (`rss_enable=1` `STEER_CTRL=0x033FFFF1`
vs `rss_enable=0` `STEER_CTRL=0x00000000`), peer = test host (`192.0.2.1`,
MTU 9214) through the Core switch (RTT ~0.23 ms):

| Direction / Mode | MSS 8900 `-P1` | MSS 8900 `-P4` | MSS 8900 `-P8` | MSS 1400 `-P1` | MSS 1400 `-P4` |
|---|---|---|---|---|---|
| **RX RSS ON (2026-12-23)** | **5.21 Gbps** (4,273 retr) | **6.84 Gbps** (28,378 retr) | **7.37–7.44 Gbps** (42,463 retr) | **3.23 Gbps** (10,199 retr) | **4.38 Gbps** (16,461 retr) |
| RX RSS OFF A/B (same bit) | 3.80 Gbps (4,025 retr) | 6.22 Gbps (29,401 retr) | 7.00 Gbps (42,487 retr) | 0.925 Gbps (11,446 retr) | 1.32 Gbps (25,945 retr) |
| **RSS A/B Gain** | **+37.1 %** | **+10.0 %** | **+5.3–6.3 %** | **+249 % (3.49×)** | **+232 % (3.32×)** |
| **TX RSS ON (2026-12-23)** | **5.88 Gbps** (0 retr) | **9.90 / 9.89 Gbps** (63 retr) | — | — | — |
| TX (`tx=on`, 2026-12-22) | 6.10 Gbps (0 retr) | 9.87–9.89 Gbps | 9.10–9.53 Gbps | 1.56–1.86 Gbps | 2.80–3.66 Gbps |
| TX (`tx=off` A/B, 2026-12-22) | 4.57 Gbps | — | 7.74 Gbps | 2.10 Gbps | 2.30 Gbps |
| RX baseline (2026-12-22, RR) | 3.57 Gbps (4,018 retr) | 6.34 Gbps | 7.09 Gbps | 0.93 Gbps | 1.33 Gbps |
| TX / RX baseline (2026-12-09) | 4.05 / 3.99 Gbps | — | 8.24 / 7.01 Gbps | 2.46 / 0.93 Gbps | 4.69 / 1.30 Gbps |

**Flow-pinning & GRO proof (2026-12-23, `ethtool -S eth2` + `nstat`):**

- **Single-flow pinning**: during `iperf3 -R -M 8900 -P1`, `rxq3` received
  `+732,318` of `732,332` host packets (**99.998 %** on one queue; `+13`
  control packets on `rxq1`, `rx_pl_rss_fallback = 0`). During `iperf3 -R -M 1400 -P1`,
  **99.9995–100.00 %** landed on one RX queue (`+2,907,361` / `+3,395,408`).
- **Multi-flow spread**: during `-M 8900 -P8`, flows distributed across all
  four RX queues (`rxq0 +157,916`, `rxq1 +235,993`, `rxq2 +296,231`,
  `rxq3 +346,325`, `rx_pl_rss_fallback = 0`).
- **GRO & TCP out-of-order (OFO) impact**:
  - **M1400 `-P1`**: `TcpExtTCPOFOQueue` dropped **-96.9 %**
    (`580,566 → 18,215`), GRO coalescing jumped from **1.00× → 24.4×**
    (`3,395,408` wire pkts → `139,154` `TcpInSegs`), driving the **3.49×**
    speedup (`0.925 → 3.23 Gbps`).
  - **M8900 `-P1`**: `TcpExtTCPOFOQueue` dropped **-91.9 %**
    (`204,203 → 16,531`), GRO jumped **1.00× → 2.12×**, driving **+37.1 %**
    (`3.80 → 5.21 Gbps`).
  - **M8900 `-P8`**: `TcpExtTCPOFOQueue` dropped **-55.8 %**
    (`326,834 → 144,366`), GRO jumped **1.00× → 1.86×**.
- **64 MiB bidirectional TCP MD5 & 60 s bidirectional jumbo soak**
  (`-M 8900 -P4 --bidir -t 60`): both 64 MiB MD5 transfers matched
  bit-for-bit; the 60 s soak sustained **10.46 Gbps aggregate**
  (**6.47 Gbps TX + 3.99 Gbps RX**, 73.1 GB total across 6.22M TX frames /
  12.9M scatter segments and 4.33M MAC RX frames) with **zero**
  `TcpInCsumErrors`, **zero** `mac_rx_err_frames`, **zero** `dma_err`/
  `sq_err`, **zero** `rxq*_dropped`, **zero** `rx_pl_rss_fallback`, and a
  clean `dmesg`.

## Where the CPU and hardware actually bottleneck (2026-12-23)

`perf record -a -F 999` + `mpstat -P ALL` + `ethtool -S` (`mac_rx_frames`
minus `sum(rxq*_packets)`) during peak RSS-ON RX (plus 2026-12-22 TX for
comparison):

| TX `-M 8900 -P4` (9.89 Gbps) | | RX RSS `-M 8900 -P1` (4.83–5.21 Gbps, CPU1 98.3% busy) | | RX RSS `-M 8900 -P8` (7.44 Gbps, **all 4 CPUs 24.6% idle**) | |
|---|---|---|---|---|---|
| `do_csum` | **16 % → 0.0 %** | `__arch_copy_to_user` | 24.92 % | `__arch_copy_to_user` | 21.13 % |
| `__arch_copy_from_user` | 17.49 % | `_raw_spin_unlock_irqrestore` | 8.19 % | `_raw_spin_unlock_irqrestore` | 6.67 % |
| `nkl_tx_complete` | 13.19 % | `nkl_rx_poll` | 8.13 % | `nkl_rx_poll` | 6.59 % |
| `__pi_clear_page` | 7.04 % | `__pi_dcache_inval_poc` | 4.55 % | `finish_task_switch` | 6.42 % |
| `__pi_dcache_clean_poc` | 5.59 % | `tcp_gro_receive` + `inet/dev_gro` | 3.09 % | `__pi_dcache_inval_poc` | 2.70 % |
| `memmove` (128 B gather) | 3.85 % | `eth_type_trans` | 1.32 % | `tcp_gro_receive` | 0.94 % |

**Exact bottleneck separation after TX checksum offload + PHV-time RSS:**

1. **TX jumbo (`9.89 Gbps` at `-P4`)** hits the **10GbE wire ceiling**;
   single-stream TX (`5.88–6.10 Gbps`) is single-core A53 copy/completion
   bound (`do_csum` is eliminated).
2. **Single-stream RX (`5.21 Gbps` M8900, `3.23 Gbps` M1400)** is now
   **single-core Cortex-A53 NAPI + copy bound** (CPU 1 at 98.3 % busy on
   M8900 and 95.4 % busy / 93 % softirq on M1400, while CPUs 0/2/3 sit
   41–99 % idle). RSS eliminated the 4-queue GRO/OFO penalty completely.
3. **Multi-stream jumbo RX (`7.37–7.44 Gbps` at `-P8`)** is **no longer
   CPU-bound**: all four cores still have **19–30 % idle (24.6 % avg)**
   and `rxq*_dropped = 0`, `rx_pl_rss_fallback = 0`. Instead,
   `mac_rx_frames - sum(rxq*_packets)` matches TCP sender retransmits
   almost 1-for-1 (`4,902` drops vs `4,902` retr on `-P1`; `52,893` drops
   vs `52,887` retr on `-P8`). At 10 Gbps, the **32 KiB `eth-ibuf` pool**
   holds only **3.6 jumbo frames (25.6 µs)**, so whenever a 10GbE burst
   momentarily outruns the shared `S_AXI_HP0_FPD` 128-bit @ 100 MHz DMA
   ceiling (1.59 GB/s peak read probe) and single-threaded `nic_rx_mover`
   drain (sharing HP0 with TX ACKs and SQ/CQ ring traffic), non-backpressurable
   `rx_axis` drops frames at `eth-ibuf` admission and TCP congestion
   control caps aggregate RX at ~7.4 Gbps. Raising multi-stream jumbo RX
   toward 9.5+ Gbps requires a larger `eth-ibuf` URAM depth (e.g. 64–128 KiB)
   and/or IEEE 802.3x PAUSE / wider HP0 bandwidth (or moving `clk_pl_0`
   above 100 MHz).

Measured RX ceiling split with `rx_drop=1` (driver consumes completions and
reposts buffers, but builds no skb and never reaches the stack): an 8900 B
UDP flood at 8.99 Gbps from the peer host arrived as 1.19 M frames in 10 s
(~8.5 Gbps) with zero drops, against 7.01 Gbps with the full stack. So the
PL + driver floor is at line rate and the 7 Gbps is the stack/application —
no RTL or driver change moves it.

TX is bounded by the sending application (one A53 at ~93%) until per-queue
IRQ affinity spreads flows; RX is bounded by host per-packet work, not by
the PL. `ethtool -t` runs an AXI probe: on the consolidated map and
`S_AXI_HP0_FPD` it measures 128 B reads at 330–350 ns (min 33 / avg 34 /
max 35 in 10 ns units, n=64, all in the 2^6 bucket) and read bandwidth
361 MB/s at depth 1, 1583 MB/s at depth 8, 1595 MB/s at depth 32 (2026-12-09,
exactly the old numbers — the DMA wall did not move).
