# Linux driver (`driver/nkl_nic.c`)


- **Queues**: 4 TX (256-deep rings, GIC SPI 121–124) and 4 RX (512-deep,
  SPI 125–128), per-queue NAPI, `irq_set_affinity_hint` pins queue `q`'s
  TX and RX IRQs to CPU `q`, BQL, and `ndo_poll_controller` for netpoll.
  XPS (`tx_xps`, default on) makes CPU `(q+1)%4` the only producer of TX
  queue `q`: one producer per queue keeps multi-stream TX even, and the
  one-core stagger keeps a single stream's sender off the core that runs
  its TX completion (a 1:1 map saturates that core). `nkl_stop()` does
  not issue `QCTL RESET`, so PL and SW cursors stay in lockstep across
  down/up; `probe()` returns `-EBUSY` if cursors are non-zero (reload the
  app instead of rmmod/insmod).
- **NAPI / hard-IRQ deferral**: `nkl_nic_probe()` initializes
  `ndev->napi_defer_hard_irqs = 2` and `ndev->gro_flush_timeout = 20000`
  (20 µs) before `register_netdev()`; both remain runtime-tunable via
  `/sys/class/net/<dev>/napi_defer_hard_irqs` and
  `/sys/class/net/<dev>/gro_flush_timeout`. Both `nkl_tx_poll()` and
  `nkl_rx_napi_poll()` gate `enable_irq()` on the boolean return value of
  `napi_complete_done()`, keeping the hard IRQ masked whenever NAPI re-arms
  its deferral timer (avoiding broken deferral and imbalanced `enable_irq()`).
- **Coherency**: the DT node deliberately omits `dma-coherent` (CCI-400
  snoop is off in this boot firmware), so rings allocate non-cacheable.
  Frame buffers use per-queue `page_pool` (zero-copy RX) with streaming
  DMA sync at each ownership handoff.
- **Offloads**: `NETIF_F_HW_CSUM` (ordered-rule TX replacement, including gather),
  `NETIF_F_RXCSUM` (PL raw sum plus VLAN/L3/L4 classification, software
  fallback), `NETIF_F_SG` (unlocks software GSO), `max_mtu = 8972`. `rx_recover` stays off (in-place RX recovery is not
  safe to arm automatically). `tx_gather` is **on** — it is the zero-copy
  path: because TX descriptors accept arbitrary 1-byte alignment and the TX
  mover slices reads at 128 B boundaries, each contiguous skb piece (linear
  head via `dma_map_single`, each paged frag via `skb_frag_dma_map`) maps
  straight to one DMA descriptor with no 128 B bounce-prefix splitting.
  Gather applies to skbs of at least `tx_gather_min` (default 256 B,
  runtime-tunable): 1500 B MTU frames and software-GSO segments take the
  zero-copy path in 1–2 descriptors, while tiny control/ACK frames
  (`< 256` B) use a single bounce descriptor to avoid per-packet
  `dma_map`/`dma_unmap` overhead.
- **TX doorbell / completion**: `Q_SQ_TAIL` is written once per
  `netdev_xmit_more()` batch (`nkl_tx_commit`). The batch is flushed
  early when the ring is within `NKL_TX_MAX_SEG` of full and on every
  drop/busy/pause path (`nkl_tx_flush_db`), so a deferred tail is never
  stranded. `nkl_tx_commit()` proactively stops the subqueue when fewer than
  `NKL_TX_MAX_SEG` slots remain (avoiding `NETDEV_TX_BUSY` qdisc requeues)
  and `nkl_tx_complete()` wakes it with hysteresis (`NKL_TX_WAKE_THRESH = 16`)
  behind paired `smp_mb()` barriers. SQ descriptors are written as two 64-bit
  stores (coalescing to a single 128-bit Normal-NC `stp` on ARM64), and both
  TX and RX CQEs are drained in 8-entry batches using 64-bit loads so the
  in-order Cortex-A53 overlaps Normal-NC DDR read latency instead of stalling
  serially per field. Completion takes one `dma_rmb()` per shadow read, frees
  through `napi_consume_skb()`, and skips the CQ-head write when nothing
  completed. The `tx_*`/`rx_segs` diagnostic counters are per queue, so
  the cores no longer share one statistics cacheline.
- **Carrier**: no link-change IRQ, so a 1 s delayed work polls
  `NIC_STATUS[5]` and drives `netif_carrier_on/off`.

## Bottlenecks (architecture view)

- **TX** is wire-rate bound with hardware checksum replacement and gather
  enabled; single-flow TX is bounded by one Cortex-A53's copy/completion work.
- **Single-flow RX** is bounded by one Cortex-A53 running NAPI, checksum/GRO
  and copies — which is why RSS flow pinning matters (keeps one flow on one
  queue/CPU instead of scattering packets across four NAPI contexts).
- **Multi-flow jumbo RX** hits the 32 KiB `eth-ibuf` pool and shared HP0 DMA
  budget before CPU saturation (see `hardware-notes.md` Open items).
- `ethtool -t` runs an AXI probe against `S_AXI_HP0_FPD` reporting 128 B read
  latency and read bandwidth at depths 1 / 8 / 32.
