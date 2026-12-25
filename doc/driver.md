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
  one. Gather applies only to skbs of at least `tx_gather_min` (default
  2048 B); shorter software-GSO frames use one bounce record per short frame
  so they do not split into 3–4 records and inflate ring occupancy.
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
