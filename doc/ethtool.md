# ethtool / netdev statistics contract (`nkl_nic`)

This is the normalization pass for the driver's user-visible statistics. It
records what the surface *means*, what is deliberately not reported, and why.
Code: `driver/nkl_nic.c`. Hardware sources live in `rtl/simple_nic_top.v`,
`build/assets/mac10.v`, `build/assets/mac10_regs.v`.

The guiding rule: **report only what the hardware can actually tell us, and
let the kernel return `-EOPNOTSUPP` for the rest.** A fabricated zero is worse
than "not supported" because it looks like a real measurement.

## Conventions

1. Prefer the standard Linux class when one exists (`rtnl_link_stats64`,
   `ethtool_ringparam`, `ethtool_link_ksettings`, SFF-8472 module EEPROM).
2. Raw PL/NIC status that has no standard class is prefixed `*_pl_*`
   (`rx_pl_ibuf_low_water`, `rx_pl_tx_busy`, ...). Do not dress it up as a
   standard counter.
3. Per-queue software counters use `txqN_*` / `rxqN_*`.
4. State the value type in the name or in this document. Three kinds exist:
   - **monotonic counter** (never decreases until driver reload),
   - **instantaneous level** (a snapshot, not a counter),
   - **sticky flag** (0/1, set by an event, cleared only by reset/reload).
5. Anything the current bitstream cannot observe is omitted from
   `ethtool_ops`; the kernel then answers `-EOPNOTSUPP`. Do not implement a
   handler that returns zeros for an unobservable quantity.
6. Values are since `insmod`. PL frame counters that are narrower than the
   host counter can wrap; that is called out per counter.

## Supported callbacks

| callback | meaning | notes |
|---|---|---|
| `get_drvinfo` | driver name + PCI/platform bus name | no version/fw strings |
| `get_link` | carrier | live-monitored (see below) |
| `get_link_ksettings` | fixed 10GBASE-SR, no autoneg | PL has no ethtool-driven PHY |
| `get_ringparam` | ring depths | read-only; depths are baked into RTL |
| `get_channels` | 4 TX / 4 RX queues | read-only; `NQ=4` is wired |
| `get_ts_info` | software TX/RX timestamps only | no PHC in the PL |
| `get_wol` | none | no WOL hardware |
| `get_pauseparam` | 802.3x disabled | see "Unsupported" |
| `get_regs_len` / `get_regs` | NIC + TX/RX window dump | includes the 32-bit MAC frame counters |
| `self_test` | AXI probe (latency + bandwidth) | quiesces TX queue 0 |
| `get_rxnfc` / `set_rxnfc` | `GRXFH`/`SRXFH` L3/L4 flow masks | PHV-time symmetric Toeplitz queue affinity; not an ntuple rule table |
| `get_strings` / `get_sset_count` / `get_ethtool_stats` | `-S` counters | see below |
| `get_module_info` / `get_module_eeprom` | SFF-8472 A0h/A2h | partial dump tolerated |

`get_link` is fed by a 1 s delayed work that polls `NIC_STATUS.link_up`: the
PL has no link-change interrupt, so the carrier is a polled level, not an
interrupt event.

## Receive flow hashing

`ETHTOOL_GRXFH` reads and `ETHTOOL_SRXFH` updates the six flow masks for
TCP/UDP IPv4, TCP/UDP IPv6, and other IPv4/IPv6 traffic. `RXH_IP_SRC` and
`RXH_IP_DST` select addresses; `RXH_L4_B_0_1` and `RXH_L4_B_2_3` select
source/destination ports for TCP/UDP. Port bits on `IPV4_FLOW`/`IPV6_FLOW`
are rejected. A zero mask disables steering for that flow type, while the
`rss_enable` module parameter controls the probe-time defaults.

The hardware hashes the enabled fields with symmetric Toeplitz at PHV time
and pins every scatter segment to the queue owning the buffer. Empty target
queues use the normal round-robin picker rather than blocking. `GRXRINGS`
returns `NKL_NRXQ`; an RSS indirection table and programmable Toeplitz key
remain unsupported. `STEER_CTRL[1]` additionally exposes the four 32-bit
`EXTRACT` windows for diagnostic custom steering, not through `set_rxnfc`.

## Standard netdev counters (`ip -s link`)

`nkl_get_stats64()` aggregates the per-queue software counters:

| field | source |
|---|---|
| `tx_packets` / `tx_bytes` | final-segment TX completion |
| `tx_dropped` | TX completion error, xmit drop, ring submission failure |
| `tx_errors` | TX completion error (same events as the drop side) |
| `rx_packets` / `rx_bytes` | RX frame completion |
| `rx_dropped` | software RX drop (errored/empty/oversize segment, repost failure) |
| `rx_errors` | errored RX segment |

`rx_dropped`/`rx_errors` do **not** include PL ingress-buffer admission drops
(the PL exposes no such counter; see below). They also do not include the
`rx_drop` debug module parameter, which drops in the driver *after* counting
the frame as received (it exists to measure the PL ceiling, not the stack
drop path).

## `ethtool -S` counters (`nkl_stat_names`)

### PL status (instantaneous or sticky)

| name | type | meaning |
|---|---|---|
| `rx_pl_ibuf_low_water` | sticky 0/1 | Top-level latch: `ibuf free_count < 71` was observed at least once since reset. This is an occupancy watermark, **not an admission event or drop count**, and it does not clear on read. |
| `rx_pl_ibuf_free` | instantaneous | ibuf free blocks |
| `rx_pl_tx_busy` | instantaneous | MAC TX busy (`MAC_STATUS[0]` at `0xE044`) |
| `rx_pl_rx_busy` | instantaneous | MAC RX busy (`MAC_STATUS[1]` at `0xE044`) |
| `rx_pl_rss_fallback` | 32-bit counter | PHV-time preferred RSS queue was empty and round-robin fallback was used |

### Per-queue software counters

| name | type | meaning |
|---|---|---|
| `rxqN_packets` | counter | frames completed on RX queue N |
| `rxqN_dropped` | counter | software drops on RX queue N |
| `rxqN_stale` | counter | completions from an older REINIT generation |

TX-side per-queue counters exist in `struct nkl_txq` but are not yet exposed
under `txqN_*`; see "Planned".

### Recovery / integrity

| name | type | meaning |
|---|---|---|
| `recover_count` | counter | queue-pair recovery attempts |
| `recover_reason` | enum snapshot | last recovery trigger |
| `recover_dirty` | 0/1 | ibuf did not fully drain |
| `tx_degraded` | 0/1 | TX left halted, needs bitstream reload |
| `needs_reload` | 0/1 | driver stopped retrying |
| `sq_err_rx` / `sq_err_tx` | sticky snapshot | SQ-engine error rows |
| `dma_err` | sticky snapshot | AXI DMA engine error |
| `ibuf_free_min` | counter | low-water mark of ibuf free blocks |

### Path-shape diagnostics

| name | type | meaning |
|---|---|---|
| `tx_frames` | counter | frames submitted to the driver |
| `tx_linear` | counter | submitted skbs that were linear |
| `tx_aligned` | counter | skb data address was 128B aligned |
| `tx_segs` / `rx_segs` | counter | descriptors per direction |

### PL MAC frame counters

| name | type | meaning |
|---|---|---|
| `mac_rx_frames` | 32-bit counter | MAC RX frame-done events (`macphy10_top` `0xE04C`) |
| `mac_tx_frames` | 32-bit counter | MAC TX frame-done events (`0xE048`) |
| `mac_rx_err_frames` | 32-bit counter | MAC RX frames with the error flag (`0xE050`) |

These are read directly from `macphy10_top`'s vendor page through `axil_cdc`.
They wrap after 2^32 frames (~288 s at the 10G minimum-frame rate),
so treat them as interval counters unless sampled often.

## Deliberately unsupported (hardware-limited)

These are the fields that look like "missing stats" but cannot be produced
from the current bitstream. Each row names the RTL change that would unlock
it; none can be fixed in the driver alone.

| surface | why it is absent | what would enable it |
|---|---|---|
| 802.3x LFC/PFC pause (`get/set_pauseparam`, pause stats) | `mac10.v` ties off `tx_lfc_pause_en`, `tx_pause_req`, `rx_lfc_en`, `rx_pfc_en`; control frames are treated as ordinary frames, and all `stat_*_lfc/pfc_*` outputs are left unconnected | wire LFC/PFC enables and route the MAC pause counters into a NIC window |
| hardware RX drop/overflow (`rx_fifo_errors`, `rx_over_errors`, `rx_missed_errors`, a real `rx_dropped`) | ibuf drops whole frames at SOP but exports no admission event or drop counter; the top-level `ibuf_low_water` flag only records occupancy | add a saturating drop counter in `nic_ingress_buffer` / top |
| MAC RMON detail (octets, CRC/frame/length/undersize/oversize) | only `mac_tx_frames`, `mac_rx_frames`, `mac_rx_err_frames` are published; `rx_error_bad_fcs` and `rx_error_bad_frame` are unconnected | wire the per-error strobes and add octet/length counters |
| PHY/EEE/FEC stats | PCS exposes only block lock, high BER, link; no BER counter, no EEE, no FEC (10GBASE-R has none) | new PHY/PCS counters |
| PTP hardware timestamp / PHC | no PHC in the PL | add a PHC |
| WOL | no WOL hardware | add WOL |
| `set_ringparam`, `set_channels` | depths are compile-time, and the active queue count is a build flag (`-DNKL_NRXQ=1`); the RTL always has `NQ=4` and a single active RX queue simply leaves the other three empty (the round-robin picker then always takes queue 0) | add runtime queue reconfiguration |
| coalesce (`get/set_coalesce`) | completion batching already exists *in hardware*: the CQ engines hold completions for `IDLE_FLUSH` cycles (TX 12800 = 128 us, RX 64) before raising the level IRQ, so a queue does one interrupt per batch. What is missing is the interface: the flush counts are RTL constants (`CQ_IDLE_FLUSH_TX/RX`) with no register, so `ethtool -c` cannot tune them | expose the two flush counters as NIC-page rows, then implement `get/set_coalesce` |

Two further observability limits are worth recording even though they are not
ethtool fields:

- The MAC frame counters are now exposed as 32-bit values (`ethtool -S`), but
  they still wrap after 2^32 frames. The MAC block's own octet/error-detail
  counters are not reachable without an asset change, so RMON detail stays
  unsupported.
- `rx_pl_ibuf_low_water` is a latch with no clear-on-read path, so once set it
  reads 1 until the app/bitstream is reloaded.

The internal "pause" registers at `0xC03C..0xC048` are **not** 802.3x pause.
They quiesce the host rings for recovery; `tx_sink_cnt`/`rx_sink_cnt` count SQ
records that the sink discarded during that quiesce. They must not be exposed
as pause statistics.

## BQL (Byte Queue Limits)

The TX path now participates in dql/BQL:

- `ndo_start_xmit` and the gather path call `netdev_tx_sent_queue()` once per
  frame, **before** the SQ doorbell, so a completion on another CPU cannot
  race ahead of the byte accounting.
- `nkl_tx_complete()` calls `netdev_tx_completed_queue()` once per drain with
  the bytes and packets that left the ring. Errored descriptors are counted
  too (they no longer occupy the ring); a gathered frame reports its packet
  at the final segment. self-test AXI-probe completions carry cookie bit 31
  and are excluded.
- `netdev_tx_reset_queue()` runs on open and on the REINIT path, where the
  software cursors restart at zero.

Two stop reasons coexist. dql stops the queue on its byte budget and wakes it
from `netdev_tx_completed_queue()`; the driver stops it when the 256-entry
ring is full and records that in `txq->ring_stopped`. Completion wakes the
ring-full case only when `ring_stopped` is set, so it does not blindly clear a
dql stop and defeat BQL.

## netpoll

`ndo_poll_controller` is implemented, so netconsole/kgdb can poll this device
with interrupts off. The hook schedules every TX/RX NAPI the same way the
hardirq does: `napi_schedule_prep()` first, and only if a poll was actually
armed does it `disable_irq_nosync()` and `__napi_schedule()`. This keeps the
`enable_irq()` at the end of each NAPI poll balanced for queues that were
already scheduled.

## Planned (not in this pass)

- Expose the TX per-queue counters as `txqN_packets/bytes/dropped/errors`,
  plus `rxqN_bytes/errors` and TX stop/wake/requeue counters.
- Split the merged RX error count into the causes the driver already knows.
- Wire the MAC `bad_fcs`/`bad_frame` strobes for RMON detail (asset change).
- Add an ibuf drop counter and a clear-on-read for `ibuf_low_water`.
- Implement `get_pause_stats`/`get_rmon_stats` after the RTL changes above.
- Remove the dead `priv->rx_packets/rx_bytes/rx_dropped/rx_errs` fields and
  decide whether the `rx_drop` debug mode should also count as dropped.

## Verification

```
ethtool -i eth2                 # driver, bus info
ethtool eth2                    # link, speed, duplex
ethtool -S eth2                 # counters above
ethtool -d eth2                 # register window, incl. 0xE048..0xE050 MAC counters
ethtool -m eth2                 # SFF-8472 EEPROM
ethtool -t eth2                 # AXI probe self-test
ethtool -n eth2 rx-flow-hash tcp4   # expected: -EOPNOTSUPP (routing is round-robin)
ip -s link show eth2            # rtnl_link_stats64
```

BQL and netpoll have no direct ethtool dump; verify them by behavior
(TX queue wakeups under load, `netconsole` binding to the interface).
