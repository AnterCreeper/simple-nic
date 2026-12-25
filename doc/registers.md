# Register map


64K aperture at `0xA000_0000`, 4-byte register stride. Two `axil_regmap`
shells; no hand-written responders. Addresses with `addr[15:13] == 3'b111`
(`0xE000..0xFFFF`) go through `axil_cdc` into `macphy10_top`; everything
else goes to the `clk`-domain shell. The shell accepts one outstanding
transaction at a time across both halves.

The control path is `ps/M_AXI_HPM0_FPD -> smartconnect (1x1) -> s_axil`;
Vivado puts the 1x1 instance in low-area mode, which handles INCR
bursts only — a WRAP burst on this path DECERRed. Every driver, model and
`ethtool -d` access is a single 4-byte beat, so this only constrains
future users. The DMA path (`m_axi` -> `S_AXI_HP0_FPD`) has no switch.

## `clk` domain — `shell` (5 pages, 158 rows)

| Base | Rows | Content |
|---|---|---|
| `0x0000` | 7 | `i2c-host`: `CTRL`, `DIV`, `TIMEOUT`, `STATUS`, `PROGRESS`, `IRQ_STATUS`, `IRQ_ENABLE` |
| `0x1000` | 2 | `i2c-host`: `TX_FIFO` (full-strobe push), `RX_FIFO` (pop on read) |
| `0x9000` | 64 | TX queue pair (`0x9000 + q*0x40`, `q = 0..3`) |
| `0xA000` | 64 | RX queue pair (`0xA000 + q*0x40`, `q = 0..3`) |
| `0xC000` | 21 | NIC page (below) |

NIC page:

| Offset | Name | Access | Contents |
|---|---|---|---|
| `0xC000` | `NIC_MAGIC` | RO | `0x4E4B_4C4E` (`"NKLN"`) |
| `0xC004` | `NIC_STATUS` | RO | `[6]` sticky `ibuf_low_water` (`free_count < 71`), `[5]` 2FF `mac_link_up` |
| `0xC008` | `IBUF_FREE` | RO | host-domain free-block count `[8:0]` |
| `0xC00C` / `0xC010` | `RX_SQ_ERR` / `TX_SQ_ERR` | RO | sticky SQ error: `[25]` fetch err, `[23:0]` qid |
| `0xC014` | `DMA_ERR` | RO | `[0]` `axi_dma_engine` sticky error |
| `0xC018` | `STEER_CTRL` | RW | `[0]` enable, `[1]` programmable-window mode, `[27:4]` six L3/L4 RSS field masks; zero mask fields select legacy full-mask defaults |
| `0xC01C..0xC038` | `EXTRACT[0..3]` | RW | per extractor: `+0x00` `{en[8], off[7:0]}`, `+0x04` `mask32`; live in programmable-window mode |
| `0xC03C` | `PAUSE_CTRL` | RW | `[2]` rx_sink, `[1]` rx_phv, `[0]` tx_sink |
| `0xC040` | `PAUSE_STAT` | RO | `[5]` rxm_idle, `[4]` txm_idle, `[3]` rxm_busy, `[2]` txm_busy, `[1]` rx_drained, `[0]` tx_drained |
| `0xC044` / `0xC048` | `TX_SINK_CNT` / `RX_SINK_CNT` | RO | records discarded while paused |
| `0xC04C` | `IBUF_RULE_CMD` | WO trigger | `{valid[31], idx[29:28], len[21:16], off[13:0]}`; reprogram one header-extraction rule after reset defaults are installed |
| `0xC050` | `RSS_FALLBACK_CNT` | RO | PHV-time preferred queue was empty and round-robin fallback was used |

The default ibuf rule extracts frame bytes 12..61 into the 50-byte PHV
header. At PHV time the RX mover classifies untagged or single-VLAN
IPv4/IPv6, XOR-folds enabled big-endian L3/L4 halfwords, and computes the
2-bit Woo & Park symmetric Toeplitz hash without a carry chain. TCP/UDP
ports are included only for unfragmented IPv4 with IHL=5 (or IPv6), so
fragments/options and other IP protocols pin by L3 addresses. The preferred
queue is used only if it already has a free buffer; otherwise normal
round-robin selection preserves liveness and increments `RSS_FALLBACK_CNT`.
The selected qid remains fixed for all scatter segments. `steer_mode=1`
instead hashes the enabled 32-bit `EXTRACT` windows, and `steer_en=0`
restores pure round-robin. Driver `get_rxnfc`/`set_rxnfc` programs the six
standard flow masks; see `doc/ethtool.md`.

**Queue-count measurement (2026-12-09, jumbo MSS 8900, one build with
`-DNKL_NRXQ=1 -DNKL_NTXQ=1`):**

| | RX `-P1` | RX `-P4` | RX `-P8` | TX `-P1` | TX `-P8` |
|---|---|---|---|---|---|
| 4 queues (1:1 cores) | 3.6–4.0 Gbps | — | 7.01–7.12 Gbps | 4.57–4.61 Gbps | 8.24 Gbps |
| **1 queue** | **5.4–6.0 Gbps** | **7.22 Gbps** | 7.05–7.10 Gbps | 4.77 Gbps | **3.95 Gbps** |

That is the opposite of the intuitive reading, so keep it in mind before
touching the queue count:

- **RX gets nothing from four queues.** Aggregate is identical (both stack
  bound at ~7 Gbps) and a single flow is ~50 % *slower* on four queues,
  because per-frame round-robin splits one flow over four NAPI contexts:
  per-flow GRO cannot merge and the flow is reordered across CPUs. One
  queue keeps a flow on one core and leaves room in the other three for the
  application (cpu0 99 %, others 41–56 % during a 7 Gbps `-P8` run).
- **TX does need four queues** for aggregate (`-P8` 8.24 vs 3.95 Gbps — all
  flows hash to one queue and one core); single-flow is the same either way.

Consequences, in order of cost:

1. **Cheapest: drop the RX queue count** (`-DNKL_NRXQ=1`, or 2 for small-
   packet headroom). Same aggregate, +50 % single-flow RX, fewer QP rows /
   BRAM (matters for the K70T downsize). Nothing else in the driver assumes
   four.
2. **Flow affinity is now implemented** with PHV-time L3/L4 RSS. Re-measure
   single-flow GRO and multi-flow distribution before changing queue count.
3. Pure round-robin remains available with `steer_en=0` for diagnostics.

The "2 % UDP reordering / ~0.4 % TCP retransmits" note above is the same
effect seen from the wire side.

Queue window (`qid = addr[7:6]`, `reg = addr[5:2]`):

| Reg | Name | Dir |
|---|---|---|
| `0x00/0x04` | `SQ_BASE` lo/hi | RW |
| `0x08` | `SQ_TAIL` | RW (host producer) |
| `0x0C/0x10` | `SQ_WB` lo/hi (fetch-head shadow, 0 = off) | RW |
| `0x14` | `SQ_HEAD` | RO |
| `0x18/0x1C` | `CQ_BASE` lo/hi | RW |
| `0x20` | `CQ_HEAD` | RW (host consumer) |
| `0x24/0x28` | `CQ_WB` lo/hi (completion shadow, 0 = off) | RW |
| `0x2C` | `CQ_TAIL` | RO |
| `0x30` | `QCTL` (`op0=REINIT`, `op1=ENABLE`) | WO |
| `0x34` | `QSTAT` `{busy, cq_rdy, sq_rdy, mb_qid, mb_op}` | RO |
| `0x38` | `QERR` | RO sticky |
| `0x3C` | `QIRQ` | RO / W1C |

## `mac_clk` domain — `macphy10_top` at `0xE000..0xE2FF`

`mphy_remap()` folds the window into the asset's address space:
`[9:8]=01` → MMD1 (`0x1_00xx`), `[9:8]=10` → MMD3 (`0x3_00xx`), otherwise
the vendor page (`0x1_80xx`).

| Offset | Name | Access / notes |
|---|---|---|
| `0xE000` | `GT_CAPS` | RO (`0x1F01`: 1 lane; polarity/bit-order/analog/loopback) |
| `0xE004` | `SERDES_CTRL` | RW: `[0]` rx polarity, `[4]` tx polarity, `[8]` tx data_rev, `[9]` tx hdr_swap, `[10]` rx data_rev, `[11]` rx hdr_swap |
| `0xE008` | `GT_ANALOG` | RW: `[4:0]` txpost, `[9:5]` txpre, `[14:10]` txdiff, `[19:15]` txmain, `[20]` rxlpmen, `[23:21]` loopback |
| `0xE00C` | `GT_STATUS` | RO: `[4:0]` reset-done + clk/CDR stable, `[8]` `rx_ok` |
| `0xE040` | `MAC_CTRL` | RW: `[0]` tx_en, `[1]` rx_en |
| `0xE044` | `MAC_STATUS` | RO: `[0]` tx_busy, `[1]` rx_busy, `[2]` clk stable, `[3]` local fault, `[4]` remote fault |
| `0xE048/4C/50` | `MAC_TX/RX/RX_ERR_FRAMES` | RO 32-bit counters |
| `0xE100..0xE1FF` | Clause-45 MMD1 | PMA/PMD |
| `0xE200..0xE2FF` | Clause-45 MMD3 | PCS |

`SERDES_CTRL` and `GT_ANALOG` reset to 0 (the RO `GT_CAPS`/`GT_STATUS`
rows are driven by the asset). Software must write `SERDES_CTRL = 0x0F00`
and `GT_ANALOG = 0x0006_3000`, poll `GT_STATUS[4:0] == 0x1F`, and only then
write `MAC_CTRL = 0x3`. This sequence exists in `nkl_macphy_init()` and in
`model/nic_loopback.py`.
