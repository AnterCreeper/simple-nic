# Architecture and IP blocks


## Clocks and reset

Two top-level domains:

- **`clk`** (PS `pl_clk0`, 100 MHz): `axil_regmap` shell, `i2c_host`, both
  queue pairs, both movers, `axi_dma_engine`, and the 128b host faces of
  `ebuf`/`ibuf`.
- **`mac_clk`** (`macphy10_top.xgmii_clk` = GT `tx_clk`, 156.25 MHz):
  `mac10`/`phy10` TX and RX, the `macphy10_top` register shell, and the 64b
  MAC faces of `ebuf`/`ibuf`.

`macphy10_top` crosses the recovered-clock RX stream into `mac_clk`
internally (`macphy10_rx_cdc`), so there is no third top-level domain.

`nic_rst_n = rst_n & ~mac_rst_s[1]` holds the movers and the host side of
`ebuf`/`ibuf` in reset until the MAC domain is out of reset: a line reset
flushes both sides of each seam FIFO. The queue pairs stay on `rst_n`, so a
GT retrain never disturbs ring cursors; a frame that was in flight inside a
mover when `mac_rst` asserts is dropped without a completion.

## Datapath

```
host DDR ──axi_dma_engine──> nic_tx_mover ──> ebuf ══CDC══> mac10/phy10 ──> GT ──> SFP+
host DDR <──axi_dma_engine── nic_rx_mover <── ibuf <══CDC══ mac10/phy10 <── GT <── SFP+
```

- TX: SQ0 record → 128 B-bounded DMA reads → `ebuf` (sealed frames) → `mac10`.
- RX: `ibuf` frame + SQ1 free buffer → `nic_rx_mover` host writes (up to
  1024 B write ops sliced at 1 KiB boundaries, never crossing 4 KiB, with
  decoupled `BRESP` completion gating that eliminates the inter-frame
  `FSM_RSPS` stall while preserving flag-after-data ordering) → CQ1
  completion.
- Both buffers run 128b @ 100 MHz on the host side and 64b @ 156.25 MHz on
  the MAC side, behind their built-in `stream-async-fifo` + gearbox
  (`156.25 × 64 ≤ 100 × 128`). Packet data crosses a clock boundary exactly
  once per direction, inside the buffer that already stores the frame.
- `axil_cdc` crosses the AXI-Lite register channel (`clk` ↔ `mac_clk`).
  The remaining crossings are 2-flop synchronizers for `mac_rst` and
  `mac_link_up`.

## Queue pairs and interrupts

Each direction is one `nkl_queue_pair` carrying `NQ=4` queues:

- `pcie_sq_engine` fetches host descriptor rings by DMA read; the host
  publishes `SQ_TAIL`.
- `pcie_cq_engine` writes completion records and publishes a head/tail
  shadow to the programmed `CQ_WB` address. A shadow read is a race-free
  consumption bound, so the host never needs to trust `CQ_TAIL` alone.
- The engine raises one completion event per shadow write. `nkl_queue_pair`
  latches it into a level pending bit (`QIRQ`, W1C). `qirq[3:0]` are TX
  queues, `qirq[7:4]` RX queues, wired to `pl_ps_irq0` = GIC SPI 121+c.
- Shadow publishing is watermark (`RING_DEPTH/SHADOW_WM_DIV`) or idle
  (`IDLE_FLUSH` cycles without activity on that queue). TX uses
  `IDLE_FLUSH=12800` (128 µs) to batch interrupts; RX uses
  `CQ_IDLE_FLUSH_RX=800` (8 µs, up from 64 / 0.64 µs) to coalesce burst
  interrupts while keeping completion latency bounded inside the
  buffer-turnaround loop.

## DMA engine

`axi_dma_engine` v5 is the `dma-core` library composed with AXI4 bindings.
It owns burst splitting (4 KB, 256-beat cap), per-port tags, and sticky
error reporting, configured with `WR_RSP_DEPTH=16` and `BURST_OUT=16` to
keep write responses and outstanding bursts pipelined. Three read ports
serve TX SQ fetch, the TX mover, and RX SQ fetch; five write ports serve
TX/RX SQ shadow writebacks, TX/RX CQ completions, and the RX mover. It
connects directly to `S_AXI_HP0_FPD` (128-bit, no SmartConnect).

## Packet records (16 B, little-endian)

- TX SQ: `[63:0]` host address (arbitrary 1-byte alignment; the TX mover
  slices DMA reads at 128 B boundaries and packs leading/trailing masked
  bytes), `[77:64]` length (`1..9000`), `[78]` MORE (gather segment),
  `[79]` checksum enable, `[87:80]` checksum start, `[95:88]`
  checksum-field offset, `[127:96]` cookie (driver uses `cookie & (ring-1)`
  as the slot). Checksum metadata is present only on the first gather
  segment; all later segments keep `[95:79]` zero. Hardware rejects an
  enabled checksum when `start + offset + 2` exceeds the finalized frame
  length.
- RX SQ: `[63:0]` buffer address (128 B aligned), `[77:64]` capacity
  (0 = any), `[127:96]` cookie (driver: `(gen & 0x7fff) << 16 | slot`;
  bit 31 is reserved for the AXI-probe cookie).
- CQ: `[63:0]` address, `[77:64]` length, `[82:80]` cause (4 = rejected),
  `[94]` err, `[95]` LAST, `[127:96]` cookie. The CQ engine writes records
  verbatim; queue identity is the ring's own qid. RX completion address
  carries raw sum `[15:0]`, valid `[16]`, parsed `[17]`, L3 type `[19:18]`,
  VLAN `[20]`, L4 code `[23:21]`, outer EtherType `[39:24]`, inner
  EtherType `[55:40]`, and raw L4 protocol `[63:56]`.

TX sums the packed frame from `csum_start` through frame end. `eth-ebuf`
uses one ordered replacement rule with the per-frame base offset
`csum_start + csum_offset`; the mover registers the network-order checksum
on the final beat and ebuf binds that late value to the same rule in its
following allocation stage. A computed zero is transmitted as `0xFFFF`. RX sums from
frame byte 14 for both untagged and VLAN frames and classifies untagged or
single-VLAN IPv4/IPv6 with TCP/UDP/ICMP through `eth-ibuf` extraction. The
driver advertises `NETIF_F_HW_CSUM` and `NETIF_F_RXCSUM`; only out-of-range
TX offsets use `skb_checksum_help`. `NETIF_F_SG` stays because software GSO
requires it.


## IP building blocks
| IP block (`ip/`) | Instance | Configuration | Evidence |
|---|---|---|---|
| `axil-regmap` | `shell` (`clk`), `macphy10_top.regs` (`mac_clk`) | 5 pages / 158 rows; 4 pages / 72 rows | sim + register reads |
| `i2c-host` | `core` | 100 kHz, `FIFO_DEPTH=16`, `SPIKE_FILTER=8` | EEPROM dump on board |
| `axi-dma-engine` v5 (+ `dma-core`) | `dma_eng` | 128-bit AXI4, `N_RD=3`, `N_WR=5`, `TAGS=32`, `RTAG_W=16`, `MAX_REQ=1024`, `RD_OP_SLOTS=32`, `WR_RSP_DEPTH=16`, `BURST_OUT=16`, `CREDIT_WIN=256` | sim + traffic |
| `pcie-sq-engine` / `pcie-cq-engine` | `u_qp_tx`, `u_qp_rx` (`nkl_queue_pair`) | `NQ=4` per direction; TX ring 256 / `IDLE_FLUSH=12800`, RX ring 512 / `CQ_IDLE_FLUSH_RX=800` (8 µs) | sim + traffic |
| `eth-ebuf` / `eth-ibuf` | `ebuf`, `ibuf` | 256 × 8 × 128b = 32 KiB each, 9000 B max frame, built-in 64b MAC CDC + gearbox; one 2-byte ordered TX replacement rule; 50 B RX header extraction | sim + traffic |
| `eth-if10` + `eth-macphy10` | `macphy` (`mac10` + `phy10` + `pma10_us_gt` + `macphy10_rx_cdc`) | 10G MAC (`tx_err` sideband wired to `0`), 10GBASE-R PCS (IEEE 802.3 test patterns), GTH PMA | sim + 10G link |
| `stream-sync-fifo` | record FIFOs (`nkl_fifo_*`, `pcie_sq_rec_fifo`) | generated FWFT macros, `shift` for the SQ record FIFO | sim + traffic |
| `stream-async-fifo` | `nic_{tx,rx}_mac_cdc`, `axil_cdc_fifo` | FF-backed CDC, depth 8 × 145/146b and depth 4 × 36b | sim + traffic |
