# simple-nic

A standalone, working 10GbE NIC on the Xilinx Kria KR260 (`xck26-sfvc784`,
K26 Zynq UltraScale+) with a Linux netdev driver, TX/RX checksum offload and
RSS queue steering. The PS reaches PL registers over `M_AXI_HPM0_FPD`; the
PL DMA master moves frame data to and from PS DDR over `S_AXI_HP0_FPD`.
There is no PCIe.

This repository is **self-contained**: all reusable IP building blocks and
their RTL generators are vendored under `ip/` (originally from the SiliconAIO
asset library; see `ip/README.md` and `NOTICE`), and the XLS-generated DMA
mover cores are checked in under `rtl/xls/`. Neither SiliconAIO nor XLS is
needed to build or simulate the design.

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

## IP building blocks

| IP block (`ip/`) | Instance | Configuration | Evidence |
|---|---|---|---|
| `axil-regmap` | `shell` (`clk`), `macphy10_top.regs` (`mac_clk`) | 5 pages / 158 rows; 4 pages / 72 rows | sim + register reads |
| `i2c-host` | `core` | 100 kHz, `FIFO_DEPTH=16`, `SPIKE_FILTER=8` | EEPROM dump on board |
| `axi-dma-engine` v5 (+ `dma-core`) | `dma_eng` | 128-bit AXI4, `N_RD=3`, `N_WR=5`, `TAGS=32`, `RTAG_W=16`, `MAX_REQ=1024`, `RD_OP_SLOTS=32`, `CREDIT_WIN=256` | sim + traffic |
| `pcie-sq-engine` / `pcie-cq-engine` | `u_qp_tx`, `u_qp_rx` (`nkl_queue_pair`) | `NQ=4` per direction; TX ring 256 / `IDLE_FLUSH=12800`, RX ring 512 / `IDLE_FLUSH=64` | sim + traffic |
| `eth-ebuf` / `eth-ibuf` | `ebuf`, `ibuf` | 256 × 8 × 128b = 32 KiB each, 9000 B max frame, built-in 64b MAC CDC + gearbox; one 2-byte ordered TX replacement rule; 50 B RX header extraction | sim + traffic |
| `eth-if10` + `eth-macphy10` | `macphy` (`mac10` + `phy10` + `pma10_us_gt` + `macphy10_rx_cdc`) | 10G MAC, 10GBASE-R PCS, GTH PMA | sim + 10G link |
| `stream-sync-fifo` | record FIFOs (`nkl_fifo_*`, `pcie_sq_rec_fifo`) | generated FWFT macros, `shift` for the SQ record FIFO | sim + traffic |
| `stream-async-fifo` | `nic_{tx,rx}_mac_cdc`, `axil_cdc_fifo` | FF-backed CDC, depth 8 × 145/146b and depth 4 × 36b | sim + traffic |

## Repository layout

- `rtl/simple_nic_top.v` — top integration: AXI-Lite router, `clk`-domain
  `axil_regmap` shell, `axil_cdc` to `macphy10_top`, `i2c_host`,
  `axi_dma_engine`, queue pairs, movers, frame buffers, GT reset/LED glue
- `rtl/axil_cdc.v` — 5-channel AXI4-Lite CDC (`clk` ↔ `mac_clk`)
- `rtl/nkl_queue_pair.v` — `pcie_sq_engine` + `pcie_cq_engine` citizen
  wrapper: register view, QIRQ level latch, pause/sink drain
- `rtl/nic_{tx,rx}_mover_core.x` + `rtl/nic_{tx,rx}_mover_wb.v` — XLS/DSLX
  DMA movers and their AXI/window-beat wrappers; `rtl/xls/` holds the
  checked-in generated `.sv` cores (`make xls` regenerates them)
- `ip/` — vendored RTL modules and Python RTL generators for the IP blocks
  above (see `ip/README.md` for provenance and licenses)
- `rtl/nkl_nic_mem_models.sv`, `adapters/behav-1r1w.yaml` — URAM/behavioral
  1R1W macro wrappers and the adapter that binds the payload pools
- `constraints/kr260_sfp10g.xdc` — the only board constraint file: SFP+ I2C
  pads (`AB11`/`AC11`), GTH refclk (`Y6`/`Y5`), `X0Y6` channel LOC, async
  clock groups, PMD pins, LEDs
- `syn/vivado/build_kria_bitstream.tcl`, `syn/vivado/simple_nic_kr260_top.v`
  — Vivado 2022.2 block design and the IOBUF top wrapper
- `dts/simple_nic.dtsi` — DT overlay: `fpga_full` + `nickel,nkl-nic` at
  `0xA0000000`, 64K, GIC SPI 121–128
- `driver/nkl_nic.c`, `driver/Makefile` — out-of-tree Linux netdev driver
- `model/sfp_read.py`, `model/nic_loopback.py`, `model/nic_pkt_loop.py` —
  board EEPROM probe, raw-UIO closed loop, AF_PACKET frame loop
- `sim/run_smoke.py`, `tb/` — Icarus + cocotb smoke and closed-loop tests
- `doc/ethtool.md` — ethtool/netdev statistics contract
- `scripts/sync_checkpoint.py`, `CHECKPOINT.json` — upstream checkpoint
  sync tool and per-file provenance manifest (see below)
- `prebuilt/` — checked-in ready-to-load bitstream + dtbo + `shell.json` +
  kernel driver and one-click deploy script (see `prebuilt/README.md`)

## Requirements

No SiliconAIO checkout is required. Python dependencies for staging and
simulation are in `requirements.txt` (`pydantic>=2`, `PyYAML`, `cocotb>=2.0`,
`cocotbext-axi`):

```sh
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
# pass PYTHON=.venv/bin/python (or activate .venv) to make
```

| Need | Used by | Notes |
|---|---|---|
| Python 3 + `requirements.txt` | `make stage`, `make sim` | generators need `pyyaml` + `pydantic>=2`; sim additionally needs `cocotb` + `cocotbext-axi` |
| Icarus Verilog (tested with 12.0) | `make sim` | runs `sim/run_smoke.py` against the staged RTL |
| XLS (`ir_converter`, `opt_main`, `codegen_main`) | `make xls` **only** | optional: regenerates `rtl/xls/*.sv` from `rtl/*.x`; `XLS_ROOT` (default `/opt/xls`) and `XLS_RUN` are overridable. `XLS_RUN` defaults to empty; if your bazel output is only readable via sudo, pass `XLS_RUN="sudo -n"` explicitly |
| Vivado 2022.2+ on a Linux host | `make gen-local`, `make bit-local` (local) or `make gen`, `make bit` (over ssh) | `VIVADO` points to the Vivado binary (default `vivado` from PATH); `BUILD_HOST`/`BUILD_DIR` select the remote host/directory for `make bit`/`make gen` |
| `dtc` (device-tree compiler) | `make dtbo` / `make deploy` | builds `dts/simple_nic.dtsi` |
| a KR260 board + XRT/`xmutil` | `make deploy` | `KRIA_HOST`/`KRIA_KEY` select the login |
| kernel headers on the board | `driver/Makefile` | the driver builds out of tree against the running kernel on KR260 |

Everything machine-specific is a `?=` variable at the top of the `Makefile`.
`BUILD_HOST` defaults to empty: remote `make bit` / `make gen` require an
explicit `BUILD_HOST=user@host` (or use `bit-local` / `gen-local`). `BUILD_DIR`
(default `/tmp/simple-nic-build`) is a directory on the *remote* `BUILD_HOST`.

## Build, deploy, run

**No Vivado? Use the prebuilt kit** (`prebuilt/` holds the timing-closed,
hardware-verified bitstream + matching `.dtbo` + `shell.json` + a prebuilt
`nkl_nic.ko` for kernel `6.8.0-1036-xilinx` with on-board rebuild fallback):

```sh
./prebuilt/deploy.sh ubuntu@<board-ip>             # or make deploy-prebuilt KRIA_HOST=...
./prebuilt/deploy.sh --dry-run ubuntu@<board-ip>   # verify checksums/kernel only
./prebuilt/deploy.sh --local                       # run directly on the board
```

See `prebuilt/README.md` for provenance, SHA-256s and reload-safety details.

Build from source:

```sh
make stage        # stage vendored IP RTL + pre-generated movers into build/assets/
make sim          # stage + Icarus/cocotb suite (no XLS needed)
make gen-local    # local Vivado BD generation check (VIVADO=/path/to/vivado)
make bit-local    # local Vivado bitstream build
make bit          # remote Vivado bitstream build on BUILD_HOST (rsync+ssh)
make dtbo         # device-tree overlay
make deploy       # dtbo + bit.bin + shell.json to KRIA_HOST
```

To modify the DSLX movers (`rtl/nic_{tx,rx}_mover_core.x`) and regenerate the
checked-in SystemVerilog cores:

```sh
make xls XLS_ROOT=/path/to/xls    # add XLS_RUN="sudo -n" if bazel-bin needs root
make sim
```

On the KR260 board, after `make deploy`:

```sh
sudo mkdir -p /lib/firmware/xilinx/simple_nic
sudo cp ~/firmware/simple_nic/* /lib/firmware/xilinx/simple_nic/
sudo xmutil unloadapp && sudo xmutil loadapp simple_nic
cd driver && make && sudo insmod nkl_nic.ko
nmcli con up "<your-connection>"     # re-applies MTU 8972 + test route
```

`ip link set up` is not enough: the MTU and peer routes (e.g. a
`<peer-ip>/32` host route) live in the NetworkManager profile. The raw-UIO model scripts need a `generic-uio`
overlay variant; the `nickel,nkl-nic` node and UIO cannot share the window.

## Updating from upstream (checkpoint workflow)

This repository is a standalone checkpoint of two upstream sources:

- the SiliconAIO IP asset library → vendored under `ip/` (plus pre-generated
  movers in `rtl/xls/`)
- the Nickel project's `main/simple-kria` hardware project → project RTL,
  testbench, driver, DTS, constraints and scripts

`scripts/sync_checkpoint.py` (standard-library Python 3 only) performs these
checkpoint syncs and maintains `CHECKPOINT.json` (upstream commit SHA,
repo-relative dirty paths at sync time, and per-file SHA-256 hashes; no
wall-clock timestamps, so unchanged syncs produce empty diffs).

```sh
# Checkpoint specific updated SiliconAIO IP blocks only:
python3 scripts/sync_checkpoint.py --siliconaio /path/to/siliconaio \
    --ip eth-ibuf eth-ebuf

# Checkpoint all vendored IP blocks:
python3 scripts/sync_checkpoint.py --siliconaio /path/to/siliconaio --all-ip

# Checkpoint project files from upstream nickel main/simple-kria:
python3 scripts/sync_checkpoint.py --project-from-nickel /path/to/nickel

# Verify vendored IP files match CHECKPOINT.json:
python3 scripts/sync_checkpoint.py --check
```

Notes for maintainers:

- Project sync **never overwrites** this repository's `Makefile`, `README.md`
  or `LICENSE*`; review upstream changes to those manually.
- Project sync automatically maps upstream `simple_kria` / `simple-kria`
  filenames and identifiers to `simple_nic` / `simple-nic`. It never touches
  `rtl/xls/`. If `rtl/nic_{tx,rx}_mover_core.x` changed upstream, run
  `make xls` (requires XLS) and commit the regenerated `rtl/xls/*.sv`.
- Always review `git diff` after a sync and run `make sim` before committing
  a checkpoint update. Also update `ip/README.md` or `LICENSES/` if new
  upstream third-party files/licenses enter the allowlist.

## Architecture

### Clocks and reset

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

### Datapath

```
host DDR ──axi_dma_engine──> nic_tx_mover ──> ebuf ══CDC══> mac10/phy10 ──> GT ──> SFP+
host DDR <──axi_dma_engine── nic_rx_mover <── ibuf <══CDC══ mac10/phy10 <── GT <── SFP+
```

- TX: SQ0 record → 128 B block reads → `ebuf` (sealed frames) → `mac10`.
- RX: `ibuf` frame + SQ1 free buffer → host writes → CQ1 completion.
- Both buffers run 128b @ 100 MHz on the host side and 64b @ 156.25 MHz on
  the MAC side, behind their built-in `stream-async-fifo` + gearbox
  (`156.25 × 64 ≤ 100 × 128`). Packet data crosses a clock boundary exactly
  once per direction, inside the buffer that already stores the frame.
- `axil_cdc` crosses the AXI-Lite register channel (`clk` ↔ `mac_clk`).
  The remaining crossings are 2-flop synchronizers for `mac_rst` and
  `mac_link_up`.

### Queue pairs and interrupts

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
  `IDLE_FLUSH=12800` (128 µs) to batch interrupts; RX keeps the asset
  default 64, because completion latency is inside the buffer-turnaround
  loop (128 µs collapsed RX from 2.83 to 1.15 Gbps).

### DMA engine

`axi_dma_engine` v5 is the `dma-core` library composed with AXI4 bindings.
It owns burst splitting (4 KB, 256-beat cap), per-port tags, and sticky
error reporting. Three read ports serve TX SQ fetch, the TX mover, and RX SQ
fetch; five write ports serve TX/RX SQ shadow writebacks, TX/RX CQ
completions, and the RX mover. It connects directly to `S_AXI_HP0_FPD`
(128-bit, no SmartConnect).

### Packet records (16 B, little-endian)

- TX SQ: `[63:0]` host address (128 B aligned), `[77:64]` length
  (`1..9000`), `[78]` MORE (gather segment), `[79]` checksum enable,
  `[87:80]` checksum start, `[95:88]` checksum-field offset, `[127:96]`
  cookie (driver uses `cookie & (ring-1)` as the slot). Checksum metadata
  is present only on the first gather segment; all later segments keep
  `[95:79]` zero. Hardware rejects an enabled checksum when
  `start + offset + 2` exceeds the finalized frame length.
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

## Register map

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

### `clk` domain — `shell` (5 pages, 158 rows)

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

### `mac_clk` domain — `macphy10_top` at `0xE000..0xE2FF`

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

## Linux driver (`driver/nkl_nic.c`)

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

### Where the CPU and hardware actually bottleneck (2026-12-23)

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

## Tests

`make sim` takes roughly 75–80 minutes under Icarus. For a quick check after
an RTL/IP checkpoint update, run just the smoke test:

```sh
COCOTB_TEST_FILTER=test_top_smoke make sim   # ~1 minute
```

Full suite:

- `make sim` — Icarus + cocotb against the same staged RTL `make bit`
  builds: `test_top_smoke` (register shell, I2C probe) and
  `test_nic_loopback` (register programming, closed loop, steering
  registers, AXI probe, TX gather variants, pause/quiesce), and
  `test_nic_offload` (TX protocol/edge/gather/reject cases, RX metadata,
  VLAN variants, and runtime ibuf rule programming), and `test_nic_rss`
  (flow pinning/distribution, VLAN/IPv6, L3-only and non-IP fallback,
  empty-queue fallback, scatter consistency, programmable extraction,
  and disabled-steering round-robin).
- `model/nic_loopback.py` — raw-UIO board test of the same closed loop
  (needs an SFP+ loopback and a `generic-uio` overlay).
- `model/nic_pkt_loop.py eth2 <N> [size]` — AF_PACKET raw-frame loopback
  through a peer.
- `ethtool -S/-d/-t/-m eth2` — counters, register dump, AXI probe, SFP
  EEPROM. The statistics contract is in `doc/ethtool.md`.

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
