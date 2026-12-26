# Hardware notes

## Current verified baseline

Current `prebuilt/` bitstream on KR260 (`xck26-sfvc784-2LV-c`, kernel
`6.8.0-1036-xilinx`):

- Bitstream SHA-256:
  `67177394cbeb6e26c27e8145bf37112895f9c5f5b00d67cb6f4b83d1cc1d805d`
- Vivado 2022.2: setup `WNS = +0.434 ns`, `TNS = 0`, hold `WHS = +0.010 ns`,
  `THS = 0`, `WPWS = +0.472 ns` (all clocks; `All user specified timing constraints are met`).
  Utilization: `43,750 LUT` (37.35%), `37,552 FF` (16.03%), `30.5 BRAM` (21.18%),
  `4 URAM` (6.25%), `2 DSP` (0.16%).
- **Unified RD/WR `pcie-bench`-style AXI DMA probe** (`ethtool -t eth2` 6/6 PASS,
  `16..1024 B`, unaligned sizes with 16 B-aligned write-probe stride, `fixed_addr`,
  `relax`, depth `1..32`, single-line percentiles + full `log2` histogram):
  - Latency (`128 B`, `n=64`): RD `min=330 p50=350 p99=350 max=350 avg=349 ns`
    (`[320..630]=64`); WR `min=p50=p99=max=avg=250 ns` (`[160..310]=64`).
    Size sweep `p50` (`16/64/128/256/512/1024 B`): RD `280/310/350/410/590/890 ns`;
    WR `170/200/250/350/510/830 ns`.
  - Saw-tooth BW (`dep=16`, `16/64/65/128/129/255/256/512/1024 B`):
    RD `519/1584/1289/1594/1429/1508/1597/1597/1597 MB/s` (99.8% of 1600 MB/s peak);
    WR `398/912/807/1162/1068/1341/1346/1461/1526 MB/s` (`beats + 3` cyc/op).
  - Depth sweep (`128 B x 1024`, `dep=1/2/4/8/16/32`):
    RD `359/717/1415/1581/1594/1594 MB/s`; WR `492/983/1162/1162/1162/1162 MB/s`.
  - Fixed-address vs sequential (`128 B x 1024`, `dep=16`): identical
    (`RD 1594 MB/s`, `WR 1162 MB/s`).
  - Post-probe health: ICMP 10/10 (`0.214 ms` avg, `0.165 ms` min),
    `recover_count=0`, `needs_reload=0`, `sq_err=0`, `dma_err=0`, `ibuf_free=256`.
- Earlier baseline (`4e8863e2...`) verified TX/RX checksum offloads, SFP+ EEPROM
  via `ethtool -m`, ICMP 20/20 (0.155 ms avg), and 256 MiB bidirectional random
  TCP MD5 integrity check at both MTU 1500 and MTU 8972.
- **10G link-drop / RX-reset auto-recovery verified** (`eth-if10`/`eth-macphy10`
  `xgmii_rst` decoupled from `rx_reset_done` + `macphy10_rx_cdc` mid-frame abort
  + driver `nkl_macphy_cfg` self-heal and `nkl_nic_remove` DMA quiesce): 450 ms
  continuous RX watchdog reset storm (`6,792` `rx_reset_done=0` samples,
  `39,734` `link_up=0` samples) saw `0` `tx_reset_done` drops, `0` `MAC_CTRL`
  clears, and `0` MAC counter resets; 5/5 drop/replug cycles auto-recovered in
  0–10 ms with `ibuf_free=256/256`, `recover_count=0`, `needs_reload=0`,
  `ethtool -t` PASS, and 10/10 ICMP echo replies. Clean `rmmod nkl_nic` ->
  `xmutil unloadapp`/`loadapp` -> `insmod` verified even after a forced
  full PMA reset (`r1.0.15`).
- Jumbo TCP (`-M 8900`): **7.73 Gbps TX** (`-P1`, 0 retr), **9.90 Gbps TX**
  (`-P4`, 0 retr, 10GbE wire rate), **6.86–6.89 Gbps RX** (`-P1`),
  **9.91 Gbps RX** (`-P4`, 10GbE wire rate), with zero TCP/IP checksum errors,
  MAC RX errors, DMA/SQ errors, RX queue drops, or `eth-ibuf` drops
  (`ibuf_free_min = 185/256`).
- Standard MTU 1500 TCP (`-M 1460`, zero-copy unaligned TX + pipelined 1024 B
  RX + NAPI defer `2/20 us`): **3.63 Gbps TX** (`-P1`, 0 retr),
  **6.27–6.93 Gbps TX** (`-P4`, 0 retr), **4.37 Gbps RX** (`-P1`, 0 retr),
  **7.02 Gbps RX** (`-P4`), **7.10 Gbps RX** (`-P8`), with
  `tx_frames == mac_tx_frames` (zero `NETDEV_TX_BUSY` retries).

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
    module can hang the PS.** Two separate traps, both observed on this platform:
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
    After those hard hangs, `nkl_nic.ko` on the board came back as a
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
    last forwarded line is all you get — those hangs stop right
    after the probe line with no oops, which points at a PS/AXI lockup
    rather than a kernel fault.

## Resource footprint

Routed build of the current bitstream (Vivado 2022.2, `xck26-sfvc784-2LV-c`):

| LUT as Logic | Slice Registers | RAMB36 / RAMB18 | URAM | DSP | Setup WNS |
|---|---|---|---|---|---|
| 42,503 (36.29 %) | 37,168 (15.87 %) | 30.5 tiles | 4 | 1 | +0.221 ns |

Both packet pools are symmetric (`256 blocks x 8 words x 128b = 32 KiB`,
one 2-URAM payload macro each). Egress additionally keeps a per-frame
`ctx_ram` and a `64x256` seal FIFO in RAMB18 (frames must be held until
sealed and drained by the MAC), whereas ingress uses small distributed-RAM
tables and queues its `472x256` PHV FIFO in a RAMB18.

## Open items

- **Intermittent hard hang at probe**: last netconsole message is the probe
  line, then silence with no oops (consistent with a PS/AXI lockup) and power
  cycle needed. `loadapp` → `insmod` ordering is necessary but not sufficient.
- **Multi-stream jumbo RX** now reaches **9.91 Gbps** wire rate with the
  1024 B pipelined RX write mover and `BURST_OUT=16` (`ibuf_free_min = 185/256`
  even on the 32 KiB `eth-ibuf`). Under extreme unpaced micro-bursts or
  simultaneous bidirectional saturation, larger `eth-ibuf` URAM depth
  (64–128 KiB), IEEE 802.3x PAUSE, or a second HP port remain available
  hardware levers.
- `generic-uio` overlay variant for `model/sfp_read.py` and
  `model/nic_loopback.py` (on the `nickel,nkl-nic` overlay, EEPROM is via
  `ethtool -m`; frame loopback uses `nic_pkt_loop.py` plus a peer).
- `rx_recover=1` works in pause/resume tests but stays off by default; needs
  a longer soak before enabling.
