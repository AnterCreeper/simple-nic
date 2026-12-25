# Prebuilt deployment kit (`simple_nic`)

Ready-to-load bitstream + device-tree overlay + firmware manifest + kernel
driver for the Xilinx Kria KR260 (`xck26-sfvc784-2LV-c`). **No Vivado, XLS,
SiliconAIO checkout or Python environment is needed to deploy this kit.**

## Contents

| File | Purpose |
|---|---|
| `simple_nic.bit.bin` | Bootgen-converted ZynqMP PL bitstream for `xmutil` (`XRT_FLAT`), ~7.8 MB |
| `simple_nic.dtbo` | Device-tree overlay (`fpga_full` + `nickel,nkl-nic` at `0xA0000000`, GIC SPI 121–128, `firmware-name = "simple_nic.bit.bin"`) |
| `shell.json` | Kria firmware manifest (`shell_type: XRT_FLAT`, `num_slots: 1`) |
| `nkl_nic.ko` | Prebuilt ARM64 kernel driver for **`6.8.0-1036-xilinx`** (`vermagic=6.8.0-1036-xilinx SMP preempt mod_unload modversions aarch64`, GPL-2.0) |
| `SHA256SUMS` | SHA-256 checksums of the four files above (verified by `deploy.sh` before anything runs) |
| `deploy.sh` | One-click deploy script (from a host over ssh, or directly on the board with `--local`) |

## Provenance

- **`simple_nic.bit.bin` SHA-256**:
  `5f0267781f91eaa71f752e4d79435fe3e0bf8be182cd02d6563cd6dcd7adfcb1` — byte-for-byte
  identical to the bitstream verified on KR260 hardware on 2026-12-24 in the
  top-level README (`ethtool -t` pass, TX/RX checksum offloads on, 8.97 Gbps
  jumbo TCP `-P4` TX, 7.08 Gbps RX, ICMP 20/20, zero checksum/MAC/DMA errors).
- Rebuilt and verified with Vivado 2022.2: `All user specified timing constraints
  are met`. Utilization: 42,023 logic LUT (45,314 total CLB LUTs, 38.69 %),
  22.5 BRAM tiles, 4 URAM, 1 DSP.
- `simple_nic.dtbo` is built with `dtc` from the matching `dts/simple_nic.dtsi`
  in this repository, and `nkl_nic.ko` was compiled on the board against
  `/lib/modules/6.8.0-1036-xilinx/build` from `driver/nkl_nic.c`.
- **Kernel version coupling**: `nkl_nic.ko` only loads on the exact kernel
  release above. If the board runs a different kernel (e.g. after `apt` kernel
  updates), `deploy.sh` automatically compiles `driver/nkl_nic.c` on the board
  against `/lib/modules/$(uname -r)/build` **before touching the PL**, as long
  as kernel headers are installed on the board (`linux-headers-$(uname -r)`).
  You can also pass `--no-driver` to deploy only PL firmware.

## One-click deploy

From a Linux host with `ssh`/`scp` access to the board (clone the repo, no
build step needed):

```sh
git clone https://github.com/AnterCreeper/simple-nic.git
cd simple-nic
./prebuilt/deploy.sh ubuntu@<board-ip>
# or: make deploy-prebuilt KRIA_HOST=ubuntu@<board-ip>
# optional ssh key: ./prebuilt/deploy.sh --key ~/.ssh/kria_key ubuntu@<board-ip>
```

Directly **on the board** (e.g. after `git clone` on the KR260 itself):

```sh
./prebuilt/deploy.sh --local
```

Verify readiness **without changing board state** (`--dry-run`):

```sh
./prebuilt/deploy.sh --dry-run ubuntu@<board-ip>
# checks local + remote SHA256SUMS, checks target arch is aarch64 and driver
# vermagic/source compatibility; never runs xmutil, rmmod or insmod
```

### What deployment does (and the reload order)

Because reloading PL around a live driver on this platform can hang the PS
(see *Hardware gotchas* #17 in the top-level README), the script strictly:

1. Verifies SHA-256 checksums and resolves a compatible driver `.ko` (using the
   prebuilt one when `vermagic` matches, otherwise compiling on the board).
   If no compatible driver can be obtained, it aborts **before touching PL**.
2. If `nkl_nic` is currently loaded: `sudo rmmod nkl_nic`.
3. Runs `sudo xmutil unloadapp` to clear any previously applied overlay.
4. Installs `simple_nic.bit.bin`, `simple_nic.dtbo`, `shell.json` into
   `/lib/firmware/xilinx/simple_nic/` and runs `sudo xmutil loadapp simple_nic`.
5. Runs `sudo insmod` on the matching `nkl_nic.ko`, then prints `lsmod`,
   `ip -br link` and recent `dmesg` so you can confirm probe success.

Options: `--dry-run` (verify only), `--no-driver` (PL only), `--key PATH` /
`KRIA_KEY` env (ssh key), `--local` (run on board), `KRIA_HOST` env (default
target `ubuntu@kria.local`).

## After loading

- `sudo xmutil loadapp` is **not persistent across reboots**; re-run
  `deploy.sh` after a board power cycle (and if the module auto-loaded from an
  earlier install, unload it first — `deploy.sh` already handles `rmmod`).
- Bringing up the netdev needs your MTU/peer-route profile: on the stock Kria
  setup used here, `ip link set up` alone leaves MTU 1500 and missing peer
  routes. Re-apply your NetworkManager connection profile (jumbo MTU 8972 +
  peer route; see the top-level README "Build, deploy, run"). Verify with
  `ethtool -i <iface>` and `ethtool -S <iface>`.
- If a hard PS/AXI hang ever occurs during PL reload, a power cycle is required
  (and remove stale `nkl_nic.ko` before rebuilding on board; see gotcha #18).

## Maintainer note: refreshing this kit after checkpoint updates

`prebuilt/` is **not** updated by `scripts/sync_checkpoint.py` automatically.
After merging RTL/DTS/driver changes and passing `make sim` + timing-closed
`make bit` (or a hardware-verified Vivado build):

```sh
cp build/vivado/simple_nic.bit.bin prebuilt/simple_nic.bit.bin
dtc -I dts -O dtb -o prebuilt/simple_nic.dtbo dts/simple_nic.dtsi
# rebuild nkl_nic.ko for the target board kernel (or copy the updated board .ko),
# keep shell.json unchanged, then regenerate SHA256SUMS:
cd prebuilt && sha256sum simple_nic.bit.bin simple_nic.dtbo shell.json nkl_nic.ko > SHA256SUMS
```

Update the SHA-256 and provenance notes in this file to match the new bitstream,
and verify the kit with `./prebuilt/deploy.sh --dry-run` against a real board.
