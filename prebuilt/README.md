# Prebuilt deployment kit

Ready-to-load KR260 app `simple_nic`: no Vivado, XLS or SiliconAIO needed.

- `simple_nic.bit.bin` — PL bitstream. SHA-256 `5f0267781f91eaa71f752e4d79435fe3e0bf8be182cd02d6563cd6dcd7adfcb1`, byte-identical to the 2026-12-24 board-verified baseline (see `../doc/hardware-notes.md`); Vivado 2022.2, all timing constraints met.
- `simple_nic.dtbo` — matching overlay (`nickel,nkl-nic` at `0xA0000000`, `firmware-name = "simple_nic.bit.bin"`) from `../dts/simple_nic.dtsi`.
- `shell.json` — `XRT_FLAT` manifest for `xmutil`.
- `nkl_nic.ko` — prebuilt driver for kernel **`6.8.0-1036-xilinx`** (`vermagic=6.8.0-1036-xilinx SMP preempt mod_unload modversions aarch64`), GPL-2.0.
- `SHA256SUMS` — checked by `deploy.sh` before anything touches the board.

## Deploy

From a host with ssh/scp access (no build step needed):

```sh
git clone https://github.com/AnterCreeper/simple-nic.git
cd simple-nic
./prebuilt/deploy.sh ubuntu@<board-ip>            # or make deploy-prebuilt KRIA_HOST=...
./prebuilt/deploy.sh --dry-run ubuntu@<board-ip>  # checksum + kernel check only, changes nothing
```

Directly on the board: `./prebuilt/deploy.sh --local`.
Options: `--key PATH` (or `KRIA_KEY` env), `--no-driver` (PL only). Default
target is `KRIA_HOST` or `ubuntu@kria.local`.

What the script does, in safe reload order ([hardware notes](../doc/hardware-notes.md) gotcha #17):
checks sha256 and driver match → `rmmod nkl_nic` (if loaded) → `xmutil unloadapp`
→ installs files to `/lib/firmware/xilinx/simple_nic/` → `xmutil loadapp simple_nic`
→ `insmod` driver → prints `lsmod`, `ip -br link` and `dmesg`.

- **Other kernel version**: if `vermagic` differs, `deploy.sh` builds `driver/` on
  the board against `/lib/modules/$(uname -r)/build` **before touching PL** (needs
  board kernel headers). Aborts cleanly if it cannot build a matching `.ko`.
- **After load**: `xmutil loadapp` does not persist across reboots. Apply your
  NetworkManager MTU/peer-route profile (`ip link up` alone keeps MTU 1500).

## Refreshing this kit (maintainers)

`scripts/sync_checkpoint.py` does not update `prebuilt/`. After RTL/DTS/driver
changes pass `make sim` and a timing-closed `make bit`:

```sh
cp build/vivado/simple_nic.bit.bin prebuilt/simple_nic.bit.bin
dtc -I dts -O dtb -o prebuilt/simple_nic.dtbo dts/simple_nic.dtsi
# update prebuilt/nkl_nic.ko from a matching board build, then:
(cd prebuilt && sha256sum simple_nic.bit.bin simple_nic.dtbo shell.json nkl_nic.ko > SHA256SUMS)
```

Update the SHA-256 above to match, and verify with `deploy.sh --dry-run`.
