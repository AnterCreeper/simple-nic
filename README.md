# simple-nic

10GbE NIC on the Xilinx Kria KR260 (`xck26-sfvc784`, K26 Zynq UltraScale+):
Linux netdev driver, TX/RX checksum offload, RSS queue steering, and SFP+ I2C
EEPROM access. PS controls PL over `M_AXI_HPM0_FPD`; PL DMA moves frames over
`S_AXI_HP0_FPD` (no PCIe). Hardware-verified up to **9.9 Gbps** jumbo TX.

The repository is **self-contained**: IP blocks and their RTL generators are
vendored under `ip/`, and XLS mover cores are pre-generated under `rtl/xls/`.
Neither SiliconAIO nor XLS is needed to build or simulate.

Docs: [architecture](doc/architecture.md) · [driver](doc/driver.md) ·
[register map](doc/registers.md) · [ethtool](doc/ethtool.md) ·
[hardware benchmarks & gotchas](doc/hardware-notes.md) ·
[prebuilt kit](prebuilt/README.md)

## Quick start (prebuilt kit, no Vivado needed)

`prebuilt/` ships a timing-closed, board-verified bitstream + matching `.dtbo`
+ `shell.json` + driver (`nkl_nic.ko` prebuilt for `6.8.0-1036-xilinx`; script
rebuilds on the board if your kernel differs and headers are installed).

```sh
git clone https://github.com/AnterCreeper/simple-nic.git
cd simple-nic
./prebuilt/deploy.sh ubuntu@<board-ip>            # or --local on the board, --dry-run to check
# equivalent: make deploy-prebuilt KRIA_HOST=ubuntu@<board-ip>
```

After loading, apply your NetworkManager MTU/peer-route profile (`ip link up`
alone keeps MTU 1500). Details and reload-safety notes: `prebuilt/README.md`
and [hardware notes](doc/hardware-notes.md).

## Build and test from source

Requirements:

| Tool | Needed for | Notes |
|---|---|---|
| Python 3 + `pip install -r requirements.txt` | `stage`, `sim` | `pydantic>=2`, `PyYAML`, `cocotb>=2.0`, `cocotbext-axi` |
| Icarus Verilog (tested 12.0) | `sim` | |
| Vivado 2022.2+ | `gen-local`, `bit-local` (local) or `gen`, `bit` (ssh) | k26 not supported by 2021.x; `VIVADO` defaults to `vivado` in PATH |
| XLS (`XLS_ROOT`, `XLS_RUN`) | `make xls` **only** | regenerates `rtl/xls/*.sv` from `rtl/*.x`; pre-generated cores are committed |
| `dtc` | `dtbo`, `deploy` | device-tree compiler |

```sh
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
make stage                                # build/assets/ RTL from ip/ + rtl/xls/
make sim                                  # full 8-test suite (~78 min in Icarus)
COCOTB_TEST_FILTER=test_top_smoke make sim # quick smoke (~1 min)
make dtbo                                 # DTS -> build/simple_nic.dtbo
make gen-local VIVADO=/path/to/vivado      # fast BD wiring check (or make gen BUILD_HOST=...)
make bit-local VIVADO=/path/to/vivado      # bitstream in build/vivado/ (or make bit BUILD_HOST=...)
make deploy                               # deploy locally built bit.bin + dtbo (needs make bit first)
```

`BUILD_HOST` is empty by default: remote `make bit`/`make gen` require
`BUILD_HOST=user@host`. `KRIA_KEY` is optional for ssh-agent/default keys.

## Repository layout

- `rtl/` — `simple_nic_top.v` integration shell, AXI-Lite CDC, queue-pair wrapper, mover wrappers + `.x` DSLX, memory macros
- `ip/` — vendored SiliconAIO IP RTL and Python generators (provenance & licenses in `ip/README.md` and `CHECKPOINT.json`)
- `syn/vivado/` — Vivado block-design build TCL and IOBUF top wrapper
- `dts/` — `simple_nic.dtsi` overlay (`nickel,nkl-nic` at `0xA0000000`, GIC SPI 121–128)
- `driver/` — out-of-tree Linux `nkl_nic.ko` (`make -C driver` on board)
- `sim/`, `tb/` — Icarus + cocotb tests; `model/` — board EEPROM/UIO/raw-packet test scripts
- `prebuilt/` — prebuilt bitstream/dtbo/driver kit and one-click `deploy.sh`
- `scripts/sync_checkpoint.py`, `CHECKPOINT.json` — upstream checkpoint sync tool and manifest
- `doc/` — architecture, driver, register map, ethtool and hardware notes

## Updating from upstream (checkpoint workflow)

This repo is a checkpoint of nickel `main/simple-kria` + SiliconAIO IP assets.
Use `scripts/sync_checkpoint.py` (stdlib Python 3) to pull updates deliberately:

```sh
python3 scripts/sync_checkpoint.py --siliconaio /path/to/siliconaio --ip eth-ibuf eth-ebuf   # selected IP only
python3 scripts/sync_checkpoint.py --siliconaio /path/to/siliconaio --all-ip                # all vendored IP
python3 scripts/sync_checkpoint.py --project-from-nickel /path/to/nickel                    # project files from nickel
python3 scripts/sync_checkpoint.py --check                                                  # verify manifest hashes
```

- Project sync never overwrites this `Makefile`, `README.md`, `LICENSE*` or `rtl/xls/`, and maps `simple_kria`→`simple_nic` automatically. Review upstream `Makefile`/`README.md` changes manually.
- After a sync: review `git diff`, run `make sim` (and `make xls` first if `rtl/*.x` changed). If RTL/DTS/driver changed, also refresh `prebuilt/` (see `prebuilt/README.md`).

## License

RTL, generators and scripts are MIT (see `LICENSE` and `NOTICE`); third-party
notices in `LICENSES/`. The Linux driver `driver/nkl_nic.c` is GPL-2.0.
