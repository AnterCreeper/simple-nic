#!/usr/bin/env python3
"""Render a parameterized store-and-forward Ethernet ingress packet buffer.

The PHV queue is an instance of the stream-sync-fifo asset, generated
separately with the name given by --phv-fifo.

The MAC-side boundary has three generated topologies: a direct connection
(mac_data_width == data_width, single clock), an R:1 packing gearbox
(narrower MAC stream on the same clock), and a stream-async-fifo CDC from
mac_clk (--mac-fifo names the separately generated stream-async-fifo
instance), preceded by the gearbox when the width also differs.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

import yaml
from packet_buffer_adapter_schema import PacketBufferMemoryAdapter

ROOT = Path(__file__).parent
TEMPLATE = ROOT / "templates" / "eth_ingress_buffer.sv.tpl"
HDR_EXTRACT_TEMPLATE = ROOT / "templates" / "rx_hdr_extract.sv.tpl"

HDL_RESERVED = frozenset(
    {
        "always",
        "always_ff",
        "assign",
        "begin",
        "case",
        "else",
        "end",
        "endcase",
        "endmodule",
        "if",
        "input",
        "localparam",
        "logic",
        "module",
        "output",
        "parameter",
        "reg",
        "wire",
    }
)

NAME_RE = r"[A-Za-z][A-Za-z0-9_]{0,63}"


def positive(value: str) -> int:
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be positive")
    return parsed


def nonnegative(value: str) -> int:
    parsed = int(value)
    if parsed < 0:
        raise argparse.ArgumentTypeError("must not be negative")
    return parsed


def at_least_two(value: str) -> int:
    parsed = positive(value)
    if parsed < 2:
        raise argparse.ArgumentTypeError("must be at least 2")
    return parsed


def block_words(value: str) -> int:
    parsed = positive(value)
    if parsed < 2:
        raise argparse.ArgumentTypeError("must be at least 2")
    if parsed & (parsed - 1):
        raise argparse.ArgumentTypeError(
            "must be a power of two (slot addressing concatenates offset)"
        )
    return parsed


def data_width(value: str) -> int:
    parsed = positive(value)
    if parsed % 8 != 0:
        raise argparse.ArgumentTypeError("must be a multiple of 8")
    return parsed


def mhz(value: str) -> float:
    parsed = float(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be positive")
    return parsed


def load_adapter(path: Path) -> PacketBufferMemoryAdapter:
    raw = yaml.safe_load(path.read_text())
    if raw is None:
        raise ValueError(f"empty packet buffer adapter: {path}")
    return PacketBufferMemoryAdapter.model_validate(raw)


def render(template: Path, values: dict[str, str]) -> str:
    text = template.read_text()
    for name, value in values.items():
        text = text.replace(f"@{name}@", value)
    unresolved = sorted(set(re.findall(r"@[A-Z][A-Z0-9_]*@", text)))
    if unresolved:
        raise ValueError(f"unresolved template values: {unresolved}")
    return text


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--module", required=True)
    parser.add_argument("--num-blocks", required=True, type=at_least_two)
    parser.add_argument("--block-words", required=True, type=block_words)
    parser.add_argument("--data-width", required=True, type=data_width)
    parser.add_argument("--max-frame-bytes", required=True, type=positive)
    parser.add_argument("--hdr-ext-entries", type=nonnegative, default=0)
    parser.add_argument("--hdr-ext-bytes", type=nonnegative, default=0)
    parser.add_argument("--mac-data-width", type=data_width)
    parser.add_argument("--mac-fifo")
    parser.add_argument("--clk-mhz", type=mhz)
    parser.add_argument("--mac-clk-mhz", type=mhz)
    parser.add_argument("--adapter", required=True, type=Path)
    parser.add_argument("--macro", required=True)
    parser.add_argument("--next-ram", required=True)
    parser.add_argument("--rctx-ram", required=True)
    parser.add_argument("--ftab-ram", required=True)
    parser.add_argument("--id-ram", required=True)
    parser.add_argument("--phv-fifo", required=True)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    names = {
        "module": args.module,
        "macro": args.macro,
        "next-ram": args.next_ram,
        "rctx-ram": args.rctx_ram,
        "ftab-ram": args.ftab_ram,
        "id-ram": args.id_ram,
        "phv-fifo": args.phv_fifo,
    }
    if args.mac_fifo is not None:
        names["mac-fifo"] = args.mac_fifo
    for name, value in names.items():
        if re.fullmatch(NAME_RE, value) is None:
            parser.error(f"{name} must be a valid identifier of at most 64 characters")
    reserved = set(names.values())
    if reserved & HDL_RESERVED:
        parser.error("module and dependency names must not be HDL reserved words")
    if len(reserved) != len(names):
        parser.error("module and dependency names must differ from each other")

    if args.hdr_ext_entries > 16:
        parser.error("hdr_ext_entries must be in the range 0..16")
    if args.hdr_ext_entries == 0 and args.hdr_ext_bytes > 0:
        parser.error("hdr_ext_bytes requires hdr_ext_entries > 0")
    if args.hdr_ext_entries > 0 and (
        args.hdr_ext_bytes == 0
        or args.hdr_ext_bytes > 256
        or args.hdr_ext_bytes > args.max_frame_bytes
    ):
        parser.error(
            "hdr_ext_bytes must be in the range 1..min(256, max_frame_bytes) "
            "when header extract is enabled"
        )

    keep_width = args.data_width // 8
    max_frame_words = -(-args.max_frame_bytes // keep_width)
    max_frame_blocks = -(-max_frame_words // args.block_words)
    if max_frame_blocks > args.num_blocks:
        parser.error(
            f"max_frame_bytes {args.max_frame_bytes} needs {max_frame_blocks} blocks, "
            f"exceeding num_blocks {args.num_blocks}"
        )

    # Live frames are bounded by the pool (each holds at least one block)
    # and by the all-64B-min-frame rate one block stream can commit.
    max_frames = min(args.num_blocks, max(2, args.num_blocks * args.block_words * keep_width // 64))

    mac_data_width = args.mac_data_width if args.mac_data_width is not None else args.data_width
    if mac_data_width > args.data_width:
        parser.error("mac_data_width must not exceed data_width")
    if args.data_width % mac_data_width != 0:
        parser.error("mac_data_width must divide data_width")
    mac_cdc = args.mac_fifo is not None
    if mac_cdc and (args.clk_mhz is None or args.mac_clk_mhz is None):
        parser.error("clk_mhz and mac_clk_mhz are required with mac_fifo")
    if not mac_cdc and (args.clk_mhz is not None or args.mac_clk_mhz is not None):
        parser.error("clk_mhz and mac_clk_mhz are only meaningful with mac_fifo")
    if mac_cdc and args.mac_clk_mhz * mac_data_width > args.clk_mhz * args.data_width:
        parser.error(
            "mac_clk_mhz * mac_data_width must not exceed clk_mhz * data_width: "
            "the MAC side would outrun the unconditional drain and overflow the "
            "RX CDC FIFO"
        )

    boundary = ""
    if mac_cdc:
        boundary += render(ROOT / "templates" / "rx_mac_sync.sv.tpl", {})
    boundary += render(
        ROOT
        / "templates"
        / (
            "rx_src_gearbox.sv.tpl" if mac_data_width != args.data_width else "rx_src_direct.sv.tpl"
        ),
        {
            "MCLK": "mac_clk" if mac_cdc else "clk",
            "MRST": "mac_core_rst_n" if mac_cdc else "core_rst_n",
        },
    ) + render(
        ROOT / "templates" / ("rx_sink_cdc.sv.tpl" if mac_cdc else "rx_sink_direct.sv.tpl"),
        {"MAC_FIFO": args.mac_fifo or ""},
    )
    kinds = []
    if mac_cdc:
        kinds.append("cdc")
    if mac_data_width != args.data_width:
        kinds.append(f"gearbox {args.data_width // mac_data_width}:1")
    boundary_kind = " + ".join(kinds) if kinds else "direct"

    hdr_ext = args.hdr_ext_entries > 0
    hdr_extract = (
        render(
            HDR_EXTRACT_TEMPLATE,
            {
                "HDR_EXT_ENTRIES": str(args.hdr_ext_entries),
                "HDR_EXT_BYTES": str(args.hdr_ext_bytes),
            },
        )
        if hdr_ext
        else ""
    )

    adapter = load_adapter(args.adapter)
    text = render(
        TEMPLATE,
        {
            "MODULE": args.module,
            "NUM_BLOCKS": str(args.num_blocks),
            "BLOCK_WORDS": str(args.block_words),
            "DATA_WIDTH": str(args.data_width),
            "MAX_FRAME_BYTES": str(args.max_frame_bytes),
            "MAX_FRAMES": str(max_frames),
            "HDR_EXT_ENTRIES": str(args.hdr_ext_entries),
            "HDR_EXT_BYTES": str(args.hdr_ext_bytes),
            "HDR_EXT_PARAMS": (
                f",\n    parameter HDR_EXT_ENTRIES = {args.hdr_ext_entries},\n"
                f"    parameter HDR_EXT_BYTES   = {args.hdr_ext_bytes},\n"
                "    parameter HDR_EXT_WIDTH   = HDR_EXT_BYTES * 8,\n"
                "    parameter HDR_IDX_WIDTH   = "
                "(HDR_EXT_ENTRIES > 1) ? $clog2(HDR_EXT_ENTRIES) : 1,\n"
                "    parameter HDR_OFF_WIDTH   = LEN_WIDTH,\n"
                "    parameter HDR_LEN_WIDTH   = $clog2(HDR_EXT_BYTES + 1)"
                if hdr_ext
                else ""
            ),
            "HDR_RULE_PORTS": (
                "\n    input  wire                        hdr_rule_wr_en,\n"
                "    input  wire [HDR_IDX_WIDTH-1:0]    hdr_rule_wr_idx,\n"
                "    input  wire                        hdr_rule_wr_valid,\n"
                "    input  wire [HDR_OFF_WIDTH-1:0]    hdr_rule_wr_off,\n"
                "    input  wire [HDR_LEN_WIDTH-1:0]    hdr_rule_wr_len,"
                if hdr_ext
                else ""
            ),
            "HDR_PHV_PORTS": (
                "    output wire [HDR_EXT_WIDTH-1:0]    rd_phv_hdr,\n"
                "    output wire [HDR_EXT_BYTES-1:0]    rd_phv_hdr_vld,\n"
                if hdr_ext
                else ""
            ),
            "HDR_EXTRACT": hdr_extract.rstrip("\n"),
            "PHV_WIDTH": "PHV_WIDTH" if hdr_ext else "SLOT_WIDTH+LEN_WIDTH",
            "PHV_IN_DATA": (
                "{commit_head_q, commit_len, hdr_data_q, hdr_mask_q}"
                if hdr_ext
                else "{commit_head_q, commit_len}"
            ),
            "PHV_CTAG_SELECT": (
                "PHV_WIDTH-1 -: SLOT_WIDTH" if hdr_ext else "SLOT_WIDTH+LEN_WIDTH-1 -: SLOT_WIDTH"
            ),
            "PHV_LEN_SELECT": (
                "HDR_EXT_WIDTH+HDR_EXT_BYTES+LEN_WIDTH-1 -: LEN_WIDTH"
                if hdr_ext
                else "LEN_WIDTH-1:0"
            ),
            "PHV_HDR_OUTPUTS": (
                "assign rd_phv_hdr     = phv_dout[HDR_EXT_WIDTH+HDR_EXT_BYTES-1 -: "
                "HDR_EXT_WIDTH];\n"
                "assign rd_phv_hdr_vld = phv_dout[HDR_EXT_BYTES-1:0];"
                if hdr_ext
                else ""
            ),
            "MAC_DATA_WIDTH": str(mac_data_width),
            "MAC_PORTS": (
                "\n    input  wire                   mac_clk,"
                "\n    input  wire                   mac_rst_n,"
                if mac_cdc
                else ""
            ),
            "NEXT_RAM": args.next_ram,
            "RCTX_RAM": args.rctx_ram,
            "FTAB_RAM": args.ftab_ram,
            "ID_RAM": args.id_ram,
            "PHV_FIFO": args.phv_fifo,
            "BOUNDARY_KIND": boundary_kind,
            "RX_BOUNDARY": boundary.rstrip("\n"),
            "MEMORY": adapter.template.replace("@MACRO@", args.macro),
        },
    )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text)


if __name__ == "__main__":
    main()
