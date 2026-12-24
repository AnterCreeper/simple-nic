#!/usr/bin/env python3
"""Render a parameterized store-and-forward Ethernet egress packet buffer.

The two FIFOs (free-block store and sealed-frame queue) are instances of
the stream-sync-fifo asset, generated separately with the names given by
--block-fifo and --seal-fifo.

The MAC-side boundary has three generated topologies: a direct connection
(mac_data_width == data_width, single clock), a 1:RATIO gearbox (narrower
MAC stream on the same clock), and a stream-async-fifo CDC into mac_clk
(--mac-fifo names the separately generated stream-async-fifo instance),
followed by the gearbox when the width also differs.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

import yaml
from packet_buffer_adapter_schema import PacketBufferMemoryAdapter

ROOT = Path(__file__).parent
TEMPLATE = ROOT / "templates" / "eth_egress_buffer.sv.tpl"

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
        raise argparse.ArgumentTypeError("must be nonnegative")
    return parsed


def at_least_two(value: str) -> int:
    parsed = positive(value)
    if parsed < 2:
        raise argparse.ArgumentTypeError("must be at least 2")
    return parsed


def block_words(value: str) -> int:
    parsed = positive(value)
    if parsed & (parsed - 1):
        raise argparse.ArgumentTypeError("must be a power of two")
    return parsed


def data_width(value: str) -> int:
    parsed = positive(value)
    if parsed % 8 != 0:
        raise argparse.ArgumentTypeError("must be a multiple of 8")
    keep = parsed // 8
    if keep & (keep - 1):
        raise argparse.ArgumentTypeError("must have a power-of-two byte width")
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
    parser.add_argument("--max-frames", type=positive)
    parser.add_argument("--hdr-rep-entries", type=nonnegative, default=0)
    parser.add_argument("--hdr-rep-bytes", type=nonnegative, default=0)
    parser.add_argument("--mac-data-width", type=data_width)
    parser.add_argument("--mac-fifo")
    parser.add_argument("--clk-mhz", type=mhz)
    parser.add_argument("--mac-clk-mhz", type=mhz)
    parser.add_argument("--adapter", required=True, type=Path)
    parser.add_argument("--macro", required=True)
    parser.add_argument("--next-ram", required=True)
    parser.add_argument("--ctx-ram", required=True)
    parser.add_argument("--len-ram", required=True)
    parser.add_argument("--block-fifo", required=True)
    parser.add_argument("--seal-fifo", required=True)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    names = {
        "module": args.module,
        "macro": args.macro,
        "next-ram": args.next_ram,
        "ctx-ram": args.ctx_ram,
        "len-ram": args.len_ram,
        "block-fifo": args.block_fifo,
        "seal-fifo": args.seal_fifo,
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

    keep_width = args.data_width // 8
    max_frame_words = -(-args.max_frame_bytes // keep_width)
    max_frame_blocks = -(-max_frame_words // args.block_words)
    if max_frame_blocks > args.num_blocks:
        parser.error(
            f"max_frame_bytes {args.max_frame_bytes} needs {max_frame_blocks} blocks, "
            f"exceeding num_blocks {args.num_blocks}"
        )
    # Live frames each hold at least one reserved or allocated block, so
    # the sealed FIFO never needs more than num_blocks records; a smaller
    # depth is safe and only makes grants wait. The FIFO asset requires a
    # depth of at least two.
    max_frames = args.max_frames if args.max_frames is not None else args.num_blocks
    if max_frames > args.num_blocks:
        parser.error("max_frames must not exceed num_blocks")
    if max_frames < 2:
        parser.error("max_frames must be at least 2 (FIFO asset minimum depth)")

    if args.hdr_rep_entries > 16:
        parser.error("hdr_rep_entries must not exceed 16")
    if args.hdr_rep_entries == 0 and args.hdr_rep_bytes > 0:
        parser.error("hdr_rep_bytes must be zero when hdr_rep_entries is zero")
    if args.hdr_rep_entries > 0:
        if args.hdr_rep_bytes == 0:
            parser.error("hdr_rep_bytes must be positive when hdr_rep_entries is enabled")
        if args.hdr_rep_bytes > 256:
            parser.error("hdr_rep_bytes must not exceed 256")
        if args.hdr_rep_bytes > args.max_frame_bytes:
            parser.error("hdr_rep_bytes must not exceed max_frame_bytes")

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
            "the MAC side would outrun the drain and underrun the MAC TX buffer "
            "mid-frame"
        )

    adapter = load_adapter(args.adapter)
    boundary = render(
        ROOT / "templates" / ("tx_src_cdc.sv.tpl" if mac_cdc else "tx_src_direct.sv.tpl"),
        {"MAC_FIFO": args.mac_fifo or ""},
    ) + render(
        ROOT
        / "templates"
        / (
            "tx_sink_gearbox.sv.tpl"
            if mac_data_width != args.data_width
            else "tx_sink_direct.sv.tpl"
        ),
        {
            "MCLK": "mac_clk" if mac_cdc else "clk",
            "MRST": "mac_rst_n" if mac_cdc else "rst_n",
        },
    )
    kinds = []
    if mac_cdc:
        kinds.append("cdc")
    if mac_data_width != args.data_width:
        kinds.append(f"gearbox 1:{args.data_width // mac_data_width}")
    boundary_kind = " + ".join(kinds) if kinds else "direct"

    hdr_rep_width = args.hdr_rep_bytes * 8
    patch_enabled = args.hdr_rep_entries > 0

    hdr_params = ""
    hdr_ports = ""
    hdr_logic = ""
    seal_decl = "localparam SEAL_W = 2*SLOT_WIDTH + LEN_WIDTH + 1;"
    seal_patch = ""
    sf_len = "sfh_data_q[LEN_WIDTH:1]"
    sf_err = "sfh_data_q[0]"
    drain_rdata = "macro_rdata"
    len_ram_w = "LEN_WIDTH"
    len_ram_wdata = "adm_len_q"
    seal_len = "len_rdata"
    if patch_enabled:
        len_ram_w = "LEN_WIDTH + PATCH_W"
        len_ram_wdata = "{adm_len_q, adm_rep_q}"
        seal_len = "len_rdata[PATCH_W +: LEN_WIDTH]"
        hdr_params = render(
            ROOT / "templates" / "tx_hdr_replace_params.sv.tpl",
            {
                "HDR_REP_ENTRIES": str(args.hdr_rep_entries),
                "HDR_REP_BYTES": str(args.hdr_rep_bytes),
            },
        )
        if args.hdr_rep_entries > 0:
            hdr_ports = render(ROOT / "templates" / "tx_hdr_replace_table_ports.sv.tpl", {})

        table_logic = render(
            ROOT / "templates" / "tx_hdr_replace_table.sv.tpl",
            {"REP_DATA_LSB": "0", "REP_DATA_MSB": str(hdr_rep_width - 1)},
        )
        table_lane_patch = render(ROOT / "templates" / "tx_hdr_replace_table_lane.sv.tpl", {})
        hdr_logic = render(
            ROOT / "templates" / "tx_hdr_replace.sv.tpl",
            {
                "TABLE_LOGIC": table_logic,
                "CAPTURE_FIELDS": "{wr_phv_hdr, wr_phv_hdr_vld, wr_phv_hdr_off}",
                "PATCH_ANY": "|rule_valid_vec",
                "TABLE_LANE_PATCH": table_lane_patch,
            },
        )
        seal_decl = render(ROOT / "templates" / "tx_hdr_replace_seal.sv.tpl", {})
        seal_patch = ", seal_patch_value"
        sf_len = "sfh_data_q[PATCH_W + LEN_WIDTH:PATCH_W + 1]"
        sf_err = "sfh_data_q[PATCH_W]"
        drain_rdata = "patched_rdata"

    text = render(
        TEMPLATE,
        {
            "MODULE": args.module,
            "NUM_BLOCKS": str(args.num_blocks),
            "BLOCK_WORDS": str(args.block_words),
            "DATA_WIDTH": str(args.data_width),
            "MAX_FRAME_BYTES": str(args.max_frame_bytes),
            "MAX_FRAMES": str(max_frames),
            "MAC_DATA_WIDTH": str(mac_data_width),
            "HDR_REPLACE_PARAMS": hdr_params,
            "HDR_REPLACE_PORTS": hdr_ports,
            "HDR_REPLACE_LOGIC": hdr_logic,
            "SEAL_DECL": seal_decl,
            "SEAL_PATCH": seal_patch,
            "LEN_RAM_W": len_ram_w,
            "LEN_RAM_WDATA": len_ram_wdata,
            "SEAL_LEN": seal_len,
            "SF_LEN": sf_len,
            "SF_ERR": sf_err,
            "DRAIN_RDATA": drain_rdata,
            "MAC_PORTS": (
                "\n    input  wire                   mac_clk,"
                "\n    input  wire                   mac_rst_n,"
                if mac_cdc
                else ""
            ),
            "NEXT_RAM": args.next_ram,
            "CTX_RAM": args.ctx_ram,
            "LEN_RAM": args.len_ram,
            "BLOCK_FIFO": args.block_fifo,
            "SEAL_FIFO": args.seal_fifo,
            "BOUNDARY_KIND": boundary_kind,
            "TX_BOUNDARY": boundary.rstrip("\n"),
            "MEMORY": adapter.template.replace("@MACRO@", args.macro),
        },
    )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text)


if __name__ == "__main__":
    main()
