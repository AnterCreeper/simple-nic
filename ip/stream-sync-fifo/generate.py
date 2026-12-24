#!/usr/bin/env python3
"""Render a fixed-configuration opaque-payload synchronous FIFO."""

from __future__ import annotations

import argparse
import re
from pathlib import Path

import yaml
from sync_fifo_adapter_schema import SyncFifoMemoryAdapter

ROOT = Path(__file__).parent
TEMPLATE = ROOT / "templates" / "stream_sync_sram_fifo.sv.tpl"
SHIFT_TEMPLATE = ROOT / "templates" / "stream_sync_shift_fifo.sv.tpl"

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


def positive(value: str) -> int:
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be positive")
    return parsed


def fifo_depth(value: str) -> int:
    parsed = positive(value)
    if parsed < 2:
        raise argparse.ArgumentTypeError("must be at least 2")
    return parsed


def load_adapter(path: Path) -> SyncFifoMemoryAdapter:
    raw = yaml.safe_load(path.read_text())
    if raw is None:
        raise ValueError(f"empty Stream Sync FIFO adapter: {path}")
    return SyncFifoMemoryAdapter.model_validate(raw)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--module", required=True)
    parser.add_argument("--depth", required=True, type=fifo_depth)
    parser.add_argument("--data-width", required=True, type=positive)
    parser.add_argument(
        "--backend",
        choices=["macro", "shift"],
        default="macro",
        help="storage: fixed-1R1W memory macro (default) or shift-register flip-flops",
    )
    parser.add_argument("--adapter", type=Path)
    parser.add_argument("--macro")
    parser.add_argument(
        "--pipe-input",
        action="store_true",
        help="shift backend: register accepted words one cycle before the "
        "stage array (halves accept rate, shortens the load-enable cone)",
    )
    parser.add_argument(
        "--pipe-output",
        action="store_true",
        help="shift backend: register the fall-through output (adds one "
        "cycle of read latency, shortens the consumer-side cone)",
    )
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    if re.fullmatch(r"[A-Za-z][A-Za-z0-9_]{0,63}", args.module) is None:
        parser.error("module must be a valid identifier of at most 64 characters")
    if args.module in HDL_RESERVED:
        parser.error("module must not be an HDL reserved word")

    if args.backend == "shift":
        if args.adapter is not None or args.macro is not None:
            parser.error("shift backend takes no --adapter/--macro")
    elif args.pipe_input or args.pipe_output:
        parser.error("--pipe-input/--pipe-output apply to the shift backend only")
    else:
        if args.adapter is None or args.macro is None:
            parser.error("macro backend requires --adapter and --macro")
        if re.fullmatch(r"[A-Za-z][A-Za-z0-9_]{0,63}", args.macro) is None:
            parser.error("macro must be a valid identifier of at most 64 characters")
        if args.macro in HDL_RESERVED:
            parser.error("macro must not be an HDL reserved word")
        if args.module == args.macro:
            parser.error("module must differ from macro")

    address_width = max(1, (args.depth - 1).bit_length())
    count_width = max(1, args.depth.bit_length())

    if args.backend == "shift":
        values = {
            "MODULE": args.module,
            "DEPTH": str(args.depth),
            "DATA_MSB": str(args.data_width - 1),
            "PIPE_INPUT": "1'b1" if args.pipe_input else "1'b0",
            "PIPE_OUTPUT": "1'b1" if args.pipe_output else "1'b0",
        }
        template = SHIFT_TEMPLATE
    else:
        adapter = load_adapter(args.adapter)
        values = {
            "MODULE": args.module,
            "ADDR_MSB": str(address_width - 1),
            "LAST_ADDR_LITERAL": f"{address_width}'d{args.depth - 1}",
            "COUNT_WIDTH": str(count_width),
            "DEPTH_COUNT_LITERAL": f"{count_width}'d{args.depth}",
            "DATA_MSB": str(args.data_width - 1),
            "DATA_WIDTH": str(args.data_width),
            "MEMORY": adapter.template.replace("@MACRO@", args.macro),
        }
        template = TEMPLATE
    text = template.read_text()
    for name, value in values.items():
        text = text.replace(f"@{name}@", value)
    unresolved = sorted(set(re.findall(r"@[A-Z][A-Z0-9_]*@", text)))
    if unresolved:
        raise ValueError(f"unresolved template values: {unresolved}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text)


if __name__ == "__main__":
    main()
