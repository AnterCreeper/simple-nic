#!/usr/bin/env python3
"""Render a fixed-configuration opaque-payload asynchronous FIFO."""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

import yaml
from async_fifo_adapter_schema import AsyncFifoMemoryAdapter

ROOT = Path(__file__).parent
TEMPLATE = ROOT / "templates" / "stream_async_fifo.sv.tpl"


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


def load_adapter(path: Path) -> AsyncFifoMemoryAdapter:
    raw = yaml.safe_load(path.read_text())
    if raw is None:
        raise ValueError(f"empty Stream Async FIFO adapter: {path}")
    return AsyncFifoMemoryAdapter.model_validate(raw)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--module", required=True)
    parser.add_argument("--depth", required=True, type=fifo_depth)
    parser.add_argument("--data-width", required=True, type=positive)
    parser.add_argument("--storage", choices=["macro", "ff"], default="macro")
    parser.add_argument("--adapter", type=Path)
    parser.add_argument("--macro")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--cdc-intent", type=Path)
    args = parser.parse_args()

    if re.fullmatch(r"[A-Za-z][A-Za-z0-9_]{0,63}", args.module) is None:
        parser.error("module must be a valid identifier of at most 64 characters")
    if args.storage == "macro":
        if args.adapter is None or args.macro is None:
            parser.error("adapter and macro are required with storage=macro")
        if re.fullmatch(r"[A-Za-z][A-Za-z0-9_]{0,63}", args.macro) is None:
            parser.error("macro must be a valid identifier of at most 64 characters")
    elif args.adapter is not None or args.macro is not None:
        parser.error("adapter and macro are only meaningful with storage=macro")

    if args.storage == "macro":
        memory = load_adapter(args.adapter).template.replace("@MACRO@", args.macro)
    else:
        memory = (ROOT / "templates" / "ff_store.sv.tpl").read_text().rstrip("\n")
    address_width = max(1, (args.depth - 1).bit_length())
    sequence_width = max(2, math.ceil(math.log2(2 * args.depth)))

    values = {
        "MODULE": args.module,
        "DEPTH": str(args.depth),
        "ADDR_MSB": str(address_width - 1),
        "LAST_ADDR_LITERAL": f"{address_width}'d{args.depth - 1}",
        "SEQ_MSB": str(sequence_width - 1),
        "SEQ_WIDTH": str(sequence_width),
        "DEPTH_COUNT_LITERAL": f"{sequence_width}'d{args.depth}",
        "DATA_MSB": str(args.data_width - 1),
        "DATA_WIDTH": str(args.data_width),
        "STORAGE": args.storage,
        "MEMORY": memory,
    }
    text = TEMPLATE.read_text()
    for name, value in values.items():
        text = text.replace(f"@{name}@", value)
    unresolved = sorted(set(re.findall(r"@[A-Z][A-Z0-9_]*@", text)))
    if unresolved:
        raise ValueError(f"unresolved template values: {unresolved}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text)
    if args.cdc_intent is not None:
        intent = {
            "schema_version": 1,
            "module": args.module,
            "clock_domains": [
                {"name": "input", "clock": "in_clk"},
                {"name": "output", "clock": "out_clk"},
            ],
            "asynchronous_groups": [["input"], ["output"]],
            "synchronizers": [
                {
                    "name": "consumed_sequence",
                    "source_domain": "output",
                    "destination_domain": "input",
                    "source": "read_gray_q",
                    "stages": ["read_gray_sync1_q", "read_gray_sync2_q"],
                    "encoding": "gray",
                },
                {
                    "name": "written_sequence",
                    "source_domain": "input",
                    "destination_domain": "output",
                    "source": "write_gray_q",
                    "stages": ["write_gray_sync1_q", "write_gray_sync2_q"],
                    "encoding": "gray",
                },
            ],
            "reset_synchronizers": [
                {
                    "name": "input_reset_release",
                    "destination_domain": "input",
                    "stages": ["in_reset_sync_q[0]", "in_reset_sync_q[1]"],
                    "assertion": "asynchronous",
                    "deassertion": "synchronous",
                },
                {
                    "name": "output_reset_release",
                    "destination_domain": "output",
                    "stages": ["out_reset_sync_q[0]", "out_reset_sync_q[1]"],
                    "assertion": "asynchronous",
                    "deassertion": "synchronous",
                },
            ],
            "macro_ports": [
                {"name": "read", "domain": "output", "access": "read"},
                {"name": "write", "domain": "input", "access": "write"},
            ],
        }
        args.cdc_intent.parent.mkdir(parents=True, exist_ok=True)
        args.cdc_intent.write_text(yaml.safe_dump(intent, sort_keys=False))


if __name__ == "__main__":
    main()
