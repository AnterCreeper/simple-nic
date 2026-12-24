"""Deterministic behavioral 1W1R tag-table RAM generator for dma-core.

Renders ``dma_tag_ram`` (the dma_rd_core tag-table memory seam) from the
authored template. Geometry is baked from explicit ``--depth`` / ``--data-width``
so the generated module matches the engine-selected parameters.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

_MODULE_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_]{0,63}$")
_TOKEN_RE = re.compile(r"@[A-Z0-9_]+@")
_TEMPLATES_DIR = Path(__file__).resolve().parent / "templates"


def clog2(value: int) -> int:
    if value < 1:
        raise ValueError(f"clog2 input must be positive, got {value}")
    return max(1, (value - 1).bit_length())


def render_tag_ram(
    *,
    module: str,
    depth: int,
    data_width: int,
) -> str:
    if _MODULE_RE.fullmatch(module) is None:
        raise ValueError(f"Invalid module name: {module!r}")
    if depth < 1:
        raise ValueError(f"RAM depth must be >= 1, got {depth}")
    if data_width < 1:
        raise ValueError(f"RAM data_width must be >= 1, got {data_width}")

    addr_w = clog2(depth)
    tpl_path = _TEMPLATES_DIR / "dma_tag_ram.sv.tpl"
    rendered = tpl_path.read_text()
    substitutions = {
        "@MODULE@": module,
        "@ADDR_MSB@": str(addr_w - 1),
        "@DATA_MSB@": str(data_width - 1),
        "@DEPTH_MINUS_1@": str(depth - 1),
    }
    for token, value in substitutions.items():
        rendered = rendered.replace(token, value)

    unresolved = sorted(set(_TOKEN_RE.findall(rendered)))
    if unresolved:
        raise ValueError(f"Unresolved template tokens in {tpl_path.name}: {unresolved}")
    return rendered


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate behavioral dma_tag_ram module")
    parser.add_argument("--module", default="dma_tag_ram")
    parser.add_argument("--depth", type=int, required=True)
    parser.add_argument("--data-width", type=int, required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)

    rendered = render_tag_ram(
        module=args.module,
        depth=args.depth,
        data_width=args.data_width,
    )
    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(rendered)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
