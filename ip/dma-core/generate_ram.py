"""Deterministic behavioral 1R1W response RAM generator for dma-core."""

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


def rsp_ram_geometry(
    window_bytes: int,
    max_req: int,
    rtag_w: int,
    n_rd: int,
    credit_win: int,
) -> tuple[int, int, int]:
    """Return (depth, addr_w, entry_w) matching dma_rsp_plane.v."""
    if window_bytes not in (16, 32, 64):
        raise ValueError(f"window_bytes must be 16, 32, or 64, got {window_bytes}")
    if max_req < 1 or max_req > 4096:
        raise ValueError(f"max_req must be within 1..4096, got {max_req}")
    if rtag_w < 1:
        raise ValueError(f"rtag_w must be positive, got {rtag_w}")
    if n_rd < 1:
        raise ValueError(f"n_rd must be positive, got {n_rd}")
    if credit_win < 2 or (credit_win & (credit_win - 1)) != 0:
        raise ValueError(f"credit_win must be a power of two >= 2, got {credit_win}")

    log2_w = clog2(window_bytes)
    off_w = clog2(max_req + window_bytes)
    off_win_w = off_w - log2_w
    entry_w = window_bytes * 8 + 2 * log2_w + 1 + off_win_w + rtag_w + 1 + 1 + 3
    depth = n_rd * credit_win
    addr_w = clog2(depth)
    return depth, addr_w, entry_w


def render_rsp_ram(
    *,
    module: str,
    depth: int,
    data_width: int,
    latency: int,
) -> str:
    if _MODULE_RE.fullmatch(module) is None:
        raise ValueError(f"Invalid module name: {module!r}")
    if depth < 2:
        raise ValueError(f"RAM depth must be >= 2, got {depth}")
    if data_width < 1:
        raise ValueError(f"RAM data_width must be >= 1, got {data_width}")
    if latency not in (1, 2):
        raise ValueError(f"RAM latency must be 1 or 2, got {latency}")

    addr_w = clog2(depth)
    tpl_path = _TEMPLATES_DIR / f"dma_rsp_ram_l{latency}.sv.tpl"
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
    parser = argparse.ArgumentParser(description="Generate behavioral dma_rsp_ram module")
    parser.add_argument("--module", default="dma_rsp_ram")
    parser.add_argument("--window-bytes", type=int, required=True)
    parser.add_argument("--max-req", type=int, required=True)
    parser.add_argument("--rtag-w", type=int, required=True)
    parser.add_argument("--n-rd", type=int, required=True)
    parser.add_argument("--credit-win", type=int, required=True)
    parser.add_argument("--latency", type=int, default=1)
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)

    depth, _addr_w, entry_w = rsp_ram_geometry(
        window_bytes=args.window_bytes,
        max_req=args.max_req,
        rtag_w=args.rtag_w,
        n_rd=args.n_rd,
        credit_win=args.credit_win,
    )
    rendered = render_rsp_ram(
        module=args.module,
        depth=depth,
        data_width=entry_w,
        latency=args.latency,
    )
    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(rendered)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
