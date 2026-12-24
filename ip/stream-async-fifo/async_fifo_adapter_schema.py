"""Typed fixed-1R1W memory adapter for Stream Async FIFO."""

from __future__ import annotations

import re
from typing import Literal

from pydantic import BaseModel, Field, model_validator


class AsyncFifoMemoryAdapter(BaseModel):
    model_config = {"extra": "forbid"}

    schema_version: Literal[2]
    topology: Literal["1r1w"]
    macro_name_parameter: str = Field(pattern=r"^[a-z][a-z0-9_]*$")
    asynchronous_clocks: Literal["documented-supported"]
    same_address_read_write: Literal["forbidden"]
    qualification_source: str = Field(min_length=1)
    template: str = Field(min_length=1)

    @model_validator(mode="after")
    def validate_connections(self) -> "AsyncFifoMemoryAdapter":
        connections = re.findall(r"\.[A-Za-z_][A-Za-z0-9_]*\(([^,\n]*?)\)", self.template)
        invalid = [
            connection
            for connection in connections
            if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", connection) is None
        ]
        if invalid:
            raise ValueError(f"macro ports must connect only to wire identifiers: {invalid}")
        required = {
            "macro_rdata",
            "read_addr",
            "read_enable_n",
            "out_clk",
            "in_data",
            "write_addr",
            "write_enable_n",
            "in_clk",
        }
        missing = sorted(required - set(connections))
        if missing:
            raise ValueError(f"adapter is missing required logical connections: {missing}")
        return self
