"""Smoke test for simple_nic_top at absolute PS addresses.

Drives AXI4-Lite traffic at the 0xA000_0000 HPM0 window (the block
design assigns this address range directly — this is what the real PS
path does) and checks the i2c-host control page (DIV write/readback,
empty RX FIFO), that the retired DBG row reads 0, the NIC magic, and
that an I2C probe batch completes with DONE and the expected NACK error
(no slave attached: SDA/SCL float high via the tb pull-ups).
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ClockCycles
from cocotbext.axi import AxiLiteBus, AxiLiteMaster

BASE = 0xA000_0000
ROW_DIV = 0x04
ROW_CTRL = 0x00
ROW_STATUS = 0x0C
ROW_IRQ_STATUS = 0x14
ROW_TX_FIFO = 0x1000
ROW_RX_FIFO = 0x1004
ROW_RETIRED_DBG = 0x1008

ENT_STOP = 1 << 10


@cocotb.test()
async def test_absolute_address_smoke(dut):
    from cocotbext.axi import AxiBus, AxiRam

    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    cocotb.start_soon(Clock(dut.freerun_clk, 6400, units="ps").start())

    # Drive the AXI4 master inputs before reset so the DMA engine's
    # completion plane never samples an undriven (X) R/B channel.
    AxiRam(AxiBus.from_prefix(dut, "m_axi"), dut.clk, dut.rst_n,
           reset_active_level=False, size=0x1000)

    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    axil = AxiLiteMaster(AxiLiteBus.from_prefix(dut, "s_axil"), dut.clk, dut.rst_n,
                         reset_active_level=False)

    # NIC page (0xC000) is served by the same clk-domain axil_regmap shell
    r = await axil.read(BASE + 0xC000, 4)
    assert int.from_bytes(r.data, "little") == 0x4E4B4C4E, "NKLN magic"

    await axil.write(BASE + ROW_DIV, (500 | (500 << 16)).to_bytes(4, "little"))
    r = await axil.read(BASE + ROW_DIV, 4)
    assert int.from_bytes(r.data, "little") == (500 | (500 << 16)), "DIV readback"

    # FIFO page is mapped: an idle engine leaves RX_FIFO VALID clear
    r = await axil.read(BASE + ROW_RX_FIFO, 4)
    assert not int.from_bytes(r.data, "little") & (1 << 8), "RX_FIFO not empty"

    # the per-write DBG row was removed; its slot is out of the page now
    r = await axil.read(BASE + ROW_RETIRED_DBG, 4)
    assert int.from_bytes(r.data, "little") == 0, "retired DBG row still mapped"

    # enable, then probe absent slave 0x50 -> DONE + ERR_NACK
    await axil.write(BASE + ROW_CTRL, (1).to_bytes(4, "little"))
    done_before = None
    r = await axil.read(BASE + ROW_STATUS, 4)
    done_before = (int.from_bytes(r.data, "little") >> 24) & 0xFF

    await axil.write(BASE + ROW_TX_FIFO, (0x50 << 1 | ENT_STOP).to_bytes(4, "little"))

    for _ in range(200000):
        r = await axil.read(BASE + ROW_STATUS, 4)
        done = (int.from_bytes(r.data, "little") >> 24) & 0xFF
        if done != done_before:
            break
        await ClockCycles(dut.clk, 100)
    else:
        raise AssertionError("probe batch never completed")

    r = await axil.read(BASE + ROW_IRQ_STATUS, 4)
    irq = int.from_bytes(r.data, "little")
    assert irq & 0x01, "DONE missing: 0x%02x" % irq
    assert irq & 0x02, "expected ERR_NACK for floating bus: 0x%02x" % irq

    dut._log.info("smoke OK: IRQ=%02x" % irq)
