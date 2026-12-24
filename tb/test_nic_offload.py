"""TX checksum patching and RX header-classification offload tests."""

import cocotb

import offload_cases


@cocotb.test()
async def test_nic_checksum_offload(dut):
    await offload_cases.run_suite(dut)
