"""PHV-time RSS flow-affinity and queue-fallback tests."""

import cocotb

import rss_cases


@cocotb.test()
async def test_nic_rss(dut):
    await rss_cases.run_suite(dut)
