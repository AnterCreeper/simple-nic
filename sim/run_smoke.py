"""cocotb smoke/offload/RSS runner for simple_nic_top (icarus).

Sources are the staged copies under build/assets/ (the same files
`make bit` builds), so invoke via `make sim` from the project root,
not directly.
"""

import os

from cocotb_tools.runner import get_runner

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ASSETS = os.path.join(ROOT, "build", "assets")
BUILD = os.path.join(ROOT, "build", "sim")

ASSET_SOURCES = [
    "axil_regmap.v",
    "i2c_host.v",
    "axi_dma_engine.v",
    "axi_dma_id_fifo.v",
    "axi_dma_rd_enc.v",
    "axi_dma_cpl.v",
    "axi_dma_wr_framer.v",
    "dma_core.v",
    "dma_rd_core.v",
    "dma_rsp_plane.v",
    "dma_wr_core.v",
    "dma_obuf_fifo.v",
    "dma_rsp_ram.sv",
    "dma_tag_ram.sv",
    # NIC pipeline (movers + buffers, eth-macphy10 MAC/PCS)
    "tb_ram_1r1w.sv",
    "tb_macro_1r1w.sv",
    "nic_tx_rec_fifo.sv",
    "nic_rx_rec_fifo.sv",
    "nic_ibuf_phv_fifo.sv",
    "nic_ebuf_free_fifo.sv",
    "nic_ebuf_seal_fifo.sv",
    "nic_ingress_buffer.sv",
    "nic_egress_buffer.sv",
    # host <-> line clock crossings (stream-async-fifo)
    "nic_tx_mac_cdc.sv",
    "nic_rx_mac_cdc.sv",
    "axil_cdc_fifo.sv",
    "nic_tx_mover_core.sv",
    "nic_tx_mover_wb.v",
    "nic_rx_mover_core.sv",
    "nic_rx_mover_wb.v",
    "mac10.v",
    "phy10.v",
    "mac10_regs.v",
    "phy10_regs.v",
    "macphy10_top.sv",
    "macphy10_rx_cdc.sv",
    "pma10_us_gt_stub.v",
    "eth_mac_10g.v",
    "axis_xgmii_rx_64.v",
    "axis_xgmii_tx_64.v",
    "mac_ctrl_rx.v",
    "mac_ctrl_tx.v",
    "mac_pause_ctrl_rx.v",
    "mac_pause_ctrl_tx.v",
    "eth_phy_10g.v",
    "eth_phy_10g_rx.v",
    "eth_phy_10g_tx.v",
    "eth_phy_10g_rx_if.v",
    "eth_phy_10g_tx_if.v",
    "eth_phy_10g_rx_ber_mon.v",
    "eth_phy_10g_rx_frame_sync.v",
    "eth_phy_10g_rx_watchdog.v",
    "axis_baser_rx_64.v",
    "axis_baser_tx_64.v",
    "xgmii_baser_dec_64.v",
    "xgmii_baser_enc_64.v",
    "lfsr.v",
    # host-ring SQ/CQ engines (assets, wrapped by rtl/nkl_queue_pair.v)
    "pcie_sq_engine.sv",
    "pcie_cq_engine.sv",
    "pcie_sq_rec_fifo.sv",
]


def main():
    os.environ["PYTHONPATH"] = os.pathsep.join(
        [os.path.join(ROOT, "tb"), os.environ.get("PYTHONPATH", "")]
    )

    # XLS turns a per-state constant selection into an unpacked array
    # literal ("wire lit[5]; assign lit = '{...};"), which Vivado accepts
    # but icarus cannot elaborate. Rewrite those into the equivalent packed
    # vector in a scratch copy so the gate runs against the real cores
    # without touching build/assets.
    import re
    import shutil
    import tempfile

    scratch = tempfile.mkdtemp(prefix="simple-nic-sim-")

    def pack_array_literals(text):
        pat = re.compile(
            r"^\s*wire\s+(\w+)\s*\[(\d+)\];\s*\n"
            r"\s*assign\s+\1\s*=\s*'\{([^}]*)\};\s*$", re.M)

        def rep(m):
            name, n = m.group(1), int(m.group(2))
            vals = [v.strip() for v in m.group(3).split(",")]
            if len(vals) != n:
                return m.group(0)
            # '{e0, e1, ...} puts e0 at index 0, i.e. the packed LSB
            return "  wire [%d:0] %s = {%s};" % (n - 1, name,
                                                 ", ".join(reversed(vals)))

        return pat.sub(rep, text)

    sources = []
    for name in ASSET_SOURCES:
        src = os.path.join(ASSETS, name)
        text = open(src).read()
        packed = pack_array_literals(text)
        if packed != text:
            dst = os.path.join(scratch, name)
            open(dst, "w").write(packed)
            sources.append(dst)
        else:
            sources.append(src)

    sim = get_runner("icarus")
    sim.build(
        sources=sources
        + [
            os.path.join(ROOT, "rtl", "axil_cdc.v"),
            os.path.join(ROOT, "rtl", "nkl_nic_mem_models.sv"),
            os.path.join(ROOT, "rtl", "nkl_queue_pair.v"),
            os.path.join(ROOT, "rtl", "simple_nic_top.v"),
            os.path.join(ROOT, "tb", "simple_nic_top_tb.sv"),
        ],
        hdl_toplevel="simple_nic_top_tb",
        build_dir=BUILD,
        always=True,
    )
    sim.test(
        hdl_toplevel="simple_nic_top_tb",
        test_module=["test_top_smoke", "test_nic_loopback", "test_nic_offload",
                     "test_nic_rss"],
        build_dir=BUILD,
        test_dir=os.path.join(ROOT, "tb"),
    )


if __name__ == "__main__":
    main()
