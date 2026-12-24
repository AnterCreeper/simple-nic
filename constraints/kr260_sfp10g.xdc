# ============================================================================
# KR260 SFP+ 10GBASE-R board constraints for eth-if10/macphy10_top
# (also covers the SFP+ I2C sideband on the same cage)
#
# Provenance (all cross-checked, no guessing):
#   - K26 SOM official board file: XilinxBoardStore 2022.1
#       boards/Xilinx/k26c/1.3/part0_pins.xml  (SOM240 pin -> FPGA ball)
#   - K26 SOM signal-name table (DS987 / k26 connector pinout):
#       HDA/HDB net -> SOM240 position
#   - KR260 carrier schematic (SFP+ J23, SOM240_2, oscillators):
#       SFP+ J23 -> GTH_DP2 + GTH_REFCLK0; control nets HDA/HDB
#   - KR260 carrier board file kr260_carrier/1.0/board.xml (per-pin IOSTANDARD)
#
# Topology (carrier schematic):
#   SFP+ J23  RD/TD  -> GTH_DP2  (SOM240_2)            = GTH quad 224, lane 2
#   U90 156.25MHz    -> GTH_REFCLK0 (SOM240_2 C3/C4)   = quad 224 MGTREFCLK0
#   (U88 74.25MHz -> GTH_REFCLK1 is SLVS-EC, NOT used here)
# ============================================================================

# ---- GTH reference clock: 156.25 MHz (U90) -> quad 224 MGTREFCLK0 ----
# PACKAGE_PIN on the P side auto-places the IBUFDS_GTE4 (in pma10_us_gt).
set_property PACKAGE_PIN Y6 [get_ports sfp_refclk_p]
set_property PACKAGE_PIN Y5 [get_ports sfp_refclk_n]
create_clock -period 6.400 -name sfp_gt_refclk [get_ports sfp_refclk_p]

# ---- Clock domains are asynchronous ----
# The GT line clock (mac_clk = macphy10_top.xgmii_clk, the TX user clock,
# 156.25 MHz, generated from sfp_gt_refclk via QPLL0; RX is crossed into
# mac_clk inside macphy10_top) is asynchronous to the PS pl_clk0 domain
# (100 MHz: AXI-Lite, DMA, movers, buffer host faces). Every crossing uses
# an async FIFO (nic_tx_mac_cdc, nic_rx_mac_cdc, axil_cdc) or a 2-flop
# synchronizer, so declare the two groups asynchronous (do not time the
# CDC paths as synchronous — this was the WNS=-6.9ns failure).
set_clock_groups -asynchronous \
    -group [get_clocks -include_generated_clocks clk_pl_0] \
    -group [get_clocks -include_generated_clocks sfp_gt_refclk]

# ---- GTH transmit lane location: GTH_DP2 = quad 224 channel 2 = X0Y6 ----
# The gt_10ge wizard is generated with DISABLE_LOC_XDC=1, so the channel
# placement is supplied here. The serial pins are dedicated (no PACKAGE_PIN);
# the refclk pin above places the IBUFDS in the same quad.
#
# Package geography (xck26-sfvc784): the single bonded GTH quad (SOM bank
# 224) occupies die sites GTHE4_CHANNEL_X0Y4..X0Y7 = lanes 0..3, with
# GTHE4_COMMON_X0Y1. Lane 2 (SFP+ J23, GTH_DP2) is therefore X0Y6.
#
# The cell filter MUST be REF_NAME: a PRIMITIVE_TYPE filter silently
# matches nothing at constraint-read time (Vivado 12-180), leaving the
# channel auto-placed (observed: X0Y5 = lane 1 -> link dead on real
# optics while on-chip loopback still passes). Fail the build loudly
# instead of ever repeating that.
set gt_ch_cells [get_cells -hierarchical -filter {REF_NAME =~ GTHE4_CHANNEL*}]
if {[llength $gt_ch_cells] != 1} {
    error "kr260_sfp10g.xdc: expected exactly 1 GTHE4_CHANNEL, got $gt_ch_cells"
}
set_property LOC GTHE4_CHANNEL_X0Y6 $gt_ch_cells

# ---- SFP+ control / status (SFP MSA 3.3V; banks 43 & 45 = LVCMOS33) ----
# TX_DISABLE  (J23.3) = HDB19 = som240_2_a47 = Y10  (bank 43, LVCMOS33)
set_property PACKAGE_PIN Y10 [get_ports sfp_tx_disable]
set_property IOSTANDARD LVCMOS33 [get_ports sfp_tx_disable]

# TX_FAULT    (J23.2) = HDA19 = som240_1_c23 = A10  (bank 45, LVCMOS33)
set_property PACKAGE_PIN A10 [get_ports sfp_tx_fault]
set_property IOSTANDARD LVCMOS33 [get_ports sfp_tx_fault]

# LOS         (J23.8) = HDA10 = som240_1_a16 = J12  (bank 45, LVCMOS33)
#   loss-of-signal, active high; pmd_signal_detect = ~sfp_los
set_property PACKAGE_PIN J12 [get_ports sfp_los]
set_property IOSTANDARD LVCMOS33 [get_ports sfp_los]

# MOD_ABS     (J23.6) = HDB18 = som240_2_a46 = W10  (bank 43, LVCMOS33)
set_property PACKAGE_PIN W10 [get_ports sfp_mod_abs]
set_property IOSTANDARD LVCMOS33 [get_ports sfp_mod_abs]

# SFP status inputs are asynchronous to the line clock; the wrapper
# synchronizes them. Cut the false paths.
set_false_path -from [get_ports {sfp_tx_fault sfp_los sfp_mod_abs}]

# ---- SFP+ LEDs (carrier DS9/DS10, active-high: High=ON) ----
#   LED1 gate = HPA13P = som240_1_a12 = G8 (bank 66, LVCMOS18)
#   LED2 gate = HPA13N = som240_1_a13 = F7 (bank 66, LVCMOS18)
set_property PACKAGE_PIN G8 [get_ports sfp_led1]
set_property PACKAGE_PIN F7 [get_ports sfp_led2]
set_property IOSTANDARD LVCMOS18 [get_ports {sfp_led1 sfp_led2}]

# ---- SFP I2C (J23.4/5 SDA/SCL) ----
#   sfp_scl_io = AB11 (HDB16_CC = som240_2_b49)
#   sfp_sda_io = AC11 (HDB17    = som240_2_b50)
# The pads are open-drain with board pull-ups; the IOBUFs live in
# simple_nic_kr260_top.v (tristate only infers at the top level).
set_property PACKAGE_PIN AB11 [get_ports sfp_scl_io]
set_property PACKAGE_PIN AC11 [get_ports sfp_sda_io]
set_property IOSTANDARD LVCMOS33 [get_ports {sfp_scl_io sfp_sda_io}]
set_property PULLUP true [get_ports {sfp_scl_io sfp_sda_io}]

# 100 kHz bus on a 100 MHz clock; the pads are asynchronous, the core
# synchronizes + spike-filters both inputs.
set_false_path -from [get_ports {sfp_scl_io sfp_sda_io}]
set_false_path -to [get_ports {sfp_scl_io sfp_sda_io}]

# ============================================================================
# Notes for the integration (not XDC):
#   - freerun_clk: the gt_10ge wizard FREERUN_FREQUENCY is 156.25 MHz in
#     assets/eth-macphy10/rtl/pma/us_gth/gt_10ge.tcl. The KR260 has no spare
#     156.25 MHz fabric clock, so drive macphy10_top.freerun_clk from a PS
#     pl_clk (e.g. 100 MHz) and set FREERUN_FREQUENCY to match in gt_10ge.tcl.
#   - SFP_RS0/RS1 (rate select) are not routed to the FPGA on this carrier
#     (10GBASE-R needs no rate select); leave unconnected.
# ============================================================================
