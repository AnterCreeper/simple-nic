# simple-nic KR260 PL bitstream build (Vivado 2022.2).
#
# Block design: Zynq UltraScale+ PS (kr260_som preset) -- M_AXI_HPM0_FPD
# --> SmartConnect --> simple_nic_top (module reference) --> sfp_iic pads.
# The PL is loaded later on the running KR260 Ubuntu via xmutil/FPGA
# manager; the PS block here only supplies the GP0 master port, FCLK0
# (100 MHz) and pl_resetn0.
#
# Inputs under build/ are staged by the Makefile:
#   build/assets/ (axil-regmap, i2c-host, axi-dma-engine v5 composition
#                  with dma-core + dma_rsp_ram, nickel NIC pipeline,
#                  eth-macphy10, eth-ibuf/eth-ebuf, stream-sync-fifo)
#   rtl/simple_nic_top.v, constraints/kr260_sfp10g.xdc
#
# Outputs:
#   build/vivado/simple_nic.bit.bin   (bootgen byte-swapped, fpga-manager)

set root   [file normalize [file join [file dirname [info script]] ../..]]
set outdir [file join $root build vivado]
set assets [file join $root build assets]
file mkdir $outdir

set part       xck26-sfvc784-2LV-c
set board_part xilinx.com:kr260_som:part0:1.0

create_project -force simple_nic [file join $outdir proj] -part $part
set_property board_part $board_part [current_project]

read_verilog [list \
    [file join $assets axil_regmap.v] \
    [file join $assets i2c_host.v] \
    [file join $assets axi_dma_engine.v] \
    [file join $assets axi_dma_id_fifo.v] \
    [file join $assets axi_dma_rd_enc.v] \
    [file join $assets axi_dma_cpl.v] \
    [file join $assets axi_dma_wr_framer.v] \
    [file join $assets dma_core.v] \
    [file join $assets dma_rd_core.v] \
    [file join $assets dma_rsp_plane.v] \
    [file join $assets dma_wr_core.v] \
    [file join $assets dma_obuf_fifo.v] \
    [file join $assets dma_rsp_ram.sv] \
    [file join $assets dma_tag_ram.sv] \
    [file join $assets pcie_sq_engine.sv] \
    [file join $assets pcie_cq_engine.sv] \
    [file join $assets pcie_sq_rec_fifo.sv] \
    [file join $assets tb_ram_1r1w.sv] \
    [file join $assets tb_macro_1r1w.sv] \
    [file join $assets nic_tx_rec_fifo.sv] \
    [file join $assets nic_rx_rec_fifo.sv] \
    [file join $assets nic_ibuf_phv_fifo.sv] \
    [file join $assets nic_ebuf_free_fifo.sv] \
    [file join $assets nic_ebuf_seal_fifo.sv] \
    [file join $assets nic_ingress_buffer.sv] \
    [file join $assets nic_egress_buffer.sv] \
    [file join $assets nic_tx_mac_cdc.sv] \
    [file join $assets nic_rx_mac_cdc.sv] \
    [file join $assets axil_cdc_fifo.sv] \
    [file join $assets nic_tx_mover_core.sv] \
    [file join $assets nic_tx_mover_wb.v] \
    [file join $assets nic_rx_mover_core.sv] \
    [file join $assets nic_rx_mover_wb.v] \
    [file join $assets lfsr.v] \
    [file join $assets xgmii_baser_enc_64.v] \
    [file join $assets xgmii_baser_dec_64.v] \
    [file join $assets axis_baser_tx_64.v] \
    [file join $assets axis_baser_rx_64.v] \
    [file join $assets axis_xgmii_tx_64.v] \
    [file join $assets axis_xgmii_rx_64.v] \
    [file join $assets mac_ctrl_tx.v] \
    [file join $assets mac_ctrl_rx.v] \
    [file join $assets mac_pause_ctrl_tx.v] \
    [file join $assets mac_pause_ctrl_rx.v] \
    [file join $assets eth_mac_10g.v] \
    [file join $assets eth_phy_10g_tx.v] \
    [file join $assets eth_phy_10g_tx_if.v] \
    [file join $assets eth_phy_10g_rx.v] \
    [file join $assets eth_phy_10g_rx_if.v] \
    [file join $assets eth_phy_10g_rx_ber_mon.v] \
    [file join $assets eth_phy_10g_rx_frame_sync.v] \
    [file join $assets eth_phy_10g_rx_watchdog.v] \
    [file join $assets eth_phy_10g.v] \
    [file join $assets mac10.v] \
    [file join $assets phy10.v] \
    [file join $assets mac10_regs.v] \
    [file join $assets phy10_regs.v] \
    [file join $assets macphy10_top.sv] \
    [file join $assets macphy10_rx_cdc.sv] \
    [file join $assets pma10_us_gt.v] \
    [file join $root rtl axil_cdc.v] \
    [file join $root rtl nkl_nic_mem_models.sv] \
    [file join $root rtl nkl_queue_pair.v] \
    [file join $root rtl simple_nic_top.v]]
read_xdc [file join $root constraints kr260_sfp10g.xdc]

# 10GbE transceiver: gtwizard_ultrascale gt_10ge (GTH-10GBASE-R), used by
# pma10_us_gt inside macphy10_top. FREERUN_FREQUENCY is overridden to the
# pl_clk0 free-running clock (100 MHz) fed to macphy10_top.freerun_clk.
source [file join $assets gt_10ge.tcl]
set_property CONFIG.FREERUN_FREQUENCY {100} [get_ips gt_10ge]
# RX_EQ_MODE=AUTO keeps both the LPM and DFE equalizer circuits so the
# runtime rxlpmen_in port (driven from macphy10's GT_ANALOG[20] at 0xE008)
# can select between them on the board while hunting for link.
set_property CONFIG.RX_EQ_MODE {AUTO} [get_ips gt_10ge]
generate_target all [get_ips gt_10ge]

create_bd_design simple_nic_bd

create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e:3.4 ps
apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e \
    -config {apply_board_preset "1"} [get_bd_cells ps]
# NOTE: the PS AXI GP0 data width is configured at PS boot time by the
# Kria Ubuntu BOOT.BIN (128-bit), NOT by this DFX bitstream. The PL side
# must match: with a 32-bit PS port here, reads at addr[3:2]!=0 return
# lane-0 zeros (observed on hardware).
# S_AXI_GP index mapping (from the PS IP component.xml): GP0=HPC0,
# GP1=HPC1, GP2=HP0, GP3=HP1, GP4=HP2, GP5=HP3. We want HP0 @128b for
# the DMA path and HPC0 OFF.
set_property -dict [list \
    CONFIG.PSU__USE__M_AXI_GP0 {1} \
    CONFIG.PSU__USE__M_AXI_GP1 {0} \
    CONFIG.PSU__MAXIGP0__DATA_WIDTH {128} \
    CONFIG.PSU__FPGA_PL0_ENABLE {1} \
    CONFIG.PSU__USE__S_AXI_GP0 {0} \
    CONFIG.PSU__USE__S_AXI_GP2 {1} \
    CONFIG.PSU__SAXIGP2__DATA_WIDTH {128} \
    CONFIG.PSU__USE__IRQ0 {1} \
    CONFIG.PSU__NUM_F2P0__INTR__INPUTS {8} \
    CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {100}] [get_bd_cells ps]

create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 sc
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] [get_bd_cells sc]

create_bd_cell -type module -reference simple_nic_top i2c0

# DMA path: our AXI4 master directly into S_AXI_HP0_FPD (no
# SmartConnect: same protocol and 128-bit width on both sides; the
# module interface IDs are widened to the PS port's 6 bits). HP, not
# HPC: the CCI-400 snoop is off in this boot chain (gotcha 6), so the
# HPC path only paid the CCI per-transaction toll — measured ~515 MB/s
# of 128B read bursts, the TX 4.1 Gbps wall. The HP port goes straight
# to the DDR switch; coherence stays software (gotchas 6/7 unchanged).
connect_bd_intf_net [get_bd_intf_pins i2c0/m_axi] [get_bd_intf_pins ps/S_AXI_HP0_FPD]

create_bd_port -dir I sfp_scl_i
create_bd_port -dir O sfp_scl_oe
create_bd_port -dir I sfp_sda_i
create_bd_port -dir O sfp_sda_oe
connect_bd_net [get_bd_ports sfp_scl_i] [get_bd_pins i2c0/sfp_scl_i]
connect_bd_net [get_bd_ports sfp_scl_oe] [get_bd_pins i2c0/sfp_scl_oe]
connect_bd_net [get_bd_ports sfp_sda_i] [get_bd_pins i2c0/sfp_sda_i]
connect_bd_net [get_bd_ports sfp_sda_oe] [get_bd_pins i2c0/sfp_sda_oe]

# SFP+ 10GBASE-R board interface (GT refclk, serial, PMD control/status, LEDs)
foreach {p d} {sfp_refclk_p I sfp_refclk_n I sfp_rxp I sfp_rxn I \
               sfp_txp O sfp_txn O sfp_tx_disable O sfp_tx_fault I \
               sfp_los I sfp_mod_abs I sfp_led1 O sfp_led2 O} {
    create_bd_port -dir $d $p
    connect_bd_net [get_bd_ports $p] [get_bd_pins i2c0/$p]
}

connect_bd_intf_net [get_bd_intf_pins ps/M_AXI_HPM0_FPD] \
    [get_bd_intf_pins sc/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins sc/M00_AXI] \
    [get_bd_intf_pins i2c0/s_axil]

# mac_clk is now internal to simple_nic_top (macphy10_top's PMA-owned line
# clock). pl_clk0 (100 MHz) feeds only the AXI/DMA clocks and the GT reset
# controller's free-running clock (freerun_clk).
connect_bd_net [get_bd_pins ps/pl_clk0] [get_bd_pins ps/maxihpm0_fpd_aclk] \
    [get_bd_pins sc/aclk] [get_bd_pins i2c0/s_axil_aclk] \
    [get_bd_pins ps/saxihp0_fpd_aclk] \
    [get_bd_pins i2c0/m_axi_aclk] \
    [get_bd_pins i2c0/freerun_clk]
connect_bd_net [get_bd_pins ps/pl_resetn0] [get_bd_pins sc/aresetn] \
    [get_bd_pins i2c0/s_axil_aresetn]

# queue completion interrupts: qirq[c] -> pl_ps_irq0[c] (GIC SPI 121+c,
# level: pending bit in the QIRQ register, W1C ack)
connect_bd_net [get_bd_pins i2c0/qirq] [get_bd_pins ps/pl_ps_irq0]

# 64K aperture covers both shells: clk-domain axil_regmap (0x0000..0xC050)
# and macphy10_top via axil_cdc (0xE000..0xE2FF).
assign_bd_address -offset 0xA0000000 -range 64K -force \
    -target_address_space /ps/Data [get_bd_addr_segs i2c0/s_axil/reg0]

# our DMA master sees PS DDR low (physical 1:1)
foreach seg [get_bd_addr_segs -of_objects [get_bd_intf_pins ps/S_AXI_HP0_FPD]] {
    puts "HP0_SEG: $seg"
    assign_bd_address -target_address_space [get_bd_addr_spaces i2c0/m_axi] $seg -force
}

validate_bd_design
save_bd_design

make_wrapper -files [get_files [file join $outdir proj simple_nic.srcs sources_1 bd simple_nic_bd simple_nic_bd.bd]] -top
add_files -norecurse [file join $outdir proj simple_nic.gen sources_1 bd simple_nic_bd hdl simple_nic_bd_wrapper.v]
add_files -norecurse [file join $root syn vivado simple_nic_kr260_top.v]
update_compile_order -fileset sources_1
set_property top simple_nic_kr260_top [current_fileset]

launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1

# evidence: URAM/BRAM binding of the payload pools (ram_style="ultra")
open_run impl_1
report_utilization -file [file join $outdir simple_nic.utilization.rpt]
report_timing_summary -file [file join $outdir simple_nic.timing.rpt]

set bit [glob [file join $outdir proj simple_nic.runs impl_1 simple_nic_kr260_top.bit]]
set bif [file join $outdir simple_nic.bif]
set fh [open $bif w]
puts $fh "all:\n{\n    $bit\n}"
close $fh
exec bootgen -arch zynqmp -image $bif -process_bitstream bin -w on
file copy -force ${bit}.bin [file join $outdir simple_nic.bit.bin]

puts "BITSTREAM_BIN=[file join $outdir simple_nic.bit.bin]"
