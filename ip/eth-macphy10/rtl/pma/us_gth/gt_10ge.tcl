# gt_10ge.tcl — Vivado gtwizard_ultrascale IP for the 10GbE PMA
# (eth-macphy10 asset), UltraScale/UltraScale+ GTH family: single
# channel, 10.3125 Gbps, 64B66B_ASYNC (gearbox in the GT, matching
# phy10's 64b+2b header serdes interface), RX buffer enabled for clock
# correction so the RX user clock is clean (the mac10 single-clock
# contract).
#
# Config follows the proven references from the PCS author's own
# designs: verilog-ethernet example/ExaNIC_X10 (MIT; 64-bit user
# datapath) and fpganinja/taxi src/eth/rtl/us (CERN-OHL-S-2.0). The
# wizard owns the QPLL/common, the reset controller, and the user
# clocking (BUFG_GT inside the core) — the wrapper exports the user
# clocks, the same "PMA owns the clock" contract as the 40G sibling.
# The same tcl covers UltraScale and UltraScale+ GTH; the channel
# primitive is selected by the project part.
#
# Family parameters are the variables at the top; the us_gty sibling
# differs in `preset` only.
#
# This file only defines the IP; the caller (flow) runs
# generate_target / synth_ip.

set base_name {gt_10ge}
set preset {GTH-10GBASE-R}

set line_rate {10.3125}
set refclk_freq {156.25}
# FREERUN_FREQUENCY is the wizard's timing basis for the reset
# controller; it MUST match the clock the integrator actually drives on
# freerun_clk. Integrations without a spare 156.25 MHz fabric clock
# (e.g. nickel-kria drives PS pl_clk0 = 100 MHz) must set this to the
# real frequency — a mismatch scales every reset wait by the ratio
# (benign for lock, but wrong by construction).
set freerun_freq {156.25}
set qpll_fracn [expr {int(fmod($line_rate*1000/2 / $refclk_freq, 1)*pow(2, 24))}]
set user_data_width {64}
set int_data_width {32}

set extra_ports [list \
    loopback_in \
    rxpolarity_in \
    txpolarity_in \
    txpd_in \
    rxpd_in \
    rxresetdone_out \
    txresetdone_out \
    txdiffctrl_in \
    txmaincursor_in \
    txprecursor_in \
    txpostcursor_in \
    rxlpmen_in \
]

set config [dict create]

dict set config TX_LINE_RATE $line_rate
dict set config TX_REFCLK_FREQUENCY $refclk_freq
dict set config TX_QPLL_FRACN_NUMERATOR $qpll_fracn
dict set config TX_USER_DATA_WIDTH $user_data_width
dict set config TX_INT_DATA_WIDTH $int_data_width
dict set config RX_LINE_RATE $line_rate
dict set config RX_REFCLK_FREQUENCY $refclk_freq
dict set config RX_QPLL_FRACN_NUMERATOR $qpll_fracn
dict set config RX_USER_DATA_WIDTH $user_data_width
dict set config RX_INT_DATA_WIDTH $int_data_width
dict set config ENABLE_OPTIONAL_PORTS $extra_ports
dict set config LOCATE_COMMON {CORE}
dict set config LOCATE_RESET_CONTROLLER {CORE}
dict set config LOCATE_TX_USER_CLOCKING {CORE}
dict set config LOCATE_RX_USER_CLOCKING {CORE}
dict set config LOCATE_USER_DATA_WIDTH_SIZING {CORE}
dict set config FREERUN_FREQUENCY $freerun_freq
dict set config DISABLE_LOC_XDC {1}

# normal latency (async gearbox), buffers in use
dict set config TX_DATA_ENCODING {64B66B_ASYNC}
dict set config TX_BUFFER_MODE {1}
dict set config TX_OUTCLK_SOURCE {TXPROGDIVCLK}
dict set config RX_DATA_DECODING {64B66B_ASYNC}
dict set config RX_BUFFER_MODE {1}
dict set config RX_OUTCLK_SOURCE {RXPROGDIVCLK}

create_ip -name gtwizard_ultrascale -vendor xilinx.com -library ip -module_name $base_name
set ip [get_ips $base_name]
set_property CONFIG.preset $preset $ip
set config_list {}
dict for {name value} $config {
    lappend config_list "CONFIG.${name}" $value
}
set_property -dict $config_list $ip
