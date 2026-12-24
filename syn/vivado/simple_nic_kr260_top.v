// KR260 top: BD wrapper + explicit IOBUFs for the open-drain SFP I2C pads.
// Vivado only maps tristate logic onto IOB buffers at the top level, so the
// BD-side module reference exposes split i/oe pins and the IOBUFs live here.
//
// The SFP+ 10GBASE-R board interface passes straight through to the BD
// (macphy10_top inside simple_nic_top owns the GTH transceiver): the GT
// reference clock and serial lanes land on dedicated transceiver pins
// (IBUFDS_GTE4 lives in pma10_us_gt; the GT channel is placed by the
// GTHE4_CHANNEL_X0Y6 LOC in constraints/kr260_sfp10g.xdc), and the PMD
// control/status + LED pins get plain IBUF/OBUF inference.
`default_nettype none

module simple_nic_kr260_top (
    inout wire sfp_scl_io,
    inout wire sfp_sda_io,

    // SFP+ 10GBASE-R (constraints/kr260_sfp10g.xdc)
    input  wire sfp_refclk_p,
    input  wire sfp_refclk_n,
    input  wire sfp_rxp,
    input  wire sfp_rxn,
    output wire sfp_txp,
    output wire sfp_txn,
    output wire sfp_tx_disable,
    input  wire sfp_tx_fault,
    input  wire sfp_los,
    input  wire sfp_mod_abs,
    output wire sfp_led1,
    output wire sfp_led2
);
    wire scl_i, scl_oe, sda_i, sda_oe;

    simple_nic_bd_wrapper bd_i (
        .sfp_scl_i     (scl_i),
        .sfp_scl_oe    (scl_oe),
        .sfp_sda_i     (sda_i),
        .sfp_sda_oe    (sda_oe),
        .sfp_refclk_p  (sfp_refclk_p),
        .sfp_refclk_n  (sfp_refclk_n),
        .sfp_rxp       (sfp_rxp),
        .sfp_rxn       (sfp_rxn),
        .sfp_txp       (sfp_txp),
        .sfp_txn       (sfp_txn),
        .sfp_tx_disable(sfp_tx_disable),
        .sfp_tx_fault  (sfp_tx_fault),
        .sfp_los       (sfp_los),
        .sfp_mod_abs   (sfp_mod_abs),
        .sfp_led1      (sfp_led1),
        .sfp_led2      (sfp_led2)
    );

    IOBUF iob_scl (.O(scl_i), .IO(sfp_scl_io), .I(1'b0), .T(~scl_oe));
    IOBUF iob_sda (.O(sda_i), .IO(sfp_sda_io), .I(1'b0), .T(~sda_oe));
endmodule

`default_nettype wire
