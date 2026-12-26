// pma10_us_gt_stub: behavioral stand-in for the gtwizard-backed
// pma10_us_gt, used ONLY in fast (Verilator/iverilog) integration tests
// of macphy10_top. The Makefile compiles this file INSTEAD of
// rtl/pma/pma10_us_gt.v; the real transceiver path (gt_10ge IP) runs
// under Vivado SecureIP for the full serial-loopback target.
//
// Behavior: the 156.25 MHz user clock is sourced from freerun_clk, both
// directions report reset-done so clk_stable rises after a short delay,
// and the serial down-face is a behavioral loopback (rx <- tx) so the
// PCS sees a live data path. No 64B66B gearbox, clock correction, or
// PMD electrical modeling. The `GT_TYPE` parameter is accepted and
// ignored (it only selects which generated IP the real wrapper uses).
//
// What this stub does NOT model — do not claim any of these from a
// stub-only simulation:
//   - gearbox bit order: the real GT is MSB-first vs phy10's LSB-first
//     (see rtl/pma/pma10_us_gt.v "BIT ORDER"); the gt_*_rev/swap ports
//     are ignored here, and a GT-to-GT loop cancels the mismatch anyway
//     — only a standards-compliant link partner validates bit order;
//   - rxdatavalid/gearbox cadence and the wizard reset controller's
//     runtime reset cycling (clk_stable here rises once and stays);
//   - independent frequency offsets: rx_clk is a phase-shifted (#2.2 ns)
//     copy of freerun_clk at the same nominal rate, so same-rate phase
//     crossing is exercised here while true ppm frequency-offset / full /
//     reset-skew CDC verification lives in assets/eth-if10/tests/;
//   - CDR/equalization; purely analog link failures are out of scope.

`timescale 1ns / 1ps
`default_nettype none

module pma10_us_gt #(
    parameter GT_TYPE = "GTH"   // accepted and ignored by the stub
) (
    // ---- reference / free-running clocks ----
    input  wire        refclk_p,
    input  wire        refclk_n,
    input  wire        freerun_clk,

    // ---- serial ----
    input  wire        rxp,
    input  wire        rxn,
    output wire        txp,
    output wire        txn,

    // ---- PMD control/status (from phy10_regs) ----
    input  wire        pmd_tx_disable,
    input  wire        pma_rst_req,
    input  wire        pma_low_power,

    // ---- user clocks + resets (PMA owns the clock) ----
    output wire        tx_clk,
    output wire        tx_rst,
    output wire        rx_clk,
    output wire        rx_rst,

    // ---- serdes interface to phy10 ----
    output wire [63:0] rx_data,
    output wire [1:0]  rx_hdr,
    input  wire [63:0] tx_data,
    input  wire [1:0]  tx_hdr,
    input  wire        rx_bitslip,
    input  wire        rx_reset_req,

    // ---- status ----
    output wire        gtpowergood,
    output wire        tx_reset_done,
    output wire        rx_reset_done,
    output wire        rx_cdr_stable,
    output wire        clk_stable,

    // runtime analog tuning ports (ignored by the stub)
    input  wire [4:0]  txdiffctrl_i,
    input  wire [4:0]  txmaincursor_i,
    input  wire [4:0]  txprecursor_i,
    input  wire [4:0]  txpostcursor_i,
    input  wire        rxlpmen_i,
    // runtime diagnostic ports (ignored by the stub)
    input  wire [2:0]  gt_loopback_i,
    input  wire        gt_rxpolarity_i,
    input  wire        gt_txpolarity_i,
    // runtime bit-order A/B ports (ignored by the stub)
    input  wire        gt_tx_data_rev_i,
    input  wire        gt_tx_hdr_swap_i,
    input  wire        gt_rx_data_rev_i,
    input  wire        gt_rx_hdr_swap_i
);
    assign txp = rxp;
    assign txn = rxn;

    assign tx_clk = freerun_clk;
    assign #2.2 rx_clk = freerun_clk;
    assign tx_rst = 1'b0;
    assign rx_rst = 1'b0;

    assign gtpowergood    = 1'b1;
    assign rx_cdr_stable  = 1'b1;

    // tx_reset_done / rx_reset_done / clk_stable rise a few user-clock
    // edges after time 0, mirroring the real reset controller so
    // macphy10_top's reset-syncs see real edges.
    reg [3:0] stable_q = 4'd0;
    always @(posedge rx_clk)
        if (!stable_q[3]) stable_q <= stable_q + 4'd1;
    assign tx_reset_done = stable_q[3];
    assign rx_reset_done = stable_q[3];
    assign clk_stable    = stable_q[3];

    // Behavioral serial loopback so the PCS/PMA boundary is live.
    assign rx_data = tx_data;
    assign rx_hdr  = tx_hdr;

endmodule

`default_nettype wire
