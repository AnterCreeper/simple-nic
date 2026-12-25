// phy10.v — 10GBASE-R PCS contract wrapper (eth-macphy10 asset).
//
// Wraps the vendored Forencich eth_phy_10g (XGMII 64b/8c up-face,
// 64b+2b 10GBASE-R serdes down-face) and presents the same public
// contract shape as the 40G phy40:
//
// - link_up = rx_block_lock && !rx_high_ber (same aggregation as
//   phy40's LINK_UP); integrators wire ~link_up to mac10's
//   link_local_fault.
// - discrete status outputs for the register shell
// - IEEE 802.3 10GBASE-R test-pattern enables/config as plain config ports
// - cfg_loopback: PCS loopback (clause-45 3.0.14) — the XGMII transmit
//   data is returned on the XGMII receive path; the serial TX keeps
//   running
// - cfg_pma_loopback: PMA local loopback (clause-45 1.0.0) — the serdes
//   transmit stream is returned on the serdes receive input, so the RX
//   PCS exercises the real 64B66B decode path
//
// Clock contract: rx_clk is the transceiver recovery domain, tx_clk the
// transmit domain; the two may differ by the 802.3 ppm budget. The PMA
// (transceiver) wrapper owns the frequency crossing: the GT RX side is
// recovered-clock native (RXPROGDIVCLK), the GT TX side runs on the
// local reference, and each phy10 half lives in its own domain — there
// is no same-rate assumption anywhere in this module.
//
// The serdes down-face expects the gearbox function in the transceiver
// (GT 64B66B raw mode): serdes_tx_data/serdes_tx_hdr out,
// serdes_rx_data/serdes_rx_hdr in, serdes_rx_bitslip and
// serdes_rx_reset_req back to the wrapper.

`timescale 1ns / 1ps
`default_nettype none

module phy10 (
    input  wire        rx_clk,
    input  wire        rx_rst,
    input  wire        tx_clk,
    input  wire        tx_rst,

    // XGMII 64b up-face (tx_clk domain out, tx_clk domain in)
    input  wire [63:0] xgmii_txd,
    input  wire [7:0]  xgmii_txc,
    output wire [63:0] xgmii_rxd,
    output wire [7:0]  xgmii_rxc,

    // 10GBASE-R serdes down-face (transceiver raw 64B66B)
    output wire [63:0] serdes_tx_data,
    output wire [1:0]  serdes_tx_hdr,
    input  wire [63:0] serdes_rx_data,
    input  wire [1:0]  serdes_rx_hdr,
    output wire        serdes_rx_bitslip,
    output wire        serdes_rx_reset_req,

    // status
    output wire        link_up,          // rx_clk domain
    output wire        rx_block_lock,    // rx_clk domain
    output wire        rx_high_ber,      // rx_clk domain
    output wire [3:0]  rx_ber_count,     // rx_clk domain, ber_mon window count
    output wire        rx_ber_bad_sh,    // rx_clk domain, invalid-header event
    output wire        rx_bad_block,
    output wire        tx_bad_block,
    output wire [6:0]  rx_error_count,
    output wire        rx_sequence_error,

    // configuration
    input  wire        cfg_tx_prbs31_en,
    input  wire        cfg_rx_prbs31_en,
    input  wire        cfg_tx_prbs9_en,
    input  wire        cfg_tx_tp_en,      // 3.42.3 mandatory TX test-pattern enable
    input  wire        cfg_rx_tp_en,      // 3.42.2 mandatory RX test-pattern enable
    input  wire        cfg_tp_sel,        // 3.42.1 1=square wave, 0=pseudo-random
    input  wire        cfg_tp_data_sel,   // 3.42.0 1=zeros, 0=LF
    input  wire [57:0] cfg_tp_seed_a,     // 3.34..3.37 (58b)
    input  wire [57:0] cfg_tp_seed_b,     // 3.38..3.41 (58b)
    input  wire        cfg_loopback,      // PCS loopback (3.0.14)
    input  wire        cfg_pma_loopback   // PMA local loopback (1.0.0)
);

wire [63:0] pcs_xgmii_rxd;
wire [7:0]  pcs_xgmii_rxc;
wire [63:0] pcs_serdes_tx_data;
wire [1:0]  pcs_serdes_tx_hdr;

// PMA local loopback: the serdes transmit stream replaces the serdes
// receive input. The RX gearbox/block-lock path runs on the looped
// stream; bitslip/reset requests still apply (unused in loopback once
// locked).
wire [63:0] serdes_rx_data_mux =
    cfg_pma_loopback ? pcs_serdes_tx_data : serdes_rx_data;
wire [1:0]  serdes_rx_hdr_mux =
    cfg_pma_loopback ? pcs_serdes_tx_hdr : serdes_rx_hdr;

assign serdes_tx_data = pcs_serdes_tx_data;
assign serdes_tx_hdr  = pcs_serdes_tx_hdr;

// PCS loopback: XGMII transmit data returned on the XGMII receive path.
assign xgmii_rxd = cfg_loopback ? xgmii_txd : pcs_xgmii_rxd;
assign xgmii_rxc = cfg_loopback ? xgmii_txc : pcs_xgmii_rxc;

// cfg_tp_data_sel is driven in tx_clk (matching cfg_tx_tp_en); synchronize a
// copy into rx_clk for the IEEE 49.2.12 pseudo-random RX checker.
reg [1:0] tp_data_sel_rxq = 2'b00;
always @(posedge rx_clk) begin
    if (rx_rst) tp_data_sel_rxq <= 2'b00;
    else        tp_data_sel_rxq <= {tp_data_sel_rxq[0], cfg_tp_data_sel};
end

eth_phy_10g #(
    .DATA_WIDTH(64),
    .BIT_REVERSE(0),
    .SCRAMBLER_DISABLE(0),
    .PRBS31_ENABLE(1)
) pcs (
    .rx_clk(rx_clk), .rx_rst(rx_rst),
    .tx_clk(tx_clk), .tx_rst(tx_rst),

    .xgmii_txd(xgmii_txd),
    .xgmii_txc(xgmii_txc),
    .xgmii_rxd(pcs_xgmii_rxd),
    .xgmii_rxc(pcs_xgmii_rxc),

    .serdes_tx_data(pcs_serdes_tx_data),
    .serdes_tx_hdr(pcs_serdes_tx_hdr),
    .serdes_rx_data(serdes_rx_data_mux),
    .serdes_rx_hdr(serdes_rx_hdr_mux),
    .serdes_rx_bitslip(serdes_rx_bitslip),
    .serdes_rx_reset_req(serdes_rx_reset_req),

    .tx_bad_block(tx_bad_block),
    .rx_error_count(rx_error_count),
    .rx_bad_block(rx_bad_block),
    .rx_sequence_error(rx_sequence_error),
    .rx_block_lock(rx_block_lock),
    .rx_high_ber(rx_high_ber),
    .rx_ber_count(rx_ber_count),
    .rx_ber_bad_sh(rx_ber_bad_sh),
    .rx_status(),

    .cfg_tx_prbs31_enable(cfg_tx_prbs31_en),
    .cfg_rx_prbs31_enable(cfg_rx_prbs31_en),
    .cfg_tx_prbs9_enable(cfg_tx_prbs9_en),
    .cfg_tx_tp_enable(cfg_tx_tp_en),
    .cfg_rx_tp_enable(cfg_rx_tp_en),
    .cfg_tp_sel(cfg_tp_sel),
    .cfg_tx_tp_data_sel(cfg_tp_data_sel),
    .cfg_rx_tp_data_sel(tp_data_sel_rxq[1]),
    .cfg_tp_seed_a(cfg_tp_seed_a),
    .cfg_tp_seed_b(cfg_tp_seed_b)
);

// same aggregation as phy40's LINK_UP (aligned && !hi_ber)
assign link_up = rx_block_lock && !rx_high_ber;

endmodule
`default_nettype wire
