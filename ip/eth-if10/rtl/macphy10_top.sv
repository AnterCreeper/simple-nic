`timescale 1ns / 1ps
// macphy10_top: unified 10GbE MAC + 10GBASE-R PCS with one AXI4-Lite
// management interface. Mirrors macphy40_top (eth-if40 asset) scaled to
// the 10G citizens of the eth-macphy10 asset.
//
//   user AXI-S TX (xgmii_clk=tx_clk) -> mac10_regs -> XGMII -> phy10_regs -> serdes
//   user AXI-S RX (xgmii_clk)        <- macphy10_rx_cdc <- mac10_regs <- ...
//
// Clocking: single user clock, like macphy40_top. The PMA owns two line
// clocks: tx_clk (local reference) and rx_clk (transceiver recovery).
// The GT RX side is recovered-clock native, so the PCS/MAC RX half runs
// on rx_clk; the MAC RX AXI-Stream is then moved into tx_clk by
// macphy10_rx_cdc (a small asynchronous FIFO) so the whole user
// interface — TX and RX AXI-Stream plus AXI4-Lite — runs on xgmii_clk,
// with xgmii_rst as its reset. The RX stream has no backpressure, so the
// FIFO drains to empty every interframe gap. rx_clk/rx_rst stay internal.
// clk_stable is the wrapper's both-directions-reset-done; the register
// interface is held in reset (xgmii_rst) only while tx_reset_done is low
// (or external rst is asserted), so an RX-only datapath reset does not
// wipe SERDES_CTRL, GT_ANALOG, MAC_CTRL, or MAC counters. rx_clk/rx_rst
// stay internal.
//
// Register layer: one axil_regmap shell owns the whole management map
// (bus handshakes + DFF rows + snoop notifications). The row space maps
// onto two citizens by pure wiring at the bottom of this module: the
// MAC block (rows 0..7, mac10_regs), the PHY block (rows 8..55,
// phy10_regs — clause-45 MMD1/MMD3 windows; see its header for the
// register semantics), and the GT vendor block (rows 56..71). MAC CTRL,
// SERDES_CTRL, and GT_ANALOG are the bus-owned rows; every clause-45
// control register is engine-owned and written through the write snoop
// (same pattern as the 40G mgmt).
//
// Register map (AXI4-Lite, byte addresses; two 16-bit clause-45
// registers packed per 32-bit word, low half = even register number):
//   Vendor window (base VENDOR_BASE, default 0x1_8000):
//     +0x00 GT_CAPS                   RO [3:0]=num_lanes [12:8]=caps
//     +0x04 SERDES_CTRL               RW [3:0]=RX polarity, [7:4]=TX
//           polarity per lane, [11:8]=bit-order A/B
//     +0x08 GT_ANALOG                 RW [4:0]=txpost [9:5]=txpre
//           [14:10]=txdiff [19:15]=txmain [20]=rxlpmen [23:21]=loopback
//     +0x0C GT_STATUS                 RO [0]=tx_reset_done
//           [1]=rx_reset_done [2]=txclk_stable [3]=rxclk_stable
//           [4]=rx_cdr_stable [8]=rx_ok
//     +0x10..0x3F reserved (reads 0)
//     +0x40 MAC CTRL                  RW [0]=tx_en [1]=rx_en (0 after reset)
//     +0x44 MAC STATUS                RO [0]=tx_busy [1]=rx_busy
//                                       [2]=clk stable [3]=local fault
//                                       [4]=remote fault [5]=tx_fault
//     +0x48 MAC TX_FRAMES             RO
//     +0x4C MAC RX_FRAMES             RO
//     +0x50 MAC RX_ERR_FRAMES         RO
//   Clause-45 standard window (base PHY_BASE, default 0;
//   MMD<<16 | reg*2 layout, see phy10_regs.v for bit definitions):
//     0x1_0000..0x1_0014  PMA/PMD (MMD 1): control 1 / status 1,
//                         speed ability, devices in package, type,
//                         status 2 (faults, LH/COR), transmit disable,
//                         signal detect
//     0x3_0000..0x3_0068  PCS (MMD 3): control 1 (reset/loopback),
//                         status 1, speed ability, status 2 (fault
//                         LH/COR), 3.32/3.33 link/block-lock/BER/
//                         errored-blocks (LL/LH/COR) and PRBS31/PRBS9
//                         abilities, 3.34..3.41 test-pattern Seed A/B,
//                         3.42/3.43 test-pattern control/error counter;
//                         3.50-3.53 multi-lane rows read 0 (single-lane PCS)

`default_nettype none

module macphy10_top #(
    // Management window base offsets: the MAC vendor window sits at
    // VENDOR_BASE; the clause-45 standard space (MMD<<16 layout) sits
    // at PHY_BASE. Defaults mirror macphy40_top.
    parameter [31:0] VENDOR_BASE = 32'h0001_8000,
    parameter [31:0] PHY_BASE    = 32'h0000_0000,
    // Transceiver family for the integrated PMA ("GTH" or "GTY"; must
    // match the generated gt_10ge IP). The real wrapper uses this; the
    // simulation stub accepts and ignores it.
    parameter        GT_TYPE     = "GTH",
    // Board-LED status shaping. The asset provides the mechanism; the
    // integration layer picks the time constants (these are policy, not
    // protocol). link_up needs 2^LINK_DEBOUNCE_BITS stable tx_clk cycles;
    // activity holds for 2^ACT_HOLD_BITS cycles after any frame.
    parameter integer LINK_DEBOUNCE_BITS = 18,  // ~1.7 ms @ 156.25 MHz
    parameter integer ACT_HOLD_BITS      = 23   // ~54 ms  @ 156.25 MHz
) (
    // ---- board transceiver interface (PMA owned here, like macphy40_top) ----
    input  wire refclk_p,     // 156.25 MHz differential reference
    input  wire refclk_n,
    input  wire freerun_clk,  // 156.25 MHz free-running (reset ctrl)
    input  wire rxp,
    input  wire rxn,
    output wire txp,
    output wire txn,

    // ---- board reset / PMD ----
    input wire rst,                // async assert, sync deassert below
    input wire pmd_signal_detect,
    input wire pmd_tx_fault,       // tie 0 when nothing reports it

    // ---- user clock domain export (single clock, like macphy40_top) ----
    output wire xgmii_clk,        // = tx_clk: TX/RX datapath + AXIL shell
    output wire xgmii_rst,

    // ---- AXI-Stream user interface ----
    // TX and RX halves are both xgmii_clk domain.
    // Stream integrity contract: TX frames must arrive gap-free (a
    // mid-frame tvalid drop is an error-terminate on the wire); RX has
    // no tready and cannot be backpressured. The recovered-clock RX path
    // is crossed internally by macphy10_rx_cdc (same-rate async FIFO,
    // drained every interframe gap); an external rate boundary still
    // needs packet store-and-forward, not a beat FIFO (eth-macphy10
    // README, "Stream integrity contract").
    input  wire [63:0] tx_axis_tdata,
    input  wire [ 7:0] tx_axis_tkeep,
    input  wire        tx_axis_tlast,
    input  wire        tx_err,
    input  wire        tx_axis_tvalid,
    output wire        tx_axis_tready,
    output wire [63:0] rx_axis_tdata,
    output wire [ 7:0] rx_axis_tkeep,
    output wire        rx_axis_tlast,
    output wire        rx_axis_tvalid,
    output wire        rx_err,

    // ---- AXI4-Lite management (xgmii_clk domain) ----
    input  wire [31:0] s_axil_awaddr,
    input  wire        s_axil_awvalid,
    output wire        s_axil_awready,
    input  wire [31:0] s_axil_wdata,
    input  wire        s_axil_wvalid,
    output wire        s_axil_wready,
    output wire [ 1:0] s_axil_bresp,
    output wire        s_axil_bvalid,
    input  wire        s_axil_bready,
    input  wire [31:0] s_axil_araddr,
    input  wire        s_axil_arvalid,
    output wire        s_axil_arready,
    output wire [31:0] s_axil_rdata,
    output wire [ 1:0] s_axil_rresp,
    output wire        s_axil_rvalid,
    input  wire        s_axil_rready,

    // ---- stable link/activity for board LEDs (tx_clk domain) ----
    // CDR-stable and the RX serdes taps are no longer pins: CDR-stable is
    // GT_STATUS[4]; the raw 66b taps were bring-up only and are retired.
    output wire        link_up,        // debounced PCS link
    output wire        activity        // stretched frame activity
);

// ================= transceiver (PMA) =================
// The PMA owns both line clocks and the reset-done -> clk_stable
// contract. Same shape as macphy40_top: the board sees refclk + serial
// + PMD pins, not a serdes bus.
wire tx_clk;  // local reference domain (user + AXIL shell)
wire rx_clk_i;  // recovery domain (PCS/MAC RX, internal only)
wire rx_rst;   // recovery-domain reset (internal only)
wire rx_cdr_stable;  // PMA CDR-lock view, published in GT_STATUS[4]
wire clk_stable;  // both PMA directions reset-done
wire tx_reset_done, rx_reset_done;
// GT control, now driven by the unified GT vendor block (SERDES_CTRL /
// GT_ANALOG) instead of board input pins.
wire [2:0]  gt_loopback;
wire        gt_rxpolarity, gt_txpolarity;
wire        gt_tx_data_rev, gt_tx_hdr_swap, gt_rx_data_rev, gt_rx_hdr_swap;
wire [4:0]  gt_txdiffctrl, gt_txmaincursor, gt_txprecursor, gt_txpostcursor;
wire        gt_rxlpmen;
wire [63:0] serdes_tx_data, serdes_rx_data;
wire [1:0] serdes_tx_hdr, serdes_rx_hdr;
wire serdes_rx_bitslip, serdes_rx_reset_req;
wire pmd_tx_disable, pma_rst_req, pma_low_power;

pma10_us_gt #(
    .GT_TYPE(GT_TYPE)
) pma (
    .refclk_p      (refclk_p),
    .refclk_n      (refclk_n),
    .freerun_clk   (freerun_clk),
    .rxp           (rxp),
    .rxn           (rxn),
    .txp           (txp),
    .txn           (txn),
    .pmd_tx_disable(pmd_tx_disable),
    .pma_rst_req   (pma_rst_req),
    .pma_low_power (pma_low_power),
    .tx_clk        (tx_clk),
    .tx_rst        (),
    .rx_clk        (rx_clk_i),
    .rx_rst        (),
    .rx_data       (serdes_rx_data),
    .rx_hdr        (serdes_rx_hdr),
    .tx_data       (serdes_tx_data),
    .tx_hdr        (serdes_tx_hdr),
    .rx_bitslip    (serdes_rx_bitslip),
    .rx_reset_req  (serdes_rx_reset_req),
    .gtpowergood   (),
    .tx_reset_done (tx_reset_done),
    .rx_reset_done (rx_reset_done),
    .rx_cdr_stable (rx_cdr_stable),
    .clk_stable    (clk_stable),
    .txdiffctrl_i  (gt_txdiffctrl),
    .txmaincursor_i(gt_txmaincursor),
    .txprecursor_i (gt_txprecursor),
    .txpostcursor_i(gt_txpostcursor),
    .rxlpmen_i     (gt_rxlpmen),
    .gt_loopback_i (gt_loopback),
    .gt_rxpolarity_i(gt_rxpolarity),
    .gt_txpolarity_i(gt_txpolarity),
    .gt_tx_data_rev_i(gt_tx_data_rev),
    .gt_tx_hdr_swap_i(gt_tx_hdr_swap),
    .gt_rx_data_rev_i(gt_rx_data_rev),
    .gt_rx_hdr_swap_i(gt_rx_hdr_swap)
);

// Resets: tx_rst_sync (xgmii_rst, which drives the AXI4-Lite shell,
// MAC/PCS TX, and user clock export) depends only on tx_reset_done and
// rst, NOT on rx_reset_done. A link-loss / watchdog RX datapath reset
// therefore resets only the RX domain (rx_rst_sync -> phy10/mac10 RX and
// macphy10_rx_cdc), preserving SERDES_CTRL, GT_ANALOG, MAC_CTRL, MAC
// counters, and any downstream host datapath tied to xgmii_rst.
reg [2:0] tx_rst_sync;
always @(posedge tx_clk or negedge tx_reset_done) begin
    if (!tx_reset_done) tx_rst_sync <= 3'b111;
    else tx_rst_sync <= {tx_rst_sync[1:0], rst};
end
reg [2:0] rx_rst_sync;
always @(posedge rx_clk_i or negedge clk_stable) begin
    if (!clk_stable) rx_rst_sync <= 3'b111;
    else rx_rst_sync <= {rx_rst_sync[1:0], rst};
end
assign xgmii_clk = tx_clk;
assign xgmii_rst = tx_rst_sync[2];
assign rx_rst = rx_rst_sync[2];

// shell wires (declared early: the PHY citizen consumes the snoop
// payload below)
wire sh_snoop_wr_vld, sh_snoop_wr_rdy;
wire [31:0] sh_snoop_wr_addr, sh_snoop_wr_data, sh_snoop_wr_row;
wire [3:0] sh_snoop_wr_strb;
wire sh_snoop_rd_vld, sh_snoop_rd_rdy;
wire [31:0] sh_snoop_rd_addr, sh_snoop_rd_row;

// ================= PHY (phy10_regs register-block citizen) =================
localparam PHY_ROWS = 48;
wire [   PHY_ROWS-1:0] phy_reg_upd;
wire [PHY_ROWS*32-1:0] phy_reg_next;
wire                   phy_snoop_wr_vld;
wire [            6:0] phy_snoop_wr_row;
wire                   phy_snoop_rd_vld;
wire [            6:0] phy_snoop_rd_row;
wire                   phy_link_up;

wire [63:0] xgmii_txd, xgmii_rxd;
wire [7:0] xgmii_txc, xgmii_rxc;

phy10_regs phy (
    .rx_clk             (rx_clk_i),
    .rx_rst             (rx_rst),
    .tx_clk             (tx_clk),
    .tx_rst             (xgmii_rst),
    .xgmii_txd          (xgmii_txd),
    .xgmii_txc          (xgmii_txc),
    .xgmii_rxd          (xgmii_rxd),
    .xgmii_rxc          (xgmii_rxc),
    .serdes_tx_data     (serdes_tx_data),
    .serdes_tx_hdr      (serdes_tx_hdr),
    .serdes_rx_data     (serdes_rx_data),
    .serdes_rx_hdr      (serdes_rx_hdr),
    .serdes_rx_bitslip  (serdes_rx_bitslip),
    .serdes_rx_reset_req(serdes_rx_reset_req),
    .pmd_signal_detect  (pmd_signal_detect),
    .pmd_tx_fault       (pmd_tx_fault),
    .pmd_tx_disable     (pmd_tx_disable),
    .pma_rst_req        (pma_rst_req),
    .pma_low_power      (pma_low_power),
    .link_up            (phy_link_up),
    .reg_upd            (phy_reg_upd),
    .reg_next           (phy_reg_next),
    .snoop_wr_vld       (phy_snoop_wr_vld),
    .snoop_wr_row       (phy_snoop_wr_row),
    .snoop_wr_data      (sh_snoop_wr_data),
    .snoop_wr_strb      (sh_snoop_wr_strb),
    .snoop_rd_vld       (phy_snoop_rd_vld),
    .snoop_rd_row       (phy_snoop_rd_row)
);

// ================= MAC (mac10_regs register-block citizen) =================
localparam MAC_ROWS = 8;

wire [31:0] mac_ctrl_q;
wire [31:0] mac_status_d, mac_tx_frames_d, mac_rx_frames_d, mac_rx_err_frames_d;
wire mac_status_upd, mac_tx_frames_upd, mac_rx_frames_upd, mac_rx_err_frames_upd;

// Status levels that reach the tx_clk shell from the PMA wrapper
// (gtwizard reset-helper outputs on the freerun side, treated as async
// here), through the same two-flop shape as macphy40_top (quasi-static
// levels). clk_stable feeds MAC STATUS[2] and GT_STATUS[3:2]; the rest
// feed GT_STATUS[4,1:0]. phy_link_up from phy10_regs is already
// two-flop synchronized to tx_clk inside phy10_regs.
reg [1:0] clk_stable_sync;
reg [1:0] tx_reset_done_sync, rx_reset_done_sync, rx_cdr_stable_sync;
always @(posedge tx_clk) begin
    if (xgmii_rst) begin
        clk_stable_sync    <= 2'b00;
        tx_reset_done_sync <= 2'b00;
        rx_reset_done_sync <= 2'b00;
        rx_cdr_stable_sync <= 2'b00;
    end else begin
        clk_stable_sync    <= {clk_stable_sync[0],    clk_stable};
        tx_reset_done_sync <= {tx_reset_done_sync[0], tx_reset_done};
        rx_reset_done_sync <= {rx_reset_done_sync[0], rx_reset_done};
        rx_cdr_stable_sync <= {rx_cdr_stable_sync[0], rx_cdr_stable};
    end
end

// MAC RX stream (rx_clk domain) before the clock crossing below.
wire [63:0] mac_rx_tdata;
wire [7:0]  mac_rx_tkeep;
wire        mac_rx_tlast, mac_rx_tvalid, mac_rx_err;

mac10_regs mac (
    .rx_clk           (rx_clk_i),
    .rx_rst           (rx_rst),
    .tx_clk           (tx_clk),
    .tx_rst           (xgmii_rst),
    .ctrl_q           (mac_ctrl_q),
    .status_d         (mac_status_d),
    .status_upd       (mac_status_upd),
    .tx_frames_d      (mac_tx_frames_d),
    .tx_frames_upd    (mac_tx_frames_upd),
    .rx_frames_d      (mac_rx_frames_d),
    .rx_frames_upd    (mac_rx_frames_upd),
    .rx_err_frames_d  (mac_rx_err_frames_d),
    .rx_err_frames_upd(mac_rx_err_frames_upd),
    .stat_clk_stable  (clk_stable_sync[1]),
    .link_local_fault (~phy_link_up),
    .xgmii_txd        (xgmii_txd),
    .xgmii_txc        (xgmii_txc),
    .xgmii_rxd        (xgmii_rxd),
    .xgmii_rxc        (xgmii_rxc),
    .tx_axis_tdata    (tx_axis_tdata),
    .tx_axis_tkeep    (tx_axis_tkeep),
    .tx_axis_tlast    (tx_axis_tlast),
    .tx_err           (tx_err),
    .tx_axis_tvalid   (tx_axis_tvalid),
    .tx_axis_tready   (tx_axis_tready),
    .rx_axis_tdata    (mac_rx_tdata),
    .rx_axis_tkeep    (mac_rx_tkeep),
    .rx_axis_tlast    (mac_rx_tlast),
    .rx_axis_tvalid   (mac_rx_tvalid),
    .rx_err           (mac_rx_err)
);

// ---- RX clock crossing: recovered rx_clk -> local tx_clk ----------------
// The MAC RX stream is produced on rx_clk and cannot be backpressured.
// Move it into the user tx_clk so the whole user interface is single-clock.
wire [73:0] rx_cdc_dout;   // {err, tlast, tkeep[7:0], tdata[63:0]}
wire        rx_cdc_empty;
wire        rx_cdc_rst_active;

macphy10_rx_cdc #(.DATA_WIDTH(74), .ADDR_WIDTH(4)) rx_cdc (
    .wr_clk       (rx_clk_i),
    .wr_rst       (rx_rst),
    .wr_en        (mac_rx_tvalid),
    .wr_data      ({mac_rx_err, mac_rx_tlast, mac_rx_tkeep, mac_rx_tdata}),
    .rd_clk       (tx_clk),
    .rd_rst       (xgmii_rst),
    .rd_en        (1'b1),
    .rd_data      (rx_cdc_dout),
    .rd_empty     (rx_cdc_empty),
    .rd_rst_active(rx_cdc_rst_active)
);

// Close an interrupted RX frame with one {rx_err=1, tlast=1} beat when
// macphy10_rx_cdc enters its reset barrier mid-frame (e.g. RX datapath
// reset during link loss), so downstream store-and-forward buffers never
// splice the next post-recovery frame onto a truncated half-frame.
reg rx_in_frame_tx = 1'b0;
always @(posedge tx_clk) begin
    if (xgmii_rst)
        rx_in_frame_tx <= 1'b0;
    else if (!rx_cdc_empty)
        rx_in_frame_tx <= !rx_cdc_dout[72];  // !tlast
    else if (rx_in_frame_tx && rx_cdc_rst_active)
        rx_in_frame_tx <= 1'b0;
end

wire rx_abort_beat = rx_in_frame_tx && rx_cdc_rst_active;
assign {rx_err, rx_axis_tlast, rx_axis_tkeep, rx_axis_tdata} =
    rx_abort_beat ? {1'b1, 1'b1, 8'd0, 64'd0} : rx_cdc_dout;
assign rx_axis_tvalid = rx_abort_beat || !rx_cdc_empty;

// ---- board-LED status shaping (tx_clk domain) -------------------------
// Mechanism here, time constants from the LINK_DEBOUNCE_BITS /
// ACT_HOLD_BITS parameters (integration-layer policy). Clamp to at least
// one bit so a 0 parameter cannot create an illegal [(-1):0] range.
localparam integer LDB_BITS  = (LINK_DEBOUNCE_BITS < 1) ? 1 : LINK_DEBOUNCE_BITS;
localparam integer HOLD_BITS = (ACT_HOLD_BITS < 1) ? 1 : ACT_HOLD_BITS;
reg [LDB_BITS-1:0] link_cnt;
always @(posedge tx_clk) begin
    if (xgmii_rst)
        link_cnt <= {LDB_BITS{1'b0}};
    else if (!phy_link_up)
        link_cnt <= {LDB_BITS{1'b0}};
    else if (!(&link_cnt))
        link_cnt <= link_cnt + 1'b1;
end
assign link_up = &link_cnt;

wire frame_event = mac_tx_frames_upd | mac_rx_frames_upd | mac_rx_err_frames_upd;
reg [HOLD_BITS-1:0] act_hold;
always @(posedge tx_clk) begin
    if (xgmii_rst)
        act_hold <= {HOLD_BITS{1'b0}};
    else if (frame_event)
        act_hold <= {HOLD_BITS{1'b1}};
    else if (|act_hold)
        act_hold <= act_hold - 1'b1;
end
assign activity = |act_hold;

// ================= register layer (tx_clk / xgmii_clk) =================
localparam GT_ROWS = 16;
localparam NREG = MAC_ROWS + PHY_ROWS + GT_ROWS;  // 72

// shell page table (byte base, rows), in row order: MAC rows first
// (fanout block 0), then the PHY clause-45 windows, then the unified
// GT vendor page (VENDOR_BASE+0x00).
localparam NPAGES = 4;
localparam [NPAGES*32-1:0] PAGE_BASE = {
    VENDOR_BASE + 32'h0000_0000,
    PHY_BASE + 32'h0003_0000, PHY_BASE + 32'h0001_0000, VENDOR_BASE + 32'h0000_0040
};
localparam [NPAGES*32-1:0] PAGE_ROWS = {32'd16, 32'd32, 32'd16, 32'd8};

// bus-writable rows: MAC CTRL (0); GT SERDES_CTRL (57), GT_ANALOG (58)
localparam [NREG-1:0] REG_WEN_MASK =
    (72'd1 << 0) | (72'd1 << 57) | (72'd1 << 58);

// per-bit storage existence. Hole rows (never engine-driven, never
// bus-writable) cost no flip-flops; narrow fields store only their
// defined bits.
function [NREG-1:0] row_range;  // rows [lo..hi] -> row bitmask
    input integer lo, hi;
    begin
        row_range = ({NREG{1'b1}} << lo) & ~({NREG{1'b1}} << (hi + 1));
    end
endfunction

// phy10_regs local rows that are never engine-driven stay holes (zero
// storage). PMA: 6..15 (row 7 package-id is engine-driven constant 0, but
// storing zeros buys nothing); PCS: 21..31 (row 23 is the same constant-0
// package id), 38..47 (rows 33..36 are live Seed A/B, 3.34..3.41).
// 3.50/3.51 and 3.52/3.53 (local rows 41, 42) read zero on single-lane
// 10GBASE-R, so they are zero holes too.
// The clause-45 rows the citizen drives real data into stay live and get
// narrow bit masks below: 1.2/1.3 and 3.2/3.3 DEVID, 3.36/3.37 and
// 3.40/3.41 Seed A/B upper halves.
localparam [NREG-1:0] ROW_HOLE = row_range(
    5, 7
)  // MAC unused
| row_range(
    8 + 6, 8 + 15
)  // PMA std (7 = constant-0 package id)
| row_range(
    8 + 21, 8 + 31
)  // PCS std (23 = constant-0 package id)
| row_range(
    8 + 38, 8 + 47
)  // incl. 41/42: r3.50..3.53 multi-lane rows, zero on one lane
| row_range(
    60, 71
);  // GT vendor rows 4..15 reserved

function [NREG*32-1:0] build_bit_mask;
    input [NREG-1:0] holes;
    integer        r;
    reg     [31:0] m;
    begin
        for (r = 0; r < NREG; r = r + 1) begin
            case (r)
            0: m = 32'h0000_0003;  // MAC CTRL [1:0]
            1: m = 32'h0000_003F;  // MAC STATUS [5:0] (incl. tx_fault)
            9: m = 32'h0000_FFFF;  // PMA r1.2/r1.3 DEVID (0x18EC)
            25: m = 32'h0000_FFFF; // PCS r3.2/r3.3 DEVID (0x18EC)
            42: m = 32'h03FF_FFFF; // PCS r3.36/r3.37 Seed A[57:32] (3.37[15:10] RO 0)
            44: m = 32'h03FF_FFFF; // PCS r3.40/r3.41 Seed B[57:32] (3.41[15:10] RO 0)
            56: m = 32'h0000_1F0F; // GT_CAPS lanes[3:0], caps[12:8]
            57: m = 32'h0000_0FFF; // SERDES_CTRL [11:0]
            58: m = 32'h00FF_FFFF; // GT_ANALOG [23:0]
            59: m = 32'h0000_0F1F; // GT_STATUS [4:0], rx_ok[11:8]
            default: m = holes[r] ? 32'h0 : 32'hFFFF_FFFF;
            endcase
            build_bit_mask[r*32+:32] = m;
        end
    end
endfunction

localparam [NREG*32-1:0] REG_BIT_MASK = build_bit_mask(ROW_HOLE);

wire [NREG*32-1:0] reg_q;
wire [   NREG-1:0] reg_upd;
wire [NREG*32-1:0] reg_next;

// ---- unified GT vendor block (GT page rows 56..71) ----
// Same address/field layout as macphy40: SERDES_CTRL + GT_ANALOG are
// bus-owned shell rows consumed here via reg_q; GT_CAPS/GT_STATUS are
// engine-owned and published through the update table.
localparam GT_ROW_CAPS   = 0;
localparam GT_ROW_SERDES = 1;
localparam GT_ROW_ANALOG = 2;
localparam GT_ROW_STATUS = 3;
localparam GT_BASE_ROW   = MAC_ROWS + PHY_ROWS;  // 56
wire [31:0] gt_serdes_ctrl = reg_q[(GT_BASE_ROW+GT_ROW_SERDES)*32 +: 32];
wire [31:0] gt_analog      = reg_q[(GT_BASE_ROW+GT_ROW_ANALOG)*32 +: 32];
assign gt_rxpolarity   = gt_serdes_ctrl[0];
assign gt_txpolarity   = gt_serdes_ctrl[4];
assign gt_tx_data_rev  = gt_serdes_ctrl[8];
assign gt_tx_hdr_swap  = gt_serdes_ctrl[9];
assign gt_rx_data_rev  = gt_serdes_ctrl[10];
assign gt_rx_hdr_swap  = gt_serdes_ctrl[11];
assign gt_txpostcursor = gt_analog[4:0];
assign gt_txprecursor  = gt_analog[9:5];
assign gt_txdiffctrl   = gt_analog[14:10];
assign gt_txmaincursor = gt_analog[19:15];
assign gt_rxlpmen      = gt_analog[20];
assign gt_loopback     = gt_analog[23:21];
wire [31:0] gt_caps = 32'h0000_1F01;  // 1 lane; pol/bitorder/analog/loopback
reg  [31:0] gt_status;
always @(*) begin
    gt_status    = 32'd0;
    // every source is synchronized into tx_clk above
    gt_status[0] = tx_reset_done_sync[1];
    gt_status[1] = rx_reset_done_sync[1];
    // The 10G PMA wrapper exposes one combined clk_stable (= tx_reset_done
    // & rx_reset_done), not separate TX/RX clock-stable levels, so [2]
    // and [3] carry the same value here.
    gt_status[2] = clk_stable_sync[1];
    gt_status[3] = clk_stable_sync[1];
    gt_status[4] = rx_cdr_stable_sync[1];
    gt_status[8] = phy_link_up;
end
wire [GT_ROWS-1:0] gt_reg_upd =
    (16'd1 << GT_ROW_CAPS) | (16'd1 << GT_ROW_STATUS);
wire [GT_ROWS*32-1:0] gt_reg_next = {
    {(GT_ROWS-4)*32{1'b0}},  // rows 4..15 reserved
    gt_status,               // row 3
    32'b0,                   // row 2 GT_ANALOG (bus-owned)
    32'b0,                   // row 1 SERDES_CTRL (bus-owned)
    gt_caps                  // row 0
};

axil_regmap #(
    .ADDR_WIDTH  (32),
    .DATA_WIDTH  (32),
    .NREG        (NREG),
    .NPAGES      (NPAGES),
    .PAGE_BASE   (PAGE_BASE),
    .PAGE_ROWS   (PAGE_ROWS),
    .REG_BIT_MASK(REG_BIT_MASK),
    .REG_WEN_MASK(REG_WEN_MASK)
) regs (
    .clk           (tx_clk),
    .rst_n         (~xgmii_rst),
    .s_axil_awaddr (s_axil_awaddr),
    .s_axil_awvalid(s_axil_awvalid),
    .s_axil_awready(s_axil_awready),
    .s_axil_wdata  (s_axil_wdata),
    .s_axil_wstrb  (4'hF),
    .s_axil_wvalid (s_axil_wvalid),
    .s_axil_wready (s_axil_wready),
    .s_axil_bresp  (s_axil_bresp),
    .s_axil_bvalid (s_axil_bvalid),
    .s_axil_bready (s_axil_bready),
    .s_axil_araddr (s_axil_araddr),
    .s_axil_arvalid(s_axil_arvalid),
    .s_axil_arready(s_axil_arready),
    .s_axil_rdata  (s_axil_rdata),
    .s_axil_rresp  (s_axil_rresp),
    .s_axil_rvalid (s_axil_rvalid),
    .s_axil_rready (s_axil_rready),
    .reg_q         (reg_q),
    .reg_upd       (reg_upd),
    .reg_next      (reg_next),
    .snoop_wr_vld  (sh_snoop_wr_vld),
    .snoop_wr_rdy  (sh_snoop_wr_rdy),
    .snoop_wr_addr (sh_snoop_wr_addr),
    .snoop_wr_data (sh_snoop_wr_data),
    .snoop_wr_strb (sh_snoop_wr_strb),
    .snoop_wr_row  (sh_snoop_wr_row),
    .snoop_rd_vld  (sh_snoop_rd_vld),
    .snoop_rd_rdy  (sh_snoop_rd_rdy),
    .snoop_rd_addr (sh_snoop_rd_addr),
    .snoop_rd_row  (sh_snoop_rd_row)
);

// ---- row-space mapping: MAC rows [0,8), PHY rows [8,56) ----
// Pure wiring: the MAC citizen's named d/upd pairs land on their
// rows (CTRL row 0 is bus-owned, never engine-driven; rows 5..7 are
// holes); the PHY block maps as array slices. Snoops route to the
// PHY with a constant base subtract; the MAC rows have no bus side
// effects, so MAC-range snoops are acknowledged and dropped.
assign mac_ctrl_q = reg_q[0+:32];

wire [MAC_ROWS-1:0] mac_reg_upd = {
    {(MAC_ROWS - 5) {1'b0}},
    mac_rx_err_frames_upd,
    mac_rx_frames_upd,
    mac_tx_frames_upd,
    mac_status_upd,
    1'b0
};
wire [MAC_ROWS*32-1:0] mac_reg_next = {
    {(MAC_ROWS - 5) * 32{1'b0}},
    mac_rx_err_frames_d,
    mac_rx_frames_d,
    mac_tx_frames_d,
    mac_status_d,
    32'b0
};

assign reg_upd  = {gt_reg_upd, phy_reg_upd, mac_reg_upd};
assign reg_next = {gt_reg_next, phy_reg_next, mac_reg_next};

// PHY snoops stay within [MAC_ROWS, MAC_ROWS+PHY_ROWS); the GT page
// rows are bus-owned or read-only and have no side effects.
wire phy_wr_sel = (sh_snoop_wr_row >= MAC_ROWS) &&
                  (sh_snoop_wr_row < MAC_ROWS + PHY_ROWS);
wire phy_rd_sel = (sh_snoop_rd_row >= MAC_ROWS) &&
                  (sh_snoop_rd_row < MAC_ROWS + PHY_ROWS);

assign phy_snoop_wr_vld = sh_snoop_wr_vld && phy_wr_sel;
assign phy_snoop_wr_row = sh_snoop_wr_row[6:0] - MAC_ROWS;
assign phy_snoop_rd_vld = sh_snoop_rd_vld && phy_rd_sel;
assign phy_snoop_rd_row = sh_snoop_rd_row[6:0] - MAC_ROWS;

// No citizen backpressures snoops (the PHY mgmt has no rdy ports)
assign sh_snoop_wr_rdy  = 1'b1;
assign sh_snoop_rd_rdy  = 1'b1;

endmodule

`resetall
