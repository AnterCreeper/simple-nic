// mac10.v — 10GbE MAC contract wrapper (eth-macphy10 asset).
//
// Wraps the vendored Forencich eth_mac_10g (XGMII 64b/8c down-face,
// AXI4-Stream 64b up-face) and presents the same public contract shape
// as the 40G mac40:
//
// - cfg_tx_en / cfg_rx_en plain configuration ports
// - link fault (802.3 clause 46 RS behavior, minimal — same hysteresis
//   as mac40): sequence-ordered-set detector on XGMII RX tracks
//   link_fault (4 same-value sequences <128 word-columns apart set it,
//   128 columns without any clear it); link_local_fault=1 (integrator
//   wires PHY receive-path health here, e.g. ~link_up from phy10) makes
//   TX emit continuous Remote Fault columns immediately — a frame in
//   flight is torn on the wire, same as mac40 (the partner discards the
//   fragment; higher layers retransmit); a detected Remote Fault raises
//   link_remote_fault and poisons RX frame delivery (rx_err on the
//   terminating beat).
// - TX fault contract (strong, identical to mac40): while
//   stat_tx_fault=1 only tlast beats may be accepted — the sender must
//   terminate an in-flight frame promptly on observing the fault (the
//   first beat it newly presents must have tlast=1); anything else is
//   undefined behavior. The vendored core therefore always sees whole
//   frames; drained frames do not pulse stat_tx_frame_done, and new
//   frames are backpressured until the fault clears.
// - tx_err on the last beat of a frame poisons it on the wire (wired
//   straight to Forencich tx_axis_tuser; ignored off tlast). Poisoned
//   frames still pulse stat_tx_frame_done.
// - rx_err on the last beat of a poisoned frame (mapped from the
//   Forencich tuser[0] bad-frame marker, plus remote-fault suppression)
// - stat_tx_busy/stat_rx_busy/stat_tx_fault level flags,
//   stat_*_frame_done pulses
//
// Remaining difference from mac40: the RX error tail for a torn frame is
// produced by the vendored decoder's framing error (control characters
// mid-packet -> tlast+tuser), where mac40 emits an explicit null
// tlast+rx_err beat — same user-visible semantics.
//
// Clock: two line clocks — the RS fault detector and the RX datapath run
// on rx_clk (transceiver recovery domain), the TX datapath on tx_clk
// (transmit domain). The PMA wrapper owns the frequency crossing (the GT
// RX side is recovered-clock native); the two domains may differ by the
// 802.3 ppm budget. The link-fault state is quasi-static by clause 46
// (a fault condition persists >= 128 word-columns), so the tx_clk fault
// mux consumes it through a two-flop synchronizer.
//
// Port-domain map: xgmii_rx* / rx_axis_* / stat_rx_* / link_remote_fault
// are rx_clk domain; xgmii_tx* / tx_axis_* / stat_tx_* are tx_clk domain;
// link_local_fault must be presented in the tx_clk domain.
//
// Vendored features intentionally not exposed: PTP timestamping, LFC/PFC
// pause handling (disabled at tie-off; MAC control frames are treated as
// ordinary frames).

`timescale 1ns / 1ps
`default_nettype none

module mac10 (
    input  wire        rx_clk,
    input  wire        rx_rst,
    input  wire        tx_clk,
    input  wire        tx_rst,

    input  wire        cfg_tx_en,
    input  wire        cfg_rx_en,

    // link fault (RS layer)
    input  wire        link_local_fault,   // our receive path is broken (tx_clk domain)
    output wire        link_remote_fault,  // partner's receive path is broken (rx_clk domain)

    // AXI4-Stream 64b frame interface (TX: tx_clk domain; RX: rx_clk domain)
    input  wire [63:0] tx_axis_tdata,
    input  wire [7:0]  tx_axis_tkeep,
    input  wire        tx_axis_tvalid,
    output wire        tx_axis_tready,
    input  wire        tx_axis_tlast,
    input  wire        tx_err,             // poison frame, last beat

    output wire [63:0] rx_axis_tdata,
    output wire [7:0]  rx_axis_tkeep,
    output wire        rx_axis_tvalid,
    output wire        rx_axis_tlast,
    output wire        rx_err,             // poisoned frame, last beat

    // XGMII 64b down-face (TX: tx_clk domain; RX: rx_clk domain)
    output wire [63:0] xgmii_txd,
    output wire [7:0]  xgmii_txc,
    input  wire [63:0] xgmii_rxd,
    input  wire [7:0]  xgmii_rxc,

    // status / statistics (stat_tx_*: tx_clk; stat_rx_*: rx_clk)
    output wire        stat_tx_busy,
    output wire        stat_rx_busy,
    output wire        stat_tx_fault,    // TX faulted: sender must terminate in-flight frames (tlast only)
    output wire        stat_tx_frame_done,
    output wire        stat_rx_frame_done,
    output wire        stat_rx_err_frame_done
);

// ---------------- link fault detection (RS, clause 46, minimal) ----------------
// Sequence ordered set in one 4-byte XGMII column: C 0x9C in the lane,
// then three DATA octets 0x00, 0x00, fault-type (0x01 = Local Fault,
// 0x02 = Remote Fault) — the standard /Q/ form that a 64B66B PCS
// encodes as a BLOCK_TYPE_OS_0/OS_4 block (verified against
// xgmii_baser_enc_64). A 64-bit XGMII word carries two columns; a
// sequence may start at lane 0 or lane 4, so both columns are checked.
// NOTE: mac40's in-house form (lanes 1-2 as C 0x00, ctl 4'b0111) does
// NOT traverse a standard PCS — this wrapper deliberately uses the
// standard form instead.
wire        seq_det0  = (xgmii_rxc[3:0] == 4'b0001) &&
                        (xgmii_rxd[23:0] == 24'h00_009C);
wire        seq_det1  = (xgmii_rxc[7:4] == 4'b0001) &&
                        (xgmii_rxd[55:32] == 24'h00_009C);
wire        seq_is_rf = (seq_det0 && (xgmii_rxd[31:24] == 8'h02)) ||
                        (seq_det1 && (xgmii_rxd[63:56] == 8'h02));
wire        seq_is_lf = (seq_det0 && (xgmii_rxd[31:24] == 8'h01)) ||
                        (seq_det1 && (xgmii_rxd[63:56] == 8'h01));
wire        seq_any   = seq_is_rf || seq_is_lf;

localparam LF_OK = 2'd0, LF_LOCAL = 2'd1, LF_REMOTE = 2'd2;
reg [1:0] link_fault;
reg [2:0] seq_cnt;    // consecutive same-value sequences seen
reg [6:0] col_cnt;    // word-columns since the last fault sequence
reg       last_rf;    // value of the sequences being counted

always @(posedge rx_clk) begin
    if (rx_rst) begin
        link_fault <= LF_OK;
        seq_cnt    <= 3'd0;
        col_cnt    <= 7'd0;
        last_rf    <= 1'b0;
    end else if (seq_any) begin
        col_cnt <= 7'd0;
        if (seq_cnt != 3'd0 && seq_is_rf == last_rf) begin
            // 4th same-value sequence within the window: set
            if (seq_cnt >= 3'd3)
                link_fault <= seq_is_rf ? LF_REMOTE : LF_LOCAL;
            if (seq_cnt != 3'd4)
                seq_cnt <= seq_cnt + 3'd1;
        end else begin
            // value change (or first sequence): restart the count
            seq_cnt <= 3'd1;
            last_rf <= seq_is_rf;
        end
    end else if (col_cnt == 7'd127) begin
        link_fault <= LF_OK;   // 128 word-columns without a fault sequence
        seq_cnt    <= 3'd0;
    end else begin
        col_cnt <= col_cnt + 7'd1;
    end
end

assign link_remote_fault = (link_fault == LF_REMOTE);

// TX emits continuous Remote Fault columns while our receive path is
// broken (link_local_fault) or the partner reported its own Local Fault
// (clause 46: link_fault = Local Fault -> transmit RF). The detector
// state is rx_clk-domain and quasi-static (a clause-46 fault persists
// >= 128 word-columns >> any synchronizer latency), so the tx_clk fault
// mux consumes it through a two-flop synchronizer.
reg [1:0] lf_local_sync = 2'b00;
always @(posedge tx_clk) begin
    if (tx_rst)
        lf_local_sync <= 2'b00;
    else
        lf_local_sync <= {lf_local_sync[0], (link_fault == LF_LOCAL)};
end

wire tx_fault = link_local_fault || lf_local_sync[1];

localparam [63:0] RF_WORD = 64'h0707_0707_0200_009C;  // /Q/ col + idles
localparam [7:0]  RF_CTRL = 8'hF1;

// ---------------- vendored MAC ----------------
wire [63:0] mac_xgmii_txd;
wire [7:0]  mac_xgmii_txc;
wire        mac_tx_tready;
wire        mac_tx_tvalid;
wire        mac_rx_tvalid;
wire        mac_rx_tlast;
wire        mac_rx_tuser;

eth_mac_10g #(
    .DATA_WIDTH(64),
    .ENABLE_PADDING(1),
    .ENABLE_DIC(1),
    .MIN_FRAME_LENGTH(64),
    .PTP_TS_ENABLE(0)
) mac (
    .rx_clk(rx_clk), .rx_rst(rx_rst),
    .tx_clk(tx_clk), .tx_rst(tx_rst),

    .tx_axis_tdata(tx_axis_tdata),
    .tx_axis_tkeep(tx_axis_tkeep),
    .tx_axis_tvalid(mac_tx_tvalid),
    .tx_axis_tready(mac_tx_tready),
    .tx_axis_tlast(tx_axis_tlast),
    .tx_axis_tuser(tx_err),

    .rx_axis_tdata(rx_axis_tdata),
    .rx_axis_tkeep(rx_axis_tkeep),
    .rx_axis_tvalid(mac_rx_tvalid),
    .rx_axis_tlast(mac_rx_tlast),
    .rx_axis_tuser(mac_rx_tuser),

    .xgmii_rxd(xgmii_rxd),
    .xgmii_rxc(xgmii_rxc),
    .xgmii_txd(mac_xgmii_txd),
    .xgmii_txc(mac_xgmii_txc),

    .tx_ptp_ts(96'd0), .rx_ptp_ts(96'd0),
    .tx_axis_ptp_ts(), .tx_axis_ptp_ts_tag(), .tx_axis_ptp_ts_valid(),

    // LFC/PFC disabled: control frames pass through as ordinary frames
    .tx_lfc_req(1'b0), .tx_lfc_resend(1'b0),
    .rx_lfc_en(1'b0), .rx_lfc_req(), .rx_lfc_ack(1'b0),
    .tx_pfc_req(8'h00), .tx_pfc_resend(1'b0),
    .rx_pfc_en(8'h00), .rx_pfc_req(), .rx_pfc_ack(8'h00),
    .tx_lfc_pause_en(1'b0), .tx_pause_req(1'b0), .tx_pause_ack(),

    .tx_start_packet(), .tx_error_underflow(),
    .rx_start_packet(), .rx_error_bad_frame(), .rx_error_bad_fcs(),
    .stat_tx_mcf(), .stat_rx_mcf(),
    .stat_tx_lfc_pkt(), .stat_tx_lfc_xon(), .stat_tx_lfc_xoff(),
    .stat_tx_lfc_paused(), .stat_tx_pfc_pkt(), .stat_tx_pfc_xon(),
    .stat_tx_pfc_xoff(), .stat_tx_pfc_paused(),
    .stat_rx_lfc_pkt(), .stat_rx_lfc_xon(), .stat_rx_lfc_xoff(),
    .stat_rx_lfc_paused(), .stat_rx_pfc_pkt(), .stat_rx_pfc_xon(),
    .stat_rx_pfc_xoff(), .stat_rx_pfc_paused(),

    .cfg_ifg(8'd12),
    .cfg_tx_enable(cfg_tx_en),
    .cfg_rx_enable(cfg_rx_en),

    .cfg_mcf_rx_eth_dst_mcast(48'h0180_C200_0001),
    .cfg_mcf_rx_check_eth_dst_mcast(1'b0),
    .cfg_mcf_rx_eth_dst_ucast(48'd0),
    .cfg_mcf_rx_check_eth_dst_ucast(1'b0),
    .cfg_mcf_rx_eth_src(48'd0),
    .cfg_mcf_rx_check_eth_src(1'b0),
    .cfg_mcf_rx_eth_type(16'h8808),
    .cfg_mcf_rx_opcode_lfc(16'h0001),
    .cfg_mcf_rx_check_opcode_lfc(1'b0),
    .cfg_mcf_rx_opcode_pfc(16'h0101),
    .cfg_mcf_rx_check_opcode_pfc(1'b0),
    .cfg_mcf_rx_forward(1'b0),
    .cfg_mcf_rx_enable(1'b0),

    .cfg_tx_lfc_eth_dst(48'h0180_C200_0001),
    .cfg_tx_lfc_eth_src(48'd0),
    .cfg_tx_lfc_eth_type(16'h8808),
    .cfg_tx_lfc_opcode(16'h0001),
    .cfg_tx_lfc_en(1'b0),
    .cfg_tx_lfc_quanta(16'hffff),
    .cfg_tx_lfc_refresh(16'h7fff),
    .cfg_tx_pfc_eth_dst(48'h0180_C200_0001),
    .cfg_tx_pfc_eth_src(48'd0),
    .cfg_tx_pfc_eth_type(16'h8808),
    .cfg_tx_pfc_opcode(16'h0101),
    .cfg_tx_pfc_en(1'b0),
    .cfg_tx_pfc_quanta({8{16'hffff}}),
    .cfg_tx_pfc_refresh({8{16'h7fff}}),
    .cfg_rx_lfc_opcode(16'h0001),
    .cfg_rx_lfc_en(1'b0),
    .cfg_rx_pfc_opcode(16'h0101),
    .cfg_rx_pfc_en(1'b0)
);

// ---------------- fault muxes ----------------
assign xgmii_txd = tx_fault ? RF_WORD : mac_xgmii_txd;
assign xgmii_txc = tx_fault ? RF_CTRL : mac_xgmii_txc;

// RX delivery: poisoned frames (bad FCS / bad block, or any frame
// delivered while the partner reports its receive path broken) carry
// rx_err on the terminating beat.
assign rx_axis_tvalid = mac_rx_tvalid;
assign rx_axis_tlast  = mac_rx_tlast;
assign rx_err         = mac_rx_tvalid && mac_rx_tlast &&
                        (mac_rx_tuser || (link_fault == LF_REMOTE));

// ---------------- status / statistics ----------------
// frame-in-flight tracking for the busy flags (SOP = tvalid while idle)
reg tx_in_frame, rx_in_frame;
always @(posedge tx_clk) begin
    if (tx_rst) begin
        tx_in_frame <= 1'b0;
    end else begin
        if (tx_axis_tvalid && tx_axis_tready)
            tx_in_frame <= !tx_axis_tlast;
    end
end
always @(posedge rx_clk) begin
    if (rx_rst) begin
        rx_in_frame <= 1'b0;
    end else begin
        if (mac_rx_tvalid)
            rx_in_frame <= !mac_rx_tlast;
    end
end

// TX fault contract (strong, same as mac40): while tx_fault is asserted
// only tlast beats may be accepted — the sender must terminate an
// in-flight frame promptly on observing stat_tx_fault (the first beat it
// newly presents must have tlast=1); anything else is undefined
// behavior. An in-flight frame is let through to its tlast so the
// vendored core always sees whole frames (a stalled half-frame would
// wedge it and corrupt the next frame after recovery); the torn
// remainder is discarded at the RF mux above. New frames are
// backpressured until the fault clears. tvalid into the core is gated
// with the same term: a new frame's SOP stalled at tready=0 must not be
// accepted into the core behind the wrapper's back (the core would emit
// it while the wrapper still holds the beat, duplicating/corrupting the
// frame after the fault clears).
wire tx_gate = tx_fault && !tx_in_frame;
assign mac_tx_tvalid  = tx_axis_tvalid && !tx_gate;
assign tx_axis_tready = mac_tx_tready && !tx_gate;
assign stat_tx_fault  = tx_fault;

assign stat_tx_busy = tx_in_frame;
assign stat_rx_busy = rx_in_frame;
// frames discarded under a fault do not pulse done (same as mac40)
assign stat_tx_frame_done = tx_axis_tvalid && tx_axis_tready &&
                            tx_axis_tlast && !tx_fault;
assign stat_rx_frame_done = mac_rx_tvalid && mac_rx_tlast && !mac_rx_tuser &&
                            (link_fault != LF_REMOTE);
assign stat_rx_err_frame_done = mac_rx_tvalid && mac_rx_tlast &&
                                (mac_rx_tuser || (link_fault == LF_REMOTE));

endmodule
`default_nettype wire
