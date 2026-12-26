// mac10_regs.v — 10GbE MAC register-block citizen (eth-macphy10 asset).
//
// Mirrors mac40_regs (eth-macphy40 asset): wraps mac10 and presents the
// same regmap-citizen interface — a bus-owned CTRL row plus published
// status/counter d/upd pairs. All row semantics live here; the
// integration top wires the rows into the axil_regmap row space.
//
// Rows (same layout as mac40):
//   row 0 CTRL          bus-owned shell row; [0]=tx_en [1]=rx_en
//   row 1 STATUS        engine-owned, refreshed every cycle:
//                       [0]=tx_busy [1]=rx_busy [2]=clk stable
//                       [3]=local fault [4]=remote fault [5]=tx_fault
//   row 2 TX_FRAMES     engine-owned counter
//   row 3 RX_FRAMES     engine-owned counter
//   row 4 RX_ERR_FRAMES engine-owned counter
//
// Clocks: the regmap citizen interface and the TX datapath run on
// tx_clk; the MAC RX datapath runs on rx_clk (recovery domain). RX-side
// status levels cross through two-flop synchronizers. The RX frame
// counters are counted in tx_clk: each rx_clk done pulse toggles a
// source bit, two-flop synchronized and edge-detected here, instead of
// carrying the whole 32-bit gray-coded value across.
//
// Differences from mac40_regs are confined to the datapath widths
// (XGMII 64b/8c down-face, AXI4-Stream 64b up-face).

`timescale 1ns / 1ps
`default_nettype none

module mac10_regs (
    input  wire         rx_clk,
    input  wire         rx_rst,
    input  wire         tx_clk,
    input  wire         tx_rst,

    // ---- regmap citizen interface (tx_clk domain) ----
    // bus-owned view
    input  wire [31:0]  ctrl_q,
    // engine-owned rows (published copies; authoritative state below)
    output wire [31:0]  status_d,
    output wire         status_upd,
    output wire [31:0]  tx_frames_d,
    output wire         tx_frames_upd,
    output wire [31:0]  rx_frames_d,
    output wire         rx_frames_upd,
    output wire [31:0]  rx_err_frames_d,
    output wire         rx_err_frames_upd,

    // ---- integration status (tx_clk domain) ----
    input  wire         stat_clk_stable,   // link/clock status -> STATUS[2]
    input  wire         link_local_fault,  // PHY receive-path health -> STATUS[3]

    // ---- XGMII 64b (down-face) ----
    output wire [63:0]  xgmii_txd,
    output wire [7:0]   xgmii_txc,
    input  wire [63:0]  xgmii_rxd,
    input  wire [7:0]   xgmii_rxc,

    // ---- AXI-Stream TX (egress, user -> MAC) ----
    input  wire [63:0]  tx_axis_tdata,
    input  wire [7:0]   tx_axis_tkeep,
    input  wire         tx_axis_tlast,
    input  wire         tx_err,
    input  wire         tx_axis_tvalid,
    output wire         tx_axis_tready,

    // ---- AXI-Stream RX (ingress, MAC -> user) ----
    output wire [63:0]  rx_axis_tdata,
    output wire [7:0]   rx_axis_tkeep,
    output wire         rx_axis_tlast,
    output wire         rx_axis_tvalid,
    output wire         rx_err
);

    wire stat_tx_busy, stat_rx_busy, stat_tx_fault;
    wire stat_tx_frame_done, stat_rx_frame_done, stat_rx_err_frame_done;
    wire link_remote_fault;

    // CTRL is a bus-owned shell row; its stored bits are the MAC cfg.
    // cfg is quasi-static; the rx_clk side samples it directly.
    mac10 mac (
        .rx_clk                (rx_clk),
        .rx_rst                (rx_rst),
        .tx_clk                (tx_clk),
        .tx_rst                (tx_rst),
        .cfg_tx_en             (ctrl_q[0]),
        .cfg_rx_en             (ctrl_q[1]),
        .link_local_fault      (link_local_fault),
        .link_remote_fault     (link_remote_fault),
        .xgmii_txd             (xgmii_txd),
        .xgmii_txc             (xgmii_txc),
        .xgmii_rxd             (xgmii_rxd),
        .xgmii_rxc             (xgmii_rxc),
        .tx_axis_tdata         (tx_axis_tdata),
        .tx_axis_tkeep         (tx_axis_tkeep),
        .tx_axis_tvalid        (tx_axis_tvalid),
        .tx_axis_tready        (tx_axis_tready),
        .tx_axis_tlast         (tx_axis_tlast),
        .tx_err                (tx_err),
        .rx_axis_tdata         (rx_axis_tdata),
        .rx_axis_tkeep         (rx_axis_tkeep),
        .rx_axis_tvalid        (rx_axis_tvalid),
        .rx_axis_tlast         (rx_axis_tlast),
        .rx_err                (rx_err),
        .stat_tx_busy          (stat_tx_busy),
        .stat_rx_busy          (stat_rx_busy),
        .stat_tx_fault         (stat_tx_fault),
        .stat_tx_frame_done    (stat_tx_frame_done),
        .stat_rx_frame_done    (stat_rx_frame_done),
        .stat_rx_err_frame_done(stat_rx_err_frame_done)
    );

    // STATUS: refreshed every cycle from live status; the RX-side levels
    // (rx_busy, remote fault) cross into the shell domain through two-flop
    // synchronizers (quasi-static levels).
    reg [1:0] rx_busy_sync = 2'b00, rf_sync = 2'b00;
    always @(posedge tx_clk) begin
        if (tx_rst) begin
            rx_busy_sync <= 2'b00;
            rf_sync      <= 2'b00;
        end else begin
            rx_busy_sync <= {rx_busy_sync[0], stat_rx_busy};
            rf_sync      <= {rf_sync[0], link_remote_fault};
        end
    end

    assign status_d = {26'b0, stat_tx_fault, rf_sync[1],
                       link_local_fault,
                       stat_clk_stable, rx_busy_sync[1], stat_tx_busy};
    assign status_upd = 1'b1;

    // frame counters: all authoritative state now lives in the shell
    // (tx_clk) domain. TX publishes on its done pulse. The RX events
    // originate in rx_clk, so each done pulse toggles a source-domain
    // bit here that is two-flop synchronized and edge-detected in
    // tx_clk. This trades the old gray-coded 32-bit crossing (two 32-bit
    // encode stages plus decode logic) for two event toggles and a local
    // counter — safe because frame-sized gaps keep the done pulses many
    // tx_clk periods apart.
    reg [31:0] tx_frames_q, rx_frames_q, rx_err_frames_q;
    always @(posedge tx_clk) begin
        if (tx_rst)
            tx_frames_q <= 32'd0;
        else if (stat_tx_frame_done)
            tx_frames_q <= tx_frames_q + 32'd1;
    end

    // RX done pulses -> rx_clk-domain toggles. Intentionally NOT reset by
    // rx_rst so an RX-only datapath reset (e.g. link-loss watchdog retrain)
    // cannot inject a phantom toggle edge into the running tx_clk domain;
    // rx_evt_arm on tx_clk establishes the baseline on tx_rst release.
    reg rx_frames_tog = 1'b0, rx_err_tog = 1'b0;
    always @(posedge rx_clk) begin
        if (!rx_rst) begin
            if (stat_rx_frame_done)     rx_frames_tog <= ~rx_frames_tog;
            if (stat_rx_err_frame_done) rx_err_tog    <= ~rx_err_tog;
        end
    end

    // 2ff into tx_clk, then edge detect.
    //
    // Reset contract:
    // - tx_rst may be asserted on its own (or released later than
    //   rx_rst). The source toggle level sampled on the first
    //   post-release edge is the baseline, not an event: that edge loads
    //   sync[0] with a real sample and the second edge copies the same
    //   sample into both sync[1] and prev, so a toggle that predates the
    //   release can never count. rx_evt_arm[1] gates the edge detector
    //   until that baseline exists. Every toggle sampled from the second
    //   post-release edge onward is counted; the only ambiguous window is
    //   one tx_clk period, far shorter than a minimum frame.
    // - rx_rst may also be asserted on its own (e.g. GT RX datapath reset
    //   while tx_clk keeps running): rx_frames_tog and rx_err_tog hold
    //   their values across rx_rst and only suppress new toggles while
    //   rx_rst is high, so no phantom edge can occur.
    reg [1:0] rx_frames_sync, rx_err_sync;
    reg       rx_frames_prev, rx_err_prev;
    reg [1:0] rx_evt_arm;
    always @(posedge tx_clk) begin
        if (tx_rst)
            rx_evt_arm <= 2'b00;
        else
            rx_evt_arm <= {rx_evt_arm[0], 1'b1};
    end

    always @(posedge tx_clk) begin
        if (tx_rst) begin
            rx_frames_sync <= 2'b00;
            rx_err_sync    <= 2'b00;
        end else begin
            rx_frames_sync <= {rx_frames_sync[0], rx_frames_tog};
            rx_err_sync    <= {rx_err_sync[0],    rx_err_tog};
        end
    end

    // While not armed, prev tracks sync[0] (the value sync[1] takes on
    // the same edge); once armed it trails sync[1] by one edge.
    always @(posedge tx_clk) begin
        if (tx_rst) begin
            rx_frames_prev <= 1'b0;
            rx_err_prev    <= 1'b0;
        end else if (!rx_evt_arm[1]) begin
            rx_frames_prev <= rx_frames_sync[0];
            rx_err_prev    <= rx_err_sync[0];
        end else begin
            rx_frames_prev <= rx_frames_sync[1];
            rx_err_prev    <= rx_err_sync[1];
        end
    end

    wire rx_frames_evt = rx_evt_arm[1] && (rx_frames_sync[1] ^ rx_frames_prev);
    wire rx_err_evt    = rx_evt_arm[1] && (rx_err_sync[1]    ^ rx_err_prev);

    always @(posedge tx_clk) begin
        if (tx_rst) begin
            rx_frames_q     <= 32'd0;
            rx_err_frames_q <= 32'd0;
        end else begin
            if (rx_frames_evt) rx_frames_q     <= rx_frames_q + 32'd1;
            if (rx_err_evt)    rx_err_frames_q <= rx_err_frames_q + 32'd1;
        end
    end

    assign tx_frames_d = tx_frames_q + {31'b0, stat_tx_frame_done};
    assign tx_frames_upd = stat_tx_frame_done;
    assign rx_frames_d = rx_frames_q + {31'b0, rx_frames_evt};
    assign rx_frames_upd = rx_frames_evt;
    assign rx_err_frames_d = rx_err_frames_q + {31'b0, rx_err_evt};
    assign rx_err_frames_upd = rx_err_evt;

endmodule

`resetall
