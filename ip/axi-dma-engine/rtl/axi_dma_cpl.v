/*
 * axi_dma_cpl: AXI4 R-channel completion plane for axi-dma-engine.
 *
 * Implements dma-engine-architecture.md §3.7:
 *   - m_axi_rready is permanently 1'b1 (Invariant I1).
 *   - Stage R0 registers m_axi_r* in parallel with dma_core's 1-cycle
 *     registered TagTable lookup on m_axi_rid.
 *   - Stage R1 uses per-ID beat counter `boff` to compute window offset
 *     `off_win = fwin + boff` and boundary lanes `{lo, hi}`, maps RRESP
 *     to unified cause codes (SLVERR -> 2, DECERR -> 1, EXOKAY -> proto
 *     error pulse dma_err_o[2]), drops unknown RIDs with err_proto_pulse_o,
 *     and drives dma_core's zero-backpressure completion input.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module axi_dma_cpl #(
    parameter AXI_DATA_WIDTH = 128,
    parameter AXI_ID_WIDTH   = 5,
    parameter N_RD           = 2,
    parameter MAX_REQ        = 4096,
    parameter RTAG_W         = 16,
    parameter RD_OP_SLOTS    = 8,
    parameter TAGS           = 32,
    parameter W              = AXI_DATA_WIDTH / 8,
    parameter LOG2_W         = $clog2(W),
    parameter OFF_W          = $clog2(MAX_REQ + W),
    parameter OFF_WIN_W      = OFF_W - LOG2_W,
    parameter RD_PORT_W      = (N_RD <= 1) ? 1 : $clog2(N_RD),
    parameter OP_K_W         = (RD_OP_SLOTS <= 1) ? 1 : $clog2(RD_OP_SLOTS),
    parameter TAG_W          = (TAGS <= 1) ? 1 : $clog2(TAGS),
    parameter NWIN_W         = $clog2((4096 / W) + 1)
) (
    input wire clk,
    input wire rst,

    // AXI4 R channel (I1: rready tied 1'b1)
    input  wire [  AXI_ID_WIDTH-1:0] m_axi_rid,
    input  wire [AXI_DATA_WIDTH-1:0] m_axi_rdata,
    input  wire [               1:0] m_axi_rresp,
    input  wire                      m_axi_rlast,
    input  wire                      m_axi_rvalid,
    output wire                      m_axi_rready,

    // TagTable lookup interface to dma_core (1-cycle registered read)
    output wire [    TAG_W-1:0] tag_lkup_id_o,
    input  wire                 tag_lkup_active_i,
    input  wire [RD_PORT_W-1:0] tag_lkup_port_i,
    input  wire [   OP_K_W-1:0] tag_lkup_opk_i,
    input  wire [   RTAG_W-1:0] tag_lkup_rtag_i,
    input  wire [OFF_WIN_W-1:0] tag_lkup_fwin_i,
    input  wire [   LOG2_W-1:0] tag_lkup_alo_i,
    input  wire [   LOG2_W-1:0] tag_lkup_ehi_i,
    input  wire [OFF_WIN_W-1:0] tag_lkup_lwin_i,

    // Per-ID fragment-tag FIFO (ARID = read port; AXI same-ID order)
    input  wire [N_RD*TAG_W-1:0] id_fifo_head_i,
    input  wire [       N_RD-1:0] id_fifo_valid_i,
    output wire [       N_RD-1:0] id_fifo_pop_o,

    // Completion output to dma_core (single-cycle, no ready)
    output wire                 cpl_vld_o,
    output wire                 cpl_has_data_o,
    output wire                 cpl_frag_end_o,
    output wire [    TAG_W-1:0] cpl_ctag_o,
    output wire [RD_PORT_W-1:0] cpl_port_o,
    output wire [   OP_K_W-1:0] cpl_opk_o,
    output wire [   RTAG_W-1:0] cpl_rtag_o,
    output wire [OFF_WIN_W-1:0] cpl_off_win_o,
    output wire [      W*8-1:0] cpl_data_o,
    output wire [   LOG2_W-1:0] cpl_lo_o,
    output wire [   LOG2_W-1:0] cpl_hi_o,
    output wire                 cpl_err_o,
    output wire [          2:0] cpl_cause_o,
    output wire [   NWIN_W-1:0] cpl_drop_wins_o,

    // Sticky protocol violation pulse (unknown RID or EXOKAY) -> dma_err_o[2]
    output wire err_proto_pulse_o
);

localparam [OFF_WIN_W-1:0] OFF_WIN_ONE = 1;
localparam [   LOG2_W-1:0] LANE_MAX    = {LOG2_W{1'b1}};

// I1: shared R channel is never backpressured
assign m_axi_rready = 1'b1;

// Select the per-ID FIFO head. ARID is the read-port index, not the tag.
wire [RD_PORT_W-1:0] rid_port = m_axi_rid[RD_PORT_W-1:0];
wire                 rid_in_range = ({1'b0, m_axi_rid} < N_RD);
wire [RD_PORT_W-1:0] rid_sel = rid_in_range ? rid_port : {RD_PORT_W{1'b0}};
wire                 id_fifo_hit = rid_in_range && id_fifo_valid_i[rid_sel];

assign tag_lkup_id_o = id_fifo_head_i[rid_sel*TAG_W +: TAG_W];

// Stage R0: align R beat with TagTable 1-cycle registered output
reg                      r0_vld_q;
reg                      r0_rid_ok_q;
reg [         TAG_W-1:0] r0_ctag_q;
reg [AXI_DATA_WIDTH-1:0] r0_rdata_q;
reg [               1:0] r0_rresp_q;
reg                      r0_rlast_q;

always @(posedge clk) begin
    if (rst) begin
        r0_vld_q    <= 1'b0;
        r0_rid_ok_q <= 1'b0;
        r0_ctag_q   <= {TAG_W{1'b0}};
        r0_rdata_q  <= {AXI_DATA_WIDTH{1'b0}};
        r0_rresp_q  <= 2'b00;
        r0_rlast_q  <= 1'b0;
    end else begin
        r0_vld_q    <= m_axi_rvalid;
        r0_rid_ok_q <= id_fifo_hit;
        r0_ctag_q   <= tag_lkup_id_o;
        r0_rdata_q  <= m_axi_rdata;
        r0_rresp_q  <= m_axi_rresp;
        r0_rlast_q  <= m_axi_rlast;
    end
end

// Pop the per-ID tag FIFO on the incoming fragment's last beat, one cycle
// before the R0 stage. This makes the next tag visible for a back-to-back
// next fragment; the last beat's own TagTable lookup still uses the old head.
assign id_fifo_pop_o = (m_axi_rvalid && id_fifo_hit && m_axi_rlast)
                     ? ({{(N_RD-1){1'b0}}, 1'b1} << rid_port)
                     : {N_RD{1'b0}};

// Stage R1: per-ID beat counter `boff` (packed vector for iverilog safety)
reg [TAGS*OFF_WIN_W-1:0] boff_q;

wire r1_hit     = r0_vld_q && r0_rid_ok_q && tag_lkup_active_i;
wire r1_unknown = r0_vld_q && !r1_hit;
wire r1_exokay  = r1_hit && (r0_rresp_q == 2'b01);

wire [OFF_WIN_W-1:0] cur_boff = boff_q[r0_ctag_q*OFF_WIN_W +: OFF_WIN_W];
wire [OFF_WIN_W-1:0] off_win  = tag_lkup_fwin_i + cur_boff;

wire [LOG2_W-1:0] beat_lo = (off_win == {OFF_WIN_W{1'b0}}) ? tag_lkup_alo_i : {LOG2_W{1'b0}};
wire [LOG2_W-1:0] beat_hi = (off_win == tag_lkup_lwin_i)   ? tag_lkup_ehi_i : LANE_MAX;

// Unified cause mapping (§2.6 & §3.2): DECERR (11) -> 1, SLVERR (10) -> 2
wire       r1_err   = r0_rresp_q[1];
wire [2:0] r1_cause = (r0_rresp_q == 2'b11) ? 3'd1
                    : (r0_rresp_q == 2'b10) ? 3'd2
                    : 3'd0;

always @(posedge clk) begin
    if (rst) begin
        boff_q <= {(TAGS * OFF_WIN_W){1'b0}};
    end else if (r1_hit) begin
        if (r0_rlast_q) begin
            boff_q[r0_ctag_q*OFF_WIN_W +: OFF_WIN_W] <= {OFF_WIN_W{1'b0}};
        end else begin
            boff_q[r0_ctag_q*OFF_WIN_W +: OFF_WIN_W] <= cur_boff + OFF_WIN_ONE;
        end
    end
end

assign cpl_vld_o         = r1_hit;
assign cpl_has_data_o    = 1'b1;
assign cpl_frag_end_o    = r0_rlast_q;
assign cpl_ctag_o        = r0_ctag_q;
assign cpl_port_o        = tag_lkup_port_i;
assign cpl_opk_o         = tag_lkup_opk_i;
assign cpl_rtag_o        = tag_lkup_rtag_i;
assign cpl_off_win_o     = off_win;
assign cpl_data_o        = r0_rdata_q;
assign cpl_lo_o          = beat_lo;
assign cpl_hi_o          = beat_hi;
assign cpl_err_o         = r1_err;
assign cpl_cause_o       = r1_cause;
assign cpl_drop_wins_o   = {NWIN_W{1'b0}};
assign err_proto_pulse_o = r1_unknown || r1_exokay;

endmodule

`default_nettype wire
