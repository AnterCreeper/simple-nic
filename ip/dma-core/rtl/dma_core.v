/*
 * dma_core: transport-agnostic shared DMA core composed by axi-dma-engine
 * and pcie-dma-engine (dma-engine-architecture.md §1, §5, §7).
 *
 * Wraps dma_rd_core, dma_rsp_plane, dma_wr_core, and the sticky dma_err_o
 * register. Exposes the client-facing read/write request & response ports
 * and the standard core <-> binding interface.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module dma_core #(
    parameter W            = 16,
    parameter ADDR_W       = 64,
    parameter N_RD         = 2,
    parameter N_WR         = 2,
    parameter MAX_REQ      = 4096,
    parameter RTAG_W       = 16,
    parameter RD_OP_SLOTS  = 8,
    parameter TAGS         = 32,
    parameter CREDIT_WIN   = 64,
    parameter RAM_LATENCY  = 1,
    parameter WR_RSP_DEPTH = 8,
    parameter LOG2_W       = $clog2(W),
    parameter LEN_W        = (MAX_REQ <= 1) ? 1 : $clog2(MAX_REQ + 1),
    parameter OFF_W        = $clog2(MAX_REQ + W),
    parameter OFF_WIN_W    = OFF_W - LOG2_W,
    parameter AWIN_W       = 12 - LOG2_W,
    parameter RD_PORT_W    = (N_RD <= 1) ? 1 : $clog2(N_RD),
    parameter WR_PORT_W    = (N_WR <= 1) ? 1 : $clog2(N_WR),
    parameter OP_K_W       = (RD_OP_SLOTS <= 1) ? 1 : $clog2(RD_OP_SLOTS),
    parameter TAG_W        = (TAGS <= 1) ? 1 : $clog2(TAGS),
    parameter NWIN_W       = $clog2((4096 / W) + 1),
    parameter ORDERED_RSP  = 0
) (
    input wire clk,
    input wire rst,

    // Slice boundaries in bytes (powers of 2 in [W, 4096])
    input wire [12:0] cfg_rd_slice_bytes_i,
    input wire [12:0] cfg_wr_slice_bytes_i,

    // Client read requests
    input  wire [N_RD*ADDR_W-1:0] rd_req_addr_i,
    input  wire [ N_RD*LEN_W-1:0] rd_req_len_i,
    input  wire [N_RD*RTAG_W-1:0] rd_req_rtag_i,
    input  wire [       N_RD-1:0] rd_req_relax_i,
    input  wire [       N_RD-1:0] rd_req_vld,
    output wire [       N_RD-1:0] rd_req_rdy,

    // Client read responses
    output wire [ N_RD*OFF_W-1:0] rd_rsp_offset_o,
    output wire [   N_RD*W*8-1:0] rd_rsp_data_o,
    output wire [     N_RD*W-1:0] rd_rsp_be_o,
    output wire [       N_RD-1:0] rd_rsp_err_o,
    output wire [     N_RD*3-1:0] rd_rsp_cause_o,
    output wire [N_RD*RTAG_W-1:0] rd_rsp_rtag_o,
    output wire [       N_RD-1:0] rd_rsp_last_o,
    output wire [       N_RD-1:0] rd_rsp_vld,
    input  wire [       N_RD-1:0] rd_rsp_rdy,

    // Client write requests
    input  wire [N_WR*ADDR_W-1:0] wr_req_addr_i,
    input  wire [ N_WR*LEN_W-1:0] wr_req_len_i,
    input  wire [N_WR*RTAG_W-1:0] wr_req_rtag_i,
    input  wire [       N_WR-1:0] wr_req_relax_i,
    input  wire [       N_WR-1:0] wr_req_vld,
    output wire [       N_WR-1:0] wr_req_rdy,

    // Client write responses
    output wire [       N_WR-1:0] wr_rsp_err_o,
    output wire [     N_WR*3-1:0] wr_rsp_cause_o,
    output wire [N_WR*RTAG_W-1:0] wr_rsp_rtag_o,
    output wire [       N_WR-1:0] wr_rsp_vld,
    input  wire [       N_WR-1:0] wr_rsp_rdy,

    // Binding interface: read fragment issue -> RdEncode
    output wire              frag_vld_o,
    input  wire              frag_rdy_i,
    output wire [RD_PORT_W-1:0] frag_port_o,
    output wire [ TAG_W-1:0] frag_ctag_o,
    output wire [ADDR_W-1:0] frag_addr_o,
    output wire [ LEN_W-1:0] frag_len_o,
    output wire [NWIN_W-1:0] frag_nwin_o,
    output wire              frag_relax_o,
    input  wire [       N_RD-1:0] frag_room_i,

    // Binding interface: TagTable lookup (1-cycle registered read)
    input  wire [    TAG_W-1:0] tag_lkup_id_i,
    output wire                 tag_lkup_active_o,
    output wire [RD_PORT_W-1:0] tag_lkup_port_o,
    output wire [   OP_K_W-1:0] tag_lkup_opk_o,
    output wire [   RTAG_W-1:0] tag_lkup_rtag_o,
    output wire [   AWIN_W-1:0] tag_lkup_awin_o,
    output wire [OFF_WIN_W-1:0] tag_lkup_fwin_o,
    output wire [   LOG2_W-1:0] tag_lkup_alo_o,
    output wire [   LOG2_W-1:0] tag_lkup_ehi_o,
    output wire [OFF_WIN_W-1:0] tag_lkup_lwin_o,
    output wire [   NWIN_W-1:0] tag_lkup_nwin_o,

    // Binding interface: read completion input (single-cycle, no ready)
    input wire                 cpl_vld_i,
    input wire                 cpl_has_data_i,
    input wire                 cpl_frag_end_i,
    input wire [    TAG_W-1:0] cpl_ctag_i,
    input wire [RD_PORT_W-1:0] cpl_port_i,
    input wire [   OP_K_W-1:0] cpl_opk_i,
    input wire [   RTAG_W-1:0] cpl_rtag_i,
    input wire [OFF_WIN_W-1:0] cpl_off_win_i,
    input wire [      W*8-1:0] cpl_data_i,
    input wire [   LOG2_W-1:0] cpl_lo_i,
    input wire [   LOG2_W-1:0] cpl_hi_i,
    input wire                 cpl_err_i,
    input wire [          2:0] cpl_cause_i,
    input wire [   NWIN_W-1:0] cpl_drop_wins_i,

    // Binding interface: per-port write frames -> WrFramer
    output wire [       N_WR-1:0] wfrm_vld_o,
    output wire [N_WR*ADDR_W-1:0] wfrm_addr_o,
    output wire [ N_WR*LEN_W-1:0] wfrm_len_o,
    output wire [N_WR*NWIN_W-1:0] wfrm_nwin_o,
    output wire [       N_WR-1:0] wfrm_relax_o,
    output wire [       N_WR-1:0] wfrm_is_last_o,
    input  wire [       N_WR-1:0] wfrm_done_i,

    // Binding interface: write completion event (single-cycle, no ready)
    input wire                 wcpl_vld_i,
    input wire [WR_PORT_W-1:0] wcpl_port_i,
    input wire                 wcpl_err_i,
    input wire [          2:0] wcpl_cause_i,

    // Binding interface: sticky error pulses
    input wire err_frame_pulse_i,
    input wire err_proto_pulse_i,

    // Sticky error status (§2.6): [0] any err cpl/rsp, [1] frame err, [2] unknown/proto
    output wire [31:0] dma_err_o
);

// Internal push wiring between dma_rd_core and dma_rsp_plane
wire                 push_vld;
wire [RD_PORT_W-1:0] push_port;
wire [   RTAG_W-1:0] push_rtag;
wire [OFF_WIN_W-1:0] push_off_win;
wire [      W*8-1:0] push_data;
wire [   LOG2_W-1:0] push_lo;
wire [   LOG2_W-1:0] push_hi;
wire                 push_empty;
wire                 push_last;
wire                 push_err;
wire [          2:0] push_cause;
wire [     N_RD-1:0] rsp_pop;

dma_rd_core #(
    .W          (W),
    .ADDR_W     (ADDR_W),
    .N_RD       (N_RD),
    .MAX_REQ    (MAX_REQ),
    .RTAG_W     (RTAG_W),
    .RD_OP_SLOTS(RD_OP_SLOTS),
    .TAGS       (TAGS),
    .CREDIT_WIN (CREDIT_WIN),
    .ORDERED_RSP(ORDERED_RSP)
) u_rd_core (
    .clk                 (clk),
    .rst                 (rst),
    .cfg_rd_slice_bytes_i(cfg_rd_slice_bytes_i),
    .rd_req_addr_i       (rd_req_addr_i),
    .rd_req_len_i        (rd_req_len_i),
    .rd_req_rtag_i       (rd_req_rtag_i),
    .rd_req_relax_i      (rd_req_relax_i),
    .rd_req_vld          (rd_req_vld),
    .rd_req_rdy          (rd_req_rdy),
    .frag_vld_o          (frag_vld_o),
    .frag_rdy_i          (frag_rdy_i),
    .frag_port_o         (frag_port_o),
    .frag_ctag_o         (frag_ctag_o),
    .frag_addr_o         (frag_addr_o),
    .frag_len_o          (frag_len_o),
    .frag_nwin_o         (frag_nwin_o),
    .frag_relax_o        (frag_relax_o),
    .frag_room_i         (frag_room_i),
    .tag_lkup_id_i       (tag_lkup_id_i),
    .tag_lkup_active_o   (tag_lkup_active_o),
    .tag_lkup_port_o     (tag_lkup_port_o),
    .tag_lkup_opk_o      (tag_lkup_opk_o),
    .tag_lkup_rtag_o     (tag_lkup_rtag_o),
    .tag_lkup_awin_o     (tag_lkup_awin_o),
    .tag_lkup_fwin_o     (tag_lkup_fwin_o),
    .tag_lkup_alo_o      (tag_lkup_alo_o),
    .tag_lkup_ehi_o      (tag_lkup_ehi_o),
    .tag_lkup_lwin_o     (tag_lkup_lwin_o),
    .tag_lkup_nwin_o     (tag_lkup_nwin_o),
    .cpl_vld_i           (cpl_vld_i),
    .cpl_has_data_i      (cpl_has_data_i),
    .cpl_frag_end_i      (cpl_frag_end_i),
    .cpl_ctag_i          (cpl_ctag_i),
    .cpl_port_i          (cpl_port_i),
    .cpl_opk_i           (cpl_opk_i),
    .cpl_rtag_i          (cpl_rtag_i),
    .cpl_off_win_i       (cpl_off_win_i),
    .cpl_data_i          (cpl_data_i),
    .cpl_lo_i            (cpl_lo_i),
    .cpl_hi_i            (cpl_hi_i),
    .cpl_err_i           (cpl_err_i),
    .cpl_cause_i         (cpl_cause_i),
    .cpl_drop_wins_i     (cpl_drop_wins_i),
    .push_vld_o          (push_vld),
    .push_port_o         (push_port),
    .push_rtag_o         (push_rtag),
    .push_off_win_o      (push_off_win),
    .push_data_o         (push_data),
    .push_lo_o           (push_lo),
    .push_hi_o           (push_hi),
    .push_empty_o        (push_empty),
    .push_last_o         (push_last),
    .push_err_o          (push_err),
    .push_cause_o        (push_cause),
    .rsp_pop_i           (rsp_pop)
);

dma_rsp_plane #(
    .W          (W),
    .N_RD       (N_RD),
    .MAX_REQ    (MAX_REQ),
    .RTAG_W     (RTAG_W),
    .CREDIT_WIN (CREDIT_WIN),
    .RAM_LATENCY(RAM_LATENCY)
) u_rsp_plane (
    .clk            (clk),
    .rst            (rst),
    .push_vld_i     (push_vld),
    .push_port_i    (push_port),
    .push_rtag_i    (push_rtag),
    .push_off_win_i (push_off_win),
    .push_data_i    (push_data),
    .push_lo_i      (push_lo),
    .push_hi_i      (push_hi),
    .push_empty_i   (push_empty),
    .push_last_i    (push_last),
    .push_err_i     (push_err),
    .push_cause_i   (push_cause),
    .rsp_pop_o      (rsp_pop),
    .rd_rsp_offset_o(rd_rsp_offset_o),
    .rd_rsp_data_o  (rd_rsp_data_o),
    .rd_rsp_be_o    (rd_rsp_be_o),
    .rd_rsp_err_o   (rd_rsp_err_o),
    .rd_rsp_cause_o (rd_rsp_cause_o),
    .rd_rsp_rtag_o  (rd_rsp_rtag_o),
    .rd_rsp_last_o  (rd_rsp_last_o),
    .rd_rsp_vld     (rd_rsp_vld),
    .rd_rsp_rdy     (rd_rsp_rdy)
);

dma_wr_core #(
    .W           (W),
    .ADDR_W      (ADDR_W),
    .N_WR        (N_WR),
    .MAX_REQ     (MAX_REQ),
    .RTAG_W      (RTAG_W),
    .WR_RSP_DEPTH(WR_RSP_DEPTH)
) u_wr_core (
    .clk                 (clk),
    .rst                 (rst),
    .cfg_wr_slice_bytes_i(cfg_wr_slice_bytes_i),
    .wr_req_addr_i       (wr_req_addr_i),
    .wr_req_len_i        (wr_req_len_i),
    .wr_req_rtag_i       (wr_req_rtag_i),
    .wr_req_relax_i      (wr_req_relax_i),
    .wr_req_vld          (wr_req_vld),
    .wr_req_rdy          (wr_req_rdy),
    .wr_rsp_err_o        (wr_rsp_err_o),
    .wr_rsp_cause_o      (wr_rsp_cause_o),
    .wr_rsp_rtag_o       (wr_rsp_rtag_o),
    .wr_rsp_vld          (wr_rsp_vld),
    .wr_rsp_rdy          (wr_rsp_rdy),
    .wfrm_vld_o          (wfrm_vld_o),
    .wfrm_addr_o         (wfrm_addr_o),
    .wfrm_len_o          (wfrm_len_o),
    .wfrm_nwin_o         (wfrm_nwin_o),
    .wfrm_relax_o        (wfrm_relax_o),
    .wfrm_is_last_o      (wfrm_is_last_o),
    .wfrm_done_i         (wfrm_done_i),
    .wcpl_vld_i          (wcpl_vld_i),
    .wcpl_port_i         (wcpl_port_i),
    .wcpl_err_i          (wcpl_err_i),
    .wcpl_cause_i        (wcpl_cause_i)
);

// Sticky error status flags (§2.6)
reg err_cpl_q;
reg err_frame_q;
reg err_proto_q;

wire err_cpl_set = (cpl_vld_i && cpl_err_i) || (wcpl_vld_i && wcpl_err_i);

always @(posedge clk) begin
    if (rst) begin
        err_cpl_q   <= 1'b0;
        err_frame_q <= 1'b0;
        err_proto_q <= 1'b0;
    end else begin
        if (err_cpl_set) begin
            err_cpl_q <= 1'b1;
        end
        if (err_frame_pulse_i) begin
            err_frame_q <= 1'b1;
        end
        if (err_proto_pulse_i) begin
            err_proto_q <= 1'b1;
        end
    end
end

assign dma_err_o = {29'd0, err_proto_q, err_frame_q, err_cpl_q};

endmodule

`default_nettype wire
