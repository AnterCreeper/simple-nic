/*
 * axi_dma_engine: multi-port window-beat DMA engine over one AXI4 master.
 *
 * Composes dma_core with the AXI4 binding modules (axi_dma_rd_enc,
 * axi_dma_cpl, axi_dma_wr_framer). Implements dma-engine-contract.md v5
 * and dma-engine-architecture.md v1.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module axi_dma_engine #(
    parameter AXI_DATA_WIDTH = 128,
    parameter AXI_ADDR_WIDTH = 64,
    parameter AXI_ID_WIDTH   = 5,
    parameter N_RD           = 2,
    parameter N_WR           = 2,
    parameter MAX_REQ        = 4096,
    parameter RTAG_W         = 16,
    parameter RD_OP_SLOTS    = 8,
    parameter TAGS           = 32,
    parameter CREDIT_WIN     = 64,
    parameter RAM_LATENCY    = 1,
    parameter WR_RSP_DEPTH   = 8,
    parameter MAX_BURST      = 256,
    parameter BURST_OUT      = 4,
    parameter AR_CACHE       = 4'b1111,
    parameter AR_PROT        = 3'b000,
    parameter AW_CACHE       = 4'b1111,
    parameter AW_PROT        = 3'b000,
    parameter W              = AXI_DATA_WIDTH / 8,
    parameter LEN_W          = (MAX_REQ <= 1) ? 1 : $clog2(MAX_REQ + 1),
    parameter OFF_W          = $clog2(MAX_REQ + W)
) (
    input wire clk,
    input wire rst,

    // Client read requests
    input  wire [N_RD*AXI_ADDR_WIDTH-1:0] rd_req_addr_i,
    input  wire [         N_RD*LEN_W-1:0] rd_req_len_i,
    input  wire [        N_RD*RTAG_W-1:0] rd_req_rtag_i,
    input  wire [               N_RD-1:0] rd_req_relax_i,
    input  wire [               N_RD-1:0] rd_req_vld,
    output wire [               N_RD-1:0] rd_req_rdy,

    // Client read responses
    output wire [         N_RD*OFF_W-1:0] rd_rsp_offset_o,
    output wire [           N_RD*W*8-1:0] rd_rsp_data_o,
    output wire [             N_RD*W-1:0] rd_rsp_be_o,
    output wire [               N_RD-1:0] rd_rsp_err_o,
    output wire [             N_RD*3-1:0] rd_rsp_cause_o,
    output wire [        N_RD*RTAG_W-1:0] rd_rsp_rtag_o,
    output wire [               N_RD-1:0] rd_rsp_last_o,
    output wire [               N_RD-1:0] rd_rsp_vld,
    input  wire [               N_RD-1:0] rd_rsp_rdy,

    // Client write requests
    input  wire [N_WR*AXI_ADDR_WIDTH-1:0] wr_req_addr_i,
    input  wire [         N_WR*LEN_W-1:0] wr_req_len_i,
    input  wire [        N_WR*RTAG_W-1:0] wr_req_rtag_i,
    input  wire [               N_WR-1:0] wr_req_relax_i,
    input  wire [               N_WR-1:0] wr_req_vld,
    output wire [               N_WR-1:0] wr_req_rdy,

    // Client write data
    input  wire [           N_WR*W*8-1:0] wr_dat_data_i,
    input  wire [             N_WR*W-1:0] wr_dat_be_i,
    input  wire [               N_WR-1:0] wr_dat_last_i,
    input  wire [               N_WR-1:0] wr_dat_vld,
    output wire [               N_WR-1:0] wr_dat_rdy,

    // Client write responses
    output wire [               N_WR-1:0] wr_rsp_err_o,
    output wire [             N_WR*3-1:0] wr_rsp_cause_o,
    output wire [        N_WR*RTAG_W-1:0] wr_rsp_rtag_o,
    output wire [               N_WR-1:0] wr_rsp_vld,
    input  wire [               N_WR-1:0] wr_rsp_rdy,

    // AXI4 master interface
    output wire [  AXI_ID_WIDTH-1:0] m_axi_awid,
    output wire [AXI_ADDR_WIDTH-1:0] m_axi_awaddr,
    output wire [               7:0] m_axi_awlen,
    output wire [               2:0] m_axi_awsize,
    output wire [               1:0] m_axi_awburst,
    output wire [               3:0] m_axi_awcache,
    output wire [               2:0] m_axi_awprot,
    output wire                      m_axi_awvalid,
    input  wire                      m_axi_awready,

    output wire [AXI_DATA_WIDTH-1:0] m_axi_wdata,
    output wire [             W-1:0] m_axi_wstrb,
    output wire                      m_axi_wlast,
    output wire                      m_axi_wvalid,
    input  wire                      m_axi_wready,

    input  wire [  AXI_ID_WIDTH-1:0] m_axi_bid,
    input  wire [               1:0] m_axi_bresp,
    input  wire                      m_axi_bvalid,
    output wire                      m_axi_bready,

    output wire [  AXI_ID_WIDTH-1:0] m_axi_arid,
    output wire [AXI_ADDR_WIDTH-1:0] m_axi_araddr,
    output wire [               7:0] m_axi_arlen,
    output wire [               2:0] m_axi_arsize,
    output wire [               1:0] m_axi_arburst,
    output wire [               3:0] m_axi_arcache,
    output wire [               2:0] m_axi_arprot,
    output wire                      m_axi_arvalid,
    input  wire                      m_axi_arready,

    input  wire [  AXI_ID_WIDTH-1:0] m_axi_rid,
    input  wire [AXI_DATA_WIDTH-1:0] m_axi_rdata,
    input  wire [               1:0] m_axi_rresp,
    input  wire                      m_axi_rlast,
    input  wire                      m_axi_rvalid,
    output wire                      m_axi_rready,

    // Sticky error bitmap (§2.6): [0] err cpl/rsp, [1] frame err, [2] unknown/proto
    output wire [31:0] dma_err_o
);

localparam LOG2_W    = $clog2(W);
localparam OFF_WIN_W = OFF_W - LOG2_W;
localparam AWIN_W    = 12 - LOG2_W;
localparam RD_PORT_W = (N_RD <= 1) ? 1 : $clog2(N_RD);
localparam WR_PORT_W = (N_WR <= 1) ? 1 : $clog2(N_WR);
localparam OP_K_W    = (RD_OP_SLOTS <= 1) ? 1 : $clog2(RD_OP_SLOTS);
localparam TAG_W     = (TAGS <= 1) ? 1 : $clog2(TAGS);
localparam NWIN_W    = $clog2((4096 / W) + 1);

localparam SLICE_RAW = MAX_BURST * W;
localparam [12:0] AXI_SLICE_BYTES = (SLICE_RAW > 4096) ? 13'd4096 : SLICE_RAW[12:0];

// Core <-> binding internal wires
wire                      frag_vld;
wire                      frag_rdy;
wire [     RD_PORT_W-1:0] frag_port;
wire [         TAG_W-1:0] frag_ctag;
wire [AXI_ADDR_WIDTH-1:0] frag_addr;
wire [         LEN_W-1:0] frag_len;
wire [        NWIN_W-1:0] frag_nwin;
wire                      frag_relax;
wire [       N_RD-1:0] frag_room;
wire [    N_RD*TAG_W-1:0] id_fifo_head;
wire [       N_RD-1:0] id_fifo_valid;
wire [       N_RD-1:0] id_fifo_pop;

wire [    TAG_W-1:0] tag_lkup_id;
wire                 tag_lkup_active;
wire [RD_PORT_W-1:0] tag_lkup_port;
wire [   OP_K_W-1:0] tag_lkup_opk;
wire [   RTAG_W-1:0] tag_lkup_rtag;
wire [   AWIN_W-1:0] tag_lkup_awin;
wire [OFF_WIN_W-1:0] tag_lkup_fwin;
wire [   LOG2_W-1:0] tag_lkup_alo;
wire [   LOG2_W-1:0] tag_lkup_ehi;
wire [OFF_WIN_W-1:0] tag_lkup_lwin;

wire                 cpl_vld;
wire                 cpl_has_data;
wire                 cpl_frag_end;
wire [    TAG_W-1:0] cpl_ctag;
wire [RD_PORT_W-1:0] cpl_port;
wire [   OP_K_W-1:0] cpl_opk;
wire [   RTAG_W-1:0] cpl_rtag;
wire [OFF_WIN_W-1:0] cpl_off_win;
wire [      W*8-1:0] cpl_data;
wire [   LOG2_W-1:0] cpl_lo;
wire [   LOG2_W-1:0] cpl_hi;
wire                 cpl_err;
wire [          2:0] cpl_cause;
wire [   NWIN_W-1:0] cpl_drop_wins;

wire [               N_WR-1:0] wfrm_vld;
wire [N_WR*AXI_ADDR_WIDTH-1:0] wfrm_addr;
wire [         N_WR*LEN_W-1:0] wfrm_len;
wire [        N_WR*NWIN_W-1:0] wfrm_nwin;
wire [               N_WR-1:0] wfrm_relax;
wire [               N_WR-1:0] wfrm_is_last;
wire [               N_WR-1:0] wfrm_done;

wire                 wcpl_vld;
wire [WR_PORT_W-1:0] wcpl_port;
wire                 wcpl_err;
wire [          2:0] wcpl_cause;

wire err_proto_rd;
wire err_proto_wr;

wire _unused_ok = &{1'b0, wr_dat_last_i, frag_len, frag_relax, tag_lkup_awin, wfrm_len};

dma_core #(
    .W           (W),
    .ADDR_W      (AXI_ADDR_WIDTH),
    .N_RD        (N_RD),
    .N_WR        (N_WR),
    .MAX_REQ     (MAX_REQ),
    .RTAG_W      (RTAG_W),
    .RD_OP_SLOTS (RD_OP_SLOTS),
    .TAGS        (TAGS),
    .CREDIT_WIN  (CREDIT_WIN),
    .RAM_LATENCY (RAM_LATENCY),
    .WR_RSP_DEPTH(WR_RSP_DEPTH),
    .ORDERED_RSP (1'b1)
) u_core (
    .clk                 (clk),
    .rst                 (rst),
    .cfg_rd_slice_bytes_i(AXI_SLICE_BYTES),
    .cfg_wr_slice_bytes_i(AXI_SLICE_BYTES),
    .rd_req_addr_i       (rd_req_addr_i),
    .rd_req_len_i        (rd_req_len_i),
    .rd_req_rtag_i       (rd_req_rtag_i),
    .rd_req_relax_i      (rd_req_relax_i),
    .rd_req_vld          (rd_req_vld),
    .rd_req_rdy          (rd_req_rdy),
    .rd_rsp_offset_o     (rd_rsp_offset_o),
    .rd_rsp_data_o       (rd_rsp_data_o),
    .rd_rsp_be_o         (rd_rsp_be_o),
    .rd_rsp_err_o        (rd_rsp_err_o),
    .rd_rsp_cause_o      (rd_rsp_cause_o),
    .rd_rsp_rtag_o       (rd_rsp_rtag_o),
    .rd_rsp_last_o       (rd_rsp_last_o),
    .rd_rsp_vld          (rd_rsp_vld),
    .rd_rsp_rdy          (rd_rsp_rdy),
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
    .frag_vld_o          (frag_vld),
    .frag_rdy_i          (frag_rdy),
    .frag_port_o         (frag_port),
    .frag_ctag_o         (frag_ctag),
    .frag_addr_o         (frag_addr),
    .frag_len_o          (frag_len),
    .frag_nwin_o         (frag_nwin),
    .frag_relax_o        (frag_relax),
    .frag_room_i         (frag_room),
    .tag_lkup_id_i       (tag_lkup_id),
    .tag_lkup_active_o   (tag_lkup_active),
    .tag_lkup_port_o     (tag_lkup_port),
    .tag_lkup_opk_o      (tag_lkup_opk),
    .tag_lkup_rtag_o     (tag_lkup_rtag),
    .tag_lkup_awin_o     (tag_lkup_awin),
    .tag_lkup_fwin_o     (tag_lkup_fwin),
    .tag_lkup_alo_o      (tag_lkup_alo),
    .tag_lkup_ehi_o      (tag_lkup_ehi),
    .tag_lkup_lwin_o     (tag_lkup_lwin),
    .tag_lkup_nwin_o     (),
    .cpl_vld_i           (cpl_vld),
    .cpl_has_data_i      (cpl_has_data),
    .cpl_frag_end_i      (cpl_frag_end),
    .cpl_ctag_i          (cpl_ctag),
    .cpl_port_i          (cpl_port),
    .cpl_opk_i           (cpl_opk),
    .cpl_rtag_i          (cpl_rtag),
    .cpl_off_win_i       (cpl_off_win),
    .cpl_data_i          (cpl_data),
    .cpl_lo_i            (cpl_lo),
    .cpl_hi_i            (cpl_hi),
    .cpl_err_i           (cpl_err),
    .cpl_cause_i         (cpl_cause),
    .cpl_drop_wins_i     (cpl_drop_wins),
    .wfrm_vld_o          (wfrm_vld),
    .wfrm_addr_o         (wfrm_addr),
    .wfrm_len_o          (wfrm_len),
    .wfrm_nwin_o         (wfrm_nwin),
    .wfrm_relax_o        (wfrm_relax),
    .wfrm_is_last_o      (wfrm_is_last),
    .wfrm_done_i         (wfrm_done),
    .wcpl_vld_i          (wcpl_vld),
    .wcpl_port_i         (wcpl_port),
    .wcpl_err_i          (wcpl_err),
    .wcpl_cause_i        (wcpl_cause),
    .err_frame_pulse_i   (1'b0),
    .err_proto_pulse_i   (err_proto_rd || err_proto_wr),
    .dma_err_o           (dma_err_o)
);

axi_dma_rd_enc #(
    .AXI_DATA_WIDTH(AXI_DATA_WIDTH),
    .AXI_ADDR_WIDTH(AXI_ADDR_WIDTH),
    .AXI_ID_WIDTH  (AXI_ID_WIDTH),
    .RD_PORT_W     (RD_PORT_W),
    .TAGS          (TAGS),
    .AR_CACHE      (AR_CACHE),
    .AR_PROT       (AR_PROT)
) u_rd_enc (
    .frag_vld_i   (frag_vld),
    .frag_rdy_o   (frag_rdy),
    .frag_port_i  (frag_port),
    .frag_ctag_i  (frag_ctag),
    .frag_addr_i  (frag_addr),
    .frag_nwin_i  (frag_nwin),
    .m_axi_arid   (m_axi_arid),
    .m_axi_araddr (m_axi_araddr),
    .m_axi_arlen  (m_axi_arlen),
    .m_axi_arsize (m_axi_arsize),
    .m_axi_arburst(m_axi_arburst),
    .m_axi_arcache(m_axi_arcache),
    .m_axi_arprot (m_axi_arprot),
    .m_axi_arvalid(m_axi_arvalid),
    .m_axi_arready(m_axi_arready)
);

axi_dma_cpl #(
    .AXI_DATA_WIDTH(AXI_DATA_WIDTH),
    .AXI_ID_WIDTH  (AXI_ID_WIDTH),
    .N_RD          (N_RD),
    .MAX_REQ       (MAX_REQ),
    .RTAG_W        (RTAG_W),
    .RD_OP_SLOTS   (RD_OP_SLOTS),
    .TAGS          (TAGS)
) u_cpl (
    .clk              (clk),
    .rst              (rst),
    .m_axi_rid        (m_axi_rid),
    .m_axi_rdata      (m_axi_rdata),
    .m_axi_rresp      (m_axi_rresp),
    .m_axi_rlast      (m_axi_rlast),
    .m_axi_rvalid     (m_axi_rvalid),
    .m_axi_rready     (m_axi_rready),
    .tag_lkup_id_o    (tag_lkup_id),
    .tag_lkup_active_i(tag_lkup_active),
    .tag_lkup_port_i  (tag_lkup_port),
    .tag_lkup_opk_i   (tag_lkup_opk),
    .tag_lkup_rtag_i  (tag_lkup_rtag),
    .tag_lkup_fwin_i  (tag_lkup_fwin),
    .tag_lkup_alo_i   (tag_lkup_alo),
    .tag_lkup_ehi_i   (tag_lkup_ehi),
    .tag_lkup_lwin_i  (tag_lkup_lwin),
    .id_fifo_head_i   (id_fifo_head),
    .id_fifo_valid_i  (id_fifo_valid),
    .id_fifo_pop_o    (id_fifo_pop),
    .cpl_vld_o        (cpl_vld),
    .cpl_has_data_o   (cpl_has_data),
    .cpl_frag_end_o   (cpl_frag_end),
    .cpl_ctag_o       (cpl_ctag),
    .cpl_port_o       (cpl_port),
    .cpl_opk_o        (cpl_opk),
    .cpl_rtag_o       (cpl_rtag),
    .cpl_off_win_o    (cpl_off_win),
    .cpl_data_o       (cpl_data),
    .cpl_lo_o         (cpl_lo),
    .cpl_hi_o         (cpl_hi),
    .cpl_err_o        (cpl_err),
    .cpl_cause_o      (cpl_cause),
    .cpl_drop_wins_o  (cpl_drop_wins),
    .err_proto_pulse_o(err_proto_rd)
);

axi_dma_wr_framer #(
    .AXI_DATA_WIDTH(AXI_DATA_WIDTH),
    .AXI_ADDR_WIDTH(AXI_ADDR_WIDTH),
    .AXI_ID_WIDTH  (AXI_ID_WIDTH),
    .N_WR          (N_WR),
    .BURST_OUT     (BURST_OUT),
    .AW_CACHE      (AW_CACHE),
    .AW_PROT       (AW_PROT)
) u_wr_framer (
    .clk              (clk),
    .rst              (rst),
    .wfrm_vld_i       (wfrm_vld),
    .wfrm_addr_i      (wfrm_addr),
    .wfrm_nwin_i      (wfrm_nwin),
    .wfrm_relax_i     (wfrm_relax),
    .wfrm_is_last_i   (wfrm_is_last),
    .wfrm_done_o      (wfrm_done),
    .wr_dat_data_i    (wr_dat_data_i),
    .wr_dat_be_i      (wr_dat_be_i),
    .wr_dat_vld       (wr_dat_vld),
    .wr_dat_rdy       (wr_dat_rdy),
    .wcpl_vld_o       (wcpl_vld),
    .wcpl_port_o      (wcpl_port),
    .wcpl_err_o       (wcpl_err),
    .wcpl_cause_o     (wcpl_cause),
    .err_proto_pulse_o(err_proto_wr),
    .m_axi_awid       (m_axi_awid),
    .m_axi_awaddr     (m_axi_awaddr),
    .m_axi_awlen      (m_axi_awlen),
    .m_axi_awsize     (m_axi_awsize),
    .m_axi_awburst    (m_axi_awburst),
    .m_axi_awcache    (m_axi_awcache),
    .m_axi_awprot     (m_axi_awprot),
    .m_axi_awvalid    (m_axi_awvalid),
    .m_axi_awready    (m_axi_awready),
    .m_axi_wdata      (m_axi_wdata),
    .m_axi_wstrb      (m_axi_wstrb),
    .m_axi_wlast      (m_axi_wlast),
    .m_axi_wvalid     (m_axi_wvalid),
    .m_axi_wready     (m_axi_wready),
    .m_axi_bid        (m_axi_bid),
    .m_axi_bresp      (m_axi_bresp),
    .m_axi_bvalid     (m_axi_bvalid),
    .m_axi_bready     (m_axi_bready)
);

// Per-read-port fragment-tag FIFO. ARID = port index; AXI same-ID response
// order lets several fragments be outstanding on one ID, and this FIFO
// recovers the matching tag in issue order.
genvar gi;
generate
    for (gi = 0; gi < N_RD; gi = gi + 1) begin : gen_id_fifo
        axi_dma_id_fifo #(
            .DATA_W(TAG_W),
            .DEPTH (TAGS)
        ) u_id_fifo (
            .clk      (clk),
            .rst      (rst),
            .in_valid (frag_vld && frag_rdy &&
                       (frag_port == gi[RD_PORT_W-1:0])),
            .in_ready (frag_room[gi]),
            .in_data  (frag_ctag),
            .out_valid(id_fifo_valid[gi]),
            .out_ready(id_fifo_pop[gi]),
            .out_data (id_fifo_head[gi*TAG_W +: TAG_W])
        );
    end
endgenerate

endmodule

`default_nettype wire
