/*
 * nkl_queue_pair: one host-ring direction (NQ queues) built from the
 * pcie-sq-engine + pcie-cq-engine assets on the KR260 AXI DMA.
 *
 * "pcie" is only the asset name: the sq/cq downfaces speak the generic
 * window-beat DMA client contract, which the parent top bridges to
 * axi_dma_engine (3 read / 5 write ports overall). One pair is instantiated
 * per direction (TX, RX), so TX and RX never share a fetch/write stream
 * (no head-of-line blocking) and need no cross-direction quota.
 *
 * Register view (per queue qid, 16 32-bit slots, 4B stride; owned by the
 * parent clk-domain axil_regmap shell — this module is a pure citizen):
 *   0-1  SQ_BASE lo/hi       (RW, bus-owned via reg_q)
 *   2    SQ_TAIL             (RW, host producer)
 *   3-4  SQ_WB lo/hi         (RW, shadow address; 0 = disabled)
 *   5    SQ_HEAD             (RO, engine fetch head)
 *   6-7  CQ_BASE lo/hi       (RW, bus-owned via reg_q)
 *   8    CQ_HEAD             (RW, host consumer)
 *   9-10 CQ_WB lo/hi         (RW, shadow address; 0 = disabled)
 *   11   CQ_TAIL             (RO, engine produced tail)
 *   12   QCTL                (WO trigger via snoop_wr; op0=RESET, op1=ENABLE)
 *   13   QCTL_STAT           (RO {busy, cq_rdy, sq_rdy, mb_qid, mb_op})
 *   14   ERR                 (RO {cq_err[31:0]})
 *   15   QIRQ                (RO + W1C via snoop_wr; bit 0 per queue)
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module nkl_queue_pair #(
    parameter NQ             = 4,
    parameter MAX_LEN        = 16,      // == axi_dma_engine W (128b / 8)
    parameter RING_DEPTH     = 256,
    parameter REC_W          = 128,
    parameter FETCH_BURST    = 1,
    parameter SHADOW_WM_DIV  = 4,
    parameter IDLE_FLUSH     = 64,
    parameter SQ_FIFO_DEPTH  = 32,
    parameter DMA_ADDR_W     = 40,
    parameter DMA_LEN_W      = 11,
    parameter DMA_TAG_W      = 16,
    parameter QID_W          = (NQ <= 1) ? 1 : $clog2(NQ),
    parameter LEN_W          = (MAX_LEN <= 1) ? 1 : $clog2(MAX_LEN + 1)
) (
    input  wire clk,
    input  wire rst_n,

    // axil_regmap citizen interface (NQ * 16 rows: row = {qid, reg[3:0]})
    input  wire [NQ*16*32-1:0] reg_q,
    output wire [NQ*16-1:0]    reg_upd,
    output wire [NQ*16*32-1:0] reg_next,
    input  wire                snoop_wr_vld,
    input  wire [QID_W+3:0]    snoop_wr_row,
    input  wire [31:0]         snoop_wr_data,
    output reg  [NQ-1:0]       qirq,      // level, one bit per queue
    // sticky SQ-engine error row: bit 24 = qctl with qid >= NQ,
    // bit 25 = fetch response error, [23:0] = first offending qid. A fetch
    // error halts that queue until REINIT, and without this the host has
    // no way to see why a queue stopped fetching.
    output wire [     31:0]  sq_err_o,

    // pause: sink the SQ record stream (pop and discard, never feed the
    // mover) and stop accepting the mover's CQ records. `drained` says
    // both engines have nothing left in flight, so the host can stop
    // touching the rings (suspend, unload) or REINIT them. `sink_cnt`
    // counts the discarded SQ records so the host can account for them.
    input  wire              sink,
    output wire              drained,
    output wire [     31:0]  sink_cnt,

    // SQ record stream -> NIC mover (qid on tid)
    output wire [REC_W-1:0]  sq_rec_data,
    output wire [QID_W-1:0]  sq_rec_qid,
    output wire              sq_rec_vld,
    input  wire              sq_rec_rdy,

    // CQ record stream <- NIC mover (qid on tid)
    input  wire [REC_W-1:0]  cq_rec_data,
    input  wire [QID_W-1:0]  cq_rec_qid,
    input  wire              cq_rec_vld,
    output wire              cq_rec_rdy,

    // DMA read port (SQ fetch)
    output wire [DMA_ADDR_W-1:0] rd_req_addr,
    output wire [ DMA_LEN_W-1:0] rd_req_len,
    output wire [ DMA_TAG_W-1:0] rd_req_rtag,
    output wire                  rd_req_vld,
    input  wire                  rd_req_rdy,
    input  wire [ DMA_LEN_W-1:0] rd_rsp_offset,
    input  wire [   REC_W-1:0]   rd_rsp_data,
    input  wire [ REC_W/8-1:0]   rd_rsp_be,
    input  wire                  rd_rsp_err,
    input  wire [          2:0]  rd_rsp_cause,
    input  wire [ DMA_TAG_W-1:0] rd_rsp_rtag,
    input  wire                  rd_rsp_last,
    input  wire                  rd_rsp_vld,
    output wire                  rd_rsp_rdy,

    // DMA write port (SQ head-shadow writeback)
    output wire [DMA_ADDR_W-1:0] sqw_req_addr,
    output wire [ DMA_LEN_W-1:0] sqw_req_len,
    output wire                  sqw_req_relax,
    output wire                  sqw_req_vld,
    input  wire                  sqw_req_rdy,
    output wire [   REC_W-1:0]   sqw_dat_data,
    output wire [ REC_W/8-1:0]   sqw_dat_be,
    output wire                  sqw_dat_last,
    output wire                  sqw_dat_vld,
    input  wire                  sqw_dat_rdy,
    input  wire                  sqw_rsp_vld,
    output wire                  sqw_rsp_rdy,

    // DMA write port (CQ posted writes)
    output wire [DMA_ADDR_W-1:0] cqw_req_addr,
    output wire [ DMA_LEN_W-1:0] cqw_req_len,
    output wire                  cqw_req_relax,
    output wire                  cqw_req_vld,
    input  wire                  cqw_req_rdy,
    output wire [   REC_W-1:0]   cqw_dat_data,
    output wire [ REC_W/8-1:0]   cqw_dat_be,
    output wire                  cqw_dat_last,
    output wire                  cqw_dat_vld,
    input  wire                  cqw_dat_rdy,
    input  wire                  cqw_rsp_vld,
    output wire                  cqw_rsp_rdy
);

// ---- per-queue register views from parent axil_regmap (bus-owned) ----
wire [NQ*64-1:0] sq_base_q, sq_wb_q;
wire [NQ*32-1:0] sq_tail_q;
wire [NQ*64-1:0] cq_base_q, cq_wb_q;
wire [NQ*32-1:0] cq_head_q;

// ---- engine-owned rows ----
wire [NQ*32-1:0] sq_head_d, cq_tail_d;
wire [NQ-1:0]    sq_head_upd, cq_tail_upd;
wire [31:0]      sq_err_d;
assign sq_err_o = sq_err_d;
wire             sq_err_upd;
wire [31:0]      cq_err_d;
wire             cq_err_upd;
wire [QID_W-1:0] cq_evt_vec;
wire             cq_evt_vld;

// ---- QCTL mailbox: one command, delivered to SQ and CQ independently ----
// The engines each have a single qctl port serving NQ queues, and RESET /
// ENABLE must hit both. A host write to slot 12 stages {qid,op} here and
// raises both valids; each engine drops its own valid when it accepts.
reg              sq_qc_vld, cq_qc_vld;
reg [QID_W-1:0]  mb_qid;
reg [     3:0]   mb_op;
wire             sq_qctl_rdy, cq_qctl_rdy;
wire             qc_busy = sq_qc_vld | cq_qc_vld;

wire [QID_W-1:0] wr_qid = snoop_wr_row[4 +: QID_W];
wire [3:0]       wr_reg = snoop_wr_row[3:0];

always @(posedge clk) begin
    if (!rst_n) begin
        sq_qc_vld <= 1'b0;
        cq_qc_vld <= 1'b0;
        mb_qid    <= {QID_W{1'b0}};
        mb_op     <= 4'd0;
    end else begin
        if (sq_qc_vld && sq_qctl_rdy) sq_qc_vld <= 1'b0;
        if (cq_qc_vld && cq_qctl_rdy) cq_qc_vld <= 1'b0;

        if (snoop_wr_vld && wr_reg == 4'd12) begin
            sq_qc_vld <= 1'b1;
            cq_qc_vld <= 1'b1;
            mb_qid    <= wr_qid;
            mb_op     <= snoop_wr_data[3:0];
        end
    end
end

// ---- qirq: latch the asset's completion event as a per-queue level ----
wire cq_evt_hit = cq_evt_vld && (cq_evt_vec < NQ);
integer q;
always @(posedge clk) begin
    if (!rst_n)
        qirq <= {NQ{1'b0}};
    else begin
        for (q = 0; q < NQ; q = q + 1) begin
            if (cq_evt_hit && (cq_evt_vec == q[QID_W-1:0]))
                qirq[q] <= 1'b1;                       // set wins over ack
            else if (snoop_wr_vld && wr_reg == 4'd15 && wr_qid == q[QID_W-1:0])
                qirq[q] <= 1'b0;
        end
    end
end

// ---- axil_regmap row slice wiring (bus views out, engine rows in) ----
wire [31:0] qctl_stat_w = {23'd0, qc_busy, cq_qctl_rdy, sq_qctl_rdy,
                           mb_qid, mb_op};
genvar gq;
generate
    for (gq = 0; gq < NQ; gq = gq + 1) begin : g_reg_rows
        localparam integer RB = gq * 16;
        assign sq_base_q[gq*64 +: 32]      = reg_q[(RB + 0)*32 +: 32];
        assign sq_base_q[gq*64 + 32 +: 32] = reg_q[(RB + 1)*32 +: 32];
        assign sq_tail_q[gq*32 +: 32]      = reg_q[(RB + 2)*32 +: 32];
        assign sq_wb_q[gq*64 +: 32]        = reg_q[(RB + 3)*32 +: 32];
        assign sq_wb_q[gq*64 + 32 +: 32]   = reg_q[(RB + 4)*32 +: 32];
        assign cq_base_q[gq*64 +: 32]      = reg_q[(RB + 6)*32 +: 32];
        assign cq_base_q[gq*64 + 32 +: 32] = reg_q[(RB + 7)*32 +: 32];
        assign cq_head_q[gq*32 +: 32]      = reg_q[(RB + 8)*32 +: 32];
        assign cq_wb_q[gq*64 +: 32]        = reg_q[(RB + 9)*32 +: 32];
        assign cq_wb_q[gq*64 + 32 +: 32]   = reg_q[(RB + 10)*32 +: 32];

        // engine-owned rows: 5 (SQ_HEAD), 11 (CQ_TAIL), 13 (QCTL_STAT),
        // 14 (QERR), 15 (QIRQ)
        assign reg_upd[RB +: 16] = 16'b1110_1000_0010_0000;
        assign reg_next[(RB + 0)*32 +: 5*32] = 160'd0;
        assign reg_next[(RB + 5)*32 +: 32]   = sq_head_d[gq*32 +: 32];
        assign reg_next[(RB + 6)*32 +: 5*32] = 160'd0;
        assign reg_next[(RB + 11)*32 +: 32]  = cq_tail_d[gq*32 +: 32];
        assign reg_next[(RB + 12)*32 +: 32]  = 32'd0;
        assign reg_next[(RB + 13)*32 +: 32]  = qctl_stat_w;
        assign reg_next[(RB + 14)*32 +: 32]  = cq_err_d;
        assign reg_next[(RB + 15)*32 +: 32]  = {31'd0, qirq[gq]};
    end
endgenerate

// ---- pause plumbing ----
wire [REC_W-1:0] sq_tdata_i;
wire [QID_W-1:0] sq_tid_i;
wire             sq_tvalid_i;
wire             sq_tready_o;
wire             cq_tready_o;

assign sq_rec_data = sq_tdata_i;
assign sq_rec_qid  = sq_tid_i;
assign sq_rec_vld  = sq_tvalid_i & ~sink;
assign sq_tready_o = sink | sq_rec_rdy;
assign cq_rec_rdy  = cq_tready_o & ~sink;

reg [31:0] sink_cnt_q;
always @(posedge clk) begin
    if (!rst_n)
        sink_cnt_q <= 32'd0;
    else if (sink && sq_tvalid_i && sq_tready_o)
        sink_cnt_q <= sink_cnt_q + 32'd1;
end
assign sink_cnt = sink_cnt_q;

// SQ: every queue's fetch head has caught up with the host tail, i.e. no
// fetch is in flight and none is draining. CQ: no tail update for a while,
// i.e. nothing is left being written into the host ring.
wire [NQ-1:0] sq_caught_v;
genvar gi;
generate
    for (gi = 0; gi < NQ; gi = gi + 1) begin : g_sq_caught
        assign sq_caught_v[gi] =
            (sq_head_d[gi*32 +: 32] == sq_tail_q[gi*32 +: 32]);
    end
endgenerate

// The window is deliberately long: a tail update means the CQ engine's
// write was accepted by the DMA engine, not that it reached the host, so
// "no update for a while" is a heuristic the host confirms by observing
// `drained` stable across reads.
reg [12:0] cq_stable_q;
always @(posedge clk) begin
    if (!rst_n)
        cq_stable_q <= 13'd0;
    else if (|cq_tail_upd)
        cq_stable_q <= 13'd0;
    else if (cq_stable_q != 13'd4096)
        cq_stable_q <= cq_stable_q + 13'd1;
end

assign drained = (&sq_caught_v) & (cq_stable_q == 13'd4096);

// ---- SQ engine (host-ring fetch) with AXI DMA adapter ----
wire [63:0]        sq_rd_addr64;
wire [ LEN_W-1:0]  sq_rd_len;
wire [DMA_TAG_W-1:0] sq_rd_ctag;
wire               sq_rd_relax;
wire [63:0]        sqw_addr64;
wire [ LEN_W-1:0]  sqw_len;

pcie_sq_engine #(
    .NQ           (NQ),
    .MAX_LEN      (MAX_LEN),
    .MAX_LEN_RD   (MAX_LEN),
    .RING_DEPTH   (RING_DEPTH),
    .REC_W        (REC_W),
    .FETCH_BURST  (FETCH_BURST),
    .SHADOW_WM_DIV(SHADOW_WM_DIV),
    .IDLE_FLUSH   (IDLE_FLUSH),
    .SQ_FIFO_DEPTH(SQ_FIFO_DEPTH),
    .CTAG_W       (DMA_TAG_W)
) u_sq (
    .clk              (clk),
    .rst              (~rst_n),
    .sq_axis_tdata    (sq_tdata_i),
    .sq_axis_tid      (sq_tid_i),
    .sq_axis_tvalid   (sq_tvalid_i),
    .sq_axis_tready   (sq_tready_o),
    .sq_base_q        (sq_base_q),
    .sq_tail_q        (sq_tail_q),
    .sq_wb_q          (sq_wb_q),
    .sq_head_d        (sq_head_d),
    .sq_head_upd      (sq_head_upd),
    .err_d            (sq_err_d),
    .err_upd          (sq_err_upd),
    .qctl_vld         (sq_qc_vld),
    .qctl_rdy         (sq_qctl_rdy),
    .qctl_qid         (mb_qid),
    .qctl_op          (mb_op),
    .rd_req_addr_o    (sq_rd_addr64),
    .rd_req_len_o     (sq_rd_len),
    .rd_req_ctag_o    (sq_rd_ctag),
    .rd_req_relax_o   (sq_rd_relax),
    .rd_req_vld       (rd_req_vld),
    .rd_req_rdy       (rd_req_rdy),
    .rd_rsp_offset_i  (rd_rsp_offset[4:0]),
    .rd_rsp_data_i    (rd_rsp_data),
    .rd_rsp_be_i      (rd_rsp_be),
    .rd_rsp_err_i     (rd_rsp_err),
    .rd_rsp_cause_i   (rd_rsp_cause),
    .rd_rsp_ctag_i    (rd_rsp_rtag),
    .rd_rsp_last_i    (rd_rsp_last),
    .rd_rsp_vld       (rd_rsp_vld),
    .rd_rsp_rdy       (rd_rsp_rdy),
    .wr_req_addr_o    (sqw_addr64),
    .wr_req_len_o     (sqw_len),
    .wr_req_relax_o   (sqw_req_relax),
    .wr_req_vld       (sqw_req_vld),
    .wr_req_rdy       (sqw_req_rdy),
    .wr_dat_data_o    (sqw_dat_data),
    .wr_dat_be_o      (sqw_dat_be),
    .wr_dat_last_o    (sqw_dat_last),
    .wr_dat_vld       (sqw_dat_vld),
    .wr_dat_rdy       (sqw_dat_rdy),
    .wr_rsp_vld       (sqw_rsp_vld),
    .wr_rsp_rdy       (sqw_rsp_rdy)
);

assign rd_req_addr = sq_rd_addr64[DMA_ADDR_W-1:0];
assign rd_req_len  = {{(DMA_LEN_W-LEN_W){1'b0}}, sq_rd_len};
assign rd_req_rtag = sq_rd_ctag;

assign sqw_req_addr = sqw_addr64[DMA_ADDR_W-1:0];
assign sqw_req_len  = {{(DMA_LEN_W-LEN_W){1'b0}}, sqw_len};

// ---- CQ engine (completion-ring writer) with AXI DMA adapter ----
wire [63:0]       cqw_addr64;
wire [LEN_W-1:0]  cqw_len;

pcie_cq_engine #(
    .NQ           (NQ),
    .MAX_LEN      (MAX_LEN),
    .RING_DEPTH   (RING_DEPTH),
    .REC_W        (REC_W),
    .SHADOW_WM_DIV(SHADOW_WM_DIV),
    .IDLE_FLUSH   (IDLE_FLUSH)
) u_cq (
    .clk              (clk),
    .rst              (~rst_n),
    .cq_axis_tdata    (cq_rec_data),
    .cq_axis_tid      (cq_rec_qid),
    .cq_axis_tvalid   (cq_rec_vld),
    .cq_axis_tready   (cq_tready_o),
    .evt_vld          (cq_evt_vld),
    .evt_vec          (cq_evt_vec),
    .cq_base_q        (cq_base_q),
    .cq_head_q        (cq_head_q),
    .cq_wb_q          (cq_wb_q),
    .cq_tail_d        (cq_tail_d),
    .cq_tail_upd      (cq_tail_upd),
    .err_d            (cq_err_d),
    .err_upd          (cq_err_upd),
    .qctl_vld         (cq_qc_vld),
    .qctl_rdy         (cq_qctl_rdy),
    .qctl_qid         (mb_qid),
    .qctl_op          (mb_op),
    .wr_req_addr_o    (cqw_addr64),
    .wr_req_len_o     (cqw_len),
    .wr_req_relax_o   (cqw_req_relax),
    .wr_req_vld       (cqw_req_vld),
    .wr_req_rdy       (cqw_req_rdy),
    .wr_dat_data_o    (cqw_dat_data),
    .wr_dat_be_o      (cqw_dat_be),
    .wr_dat_last_o    (cqw_dat_last),
    .wr_dat_vld       (cqw_dat_vld),
    .wr_dat_rdy       (cqw_dat_rdy),
    .wr_rsp_vld       (cqw_rsp_vld),
    .wr_rsp_rdy       (cqw_rsp_rdy)
);

assign cqw_req_addr = cqw_addr64[DMA_ADDR_W-1:0];
assign cqw_req_len  = {{(DMA_LEN_W-LEN_W){1'b0}}, cqw_len};

endmodule

`default_nettype wire
