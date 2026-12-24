/*
 * pcie-cq-engine: multi-queue completion-ring writer.
 *
 * Upface is a single AXI-Stream channel carrying opaque completion
 * records with a queue id on tid. Downface is one pcie-dma-engine
 * posted-write port (window model, natural lanes, held bus). The engine
 * packs records into window-aligned posted writes on their ring and
 * publishes the producer tail to a host-memory shadow address, so the
 * host polls one cached location instead of scanning the ring.
 *
 * Ordering (flag-after-data): record writes and tail-shadow writes share
 * this single issue stream on one write port, and a shadow value covers
 * only records whose window writes were already accepted on the port
 * (shadow value = tail - fillcnt). Issue order is acceptance order on
 * the held bus, so the shadow can never precede the data it vouches
 * for. The two classes carry different relax requirements: record
 * writes (data) issue with relax=1 — same-slot records may pass each
 * other in the fabric, the host only reads slots the shadow vouches
 * for; tail-shadow writes (flag) issue with relax=0 so the shadow never
 * passes any earlier posted write (PCIe same-TC rule), preserving
 * shadow-visible implies covered-data-visible end to end. TC=0.
 *
 * Pointers are monotonic 32-bit counters; the ring slot is the counter's
 * low DEPTH_W bits. The host publishes its consume head through the
 * cq_head rows in the same counter domain; the engine stalls a record
 * whose queue is full (tail - head >= RING_DEPTH). Since cq_axis is a
 * single stream, a full queue stalls the whole stream (head-of-line
 * blocking is accepted in v1). No range checks are made on pointer
 * values: a wrong pointer is a driver bug.
 *
 * Records are REC_W bits (REC_B = REC_W/8 bytes, power of two, dividing
 * MAX_LEN), so a record never straddles a MAX_LEN window boundary and
 * no byte enables or reassembly exist anywhere: the packer simply caps
 * each write at the window edge (window-fit rule of the write port) and
 * at the ring wrap. Ring bases need only REC_B alignment.
 *
 * Shadow publish triggers: unpublished distance >= RING_DEPTH /
 * SHADOW_WM_DIV (watermark), or IDLE_FLUSH cycles without any accept or
 * issue activity *on that queue* (per-queue idle flush). A watermark-triggered shadow may be
 * preceded by an early partial-window flush so the published value
 * keeps up with traffic; the shadow value is always tail - fillcnt,
 * i.e. only accepted-on-the-port records are ever published. evt fires
 * when the shadow write is accepted, in the pcie-msix evt contract
 * (pulse, no backpressure), so an interrupt is never raised before the
 * records and the shadow it covers are on the wire.
 *
 * qctl is an axil-regmap write-snoop citizen event: lowering qctl_rdy
 * backpressures the bus B response, so a REINIT (op 0) returns only
 * once the queue is clean (no issue in flight); the queue's engine
 * state (tail, published tail, dirty window) is cleared at the accept
 * edge. Records for a queue with a pending qctl are stalled. Behavior
 * of records accepted but not yet written at REINIT is undefined
 * (driver responsibility: quiesce the queue first).
 *
 * Register rows follow the axil-regmap citizen convention: bus-owned
 * rows arrive as *_q views; engine-owned rows leave as *_d and *_upd.
 * cq_tail_* and the sticky err row are diagnostics; a shadow-enabled
 * host never reads them in normal operation. err is engine-owned,
 * sticky until reset, a bitmap: bit 24 = record with tid >= NQ
 * (accepted and discarded), bit 25 = qctl with qid >= NQ (ignored);
 * bits [23:0] hold the first offending qid.
 *
 * Reset is synchronous active-high; all state except the window image
 * clears. Window lanes outside a write's len are never consumed, so the
 * image needs no reset.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module pcie_cq_engine #(
    parameter NQ            = 1,
    parameter MAX_LEN       = 64,
    parameter RING_DEPTH    = 256,
    parameter REC_W         = 128,
    parameter SHADOW_WM_DIV = 4,
    parameter IDLE_FLUSH    = 64,
    parameter QID_W         = (NQ <= 1) ? 1 : $clog2(NQ),
    parameter LEN_W         = (MAX_LEN <= 1) ? 1 : $clog2(MAX_LEN + 1)
) (
    input wire clk,
    input wire rst,

    // upface: completion records, single AXI-Stream channel, qid on tid
    input  wire [REC_W-1:0] cq_axis_tdata,
    input  wire [QID_W-1:0] cq_axis_tid,
    input  wire             cq_axis_tvalid,
    output wire             cq_axis_tready,

    // completion event, pcie-msix evt contract (pulse, no backpressure)
    output reg             evt_vld,
    output reg [QID_W-1:0] evt_vec,

    // axil-regmap citizen views (bus-owned rows), per-queue flattened
    input wire [NQ*64-1:0] cq_base_q,
    input wire [NQ*32-1:0] cq_head_q,
    input wire [NQ*64-1:0] cq_wb_q,

    // engine-owned rows (diagnostics)
    output reg  [NQ*32-1:0] cq_tail_d,
    output reg  [   NQ-1:0] cq_tail_upd,
    output wire [     31:0] err_d,
    output reg              err_upd,

    // qctl write-snoop event (op 0 = REINIT); rdy backpressures the bus
    input  wire             qctl_vld,
    output wire             qctl_rdy,
    input  wire [QID_W-1:0] qctl_qid,
    input  wire [      3:0] qctl_op,

    // downface: pcie-dma-engine posted-write port (window, held bus)
    // downface: pcie-dma-engine posted-write port (packed windows and
    // tail shadows): request {addr, len}, then one natural-lane window
    // beat, last=1; the response pulse only marks RQ commit order and
    // is consumed immediately
    output reg  [         63:0] wr_req_addr_o,
    output reg  [    LEN_W-1:0] wr_req_len_o,
    output reg                  wr_req_relax_o,
    output reg                  wr_req_vld,
    input  wire                 wr_req_rdy,
    output reg  [MAX_LEN*8-1:0] wr_dat_data_o,
    output reg  [  MAX_LEN-1:0] wr_dat_be_o,
    output wire                 wr_dat_last_o,
    output reg                  wr_dat_vld,
    input  wire                 wr_dat_rdy,
    input  wire                 wr_rsp_vld,
    output wire                 wr_rsp_rdy
);

localparam REC_B   = REC_W / 8;
localparam REC_SH  = (REC_B <= 1) ? 0 : $clog2(REC_B);
localparam ML_W    = $clog2(MAX_LEN);
localparam WPPQ    = MAX_LEN / REC_B;
localparam FC_W    = $clog2(WPPQ + 1);
localparam DEPTH_W = (RING_DEPTH <= 1) ? 1 : $clog2(RING_DEPTH);
localparam WM      = (RING_DEPTH / SHADOW_WM_DIV < 1) ? 1 : RING_DEPTH / SHADOW_WM_DIV;
localparam MW      = MAX_LEN * 8;
localparam LW      = (WPPQ > 1) ? $clog2(WPPQ) : 1;

// forward declarations (strict Verilog-2001 tools reject use-before-declare)
// publish pick pipeline: candidate vectors are registered (cand_q), the
// rotating-mask pick is registered (pk_*), and the commit rechecks the
// candidate against live queue state — the single-cycle scan + operand
// mux + address arithmetic measured over 9 ns on Arria 10 (round 12
// critical cone: pub_q -> shad_cand -> sel_qid -> s_daddr -> wr_dat).
reg                   pk_vld_q;
reg                   pk_shadow_q;
reg     [  QID_W-1:0] pk_qid_q;
// window pre-capture: the commit's 1024-bit per-queue window mux
// (pk_qid_q -> win_q -> wr_dat_data_o) measured ~6.5 ns on Arria 10
// (r24 wall). The picked data queue's window is captured one cycle
// after the pick loads; accepts to that queue are blocked from the
// pick-load cycle on (a_sel) so the capture cannot go stale. Shadow
// issues read no window and skip the capture.
reg     [     MW-1:0] win_hold_q;
reg                   win_ok_q;
// operand capture: one cycle after the pick, in parallel with the
// window pre-capture, for BOTH classes. The commit then reads only
// registers — the pk_qid_q-indexed mux/sub/shift cone and the live
// s_shad/s_data enable cone into wr_dat_data_o measured ~6.5 ns on
// Arria 10 (r29 wall). The live candidate check is sampled into
// pk_live_q at the same edge; a queue reinit arriving mid-pend is
// caught by re_hit_q (same coverage window as the old live recheck).
// Shadow values captured early are conservative-safe: accepts during a
// shadow pend only grow tail/fill together, so publishing the captured
// (older) shadow can never pass unwritten records.
reg     [       63:0] op_daddr_q;
reg     [       63:0] op_saddr_q;
reg     [       31:0] op_sval_q;
reg     [  LEN_W-1:0] op_len_q;
reg     [MAX_LEN-1:0] op_be_q;
reg                   pk_live_q;
reg                   re_hit_q;

// per-queue state
reg     [  NQ*32-1:0] tail_q;  // next record slot, monotonic
reg     [  NQ*32-1:0] pub_q;  // published (shadowed) tail
reg     [NQ*FC_W-1:0] fill_q;  // records in the dirty packing window
reg     [     NQ-1:0] busy_q;  // window/shadow held on the write port
reg     [     NQ-1:0] ffull_q;  // dirty window hit the window edge
reg     [     NQ-1:0] fwrap_q;  // dirty window hit the ring wrap
reg     [  NQ*MW-1:0] win_q;  // packing window image (not reset)

// shared state
reg     [       31:0] err_hold_q;
// per-queue idle timers: cycles since that queue's own last accept or
// issue activity. A shared timer would let one busy queue suppress every
// other queue's idle flush, leaving their tail shadows unpublished until
// the watermark (measured: 4 busy queues starved a quiet queue's shadow
// for the whole watermark distance).
reg     [  NQ*32-1:0] idle_q;
reg     [  QID_W-1:0] rr_q;
reg     [  QID_W-1:0] cur_qid_q;
reg                   cur_shadow_q;
reg     [       31:0] shadow_val_q;

integer               i;

// ---------------------------------------------------------------------------
// upface accept
// ---------------------------------------------------------------------------

// Port skid + decide stage: the port handshake waits only for skid
// space; the accept checks gate the skid pop one cycle later on
// registered fields, and the window write runs one cycle after the pop
// from pure registers. The old single-cycle cone (cpl_vld / config
// rows / tail_q -> accept -> win_q enable) measured ~6 ns on Arria 10
// (r30 wall).
reg                   in_vld_q;
reg     [  QID_W-1:0] in_qid_q;
reg     [  REC_W-1:0] in_data_q;
// accept register stage: the wide data/operand side of an accept
// moves reg->reg unconditionally (don't-care until valid), so only the
// 1-bit acc_vld_q carries the accept-check cone — the live cone on the
// 130-bit d_data_q enable measured ~6 ns on Arria 10 (r40 wall)
reg                   acc_vld_q;
reg     [  QID_W-1:0] acc_qid_q;
reg     [     LW-1:0] acc_lane_q;
reg     [  REC_W-1:0] acc_data_q;
reg                   d_vld_q;
reg     [  QID_W-1:0] d_qid_q;
reg     [     LW-1:0] d_lane_q;
reg     [  REC_W-1:0] d_data_q;

// registered config rows: cq_base_q/cq_head_q are regmap-sourced
// inputs; the one-cycle view is conservative for the full check and
// config writes are software-paced
reg     [  NQ*64-1:0] base_r;
reg     [  NQ*32-1:0] head_r;
always @(posedge clk) begin
    base_r <= cq_base_q;
    head_r <= cq_head_q;
end

wire in_ok = (in_qid_q < NQ);
wire [31:0] i_tail = tail_q[in_qid_q*32+:32];
// shadow copies of the qid-indexed rows, tracked live: the two 32-bit
// table muxes plus the occupancy arithmetic fed the pop decision in
// one cone (r88 wall: in_qid_q -> i_full_q). tail_q advances only via
// this skid's own accepts — counted by i_afor/i_dfor while the shadow
// catches up — and head_r only shrinks the count, so the one-cycle
// shadow can never overstate the free space. The pop waits two settle
// cycles after a push (in_set_q) so both the shadow and the i_full_q
// recompute are post-push.
reg [31:0] i_tail_m;
reg [31:0] i_head_m;
reg [1:0] in_set_q = 2'b00;
wire [31:0] i_head = head_r[in_qid_q*32+:32];
// ring slots in use = windowed records + the decide-stage record (if
// same queue) + this skid record; the pop blocks early enough that the
// pipeline can never overrun the host ring
wire i_dfor = d_vld_q && (d_qid_q == in_qid_q);
wire i_afor = acc_vld_q && (acc_qid_q == in_qid_q);
wire [31:0]      i_used = (i_tail_m - i_head_m) + {{31{1'b0}}, i_dfor} +
    {{31{1'b0}}, i_afor} + 32'd1;
// registered one cycle ahead: the 32-bit occupancy arithmetic fed
// the skid-pop enable directly (r85 wall). Staleness is exact here:
// internal transfers (skid->accept->decide->window, tail advance)
// only relabel a record inside i_used, so the sum changes solely at
// a skid push (+1, one cycle before the pop decision can use it) or
// a host publish (head advance, the safe direction). The stale check
// therefore lets the ring reach exactly RING_DEPTH — the defined
// full state — and never beyond: a pop leaves the skid empty for a
// cycle, so the next evaluation observes the post-pop sum before any
// further pop can be decided.
reg i_full_q = 1'b0;
wire i_full = i_used >= RING_DEPTH;
wire i_qctl = qctl_vld && (qctl_qid == in_qid_q);
// a picked data queue must not accept into its window while the pick
// is pending: the window pre-capture runs during that time, and the
// commit latches the captured image
wire i_sel = pk_vld_q && !pk_shadow_q && (pk_qid_q == in_qid_q);

// a full or wrapped window must be issued before the queue accepts
// again; busy alone is too late (it sets at the select edge)
wire             i_blocked = in_ok && (i_full_q || busy_q[in_qid_q] ||
    ffull_q[in_qid_q] || fwrap_q[in_qid_q] ||
    i_qctl || i_sel);

wire in_pop = in_vld_q && in_set_q[1] && !i_blocked;
// no same-cycle refill: tready is the skid-vacancy register only, so
// neither cpl_vld nor the accept checks touch the data-load enable
// (r34 wall). One bubble per record is affordable: completion records
// arrive at most once per frame, far below every-cycle.
assign cq_axis_tready = !in_vld_q;
wire               in_push = cq_axis_tvalid && cq_axis_tready;

wire               accept = in_pop && in_ok;
wire               accept_oor = in_pop && !in_ok;

wire [DEPTH_W-1:0] i_slot = i_tail[DEPTH_W-1:0];
wire [     LW-1:0] i_lane;

generate
    if (WPPQ > 1) begin : g_lane
        // ring bases are REC_B-aligned (contract), so the window lane is the
        // short base-lane field plus the slot; no 64-bit add in this cone
        assign i_lane = base_r[in_qid_q*64+ML_W-1-:LW] + i_slot[LW-1:0];
    end else begin : g_lane1
        assign i_lane = {LW{1'b0}};
    end
endgenerate

// ---------------------------------------------------------------------------
// issue candidates, RR over the union; within a queue prefer a watermark
// shadow (timely publish), then data, then an idle shadow
// ---------------------------------------------------------------------------

reg  [  NQ-1:0] data_cand;
reg  [  NQ-1:0] shad_cand;
reg  [  NQ-1:0] wm_cand;
reg  [    31:0] c_tail;
reg  [    31:0] c_pub;
reg  [FC_W-1:0] c_fill;

reg  [  NQ-1:0] idle_exp;

always @* begin
    for (i = 0; i < NQ; i = i + 1) begin
        c_tail = tail_q[i*32+:32];
        c_pub = pub_q[i*32+:32];
        c_fill = fill_q[i*FC_W+:FC_W];
        idle_exp[i] = (idle_q[i*32+:32] >= IDLE_FLUSH);
        wm_cand[i] = ((c_tail - c_pub) >= WM);
        data_cand[i] = (c_fill != 0) && !busy_q[i] &&
            (ffull_q[i] || fwrap_q[i] || idle_exp[i] || wm_cand[i]);
        shad_cand[i] = !busy_q[i] && ((c_tail - c_fill) != c_pub) && (wm_cand[i] || idle_exp[i]);
    end
end

// stage 1: candidate snapshot
reg     [   NQ-1:0] data_cand_q;
reg     [   NQ-1:0] shad_cand_q;
reg     [   NQ-1:0] wm_cand_q;

// stage 2: rotating-mask first-one pick (base rr_q) over the snapshot
wire    [   NQ-1:0] pk_cand = data_cand_q | shad_cand_q;
wire    [   NQ-1:0] pk_base = {NQ{1'b1}} << rr_q;
wire    [   NQ-1:0] pk_vec = |(pk_cand & pk_base) ? (pk_cand & pk_base) : pk_cand;

integer             k;
reg     [QID_W-1:0] pk_idx;
reg                 pk_found;
reg                 pk_shadow_c;

always @* begin
    pk_idx      = {QID_W{1'b0}};
    pk_found    = 1'b0;
    pk_shadow_c = 1'b0;
    for (k = 0; k < NQ; k = k + 1)
        if (!pk_found && pk_vec[k]) begin
        pk_found    = 1'b1;
        pk_idx      = k[QID_W-1:0];
        pk_shadow_c = shad_cand_q[k] && (wm_cand_q[k] || !data_cand_q[k]);
    end
end

// ---------------------------------------------------------------------------
// qctl snoop event (op 0 = REINIT); held until no issue is in flight
// ---------------------------------------------------------------------------

wire qctl_ok = (qctl_qid < NQ);
assign qctl_rdy = qctl_ok ? !(busy_q[qctl_qid] || wr_req_vld || wr_dat_vld) : 1'b1;
wire reinit = qctl_vld && qctl_rdy && qctl_ok && (qctl_op == 4'd0);
wire qctl_oor = qctl_vld && qctl_rdy && !qctl_ok;

// ---------------------------------------------------------------------------
// engine-owned diagnostic rows
// ---------------------------------------------------------------------------

assign err_d = err_hold_q;

always @* begin
    cq_tail_d   = tail_q;
    cq_tail_upd = {NQ{1'b0}};
    // the accept event is reported one cycle later from the acc stage
    // (registers), keeping the accept-check cone off the readback rows
    // (r41 wall); the value matches the decide-stage tail update
    if (acc_vld_q) begin
        cq_tail_d[acc_qid_q*32+:32] = tail_q[acc_qid_q*32+:32] + 32'd1;
        cq_tail_upd[acc_qid_q]      = 1'b1;
    end
    if (reinit) begin
        cq_tail_d[qctl_qid*32+:32] = 32'd0;
        cq_tail_upd[qctl_qid]      = 1'b1;
    end
end

// ---------------------------------------------------------------------------
// commit: recheck the picked candidate against live queue state (a reinit
// may have cleared it between snapshot and commit), then read operands
// ---------------------------------------------------------------------------

// operand snapshot stage: the queue-state indexed muxes land in sm_*
// registers under the same guard as before, and the subtract/compare
// commit arithmetic reads ONLY those registers one cycle later. The
// single-cycle pk_qid_q -> mux -> subtract -> compare -> pk_live_q cone
// measured ~4.7 ns on Arria 10 (r100 wall). Staleness is safe: the
// guard rejects in-flight accepts/decides for the picked queue, and any
// later accept's queue-state update lands at or after the issue edge,
// so the snapshot is consistent at commit.
reg [31:0] sm_tail_q;
reg [31:0] sm_pub_q;
reg [FC_W-1:0] sm_fill_q;
reg [63:0] sm_base_q;
reg [63:0] sm_wb_q;
reg sm_busy_q;
reg sm_ffull_q;
reg sm_fwrap_q;
reg sm_ok_q = 1'b0;

wire [31:0] s_tail = sm_tail_q;
wire [31:0] s_pub = sm_pub_q;
wire [FC_W-1:0] s_fill = sm_fill_q;
wire s_wm = ((s_tail - s_pub) >= WM);
wire s_idle = idle_exp[pk_qid_q];
wire s_data = (s_fill != 0) && !sm_busy_q && (sm_ffull_q || sm_fwrap_q || s_idle || s_wm);
wire s_shad = !sm_busy_q && ((s_tail - s_fill) != s_pub) && (s_wm || s_idle);
wire pk_live = pk_shadow_q ? s_shad : s_data;
wire pk_commit = pk_vld_q && win_ok_q && !wr_req_vld && !wr_dat_vld;
wire pk_issue = pk_commit && pk_live_q && !re_hit_q;

wire [DEPTH_W-1:0] s_first = s_tail[DEPTH_W-1:0] - s_fill;
wire [63:0] s_daddr = sm_base_q + ({{(64 - DEPTH_W) {1'b0}}, s_first} << REC_SH);
wire [31:0] s_sval = s_tail - s_fill;
wire [63:0] s_saddr = sm_wb_q;

wire issue_fire = wr_req_vld && wr_req_rdy;
wire dat_fire = wr_dat_vld && wr_dat_rdy;
// activity per queue: its own accepted record, its own accept/d stages,
// or a write issued for it (the issue stage works on pk_qid_q)
reg  [  NQ-1:0] act_q;
always @* begin
    for (i = 0; i < NQ; i = i + 1) begin
        act_q[i] = (cq_axis_tvalid && cq_axis_tready && (cq_axis_tid == i[QID_W-1:0]))
                || (acc_vld_q && (acc_qid_q == i[QID_W-1:0]))
                || (d_vld_q && (d_qid_q == i[QID_W-1:0]))
                || ((issue_fire || dat_fire) && (pk_qid_q == i[QID_W-1:0]));
    end
end

// every write is a single-beat request; the response pulse only
// carries commit ordering, which this engine does not need. relax is
// split by class at issue: records (data) relax=1, tail shadows (flag)
// relax=0 — a shadow never passes an earlier posted write, so a shadow
// the host observes vouches for covered records end to end
assign wr_dat_last_o = 1'b1;
assign wr_rsp_rdy    = 1'b1;

// ---------------------------------------------------------------------------
// sequential state, one always block per domain. Each register has exactly
// one writing block, so its writer is visible from the block header alone
// and no assignment order is hidden across blocks:
//
//   candidate/pick    data_cand_q, shad_cand_q, wm_cand_q
//   commit pipeline   pk_vld_q, pk_shadow_q, pk_qid_q, win_ok_q, sm_ok_q,
//                     pk_live_q, re_hit_q, win_hold_q, sm_*, op_*
//   upface skid       in_vld_q, in_qid_q, in_data_q, in_set_q,
//                     i_tail_m, i_head_m, i_full_q
//   accept/decide     acc_*, d_*, win_q
//   ring occupancy    tail_q, fill_q, ffull_q, fwrap_q
//   write port        wr_req_*, wr_dat_*, cur_qid_q, cur_shadow_q,
//                     shadow_val_q, busy_q, rr_q, pub_q, evt_vld, evt_vec
//   sticky error      err_hold_q, err_upd
//   idle timers       idle_q (per queue)
//
// Within a block, several events may address the same per-queue table
// entry; each pair is exclusive by construction, and the exclusions are
// local to the block:
//   - an accept is blocked while its queue is busy on the write port, is
//     picked (i_sel), or has a pending qctl, and qctl_rdy holds a REINIT
//     while the port is busy — so the accept/decide writes and the
//     dat_fire commit of tail_q/fill_q/ffull_q/fwrap_q never hit the same
//     queue in one cycle.
//   - the write port has a single outstanding write, so issue_fire,
//     dat_fire, and pk_issue are serialized by wr_req_vld/wr_dat_vld;
//     pk_issue itself requires the port idle.
//   - the pick pipeline is a two-stage shift: the operand snapshot runs
//     only while the pick is pending and no commit has landed, and the
//     commit consumes the snapshot one cycle later, so the sm_* capture
//     and the op_* commit never overlap.
// ---------------------------------------------------------------------------

// ---- candidate snapshot: the registered fetchable vectors the pick
// ---- scans. Pure copies of the combinational candidate evaluation.

always @(posedge clk) begin
    if (rst) begin
        data_cand_q <= {NQ{1'b0}};
        shad_cand_q <= {NQ{1'b0}};
        wm_cand_q   <= {NQ{1'b0}};
    end else begin
        data_cand_q <= data_cand;
        shad_cand_q <= shad_cand;
        wm_cand_q   <= wm_cand;
    end
end

// ---- pick + commit pipeline: rotate-mask pick, then (for the picked
// ---- queue only) an operand snapshot and a commit that reads only
// ---- registers. win_hold_q pre-captures the picked queue's window;
// ---- accepts to that queue are blocked from the pick-load cycle on
// ---- (i_sel) so the capture cannot go stale.

always @(posedge clk) begin
    if (rst) begin
        pk_vld_q    <= 1'b0;
        pk_shadow_q <= 1'b0;
        pk_qid_q    <= {QID_W{1'b0}};
        win_ok_q    <= 1'b0;
        sm_ok_q     <= 1'b0;
        pk_live_q   <= 1'b0;
        re_hit_q    <= 1'b0;
    end else
    if (!pk_vld_q || pk_commit) begin
        // pick load: a fresh pick, or the one that just committed
        pk_vld_q    <= pk_found;
        pk_qid_q    <= pk_idx;
        pk_shadow_q <= pk_shadow_c;
        win_ok_q    <= 1'b0;
        sm_ok_q     <= 1'b0;
        re_hit_q    <= 1'b0;
    end else begin
        // a reinit of the picked queue between pick and commit kills the
        // commit (same coverage window as the old live recheck)
        if (reinit && (qctl_qid == pk_qid_q)) re_hit_q <= 1'b1;
        if (!sm_ok_q && !win_ok_q && !d_vld_q && !(acc_vld_q && acc_qid_q == pk_qid_q)) begin
            // stage 1: indexed operand snapshot (mux cone only)
            win_hold_q <= win_q[pk_qid_q*MW+:MW];
            sm_tail_q  <= tail_q[pk_qid_q*32+:32];
            sm_pub_q   <= pub_q[pk_qid_q*32+:32];
            sm_fill_q  <= fill_q[pk_qid_q*FC_W+:FC_W];
            sm_base_q  <= cq_base_q[pk_qid_q*64+:64];
            sm_wb_q    <= cq_wb_q[pk_qid_q*64+:64];
            sm_busy_q  <= busy_q[pk_qid_q];
            sm_ffull_q <= ffull_q[pk_qid_q];
            sm_fwrap_q <= fwrap_q[pk_qid_q];
            sm_ok_q    <= 1'b1;
        end else
        if (sm_ok_q) begin
            // stage 2: commit arithmetic from registered operands
            sm_ok_q <= 1'b0;
            win_ok_q <= 1'b1;
            pk_live_q <= pk_live;
            op_sval_q <= s_sval;
            op_saddr_q <= s_saddr;
            op_daddr_q <= s_daddr;
            op_len_q <= {1'b0, s_fill} << REC_SH;
            op_be_q    <= pk_shadow_q
                ? (({{(MAX_LEN-4){1'b0}}, 4'hF}) << s_saddr[ML_W-1:0])
                : (({MAX_LEN{1'b1}} >>
                (MAX_LEN - ({1'b0, s_fill} << REC_SH)))
            << s_daddr[ML_W-1:0]);
        end
    end
end

// ---- upface skid: the port handshake waits only for skid space
// ---- (tready = !in_vld_q, see above), and the pop waits two settle
// ---- cycles so the shadowed occupancy rows are post-push.

always @(posedge clk) begin
    if (rst) begin
        in_vld_q <= 1'b0;
        in_set_q <= 2'b00;
        i_full_q <= 1'b0;
    end else begin
        i_full_q <= i_full;
        if (in_push) begin
            in_set_q  <= 2'b00;
            in_vld_q  <= 1'b1;
            in_qid_q  <= cq_axis_tid;
            in_data_q <= cq_axis_tdata;
        end else
        if (in_pop) begin
            in_vld_q <= 1'b0;
        end else
        if (in_vld_q && in_set_q != 2'b11) begin
            in_set_q <= {in_set_q[0], 1'b1};
        end
    end
end

// ---- shadow copies of the qid-indexed occupancy rows, tracked live
// ---- (they feed the pop decision one cycle later; see the comment on
// ---- i_tail_m/i_head_m above). No reset value: they hold through reset
// ---- and the first pop after reset cannot use them — in_set_q clears
// ---- on reset and on every push, and a pop needs in_set_q[1].

always @(posedge clk) begin
    if (!rst) begin
        i_tail_m <= i_tail;
        i_head_m <= i_head;
    end
end

// ---- accept stage: data/operands sample the skid unconditionally, so
// ---- only the 1-bit acc_vld_q carries the accept-check cone

always @(posedge clk) begin
    if (rst) begin
        acc_vld_q <= 1'b0;
    end else begin
        acc_vld_q  <= accept;
        acc_qid_q  <= in_qid_q;
        acc_lane_q <= i_lane;
        acc_data_q <= in_data_q;
    end
end

// ---- decide stage: an accepted record drains into the packing window
// ---- one cycle after the accept, from pure registers

always @(posedge clk) begin
    if (rst) begin
        d_vld_q <= 1'b0;
    end else begin
        d_vld_q <= acc_vld_q;
        if (acc_vld_q) begin
            d_qid_q  <= acc_qid_q;
            d_lane_q <= acc_lane_q;
            d_data_q <= acc_data_q;
        end
        if (d_vld_q) win_q[d_qid_q*MW+d_lane_q*REC_W+:REC_W] <= d_data_q;
    end
end

// ---- ring occupancy: tail, dirty-window fill, and the two "window
// ---- must be issued" flags. The accept advances tail/fill; the
// ---- dat_fire data commit clears the window state; REINIT clears the
// ---- queue. They never address the same queue in one cycle (see the
// ---- block header).

always @(posedge clk) begin
    if (rst) begin
        tail_q  <= {NQ * 32{1'b0}};
        fill_q  <= {NQ * FC_W{1'b0}};
        ffull_q <= {NQ{1'b0}};
        fwrap_q <= {NQ{1'b0}};
    end else begin
        if (acc_vld_q) begin
            tail_q[acc_qid_q*32+:32]     <= tail_q[acc_qid_q*32+:32] + 32'd1;
            fill_q[acc_qid_q*FC_W+:FC_W] <= fill_q[acc_qid_q*FC_W+:FC_W] + 1'b1;
            if (acc_lane_q == WPPQ - 1) ffull_q[acc_qid_q] <= 1'b1;
            if (tail_q[acc_qid_q*32+:DEPTH_W] == RING_DEPTH - 1) fwrap_q[acc_qid_q] <= 1'b1;
        end
        // a data write that left the engine publishes the window: its
        // records are on the wire, so the dirty state resets to empty
        if (dat_fire && !cur_shadow_q) begin
            fill_q[cur_qid_q*FC_W+:FC_W] <= {FC_W{1'b0}};
            ffull_q[cur_qid_q]           <= 1'b0;
            fwrap_q[cur_qid_q]           <= 1'b0;
        end
        // REINIT is written last, so it wins over any same-cycle accept
        if (reinit) begin
            tail_q[qctl_qid*32+:32]     <= 32'd0;
            fill_q[qctl_qid*FC_W+:FC_W] <= {FC_W{1'b0}};
            ffull_q[qctl_qid]           <= 1'b0;
            fwrap_q[qctl_qid]           <= 1'b0;
        end
    end
end

// ---- write port: one outstanding write; request {addr, len} first,
// ---- then one window beat. The queue bookkeeping happens when the
// ---- payload is staged in the engine (the beat closes the TLP, so
// ---- commit order follows issue order). A shadow commit publishes the
// ---- captured tail - fill and fires the evt pulse; relax is split by
// ---- class here: data relax=1, shadow relax=0.

always @(posedge clk) begin
    if (rst) begin
        wr_req_addr_o  <= 64'd0;
        wr_req_len_o   <= {LEN_W{1'b0}};
        wr_req_relax_o <= 1'b0;
        wr_req_vld     <= 1'b0;
        wr_dat_data_o  <= {MW{1'b0}};
        wr_dat_be_o    <= {MAX_LEN{1'b0}};
        wr_dat_vld     <= 1'b0;
        cur_qid_q      <= {QID_W{1'b0}};
        cur_shadow_q   <= 1'b0;
        shadow_val_q   <= 32'd0;
        busy_q         <= {NQ{1'b0}};
        rr_q           <= {QID_W{1'b0}};
        pub_q          <= {NQ * 32{1'b0}};
        evt_vld        <= 1'b0;
        evt_vec        <= {QID_W{1'b0}};
    end else begin
        evt_vld <= 1'b0;
        if (issue_fire) begin
            wr_req_vld <= 1'b0;
            wr_dat_vld <= 1'b1;
        end
        if (dat_fire) begin
            wr_dat_vld        <= 1'b0;
            busy_q[cur_qid_q] <= 1'b0;
            if (NQ > 1) rr_q <= (cur_qid_q == NQ - 1) ? {QID_W{1'b0}} : cur_qid_q + 1'b1;
            if (cur_shadow_q) begin
                pub_q[cur_qid_q*32+:32] <= shadow_val_q;
                evt_vld                 <= 1'b1;
                evt_vec                 <= cur_qid_q;
            end
        end
        if (pk_issue) begin
            cur_qid_q        <= pk_qid_q;
            cur_shadow_q     <= pk_shadow_q;
            busy_q[pk_qid_q] <= 1'b1;
            wr_req_vld       <= 1'b1;
            wr_req_len_o     <= pk_shadow_q ? LEN_W'(4) : op_len_q;
            wr_req_relax_o   <= ~pk_shadow_q;
            if (pk_shadow_q) begin
                shadow_val_q <= op_sval_q;
                wr_req_addr_o <= op_saddr_q;
                wr_dat_data_o <= ({{(MW-32){1'b0}}, op_sval_q}
                << {op_saddr_q[ML_W-1:0], 3'b000});
            end else begin
                wr_req_addr_o <= op_daddr_q;
                wr_dat_data_o <= win_hold_q;
            end
            wr_dat_be_o <= op_be_q;
        end
        if (reinit) pub_q[qctl_qid*32+:32] <= 32'd0;
    end
end

// ---- sticky error row: bit 24 = record with tid >= NQ (accepted and
// ---- discarded), bit 25 = qctl with qid >= NQ (ignored); bits [23:0]
// ---- keep the first offending qid. First cause wins the qid field.

always @(posedge clk) begin
    if (rst) begin
        err_hold_q <= 32'd0;
        err_upd    <= 1'b0;
    end else begin
        err_upd <= 1'b0;
        if (accept_oor || qctl_oor) begin
            err_upd <= 1'b1;
            if (err_hold_q[31:24] == 8'd0)
                err_hold_q <= accept_oor
                ? ((32'd1 << 24) | in_qid_q)
                : ((32'd2 << 24) | qctl_qid);
            else err_hold_q <= err_hold_q | (accept_oor ? (32'd1 << 24) : (32'd2 << 24));
        end
    end
end

// ---- idle timers: a queue's own accept or issue activity resets its timer

integer iq;
always @(posedge clk) begin
    if (rst) idle_q <= {(NQ*32){1'b0}};
    else begin
        for (iq = 0; iq < NQ; iq = iq + 1) begin
            if (act_q[iq]) idle_q[iq*32+:32] <= 32'd0;
            else if (!idle_exp[iq]) idle_q[iq*32+:32] <= idle_q[iq*32+:32] + 32'd1;
        end
    end
end

`ifndef SYNTHESIS
initial begin
    if (REC_B < 4 || (REC_B & (REC_B - 1)) != 0)
        $fatal(1, "%m: REC_W/8 must be a power of two of at least 4");
    if (MAX_LEN < REC_B || (MAX_LEN & (MAX_LEN - 1)) != 0)
        $fatal(1, "%m: MAX_LEN must be a power of two of at least REC_W/8");
    if (MAX_LEN % REC_B != 0) $fatal(1, "%m: MAX_LEN must be a multiple of REC_W/8");
    if (RING_DEPTH < 2 || (RING_DEPTH & (RING_DEPTH - 1)) != 0)
        $fatal(1, "%m: RING_DEPTH must be a power of two of at least 2");
end
`endif

endmodule

`resetall
