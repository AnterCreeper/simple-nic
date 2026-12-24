/*
 * pcie-sq-engine: multi-queue submission-ring fetch engine.
 *
 * The upface is a single AXI-Stream source channel carrying opaque
 * submission records with a queue id on tid; the downface is one
 * pcie-dma-engine non-posted read port (window model, natural lanes)
 * plus one posted-write port used only for head-shadow writebacks.
 * The engine watches the host's producer tail (sq_tail rows), fetches
 * records from the host ring with burst MRds, delivers them on the
 * stream, and publishes its fetch head to a host-memory shadow address
 * so the host polls one cache-coherent location instead of reading the
 * BAR. Record contents are entirely opaque; ring addresses, record
 * layout, and register addresses belong to the product's ABI.
 *
 * The completion-direction sibling is pcie-cq-engine. The two are
 * independent assets; there is no coupling between them.
 *
 * Fetch: at most one logical read is in flight per queue with relax=0,
 * so its responses arrive in address order even when the DMA splits at
 * MRRS; across queues the engine tolerates arbitrary completion
 * interleave (completion identity rides ctag = qid). A burst covers
 * min(FETCH_BURST, available, ring-wrap room, 4KB-page room,
 * window room) records and is issued only when the record FIFO has
 * that much free space (occupied + reserved accounting), so the
 * response stream is never backpressured mid-fetch: rd_rsp_rdy drops
 * only while a beat is being sliced into records, one record per
 * cycle.
 *
 * Window-padded fetch: the DMA read side takes window-aligned
 * requests only, so each fetch rounds its address down to the
 * MAX_LEN window and extends the length to the window end (clamped
 * at the ring end and the 4KB page end). The head/tail slack reads
 * stale ring bytes and is discarded by the drain: the start lane
 * comes from the unaligned head read pointer, and the record count
 * is capped by the fetch's real record count. ABI consequence: ring
 * bases must be MAX_LEN-aligned (so the head slack stays inside the
 * ring).
 *
 * Fetch and publish arbitration are three-stage pipelines with the
 * same shape: per-queue candidate evaluation in parallel (registered
 * candidate vectors), a rotating-mask first-one pick, and a commit
 * stage that computes the winner's burst/shadow payload against live
 * state and issues the request. The per-queue tail-head/base+offset/
 * clamp arithmetic is never chained across queues; the earlier
 * single-cycle RR scans chained eight such links and could not close
 * 250 MHz on Arria 10. Candidate vectors are one cycle stale, so the
 * commit stages recheck the winner against live state and drop it if
 * the queue was halted, reinitialised, or re-fetched in the meantime.
 * The pipelines add one issue-latency cycle, which the credit-based
 * flow control absorbs.
 *
 * Response slicing needs no reassembly storage: records are REC_W bits
 * (REC_B = REC_W/8 bytes, a power of two dividing MAX_LEN), so a record
 * never straddles a window boundary, and beats arrive window-anchored
 * in address order. Each beat is sliced lane by lane; popcount(be)
 * bounds the valid lanes (completions return full dwords and fetches
 * are whole records, and an RC splits a completion only at RCB
 * boundaries, so every beat covers a whole number of records).
 *
 * Head shadow: the published head advances only when a fetch's last
 * beat has been absorbed into the record FIFO, so a slot the shadow
 * reports as consumed is safe for the host to rewrite. Triggers are the
 * watermark (unpublished >= RING_DEPTH / SHADOW_WM_DIV) and IDLE_FLUSH
 * cycles of inactivity. No flag-after-data hazard exists on this side:
 * the shadow vouches only for data already inside the device.
 *
 * Fetch errors are catastrophic: a failing completion (err beat) halts
 * the queue (sticky err bit 25), the partial fetch is discarded by
 * never advancing the head, and the queue stays halted until a qctl
 * REINIT. Treat it as a device-reset-level event, matching the
 * dma-engine watchdog philosophy.
 *
 * qctl is an axil-regmap write-snoop citizen event: qctl_rdy low
 * backpressures the bus B response, so a REINIT (op 0) returns only
 * once the queue has no fetch in flight, selected, or draining. Queues
 * come up disarmed after reset and REINIT disarms, so a stale tail row
 * can never be interpreted against a cleared head; the driver programs
 * the ring rows and then ARMs (op 1). Records of the queue already in
 * the record FIFO survive REINIT; quiescing the consumer is the
 * driver's responsibility.
 *
 * Register rows follow the axil-regmap citizen convention: bus-owned
 * rows arrive as *_q views; engine-owned rows leave as *_d and *_upd.
 * sq_tail is polled combinationally (tail != head is visible every
 * cycle), so no doorbell snoop is needed. sq_head and the sticky err
 * row are diagnostics. err bitmap: bit 24 = qctl with qid >= NQ,
 * bit 25 = fetch error; bits [23:0] hold the first offending qid.
 *
 * The record FIFO is a consumer-supplied fixed-name stream-sync-fifo
 * seam (pcie_sq_rec_fifo), depth SQ_FIFO_DEPTH >= FETCH_BURST records,
 * width QID_W + REC_W.
 *
 * Reset is synchronous active-high; all state clears.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module pcie_sq_engine #(
    parameter NQ            = 1,
    parameter MAX_LEN       = 64,
    // read (fetch) record window; may be narrower than the write bus
    // window when the dma engine runs split rd/wr windows
    parameter MAX_LEN_RD    = MAX_LEN,
    parameter RING_DEPTH    = 256,
    parameter REC_W         = 128,
    parameter FETCH_BURST   = 4,
    parameter SHADOW_WM_DIV = 4,
    parameter IDLE_FLUSH    = 64,
    parameter SQ_FIFO_DEPTH = 32,
    parameter CTAG_W        = 8,
    parameter QID_W         = (NQ <= 1) ? 1 : $clog2(NQ),
    parameter LEN_W         = (MAX_LEN_RD <= 1) ? 1 : $clog2(MAX_LEN_RD + 1),
    parameter OFF_W         = (2 * MAX_LEN_RD <= 1) ? 1 : $clog2(2 * MAX_LEN_RD)
) (
    input wire clk,
    input wire rst,

    // upface: submission records, single AXI-Stream source, qid on tid
    output wire [REC_W-1:0] sq_axis_tdata,
    output wire [QID_W-1:0] sq_axis_tid,
    output wire             sq_axis_tvalid,
    input  wire             sq_axis_tready,

    // axil-regmap citizen views (bus-owned rows), per-queue flattened
    input wire [NQ*64-1:0] sq_base_q,
    input wire [NQ*32-1:0] sq_tail_q,
    input wire [NQ*64-1:0] sq_wb_q,

    // engine-owned rows (diagnostics)
    output reg  [NQ*32-1:0] sq_head_d,
    output reg  [   NQ-1:0] sq_head_upd,
    output wire [     31:0] err_d,
    output reg              err_upd,

    // qctl write-snoop event (op 0 = REINIT); rdy backpressures the bus
    input  wire             qctl_vld,
    output wire             qctl_rdy,
    input  wire [QID_W-1:0] qctl_qid,
    input  wire [      3:0] qctl_op,

    // downface: pcie-dma-engine read port (window model, held request)
    output reg  [            63:0] rd_req_addr_o,
    output reg  [       LEN_W-1:0] rd_req_len_o,
    output reg  [      CTAG_W-1:0] rd_req_ctag_o,
    output wire                    rd_req_relax_o,
    output reg                     rd_req_vld,
    input  wire                    rd_req_rdy,
    input  wire [       OFF_W-1:0] rd_rsp_offset_i,
    input  wire [MAX_LEN_RD*8-1:0] rd_rsp_data_i,
    input  wire [  MAX_LEN_RD-1:0] rd_rsp_be_i,
    input  wire                    rd_rsp_err_i,
    input  wire [             2:0] rd_rsp_cause_i,
    input  wire [      CTAG_W-1:0] rd_rsp_ctag_i,
    input  wire                    rd_rsp_last_i,
    input  wire                    rd_rsp_vld,
    output wire                    rd_rsp_rdy,

    // downface: pcie-dma-engine posted-write port (head shadows only):
    // request {addr, len=4}, then one natural-lane beat, last=1; the
    // response pulse only marks RQ commit order and is consumed
    // immediately
    output reg  [         63:0] wr_req_addr_o,
    output wire [    LEN_W-1:0] wr_req_len_o,
    output wire                 wr_req_relax_o,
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

localparam REC_B = REC_W / 8;
localparam REC_SH = (REC_B <= 1) ? 0 : $clog2(REC_B);
localparam ML_W = $clog2(MAX_LEN);  // write-bus window log2
localparam MLR_W = $clog2(MAX_LEN_RD);  // read-record window log2
localparam MWR = MAX_LEN_RD * 8;
localparam WPPQ = MAX_LEN_RD / REC_B;
localparam DEPTH_W = (RING_DEPTH <= 1) ? 1 : $clog2(RING_DEPTH);
localparam WM = (RING_DEPTH / SHADOW_WM_DIV < 1) ? 1 : RING_DEPTH / SHADOW_WM_DIV;
localparam MW = MAX_LEN * 8;
localparam FB_W = $clog2(FETCH_BURST + 1);
localparam CNT_W = $clog2(SQ_FIFO_DEPTH + FETCH_BURST + 1);
localparam FW = QID_W + REC_W;

// per-queue state
reg  [      NQ*32-1:0] head_q;  // fetch head, monotonic
reg  [      NQ*32-1:0] pub_q;  // published head
reg  [         NQ-1:0] inflight_q;  // one MRd outstanding per queue
reg  [         NQ-1:0] halt_q;  // fetch error; halted until REINIT
reg  [         NQ-1:0] ena_q;  // armed by qctl ARM; REINIT disarms
reg  [NQ*(FB_W+1)-1:0] fcnt_q;  // records in the current fetch
reg  [NQ*(FB_W+1)-1:0] frem_q;  // records of the fetch not yet pushed
reg  [      NQ*64-1:0] raddr_q;  // running response address

// shared state
reg  [      CNT_W-1:0] occ_q;  // record FIFO occupancy
reg  [      CNT_W-1:0] rsvd_q;  // record FIFO space reserved in flight
reg  [      CNT_W-1:0] occ_n;
reg  [      CNT_W-1:0] rsvd_n;
reg  [           31:0] idle_q;
reg  [           31:0] err_hold_q;

// response drain state
reg                    drain_q;
reg                    beat_pend_q;  // latched beat awaiting its record count
reg  [        MWR-1:0] beat_data_q;
reg  [ MAX_LEN_RD-1:0] beat_be_q;
reg  [      LEN_W-1:0] beat_rem_q;  // records left in the latched beat
reg                    beat_last_q;
reg  [      QID_W-1:0] beat_qid_q;

// shadow issue state
reg  [      QID_W-1:0] sw_qid_q;
reg  [           31:0] sw_val_q;

// fetch arbitration pipeline state: per-queue candidate evaluation is
// registered, a rotating-mask first-one picker selects one candidate,
// and the commit stage recomputes the winner's burst payload against
// live state. fr_mask holds the not-yet-served positions of the
// current round.
reg  [         NQ-1:0] cand_q;  // registered fetchable vector
reg  [         NQ-1:0] fr_mask;
reg                    pk_vld_q;  // commit stage holds a picked queue
reg  [      QID_W-1:0] pk_qid_q;

// publish arbitration pipeline state (same shape, independent mask)
reg  [         NQ-1:0] pend_q;  // registered shadow-pending vector
reg  [         NQ-1:0] pw_mask;
reg                    pw_vld_q;
reg  [      QID_W-1:0] pw_qid_q;

// ---------------------------------------------------------------------------
// record FIFO seam (consumer-supplied stream-sync-fifo, FWFT output)
// ---------------------------------------------------------------------------

wire                   fifo_in_ready;
wire                   fifo_out_valid;
wire [         FW-1:0] fifo_in_data;
wire [         FW-1:0] fifo_out_data;
wire                   fifo_push;
wire                   push_now;
wire                   fifo_pop = sq_axis_tvalid && sq_axis_tready;

assign sq_axis_tvalid               = fifo_out_valid;
assign {sq_axis_tid, sq_axis_tdata} = fifo_out_data;

pcie_sq_rec_fifo rec_fifo (
    .clk      (clk),
    .rst_n    (~rst),
    .in_valid (fifo_push),
    .in_ready (fifo_in_ready),
    .in_data  (fifo_in_data),
    .out_valid(fifo_out_valid),
    .out_ready(fifo_pop),
    .out_data (fifo_out_data)
);

wire [CNT_W-1:0] fifo_free = SQ_FIFO_DEPTH - occ_q - rsvd_q;

// ---------------------------------------------------------------------------
// qctl snoop event (op 0 = REINIT, op 1 = ARM). Queues come up disarmed
// after reset and REINIT disarms, so a stale tail row can never be
// interpreted against a cleared head; the driver programs the ring rows
// and then ARMs. REINIT is held while the queue has work in flight.
// ---------------------------------------------------------------------------

// qctl mailbox: the doorbell handshake is latency-insensitive, so the
// command is captured into a one-deep mailbox and processed when the
// guard passes. qctl_rdy is a bare flop; the guard now reads only
// registered pipeline state, so no combinational arbitration cone can
// reach the regmap write-enable network through this path.
reg mb_vld = 1'b0;
reg [QID_W-1:0] mb_qid = {QID_W{1'b0}};
reg [3:0] mb_op = 4'd0;

wire qctl_ok = (qctl_qid < NQ);
wire mb_ok = (mb_qid < NQ);
wire mb_guard = (mb_op == 4'd1) ||
    !(inflight_q[mb_qid] ||
    (rd_req_vld && rd_req_ctag_o[QID_W-1:0] == mb_qid) ||
    (pk_vld_q && pk_qid_q == mb_qid) ||
    (drain_q && beat_qid_q == mb_qid));
wire mb_take = mb_vld && mb_ok && mb_guard;

assign qctl_rdy = !mb_vld;
wire qctl_cap = qctl_vld && qctl_rdy;

wire reinit = mb_take && (mb_op == 4'd0);
wire arm = mb_take && (mb_op == 4'd1);
wire qctl_oor = qctl_cap && !qctl_ok;

// mailbox registers (out-of-range commands are rejected with qctl_oor
// at capture and never loaded)
always @(posedge clk) begin
    if (rst) mb_vld <= 1'b0;
    else begin
        if (qctl_cap && qctl_ok) begin
            mb_vld <= 1'b1;
            mb_qid <= qctl_qid;
            mb_op  <= qctl_op;
        end else
        if (mb_take) mb_vld <= 1'b0;
    end
end

// ---------------------------------------------------------------------------
// fetch issue, stage 0: per-queue candidate evaluation in parallel.
// Only the cheap fetchable predicate lives here (tail != head plus the
// enable/halt/inflight qualifiers); the burst arithmetic happens once,
// for the single winner, in the commit stage.
// ---------------------------------------------------------------------------

genvar gq;
wire [NQ-1:0] cand_c;
generate
    for (gq = 0; gq < NQ; gq = gq + 1) begin : g_cand
        assign cand_c[gq] = ena_q[gq] && !inflight_q[gq] && !halt_q[gq] &&
            (sq_tail_q[gq*32 +: 32] != head_q[gq*32 +: 32]);
    end
endgenerate

always @(posedge clk) begin
    if (rst) cand_q <= {NQ{1'b0}};
    else cand_q <= cand_c;
end

// ---------------------------------------------------------------------------
// fetch issue, stage 1: rotating-mask first-one pick. An empty masked
// vector wraps the round to the full candidate vector.
// ---------------------------------------------------------------------------

integer             p_i;
reg     [   NQ-1:0] f_masked;
reg     [   NQ-1:0] f_vec;
reg     [QID_W-1:0] f_pick;

always @* begin
    f_masked = cand_q & fr_mask;
    f_vec    = (f_masked != {NQ{1'b0}}) ? f_masked : cand_q;
    f_pick   = {QID_W{1'b0}};
    for (p_i = NQ - 1; p_i >= 0; p_i = p_i - 1) if (f_vec[p_i]) f_pick = p_i[QID_W-1:0];
end

wire f_pick_vld = (f_vec != {NQ{1'b0}});

// ---------------------------------------------------------------------------
// fetch issue, stage 2 (commit): burst payload for the picked queue
// only, checked against live state. cnt = min(FETCH_BURST, available,
// ring-wrap room, 4KB-page room, MAX_LEN-window room); the request is
// issued only when the record FIFO has that much free space.
// ---------------------------------------------------------------------------

wire [31:0] pk_head = head_q[pk_qid_q*32+:32];
wire [31:0] pk_avail = sq_tail_q[pk_qid_q*32+:32] - pk_head;
wire [63:0] pk_addr  = sq_base_q[pk_qid_q*64 +: 64] +
    ({{(64-DEPTH_W){1'b0}}, pk_head[DEPTH_W-1:0]} << REC_SH);

// ---------------------------------------------------------------------------
// fetch issue, stages 3-4 (operand register, descriptor): the burst
// arithmetic (ring-wrap / 4KB-page / window room, then a 3-way min)
// runs from registered operands — the single-cycle version measured
// ~7.5 ns from head_q into rd_req_addr_o on Arria 10 (r19 wall). Both
// stages recheck cand_c against live state and drop a stale entry
// (halt/reinit); a REINIT taking effect on the issue cycle suppresses
// the issue explicitly.
// ---------------------------------------------------------------------------

reg op_vld_q;
reg [QID_W-1:0] op_qid_q;
reg [63:0] op_addr_q;
reg [31:0] op_avail_q;
reg [31:0] op_head_q;

reg bd_vld_q;
reg [QID_W-1:0] bd_qid_q;
reg [63:0] bd_addr_q;
reg [63:0] bd_haddr_q;
reg [31:0] bd_cnt_q;
reg [13:0] bd_len_q;

reg [31:0] bd_room;
always @* begin
    bd_room = RING_DEPTH - {{(32 - DEPTH_W) {1'b0}}, op_head_q[DEPTH_W-1:0]};
    if (((32'd4096 - {52'd0, op_addr_q[11:0]}) >> REC_SH) < bd_room)
        bd_room = (32'd4096 - {52'd0, op_addr_q[11:0]}) >> REC_SH;  // 4KB rule
    if (((MAX_LEN_RD - {26'd0, op_addr_q[MLR_W-1:0]}) >> REC_SH) < bd_room)
        bd_room = (MAX_LEN_RD - {26'd0, op_addr_q[MLR_W-1:0]}) >> REC_SH;  // window
end


// room pipeline stage: the two subtracts + min chain into the
// bd_vld_q enable measured ~5.9 ns from op_addr_q on Arria 10 (r39
// wall). The room is registered one cycle after the operand stage,
// then the descriptor stage only mins against registers.
reg        rm_vld_q;
reg [31:0] bd_room_q;

reg [31:0] bd_cnt;
always @* begin
    bd_cnt = FETCH_BURST;
    if (op_avail_q < bd_cnt) bd_cnt = op_avail_q;
    if (bd_room_q < bd_cnt) bd_cnt = bd_room_q;
end

// The DMA read side requires window-aligned requests (its emit is a
// group-aligned pass-through with no realigner), so fetches are padded
// to full MAX_LEN windows: the address rounds down and the length covers
// the wanted records plus slack up to the window end. The slack reads
// stale ring bytes, discarded by the drain (the start lane comes from
// raddr, the record count is capped by frem). The length is clamped at
// the ring end (beyond it may be unmapped) and at the 4KB page end;
// both clamps only ever cut padding (bd_room already caps the record
// count inside both), so every wanted record is always covered.
wire [MLR_W-1:0] bd_offw = op_addr_q[MLR_W-1:0];
wire [63:0] bd_aal = {op_addr_q[63:MLR_W], {MLR_W{1'b0}}};
// the window cap in bd_room keeps want <= MAX_LEN, so the round-up to
// a window multiple is exactly MAX_LEN
wire [13:0] bd_pad = 14'(MAX_LEN_RD);
wire [13:0] bd_page = 14'd4096 - {2'b0, bd_aal[11:0]};
wire [31:0]     bd_ringb = ((32'(RING_DEPTH) - {{(32-DEPTH_W){1'b0}},
    op_head_q[DEPTH_W-1:0]}) << REC_SH) +
    {{(32-MLR_W){1'b0}}, bd_offw};
reg [13:0] bd_len;
always @* begin
    bd_len = bd_pad;
    if (bd_page < bd_len) bd_len = bd_page;
    if (bd_ringb[13:0] < bd_len) bd_len = bd_ringb[13:0];
end

// live-state recheck: cand_q is one cycle stale, so a queue halted,
// reinitialised, or re-fetched since its bit was registered is dropped
// at the operand capture.
//
// !rm_vld_q keeps the operand and the registered room in step: the room
// stage is gated on !rm_vld_q, so capturing a new operand while the room
// stage is still busy (a previous descriptor is waiting for bd_go) would
// pair the new op_addr_q with the previous operand's bd_room_q. The
// descriptor would then count more records than its padded window holds
// (head advances past records that were never pushed) and could fetch
// from a stale address. That showed up as skipped records in the
// four-full-rings bench and, on a board, as fetch errors that halt the
// queue with no readable error row.
wire pk_live = cand_c[pk_qid_q];
wire pk_cap = pk_vld_q && !op_vld_q && !rm_vld_q;

wire bd_go   = bd_vld_q && cand_c[bd_qid_q] &&
    (fifo_free >= bd_cnt_q[CNT_W-1:0]) && !rd_req_vld &&
    !(reinit && (mb_qid == bd_qid_q));

always @(posedge clk) begin
    if (rst) begin
        fr_mask    <= {NQ{1'b1}};
        pk_vld_q   <= 1'b0;
        pk_qid_q   <= {QID_W{1'b0}};
        op_vld_q   <= 1'b0;
        op_qid_q   <= {QID_W{1'b0}};
        bd_vld_q   <= 1'b0;
        bd_qid_q   <= {QID_W{1'b0}};
        bd_cnt_q   <= 32'd0;
        rm_vld_q   <= 1'b0;
        bd_addr_q  <= 64'd0;
        op_addr_q  <= 64'd0;
        op_avail_q <= 32'd0;
        op_head_q  <= 32'd0;
    end else begin
        if (pk_vld_q) begin
            if (pk_cap || !pk_live) pk_vld_q <= 1'b0;
        end else
        if (f_pick_vld) begin
            pk_vld_q <= 1'b1;
            pk_qid_q <= f_pick;
        end
        // operand stage: read the picked queue's live tables
        if (pk_cap && pk_live) begin
            op_vld_q   <= 1'b1;
            op_qid_q   <= pk_qid_q;
            op_addr_q  <= pk_addr;
            op_avail_q <= pk_avail;
            op_head_q  <= pk_head;
            fr_mask    <= ~({NQ{1'b1}} << (pk_qid_q + 1'b1));
        end else
        if (op_vld_q && !rm_vld_q) op_vld_q <= 1'b0;
        // room stage: register the room arithmetic on the operands
        if (op_vld_q && !rm_vld_q) begin
            rm_vld_q  <= 1'b1;
            bd_room_q <= bd_room;
        end else
        if (rm_vld_q && !bd_vld_q) rm_vld_q <= 1'b0;
        // descriptor stage: min against registers only
        if (rm_vld_q && !bd_vld_q) begin
            if (cand_c[op_qid_q] && bd_cnt != 0) begin
                bd_vld_q   <= 1'b1;
                bd_qid_q   <= op_qid_q;
                bd_addr_q  <= bd_aal;
                bd_haddr_q <= op_addr_q;
                bd_cnt_q   <= bd_cnt;
                bd_len_q   <= bd_len;
            end
        end else
        if (bd_go || (bd_vld_q && !cand_c[bd_qid_q])) bd_vld_q <= 1'b0;
    end
end

wire             req_fire = rd_req_vld && rd_req_rdy;
// the fetch's real record count: the padded request length includes
// window slack, so the accounting runs on the descriptor-stage count
wire [   FB_W:0] req_recs = bd_cnt_q[FB_W:0];
// the fetch identity rides ctag = qid on the held request; the launch
// and the error paths both read it from there, never from a pipeline
// stage that may have moved on
wire [QID_W-1:0] req_qid = rd_req_ctag_o[QID_W-1:0];

// ---------------------------------------------------------------------------
// response drain: slice each window-anchored beat into records
// ---------------------------------------------------------------------------

assign rd_rsp_rdy = !drain_q;

wire                rsp_fire = rd_rsp_vld && rd_rsp_rdy;
wire    [QID_W-1:0] rsp_qid = rd_rsp_ctag_i[QID_W-1:0];

// records-per-beat: consecutive be groups starting at the start lane
// (dr_cap). Beats are positioned absolutely in the window, so groups
// below the start lane are this fetch's head slack (or a lower
// fragment entirely below the read pointer) and the first be gap ends
// the beat's coverage — a padded fetch's tail slack and RCB-split
// fragments both present as such gaps. Capped by the fetch's remaining
// records. Registered at beat-load time; the full 1024-bit popcount
// tree measured ~6 ns into beat_rem_q on Arria 10 (r35 wall), this
// run-length chain is WPPQ groups deep.
reg     [LEN_W-1:0] beat_gcnt_q;
integer             gc_i;
reg     [LEN_W-1:0] ld_nrec_r;
reg     [LEN_W-1:0] ld_cap_r;
reg                 ld_gap_r;
wire    [MLR_W-1:0] dr_cap = raddr_q[rsp_qid*64+MLR_W-1-:MLR_W];
always @* begin
    ld_nrec_r = {LEN_W{1'b0}};
    ld_gap_r  = 1'b0;
    for (gc_i = 0; gc_i < WPPQ; gc_i = gc_i + 1)
        if (gc_i >= (dr_cap >> REC_SH)) begin
        if (|rd_rsp_be_i[gc_i*REC_B+:REC_B] && !ld_gap_r)
            ld_nrec_r = ld_nrec_r + {{(LEN_W - 1) {1'b0}}, 1'b1};
        else ld_gap_r = 1'b1;
    end
    ld_cap_r = {{(LEN_W - FB_W - 2) {1'b0}}, frem_q[rsp_qid*(FB_W+1)+:FB_W+1]};
    if (ld_cap_r > ld_nrec_r) ld_cap_r = ld_nrec_r;
end

// record offset within the latched beat: registered at the capture edge
// and advanced by one record per push — the live raddr_q select followed
// by the 128-byte barrel over beat_data_q measured over 4 ns on Arria 10
reg  [MLR_W-1:0] dr_off_q;
// record slice staged one push ahead: the 1024b -> REC_W barrel off
// dr_off_q measured ~5 ns into the descriptor fifo stage on Arria 10
// (r51 wall). Loaded at beat latch and at each push.
reg  [   FW-1:0] rec_q;
wire [MLR_W-1:0] dr_off_nx = dr_off_q + MLR_W'(REC_B);

assign fifo_push      = drain_q && !beat_pend_q && (beat_rem_q != 0);
assign fifo_in_data   = rec_q;
assign push_now       = fifo_push && fifo_in_ready;

// every shadow write is a single-beat request; the response pulse only
// carries commit ordering, which this engine does not need. Head
// shadows are a fence for the host's queue slots, so they stay ordered
// (relax=0) against the CQ doorbell writes on the sibling port
assign wr_dat_last_o  = 1'b1;
assign wr_req_relax_o = 1'b0;
assign wr_req_len_o   = 4;
assign rd_req_relax_o = 1'b0;
assign wr_rsp_rdy     = 1'b1;

// ---------------------------------------------------------------------------
// fetch retire events: one per in-flight fetch completion. These wires
// are the single source for the head_q update, the inflight_q clear, and
// the host readback rows, so the diagnostic value cannot diverge from
// the real state. A fetch retires when its last beat's last record is
// absorbed into the FIFO (push_end), or when an empty final response
// beat arrives (drain_end).
//
// Invariant used by both events: drain_q==0 implies beat_rem_q==0. The
// drain ends only on an empty beat or on the push that empties the
// count, and beat_rem_q only moves while drain_q is set — so a
// latched-but-unresolved beat always carries beat_rem_q==0, and push_end
// needs no beat_pend_q qualifier.
// ---------------------------------------------------------------------------

wire drain_end = drain_q && !beat_pend_q && (beat_rem_q == 0);
wire push_end = push_now && (beat_rem_q == 1);
// one retire event drives the head advance, the inflight clear, and the
// host readback row, so the diagnostic value cannot diverge from the
// real state
wire retire = (push_end || drain_end) && beat_last_q;
wire [31:0] hd_val = head_q[beat_qid_q*32 +: 32] +
    {{(32-FB_W-1){1'b0}}, fcnt_q[beat_qid_q*(FB_W+1) +: FB_W+1]};

wire idle_exp = (idle_q >= IDLE_FLUSH);

// ---------------------------------------------------------------------------
// shadow publish, stage 0: per-queue pending evaluation in parallel.
// Triggers: unpublished delta reaching the watermark, or the idle flush
// (any delta after IDLE_FLUSH cycles of inactivity).
// ---------------------------------------------------------------------------

genvar gp;
wire [NQ-1:0] pend_c;
generate
    for (gp = 0; gp < NQ; gp = gp + 1) begin : g_pend
        wire [31:0] p_head = head_q[gp*32+:32];
        wire [31:0] p_pub = pub_q[gp*32+:32];
        assign pend_c[gp] = (p_head != p_pub) && (((p_head - p_pub) >= WM) || idle_exp);
    end
endgenerate

always @(posedge clk) begin
    if (rst) pend_q <= {NQ{1'b0}};
    else pend_q <= pend_c;
end

// ---------------------------------------------------------------------------
// shadow publish, stages 1-2: rotating-mask pick, then a commit stage
// that loads the posted-write request from live state. The published
// head is latched when the payload is staged in the engine (wr_dat
// accepted).
// ---------------------------------------------------------------------------

integer             pw_i;
reg     [   NQ-1:0] p_masked;
reg     [   NQ-1:0] p_vec;
reg     [QID_W-1:0] p_pick;

always @* begin
    p_masked = pend_q & pw_mask;
    p_vec    = (p_masked != {NQ{1'b0}}) ? p_masked : pend_q;
    p_pick   = {QID_W{1'b0}};
    for (pw_i = NQ - 1; pw_i >= 0; pw_i = pw_i - 1) if (p_vec[pw_i]) p_pick = pw_i[QID_W-1:0];
end

wire          p_pick_vld = (p_vec != {NQ{1'b0}});

// liveness at go without the full pend_c recheck (a pub_q->subtract->
// compare cone on the wr_req_addr_o enable measured ~5.9 ns on Arria
// 10, r37 wall): a pended queue's delta can vanish only when its own
// earlier shadow completes or it is reinit'd. pub_gen flips on both
// events; the pend captures the gen at load and drops if it changed.
// Dropping a still-valid pend is safe: pend_c re-pends it next cycle.
reg  [NQ-1:0] pub_gen = {NQ{1'b0}};
reg           pw_gen_q = 1'b0;
wire          pw_live = (pub_gen[pw_qid_q] == pw_gen_q);
wire          pw_go = pw_vld_q && pw_live && !wr_req_vld && !wr_dat_vld;

always @(posedge clk) begin
    if (rst) begin
        pw_mask  <= {NQ{1'b1}};
        pw_vld_q <= 1'b0;
        pw_qid_q <= {QID_W{1'b0}};
    end else begin
        if (pw_vld_q) begin
            if (pw_go || !pw_live) pw_vld_q <= 1'b0;
        end else
        if (p_pick_vld) begin
            pw_vld_q <= 1'b1;
            pw_qid_q <= p_pick;
            pw_gen_q <= pub_gen[p_pick];
        end
        if (pw_go) pw_mask <= ~({NQ{1'b1}} << (pw_qid_q + 1'b1));
    end
end

// ---------------------------------------------------------------------------
// engine-owned diagnostic rows
// ---------------------------------------------------------------------------

assign err_d = err_hold_q;

// host readback is a plain copy of engine state, so the output is
// latency-insensitive: register it to keep the head+count adder and the
// downstream regmap write mux out of the same cycle. Only the update
// pulse needs reset; the data stage is don't-care while upd=0. The
// advance value comes from the same hd_val wire that updates head_q.
// A second stage ({dc, updc} captured at the event, applied one cycle
// later) keeps the event decode — including the response popcount tree
// behind the empty-beat retire — out of the sload cone (measured 7+ ns
// from beat_be_q on Arria 10, r23 wall); events stay ordered.
reg [NQ*32-1:0] sq_head_dc;
reg [   NQ-1:0] sq_head_updc;
reg [NQ*32-1:0] sq_head_dc_q;
reg [   NQ-1:0] sq_head_updc_q;
always @* begin
    sq_head_dc   = head_q;
    sq_head_updc = {NQ{1'b0}};
    if (retire) begin
        sq_head_dc[beat_qid_q*32+:32] = hd_val;
        sq_head_updc[beat_qid_q]      = 1'b1;
    end
    if (reinit) begin
        sq_head_dc[mb_qid*32+:32] = 32'd0;
        sq_head_updc[mb_qid]      = 1'b1;
    end
end

always @(posedge clk) begin
    sq_head_dc_q <= sq_head_dc;
    if (rst) begin
        sq_head_updc_q <= {NQ{1'b0}};
        sq_head_upd    <= {NQ{1'b0}};
    end else begin
        sq_head_updc_q <= sq_head_updc;
        sq_head_upd    <= sq_head_updc_q;
    end
    sq_head_d <= sq_head_dc_q;
end

// ---------------------------------------------------------------------------
// occupancy/reservation next-state (single writer per counter)
// ---------------------------------------------------------------------------

always @* begin
    occ_n  = occ_q;
    rsvd_n = rsvd_q;
    if (req_fire) rsvd_n = rsvd_n + {{(CNT_W - FB_W - 1) {1'b0}}, req_recs};
    if (rsp_fire && rd_rsp_err_i)
        rsvd_n = rsvd_n - {{(CNT_W - FB_W - 1) {1'b0}}, frem_q[rsp_qid*(FB_W+1)+:FB_W+1]};
    if (push_now) begin
        occ_n  = occ_n + 1'b1;
        rsvd_n = rsvd_n - 1'b1;
    end
    if (fifo_pop) occ_n = occ_n - 1'b1;
end

// ---------------------------------------------------------------------------
// sequential state, one always block per domain. Each register has exactly
// one writing block, so its writer is visible from the block header alone
// and no assignment order is hidden across blocks:
//
//   fetch launch      rd_req_addr_o/len_o/ctag_o/vld, fcnt_q
//   response drain    drain_q, beat_*_q, dr_off_q, rec_q
//   fetch pointer     raddr_q, frem_q
//   fetch ownership   head_q, inflight_q
//   queue arm/halt    halt_q, ena_q
//   shadow write      wr_req_*, wr_dat_*, sw_qid_q, sw_val_q, pub_q, pub_gen
//   sticky error      err_hold_q, err_upd
//   FIFO accounting   occ_q, rsvd_q
//   idle timer        idle_q
//
// Within a block, several events may address the same per-queue table
// entry; each pair is exclusive by construction, and the exclusions are
// local to the block:
//   - launch (req_fire) sets inflight_q/raddr_q/frem_q for req_qid while
//     retire, push, and the error clear address beat_qid_q/rsp_qid. A
//     response for q can only be in the drain or on the bus while q is
//     in flight, and a fetch is picked only when !inflight_q[q], so a
//     launching queue has no response in the engine: req_qid never
//     equals rsp_qid or beat_qid_q.
//   - push and the response latch are exclusive by rd_rsp_rdy = !drain_q
//     (push needs drain_q set, the latch needs it clear), which is also
//     why the error clear of frem_q cannot collide with a push.
//   - mb_guard holds REINIT while its queue is in flight, held on the
//     request register, picked, or draining — the four states that make
//     launch, retire, push, or the error clear address that queue — so
//     qctl never contends with them. REINIT is still written last in
//     each block so it wins if the guard is ever widened.
//   - the shadow write port has a single outstanding write, so its
//     request, beat, and commit events are inherently serialized.
// ---------------------------------------------------------------------------

// ---- fetch launch: the read-port request register and the per-fetch
// ---- record counts. The request is held until rdy (cut-through
// ---- contract); the counts commit at the handshake, not at load.

always @(posedge clk) begin
    if (rst) begin
        rd_req_vld    <= 1'b0;
        rd_req_addr_o <= 64'd0;
        rd_req_len_o  <= {LEN_W{1'b0}};
        rd_req_ctag_o <= {CTAG_W{1'b0}};
        fcnt_q        <= {(NQ * (FB_W + 1)) {1'b0}};
    end else begin
        if (req_fire) begin
            rd_req_vld                       <= 1'b0;
            fcnt_q[req_qid*(FB_W+1)+:FB_W+1] <= req_recs;
        end else
        if (bd_go) begin
            rd_req_vld    <= 1'b1;
            rd_req_addr_o <= bd_addr_q;
            rd_req_len_o  <= bd_len_q[LEN_W-1:0];
            rd_req_ctag_o <= {{(CTAG_W - QID_W) {1'b0}}, bd_qid_q};
        end
    end
end

// ---- response drain: one beat latched at a time, sliced into records
// ---- one push per cycle. rd_rsp_rdy is !drain_q, so a beat can only
// ---- land on an idle drain and the latch never overwrites live state.

always @(posedge clk) begin
    if (rst) begin
        drain_q     <= 1'b0;
        beat_pend_q <= 1'b0;
        beat_data_q <= {MWR{1'b0}};
        beat_be_q   <= {MAX_LEN_RD{1'b0}};
        beat_rem_q  <= {LEN_W{1'b0}};
        beat_last_q <= 1'b0;
        beat_qid_q  <= {QID_W{1'b0}};
        dr_off_q    <= {MLR_W{1'b0}};
    end else begin
        // beat latch: resolve the record count one cycle later from the
        // registered be (the popcount tree on the fifo output measured
        // ~4 ns into this capture on Arria 10)
        if (rsp_fire && !rd_rsp_err_i) begin
            drain_q     <= 1'b1;
            beat_pend_q <= 1'b1;
            beat_data_q <= rd_rsp_data_i;
            beat_be_q   <= rd_rsp_be_i;
            beat_gcnt_q <= ld_cap_r;
            beat_last_q <= rd_rsp_last_i;
            beat_qid_q  <= rsp_qid;
            dr_off_q    <= dr_cap;
            rec_q       <= {rsp_qid, rd_rsp_data_i[dr_cap*8+:REC_W]};
        end else
        if (drain_q && beat_pend_q) begin
            // resolve: the latched be becomes the record count
            beat_pend_q <= 1'b0;
            beat_rem_q  <= beat_gcnt_q;
        end

        // record push, one per cycle while draining
        if (push_now) begin
            beat_rem_q <= beat_rem_q - 1'b1;
            dr_off_q   <= dr_off_nx;
            rec_q      <= {beat_qid_q, beat_data_q[dr_off_nx*8+:REC_W]};
        end

        // drain end: an empty beat, or the push that empties the count.
        // The last-word clear wins over the push decrement (source
        // order), and both leave beat_rem_q at 0 with drain_q clear.
        if (drain_end || push_end) drain_q <= 1'b0;
    end
end

// ---- fetch pointer: the per-queue response read address and the
// ---- records the live fetch still owes. Launch, error clear, and push
// ---- are the only writers, and they never address the same queue in
// ---- one cycle (see the block header).

always @(posedge clk) begin
    if (rst) begin
        raddr_q <= {NQ * 64{1'b0}};
        frem_q  <= {(NQ * (FB_W + 1)) {1'b0}};
    end else begin
        if (req_fire) begin
            // the read pointer starts at the unaligned head, not the
            // window-aligned request base: the drain's start lane and
            // the head-shadow accounting are head-relative
            raddr_q[req_qid*64+:64]          <= bd_haddr_q;
            frem_q[req_qid*(FB_W+1)+:FB_W+1] <= req_recs;
        end
        // a failing completion abandons the rest of the fetch; the head
        // never advances, so the discarded records stay owed to the host
        if (rsp_fire && rd_rsp_err_i) frem_q[rsp_qid*(FB_W+1)+:FB_W+1] <= {(FB_W + 1) {1'b0}};
        if (push_now) begin
            raddr_q[beat_qid_q*64+:64]          <= raddr_q[beat_qid_q*64+:64] + 64'(REC_B);
            frem_q[beat_qid_q*(FB_W+1)+:FB_W+1] <= frem_q[beat_qid_q*(FB_W+1)+:FB_W+1] - 1'b1;
        end
    end
end

// ---- fetch ownership: the fetch head and the one-MRd-in-flight flag.
// ---- The head advance uses the same retire event as the host readback
// ---- rows, so a diagnostic head can never diverge from the real one.

always @(posedge clk) begin
    if (rst) begin
        head_q     <= {NQ * 32{1'b0}};
        inflight_q <= {NQ{1'b0}};
    end else begin
        if (req_fire) inflight_q[req_qid] <= 1'b1;
        if (retire) begin
            head_q[beat_qid_q*32+:32] <= hd_val;
            inflight_q[beat_qid_q]    <= 1'b0;
        end
        // a fetch error abandons the queue: sticky halt, no head advance
        if (rsp_fire && rd_rsp_err_i) inflight_q[rsp_qid] <= 1'b0;
        // REINIT's clear is last, so it wins over any same-cycle set
        if (reinit) begin
            head_q[mb_qid*32+:32] <= 32'd0;
            inflight_q[mb_qid]    <= 1'b0;
        end
    end
end

// ---- queue arm/halt state: ARM arms a queue, a failing completion
// ---- halts it, REINIT clears both

always @(posedge clk) begin
    if (rst) begin
        halt_q <= {NQ{1'b0}};
        ena_q  <= {NQ{1'b0}};
    end else begin
        if (rsp_fire && rd_rsp_err_i) halt_q[rsp_qid] <= 1'b1;
        if (reinit) begin
            halt_q[mb_qid] <= 1'b0;
            ena_q[mb_qid]  <= 1'b0;
        end
        if (arm) ena_q[mb_qid] <= 1'b1;
    end
end

// ---- shadow write port: request {addr, len=4}, then one window beat.
// ---- The published head is latched when the payload is staged in the
// ---- engine, and pub_gen flips on that commit and on REINIT so a pend
// ---- whose delta died in the meantime is dropped at the pick. pub_gen
// ---- holds its value through reset (declaration initialiser only), like
// ---- the pend capture it guards.

always @(posedge clk) begin
    if (rst) begin
        wr_req_addr_o <= 64'd0;
        wr_req_vld    <= 1'b0;
        wr_dat_data_o <= {MW{1'b0}};
        wr_dat_be_o   <= {MAX_LEN{1'b0}};
        wr_dat_vld    <= 1'b0;
        sw_qid_q      <= {QID_W{1'b0}};
        sw_val_q      <= 32'd0;
        pub_q         <= {NQ * 32{1'b0}};
    end else begin
        if (wr_req_vld && wr_req_rdy) begin
            wr_req_vld <= 1'b0;
            wr_dat_vld <= 1'b1;
        end
        if (wr_dat_vld && wr_dat_rdy) begin
            wr_dat_vld             <= 1'b0;
            pub_q[sw_qid_q*32+:32] <= sw_val_q;
            pub_gen[sw_qid_q]      <= ~pub_gen[sw_qid_q];
        end
        if (pw_go) begin
            wr_req_vld <= 1'b1;
            sw_qid_q <= pw_qid_q;
            sw_val_q <= head_q[pw_qid_q*32+:32];
            wr_req_addr_o <= sq_wb_q[pw_qid_q*64+:64];
            wr_dat_data_o <= ({{(MW-32){1'b0}}, head_q[pw_qid_q*32 +: 32]}
            << {sq_wb_q[pw_qid_q*64 +: ML_W], 3'b000});
            wr_dat_be_o <= ({{(MAX_LEN - 4) {1'b0}}, 4'hF} << sq_wb_q[pw_qid_q*64+:ML_W]);
        end
        if (reinit) begin
            pub_q[mb_qid*32+:32] <= 32'd0;
            pub_gen[mb_qid]      <= ~pub_gen[mb_qid];
        end
    end
end

// ---- sticky error row: bit 24 = qctl qid out of range, bit 25 = fetch
// ---- error; bits [23:0] keep the first offending qid. First cause
// ---- wins the qid field; later causes only OR their bit in.

always @(posedge clk) begin
    if (rst) begin
        err_hold_q <= 32'd0;
        err_upd    <= 1'b0;
    end else begin
        err_upd <= 1'b0;
        if (rsp_fire && rd_rsp_err_i) begin
            if (err_hold_q[31:24] == 8'd0) err_hold_q <= (32'd2 << 24) | rsp_qid;
            else err_hold_q <= err_hold_q | (32'd2 << 24);
            err_upd <= 1'b1;
        end
        if (qctl_oor) begin
            if (err_hold_q[31:24] == 8'd0) err_hold_q <= (32'd1 << 24) | qctl_qid;
            else err_hold_q <= err_hold_q | (32'd1 << 24);
            err_upd <= 1'b1;
        end
    end
end

// ---- record FIFO accounting: occupancy and in-flight reservations,
// ---- from the next-state above (occupied + reserved gates the issue)

always @(posedge clk) begin
    if (rst) begin
        occ_q  <= {CNT_W{1'b0}};
        rsvd_q <= {CNT_W{1'b0}};
    end else begin
        occ_q  <= occ_n;
        rsvd_q <= rsvd_n;
    end
end

// ---- idle timer: any request/response/push/pop/issue activity resets

always @(posedge clk) begin
    if (rst) idle_q <= 32'd0;
    else if (req_fire || rsp_fire || push_now || fifo_pop ||
        (wr_req_vld && wr_req_rdy) || (wr_dat_vld && wr_dat_rdy))
    idle_q <= 32'd0;
    else if (!idle_exp) idle_q <= idle_q + 32'd1;
end

`ifndef SYNTHESIS
initial begin
    if (REC_B < 4 || (REC_B & (REC_B - 1)) != 0)
        $fatal(1, "%m: REC_W/8 must be a power of two of at least 4");
    if (MAX_LEN_RD < REC_B || (MAX_LEN_RD & (MAX_LEN_RD - 1)) != 0)
        $fatal(1, "%m: MAX_LEN must be a power of two of at least REC_W/8");
    if (MAX_LEN % REC_B != 0) $fatal(1, "%m: MAX_LEN must be a multiple of REC_W/8");
    if (MAX_LEN > 1024) $fatal(1, "%m: MAX_LEN must be <= 1024 (response popcount tree)");
    if (RING_DEPTH < 2 || (RING_DEPTH & (RING_DEPTH - 1)) != 0)
        $fatal(1, "%m: RING_DEPTH must be a power of two of at least 2");
    if (FETCH_BURST < 1 || FETCH_BURST * REC_B > MAX_LEN)
        $fatal(1, "%m: FETCH_BURST*REC_W/8 must be in 1..MAX_LEN");
    if (SQ_FIFO_DEPTH < FETCH_BURST) $fatal(1, "%m: SQ_FIFO_DEPTH must cover FETCH_BURST");
    if (CTAG_W < QID_W) $fatal(1, "%m: CTAG_W must cover QID_W");
end
`endif

endmodule

`resetall
