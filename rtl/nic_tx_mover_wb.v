`timescale 1ns / 1ps
`default_nettype none
// nic_tx_mover_wb.v — TX data mover, DSLX-core variant.
//
// Same ports and frame flow as the legacy hand-written mover (SQ0
// descriptor -> ebuf admission -> <=128B window-beat block reads with
// relax=0 -> ordered BUF_BYTES word stream into ebuf -> CQ0 completion),
// but the control plane is the XLS-generated nic_tx_mover_core (see
// nic_tx_mover_core.x) and this wrapper owns the data plane:
//
//   - response beats (BEAT_BYTES, relax=0 so strictly in arrival order)
//     split into BUF_BYTES words in a small FWFT FIFO; the ebuf stream
//     drains words under a STREAM command from the core.
//   - relax=0 makes the legacy 16-slot landing reorder buffer dead
//     machinery: responses already arrive in issue order, so elasticity
//     is a FIFO, not a tag-indexed array. The engine's per-port response
//     DAMQ holds the bulk; this FIFO only covers the split/drain rate
//     mismatch.
//   - per-request ctags are wrapper-generated (issue order, mod
//     OPTAGS): the engine forbids ctag reuse while a response is
//     outstanding, so issue stalls at OPTAGS-1 in flight.
//   - error handling: an errored read closes with a synthetic
//     {be=0, err=1, last=1} beat (engine R5). The wrapper sees it
//     locally: the stream auto-stops, staged words are dropped, and
//     later beats are discarded until the core's DISCARD target (op
//     closes seen) is reached. The core then poisons the frame with a
//     single err/last beat (ebuf samples err only on the final beat)
//     and completes with the engine cause.
//   - TX checksum offload sums the packed frame bytes and sends the
//     final 16-bit value with ebuf's final-beat dynamic-patch metadata.
//
// Core <-> wrapper seam (see the DSLX header): the core is driven by an
// always-valid status word and drives back three sinks (req skid, cmd
// queue, phv/cpl skids); req_ok/cmd_ok are margin-accounted so sends
// issued against a stale status view still land in free slots.

module nic_tx_mover_wb #
(
    parameter BEAT_BYTES = 16,  // DMA beat width; power of two, <= 128
    parameter BUF_BYTES  = 32,  // ebuf-side word width; power of two, divides BEAT_BYTES*?
    parameter CTAG_W     = 7,   // ebuf block-slot id width
    parameter OPTAGS     = 16,  // engine read-tag count (max in-flight ops)
    parameter QID_W      = 2    // submission-queue id width (CQ routing)
)
(
    input  wire         clk,
    input  wire         rst,

    // SQ0 descriptor record (demuxed upstream)
    input  wire         rec_vld,
    output wire         rec_rdy,
    input  wire [127:0] rec_data,
    input  wire [QID_W-1:0] rec_qid,

    // dma-engine read port (window beats)
    output wire [63:0]  rd_req_addr_o,
    output wire [10:0]  rd_req_len_o,
    output wire [15:0]  rd_req_ctag_o,
    output wire         rd_req_relax_o,
    output wire         rd_req_vld,
    input  wire         rd_req_rdy,
    input  wire [7:0]   rd_rsp_offset_i,
    input  wire [BEAT_BYTES*8-1:0] rd_rsp_data_i,
    input  wire [BEAT_BYTES-1:0]   rd_rsp_be_i,
    input  wire         rd_rsp_err_i,
    input  wire [2:0]   rd_rsp_cause_i,
    input  wire [15:0]  rd_rsp_ctag_i,
    input  wire         rd_rsp_last_i,
    input  wire         rd_rsp_vld,
    output wire         rd_rsp_rdy,

    // ebuf admission / data
    output wire         phv_valid,
    input  wire         phv_ready,
    output wire [CTAG_W-1:0] phv_ctag,
    output wire [13:0]  phv_len,
    input  wire         gnt_valid,
    output wire         gnt_ready,
    input  wire [CTAG_W-1:0] gnt_ctag,
    output wire         dat_valid,
    input  wire         dat_ready,
    output wire [CTAG_W-1:0] dat_ctag,
    output wire [BUF_BYTES*8-1:0] dat_data,
    output wire         dat_err,
    output wire         dat_last,
    output wire [15:0]  dat_hdr,
    output wire [1:0]   dat_hdr_vld,
    output wire [13:0]  dat_hdr_off,

    // CQ0 completion record
    output wire         cpl_vld,
    input  wire         cpl_rdy,
    output wire [127:0] cpl_data,
    output wire [QID_W-1:0] cpl_qid,

    output wire [21:0]  dbg_o,

    // a frame is in progress (see the RX mover): the host must not sink
    // the SQ record stream or reset anything until this drops, or ebuf is
    // left holding an unsealed frame whose blocks never return
    output wire         busy,

    // write-probe forwarding to nic_rx_mover_wb (cookie[31]=1, cookie[26]=1)
    output wire         wr_prb_vld,
    input  wire         wr_prb_rdy,
    output wire [127:0] wr_prb_data,
    input  wire         wr_prb_cpl_vld,
    output wire         wr_prb_cpl_rdy,
    input  wire [127:0] wr_prb_cpl_data,

    // nothing in flight: no stream, no outstanding read op, no staged word,
    // no command or phv waiting. Same purpose as the RX side's idle.
    output wire         idle
);

initial begin
    if (BEAT_BYTES < 1 || BEAT_BYTES > 128 || (BEAT_BYTES & (BEAT_BYTES-1)) != 0)
        $fatal(1, "BEAT_BYTES must be a power of two in 1..128");
    if (BUF_BYTES < 1 || (BUF_BYTES & (BUF_BYTES-1)) != 0 ||
        (BEAT_BYTES % BUF_BYTES) != 0)
        $fatal(1, "BUF_BYTES must be a power of two dividing a beat multiple");
    if (BUF_BYTES != BEAT_BYTES)
        $fatal(1, "byte packer needs BUF_BYTES == BEAT_BYTES");
end

localparam BEAT_BITS = BEAT_BYTES * 8;
localparam BUF_BITS  = BUF_BYTES * 8;
localparam BUF_LSB   = $clog2(BUF_BYTES);
localparam WPB       = BEAT_BYTES / BUF_BYTES;   // words per beat (>= 1)

// ---- core channels ----
wire         core_rec_ready;
wire [71:0]  core_req_data;
wire         core_req_valid;
wire [15:0]  core_cmd_data;
wire         core_cmd_valid;
wire [38:0]  core_phv_data;
wire         core_phv_valid;
wire         core_phv_ready;
wire [127:0] core_cpl_data;
wire         core_cpl_valid;
wire         core_cpl_ready;
wire [15:0]  sts;

// probe records (cookie[31]=1, i.e. rec bit 127) are intercepted by the
// wrapper's probe FSM and never reach the core
wire probe_rec = rec_data[127];
wire probe_rdy;
wire core_rec_rdy;

// ---- SQ records: one FIFO per submission queue, sticky per frame ----
// pcie_sq_engine pushes every queue's records into a single output FIFO and
// fetches with FETCH_BURST=1, so its round-robin can drop another queue's
// record between two segments of one gather frame. The core then assembles
// a frame out of records from two queues: the segment sum stops matching
// the frame length, the frame is corrupted, and the completions are
// attributed to the wrong queue — which on hardware made the driver unmap
// mappings that were not its own and hard-lock the box (single-stream
// gather was fine, four streams hung). Demuxing by qid and staying on one
// queue until a record without MORE has been handed over keeps every
// frame's records contiguous, whatever the engine's fetch order was.
localparam NQ = (1 << QID_W);
wire [NQ-1:0]     qf_in_rdy, qf_out_vld;
wire [NQ*128-1:0] qf_out_bus;
reg              sel_vld;        // a frame is being fed from sel_qid
reg [QID_W-1:0]  sel_qid;
reg [QID_W-1:0]  rr_qid;

genvar gq;
generate
for (gq = 0; gq < NQ; gq = gq + 1) begin : g_txfifo
    nic_tx_rec_fifo fifo (
        .clk(clk), .rst_n(~rst),
        .in_valid(rec_vld && !probe_rec && (rec_qid == gq[QID_W-1:0])),
        .in_ready(qf_in_rdy[gq]),
        .in_data(rec_data),
        .out_valid(qf_out_vld[gq]),
        .out_ready(sel_vld && (sel_qid == gq[QID_W-1:0]) && core_rec_rdy),
        .out_data(qf_out_bus[gq*128 +: 128])
    );
end
endgenerate
assign rec_rdy = probe_rec ? probe_rdy : qf_in_rdy[rec_qid];

wire         any_vld = |qf_out_vld;
reg  [NQ-1:0] rot;
reg  [QID_W-1:0] pick_off;
integer pi;
always @(*) begin
    for (pi = 0; pi < NQ; pi = pi + 1)
        rot[pi] = qf_out_vld[(rr_qid + pi) % NQ];
    pick_off = {QID_W{1'b0}};
    for (pi = NQ-1; pi >= 0; pi = pi - 1)
        if (rot[pi]) pick_off = pi[QID_W-1:0];
end
wire [QID_W-1:0] pick = rr_qid + pick_off;   // QID_W bits wrap mod NQ

wire [127:0] core_rec_data  = qf_out_bus[sel_qid*128 +: 128];
wire        core_rec_valid = sel_vld && qf_out_vld[sel_qid];
wire        core_rec_fire  = core_rec_valid && core_rec_rdy;
wire        core_rec_more  = core_rec_data[78];   // another segment follows

always @(posedge clk) begin
    if (rst) begin
        sel_vld <= 1'b0;
        sel_qid <= {QID_W{1'b0}};
        rr_qid  <= {QID_W{1'b0}};
    end else if (core_rec_fire && !core_rec_more) begin
        sel_vld <= 1'b0;              // frame complete, may switch queue
    end else if (!sel_vld && any_vld) begin
        sel_vld <= 1'b1;
        sel_qid <= pick;
        rr_qid  <= pick + 1'b1;
    end
end

nic_tx_mover_core core (
    .clk(clk),
    .rst_n(~rst),
    ._rec_r_data(core_rec_data),
    ._rec_r_valid(core_rec_valid),
    ._rec_r_ready(core_rec_rdy),
    ._gnt_r_data(1'b0),
    ._gnt_r_valid(gnt_valid),
    ._gnt_r_ready(gnt_ready),
    ._sts_r_data(sts),
    ._sts_r_valid(1'b1),
    ._sts_r_ready(),
    ._req_s_data(core_req_data),
    ._req_s_valid(core_req_valid),
    ._req_s_ready(req_skid_ok),
    ._cmd_s_data(core_cmd_data),
    ._cmd_s_valid(core_cmd_valid),
    ._cmd_s_ready(cmd_q_ok),
    ._phv_s_data(core_phv_data),
    ._phv_s_valid(core_phv_valid),
    ._phv_s_ready(core_phv_ready),
    ._cpl_s_data(core_cpl_data),
    ._cpl_s_valid(core_cpl_valid),
    ._cpl_s_ready(core_cpl_ready)
);

// ---- request skid: 8-deep FWFT FIFO of {len[10:0], addr[63:0]}; pop is
// gated on a free engine tag (the engine forbids ctag reuse while a
// response is outstanding). Normal TX core requests stay <=255B (high 3
// bits 0); AXI read probes may use up to 1024B.
reg [74:0] req_q [0:7];
reg [3:0]  req_wp, req_rp;      // MSB is the wrap phase
wire [3:0] req_occ = req_wp - req_rp;
// margin accounting: advertise room only with 4 free skid slots AND
// 4 free engine tags (the core may have 4 sends in the feedback window)
wire       req_skid_ok = (req_occ <= 4'd4) && (ops_out <= OPTAGS-1-4);
wire [5:0] ops_out;             // outstanding ops (declared below)
wire        probe_push;
wire [74:0] probe_req;
wire        prb_relax;
wire       req_push = (core_req_valid && req_skid_ok) || probe_push;
wire       tag_free = (ops_out < OPTAGS-1);
wire       req_pop = req_q_vld && rd_req_rdy && tag_free;
wire       req_q_vld = (req_occ != 4'd0);
wire [74:0] req_head = req_q[req_rp[2:0]];
assign rd_req_addr_o  = req_head[63:0];
assign rd_req_len_o   = req_head[74:64];
assign rd_req_vld     = req_q_vld && tag_free;
reg [4:0]  tag_ctr;
assign rd_req_ctag_o  = {11'h0, tag_ctr};
assign rd_req_relax_o = probe_active ? prb_relax : 1'b0;
always @(posedge clk) begin
    if (rst) begin
        req_wp <= 4'd0;
        req_rp <= 4'd0;
        tag_ctr <= 5'd0;
    end else begin
        if (req_push) begin
            req_q[req_wp[2:0]] <= probe_push ? probe_req :
                                               {3'b000, core_req_data};
            req_wp <= req_wp + 4'd1;
        end
        if (req_pop) begin
            req_rp <= req_rp + 4'd1;
            tag_ctr <= tag_ctr + 5'd1;
        end
    end
end

// outstanding ops: +1 per request accept, -1 per op-closing beat (real
// or synthetic, both carry last=1)
wire beat_fire = rd_rsp_vld && rd_rsp_rdy;
wire op_close  = beat_fire && rd_rsp_last_i;
reg [5:0] ops_out_r;
assign ops_out = ops_out_r;
always @(posedge clk) begin
    if (rst) ops_out_r <= 6'd0;
    else     ops_out_r <= ops_out_r + req_pop - op_close;
end

// ---- command queue: 2-deep FWFT of {arg[13:0], kind[15:14]} ----
localparam CMD_STREAM = 2'd0, CMD_ERRBEAT = 2'd1, CMD_DISCARD = 2'd2;
reg [15:0] cmd_q [0:1];
reg [1:0]  cmd_wp, cmd_rp;
wire [1:0] cmd_occ = cmd_wp - cmd_rp;
wire       cmd_q_ok = (cmd_occ == 2'd0);
wire       cmd_push = core_cmd_valid && cmd_q_ok;
wire [1:0] cmd_kind = cmd_q[cmd_rp[0]][15:14];
wire [13:0] cmd_arg = cmd_q[cmd_rp[0]][13:0];
wire       cmd_q_vld = (cmd_occ != 2'd0);

// ---- frame data-plane state ----
reg        stream_active;
reg        errbeat_active;
reg        purge_on;        // dropping beats (set locally at the err beat)
reg        purge_armed;     // DISCARD target loaded
reg [6:0]  closes;          // op closes this frame (<= 86)
reg [6:0]  purge_target;
reg [10:0] words_goal;      // ceil(frame bytes / BUF_BYTES) <= 1125
reg [10:0] words_sent;
reg        err_seen;
reg [2:0]  err_cause;
reg [3:0]  done_seq;
reg [CTAG_W-1:0] frame_ctag;

// ---- word FIFO: 16 x BUF_BITS FWFT ----
reg [BUF_BITS-1:0] wq [0:15];
reg [4:0]  wq_wp, wq_rp;
wire [4:0] wq_occ = wq_wp - wq_rp;
wire       wq_valid = (wq_occ != 5'd0);
wire [4:0] wq_free = 5'd16 - wq_occ;

// ---- beat intake: pack the *valid* bytes of each response beat into a
// contiguous word stream ----
// rd_rsp_be_i marks which bytes of a beat belong to the frame (a
// contiguous run of 1s starting at any lane 0..BEAT_BYTES-1). Unaligned
// read addresses produce leading zeros on the first beat of an op, and
// op lengths that are not a multiple of BUF_BYTES produce trailing zeros
// on the last beat (or both on a single-beat unaligned op). Each beat's
// masked bytes are right-shifted by its lowest set lane (`beat_lead`) so
// valid bytes always start at lane 0 before being appended into `acc`
// and emitted as full words; the frame's final partial word is zero
// padded and pushed once its last byte has arrived. One word per beat at
// most, hence BUF_BYTES == BEAT_BYTES (asserted above).
reg [BUF_BITS-1:0] acc;           // pending bytes, oldest in the LSBs
reg [4:0]          acc_n;         // 0 .. BUF_BYTES-1
reg [14:0]         bytes_in;      // valid frame bytes accepted so far
reg [13:0]         frame_bytes;   // STREAM command arg
reg                tail_done;     // the padded final word is already in wq

localparam BEAT_IDX_W = (BEAT_BYTES > 1) ? $clog2(BEAT_BYTES) : 1;

integer bi;
reg [4:0] beat_k;
always @(*) begin
    beat_k = 5'd0;
    for (bi = 0; bi < BEAT_BYTES; bi = bi + 1)
        if (rd_rsp_be_i[bi]) beat_k = beat_k + 5'd1;
end

integer bl;
reg [BEAT_IDX_W-1:0] beat_lead;
always @(*) begin
    beat_lead = {BEAT_IDX_W{1'b0}};
    for (bl = BEAT_BYTES - 1; bl >= 0; bl = bl - 1)
        if (rd_rsp_be_i[bl]) beat_lead = bl[BEAT_IDX_W-1:0];
end

wire [BUF_BITS-1:0] beat_data;
genvar gbm;
generate
for (gbm = 0; gbm < BEAT_BYTES; gbm = gbm + 1) begin : g_beat_mask
    assign beat_data[gbm*8 +: 8] = rd_rsp_be_i[gbm] ?
                                   rd_rsp_data_i[gbm*8 +: 8] : 8'h00;
end
endgenerate

wire [BUF_BITS-1:0]   beat_aligned = beat_data >> {beat_lead, 3'b000};
wire [2*BUF_BITS-1:0] cat = {{BUF_BITS{1'b0}}, acc}
                         | ({{BUF_BITS{1'b0}}, beat_aligned} << {acc_n, 3'b000});
wire [4:0] cat_n    = acc_n + beat_k;
wire       cat_full = (cat_n >= BUF_BYTES);

// Beats past the frame end are engine residue and are never packed.
// frame_bytes only means something once the STREAM command has been
// taken, and a zero-length frame is rejected upstream, so 0 doubles as
// "not known yet" and lets early beats through unconditionally.
wire frame_known = (frame_bytes != 14'd0);
wire beat_take = beat_fire && !purge_on && !probe_active && !rd_rsp_err_i &&
                 (!frame_known || (bytes_in < frame_bytes));
wire tail_push = !tail_done && frame_known && (bytes_in == frame_bytes) &&
                 (acc_n != 5'd0) && (wq_free >= 5'd1);
assign rd_rsp_rdy = purge_on || probe_active || (wq_free >= 5'd1);

always @(posedge clk) begin
    if (rst) begin
        wq_wp <= 5'd0;
        wq_rp <= 5'd0;
        words_sent <= 11'd0;
        acc <= {BUF_BITS{1'b0}};
        acc_n <= 5'd0;
        bytes_in <= 15'd0;
        frame_bytes <= 14'd0;
        tail_done <= 1'b0;
    end else begin
        if (beat_take) begin
            bytes_in <= bytes_in + beat_k;
            if (cat_full) begin
                acc   <= cat[2*BUF_BITS-1:BUF_BITS];
                acc_n <= cat_n - BUF_BYTES;
            end else begin
                acc   <= cat[BUF_BITS-1:0];
                acc_n <= cat_n;
            end
        end
        // at most one word per cycle: the packed word, or the frame's
        // padded final word once its last byte has arrived
        if (beat_take && cat_full) begin
            wq[wq_wp[3:0]] <= cat[BUF_BITS-1:0];
            wq_wp <= wq_wp + 5'd1;
        end else if (tail_push) begin
            wq[wq_wp[3:0]] <= acc;      // zero padded above acc_n
            wq_wp <= wq_wp + 5'd1;
            acc_n <= 5'd0;
            tail_done <= 1'b1;
        end
        if (cmd_take && cmd_kind == CMD_STREAM) begin
            words_sent <= 11'd0;
            frame_bytes <= cmd_arg;
            tail_done <= 1'b0;
        end else if (stream_go && dat_fire) begin
            wq_rp <= wq_rp + 5'd1;
            words_sent <= words_sent + 11'd1;
        end
        // staged words beyond the frame end (or of an errored frame)
        // are dropped: pointer flush, memory contents don't-care
        if (stream_done || (beat_fire && rd_rsp_err_i && !probe_active)) begin
            wq_wp <= wq_rp;
            acc <= {BUF_BITS{1'b0}};
            acc_n <= 5'd0;
            bytes_in <= 15'd0;
            frame_bytes <= 14'd0;
        end
    end
end

// ---- ebuf dat stream ----
wire stream_go = stream_active && wq_valid && (words_sent < words_goal);
wire stream_done = stream_active && (words_sent == words_goal);
assign dat_valid = errbeat_active || stream_go;
assign dat_data  = errbeat_active ? {BUF_BITS{1'b0}} : wq[wq_rp[3:0]];
assign dat_last  = errbeat_active || (words_sent == words_goal - 11'd1);
assign dat_err   = errbeat_active;
assign dat_ctag  = frame_ctag;
wire dat_fire = dat_valid && dat_ready;

// ---- TX checksum over the packed ebuf stream ----
// Byte p is paired according to its parity relative to csum_start, so
// arbitrary gather splits, odd starts and odd frame lengths all produce
// the network-order 16-bit lane sum.
localparam TX_CS_SUM_W = 16 + $clog2(BUF_BYTES) + 1;
reg         frame_csum_en;
reg [7:0]   frame_csum_start;
reg [7:0]   frame_csum_off;
reg [13:0]  frame_len_cs;
reg [31:0]  tx_cs_acc;

wire [16*BUF_BYTES-1:0] tx_cs_byte;
genvar gcs;
generate
for (gcs = 0; gcs < BUF_BYTES; gcs = gcs + 1) begin : g_tx_csum
    wire [14:0] p = ({4'd0, words_sent} << BUF_LSB) + gcs;
    wire        in_range = (p >= {7'd0, frame_csum_start}) &&
                           (p < {1'b0, frame_len_cs});
    wire        rel_odd = p[0] ^ frame_csum_start[0];
    wire [7:0]  b = in_range ? dat_data[gcs*8 +: 8] : 8'h00;
    assign tx_cs_byte[gcs*16 +: 16] = !rel_odd ? {b, 8'h00} :
                                                {8'h00, b};
end
endgenerate

wire [TX_CS_SUM_W-1:0] cur_word_sum;
generate
if (BUF_BYTES == 16) begin : g_tx_cs_tree16
    // Four pairwise levels replace the serial 16-term carry chain.
    wire [8*17-1:0] sum_l1;
    wire [4*18-1:0] sum_l2;
    wire [2*19-1:0] sum_l3;
    wire [19:0]     sum_l4;
    for (gcs = 0; gcs < 8; gcs = gcs + 1) begin : g_l1
        assign sum_l1[gcs*17 +: 17] =
            {1'b0, tx_cs_byte[(2*gcs)*16 +: 16]} +
            {1'b0, tx_cs_byte[(2*gcs+1)*16 +: 16]};
    end
    for (gcs = 0; gcs < 4; gcs = gcs + 1) begin : g_l2
        assign sum_l2[gcs*18 +: 18] =
            {1'b0, sum_l1[(2*gcs)*17 +: 17]} +
            {1'b0, sum_l1[(2*gcs+1)*17 +: 17]};
    end
    for (gcs = 0; gcs < 2; gcs = gcs + 1) begin : g_l3
        assign sum_l3[gcs*19 +: 19] =
            {1'b0, sum_l2[(2*gcs)*18 +: 18]} +
            {1'b0, sum_l2[(2*gcs+1)*18 +: 18]};
    end
    assign sum_l4 = {1'b0, sum_l3[18:0]} +
                    {1'b0, sum_l3[19 +: 19]};
    assign cur_word_sum = {{(TX_CS_SUM_W-20){1'b0}}, sum_l4};
end else begin : g_tx_cs_tree_other
    reg [TX_CS_SUM_W-1:0] serial_sum;
    integer tci;
    always @(*) begin
        serial_sum = {TX_CS_SUM_W{1'b0}};
        for (tci = 0; tci < BUF_BYTES; tci = tci + 1)
            serial_sum = serial_sum + tx_cs_byte[tci*16 +: 16];
    end
    assign cur_word_sum = serial_sum;
end
endgenerate

wire [31:0] tx_cs_total = tx_cs_acc + cur_word_sum;
wire [16:0] tx_cs_fold1 = tx_cs_total[15:0] + tx_cs_total[31:16];
wire [16:0] tx_cs_fold2 = {1'b0, tx_cs_fold1[15:0]} + tx_cs_fold1[16];
wire [15:0] tx_cs_folded = tx_cs_fold2[15:0] + tx_cs_fold2[16];
wire [15:0] tx_cs_inverted = ~tx_cs_folded;
wire [15:0] tx_cs_final = (tx_cs_inverted == 16'h0000) ? 16'hFFFF :
                                                           tx_cs_inverted;

assign dat_hdr_vld = {2{!errbeat_active && frame_csum_en}};
assign dat_hdr_off = {6'd0, frame_csum_start} + {6'd0, frame_csum_off};
reg [15:0] dat_hdr_q;
assign dat_hdr = dat_hdr_q;

// Register the final value locally. ebuf samples the late value in its
// following alc stage, so the checksum fold is not a cross-module path into
// ebuf's capture register. dat_hdr_q and its valid remain stable for that
// cycle, until the next frame's PHV is accepted.
always @(posedge clk) begin
    if (rst)
        dat_hdr_q <= 16'd0;
    else if (dat_fire && dat_last)
        dat_hdr_q <= {tx_cs_final[7:0], tx_cs_final[15:8]};
end

always @(posedge clk) begin
    if (rst)
        tx_cs_acc <= 32'd0;
    else if ((cmd_take && cmd_kind == CMD_STREAM) ||
             (beat_fire && rd_rsp_err_i && !probe_active) ||
             stream_done)
        tx_cs_acc <= 32'd0;
    else if (stream_go && dat_fire)
        tx_cs_acc <= dat_last ? 32'd0 : tx_cs_total;
end

// ---- command execution ----
wire cmd_take;
wire errbeat_go = errbeat_active && dat_ready;
assign cmd_take = cmd_q_vld &&
    (cmd_kind == CMD_STREAM  ? (!stream_active && !errbeat_active) :
     cmd_kind == CMD_ERRBEAT ? (!errbeat_active && !stream_active) :
                               (!purge_armed));

always @(posedge clk) begin
    if (rst) begin
        cmd_wp <= 2'd0;
        cmd_rp <= 2'd0;
        stream_active <= 1'b0;
        errbeat_active <= 1'b0;
        purge_on <= 1'b0;
        purge_armed <= 1'b0;
        purge_target <= 7'd0;
        closes <= 7'd0;
        words_goal <= 11'd0;
        err_seen <= 1'b0;
        err_cause <= 3'd0;
        done_seq <= 4'd0;
    end else begin
        if (cmd_push) begin
            cmd_q[cmd_wp[0]] <= core_cmd_data;
            cmd_wp <= cmd_wp + 2'd1;
        end
        if (cmd_take) begin
            cmd_rp <= cmd_rp + 2'd1;
            case (cmd_kind)
            CMD_STREAM: begin
                words_goal <= (cmd_arg + (BUF_BYTES - 1)) >> BUF_LSB;
                // an already-seen error turns STREAM into a no-op
                stream_active <= !err_seen;
                if (err_seen) done_seq <= done_seq + 4'd1;
            end
            CMD_ERRBEAT: errbeat_active <= 1'b1;
            CMD_DISCARD: begin
                // the residue may already have landed while the core was
                // stalling on cpl: retire immediately when the close
                // count already covers the target
                if (closes == cmd_arg[6:0]) begin
                    purge_on <= 1'b0;
                    err_seen <= 1'b0;
                    closes <= 7'd0;
                    done_seq <= done_seq + 4'd1;
                end else begin
                    purge_target <= cmd_arg[6:0];
                    purge_armed <= 1'b1;
                end
            end
            default: ;
            endcase
        end
        // op closes count from frame start (reset on frame retirement);
        // probe closes are accounted in the probe FSM instead
        if (op_close && !probe_active)
            closes <= closes + 7'd1;
        // the err beat: stop the stream, drop staged data, start purge
        if (beat_fire && rd_rsp_err_i && !probe_active) begin
            if (!err_seen) err_cause <= rd_rsp_cause_i;
            err_seen <= 1'b1;
            purge_on <= 1'b1;
            if (stream_active) begin
                stream_active <= 1'b0;
                done_seq <= done_seq + 4'd1;
            end
        end
        // clean stream retirement also ends the frame's close counting
        if (stream_done) begin
            stream_active <= 1'b0;
            closes <= 7'd0;
            done_seq <= done_seq + 4'd1;
        end
        if (errbeat_go) begin
            errbeat_active <= 1'b0;
            done_seq <= done_seq + 4'd1;
        end
        // discard completion: every op of the frame has closed
        if (purge_armed && purge_on && op_close &&
            (closes + 7'd1 == purge_target)) begin
            purge_on <= 1'b0;
            purge_armed <= 1'b0;
            err_seen <= 1'b0;
            closes <= 7'd0;
            done_seq <= done_seq + 4'd1;
        end
    end
end

// frame tag and checksum metadata latch with the phv record
always @(posedge clk) begin
    if (rst) begin
        frame_ctag <= {CTAG_W{1'b0}};
        frame_csum_en <= 1'b0;
        frame_csum_start <= 8'd0;
        frame_csum_off <= 8'd0;
        frame_len_cs <= 14'd0;
    end else if (core_phv_valid && core_phv_ready) begin
        frame_ctag <= core_phv_data[CTAG_W-1:0];
        frame_csum_en <= core_phv_data[22];
        frame_csum_start <= core_phv_data[30:23];
        frame_csum_off <= core_phv_data[38:31];
        frame_len_cs <= core_phv_data[21:8];
    end
end

// ---- phv skid (1-deep) ----
reg [38:0] phv_q;
reg        phv_q_vld;
assign core_phv_ready = !phv_q_vld;
assign phv_valid = phv_q_vld;
assign phv_len   = phv_q[21:8];
assign phv_ctag  = phv_q[CTAG_W-1:0];
always @(posedge clk) begin
    if (rst) phv_q_vld <= 1'b0;
    else begin
        if (core_phv_valid && core_phv_ready)
            {phv_q, phv_q_vld} <= {core_phv_data, 1'b1};
        else if (phv_ready)
            phv_q_vld <= 1'b0;
    end
end

// ---- qid tracker: in-order per-record queue id for CQ routing ----
// The mover is single-frame-in-flight and emits exactly one completion per
// accepted record in order, so a FIFO pushed on record accept and popped on
// completion accept pairs each completion with its submission queue id.
localparam QF_AW = 5;
reg [QID_W-1:0] qid_fifo [0:(1<<QF_AW)-1];
reg [QF_AW:0]   qid_wp, qid_rp;
wire probe_take = rec_vld && probe_rec && probe_rdy;
wire qid_push = probe_take || core_rec_fire;
wire [QID_W-1:0] qid_val = probe_take ? rec_qid : sel_qid;
wire qid_pop;   // unified completion load (core or probe), see cpl skid
always @(posedge clk) begin
    if (rst) begin
        qid_wp <= {(QF_AW+1){1'b0}};
        qid_rp <= {(QF_AW+1){1'b0}};
    end else begin
        if (qid_push) qid_fifo[qid_wp[QF_AW-1:0]] <= qid_val;
        if (qid_push) qid_wp <= qid_wp + 1'b1;
        if (qid_pop)  qid_rp <= qid_rp + 1'b1;
    end
end
reg [QID_W-1:0] cpl_q_qid;
assign cpl_qid = cpl_q_qid;

// ---- cpl skid (1-deep) ----
reg [127:0] cpl_q;
reg         cpl_q_vld;
wire        probe_cpl_vld;
wire [127:0] probe_cpl_data;
wire        cpl_load = !cpl_q_vld && (probe_cpl_vld || core_cpl_valid);
assign core_cpl_ready = !cpl_q_vld && !probe_cpl_vld;
assign cpl_vld  = cpl_q_vld;
assign cpl_data = cpl_q;
always @(posedge clk) begin
    if (rst) begin
        cpl_q_vld <= 1'b0;
        cpl_q_qid <= {QID_W{1'b0}};
    end else begin
        if (cpl_load) begin
            cpl_q <= probe_cpl_vld ? probe_cpl_data : core_cpl_data;
            cpl_q_vld <= 1'b1;
            cpl_q_qid <= qid_fifo[qid_rp[QF_AW-1:0]];
        end else if (cpl_rdy)
            cpl_q_vld <= 1'b0;
    end
end

assign qid_pop = cpl_load;

// ---- AXI probe (cookie[31]=1 descriptors) ----
// Unified read/write probe ABI:
//   [63:0]    starting DMA address
//   [77:64]   size in bytes (clamped to 16..1024)
//   [103:96]  user tag
//   [111:104] lg2 count (count = 1 << min(lg2, 14))
//   [119:112] depth (clamped to 1..OPTAGS)
//   [120]     fixed_addr (1 = hold address fixed, 0 = stride by size)
//   [121]     relax (AXI DMA ordering hint)
//   [122]     is_write (0 = read via TX port, 1 = forward to RX write port)
//   [127]     probe = 1
// Completion record: addr = {bytes[63:32], cycles[31:0]}, len=0, cause/err
// from the first errored op. Runs only on an empty pipeline (ops_out==0).
localparam PR_IDLE = 3'd0, PR_RUN = 3'd1, PR_CPL = 3'd2,
           PR_WR_FWD = 3'd3, PR_WR_WAIT = 3'd4;
reg [2:0]  prb_state;
reg [63:0] prb_addr;
reg [10:0] prb_size;
reg [15:0] prb_count, prb_issued, prb_closed;
reg [5:0]  prb_depth;
reg        prb_fixed;
reg        prb_relax_r;
reg [31:0] prb_cookie;
reg [31:0] prb_bytes;
reg [31:0] prb_t0, prb_cycles;
reg        prb_started;
reg        prb_err;
reg [2:0]  prb_cause;
reg [31:0] cycle_cnt;
reg [127:0] prb_wr_data;

assign prb_relax = prb_relax_r;
wire probe_active = (prb_state != PR_IDLE);
assign probe_rdy = (prb_state == PR_IDLE) && (ops_out == 6'd0);
wire probe_fire = rec_vld && probe_rec && probe_rdy;

assign wr_prb_vld     = (prb_state == PR_WR_FWD);
assign wr_prb_data    = prb_wr_data;
assign wr_prb_cpl_rdy = (prb_state == PR_WR_WAIT) && !cpl_q_vld;

// issue into the shared req skid: room check + depth window
assign probe_push = (prb_state == PR_RUN) &&
                    (prb_issued < prb_count) &&
                    ((prb_issued - prb_closed) < {10'd0, prb_depth}) &&
                    (req_occ < 4'd8);
assign probe_req = {prb_size, prb_addr};

// completion record: addr = {bytes, cycles}, len=0, cause/err from the
// first errored read (synthetic err beats still close their op)
assign probe_cpl_vld = (prb_state == PR_CPL) ||
                       ((prb_state == PR_WR_WAIT) && wr_prb_cpl_vld);
assign probe_cpl_data = (prb_state == PR_WR_WAIT) ? wr_prb_cpl_data :
                        {prb_cookie,
                         1'b0, prb_err, 11'd0, prb_cause, 2'b00,
                         14'd0,
                         prb_bytes, prb_cycles};

wire [7:0]  prb_lg2_raw  = rec_data[111:104];   // cookie[15:8]
wire [7:0]  prb_dep_raw  = rec_data[119:112];   // cookie[23:16]
wire [13:0] prb_size_raw = rec_data[77:64];     // len[13:0] (16..1024)

always @(posedge clk) begin
    if (rst) begin
        cycle_cnt <= 32'd0;
        prb_state <= PR_IDLE;
        prb_addr <= 64'd0;
        prb_size <= 11'd0;
        prb_count <= 16'd0;
        prb_issued <= 16'd0;
        prb_closed <= 16'd0;
        prb_depth <= 6'd0;
        prb_fixed <= 1'b0;
        prb_relax_r <= 1'b0;
        prb_cookie <= 32'd0;
        prb_bytes <= 32'd0;
        prb_t0 <= 32'd0;
        prb_cycles <= 32'd0;
        prb_started <= 1'b0;
        prb_err <= 1'b0;
        prb_cause <= 3'd0;
        prb_wr_data <= 128'd0;
    end else begin
        cycle_cnt <= cycle_cnt + 32'd1;
        case (prb_state)
        PR_IDLE: if (probe_fire) begin
            if (rec_data[122]) begin
                prb_wr_data <= rec_data;
                prb_state <= PR_WR_FWD;
            end else begin
                prb_addr <= rec_data[63:0];
                prb_size <= (prb_size_raw > 14'd1024) ? 11'd1024 :
                            (prb_size_raw < 14'd16)   ? 11'd16 :
                                                        prb_size_raw[10:0];
                prb_count <= 16'd1 << ((prb_lg2_raw > 8'd14) ? 4'd14
                                                             : prb_lg2_raw[3:0]);
                prb_depth <= (prb_dep_raw == 8'd0) ? 6'd1 :
                             (prb_dep_raw > OPTAGS) ? OPTAGS
                                                    : prb_dep_raw[5:0];
                prb_fixed <= rec_data[120];
                prb_relax_r <= rec_data[121];
                prb_cookie <= rec_data[127:96];
                prb_issued <= 16'd0;
                prb_closed <= 16'd0;
                prb_started <= 1'b0;
                prb_err <= 1'b0;
                prb_cause <= 3'd0;
                prb_state <= PR_RUN;
            end
        end
        PR_RUN: begin
            if (probe_push) begin
                if (!prb_fixed)
                    prb_addr <= prb_addr + {53'd0, prb_size};
                prb_issued <= prb_issued + 16'd1;
            end
            if (req_pop && !prb_started) begin
                prb_t0 <= cycle_cnt;
                prb_started <= 1'b1;
            end
            if (op_close) begin
                prb_closed <= prb_closed + 16'd1;
                if (beat_fire && rd_rsp_err_i && !prb_err) begin
                    prb_err <= 1'b1;
                    prb_cause <= rd_rsp_cause_i;
                end
                if (prb_closed + 16'd1 == prb_count) begin
                    prb_cycles <= cycle_cnt - prb_t0;
                    prb_bytes <= {16'd0, prb_count} * {21'd0, prb_size};
                    prb_state <= PR_CPL;
                end
            end
        end
        PR_CPL: if (cpl_load)               // completion accepted
            prb_state <= PR_IDLE;
        PR_WR_FWD: if (wr_prb_rdy)
            prb_state <= PR_WR_WAIT;
        PR_WR_WAIT: if (wr_prb_cpl_vld && wr_prb_cpl_rdy)
            prb_state <= PR_IDLE;
        default: prb_state <= PR_IDLE;
        endcase
    end
end

// ---- status word (always valid; see DSLX header for the layout) ----
assign sts = {6'd0, err_cause, err_seen, done_seq, cmd_q_ok, req_skid_ok};

// ---- debug tap (read-only) ----
assign dbg_o = {tag_free, req_q_vld, rd_rsp_last_i, rd_rsp_rdy, rd_rsp_vld,
                rd_req_rdy, rd_req_vld, cmd_q_ok, req_skid_ok, req_occ,
                ops_out[4:0],   // truncated: debug tap only
                err_cause, err_seen};

assign busy = stream_active | errbeat_active | purge_on;

assign idle = !busy && (req_occ == 4'd0) && (cmd_occ == 2'd0) &&
              (ops_out == 6'd0) && !phv_q_vld && !probe_active &&
              (wq_occ == 5'd0) && (acc_n == 5'd0);

endmodule
`default_nettype wire
