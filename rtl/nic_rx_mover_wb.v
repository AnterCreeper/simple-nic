`timescale 1ns / 1ps
`default_nettype none
// nic_rx_mover_wb.v — RX data mover, DSLX-core variant.
//
// Same ports and frame flow as the legacy hand-written mover (pair an
// ibuf frame with an SQ1 free buffer, stream the frame out of ibuf one
// 128B block at a time, post window beats on the dma-engine write port,
// complete on CQ1 after the LAST op's write response so posted-write
// ordering gives flag-after-data). The control plane is the XLS-generated
// nic_rx_mover_core (see nic_rx_mover_core.x); this wrapper owns the data
// plane:
//
//   - the ibuf block-request loop (one request outstanding, the same
//     pacing as the legacy mover),
//   - the rdat word FIFO and the BUF_BYTES->BEAT_BYTES packer with
//     per-op byte-enable/last generation (the legacy module gathered a
//     whole 128B window in FFs per op; the word FIFO + combinational
//     packer streams instead and overlaps the next block's gather with
//     the current op's writes),
//   - op release gating: an op's beats reach the engine only after the
//     engine accepted the matching wr_req (reqs and OP commands pair in
//     issue order; the wrapper tracks them with two counters),
//   - the misaligned-buffer discard: the block loop drains and drops the
//     frame, and the FRAME command retires when the drain completes,
//   - the sticky misalign flag (MALIGN command).
//
// Seam contract: see the DSLX header. req_ok/cmd_ok are margin-accounted
// (the core may have up to 4 sends in the pipeline feedback window);
// done_seq retires every command exactly once in issue order.

module nic_rx_mover_wb #
(
    parameter BEAT_BYTES = 16,  // DMA beat width; power of two, <= 128
    parameter BUF_BYTES  = 32,  // ibuf-side word width; power of two, divides BEAT_BYTES
    parameter CTAG_W     = 7,   // ibuf block-slot id width
    parameter QID_W      = 2    // submission-queue id width (CQ routing)
)
(
    input  wire         clk,
    input  wire         rst,

    // SQ1 free-buffer record (demuxed upstream)
    input  wire         rec_vld,
    output wire         rec_rdy,
    input  wire [127:0] rec_data,
    input  wire [QID_W-1:0] rec_qid,

    // ibuf read side
    input  wire         phv_valid,
    output wire         phv_ready,
    input  wire [CTAG_W-1:0] phv_ctag,
    input  wire [13:0]  phv_len,
    input  wire [399:0] phv_hdr,
    input  wire [49:0]  phv_hdr_vld,
    output reg          req_valid,
    input  wire         req_ready,
    output reg  [CTAG_W-1:0] req_ctag,
    input  wire         rdat_valid,
    output wire         rdat_ready,
    input  wire [BUF_BYTES*8-1:0] rdat_data,
    input  wire         rdat_last,

    // dma-engine write port (window beats)
    output wire [63:0]  wr_req_addr_o,
    output wire [10:0]  wr_req_len_o,
    output wire         wr_req_relax_o,
    output wire         wr_req_vld,
    input  wire         wr_req_rdy,
    output wire [BEAT_BYTES*8-1:0] wr_dat_data_o,
    output wire [BEAT_BYTES-1:0]   wr_dat_be_o,
    output wire         wr_dat_last_o,
    output wire         wr_dat_vld,
    input  wire         wr_dat_rdy,
    input  wire         wr_rsp_err_i,
    input  wire [2:0]   wr_rsp_cause_i,
    input  wire         wr_rsp_vld,
    output wire         wr_rsp_rdy,

    // CQ1 completion record
    output wire         cpl_vld,
    input  wire         cpl_rdy,
    output wire [127:0] cpl_data,
    output wire [QID_W-1:0] cpl_qid,

    // PHV-time flow steering: built-in L3/L4 symmetric Toeplitz or four
    // programmable 32-bit extraction windows. The preferred queue is used
    // only when it already has a buffer; otherwise round-robin fallback
    // preserves liveness and every scatter segment retains the same qid.
    input  wire [27:0]  steer_ctrl_i,
    input  wire [4*9-1:0]  steer_off_i,    // {en[8], off[7:0]} x4
    input  wire [4*32-1:0] steer_mask_i,
    output wire [31:0]  rss_fallback_cnt,

    // sticky misalignment indication -> ERR_MISC[1]
    output reg          misalign,

    // a frame is in progress: the host must not sink the SQ record stream
    // or reset anything until this drops (a half-drained frame would be
    // spliced across two buffers, and its ibuf blocks would never return)
    output wire         busy,

    // nothing in flight *and* no free-buffer record held. `busy` alone is
    // not enough to gate a ring REINIT: records fetched from the SQ rings
    // sit in the per-queue FIFOs until a frame consumes them, and on an
    // idle link no frame comes. REINITing under them leaves the mover
    // completing buffers the host has already recycled — measured as RX
    // wedged after pause + re-arm with the rings drained and no completions.
    output wire         idle,

    // discard the records the per-queue FIFOs are holding. The host asserts
    // this through the pause control once the mover has gone idle, so the
    // pair's sink and the mover's own FIFO drain together: a ring REINIT
    // then never runs under records the mover still owns. Without it a
    // re-armed pair serves every frame out of stale records — the driver
    // discards those completions, so no repost ever happens and RX stays
    // dead (measured after a pause/resume with the deep FIFOs).
    // write-probe sideband from nic_tx_mover_wb (unified TXQ0 probe ABI)
    input  wire         wr_prb_vld,
    output wire         wr_prb_rdy,
    input  wire [127:0] wr_prb_data,
    output wire         wr_prb_cpl_vld,
    input  wire         wr_prb_cpl_rdy,
    output wire [127:0] wr_prb_cpl_data,

    input  wire         flush,
    output wire [31:0]  flush_cnt
);

localparam BEAT_BITS = BEAT_BYTES * 8;
localparam BUF_BITS  = BUF_BYTES * 8;
localparam BUF_LSB   = $clog2(BUF_BYTES);
localparam WPB       = 128 / BUF_BYTES;          // words per 128B block
localparam WPBEAT    = BEAT_BYTES / BUF_BYTES;   // words per beat

initial begin
    if (BEAT_BYTES < 1 || BEAT_BYTES > 128 || (BEAT_BYTES & (BEAT_BYTES-1)) != 0)
        $fatal(1, "BEAT_BYTES must be a power of two in 1..128");
    if (BUF_BYTES < 1 || (BUF_BYTES & (BUF_BYTES-1)) != 0 ||
        (BEAT_BYTES % BUF_BYTES) != 0 || (128 % BUF_BYTES) != 0)
        $fatal(1, "BUF_BYTES must be a power of two dividing BEAT_BYTES and 128");
    if (WPBEAT != 1 && WPBEAT != 2)
        $fatal(1, "this packer supports BEAT_BYTES == BUF_BYTES or 2*BUF_BYTES");
end

// ---- free-buffer FIFOs: one per submission queue (supplied seam, FWFT
// show-ahead) ----
// A completion must name the queue its buffer came from: the driver
// reposts on that queue's ring and accounts its page pool there. With one
// shared FIFO the completion qid was free to be anything, which is what
// let the hash steer it away from the buffer's own queue and left the
// driver unable to find the page (measured: turning on rx-flow-hash killed
// RX and made TX sends fail).
//
// The PHV now carries frame bytes 12..61, so queue selection can hash the
// header before the core takes any buffer. A missing preferred queue never
// stalls the frame: the normal round-robin pick supplies the fallback.
localparam NQ = (1 << QID_W);

wire        core_phv_ready, core_rec_ready;
wire [NQ-1:0]     qf_in_rdy, qf_out_vld;
wire [NQ*128-1:0] qf_out_bus;
reg              sel_vld;
reg [QID_W-1:0]  sel_qid;
reg [QID_W-1:0]  rr_qid;

genvar gq;
generate
for (gq = 0; gq < NQ; gq = gq + 1) begin : g_rxfifo
    nic_rx_rec_fifo fifo (
        .clk(clk), .rst_n(~rst),
        .in_valid(rec_vld && (rec_qid == gq[QID_W-1:0])),
        .in_ready(qf_in_rdy[gq]),
        .in_data(rec_data),
        .out_valid(qf_out_vld[gq]),
        .out_ready(flush || (sel_vld && (sel_qid == gq[QID_W-1:0]) &&
                             core_rec_ready)),
        .out_data(qf_out_bus[gq*128 +: 128])
    );
end
endgenerate
assign rec_rdy = qf_in_rdy[rec_qid];

// round-robin pick over the non-empty queues, starting at rr_qid
wire          any_vld = |qf_out_vld;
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

// The queue is chosen once per frame, when the core takes the PHV. Until a
// queue has a buffer the PHV waits, which is the same backpressure the
// shared FIFO used to apply one stage later.
wire phv_fire = phv_valid && phv_ready;

// Header bytes arrive in frame-offset order from ibuf's four extraction
// rules. Classification is captured with the PHV and carried on every
// completion segment of the frame.
wire        outer_ok = (phv_hdr_vld[1:0] == 2'b11);
wire [15:0] outer_etype_w = {phv_hdr[7:0], phv_hdr[15:8]};
wire [15:0] inner_etype_w = {phv_hdr[39:32], phv_hdr[47:40]};
wire        vlan_present_w = outer_ok &&
                             (outer_etype_w == 16'h8100 ||
                              outer_etype_w == 16'h88A8);
wire untagged_ipv4_w = outer_ok && outer_etype_w == 16'h0800 &&
                       phv_hdr_vld[2] && phv_hdr_vld[11] &&
                       phv_hdr[23:20] == 4'd4 && phv_hdr[19:16] >= 4'd5 &&
                       phv_len >= 14'd34;
wire untagged_ipv6_w = outer_ok && outer_etype_w == 16'h86DD &&
                       phv_hdr_vld[2] && phv_hdr_vld[8] &&
                       phv_hdr[23:20] == 4'd6 && phv_len >= 14'd54;
wire vlan_ipv4_w = vlan_present_w && phv_hdr_vld[5:4] == 2'b11 &&
                   inner_etype_w == 16'h0800 && phv_hdr_vld[6] &&
                   phv_hdr_vld[15] && phv_hdr[55:52] == 4'd4 &&
                   phv_hdr[51:48] >= 4'd5 && phv_len >= 14'd38;
wire vlan_ipv6_w = vlan_present_w && phv_hdr_vld[5:4] == 2'b11 &&
                   inner_etype_w == 16'h86DD && phv_hdr_vld[6] &&
                   phv_hdr_vld[12] && phv_hdr[55:52] == 4'd6 &&
                   phv_len >= 14'd58;
wire hdr_parsed_w = untagged_ipv4_w || untagged_ipv6_w ||
                    vlan_ipv4_w || vlan_ipv6_w;
wire [1:0] l3_type_w = (untagged_ipv4_w || vlan_ipv4_w) ? 2'd1 :
                       (untagged_ipv6_w || vlan_ipv6_w) ? 2'd2 : 2'd0;
wire [7:0] l4_raw_w = untagged_ipv4_w ? phv_hdr[11*8 +: 8] :
                      untagged_ipv6_w ? phv_hdr[8*8 +: 8] :
                      vlan_ipv4_w ? phv_hdr[15*8 +: 8] :
                      vlan_ipv6_w ? phv_hdr[12*8 +: 8] : 8'd0;
wire [2:0] l4_code_w = !hdr_parsed_w ? 3'd0 :
                       (l4_raw_w == 8'd6) ? 3'd1 :
                       (l4_raw_w == 8'd17) ? 3'd2 :
                       (l4_raw_w == 8'd1 || l4_raw_w == 8'd58) ? 3'd3 : 3'd0;

// ---- symmetric Toeplitz RSS over the PHV header ----
// Shift the selected L3 header to byte zero. Untagged L3 starts at
// extracted byte 2 and single-VLAN L3 at byte 6; all following indices
// are therefore protocol-relative and shared by both frame formats.
wire        rss_ip4 = untagged_ipv4_w || vlan_ipv4_w;
wire        rss_ip6 = untagged_ipv6_w || vlan_ipv6_w;
wire [399:0] rss_l3 = phv_hdr >> (vlan_present_w ? 48 : 16);
wire [49:0]  rss_l3_vld = phv_hdr_vld >> (vlan_present_w ? 6 : 2);
wire        rss_tcpudp = (l4_code_w == 3'd1) || (l4_code_w == 3'd2);
wire        rss_default = (steer_ctrl_i[27:4] == 24'd0);
wire [3:0] rss_cfg_mask = rss_ip4 ?
                         ((l4_code_w == 3'd1) ? steer_ctrl_i[7:4] :
                          (l4_code_w == 3'd2) ? steer_ctrl_i[11:8] :
                                                steer_ctrl_i[23:20]) :
                         rss_ip6 ?
                         ((l4_code_w == 3'd1) ? steer_ctrl_i[15:12] :
                          (l4_code_w == 3'd2) ? steer_ctrl_i[19:16] :
                                                steer_ctrl_i[27:24]) : 4'd0;
wire [3:0] rss_eff_mask = rss_default ?
                         ((rss_ip4 || rss_ip6) ?
                          (rss_tcpudp ? 4'b1111 : 4'b0011) : 4'd0) :
                         rss_cfg_mask;

wire [15:0] rss_ip4_src = {rss_l3[12*8 +: 8], rss_l3[13*8 +: 8]} ^
                          {rss_l3[14*8 +: 8], rss_l3[15*8 +: 8]};
wire [15:0] rss_ip4_dst = {rss_l3[16*8 +: 8], rss_l3[17*8 +: 8]} ^
                          {rss_l3[18*8 +: 8], rss_l3[19*8 +: 8]};
wire [15:0] rss_ip6_src = {rss_l3[8*8 +: 8], rss_l3[9*8 +: 8]} ^
                          {rss_l3[10*8 +: 8], rss_l3[11*8 +: 8]} ^
                          {rss_l3[12*8 +: 8], rss_l3[13*8 +: 8]} ^
                          {rss_l3[14*8 +: 8], rss_l3[15*8 +: 8]} ^
                          {rss_l3[16*8 +: 8], rss_l3[17*8 +: 8]} ^
                          {rss_l3[18*8 +: 8], rss_l3[19*8 +: 8]} ^
                          {rss_l3[20*8 +: 8], rss_l3[21*8 +: 8]} ^
                          {rss_l3[22*8 +: 8], rss_l3[23*8 +: 8]};
wire [15:0] rss_ip6_dst = {rss_l3[24*8 +: 8], rss_l3[25*8 +: 8]} ^
                          {rss_l3[26*8 +: 8], rss_l3[27*8 +: 8]} ^
                          {rss_l3[28*8 +: 8], rss_l3[29*8 +: 8]} ^
                          {rss_l3[30*8 +: 8], rss_l3[31*8 +: 8]} ^
                          {rss_l3[32*8 +: 8], rss_l3[33*8 +: 8]} ^
                          {rss_l3[34*8 +: 8], rss_l3[35*8 +: 8]} ^
                          {rss_l3[36*8 +: 8], rss_l3[37*8 +: 8]} ^
                          {rss_l3[38*8 +: 8], rss_l3[39*8 +: 8]};
wire rss_src_vld = rss_ip6 ? (&rss_l3_vld[23:8]) : (&rss_l3_vld[15:12]);
wire rss_dst_vld = rss_ip6 ? (&rss_l3_vld[39:24]) : (&rss_l3_vld[19:16]);
wire rss_l3_vld_ok = (!rss_eff_mask[0] || rss_src_vld) &&
                     (!rss_eff_mask[1] || rss_dst_vld);

wire rss_ip4_l4_ok = (rss_l3[3:0] == 4'd5) &&
                     ({rss_l3[6*8 +: 6], rss_l3[7*8 +: 8]} == 14'd0) &&
                     rss_tcpudp;
wire rss_l4_ok = rss_ip4 ? rss_ip4_l4_ok : rss_tcpudp;
wire rss_sport_vld = rss_ip6 ? (&rss_l3_vld[41:40]) :
                               (&rss_l3_vld[21:20]);
wire rss_dport_vld = rss_ip6 ? (&rss_l3_vld[43:42]) :
                               (&rss_l3_vld[23:22]);
wire [15:0] rss_sport = rss_ip6 ?
                        {rss_l3[40*8 +: 8], rss_l3[41*8 +: 8]} :
                        {rss_l3[20*8 +: 8], rss_l3[21*8 +: 8]};
wire [15:0] rss_dport = rss_ip6 ?
                        {rss_l3[42*8 +: 8], rss_l3[43*8 +: 8]} :
                        {rss_l3[22*8 +: 8], rss_l3[23*8 +: 8]};
wire rss_sport_inc = rss_l4_ok && rss_eff_mask[2] && rss_sport_vld;
wire rss_dport_inc = rss_l4_ok && rss_eff_mask[3] && rss_dport_vld;
wire rss_l4_only_ok = (|rss_eff_mask[1:0]) ||
                      !(|rss_eff_mask[3:2]) ||
                      (rss_sport_inc || rss_dport_inc);
wire [15:0] mode0_fold16 =
    (rss_eff_mask[0] ? (rss_ip6 ? rss_ip6_src : rss_ip4_src) : 16'd0) ^
    (rss_eff_mask[1] ? (rss_ip6 ? rss_ip6_dst : rss_ip4_dst) : 16'd0) ^
    (rss_sport_inc ? rss_sport : 16'd0) ^
    (rss_dport_inc ? rss_dport : 16'd0);
wire mode0_valid = hdr_parsed_w && (rss_eff_mask != 4'd0) &&
                   rss_l3_vld_ok && rss_l4_only_ok;

// Programmable 32-bit little-endian extraction windows.
wire [7:0] ex0_off = steer_off_i[7:0];
wire [7:0] ex1_off = steer_off_i[16:9];
wire [7:0] ex2_off = steer_off_i[25:18];
wire [7:0] ex3_off = steer_off_i[34:27];
wire [399:0] ex0_hdr = phv_hdr >> ((ex0_off - 8'd12) * 8);
wire [399:0] ex1_hdr = phv_hdr >> ((ex1_off - 8'd12) * 8);
wire [399:0] ex2_hdr = phv_hdr >> ((ex2_off - 8'd12) * 8);
wire [399:0] ex3_hdr = phv_hdr >> ((ex3_off - 8'd12) * 8);
wire [49:0] ex0_vld = phv_hdr_vld >> (ex0_off - 8'd12);
wire [49:0] ex1_vld = phv_hdr_vld >> (ex1_off - 8'd12);
wire [49:0] ex2_vld = phv_hdr_vld >> (ex2_off - 8'd12);
wire [49:0] ex3_vld = phv_hdr_vld >> (ex3_off - 8'd12);
wire [31:0] ex0_word = ex0_hdr[31:0] & steer_mask_i[31:0];
wire [31:0] ex1_word = ex1_hdr[31:0] & steer_mask_i[63:32];
wire [31:0] ex2_word = ex2_hdr[31:0] & steer_mask_i[95:64];
wire [31:0] ex3_word = ex3_hdr[31:0] & steer_mask_i[127:96];
wire ex0_hit = steer_off_i[8] && ex0_off >= 8'd12 && ex0_off <= 8'd58 &&
               (&ex0_vld[3:0]);
wire ex1_hit = steer_off_i[17] && ex1_off >= 8'd12 && ex1_off <= 8'd58 &&
               (&ex1_vld[3:0]);
wire ex2_hit = steer_off_i[26] && ex2_off >= 8'd12 && ex2_off <= 8'd58 &&
               (&ex2_vld[3:0]);
wire ex3_hit = steer_off_i[35] && ex3_off >= 8'd12 && ex3_off <= 8'd58 &&
               (&ex3_vld[3:0]);
wire [15:0] mode1_fold16 =
    (ex0_hit ? (ex0_word[31:16] ^ ex0_word[15:0]) : 16'd0) ^
    (ex1_hit ? (ex1_word[31:16] ^ ex1_word[15:0]) : 16'd0) ^
    (ex2_hit ? (ex2_word[31:16] ^ ex2_word[15:0]) : 16'd0) ^
    (ex3_hit ? (ex3_word[31:16] ^ ex3_word[15:0]) : 16'd0);
wire mode1_valid = ex0_hit || ex1_hit || ex2_hit || ex3_hit;

wire [15:0] rss_fold16 = steer_ctrl_i[1] ? mode1_fold16 : mode0_fold16;
wire [1:0] hash_qid = {^(rss_fold16 & 16'h9B56),
                       ^(rss_fold16 & 16'h36AD)};
wire steer_valid = steer_ctrl_i[0] &&
                   (steer_ctrl_i[1] ? mode1_valid : mode0_valid);
wire steer_hit = steer_valid && qf_out_vld[hash_qid];
wire steer_fallback = steer_valid && !qf_out_vld[hash_qid];
wire [QID_W-1:0] chosen_qid = steer_hit ? hash_qid : pick;

reg [31:0] rss_fallback_cnt_r;
assign rss_fallback_cnt = rss_fallback_cnt_r;
always @(posedge clk) begin
    if (rst)
        rss_fallback_cnt_r <= 32'd0;
    else if (phv_fire && steer_fallback)
        rss_fallback_cnt_r <= rss_fallback_cnt_r + 32'd1;
end

reg        frm_hdr_parsed;
reg [1:0]  frm_l3_type;
reg        frm_vlan_present;
reg [2:0]  frm_l4_code;
reg [15:0] frm_outer_etype;
reg [15:0] frm_inner_etype;
reg [7:0]  frm_l4_raw;

always @(posedge clk) begin
    if (rst) begin
        frm_hdr_parsed <= 1'b0;
        frm_l3_type <= 2'd0;
        frm_vlan_present <= 1'b0;
        frm_l4_code <= 3'd0;
        frm_outer_etype <= 16'd0;
        frm_inner_etype <= 16'd0;
        frm_l4_raw <= 8'd0;
    end else if (phv_fire) begin
        frm_hdr_parsed <= hdr_parsed_w;
        frm_l3_type <= l3_type_w;
        frm_vlan_present <= vlan_present_w;
        frm_l4_code <= l4_code_w;
        frm_outer_etype <= outer_etype_w;
        frm_inner_etype <= vlan_present_w ? inner_etype_w : 16'd0;
        frm_l4_raw <= hdr_parsed_w ? l4_raw_w : 8'd0;
    end
end

always @(posedge clk) begin
    if (rst) begin
        sel_vld <= 1'b0;
        sel_qid <= {QID_W{1'b0}};
        rr_qid  <= {QID_W{1'b0}};
    end else if (phv_fire) begin
        sel_vld <= 1'b1;
        sel_qid <= chosen_qid;
        if (!steer_hit)
            rr_qid <= pick + 1'b1;
    end
end

assign phv_ready      = core_phv_ready && any_vld;
wire [127:0] buf_out       = qf_out_bus[sel_qid*128 +: 128];
wire        buf_out_valid  = sel_vld && qf_out_vld[sel_qid] && !flush;
wire        buf_out_ready  = core_rec_ready;

// ---- frame header and free buffers are independent channels ----
// A scatter frame takes several buffers after one header. SQ/CQ are in
// order, so the core consumes exactly as many records as the frame needs
// and completes one per record. The record carries its buffer capacity in
// len[13:0] (0 = "any frame", what the legacy one-buffer-per-frame driver
// posts). DSLX phv field is {len[21:8], ctag[7:0]}; the physical ctag is
// CTAG_W bits, zero-extended into the 8-bit field.
wire [7:0]  phv_ctag8 = phv_ctag;
wire [21:0] phv_data  = {phv_len, phv_ctag8};

// ---- core ----
wire [74:0]  core_req_data;
wire         core_req_valid;
wire         core_req_ready;
wire [24:0]  core_cmd_data;
wire         core_cmd_valid;
wire         core_cmd_ready;
wire [127:0] core_cpl_data;
wire         core_cpl_valid;
wire         core_cpl_ready;
wire [15:0]  sts;

nic_rx_mover_core core (
    .clk(clk),
    .rst_n(~rst),
    ._phv_r_data(phv_data),
    ._phv_r_valid(phv_valid),
    ._phv_r_ready(core_phv_ready),
    ._rec_r_data(buf_out),
    ._rec_r_valid(buf_out_valid),
    ._rec_r_ready(core_rec_ready),
    ._sts_r_data(sts),
    ._sts_r_valid(1'b1),
    ._sts_r_ready(),
    ._req_s_data(core_req_data),
    ._req_s_valid(core_req_valid),
    ._req_s_ready(core_req_ready),
    ._cmd_s_data(core_cmd_data),
    ._cmd_s_valid(core_cmd_valid),
    ._cmd_s_ready(core_cmd_ready),
    ._cpl_s_data(core_cpl_data),
    ._cpl_s_valid(core_cpl_valid),
    ._cpl_s_ready(core_cpl_ready)
);

// ---- AXI write probe declarations (driven by sideband from tx_mover) ----
localparam PR_IDLE = 2'd0, PR_RUN = 2'd1, PR_CPL = 2'd2;
reg [1:0]  prb_state;
wire       probe_active = (prb_state != PR_IDLE);
wire       prb_req_vld;
wire [63:0] prb_addr_w;
wire [10:0] prb_size_w;
wire       prb_relax_w;
wire       prb_dat_vld;
wire [BEAT_BYTES*8-1:0] prb_dat_data_w;
wire [BEAT_BYTES-1:0]   prb_dat_be_w;
wire       prb_dat_last_w;
wire       prb_rsp_rdy;

// ---- wr_req skid: 8-deep FWFT of {len[10:0], addr[63:0]}; a pop also
// releases the oldest unreleased op (reqs and OP commands pair in global
// issue order across frames) ----
reg [74:0] req_q [0:7];
reg [3:0]  req_wp, req_rp;
wire [3:0] req_occ = req_wp - req_rp;
wire       req_skid_ok = (req_occ <= 4'd4);
assign core_req_ready = req_skid_ok;
wire       req_push = core_req_valid && req_skid_ok;
wire       req_pop  = !probe_active && (req_occ != 4'd0) && wr_req_rdy;
wire [74:0] req_head = req_q[req_rp[2:0]];
assign wr_req_addr_o  = probe_active ? prb_addr_w  : req_head[63:0];
assign wr_req_len_o   = probe_active ? prb_size_w  : req_head[74:64];
assign wr_req_relax_o = probe_active ? prb_relax_w : 1'b1;
assign wr_req_vld     = probe_active ? prb_req_vld : (req_occ != 4'd0);

reg [7:0] reqs_accepted;         // monotonic across frames (mod 256)
wire [7:0] reqs_acc_next = reqs_accepted + (req_pop ? 8'd1 : 8'd0);

always @(posedge clk) begin
    if (rst) begin
        req_wp <= 4'd0;
        req_rp <= 4'd0;
        reqs_accepted <= 8'd0;
    end else begin
        if (req_push) begin
            req_q[req_wp[2:0]] <= core_req_data;
            req_wp <= req_wp + 4'd1;
        end
        if (req_pop) begin
            req_rp <= req_rp + 4'd1;
            reqs_accepted <= reqs_accepted + 8'd1;
        end
    end
end

// ---- command queue: 8-deep FWFT of {kind[24:23], arg[22:0]} ----
localparam CMD_FRAME = 2'd0, CMD_OP = 2'd1, CMD_MALIGN = 2'd2;
reg [24:0] cmd_q [0:7];
reg [3:0]  cmd_wp, cmd_rp;
wire [3:0] cmd_occ = cmd_wp - cmd_rp;
wire       cmd_q_ok = (cmd_occ <= 4'd4);
assign core_cmd_ready = cmd_q_ok;
wire       cmd_push = core_cmd_valid && cmd_q_ok;
wire       cmd_q_vld = (cmd_occ != 4'd0);
wire [1:0]  cmd_kind = cmd_q[cmd_rp[2:0]][24:23];
wire [22:0] cmd_arg  = cmd_q[cmd_rp[2:0]][22:0];
reg         cmd_pop;

always @(posedge clk) begin
    if (rst) begin
        cmd_wp <= 4'd0;
        cmd_rp <= 4'd0;
    end else begin
        if (cmd_push) begin
            cmd_q[cmd_wp[2:0]] <= core_cmd_data;
            cmd_wp <= cmd_wp + 4'd1;
        end
        if (cmd_pop)
            cmd_rp <= cmd_rp + 4'd1;
    end
end

// ---- frame context ----
reg            frm_active;
reg            frm_discard;
reg [13:0]     frm_len;
reg [13:0]     frm_bytes_sent;

// a FRAME command at the head with no frame in flight starts a frame
// (latches context); the command itself retires immediately for a
// normal frame, or when the drain completes for a discard frame
wire frame_start = cmd_q_vld && cmd_kind == CMD_FRAME && !frm_active;
wire frm_drained = frm_active && frm_discard &&
                   (frm_requested == frm_len) && !gath_active && !req_valid;
// A normal frame must stay active until the block gather has fully drained
// (not just until its data ops retire): the ibuf streams the whole final
// block, so the last block's padding words keep arriving after the data is
// consumed. If frm_active dropped before gather drained, the next
// frame_start would reset frm_words_left while that padding is still
// streaming and capture it as the next frame's leading words (the 16-byte
// multi-frame shift). Hold frm_active until all frame bytes are sent AND
// gather has drained.
wire frm_normal_drained = frm_active && !frm_discard && !op_active &&
                          (frm_bytes_sent == frm_len) &&
                          (frm_requested == frm_len) && !gath_active &&
                          !req_valid;

// ---- rdat word FIFO: 32 x BUF_BITS FWFT ----
reg [BUF_BITS-1:0] wq [0:31];
reg [5:0]  wq_wp, wq_rp;
wire [5:0] wq_occ = wq_wp - wq_rp;
wire [5:0] wq_free = 6'd32 - wq_occ;

// ---- ibuf block-request loop (pipelined: up to 2 requests in flight) ----
// One-outstanding pacing cost ~2-3 idle cycles per 128B block
// (~6.9 B/cyc sustained), just under the 8 B/cyc line rate — invisible
// while the TX feed was throttled, but back-to-back line-rate frames
// (fast TX intake) filled the RX CDC and tore frames in sim. The ibuf
// streams queued requests back-to-back in request order, so issuing
// the next block's request during the current gather sustains a full
// word per cycle. blk_out counts accepted-but-ungathered blocks; the
// wq space check commits their worst-case WPB words ahead of time.
reg [1:0]  blk_out;              // accepted requests, gather not finished
wire       gath_active = (blk_out != 2'd0);
reg [4:0]  gath_idx;             // words gathered of the current block
reg [13:0] frm_requested;        // bytes covered by issued block requests
wire [13:0] frm_rem = frm_len - frm_requested;
wire [6:0] wq_commit = {1'b0, wq_occ} + (blk_out * WPB);   // + blk_out*WPB
wire       want_block = frm_active && !req_valid &&
                        (frm_requested < frm_len) &&
                        (frm_discard || (wq_commit + WPB <= 7'd32));
wire       rdat_fire = rdat_valid && rdat_ready;
wire       gath_done = gath_active && rdat_fire &&
                       (rdat_last || gath_idx == WPB-1);
assign rdat_ready = frm_active && gath_active &&
                    (frm_discard || wq_free > 6'd2);

always @(posedge clk) begin
    if (rst) begin
        req_valid <= 1'b0;
        blk_out <= 2'd0;
        gath_idx <= 5'd0;
        frm_requested <= 14'd0;
    end else begin
        if (want_block)
            req_valid <= 1'b1;
        else if (req_valid && req_ready)
            req_valid <= 1'b0;
        case ({req_valid && req_ready, gath_done})
        2'b10: blk_out <= blk_out + 2'd1;
        2'b01: blk_out <= blk_out - 2'd1;
        default: ;
        endcase
        if (req_valid && req_ready)
            frm_requested <= frm_requested +
                             ((frm_rem >= 14'd128) ? 14'd128 : frm_rem);
        if (gath_done)
            gath_idx <= 5'd0;
        else if (rdat_fire)
            gath_idx <= gath_idx + 5'd1;
        if (frame_start)
            frm_requested <= 14'd0;
    end
end

// ---- current op state ----
reg        op_active;
reg        op_req_ok;
reg [10:0] op_rem;               // bytes left in the current op (1..1024)
reg [7:0]  ops_started_tot;      // monotonic across frames (mod 256)
reg [4:0]  ops_started;          // ops started in current frame (for BRESP gate)
reg [10:0] frm_words_left;       // frame words not yet captured (the ibuf
                                 // streams the FULL final block; words past
                                 // ceil(frm_len/BUF_BYTES) are dropped)

localparam [10:0] BEAT_BYTES_U11 = BEAT_BYTES[10:0];
localparam [7:0]  BEAT_BYTES_U8  = BEAT_BYTES[7:0];
localparam [4:0]  WPBEAT_U5      = WPBEAT[4:0];

// full beats are WPBEAT words; only a buffer-tail or frame-tail beat can
// be partial (interior ops are <=1024B and 128B/1KiB-aligned)
wire       op_tail = (op_rem < BEAT_BYTES_U11);
wire [4:0] tail_words = {1'b0, op_rem[BUF_LSB +: 4]} +
                        {4'b0, |op_rem[BUF_LSB-1:0]};
wire [4:0] beat_words = op_tail ? tail_words : WPBEAT_U5;
wire [7:0] beat_bytes = op_tail ? op_rem[7:0] : BEAT_BYTES_U8;
wire       words_avail = (wq_occ >= {1'b0, beat_words});
wire       beat_vld_w = op_active && op_req_ok && words_avail && !frm_discard;
wire       beat_fire = !probe_active && beat_vld_w && wr_dat_rdy;

// byte-enable mask: low beat_bytes lanes
wire [BEAT_BYTES-1:0] beat_mask =
    ({BEAT_BYTES{1'b1}}) >> (BEAT_BYTES_U8 - beat_bytes);

assign wr_dat_vld    = probe_active ? prb_dat_vld : beat_vld_w;
generate
    if (WPBEAT == 1) begin : g_beat_one
        assign wr_dat_data_o = probe_active ? prb_dat_data_w : wq[wq_rp[4:0]];
    end else begin : g_beat_two
        assign wr_dat_data_o = probe_active ? prb_dat_data_w :
                               {wq[wq_rp[4:0] + 5'd1], wq[wq_rp[4:0]]};
    end
endgenerate
assign wr_dat_be_o   = probe_active ? prb_dat_be_w   : beat_mask;
assign wr_dat_last_o = probe_active ? prb_dat_last_w :
                       (op_rem == {3'b0, beat_bytes});

wire op_done = beat_fire && wr_dat_last_o;

// op start: head OP command with no op in flight. The command stays
// queued until its data completes (it retires on op_done).
wire op_start = cmd_q_vld && cmd_kind == CMD_OP && !op_active;

always @(posedge clk) begin
    if (rst) begin
        op_active <= 1'b0;
        op_req_ok <= 1'b0;
        op_rem <= 11'd0;
        ops_started_tot <= 8'd0;
        ops_started <= 5'd0;
        frm_bytes_sent <= 14'd0;
        wq_wp <= 6'd0;
        wq_rp <= 6'd0;
        frm_words_left <= 11'd0;
    end else begin
        // word capture (dropped in discard mode, and past the frame's
        // last word — the ibuf pads the final block to 16 words)
        if (rdat_fire) begin
            if (frm_words_left != 11'd0) begin
                frm_words_left <= frm_words_left - 11'd1;
                if (!frm_discard) begin
                    wq[wq_wp[4:0]] <= rdat_data;
                    wq_wp <= wq_wp + 6'd1;
                end
            end
        end
        if (frame_start) begin
            frm_words_left <= {3'b0, cmd_arg[13:BUF_LSB]} +
                              {10'b0, |cmd_arg[BUF_LSB-1:0]};
            ops_started <= 5'd0;
            frm_bytes_sent <= 14'd0;
        end
        // op lifecycle (global reqs_accepted vs ops_started_tot pairing)
        if (op_start) begin
            op_active <= 1'b1;
            op_rem <= cmd_arg[10:0];
            op_req_ok <= (reqs_acc_next != ops_started_tot);
            ops_started_tot <= ops_started_tot + 8'd1;
            ops_started <= ops_started + 5'd1;
        end else begin
            if (op_active && !op_req_ok && (reqs_acc_next == ops_started_tot))
                op_req_ok <= 1'b1;
            if (op_done)
                op_active <= 1'b0;
        end
        // beat consumption
        if (beat_fire) begin
            wq_rp <= wq_rp + {1'b0, beat_words};
            op_rem <= op_rem - {3'b0, beat_bytes};
            frm_bytes_sent <= frm_bytes_sent + {6'b0, beat_bytes};
        end
    end
end

// ---- command retire (FIFO order, each retires exactly once) ----
always @* begin
    cmd_pop = 1'b0;
    if (cmd_q_vld) begin
        case (cmd_kind)
        CMD_FRAME:  cmd_pop = (frame_start && !cmd_arg[22]) ||
                              (frm_active && frm_drained);
        CMD_OP:     cmd_pop = op_done;
        default:    cmd_pop = 1'b1;   // MALIGN
        endcase
    end
end

reg [3:0] done_seq;

always @(posedge clk) begin
    if (rst) begin
        frm_active <= 1'b0;
        frm_discard <= 1'b0;
        frm_len <= 14'd0;
        req_ctag <= {CTAG_W{1'b0}};
        misalign <= 1'b0;
        done_seq <= 4'd0;
    end else begin
        if (frame_start) begin
            frm_active <= 1'b1;
            frm_discard <= cmd_arg[22];
            frm_len <= cmd_arg[13:0];
            req_ctag <= cmd_arg[14 +: CTAG_W];
        end
        if (cmd_pop) begin
            done_seq <= done_seq + 4'd1;
            case (cmd_kind)
            CMD_FRAME: begin
                if (frm_active && frm_drained)
                    frm_active <= 1'b0;    // discard drain finished
            end
            CMD_OP: begin
                // frm_active is NOT cleared here; see frm_normal_drained
                // below (must also wait for the block gather to drain)
            end
            default: misalign <= 1'b1;     // MALIGN: sticky
            endcase
        end
        // normal frame retires only once all frame bytes are sent AND the
        // block gather has drained (see frm_normal_drained above)
        if (frm_normal_drained)
            frm_active <= 1'b0;
    end
end

// ---- completion queue id ----
// Every record of the frame in flight comes from sel_qid, so a completion
// simply reports it (one completion per record, in order).
reg [QID_W-1:0] cpl_q_qid;
assign cpl_qid = cpl_q_qid;

// ---- RX checksum (CHECKSUM_COMPLETE) accumulator ----
// Ones-complement big-endian 16-bit lane sum over frame bytes
// [14, frm_len) on the captured word stream (14 = Ethernet header;
// the stack wants the sum from the network header on). The folded RAW
// sum (NO complement — CHECKSUM_COMPLETE carries the partial sum)
// rides to the host in completion addr[15:0] with addr[16] as valid.
// VLAN frames also sum from byte 14 (the tag), exactly as required by
// CHECKSUM_COMPLETE; the PHV classification occupies the remaining
// completion-address metadata bits.
localparam CSL = BUF_BYTES / 2;
// Per-word lane sum needs 16 + log2(CSL) bits: 18 was exactly enough
// for the 4 lanes of an 8B word and overflows at 8 lanes (8*0xFFFF =
// 0x7FFF8), which silently corrupted the checksum at BUF_BYTES=16.
localparam CS_SUM_W = 16 + $clog2(CSL);
reg [31:0] cs_acc;
reg [13:0] cs_off;
reg [15:0] frm_csum;

wire [18*CSL-1:0] cs_lane;
genvar gc;
generate
for (gc = 0; gc < CSL; gc = gc + 1) begin : g_cs
    wire [14:0] pb  = {1'b0, cs_off} + 2*gc;
    wire        inh = (pb >= 15'd14) && (pb < {1'b0, frm_len});
    wire        inl = ((pb + 15'd1) >= 15'd14) &&
                      ((pb + 15'd1) < {1'b0, frm_len});
    wire [7:0]  bh  = inh ? rdat_data[16*gc +: 8]   : 8'h00;
    wire [7:0]  bl  = inl ? rdat_data[16*gc+8 +: 8] : 8'h00;
    assign cs_lane[18*gc +: 18] = {2'b00, bh, bl};
end
endgenerate

reg [CS_SUM_W-1:0] cs_wsum;
integer ci;
always @(*) begin
    cs_wsum = {CS_SUM_W{1'b0}};
    for (ci = 0; ci < CSL; ci = ci + 1)
        cs_wsum = cs_wsum + cs_lane[18*ci +: 18];
end

wire        cs_word = rdat_fire && (frm_words_left != 11'd0) &&
                      !frm_discard;
wire        cs_last = cs_word && (frm_words_left == 11'd1);
wire [31:0] cs_next = cs_acc + cs_wsum;
wire [16:0] cs_f1 = cs_next[15:0] + cs_next[31:16];
wire [16:0] cs_f2 = {1'b0, cs_f1[15:0]} + {16'd0, cs_f1[16]};
wire [15:0] cs_folded = cs_f2[15:0] + {15'd0, cs_f2[16]};

always @(posedge clk) begin
    if (rst) begin
        cs_acc <= 32'd0;
        cs_off <= 14'd0;
        frm_csum <= 16'd0;
    end else begin
        if (cs_word) begin
            cs_acc <= cs_last ? 32'd0 : cs_next;
            cs_off <= cs_last ? 14'd0 : cs_off + BUF_BYTES;
            if (cs_last)
                frm_csum <= cs_folded;
        end
    end
end

// ---- decoupled BRESP completion gate ----
// rsp_fifo drains axi_dma_engine write responses immediately (32-deep;
// worst-case single frame <= 23 ops < 32). cpl_pend holds up to 16
// stamped completions from the core while earlier frames' BRESPs are
// still in flight; the head completion releases to cpl_q once all
// need_rsps write responses for its frame have been consumed, propagating
// the first DMA write error across all scatter segments until LAST=1.
reg [3:0]  rsp_fifo [0:31];
reg [5:0]  rsp_wp, rsp_rp;
wire [5:0] rsp_occ = rsp_wp - rsp_rp;
assign wr_rsp_rdy = probe_active ? prb_rsp_rdy : (rsp_occ < 6'd32);
wire       rsp_push = !probe_active && wr_rsp_vld && wr_rsp_rdy;
wire [3:0] rsp_head = rsp_fifo[rsp_rp[4:0]];
wire       rsp_head_err   = rsp_head[0];
wire [2:0] rsp_head_cause = rsp_head[3:1];

localparam PEND_W = 5 + QID_W + 128;
reg [PEND_W-1:0] cpl_pend [0:15];
reg [4:0]        pend_wp, pend_rp;
wire [4:0]       pend_occ = pend_wp - pend_rp;
assign core_cpl_ready = (pend_occ < 5'd16);
wire             pend_push = core_cpl_valid && core_cpl_ready;
wire             pend_vld  = (pend_occ != 5'd0);

reg cpl_first_r;
wire [4:0]   pend_need_in = (cpl_first_r && !frm_discard) ? ops_started : 5'd0;
wire [127:0] cpl_stamped  = {core_cpl_data[127:64], frm_l4_raw,
                             frm_inner_etype, frm_outer_etype, frm_l4_code,
                             frm_vlan_present, frm_l3_type, frm_hdr_parsed,
                             1'b1, frm_csum};

wire [PEND_W-1:0] pend_head = cpl_pend[pend_rp[3:0]];
wire [127:0]      pend_rec  = pend_head[127:0];
wire [QID_W-1:0]  pend_qid  = pend_head[128 +: QID_W];
wire [4:0]        pend_need = pend_head[128 + QID_W +: 5];

reg [4:0] rsp_consumed;
reg       pend_err_q;
reg [2:0] pend_cause_q;

reg [127:0] cpl_q;
reg         cpl_q_vld;

wire rsp_pop       = pend_vld && (rsp_consumed < pend_need) && (rsp_occ != 6'd0);
wire pend_rdy_emit = pend_vld && (rsp_consumed == pend_need);
wire cpl_q_free    = !cpl_q_vld || cpl_rdy;
wire pend_pop      = pend_rdy_emit && cpl_q_free;

wire       emit_err   = pend_rec[94] | pend_err_q;
wire [2:0] emit_cause = pend_rec[94] ? pend_rec[82:80] :
                        pend_err_q   ? pend_cause_q    :
                                       pend_rec[82:80];
wire [127:0] emit_rec = {pend_rec[127:95], emit_err, pend_rec[93:83],
                         emit_cause, pend_rec[79:0]};

always @(posedge clk) begin
    if (rst) begin
        rsp_wp <= 6'd0;
        rsp_rp <= 6'd0;
    end else begin
        if (rsp_push) begin
            rsp_fifo[rsp_wp[4:0]] <= {wr_rsp_cause_i, wr_rsp_err_i};
            rsp_wp <= rsp_wp + 6'd1;
        end
        if (rsp_pop)
            rsp_rp <= rsp_rp + 6'd1;
    end
end

always @(posedge clk) begin
    if (rst) begin
        pend_wp     <= 5'd0;
        pend_rp     <= 5'd0;
        cpl_first_r <= 1'b0;
    end else begin
        if (frame_start)
            cpl_first_r <= 1'b1;
        else if (pend_push)
            cpl_first_r <= 1'b0;
        if (pend_push) begin
            cpl_pend[pend_wp[3:0]] <= {pend_need_in, sel_qid, cpl_stamped};
            pend_wp <= pend_wp + 5'd1;
        end
        if (pend_pop)
            pend_rp <= pend_rp + 5'd1;
    end
end

always @(posedge clk) begin
    if (rst) begin
        rsp_consumed <= 5'd0;
        pend_err_q   <= 1'b0;
        pend_cause_q <= 3'd0;
    end else begin
        if (rsp_pop) begin
            rsp_consumed <= rsp_consumed + 5'd1;
            if (rsp_head_err && !pend_err_q) begin
                pend_err_q   <= 1'b1;
                pend_cause_q <= rsp_head_cause;
            end
        end
        if (pend_pop) begin
            rsp_consumed <= 5'd0;
            if (pend_rec[95]) begin
                pend_err_q   <= 1'b0;
                pend_cause_q <= 3'd0;
            end
        end
    end
end

// ---- cpl skid (1-deep) ----
assign cpl_vld  = cpl_q_vld;
assign cpl_data = cpl_q;
always @(posedge clk) begin
    if (rst) begin
        cpl_q_vld <= 1'b0;
        cpl_q <= 128'd0;
        cpl_q_qid <= {QID_W{1'b0}};
    end else begin
        if (pend_pop) begin
            cpl_q <= emit_rec;
            cpl_q_qid <= pend_qid;
            cpl_q_vld <= 1'b1;
        end else if (cpl_rdy) begin
            cpl_q_vld <= 1'b0;
        end
    end
end

// ---- status word (always valid; see the DSLX header for the layout) ----
assign sts = {10'd0, done_seq, cmd_q_ok, req_skid_ok};

reg [31:0] flush_cnt_r;
always @(posedge clk) begin
    if (rst)
        flush_cnt_r <= 32'd0;
    else if (flush && (|qf_out_vld))
        flush_cnt_r <= flush_cnt_r + 32'd1;
end
assign flush_cnt = flush_cnt_r;

// ---- AXI write probe FSM (forwarded from nic_tx_mover_wb) ----
// Matches TX read probe ABI: addr[63:0], size[13:0] clamped [16,1024],
// count = 1<<min(lg2,14), depth clamped [1,32], fixed_addr=cookie[24],
// relax=cookie[25]. Issues pipelined write requests and ordered payloads;
// times from first accepted wr_req to final wr_rsp.
reg [63:0] prb_addr;
reg [10:0] prb_size;
reg [15:0] prb_count, prb_issued, prb_dat_done, prb_closed;
reg [5:0]  prb_depth;
reg        prb_fixed;
reg        prb_relax_r;
reg [31:0] prb_cookie;
reg [31:0] prb_bytes;
reg [31:0] prb_t0, prb_cycles;
reg [10:0] prb_dat_rem;
reg        prb_started;
reg        prb_err;
reg [2:0]  prb_cause;
reg [31:0] prb_cycle_cnt;

wire rx_idle_for_probe = !frm_active && !gath_active && !op_active &&
                         (req_occ == 4'd0) && (cmd_occ == 4'd0) &&
                         (pend_occ == 5'd0) && (rsp_occ == 6'd0);
assign wr_prb_rdy = (prb_state == PR_IDLE) && rx_idle_for_probe;
wire prb_fire = wr_prb_vld && wr_prb_rdy;

assign prb_req_vld = (prb_state == PR_RUN) &&
                     (prb_issued < prb_count) &&
                     ((prb_issued - prb_closed) < {10'd0, prb_depth});
assign prb_addr_w  = prb_addr;
assign prb_size_w  = prb_size;
assign prb_relax_w = prb_relax_r;

wire [10:0] prb_stride = (prb_size + 11'd15) & 11'h7F0;
wire prb_req_fire = prb_req_vld && wr_req_rdy;
assign prb_dat_vld = (prb_state == PR_RUN) && (prb_dat_done < prb_issued);
wire prb_dat_tail = (prb_dat_rem <= BEAT_BYTES_U11);
wire [7:0] prb_beat_bytes = prb_dat_tail ? prb_dat_rem[7:0] : BEAT_BYTES_U8;
assign prb_dat_be_w = ({BEAT_BYTES{1'b1}}) >> (BEAT_BYTES_U8 - prb_beat_bytes);
assign prb_dat_last_w = prb_dat_tail;
assign prb_dat_data_w = {(BEAT_BYTES/4){prb_dat_done, prb_dat_rem[10:0], 5'h15}};
wire prb_dat_fire = prb_dat_vld && wr_dat_rdy;

assign prb_rsp_rdy = (prb_state == PR_RUN);
wire prb_rsp_fire = prb_rsp_rdy && wr_rsp_vld;

assign wr_prb_cpl_vld = (prb_state == PR_CPL);
assign wr_prb_cpl_data = {prb_cookie,
                          1'b0, prb_err, 11'd0, prb_cause, 2'b00,
                          14'd0,
                          prb_bytes, prb_cycles};

wire [7:0]  prb_lg2_raw  = wr_prb_data[111:104];
wire [7:0]  prb_dep_raw  = wr_prb_data[119:112];
wire [13:0] prb_size_raw = wr_prb_data[77:64];

always @(posedge clk) begin
    if (rst) begin
        prb_cycle_cnt <= 32'd0;
        prb_state <= PR_IDLE;
        prb_addr <= 64'd0;
        prb_size <= 11'd0;
        prb_count <= 16'd0;
        prb_issued <= 16'd0;
        prb_dat_done <= 16'd0;
        prb_closed <= 16'd0;
        prb_depth <= 6'd0;
        prb_fixed <= 1'b0;
        prb_relax_r <= 1'b0;
        prb_cookie <= 32'd0;
        prb_bytes <= 32'd0;
        prb_t0 <= 32'd0;
        prb_cycles <= 32'd0;
        prb_dat_rem <= 11'd0;
        prb_started <= 1'b0;
        prb_err <= 1'b0;
        prb_cause <= 3'd0;
    end else begin
        prb_cycle_cnt <= prb_cycle_cnt + 32'd1;
        case (prb_state)
        PR_IDLE: if (prb_fire) begin
            prb_addr <= wr_prb_data[63:0];
            prb_size <= (prb_size_raw > 14'd1024) ? 11'd1024 :
                        (prb_size_raw < 14'd16)   ? 11'd16 :
                                                    prb_size_raw[10:0];
            prb_dat_rem <= (prb_size_raw > 14'd1024) ? 11'd1024 :
                           (prb_size_raw < 14'd16)   ? 11'd16 :
                                                       prb_size_raw[10:0];
            prb_count <= 16'd1 << ((prb_lg2_raw > 8'd14) ? 4'd14
                                                         : prb_lg2_raw[3:0]);
            prb_depth <= (prb_dep_raw == 8'd0) ? 6'd1 :
                         (prb_dep_raw > 8'd32) ? 6'd32 :
                                                 prb_dep_raw[5:0];
            prb_fixed <= wr_prb_data[120];
            prb_relax_r <= wr_prb_data[121];
            prb_cookie <= wr_prb_data[127:96];
            prb_issued <= 16'd0;
            prb_dat_done <= 16'd0;
            prb_closed <= 16'd0;
            prb_started <= 1'b0;
            prb_err <= 1'b0;
            prb_cause <= 3'd0;
            prb_state <= PR_RUN;
        end
        PR_RUN: begin
            if (prb_req_fire) begin
                if (!prb_fixed)
                    prb_addr <= prb_addr + {53'd0, prb_stride};
                prb_issued <= prb_issued + 16'd1;
                if (!prb_started) begin
                    prb_t0 <= prb_cycle_cnt;
                    prb_started <= 1'b1;
                end
            end
            if (prb_dat_fire) begin
                if (prb_dat_tail) begin
                    prb_dat_done <= prb_dat_done + 16'd1;
                    prb_dat_rem <= prb_size;
                end else begin
                    prb_dat_rem <= prb_dat_rem - BEAT_BYTES_U11;
                end
            end
            if (prb_rsp_fire) begin
                prb_closed <= prb_closed + 16'd1;
                if (wr_rsp_err_i && !prb_err) begin
                    prb_err <= 1'b1;
                    prb_cause <= wr_rsp_cause_i;
                end
                if (prb_closed + 16'd1 == prb_count) begin
                    prb_cycles <= prb_cycle_cnt - prb_t0;
                    prb_bytes <= {16'd0, prb_count} * {21'd0, prb_size};
                    prb_state <= PR_CPL;
                end
            end
        end
        PR_CPL: if (wr_prb_cpl_rdy)
            prb_state <= PR_IDLE;
        default: prb_state <= PR_IDLE;
        endcase
    end
end

// core_rec_ready is the core asking for a free buffer (FSM_BUF): a frame has
// started and cannot finish without one, so the host must not begin sinking
// or flushing records while it is high.
assign busy = frm_active | gath_active | req_valid | core_rec_ready |
              (pend_occ != 5'd0) | (rsp_occ != 6'd0) | probe_active;

assign idle = !busy && (req_occ == 4'd0) && (cmd_occ == 4'd0) && !cpl_q_vld &&
              (qf_out_vld == {NQ{1'b0}});

endmodule
`default_nettype wire
