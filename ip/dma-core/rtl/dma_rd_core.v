/*
 * dma_rd_core: transport-agnostic read frontend, fragment issuer, tag pool,
 * tag table, op state, per-port credit & RAR counters, and completion
 * close/error/credit-return control.
 *
 * Implements dma-engine-architecture.md §3.1-§3.5 & §5:
 *   - RdFront[p]: per-port cursor + precomputed slice + op-slot free mask.
 *     At most one issue every 2 cycles per port (recalc cycle prevents
 *     stale candidate hazards). Slice boundary is capped to
 *     min(cfg_rd_slice_bytes_i, (CREDIT_WIN/2)*W) so nwin + first <= CREDIT_WIN
 *     always holds without deadlock.
 *   - RdIssue: global RR over registered per-port candidates -> registered
 *     `frag` output stage (strict ready/valid stability).
 *   - TagPool: TAGS-bit free mask (pop and push touch disjoint bits).
 *   - TagTable: TAGS entries, written at issue, 1-cycle registered lookup
 *     returning {active, port, opk, rtag, awin, fwin, alo, ehi, lwin}.
 *   - OpState: N_RD * RD_OP_SLOTS entries ({out, idone, err, cause}),
 *     updated with single next equations (I5).
 *   - Completion control: same-cycle `last` and `err_close` computation
 *     accounting for same-cycle issue to the same op (eliminates races).
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module dma_rd_core #(
    parameter W           = 16,
    parameter ADDR_W      = 64,
    parameter N_RD        = 2,
    parameter MAX_REQ     = 4096,
    parameter RTAG_W      = 16,
    parameter RD_OP_SLOTS = 8,
    parameter TAGS        = 32,
    parameter CREDIT_WIN  = 64,
    parameter LOG2_W      = $clog2(W),
    parameter LEN_W       = (MAX_REQ <= 1) ? 1 : $clog2(MAX_REQ + 1),
    parameter OFF_W       = $clog2(MAX_REQ + W),
    parameter OFF_WIN_W   = OFF_W - LOG2_W,
    parameter AWIN_W      = 12 - LOG2_W,
    parameter RD_PORT_W   = (N_RD <= 1) ? 1 : $clog2(N_RD),
    parameter OP_K_W      = (RD_OP_SLOTS <= 1) ? 1 : $clog2(RD_OP_SLOTS),
    parameter TAG_W       = (TAGS <= 1) ? 1 : $clog2(TAGS),
    parameter NWIN_W      = $clog2((4096 / W) + 1),
    parameter ORDERED_RSP = 0
) (
    input wire clk,
    input wire rst,

    // Read slice boundary in bytes (power of 2 in [W, 4096])
    input wire [12:0] cfg_rd_slice_bytes_i,

    // Client read requests
    input  wire [N_RD*ADDR_W-1:0] rd_req_addr_i,
    input  wire [ N_RD*LEN_W-1:0] rd_req_len_i,
    input  wire [N_RD*RTAG_W-1:0] rd_req_rtag_i,
    input  wire [       N_RD-1:0] rd_req_relax_i,
    input  wire [       N_RD-1:0] rd_req_vld,
    output wire [       N_RD-1:0] rd_req_rdy,

    // Fragment output to binding RdEncode (registered valid/payload)
    output reg               frag_vld_o,
    input  wire              frag_rdy_i,
    output reg  [RD_PORT_W-1:0] frag_port_o,
    output reg  [ TAG_W-1:0] frag_ctag_o,
    output reg  [ADDR_W-1:0] frag_addr_o,
    output reg  [ LEN_W-1:0] frag_len_o,
    output reg  [NWIN_W-1:0] frag_nwin_o,
    output reg               frag_relax_o,

    // Binding response-room feedback (one bit per read port). Ordered bindings
    // that assign a fixed AXI ID per port use this to bound the per-ID tag
    // FIFO; transport bindings without per-ID queues tie it high.
    input  wire [       N_RD-1:0] frag_room_i,

    // TagTable lookup (1-cycle registered output)
    input  wire [    TAG_W-1:0] tag_lkup_id_i,
    output reg                  tag_lkup_active_o,
    output wire [RD_PORT_W-1:0] tag_lkup_port_o,
    output wire [   OP_K_W-1:0] tag_lkup_opk_o,
    output wire [   RTAG_W-1:0] tag_lkup_rtag_o,
    output wire [   AWIN_W-1:0] tag_lkup_awin_o,
    output wire [OFF_WIN_W-1:0] tag_lkup_fwin_o,
    output wire [   LOG2_W-1:0] tag_lkup_alo_o,
    output wire [   LOG2_W-1:0] tag_lkup_ehi_o,
    output wire [OFF_WIN_W-1:0] tag_lkup_lwin_o,
    output wire [   NWIN_W-1:0] tag_lkup_nwin_o,

    // Completion beat input from binding CplPlane (single-cycle, no ready)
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

    // Push output to RspPlane (single-cycle, no ready)
    output wire                 push_vld_o,
    output wire [RD_PORT_W-1:0] push_port_o,
    output wire [   RTAG_W-1:0] push_rtag_o,
    output wire [OFF_WIN_W-1:0] push_off_win_o,
    output wire [      W*8-1:0] push_data_o,
    output wire [   LOG2_W-1:0] push_lo_o,
    output wire [   LOG2_W-1:0] push_hi_o,
    output wire                 push_empty_o,
    output wire                 push_last_o,
    output wire                 push_err_o,
    output wire [          2:0] push_cause_o,

    // Credit return from RspPlane OutBuf pops
    input wire [N_RD-1:0] rsp_pop_i
);

localparam S_IDLE  = 2'd0;
localparam S_CALC  = 2'd1;
localparam S_READY = 2'd2;

localparam CREDIT_W  = $clog2(CREDIT_WIN + 1);
localparam PORTCNT_W = $clog2(TAGS + 1);
localparam NUM_OPS   = N_RD * RD_OP_SLOTS;
localparam CMP_W     = ((CREDIT_W > NWIN_W) ? CREDIT_W : NWIN_W) + 1;

localparam [  RD_PORT_W-1:0] PORT_ONE    = 1;
localparam [  RD_PORT_W-1:0] PORT_LAST   = N_RD - 1;
localparam [       TAGS-1:0] TAG_ONE     = 1;
localparam [RD_OP_SLOTS-1:0] OP_ONE      = 1;
localparam [     NWIN_W-1:0] NWIN_ONE    = 1;
localparam [  PORTCNT_W-1:0] PORTCNT_ONE = 1;
localparam [      CMP_W-1:0] CMP_ONE     = 1;

// Cap slice boundary so nwin <= CREDIT_WIN/2 -> nwin + first <= CREDIT_WIN
localparam MAX_CRED_SLICE_RAW = (CREDIT_WIN / 2) * W;
localparam [12:0] MAX_CRED_SLICE = (MAX_CRED_SLICE_RAW > 4096)
                                 ? 13'd4096
                                 : MAX_CRED_SLICE_RAW[12:0];

wire [12:0] eff_slice_bytes = (cfg_rd_slice_bytes_i < MAX_CRED_SLICE)
                            ? cfg_rd_slice_bytes_i
                            : MAX_CRED_SLICE;
wire [11:0] eff_slice_mask  = eff_slice_bytes[11:0] - 12'd1;

// -------------------------------------------------------------------------
// TagPool (TAGS-bit free mask: 1 = free, 0 = in flight)
// -------------------------------------------------------------------------
reg  [ TAGS-1:0] tag_free_q;
wire             tag_avail = |tag_free_q;
reg  [TAG_W-1:0] alloc_tag;

integer ti;
reg tag_found;
always @(*) begin
    alloc_tag = {TAG_W{1'b0}};
    tag_found = 1'b0;
    for (ti = 0; ti < TAGS; ti = ti + 1) begin
        if (!tag_found && tag_free_q[ti]) begin
            alloc_tag = ti[TAG_W-1:0];
            tag_found = 1'b1;
        end
    end
end

// Forward declarations for issue & completion handshake signals
wire [        N_RD-1:0] cand_vec;
wire [ N_RD*ADDR_W-1:0] cur_addr_vec;
wire [  N_RD*LEN_W-1:0] cur_flen_vec;
wire [ N_RD*NWIN_W-1:0] cur_nwin_vec;
wire [        N_RD-1:0] cur_relax_vec;
wire [ N_RD*OP_K_W-1:0] cur_opk_vec;
wire [ N_RD*RTAG_W-1:0] cur_rtag_vec;
wire [ N_RD*AWIN_W-1:0] cur_awin_vec;
wire [N_RD*OFF_WIN_W-1:0] cur_fwin_vec;
wire [ N_RD*LOG2_W-1:0] cur_alo_vec;
wire [ N_RD*LOG2_W-1:0] cur_ehi_vec;
wire [N_RD*OFF_WIN_W-1:0] cur_lwin_vec;

// -------------------------------------------------------------------------
// Global RdIssue RR arbiter -> registered frag output stage
// -------------------------------------------------------------------------
reg  [RD_PORT_W-1:0] issue_rr_q;
reg                  issue_cand_any;
reg  [RD_PORT_W-1:0] issue_port;

integer iri;
reg [RD_PORT_W-1:0] ir_idx;
always @(*) begin
    issue_cand_any = 1'b0;
    issue_port     = {RD_PORT_W{1'b0}};
    ir_idx         = issue_rr_q;
    for (iri = 0; iri < N_RD; iri = iri + 1) begin
        if (!issue_cand_any && cand_vec[ir_idx]) begin
            issue_cand_any = 1'b1;
            issue_port     = ir_idx;
        end
        if (ir_idx == N_RD - 1) begin
            ir_idx = 0;
        end else begin
            ir_idx = ir_idx + 1;
        end
    end
end

wire frag_can_load = !frag_vld_o || frag_rdy_i;
wire issue_fire    = issue_cand_any && frag_can_load;

wire [   ADDR_W-1:0] win_addr    = cur_addr_vec[issue_port*ADDR_W +: ADDR_W];
wire [    LEN_W-1:0] win_flen    = cur_flen_vec[issue_port*LEN_W +: LEN_W];
wire [   NWIN_W-1:0] win_nwin    = cur_nwin_vec[issue_port*NWIN_W +: NWIN_W];
wire                 win_relax   = cur_relax_vec[issue_port];
wire [   OP_K_W-1:0] win_opk     = cur_opk_vec[issue_port*OP_K_W +: OP_K_W];
wire [   RTAG_W-1:0] win_rtag    = cur_rtag_vec[issue_port*RTAG_W +: RTAG_W];
wire [   AWIN_W-1:0] win_awin    = cur_awin_vec[issue_port*AWIN_W +: AWIN_W];
wire [OFF_WIN_W-1:0] win_fwin    = cur_fwin_vec[issue_port*OFF_WIN_W +: OFF_WIN_W];
wire [   LOG2_W-1:0] win_alo     = cur_alo_vec[issue_port*LOG2_W +: LOG2_W];
wire [   LOG2_W-1:0] win_ehi     = cur_ehi_vec[issue_port*LOG2_W +: LOG2_W];
wire [OFF_WIN_W-1:0] win_lwin    = cur_lwin_vec[issue_port*OFF_WIN_W +: OFF_WIN_W];

always @(posedge clk) begin
    if (rst) begin
        issue_rr_q   <= {RD_PORT_W{1'b0}};
        frag_vld_o   <= 1'b0;
        frag_port_o  <= {RD_PORT_W{1'b0}};
        frag_ctag_o  <= {TAG_W{1'b0}};
        frag_addr_o  <= {ADDR_W{1'b0}};
        frag_len_o   <= {LEN_W{1'b0}};
        frag_nwin_o  <= {NWIN_W{1'b0}};
        frag_relax_o <= 1'b0;
    end else begin
        if (issue_fire) begin
            if (issue_port == PORT_LAST) begin
                issue_rr_q <= {RD_PORT_W{1'b0}};
            end else begin
                issue_rr_q <= issue_port + PORT_ONE;
            end
            frag_vld_o   <= 1'b1;
            frag_port_o  <= issue_port;
            frag_ctag_o  <= alloc_tag;
            frag_addr_o  <= win_addr;
            frag_len_o   <= win_flen;
            frag_nwin_o  <= win_nwin;
            frag_relax_o <= win_relax;
        end else if (frag_rdy_i) begin
            frag_vld_o <= 1'b0;
        end
    end
end

// TagPool update (single next equation, I5)
wire cpl_frag_end = cpl_vld_i && cpl_frag_end_i;

wire [TAGS-1:0] tag_alloc_mask = issue_fire   ? (TAG_ONE << alloc_tag)  : {TAGS{1'b0}};
wire [TAGS-1:0] tag_ret_mask   = cpl_frag_end ? (TAG_ONE << cpl_ctag_i) : {TAGS{1'b0}};

always @(posedge clk) begin
    if (rst) begin
        tag_free_q <= {TAGS{1'b1}};
    end else begin
        tag_free_q <= (tag_free_q & ~tag_alloc_mask) | tag_ret_mask;
    end
end

// -------------------------------------------------------------------------
// TagTable memory seam: written on issue_fire, 1-cycle registered read on
// tag_lkup_id_i. The RAM array is not reset (SRAM bit cells cannot be reset);
// entry validity is the external tag_free_q bitmap. Only allocated tags that
// are not being freed this cycle are looked up, and the first valid read of
// any tag follows its allocation write, so stale contents are never observed.
// -------------------------------------------------------------------------
localparam TT_W = RD_PORT_W + OP_K_W + RTAG_W + AWIN_W + OFF_WIN_W + LOG2_W + LOG2_W + OFF_WIN_W + NWIN_W;

wire [TT_W-1:0] tt_wdata = {
    issue_port,
    win_opk,
    win_rtag,
    win_awin,
    win_fwin,
    win_alo,
    win_ehi,
    win_lwin,
    win_nwin
};

wire tt_lkup_just_freed = cpl_frag_end && (cpl_ctag_i == tag_lkup_id_i);
wire tt_lkup_in_range   = ({1'b0, tag_lkup_id_i} < TAGS);
wire tt_lkup_active_d   = tt_lkup_in_range && !tag_free_q[tag_lkup_id_i] && !tt_lkup_just_freed;

// Keep the read address in range for non-power-of-two TAGS; the result is
// qualified by tt_lkup_active_d, so the zero-address fallback is unused.
wire [TAG_W-1:0] tt_rd_addr = tt_lkup_in_range ? tag_lkup_id_i : {TAG_W{1'b0}};

wire [TT_W-1:0] tt_rdata;

// 1W1R tag table: write on issue, registered read (1-cycle), no array reset.
// Geometry is baked by generate_tag_ram.py to match TAG_W x TT_W x TAGS.
dma_tag_ram u_tag_ram (
    .clk    (clk),
    .wr_en  (issue_fire),
    .wr_addr(alloc_tag),
    .wr_data(tt_wdata),
    .rd_addr(tt_rd_addr),
    .rd_data(tt_rdata)
);

// Sole reset-required lookup state: the registered validity flag. The memory
// data outputs are deliberately not reset; consumers act only when this flag
// is high.
always @(posedge clk) begin
    if (rst) begin
        tag_lkup_active_o <= 1'b0;
    end else begin
        tag_lkup_active_o <= tt_lkup_active_d;
    end
end

assign {
    tag_lkup_port_o,
    tag_lkup_opk_o,
    tag_lkup_rtag_o,
    tag_lkup_awin_o,
    tag_lkup_fwin_o,
    tag_lkup_alo_o,
    tag_lkup_ehi_o,
    tag_lkup_lwin_o,
    tag_lkup_nwin_o
} = tt_rdata;

// -------------------------------------------------------------------------
// OpState (N_RD * RD_OP_SLOTS entries, packed vectors for clean read mux)
// -------------------------------------------------------------------------
wire [NUM_OPS*PORTCNT_W-1:0] op_out_vec;
wire [          NUM_OPS-1:0] op_idone_vec;
wire [          NUM_OPS-1:0] op_err_vec;
wire [        NUM_OPS*3-1:0] op_cause_vec;

localparam OP_IDX_W = (NUM_OPS <= 1) ? 1 : $clog2(NUM_OPS);
wire [OP_IDX_W-1:0] cpl_op_idx = cpl_port_i * RD_OP_SLOTS + cpl_opk_i;

wire [PORTCNT_W-1:0] cur_cpl_out   = op_out_vec[cpl_op_idx*PORTCNT_W +: PORTCNT_W];
wire                 cur_cpl_idone = op_idone_vec[cpl_op_idx];
wire                 cur_cpl_err   = op_err_vec[cpl_op_idx];
wire [          2:0] cur_cpl_cause = op_cause_vec[cpl_op_idx*3 +: 3];

wire cpl_same_op_issue = issue_fire
                      && (issue_port == cpl_port_i)
                      && (win_opk == cpl_opk_i);

wire [PORTCNT_W-1:0] cpl_out_next = cur_cpl_out
                                  + (cpl_same_op_issue ? PORTCNT_ONE : {PORTCNT_W{1'b0}})
                                  - (cpl_frag_end_i    ? PORTCNT_ONE : {PORTCNT_W{1'b0}});

wire       cpl_eff_err   = cur_cpl_err || cpl_err_i;
wire [2:0] cpl_eff_cause = cur_cpl_err ? cur_cpl_cause : cpl_cause_i;
wire       cpl_first_err = cpl_vld_i && cpl_err_i && !cur_cpl_err;

// Normal data beat vs error-close beat (mutually exclusive -> <=1 push/cycle, I2)
wire cpl_push_normal = cpl_vld_i && cpl_has_data_i && !cpl_eff_err;
wire cpl_normal_last = cpl_push_normal && cpl_frag_end_i && cur_cpl_idone
                    && (cpl_out_next == {PORTCNT_W{1'b0}});

wire cpl_err_close   = cpl_vld_i && cpl_eff_err && cpl_frag_end_i
                    && (cpl_out_next == {PORTCNT_W{1'b0}});

wire cpl_op_release  = cpl_normal_last || cpl_err_close;

// Credit return on completion
wire [NWIN_W-1:0] cpl_drop_cnt = (cpl_has_data_i ? NWIN_ONE : {NWIN_W{1'b0}}) + cpl_drop_wins_i;
wire [NWIN_W-1:0] cpl_ret_win  = !cpl_vld_i      ? {NWIN_W{1'b0}}
                               : cpl_eff_err     ? cpl_drop_cnt
                               : cpl_normal_last ? NWIN_ONE
                               : {NWIN_W{1'b0}};

// Push output to RspPlane
assign push_vld_o     = cpl_push_normal || cpl_err_close;
assign push_port_o    = cpl_port_i;
assign push_rtag_o    = cpl_rtag_i;
assign push_off_win_o = cpl_err_close ? {OFF_WIN_W{1'b0}} : cpl_off_win_i;
assign push_data_o    = cpl_err_close ? {(W * 8){1'b0}}   : cpl_data_i;
assign push_lo_o      = cpl_err_close ? {LOG2_W{1'b0}}    : cpl_lo_i;
assign push_hi_o      = cpl_err_close ? {LOG2_W{1'b0}}    : cpl_hi_i;
assign push_empty_o   = cpl_err_close;
assign push_last_o    = cpl_normal_last || cpl_err_close;
assign push_err_o     = cpl_err_close;
assign push_cause_o   = cpl_err_close ? cpl_eff_cause : 3'd0;

// -------------------------------------------------------------------------
// Per-port RdFront[p], Credit[p], PortCnt[p], and per-port OpState[p][k]
// -------------------------------------------------------------------------
genvar gp, gk;
generate
    for (gp = 0; gp < N_RD; gp = gp + 1) begin : gen_rd_port
        reg [          1:0] cur_state_q;
        reg [   OP_K_W-1:0] cur_opk_q;
        reg [   ADDR_W-1:0] cur_addr_q;
        reg [    LEN_W-1:0] cur_rem_q;
        reg [   RTAG_W-1:0] cur_rtag_q;
        reg                 cur_relax_q;
        reg                 cur_first_q;
        reg [   AWIN_W-1:0] cur_awin_q;
        reg [   LOG2_W-1:0] cur_alo_q;
        reg [   LOG2_W-1:0] cur_ehi_q;
        reg [OFF_WIN_W-1:0] cur_lwin_q;

        // Precomputed next-fragment slice (computed during S_CALC)
        reg [    LEN_W-1:0] cur_flen_q;
        reg [   NWIN_W-1:0] cur_nwin_q;
        reg                 cur_is_last_q;
        reg [OFF_WIN_W-1:0] cur_fwin_q;

        // Per-port op-slot free mask, credit, and in-flight fragment count
        reg [RD_OP_SLOTS-1:0] op_free_q;
        reg [   CREDIT_W-1:0] credit_q;
        reg [  PORTCNT_W-1:0] portcnt_q;

        wire op_free_any = |op_free_q;
        reg  [OP_K_W-1:0] op_free_idx;
        integer fi;
        reg f_found;
        always @(*) begin
            op_free_idx = {OP_K_W{1'b0}};
            f_found     = 1'b0;
            for (fi = 0; fi < RD_OP_SLOTS; fi = fi + 1) begin
                if (!f_found && op_free_q[fi]) begin
                    op_free_idx = fi[OP_K_W-1:0];
                    f_found     = 1'b1;
                end
            end
        end

        wire port_req_rdy  = (cur_state_q == S_IDLE) && op_free_any;
        wire port_req_fire = rd_req_vld[gp] && port_req_rdy;
        assign rd_req_rdy[gp] = port_req_rdy;

        wire [ADDR_W-1:0] req_addr = rd_req_addr_i[gp*ADDR_W +: ADDR_W];
        wire [ LEN_W-1:0] req_len  = rd_req_len_i[gp*LEN_W +: LEN_W];
        wire [RTAG_W-1:0] req_rtag = rd_req_rtag_i[gp*RTAG_W +: RTAG_W];
        wire              req_rlx  = rd_req_relax_i[gp];

        // Compute op end byte within 4KB page (D9: does not cross 4KB)
        wire [13:0] req_len_14  = {{(14 - LEN_W){1'b0}}, req_len};
        wire [13:0] req_end_14  = {2'b00, req_addr[11:0]} + req_len_14 - 14'd1;
        wire [11:0] req_end_12  = req_end_14[11:0];
        wire [AWIN_W-1:0] req_lwin_raw = req_end_12[11:LOG2_W] - req_addr[11:LOG2_W];
        wire [11:0] req_lwin_12 = {{(12 - AWIN_W){1'b0}}, req_lwin_raw};

        // Slice calculation for S_CALC (purely from registered cursor)
        wire [13:0] calc_addr_mod = {2'b00, (cur_addr_q[11:0] & eff_slice_mask)};
        wire [13:0] calc_room     = {1'b0, eff_slice_bytes} - calc_addr_mod;
        wire [13:0] calc_rem_14   = {{(14 - LEN_W){1'b0}}, cur_rem_q};
        wire [13:0] calc_flen_14  = (calc_rem_14 <= calc_room) ? calc_rem_14 : calc_room;
        wire [13:0] calc_span_14  = {{(14 - LOG2_W){1'b0}}, cur_addr_q[LOG2_W-1:0]}
                                  + calc_flen_14 - 14'd1;
        wire [NWIN_W-1:0] calc_nwin = calc_span_14[12:LOG2_W] + NWIN_ONE;
        wire              calc_last = (calc_flen_14 == calc_rem_14);
        wire [AWIN_W-1:0] calc_fwin_raw = cur_addr_q[11:LOG2_W] - cur_awin_q;
        wire [11:0]       calc_fwin_12  = {{(12 - AWIN_W){1'b0}}, calc_fwin_raw};

        // Per-port issue/completion events
        wire port_issue    = issue_fire && (issue_port == gp[RD_PORT_W-1:0]);
        wire port_cpl_end  = cpl_frag_end && (cpl_port_i == gp[RD_PORT_W-1:0]);
        wire port_cpl_rel  = cpl_op_release && (cpl_port_i == gp[RD_PORT_W-1:0]);
        wire port_abort    = cpl_first_err
                          && (cpl_port_i == gp[RD_PORT_W-1:0])
                          && (cur_state_q != S_IDLE)
                          && (cpl_opk_i == cur_opk_q);

        // Candidate gating (all from registered state, §3.2)
        wire [CMP_W-1:0] credit_ext = {{(CMP_W - CREDIT_W){1'b0}}, credit_q};
        wire [CMP_W-1:0] nwin_ext   = {{(CMP_W - NWIN_W){1'b0}}, cur_nwin_q};
        wire [CMP_W-1:0] need_ext   = nwin_ext + (cur_first_q ? CMP_ONE : {CMP_W{1'b0}});

        assign cand_vec[gp] = (cur_state_q == S_READY)
                           && (credit_ext >= need_ext)
                           && tag_avail
                           && frag_room_i[gp]
                           && (ORDERED_RSP || cur_relax_q ||
                               (portcnt_q == {PORTCNT_W{1'b0}}));

        // Export cursor fields to global RdIssue mux
        assign cur_addr_vec[gp*ADDR_W +: ADDR_W]       = cur_addr_q;
        assign cur_flen_vec[gp*LEN_W +: LEN_W]         = cur_flen_q;
        assign cur_nwin_vec[gp*NWIN_W +: NWIN_W]       = cur_nwin_q;
        assign cur_relax_vec[gp]                       = cur_relax_q;
        assign cur_opk_vec[gp*OP_K_W +: OP_K_W]        = cur_opk_q;
        assign cur_rtag_vec[gp*RTAG_W +: RTAG_W]       = cur_rtag_q;
        assign cur_awin_vec[gp*AWIN_W +: AWIN_W]       = cur_awin_q;
        assign cur_fwin_vec[gp*OFF_WIN_W +: OFF_WIN_W] = cur_fwin_q;
        assign cur_alo_vec[gp*LOG2_W +: LOG2_W]        = cur_alo_q;
        assign cur_ehi_vec[gp*LOG2_W +: LOG2_W]        = cur_ehi_q;
        assign cur_lwin_vec[gp*OFF_WIN_W +: OFF_WIN_W] = cur_lwin_q;

        // RdFront[p] cursor FSM
        always @(posedge clk) begin
            if (rst) begin
                cur_state_q   <= S_IDLE;
                cur_opk_q     <= {OP_K_W{1'b0}};
                cur_addr_q    <= {ADDR_W{1'b0}};
                cur_rem_q     <= {LEN_W{1'b0}};
                cur_rtag_q    <= {RTAG_W{1'b0}};
                cur_relax_q   <= 1'b0;
                cur_first_q   <= 1'b0;
                cur_awin_q    <= {AWIN_W{1'b0}};
                cur_alo_q     <= {LOG2_W{1'b0}};
                cur_ehi_q     <= {LOG2_W{1'b0}};
                cur_lwin_q    <= {OFF_WIN_W{1'b0}};
                cur_flen_q    <= {LEN_W{1'b0}};
                cur_nwin_q    <= {NWIN_W{1'b0}};
                cur_is_last_q <= 1'b0;
                cur_fwin_q    <= {OFF_WIN_W{1'b0}};
            end else begin
                case (cur_state_q)
                S_IDLE: begin
                    if (port_req_fire) begin
                        cur_state_q <= S_CALC;
                        cur_opk_q   <= op_free_idx;
                        cur_addr_q  <= req_addr;
                        cur_rem_q   <= req_len;
                        cur_rtag_q  <= req_rtag;
                        cur_relax_q <= req_rlx;
                        cur_first_q <= 1'b1;
                        cur_awin_q  <= req_addr[11:LOG2_W];
                        cur_alo_q   <= req_addr[LOG2_W-1:0];
                        cur_ehi_q   <= req_end_12[LOG2_W-1:0];
                        cur_lwin_q  <= req_lwin_12[OFF_WIN_W-1:0];
                    end
                end
                S_CALC: begin
                    cur_flen_q    <= calc_flen_14[LEN_W-1:0];
                    cur_nwin_q    <= calc_nwin;
                    cur_is_last_q <= calc_last;
                    cur_fwin_q    <= calc_fwin_12[OFF_WIN_W-1:0];
                    if (port_abort) begin
                        cur_state_q <= S_IDLE;
                    end else begin
                        cur_state_q <= S_READY;
                    end
                end
                S_READY: begin
                    if (port_abort) begin
                        cur_state_q <= S_IDLE;
                    end else if (port_issue) begin
                        if (cur_is_last_q) begin
                            cur_state_q <= S_IDLE;
                        end else begin
                            cur_addr_q  <= cur_addr_q + {{(ADDR_W - LEN_W){1'b0}}, cur_flen_q};
                            cur_rem_q   <= cur_rem_q - cur_flen_q;
                            cur_first_q <= 1'b0;
                            cur_state_q <= S_CALC;
                        end
                    end
                end
                default: cur_state_q <= S_IDLE;
                endcase
            end
        end

        // Per-port op-slot free mask (single next equation, I5)
        wire [RD_OP_SLOTS-1:0] op_alloc_m = port_req_fire
                                          ? (OP_ONE << op_free_idx)
                                          : {RD_OP_SLOTS{1'b0}};
        wire [RD_OP_SLOTS-1:0] op_free_m  = port_cpl_rel
                                          ? (OP_ONE << cpl_opk_i)
                                          : {RD_OP_SLOTS{1'b0}};

        always @(posedge clk) begin
            if (rst) begin
                op_free_q <= {RD_OP_SLOTS{1'b1}};
            end else begin
                op_free_q <= (op_free_q & ~op_alloc_m) | op_free_m;
            end
        end

        // Per-port Credit[p] (single next equation, I5)
        wire [CMP_W-1:0] cpl_ret_ext = (cpl_vld_i && (cpl_port_i == gp[RD_PORT_W-1:0]))
                                     ? {{(CMP_W - NWIN_W){1'b0}}, cpl_ret_win}
                                     : {CMP_W{1'b0}};
        wire [CMP_W-1:0] iss_deb_ext = port_issue ? need_ext : {CMP_W{1'b0}};
        wire [CMP_W-1:0] pop_inc_ext = rsp_pop_i[gp] ? CMP_ONE : {CMP_W{1'b0}};
        wire [CMP_W-1:0] credit_next_ext = credit_ext + pop_inc_ext + cpl_ret_ext - iss_deb_ext;

        always @(posedge clk) begin
            if (rst) begin
                credit_q <= CREDIT_WIN[CREDIT_W-1:0];
            end else begin
                credit_q <= credit_next_ext[CREDIT_W-1:0];
            end
        end

        // Per-port PortCnt[p] for RAR (single next equation, I5)
        always @(posedge clk) begin
            if (rst) begin
                portcnt_q <= {PORTCNT_W{1'b0}};
            end else begin
                portcnt_q <= portcnt_q
                           + (port_issue   ? PORTCNT_ONE : {PORTCNT_W{1'b0}})
                           - (port_cpl_end ? PORTCNT_ONE : {PORTCNT_W{1'b0}});
            end
        end

        // Per-op OpState[gp][gk]
        for (gk = 0; gk < RD_OP_SLOTS; gk = gk + 1) begin : gen_op
            localparam FLAT_IDX = gp * RD_OP_SLOTS + gk;

            reg [PORTCNT_W-1:0] out_q;
            reg                 idone_q;
            reg                 err_q;
            reg [          2:0] cause_q;

            wire is_iss = port_issue && (cur_opk_q == gk[OP_K_W-1:0]);
            wire is_cpl = cpl_vld_i
                       && (cpl_port_i == gp[RD_PORT_W-1:0])
                       && (cpl_opk_i == gk[OP_K_W-1:0]);
            wire is_end = is_cpl && cpl_frag_end_i;
            wire is_rel = is_cpl && cpl_op_release;

            assign op_out_vec[FLAT_IDX*PORTCNT_W +: PORTCNT_W] = out_q;
            assign op_idone_vec[FLAT_IDX]                      = idone_q;
            assign op_err_vec[FLAT_IDX]                        = err_q;
            assign op_cause_vec[FLAT_IDX*3 +: 3]               = cause_q;

            always @(posedge clk) begin
                if (rst) begin
                    out_q   <= {PORTCNT_W{1'b0}};
                    idone_q <= 1'b0;
                    err_q   <= 1'b0;
                    cause_q <= 3'd0;
                end else begin
                    // out_q: single next equation (I5)
                    out_q <= out_q
                           + (is_iss ? PORTCNT_ONE : {PORTCNT_W{1'b0}})
                           - (is_end ? PORTCNT_ONE : {PORTCNT_W{1'b0}});

                    // idone_q: set on last fragment issue, clear on op release
                    if (is_rel) begin
                        idone_q <= 1'b0;
                    end else if (is_iss && cur_is_last_q) begin
                        idone_q <= 1'b1;
                    end

                    // err_q/cause_q: latch first error, clear on op release
                    if (is_rel) begin
                        err_q   <= 1'b0;
                        cause_q <= 3'd0;
                    end else if (is_cpl && cpl_err_i && !err_q) begin
                        err_q   <= 1'b1;
                        cause_q <= cpl_cause_i;
                    end
                end
            end

`ifndef SYNTHESIS
            always @(posedge clk) begin
                if (!rst) begin
                    if (is_end && (out_q == {PORTCNT_W{1'b0}})) begin
                        $fatal(1, "dma_rd_core: port %0d op %0d out_q underflow", gp, gk);
                    end
                end
            end
`endif
        end

`ifndef SYNTHESIS
        always @(posedge clk) begin
            if (!rst) begin
                if (port_issue && (credit_ext < need_ext)) begin
                    $fatal(1, "dma_rd_core: port %0d credit underflow", gp);
                end
                if (credit_next_ext > CREDIT_WIN[CMP_W-1:0]) begin
                    $fatal(1, "dma_rd_core: port %0d credit overflow (> %0d)", gp, CREDIT_WIN);
                end
                if (port_cpl_end && (portcnt_q == {PORTCNT_W{1'b0}})) begin
                    $fatal(1, "dma_rd_core: port %0d portcnt underflow", gp);
                end
                if (port_req_fire && (req_len == {LEN_W{1'b0}} || req_len > MAX_REQ[LEN_W-1:0])) begin
                    $fatal(1, "dma_rd_core: port %0d invalid rd_req_len %0d", gp, req_len);
                end
                if (port_req_fire && (({2'b00, req_addr[11:0]} + req_len_14) > 14'd4096)) begin
                    $fatal(1, "dma_rd_core: port %0d rd_req crosses 4KB boundary", gp);
                end
            end
        end
`endif
    end
endgenerate

`ifndef SYNTHESIS
always @(posedge clk) begin
    if (!rst) begin
        if (issue_fire && !tag_free_q[alloc_tag]) begin
            $fatal(1, "dma_rd_core: TagPool allocated active tag %0d", alloc_tag);
        end
        if (cpl_frag_end && tag_free_q[cpl_ctag_i]) begin
            $fatal(1, "dma_rd_core: TagPool freed already-free tag %0d", cpl_ctag_i);
        end
    end
end
`endif

endmodule

`default_nettype wire
