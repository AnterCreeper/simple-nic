/*
 * dma_rsp_plane: shared read-response storage, per-port circular rings,
 * RR read scheduler, L-cycle read pipeline, byte-enable reconstruction,
 * and per-port registered output buffers (OutBuf[p]).
 *
 * Instantiates the fixed-name 1R1W memory seam `dma_rsp_ram` matching the
 * stream-memory 1R1W ready/valid port contract (rd_resp_ready and
 * wr_resp_ready tied high; RAM_LATENCY in {1, 2}).
 *
 * Structural invariants:
 *   - Push port has no backpressure (I1/I2); credit reservation in
 *     dma_rd_core guarantees ring_cnt[p] < CREDIT_WIN on every push.
 *   - Read scheduler reads only registered state (never rd_rsp_rdy).
 *   - OUT_DEPTH = 4 (>= RAM_LATENCY + 2 for L in {1, 2}) sustains 1 beat
 *     per cycle on a single port without bubbles.
 *   - Every ring_cnt, inflight, and ob_cnt counter has one next equation (I5).
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module dma_rsp_plane #(
    parameter W           = 16,
    parameter N_RD        = 2,
    parameter MAX_REQ     = 4096,
    parameter RTAG_W      = 16,
    parameter CREDIT_WIN  = 64,
    parameter RAM_LATENCY = 1,
    parameter LOG2_W      = $clog2(W),
    parameter OFF_W       = $clog2(MAX_REQ + W),
    parameter OFF_WIN_W   = OFF_W - LOG2_W,
    parameter RD_PORT_W   = (N_RD <= 1) ? 1 : $clog2(N_RD)
) (
    input wire clk,
    input wire rst,

    // Single-cycle push from completion control (no backpressure, I1/I2)
    input wire                 push_vld_i,
    input wire [RD_PORT_W-1:0] push_port_i,
    input wire [   RTAG_W-1:0] push_rtag_i,
    input wire [OFF_WIN_W-1:0] push_off_win_i,
    input wire [      W*8-1:0] push_data_i,
    input wire [   LOG2_W-1:0] push_lo_i,
    input wire [   LOG2_W-1:0] push_hi_i,
    input wire                 push_empty_i,
    input wire                 push_last_i,
    input wire                 push_err_i,
    input wire [          2:0] push_cause_i,

    // Per-port pop pulse (returns 1 credit to Credit[p])
    output wire [N_RD-1:0] rsp_pop_o,

    // Client read-response ports (registered outputs from OutBuf[p])
    output wire [   N_RD*OFF_W-1:0] rd_rsp_offset_o,
    output wire [     N_RD*W*8-1:0] rd_rsp_data_o,
    output wire [       N_RD*W-1:0] rd_rsp_be_o,
    output wire [         N_RD-1:0] rd_rsp_err_o,
    output wire [       N_RD*3-1:0] rd_rsp_cause_o,
    output wire [  N_RD*RTAG_W-1:0] rd_rsp_rtag_o,
    output wire [         N_RD-1:0] rd_rsp_last_o,
    output wire [         N_RD-1:0] rd_rsp_vld,
    input  wire [         N_RD-1:0] rd_rsp_rdy
);

localparam PTR_W      = $clog2(CREDIT_WIN);
localparam [PTR_W-1:0]     PTR_ONE   = 1;
localparam [RD_PORT_W-1:0] PORT_ONE  = 1;
localparam [RD_PORT_W-1:0] PORT_LAST = N_RD - 1;
localparam RAM_DEPTH  = N_RD * CREDIT_WIN;
localparam RAM_ADDR_W = (RAM_DEPTH <= 1) ? 1 : $clog2(RAM_DEPTH);
localparam ENTRY_W    = W * 8 + 2 * LOG2_W + 1 + OFF_WIN_W + RTAG_W + 1 + 1 + 3;

// Field bit offsets inside RAM entry (LSB -> MSB)
localparam F_DATA_LO  = 0;
localparam F_LO_LO    = F_DATA_LO + W * 8;
localparam F_HI_LO    = F_LO_LO + LOG2_W;
localparam F_EMPTY_LO = F_HI_LO + LOG2_W;
localparam F_OFF_LO   = F_EMPTY_LO + 1;
localparam F_RTAG_LO  = F_OFF_LO + OFF_WIN_W;
localparam F_LAST_LO  = F_RTAG_LO + RTAG_W;
localparam F_ERR_LO   = F_LAST_LO + 1;
localparam F_CAUSE_LO = F_ERR_LO + 1;

// OutBuf depth 4 (>= L + 2 for L in {1, 2}): sustains 1 beat/cycle without
// reading rd_rsp_rdy in the RAM read scheduler.
localparam OUT_DEPTH  = 4;
localparam OUT_CNT_W  = 3;
localparam OB_ENTRY_W = W * 8 + W + OFF_WIN_W + RTAG_W + 1 + 1 + 3;

localparam OB_DATA_LO  = 0;
localparam OB_BE_LO    = OB_DATA_LO + W * 8;
localparam OB_OFF_LO   = OB_BE_LO + W;
localparam OB_RTAG_LO  = OB_OFF_LO + OFF_WIN_W;
localparam OB_LAST_LO  = OB_RTAG_LO + RTAG_W;
localparam OB_ERR_LO   = OB_LAST_LO + 1;
localparam OB_CAUSE_LO = OB_ERR_LO + 1;

// Per-port ring & OutBuf state exposed as packed vectors for clean RR/muxing
wire [N_RD*PTR_W-1:0] ring_head_vec;
wire [N_RD*PTR_W-1:0] ring_tail_vec;
wire [      N_RD-1:0] rd_can_vec;

// RR read scheduler
reg  [RD_PORT_W-1:0] rr_ptr_q;
reg                  rd_grant_vld;
reg  [RD_PORT_W-1:0] rd_grant_port;

integer rr_i;
reg [RD_PORT_W-1:0] rr_idx;
always @(*) begin
    rd_grant_vld  = 1'b0;
    rd_grant_port = {RD_PORT_W{1'b0}};
    rr_idx        = rr_ptr_q;
    for (rr_i = 0; rr_i < N_RD; rr_i = rr_i + 1) begin
        if (!rd_grant_vld && rd_can_vec[rr_idx]) begin
            rd_grant_vld  = 1'b1;
            rd_grant_port = rr_idx;
        end
        if (rr_idx == N_RD - 1) begin
            rr_idx = 0;
        end else begin
            rr_idx = rr_idx + 1;
        end
    end
end

always @(posedge clk) begin
    if (rst) begin
        rr_ptr_q <= {RD_PORT_W{1'b0}};
    end else if (rd_grant_vld) begin
        if (rd_grant_port == PORT_LAST) begin
            rr_ptr_q <= {RD_PORT_W{1'b0}};
        end else begin
            rr_ptr_q <= rd_grant_port + PORT_ONE;
        end
    end
end

// RAM address and write-data muxes
wire [     PTR_W-1:0] push_tail_ptr = ring_tail_vec[push_port_i*PTR_W +: PTR_W];
wire [     PTR_W-1:0] rd_head_ptr   = ring_head_vec[rd_grant_port*PTR_W +: PTR_W];

wire [RAM_ADDR_W-1:0] ram_waddr;
wire [RAM_ADDR_W-1:0] ram_raddr;

generate
    if (N_RD == 1) begin : gen_addr_single
        assign ram_waddr = push_tail_ptr;
        assign ram_raddr = rd_head_ptr;
    end else begin : gen_addr_multi
        wire [RD_PORT_W+PTR_W-1:0] full_waddr = {push_port_i, push_tail_ptr};
        wire [RD_PORT_W+PTR_W-1:0] full_raddr = {rd_grant_port, rd_head_ptr};
        assign ram_waddr = full_waddr[RAM_ADDR_W-1:0];
        assign ram_raddr = full_raddr[RAM_ADDR_W-1:0];
    end
endgenerate

wire               ram_we = push_vld_i;
wire [ENTRY_W-1:0] ram_wdata = {
    push_cause_i,
    push_err_i,
    push_last_i,
    push_rtag_i,
    push_off_win_i,
    push_empty_i,
    push_hi_i,
    push_lo_i,
    push_data_i
};
wire               ram_re = rd_grant_vld;
wire               ram_rd_cmd_ready;
wire               ram_rd_resp_valid;
wire [ENTRY_W-1:0] ram_rdata;
wire               ram_wr_cmd_ready;
wire               ram_wr_resp_valid;

// Fixed-name 1R1W memory seam matching stream-memory 1R1W port contract
dma_rsp_ram u_rsp_ram (
    .clk          (clk),
    .rst_n        (~rst),
    .rd_cmd_valid (ram_re),
    .rd_cmd_ready (ram_rd_cmd_ready),
    .rd_cmd_addr  (ram_raddr),
    .rd_resp_valid(ram_rd_resp_valid),
    .rd_resp_ready(1'b1),
    .rd_resp_data (ram_rdata),
    .wr_cmd_valid (ram_we),
    .wr_cmd_ready (ram_wr_cmd_ready),
    .wr_cmd_addr  (ram_waddr),
    .wr_cmd_data  (ram_wdata),
    .wr_resp_valid(ram_wr_resp_valid),
    .wr_resp_ready(1'b1)
);

// L-stage read-in-flight pipeline carrying destination port
wire                 pipe_out_vld;
wire [RD_PORT_W-1:0] pipe_out_port;

generate
    if (RAM_LATENCY == 1) begin : gen_pipe_l1
        reg                 p0_vld_q;
        reg [RD_PORT_W-1:0] p0_port_q;
        always @(posedge clk) begin
            if (rst) begin
                p0_vld_q  <= 1'b0;
                p0_port_q <= {RD_PORT_W{1'b0}};
            end else begin
                p0_vld_q  <= ram_re;
                p0_port_q <= rd_grant_port;
            end
        end
        assign pipe_out_vld  = p0_vld_q;
        assign pipe_out_port = p0_port_q;
    end else begin : gen_pipe_l2
        reg                 p0_vld_q,  p1_vld_q;
        reg [RD_PORT_W-1:0] p0_port_q, p1_port_q;
        always @(posedge clk) begin
            if (rst) begin
                p0_vld_q  <= 1'b0;
                p1_vld_q  <= 1'b0;
                p0_port_q <= {RD_PORT_W{1'b0}};
                p1_port_q <= {RD_PORT_W{1'b0}};
            end else begin
                p0_vld_q  <= ram_re;
                p0_port_q <= rd_grant_port;
                p1_vld_q  <= p0_vld_q;
                p1_port_q <= p0_port_q;
            end
        end
        assign pipe_out_vld  = p1_vld_q;
        assign pipe_out_port = p1_port_q;
    end
endgenerate

// Unpack RAM read data and reconstruct full W-bit byte enable before OutBuf
wire [      W*8-1:0] dec_data    = ram_rdata[F_DATA_LO +: W*8];
wire [   LOG2_W-1:0] dec_lo      = ram_rdata[F_LO_LO +: LOG2_W];
wire [   LOG2_W-1:0] dec_hi      = ram_rdata[F_HI_LO +: LOG2_W];
wire                 dec_empty   = ram_rdata[F_EMPTY_LO];
wire [OFF_WIN_W-1:0] dec_off_win = ram_rdata[F_OFF_LO +: OFF_WIN_W];
wire [   RTAG_W-1:0] dec_rtag    = ram_rdata[F_RTAG_LO +: RTAG_W];
wire                 dec_last    = ram_rdata[F_LAST_LO];
wire                 dec_err     = ram_rdata[F_ERR_LO];
wire [          2:0] dec_cause   = ram_rdata[F_CAUSE_LO +: 3];

reg [W-1:0] dec_be;
integer lane_i;
always @(*) begin
    for (lane_i = 0; lane_i < W; lane_i = lane_i + 1) begin
        dec_be[lane_i] = !dec_empty && (lane_i >= dec_lo) && (lane_i <= dec_hi);
    end
end

wire [OB_ENTRY_W-1:0] ob_push_entry = {
    dec_cause,
    dec_err,
    dec_last,
    dec_rtag,
    dec_off_win,
    dec_be,
    dec_data
};

// Per-port ring pointers, inflight counter, and registered OutBuf[p]
genvar gp;
generate
    for (gp = 0; gp < N_RD; gp = gp + 1) begin : gen_port
        reg [PTR_W-1:0] ring_head_q;
        reg [PTR_W-1:0] ring_tail_q;
        reg [  PTR_W:0] ring_cnt_q;

        reg [OUT_CNT_W-1:0] inflight_q;
        reg [OUT_CNT_W-1:0] ob_cnt_q;

        wire ring_push = push_vld_i && (push_port_i == gp[RD_PORT_W-1:0]);
        wire ring_pop  = rd_grant_vld && (rd_grant_port == gp[RD_PORT_W-1:0]);
        wire ob_push   = pipe_out_vld && (pipe_out_port == gp[RD_PORT_W-1:0]);

        wire                  fifo_in_ready;
        wire                  fifo_out_valid;
        wire [OB_ENTRY_W-1:0] fifo_out_data;
        dma_obuf_fifo #(
            .DATA_W(OB_ENTRY_W),
            .DEPTH (OUT_DEPTH)
        ) u_obuf (
            .clk       (clk),
            .rst_n     (~rst),
            .in_valid  (ob_push),
            .in_ready  (fifo_in_ready),
            .in_data   (ob_push_entry),
            .out_valid (fifo_out_valid),
            .out_ready (rd_rsp_rdy[gp]),
            .out_data  (fifo_out_data)
        );

        wire ob_vld = fifo_out_valid;
        wire ob_pop = ob_vld && rd_rsp_rdy[gp];

        assign ring_head_vec[gp*PTR_W +: PTR_W] = ring_head_q;
        assign ring_tail_vec[gp*PTR_W +: PTR_W] = ring_tail_q;
        assign rd_can_vec[gp] = (ring_cnt_q != {(PTR_W + 1){1'b0}})
                             && ((ob_cnt_q + inflight_q) < OUT_DEPTH[OUT_CNT_W-1:0])
                             && fifo_in_ready;
        assign rsp_pop_o[gp] = ob_pop;

        // Ring pointers and count (single next equation, I5)
        always @(posedge clk) begin
            if (rst) begin
                ring_head_q <= {PTR_W{1'b0}};
                ring_tail_q <= {PTR_W{1'b0}};
                ring_cnt_q  <= {(PTR_W + 1){1'b0}};
            end else begin
                if (ring_push) begin
                    ring_tail_q <= ring_tail_q + PTR_ONE;
                end
                if (ring_pop) begin
                    ring_head_q <= ring_head_q + PTR_ONE;
                end
                ring_cnt_q <= ring_cnt_q
                            + {{PTR_W{1'b0}}, ring_push}
                            - {{PTR_W{1'b0}}, ring_pop};
            end
        end

        // In-flight RAM read count (single next equation, I5)
        always @(posedge clk) begin
            if (rst) begin
                inflight_q <= {OUT_CNT_W{1'b0}};
            end else begin
                inflight_q <= inflight_q
                            + {{(OUT_CNT_W - 1){1'b0}}, ring_pop}
                            - {{(OUT_CNT_W - 1){1'b0}}, ob_push};
            end
        end

        // OutBuf[p] occupancy mirror (single next equation, I5). The FIFO
        // owns the storage and its own in_ready; this counter preserves the
        // scheduler's (ob_cnt + inflight) < OUT_DEPTH bound.
        always @(posedge clk) begin
            if (rst) begin
                ob_cnt_q <= {OUT_CNT_W{1'b0}};
            end else begin
                ob_cnt_q <= ob_cnt_q
                          + {{(OUT_CNT_W - 1){1'b0}}, ob_push}
                          - {{(OUT_CNT_W - 1){1'b0}}, ob_pop};
            end
        end

        // Drive public client read-response outputs from OutBuf[p] head
        wire [OB_ENTRY_W-1:0] head_entry = fifo_out_data;
        wire [ OFF_WIN_W-1:0] head_off_w = head_entry[OB_OFF_LO +: OFF_WIN_W];

        assign rd_rsp_vld[gp]                    = ob_vld;
        assign rd_rsp_data_o[gp*W*8 +: W*8]      = head_entry[OB_DATA_LO +: W*8];
        assign rd_rsp_be_o[gp*W +: W]            = head_entry[OB_BE_LO +: W];
        assign rd_rsp_offset_o[gp*OFF_W +: OFF_W] = {head_off_w, {LOG2_W{1'b0}}};
        assign rd_rsp_rtag_o[gp*RTAG_W +: RTAG_W] = head_entry[OB_RTAG_LO +: RTAG_W];
        assign rd_rsp_last_o[gp]                 = head_entry[OB_LAST_LO];
        assign rd_rsp_err_o[gp]                  = head_entry[OB_ERR_LO];
        assign rd_rsp_cause_o[gp*3 +: 3]         = head_entry[OB_CAUSE_LO +: 3];

`ifndef SYNTHESIS
        always @(posedge clk) begin
            if (!rst) begin
                if (ring_push && (ring_cnt_q == CREDIT_WIN[PTR_W:0])) begin
                    $fatal(1, "dma_rsp_plane: port %0d ring overflow", gp);
                end
                if (ob_push && (ob_cnt_q == OUT_DEPTH[OUT_CNT_W-1:0])) begin
                    $fatal(1, "dma_rsp_plane: port %0d OutBuf overflow", gp);
                end
                if (ob_push && !fifo_in_ready) begin
                    $fatal(1, "dma_rsp_plane: port %0d OutBuf push while full", gp);
                end
            end
        end
`endif
    end
endgenerate

`ifndef SYNTHESIS
always @(posedge clk) begin
    if (!rst) begin
        if (ram_we && ram_re && (ram_waddr == ram_raddr)) begin
            $fatal(1, "dma_rsp_plane: same-cycle RAM read/write collision at addr %0d", ram_waddr);
        end
        if (ram_we && !ram_wr_cmd_ready) begin
            $fatal(1, "dma_rsp_plane: dma_rsp_ram backpressured write (violates I1)");
        end
        if (ram_re && !ram_rd_cmd_ready) begin
            $fatal(1, "dma_rsp_plane: dma_rsp_ram backpressured read");
        end
        if (pipe_out_vld && !ram_rd_resp_valid) begin
            $fatal(1, "dma_rsp_plane: RAM read latency mismatch (expected %0d)", RAM_LATENCY);
        end
    end
end
`endif

endmodule

`default_nettype wire
