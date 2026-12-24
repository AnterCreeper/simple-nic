/*
 * dma_wr_core: per-port write frontend (WrFront[p]) and three-pointer
 * completion queue (WrRspQ[p]).
 *
 * Implements dma-engine-architecture.md §4.1-§4.2 & §5:
 *   - WrFront[p]: accepts one write request at a time (W3), slices at
 *     cfg_wr_slice_bytes_i (power of 2 in [W, 4096]), presents registered
 *     frame descriptors (wfrm_*) to the binding's WrFramer, and advances
 *     when wfrm_done_i[p] pulses at the frame's completion.
 *   - WrRspQ[p]: depth WR_RSP_DEPTH three-pointer queue (tail = accept,
 *     cpl = transport completion, head = client pop), preserving per-port
 *     acceptance order (W6) and isolating wr_rsp backpressure per port (W7).
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module dma_wr_core #(
    parameter W            = 16,
    parameter ADDR_W       = 64,
    parameter N_WR         = 2,
    parameter MAX_REQ      = 4096,
    parameter RTAG_W       = 16,
    parameter WR_RSP_DEPTH = 8,
    parameter LOG2_W       = $clog2(W),
    parameter LEN_W        = (MAX_REQ <= 1) ? 1 : $clog2(MAX_REQ + 1),
    parameter WR_PORT_W    = (N_WR <= 1) ? 1 : $clog2(N_WR),
    parameter NWIN_W       = $clog2((4096 / W) + 1)
) (
    input wire clk,
    input wire rst,

    // Write slice boundary in bytes (power of 2 in [W, 4096])
    input wire [12:0] cfg_wr_slice_bytes_i,

    // Client write requests
    input  wire [N_WR*ADDR_W-1:0] wr_req_addr_i,
    input  wire [ N_WR*LEN_W-1:0] wr_req_len_i,
    input  wire [N_WR*RTAG_W-1:0] wr_req_rtag_i,
    input  wire [       N_WR-1:0] wr_req_relax_i,
    input  wire [       N_WR-1:0] wr_req_vld,
    output wire [       N_WR-1:0] wr_req_rdy,

    // Client write responses (in-order per port)
    output wire [       N_WR-1:0] wr_rsp_err_o,
    output wire [     N_WR*3-1:0] wr_rsp_cause_o,
    output wire [N_WR*RTAG_W-1:0] wr_rsp_rtag_o,
    output wire [       N_WR-1:0] wr_rsp_vld,
    input  wire [       N_WR-1:0] wr_rsp_rdy,

    // Per-port frame descriptors to binding WrFramer (registered)
    output wire [       N_WR-1:0] wfrm_vld_o,
    output wire [N_WR*ADDR_W-1:0] wfrm_addr_o,
    output wire [ N_WR*LEN_W-1:0] wfrm_len_o,
    output wire [N_WR*NWIN_W-1:0] wfrm_nwin_o,
    output wire [       N_WR-1:0] wfrm_relax_o,
    output wire [       N_WR-1:0] wfrm_is_last_o,
    input  wire [       N_WR-1:0] wfrm_done_i,

    // Write completion event from binding (single-cycle, no ready)
    input wire                 wcpl_vld_i,
    input wire [WR_PORT_W-1:0] wcpl_port_i,
    input wire                 wcpl_err_i,
    input wire [          2:0] wcpl_cause_i
);

localparam W_IDLE  = 2'd0;
localparam W_CALC  = 2'd1;
localparam W_READY = 2'd2;

localparam QP_W   = (WR_RSP_DEPTH <= 1) ? 1 : $clog2(WR_RSP_DEPTH);
localparam QCNT_W = $clog2(WR_RSP_DEPTH + 1);

localparam [  QP_W-1:0] QP_ONE   = 1;
localparam [  QP_W-1:0] QP_LAST  = WR_RSP_DEPTH - 1;
localparam [QCNT_W-1:0] QCNT_ONE = 1;
localparam [NWIN_W-1:0] NWIN_ONE = 1;

wire [11:0] wr_slice_mask = cfg_wr_slice_bytes_i[11:0] - 12'd1;

genvar gp;
generate
    for (gp = 0; gp < N_WR; gp = gp + 1) begin : gen_wr_port
        // WrFront[p] cursor
        reg [       1:0] wcur_state_q;
        reg [ADDR_W-1:0] wcur_addr_q;
        reg [ LEN_W-1:0] wcur_rem_q;
        reg              wcur_relax_q;

        // Precomputed frame descriptor
        reg [ LEN_W-1:0] wfrm_len_q;
        reg [NWIN_W-1:0] wfrm_nwin_q;
        reg              wfrm_is_last_q;

        // WrRspQ[p] three-pointer queue (packed vectors for iverilog safety)
        reg [WR_RSP_DEPTH*RTAG_W-1:0] q_rtag_q;
        reg [       WR_RSP_DEPTH-1:0] q_err_q;
        reg [     WR_RSP_DEPTH*3-1:0] q_cause_q;

        reg [  QP_W-1:0] ptr_tail_q;
        reg [  QP_W-1:0] ptr_cpl_q;
        reg [  QP_W-1:0] ptr_head_q;
        reg [QCNT_W-1:0] occ_q;
        reg [QCNT_W-1:0] done_cnt_q;

        wire port_req_rdy  = (wcur_state_q == W_IDLE) && (occ_q < WR_RSP_DEPTH[QCNT_W-1:0]);
        wire port_req_fire = wr_req_vld[gp] && port_req_rdy;
        wire port_rsp_vld  = (done_cnt_q != {QCNT_W{1'b0}});
        wire port_rsp_fire = port_rsp_vld && wr_rsp_rdy[gp];
        wire port_wcpl     = wcpl_vld_i && (wcpl_port_i == gp[WR_PORT_W-1:0]);

        assign wr_req_rdy[gp] = port_req_rdy;

        wire [ADDR_W-1:0] req_addr = wr_req_addr_i[gp*ADDR_W +: ADDR_W];
        wire [ LEN_W-1:0] req_len  = wr_req_len_i[gp*LEN_W +: LEN_W];
        wire [RTAG_W-1:0] req_rtag = wr_req_rtag_i[gp*RTAG_W +: RTAG_W];
        wire              req_rlx  = wr_req_relax_i[gp];

        // Frame slice calculation for W_CALC
        wire [13:0] calc_addr_mod = {2'b00, (wcur_addr_q[11:0] & wr_slice_mask)};
        wire [13:0] calc_room     = {1'b0, cfg_wr_slice_bytes_i} - calc_addr_mod;
        wire [13:0] calc_rem_14   = {{(14 - LEN_W){1'b0}}, wcur_rem_q};
        wire [13:0] calc_flen_14  = (calc_rem_14 <= calc_room) ? calc_rem_14 : calc_room;
        wire [13:0] calc_span_14  = {{(14 - LOG2_W){1'b0}}, wcur_addr_q[LOG2_W-1:0]}
                                  + calc_flen_14 - 14'd1;
        wire [NWIN_W-1:0] calc_nwin = calc_span_14[12:LOG2_W] + NWIN_ONE;
        wire              calc_last = (calc_flen_14 == calc_rem_14);

        // Pointer wrap helpers (support any WR_RSP_DEPTH >= 1)
        wire [QP_W-1:0] tail_next = (WR_RSP_DEPTH == 1) ? {QP_W{1'b0}}
                                  : (ptr_tail_q == QP_LAST) ? {QP_W{1'b0}}
                                  : (ptr_tail_q + QP_ONE);
        wire [QP_W-1:0] cpl_next  = (WR_RSP_DEPTH == 1) ? {QP_W{1'b0}}
                                  : (ptr_cpl_q == QP_LAST) ? {QP_W{1'b0}}
                                  : (ptr_cpl_q + QP_ONE);
        wire [QP_W-1:0] head_next = (WR_RSP_DEPTH == 1) ? {QP_W{1'b0}}
                                  : (ptr_head_q == QP_LAST) ? {QP_W{1'b0}}
                                  : (ptr_head_q + QP_ONE);

        // WrFront[p] cursor FSM
        always @(posedge clk) begin
            if (rst) begin
                wcur_state_q   <= W_IDLE;
                wcur_addr_q    <= {ADDR_W{1'b0}};
                wcur_rem_q     <= {LEN_W{1'b0}};
                wcur_relax_q   <= 1'b0;
                wfrm_len_q     <= {LEN_W{1'b0}};
                wfrm_nwin_q    <= {NWIN_W{1'b0}};
                wfrm_is_last_q <= 1'b0;
            end else begin
                case (wcur_state_q)
                W_IDLE: begin
                    if (port_req_fire) begin
                        wcur_state_q <= W_CALC;
                        wcur_addr_q  <= req_addr;
                        wcur_rem_q   <= req_len;
                        wcur_relax_q <= req_rlx;
                    end
                end
                W_CALC: begin
                    wfrm_len_q     <= calc_flen_14[LEN_W-1:0];
                    wfrm_nwin_q    <= calc_nwin;
                    wfrm_is_last_q <= calc_last;
                    wcur_state_q   <= W_READY;
                end
                W_READY: begin
                    if (wfrm_done_i[gp]) begin
                        if (wfrm_is_last_q) begin
                            wcur_state_q <= W_IDLE;
                        end else begin
                            wcur_addr_q  <= wcur_addr_q + {{(ADDR_W - LEN_W){1'b0}}, wfrm_len_q};
                            wcur_rem_q   <= wcur_rem_q - wfrm_len_q;
                            wcur_state_q <= W_CALC;
                        end
                    end
                end
                default: wcur_state_q <= W_IDLE;
                endcase
            end
        end

        // WrRspQ[p] storage and pointers (single next equations, I5)
        always @(posedge clk) begin
            if (rst) begin
                ptr_tail_q <= {QP_W{1'b0}};
                ptr_cpl_q  <= {QP_W{1'b0}};
                ptr_head_q <= {QP_W{1'b0}};
                occ_q      <= {QCNT_W{1'b0}};
                done_cnt_q <= {QCNT_W{1'b0}};
            end else begin
                if (port_req_fire) begin
                    q_rtag_q[ptr_tail_q*RTAG_W +: RTAG_W] <= req_rtag;
                    ptr_tail_q <= tail_next;
                end
                if (port_wcpl) begin
                    q_err_q[ptr_cpl_q]          <= wcpl_err_i;
                    q_cause_q[ptr_cpl_q*3 +: 3] <= wcpl_cause_i;
                    ptr_cpl_q <= cpl_next;
                end
                if (port_rsp_fire) begin
                    ptr_head_q <= head_next;
                end
                occ_q <= occ_q
                       + (port_req_fire ? QCNT_ONE : {QCNT_W{1'b0}})
                       - (port_rsp_fire ? QCNT_ONE : {QCNT_W{1'b0}});
                done_cnt_q <= done_cnt_q
                            + (port_wcpl     ? QCNT_ONE : {QCNT_W{1'b0}})
                            - (port_rsp_fire ? QCNT_ONE : {QCNT_W{1'b0}});
            end
        end

        // Outputs to binding WrFramer
        assign wfrm_vld_o[gp]                     = (wcur_state_q == W_READY);
        assign wfrm_addr_o[gp*ADDR_W +: ADDR_W]   = wcur_addr_q;
        assign wfrm_len_o[gp*LEN_W +: LEN_W]      = wfrm_len_q;
        assign wfrm_nwin_o[gp*NWIN_W +: NWIN_W]   = wfrm_nwin_q;
        assign wfrm_relax_o[gp]                   = wcur_relax_q;
        assign wfrm_is_last_o[gp]                 = wfrm_is_last_q;

        // Outputs to client write-response channel
        assign wr_rsp_vld[gp]                     = port_rsp_vld;
        assign wr_rsp_rtag_o[gp*RTAG_W +: RTAG_W] = q_rtag_q[ptr_head_q*RTAG_W +: RTAG_W];
        assign wr_rsp_err_o[gp]                   = q_err_q[ptr_head_q];
        assign wr_rsp_cause_o[gp*3 +: 3]          = q_cause_q[ptr_head_q*3 +: 3];

`ifndef SYNTHESIS
        wire [13:0] req_len_14 = {{(14 - LEN_W){1'b0}}, req_len};
        always @(posedge clk) begin
            if (!rst) begin
                if (port_wcpl && (done_cnt_q >= occ_q)) begin
                    $fatal(1, "dma_wr_core: port %0d wcpl with no uncompleted request", gp);
                end
                if (wfrm_done_i[gp] && (wcur_state_q != W_READY)) begin
                    $fatal(1, "dma_wr_core: port %0d wfrm_done while not W_READY", gp);
                end
                if (port_req_fire && (req_len == {LEN_W{1'b0}} || req_len > MAX_REQ[LEN_W-1:0])) begin
                    $fatal(1, "dma_wr_core: port %0d invalid wr_req_len %0d", gp, req_len);
                end
                if (port_req_fire && (({2'b00, req_addr[11:0]} + req_len_14) > 14'd4096)) begin
                    $fatal(1, "dma_wr_core: port %0d wr_req crosses 4KB boundary", gp);
                end
            end
        end
`endif
    end
endgenerate

endmodule

`default_nettype wire
