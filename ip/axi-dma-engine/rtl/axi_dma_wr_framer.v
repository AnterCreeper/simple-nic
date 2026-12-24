/*
 * axi_dma_wr_framer: AXI4 AW/W/B framer for axi-dma-engine.
 *
 * Implements dma-engine-architecture.md §4.4:
 *   - Per-port grant condition: wfrm_vld && wr_dat_vld && (bout < BURST_OUT)
 *     && (relax || bout == 0). The last term enforces O1 WAW ordering on AXI
 *     by waiting for all earlier B responses of the same port before issuing
 *     a relax=0 burst.
 *   - Independent AW and W completion flags so AWVALID never depends on WREADY
 *     and WVALID never depends on AWREADY (AXI4 A3.2.1 compliant).
 *   - AWID = write port index; per-port BURST_OUT-deep queue tracks is_last
 *     and accumulates the first BRESP error across multi-burst writes.
 *   - m_axi_bready is permanently 1'b1 (Invariant I1).
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module axi_dma_wr_framer #(
    parameter AXI_DATA_WIDTH = 128,
    parameter AXI_ADDR_WIDTH = 64,
    parameter AXI_ID_WIDTH   = 5,
    parameter N_WR           = 2,
    parameter BURST_OUT      = 4,
    parameter AW_CACHE       = 4'b1111,
    parameter AW_PROT        = 3'b000,
    parameter W              = AXI_DATA_WIDTH / 8,
    parameter LOG2_W         = $clog2(W),
    parameter WR_PORT_W      = (N_WR <= 1) ? 1 : $clog2(N_WR),
    parameter NWIN_W         = $clog2((4096 / W) + 1)
) (
    input wire clk,
    input wire rst,

    // Frame descriptors from dma_wr_core
    input  wire [              N_WR-1:0] wfrm_vld_i,
    input  wire [N_WR*AXI_ADDR_WIDTH-1:0] wfrm_addr_i,
    input  wire [        N_WR*NWIN_W-1:0] wfrm_nwin_i,
    input  wire [              N_WR-1:0] wfrm_relax_i,
    input  wire [              N_WR-1:0] wfrm_is_last_i,
    output wire [              N_WR-1:0] wfrm_done_o,

    // Client write data streams (direct cut-through, data bypasses dma_core)
    input  wire [N_WR*W*8-1:0] wr_dat_data_i,
    input  wire [  N_WR*W-1:0] wr_dat_be_i,
    input  wire [    N_WR-1:0] wr_dat_vld,
    output wire [    N_WR-1:0] wr_dat_rdy,

    // Write completion event to dma_wr_core (single-cycle, no ready)
    output wire                 wcpl_vld_o,
    output wire [WR_PORT_W-1:0] wcpl_port_o,
    output wire                 wcpl_err_o,
    output wire [          2:0] wcpl_cause_o,

    // Protocol violation pulse (unknown BID or BRESP==EXOKAY) -> dma_err_o[2]
    output wire err_proto_pulse_o,

    // AXI4 AW / W / B channels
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
    output wire                      m_axi_bready
);

localparam BQ_PTR_W = (BURST_OUT <= 1) ? 1 : $clog2(BURST_OUT);
localparam BQ_CNT_W = $clog2(BURST_OUT + 1);

localparam [WR_PORT_W-1:0] PORT_ONE  = 1;
localparam [WR_PORT_W-1:0] PORT_LAST = N_WR - 1;
localparam [   NWIN_W-1:0] NWIN_ONE  = 1;
localparam [ BQ_PTR_W-1:0] BQP_ONE   = 1;
localparam [ BQ_PTR_W-1:0] BQP_LAST  = BURST_OUT - 1;
localparam [ BQ_CNT_W-1:0] BQC_ONE   = 1;

// I1: B channel is never backpressured
assign m_axi_bready = 1'b1;

// Per-port burst-queue state exported for arbitration and B handling
wire [        N_WR-1:0] wcand_vec;
wire [        N_WR-1:0] bout_nz_vec;
wire [        N_WR-1:0] bq_head_last_vec;
wire [        N_WR-1:0] berr_vec;
wire [      N_WR*3-1:0] bcause_vec;

// Active burst state
reg                      act_aw_q;
reg                      act_w_q;
reg [     WR_PORT_W-1:0] act_port_q;
reg [AXI_ADDR_WIDTH-1:0] act_awaddr_q;
reg [               7:0] act_awlen_q;
reg [        NWIN_W-1:0] act_rem_beats_q;

wire busy = act_aw_q || act_w_q;

// RR write-port arbiter when !busy
reg [WR_PORT_W-1:0] wrr_ptr_q;
reg                 grant_any;
reg [WR_PORT_W-1:0] grant_port;

integer wi;
reg [WR_PORT_W-1:0] w_idx;
always @(*) begin
    grant_any  = 1'b0;
    grant_port = {WR_PORT_W{1'b0}};
    w_idx      = wrr_ptr_q;
    for (wi = 0; wi < N_WR; wi = wi + 1) begin
        if (!grant_any && wcand_vec[w_idx]) begin
            grant_any  = 1'b1;
            grant_port = w_idx;
        end
        if (w_idx == N_WR - 1) begin
            w_idx = 0;
        end else begin
            w_idx = w_idx + 1;
        end
    end
end

wire grant_fire = !busy && grant_any;

wire [AXI_ADDR_WIDTH-1:0] gnt_addr   = wfrm_addr_i[grant_port*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH];
wire [        NWIN_W-1:0] gnt_nwin   = wfrm_nwin_i[grant_port*NWIN_W +: NWIN_W];
wire [               9:0] gnt_len_m1 = {{(10 - NWIN_W){1'b0}}, gnt_nwin} - 10'd1;

// Active AW and W handshakes (mutually independent, AXI4 compliant)
wire aw_next     = act_aw_q && !m_axi_awready;

wire w_vld_int   = act_w_q && wr_dat_vld[act_port_q];
wire w_last_int  = (act_rem_beats_q == NWIN_ONE);
wire w_fire      = w_vld_int && m_axi_wready;
wire w_last_fire = w_fire && w_last_int;
wire w_next      = act_w_q && !w_last_fire;

wire frame_finish = busy && !aw_next && !w_next;

always @(posedge clk) begin
    if (rst) begin
        wrr_ptr_q       <= {WR_PORT_W{1'b0}};
        act_aw_q        <= 1'b0;
        act_w_q         <= 1'b0;
        act_port_q      <= {WR_PORT_W{1'b0}};
        act_awaddr_q    <= {AXI_ADDR_WIDTH{1'b0}};
        act_awlen_q     <= 8'd0;
        act_rem_beats_q <= {NWIN_W{1'b0}};
    end else if (grant_fire) begin
        if (grant_port == PORT_LAST) begin
            wrr_ptr_q <= {WR_PORT_W{1'b0}};
        end else begin
            wrr_ptr_q <= grant_port + PORT_ONE;
        end
        act_aw_q        <= 1'b1;
        act_w_q         <= 1'b1;
        act_port_q      <= grant_port;
        act_awaddr_q    <= gnt_addr;
        act_awlen_q     <= gnt_len_m1[7:0];
        act_rem_beats_q <= gnt_nwin;
    end else if (busy) begin
        act_aw_q <= aw_next;
        act_w_q  <= w_next;
        if (w_fire && !w_last_int) begin
            act_rem_beats_q <= act_rem_beats_q - NWIN_ONE;
        end
    end
end

// Drive AXI4 AW and W outputs
generate
    if (AXI_ID_WIDTH > WR_PORT_W) begin : gen_awid_pad
        assign m_axi_awid = {{(AXI_ID_WIDTH - WR_PORT_W){1'b0}}, act_port_q};
    end else begin : gen_awid_eq
        assign m_axi_awid = act_port_q[AXI_ID_WIDTH-1:0];
    end
endgenerate

assign m_axi_awaddr  = act_awaddr_q;
assign m_axi_awlen   = act_awlen_q;
assign m_axi_awsize  = LOG2_W[2:0];
assign m_axi_awburst = 2'b01;  // INCR
assign m_axi_awcache = AW_CACHE;
assign m_axi_awprot  = AW_PROT;
assign m_axi_awvalid = act_aw_q;

assign m_axi_wvalid  = w_vld_int;
assign m_axi_wdata   = wr_dat_data_i[act_port_q*W*8 +: W*8];
assign m_axi_wstrb   = wr_dat_be_i[act_port_q*W +: W];
assign m_axi_wlast   = w_last_int;

// B-channel decoding
wire                 b_in_range  = ({1'b0, m_axi_bid} < N_WR);
wire [WR_PORT_W-1:0] b_port      = m_axi_bid[WR_PORT_W-1:0];
wire                 b_valid_hit = m_axi_bvalid && b_in_range && bout_nz_vec[b_port];
wire                 b_unknown   = m_axi_bvalid && !b_valid_hit;
wire                 b_exokay    = b_valid_hit && (m_axi_bresp == 2'b01);
wire                 b_err       = m_axi_bresp[1];
wire [          2:0] b_cause     = (m_axi_bresp == 2'b11) ? 3'd1
                                 : (m_axi_bresp == 2'b10) ? 3'd2
                                 : 3'd0;

wire       b_head_last = bq_head_last_vec[b_port];
wire       b_prev_err  = berr_vec[b_port];
wire [2:0] b_prev_cause = bcause_vec[b_port*3 +: 3];
wire       b_comb_err  = b_prev_err || b_err;
wire [2:0] b_comb_cause = b_prev_err ? b_prev_cause : b_cause;

assign wcpl_vld_o        = b_valid_hit && b_head_last;
assign wcpl_port_o       = b_port;
assign wcpl_err_o        = b_comb_err;
assign wcpl_cause_o      = b_comb_cause;
assign err_proto_pulse_o = b_unknown || b_exokay;

// Per-port burstq[p], error accumulator, wr_dat_rdy, and wfrm_done_o
genvar gp;
generate
    for (gp = 0; gp < N_WR; gp = gp + 1) begin : gen_wr_port
        reg [BURST_OUT-1:0] bq_last_q;
        reg [ BQ_PTR_W-1:0] bq_head_q;
        reg [ BQ_PTR_W-1:0] bq_tail_q;
        reg [ BQ_CNT_W-1:0] bout_q;
        reg                 berr_q;
        reg [          2:0] bcause_q;

        wire bq_push = grant_fire && (grant_port == gp[WR_PORT_W-1:0]);
        wire bq_pop  = b_valid_hit && (b_port == gp[WR_PORT_W-1:0]);

        wire [BQ_PTR_W-1:0] bq_tail_next = (BURST_OUT == 1) ? {BQ_PTR_W{1'b0}}
                                         : (bq_tail_q == BQP_LAST) ? {BQ_PTR_W{1'b0}}
                                         : (bq_tail_q + BQP_ONE);
        wire [BQ_PTR_W-1:0] bq_head_next = (BURST_OUT == 1) ? {BQ_PTR_W{1'b0}}
                                         : (bq_head_q == BQP_LAST) ? {BQ_PTR_W{1'b0}}
                                         : (bq_head_q + BQP_ONE);

        assign wcand_vec[gp] = wfrm_vld_i[gp]
                            && wr_dat_vld[gp]
                            && (bout_q < BURST_OUT[BQ_CNT_W-1:0])
                            && (wfrm_relax_i[gp] || (bout_q == {BQ_CNT_W{1'b0}}));

        assign bout_nz_vec[gp]      = (bout_q != {BQ_CNT_W{1'b0}});
        assign bq_head_last_vec[gp] = bq_last_q[bq_head_q];
        assign berr_vec[gp]         = berr_q;
        assign bcause_vec[gp*3 +: 3] = bcause_q;

        assign wr_dat_rdy[gp]  = (act_w_q && (act_port_q == gp[WR_PORT_W-1:0])) ? m_axi_wready : 1'b0;
        assign wfrm_done_o[gp] = frame_finish && (act_port_q == gp[WR_PORT_W-1:0]);

        always @(posedge clk) begin
            if (rst) begin
                bq_last_q <= {BURST_OUT{1'b0}};
                bq_head_q <= {BQ_PTR_W{1'b0}};
                bq_tail_q <= {BQ_PTR_W{1'b0}};
                bout_q    <= {BQ_CNT_W{1'b0}};
                berr_q    <= 1'b0;
                bcause_q  <= 3'd0;
            end else begin
                if (bq_push) begin
                    bq_last_q[bq_tail_q] <= wfrm_is_last_i[gp];
                    bq_tail_q            <= bq_tail_next;
                end
                if (bq_pop) begin
                    bq_head_q <= bq_head_next;
                    if (bq_last_q[bq_head_q]) begin
                        berr_q   <= 1'b0;
                        bcause_q <= 3'd0;
                    end else if (!berr_q && b_err) begin
                        berr_q   <= 1'b1;
                        bcause_q <= b_cause;
                    end
                end
                // Single next equation (I5)
                bout_q <= bout_q
                        + (bq_push ? BQC_ONE : {BQ_CNT_W{1'b0}})
                        - (bq_pop  ? BQC_ONE : {BQ_CNT_W{1'b0}});
            end
        end
    end
endgenerate

endmodule

`default_nettype wire
