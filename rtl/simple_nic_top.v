/*
 * simple_nic_top: KR260 10G NIC + SFP+ I2C platform shell.
 *
 * Two clock domains, two axil_regmap shells (zero hand-written register
 * responders):
 *   1. clk (PS FCLK0, 100 MHz) — `shell` (axil_regmap, 5 pages, 4B stride):
 *        0x0000..0x0018  i2c-host page 0 (CTRL..IRQ_ENABLE)
 *        0x1000..0x1004  i2c-host page 1 (TX_FIFO, RX_FIFO)
 *        0x9000..0x90FF  TX queue pair (4 queues x 16 regs)
 *        0xA000..0xA0FF  RX queue pair (4 queues x 16 regs)
 *        0xC000..0xC050  NIC status, error rows, RSS steering, pause, ibuf rules
 *   2. mac_clk (macphy10_top.xgmii_clk, 156.25 MHz) — `macphy10_top`'s
 *      own axil_regmap, reached via axil_cdc:
 *        0xE000..0xE0FF  vendor page (GT_CAPS/SERDES_CTRL/GT_ANALOG/
 *                        GT_STATUS, MAC_CTRL/MAC_STATUS, MAC counters)
 *        0xE100..0xE1FF  clause-45 MMD1 (PMA/PMD)
 *        0xE200..0xE2FF  clause-45 MMD3 (PCS)
 *
 * macphy10_top owns the GTH and crosses the recovered-clock RX stream
 * to mac_clk internally (macphy10_rx_cdc), so there is no recovered-clock
 * domain in this module. Packet data crosses a clock boundary once per
 * direction inside ebuf (nic_tx_mac_cdc) and ibuf (nic_rx_mac_cdc).
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module simple_nic_top #
(
    parameter        FIFO_DEPTH   = 16,
    parameter        SPIKE_FILTER = 8,    // 80 ns @ 100 MHz
    parameter [15:0] DIV_LO_DEF   = 16'd500,
    parameter [15:0] DIV_HI_DEF   = 16'd500   // 100 kHz @ 100 MHz
)
(
    input  wire        s_axil_aclk,
    input  wire        s_axil_aresetn,

    // ---- SFP+ 10GBASE-R board interface (eth-if10/macphy10_top owns the
    // GTH transceiver + line clock; see constraints/kr260_sfp10g.xdc) ----
    input  wire        sfp_refclk_p,   // 156.25 MHz GTH_REFCLK0 (quad 224)
    input  wire        sfp_refclk_n,
    input  wire        sfp_rxp,        // GTH_DP2 serial
    input  wire        sfp_rxn,
    output wire        sfp_txp,
    output wire        sfp_txn,
    input  wire        freerun_clk,    // free-running clock for GT reset ctrl
    output wire        sfp_tx_disable,
    input  wire        sfp_tx_fault,
    input  wire        sfp_los,        // loss-of-signal, active high
    input  wire        sfp_mod_abs,
    output wire        sfp_led1,
    output wire        sfp_led2,

    input  wire [31:0] s_axil_awaddr,
    input  wire        s_axil_awvalid,
    output wire        s_axil_awready,
    input  wire [31:0] s_axil_wdata,
    input  wire [3:0]  s_axil_wstrb,
    input  wire        s_axil_wvalid,
    output wire        s_axil_wready,
    output wire [1:0]  s_axil_bresp,
    output wire        s_axil_bvalid,
    input  wire        s_axil_bready,
    input  wire [31:0] s_axil_araddr,
    input  wire        s_axil_arvalid,
    output wire        s_axil_arready,
    output wire [31:0] s_axil_rdata,
    output wire [1:0]  s_axil_rresp,
    output wire        s_axil_rvalid,
    input  wire        s_axil_rready,

    output wire        irq,
    output wire [7:0]  qirq,      // per-queue CQ-completion pending, level (pl_ps_irq0)
                                  // [3:0] = TX queues, [7:4] = RX queues

    input  wire        sfp_scl_i,
    output wire        sfp_scl_oe,
    input  wire        sfp_sda_i,
    output wire        sfp_sda_oe,

    // AXI4 master into PS memory (S_AXI_HP0_FPD): the DMA engine's read
    // and write ports carry SQ/CQ traffic, mover data and completions.
    input  wire        m_axi_aclk,
    output wire [5:0]  m_axi_awid,
    output wire [39:0] m_axi_awaddr,
    output wire [7:0]  m_axi_awlen,
    output wire [2:0]  m_axi_awsize,
    output wire [1:0]  m_axi_awburst,
    output wire [3:0]  m_axi_awcache,
    output wire [2:0]  m_axi_awprot,
    output wire        m_axi_awvalid,
    input  wire        m_axi_awready,
    output wire [127:0] m_axi_wdata,
    output wire [15:0] m_axi_wstrb,
    output wire        m_axi_wlast,
    output wire        m_axi_wvalid,
    input  wire        m_axi_wready,
    input  wire [5:0]  m_axi_bid,
    input  wire [1:0]  m_axi_bresp,
    input  wire        m_axi_bvalid,
    output wire        m_axi_bready,
    output wire [5:0]  m_axi_arid,
    output wire [39:0] m_axi_araddr,
    output wire [7:0]  m_axi_arlen,
    output wire [2:0]  m_axi_arsize,
    output wire [1:0]  m_axi_arburst,
    output wire [3:0]  m_axi_arcache,
    output wire [2:0]  m_axi_arprot,
    output wire        m_axi_arvalid,
    input  wire        m_axi_arready,
    input  wire [5:0]  m_axi_rid,
    input  wire [127:0] m_axi_rdata,
    input  wire [1:0]  m_axi_rresp,
    input  wire        m_axi_rlast,
    input  wire        m_axi_rvalid,
    output wire        m_axi_rready
);

    // CQ event coalescing, per direction. pcie-cq-engine raises its
    // completion event once per tail-shadow write, and a shadow publishes
    // when the unpublished distance reaches RING_DEPTH/SHADOW_WM_DIV or
    // after IDLE_FLUSH cycles without activity on that queue (the asset's
    // idle timer is per queue, so a busy queue cannot starve a quiet one's
    // publish). The asset default (64 cycles = 0.64 us) is shorter than the
    // inter-record gap at line rate, so every completion publishes its own
    // shadow and the host takes one interrupt per record: measured 62.5K
    // IRQs/s at 43 Kpps, TX capped at 3.1 Gbps with one A53 in softirq at
    // 93%.
    //
    // TX tolerates a long flush: a late completion only frees a bounce
    // buffer later, and the sender is not flow-controlled by it.
    // RX does not: the completion latency sits inside the buffer-turnaround
    // loop that feeds TCP's receive window, and with a 128 us flush the
    // measured RX collapsed from 2.83 to 1.15 Gbps with the host 85% idle
    // (a latency wall, not a CPU or drop wall). So RX stays on the asset
    // default and TX batches.
    localparam CQ_IDLE_FLUSH_TX = 12800;   // 128 us
    localparam CQ_IDLE_FLUSH_RX = 800;     // 8 us @ 100 MHz

    localparam ROW_CTRL       = 0;
    localparam ROW_DIV        = 1;
    localparam ROW_TIMEOUT    = 2;
    localparam ROW_STATUS     = 3;
    localparam ROW_PROGRESS   = 4;
    localparam ROW_IRQ_STATUS = 5;
    localparam ROW_IRQ_ENABLE = 6;
    localparam ROW_TX_FIFO    = 7;
    localparam ROW_RX_FIFO    = 8;

    wire clk   = s_axil_aclk;
    wire rst_n = s_axil_aresetn;

    // ---- line-clock domain (driven by macphy10_top far below; declared
    // here because ebuf/ibuf and the AXI-Lite CDC need it) ----
    wire mac_clk;      // = macphy10_top.xgmii_clk (PMA user clock)
    wire mac_rst;      // = macphy10_top.xgmii_rst (active high until clk stable)

    // The movers, the buffer seams and the buffers must leave reset
    // together: a line reset flushes both sides of each seam FIFO, so the
    // host half of the NIC datapath is held in reset until the line reset
    // has released (2-flop view in the host domain). The queue pairs stay
    // on rst_n so a GT re-train never disturbs ring cursors.
    reg [1:0] mac_rst_s = 2'b11;
    always @(posedge clk) begin
        mac_rst_s <= {mac_rst_s[0], mac_rst};
    end
    wire nic_rst_n = rst_n & ~mac_rst_s[1];
    wire nic_rst   = ~nic_rst_n;

    // mac-domain reset view for the buffers' built-in CDC seams. The seam
    // needs an asynchronous assert with a release synchronized to its own
    // clock; mac_rst_s above is a host-domain view and cannot be used.
    // Asserting it flushes the seam (truncating an in-flight TX frame /
    // dropping an RX frame), so it only moves when the MAC comes up or
    // goes down.
    reg [1:0] mac_rstn_s = 2'b00;
    always @(posedge mac_clk or posedge mac_rst) begin
        if (mac_rst) mac_rstn_s <= 2'b00;
        else         mac_rstn_s <= {mac_rstn_s[0], 1'b1};
    end
    wire mac_rst_n = mac_rstn_s[1];

    // ---- clk-domain axil_regmap layout (5 pages, 158 rows) ----
    localparam integer I2C_ROWS    = 9;
    localparam integer QP_ROWS     = 64;          // 4 queues x 16 regs
    localparam integer NIC_ROWS    = 21;          // 0xC000..0xC050
    localparam integer TX_QP_BASE  = I2C_ROWS;                 // 9
    localparam integer RX_QP_BASE  = TX_QP_BASE + QP_ROWS;     // 73
    localparam integer NIC_BASE    = RX_QP_BASE + QP_ROWS;     // 137
    localparam integer SH_NREG     = NIC_BASE + NIC_ROWS;      // 158

    // ---- 2-way AXI-Lite router: 0xE000..0xFFFF -> axil_cdc -> macphy10,
    // everything else -> clk-domain axil_regmap shell. ----
    wire        sh_awvalid, sh_awready, sh_wvalid, sh_wready;
    wire [1:0]  sh_bresp;   wire sh_bvalid, sh_bready;
    wire        sh_arvalid, sh_arready;
    wire [31:0] sh_rdata;   wire [1:0] sh_rresp; wire sh_rvalid, sh_rready;

    wire [SH_NREG*32-1:0] reg_q;
    wire [SH_NREG-1:0]    reg_upd;
    wire [SH_NREG*32-1:0] reg_next;
    wire        snoop_wr_vld, snoop_wr_rdy;
    wire [31:0] snoop_wr_data, snoop_wr_row;
    wire [3:0]  snoop_wr_strb;
    wire        snoop_rd_vld, snoop_rd_rdy;
    wire [31:0] snoop_rd_row;

    wire        mphy_aw_sel = (s_axil_awaddr[15:13] == 3'b111);
    wire        mphy_ar_sel = (s_axil_araddr[15:13] == 3'b111);
    function [31:0] mphy_remap(input [31:0] a);
        begin
            case (a[9:8])
            2'b01:   mphy_remap = {16'h0001, 8'h00, a[7:0]};  // MMD1
            2'b10:   mphy_remap = {16'h0003, 8'h00, a[7:0]};  // MMD3
            default: mphy_remap = {16'h0001, 8'h80, a[7:0]};  // vendor page
            endcase
        end
    endfunction
    wire [31:0] mphy_awaddr = mphy_remap(s_axil_awaddr);
    wire [31:0] mphy_araddr = mphy_remap(s_axil_araddr);
    wire        mphy_awready, mphy_wready, mphy_bvalid, mphy_bready;
    wire        mphy_arready, mphy_rvalid, mphy_rready;
    wire        mphy_awvalid, mphy_wvalid, mphy_arvalid;
    wire [1:0]  mphy_bresp, mphy_rresp;
    wire [31:0] mphy_rdata;
    reg         wr_sel_mphy = 0, rd_sel_mphy = 0;
    reg         mphy_winflight = 0;   // AW accepted, B not consumed yet
    reg         mphy_rinflight = 0;   // AR accepted, R not consumed yet

    // Strictly one outstanding transaction across both shells so a new
    // AW/AR cannot clobber the response-channel select while B/R is pending.
    wire r_pend   = sh_rvalid || mphy_rvalid;
    wire b_pend   = sh_bvalid || mphy_bvalid;
    wire aw_block = b_pend || mphy_winflight;
    wire ar_block = r_pend || mphy_rinflight;

    assign s_axil_awready = !aw_block && (mphy_aw_sel ? mphy_awready : sh_awready);
    assign sh_awvalid     = s_axil_awvalid && !mphy_aw_sel && !aw_block;
    assign mphy_awvalid   = s_axil_awvalid &&  mphy_aw_sel && !aw_block;

    wire aw_fire    = s_axil_awvalid && s_axil_awready;
    wire w_sel_mphy = aw_fire ? mphy_aw_sel : wr_sel_mphy;

    assign sh_wvalid     = s_axil_wvalid && !w_sel_mphy;
    assign mphy_wvalid   = s_axil_wvalid &&  w_sel_mphy;
    assign s_axil_wready = w_sel_mphy ? mphy_wready : sh_wready;

    assign s_axil_bresp  = wr_sel_mphy ? mphy_bresp  : sh_bresp;
    assign s_axil_bvalid = wr_sel_mphy ? mphy_bvalid : sh_bvalid;
    assign mphy_bready   = s_axil_bready &&  wr_sel_mphy;
    assign sh_bready     = s_axil_bready && !wr_sel_mphy;

    assign sh_arvalid     = s_axil_arvalid && !mphy_ar_sel && !ar_block;
    assign mphy_arvalid   = s_axil_arvalid &&  mphy_ar_sel && !ar_block;
    assign s_axil_arready = !ar_block && (mphy_ar_sel ? mphy_arready : sh_arready);

    wire ar_fire = s_axil_arvalid && s_axil_arready;

    assign s_axil_rdata  = rd_sel_mphy ? mphy_rdata  : sh_rdata;
    assign s_axil_rresp  = rd_sel_mphy ? mphy_rresp  : sh_rresp;
    assign s_axil_rvalid = rd_sel_mphy ? mphy_rvalid : sh_rvalid;
    assign mphy_rready   = s_axil_rready &&  rd_sel_mphy;
    assign sh_rready     = s_axil_rready && !rd_sel_mphy;

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_sel_mphy    <= 1'b0;
            rd_sel_mphy    <= 1'b0;
            mphy_winflight <= 1'b0;
            mphy_rinflight <= 1'b0;
        end else begin
            if (aw_fire) begin
                wr_sel_mphy <= mphy_aw_sel;
                if (mphy_aw_sel) mphy_winflight <= 1'b1;
            end
            if (mphy_bvalid && s_axil_bready)
                mphy_winflight <= 1'b0;
            if (ar_fire) begin
                rd_sel_mphy <= mphy_ar_sel;
                if (mphy_ar_sel) mphy_rinflight <= 1'b1;
            end
            if (mphy_rvalid && s_axil_rready)
                mphy_rinflight <= 1'b0;
        end
    end

    // ---- NIC page views from shell reg_q (0xC000..0xC050) ----
    wire [27:0] steer_ctrl    = reg_q[(NIC_BASE + 6)*32 +: 28];
    wire [8:0]  steer_off0    = reg_q[(NIC_BASE + 7)*32  +: 9];
    wire [31:0] steer_mask0   = reg_q[(NIC_BASE + 8)*32  +: 32];
    wire [8:0]  steer_off1    = reg_q[(NIC_BASE + 9)*32  +: 9];
    wire [31:0] steer_mask1   = reg_q[(NIC_BASE + 10)*32 +: 32];
    wire [8:0]  steer_off2    = reg_q[(NIC_BASE + 11)*32 +: 9];
    wire [31:0] steer_mask2   = reg_q[(NIC_BASE + 12)*32 +: 32];
    wire [8:0]  steer_off3    = reg_q[(NIC_BASE + 13)*32 +: 9];
    wire [31:0] steer_mask3   = reg_q[(NIC_BASE + 14)*32 +: 32];
    wire        pause_tx_sink = reg_q[(NIC_BASE + 15)*32 + 0];
    wire        pause_rx_phv  = reg_q[(NIC_BASE + 15)*32 + 1];
    wire        pause_rx_sink = reg_q[(NIC_BASE + 15)*32 + 2];

    wire        tx_drained, rx_drained;
    wire [31:0] tx_sink_cnt, rx_sink_cnt;
    wire        txm_busy, rxm_busy;
    wire        txm_idle, rxm_idle;
    wire [31:0] rxm_flush_cnt;
    wire [31:0] rxm_rss_fallback_cnt;
    wire        rxm_phv_valid_g = rxm_phv_valid & ~pause_rx_phv;
    wire        rxm_phv_ready_g = rxm_phv_ready & ~pause_rx_phv;

    wire [QP_ROWS-1:0]    tx_qp_reg_upd,  rx_qp_reg_upd;
    wire [QP_ROWS*32-1:0] tx_qp_reg_next, rx_qp_reg_next;
    wire                  snoop_wr_fire = snoop_wr_vld && snoop_wr_rdy;
    wire                  tx_qp_snoop_vld = snoop_wr_fire &&
                                            (snoop_wr_row >= TX_QP_BASE) &&
                                            (snoop_wr_row <  TX_QP_BASE + QP_ROWS);
    wire                  rx_qp_snoop_vld = snoop_wr_fire &&
                                            (snoop_wr_row >= RX_QP_BASE) &&
                                            (snoop_wr_row <  RX_QP_BASE + QP_ROWS);
    wire [5:0]            tx_qp_snoop_row = snoop_wr_row[5:0] - TX_QP_BASE[5:0];
    wire [5:0]            rx_qp_snoop_row = snoop_wr_row[5:0] - RX_QP_BASE[5:0];

    wire [31:0] tx_sq_err, rx_sq_err;   // sticky SQ-engine error rows
    wire        dma_err;                // axi_dma_engine sticky error
    wire [3:0]  tx_qp_qirq,  rx_qp_qirq;
    assign qirq = {rx_qp_qirq, tx_qp_qirq};

    // records between the pairs and the NIC movers (qid on the stream)
    wire        txm_rec_vld;  wire [127:0] txm_rec_data;  wire [1:0] txm_rec_qid;
    wire [1:0]  txm_cpl_qid;
    wire        rxm_rec_vld;  wire [127:0] rxm_rec_data;  wire [1:0] rxm_rec_qid;
    wire [1:0]  rxm_cpl_qid;
    wire        rxm_misalign;

    // pair <-> DMA read port (SQ fetch)
    wire [39:0]  tx_qp_rd_addr,  rx_qp_rd_addr;
    wire [10:0]  tx_qp_rd_len,   rx_qp_rd_len;
    wire [15:0]  tx_qp_req_rtag, rx_qp_req_rtag;
    wire         tx_qp_rd_vld,   rx_qp_rd_vld;
    wire         tx_qp_rd_rdy,   rx_qp_rd_rdy;
    wire [10:0]  tx_qp_rd_off,   rx_qp_rd_off;
    wire [127:0] tx_qp_rd_data,  rx_qp_rd_data;
    wire [15:0]  tx_qp_rd_be,    rx_qp_rd_be;
    wire         tx_qp_rd_err,   rx_qp_rd_err;
    wire [2:0]   tx_qp_rd_cause, rx_qp_rd_cause;
    wire         tx_qp_rd_last,  rx_qp_rd_last;
    wire         tx_qp_rd_rvld,  rx_qp_rd_rvld;
    wire         tx_qp_rd_rrdy,  rx_qp_rd_rrdy;
    // pair <-> DMA shadow write port (SQ head writeback)
    wire [39:0]  tx_qp_sw_addr,  rx_qp_sw_addr;
    wire [10:0]  tx_qp_sw_len,   rx_qp_sw_len;
    wire         tx_qp_sw_relax, rx_qp_sw_relax;
    wire         tx_qp_sw_vld,   rx_qp_sw_vld;
    wire         tx_qp_sw_rdy,   rx_qp_sw_rdy;
    wire [127:0] tx_qp_sw_data,  rx_qp_sw_data;
    wire [15:0]  tx_qp_sw_be,    rx_qp_sw_be;
    wire         tx_qp_sw_last,  rx_qp_sw_last;
    wire         tx_qp_sw_dvld,  rx_qp_sw_dvld;
    wire         tx_qp_sw_drdy,  rx_qp_sw_drdy;
    wire         tx_qp_sw_rvld,  rx_qp_sw_rvld;
    wire         tx_qp_sw_rrdy,  rx_qp_sw_rrdy;
    wire         tx_qp_sw_err,   rx_qp_sw_err;
    wire [2:0]   tx_qp_sw_cause, rx_qp_sw_cause;
    // pair <-> DMA completion write port (CQ)
    wire [39:0]  tx_qp_cw_addr,  rx_qp_cw_addr;
    wire [10:0]  tx_qp_cw_len,   rx_qp_cw_len;
    wire         tx_qp_cw_relax, rx_qp_cw_relax;
    wire         tx_qp_cw_vld,   rx_qp_cw_vld;
    wire         tx_qp_cw_rdy,   rx_qp_cw_rdy;
    wire [127:0] tx_qp_cw_data,  rx_qp_cw_data;
    wire [15:0]  tx_qp_cw_be,    rx_qp_cw_be;
    wire         tx_qp_cw_last,  rx_qp_cw_last;
    wire         tx_qp_cw_dvld,  rx_qp_cw_dvld;
    wire         tx_qp_cw_drdy,  rx_qp_cw_drdy;
    wire         tx_qp_cw_rvld,  rx_qp_cw_rvld;
    wire         tx_qp_cw_rrdy,  rx_qp_cw_rrdy;
    wire         tx_qp_cw_err,   rx_qp_cw_err;
    wire [2:0]   tx_qp_cw_cause, rx_qp_cw_cause;

    // ---- NIC mover DMA client wires ----
    // read port 1 = TX NIC mover (host buffer reads); write port 4 = RX
    // NIC mover (host buffer writes). Window-beat axi_dma_engine client.
    wire [39:0]  ex_rd_req_addr;
    wire [10:0]  ex_rd_req_len;
    wire         ex_rd_req_vld,  ex_rd_req_rdy;
    wire [10:0]  ex_rd_rsp_off;
    wire [127:0] ex_rd_rsp_data;
    wire [15:0]  ex_rd_rsp_be;
    wire         ex_rd_rsp_err;
    wire [2:0]   ex_rd_rsp_cause;
    wire         ex_rd_rsp_last;
    wire         ex_rd_rsp_vld;
    wire         ex_rd_rsp_rdy;

    wire [39:0]  rx_ex_wr_req_addr;
    wire [10:0]  rx_ex_wr_req_len;
    wire         rx_ex_wr_req_vld, rx_ex_wr_req_rdy;
    wire [127:0] rx_ex_wr_dat_data;
    wire [15:0]  rx_ex_wr_dat_be;
    wire         rx_ex_wr_dat_last;
    wire         rx_ex_wr_dat_vld, rx_ex_wr_dat_rdy;
    wire         rx_ex_wr_rsp_err;
    wire [2:0]   rx_ex_wr_rsp_cause;
    wire         rx_ex_wr_rsp_vld, rx_ex_wr_rsp_rdy;

    // TX NIC mover client wiring (engine read port 1): the mover speaks
    // the same window-beat contract but with its own widths — 64b
    // addresses, 8b lengths (128B blocks), 16b response tags.
    wire [63:0] txm_rd_req_addr64;
    wire [10:0] txm_rd_req_len11;
    wire [15:0] txm_rd_req_ctag16;
    wire [47:0] dma_rd_rsp_rtag;   // N_RD=3 x RTAG_W=16
    wire [15:0] txm_rd_rsp_ctag16 = dma_rd_rsp_rtag[16*1 +: 16];
    wire [7:0]  txm_rd_rsp_off8 = ex_rd_rsp_off[7:0];
    assign ex_rd_req_addr = txm_rd_req_addr64[39:0];
    assign ex_rd_req_len  = txm_rd_req_len11;

    // Unified AXI probe forwarding (TX mover -> RX mover write port 4)
    wire         wr_prb_vld, wr_prb_rdy;
    wire [127:0] wr_prb_data;
    wire         wr_prb_cpl_vld, wr_prb_cpl_rdy;
    wire [127:0] wr_prb_cpl_data;

    // RX NIC mover client wiring (engine write port 4)
    wire [63:0] rxm_wr_req_addr64;
    wire [10:0] rxm_wr_req_len11;
    wire        rxm_wr_req_relax;
    assign rx_ex_wr_req_addr = rxm_wr_req_addr64[39:0];
    assign rx_ex_wr_req_len  = rxm_wr_req_len11;

    axi_dma_engine #(
        .AXI_DATA_WIDTH(128),
        .AXI_ADDR_WIDTH(40),
        .AXI_ID_WIDTH(6),
        .N_RD(3),
        .N_WR(5),
        .RTAG_W(16),
        .TAGS(32),
        .MAX_REQ(1024),
        // pipeline depth: the per-port in-flight bound is
        // min(RD_OP_SLOTS x op_bytes, CREDIT_WIN x 16B). At the defaults
        // (8 x 128B = 64 x 16B = 1KB) the ~250ns PS read round trip
        // capped TX at ~4.1 Gbps; 32 x 128B = 256 x 16B = 4KB lifts the
        // read path to the 64b@100MHz stream ceiling (~6.4 Gbps).
        .RD_OP_SLOTS(32),
        .CREDIT_WIN(256),
        .WR_RSP_DEPTH(16),
        .BURST_OUT(16),
        .AR_CACHE(4'b1111),   // cacheable+shareable: CCI snoops the APU
        .AR_PROT(3'b000),
        .AW_CACHE(4'b1111),
        .AW_PROT(3'b000)
    ) dma_eng (
        .clk(clk),
        .rst(~rst_n),
        .rd_req_addr_i({rx_qp_rd_addr, ex_rd_req_addr, tx_qp_rd_addr}),
        .rd_req_len_i({rx_qp_rd_len, ex_rd_req_len, tx_qp_rd_len}),
        .rd_req_rtag_i({rx_qp_req_rtag, txm_rd_req_ctag16, tx_qp_req_rtag}),
        .rd_req_relax_i(3'b000),
        .rd_req_vld({rx_qp_rd_vld, ex_rd_req_vld, tx_qp_rd_vld}),
        .rd_req_rdy({rx_qp_rd_rdy, ex_rd_req_rdy, tx_qp_rd_rdy}),
        .rd_rsp_offset_o({rx_qp_rd_off, ex_rd_rsp_off, tx_qp_rd_off}),
        .rd_rsp_data_o({rx_qp_rd_data, ex_rd_rsp_data, tx_qp_rd_data}),
        .rd_rsp_be_o({rx_qp_rd_be, ex_rd_rsp_be, tx_qp_rd_be}),
        .rd_rsp_err_o({rx_qp_rd_err, ex_rd_rsp_err, tx_qp_rd_err}),
        .rd_rsp_cause_o({rx_qp_rd_cause, ex_rd_rsp_cause, tx_qp_rd_cause}),
        .rd_rsp_rtag_o(dma_rd_rsp_rtag),
        .rd_rsp_last_o({rx_qp_rd_last, ex_rd_rsp_last, tx_qp_rd_last}),
        .rd_rsp_vld({rx_qp_rd_rvld, ex_rd_rsp_vld, tx_qp_rd_rvld}),
        .rd_rsp_rdy({rx_qp_rd_rrdy, ex_rd_rsp_rdy, tx_qp_rd_rrdy}),
        .wr_req_addr_i({rx_ex_wr_req_addr, rx_qp_cw_addr, rx_qp_sw_addr, tx_qp_cw_addr, tx_qp_sw_addr}),
        .wr_req_len_i({rx_ex_wr_req_len, rx_qp_cw_len, rx_qp_sw_len, tx_qp_cw_len, tx_qp_sw_len}),
        .wr_req_rtag_i(80'd0),
        .wr_req_relax_i({rxm_wr_req_relax, rx_qp_cw_relax, rx_qp_sw_relax, tx_qp_cw_relax, tx_qp_sw_relax}),
        .wr_req_vld({rx_ex_wr_req_vld, rx_qp_cw_vld, rx_qp_sw_vld, tx_qp_cw_vld, tx_qp_sw_vld}),
        .wr_req_rdy({rx_ex_wr_req_rdy, rx_qp_cw_rdy, rx_qp_sw_rdy, tx_qp_cw_rdy, tx_qp_sw_rdy}),
        .wr_dat_data_i({rx_ex_wr_dat_data, rx_qp_cw_data, rx_qp_sw_data, tx_qp_cw_data, tx_qp_sw_data}),
        .wr_dat_be_i({rx_ex_wr_dat_be, rx_qp_cw_be, rx_qp_sw_be, tx_qp_cw_be, tx_qp_sw_be}),
        .wr_dat_last_i({rx_ex_wr_dat_last, rx_qp_cw_last, rx_qp_sw_last, tx_qp_cw_last, tx_qp_sw_last}),
        .wr_dat_vld({rx_ex_wr_dat_vld, rx_qp_cw_dvld, rx_qp_sw_dvld, tx_qp_cw_dvld, tx_qp_sw_dvld}),
        .wr_dat_rdy({rx_ex_wr_dat_rdy, rx_qp_cw_drdy, rx_qp_sw_drdy, tx_qp_cw_drdy, tx_qp_sw_drdy}),
        .wr_rsp_err_o({rx_ex_wr_rsp_err, rx_qp_cw_err, rx_qp_sw_err, tx_qp_cw_err, tx_qp_sw_err}),
        .wr_rsp_cause_o({rx_ex_wr_rsp_cause, rx_qp_cw_cause, rx_qp_sw_cause, tx_qp_cw_cause, tx_qp_sw_cause}),
        .wr_rsp_rtag_o(),
        .wr_rsp_vld({rx_ex_wr_rsp_vld, rx_qp_cw_rvld, rx_qp_sw_rvld, tx_qp_cw_rvld, tx_qp_sw_rvld}),
        .wr_rsp_rdy({rx_ex_wr_rsp_rdy, rx_qp_cw_rrdy, rx_qp_sw_rrdy, tx_qp_cw_rrdy, tx_qp_sw_rrdy}),
        .m_axi_awid(m_axi_awid),
        .m_axi_awaddr(m_axi_awaddr),
        .m_axi_awlen(m_axi_awlen),
        .m_axi_awsize(m_axi_awsize),
        .m_axi_awburst(m_axi_awburst),
        .m_axi_awcache(m_axi_awcache),
        .m_axi_awprot(m_axi_awprot),
        .m_axi_awvalid(m_axi_awvalid),
        .m_axi_awready(m_axi_awready),
        .m_axi_wdata(m_axi_wdata),
        .m_axi_wstrb(m_axi_wstrb),
        .m_axi_wlast(m_axi_wlast),
        .m_axi_wvalid(m_axi_wvalid),
        .m_axi_wready(m_axi_wready),
        .m_axi_bid(m_axi_bid),
        .m_axi_bresp(m_axi_bresp),
        .m_axi_bvalid(m_axi_bvalid),
        .m_axi_bready(m_axi_bready),
        .m_axi_arid(m_axi_arid),
        .m_axi_araddr(m_axi_araddr),
        .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst),
        .m_axi_arcache(m_axi_arcache),
        .m_axi_arprot(m_axi_arprot),
        .m_axi_arvalid(m_axi_arvalid),
        .m_axi_arready(m_axi_arready),
        .m_axi_rid(m_axi_rid),
        .m_axi_rdata(m_axi_rdata),
        .m_axi_rresp(m_axi_rresp),
        .m_axi_rlast(m_axi_rlast),
        .m_axi_rvalid(m_axi_rvalid),
        .m_axi_rready(m_axi_rready),
        .dma_err_o(dma_err)
    );

    nkl_queue_pair #(
        .NQ(4), .MAX_LEN(16), .RING_DEPTH(256), .REC_W(128),
        .FETCH_BURST(1), .SHADOW_WM_DIV(4), .IDLE_FLUSH(CQ_IDLE_FLUSH_TX),
        .SQ_FIFO_DEPTH(32), .DMA_ADDR_W(40), .DMA_LEN_W(11), .DMA_TAG_W(16)
    ) u_qp_tx (
        .clk(clk), .rst_n(rst_n),
        .reg_q(reg_q[TX_QP_BASE*32 +: QP_ROWS*32]),
        .reg_upd(tx_qp_reg_upd), .reg_next(tx_qp_reg_next),
        .snoop_wr_vld(tx_qp_snoop_vld), .snoop_wr_row(tx_qp_snoop_row),
        .snoop_wr_data(snoop_wr_data),
        .qirq(tx_qp_qirq), .sq_err_o(tx_sq_err),
        .sink(pause_tx_sink), .drained(tx_drained), .sink_cnt(tx_sink_cnt),
        .sq_rec_data(txm_rec_data), .sq_rec_qid(txm_rec_qid),
        .sq_rec_vld(txm_rec_vld), .sq_rec_rdy(txm_rec_rdy),
        .cq_rec_data(txm_cpl_data), .cq_rec_qid(txm_cpl_qid),
        .cq_rec_vld(txm_cpl_vld), .cq_rec_rdy(txm_cpl_rdy),
        .rd_req_addr(tx_qp_rd_addr), .rd_req_len(tx_qp_rd_len),
        .rd_req_rtag(tx_qp_req_rtag), .rd_req_vld(tx_qp_rd_vld),
        .rd_req_rdy(tx_qp_rd_rdy),
        .rd_rsp_offset(tx_qp_rd_off), .rd_rsp_data(tx_qp_rd_data),
        .rd_rsp_be(tx_qp_rd_be), .rd_rsp_err(tx_qp_rd_err),
        .rd_rsp_cause(tx_qp_rd_cause), .rd_rsp_rtag(dma_rd_rsp_rtag[0 +: 16]),
        .rd_rsp_last(tx_qp_rd_last), .rd_rsp_vld(tx_qp_rd_rvld),
        .rd_rsp_rdy(tx_qp_rd_rrdy),
        .sqw_req_addr(tx_qp_sw_addr), .sqw_req_len(tx_qp_sw_len),
        .sqw_req_relax(tx_qp_sw_relax), .sqw_req_vld(tx_qp_sw_vld),
        .sqw_req_rdy(tx_qp_sw_rdy),
        .sqw_dat_data(tx_qp_sw_data), .sqw_dat_be(tx_qp_sw_be),
        .sqw_dat_last(tx_qp_sw_last), .sqw_dat_vld(tx_qp_sw_dvld),
        .sqw_dat_rdy(tx_qp_sw_drdy), .sqw_rsp_vld(tx_qp_sw_rvld),
        .sqw_rsp_rdy(tx_qp_sw_rrdy),
        .cqw_req_addr(tx_qp_cw_addr), .cqw_req_len(tx_qp_cw_len),
        .cqw_req_relax(tx_qp_cw_relax), .cqw_req_vld(tx_qp_cw_vld),
        .cqw_req_rdy(tx_qp_cw_rdy),
        .cqw_dat_data(tx_qp_cw_data), .cqw_dat_be(tx_qp_cw_be),
        .cqw_dat_last(tx_qp_cw_last), .cqw_dat_vld(tx_qp_cw_dvld),
        .cqw_dat_rdy(tx_qp_cw_drdy), .cqw_rsp_vld(tx_qp_cw_rvld),
        .cqw_rsp_rdy(tx_qp_cw_rrdy)
    );

    // ---- TX data mover (nic_tx_mover_wb): SQ record ->
    // <=128B block reads -> 64b ebuf stream -> CQ completion. QCTL gates
    // only record consumption (same discipline as the RX mover). The mover
    // and ebuf are both in the host domain now, so these channels are
    // direct wires: ebuf's own MAC-side seam (nic_tx_mac_cdc) is the only
    // crossing left on the TX path.
    wire        txm_rec_rdy;
    wire        txm_phv_valid, txm_phv_ready, txm_gnt_valid, txm_gnt_ready;
    wire [7:0]  txm_phv_ctag, txm_gnt_ctag, txm_dat_ctag;
    wire [13:0] txm_phv_len;
    wire        txm_dat_valid, txm_dat_ready, txm_dat_err, txm_dat_last;
    wire [127:0] txm_dat_data;
    wire [15:0] txm_phv_hdr;
    wire [1:0]  txm_phv_hdr_vld;
    wire [13:0] txm_phv_hdr_off;
    wire        txm_cpl_vld, txm_cpl_rdy;
    wire [127:0] txm_cpl_data;

    nic_tx_mover_wb #(
        .BEAT_BYTES(16),
        .BUF_BYTES(16),     // ebuf word = DMA beat: one word per beat
        .CTAG_W(8),
        .OPTAGS(32)     // match the engine's deepened read pipeline
    ) tx_mover (
        .clk(clk),
        .rst(nic_rst),
        .rec_vld(txm_rec_vld),
        .rec_rdy(txm_rec_rdy),
        .rec_data(txm_rec_data),
        .rec_qid(txm_rec_qid),
        .rd_req_addr_o(txm_rd_req_addr64),
        .rd_req_len_o(txm_rd_req_len11),
        .rd_req_ctag_o(txm_rd_req_ctag16),
        .rd_req_relax_o(),
        .rd_req_vld(ex_rd_req_vld),
        .rd_req_rdy(ex_rd_req_rdy),
        .rd_rsp_offset_i(txm_rd_rsp_off8),
        .rd_rsp_data_i(ex_rd_rsp_data),
        .rd_rsp_be_i(ex_rd_rsp_be),
        .rd_rsp_err_i(ex_rd_rsp_err),
        .rd_rsp_cause_i(ex_rd_rsp_cause),
        .rd_rsp_ctag_i(txm_rd_rsp_ctag16),
        .rd_rsp_last_i(ex_rd_rsp_last),
        .rd_rsp_vld(ex_rd_rsp_vld),
        .rd_rsp_rdy(ex_rd_rsp_rdy),
        .phv_valid(txm_phv_valid),
        .phv_ready(txm_phv_ready),
        .phv_ctag(txm_phv_ctag),
        .phv_len(txm_phv_len),
        .gnt_valid(txm_gnt_valid),
        .gnt_ready(txm_gnt_ready),
        .gnt_ctag(txm_gnt_ctag),
        .dat_valid(txm_dat_valid),
        .dat_ready(txm_dat_ready),
        .dat_ctag(txm_dat_ctag),
        .dat_data(txm_dat_data),
        .dat_err(txm_dat_err),
        .dat_last(txm_dat_last),
        .dat_hdr(txm_phv_hdr),
        .dat_hdr_vld(txm_phv_hdr_vld),
        .dat_hdr_off(txm_phv_hdr_off),
        .cpl_vld(txm_cpl_vld),
        .cpl_rdy(txm_cpl_rdy),
        .cpl_data(txm_cpl_data),
        .cpl_qid(txm_cpl_qid),
        .wr_prb_vld(wr_prb_vld),
        .wr_prb_rdy(wr_prb_rdy),
        .wr_prb_data(wr_prb_data),
        .wr_prb_cpl_vld(wr_prb_cpl_vld),
        .wr_prb_cpl_rdy(wr_prb_cpl_rdy),
        .wr_prb_cpl_data(wr_prb_cpl_data),
        .busy(txm_busy), .idle(txm_idle)
    );


    // ---- egress buffer (eth-ebuf, 64b KR260 geometry) ----
    // Its upface (admission/grant/data records) is in clk like the mover,
    // so those three channels are direct wires. tx_axis and the frame store
    // are in mac_clk with the MAC, and the clk -> mac_clk seam is the
    // buffer's own nic_tx_mac_cdc, generated with the buffer: that is where
    // abackpressure to the MAC and the whole-frame store live.
    wire [63:0] ebuf_tx_tdata;
    wire [7:0]  ebuf_tx_tkeep;
    wire        ebuf_tx_tlast, ebuf_tx_tvalid;

    nic_egress_buffer ebuf (
        .clk(clk),
        .rst_n(nic_rst_n),
        .mac_clk(mac_clk),
        .mac_rst_n(mac_rst_n),
        .wr_phv_valid(txm_phv_valid),
        .wr_phv_ready(txm_phv_ready),
        .wr_phv_ctag(txm_phv_ctag),
        .wr_phv_len(txm_phv_len),
        .wr_gnt_valid(txm_gnt_valid),
        .wr_gnt_ready(txm_gnt_ready),
        .wr_gnt_ctag(txm_gnt_ctag),
        .wr_dat_valid(txm_dat_valid),
        .wr_dat_ready(txm_dat_ready),
        .wr_dat_ctag(txm_dat_ctag),
        .wr_dat_data(txm_dat_data),
        .wr_dat_err(txm_dat_err),
        .wr_dat_last(txm_dat_last),
        .wr_phv_hdr(txm_phv_hdr),
        .wr_phv_hdr_vld(txm_phv_hdr_vld),
        .wr_phv_hdr_off(txm_phv_hdr_off),
        .wr_dat_hdr(txm_phv_hdr),
        .wr_dat_hdr_vld(txm_phv_hdr_vld),
        .hdr_rule_wr_en(1'b1),
        .hdr_rule_wr_idx(1'b0),
        .hdr_rule_wr_valid(1'b1),
        .hdr_rule_wr_off(14'd0),
        .hdr_rule_wr_len(2'd2),
        .tx_axis_tdata(ebuf_tx_tdata),
        .tx_axis_tkeep(ebuf_tx_tkeep),
        .tx_axis_tlast(ebuf_tx_tlast),
        .tx_axis_tvalid(ebuf_tx_tvalid),
        .tx_axis_tready(mac_tx_tready)
    );

    // ---- RX host-ring pair ----
    // RING_DEPTH is capped at 512: pcie_sq_engine clamps the ring-end
    // padding with a 14-bit byte count (bd_ringb[13:0]), so a 1024-entry
    // ring of 16 B records (16384 B) truncates to 0 and the engine issues
    // an invalid zero-length fetch.
    nkl_queue_pair #(
        .NQ(4), .MAX_LEN(16), .RING_DEPTH(512), .REC_W(128),
        .FETCH_BURST(1), .SHADOW_WM_DIV(4), .IDLE_FLUSH(CQ_IDLE_FLUSH_RX),
        .SQ_FIFO_DEPTH(32), .DMA_ADDR_W(40), .DMA_LEN_W(11), .DMA_TAG_W(16)
    ) u_qp_rx (
        .clk(clk), .rst_n(rst_n),
        .reg_q(reg_q[RX_QP_BASE*32 +: QP_ROWS*32]),
        .reg_upd(rx_qp_reg_upd), .reg_next(rx_qp_reg_next),
        .snoop_wr_vld(rx_qp_snoop_vld), .snoop_wr_row(rx_qp_snoop_row),
        .snoop_wr_data(snoop_wr_data),
        .qirq(rx_qp_qirq), .sq_err_o(rx_sq_err),
        .sink(pause_rx_sink), .drained(rx_drained), .sink_cnt(rx_sink_cnt),
        .sq_rec_data(rxm_rec_data), .sq_rec_qid(rxm_rec_qid),
        .sq_rec_vld(rxm_rec_vld), .sq_rec_rdy(rxm_rec_rdy),
        .cq_rec_data(rxm_cpl_data), .cq_rec_qid(rxm_cpl_qid),
        .cq_rec_vld(rxm_cpl_vld), .cq_rec_rdy(rxm_cpl_rdy),
        .rd_req_addr(rx_qp_rd_addr), .rd_req_len(rx_qp_rd_len),
        .rd_req_rtag(rx_qp_req_rtag), .rd_req_vld(rx_qp_rd_vld),
        .rd_req_rdy(rx_qp_rd_rdy),
        .rd_rsp_offset(rx_qp_rd_off), .rd_rsp_data(rx_qp_rd_data),
        .rd_rsp_be(rx_qp_rd_be), .rd_rsp_err(rx_qp_rd_err),
        .rd_rsp_cause(rx_qp_rd_cause), .rd_rsp_rtag(dma_rd_rsp_rtag[32 +: 16]),
        .rd_rsp_last(rx_qp_rd_last), .rd_rsp_vld(rx_qp_rd_rvld),
        .rd_rsp_rdy(rx_qp_rd_rrdy),
        .sqw_req_addr(rx_qp_sw_addr), .sqw_req_len(rx_qp_sw_len),
        .sqw_req_relax(rx_qp_sw_relax), .sqw_req_vld(rx_qp_sw_vld),
        .sqw_req_rdy(rx_qp_sw_rdy),
        .sqw_dat_data(rx_qp_sw_data), .sqw_dat_be(rx_qp_sw_be),
        .sqw_dat_last(rx_qp_sw_last), .sqw_dat_vld(rx_qp_sw_dvld),
        .sqw_dat_rdy(rx_qp_sw_drdy), .sqw_rsp_vld(rx_qp_sw_rvld),
        .sqw_rsp_rdy(rx_qp_sw_rrdy),
        .cqw_req_addr(rx_qp_cw_addr), .cqw_req_len(rx_qp_cw_len),
        .cqw_req_relax(rx_qp_cw_relax), .cqw_req_vld(rx_qp_cw_vld),
        .cqw_req_rdy(rx_qp_cw_rdy),
        .cqw_dat_data(rx_qp_cw_data), .cqw_dat_be(rx_qp_cw_be),
        .cqw_dat_last(rx_qp_cw_last), .cqw_dat_vld(rx_qp_cw_dvld),
        .cqw_dat_rdy(rx_qp_cw_drdy), .cqw_rsp_vld(rx_qp_cw_rvld),
        .cqw_rsp_rdy(rx_qp_cw_rrdy)
    );

    // ---- RX data mover (nic_rx_mover_wb): ibuf frame +
    // SQ1 free buffer -> host writes -> CQ1 completion. QCTL gates only
    // record consumption. The mover and ibuf's record side are both in
    // clk, so these four channels are direct wires; the only RX crossing
    // is inside ibuf (nic_rx_mac_cdc, mac_clk -> clk), behind the MAC.
    wire        rxm_rec_rdy;
    wire        rxm_phv_valid, rxm_phv_ready, rxm_req_valid, rxm_req_ready;
    wire [7:0]  rxm_phv_ctag, rxm_req_ctag;
    wire [13:0] rxm_phv_len;
    wire [399:0] rxm_phv_hdr;
    wire [49:0]  rxm_phv_hdr_vld;
    wire        rxm_rdat_valid, rxm_rdat_ready, rxm_rdat_last;
    wire [127:0] rxm_rdat_data;
    wire [7:0]  rxm_rdat_ctag;   // echoed by ibuf; the mover addresses by
                                 // request order, so it is unused here
    wire        rxm_cpl_vld, rxm_cpl_rdy;
    wire [127:0] rxm_cpl_data;

    nic_rx_mover_wb #(
        .BEAT_BYTES(16),
        .BUF_BYTES(16),     // ibuf word = DMA beat: one word per beat
        .CTAG_W(8)
    ) rx_mover (
        .clk(clk),
        .rst(nic_rst),
        .rec_vld(rxm_rec_vld),
        .rec_rdy(rxm_rec_rdy),
        .rec_data(rxm_rec_data),
        .rec_qid(rxm_rec_qid),
        .phv_valid(rxm_phv_valid_g),
        .phv_ready(rxm_phv_ready),
        .phv_ctag(rxm_phv_ctag),
        .phv_len(rxm_phv_len),
        .phv_hdr(rxm_phv_hdr),
        .phv_hdr_vld(rxm_phv_hdr_vld),
        .req_valid(rxm_req_valid),
        .req_ready(rxm_req_ready),
        .req_ctag(rxm_req_ctag),
        .rdat_valid(rxm_rdat_valid),
        .rdat_ready(rxm_rdat_ready),
        .rdat_data(rxm_rdat_data),
        .rdat_last(rxm_rdat_last),
        .wr_req_addr_o(rxm_wr_req_addr64),
        .wr_req_len_o(rxm_wr_req_len11),
        .wr_req_relax_o(rxm_wr_req_relax),
        .wr_req_vld(rx_ex_wr_req_vld),
        .wr_req_rdy(rx_ex_wr_req_rdy),
        .wr_dat_data_o(rx_ex_wr_dat_data),
        .wr_dat_be_o(rx_ex_wr_dat_be),
        .wr_dat_last_o(rx_ex_wr_dat_last),
        .wr_dat_vld(rx_ex_wr_dat_vld),
        .wr_dat_rdy(rx_ex_wr_dat_rdy),
        .wr_rsp_err_i(rx_ex_wr_rsp_err),
        .wr_rsp_cause_i(rx_ex_wr_rsp_cause),
        .wr_rsp_vld(rx_ex_wr_rsp_vld),
        .wr_rsp_rdy(rx_ex_wr_rsp_rdy),
        .cpl_vld(rxm_cpl_vld),
        .cpl_rdy(rxm_cpl_rdy),
        .cpl_data(rxm_cpl_data),
        .cpl_qid(rxm_cpl_qid),
        .steer_ctrl_i(steer_ctrl),
        .steer_off_i({steer_off3, steer_off2,
                      steer_off1, steer_off0}),
        .steer_mask_i({steer_mask3, steer_mask2,
                       steer_mask1, steer_mask0}),
        .misalign(rxm_misalign),
        .rss_fallback_cnt(rxm_rss_fallback_cnt),
        .busy(rxm_busy), .idle(rxm_idle),
        .wr_prb_vld(wr_prb_vld),
        .wr_prb_rdy(wr_prb_rdy),
        .wr_prb_data(wr_prb_data),
        .wr_prb_cpl_vld(wr_prb_cpl_vld),
        .wr_prb_cpl_rdy(wr_prb_cpl_rdy),
        .wr_prb_cpl_data(wr_prb_cpl_data),
        .flush(pause_rx_sink), .flush_cnt(rxm_flush_cnt)
    );


    // ---- NIC datapath: eth-if10/macphy10_top (MAC + 10GBASE-R PCS + GTH
    // PMA). macphy10_top owns the transmitter and crosses the recovered-
    // clock RX stream to its xgmii_clk internally, so this module sees one
    // line domain: mac_clk is its PMA user clock (156.25 MHz), mac_rst its
    // reset. ----


    // TX seam: ebuf -> MAC, both in mac_clk, nothing in between. ebuf
    // streams a sealed frame out of its payload RAM with no mid-frame
    // tvalid gap (a read is issued every cycle the 3-deep output queue has
    // room, and a block boundary always has its next block queued), and it
    // holds data stable under tready — which is exactly what
    // axis_xgmii_tx_64 needs. No CDC and no second frame store here.
    wire [63:0] mac_tx_tdata  = ebuf_tx_tdata;
    wire [7:0]  mac_tx_tkeep  = ebuf_tx_tkeep;
    wire        mac_tx_tlast  = ebuf_tx_tlast;
    wire        mac_tx_tvalid = ebuf_tx_tvalid;
    wire        mac_tx_tready;   // from macphy10_top

    wire [63:0] mac_rx_tdata;
    wire [7:0]  mac_rx_tkeep;
    wire        mac_rx_tlast, mac_rx_tvalid, mac_rx_err;

    // ---- 10GbE MAC + PCS + GTH PMA (eth-if10/macphy10_top) ----
    macphy10_top #(
        .GT_TYPE("GTH")
    ) macphy (
        .refclk_p         (sfp_refclk_p),
        .refclk_n         (sfp_refclk_n),
        .freerun_clk      (freerun_clk),
        .rxp              (sfp_rxp),
        .rxn              (sfp_rxn),
        .txp              (sfp_txp),
        .txn              (sfp_txn),
        .rst              (~rst_n),
        .pmd_signal_detect(~sfp_los),
        .pmd_tx_fault     (sfp_tx_fault),
        .xgmii_clk        (mac_clk),
        .xgmii_rst        (mac_rst),
        .link_up          (mac_link_up),
        .activity         (mac_activity),
        .tx_axis_tdata    (mac_tx_tdata),
        .tx_axis_tkeep    (mac_tx_tkeep),
        .tx_axis_tlast    (mac_tx_tlast),
        .tx_err           (1'b0),
        .tx_axis_tvalid   (mac_tx_tvalid),
        .tx_axis_tready   (mac_tx_tready),
        .rx_axis_tdata    (mac_rx_tdata),
        .rx_axis_tkeep    (mac_rx_tkeep),
        .rx_axis_tlast    (mac_rx_tlast),
        .rx_axis_tvalid   (mac_rx_tvalid),
        .rx_err           (mac_rx_err),
        .s_axil_awaddr    (cdc_awaddr),
        .s_axil_awvalid   (cdc_awvalid),
        .s_axil_awready   (cdc_awready),
        .s_axil_wdata     (cdc_wdata),
        .s_axil_wvalid    (cdc_wvalid),
        .s_axil_wready    (cdc_wready),
        .s_axil_bresp     (cdc_bresp),
        .s_axil_bvalid    (cdc_bvalid),
        .s_axil_bready    (cdc_bready),
        .s_axil_araddr    (cdc_araddr),
        .s_axil_arvalid   (cdc_arvalid),
        .s_axil_arready   (cdc_arready),
        .s_axil_rdata     (cdc_rdata),
        .s_axil_rresp     (cdc_rresp),
        .s_axil_rvalid    (cdc_rvalid),
        .s_axil_rready    (cdc_rready)
    );

    wire mac_link_up, mac_activity;

    // SFP PMD control / LEDs. The PMA gates TX data internally on the
    // clause-45 transmit-disable; the physical laser is held enabled.
    assign sfp_tx_disable = 1'b0;
    // both are stable levels in mac_clk and the LEDs are pins, so no CDC
    assign sfp_led1 = mac_link_up;     // debounced link
    assign sfp_led2 = mac_activity;    // stretched frame activity

    // RX seam: MAC -> ibuf, both in mac_clk (macphy10_top already crossed
    // the recovered-clock stream with its own macphy10_rx_cdc). The MAC RX
    // half cannot be backpressured, and that is exactly what ibuf is built
    // for: it swallows whole frames at SOP when it cannot reserve a full
    // maximum frame, and it crosses to clk once, at its pool/record side.
    //
    // ---- ingress buffer (eth-ibuf, 64b KR260 geometry) ----
    // Program the four Ethernet/VLAN/L3 extraction rules after nic_rst_n
    // and ibuf's own two-flop reset release have both completed. Once init
    // reaches 7, row 19 (0xC04C) may replace any rule through AXI-Lite.
    // Rule 0 extracts bytes 12..61; the other three rules stay disabled.
    reg [2:0] ibuf_rule_init;
    always @(posedge clk) begin
        if (!nic_rst_n)
            ibuf_rule_init <= 3'd0;
        else if (ibuf_rule_init < 3'd7)
            ibuf_rule_init <= ibuf_rule_init + 3'd1;
    end

    wire ibuf_auto_rule = (ibuf_rule_init >= 3'd3) &&
                          (ibuf_rule_init <= 3'd6);
    wire ibuf_snoop_rule = snoop_wr_fire &&
                           (snoop_wr_row == NIC_BASE + 19);
    reg [13:0] ibuf_auto_off;
    reg [5:0]  ibuf_auto_len;
    always @(*) begin
        if (ibuf_rule_init == 3'd3) begin
            ibuf_auto_off = 14'd12;
            ibuf_auto_len = 6'd50;
        end else begin
            ibuf_auto_off = 14'd0;
            ibuf_auto_len = 6'd0;
        end
    end
    wire       ibuf_rule_wr_en = ibuf_auto_rule || ibuf_snoop_rule;
    wire [1:0] ibuf_rule_wr_idx = ibuf_auto_rule ? ibuf_rule_init[1:0] - 2'd3 :
                                                   snoop_wr_data[29:28];
    wire       ibuf_rule_wr_valid = ibuf_auto_rule ?
                                    (ibuf_rule_init == 3'd3) : snoop_wr_data[31];
    wire [13:0] ibuf_rule_wr_off = ibuf_auto_rule ? ibuf_auto_off :
                                                    snoop_wr_data[13:0];
    wire [5:0]  ibuf_rule_wr_len = ibuf_auto_rule ? ibuf_auto_len :
                                                    snoop_wr_data[21:16];

    wire [8:0] ibuf_free_count;   // FCOUNT_WIDTH = clog2(256 + 1)

    nic_ingress_buffer ibuf (
        .clk(clk),
        .rst_n(nic_rst_n),
        .mac_clk(mac_clk),
        .mac_rst_n(mac_rst_n),
        .rx_axis_tdata(mac_rx_tdata),
        .rx_axis_tkeep(mac_rx_tkeep),
        .rx_axis_tlast(mac_rx_tlast),
        .rx_axis_tvalid(mac_rx_tvalid),
        .rx_err(mac_rx_err),
        .rd_phv_valid(rxm_phv_valid),
        .rd_phv_ready(rxm_phv_ready_g),
        .rd_phv_ctag(rxm_phv_ctag),
        .rd_phv_len(rxm_phv_len),
        .rd_phv_hdr(rxm_phv_hdr),
        .rd_phv_hdr_vld(rxm_phv_hdr_vld),
        .hdr_rule_wr_en(ibuf_rule_wr_en),
        .hdr_rule_wr_idx(ibuf_rule_wr_idx),
        .hdr_rule_wr_valid(ibuf_rule_wr_valid),
        .hdr_rule_wr_off(ibuf_rule_wr_off),
        .hdr_rule_wr_len(ibuf_rule_wr_len),
        .rd_req_valid(rxm_req_valid),
        .rd_req_ready(rxm_req_ready),
        .rd_req_ctag(rxm_req_ctag),
        .rd_dat_valid(rxm_rdat_valid),
        .rd_dat_ready(rxm_rdat_ready),
        .rd_dat_ctag(rxm_rdat_ctag),
        .rd_dat_data(rxm_rdat_data),
        .rd_dat_last(rxm_rdat_last),
        .free_count(ibuf_free_count)
    );

    // RX pool occupancy observability. This sticky low-water flag records
    // that free_count fell below MF_BLOCKS; it is not an admission event or
    // drop counter. It replaces the old rx-CDC overflow bit in NIC_STATUS[6].
    localparam [8:0] IBUF_MF_BLOCKS = 9'd71;   // ceil(9000 / 128)

    // ibuf's free_count is host-domain state (the pool accounting runs in
    // clk), so the debug row reads it directly. The sticky bit preserves
    // the low-water event without recording an exact occupancy history.
    reg ibuf_low_water = 1'b0;
    always @(posedge clk) begin
        if (!rst_n)
            ibuf_low_water <= 1'b0;
        else if (ibuf_free_count < IBUF_MF_BLOCKS)
            ibuf_low_water <= 1'b1;
    end

    // status crossing into the host domain: NIC_STATUS[5] = link. The
    // asset's debounced link_up is a stable level in mac_clk, so a 2-flop
    // sync is all it needs; fault/busy detail is read from MAC_STATUS
    // through the CDC window.
    reg [1:0] link_up_sync = 2'b00;
    always @(posedge clk)
        link_up_sync <= {link_up_sync[0], mac_link_up};

    // ---- AXI-Lite CDC into macphy10_top's mac_clk shell ----
    wire [31:0] cdc_awaddr, cdc_wdata, cdc_araddr, cdc_rdata;
    wire [3:0]  cdc_wstrb;
    wire [1:0]  cdc_bresp, cdc_rresp;
    wire        cdc_awvalid, cdc_awready, cdc_wvalid, cdc_wready;
    wire        cdc_bvalid, cdc_bready, cdc_arvalid, cdc_arready;
    wire        cdc_rvalid, cdc_rready;

    axil_cdc u_macphy_cdc (
        .s_clk(clk), .s_rst_n(rst_n),
        .s_awaddr(mphy_awaddr), .s_awvalid(mphy_awvalid),
        .s_awready(mphy_awready),
        .s_wdata(s_axil_wdata), .s_wstrb(s_axil_wstrb),
        .s_wvalid(mphy_wvalid), .s_wready(mphy_wready),
        .s_bresp(mphy_bresp), .s_bvalid(mphy_bvalid),
        .s_bready(mphy_bready),
        .s_araddr(mphy_araddr), .s_arvalid(mphy_arvalid),
        .s_arready(mphy_arready),
        .s_rdata(mphy_rdata), .s_rresp(mphy_rresp),
        .s_rvalid(mphy_rvalid), .s_rready(mphy_rready),
        .m_clk(mac_clk), .m_rst_n(~mac_rst),
        .m_awaddr(cdc_awaddr), .m_awvalid(cdc_awvalid),
        .m_awready(cdc_awready),
        .m_wdata(cdc_wdata), .m_wstrb(cdc_wstrb),
        .m_wvalid(cdc_wvalid), .m_wready(cdc_wready),
        .m_bresp(cdc_bresp), .m_bvalid(cdc_bvalid), .m_bready(cdc_bready),
        .m_araddr(cdc_araddr), .m_arvalid(cdc_arvalid),
        .m_arready(cdc_arready),
        .m_rdata(cdc_rdata), .m_rresp(cdc_rresp),
        .m_rvalid(cdc_rvalid), .m_rready(cdc_rready)
    );

    // ---- clk-domain axil_regmap shell (i2c + TX/RX queue pairs + NIC) ----
    // Per-queue slot masks: slots 0..4, 6..10 are bus-writable (RW);
    // slot 12 is trigger-only (no storage, snoop_wr only); slots 5, 11,
    // 13, 14, 15 are engine-owned (RO, with 15 W1C via snoop_wr).
    localparam [15:0] QP_SLOT_WEN = 16'b0000_0111_1101_1111;
    localparam [QP_ROWS-1:0] QP_WEN_ALL = {4{QP_SLOT_WEN}};
    // NIC page (21 rows, 0xC000..0xC050): RW on rows 6..15; row 19 is
    // trigger-only for ibuf header-rule writes.
    localparam [NIC_ROWS-1:0] NIC_WEN = 21'b0000_1111_1111_1100_0000;

    // ---- constant builders for the shell's per-bit tables ----
    // Each returns a packed NREG*32 vector. The `unused` input keeps them
    // callable from a parameter list: some tools reject a zero-argument
    // constant function, and the call site reads better as f(1'b0).
    function [SH_NREG*32-1:0] sh_build_bit_mask;
        input unused;
        integer r, s;
        reg [31:0] m;
        for (r = 0; r < SH_NREG; r = r + 1) begin
            if (r < I2C_ROWS) begin
                case (r)
                    0: m = 32'h0000_0001; // CTRL: ENABLE only
                    7: m = 32'h0000_0000; // TX_FIFO: trigger only
                    default: m = 32'hFFFF_FFFF;
                endcase
            end else if (r < NIC_BASE) begin
                s = (r - TX_QP_BASE) % 16;
                case (s)
                    12: m = 32'h0000_0000; // QCTL: trigger only
                    13: m = 32'h0000_01FF; // QCTL_STAT [8:0]
                    15: m = 32'h0000_0001; // QIRQ [0]
                    default: m = 32'hFFFF_FFFF;
                endcase
            end else begin
                case (r - NIC_BASE)
                    0: m = 32'hFFFF_FFFF;  // 0xC000 NIC_MAGIC
                    1: m = 32'h0000_0060;  // 0xC004 NIC_STATUS [6:5]
                    2: m = 32'h0000_01FF;  // 0xC008 IBUF_FREE [8:0]
                    3: m = 32'hFFFF_FFFF;  // 0xC00C RX_SQ_ERR
                    4: m = 32'hFFFF_FFFF;  // 0xC010 TX_SQ_ERR
                    5: m = 32'h0000_0001;  // 0xC014 DMA_ERR [0]
                    6: m = 32'h0FFF_FFFF;  // 0xC018 STEER_CTRL [27:0]
                    7, 9, 11, 13: m = 32'h0000_01FF;  // EXTRACT_OFF [8:0]
                    8, 10, 12, 14: m = 32'hFFFF_FFFF; // EXTRACT_MASK
                    15: m = 32'h0000_0007; // 0xC03C PAUSE_CTRL [2:0]
                    16: m = 32'h0000_003F; // 0xC040 PAUSE_STAT [5:0]
                    default: m = 32'hFFFF_FFFF; // TX/RX_SINK_CNT
                endcase
            end
            sh_build_bit_mask[r*32 +: 32] = m;
        end
    endfunction

    function [SH_NREG*32-1:0] sh_build_arst_mask;
        input unused;
        integer r;
        reg [31:0] m;
        for (r = 0; r < SH_NREG; r = r + 1) begin
            m = 32'hFFFF_FFFF;
            if (r < I2C_ROWS) begin
                case (r)
                    0: m = 32'h0000_0001; // CTRL
                    1, 2, 6, 7: m = 32'h0000_0000;
                    // no default: every other row resets to all-ones
                endcase
            end
            sh_build_arst_mask[r*32 +: 32] = m;
        end
    endfunction

    function [SH_NREG*32-1:0] sh_build_arst_val;
        input unused;
        begin
            sh_build_arst_val = {(SH_NREG*32){1'b0}};
            sh_build_arst_val[NIC_BASE*32 +: 32] = 32'h4E4B_4C4E; // "NKLN"
        end
    endfunction

    axil_regmap #(
        .ADDR_WIDTH   (32),
        .DATA_WIDTH   (32),
        .NREG         (SH_NREG),
        .NPAGES       (5),
        .PAGE_BASE    ({32'hA000_C000,
                        32'hA000_A000,
                        32'hA000_9000,
                        32'hA000_1000,
                        32'hA000_0000}),
        .PAGE_ROWS    ({32'd21, 32'd64, 32'd64, 32'd2, 32'd7}),
        .REG_BIT_MASK (sh_build_bit_mask(1'b0)),
        .REG_ARST_MASK(sh_build_arst_mask(1'b0)),
        .REG_ARST_VAL (sh_build_arst_val(1'b0)),
        .REG_WEN_MASK ({NIC_WEN, QP_WEN_ALL, QP_WEN_ALL, 9'b001000111}),
        .REG_REN_MASK ({SH_NREG{1'b1}}),
        .REG_FULL_MASK({{(SH_NREG-9){1'b0}}, 9'b010000000})
    ) shell (
        .clk           (clk),
        .rst_n         (rst_n),
        .s_axil_awaddr (s_axil_awaddr),
        .s_axil_awvalid(sh_awvalid),
        .s_axil_awready(sh_awready),
        .s_axil_wdata  (s_axil_wdata),
        .s_axil_wstrb  (s_axil_wstrb),
        .s_axil_wvalid (sh_wvalid),
        .s_axil_wready (sh_wready),
        .s_axil_bresp  (sh_bresp),
        .s_axil_bvalid (sh_bvalid),
        .s_axil_bready (sh_bready),
        .s_axil_araddr (s_axil_araddr),
        .s_axil_arvalid(sh_arvalid),
        .s_axil_arready(sh_arready),
        .s_axil_rdata  (sh_rdata),
        .s_axil_rresp  (sh_rresp),
        .s_axil_rvalid (sh_rvalid),
        .s_axil_rready (sh_rready),
        .reg_q         (reg_q),
        .reg_upd       (reg_upd),
        .reg_next      (reg_next),
        .snoop_wr_vld  (snoop_wr_vld),
        .snoop_wr_rdy  (snoop_wr_rdy),
        .snoop_wr_addr (),
        .snoop_wr_data (snoop_wr_data),
        .snoop_wr_strb (snoop_wr_strb),
        .snoop_wr_row  (snoop_wr_row),
        .snoop_rd_vld  (snoop_rd_vld),
        .snoop_rd_rdy  (snoop_rd_rdy),
        .snoop_rd_addr (),
        .snoop_rd_row  (snoop_rd_row)
    );

    // ---- citizen wiring (i2c + TX/RX queue pairs + NIC page) ----
    wire [31:0] status_d;
    wire        status_upd;
    wire [31:0] progress_d;
    wire        progress_upd;
    wire [31:0] irq_status_d;
    wire        irq_status_upd;
    wire [31:0] rx_fifo_d;
    wire        rx_fifo_upd;

    wire [I2C_ROWS-1:0] i2c_reg_upd = {rx_fifo_upd, 2'b00,
                                       irq_status_upd, progress_upd,
                                       status_upd, 3'b000};
    wire [I2C_ROWS*32-1:0] i2c_reg_next = {rx_fifo_d, 64'd0,
                                           irq_status_d, progress_d,
                                           status_d, 96'd0};

    // NIC page engine-owned rows: 1..5 (status/ibuf_free/err), 16..18
    // (pause_stat/sink_cnt), and 20 (RSS fallback count).
    wire [NIC_ROWS-1:0] nic_reg_upd = 21'h17_003E;
    wire [NIC_ROWS*32-1:0] nic_reg_next = {
        rxm_rss_fallback_cnt,                               // 20: 0xC050
        32'd0,                                              // 19: 0xC04C trigger
        rx_sink_cnt + rxm_flush_cnt,                        // 18: 0xC048
        tx_sink_cnt,                                        // 17: 0xC044
        {26'd0, rxm_idle, txm_idle, rxm_busy, txm_busy,
         rx_drained, tx_drained},                           // 16: 0xC040
        {(10*32){1'b0}},                                    // 6..15: bus-owned
        {31'd0, dma_err},                                   // 5:  0xC014
        tx_sq_err,                                          // 4:  0xC010
        rx_sq_err,                                          // 3:  0xC00C
        {23'd0, ibuf_free_count},                           // 2:  0xC008
        {25'd0, ibuf_low_water, link_up_sync[1], 5'd0},    // 1:  0xC004
        32'd0                                               // 0:  0xC000 magic
    };

    assign reg_upd  = {nic_reg_upd,  rx_qp_reg_upd,  tx_qp_reg_upd,  i2c_reg_upd};
    assign reg_next = {nic_reg_next, rx_qp_reg_next, tx_qp_reg_next, i2c_reg_next};

    // ---- open-drain pads (carrier pull-ups) ----
    wire scl_oe;
    wire sda_oe;

    // split open-drain: OE=1 drives the line low; the top-level wrapper
    // owns the IOBUFs (Vivado only infers tristate buffers at the top)
    assign sfp_scl_oe = scl_oe;
    assign sfp_sda_oe = sda_oe;

    // ---- core ----
    i2c_host #(
        .FIFO_DEPTH    (FIFO_DEPTH),
        .SPIKE_FILTER  (SPIKE_FILTER),
        .DIV_LO_DEF    (DIV_LO_DEF),
        .DIV_HI_DEF    (DIV_HI_DEF),
        .CTRL_ROW      (ROW_CTRL),
        .IRQ_STATUS_ROW(ROW_IRQ_STATUS),
        .TX_FIFO_ROW   (ROW_TX_FIFO),
        .RX_FIFO_ROW   (ROW_RX_FIFO)
    ) core (
        .clk           (clk),
        .rst_n         (rst_n),
        .ctrl_q        (reg_q[31:0]),
        .div_q         (reg_q[63:32]),
        .timeout_q     (reg_q[95:64]),
        .irq_enable_q  (reg_q[223:192]),
        .status_q      (reg_q[127:96]),
        .status_d      (status_d),
        .status_upd    (status_upd),
        .progress_q    (reg_q[159:128]),
        .progress_d    (progress_d),
        .progress_upd  (progress_upd),
        .irq_status_q  (reg_q[191:160]),
        .irq_status_d  (irq_status_d),
        .irq_status_upd(irq_status_upd),
        .rx_fifo_q     (reg_q[287:256]),
        .rx_fifo_d     (rx_fifo_d),
        .rx_fifo_upd   (rx_fifo_upd),
        .snoop_wr_vld  (snoop_wr_vld),
        .snoop_wr_rdy  (snoop_wr_rdy),
        .snoop_wr_data (snoop_wr_data),
        .snoop_wr_strb (snoop_wr_strb),
        .snoop_wr_row  (snoop_wr_row),
        .snoop_rd_vld  (snoop_rd_vld),
        .snoop_rd_rdy  (snoop_rd_rdy),
        .snoop_rd_row  (snoop_rd_row),
        .irq           (irq),
        .scl_o         (),
        .scl_oe        (scl_oe),
        .scl_i         (sfp_scl_i),
        .sda_o         (),
        .sda_oe        (sda_oe),
        .sda_i         (sfp_sda_i)
    );

endmodule

`default_nettype wire
