// phy10_regs.v — 10GBASE-R PHY register-block citizen (eth-macphy10 asset).
//
// Wraps phy10 and presents the clause-45 management register space as a
// regmap citizen, mirroring the role of mgmt.vhd inside the 40G phy40
// (eth-macphy40 asset): the axil_regmap shell owns the register DFFs and
// bus handshakes; this block drives engine-owned rows via
// REG_UPD/REG_NEXT and reacts to SNOOP_WR/SNOOP_RD side-effect
// notifications carrying a block-local row index.
//
// No bus-owned rows: all configuration state (loopback, PRBS31 enables,
// transmit disable, low power) lives here, written through the write
// snoop. Rows are engine-owned and refreshed every cycle.
//
// Row map (48 local rows; two 16-bit clause-45 registers packed per
// 32-bit row word, low half = even register number):
//
//   PMA/PMD page (byte base 0x1_0000 in the shell map), rows 0..15:
//     row 0  0x1_0000  r1.0 PMA control 1 / r1.1 PMA status 1
//            1.0: [15] reset (self-clearing)  [13]=1 [11] low power (RW)
//                 [6]=1 [5:2]=0000 (10G speed) [0] local loopback (RW)
//            1.1: [7] fault (= 1.8.11|1.8.10 latched)  [2] receive link
//                 status (LL)  [1]=1 low-power ability
//     row 1  0x1_0004  r1.2/r1.3 PMA device identifier = 0x18EC/0x0000
//                      (same constant as the 40G sibling's mgmt.vhd)
//     row 2  0x1_0008  r1.4 speed ability = 0x0001 (10G) /
//                      r1.5 devices in package = 0x000A (PMA+PCS)
//     row 3  0x1_000C  r1.6 = 0 / r1.7 type selection = 0x0006
//                      (10GBASE-LR)
//     row 4  0x1_0010  r1.8 status 2 / r1.9 PMD transmit disable
//            1.8: [15:14]=10 device present  [13]=1 [12]=1 fault ability
//                 [11] transmit fault (LH, COR)  [10] receive fault
//                 (LH, COR)  [8]=1 [7:5]=111 (-SR/-LR/-ER ability)  [0]=1
//                 local loopback ability
//            1.9: [0] transmit disable (RW)
//     row 5  0x1_0014  r1.10 receive signal detect / r1.11 = 0
//            1.10: [0] global signal detect (live)
//     row 7  0x1_001C  r1.14/r1.15 package identifier = 0 (engine-owned,
//                      read-only 0: no package OUI assigned; mirrors the
//                      40G sibling, which also leaves these rows zero)
//   PCS page (byte base 0x3_0000 in the shell map), rows 16..47:
//     row 16 0x3_0000  r3.0 PCS control 1 / r3.1 PCS status 1
//            3.0: [15] reset (self-clearing)  [14] loopback (RW)
//                 [13]=1 [6]=1 [5:2]=0000 (10G)
//            3.1: [7] fault (latched 3.8.10)  [2] receive link status (LL, COR)
//     row 17 0x3_0004  r3.2/r3.3 PCS device identifier = 0x18EC/0x0000
//     row 18 0x3_0008  r3.4 speed ability = 0x0001 (10G) / r3.5 = 0
//     row 19 0x3_000C  r3.6 devices in package = 0x0007 /
//                      r3.7 PCS type = 0x0000 (10GBASE-R)
//     row 20 0x3_0010  r3.8 PCS status 2 / r3.9 = 0
//            3.8: [15:14]=10 device present  [10] fault (LH, COR)
//                 [0]=1 10GBASE-R able
//     row 23 0x3_001C  r3.14/r3.15 package identifier = 0 (same
//                      convention as r1.14/r1.15)
//     row 41 0x3_0064  r3.50/r3.51 multi-lane BASE-R block lock
//            3.50/3.51: single-lane 10GBASE-R does not implement the
//                 multi-lane PCS, so both rows read 0 (45.2.3.23)
//     row 42 0x3_0068  r3.52/r3.53 multi-lane BASE-R alignment status
//            3.52/3.53: same single-lane rule, both rows read 0
//                 (45.2.3.24)
//     row 32 0x3_0040  r3.32 PCS status 1 / r3.33 PCS status 2
//            3.32: [12] receive link status (live)  [3]=1 PRBS9 ability
//                  [2]=1 PRBS31 ability  [1] high BER (live)
//                  [0] block lock (live)
//            3.33: [15] latched block lock (LL, COR)
//                  [14] latched high BER (LH, COR)
//                  [13:8] BER counter — 6-bit invalid-header count,
//                         saturating at 0x3F, clear-on-read
//                  [7:0] errored blocks counter (saturating, COR)
//     row 33 0x3_0044  r3.34/r3.35 test-pattern seed A [31:0] (RW)
//     row 34 0x3_0048  r3.36/r3.37 test-pattern seed A [57:32] (RW; 3.37[15:10] RO 0)
//     row 35 0x3_004C  r3.38/r3.39 test-pattern seed B [31:0] (RW)
//     row 36 0x3_0050  r3.40/r3.41 test-pattern seed B [57:32] (RW; 3.41[15:10] RO 0)
//     row 37 0x3_0054  r3.42 test-pattern control / r3.43 test-pattern
//                      error counter
//            3.42: [6] PRBS9 transmit enable (RW)
//                  [5] PRBS31 receive enable (RW)
//                  [4] PRBS31 transmit enable (RW)
//                  [3] transmit test-pattern enable (RW)
//                  [2] receive test-pattern enable (RW)
//                  [1] test-pattern select (RW: 1=square wave, 0=pseudo-random)
//                  [0] data pattern select (RW: 1=zeros, 0=LF)
//                  [15:7] RO 0 (3.42.7 scrambled idle not used on 10GBASE-R)
//            3.43: [15:0] test-pattern error counter (saturating, COR)
//
// Latching mirrors mgmt.vhd: latched-low bits are forced 0 while the
// live signal is low and re-arm to 1 on a read of their register;
// latched-high bits set while the live signal is high and clear on read.
// Read side effects key off the read snoop, toggle-crossed into the
// rx_clk status domain, so the read returns the pre-clear value and the
// cleared state reaches the bus a few clocks later.
//
// Clocks: two line clocks. The regmap citizen interface (snoops,
// reg_upd/reg_next), the configuration state, and the PCS TX run on
// tx_clk (transmit domain); the PCS RX and all link-status processing
// (latched bits, error counters) run on rx_clk (recovery domain). The
// status bundle crosses rx_clk -> tx_clk through two-flop synchronizers
// (quasi-static levels and diagnostic counters; multi-bit values may
// read transiently fuzzy during activity bursts and re-converge, which
// is documented for the affected rows). Read side effects (COR) cross
// tx_clk -> rx_clk as toggle-synchronized strobes; the cleared value is
// visible to the bus a few clocks later, preserving the read-returns-
// pre-clear-value semantics at bus timescales.
//
// Resets: 1.0.15 and 3.0.15 are self-clearing — a write of 1 asserts the
// reset for ~16 clocks (reads return 1 while in progress, per 45.2.1.1.1
// and 45.2.3.1.1). The PCS reset pulses phy10's rx_rst/tx_rst; the PMA
// reset is exported on pma_rst_req for the (external) transceiver.

`timescale 1ns / 1ps
`default_nettype none

module phy10_regs (
    input  wire        rx_clk,
    input  wire        rx_rst,
    input  wire        tx_clk,
    input  wire        tx_rst,

    // ---- XGMII 64b up-face ----
    input  wire [63:0] xgmii_txd,
    input  wire [7:0]  xgmii_txc,
    output wire [63:0] xgmii_rxd,
    output wire [7:0]  xgmii_rxc,

    // ---- 10GBASE-R serdes down-face ----
    output wire [63:0] serdes_tx_data,
    output wire [1:0]  serdes_tx_hdr,
    input  wire [63:0] serdes_rx_data,
    input  wire [1:0]  serdes_rx_hdr,
    output wire        serdes_rx_bitslip,
    output wire        serdes_rx_reset_req,

    // ---- PMD side (external PMA/transceiver) ----
    input  wire        pmd_signal_detect,  // optical signal detect
    input  wire        pmd_tx_fault,       // PMD transmit fault (tie 0 without PMA)
    output wire        pmd_tx_disable,     // r1.9.0
    output wire        pma_rst_req,        // r1.0.15 (level while reset runs)
    output wire        pma_low_power,      // r1.0.11

    // ---- live status for the MAC (local fault wiring) ----
    output wire        link_up,            // tx_clk domain

    // ---- regmap citizen interface (tx_clk domain) ----
    output wire [47:0]       reg_upd,
    output wire [48*32-1:0]  reg_next,
    input  wire              snoop_wr_vld,
    input  wire [6:0]        snoop_wr_row,
    input  wire [31:0]       snoop_wr_data,
    input  wire [3:0]        snoop_wr_strb,
    input  wire              snoop_rd_vld,
    input  wire [6:0]        snoop_rd_row
);

    // local row indices
    localparam ROW_PMA_CTRL1  = 7'd0;   // 0x1_0000 r1.0/r1.1
    localparam ROW_PMA_DEVID  = 7'd1;   // 0x1_0004 r1.2/r1.3
    localparam ROW_PMA_SPDCAP = 7'd2;   // 0x1_0008 r1.4/r1.5
    localparam ROW_PMA_CTRL2  = 7'd3;   // 0x1_000C r1.6/r1.7
    localparam ROW_PMA_TXDIS  = 7'd4;   // 0x1_0010 r1.8/r1.9
    localparam ROW_PMA_SIGDET = 7'd5;   // 0x1_0014 r1.10/r1.11
    localparam ROW_PMA_PKGID  = 7'd7;   // 0x1_001C r1.14/r1.15
    localparam ROW_PCS_CTRL1  = 7'd16;  // 0x3_0000 r3.0/r3.1
    localparam ROW_PCS_DEVID  = 7'd17;  // 0x3_0004 r3.2/r3.3
    localparam ROW_PCS_SPDCAP = 7'd18;  // 0x3_0008 r3.4/r3.5
    localparam ROW_PCS_PKG    = 7'd19;  // 0x3_000C r3.6/r3.7
    localparam ROW_PCS_STAT2  = 7'd20;  // 0x3_0010 r3.8/r3.9
    localparam ROW_PCS_PKGID  = 7'd23;  // 0x3_001C r3.14/r3.15
    localparam ROW_PCS_BLKLOCK= 7'd41;  // 0x3_0064 r3.50/r3.51
    localparam ROW_PCS_ALIGN  = 7'd42;  // 0x3_0068 r3.52/r3.53
    localparam ROW_PCS_STAT   = 7'd32;  // 0x3_0040 r3.32/r3.33
    localparam ROW_PCS_SEEDA0 = 7'd33;  // 0x3_0044 r3.34/r3.35
    localparam ROW_PCS_SEEDA1 = 7'd34;  // 0x3_0048 r3.36/r3.37
    localparam ROW_PCS_SEEDB0 = 7'd35;  // 0x3_004C r3.38/r3.39
    localparam ROW_PCS_SEEDB1 = 7'd36;  // 0x3_0050 r3.40/r3.41
    localparam ROW_PCS_TPTN   = 7'd37;  // 0x3_0054 r3.42/r3.43

    // ================= PHY instance =================
    wire        phy_link_up, phy_block_lock, phy_high_ber;
    wire        phy_ber_bad_sh;   // invalid-header event (3.33.13:8 count)
    wire        phy_rx_bad_block, phy_tx_bad_block, phy_seq_error;
    wire [6:0]  phy_prbs31_err;   // per-cycle PRBS31 error popcount

    // internal configuration state (write side effects via snoop, tx_clk)
    reg        pcs_lpbk_r, pma_lpbk_r, low_pwr_r, tx_dis_r;
    reg        prbs9_tx_en_r, prbs31_tx_en_r, prbs31_rx_en_r;
    reg        tp_tx_en_r, tp_rx_en_r, tp_sel_r, tp_data_sel_r;
    reg [57:0] tp_seed_a_r, tp_seed_b_r;
    // self-clearing reset countdowns (reads return 1 while running)
    reg [3:0]  pcs_rst_cnt, pma_rst_cnt;
    wire       pcs_rst_r = |pcs_rst_cnt;
    wire       pma_rst_r = |pma_rst_cnt;

    assign pmd_tx_disable = tx_dis_r;
    assign pma_rst_req    = pma_rst_r;
    assign pma_low_power  = low_pwr_r;

    // PCS soft reset + RX-consumed config into the rx_clk domain
    // (quasi-static levels / reset pulse, two-flop each)
    reg [1:0] pcs_rst_rxq = 2'b00;
    reg [1:0] prbs31_rx_en_q = 2'b00;
    reg [1:0] tp_rx_en_q = 2'b00;
    reg [1:0] pcs_lpbk_rxq = 2'b00;
    reg [1:0] pma_lpbk_rxq = 2'b00;
    always @(posedge rx_clk) begin
        if (rx_rst) begin
            pcs_rst_rxq    <= 2'b00;
            prbs31_rx_en_q <= 2'b00;
            tp_rx_en_q     <= 2'b00;
            pcs_lpbk_rxq   <= 2'b00;
            pma_lpbk_rxq   <= 2'b00;
        end else begin
            pcs_rst_rxq    <= {pcs_rst_rxq[0], pcs_rst_r};
            prbs31_rx_en_q <= {prbs31_rx_en_q[0], prbs31_rx_en_r};
            tp_rx_en_q     <= {tp_rx_en_q[0], tp_rx_en_r};
            pcs_lpbk_rxq   <= {pcs_lpbk_rxq[0], pcs_lpbk_r};
            pma_lpbk_rxq   <= {pma_lpbk_rxq[0], pma_lpbk_r};
        end
    end

    phy10 phy (
        .rx_clk (rx_clk),
        .rx_rst (rx_rst | pcs_rst_rxq[1]),
        .tx_clk (tx_clk),
        .tx_rst (tx_rst | pcs_rst_r),
        .xgmii_txd (xgmii_txd),
        .xgmii_txc (xgmii_txc),
        .xgmii_rxd (xgmii_rxd),
        .xgmii_rxc (xgmii_rxc),
        .serdes_tx_data     (serdes_tx_data),
        .serdes_tx_hdr      (serdes_tx_hdr),
        .serdes_rx_data     (serdes_rx_data),
        .serdes_rx_hdr      (serdes_rx_hdr),
        .serdes_rx_bitslip  (serdes_rx_bitslip),
        .serdes_rx_reset_req(serdes_rx_reset_req),
        .link_up          (phy_link_up),
        .rx_block_lock    (phy_block_lock),
        .rx_high_ber      (phy_high_ber),
        .rx_ber_count     (),
        .rx_ber_bad_sh    (phy_ber_bad_sh),
        .rx_bad_block     (phy_rx_bad_block),
        .tx_bad_block     (phy_tx_bad_block),
        .rx_error_count   (phy_prbs31_err),
        .rx_sequence_error(phy_seq_error),
        .cfg_tx_prbs31_en (prbs31_tx_en_r),
        .cfg_rx_prbs31_en (prbs31_rx_en_q[1]),
        .cfg_tx_prbs9_en  (prbs9_tx_en_r),
        .cfg_tx_tp_en     (tp_tx_en_r),
        .cfg_rx_tp_en     (tp_rx_en_q[1]),
        .cfg_tp_sel       (tp_sel_r),
        .cfg_tp_data_sel  (tp_data_sel_r),
        .cfg_tp_seed_a    (tp_seed_a_r),
        .cfg_tp_seed_b    (tp_seed_b_r),
        .cfg_loopback     (pcs_lpbk_rxq[1]),
        .cfg_pma_loopback (pma_lpbk_rxq[1])
    );

    // link_up export in the shell (tx_clk) domain
    reg [1:0] link_up_sync = 2'b00;
    always @(posedge tx_clk) begin
        if (tx_rst) link_up_sync <= 2'b00;
        else        link_up_sync <= {link_up_sync[0], phy_link_up};
    end
    assign link_up = link_up_sync[1];

    // external async PMD inputs synchronized into tx_clk / rx_clk
    reg [1:0] pmd_sigdet_tx_sync;
    always @(posedge tx_clk) begin
        if (tx_rst) pmd_sigdet_tx_sync <= 2'b00;
        else        pmd_sigdet_tx_sync <= {pmd_sigdet_tx_sync[0], pmd_signal_detect};
    end
    wire s_tx_pmd_sigdet = pmd_sigdet_tx_sync[1];

    reg [1:0] pmd_sigdet_rx_sync, pmd_tx_fault_rx_sync;
    always @(posedge rx_clk) begin
        if (rx_rst) begin
            pmd_sigdet_rx_sync   <= 2'b00;
            pmd_tx_fault_rx_sync <= 2'b00;
        end else begin
            pmd_sigdet_rx_sync   <= {pmd_sigdet_rx_sync[0],   pmd_signal_detect};
            pmd_tx_fault_rx_sync <= {pmd_tx_fault_rx_sync[0], pmd_tx_fault};
        end
    end
    wire s_rx_pmd_sigdet   = pmd_sigdet_rx_sync[1];
    wire s_rx_pmd_tx_fault = pmd_tx_fault_rx_sync[1];

    // 1.1.2 PMA/PMD receive link status: latching low, re-armed by a
    // read of the 1.0/1.1 row (45.2.1.2.4). The live source is the
    // external PMA/PMD signal detect.
    reg pma_rxl_stat_l;
    always @(posedge tx_clk) begin
        if (tx_rst)
            pma_rxl_stat_l <= 1'b0;
        else if (!s_tx_pmd_sigdet)
            pma_rxl_stat_l <= 1'b0;
        else if (snoop_rd_vld && snoop_rd_row == ROW_PMA_CTRL1)
            pma_rxl_stat_l <= 1'b1;
    end

    // ================= write side effects (snoop, tx_clk) =================
    always @(posedge tx_clk) begin
        if (tx_rst) begin
            pcs_lpbk_r      <= 1'b0;
            pma_lpbk_r      <= 1'b0;
            low_pwr_r       <= 1'b0;
            tx_dis_r        <= 1'b0;
            pcs_rst_cnt     <= 4'd0;
            pma_rst_cnt     <= 4'd0;
        end else begin
            if (pcs_rst_cnt != 4'd0) pcs_rst_cnt <= pcs_rst_cnt - 4'd1;
            if (pma_rst_cnt != 4'd0) pma_rst_cnt <= pma_rst_cnt - 4'd1;
            if (snoop_wr_vld) begin
                case (snoop_wr_row)
                    ROW_PMA_CTRL1: begin
                        if (snoop_wr_strb[1]) begin
                            if (snoop_wr_data[15]) pma_rst_cnt <= 4'd15;
                            low_pwr_r <= snoop_wr_data[11];
                        end
                        if (snoop_wr_strb[0])
                            pma_lpbk_r <= snoop_wr_data[0];
                    end
                    ROW_PMA_TXDIS:
                        if (snoop_wr_strb[2])   // r1.9.0 = row bit 16
                            tx_dis_r <= snoop_wr_data[16];
                    ROW_PCS_CTRL1:
                        if (snoop_wr_strb[1]) begin
                            if (snoop_wr_data[15]) pcs_rst_cnt <= 4'd15;
                            pcs_lpbk_r <= snoop_wr_data[14];
                        end
                    default: ;
                endcase
            end
        end
    end

    // r3.42 test-pattern control: cleared on tx_rst or PCS soft reset (3.0.15)
    always @(posedge tx_clk) begin
        if (tx_rst || pcs_rst_r) begin
            prbs9_tx_en_r  <= 1'b0;
            prbs31_rx_en_r <= 1'b0;
            prbs31_tx_en_r <= 1'b0;
            tp_tx_en_r     <= 1'b0;
            tp_rx_en_r     <= 1'b0;
            tp_sel_r       <= 1'b0;
            tp_data_sel_r  <= 1'b0;
        end else if (snoop_wr_vld && snoop_wr_row == ROW_PCS_TPTN && snoop_wr_strb[0]) begin
            prbs9_tx_en_r  <= snoop_wr_data[6];
            prbs31_rx_en_r <= snoop_wr_data[5];
            prbs31_tx_en_r <= snoop_wr_data[4];
            tp_tx_en_r     <= snoop_wr_data[3];
            tp_rx_en_r     <= snoop_wr_data[2];
            tp_sel_r       <= snoop_wr_data[1];
            tp_data_sel_r  <= snoop_wr_data[0];
        end
    end

    // r3.34..r3.37 test-pattern seed A (58 bits, byte-strobe aware)
    always @(posedge tx_clk) begin
        if (tx_rst) begin
            tp_seed_a_r <= 58'd0;
        end else if (snoop_wr_vld) begin
            case (snoop_wr_row)
                ROW_PCS_SEEDA0: begin
                    if (snoop_wr_strb[0]) tp_seed_a_r[7:0]   <= snoop_wr_data[7:0];
                    if (snoop_wr_strb[1]) tp_seed_a_r[15:8]  <= snoop_wr_data[15:8];
                    if (snoop_wr_strb[2]) tp_seed_a_r[23:16] <= snoop_wr_data[23:16];
                    if (snoop_wr_strb[3]) tp_seed_a_r[31:24] <= snoop_wr_data[31:24];
                end
                ROW_PCS_SEEDA1: begin
                    if (snoop_wr_strb[0]) tp_seed_a_r[39:32] <= snoop_wr_data[7:0];
                    if (snoop_wr_strb[1]) tp_seed_a_r[47:40] <= snoop_wr_data[15:8];
                    if (snoop_wr_strb[2]) tp_seed_a_r[55:48] <= snoop_wr_data[23:16];
                    if (snoop_wr_strb[3]) tp_seed_a_r[57:56] <= snoop_wr_data[25:24];
                end
                default: ;
            endcase
        end
    end

    // r3.38..r3.41 test-pattern seed B (58 bits, byte-strobe aware)
    always @(posedge tx_clk) begin
        if (tx_rst) begin
            tp_seed_b_r <= 58'd0;
        end else if (snoop_wr_vld) begin
            case (snoop_wr_row)
                ROW_PCS_SEEDB0: begin
                    if (snoop_wr_strb[0]) tp_seed_b_r[7:0]   <= snoop_wr_data[7:0];
                    if (snoop_wr_strb[1]) tp_seed_b_r[15:8]  <= snoop_wr_data[15:8];
                    if (snoop_wr_strb[2]) tp_seed_b_r[23:16] <= snoop_wr_data[23:16];
                    if (snoop_wr_strb[3]) tp_seed_b_r[31:24] <= snoop_wr_data[31:24];
                end
                ROW_PCS_SEEDB1: begin
                    if (snoop_wr_strb[0]) tp_seed_b_r[39:32] <= snoop_wr_data[7:0];
                    if (snoop_wr_strb[1]) tp_seed_b_r[47:40] <= snoop_wr_data[15:8];
                    if (snoop_wr_strb[2]) tp_seed_b_r[55:48] <= snoop_wr_data[23:16];
                    if (snoop_wr_strb[3]) tp_seed_b_r[57:56] <= snoop_wr_data[25:24];
                end
                default: ;
            endcase
        end
    end

    // ================= read side effects (snoop, tx_clk) =================
    // The bus side only toggles a marker per qualified read; the COR
    // strobes are edge-detected in the rx_clk status domain below.
    reg tgl_txdis = 1'b0, tgl_pcs_ctrl1 = 1'b0, tgl_pcs_stat2 = 1'b0,
        tgl_pcs_stat = 1'b0, tgl_tptn = 1'b0;
    always @(posedge tx_clk) begin
        if (snoop_rd_vld) begin
            case (snoop_rd_row)
                ROW_PMA_TXDIS:  tgl_txdis     <= ~tgl_txdis;
                ROW_PCS_CTRL1:  tgl_pcs_ctrl1 <= ~tgl_pcs_ctrl1;
                ROW_PCS_STAT2:  tgl_pcs_stat2 <= ~tgl_pcs_stat2;
                ROW_PCS_STAT:   tgl_pcs_stat  <= ~tgl_pcs_stat;
                ROW_PCS_TPTN:   tgl_tptn      <= ~tgl_tptn;
                default: ;
            endcase
        end
    end

    // ================= rx_clk status domain =================
    // toggle edge detect (3ff) for the COR strobes; cor_arm suppresses
    // spurious edges when rx_rst releases while a tx_clk toggle is high.
    reg [2:0] cor_arm = 3'b000;
    always @(posedge rx_clk) begin
        if (rx_rst) cor_arm <= 3'b000;
        else        cor_arm <= {cor_arm[1:0], 1'b1};
    end

    reg [2:0] sync_txdis = 3'b000, sync_pcs_ctrl1 = 3'b000,
              sync_pcs_stat2 = 3'b000, sync_pcs_stat = 3'b000,
              sync_tptn = 3'b000;
    always @(posedge rx_clk) begin
        if (rx_rst) begin
            sync_txdis     <= 3'b000;
            sync_pcs_ctrl1 <= 3'b000;
            sync_pcs_stat2 <= 3'b000;
            sync_pcs_stat  <= 3'b000;
            sync_tptn      <= 3'b000;
        end else begin
            sync_txdis     <= {sync_txdis[1:0], tgl_txdis};
            sync_pcs_ctrl1 <= {sync_pcs_ctrl1[1:0], tgl_pcs_ctrl1};
            sync_pcs_stat2 <= {sync_pcs_stat2[1:0], tgl_pcs_stat2};
            sync_pcs_stat  <= {sync_pcs_stat[1:0], tgl_pcs_stat};
            sync_tptn      <= {sync_tptn[1:0], tgl_tptn};
        end
    end
    wire rd_txdis_r     = cor_arm[2] && (sync_txdis[2]     ^ sync_txdis[1]);
    wire rd_pcs_ctrl1_r = cor_arm[2] && (sync_pcs_ctrl1[2] ^ sync_pcs_ctrl1[1]);
    wire rd_pcs_stat2_r = cor_arm[2] && (sync_pcs_stat2[2] ^ sync_pcs_stat2[1]);
    wire rd_pcs_stat_r  = cor_arm[2] && (sync_pcs_stat[2]  ^ sync_pcs_stat[1]);
    wire rd_tptn_r      = cor_arm[2] && (sync_tptn[2]      ^ sync_tptn[1]);

    // ================= latched status (rx_clk) =================
    // live aggregates
    wire pcs_fault_live = !phy_link_up;    // !block_lock || hi_ber
    wire pma_rxf_live   = !s_rx_pmd_sigdet;

    reg rxl_stat_l;    // 3.1.2 receive link status, latching low
    reg pcs_fault_l;   // 3.8.10 fault, latching high
    reg blk_lock_l;    // 3.33.15 latched block lock, latching low
    reg hi_ber_l;      // 3.33.14 latched high BER, latching high
    reg tx_fault_l;    // 1.8.11 transmit fault, latching high
    reg rx_fault_l;    // 1.8.10 receive fault, latching high

    always @(posedge rx_clk) begin
        if (rx_rst) begin
            rxl_stat_l  <= 1'b0;
            pcs_fault_l <= 1'b0;
            blk_lock_l  <= 1'b0;
            hi_ber_l    <= 1'b0;
            tx_fault_l  <= 1'b0;
            rx_fault_l  <= 1'b0;
        end else begin
            if (!phy_link_up)        rxl_stat_l  <= 1'b0;
            else if (rd_pcs_ctrl1_r) rxl_stat_l  <= 1'b1;
            if (pcs_fault_live)      pcs_fault_l <= 1'b1;
            else if (rd_pcs_stat2_r) pcs_fault_l <= 1'b0;
            if (!phy_block_lock)     blk_lock_l  <= 1'b0;
            else if (rd_pcs_stat_r)  blk_lock_l  <= 1'b1;
            if (phy_high_ber)        hi_ber_l    <= 1'b1;
            else if (rd_pcs_stat_r)  hi_ber_l    <= 1'b0;
            if (s_rx_pmd_tx_fault)   tx_fault_l  <= 1'b1;
            else if (rd_txdis_r)     tx_fault_l  <= 1'b0;
            if (pma_rxf_live)        rx_fault_l  <= 1'b1;
            else if (rd_txdis_r)     rx_fault_l  <= 1'b0;
        end
    end

    // ================= counters (rx_clk) =================
    // 3.33.7:0 errored blocks: saturating, clear-on-read (45.2.3.16.4)
    reg [7:0] blk_err_q;
    always @(posedge rx_clk) begin
        if (rx_rst || pcs_rst_rxq[1])
            blk_err_q <= 8'd0;
        else if (rd_pcs_stat_r)
            blk_err_q <= 8'd0;
        else if (phy_rx_bad_block && blk_err_q != 8'hFF)
            blk_err_q <= blk_err_q + 8'd1;
    end

    // 3.33.13:8 BER counter: 6-bit, saturating, clear-on-read
    // (45.2.3.16.3). Counts each invalid-header event; 3.44 is not
    // implemented, so the counter holds all ones on overflow.
    reg [5:0] ber_count_q;
    always @(posedge rx_clk) begin
        if (rx_rst || pcs_rst_rxq[1])
            ber_count_q <= 6'd0;
        else if (rd_pcs_stat_r)
            ber_count_q <= 6'd0;
        else if (phy_ber_bad_sh && ber_count_q != 6'h3F)
            ber_count_q <= ber_count_q + 6'd1;
    end

    // 3.43 test-pattern error counter: saturating 16-bit accumulate of
    // rx_error_count (pseudo-random block errors or PRBS31 bit errors),
    // clear-on-read or on rx_rst / PCS soft reset (not on test disable).
    reg [15:0] prbs_err_q;
    wire [16:0] prbs_err_sum = {1'b0, prbs_err_q} + {10'b0, phy_prbs31_err};
    always @(posedge rx_clk) begin
        if (rx_rst || pcs_rst_rxq[1])
            prbs_err_q <= 16'd0;
        else if (rd_tptn_r)
            prbs_err_q <= 16'd0;
        else if ((tp_rx_en_q[1] || prbs31_rx_en_q[1]) && |phy_prbs31_err)
            prbs_err_q <= prbs_err_sum[16] ? 16'hFFFF : prbs_err_sum[15:0];
    end

    // ================= status bundle rx_clk -> tx_clk =================
    // Two-flop per bit; levels are quasi-static, the counters are
    // diagnostic (a mid-increment sample reads fuzzy and re-converges).
    reg [38:0] stb1 = 39'd0, stb2 = 39'd0;
    wire [38:0] stb_rx = {
        phy_link_up, phy_block_lock, phy_high_ber, ber_count_q,    // 9
        rxl_stat_l, pcs_fault_l, blk_lock_l, hi_ber_l,             // 4
        tx_fault_l, rx_fault_l,                                    // 2
        blk_err_q, prbs_err_q                                      // 24
    };
    always @(posedge tx_clk) begin
        if (tx_rst) begin
            stb1 <= 39'd0;
            stb2 <= 39'd0;
        end else begin
            stb1 <= stb_rx;
            stb2 <= stb1;
        end
    end
    wire        s_link_up    = stb2[38];
    wire        s_block_lock = stb2[37];
    wire        s_high_ber   = stb2[36];
    wire [5:0]  s_ber_count  = stb2[35:30];
    wire        s_rxl_stat_l = stb2[29];
    wire        s_pcs_fault_l= stb2[28];
    wire        s_blk_lock_l = stb2[27];
    wire        s_hi_ber_l   = stb2[26];
    wire        s_tx_fault_l = stb2[25];
    wire        s_rx_fault_l = stb2[24];
    wire [7:0]  s_blk_err    = stb2[23:16];
    wire [15:0] s_prbs_err   = stb2[15:0];

    // ================= engine-owned row drive =================
    reg [47:0]      upd_r;
    reg [48*32-1:0] next_r;

    always @* begin
        upd_r  = 48'd0;
        next_r = {48*32{1'b0}};

        // r1.0 PMA control 1 / r1.1 PMA status 1
        upd_r[ROW_PMA_CTRL1] = 1'b1;
        next_r[ROW_PMA_CTRL1*32 +: 32] = {
            16'h0000 | {8'd0, (s_tx_fault_l | s_rx_fault_l), 4'd0,
                        pma_rxl_stat_l, 2'b10},             // r1.1
            pma_rst_r, 1'b0, 1'b1, 1'b0, low_pwr_r, 4'd0,
            1'b1, 4'd0, 1'b0, pma_lpbk_r                    // r1.0
        };
        // r1.2/r1.3 PMA device identifier (same constant as mgmt.vhd)
        upd_r[ROW_PMA_DEVID] = 1'b1;
        next_r[ROW_PMA_DEVID*32 +: 32] = {16'h0000, 16'h18EC};
        // r1.4 speed ability / r1.5 devices in package
        upd_r[ROW_PMA_SPDCAP] = 1'b1;
        next_r[ROW_PMA_SPDCAP*32 +: 32] = {16'h000A, 16'h0001};
        // r1.6 devices in package (high) / r1.7 type selection
        upd_r[ROW_PMA_CTRL2] = 1'b1;
        next_r[ROW_PMA_CTRL2*32 +: 32] = {16'h0006, 16'h0000};
        // r1.8 status 2 / r1.9 PMD transmit disable
        upd_r[ROW_PMA_TXDIS] = 1'b1;
        next_r[ROW_PMA_TXDIS*32 +: 32] = {
            {15'd0, tx_dis_r},                              // r1.9
            // r1.8: 15:14 device present "10", 1.8.13 transmit-fault
            // ability = 1 (pmd_tx_fault is a real input), 1.8.12
            // receive-fault ability = 1, then the 1.8.11/1.8.10 faults.
            4'b1011, s_tx_fault_l, s_rx_fault_l, 2'b01,
            3'b111, 4'd0, 1'b1                              // r1.8
        };
        // r1.10 receive signal detect / r1.11 extended ability
        upd_r[ROW_PMA_SIGDET] = 1'b1;
        next_r[ROW_PMA_SIGDET*32 +: 32] = {
            16'h0000,                                       // r1.11
            {15'd0, s_tx_pmd_sigdet}                        // r1.10
        };
        // r1.14/r1.15 package identifier: engine-owned read-only 0
        // (no package OUI assigned; mirrors mgmt.vhd)
        upd_r[ROW_PMA_PKGID] = 1'b1;
        next_r[ROW_PMA_PKGID*32 +: 32] = 32'h0000_0000;

        // r3.0 PCS control 1 / r3.1 PCS status 1
        upd_r[ROW_PCS_CTRL1] = 1'b1;
        next_r[ROW_PCS_CTRL1*32 +: 32] = {
            {8'd0, s_pcs_fault_l, 4'd0, s_rxl_stat_l, 2'b00}, // r3.1
            pcs_rst_r, pcs_lpbk_r, 1'b1, 6'd0, 1'b1, 6'd0    // r3.0
        };
        // r3.2/r3.3 PCS device identifier (same constant as mgmt.vhd)
        upd_r[ROW_PCS_DEVID] = 1'b1;
        next_r[ROW_PCS_DEVID*32 +: 32] = {16'h0000, 16'h18EC};
        // r3.4 speed ability / r3.5
        upd_r[ROW_PCS_SPDCAP] = 1'b1;
        next_r[ROW_PCS_SPDCAP*32 +: 32] = {16'h0000, 16'h0001};
        // r3.6 devices in package / r3.7 PCS type
        upd_r[ROW_PCS_PKG] = 1'b1;
        next_r[ROW_PCS_PKG*32 +: 32] = {16'h0000, 16'h0007};
        // r3.8 PCS status 2 / r3.9
        upd_r[ROW_PCS_STAT2] = 1'b1;
        next_r[ROW_PCS_STAT2*32 +: 32] = {
            16'h0000,                                       // r3.9
            4'b1000, 1'b0, s_pcs_fault_l, 9'd0, 1'b1          // r3.8
        };
        // r3.14/r3.15 package identifier: engine-owned read-only 0
        upd_r[ROW_PCS_PKGID] = 1'b1;
        next_r[ROW_PCS_PKGID*32 +: 32] = 32'h0000_0000;
        // r3.50/r3.51 multi-lane BASE-R block lock status: the
        // single-lane 10GBASE-R PCS does not implement the multi-lane
        // mechanism, so these rows return zero (45.2.3.23).
        upd_r[ROW_PCS_BLKLOCK] = 1'b1;
        next_r[ROW_PCS_BLKLOCK*32 +: 32] = 32'h0000_0000;
        // r3.52/r3.53 multi-lane BASE-R alignment status: same rule,
        // zero for a single-lane PCS (45.2.3.24).
        upd_r[ROW_PCS_ALIGN] = 1'b1;
        next_r[ROW_PCS_ALIGN*32 +: 32] = 32'h0000_0000;
        // r3.32 PCS status 1 / r3.33 PCS status 2
        upd_r[ROW_PCS_STAT] = 1'b1;
        next_r[ROW_PCS_STAT*32 +: 32] = {
            s_blk_lock_l, s_hi_ber_l, s_ber_count, s_blk_err, // r3.33
            3'b000, s_link_up, 8'd0, 1'b1, 1'b1,
            s_high_ber, s_block_lock                           // r3.32
        };
        // r3.34..r3.37 test-pattern seed A (3.37[15:10] RO 0)
        upd_r[ROW_PCS_SEEDA0] = 1'b1;
        next_r[ROW_PCS_SEEDA0*32 +: 32] = tp_seed_a_r[31:0];
        upd_r[ROW_PCS_SEEDA1] = 1'b1;
        next_r[ROW_PCS_SEEDA1*32 +: 32] = {6'd0, tp_seed_a_r[57:32]};
        // r3.38..r3.41 test-pattern seed B (3.41[15:10] RO 0)
        upd_r[ROW_PCS_SEEDB0] = 1'b1;
        next_r[ROW_PCS_SEEDB0*32 +: 32] = tp_seed_b_r[31:0];
        upd_r[ROW_PCS_SEEDB1] = 1'b1;
        next_r[ROW_PCS_SEEDB1*32 +: 32] = {6'd0, tp_seed_b_r[57:32]};
        // r3.42 test-pattern control / r3.43 error counter
        upd_r[ROW_PCS_TPTN] = 1'b1;
        next_r[ROW_PCS_TPTN*32 +: 32] = {
            s_prbs_err,                                     // r3.43
            9'd0, prbs9_tx_en_r, prbs31_rx_en_r,
            prbs31_tx_en_r, tp_tx_en_r, tp_rx_en_r,
            tp_sel_r, tp_data_sel_r                         // r3.42
        };
    end

    assign reg_upd  = upd_r;
    assign reg_next = next_r;

endmodule

`resetall
