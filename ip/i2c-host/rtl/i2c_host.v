/*
 * i2c_host: single-clk I2C single-master byte-stream engine. The
 * only asynchronous path is the external rst_n, which only guarantees
 * the pad-safe power-up state; all engine reset is ENABLE=0 (sync).
 * The binding contract is docs/design-freeze.md (DRAFT v0.4); only a
 * structural summary lives here.
 *
 * Three layers, one clock domain:
 *   1. i2c_host_phy — wire engine. Executes commands START, WRITE,
 *      READ, SR, STOP, BUS_CLEAR. All timing counts from *observed*
 *      (synchronized + spike-filtered) SCL edges; clock stretching
 *      pauses the high-phase wait, bounded by TIMEOUT. SDA changes at
 *      observed SCL fall + div_lo/2. START/SR end in P_HOLD (SCL low),
 *      the byte command follows as a separate command.
 *   2. Entry sequencer (in i2c_host) — interprets the TX FIFO entry
 *      stream {DATA, READ, RESTART, STOP} as the instruction stream:
 *      STOP-commit batches (FIFO-full is the streaming escape), ACK/
 *      NACK lookahead, legality checks, abort flush of the current
 *      batch only, halt-on-error, bookkeeping counters.
 *   3. Citizen register rows (axil-regmap suffix convention): views
 *      ctrl_q/div_q/timeout_q/irq_enable_q; owned rows
 *      status/progress/irq_status/rx_fifo; snoop write on TX_FIFO
 *      (push) and CTRL (trigger bits); snoop read on RX_FIFO (pop).
 *
 * The FIFOs are inlined so the asset stays a self-contained static
 * library (same model as i2c-device).
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

// ---------------------------------------------------------------------

/* verilator lint_off DECLFILENAME */
module i2c_host_fifo #(
    parameter DEPTH = 16,
    parameter WIDTH = 11
) (
    input wire clk,
    input wire rst_sync, // synchronous clear, active-high

    input  wire             wr_en,
    input  wire [WIDTH-1:0] wr_data,
    output wire             full,

    input  wire             rd_en,
    output wire [WIDTH-1:0] rd_data,  // first-word fall-through (head)
    output wire             empty,
    output wire [      8:0] count,    // occupancy 0..DEPTH

    input wire flush  // synchronous clear (alias rst_sync)
);
// Shift-register (flip-flop) FIFO: a thermometer-coded valid chain with
// the head at stage 0, ported from the stream-sync-fifo shift backend.
// No pointer, no data-path count compare, no read mux; a pop shifts the
// occupied stages one step toward the head. Only the valid chain and the
// occupancy counter are cleared; data stages are don't-care until their
// valid bit sets. This module adds the `count` and synchronous `flush`
// that the citizen needs (the stream asset exposes neither).
localparam integer LAST = DEPTH - 1;

reg [WIDTH-1:0] stage_q[0:DEPTH];  // index DEPTH is an unused pad
reg [DEPTH-1:0] valid_q;
reg [8:0] count_q;

// valid_q padded on both ends so a stage reads its neighbours without
// out-of-range selects: vpad[0]=1, vpad[gi+1]=valid_q[gi], vpad[DEPTH+1]=0.
wire [DEPTH+1:0] vpad = {1'b0, valid_q, 1'b1};

wire clear = rst_sync || flush;
// The valid chain is thermometer-coded: head at 0, tail at the last set
// stage. Full/empty therefore come from two valid bits, not a count
// comparator. count_q is a status output only and is not in the stage
// clock-enable path.
wire full_w = valid_q[DEPTH-1];
wire empty_w = !valid_q[0];
wire wr_fire = wr_en && !full_w && !clear;
wire rd_fire = rd_en && !empty_w && !clear;

assign full    = full_w;
assign empty   = empty_w;
assign count   = count_q;
assign rd_data = stage_q[0];

always @(posedge clk) begin
    if (clear) count_q <= 9'd0;
    else if (wr_fire && !rd_fire) count_q <= count_q + 9'd1;
    else if (rd_fire && !wr_fire) count_q <= count_q - 9'd1;
end

genvar gi;
generate
    for (gi = 0; gi < DEPTH; gi = gi + 1) begin : g_stage
        // First empty stage (push without pop), or the last occupied
        // stage (push with pop: the pop frees it, so the new word loads
        // in place); otherwise a pop shifts the next stage down.
        wire prev_v = vpad[gi];  // 1 at the head boundary
        wire next_v = vpad[gi+2];  // 0 at the tail boundary
        wire load_in = wr_fire && ((!rd_fire && !valid_q[gi] && prev_v) ||
            ( rd_fire &&  valid_q[gi] && !next_v));
        wire do_shift = rd_fire && !load_in;

        always @(posedge clk) begin
            if (clear) valid_q[gi] <= 1'b0;
            else if (load_in) valid_q[gi] <= 1'b1;
            else if (do_shift) valid_q[gi] <= next_v;
        end

        always @(posedge clk) begin
            if (load_in) stage_q[gi] <= wr_data;
            else if (do_shift && gi < LAST) stage_q[gi] <= stage_q[gi+1];
        end
    end
endgenerate
endmodule

// ---------------------------------------------------------------------

// i2c_host_phy: wire engine, one command at a time.
//
// Commands: START, WRITE, READ, STOP, SR (repeated START), BUS_CLEAR.
// START/SR finish in P_HOLD with SCL low; the byte command is issued
// separately. WRITE/READ shift eight data bits plus one ACK slot and
// also finish in P_HOLD. STOP ends after tBUF. BUS_CLEAR pulses SCL up
// to nine times while SDA is free, then attempts STOP.
//
// All delays count from observed (synchronized + spike-filtered) SCL
// edges; a slave stretching SCL low pauses the high-phase wait. SDA
// changes at the observed SCL fall + DIV_LO/2. rst_n only reaches the
// power-up pad-safe state; ENABLE=0 (soft_rst) is the synchronous
// engine reset, so no clk-domain datapath register gets an async reset.
module i2c_host_phy #(
    parameter SPIKE_FILTER = 32,  // input glitch filter depth, clk
    parameter DEBUG        = 0
) (
    input wire clk,
    input wire rst_n,    // async active-low; pad-safe set
    input wire soft_rst, // synchronous reset (ENABLE=0)

    input wire [15:0] div_lo,  // effective, >= 4
    input wire [15:0] div_hi,  // effective, >= 4
    input wire [31:0] timeout, // stretch timeout, clk; 0 = off

    input  wire [2:0] cmd,        // CMD_*
    input  wire [7:0] cmd_wdata,
    input  wire       cmd_rack,   // READ: 1 = ACK after the byte
    input  wire       cmd_vld,
    output wire       cmd_rdy,

    output reg       done,
    output reg       ack,    // WRITE: sampled ACK (1 = ACK)
    output reg [7:0] rdata,
    output reg       err_to, // stretch timeout pulse

    output wire scl_o,
    output wire scl_oe,
    input  wire scl_i,
    output wire sda_o,
    output wire sda_oe,
    input  wire sda_i,

    output wire scl_lv,  // filtered levels
    output wire sda_lv
);
localparam CMD_START = 3'd0;
localparam CMD_WRITE = 3'd1;
localparam CMD_READ = 3'd2;
localparam CMD_STOP = 3'd3;
localparam CMD_SR = 3'd4;
localparam CMD_BUSCLEAR = 3'd5;

localparam FILT = (SPIKE_FILTER < 2) ? 2 : SPIKE_FILTER;

localparam P_IDLE = 4'd0;  // bus free, lines released
localparam P_ST1 = 4'd1;  // START: SDA low, count tHD;STA
localparam P_ST2 = 4'd2;  // START/Sr: SCL low, wait observed fall
localparam P_LO2 = 4'd3;  // bit: low, first half (post observed fall)
localparam P_LO3 = 4'd4;  // bit: low, second half (SDA applied)
localparam P_HI_W = 4'd5;  // bit: SCL released, wait observed rise (stretch)
localparam P_HI = 4'd6;  // bit: high phase, sample at end
localparam P_SR1 = 4'd7;  // Sr: release SDA, low period
localparam P_SR2 = 4'd8;  // Sr: release SCL, wait rise + tSU;STA
localparam P_SR3 = 4'd9;  // Sr: SDA low, tHD;STA
localparam P_SP1 = 4'd10;  // STOP: SDA low, low period
localparam P_SP2 = 4'd11;  // STOP: release SCL, wait rise + tSU;STO
localparam P_SP3 = 4'd12;  // STOP: release SDA, then tBUF
localparam P_BUF = 4'd13;  // tBUF after STOP
localparam P_HOLD = 4'd14;  // mid-transaction hold, SCL low
localparam P_BC = 4'd15;  // bus clear: SCL toggling

// ------------------------------------------------------------------
// Input conditioning: 2FF synchronizer + spike filter
// ------------------------------------------------------------------
reg [ 1:0] scl_sync_q;
reg [ 1:0] sda_sync_q;
reg        scl_f_q;
reg        sda_f_q;
reg [15:0] scl_fcnt_q;
reg [15:0] sda_fcnt_q;

assign scl_lv = scl_f_q;
assign sda_lv = sda_f_q;

always @(posedge clk) begin
    if (soft_rst) begin
        scl_sync_q <= 2'b11;
        sda_sync_q <= 2'b11;
        scl_f_q    <= 1'b1;
        sda_f_q    <= 1'b1;
        scl_fcnt_q <= 16'd0;
        sda_fcnt_q <= 16'd0;
    end else begin
        scl_sync_q <= {scl_sync_q[0], scl_i};
        sda_sync_q <= {sda_sync_q[0], sda_i};
        if (scl_sync_q[1] != scl_f_q) begin
            if (scl_fcnt_q >= FILT[15:0] - 16'd1) begin
                scl_f_q    <= scl_sync_q[1];
                scl_fcnt_q <= 16'd0;
            end else begin
                scl_fcnt_q <= scl_fcnt_q + 16'd1;
            end
        end else begin
            scl_fcnt_q <= 16'd0;
        end
        if (sda_sync_q[1] != sda_f_q) begin
            if (sda_fcnt_q >= FILT[15:0] - 16'd1) begin
                sda_f_q    <= sda_sync_q[1];
                sda_fcnt_q <= 16'd0;
            end else begin
                sda_fcnt_q <= sda_fcnt_q + 16'd1;
            end
        end else begin
            sda_fcnt_q <= 16'd0;
        end
    end
end

// ------------------------------------------------------------------
// Wire-engine registers
// ------------------------------------------------------------------
reg  [ 3:0] state_q;
reg  [ 3:0] state_d;
reg  [15:0] tmr_q;
reg  [ 3:0] bit_cnt_q;  // 0..7 data bits, 8 = ACK slot
reg  [ 7:0] wsh_q;  // write shifter
reg  [ 7:0] rsh_q;  // read shifter
reg         rack_q;
reg  [ 2:0] cmd_q;
reg  [31:0] to_cnt_q;
reg  [ 3:0] bc_cnt_q;
reg         scl_oe_q;
reg         sda_oe_q;

// rst_n only gates the clk-domain datapath so a low reset freezes it
// even if ENABLE were left at 1; it does not asynchronously clear it.
wire        phy_run = rst_n && !soft_rst;

wire [15:0] lo_half = {1'b0, div_lo[15:1]};

assign scl_o   = 1'b0;
assign sda_o   = 1'b0;
assign scl_oe  = scl_oe_q;
assign sda_oe  = sda_oe_q;
assign cmd_rdy = (state_q == P_IDLE) || (state_q == P_HOLD);

wire bc_wait_high = (state_q == P_BC) && !scl_oe_q;
wire waiting_high = (state_q == P_HI_W) || (state_q == P_SR2) ||
    (state_q == P_SP2) || bc_wait_high;
wire to_fire = waiting_high && !scl_f_q && (timeout != 32'd0) && (to_cnt_q >= timeout);
wire tmr0 = (tmr_q == 16'd0);

// ------------------------------------------------------------------
// Phase strobes: one decode of state, timer and observed edges
// ------------------------------------------------------------------
wire idle_cmd = (state_q == P_IDLE) && cmd_vld;
wire start_req = idle_cmd && (cmd == CMD_START);
wire busclear_req = idle_cmd && (cmd == CMD_BUSCLEAR);
wire st1_end = (state_q == P_ST1) && tmr0;
wire st2_end = (state_q == P_ST2) && !scl_f_q;
wire lo2_end = (state_q == P_LO2) && tmr0;
wire lo3_end = (state_q == P_LO3) && tmr0;
wire hiw_go = (state_q == P_HI_W) && scl_f_q;
wire hi_end = (state_q == P_HI) && tmr0;
wire sr1_end = (state_q == P_SR1) && tmr0;
wire sr2_go = (state_q == P_SR2) && scl_f_q;
wire sr3_end = (state_q == P_SR3) && tmr0;
wire sp1_end = (state_q == P_SP1) && tmr0;
wire sp2_go = (state_q == P_SP2) && scl_f_q;
wire sp3_end = (state_q == P_SP3) && tmr0;
wire hold_cmd = (state_q == P_HOLD) && cmd_vld;
wire hold_wr = hold_cmd && ((cmd == CMD_WRITE) || (cmd == CMD_READ));
wire hold_sr = hold_cmd && (cmd == CMD_SR);
wire hold_stop = hold_cmd && (cmd == CMD_STOP);
wire bc_low_end = (state_q == P_BC) && scl_oe_q && tmr0;
wire bc_high_end = (state_q == P_BC) && !scl_oe_q && scl_f_q && tmr0;
wire bc_stop = bc_high_end && (sda_f_q || (bc_cnt_q == 4'd9));
// The timer counts in a timed phase. It holds while parked (IDLE/HOLD),
// while waiting for an observed edge (ST2/HI_W), and in SR2/SP2/BC until
// SCL is observed high (or, for BC, until the low phase is driven).
wire tmr_hold = (state_q == P_IDLE) || (state_q == P_ST2) ||
    (state_q == P_HI_W) || (state_q == P_HOLD) ||
    ((state_q == P_SR2) && !scl_f_q) || ((state_q == P_SP2) && !scl_f_q) ||
    (bc_wait_high && !scl_f_q);
wire tmr_dec = !tmr0 && !tmr_hold;

// ------------------------------------------------------------------
// FSM next state
// ------------------------------------------------------------------
always @* begin
    state_d = state_q;
    if (to_fire) state_d = P_IDLE;
    else
        case (state_q)
    P_IDLE:
    if (start_req) state_d = P_ST1;
    else if (busclear_req) state_d = P_BC;
    P_ST1: if (st1_end) state_d = P_ST2;
    P_ST2: if (st2_end) state_d = P_HOLD;
    P_LO2: if (lo2_end) state_d = P_LO3;
    P_LO3: if (lo3_end) state_d = P_HI_W;
    P_HI_W: if (hiw_go) state_d = P_HI;
    P_HI: if (hi_end) state_d = (bit_cnt_q == 4'd8) ? P_HOLD : P_LO2;
    P_SR1: if (sr1_end) state_d = P_SR2;
    P_SR2: if (sr2_go && tmr0) state_d = P_SR3;
    P_SR3: if (sr3_end) state_d = P_ST2;
    P_SP1: if (sp1_end) state_d = P_SP2;
    P_SP2: if (sp2_go && tmr0) state_d = P_SP3;
    P_SP3: if (sp3_end) state_d = P_BUF;
    P_BUF: if (tmr0) state_d = P_IDLE;
    P_HOLD:
    if (hold_wr) state_d = P_LO2;
    else if (hold_sr) state_d = P_SR1;
    else if (hold_stop) state_d = P_SP1;
    P_BC: if (bc_stop) state_d = P_SP1;
    default: state_d = P_IDLE;
    endcase
end

// ------------------------------------------------------------------
// FSM state register
// ------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) state_q <= P_IDLE;
    else if (soft_rst) state_q <= P_IDLE;
    else state_q <= state_d;
end

// ------------------------------------------------------------------
// Stretch timeout, half-period timer and bus-clear counter
// ------------------------------------------------------------------
always @(posedge clk) begin
    if (phy_run) begin
        if (to_fire || !waiting_high) to_cnt_q <= 32'd0;
        else if (!scl_f_q && (timeout != 32'd0) && (to_cnt_q < timeout))
            to_cnt_q <= to_cnt_q + 32'd1;
    end
end

// Half-period timer reload value: four mutually exclusive phase groups.
wire tmr_load_hi = start_req || hiw_go || (sr2_go && tmr0) || sp1_end || bc_low_end;
wire tmr_load_lo = busclear_req || sr1_end || (sp2_go && tmr0) || sp3_end ||
    hold_sr || hold_stop || bc_high_end;
wire tmr_load_lo_tail = lo2_end;  // second half of the low period
wire tmr_load_lo_half = (hi_end && bit_cnt_q != 4'd8) || hold_wr;
wire tmr_load = tmr_load_hi || tmr_load_lo || tmr_load_lo_tail || tmr_load_lo_half;

reg [15:0] tmr_load_val;
always @* begin
    if (tmr_load_hi) tmr_load_val = div_hi;
    else if (tmr_load_lo) tmr_load_val = div_lo;
    else if (tmr_load_lo_tail) tmr_load_val = div_lo - lo_half;
    else if (tmr_load_lo_half) tmr_load_val = lo_half;
    else tmr_load_val = 16'd0;
end

always @(posedge clk) begin
    if (phy_run && !to_fire) begin
        if (tmr_load) tmr_q <= tmr_load_val;
        else if (tmr_dec) tmr_q <= tmr_q - 16'd1;
    end
end

// Bus-clear stall counter
always @(posedge clk) begin
    if (phy_run && !to_fire) begin
        if (busclear_req) bc_cnt_q <= 4'd0;
        else if (bc_high_end && !(sda_f_q || (bc_cnt_q == 4'd9))) bc_cnt_q <= bc_cnt_q + 4'd1;
    end
end

// Command latch, write shifter and bit counter
always @(posedge clk) begin
    if (phy_run && !to_fire) begin
        if (lo2_end && cmd_q == CMD_WRITE && bit_cnt_q != 4'd8) wsh_q <= {wsh_q[6:0], 1'b0};
        if (hold_wr) begin
            cmd_q     <= cmd;
            rack_q    <= cmd_rack;
            wsh_q     <= cmd_wdata;
            bit_cnt_q <= 4'd0;
        end else
        if (hi_end && bit_cnt_q != 4'd8) bit_cnt_q <= bit_cnt_q + 4'd1;
    end
end

// Read sampler, ACK capture and byte-complete data
always @(posedge clk) begin
    if (phy_run && !to_fire) begin
        if (hi_end) begin
            if (cmd_q == CMD_READ && bit_cnt_q < 4'd8) rsh_q <= {rsh_q[6:0], sda_f_q};
            if (cmd_q == CMD_WRITE && bit_cnt_q == 4'd8) ack <= ~sda_f_q;
            if (bit_cnt_q == 4'd8) rdata <= rsh_q;
            if (bit_cnt_q == 4'd8 && DEBUG)
                $display("%0t i2c_host: byte done cmd=%0d rdata=%02x", $time, cmd_q, rsh_q);
        end
    end
end

// ------------------------------------------------------------------
// Pad enables
// ------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) scl_oe_q <= 1'b0;
    else if (soft_rst || to_fire) scl_oe_q <= 1'b0;
    else begin
        if (state_q == P_IDLE || lo3_end || sr1_end || sp1_end || bc_low_end) scl_oe_q <= 1'b0;
        if (busclear_req || st1_end || hi_end || sr3_end || bc_high_end) scl_oe_q <= 1'b1;
    end
end

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) sda_oe_q <= 1'b0;
    else if (soft_rst || to_fire) sda_oe_q <= 1'b0;
    else begin
        if (state_q == P_IDLE || (sp2_go && tmr0) || hold_sr) sda_oe_q <= 1'b0;
        if (start_req || (sr2_go && tmr0) || hold_stop || (bc_high_end && bc_stop))
            sda_oe_q <= 1'b1;
        if (lo2_end)
            sda_oe_q <= (cmd_q == CMD_WRITE)
            ? ((bit_cnt_q == 4'd8) ? 1'b0 : ~wsh_q[7])
            : ((bit_cnt_q == 4'd8) ? rack_q : 1'b0);
    end
end

// ------------------------------------------------------------------
// Completion and timeout pulses
// ------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        done   <= 1'b0;
        err_to <= 1'b0;
    end else
    if (soft_rst) begin
        done   <= 1'b0;
        err_to <= 1'b0;
    end else begin
        done   <= 1'b0;
        err_to <= 1'b0;
        if (to_fire) err_to <= 1'b1;
        else begin
            if (st2_end) done <= 1'b1;
            if (hi_end && bit_cnt_q == 4'd8) done <= 1'b1;
            if (sp3_end) done <= 1'b1;
        end
        if (DEBUG) begin
            if (to_fire) $display("%0t i2c_host: stretch timeout", $time);
            if (start_req) $display("%0t i2c_host: START", $time);
            if (sp3_end) $display("%0t i2c_host: STOP", $time);
        end
    end
end

endmodule

// ---------------------------------------------------------------------

/* verilator lint_on DECLFILENAME */
module i2c_host #(
    parameter        FIFO_DEPTH           = 16,
    parameter        SPIKE_FILTER         = 32,
    parameter [15:0] DIV_LO_DEF           = 16'd5000,
    parameter [15:0] DIV_HI_DEF           = 16'd4000,
    parameter        TX_FULL_BACKPRESSURE = 0,
    parameter        DEBUG                = 0,
    // local row indices for snoop decode
    parameter [31:0] CTRL_ROW             = 32'd0,
    parameter [31:0] IRQ_STATUS_ROW       = 32'd5,
    parameter [31:0] TX_FIFO_ROW          = 32'd7,
    parameter [31:0] RX_FIFO_ROW          = 32'd8
) (
    input wire clk,
    input wire rst_n,

    // register views (bus-owned rows)
    /* verilator lint_off UNUSEDSIGNAL */
    input wire [31:0] ctrl_q,       // only [0] ENABLE is used here; the
                                    // trigger bits are snooped, not stored
    /* verilator lint_on UNUSEDSIGNAL */
    input wire [31:0] div_q,
    input wire [31:0] timeout_q,
    input wire [31:0] irq_enable_q,

    // owned rows (full next state; _d == _q while _upd low)
    input  wire [31:0] status_q,
    output wire [31:0] status_d,
    output wire        status_upd,
    input  wire [31:0] progress_q,
    output wire [31:0] progress_d,
    output wire        progress_upd,
    input  wire [31:0] irq_status_q,
    output wire [31:0] irq_status_d,
    output wire        irq_status_upd,
    input  wire [31:0] rx_fifo_q,
    output wire [31:0] rx_fifo_d,
    output wire        rx_fifo_upd,

    // shell snoops
    input  wire        snoop_wr_vld,
    output wire        snoop_wr_rdy,
    input  wire [31:0] snoop_wr_data,
    input  wire [ 3:0] snoop_wr_strb,
    input  wire [31:0] snoop_wr_row,
    input  wire        snoop_rd_vld,
    output wire        snoop_rd_rdy,
    input  wire [31:0] snoop_rd_row,

    output wire irq,

    // I2C bus (open drain, drive low only)
    output wire scl_o,
    output wire scl_oe,
    input  wire scl_i,
    output wire sda_o,
    output wire sda_oe,
    input  wire sda_i
);
localparam CMD_START = 3'd0;
localparam CMD_WRITE = 3'd1;
localparam CMD_READ  = 3'd2;
localparam CMD_STOP  = 3'd3;
localparam CMD_SR    = 3'd4;

// ------------------------------------------------------------------
// Clock, reset and divider
// ------------------------------------------------------------------
wire        enable = ctrl_q[0];
// Two reset layers:
//   - rst_n: asynchronous, only for the power-up-safe state (the pad
//     output enables, and the shell drives ENABLE to 0).
//   - ENABLE=0: the software reset, synchronous, MMIO-driven. The
//     driver writes DIV/TIMEOUT/IRQ_ENABLE first, then ENABLE=1.
wire        reset = !enable;
wire [15:0] div_lo_raw = (div_q[15:0] == 16'd0) ? DIV_LO_DEF : div_q[15:0];
wire [15:0] div_hi_raw = (div_q[31:16] == 16'd0) ? DIV_HI_DEF : div_q[31:16];
wire [15:0] div_lo = (div_lo_raw < 16'd4) ? 16'd4 : div_lo_raw;
wire [15:0] div_hi = (div_hi_raw < 16'd4) ? 16'd4 : div_hi_raw;

// ------------------------------------------------------------------
// Sequencer state encoding and registers
// ------------------------------------------------------------------
localparam Q_IDLE = 3'd0;
localparam Q_STRT = 3'd1;
localparam Q_SR   = 3'd2;
localparam Q_DISP = 3'd3;
localparam Q_BYTE = 3'd4;
localparam Q_STOP = 3'd5;
localparam Q_BCLR = 3'd6;

reg  [ 2:0] qstate_q;
reg  [ 2:0] qstate_d;
reg  [10:0] cur_q;
reg  [10:0] nxt_q;
reg         nxt_valid_q;
reg         first_q;
reg         prev_read_q;
reg         dropping_q;
reg  [ 7:0] tx_done_q;
reg  [ 7:0] rx_done_q;
reg  [ 7:0] err_entry_q;
reg  [ 7:0] done_batches_q;
reg  [ 7:0] pending_batches_q;
reg         busy_q;
reg         bus_clear_req_q;

// event pulses for the IRQ_STATUS row
reg         ev_done_q;
reg         ev_nack_q;
reg         ev_cmd_q;
reg         ev_to_q;
reg         ev_stuck_q;
reg         ev_txfull_q;

// ------------------------------------------------------------------
// PHY command and FIFO control
// ------------------------------------------------------------------
reg  [ 2:0] phy_cmd_q;
reg  [ 7:0] phy_wdata_q;
reg         phy_rack_q;
reg         phy_vld_q;
wire        phy_rdy;
wire        phy_done;
wire        phy_ack;
wire [ 7:0] phy_rdata;
wire        phy_err_to;
wire        scl_lv;
wire        sda_lv;

reg         tx_flush_q;
reg         rx_flush_q;
reg         tx_pop;
reg         rx_push_q;
reg  [ 7:0] rx_push_data_q;
wire        tx_push;
wire [10:0] tx_push_data;
wire        rx_pop;

wire        tx_full;
wire        tx_empty;
wire [10:0] tx_front;
wire        rx_full;
wire        rx_empty;
wire [ 7:0] rx_front;
/* verilator lint_off UNUSEDSIGNAL */
wire [ 8:0] tx_level;  // [8] only set when DEPTH=256
wire [ 8:0] rx_level;  // [8] only set when DEPTH=256
/* verilator lint_on UNUSEDSIGNAL */

// ------------------------------------------------------------------
// Snoop row decode and FIFO handshake
// ------------------------------------------------------------------
wire        wr_tx = snoop_wr_vld && (snoop_wr_row == TX_FIFO_ROW);
wire        wr_ctrl = snoop_wr_vld && snoop_wr_rdy && (snoop_wr_row == CTRL_ROW);
wire        wr_irq = snoop_wr_vld && snoop_wr_rdy && (snoop_wr_row == IRQ_STATUS_ROW);

// During an aborted batch the remainder can be partly upstream
// (streaming) and partly resident. If a STOP is already in the FIFO,
// stall the producer and let the core drain to it; if not, accept and
// discard input until the STOP arrives. Gating rdy on !dropping alone
// deadlocks the empty-FIFO case: the core needs the upstream STOP but
// cannot accept it.
wire        tx_discard_input = dropping_q && (pending_batches_q == 8'd0);

// Liveness rule for the snoop interface: rdy may backpressure only for
// conditions with a guaranteed drain path (FIFO full with the engine
// running). Blocking a TX push while reset would deadlock the single
// outstanding-write regmap: the CTRL write that clears reset can never
// complete behind the stalled push, so the whole window (and any
// upstream bridge, e.g. PCIe completion) wedges. Accept and discard
// instead; the writer observes non-execution via STATUS.
assign snoop_wr_rdy = (!rst_n) ? 1'b0 :
    (wr_tx && reset) ? 1'b1 :
    (TX_FULL_BACKPRESSURE != 0 && wr_tx)
    ? (dropping_q ? tx_discard_input : !tx_full)
    : 1'b1;
assign snoop_rd_rdy = 1'b1;

// combinational push: the FIFO samples push_data on the same edge
// the snoop write data is still valid
assign tx_push = wr_tx && snoop_wr_rdy && !reset && !dropping_q && !tx_full;
assign tx_push_data = snoop_wr_data[10:0];

// pop consumes exactly the entry the reader saw: the read-visible
// word is the registered row, so pop only when its VALID bit was
// set; a VALID=0 read pops nothing and the reader retries
assign rx_pop = snoop_rd_vld && (snoop_rd_row == RX_FIFO_ROW) && rx_fifo_q[8] && !rx_empty;

// ------------------------------------------------------------------
// FIFOs
// ------------------------------------------------------------------
i2c_host_fifo #(
    .DEPTH(FIFO_DEPTH),
    .WIDTH(11)
) tx_fifo (
    .clk     (clk),
    .rst_sync(reset),
    .wr_en   (tx_push),
    .wr_data (tx_push_data),
    .full    (tx_full),
    .rd_en   (tx_pop),
    .rd_data (tx_front),
    .empty   (tx_empty),
    .count   (tx_level),
    .flush   (tx_flush_q)
);

i2c_host_fifo #(
    .DEPTH(FIFO_DEPTH),
    .WIDTH(8)
) rx_fifo (
    .clk     (clk),
    .rst_sync(reset),
    .wr_en   (rx_push_q),
    .wr_data (rx_push_data_q),
    .full    (rx_full),
    .rd_en   (rx_pop),
    .rd_data (rx_front),
    .empty   (rx_empty),
    .count   (rx_level),
    .flush   (rx_flush_q)
);

// ------------------------------------------------------------------
// PHY
// ------------------------------------------------------------------
i2c_host_phy #(
    .SPIKE_FILTER(SPIKE_FILTER),
    .DEBUG       (DEBUG)
) phy (
    .clk      (clk),
    .rst_n    (rst_n),
    .soft_rst (reset),
    .div_lo   (div_lo),
    .div_hi   (div_hi),
    .timeout  (timeout_q),
    .cmd      (phy_cmd_q),
    .cmd_wdata(phy_wdata_q),
    .cmd_rack (phy_rack_q),
    .cmd_vld  (phy_vld_q),
    .cmd_rdy  (phy_rdy),
    .done     (phy_done),
    .ack      (phy_ack),
    .rdata    (phy_rdata),
    .err_to   (phy_err_to),
    .scl_o    (scl_o),
    .scl_oe   (scl_oe),
    .scl_i    (scl_i),
    .sda_o    (sda_o),
    .sda_oe   (sda_oe),
    .sda_i    (sda_i),
    .scl_lv   (scl_lv),
    .sda_lv   (sda_lv)
);

// ------------------------------------------------------------------
// Entry decode and batch flow
// ------------------------------------------------------------------
wire cur_stop = cur_q[10];
wire cur_restart = cur_q[9];
wire cur_read = cur_q[8];

wire halted = |(irq_status_q[4:1]);
wire err_abort = phy_err_to && busy_q;

// Count only completed FIFO handshakes: tx_push/tx_pop are registered
// requests that can stay high one cycle past a drain, when tx_front is
// already stale. pop_stop in particular must not read tx_front while the
// FIFO is empty, or a stale STOP bit underflows PENDING_BATCHES.
wire tx_push_fire = tx_push && !tx_full && !tx_flush_q;
wire tx_pop_fire = tx_pop && !tx_empty;
wire push_stop = tx_push_fire && tx_push_data[10];
wire pop_stop = tx_pop_fire && tx_front[10];

// ------------------------------------------------------------------
// Sequencer action strobes
// ------------------------------------------------------------------
wire q_idle = (qstate_q == Q_IDLE);
wire q_disp = (qstate_q == Q_DISP);
wire q_byte = (qstate_q == Q_BYTE);
wire q_stop = (qstate_q == Q_STOP);
wire q_bclr = (qstate_q == Q_BCLR);

wire qidle_enable = q_idle && !err_abort && !bus_clear_req_q && !dropping_q &&
    enable && !halted &&
    ((pending_batches_q != 8'd0) || tx_full);
wire do_busclear = q_idle && !err_abort && bus_clear_req_q && phy_rdy;
wire do_drop = q_idle && !err_abort && !bus_clear_req_q && dropping_q && !tx_empty;
wire do_stuck = qidle_enable && !(scl_lv && sda_lv);
wire do_illegal = qidle_enable && (scl_lv && sda_lv) && tx_front[8];
wire do_launch = qidle_enable && (scl_lv && sda_lv) && !tx_front[8];

wire disp_illegal = q_disp && !err_abort && prev_read_q && !cur_read && !cur_restart;
wire disp_rxfull = q_disp && !err_abort && !disp_illegal && cur_read && rx_full;
wire disp_ready = q_disp && !err_abort && !disp_illegal && !disp_rxfull;
wire disp_prefetch = disp_ready && !cur_stop && !nxt_valid_q;
wire disp_restart = disp_ready && !disp_prefetch && cur_restart && !first_q;
wire disp_issue = disp_ready && !disp_prefetch && !(cur_restart && !first_q);

wire issue_start = (qstate_q == Q_STRT) && !err_abort && !phy_done && phy_rdy;
wire sr_done = (qstate_q == Q_SR) && !err_abort && phy_done;
wire issue_sr = (qstate_q == Q_SR) && !err_abort && !phy_done && phy_rdy;

wire byte_done = q_byte && !err_abort && phy_done;
wire byte_nack = byte_done && !cur_read && !phy_ack;
wire byte_ok = byte_done && (cur_read || phy_ack);
wire issue_byte = q_byte && !err_abort && !phy_done && phy_rdy;

wire stop_done = q_stop && !err_abort && phy_done;
wire issue_stop = q_stop && !err_abort && !phy_done && phy_rdy;
wire bclr_done = q_bclr && (phy_done || phy_err_to);

// ------------------------------------------------------------------
// Sequencer next state
// ------------------------------------------------------------------
always @* begin
    qstate_d = qstate_q;
    if (err_abort) qstate_d = Q_IDLE;
    else
        case (qstate_q)
    Q_IDLE:
    if (do_busclear) qstate_d = Q_BCLR;
    else if (do_launch) qstate_d = Q_STRT;
    Q_STRT: if (phy_done) qstate_d = Q_DISP;
    Q_SR: if (phy_done) qstate_d = Q_BYTE;
    Q_DISP:
    if (disp_illegal) qstate_d = Q_STOP;
    else if (disp_restart) qstate_d = Q_SR;
    else if (disp_issue) qstate_d = Q_BYTE;
    Q_BYTE: if (byte_done) qstate_d = (byte_nack || cur_stop) ? Q_STOP : Q_DISP;
    Q_STOP: if (stop_done) qstate_d = Q_IDLE;
    Q_BCLR: if (bclr_done) qstate_d = Q_IDLE;
    default: qstate_d = Q_IDLE;
    endcase
end

// ------------------------------------------------------------------
// Sequencer state register
// ------------------------------------------------------------------
always @(posedge clk) begin
    if (reset) qstate_q <= Q_IDLE;
    else qstate_q <= qstate_d;
end

// ------------------------------------------------------------------
// Flow control: current/lookahead entries, batching and abort drain
// ------------------------------------------------------------------
// Abort drain: a batch that cannot finish is dropped through its STOP.
// One priority chain per register keeps the mux and the flop count visible.
wire drop_current = (err_abort || disp_illegal || byte_nack) && !cur_stop;
wire drop_stop_seen = (wr_tx && dropping_q && snoop_wr_rdy && tx_push_data[10]) ||
    (wr_ctrl && snoop_wr_data[1] && !busy_q) ||
    (do_drop && tx_front[10]);

always @(posedge clk) begin
    if (reset) dropping_q <= 1'b0;
    else if (drop_current) dropping_q <= nxt_valid_q ? !nxt_q[10] : 1'b1;
    else if (do_illegal) dropping_q <= !tx_front[10];
    else if (drop_stop_seen) dropping_q <= 1'b0;
end

// Entry pipeline: one mux per register, all clocked together.
always @(posedge clk) begin
    if (reset) begin
        cur_q       <= 11'd0;
        nxt_q       <= 11'd0;
        nxt_valid_q <= 1'b0;
        first_q     <= 1'b0;
        prev_read_q <= 1'b0;
    end else begin
        if (do_launch) cur_q <= tx_front;
        else if (byte_ok && !cur_stop) cur_q <= nxt_q;

        if (disp_prefetch && !tx_empty) nxt_q <= tx_front;

        if (drop_current) nxt_valid_q <= 1'b0;
        else if (do_launch) nxt_valid_q <= 1'b0;
        else if (disp_prefetch && !tx_empty) nxt_valid_q <= 1'b1;
        else if (byte_ok && !cur_stop) nxt_valid_q <= 1'b0;

        if (do_launch) first_q <= 1'b1;
        else if (byte_ok) first_q <= 1'b0;

        if (do_launch) prev_read_q <= 1'b0;
        else if (byte_ok) prev_read_q <= cur_read;

        if (do_launch && DEBUG) $display("%0t i2c_host: batch start", $time);
    end
end

always @(posedge clk) begin
    if (reset) busy_q <= 1'b0;
    else if (err_abort || stop_done) busy_q <= 1'b0;
    else if (do_launch) busy_q <= 1'b1;
end

// ------------------------------------------------------------------
// Counters
// ------------------------------------------------------------------
always @(posedge clk) begin
    if (reset) pending_batches_q <= 8'd0;
    else begin
        if (push_stop && !pop_stop) pending_batches_q <= pending_batches_q + 8'd1;
        else if (pop_stop && !push_stop) pending_batches_q <= pending_batches_q - 8'd1;
        if (wr_ctrl && snoop_wr_data[1] && !busy_q) pending_batches_q <= 8'd0;
    end
end

always @(posedge clk) begin
    if (reset) begin
        tx_done_q   <= 8'd0;
        rx_done_q   <= 8'd0;
        err_entry_q <= 8'd0;
    end else
    if (!err_abort) begin
        if (do_illegal) err_entry_q <= 8'd0;
        if (do_launch) begin
            tx_done_q <= 8'd0;
            rx_done_q <= 8'd0;
        end
        if (disp_illegal) err_entry_q <= tx_done_q;
        if (byte_nack) err_entry_q <= tx_done_q;
        if (byte_ok) begin
            if (cur_read) rx_done_q <= rx_done_q + 8'd1;
            tx_done_q <= tx_done_q + 8'd1;
        end
    end
end

always @(posedge clk) begin
    if (reset) done_batches_q <= 8'd0;
    else if (!err_abort && stop_done) done_batches_q <= done_batches_q + 8'd1;
end

// ------------------------------------------------------------------
// PHY command issue, FIFO pops/pushes and flush requests
// ------------------------------------------------------------------
// Byte command payload: loaded on the same events that issue a byte.
wire       issue_byte_load = sr_done || disp_issue;
wire [2:0] byte_cmd = cur_read ? CMD_READ : CMD_WRITE;
wire [7:0] byte_wdata = cur_q[7:0];
wire       byte_rack = cur_read && !(cur_stop || (nxt_valid_q && (!nxt_q[8] || nxt_q[9])));

// PHY command opcode: one priority mux, one register.
always @(posedge clk) begin
    if (reset) phy_cmd_q <= 3'd0;
    else if (do_busclear) phy_cmd_q <= 3'd5;  // CMD_BUSCLEAR
    else if (do_launch) phy_cmd_q <= CMD_START;
    else if (sr_done) phy_cmd_q <= byte_cmd;
    else if (disp_illegal) phy_cmd_q <= CMD_STOP;
    else if (disp_restart) phy_cmd_q <= CMD_SR;
    else if (disp_issue) begin
        phy_cmd_q <= byte_cmd;
        if (DEBUG)
            $display(
            "%0t i2c_host: entry %0d %s %02x",
            $time,
            tx_done_q,
            cur_read ? "read" : "write",
            cur_q[7:0]
        );
    end else
    if (byte_nack) phy_cmd_q <= CMD_STOP;
    else if (byte_ok && cur_stop) phy_cmd_q <= CMD_STOP;
end

// Byte payload registers: update together with a byte command load.
always @(posedge clk) begin
    if (reset) begin
        phy_wdata_q <= 8'd0;
        phy_rack_q  <= 1'b0;
    end else
    if (issue_byte_load) begin
        phy_wdata_q <= byte_wdata;
        phy_rack_q  <= byte_rack;
    end
end

// PHY valid pulse.
always @(posedge clk) begin
    if (reset) phy_vld_q <= 1'b0;
    else begin
        phy_vld_q <= 1'b0;
        if (do_busclear || issue_start || issue_sr || issue_byte || issue_stop)
            phy_vld_q <= 1'b1;
    end
end

// TX FIFO pop pulse.
always @(posedge clk) begin
    if (reset) tx_pop <= 1'b0;
    else begin
        tx_pop <= 1'b0;
        if (do_drop || do_illegal || do_launch || (disp_prefetch && !tx_empty)) tx_pop <= 1'b1;
    end
end

// RX FIFO push: a completed read byte returns from the PHY.
always @(posedge clk) begin
    if (reset) begin
        rx_push_q      <= 1'b0;
        rx_push_data_q <= 8'd0;
    end else begin
        rx_push_q <= 1'b0;
        if (byte_ok && cur_read) begin
            rx_push_q      <= 1'b1;
            rx_push_data_q <= phy_rdata;
        end
    end
end

// FIFO flush pulses from a control write.
always @(posedge clk) begin
    if (reset) begin
        tx_flush_q <= 1'b0;
        rx_flush_q <= 1'b0;
    end else begin
        tx_flush_q <= 1'b0;
        rx_flush_q <= 1'b0;
        if (wr_ctrl) begin
            if (snoop_wr_data[1] && !busy_q) tx_flush_q <= 1'b1;
            if (snoop_wr_data[2] && !busy_q) rx_flush_q <= 1'b1;
        end
    end
end

// Pending bus-clear request: set by a control write, consumed by the issue.
always @(posedge clk) begin
    if (reset) bus_clear_req_q <= 1'b0;
    else begin
        if (wr_ctrl && snoop_wr_data[3] && !busy_q) bus_clear_req_q <= 1'b1;
        if (do_busclear) bus_clear_req_q <= 1'b0;
    end
end

// ------------------------------------------------------------------
// Event pulses for the IRQ_STATUS row
// ------------------------------------------------------------------
// Timeout event.
always @(posedge clk) begin
    if (reset) ev_to_q <= 1'b0;
    else ev_to_q <= err_abort;
end

// Error events.
always @(posedge clk) begin
    if (reset) begin
        ev_stuck_q <= 1'b0;
        ev_cmd_q   <= 1'b0;
        ev_nack_q  <= 1'b0;
    end else begin
        ev_stuck_q <= 1'b0;
        ev_cmd_q   <= 1'b0;
        ev_nack_q  <= 1'b0;
        if (!err_abort) begin
            if (do_stuck) ev_stuck_q <= 1'b1;
            if (do_illegal || disp_illegal) ev_cmd_q <= 1'b1;
            if (byte_nack) begin
                ev_nack_q <= 1'b1;
                if (DEBUG) $display("%0t i2c_host: NACK entry %0d", $time, tx_done_q);
            end
        end
    end
end

// Completion and TX-FIFO-overflow events (ERR_TX_FULL is non-halting).
always @(posedge clk) begin
    if (reset) begin
        ev_done_q   <= 1'b0;
        ev_txfull_q <= 1'b0;
    end else begin
        ev_done_q   <= 1'b0;
        ev_txfull_q <= 1'b0;
        if (wr_tx && !dropping_q && tx_full && snoop_wr_rdy) ev_txfull_q <= 1'b1;
        if (!err_abort && stop_done) begin
            ev_done_q <= 1'b1;
            if (DEBUG) $display("%0t i2c_host: batch done", $time);
        end
    end
end

// ------------------------------------------------------------------
// Owned rows
// ------------------------------------------------------------------
assign status_d = {
    done_batches_q,  // [31:24]
    rx_level[7:0],  // [23:16]
    tx_level[7:0],  // [15:8]
    sda_lv,  // [7]
    scl_lv,  // [6]
    irq_status_q[4],  // [5] ERR_STUCK mirror
    irq_status_q[3],  // [4] ERR_STRETCH_TO mirror
    irq_status_q[2],  // [3] ERR_CMD mirror
    irq_status_q[1],  // [2] ERR_NACK mirror
    halted,  // [1]
    busy_q  // [0]
};
assign status_upd = (status_d != status_q);

assign progress_d = {
    pending_batches_q,  // [31:24]
    err_entry_q,  // [23:16]
    rx_done_q,  // [15:8]
    tx_done_q  // [7:0]
};
assign progress_upd = (progress_d != progress_q);

assign rx_fifo_d = reset ? 32'd0 : {8'd0, rx_level[7:0],  // [23:16] RX_LEVEL
    7'd0, !rx_empty,  // [8] VALID
    rx_empty ? 8'd0 : rx_front  // [7:0], 0 when VALID=0
};
assign rx_fifo_upd = reset || (rx_fifo_d != rx_fifo_q);

// ------------------------------------------------------------------
// IRQ row: set events | W1C
// ------------------------------------------------------------------
wire [31:0] w1c_mask = {
    (snoop_wr_strb[3] ? snoop_wr_data[31:24] : 8'd0),
    (snoop_wr_strb[2] ? snoop_wr_data[23:16] : 8'd0),
    (snoop_wr_strb[1] ? snoop_wr_data[15:8] : 8'd0),
    (snoop_wr_strb[0] ? snoop_wr_data[7:0] : 8'd0)
};
wire [31:0] set_bits = {
    26'd0, ev_txfull_q, ev_stuck_q, ev_to_q, ev_cmd_q, ev_nack_q, ev_done_q
};
assign irq_status_d = reset ? 32'd0 : (irq_status_q & ~(wr_irq ? w1c_mask : 32'd0)) | set_bits;
assign irq_status_upd = reset || wr_irq || (set_bits != 32'd0);

assign irq = rst_n && !reset && |(irq_status_q & irq_enable_q);

endmodule

`default_nettype wire
