/*
 * axil_regmap: AXI4-Lite register-file shell.
 *
 * AXI-Lite reads and writes THIS register file directly — this shell
 * owns the handshakes, the regmap DFF array, and structural write
 * legality; the business layer owns semantics through the update table
 * and reacts to snoop notifications.
 *
 * Register file (reg_q/reg_upd/reg_next): NREG word rows of DFF, all
 * rows flattened onto reg_q. The bus side is a single indexed
 * store/mux: a write to a row in REG_WEN_MASK stores wdata merged with
 * the strobes; a read returns the addressed row (out-of-region reads
 * return 0). The internal side is the update table (the engine-side port):
 * reg_upd[i] pulses a row write of reg_next[i] at the clock edge. Every
 * row has exactly one writer class — bus XOR internal — by construction
 * of the masks (the business layer must never pulse reg_upd on a
 * bus-writable row). Engine-owned rows (status registers, hardware counters
 * indices, mirrors, constants) are maintained exclusively through the
 * update table.
 *
 * Storage existence (REG_BIT_MASK, per bit, default all-ones): a zero
 * bit elaborates no flip-flop — the read returns 0 and a write to it is
 * absorbed. A fully-masked row therefore costs zero storage while
 * keeping its row index, and still raises snoops: the mask gates
 * storage only, never notification, so such a row remains usable as a
 * pure write-trigger or read-notification register. Row holes (never
 * driven by the engine, never bus-writable) are simply
 * fully-masked rows; there is no separate row-level mask.
 *
 * There is deliberately no snoop mask: storage cost scales with the
 * implemented bits (one flip-flop each — masking is elaboration-time
 * pruning, a pure win), while snoop hardware is a single shared decode
 * plus one handshake regardless of row count, so a mask there would
 * only add a lookup table on the notification path and remove nothing.
 * Storage and side effects are separate concerns.
 *
 * Row space: the address map is a table of NPAGES disjoint windows.
 * Page p covers byte addresses [PAGE_BASE[p], PAGE_BASE[p] +
 * 4*PAGE_ROWS[p]) and maps linearly onto rows [sum(PAGE_ROWS[0..p-1]),
 * sum(PAGE_ROWS[0..p])). The row offset inside a page is
 * addr[31:2] - PAGE_BASE[p][31:2], so windows need no alignment. An
 * address outside every page reads 0 and is never stored (its write is
 * still snooped). Pages must be listed in row order and must not
 * overlap.
 *
 * Structural legality (constant feature masks, no
 * per-register logic): this shell judges structure only, never business
 * semantics. A nonzero partial-strobe write to a row in REG_FULL_MASK
 * or to the FULL_WR region ((addr & FULL_WR_AMASK) == FULL_WR_AVAL,
 * e.g. a trigger-only page with no stored value to merge against) is
 * rejected with SLVERR before any snoop. Business-rule violations are
 * not checked: a driver programming an illegal value is a driver bug,
 * not a bus error.
 *
 * Snoops are pure notifications — no data comes back:
 *   Write (snoop_wr_*): AW/W captured independently in either order;
 *   the page-table walk, one-hot row decode, and permission lookups
 *   are all registered at the AW capture edge, so the transfer cycle
 *   only ANDs the stored one-hot into the per-row clock enables
 *   (decoded-WEN + broadcast data, no comparators after row_of). Once
 *   both are held and the write is structurally legal,
 *   snoop_wr_vld rises with the payload stable. The AXI response
 *   returns only after the notification has been pushed out
 *   (snoop_wr_vld && snoop_wr_rdy), so the business layer backpressures
 *   the bus by holding rdy low (e.g. push FIFO full). The DFF store (if
 *   any) lands at the transfer edge; B is always OKAY for a snooped
 *   write and remains stable until accepted.
 *   Read (snoop_rd_*): one read at a time. The snoop rises
 *   combinationally in the AR accept cycle (snoop_rd_addr is the AR
 *   address); R is asserted two cycles after the transfer. The data
 *   path is pipelined per page: at the transfer edge every page
 *   registers its in-page mux output and hit flag, and the next cycle
 *   a small NPAGES:1 select drives RDATA — the DFF array never feeds
 *   one flat NREG:1 mux, so read timing scales with the largest page,
 *   not with NREG. The DFF row is still sampled at the transfer edge,
 *   so a business update of the row in the same edge (pop-on-read head
 *   maintenance) is visible only to the NEXT read. RRESP is always
 *   OKAY; R remains stable until accepted.
 *
 * During rst_n the AW/W ready outputs are low and no snoop is raised;
 * the read path resets to arready high; storage bits reset per REG_ARST_MASK/VAL.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module axil_regmap #(
    parameter                       ADDR_WIDTH    = 64,
    parameter                       DATA_WIDTH    = 32,
    parameter                       STRB_WIDTH    = (DATA_WIDTH / 8),
    parameter                       NREG          = 192,
    // row space: NPAGES disjoint address windows, in row order; page p
    // covers [PAGE_BASE[p], PAGE_BASE[p] + 4*PAGE_ROWS[p]) and owns
    // rows [sum(PAGE_ROWS[0..p-1]), sum(PAGE_ROWS[0..p]))
    parameter                       NPAGES        = 1,
    parameter [      NPAGES*32-1:0] PAGE_BASE     = {NPAGES * 32{1'b0}},
    parameter [      NPAGES*32-1:0] PAGE_ROWS     = {NPAGES * 32{1'b0}},
    // constant feature masks:
    //   REG_BIT_MASK: per-bit storage existence (0 = no DFF, reads 0,
    //                 writes absorbed; snoops unaffected)
    //   REG_WEN_MASK: bus-writable rows (permission)
    //   REG_REN_MASK: bus-readable rows (permission): a masked row keeps
    //                 its storage (the engine may consume reg_q) but bus
    //                 reads return 0 — use for engine-internal mirrors
    //                 the host must not observe
    //   REG_FULL_MASK: rows requiring a full-strobe write
    //   FULL_WR_AMASK/FULL_WR_AVAL: full-strobe address region
    parameter [NREG*DATA_WIDTH-1:0] REG_BIT_MASK  = {NREG * DATA_WIDTH{1'b1}},
    // REG_ARST_MASK: per-bit asynchronous reset enable (only meaningful
    // for bits that exist per REG_BIT_MASK). 0 = no reset, the DFF starts
    // X and must be written before use. REG_ARST_VAL is the per-bit
    // asynchronous reset value (0 or 1).
    parameter [NREG*DATA_WIDTH-1:0] REG_ARST_MASK = {NREG * DATA_WIDTH{1'b1}},
    parameter [NREG*DATA_WIDTH-1:0] REG_ARST_VAL  = {NREG * DATA_WIDTH{1'b0}},
    parameter [           NREG-1:0] REG_WEN_MASK  = {NREG{1'b0}},
    parameter [           NREG-1:0] REG_REN_MASK  = {NREG{1'b1}},
    parameter [           NREG-1:0] REG_FULL_MASK = {NREG{1'b0}},
    parameter [               15:0] FULL_WR_AMASK = 16'h0000,
    parameter [               15:0] FULL_WR_AVAL  = 16'h0000,
    // FULL_WR_EXACT: when nonzero, writes inside the FULL_WR region to
    // any address other than this exact one are SLVERRed too
    parameter [               15:0] FULL_WR_EXACT = 16'h0000
) (
    input wire clk,
    input wire rst_n,

    // AXI-Lite slave (from pcie_us_axil_master)
    input  wire [ADDR_WIDTH-1:0] s_axil_awaddr,
    input  wire                  s_axil_awvalid,
    output wire                  s_axil_awready,
    input  wire [DATA_WIDTH-1:0] s_axil_wdata,
    input  wire [STRB_WIDTH-1:0] s_axil_wstrb,
    input  wire                  s_axil_wvalid,
    output wire                  s_axil_wready,
    output reg  [           1:0] s_axil_bresp,
    output reg                   s_axil_bvalid,
    input  wire                  s_axil_bready,
    input  wire [ADDR_WIDTH-1:0] s_axil_araddr,
    input  wire                  s_axil_arvalid,
    output reg                   s_axil_arready,
    output reg  [DATA_WIDTH-1:0] s_axil_rdata,
    output wire [           1:0] s_axil_rresp,
    output reg                   s_axil_rvalid,
    input  wire                  s_axil_rready,

    // register file rows out / internal update table in
    output wire [NREG*DATA_WIDTH-1:0] reg_q,
    input  wire [           NREG-1:0] reg_upd,
    input  wire [NREG*DATA_WIDTH-1:0] reg_next,

    // write side-effect snoop (pure notification; B returns after it)
    output wire                  snoop_wr_vld,
    input  wire                  snoop_wr_rdy,
    output wire [ADDR_WIDTH-1:0] snoop_wr_addr,
    output wire [DATA_WIDTH-1:0] snoop_wr_data,
    output wire [STRB_WIDTH-1:0] snoop_wr_strb,

    // read side-effect snoop (pure notification; R returns after it)
    output wire                  snoop_rd_vld,
    input  wire                  snoop_rd_rdy,
    output wire [ADDR_WIDTH-1:0] snoop_rd_addr,
    // decoded global row index for both snoops (valid while vld)
    output wire [          31:0] snoop_wr_row,
    output wire [          31:0] snoop_rd_row
);

localparam ROW_BITS = (NREG <= 1) ? 1 : $clog2(NREG);

assign s_axil_rresp = 2'b00;

// ---- regmap storage: per-bit DFF under REG_BIT_MASK, flattened onto
// rfile_w (masked bits tie to 0). Instantiated below the write path,
// which defines wr_store and the registered AW decode.
wire [NREG*DATA_WIDTH-1:0] rfile_w;
assign reg_q = rfile_w;

// row decode shared by both channels. Page windows are disjoint, so
// the page select is one-hot and order-free: per page there is exactly
// one 30-bit subtractor (off_p = waddr - wbase_p, where the unsigned
// off_p < PAGE_ROWS[p] test already implies waddr >= wbase_p), and the
// hitting row is waddr + K_p with K_p = PAGE_ROW_BASE[p] - wbase_p an
// elaboration constant. Total arithmetic per address: NPAGES parallel
// subtractors, one constant OR-select, one adder — never NPAGES serial
// arithmetic stages.

// per-page row base: prefix sum of PAGE_ROWS (constant function)
function integer page_row_base;
    input integer p;
    integer i;
    begin
        page_row_base = 0;
        for (i = 0; i < NPAGES; i = i + 1)
            if (i < p) page_row_base = page_row_base + PAGE_ROWS[32*i+:32];
    end
endfunction

// total rows covered by all pages (elaboration constant)
localparam integer TOTAL_PAGE_ROWS = page_row_base(NPAGES);

// waddr - wbase_p, zero-extended to 32 bits; wraps huge when
// waddr < wbase_p, so the unsigned < PAGE_ROWS test subsumes the
// lower-bound compare
function [31:0] page_off;
    input [ADDR_WIDTH-1:0] addr;
    input integer p;
    begin
        page_off = {2'b0, addr[31:2]} - {2'b0, PAGE_BASE[32*p+2+:30]};
    end
endfunction

function page_hit;
    input [ADDR_WIDTH-1:0] addr;
    input integer p;
    begin
        page_hit = (PAGE_ROWS[32*p+:32] != 0) && (page_off(addr, p) < PAGE_ROWS[32*p+:32]);
    end
endfunction

// row = waddr + K_p for the unique hitting page; K_p is a constant, so
// the per-page hardware is one subtractor (shared with page_hit) and
// constant OR-gating, followed by a single adder
function [ROW_BITS-1:0] row_of;
    input [ADDR_WIDTH-1:0] addr;
    integer        p;
    reg     [31:0] ksel;
    reg     [31:0] row;
    begin
        ksel = 32'd0;
        for (p = 0; p < NPAGES; p = p + 1)
            if (page_hit(addr, p)) ksel = ksel | (page_row_base(p) - {2'b0, PAGE_BASE[32*p+2+:30]});
        row    = {2'b0, addr[31:2]} + ksel;
        row_of = row[ROW_BITS-1:0];
    end
endfunction

// ---- write path ----
reg                  aw_pending = 0;
reg                  w_pending = 0;
reg [ADDR_WIDTH-1:0] awaddr_r = 0;
reg [DATA_WIDTH-1:0] wdata_r = 0;
reg [STRB_WIDTH-1:0] wstrb_r = 0;

assign s_axil_awready = rst_n && !aw_pending && !s_axil_bvalid;
assign s_axil_wready  = rst_n && !w_pending && !s_axil_bvalid;

// write decode, registered at the AW capture edge. Per page the
// in-page offset and hit are computed in parallel (page windows are
// disjoint); the one-hot WEN and the permission bits are decoded per
// page directly from the offset — the global row number feeds only the
// snoop output, never the enable path. The transfer cycle just gates
// the stored one-hot with the strobe lanes into the DFF clock enables.
wire [NREG-1:0] aw_row_oh_w;
wire [NPAGES-1:0] aw_wen_pv, aw_full_pv;
genvar wp;
generate
    for (wp = 0; wp < NPAGES; wp = wp + 1) begin : g_wrpage
        localparam integer PBASE = page_row_base(wp);
        localparam integer PROWS = PAGE_ROWS                        [32*wp+:32];
        localparam integer POFFW = (PROWS <= 1) ? 1 : $clog2(PROWS);
        if (PROWS > 0) begin : g_live
            wire [     31:0] p_off = page_off(s_axil_awaddr, wp);
            wire             p_hit = p_off < PROWS;
            wire [PROWS-1:0] p_wen_mask = REG_WEN_MASK[PBASE+:PROWS];
            wire [PROWS-1:0] p_full_mask = REG_FULL_MASK[PBASE+:PROWS];
            assign aw_row_oh_w[PBASE +: PROWS] =
                {{(PROWS-1){1'b0}}, p_hit} << p_off[POFFW-1:0];
            assign aw_wen_pv[wp] = p_hit && p_wen_mask[p_off[POFFW-1:0]];
            assign aw_full_pv[wp] = p_hit && p_full_mask[p_off[POFFW-1:0]];
        end else begin : g_dead
            assign aw_wen_pv[wp]  = 1'b0;
            assign aw_full_pv[wp] = 1'b0;
        end
    end
    if (TOTAL_PAGE_ROWS < NREG) begin : g_wrtail
        assign aw_row_oh_w[NREG-1 : TOTAL_PAGE_ROWS] = {(NREG - TOTAL_PAGE_ROWS) {1'b0}};
    end
endgenerate

wire [ROW_BITS-1:0] aw_row_w = row_of(s_axil_awaddr);

reg [ROW_BITS-1:0] aw_row_q = 0;
reg [NREG-1:0] aw_row_oh_q = 0;
reg aw_wen_q = 0;
reg aw_full_q = 0;

// structural full-write check (row mask + trigger-region check)
wire wr_row_full = aw_full_q;
wire wr_region_full = (FULL_WR_AMASK != 0) &&
    ((awaddr_r[15:0] & FULL_WR_AMASK) == FULL_WR_AVAL);
wire wr_exact_violation = (FULL_WR_EXACT != 16'h0000) &&
    wr_region_full && (|wstrb_r) &&
    (awaddr_r[15:0] != FULL_WR_EXACT);
wire wr_full_violation = wr_exact_violation ||
    ((|wstrb_r) && !(&wstrb_r) &&
    (wr_row_full || wr_region_full));

assign snoop_wr_addr = awaddr_r;
assign snoop_wr_data = wdata_r;
assign snoop_wr_strb = wstrb_r;
assign snoop_wr_row  = {{(32 - ROW_BITS) {1'b0}}, aw_row_q};
assign snoop_wr_vld  = aw_pending && w_pending && !s_axil_bvalid && !wr_full_violation;
wire wr_complete = aw_pending && w_pending && !s_axil_bvalid &&
    (wr_full_violation || snoop_wr_rdy);
wire wr_store = wr_complete && !wr_full_violation && aw_wen_q;

// ---- regmap DFF (port A: bus indexed store; port B: update table) ----
// bit b of row r exists iff REG_BIT_MASK[r*DATA_WIDTH+b]; a masked bit
// reads 0 and absorbs writes. Bus store merges per byte lane
// (wstrb_r[b/8]); the update table writes whole rows. The two writers
// never target the same row (bus XOR internal ownership). Each existing
// bit is one axil_regmap_dff cell; inside it the update port wins over
// the bus store, and ARST_EN picks the reset flavor.
genvar gi, bi;
generate
    for (gi = 0; gi < NREG; gi = gi + 1) begin : g_rows
        wire row_upd = reg_upd[gi];
        wire row_wr = wr_store && aw_row_oh_q[gi];
        for (bi = 0; bi < DATA_WIDTH; bi = bi + 1) begin : g_bits
            if (REG_BIT_MASK[gi*DATA_WIDTH+bi]) begin : g_dff
                axil_regmap_dff #(
                    .ARST_EN (REG_ARST_MASK[gi*DATA_WIDTH+bi]),
                    .ARST_VAL(REG_ARST_VAL[gi*DATA_WIDTH+bi])
                ) u_dff (
                    .clk     (clk),
                    .rst_n   (rst_n),
                    .upd_en  (row_upd),                     // engine row write
                    .upd_data(reg_next[gi*DATA_WIDTH+bi]),  // engine data
                    .wr_en   (row_wr && wstrb_r[bi/8]),     // bus + byte lane
                    .wr_data (wdata_r[bi]),                 // bus data
                    .q       (rfile_w[gi*DATA_WIDTH+bi])
                );
            end else begin : g_hole
                assign rfile_w[gi*DATA_WIDTH+bi] = 1'b0;
            end
        end
    end
endgenerate

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        awaddr_r      <= 0;
        wdata_r       <= 0;
        wstrb_r       <= 0;
        aw_pending    <= 0;
        w_pending     <= 0;
        s_axil_bresp  <= 0;
        s_axil_bvalid <= 0;
        aw_row_q      <= 0;
        aw_row_oh_q   <= 0;
        aw_wen_q      <= 0;
        aw_full_q     <= 0;
    end else begin
        if (s_axil_awready && s_axil_awvalid) begin
            awaddr_r    <= s_axil_awaddr;
            aw_pending  <= 1;
            aw_row_q    <= aw_row_w;
            aw_row_oh_q <= aw_row_oh_w;
            aw_wen_q    <= |aw_wen_pv;
            aw_full_q   <= |aw_full_pv;
        end
        if (s_axil_wready && s_axil_wvalid) begin
            wdata_r   <= s_axil_wdata;
            wstrb_r   <= s_axil_wstrb;
            w_pending <= 1;
        end
        if (wr_complete) begin
            s_axil_bvalid <= 1;
            s_axil_bresp  <= wr_full_violation ? 2'b10 : 2'b00;
            aw_pending    <= 0;
            w_pending     <= 0;
        end
        if (s_axil_bvalid && s_axil_bready) begin
            s_axil_bvalid <= 0;
        end
    end
end

// ---- read path ----
// The snoop rises in the AR accept cycle; a stalled transfer latches
// the address and pends. The data path is two stages: at the transfer
// edge each page registers its in-page mux output and hit flag, and
// the following cycle an NPAGES:1 select plus the read-permission
// gate drives RDATA. The flat NREG:1 mux never exists.
reg  [ADDR_WIDTH-1:0] araddr_r = 0;
reg                   snoop_rd_pending = 0;

wire                  ar_fire = s_axil_arready && s_axil_arvalid;
assign snoop_rd_addr = snoop_rd_pending ? araddr_r : s_axil_araddr;
assign snoop_rd_vld  = snoop_rd_pending || ar_fire;
wire                snoop_rd_fire = snoop_rd_vld && snoop_rd_rdy;
wire [ROW_BITS-1:0] rd_row = row_of(snoop_rd_addr);
assign snoop_rd_row = {{(32 - ROW_BITS) {1'b0}}, rd_row};

// read stage 0 (transfer edge): per-page in-page mux + hit flag; the
// read-permission bit is looked up per page from the same offset, so
// the global row number never feeds the data path
wire [NPAGES*DATA_WIDTH-1:0] rd_page_data;
wire [           NPAGES-1:0] rd_page_hit;
wire [           NPAGES-1:0] rd_ren_pv;
genvar gp;
generate
    for (gp = 0; gp < NPAGES; gp = gp + 1) begin : g_rdpage
        localparam integer PBASE = page_row_base(gp);
        localparam integer PROWS = PAGE_ROWS                        [32*gp+:32];
        localparam integer POFFW = (PROWS <= 1) ? 1 : $clog2(PROWS);
        if (PROWS > 0) begin : g_live
            // off wraps huge below the window, so the unsigned < PROWS
            // test subsumes the lower-bound compare
            wire [     31:0] p_off = page_off(snoop_rd_addr, gp);
            wire [PROWS-1:0] p_ren_mask = REG_REN_MASK[PBASE+:PROWS];
            assign rd_page_hit[gp] = p_off < PROWS;
            assign rd_ren_pv[gp]   = rd_page_hit[gp] && p_ren_mask[p_off[POFFW-1:0]];
            // p_off aliases beyond PROWS, but the mux output is consumed
            // only when the hit flag (which bounds p_off) was registered
            reg     [DATA_WIDTH-1:0] p_data;
            integer                  k;
            always @* begin
                p_data = {DATA_WIDTH{1'b0}};
                for (k = 0; k < PROWS; k = k + 1)
                    if (p_off[POFFW-1:0] == k[POFFW-1:0])
                    p_data = rfile_w[(PBASE+k)*DATA_WIDTH+:DATA_WIDTH];
            end
            assign rd_page_data[gp*DATA_WIDTH+:DATA_WIDTH] = p_data;
        end else begin : g_dead
            assign rd_page_hit[gp]                         = 1'b0;
            assign rd_ren_pv[gp]                           = 1'b0;
            assign rd_page_data[gp*DATA_WIDTH+:DATA_WIDTH] = {DATA_WIDTH{1'b0}};
        end
    end
endgenerate

reg [NPAGES*DATA_WIDTH-1:0] rd_page_data_q = 0;
reg [           NPAGES-1:0] rd_page_hit_q = 0;
reg                         rd_ren_q = 0;
reg                         rd_pipe_vld = 0;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        rd_pipe_vld <= 0;
    end else begin
        rd_pipe_vld <= snoop_rd_fire;
        if (snoop_rd_fire) begin
            rd_page_data_q <= rd_page_data;
            rd_page_hit_q  <= rd_page_hit;
            rd_ren_q       <= |rd_ren_pv;
        end
    end
end

// read stage 1: page select + read-permission gate
integer                  sp;
reg     [DATA_WIDTH-1:0] rd_sel;
always @* begin
    rd_sel = {DATA_WIDTH{1'b0}};
    for (sp = 0; sp < NPAGES; sp = sp + 1)
        if (rd_page_hit_q[sp]) rd_sel = rd_page_data_q[sp*DATA_WIDTH+:DATA_WIDTH];
end

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        araddr_r         <= 0;
        snoop_rd_pending <= 0;
        s_axil_arready   <= 1;
        s_axil_rvalid    <= 0;
        s_axil_rdata     <= 0;
    end else begin
        if (ar_fire) begin
            s_axil_arready <= 0;
            if (!snoop_rd_fire) begin
                araddr_r         <= s_axil_araddr;
                snoop_rd_pending <= 1;
            end
        end
        if (snoop_rd_fire) begin
            snoop_rd_pending <= 0;
        end
        if (rd_pipe_vld) begin
            s_axil_rvalid <= 1;
            s_axil_rdata  <= rd_ren_q ? rd_sel : {DATA_WIDTH{1'b0}};
        end
        if (s_axil_rvalid && s_axil_rready) begin
            s_axil_rvalid  <= 0;
            s_axil_arready <= 1;
        end
    end
end

endmodule

// Single-bit regmap storage cell. Update-table write wins over the bus
// store, which wins over hold. ARST_EN selects the asynchronous-reset
// flavor; without it the bit deliberately starts X (no reset branch), as
// REG_ARST_MASK documents.
module axil_regmap_dff #(
    parameter ARST_EN  = 1'b0,
    parameter ARST_VAL = 1'b0
) (
    input  wire clk,
    input  wire rst_n,
    input  wire upd_en,    // internal update table: whole-row write strobe
    input  wire upd_data,  // internal update table: reg_next bit
    input  wire wr_en,     // bus store: row select AND byte-lane strobe
    input  wire wr_data,   // bus store: wdata bit
    output reg  q
);
// Two writers, one owner per row: upd (engine) has priority over wr
// (bus), which has priority over hold.
generate
    if (ARST_EN) begin : g_arst
        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) q <= ARST_VAL;
            else if (upd_en)  // update table wins
                q <= upd_data;
            else if (wr_en)  // else bus store
                q <= wr_data;
        end
    end else begin : g_sync
        always @(posedge clk) begin
            if (upd_en)  // update table wins
                q <= upd_data;
            else if (wr_en)  // else bus store
                q <= wr_data;
        end
    end
endgenerate
endmodule

`resetall
