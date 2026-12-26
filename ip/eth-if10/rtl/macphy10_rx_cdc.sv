// macphy10_rx_cdc: dual-clock FIFO that moves the MAC RX AXI-Stream
// (recovered rx_clk domain) into the local tx_clk domain so the
// macphy10_top user interface is single-clock, matching macphy40_top.
//
// The MAC RX stream cannot be backpressured (there is no tready) and the
// reader drains every cycle, so every interframe gap empties the FIFO.
// The depth only has to absorb the read-pointer synchronizer latency and
// the reference-clock ppm difference; it does not need to hold a frame.
// Gray-coded pointers and two-flop synchronizers form a standard
// asynchronous FIFO. If the FIFO is ever full, the incoming beat is
// dropped (unreachable with frame gaps), matching the RX no-backpressure
// drop contract; stored beats are never overwritten.
//
// Reset: fully synchronous 4-phase barrier across wr_clk and rd_clk
// (no asynchronous reset/preset paths, so rd_empty and all pointer
// flip-flops are 100% synchronous to their own clock). Either side's
// reset initiates the barrier:
//   1. S_PARK: both sides stop advancing and hold their Gray pointers
//      frozen (no multi-bit jump while the far side is active) and force
//      rd_empty=1 / wr_do=0.
//   2. S_ZERO: once both sides observe the far side parked, both clear
//      their binary/Gray pointers and synchronizers to 0 and hold until
//      local reset deasserts and the far side has also reached S_ZERO.
//   3. S_REL -> S_DONE -> S_RUN: both sides release cleanly from 0.
// The state encoding places park in bit [0] and zero in bit [1] so the
// cross-domain handshake wires come directly from flip-flops with no
// combinational glitching.
`default_nettype none

module macphy10_rx_cdc #(
    parameter integer DATA_WIDTH = 74,
    parameter integer ADDR_WIDTH = 4     // 2**ADDR_WIDTH entries
) (
    input  wire                  wr_clk,
    input  wire                  wr_rst,
    input  wire                  wr_en,
    input  wire [DATA_WIDTH-1:0] wr_data,

    input  wire                  rd_clk,
    input  wire                  rd_rst,
    input  wire                  rd_en,
    output wire [DATA_WIDTH-1:0] rd_data,
    output wire                  rd_empty,
    output wire                  rd_rst_active
);

localparam integer DEPTH = (1 << ADDR_WIDTH);

// Output-encoded reset-barrier states:
//   bit [0] = park (1 in S_PARK, S_ZERO; single-bit transitions only)
//   bit [1] = zero (1 in S_ZERO, S_REL;  single-bit transitions only)
localparam [2:0]
    S_RUN  = 3'b000,
    S_PARK = 3'b001,
    S_ZERO = 3'b011,
    S_REL  = 3'b010,
    S_DONE = 3'b100;

reg [2:0] wr_st = S_RUN;
reg [2:0] rd_st = S_RUN;
reg [2:0] wr_st_nxt, rd_st_nxt;

wire wr_park = wr_st[0];
wire wr_zero = wr_st[1];
wire rd_park = rd_st[0];
wire rd_zero = rd_st[1];

// ---- reset-barrier 2FF synchronizers ----
reg [1:0] rd_park_sync = 2'b00;
reg [1:0] rd_zero_sync = 2'b00;
always @(posedge wr_clk) begin
    rd_park_sync <= {rd_park_sync[0], rd_park};
    rd_zero_sync <= {rd_zero_sync[0], rd_zero};
end
wire rd_park_s2 = rd_park_sync[1];
wire rd_zero_s2 = rd_zero_sync[1];

reg [1:0] wr_park_sync = 2'b00;
reg [1:0] wr_zero_sync = 2'b00;
always @(posedge rd_clk) begin
    wr_park_sync <= {wr_park_sync[0], wr_park};
    wr_zero_sync <= {wr_zero_sync[0], wr_zero};
end
wire wr_park_s2 = wr_park_sync[1];
wire wr_zero_s2 = wr_zero_sync[1];

// ---- reset-barrier FSMs (symmetric wr_clk / rd_clk) ----
always @* begin
    wr_st_nxt = wr_st;
    case (wr_st)
        S_RUN:  if (wr_rst || rd_park_s2)  wr_st_nxt = S_PARK;
        S_PARK: if (rd_park_s2)            wr_st_nxt = S_ZERO;
        S_ZERO: if (!wr_rst && rd_zero_s2) wr_st_nxt = S_REL;
        S_REL:  if (!rd_park_s2)           wr_st_nxt = S_DONE;
        S_DONE: if (!rd_zero_s2)           wr_st_nxt = S_RUN;
        default:                           wr_st_nxt = S_PARK;
    endcase
end

always @(posedge wr_clk) begin
    wr_st <= wr_st_nxt;
end

always @* begin
    rd_st_nxt = rd_st;
    case (rd_st)
        S_RUN:  if (rd_rst || wr_park_s2)  rd_st_nxt = S_PARK;
        S_PARK: if (wr_park_s2)            rd_st_nxt = S_ZERO;
        S_ZERO: if (!rd_rst && wr_zero_s2) rd_st_nxt = S_REL;
        S_REL:  if (!wr_park_s2)           rd_st_nxt = S_DONE;
        S_DONE: if (!wr_zero_s2)           rd_st_nxt = S_RUN;
        default:                           rd_st_nxt = S_PARK;
    endcase
end

always @(posedge rd_clk) begin
    rd_st <= rd_st_nxt;
end

wire wr_clear = (wr_st_nxt == S_ZERO) || (wr_st == S_ZERO) ||
                (wr_st == S_REL) || (wr_st == S_DONE);
wire rd_clear = (rd_st_nxt == S_ZERO) || (rd_st == S_ZERO) ||
                (rd_st == S_REL) || (rd_st == S_DONE);
wire wr_ready = (wr_st == S_RUN) && !wr_rst && !rd_park_s2;
wire rd_ready = (rd_st == S_RUN) && !rd_rst && !wr_park_s2;

// ---- storage and Gray pointers ----
reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

reg  [ADDR_WIDTH:0] wr_bin = {(ADDR_WIDTH+1){1'b0}};
reg  [ADDR_WIDTH:0] wr_gray = {(ADDR_WIDTH+1){1'b0}};
reg  [ADDR_WIDTH:0] rd_bin = {(ADDR_WIDTH+1){1'b0}};
reg  [ADDR_WIDTH:0] rd_gray = {(ADDR_WIDTH+1){1'b0}};
reg  [ADDR_WIDTH:0] wr_bin_nxt, wr_gray_nxt;
reg  [ADDR_WIDTH:0] rd_bin_nxt, rd_gray_nxt;
reg  [ADDR_WIDTH:0] rd_gray_s1 = {(ADDR_WIDTH+1){1'b0}};
reg  [ADDR_WIDTH:0] rd_gray_s2 = {(ADDR_WIDTH+1){1'b0}};
reg  [ADDR_WIDTH:0] wr_gray_s1 = {(ADDR_WIDTH+1){1'b0}};
reg  [ADDR_WIDTH:0] wr_gray_s2 = {(ADDR_WIDTH+1){1'b0}};
reg                 wr_full_q = 1'b0;

wire rd_ptr_empty = (rd_gray == wr_gray_s2);
wire wr_do = wr_en && !wr_full_q && wr_ready;
wire rd_do = rd_en && !rd_ptr_empty && rd_ready;
wire wr_full_val = (wr_gray_nxt ==
    {~rd_gray_s2[ADDR_WIDTH:ADDR_WIDTH-1], rd_gray_s2[ADDR_WIDTH-2:0]});

assign rd_empty      = !rd_ready || rd_ptr_empty;
assign rd_rst_active = !rd_ready;
assign rd_data       = mem[rd_bin[ADDR_WIDTH-1:0]];

always @* begin
    wr_bin_nxt  = wr_bin  + {{ADDR_WIDTH{1'b0}}, wr_do};
    wr_gray_nxt = (wr_bin_nxt >> 1) ^ wr_bin_nxt;
    rd_bin_nxt  = rd_bin  + {{ADDR_WIDTH{1'b0}}, rd_do};
    rd_gray_nxt = (rd_bin_nxt >> 1) ^ rd_bin_nxt;
end

// write pointer + full flag
always @(posedge wr_clk) begin
    if (wr_clear) begin
        wr_bin    <= {(ADDR_WIDTH+1){1'b0}};
        wr_gray   <= {(ADDR_WIDTH+1){1'b0}};
        wr_full_q <= 1'b0;
    end else begin
        wr_bin    <= wr_bin_nxt;
        wr_gray   <= wr_gray_nxt;
        wr_full_q <= wr_full_val;
    end
end

// read pointer synchronized into wr_clk
always @(posedge wr_clk) begin
    if (wr_clear) begin
        rd_gray_s1 <= {(ADDR_WIDTH+1){1'b0}};
        rd_gray_s2 <= {(ADDR_WIDTH+1){1'b0}};
    end else begin
        rd_gray_s1 <= rd_gray;
        rd_gray_s2 <= rd_gray_s1;
    end
end

always @(posedge wr_clk) begin
    if (wr_do)
        mem[wr_bin[ADDR_WIDTH-1:0]] <= wr_data;
end

// read pointer
always @(posedge rd_clk) begin
    if (rd_clear) begin
        rd_bin  <= {(ADDR_WIDTH+1){1'b0}};
        rd_gray <= {(ADDR_WIDTH+1){1'b0}};
    end else begin
        rd_bin  <= rd_bin_nxt;
        rd_gray <= rd_gray_nxt;
    end
end

// write pointer synchronized into rd_clk
always @(posedge rd_clk) begin
    if (rd_clear) begin
        wr_gray_s1 <= {(ADDR_WIDTH+1){1'b0}};
        wr_gray_s2 <= {(ADDR_WIDTH+1){1'b0}};
    end else begin
        wr_gray_s1 <= wr_gray;
        wr_gray_s2 <= wr_gray_s1;
    end
end

endmodule

`resetall
