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
// Reset: either side's reset holds BOTH sides in reset. Each side's
// reset reaches the other domain through a synchronizer that asserts
// asynchronously and releases after two local clock edges, so the far
// side is already in reset before the pointer jump to zero (a non-Gray,
// multi-bit change) can reach its pointer synchronizer. While the read
// side is in reset, rd_empty is forced high, so wr_rst/rd_rst skew in
// either order never presents a stale or torn beat. After both resets
// release, both pointers restart from zero together.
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
    output wire                  rd_empty
);

localparam integer DEPTH = (1 << ADDR_WIDTH);

// ---- reset cross-coupling (async assert, two-edge sync release) ----
reg [1:0] rd_rst_in_wr;  // rd_rst seen in wr_clk
reg [1:0] wr_rst_in_rd;  // wr_rst seen in rd_clk
always @(posedge wr_clk or posedge rd_rst) begin
    if (rd_rst) rd_rst_in_wr <= 2'b11;
    else        rd_rst_in_wr <= {rd_rst_in_wr[0], 1'b0};
end
always @(posedge rd_clk or posedge wr_rst) begin
    if (wr_rst) wr_rst_in_rd <= 2'b11;
    else        wr_rst_in_rd <= {wr_rst_in_rd[0], 1'b0};
end
wire wr_rst_i = wr_rst || rd_rst_in_wr[1];
wire rd_rst_i = rd_rst || wr_rst_in_rd[1];

reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

reg  [ADDR_WIDTH:0] wr_bin, wr_gray;
reg  [ADDR_WIDTH:0] rd_bin, rd_gray;
reg  [ADDR_WIDTH:0] wr_bin_nxt, wr_gray_nxt;
reg  [ADDR_WIDTH:0] rd_bin_nxt, rd_gray_nxt;
reg  [ADDR_WIDTH:0] rd_gray_s1, rd_gray_s2;
reg  [ADDR_WIDTH:0] wr_gray_s1, wr_gray_s2;
reg                 wr_full_q;

wire rd_ptr_empty = (rd_gray == wr_gray_s2);
wire wr_do = wr_en && !wr_full_q    && !wr_rst_i;
wire rd_do = rd_en && !rd_ptr_empty && !rd_rst_i;
wire wr_full_val = (wr_gray_nxt ==
    {~rd_gray_s2[ADDR_WIDTH:ADDR_WIDTH-1], rd_gray_s2[ADDR_WIDTH-2:0]});

assign rd_empty = rd_rst_i || rd_ptr_empty;
assign rd_data  = mem[rd_bin[ADDR_WIDTH-1:0]];

always @* begin
    wr_bin_nxt  = wr_bin  + {{ADDR_WIDTH{1'b0}}, wr_do};
    wr_gray_nxt = (wr_bin_nxt >> 1) ^ wr_bin_nxt;
    rd_bin_nxt  = rd_bin  + {{ADDR_WIDTH{1'b0}}, rd_do};
    rd_gray_nxt = (rd_bin_nxt >> 1) ^ rd_bin_nxt;
end

// write pointer + full flag
always @(posedge wr_clk) begin
    if (wr_rst_i) begin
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
    if (wr_rst_i) begin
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
    if (rd_rst_i) begin
        rd_bin  <= {(ADDR_WIDTH+1){1'b0}};
        rd_gray <= {(ADDR_WIDTH+1){1'b0}};
    end else begin
        rd_bin  <= rd_bin_nxt;
        rd_gray <= rd_gray_nxt;
    end
end

// write pointer synchronized into rd_clk
always @(posedge rd_clk) begin
    if (rd_rst_i) begin
        wr_gray_s1 <= {(ADDR_WIDTH+1){1'b0}};
        wr_gray_s2 <= {(ADDR_WIDTH+1){1'b0}};
    end else begin
        wr_gray_s1 <= wr_gray;
        wr_gray_s2 <= wr_gray_s1;
    end
end

endmodule

`resetall
