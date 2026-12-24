// RX gearbox: an R:1 packer. Consecutive narrow beats land in successive
// segment slots of a wide holding word; the packed word issues on the
// final segment or flushes early on tlast, so a frame always starts at
// segment 0. Beats before a frame's tlast must carry full keep (Ethernet
// framing), so the packed keep is a prefix of ones and the byte counting
// below is unchanged. Segments above the issuing beat are masked to zero
// (they sit beyond the frame length), so a flushed word never carries
// stale or uninitialized bits. rx_err needs no holding register: it is
// sampled on the tlast beat, which is the beat that issues the word.
localparam integer GB_RATIO = DATA_WIDTH / MAC_DATA_WIDTH;
localparam integer GB_SEG_W = $clog2(GB_RATIO);

reg  [DATA_WIDTH-1:0]   gbx_data_q;
reg  [KEEP_WIDTH-1:0]   gbx_keep_q;
reg  [GB_SEG_W-1:0]     gbx_seg_q;

wire gbx_flush = rx_axis_tvalid && ((gbx_seg_q == GB_RATIO - 1) || rx_axis_tlast);

wire                    rxg_valid = gbx_flush;
reg  [DATA_WIDTH-1:0]   rxg_data;
reg  [KEEP_WIDTH-1:0]   rxg_keep;
wire                    rxg_last  = rx_axis_tlast;
wire                    rxg_err   = rx_err;

// Ones below the current segment, zeros at and above it.
wire [DATA_WIDTH-1:0] gbx_low =
    ({{(DATA_WIDTH - 1){1'b0}}, 1'b1} << (gbx_seg_q * MAC_DATA_WIDTH)) - 1'b1;

always @* begin
    rxg_data = (gbx_data_q & gbx_low) |
               ({{(DATA_WIDTH - MAC_DATA_WIDTH){1'b0}}, rx_axis_tdata}
                << (gbx_seg_q * MAC_DATA_WIDTH));
    rxg_keep = gbx_keep_q;
    rxg_keep[gbx_seg_q * MAC_KEEP_WIDTH +: MAC_KEEP_WIDTH] = rx_axis_tkeep;
end

always @(posedge @MCLK@ or negedge @MRST@) begin
    if (!@MRST@) begin
        gbx_seg_q  <= {GB_SEG_W{1'b0}};
        gbx_keep_q <= {KEEP_WIDTH{1'b0}};
    end else if (rx_axis_tvalid) begin
        gbx_seg_q  <= gbx_flush ? {GB_SEG_W{1'b0}} : gbx_seg_q + 1'b1;
        gbx_keep_q <= gbx_flush ? {KEEP_WIDTH{1'b0}} : rxg_keep;
    end
end
always @(posedge @MCLK@) begin
    if (rx_axis_tvalid && !gbx_flush)
        gbx_data_q <= rxg_data;
end

`ifndef SYNTHESIS
    always @(posedge @MCLK@) if (@MRST@) begin
        if (rx_axis_tvalid && !rx_axis_tlast && rx_axis_tkeep != {MAC_KEEP_WIDTH{1'b1}}) begin
            $display("%m: non-final RX beat with a partial keep"); $fatal;
        end
    end
`endif
