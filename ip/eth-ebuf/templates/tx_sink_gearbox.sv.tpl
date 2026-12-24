// MAC-side gearbox: a 1:RATIO serializer. One wide beat parks in a
// register and leaves MAC_DATA_WIDTH bits per cycle; the register reloads
// on the cycle the final segment transfers, so a back-to-back wide source
// sustains one narrow beat per cycle. tkeep is a prefix of ones, so a
// segment holds valid bytes iff its first keep bit is set, and a last
// word ends at its final nonempty segment instead of at RATIO-1.
localparam integer GB_RATIO = DATA_WIDTH / MAC_DATA_WIDTH;
localparam integer GB_SEG_W = $clog2(GB_RATIO);

reg                    gb_valid_q;
reg  [GB_SEG_W-1:0]    gb_seg_q;
reg  [DATA_WIDTH-1:0]  gb_data_q;
reg  [KEEP_WIDTH-1:0]  gb_keep_q;
reg                    gb_last_q;

wire gb_fire = gb_valid_q && tx_axis_tready;
// First keep bit of the next segment; both extensions keep the select in
// range and unwrapped on the top segment.
wire [KEEP_WIDTH:0] gb_keep_ext = {1'b0, gb_keep_q};
wire gb_more  = gb_keep_ext[({1'b0, gb_seg_q} + 1'b1) * MAC_KEEP_WIDTH];
wire gb_end   = (gb_seg_q == GB_RATIO - 1) || (gb_last_q && !gb_more);
wire gb_done  = gb_fire && gb_end;
assign txw_ready = !gb_valid_q || gb_done;

always @(posedge @MCLK@ or negedge @MRST@) begin
    if (!@MRST@) begin
        gb_valid_q <= 1'b0;
    end else begin
        if (txw_valid && txw_ready) gb_valid_q <= 1'b1;
        else if (gb_done)           gb_valid_q <= 1'b0;
    end
end
always @(posedge @MCLK@) begin
    if (txw_valid && txw_ready) begin
        gb_data_q <= txw_data;
        gb_keep_q <= txw_keep;
        gb_last_q <= txw_last;
        gb_seg_q  <= {GB_SEG_W{1'b0}};
    end else if (gb_fire) begin
        gb_seg_q <= gb_seg_q + 1'b1;
    end
end

assign tx_axis_tvalid = gb_valid_q;
assign tx_axis_tdata  = gb_data_q[gb_seg_q * MAC_DATA_WIDTH +: MAC_DATA_WIDTH];
assign tx_axis_tkeep  = gb_keep_q[gb_seg_q * MAC_KEEP_WIDTH +: MAC_KEEP_WIDTH];
assign tx_axis_tlast  = gb_valid_q && gb_last_q && gb_end;

`ifndef SYNTHESIS
    // Gapless-frame firewall: a MAC TX buffer must never underflow, so
    // once a frame's first beat transfers, tvalid must hold until the
    // tlast beat transfers. The gearbox itself cannot gap (it reloads on
    // the final segment); a drop here means the wide-word supply rate
    // (clk x DATA_WIDTH) fell below the MAC-side consumption rate
    // (mac_clk x MAC_DATA_WIDTH) — an integration clock error.
    reg txg_in_frame_q;
    always @(posedge @MCLK@ or negedge @MRST@) begin
        if (!@MRST@)
            txg_in_frame_q <= 1'b0;
        else if (tx_axis_tvalid && tx_axis_tready)
            txg_in_frame_q <= !tx_axis_tlast;
    end
    always @(posedge @MCLK@) if (@MRST@) begin
        if (tx_axis_tvalid && tx_axis_tkeep == {MAC_KEEP_WIDTH{1'b0}}) begin
            $display("%m: tx_axis beat with an empty keep"); $fatal;
        end
        if (gb_valid_q && gb_seg_q >= GB_RATIO) begin
            $display("%m: gearbox segment counter out of range"); $fatal;
        end
        if (txg_in_frame_q && !tx_axis_tvalid) begin
            $display("%m: tx_axis dropped tvalid mid-frame (MAC byte rate exceeds fabric supply)");
            $fatal;
        end
    end
`endif
