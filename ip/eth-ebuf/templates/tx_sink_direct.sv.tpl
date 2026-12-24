assign txw_ready      = tx_axis_tready;
assign tx_axis_tvalid = txw_valid;
assign tx_axis_tdata  = txw_data;
assign tx_axis_tkeep  = txw_keep;
assign tx_axis_tlast  = txw_last;

`ifndef SYNTHESIS
    // Gapless-frame firewall: a MAC TX buffer must never underflow, so
    // once a frame's first beat transfers, tvalid must hold until the
    // tlast beat transfers. A drop means the wide-word supply rate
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
        if (txg_in_frame_q && !tx_axis_tvalid) begin
            $display("%m: tx_axis dropped tvalid mid-frame (MAC byte rate exceeds fabric supply)");
            $fatal;
        end
    end
`endif

