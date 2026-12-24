// Packed words cross from mac_clk to clk through the stream-async-fifo
// seam (payload {err, last, keep, data}); either reset flushes it. The
// fill pops every cycle, so the FIFO can fill only when the sustained
// MAC-side byte rate exceeds the clk-side consumption rate — forbidden by
// the integration contract and caught by the assertion below.
wire                    rxw_valid;
wire [DATA_WIDTH-1:0]   rxw_data;
wire [KEEP_WIDTH-1:0]   rxw_keep;
wire                    rxw_last;
wire                    rxw_err;
wire                    cf_in_ready;
wire                    cf_out_valid;

@MAC_FIFO@ rx_cdc (
    .in_clk    (mac_clk),
    .in_rst_n  (mac_rst_n),
    .in_valid  (rxg_valid),
    .in_ready  (cf_in_ready),
    .in_data   ({rxg_err, rxg_last, rxg_keep, rxg_data}),
    .out_clk   (clk),
    .out_rst_n (rst_n),
    .out_valid (cf_out_valid),
    .out_ready (core_rst_n),
    .out_data  ({rxw_err, rxw_last, rxw_keep, rxw_data})
);
assign rxw_valid = cf_out_valid && core_rst_n;

`ifndef SYNTHESIS
    always @(posedge mac_clk) if (mac_rst_n) begin
        if (rxg_valid && !cf_in_ready) begin
            $display("%m: RX CDC overflow: sustained MAC byte rate exceeds the clk side");
            $fatal;
        end
    end
`endif
