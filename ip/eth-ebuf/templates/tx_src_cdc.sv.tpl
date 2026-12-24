// Wide TX source: the output queue head crosses from clk to mac_clk
// through the stream-async-fifo seam (payload {last, keep, data}). Either
// reset flushes the FIFO; the MAC-side view is inactive until the mac_rst_n
// release synchronizer completes.
wire                  txw_valid;
wire [DATA_WIDTH-1:0] txw_data;
wire [KEEP_WIDTH-1:0] txw_keep;
wire                  txw_last;
wire                  txw_ready;
wire                  cf_in_ready;
assign oq_pop = (oq_cnt_q != 0) && cf_in_ready;

@MAC_FIFO@ tx_cdc (
    .in_clk    (clk),
    .in_rst_n  (rst_n),
    .in_valid  (oq_cnt_q != 0),
    .in_ready  (cf_in_ready),
    .in_data   ({oq_last_q[oq_rp_q], oq_keep_q[oq_rp_q], oq_data_q[oq_rp_q]}),
    .out_clk   (mac_clk),
    .out_rst_n (mac_rst_n),
    .out_valid (txw_valid),
    .out_ready (txw_ready),
    .out_data  ({txw_last, txw_keep, txw_data})
);
