// Wide TX source: the output queue head, in clk.
wire                  txw_valid = (oq_cnt_q != 0);
wire [DATA_WIDTH-1:0] txw_data  = oq_data_q[oq_rp_q];
wire [KEEP_WIDTH-1:0] txw_keep  = oq_keep_q[oq_rp_q];
wire                  txw_last  = oq_last_q[oq_rp_q];
wire                  txw_ready;
assign oq_pop = txw_valid && txw_ready;
