// MAC-domain reset release, synchronized to mac_clk like core_rst_n is to
// clk; the gearbox below runs on the synchronized view.
reg  [1:0]              mac_reset_sync_q;
always @(posedge mac_clk or negedge mac_rst_n) begin
    if (!mac_rst_n) mac_reset_sync_q <= 2'b00;
    else            mac_reset_sync_q <= {mac_reset_sync_q[0], 1'b1};
end
wire mac_core_rst_n = mac_reset_sync_q[1];
