        for (integer lane_r = 0; lane_r < HDR_REP_ENTRIES; lane_r = lane_r + 1) begin
            if (rule_valid_q[lane_r] &&
                lane_off >= rule_off_eff[lane_r] &&
                lane_off < rule_off_eff[lane_r] + rule_len_q[lane_r] &&
                rule_dst[lane_r] + lane_off - rule_off_eff[lane_r] < HDR_REP_BYTES) begin
                lane_mask = lane_mask | d_rep_vld[rule_dst[lane_r] + lane_off - rule_off_eff[lane_r]];
                lane_data = lane_data | d_rep_data[
                    (rule_dst[lane_r] + lane_off - rule_off_eff[lane_r])*8 +: 8
                ];
            end
        end
