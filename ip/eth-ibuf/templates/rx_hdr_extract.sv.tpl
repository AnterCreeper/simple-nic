// ------------------------------------------------------------------
// Programmable packet-header extract
// ------------------------------------------------------------------
// Rules are packed sequentially in rule-index order. Valid rules must have
// ascending, non-overlapping source ranges. The write port updates the rule
// table and capture bound on one edge; new values take effect next cycle.
localparam integer PHV_WIDTH =
    SLOT_WIDTH + LEN_WIDTH + HDR_EXT_WIDTH + HDR_EXT_BYTES;
localparam integer HDR_SUM_WIDTH =
    $clog2(HDR_EXT_ENTRIES * HDR_EXT_BYTES + 1);

localparam [1:0] HDR_IDLE    = 2'd0;
localparam [1:0] HDR_CAPTURE = 2'd1;
localparam [1:0] HDR_DONE    = 2'd2;

reg                         rule_valid_q [0:HDR_EXT_ENTRIES-1];
reg [HDR_OFF_WIDTH-1:0]     rule_off_q   [0:HDR_EXT_ENTRIES-1];
reg [HDR_LEN_WIDTH-1:0]     rule_len_q   [0:HDR_EXT_ENTRIES-1];
reg                         next_rule_valid [0:HDR_EXT_ENTRIES-1];
reg [HDR_OFF_WIDTH-1:0]     next_rule_off   [0:HDR_EXT_ENTRIES-1];
reg [HDR_LEN_WIDTH-1:0]     next_rule_len   [0:HDR_EXT_ENTRIES-1];
reg [HDR_SUM_WIDTH-1:0]     next_rule_dst [0:HDR_EXT_ENTRIES];

reg [HDR_OFF_WIDTH:0]       hdr_max_off_d, hdr_max_off_q;
reg [HDR_SUM_WIDTH-1:0]     hdr_rem_bytes;
reg [HDR_LEN_WIDTH-1:0]     hdr_eff_len;
reg [HDR_OFF_WIDTH:0]       hdr_rule_end;
reg [HDR_OFF_WIDTH:0]       hdr_rule_max;

integer hdr_rule_i;
always @(*) begin
    for (hdr_rule_i = 0; hdr_rule_i < HDR_EXT_ENTRIES;
         hdr_rule_i = hdr_rule_i + 1) begin
        next_rule_valid[hdr_rule_i] = rule_valid_q[hdr_rule_i];
        next_rule_off[hdr_rule_i] = rule_off_q[hdr_rule_i];
        next_rule_len[hdr_rule_i] = rule_len_q[hdr_rule_i];
    end
    if (hdr_rule_wr_en && (hdr_rule_wr_idx < HDR_EXT_ENTRIES)) begin
        next_rule_valid[hdr_rule_wr_idx] = hdr_rule_wr_valid;
        next_rule_off[hdr_rule_wr_idx] = hdr_rule_wr_off;
        next_rule_len[hdr_rule_wr_idx] = hdr_rule_wr_len;
    end

    next_rule_dst[0] = {HDR_SUM_WIDTH{1'b0}};
    for (hdr_rule_i = 0; hdr_rule_i < HDR_EXT_ENTRIES;
         hdr_rule_i = hdr_rule_i + 1) begin
        next_rule_dst[hdr_rule_i+1] = next_rule_dst[hdr_rule_i] +
            (next_rule_valid[hdr_rule_i] ? next_rule_len[hdr_rule_i]
                                         : {HDR_LEN_WIDTH{1'b0}});
    end

    // Compute the capture bound directly from the small rule set.
    hdr_max_off_d = {(HDR_OFF_WIDTH+1){1'b0}};
    hdr_rem_bytes = {HDR_SUM_WIDTH{1'b0}};
    hdr_eff_len   = {HDR_LEN_WIDTH{1'b0}};
    hdr_rule_end  = {(HDR_OFF_WIDTH+1){1'b0}};
    hdr_rule_max  = {(HDR_OFF_WIDTH+1){1'b0}};
    for (hdr_rule_i = 0; hdr_rule_i < HDR_EXT_ENTRIES;
         hdr_rule_i = hdr_rule_i + 1) begin
        if (next_rule_valid[hdr_rule_i] &&
            (next_rule_len[hdr_rule_i] != {HDR_LEN_WIDTH{1'b0}}) &&
            (next_rule_dst[hdr_rule_i] < HDR_EXT_BYTES)) begin
            hdr_rem_bytes = HDR_EXT_BYTES - next_rule_dst[hdr_rule_i];
            if ({1'b0, next_rule_len[hdr_rule_i]} < {1'b0, hdr_rem_bytes})
                hdr_eff_len = next_rule_len[hdr_rule_i];
            else
                hdr_eff_len = hdr_rem_bytes[HDR_LEN_WIDTH-1:0];
            hdr_rule_end = {1'b0, next_rule_off[hdr_rule_i]} +
                           (hdr_eff_len - 1);
            hdr_rule_max = hdr_rule_end[HDR_OFF_WIDTH]
                ? {1'b0, {HDR_OFF_WIDTH{1'b1}}} : hdr_rule_end;
            if (hdr_rule_max > hdr_max_off_d)
                hdr_max_off_d = hdr_rule_max;
        end
    end
end

// Architectural rule table: one small register group per rule.
genvar hdr_rule_g;
generate
    for (hdr_rule_g = 0; hdr_rule_g < HDR_EXT_ENTRIES;
         hdr_rule_g = hdr_rule_g + 1) begin : g_hdr_rule
        always @(posedge clk or negedge core_rst_n) begin
            if (!core_rst_n) begin
                rule_valid_q[hdr_rule_g] <= 1'b0;
                rule_off_q[hdr_rule_g] <= {HDR_OFF_WIDTH{1'b0}};
                rule_len_q[hdr_rule_g] <= {HDR_LEN_WIDTH{1'b0}};
            end else if (hdr_rule_wr_en && (hdr_rule_wr_idx == hdr_rule_g)) begin
                rule_valid_q[hdr_rule_g] <= hdr_rule_wr_valid;
                rule_off_q[hdr_rule_g] <= hdr_rule_wr_off;
                rule_len_q[hdr_rule_g] <= hdr_rule_wr_len;
            end
        end
    end
endgenerate

// Registered capture bound, updated only by an in-range rule write.
always @(posedge clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
        hdr_max_off_q <= {(HDR_OFF_WIDTH+1){1'b0}};
    end else if (hdr_rule_wr_en && (hdr_rule_wr_idx < HDR_EXT_ENTRIES)) begin
        hdr_max_off_q <= hdr_max_off_d;
    end
end

reg [1:0]                   hdr_state_q;
reg [HDR_OFF_WIDTH:0]       rx_byte_off_q;
wire [HDR_OFF_WIDTH:0]      rx_beat_off =
    rx_first ? {(HDR_OFF_WIDTH+1){1'b0}} : rx_byte_off_q;
wire [HDR_OFF_WIDTH:0]      rx_next_beat_off = rx_beat_off + KEEP_WIDTH;

// The capture FSM stops after the last potentially useful beat.  Once a
// frame reaches HDR_DONE it stays there even if rules change mid-frame.
always @(posedge clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
        hdr_state_q <= HDR_IDLE;
        rx_byte_off_q <= {(HDR_OFF_WIDTH+1){1'b0}};
    end else if (abort) begin
        hdr_state_q <= HDR_IDLE;
        rx_byte_off_q <= {(HDR_OFF_WIDTH+1){1'b0}};
    end else if (write_fire) begin
        if (rxw_last) begin
            hdr_state_q <= HDR_IDLE;
            rx_byte_off_q <= {(HDR_OFF_WIDTH+1){1'b0}};
        end else begin
            rx_byte_off_q <= rx_next_beat_off;
            if ((hdr_state_q == HDR_DONE) ||
                (rx_next_beat_off > hdr_max_off_q))
                hdr_state_q <= HDR_DONE;
            else
                hdr_state_q <= HDR_CAPTURE;
        end
    end
end

reg [HDR_EXT_WIDTH-1:0]     hdr_data_q;
reg [HDR_EXT_BYTES-1:0]     hdr_mask_q;
reg [HDR_EXT_BYTES-1:0]     hdr_wr_ptr_q, hdr_wr_ptr_d;

// Append captured bytes through a one-hot write pointer. Ordered,
// non-overlapping rules make the accepted stream equal to the final packed
// header, so data never needs a variable destination or output reordering.
reg [KEEP_WIDTH-1:0]       hdr_lane_match;
reg [HDR_EXT_BYTES-1:0]    hdr_lane_ptr [0:KEEP_WIDTH-1];
reg [7:0]                  hdr_lane_data [0:KEEP_WIDTH-1];
integer                    hdr_scan_lane;
integer                    hdr_scan_rule;

generate
if (KEEP_WIDTH == 16) begin : g_hdr_parallel_scan
    // A serial 16-lane scan puts sixteen pointer-mux levels in front of
    // every destination CE. Prefix counts use a balanced 8/4/2/1 tree;
    // each pointer is then only a four-level 0..15 shift of the base.
    reg [HDR_EXT_BYTES-1:0] hdr_base_ptr;
    reg [1:0] hdr_pair_count [0:7];
    reg [2:0] hdr_quad_count [0:3];
    reg [3:0] hdr_oct_count  [0:1];
    reg [4:0] hdr_match_count;
    reg [4:0] hdr_prefix_count [0:15];
    integer hdr_scan_group;
    always @(*) begin
        hdr_base_ptr = rx_first
            ? {{(HDR_EXT_BYTES-1){1'b0}}, 1'b1} : hdr_wr_ptr_q;
        for (hdr_scan_lane = 0; hdr_scan_lane < 16;
             hdr_scan_lane = hdr_scan_lane + 1) begin
            hdr_lane_match[hdr_scan_lane] = 1'b0;
            hdr_lane_data[hdr_scan_lane] =
                rxw_data[hdr_scan_lane*8 +: 8];
            for (hdr_scan_rule = 0; hdr_scan_rule < HDR_EXT_ENTRIES;
                 hdr_scan_rule = hdr_scan_rule + 1) begin
                // Valid ranges are non-overlapping, so OR is equivalent to
                // a priority chain without its serial logic depth.
                hdr_lane_match[hdr_scan_lane] =
                    hdr_lane_match[hdr_scan_lane] |
                    (rule_valid_q[hdr_scan_rule] &&
                     (rx_beat_off + hdr_scan_lane >= rule_off_q[hdr_scan_rule]) &&
                     (rx_beat_off + hdr_scan_lane <
                      {1'b0, rule_off_q[hdr_scan_rule]} + rule_len_q[hdr_scan_rule]));
            end
            hdr_lane_match[hdr_scan_lane] =
                hdr_lane_match[hdr_scan_lane] & rxw_keep[hdr_scan_lane];
        end
        for (hdr_scan_group = 0; hdr_scan_group < 8;
             hdr_scan_group = hdr_scan_group + 1)
            hdr_pair_count[hdr_scan_group] =
                hdr_lane_match[2*hdr_scan_group] +
                hdr_lane_match[2*hdr_scan_group+1];
        for (hdr_scan_group = 0; hdr_scan_group < 4;
             hdr_scan_group = hdr_scan_group + 1)
            hdr_quad_count[hdr_scan_group] =
                hdr_pair_count[2*hdr_scan_group] +
                hdr_pair_count[2*hdr_scan_group+1];
        for (hdr_scan_group = 0; hdr_scan_group < 2;
             hdr_scan_group = hdr_scan_group + 1)
            hdr_oct_count[hdr_scan_group] =
                hdr_quad_count[2*hdr_scan_group] +
                hdr_quad_count[2*hdr_scan_group+1];
        hdr_match_count = hdr_oct_count[0] + hdr_oct_count[1];

        for (hdr_scan_lane = 0; hdr_scan_lane < 16;
             hdr_scan_lane = hdr_scan_lane + 1) begin
            hdr_prefix_count[hdr_scan_lane] = 5'd0;
            if (hdr_scan_lane >= 8)
                hdr_prefix_count[hdr_scan_lane] =
                    hdr_prefix_count[hdr_scan_lane] + hdr_oct_count[0];
            if ((hdr_scan_lane % 8) >= 4)
                hdr_prefix_count[hdr_scan_lane] =
                    hdr_prefix_count[hdr_scan_lane] +
                    hdr_quad_count[(hdr_scan_lane / 8) * 2];
            if ((hdr_scan_lane % 4) >= 2)
                hdr_prefix_count[hdr_scan_lane] =
                    hdr_prefix_count[hdr_scan_lane] +
                    hdr_pair_count[(hdr_scan_lane / 4) * 2];
            if ((hdr_scan_lane % 2) != 0)
                hdr_prefix_count[hdr_scan_lane] =
                    hdr_prefix_count[hdr_scan_lane] +
                    hdr_lane_match[hdr_scan_lane-1];
            hdr_lane_ptr[hdr_scan_lane] =
                hdr_base_ptr << hdr_prefix_count[hdr_scan_lane];
        end
        hdr_wr_ptr_d = hdr_base_ptr << hdr_match_count;
    end
end else begin : g_hdr_serial_scan
    always @(*) begin
        hdr_wr_ptr_d = rx_first
            ? {{(HDR_EXT_BYTES-1){1'b0}}, 1'b1} : hdr_wr_ptr_q;
        for (hdr_scan_lane = 0; hdr_scan_lane < KEEP_WIDTH;
             hdr_scan_lane = hdr_scan_lane + 1) begin
            hdr_lane_match[hdr_scan_lane] = 1'b0;
            hdr_lane_ptr[hdr_scan_lane] = hdr_wr_ptr_d;
            hdr_lane_data[hdr_scan_lane] = rxw_data[hdr_scan_lane*8 +: 8];
            for (hdr_scan_rule = 0; hdr_scan_rule < HDR_EXT_ENTRIES;
                 hdr_scan_rule = hdr_scan_rule + 1) begin
                hdr_lane_match[hdr_scan_lane] =
                    hdr_lane_match[hdr_scan_lane] |
                    (rule_valid_q[hdr_scan_rule] &&
                     (rx_beat_off + hdr_scan_lane >= rule_off_q[hdr_scan_rule]) &&
                     (rx_beat_off + hdr_scan_lane <
                      {1'b0, rule_off_q[hdr_scan_rule]} + rule_len_q[hdr_scan_rule]));
            end
            hdr_lane_match[hdr_scan_lane] =
                hdr_lane_match[hdr_scan_lane] & rxw_keep[hdr_scan_lane];
            if (hdr_lane_match[hdr_scan_lane] && (|hdr_wr_ptr_d))
                hdr_wr_ptr_d = hdr_wr_ptr_d << 1;
        end
    end
end
endgenerate

always @(posedge clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
        hdr_wr_ptr_q <= {{(HDR_EXT_BYTES-1){1'b0}}, 1'b1};
    end else if (abort) begin
        hdr_wr_ptr_q <= {{(HDR_EXT_BYTES-1){1'b0}}, 1'b1};
    end else if (write_fire &&
                 (rx_first || (rx_recv && (hdr_state_q == HDR_CAPTURE)))) begin
        hdr_wr_ptr_q <= hdr_wr_ptr_d;
    end
end

// Each destination has its own small clock-enable cone. The one-hot lane
// pointer replaces both a binary destination mux and a full next-data vector.
// At most one lane hits a destination, so an OR reduction is equivalent to
// the former serial priority assignments and has a balanced logic tree.
genvar hdr_capture_g;
generate
    for (hdr_capture_g = 0; hdr_capture_g < HDR_EXT_BYTES;
         hdr_capture_g = hdr_capture_g + 1) begin : g_hdr_capture
        wire [KEEP_WIDTH-1:0] hdr_cap_hit;
        reg [7:0] hdr_cap_data;
        integer hdr_cap_lane;
        genvar hdr_cap_hit_g;
        for (hdr_cap_hit_g = 0; hdr_cap_hit_g < KEEP_WIDTH;
             hdr_cap_hit_g = hdr_cap_hit_g + 1) begin : g_hdr_cap_hit
            assign hdr_cap_hit[hdr_cap_hit_g] =
                hdr_lane_match[hdr_cap_hit_g] &&
                hdr_lane_ptr[hdr_cap_hit_g][hdr_capture_g];
        end
        always @(*) begin
            hdr_cap_data = 8'h00;
            for (hdr_cap_lane = 0; hdr_cap_lane < KEEP_WIDTH;
                 hdr_cap_lane = hdr_cap_lane + 1)
                hdr_cap_data = hdr_cap_data |
                    (hdr_lane_data[hdr_cap_lane] &
                     {8{hdr_cap_hit[hdr_cap_lane]}});
        end
        always @(posedge clk or negedge core_rst_n) begin
            if (!core_rst_n) begin
                hdr_data_q[hdr_capture_g*8 +: 8] <= 8'h00;
                hdr_mask_q[hdr_capture_g] <= 1'b0;
            end else if (abort) begin
                hdr_data_q[hdr_capture_g*8 +: 8] <= 8'h00;
                hdr_mask_q[hdr_capture_g] <= 1'b0;
            end else if (write_fire &&
                         (rx_first || (rx_recv && (hdr_state_q == HDR_CAPTURE)))) begin
                if (rx_first) begin
                    hdr_data_q[hdr_capture_g*8 +: 8] <= 8'h00;
                    hdr_mask_q[hdr_capture_g] <= 1'b0;
                end
                if (|hdr_cap_hit) begin
                    hdr_data_q[hdr_capture_g*8 +: 8] <= hdr_cap_data;
                    hdr_mask_q[hdr_capture_g] <= 1'b1;
                end
            end
        end
    end
endgenerate
