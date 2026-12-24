// Programmable replacement rules. Every valid rule applies to the frame;
// ordered, non-overlapping source ranges make replacement a sequential field
// operation rather than an arbitrary address map.
wire [HDR_OFF_WIDTH-1:0] d_rep_off = d_patch_q[HDR_OFF_WIDTH-1:0];
wire [HDR_REP_BYTES-1:0] d_rep_vld = d_patch_q[HDR_OFF_WIDTH +: HDR_REP_BYTES];
wire [HDR_REP_WIDTH-1:0] d_rep_data = d_patch_q[HDR_OFF_WIDTH+HDR_REP_BYTES +: HDR_REP_WIDTH];

localparam integer REP_SUM_WIDTH = $clog2(HDR_REP_ENTRIES * HDR_REP_BYTES + 1);

reg                     rule_valid_q [0:HDR_REP_ENTRIES-1];
wire [HDR_REP_ENTRIES-1:0] rule_valid_vec;
reg [HDR_OFF_WIDTH-1:0] rule_off_q [0:HDR_REP_ENTRIES-1];
reg [HDR_LEN_WIDTH-1:0] rule_len_q [0:HDR_REP_ENTRIES-1];
wire [HDR_OFF_WIDTH:0]   rule_off_eff [0:HDR_REP_ENTRIES-1];
wire [REP_SUM_WIDTH-1:0] rule_dst [0:HDR_REP_ENTRIES];

assign rule_dst[0] = {REP_SUM_WIDTH{1'b0}};
genvar rule_prefix_g;
generate
    for (rule_prefix_g = 0; rule_prefix_g < HDR_REP_ENTRIES;
         rule_prefix_g = rule_prefix_g + 1) begin : gen_rule_prefix
        assign rule_dst[rule_prefix_g+1] = rule_dst[rule_prefix_g] +
            (rule_valid_q[rule_prefix_g] ? rule_len_q[rule_prefix_g]
                                         : {HDR_LEN_WIDTH{1'b0}});
        assign rule_off_eff[rule_prefix_g] = {1'b0, rule_off_q[rule_prefix_g]} + d_rep_off;
    end
endgenerate

genvar rule_g;
generate
    for (rule_g = 0; rule_g < HDR_REP_ENTRIES; rule_g = rule_g + 1) begin : gen_rule_regs
        assign rule_valid_vec[rule_g] = rule_valid_q[rule_g];
        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                rule_valid_q[rule_g] <= 1'b0;
                rule_off_q[rule_g] <= {HDR_OFF_WIDTH{1'b0}};
                rule_len_q[rule_g] <= {HDR_LEN_WIDTH{1'b0}};
            end else if (hdr_rule_wr_en && hdr_rule_wr_idx == rule_g) begin
                rule_valid_q[rule_g] <= hdr_rule_wr_valid;
                rule_off_q[rule_g] <= hdr_rule_wr_off;
                rule_len_q[rule_g] <= hdr_rule_wr_len;
            end
        end
    end
endgenerate
