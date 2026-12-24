    input  wire                        hdr_rule_wr_en,
    input  wire [HDR_IDX_WIDTH-1:0]    hdr_rule_wr_idx,
    input  wire                        hdr_rule_wr_valid,
    input  wire [HDR_OFF_WIDTH-1:0]    hdr_rule_wr_off,
    input  wire [HDR_LEN_WIDTH-1:0]    hdr_rule_wr_len,
    input  wire [HDR_REP_WIDTH-1:0]    wr_phv_hdr,
    input  wire [HDR_REP_BYTES-1:0]    wr_phv_hdr_vld,
    input  wire [HDR_OFF_WIDTH-1:0]    wr_phv_hdr_off,
    // Optional seal-time value for data-dependent fields (for example,
    // a checksum known only after the final payload beat). It uses the
    // PHV rule and base offset; no dynamic address or rule mask exists.
    input  wire [HDR_REP_WIDTH-1:0]    wr_dat_hdr,
    input  wire [HDR_REP_BYTES-1:0]    wr_dat_hdr_vld,
