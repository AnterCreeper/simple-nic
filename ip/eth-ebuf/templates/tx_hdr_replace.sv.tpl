// PHV replacement data travels through admission, len_ram and the seal
// record, so no per-ctag replacement lookup array is needed. A final-beat
// value may replace individual valid bytes of that same record; its ctag
// travels through the ordinary cap/alc pipeline, so interleaved frames
// cannot exchange late values.
reg [PATCH_W-1:0] adm_rep_q;
reg [HDR_REP_WIDTH-1:0] alc_late_q;
reg [HDR_REP_BYTES-1:0] alc_late_vld_q;
always @(posedge clk) begin
    // The upface registers a data-dependent final value on the last-beat
    // edge and holds it for this following alc cycle. This keeps the
    // checksum/fold logic out of ebuf's capture timing path.
    if (cap_valid_q) begin
        alc_late_q <= wr_dat_hdr;
        alc_late_vld_q <= wr_dat_hdr_vld;
    end
end

reg [PATCH_W-1:0] seal_patch_value;
integer late_b;
always @* begin
    seal_patch_value = len_rdata[PATCH_W-1:0];
    if (alc_last_q) begin
        for (late_b = 0; late_b < HDR_REP_BYTES; late_b = late_b + 1) begin
            if (alc_late_vld_q[late_b]) begin
                seal_patch_value[HDR_OFF_WIDTH + late_b] = 1'b1;
                seal_patch_value[HDR_OFF_WIDTH + HDR_REP_BYTES + late_b*8 +: 8] =
                    alc_late_q[late_b*8 +: 8];
            end
        end
    end
end
always @(posedge clk) begin
    if (phv_fire)
        adm_rep_q <= {@CAPTURE_FIELDS@};
end

wire [PATCH_W-1:0] sf_patch = sfh_data_q[PATCH_W-1:0];
reg [LEN_WIDTH-1:0] d_len_q;
reg [PATCH_W-1:0] d_patch_q;
always @(posedge clk) begin
    if (sfh_take) begin
        d_len_q <= sf_len;
        d_patch_q <= sf_patch;
    end
end

@TABLE_LOGIC@

localparam [1:0] REP_IDLE = 2'd0;
localparam [1:0] REP_ACTIVE = 2'd1;
localparam [1:0] REP_DONE = 2'd2;
reg [1:0] rep_state_q;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        rep_state_q <= REP_IDLE;
    else if (sfh_take)
        rep_state_q <= (!sf_err && (@PATCH_ANY@)) ? REP_ACTIVE : REP_IDLE;
    else if (rep_state_q == REP_ACTIVE && d_data_rd && w_last)
        rep_state_q <= REP_DONE;
    else if (rep_state_q == REP_DONE)
        rep_state_q <= REP_IDLE;
end

// Form the byte replacement during the payload RAM read cycle. Every
// generated lane owns its offset and dynamic delta, so no continuous
// assignment observes a shared combinational loop temporary. lane_pmask is
// zero outside REP_ACTIVE.
wire [KEEP_WIDTH-1:0] lane_pmask;
wire [DATA_WIDTH-1:0] lane_pdata;
genvar lane_b;
generate
    for (lane_b = 0; lane_b < KEEP_WIDTH; lane_b = lane_b + 1) begin : gen_patch_lane
        wire [LEN_WIDTH:0] lane_off =
            ({{(LEN_WIDTH+1-NWW){1'b0}}, d_widx_q} << KB) + lane_b;
        reg lane_mask;
        reg [7:0] lane_data;
        always_comb begin
            lane_mask = 1'b0;
            lane_data = 8'b0;
            if (rep_state_q == REP_ACTIVE && lane_off < {1'b0, d_len_q}) begin
@TABLE_LANE_PATCH@
            end
        end
        assign lane_pmask[lane_b] = lane_mask;
        assign lane_pdata[lane_b*8 +: 8] = lane_data;
    end
endgenerate

// These registers are in the same stage as d_mlast_q/d_mkeep_q, so a
// same-cycle sfh_take cannot substitute the next frame's metadata for the
// final word. After a final read the FSM can be in REP_DONE (or can have
// accepted an unpatched/poisoned next frame) while d_pmask_q still belongs
// to the previous frame's in-flight RAM return. That return consumes the
// mask; a return without a replacement read then clears it.
reg [KEEP_WIDTH-1:0] d_pmask_q;
reg [DATA_WIDTH-1:0] d_pdata_q;
always @(posedge clk) begin
    if (d_data_rd) begin
        d_pmask_q <= lane_pmask;
        d_pdata_q <= lane_pdata;
    end else if (d_rd_valid_q) begin
        d_pmask_q <= {KEEP_WIDTH{1'b0}};
        d_pdata_q <= {DATA_WIDTH{1'b0}};
    end
end

// The RAM output passes through only this per-byte 2:1 mux before the
// output-queue flop, preserving the base buffer's RAM timing boundary.
wire [DATA_WIDTH-1:0] patched_rdata;
genvar patch_b;
generate
    for (patch_b = 0; patch_b < KEEP_WIDTH; patch_b = patch_b + 1) begin : gen_patch_mux
        assign patched_rdata[patch_b*8 +: 8] = d_pmask_q[patch_b]
            ? d_pdata_q[patch_b*8 +: 8] : macro_rdata[patch_b*8 +: 8];
    end
endgenerate
