,
    parameter HDR_REP_ENTRIES = @HDR_REP_ENTRIES@,
    parameter HDR_REP_BYTES   = @HDR_REP_BYTES@,
    parameter HDR_REP_WIDTH   = HDR_REP_BYTES * 8,
    parameter HDR_IDX_WIDTH   = (HDR_REP_ENTRIES > 1) ? $clog2(HDR_REP_ENTRIES) : 1,
    parameter HDR_OFF_WIDTH   = LEN_WIDTH,
    parameter HDR_LEN_WIDTH   = $clog2(HDR_REP_BYTES + 1)
