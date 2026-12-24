// MAC-side source: the RX stream feeds the fill directly, one wide word
// per beat.
wire                    rxg_valid = rx_axis_tvalid;
wire [DATA_WIDTH-1:0]   rxg_data  = rx_axis_tdata;
wire [KEEP_WIDTH-1:0]   rxg_keep  = rx_axis_tkeep;
wire                    rxg_last  = rx_axis_tlast;
wire                    rxg_err   = rx_err;
