    // FF-array storage: write port in in_clk, registered read capture in
    // out_clk, matching the fixed-1R1W macro behavior (synchronous read,
    // data holds otherwise). The addressed array word is stable when the
    // capture samples it: the Gray-pointer distance guarantees its write
    // completed at least two out_clk edges earlier, and the capture flop
    // absorbs any mux settling.
    logic [DATA_WIDTH-1:0] mem [0:LAST_ADDR];

    always_ff @(posedge out_clk) begin
        if (!read_enable_n)
            macro_rdata <= mem[read_addr];
    end

    always_ff @(posedge in_clk) begin
        if (!write_enable_n)
            mem[write_addr] <= in_data;
    end
