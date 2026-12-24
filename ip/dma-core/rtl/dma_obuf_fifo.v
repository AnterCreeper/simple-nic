/*
 * dma_obuf_fifo: per-port response output buffer (OutBuf) as a shift-register
 * FIFO. The topology matches stream-sync-fifo backend=shift: a thermometer
 * valid chain with neighbor-only payload movement, one word of combinational
 * fall-through, and an in-place load when a push and pop happen together.
 *
 * dma_rsp_plane instantiates one FIFO per read port. DATA_W is OB_ENTRY_W and
 * DEPTH is OUT_DEPTH. The FIFO is intentionally parameterized: dma-core is a
 * parameterized RTL library, while stream-sync-fifo generates fixed geometry.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module dma_obuf_fifo #(
    parameter DATA_W = 172,
    parameter DEPTH  = 4
) (
    input wire clk,
    input wire rst_n,

    input  wire              in_valid,
    output wire              in_ready,
    input  wire [DATA_W-1:0] in_data,

    output wire              out_valid,
    input  wire              out_ready,
    output wire [DATA_W-1:0] out_data
);

reg [DATA_W-1:0] stage_q [0:DEPTH-1];
reg [ DEPTH-1:0] valid_q;
reg [       1:0] reset_sync_q;
reg              accept_q;

wire core_rst_n = reset_sync_q[1];
wire in_fire    = in_valid && in_ready;
wire out_fire   = valid_q[0] && out_ready;

assign in_ready  = accept_q && !valid_q[DEPTH-1];
assign out_valid = valid_q[0];
assign out_data  = stage_q[0];

// Reset assertion is asynchronous; release is synchronized to clk so the
// public interfaces become active only after two local rising edges.
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        reset_sync_q <= 2'b00;
    end else begin
        reset_sync_q <= {reset_sync_q[0], 1'b1};
    end
end

always @(posedge clk or negedge core_rst_n) begin
    if (!core_rst_n) begin
        accept_q <= 1'b0;
    end else begin
        accept_q <= 1'b1;
    end
end

genvar gi;
generate
    for (gi = 0; gi < DEPTH; gi = gi + 1) begin : gen_stage
        // First-empty stage on a push, or last-occupied stage when a pop
        // frees it in the same cycle; otherwise a pop shifts the next stage
        // down. A simultaneous push and pop loads in place.
        wire prev_v = (gi == 0) ? 1'b1 : valid_q[gi-1];
        wire next_v = (gi == DEPTH-1) ? 1'b0 : valid_q[gi+1];
        wire load_in = in_fire && ((!out_fire && !valid_q[gi] && prev_v) ||
                                   (out_fire && valid_q[gi] && !next_v));
        wire do_shift = out_fire && !load_in;

        always @(posedge clk or negedge core_rst_n) begin
            if (!core_rst_n) begin
                valid_q[gi] <= 1'b0;
            end else if (load_in) begin
                valid_q[gi] <= 1'b1;
            end else if (do_shift) begin
                valid_q[gi] <= next_v;
            end
        end

        always @(posedge clk) begin
            if (load_in) begin
                stage_q[gi] <= in_data;
            end else if (do_shift && (gi < DEPTH-1)) begin
                stage_q[gi] <= stage_q[gi+1];
            end
        end
    end
endgenerate

endmodule

`default_nettype wire
