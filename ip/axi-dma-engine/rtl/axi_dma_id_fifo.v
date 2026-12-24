/*
 * axi_dma_id_fifo: per-AXI-ID FIFO of fragment tags.
 *
 * The AXI binding maps a read port to a fixed ARID (ARID = port index). AXI
 * guarantees that read data for one ID returns in AR order, so multiple
 * fragments may be outstanding on the same ID. This FIFO stores the fragment
 * tag (TagTable index) in issue order for one ID; the completion plane pops
 * the head on the fragment's last beat.
 *
 * The FIFO supports simultaneous push and pop, including a full FIFO where a
 * pop frees the slot for the same-cycle push.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module axi_dma_id_fifo #(
    parameter DATA_W = 8,
    parameter DEPTH  = 32,
    parameter PTR_W  = (DEPTH <= 1) ? 1 : $clog2(DEPTH),
    parameter CNT_W  = (DEPTH <= 1) ? 1 : $clog2(DEPTH + 1)
) (
    input wire clk,
    input wire rst,

    input  wire              in_valid,
    output wire              in_ready,
    input  wire [DATA_W-1:0] in_data,

    output wire              out_valid,
    input  wire              out_ready,
    output wire [DATA_W-1:0] out_data
);

reg [DATA_W-1:0] mem [0:DEPTH-1];
reg [ PTR_W-1:0] head_q;
reg [ PTR_W-1:0] tail_q;
reg [ CNT_W-1:0] count_q;

wire push  = in_valid && in_ready;
wire pop   = out_valid && out_ready;
wire empty = (count_q == {CNT_W{1'b0}});
wire full  = (count_q == DEPTH[CNT_W-1:0]);

assign in_ready  = !full || pop;
assign out_valid = !empty;
assign out_data  = mem[head_q];

always @(posedge clk) begin
    if (push) begin
        mem[tail_q] <= in_data;
    end
end

always @(posedge clk) begin
    if (rst) begin
        head_q  <= {PTR_W{1'b0}};
        tail_q  <= {PTR_W{1'b0}};
        count_q <= {CNT_W{1'b0}};
    end else begin
        if (push) begin
            tail_q <= (tail_q == DEPTH - 1) ? {PTR_W{1'b0}} : tail_q + 1'b1;
        end
        if (pop) begin
            head_q <= (head_q == DEPTH - 1) ? {PTR_W{1'b0}} : head_q + 1'b1;
        end
        count_q <= count_q
                 + {{(CNT_W - 1){1'b0}}, push}
                 - {{(CNT_W - 1){1'b0}}, pop};
    end
end

endmodule

`default_nettype wire
