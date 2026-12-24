`timescale 1ns / 1ps
// tb_ram_1r1w.sv — generic 1R1W synchronous-read RAM for the packet buffer
// next/ctx/len RAM seams. Written for block-RAM inference (registered read).

module tb_ram_1r1w #(
    parameter WIDTH = 9,
    parameter DEPTH = 512
) (
    input  wire                         clk,
    input  wire                         wr_en,
    input  wire [$clog2(DEPTH)-1:0]     wr_addr,
    input  wire [WIDTH-1:0]             wr_data,
    input  wire                         rd_en,
    input  wire [$clog2(DEPTH)-1:0]     rd_addr,
    output reg  [WIDTH-1:0]             rd_data
);
    reg [WIDTH-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
        if (rd_en)
            rd_data <= mem[rd_addr];
    end
endmodule

// Named aliases: the buffer generators require each memory seam to carry a
// distinct module name even when the same implementation serves all.

module tb_next_ram #(
    parameter WIDTH = 9,
    parameter DEPTH = 512
) (
    input  wire                     clk,
    input  wire                     wr_en,
    input  wire [$clog2(DEPTH)-1:0] wr_addr,
    input  wire [WIDTH-1:0]         wr_data,
    input  wire                     rd_en,
    input  wire [$clog2(DEPTH)-1:0] rd_addr,
    output wire [WIDTH-1:0]         rd_data
);
    tb_ram_1r1w #(.WIDTH(WIDTH), .DEPTH(DEPTH)) core (
        .clk(clk), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data)
    );
endmodule

module tb_ctx_ram #(
    parameter WIDTH = 9,
    parameter DEPTH = 512
) (
    input  wire                     clk,
    input  wire                     wr_en,
    input  wire [$clog2(DEPTH)-1:0] wr_addr,
    input  wire [WIDTH-1:0]         wr_data,
    input  wire                     rd_en,
    input  wire [$clog2(DEPTH)-1:0] rd_addr,
    output wire [WIDTH-1:0]         rd_data
);
    tb_ram_1r1w #(.WIDTH(WIDTH), .DEPTH(DEPTH)) core (
        .clk(clk), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data)
    );
endmodule

module tb_len_ram #(
    parameter WIDTH = 9,
    parameter DEPTH = 512
) (
    input  wire                     clk,
    input  wire                     wr_en,
    input  wire [$clog2(DEPTH)-1:0] wr_addr,
    input  wire [WIDTH-1:0]         wr_data,
    input  wire                     rd_en,
    input  wire [$clog2(DEPTH)-1:0] rd_addr,
    output wire [WIDTH-1:0]         rd_data
);
    tb_ram_1r1w #(.WIDTH(WIDTH), .DEPTH(DEPTH)) core (
        .clk(clk), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data)
    );
endmodule

module tb_store_ram #(
    parameter WIDTH = 9,
    parameter DEPTH = 512
) (
    input  wire                     clk,
    input  wire                     wr_en,
    input  wire [$clog2(DEPTH)-1:0] wr_addr,
    input  wire [WIDTH-1:0]         wr_data,
    input  wire                     rd_en,
    input  wire [$clog2(DEPTH)-1:0] rd_addr,
    output wire [WIDTH-1:0]         rd_data
);
    tb_ram_1r1w #(.WIDTH(WIDTH), .DEPTH(DEPTH)) core (
        .clk(clk), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data)
    );
endmodule

module tb_id_ram #(
    parameter WIDTH = 9,
    parameter DEPTH = 512
) (
    input  wire                     clk,
    input  wire                     wr_en,
    input  wire [$clog2(DEPTH)-1:0] wr_addr,
    input  wire [WIDTH-1:0]         wr_data,
    input  wire                     rd_en,
    input  wire [$clog2(DEPTH)-1:0] rd_addr,
    output wire [WIDTH-1:0]         rd_data
);
    tb_ram_1r1w #(.WIDTH(WIDTH), .DEPTH(DEPTH)) core (
        .clk(clk), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data)
    );
endmodule

module tb_ftab_ram #(
    parameter WIDTH = 9,
    parameter DEPTH = 512
) (
    input  wire                     clk,
    input  wire                     wr_en,
    input  wire [$clog2(DEPTH)-1:0] wr_addr,
    input  wire [WIDTH-1:0]         wr_data,
    input  wire                     rd_en,
    input  wire [$clog2(DEPTH)-1:0] rd_addr,
    output wire [WIDTH-1:0]         rd_data
);
    tb_ram_1r1w #(.WIDTH(WIDTH), .DEPTH(DEPTH)) core (
        .clk(clk), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data)
    );
endmodule

module tb_rctx_ram #(
    parameter WIDTH = 9,
    parameter DEPTH = 512
) (
    input  wire                     clk,
    input  wire                     wr_en,
    input  wire [$clog2(DEPTH)-1:0] wr_addr,
    input  wire [WIDTH-1:0]         wr_data,
    input  wire                     rd_en,
    input  wire [$clog2(DEPTH)-1:0] rd_addr,
    output wire [WIDTH-1:0]         rd_data
);
    tb_ram_1r1w #(.WIDTH(WIDTH), .DEPTH(DEPTH)) core (
        .clk(clk), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data)
    );
endmodule
