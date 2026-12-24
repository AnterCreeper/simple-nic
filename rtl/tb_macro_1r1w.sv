`timescale 1ns / 1ps
// tb_macro_1r1w.sv — behavioral fixed-1R1W synchronous-read memory macro
// base plus the fixed-size wrappers the test base instantiates. The adapter
// seams cannot pass parameters (the adapter schema allows only wire
// connections), so each configuration gets a named wrapper:
//
//   tb_payload_256x2048  packet buffer payload pool, 256 bit x 2048 (64 KiB)
//   tb_store_9x512       free-fifo id store, 9 bit x 512
//
// Port shape matches the SMIC rf2shd/rftp macros the adapters were written
// against: QA/AA/CLKA/CENA/AB/DB/CLKB/CENB with active-low chip enables.
// Target-agnostic behavioral model: single clock, registered synchronous
// read, no same-address read/write collision guarantee (the buffer seams
// forbid it by construction). UltraRAM binding for the KR260 payload
// pools lives in nkl_nic_mem_models.sv (tb_macro_1r1w_ultra), not here.

module tb_macro_1r1w #(
    parameter WIDTH = 256,
    parameter AW    = 11
) (
    output reg  [WIDTH-1:0] QA,
    input  wire [AW-1:0]    AA,
    input  wire             CLKA,
    input  wire             CENA,
    input  wire [AW-1:0]    AB,
    input  wire [WIDTH-1:0] DB,
    input  wire             CLKB,
    input  wire             CENB
);
    reg [WIDTH-1:0] mem [0:(1<<AW)-1];

    always @(posedge CLKA) begin
        if (!CENA)
            QA <= mem[AA];
    end

    always @(posedge CLKB) begin
        if (!CENB)
            mem[AB] <= DB;
    end
endmodule

module tb_payload_256x2048 (
    output wire [255:0]  QA,
    input  wire [10:0]   AA,
    input  wire          CLKA,
    input  wire          CENA,
    input  wire [10:0]   AB,
    input  wire [255:0]  DB,
    input  wire          CLKB,
    input  wire          CENB
);
    tb_macro_1r1w #(.WIDTH(256), .AW(11)) core (
        .QA(QA), .AA(AA), .CLKA(CLKA), .CENA(CENA),
        .AB(AB), .DB(DB), .CLKB(CLKB), .CENB(CENB)
    );
endmodule

module tb_store_9x512 (
    output wire [8:0] QA,
    input  wire [8:0] AA,
    input  wire       CLKA,
    input  wire       CENA,
    input  wire [8:0] AB,
    input  wire [8:0] DB,
    input  wire       CLKB,
    input  wire       CENB
);
    tb_macro_1r1w #(.WIDTH(9), .AW(9)) core (
        .QA(QA), .AA(AA), .CLKA(CLKA), .CENA(CENA),
        .AB(AB), .DB(DB), .CLKB(CLKB), .CENB(CENB)
    );
endmodule
