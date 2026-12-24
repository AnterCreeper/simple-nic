`timescale 1ns / 1ps
`default_nettype none
// nkl_nic_mem_models.sv — named memory-macro wrappers for the KR260 NIC
// pipeline: 64b ebuf/ibuf payload pools and the stream-sync-fifo macro
// stores. The adapter seams cannot pass parameters (schema allows only
// wire connections), so each configuration gets a named wrapper:
//
//   nkl_payload_64x2048  packet buffer payload pool, 64 bit x 2048
//                        (128 blocks x 16 words, 16 KiB)
//                        (256 blocks x 16 words, 32 KiB)
//   nkl_fifo_8x256       queue FIFO store, 8 bit x 256 (free-block pool)
//   nkl_fifo_472x256     queue FIFO store, 472 bit x 256 (ibuf PHV queue)
//   nkl_fifo_64x256      queue FIFO store, 64 bit x 256 (ebuf seal queue)
//   nkl_fifo_96x16       queue FIFO store, 96 bit x 16 (RX mover free
//                        buffer records {cookie, addr})
//   nkl_fifo_128x8       queue FIFO store, 128 bit x 8 (CQ engine
//                        completion record staging)
//
// Port shape matches the memory adapter template (active-low chip
// enables); base macro = tb_macro_1r1w (rtl/). The two
// payload-pool wrappers bind their arrays to UltraRAM via
// tb_macro_1r1w_ultra (ram_style="ultra"): 64x4096 exactly fills one
// URAM288 (4K x 72), single clock by construction (CLKA/CLKB tied at the
// parent). FIFO wrappers stay on the plain macro and let Vivado pick
// BRAM/LUTRAM.

// tb_macro_1r1w_ultra — same fixed-1R1W contract as tb_macro_1r1w, with
// the array bound to UltraRAM. URAM288 has no output reset and no INIT;
// the payload pools need neither (buffer seams initialize by construction).
module tb_macro_1r1w_ultra #(
    parameter WIDTH = 64,
    parameter AW    = 12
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
    (* ram_style = "ultra" *) reg [WIDTH-1:0] mem [0:(1<<AW)-1];

    always @(posedge CLKA) begin
        if (!CENA)
            QA <= mem[AA];
    end

    always @(posedge CLKB) begin
        if (!CENB)
            mem[AB] <= DB;
    end
endmodule


// 128b x 2048 payload pool for the 128-bit buffer geometry: 256 blocks x
// 8 words x 128b = 32 KiB, the same capacity and the same 128 B block as
// the 64b x 4096 pool, so the movers' window geometry is unchanged. Two
// URAM288 columns wide.
module nkl_payload_128x2048 (
    output wire [127:0] QA,
    input  wire [10:0]  AA,
    input  wire         CLKA,
    input  wire         CENA,
    input  wire [10:0]  AB,
    input  wire [127:0] DB,
    input  wire         CLKB,
    input  wire         CENB
);
    tb_macro_1r1w_ultra #(.WIDTH(128), .AW(11)) core (
        .QA(QA), .AA(AA), .CLKA(CLKA), .CENA(CENA),
        .AB(AB), .DB(DB), .CLKB(CLKB), .CENB(CENB)
    );
endmodule

module nkl_fifo_8x256 (
    output wire [7:0]    QA,
    input  wire [7:0]    AA,
    input  wire          CLKA,
    input  wire          CENA,
    input  wire [7:0]    AB,
    input  wire [7:0]    DB,
    input  wire          CLKB,
    input  wire          CENB
);
    tb_macro_1r1w #(.WIDTH(8), .AW(8)) core (
        .QA(QA), .AA(AA), .CLKA(CLKA), .CENA(CENA),
        .AB(AB), .DB(DB), .CLKB(CLKB), .CENB(CENB)
    );
endmodule

module nkl_fifo_472x256 (
    output wire [471:0]  QA,
    input  wire [7:0]    AA,
    input  wire          CLKA,
    input  wire          CENA,
    input  wire [7:0]    AB,
    input  wire [471:0]  DB,
    input  wire          CLKB,
    input  wire          CENB
);
    tb_macro_1r1w #(.WIDTH(472), .AW(8)) core (
        .QA(QA), .AA(AA), .CLKA(CLKA), .CENA(CENA),
        .AB(AB), .DB(DB), .CLKB(CLKB), .CENB(CENB)
    );
endmodule

module nkl_fifo_64x256 (
    output wire [63:0]   QA,
    input  wire [7:0]    AA,
    input  wire          CLKA,
    input  wire          CENA,
    input  wire [7:0]    AB,
    input  wire [63:0]   DB,
    input  wire          CLKB,
    input  wire          CENB
);
    tb_macro_1r1w #(.WIDTH(64), .AW(8)) core (
        .QA(QA), .AA(AA), .CLKA(CLKA), .CENA(CENA),
        .AB(AB), .DB(DB), .CLKB(CLKB), .CENB(CENB)
    );
endmodule

module nkl_fifo_128x256 (
    output wire [127:0]  QA,
    input  wire [7:0]    AA,
    input  wire          CLKA,
    input  wire          CENA,
    input  wire [7:0]    AB,
    input  wire [127:0]  DB,
    input  wire          CLKB,
    input  wire          CENB
);
    tb_macro_1r1w #(.WIDTH(128), .AW(8)) core (
        .QA(QA), .AA(AA), .CLKA(CLKA), .CENA(CENA),
        .AB(AB), .DB(DB), .CLKB(CLKB), .CENB(CENB)
    );
endmodule

module nkl_fifo_128x512 (
    output wire [127:0]  QA,
    input  wire [8:0]    AA,
    input  wire          CLKA,
    input  wire          CENA,
    input  wire [8:0]    AB,
    input  wire [127:0]  DB,
    input  wire          CLKB,
    input  wire          CENB
);
    tb_macro_1r1w #(.WIDTH(128), .AW(9)) core (
        .QA(QA), .AA(AA), .CLKA(CLKA), .CENA(CENA),
        .AB(AB), .DB(DB), .CLKB(CLKB), .CENB(CENB)
    );
endmodule
