/*
 * axi_dma_rd_enc: AXI4 AR channel encoder for dma_core read fragments.
 *
 * dma_rd_core's frag_* outputs are already registered and held stable while
 * !frag_rdy_i, so AR signals map directly without adding a redundant stage.
 */

`resetall
`timescale 1ns / 1ps
`default_nettype none

module axi_dma_rd_enc #(
    parameter AXI_DATA_WIDTH = 128,
    parameter AXI_ADDR_WIDTH = 64,
    parameter AXI_ID_WIDTH   = 5,
    parameter RD_PORT_W      = 1,
    parameter TAGS           = 32,
    parameter AR_CACHE       = 4'b1111,
    parameter AR_PROT        = 3'b000,
    parameter W              = AXI_DATA_WIDTH / 8,
    parameter LOG2_W         = $clog2(W),
    parameter TAG_W          = (TAGS <= 1) ? 1 : $clog2(TAGS),
    parameter NWIN_W         = $clog2((4096 / W) + 1)
) (
    input  wire                      frag_vld_i,
    output wire                      frag_rdy_o,
    input  wire [     RD_PORT_W-1:0] frag_port_i,
    input  wire [         TAG_W-1:0] frag_ctag_i,
    input  wire [AXI_ADDR_WIDTH-1:0] frag_addr_i,
    input  wire [        NWIN_W-1:0] frag_nwin_i,

    output wire [  AXI_ID_WIDTH-1:0] m_axi_arid,
    output wire [AXI_ADDR_WIDTH-1:0] m_axi_araddr,
    output wire [               7:0] m_axi_arlen,
    output wire [               2:0] m_axi_arsize,
    output wire [               1:0] m_axi_arburst,
    output wire [               3:0] m_axi_arcache,
    output wire [               2:0] m_axi_arprot,
    output wire                      m_axi_arvalid,
    input  wire                      m_axi_arready
);

wire [9:0] nwin_m1 = {{(10 - NWIN_W){1'b0}}, frag_nwin_i} - 10'd1;

generate
    if (AXI_ID_WIDTH > RD_PORT_W) begin : gen_id_pad
        assign m_axi_arid = {{(AXI_ID_WIDTH - RD_PORT_W){1'b0}}, frag_port_i};
    end else begin : gen_id_eq
        assign m_axi_arid = frag_port_i[AXI_ID_WIDTH-1:0];
    end
endgenerate

assign m_axi_araddr  = frag_addr_i;
assign m_axi_arlen   = nwin_m1[7:0];
assign m_axi_arsize  = LOG2_W[2:0];
assign m_axi_arburst = 2'b01;  // INCR
assign m_axi_arcache = AR_CACHE;
assign m_axi_arprot  = AR_PROT;
assign m_axi_arvalid = frag_vld_i;
assign frag_rdy_o    = m_axi_arready;

endmodule

`default_nettype wire
