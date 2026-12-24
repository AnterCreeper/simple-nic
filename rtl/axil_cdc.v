`timescale 1ns / 1ps
`default_nettype none
// axil_cdc.v — AXI4-Lite clock-domain crossing (host clk -> mac_clk).
//
// Five independent async FIFOs, one per AXI-Lite channel, so AW/W/B/AR/R
// each cross on their own handshake and the slave keeps its native
// independent awready/wready semantics. The narrow channels (B = 2b) ride
// in the same 36-bit FIFO as the wide ones: the padding costs a handful of
// flops and keeps one generated macro in the build.
//
// This replaces the bespoke management bridge that used to poke
// macphy10_top's shell from a mac_clk FSM (write MAC_CTRL when the host
// enable changed, poll MAC_STATUS/PCS_STATUS for the link). The host now
// reaches the GT vendor page, the MAC rows and clause-45 directly, which
// is also what lets the bridge's polled status copies go away.

module axil_cdc #(
    parameter integer ADDR_W = 32
) (
    input  wire                s_clk,
    input  wire                s_rst_n,

    // slave side (host domain)
    input  wire [ADDR_W-1:0]   s_awaddr,
    input  wire                s_awvalid,
    output wire                s_awready,
    input  wire [31:0]         s_wdata,
    input  wire [3:0]          s_wstrb,
    input  wire                s_wvalid,
    output wire                s_wready,
    output wire [1:0]          s_bresp,
    output wire                s_bvalid,
    input  wire                s_bready,
    input  wire [ADDR_W-1:0]   s_araddr,
    input  wire                s_arvalid,
    output wire                s_arready,
    output wire [31:0]         s_rdata,
    output wire [1:0]          s_rresp,
    output wire                s_rvalid,
    input  wire                s_rready,

    input  wire                m_clk,
    input  wire                m_rst_n,

    // master side (mac_clk domain, towards macphy10_top's shell)
    output wire [ADDR_W-1:0]   m_awaddr,
    output wire                m_awvalid,
    input  wire                m_awready,
    output wire [31:0]         m_wdata,
    output wire [3:0]          m_wstrb,
    output wire                m_wvalid,
    input  wire                m_wready,
    input  wire [1:0]          m_bresp,
    input  wire                m_bvalid,
    output wire                m_bready,
    output wire [ADDR_W-1:0]   m_araddr,
    output wire                m_arvalid,
    input  wire                m_arready,
    input  wire [31:0]         m_rdata,
    input  wire [1:0]          m_rresp,
    input  wire                m_rvalid,
    output wire                m_rready
);

    localparam integer FW = 36;

    wire [FW-1:0] aw_out, w_out, b_out, ar_out, r_out;

    // ---- AW: host -> mac ----
    axil_cdc_fifo u_aw (
        .in_clk(s_clk), .in_rst_n(s_rst_n),
        .in_valid(s_awvalid), .in_ready(s_awready),
        .in_data({{(FW-ADDR_W){1'b0}}, s_awaddr}),
        .out_clk(m_clk), .out_rst_n(m_rst_n),
        .out_valid(m_awvalid), .out_ready(m_awready),
        .out_data(aw_out)
    );
    assign m_awaddr = aw_out[ADDR_W-1:0];

    // ---- W: host -> mac ----
    axil_cdc_fifo u_w (
        .in_clk(s_clk), .in_rst_n(s_rst_n),
        .in_valid(s_wvalid), .in_ready(s_wready),
        .in_data({s_wstrb, s_wdata}),
        .out_clk(m_clk), .out_rst_n(m_rst_n),
        .out_valid(m_wvalid), .out_ready(m_wready),
        .out_data(w_out)
    );
    assign {m_wstrb, m_wdata} = w_out;

    // ---- B: mac -> host ----
    axil_cdc_fifo u_b (
        .in_clk(m_clk), .in_rst_n(m_rst_n),
        .in_valid(m_bvalid), .in_ready(m_bready),
        .in_data({{(FW-2){1'b0}}, m_bresp}),
        .out_clk(s_clk), .out_rst_n(s_rst_n),
        .out_valid(s_bvalid), .out_ready(s_bready),
        .out_data(b_out)
    );
    assign s_bresp = b_out[1:0];

    // ---- AR: host -> mac ----
    axil_cdc_fifo u_ar (
        .in_clk(s_clk), .in_rst_n(s_rst_n),
        .in_valid(s_arvalid), .in_ready(s_arready),
        .in_data({{(FW-ADDR_W){1'b0}}, s_araddr}),
        .out_clk(m_clk), .out_rst_n(m_rst_n),
        .out_valid(m_arvalid), .out_ready(m_arready),
        .out_data(ar_out)
    );
    assign m_araddr = ar_out[ADDR_W-1:0];

    // ---- R: mac -> host ----
    axil_cdc_fifo u_r (
        .in_clk(m_clk), .in_rst_n(m_rst_n),
        .in_valid(m_rvalid), .in_ready(m_rready),
        .in_data({m_rresp, m_rdata}),
        .out_clk(s_clk), .out_rst_n(s_rst_n),
        .out_valid(s_rvalid), .out_ready(s_rready),
        .out_data(r_out)
    );
    assign {s_rresp, s_rdata} = r_out;

endmodule
`default_nettype wire
