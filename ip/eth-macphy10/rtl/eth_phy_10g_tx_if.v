/*

Copyright (c) 2018 Alex Forencich

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.

*/

// Language: Verilog 2001

`resetall
`timescale 1ns / 1ps
`default_nettype none

/*
 * 10G Ethernet PHY TX IF
 */
module eth_phy_10g_tx_if #
(
    parameter DATA_WIDTH = 64,
    parameter HDR_WIDTH = 2,
    parameter BIT_REVERSE = 0,
    parameter SCRAMBLER_DISABLE = 0,
    parameter PRBS31_ENABLE = 0,
    parameter SERDES_PIPELINE = 0
)
(
    input  wire                  clk,
    input  wire                  rst,

    /*
     * 10GBASE-R encoded interface
     */
    input  wire [DATA_WIDTH-1:0] encoded_tx_data,
    input  wire [HDR_WIDTH-1:0]  encoded_tx_hdr,

    /*
     * SERDES interface
     */
    output wire [DATA_WIDTH-1:0] serdes_tx_data,
    output wire [HDR_WIDTH-1:0]  serdes_tx_hdr,

    /*
     * Configuration
     */
    input  wire                  cfg_tx_prbs31_enable,
    input  wire                  cfg_tx_prbs9_enable,
    input  wire                  cfg_tx_tp_enable,
    input  wire                  cfg_tp_sel,
    input  wire                  cfg_tp_data_sel,
    input  wire [57:0]           cfg_tp_seed_a,
    input  wire [57:0]           cfg_tp_seed_b
);

// bus width assertions
initial begin
    if (DATA_WIDTH != 64) begin
        $error("Error: Interface width must be 64");
        $finish;
    end

    if (HDR_WIDTH != 2) begin
        $error("Error: HDR_WIDTH must be 2");
        $finish;
    end
end

localparam [1:0]
    SYNC_CTRL = 2'b01;

localparam [DATA_WIDTH-1:0]
    PR_DATA_LF = 64'h0100_0000_0100_0055;

reg [57:0] scrambler_state_reg = {58{1'b1}};
wire [57:0] scrambler_state;
wire [57:0] scrambler_state_in;
wire [DATA_WIDTH-1:0] scrambler_data_in;
wire [DATA_WIDTH-1:0] scrambled_data;

reg [30:0] prbs31_state_reg = 31'h7fffffff;
wire [30:0] prbs31_state;
wire [DATA_WIDTH+HDR_WIDTH-1:0] prbs31_data;

reg [8:0] prbs9_state_reg = 9'h1ff;
wire [8:0] prbs9_state;
wire [DATA_WIDTH+HDR_WIDTH-1:0] prbs9_data;

// Square wave (49.2.8): n = 8 (8 ones followed by 8 zeros, period 16).
// 66 mod 16 = 2, so the starting phase advances by 2 bits each block.
reg [3:0] sq_phase_reg = 4'd0;
wire [DATA_WIDTH+HDR_WIDTH-1:0] sq_block;

// Pseudo-random (49.2.8): reload Seed A, ~Seed A, Seed B, ~Seed B every 128 blocks.
reg [6:0] pr_blk_cnt_reg = 7'd0;
reg [1:0] pr_seed_phase_reg = 2'd0;

wire pr_tp_active   = cfg_tx_tp_enable && !cfg_tp_sel;
wire sq_tp_active   = cfg_tx_tp_enable &&  cfg_tp_sel;
wire prbs31_active  = !cfg_tx_tp_enable && PRBS31_ENABLE && cfg_tx_prbs31_enable;
wire prbs9_active   = !cfg_tx_tp_enable && !prbs31_active && PRBS31_ENABLE && cfg_tx_prbs9_enable;

// IEEE 45.2.3.17/18 place S0 in seed bit 0 and S57 in seed bit 57;
// lfsr.v with REVERSE=1 maps state_in[57] to S0 and state_in[0] to S57.
wire [57:0] seed_a_rev;
wire [57:0] seed_b_rev;

wire [57:0] pr_seed_base = pr_seed_phase_reg[1] ? seed_b_rev : seed_a_rev;
wire [57:0] pr_seed_load = pr_seed_phase_reg[0] ? ~pr_seed_base : pr_seed_base;
wire [DATA_WIDTH-1:0] pr_data_base = cfg_tp_data_sel ? {DATA_WIDTH{1'b0}} : PR_DATA_LF;
wire [DATA_WIDTH-1:0] pr_data_in = pr_seed_phase_reg[0] ? ~pr_data_base : pr_data_base;

assign scrambler_data_in  = pr_tp_active ? pr_data_in : encoded_tx_data;
assign scrambler_state_in = (pr_tp_active && (pr_blk_cnt_reg == 7'd0)) ? pr_seed_load : scrambler_state_reg;

reg [DATA_WIDTH-1:0] serdes_tx_data_reg = {DATA_WIDTH{1'b0}};
reg [HDR_WIDTH-1:0] serdes_tx_hdr_reg = {HDR_WIDTH{1'b0}};

wire [DATA_WIDTH-1:0] serdes_tx_data_int;
wire [HDR_WIDTH-1:0]  serdes_tx_hdr_int;

generate
    genvar n;

    if (BIT_REVERSE) begin
        for (n = 0; n < DATA_WIDTH; n = n + 1) begin
            assign serdes_tx_data_int[n] = serdes_tx_data_reg[DATA_WIDTH-n-1];
        end

        for (n = 0; n < HDR_WIDTH; n = n + 1) begin
            assign serdes_tx_hdr_int[n] = serdes_tx_hdr_reg[HDR_WIDTH-n-1];
        end
    end else begin
        assign serdes_tx_data_int = serdes_tx_data_reg;
        assign serdes_tx_hdr_int = serdes_tx_hdr_reg;
    end

    for (n = 0; n < 58; n = n + 1) begin : seed_bit_rev
        assign seed_a_rev[n] = cfg_tp_seed_a[57-n];
        assign seed_b_rev[n] = cfg_tp_seed_b[57-n];
    end

    for (n = 0; n < DATA_WIDTH+HDR_WIDTH; n = n + 1) begin : sq_wave_gen
        wire [3:0] sq_bit_phase = sq_phase_reg + (n % 16);
        assign sq_block[n] = ~sq_bit_phase[3];
    end

    if (SERDES_PIPELINE > 0) begin
        (* srl_style = "register" *)
        reg [DATA_WIDTH-1:0] serdes_tx_data_pipe_reg[SERDES_PIPELINE-1:0];
        (* srl_style = "register" *)
        reg [HDR_WIDTH-1:0]  serdes_tx_hdr_pipe_reg[SERDES_PIPELINE-1:0];

        for (n = 0; n < SERDES_PIPELINE; n = n + 1) begin
            initial begin
                serdes_tx_data_pipe_reg[n] <= {DATA_WIDTH{1'b0}};
                serdes_tx_hdr_pipe_reg[n] <= {HDR_WIDTH{1'b0}};
            end

            always @(posedge clk) begin
                serdes_tx_data_pipe_reg[n] <= n == 0 ? serdes_tx_data_int : serdes_tx_data_pipe_reg[n-1];
                serdes_tx_hdr_pipe_reg[n] <= n == 0 ? serdes_tx_hdr_int : serdes_tx_hdr_pipe_reg[n-1];
            end
        end

        assign serdes_tx_data = serdes_tx_data_pipe_reg[SERDES_PIPELINE-1];
        assign serdes_tx_hdr = serdes_tx_hdr_pipe_reg[SERDES_PIPELINE-1];
    end else begin
        assign serdes_tx_data = serdes_tx_data_int;
        assign serdes_tx_hdr = serdes_tx_hdr_int;
    end

endgenerate

lfsr #(
    .LFSR_WIDTH(58),
    .LFSR_POLY(58'h8000000001),
    .LFSR_CONFIG("FIBONACCI"),
    .LFSR_FEED_FORWARD(0),
    .REVERSE(1),
    .DATA_WIDTH(DATA_WIDTH),
    .STYLE("AUTO")
)
scrambler_inst (
    .data_in(scrambler_data_in),
    .state_in(scrambler_state_in),
    .data_out(scrambled_data),
    .state_out(scrambler_state)
);

lfsr #(
    .LFSR_WIDTH(31),
    .LFSR_POLY(31'h10000001),
    .LFSR_CONFIG("FIBONACCI"),
    .LFSR_FEED_FORWARD(0),
    .REVERSE(1),
    .DATA_WIDTH(DATA_WIDTH+HDR_WIDTH),
    .STYLE("AUTO")
)
prbs31_gen_inst (
    .data_in({DATA_WIDTH+HDR_WIDTH{1'b0}}),
    .state_in(prbs31_state_reg),
    .data_out(prbs31_data),
    .state_out(prbs31_state)
);

// PRBS9 (IEEE 68.6.1 / ITU-T O.153): x^9 + x^5 + 1, non-inverted, period 511.
lfsr #(
    .LFSR_WIDTH(9),
    .LFSR_POLY(9'h021),
    .LFSR_CONFIG("FIBONACCI"),
    .LFSR_FEED_FORWARD(0),
    .REVERSE(1),
    .DATA_WIDTH(DATA_WIDTH+HDR_WIDTH),
    .STYLE("AUTO")
)
prbs9_gen_inst (
    .data_in({DATA_WIDTH+HDR_WIDTH{1'b0}}),
    .state_in(prbs9_state_reg),
    .data_out(prbs9_data),
    .state_out(prbs9_state)
);

always @(posedge clk) begin
    if (rst) begin
        scrambler_state_reg <= {58{1'b1}};
    end else begin
        scrambler_state_reg <= scrambler_state;
    end
end

always @(posedge clk) begin
    if (rst || !sq_tp_active) begin
        sq_phase_reg <= 4'd0;
    end else begin
        sq_phase_reg <= sq_phase_reg + 4'd2;
    end
end

always @(posedge clk) begin
    if (rst || !pr_tp_active) begin
        pr_blk_cnt_reg    <= 7'd0;
        pr_seed_phase_reg <= 2'd0;
    end else if (pr_blk_cnt_reg == 7'd127) begin
        pr_blk_cnt_reg    <= 7'd0;
        pr_seed_phase_reg <= pr_seed_phase_reg + 2'd1;
    end else begin
        pr_blk_cnt_reg <= pr_blk_cnt_reg + 7'd1;
    end
end

always @(posedge clk) begin
    if (prbs31_active) begin
        prbs31_state_reg <= prbs31_state;
    end
end

always @(posedge clk) begin
    if (rst || !prbs9_active) begin
        prbs9_state_reg <= 9'h1ff;
    end else begin
        prbs9_state_reg <= prbs9_state;
    end
end

// IEEE 45.2.3.19 TX priority: 3.42.3 (sq/pseudo-random) > 3.42.4 (PRBS31) > 3.42.6 (PRBS9) > normal.
always @(posedge clk) begin
    if (sq_tp_active) begin
        serdes_tx_data_reg <= sq_block[DATA_WIDTH+HDR_WIDTH-1:HDR_WIDTH];
        serdes_tx_hdr_reg  <= sq_block[HDR_WIDTH-1:0];
    end else if (pr_tp_active) begin
        serdes_tx_data_reg <= scrambled_data;
        serdes_tx_hdr_reg  <= SYNC_CTRL;
    end else if (prbs31_active) begin
        serdes_tx_data_reg <= ~prbs31_data[DATA_WIDTH+HDR_WIDTH-1:HDR_WIDTH];
        serdes_tx_hdr_reg  <= ~prbs31_data[HDR_WIDTH-1:0];
    end else if (prbs9_active) begin
        serdes_tx_data_reg <= prbs9_data[DATA_WIDTH+HDR_WIDTH-1:HDR_WIDTH];
        serdes_tx_hdr_reg  <= prbs9_data[HDR_WIDTH-1:0];
    end else begin
        serdes_tx_data_reg <= SCRAMBLER_DISABLE ? encoded_tx_data : scrambled_data;
        serdes_tx_hdr_reg  <= encoded_tx_hdr;
    end
end

endmodule

`resetall
