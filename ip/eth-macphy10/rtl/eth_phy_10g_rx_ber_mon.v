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
 * 10G Ethernet PHY BER monitor
 */
module eth_phy_10g_rx_ber_mon #
(
    parameter HDR_WIDTH = 2,
    parameter COUNT_125US = 125000/6.4
)
(
    input  wire                  clk,
    input  wire                  rst,

    /*
     * SERDES interface
     */
    input  wire [HDR_WIDTH-1:0]  serdes_rx_hdr,

    /*
     * Status
     */
    output wire                  rx_high_ber,

    // siliconaio local addition: running invalid-header count of the
    // current 125 us window, for the diagnostic window counter
    output wire [3:0]            rx_ber_count,
    // siliconaio local addition: one-cycle invalid-header event for the
    // clause-45 3.33.13:8 cumulative BER counter
    output wire                  rx_ber_bad_sh
);

// bus width assertions
initial begin
    if (HDR_WIDTH != 2) begin
        $error("Error: HDR_WIDTH must be 2");
        $finish;
    end
end

parameter COUNT_WIDTH = $clog2($rtoi(COUNT_125US));

localparam [1:0]
    SYNC_DATA = 2'b10,
    SYNC_CTRL = 2'b01;

reg [COUNT_WIDTH-1:0] time_count_reg = COUNT_125US, time_count_next;
reg [3:0] ber_count_reg = 4'd0, ber_count_next;

reg rx_high_ber_reg = 1'b0, rx_high_ber_next;
reg rx_ber_bad_sh_reg = 1'b0;
// One-shot window-saturation flag: 49.2.14.2 caps BER_BAD_SH entries at
// 16 per 125 us window, so the clause-45 BER counter (3.33.13:8) must not
// advance more than 16 times between window resets.
reg ber_window_full = 1'b0, ber_window_full_next;

assign rx_high_ber = rx_high_ber_reg;
assign rx_ber_count = ber_count_reg;
assign rx_ber_bad_sh = rx_ber_bad_sh_reg;

always @* begin
    rx_ber_bad_sh_reg = 1'b0;
    ber_window_full_next = ber_window_full;
    if (time_count_reg > 0) begin
        time_count_next = time_count_reg-1;
    end else begin
        time_count_next = time_count_reg;
    end
    ber_count_next = ber_count_reg;

    rx_high_ber_next = rx_high_ber_reg;

    if (serdes_rx_hdr == SYNC_CTRL || serdes_rx_hdr == SYNC_DATA) begin
        // valid header
        if (ber_count_reg != 4'd15) begin
            if (time_count_reg == 0) begin
                rx_high_ber_next = 1'b0;
            end
        end
    end else begin
        // invalid header -> BER_BAD_SH entry. 49.2.14.2 caps these at
        // 16 per 125 us window; once the window counter saturates, stop
        // emitting the clause-45 BER event until the next window.
        if (!ber_window_full) begin
            rx_ber_bad_sh_reg = 1'b1;
            if (ber_count_reg == 4'd15) begin
                rx_high_ber_next     = 1'b1;
                ber_window_full_next = 1'b1;
            end else begin
                ber_count_next = ber_count_reg + 1;
                if (time_count_reg == 0) begin
                    rx_high_ber_next = 1'b0;
                end
            end
        end
    end
    if (time_count_reg == 0) begin
        // 125 us timer expired
        ber_count_next       = 4'd0;
        ber_window_full_next = 1'b0;
        time_count_next      = COUNT_125US;
    end
end

always @(posedge clk) begin
    time_count_reg   <= time_count_next;
    ber_count_reg    <= ber_count_next;
    rx_high_ber_reg  <= rx_high_ber_next;
    ber_window_full  <= ber_window_full_next;

    if (rst) begin
        time_count_reg  <= COUNT_125US;
        ber_count_reg   <= 4'd0;
        rx_high_ber_reg <= 1'b0;
        ber_window_full <= 1'b0;
    end
end

endmodule

`resetall
