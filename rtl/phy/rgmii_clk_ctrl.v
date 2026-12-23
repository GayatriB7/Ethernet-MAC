// rtl/phy/rgmii_clk_ctrl.v
// Glitch-Free Tri-Mode RGMII Clock & Enable Controller (Step 3)
// Replaces legacy Clk_ctrl.v, TECH/CLK_DIV2.v (ripple divider), and
// TECH/CLK_SWITCH.v (simulation-only glitchy clock mux).
//
// Speed encoding (matches APB MAC_CTRL[3:2]):
//   2'b00 = 10 Mbps   (2.5 MHz clock enable from 125 MHz)
//   2'b01 = 100 Mbps  (25 MHz clock enable from 125 MHz)
//   2'b10 = 1000 Mbps (125 MHz, enable always 1)
//
// Note: In GENERIC simulation, tx_mac_clk/rx_mac_clk use a behavioral ICG
//       (glitch-free latch-based clock gate). For Xilinx FPGA synthesis,
//       instantiate BUFGCE for gate_tx_clk/gate_rx_clk and BUFGMUX_CTRL for
//       rx_mac_clk loopback mux.

module rgmii_clk_ctrl #(
    parameter TARGET = "GENERIC"
)(
    input  wire       rst_n,
    input  wire       gtx_clk_125m,
    input  wire       gtx_clk90_125m,
    input  wire       rgmii_rxc,
    input  wire [1:0] speed,
    input  wire       loopback_int_en,
    input  wire       gate_tx_clk,      // 1 = pause TX MAC clock (Power-Down)
    input  wire       gate_rx_clk,      // 1 = pause RX MAC clock (Power-Down)
    output wire       tx_mac_clk,
    output reg        tx_clk_en,
    output wire       rx_mac_clk,
    output reg        rx_clk_en,
    output wire       rgmii_txc
);
    //----------------------------------------------------------
    // Glitch-free clock-gate latch (standard ICG behavior)
    // Latch captures enable while clock is LOW so output never glitches.
    //----------------------------------------------------------
    reg tx_gate_lat;
    reg rx_gate_lat;
    wire rx_clk_src;

    assign rx_clk_src = loopback_int_en ? gtx_clk_125m : rgmii_rxc;

    always @(*) begin
        if (!gtx_clk_125m)
            tx_gate_lat = ~gate_tx_clk;
    end
    assign tx_mac_clk = gtx_clk_125m & tx_gate_lat;

    always @(*) begin
        if (!rx_clk_src)
            rx_gate_lat = ~gate_rx_clk;
    end
    assign rx_mac_clk = rx_clk_src & rx_gate_lat;

    // 90-degree phase-shifted RGMII TX clock output (center-aligned DDR)
    // Also gated during power-down when gate_tx_clk is asserted.
    reg txc_gate_lat;
    always @(*) begin
        if (!gtx_clk90_125m)
            txc_gate_lat = ~gate_tx_clk;
    end
    assign rgmii_txc = gtx_clk90_125m & txc_gate_lat;

    //----------------------------------------------------------
    // Synchronous clock-enable dividers (zero ripple clocks!)
    //   1000M (2'b10): div = 0  -> 125 MHz
    //    100M (2'b01): div = 4  ->  25 MHz
    //     10M (2'b00): div = 49 -> 2.5 MHz
    //----------------------------------------------------------
    reg [5:0] tx_div_cnt;
    reg [5:0] rx_div_cnt;
    reg [5:0] tx_div_limit;
    reg [5:0] rx_div_limit;

    // 2-FF sync speed into rx_clk_src domain for safe dynamic switching
    (* ASYNC_REG = "TRUE" *) reg [1:0] speed_rx_sync1, speed_rx_sync2;

    always @(posedge rx_clk_src or negedge rst_n) begin
        if (!rst_n) begin
            speed_rx_sync1 <= 2'b10;
            speed_rx_sync2 <= 2'b10;
        end else begin
            speed_rx_sync1 <= speed;
            speed_rx_sync2 <= speed_rx_sync1;
        end
    end

    always @(*) begin
        case (speed)
            2'b00:   tx_div_limit = 6'd49; // 10 Mbps
            2'b01:   tx_div_limit = 6'd4;  // 100 Mbps
            default: tx_div_limit = 6'd0;  // 1000 Mbps
        endcase
    end

    always @(*) begin
        case (speed_rx_sync2)
            2'b00:   rx_div_limit = 6'd49; // 10 Mbps
            2'b01:   rx_div_limit = 6'd4;  // 100 Mbps
            default: rx_div_limit = 6'd0;  // 1000 Mbps
        endcase
    end

    always @(posedge gtx_clk_125m or negedge rst_n) begin
        if (!rst_n) begin
            tx_div_cnt <= 6'd0;
            tx_clk_en  <= 1'b1;
        end else if (tx_div_cnt >= tx_div_limit) begin
            tx_div_cnt <= 6'd0;
            tx_clk_en  <= 1'b1;
        end else begin
            tx_div_cnt <= tx_div_cnt + 6'd1;
            tx_clk_en  <= 1'b0;
        end
    end

    always @(posedge rx_clk_src or negedge rst_n) begin
        if (!rst_n) begin
            rx_div_cnt <= 6'd0;
            rx_clk_en  <= 1'b1;
        end else if (rx_div_cnt >= rx_div_limit) begin
            rx_div_cnt <= 6'd0;
            rx_clk_en  <= 1'b1;
        end else begin
            rx_div_cnt <= rx_div_cnt + 6'd1;
            rx_clk_en  <= 1'b0;
        end
    end

endmodule
