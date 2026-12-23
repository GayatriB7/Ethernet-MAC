// rtl/phy/rgmii_phy_if.v
// 4-bit DDR RGMII PHY Interface with Internal Loopback Mux (Step 3)
// Replaces legacy OpenCores Phy_int.v (fixes line 139 !MTxD_dl1 bug by full replacement).
//
// IEEE 802.3 / RGMII v2.0 DDR Mapping:
//   TX rising edge  : rgmii_txd = txd_nibble_lo[3:0], rgmii_tx_ctl = tx_en
//   TX falling edge : rgmii_txd = txd_nibble_hi[3:0], rgmii_tx_ctl = tx_en ^ tx_er
//   RX rising edge  : rxd_lo[3:0] = rgmii_rxd, rx_dv        = rgmii_rx_ctl
//   RX falling edge : rxd_hi[3:0] = rgmii_rxd, rx_dv^rx_er  = rgmii_rx_ctl
//
// Internal loopback (loopback_int_en == 1):
//   - Loops mac_gmii_txd / mac_gmii_tx_en directly to mac_gmii_rxd / mac_gmii_rx_dv
//   - Forces mac_gmii_rx_er = 1'b0
//   - Quietly clamps external rgmii_txd = 4'h0 and rgmii_tx_ctl = 1'b0
//
// Note: In 10M/100M modes (speed != 2'b10), each byte is transmitted as two
//       consecutive nibbles (low nibble then high nibble duplicated on both DDR
//       edges per RGMII v2.0). At 1000M (speed == 2'b10), full 8-bit GMII maps
//       to rising (bits [3:0]) and falling (bits [7:4]) DDR edges each clock cycle.

module rgmii_phy_if #(
    parameter TARGET = "GENERIC"
)(
    input  wire       rst_tx_n,
    input  wire       rst_rx_n,
    input  wire [1:0] speed,             // 2'b00=10M, 2'b01=100M, 2'b10=1G
    input  wire       loopback_int_en,
    // Clocks (from rgmii_clk_ctrl)
    input  wire       mac_gmii_tx_clk,
    input  wire       mac_gmii_tx_clk_en,
    input  wire       mac_gmii_rx_clk,
    input  wire       mac_gmii_rx_clk_en,
    // MAC-side GMII interface
    input  wire [7:0] mac_gmii_txd,
    input  wire       mac_gmii_tx_en,
    input  wire       mac_gmii_tx_er,
    output wire [7:0] mac_gmii_rxd,
    output wire       mac_gmii_rx_dv,
    output wire       mac_gmii_rx_er,
    // External RGMII DDR pins
    output wire [3:0] rgmii_txd,
    output wire       rgmii_tx_ctl,
    input  wire [3:0] rgmii_rxd,
    input  wire       rgmii_rx_ctl
);
    //----------------------------------------------------------
    // TX DDR serialization (1G = full byte DDR, 10/100M = nibble pair)
    //----------------------------------------------------------
    reg       tx_odd_nibble;
    reg [3:0] tx_d1;
    reg [3:0] tx_d2;
    reg       tx_ctl1;
    reg       tx_ctl2;

    always @(posedge mac_gmii_tx_clk or negedge rst_tx_n) begin
        if (!rst_tx_n) begin
            tx_odd_nibble <= 1'b0;
        end else if (speed != 2'b10 && mac_gmii_tx_clk_en) begin
            if (mac_gmii_tx_en)
                tx_odd_nibble <= ~tx_odd_nibble;
            else
                tx_odd_nibble <= 1'b0;
        end else if (speed == 2'b10) begin
            tx_odd_nibble <= 1'b0;
        end
    end

    always @(*) begin
        if (loopback_int_en) begin
            // Quiet external RGMII pins during internal loopback
            tx_d1   = 4'h0;
            tx_d2   = 4'h0;
            tx_ctl1 = 1'b0;
            tx_ctl2 = 1'b0;
        end else if (speed == 2'b10) begin
            // 1000 Mbps: low nibble on rising edge, high nibble on falling edge
            tx_d1   = mac_gmii_txd[3:0];
            tx_d2   = mac_gmii_txd[7:4];
            tx_ctl1 = mac_gmii_tx_en;
            tx_ctl2 = mac_gmii_tx_en ^ mac_gmii_tx_er;
        end else begin
            // 10/100 Mbps: duplicate active nibble on both DDR edges
            tx_d1   = tx_odd_nibble ? mac_gmii_txd[7:4] : mac_gmii_txd[3:0];
            tx_d2   = tx_odd_nibble ? mac_gmii_txd[7:4] : mac_gmii_txd[3:0];
            tx_ctl1 = mac_gmii_tx_en;
            tx_ctl2 = mac_gmii_tx_en ^ mac_gmii_tx_er;
        end
    end

    ssio_ddr_out #(
        .TARGET (TARGET),
        .WIDTH  (4)
    ) u_rgmii_txd_ddr (
        .clk      (mac_gmii_tx_clk),
        .input_d1 (tx_d1),
        .input_d2 (tx_d2),
        .output_q (rgmii_txd)
    );

    ssio_ddr_out #(
        .TARGET (TARGET),
        .WIDTH  (1)
    ) u_rgmii_tx_ctl_ddr (
        .clk      (mac_gmii_tx_clk),
        .input_d1 (tx_ctl1),
        .input_d2 (tx_ctl2),
        .output_q (rgmii_tx_ctl)
    );

    //----------------------------------------------------------
    // RX DDR deserialization
    //----------------------------------------------------------
    wire [3:0] rx_d1;
    wire [3:0] rx_d2;
    wire       rx_ctl1;
    wire       rx_ctl2;

    ssio_ddr_in #(
        .TARGET (TARGET),
        .WIDTH  (4)
    ) u_rgmii_rxd_ddr (
        .clk       (mac_gmii_rx_clk),
        .input_d   (rgmii_rxd),
        .output_q1 (rx_d1),
        .output_q2 (rx_d2)
    );

    ssio_ddr_in #(
        .TARGET (TARGET),
        .WIDTH  (1)
    ) u_rgmii_rx_ctl_ddr (
        .clk       (mac_gmii_rx_clk),
        .input_d   (rgmii_rx_ctl),
        .output_q1 (rx_ctl1),
        .output_q2 (rx_ctl2)
    );

    // 10/100 Mbps nibble-to-byte reassembly
    reg [3:0] rx_lo_nibble;
    reg       rx_odd_nibble;
    reg [7:0] rx_byte_10_100;
    reg       rx_dv_10_100;
    reg       rx_er_10_100;

    always @(posedge mac_gmii_rx_clk or negedge rst_rx_n) begin
        if (!rst_rx_n) begin
            rx_lo_nibble   <= 4'h0;
            rx_odd_nibble  <= 1'b0;
            rx_byte_10_100 <= 8'h00;
            rx_dv_10_100   <= 1'b0;
            rx_er_10_100   <= 1'b0;
        end else if (speed != 2'b10 && mac_gmii_rx_clk_en) begin
            if (rx_ctl1) begin
                if (!rx_odd_nibble) begin
                    rx_lo_nibble  <= rx_d1;
                    rx_odd_nibble <= 1'b1;
                    rx_dv_10_100  <= 1'b0;
                    rx_er_10_100  <= rx_ctl1 ^ rx_ctl2;
                end else begin
                    rx_byte_10_100 <= {rx_d1, rx_lo_nibble};
                    rx_odd_nibble  <= 1'b0;
                    rx_dv_10_100   <= 1'b1;
                    rx_er_10_100   <= rx_er_10_100 | (rx_ctl1 ^ rx_ctl2);
                end
            end else begin
                rx_odd_nibble <= 1'b0;
                rx_dv_10_100  <= 1'b0;
                rx_er_10_100  <= 1'b0;
            end
        end else if (speed == 2'b10) begin
            rx_odd_nibble <= 1'b0;
            rx_dv_10_100  <= 1'b0;
            rx_er_10_100  <= 1'b0;
        end
    end

    //----------------------------------------------------------
    // Internal loopback mux -> MAC RX GMII interface
    //----------------------------------------------------------
    wire [7:0] ext_rxd;
    wire       ext_rx_dv;
    wire       ext_rx_er;

    assign ext_rxd   = (speed == 2'b10) ? {rx_d2, rx_d1} : rx_byte_10_100;
    assign ext_rx_dv = (speed == 2'b10) ? rx_ctl1         : rx_dv_10_100;
    assign ext_rx_er = (speed == 2'b10) ? (rx_ctl1 ^ rx_ctl2) : rx_er_10_100;

    assign mac_gmii_rxd   = loopback_int_en ? mac_gmii_txd   : ext_rxd;
    assign mac_gmii_rx_dv = loopback_int_en ? mac_gmii_tx_en : ext_rx_dv;
    assign mac_gmii_rx_er = loopback_int_en ? 1'b0           : ext_rx_er;

endmodule
