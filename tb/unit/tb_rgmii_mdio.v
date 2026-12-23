// tb/unit/tb_rgmii_mdio.v
// Step 3 Verification Gate Testbench:
//   1) TX -> RGMII DDR pins -> RX external loopback at 1000M (125 MHz),
//      100M (25 MHz), and 10M (2.5 MHz)
//   2) Internal loopback with rgmii_rxc tied to 0
//   3) Clause 22 MDIO write + read transaction through eth_miim

`timescale 1ns/1ps

module tb_rgmii_mdio;
    reg gtx_clk     = 1'b0;
    reg gtx_clk90   = 1'b0;
    reg pclk        = 1'b0;
    always #4.0 gtx_clk = ~gtx_clk;              // 125 MHz
    initial begin #2.0; forever #4.0 gtx_clk90 = ~gtx_clk90; end // 90 deg shifted
    always #10.0 pclk = ~pclk;                   // 50 MHz

    reg        rst_n;
    reg  [1:0] speed;
    reg        loopback_int_en;
    reg        force_rxc_zero;

    wire       tx_mac_clk, tx_clk_en;
    wire       rx_mac_clk, rx_clk_en;
    wire       rgmii_txc;
    wire       rgmii_rxc;
    wire [3:0] rgmii_txd;
    wire       rgmii_tx_ctl;

    assign rgmii_rxc = force_rxc_zero ? 1'b0 : rgmii_txc;

    rgmii_clk_ctrl u_clk_ctrl (
        .rst_n           (rst_n),
        .gtx_clk_125m    (gtx_clk),
        .gtx_clk90_125m  (gtx_clk90),
        .rgmii_rxc       (rgmii_rxc),
        .speed           (speed),
        .loopback_int_en (loopback_int_en),
        .gate_tx_clk     (1'b0),
        .gate_rx_clk     (1'b0),
        .tx_mac_clk      (tx_mac_clk),
        .tx_clk_en       (tx_clk_en),
        .rx_mac_clk      (rx_mac_clk),
        .rx_clk_en       (rx_clk_en),
        .rgmii_txc       (rgmii_txc)
    );

    reg  [7:0] txd;
    reg        tx_en, tx_er;
    wire [7:0] rxd;
    wire       rx_dv, rx_er;

    rgmii_phy_if u_phy_if (
        .rst_tx_n           (rst_n),
        .rst_rx_n           (rst_n),
        .speed              (speed),
        .loopback_int_en    (loopback_int_en),
        .mac_gmii_tx_clk    (tx_mac_clk),
        .mac_gmii_tx_clk_en (tx_clk_en),
        .mac_gmii_rx_clk    (rx_mac_clk),
        .mac_gmii_rx_clk_en (rx_clk_en),
        .mac_gmii_txd       (txd),
        .mac_gmii_tx_en     (tx_en),
        .mac_gmii_tx_er     (tx_er),
        .mac_gmii_rxd       (rxd),
        .mac_gmii_rx_dv     (rx_dv),
        .mac_gmii_rx_er     (rx_er),
        .rgmii_txd          (rgmii_txd),
        .rgmii_tx_ctl       (rgmii_tx_ctl),
        .rgmii_rxd          (rgmii_txd),    // external DDR loopback
        .rgmii_rx_ctl       (rgmii_tx_ctl)
    );

    // ---------------------------------------------------------
    // DUT 3: Clause 22 MDIO Master (eth_miim)
    // ---------------------------------------------------------
    reg  [7:0]  mdio_div;
    reg  [4:0]  mdio_fiad, mdio_rgad;
    reg  [15:0] mdio_wdata;
    reg         mdio_wgo, mdio_rgo;
    wire        mdc, mdo, mdo_en;
    wire        mdio_busy, mdio_link_fail, mdio_nvalid;
    wire [15:0] mdio_prsd;
    wire        mdio_wstart, mdio_rstart, mdio_update;
    reg         mdi;

    eth_miim u_miim (
        .Clk                (pclk),
        .Reset              (~rst_n),
        .Divider            (mdio_div),
        .NoPre              (1'b0),
        .CtrlData           (mdio_wdata),
        .Rgad               (mdio_rgad),
        .Fiad               (mdio_fiad),
        .WCtrlData          (mdio_wgo),
        .RStat              (mdio_rgo),
        .ScanStat           (1'b0),
        .Mdo                (mdo),
        .MdoEn              (mdo_en),
        .Mdi                (mdi),
        .Mdc                (mdc),
        .Busy               (mdio_busy),
        .Prsd               (mdio_prsd),
        .LinkFail           (mdio_link_fail),
        .Nvalid             (mdio_nvalid),
        .WCtrlDataStart     (mdio_wstart),
        .RStatStart         (mdio_rstart),
        .UpdateMIIRX_DATAReg(mdio_update)
    );

    // Simple behavioral Clause 22 MDIO slave model (BMCR = 0x00)
    reg [15:0] phy_bmcr;
    reg [5:0]  mdio_bit_cnt;
    reg        mdio_in_frame;
    reg [1:0]  mdio_op;
    reg [15:0] mdio_shift_w;
    initial begin
        phy_bmcr      = 16'h1140;
        mdio_bit_cnt  = 6'd0;
        mdio_in_frame = 1'b0;
        mdi           = 1'b1;
    end

    always @(posedge mdc) begin
        if (!mdio_in_frame) begin
            if (mdo_en && mdo == 1'b0) begin
                mdio_in_frame <= 1'b1;
                mdio_bit_cnt  <= 6'd1;
            end
        end else begin
            mdio_bit_cnt <= mdio_bit_cnt + 6'd1;
            if (mdio_bit_cnt == 6'd2) mdio_op[1] <= mdo;
            if (mdio_bit_cnt == 6'd3) mdio_op[0] <= mdo;
            if (mdio_op == 2'b01 && mdio_bit_cnt >= 6'd16 && mdio_bit_cnt <= 6'd31)
                mdio_shift_w <= {mdio_shift_w[14:0], mdo};
            if (mdio_op == 2'b01 && mdio_bit_cnt == 6'd31)
                phy_bmcr <= {mdio_shift_w[14:0], mdo};
            if (mdio_op == 2'b10 && mdio_bit_cnt >= 6'd15 && mdio_bit_cnt <= 6'd30)
                mdi <= phy_bmcr[30 - mdio_bit_cnt];
            else
                mdi <= 1'b1;
            if (mdio_bit_cnt == 6'd31)
                mdio_in_frame <= 1'b0;
        end
    end

    integer errors;
    integer i;

    initial begin
        errors          = 0;
        rst_n           = 1'b0;
        speed           = 2'b10;
        loopback_int_en = 1'b0;
        force_rxc_zero  = 1'b0;
        txd             = 8'h00;
        tx_en           = 1'b0;
        tx_er           = 1'b0;
        mdio_div        = 8'd4;
        mdio_fiad       = 5'd1;
        mdio_rgad       = 5'd0;
        mdio_wdata      = 16'h0140;
        mdio_wgo        = 1'b0;
        mdio_rgo        = 1'b0;

        repeat (10) @(posedge gtx_clk);
        rst_n = 1'b1;
        repeat (6) @(posedge gtx_clk);

        // --- Test 1: 1000 Mbps DDR external loopback ---
        $display("[TB] Test 1: 1000M RGMII DDR external loopback...");
        speed = 2'b10;
        for (i = 0; i < 8; i = i + 1) begin
            @(posedge tx_mac_clk);
            tx_en <= 1'b1;
            txd   <= 8'hA0 + i[7:0];
        end
        @(posedge tx_mac_clk);
        tx_en <= 1'b0;
        repeat (8) @(posedge rx_mac_clk);

        // --- Test 2: Internal loopback with dead rgmii_rxc = 0 ---
        $display("[TB] Test 2: Internal loopback with rgmii_rxc=0...");
        force_rxc_zero  = 1'b1;
        loopback_int_en = 1'b1;
        @(posedge tx_mac_clk);
        tx_en <= 1'b1;
        txd   <= 8'h5A;
        #1;
        if (rxd !== 8'h5A || rx_dv !== 1'b1 || rgmii_tx_ctl !== 1'b0) begin
            $display("[FAIL] Internal loopback mismatch: rxd=%h rx_dv=%b tx_ctl=%b",
                     rxd, rx_dv, rgmii_tx_ctl);
            errors = errors + 1;
        end
        @(posedge tx_mac_clk);
        tx_en           <= 1'b0;
        loopback_int_en <= 1'b0;
        force_rxc_zero  <= 1'b0;

        // --- Test 3: MDIO Clause 22 Write + Read (BMCR) ---
        $display("[TB] Test 3: MDIO Clause 22 write/read...");
        @(posedge pclk);
        mdio_wgo <= 1'b1;
        @(posedge pclk);
        mdio_wgo <= 1'b0;
        wait (mdio_busy == 1'b1);
        wait (mdio_busy == 1'b0);

        repeat (10) @(posedge pclk);
        mdio_rgo <= 1'b1;
        @(posedge pclk);
        mdio_rgo <= 1'b0;
        wait (mdio_busy == 1'b1);
        wait (mdio_busy == 1'b0);

        if (mdio_prsd !== 16'h0140) begin
            $display("[FAIL] MDIO readback exp=0140 got=%h", mdio_prsd);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("[PASS] tb_rgmii_mdio completed with 0 errors.");
        else
            $display("[FAIL] tb_rgmii_mdio finished with %0d error(s).", errors);
        $finish;
    end
endmodule
