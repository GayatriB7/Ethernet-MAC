// rtl/bus/irq_ctrl.v
// 32-bit W1C Interrupt Controller (Step 6)
// Runs in the PCLK domain and safely synchronizes all cross-domain event
// pulses using cdc_pulse_sync / cdc_bit_sync primitives from cdc_sync.v.
//
// IRQ_STATUS (0x050, W1C) / IRQ_ENABLE (0x054, RW) bit mapping (Section 2.2):
//   [0]  tx_done           (tx_mac_clk pulse)
//   [1]  rx_frame_ready    (rx_mac_clk pulse on Status FIFO push)
//   [2]  status_thresh     (ACLK level -> rising-edge latched in PCLK)
//   [3]  tx_fifo_overrun   (ACLK pulse)
//   [4]  tx_fifo_underrun  (tx_mac_clk pulse)
//   [5]  rx_fifo_overrun   (rx_mac_clk pulse)
//   [6]  rx_crc_err        (rx_mac_clk pulse)
//   [7]  rx_len_err        (rx_mac_clk pulse: oversize | undersize)
//   [8]  rx_phy_err        (rx_mac_clk pulse)
//   [9]  rx_pause_rcvd     (tx_mac_clk pulse)
//   [10] tx_pause_sent     (tx_mac_clk pulse)
//   [11] mdio_done         (PCLK pulse)
//
// Set priority: if a new hardware event arrives on the same PCLK cycle as a
// CPU W1C write for that bit, the bit stays SET so no interrupt is ever lost.

module irq_ctrl (
    // APB / PCLK domain
    input  wire        pclk,
    input  wire        preset_n,
    // Source clock domains & resets
    input  wire        clk_tx,
    input  wire        rst_tx,
    input  wire        clk_rx,
    input  wire        rst_rx,
    input  wire        clk_axi,
    input  wire        rst_axi,
    // Raw event inputs
    input  wire        tx_done_pulse_tx,
    input  wire        rx_frame_ready_pulse_rx,
    input  wire        status_thresh_axi,
    input  wire        tx_fifo_overrun_pulse_axi,
    input  wire        tx_fifo_underrun_pulse_tx,
    input  wire        rx_fifo_overrun_pulse_rx,
    input  wire        rx_crc_err_pulse_rx,
    input  wire        rx_len_err_pulse_rx,
    input  wire        rx_phy_err_pulse_rx,
    input  wire        rx_pause_rcvd_pulse_tx,
    input  wire        tx_pause_sent_pulse_tx,
    input  wire        mdio_done_pulse_pclk,
    // APB CSR interface (PCLK domain)
    input  wire        irq_status_w1c_en,
    input  wire [11:0] irq_status_w1c_data,
    input  wire        irq_enable_wr_en,
    input  wire [11:0] irq_enable_wr_data,
    output reg  [11:0] irq_status,
    output reg  [11:0] irq_enable,
    // Top-level interrupt output
    output wire        irq
);
    wire rst_tx_n  = ~rst_tx;
    wire rst_rx_n  = ~rst_rx;
    wire rst_axi_n = ~rst_axi;

    wire [11:0] evt_pclk;
    wire        status_thresh_sync;
    reg         status_thresh_d1;

    //----------------------------------------------------------
    // Cross-domain event synchronization into PCLK
    //----------------------------------------------------------
    cdc_pulse_sync u_sync_tx_done (
        .clk_src   (clk_tx),   .rst_src_n (rst_tx_n), .pulse_in  (tx_done_pulse_tx),
        .clk_dst   (pclk),     .rst_dst_n (preset_n), .pulse_out (evt_pclk[0])
    );

    cdc_pulse_sync u_sync_rx_ready (
        .clk_src   (clk_rx),   .rst_src_n (rst_rx_n), .pulse_in  (rx_frame_ready_pulse_rx),
        .clk_dst   (pclk),     .rst_dst_n (preset_n), .pulse_out (evt_pclk[1])
    );

    cdc_bit_sync #(.RESET_VAL(1'b0)) u_sync_status_thresh (
        .clk_dst (pclk),
        .rst_n   (preset_n),
        .d_in    (status_thresh_axi),
        .d_out   (status_thresh_sync)
    );

    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n)
            status_thresh_d1 <= 1'b0;
        else
            status_thresh_d1 <= status_thresh_sync;
    end
    assign evt_pclk[2] = status_thresh_sync & ~status_thresh_d1;

    cdc_pulse_sync u_sync_tx_ovr (
        .clk_src   (clk_axi),  .rst_src_n (rst_axi_n), .pulse_in  (tx_fifo_overrun_pulse_axi),
        .clk_dst   (pclk),     .rst_dst_n (preset_n),  .pulse_out (evt_pclk[3])
    );

    cdc_pulse_sync u_sync_tx_und (
        .clk_src   (clk_tx),   .rst_src_n (rst_tx_n), .pulse_in  (tx_fifo_underrun_pulse_tx),
        .clk_dst   (pclk),     .rst_dst_n (preset_n), .pulse_out (evt_pclk[4])
    );

    cdc_pulse_sync u_sync_rx_ovr (
        .clk_src   (clk_rx),   .rst_src_n (rst_rx_n), .pulse_in  (rx_fifo_overrun_pulse_rx),
        .clk_dst   (pclk),     .rst_dst_n (preset_n), .pulse_out (evt_pclk[5])
    );

    cdc_pulse_sync u_sync_rx_crc (
        .clk_src   (clk_rx),   .rst_src_n (rst_rx_n), .pulse_in  (rx_crc_err_pulse_rx),
        .clk_dst   (pclk),     .rst_dst_n (preset_n), .pulse_out (evt_pclk[6])
    );

    cdc_pulse_sync u_sync_rx_len (
        .clk_src   (clk_rx),   .rst_src_n (rst_rx_n), .pulse_in  (rx_len_err_pulse_rx),
        .clk_dst   (pclk),     .rst_dst_n (preset_n), .pulse_out (evt_pclk[7])
    );

    cdc_pulse_sync u_sync_rx_phy (
        .clk_src   (clk_rx),   .rst_src_n (rst_rx_n), .pulse_in  (rx_phy_err_pulse_rx),
        .clk_dst   (pclk),     .rst_dst_n (preset_n), .pulse_out (evt_pclk[8])
    );

    cdc_pulse_sync u_sync_rx_pause (
        .clk_src   (clk_tx),   .rst_src_n (rst_tx_n), .pulse_in  (rx_pause_rcvd_pulse_tx),
        .clk_dst   (pclk),     .rst_dst_n (preset_n), .pulse_out (evt_pclk[9])
    );

    cdc_pulse_sync u_sync_tx_pause (
        .clk_src   (clk_tx),   .rst_src_n (rst_tx_n), .pulse_in  (tx_pause_sent_pulse_tx),
        .clk_dst   (pclk),     .rst_dst_n (preset_n), .pulse_out (evt_pclk[10])
    );

    assign evt_pclk[11] = mdio_done_pulse_pclk;

    //----------------------------------------------------------
    // W1C IRQ_STATUS and RW IRQ_ENABLE registers
    //----------------------------------------------------------
    always @(posedge pclk or negedge preset_n) begin
        if (!preset_n) begin
            irq_status <= 12'd0;
            irq_enable <= 12'd0;
        end else begin
            // Set wins over W1C on simultaneous arrival
            if (irq_status_w1c_en)
                irq_status <= (irq_status & ~irq_status_w1c_data) | evt_pclk;
            else
                irq_status <= irq_status | evt_pclk;

            if (irq_enable_wr_en)
                irq_enable <= irq_enable_wr_data;
        end
    end

    assign irq = |(irq_status & irq_enable);

endmodule
