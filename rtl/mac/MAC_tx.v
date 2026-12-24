// rtl/mac/MAC_tx.v
// Full-Duplex Only Tri-Mode Ethernet MAC TX Wrapper (Steps 2 & 4)
// Modified from OpenCores ethernet_tri_mode/rtl/verilog/MAC_tx.v:
//   - Removed half-duplex ports (CRS, FullDuplex, MaxRetry) & Ramdon_gen
//   - Replaced MAC_add_prom_* with direct 48-bit tx_mac_addr[47:0]
//   - Widened Tx_Hwmark / Tx_Lwmark / tx_fifo_words to 13-bit ([12:0])
//   - Added 14-bit TX_MAX_LENGTH and explicit status/debug/error outputs

module MAC_tx (
    input  wire        Reset,
    input  wire        Clk,
    input  wire        Clk_user,
    // GMII / RGMII PHY interface
    output wire [7:0]  TxD,
    output wire        TxEn,
    // Stats / RMON
    output wire [2:0]  Tx_pkt_type_rmon,
    output wire [13:0] Tx_pkt_length_rmon,
    output wire        Tx_apply_rmon,
    output wire [2:0]  Tx_pkt_err_type_rmon,
    output wire        tx_done_pulse,
    output wire [3:0]  tx_fsm_state_dbg,
    // User / AXI-bridge write interface
    output wire        Tx_mac_wa,
    input  wire        Tx_mac_wr,
    input  wire [31:0] Tx_mac_data,
    input  wire [1:0]  Tx_mac_BE,           // big-endian byte enable
    input  wire        Tx_mac_sop,
    input  wire        Tx_mac_eop,
    // TX FIFO status outputs (Clk_user / Clk_MAC domains)
    output wire        tx_fifo_full,
    output wire        tx_fifo_almost_full,
    output wire        tx_fifo_empty,
    output wire [12:0] tx_fifo_words,
    output wire        tx_fifo_overrun_pulse,
    output wire        tx_fifo_underrun_err,
    // Host / APB CSR interface
    input  wire [12:0] Tx_Hwmark,
    input  wire [12:0] Tx_Lwmark,
    input  wire        pause_frame_send_en,
    input  wire [15:0] pause_quanta_set,
    input  wire        MAC_tx_add_en,
    input  wire [5:0]  IFGset,
    input  wire [13:0] TX_MAX_LENGTH,
    input  wire [47:0] tx_mac_addr,
    input  wire        tx_pause_en,
    input  wire        tx_pause_manual_en,
    input  wire        xoff_cpu,
    input  wire        xon_cpu,
    // Auto watermark PAUSE triggers (from auto_pause_ctrl, Step 5)
    input  wire        auto_xoff_pulse,
    input  wire        auto_xon_pulse,
    // Flow control status/stat pulses (Step 5/6)
    output wire        tx_pause_sent_pulse,
    output wire        rx_pause_rcvd_pulse,
    output wire        tx_paused_by_rx,
    // MAC_rx flow control interface
    input  wire [15:0] pause_quanta,
    input  wire        pause_quanta_val
);
    //----------------------------------------------------------
    // Internal signals
    //----------------------------------------------------------
    wire        CRC_init;
    wire [7:0]  Frame_data;
    wire        Data_en;
    wire        CRC_rd;
    wire        CRC_end;
    wire [7:0]  CRC_out;

    wire        pause_apply;
    wire        pause_quanta_sub;
    wire        xoff_gen;
    wire        xoff_gen_complete;
    wire        xon_gen;
    wire        xon_gen_complete;

    wire [7:0]  Fifo_data;
    wire        Fifo_rd;
    wire        Fifo_eop;
    wire        Fifo_da;
    wire        Fifo_rd_finish;
    wire        Fifo_ra;
    wire        Fifo_data_err_empty;
    wire        Fifo_data_err_full;

    wire        MAC_tx_addr_init;
    wire        MAC_tx_addr_rd;
    wire [7:0]  MAC_tx_addr_data;

    //----------------------------------------------------------
    // Submodule instantiations
    //----------------------------------------------------------
    MAC_tx_ctrl u_MAC_tx_ctrl (
        .Reset               (Reset),
        .Clk                 (Clk),
        .CRC_init            (CRC_init),
        .Frame_data          (Frame_data),
        .Data_en             (Data_en),
        .CRC_rd              (CRC_rd),
        .CRC_end             (CRC_end),
        .CRC_out             (CRC_out),
        .pause_apply         (pause_apply),
        .pause_quanta_sub    (pause_quanta_sub),
        .xoff_gen            (xoff_gen),
        .xoff_gen_complete   (xoff_gen_complete),
        .xon_gen             (xon_gen),
        .xon_gen_complete    (xon_gen_complete),
        .Fifo_data           (Fifo_data),
        .Fifo_rd             (Fifo_rd),
        .Fifo_eop            (Fifo_eop),
        .Fifo_da             (Fifo_da),
        .Fifo_rd_finish      (Fifo_rd_finish),
        .Fifo_ra             (Fifo_ra),
        .Fifo_data_err_empty (Fifo_data_err_empty),
        .Fifo_data_err_full  (Fifo_data_err_full),
        .TxD                 (TxD),
        .TxEn                (TxEn),
        .MAC_tx_addr_init    (MAC_tx_addr_init),
        .MAC_tx_addr_rd      (MAC_tx_addr_rd),
        .MAC_tx_addr_data    (MAC_tx_addr_data),
        .Tx_pkt_type_rmon    (Tx_pkt_type_rmon),
        .Tx_pkt_length_rmon  (Tx_pkt_length_rmon),
        .Tx_apply_rmon       (Tx_apply_rmon),
        .Tx_pkt_err_type_rmon(Tx_pkt_err_type_rmon),
        .tx_done_pulse       (tx_done_pulse),
        .tx_fsm_state_dbg    (tx_fsm_state_dbg),
        .pause_frame_send_en (pause_frame_send_en),
        .pause_quanta_set    (pause_quanta_set),
        .MAC_tx_add_en       (MAC_tx_add_en),
        .IFGset              (IFGset),
        .TX_MAX_LENGTH       (TX_MAX_LENGTH)
    );

    CRC_gen u_CRC_gen (
        .Reset      (Reset),
        .Clk        (Clk),
        .Init       (CRC_init),
        .Frame_data (Frame_data),
        .Data_en    (Data_en),
        .CRC_rd     (CRC_rd),
        .CRC_out    (CRC_out),
        .CRC_end    (CRC_end)
    );

    flow_ctrl u_flow_ctrl (
        .Reset               (Reset),
        .Clk                 (Clk),
        .tx_pause_en         (tx_pause_en),
        .tx_pause_manual_en  (tx_pause_manual_en),
        .xoff_cpu            (xoff_cpu),
        .xon_cpu             (xon_cpu),
        .auto_xoff_pulse     (auto_xoff_pulse),
        .auto_xon_pulse      (auto_xon_pulse),
        .pause_quanta        (pause_quanta),
        .pause_quanta_val    (pause_quanta_val),
        .pause_apply         (pause_apply),
        .pause_quanta_sub    (pause_quanta_sub),
        .xoff_gen            (xoff_gen),
        .xoff_gen_complete   (xoff_gen_complete),
        .xon_gen             (xon_gen),
        .xon_gen_complete    (xon_gen_complete),
        .tx_pause_sent_pulse (tx_pause_sent_pulse),
        .rx_pause_rcvd_pulse (rx_pause_rcvd_pulse),
        .tx_paused_by_rx     (tx_paused_by_rx)
    );

`ifdef MAC_SOURCE_REPLACE_EN
    MAC_tx_addr_add u_MAC_tx_addr_add (
        .Reset            (Reset),
        .Clk              (Clk),
        .MAC_tx_addr_init (MAC_tx_addr_init),
        .MAC_tx_addr_rd   (MAC_tx_addr_rd),
        .tx_mac_addr      (tx_mac_addr),
        .MAC_tx_addr_data (MAC_tx_addr_data)
    );
`else
    assign MAC_tx_addr_data = 8'h00;
`endif

    MAC_tx_FF u_MAC_tx_FF (
        .Reset                (Reset),
        .Clk_MAC              (Clk),
        .Clk_SYS              (Clk_user),
        .Fifo_data            (Fifo_data),
        .Fifo_rd              (Fifo_rd),
        .Fifo_rd_finish       (Fifo_rd_finish),
        .Fifo_eop             (Fifo_eop),
        .Fifo_da              (Fifo_da),
        .Fifo_ra              (Fifo_ra),
        .Fifo_data_err_empty  (Fifo_data_err_empty),
        .Fifo_data_err_full   (Fifo_data_err_full),
        .Tx_mac_wa            (Tx_mac_wa),
        .Tx_mac_wr            (Tx_mac_wr),
        .Tx_mac_data          (Tx_mac_data),
        .Tx_mac_BE            (Tx_mac_BE),
        .Tx_mac_sop           (Tx_mac_sop),
        .Tx_mac_eop           (Tx_mac_eop),
        .Tx_Hwmark            (Tx_Hwmark),
        .Tx_Lwmark            (Tx_Lwmark),
        .tx_fifo_full         (tx_fifo_full),
        .tx_fifo_almost_full  (tx_fifo_almost_full),
        .tx_fifo_empty        (tx_fifo_empty),
        .tx_fifo_words        (tx_fifo_words),
        .tx_fifo_overrun_pulse(tx_fifo_overrun_pulse),
        .tx_fifo_underrun_err (tx_fifo_underrun_err)
    );

endmodule
