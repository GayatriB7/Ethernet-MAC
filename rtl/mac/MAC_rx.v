// rtl/mac/MAC_rx.v
// Tri-Mode Ethernet MAC RX Wrapper (Steps 2 & 4)
// Modified from OpenCores ethernet_tri_mode/rtl/verilog/MAC_rx.v:
//   - Connects updated MAC_rx_ctrl (14-bit jumbo + sideband status word)
//   - Connects upgraded MAC_rx_FF (13-bit pointers/watermarks + FWFT read port)
//   - Exposes filter_drop hook for Step 5 rx_pkt_filter.v
//   - Keeps CRC_chk unchanged (IEEE 802.3 CRC-32)

module MAC_rx (
    input  wire        Reset,
    input  wire        Clk_user,
    input  wire        Clk,
    // GMII / RGMII PHY interface
    input  wire        MCrs_dv,
    input  wire [7:0]  MRxD,
    input  wire        MRxErr,
    // Flow control signals (to MAC_tx)
    output wire [15:0] pause_quanta,
    output wire        pause_quanta_val,
    // Pre-FIFO filter hook (Step 5 rx_pkt_filter.v connects here)
    output wire        MAC_add_en,
    output wire        CRC_init,
    output wire [7:0]  rx_byte_out,
    output wire        rx_byte_en,
    output wire        broadcast_ptr,
    input  wire        filter_drop,
    // Legacy user interface (retained for optional compatibility)
    output wire        Rx_mac_ra,
    input  wire        Rx_mac_rd,
    output wire [31:0] Rx_mac_data,
    output wire [1:0]  Rx_mac_BE,
    output wire        Rx_mac_pa,
    output wire        Rx_mac_sop,
    output wire        Rx_mac_eop,
    // FWFT AXI-bridge read interface (Step 4)
    input  wire        rx_fifo_rd_en,
    output wire [35:0] rx_fifo_dout,
    output wire        rx_fifo_empty,
    output wire        rx_fifo_almost_empty,
    output wire [12:0] rx_fifo_words,
    output wire [12:0] rx_fifo_words_mac,
    output wire        rx_fifo_overrun_pulse,
    // Sideband Frame Status outputs (to frame_status_fifo)
    output wire        rx_status_valid,
    output wire [13:0] rx_status_len,
    output wire [2:0]  rx_status_type,
    output wire [6:0]  rx_status_err_vec,
    output wire [3:0]  rx_fsm_state_dbg,
    // CPU / APB CSR configuration
    input  wire        RX_APPEND_CRC,
    input  wire [12:0] Rx_Hwmark,
    input  wire [12:0] Rx_Lwmark,
    input  wire        CRC_chk_en,
    input  wire [5:0]  RX_IFG_SET,
    input  wire [13:0] RX_MAX_LENGTH,
    input  wire [6:0]  RX_MIN_LENGTH,
    // RMON / legacy stats outputs
    output wire [13:0] Rx_pkt_length_rmon,
    output wire        Rx_apply_rmon,
    output wire [2:0]  Rx_pkt_err_type_rmon,
    output wire [2:0]  Rx_pkt_type_rmon
);
    //----------------------------------------------------------
    // Internal signals
    //----------------------------------------------------------
    wire       CRC_en;
    wire       CRC_err;
    wire [7:0] Fifo_data;
    wire       Fifo_data_en;
    wire       Fifo_full;
    wire       Fifo_data_err;
    wire       Fifo_data_end;

    assign rx_byte_out = Fifo_data;
    assign rx_byte_en  = Fifo_data_en;

    //----------------------------------------------------------
    // Submodule instantiations
    //----------------------------------------------------------
    MAC_rx_ctrl u_MAC_rx_ctrl (
        .Reset               (Reset),
        .Clk                 (Clk),
        .MCrs_dv             (MCrs_dv),
        .MRxD                (MRxD),
        .MRxErr              (MRxErr),
        .CRC_en              (CRC_en),
        .CRC_init            (CRC_init),
        .CRC_err             (CRC_err),
        .MAC_add_en          (MAC_add_en),
        .MAC_rx_add_chk_err  (1'b0),          // replaced by filter_drop in Step 5
        .filter_drop         (filter_drop),
        .broadcast_ptr       (broadcast_ptr),
        .broadcast_drop      (1'b0),          // replaced by filter_drop in Step 5
        .pause_quanta        (pause_quanta),
        .pause_quanta_val    (pause_quanta_val),
        .Fifo_data           (Fifo_data),
        .Fifo_data_en        (Fifo_data_en),
        .Fifo_data_err       (Fifo_data_err),
        .Fifo_data_end       (Fifo_data_end),
        .Fifo_full           (Fifo_full),
        .Rx_pkt_type_rmon    (Rx_pkt_type_rmon),
        .Rx_pkt_length_rmon  (Rx_pkt_length_rmon),
        .Rx_apply_rmon       (Rx_apply_rmon),
        .Rx_pkt_err_type_rmon(Rx_pkt_err_type_rmon),
        .rx_status_valid     (rx_status_valid),
        .rx_status_len       (rx_status_len),
        .rx_status_type      (rx_status_type),
        .rx_status_err_vec   (rx_status_err_vec),
        .rx_fsm_state_dbg    (rx_fsm_state_dbg),
        .rx_append_crc       (RX_APPEND_CRC),
        .RX_IFG_SET          (RX_IFG_SET),
        .RX_MAX_LENGTH       (RX_MAX_LENGTH),
        .RX_MIN_LENGTH       (RX_MIN_LENGTH)
    );

    MAC_rx_FF u_MAC_rx_FF (
        .Reset                (Reset),
        .Clk_MAC              (Clk),
        .Clk_SYS              (Clk_user),
        .Fifo_data            (Fifo_data),
        .Fifo_data_en         (Fifo_data_en),
        .Fifo_full            (Fifo_full),
        .Fifo_data_err        (Fifo_data_err),
        .Fifo_data_end        (Fifo_data_end),
        .Rx_Hwmark            (Rx_Hwmark),
        .Rx_Lwmark            (Rx_Lwmark),
        .RX_APPEND_CRC        (RX_APPEND_CRC),
        .Rx_mac_ra            (Rx_mac_ra),
        .Rx_mac_rd            (Rx_mac_rd),
        .Rx_mac_data          (Rx_mac_data),
        .Rx_mac_BE            (Rx_mac_BE),
        .Rx_mac_sop           (Rx_mac_sop),
        .Rx_mac_pa            (Rx_mac_pa),
        .Rx_mac_eop           (Rx_mac_eop),
        .rx_fifo_rd_en        (rx_fifo_rd_en),
        .rx_fifo_dout         (rx_fifo_dout),
        .rx_fifo_empty        (rx_fifo_empty),
        .rx_fifo_almost_empty (rx_fifo_almost_empty),
        .rx_fifo_words        (rx_fifo_words),
        .rx_fifo_words_mac    (rx_fifo_words_mac),
        .rx_fifo_overrun_pulse(rx_fifo_overrun_pulse)
    );

    CRC_chk u_CRC_chk (
        .Reset      (Reset),
        .Clk        (Clk),
        .CRC_data   (Fifo_data),
        .CRC_init   (CRC_init),
        .CRC_en     (CRC_en),
        .CRC_chk_en (CRC_chk_en),
        .CRC_err    (CRC_err)
    );

endmodule
